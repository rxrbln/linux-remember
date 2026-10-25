// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Batch fences of the ATI Rage 128 driver.  The chip has no command
 * completion interrupt: each batch ends with a scratch register write of
 * its sequence number, which is polled while batches are outstanding.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/slab.h>

#include "r128_drv.h"

#define R128_POLL_NS		(100 * NSEC_PER_USEC)

static const char *r128_fence_get_driver_name(struct dma_fence *fence)
{
	return "r128";
}

static const char *r128_fence_get_timeline_name(struct dma_fence *fence)
{
	return "r128-cce";
}

static const struct dma_fence_ops r128_fence_ops = {
	.get_driver_name = r128_fence_get_driver_name,
	.get_timeline_name = r128_fence_get_timeline_name,
};

/* Locked, 64-bit loads are not atomic on 32-bit hosts */
bool r128_seq_retired(struct r128_device *rdev, u64 seqno)
{
	unsigned long flags;
	bool ret;

	spin_lock_irqsave(&rdev->fence_lock, flags);
	ret = seqno <= rdev->seq_retired;
	spin_unlock_irqrestore(&rdev->fence_lock, flags);
	return ret;
}

/* The CCE consumed the ring and the drawing engine finished */
bool r128_engine_idle(struct r128_device *rdev)
{
	u32 rptr = R128_READ(R128_PM4_BUFFER_DL_RPTR) & rdev->ring_mask;
	u32 stat;

	if (rdev->cce_running) {
		if (rptr != rdev->ring_committed)
			return false;
		stat = R128_READ(R128_PM4_STAT);
		if ((stat & R128_PM4_FIFOCNT_MASK) < rdev->cce_fifo_size ||
		    (stat & (R128_PM4_BUSY | R128_PM4_GUI_ACTIVE)))
			return false;
	} else if (R128_READ(R128_GUI_STAT) & R128_GUI_ACTIVE) {
		return false;
	}
	return true;
}

/* Retire batches up to the scratch tag, true while batches are outstanding.
 * The tag is written when the CCE reaches the end of a batch, drawing of
 * that batch may still run: it only retires with the engine idle and the
 * pixel cache flushed.
 */
static bool __r128_fence_process(struct r128_device *rdev)
{
	struct r128_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done);
	u64 outstanding;
	u32 tag, rptr, delta;
	bool busy;

	spin_lock_irqsave(&rdev->fence_lock, flags);

	outstanding = rdev->seq_emitted - rdev->seq_retired;
	if (!outstanding) {
		spin_unlock_irqrestore(&rdev->fence_lock, flags);
		return false;
	}

	tag = R128_READ(R128_FENCE_REG);
	rptr = R128_READ(R128_PM4_BUFFER_DL_RPTR);
	if (tag != rdev->last_tag || rptr != rdev->last_rptr) {
		rdev->last_tag = tag;
		rdev->last_rptr = rptr;
		rdev->last_progress = jiffies;
	}

	delta = tag - (u32)rdev->seq_retired;
	if (delta && delta <= outstanding) {
		if (!r128_engine_idle(rdev)) {
			rdev->pc_flushed = false;
			delta--;
		} else if (!rdev->pc_flushed) {
			R128_WRITE(R128_PC_NGUI_CTLSTAT,
				   R128_READ(R128_PC_NGUI_CTLSTAT) |
				   R128_PC_FLUSH_ALL);
			rdev->pc_flushed = true;
			delta--;
		} else if (R128_READ(R128_PC_NGUI_CTLSTAT) & R128_PC_BUSY) {
			delta--;
		}
		if (delta)
			WRITE_ONCE(rdev->seq_retired, rdev->seq_retired + delta);
	}
	busy = rdev->seq_retired != rdev->seq_emitted;

	list_for_each_entry_safe(f, tmp, &rdev->fence_list, node) {
		if (f->base.seqno > rdev->seq_retired)
			break;
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}

	spin_unlock_irqrestore(&rdev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&rdev->fence_queue);
	return busy;
}

void r128_fence_process(struct r128_device *rdev)
{
	if (__r128_fence_process(rdev) && !hrtimer_is_queued(&rdev->poll_timer))
		hrtimer_start(&rdev->poll_timer, ns_to_ktime(R128_POLL_NS),
			      HRTIMER_MODE_REL);
}

/* Called after a batch was handed to the CCE */
void r128_fence_kick(struct r128_device *rdev)
{
	rdev->last_progress = jiffies;
	if (!timer_pending(&rdev->fence_timer))
		mod_timer(&rdev->fence_timer, jiffies + msecs_to_jiffies(10));
	r128_fence_process(rdev);
}

static enum hrtimer_restart r128_poll_timer(struct hrtimer *t)
{
	struct r128_device *rdev = container_of(t, struct r128_device,
						poll_timer);

	if (__r128_fence_process(rdev))
		hrtimer_start(t, ns_to_ktime(R128_POLL_NS), HRTIMER_MODE_REL);
	return HRTIMER_NORESTART;
}

void r128_fence_fail_all(struct r128_device *rdev)
{
	struct r128_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&rdev->fence_lock, flags);
	WRITE_ONCE(rdev->seq_retired, rdev->seq_emitted);
	list_for_each_entry_safe(f, tmp, &rdev->fence_list, node) {
		dma_fence_set_error(&f->base, -EIO);
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}
	spin_unlock_irqrestore(&rdev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&rdev->fence_queue);
}

struct dma_fence *r128_fence_create(struct r128_device *rdev, u64 seqno)
{
	struct r128_fence *f;
	unsigned long flags;

	f = kzalloc_obj(*f);
	if (!f)
		return NULL;

	dma_fence_init(&f->base, &r128_fence_ops, &rdev->fence_lock,
		       rdev->fence_context, seqno);

	spin_lock_irqsave(&rdev->fence_lock, flags);
	if (seqno <= rdev->seq_retired) {
		/* Batches of the submission were dropped by a reset */
		if (seqno <= rdev->reset_seq)
			dma_fence_set_error(&f->base, -EIO);
		dma_fence_signal_locked(&f->base);
	} else {
		/* The pending list holds its own reference */
		dma_fence_get(&f->base);
		list_add_tail(&f->node, &rdev->fence_list);
	}
	spin_unlock_irqrestore(&rdev->fence_lock, flags);

	return &f->base;
}

/* Uninterruptible: a submission is not restartable once batches are queued.
 * Gives up when the engine made no progress for the lockup timeout.
 */
int r128_seq_wait(struct r128_device *rdev, u64 seqno)
{
	ktime_t t0 = ktime_get();
	int ret = 0;

	r128_fence_process(rdev);
	while (!r128_seq_retired(rdev, seqno)) {
		wait_event_timeout(rdev->fence_queue,
				   r128_seq_retired(rdev, seqno),
				   R128_LOCKUP_TIMEOUT);
		r128_fence_process(rdev);
		if (!r128_seq_retired(rdev, seqno) &&
		    time_after(jiffies, READ_ONCE(rdev->last_progress) +
			       R128_LOCKUP_TIMEOUT)) {
			ret = -ETIMEDOUT;
			break;
		}
	}
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)),
		     &rdev->stats.seq_wait_ns);
	return ret;
}

/* Detects lockups, also drives the polling if a timer start was missed */
static void r128_fence_timer(struct timer_list *t)
{
	struct r128_device *rdev = timer_container_of(rdev, t, fence_timer);

	r128_fence_process(rdev);

	if (r128_seq_retired(rdev, rdev->seq_emitted))
		return;

	if (time_after(jiffies, rdev->last_progress + R128_LOCKUP_TIMEOUT))
		schedule_work(&rdev->reset_work);
	else
		mod_timer(&rdev->fence_timer, jiffies + msecs_to_jiffies(10));
}

static void r128_reset_work(struct work_struct *work)
{
	struct r128_device *rdev = container_of(work, struct r128_device,
						reset_work);

	mutex_lock(&rdev->submit_lock);
	r128_fence_process(rdev);
	if (rdev->seq_retired != rdev->seq_emitted &&
	    time_after(jiffies, rdev->last_progress + R128_LOCKUP_TIMEOUT))
		r128_engine_reset(rdev);
	else if (rdev->seq_retired != rdev->seq_emitted)
		mod_timer(&rdev->fence_timer, jiffies + msecs_to_jiffies(10));
	mutex_unlock(&rdev->submit_lock);
}

int r128_fence_init(struct r128_device *rdev)
{
	spin_lock_init(&rdev->fence_lock);
	INIT_LIST_HEAD(&rdev->fence_list);
	init_waitqueue_head(&rdev->fence_queue);
	timer_setup(&rdev->fence_timer, r128_fence_timer, 0);
	hrtimer_setup(&rdev->poll_timer, r128_poll_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	INIT_WORK(&rdev->reset_work, r128_reset_work);
	rdev->fence_context = dma_fence_context_alloc(1);
	rdev->seq_emitted = 0;
	rdev->seq_retired = 0;
	rdev->last_progress = jiffies;
	return 0;
}

void r128_fence_fini(struct r128_device *rdev)
{
	timer_delete_sync(&rdev->fence_timer);
	hrtimer_cancel(&rdev->poll_timer);
	cancel_work_sync(&rdev->reset_work);
}
