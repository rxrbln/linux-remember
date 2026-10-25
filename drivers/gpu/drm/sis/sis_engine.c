// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Command queue, engine idle detection and fences for the SiS 300 series and 6326.
 *
 * The 2D and 3D engines are programmed by MMIO register writes that pass
 * the command queue (the turbo queue in video memory when the display
 * driver enabled it).  There is no known completion interrupt, batches
 * retire once the engine reports idle after their last write.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/slab.h>

#include "sis_drv.h"

/* ================================================================
 * Command queue
 */

/* The 6326 shares one queue between 2D and 3D, the 3D status counts it */
static int sis_queue_len(struct sis_device *sdev)
{
	if (sis_is_6326(sdev))
		return (int)SIS6326_3D_QUEUE(SIS_READ(SIS6326_3D_STATUS)) -
		       SIS_QUEUE_MARGIN;
	return (int)(SIS_READ(SIS_COMMAND_QUEUE) & SIS_QUEUE_LEN_MASK) -
	       SIS_QUEUE_MARGIN;
}

static u32 sis_queue_status(struct sis_device *sdev)
{
	return SIS_READ(sis_is_6326(sdev) ? SIS6326_3D_STATUS : SIS_COMMAND_QUEUE);
}

static bool sis_engine_idle_once(struct sis_device *sdev)
{
	if (sis_is_6326(sdev))
		return !(SIS_READ(SIS6326_STATUS) & SIS6326_2D_BUSY) &&
		       (SIS_READ(SIS6326_3D_STATUS) & SIS6326_3D_IDLE);
	return (SIS_READ(SIS_COMMAND_QUEUE) & SIS_ENG_IDLE) == SIS_ENG_IDLE;
}

/* Waits until entries register writes fit into the command queue */
int sis_queue_wait(struct sis_device *sdev, int entries)
{
	unsigned long timeout;
	int last;

	if (sdev->queue_free >= entries) {
		sdev->queue_free -= entries;
		return 0;
	}
	if (READ_ONCE(sdev->hung))
		return -EIO;

	sdev->queue_free = sis_queue_len(sdev);
	if (sdev->queue_free >= entries) {
		sdev->queue_free -= entries;
		return 0;
	}

	/* Restart the timeout as long as the queue drains */
	last = sdev->queue_free;
	timeout = jiffies + SIS_LOCKUP_TIMEOUT;
	for (;;) {
		udelay(1);
		sdev->queue_free = sis_queue_len(sdev);
		if (sdev->queue_free >= entries)
			break;
		if (sdev->queue_free != last) {
			last = sdev->queue_free;
			timeout = jiffies + SIS_LOCKUP_TIMEOUT;
		} else if (time_after(jiffies, timeout)) {
			drm_err(&sdev->drm, "command queue stalled at 0x%08x\n",
				sis_queue_status(sdev));
			WRITE_ONCE(sdev->hung, true);
			sdev->queue_free = 0;
			wake_up_all(&sdev->fence_queue);
			return -EIO;
		}
		cond_resched();
	}
	sdev->queue_free -= entries;
	return 0;
}

/* The X driver checks three times, the 2D engine reports idle too early */
bool sis_engine_idle(struct sis_device *sdev)
{
	int i;

	for (i = 0; i < 3; i++)
		if (!sis_engine_idle_once(sdev))
			return false;
	return true;
}

/* Called with submit_lock held */
int sis_wait_idle_locked(struct sis_device *sdev)
{
	int ret = 0;

	if (sdev->seq_emitted)
		ret = sis_seq_wait(sdev, sdev->seq_emitted);
	sdev->queue_free = 0;
	return ret;
}

/* ================================================================
 * Fences
 */

static const char *sis_fence_get_driver_name(struct dma_fence *fence)
{
	return "sis";
}

static const char *sis_fence_get_timeline_name(struct dma_fence *fence)
{
	return "sis-engine";
}

static const struct dma_fence_ops sis_fence_ops = {
	.get_driver_name = sis_fence_get_driver_name,
	.get_timeline_name = sis_fence_get_timeline_name,
};

static bool sis_seq_retired(struct sis_device *sdev, u64 seqno)
{
	return seqno <= READ_ONCE(sdev->seq_retired);
}

#define SIS_IDLE_POLL_NS	(100 * NSEC_PER_USEC)

/* Signals the retired fences, the caller drops them after unlocking */
static void sis_fence_signal(struct sis_device *sdev, int error,
			     struct list_head *done)
{
	struct sis_fence *f, *tmp;

	lockdep_assert_held(&sdev->fence_lock);

	list_for_each_entry_safe(f, tmp, &sdev->fence_list, node) {
		if (f->base.seqno > sdev->seq_retired)
			break;
		if (error)
			dma_fence_set_error(&f->base, error);
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, done);
	}
}

static void sis_fence_put_list(struct list_head *done)
{
	struct sis_fence *f, *tmp;

	list_for_each_entry_safe(f, tmp, done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}
}

/* Retires all emitted batches once the engine is idle, true while busy */
static bool __sis_fence_process(struct sis_device *sdev)
{
	unsigned long flags;
	LIST_HEAD(done);
	bool busy;

	spin_lock_irqsave(&sdev->fence_lock, flags);
	busy = sdev->seq_retired != sdev->seq_emitted;
	if ((busy || READ_ONCE(sdev->hung)) && sis_engine_idle(sdev)) {
		WRITE_ONCE(sdev->seq_retired, sdev->seq_emitted);
		sdev->last_progress = jiffies;
		sis_fence_signal(sdev, 0, &done);
		/* A drained engine recovers from a stall or lockup */
		WRITE_ONCE(sdev->hung, false);
		busy = false;
	}
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	sis_fence_put_list(&done);

	if (!busy)
		wake_up_all(&sdev->fence_queue);
	return busy;
}

/* A locked up engine is only polled by the lockup timer */
void sis_fence_process(struct sis_device *sdev)
{
	if (__sis_fence_process(sdev) && !READ_ONCE(sdev->hung) &&
	    !hrtimer_is_queued(&sdev->idle_timer))
		hrtimer_start(&sdev->idle_timer, ns_to_ktime(SIS_IDLE_POLL_NS),
			      HRTIMER_MODE_REL_SOFT);
}

static enum hrtimer_restart sis_idle_timer(struct hrtimer *t)
{
	struct sis_device *sdev = container_of(t, struct sis_device, idle_timer);

	/* Re-armed by hrtimer_start, a submission may have queued it meanwhile */
	if (__sis_fence_process(sdev) && !READ_ONCE(sdev->hung))
		hrtimer_start(t, ns_to_ktime(SIS_IDLE_POLL_NS), HRTIMER_MODE_REL_SOFT);
	return HRTIMER_NORESTART;
}

/* No engine reset sequence is known, fail the fences of a locked up engine
 * so waiters do not block forever
 */
static void sis_fence_fail_all(struct sis_device *sdev)
{
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&sdev->fence_lock, flags);
	WRITE_ONCE(sdev->seq_retired, sdev->seq_emitted);
	sis_fence_signal(sdev, -EIO, &done);
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	sis_fence_put_list(&done);
	wake_up_all(&sdev->fence_queue);
}

/*
 * Detects lockups, the idle timer does the polling.  A draining command
 * queue counts as progress, batches only retire once the engine is idle.
 * No reset sequence is known: a locked up engine refuses submissions and
 * keeps its fences, so no buffer is reused while it may still access it,
 * until it is found idle again.
 */
static void sis_fence_timer(struct timer_list *t)
{
	struct sis_device *sdev = timer_container_of(sdev, t, fence_timer);
	u32 status;

	sis_fence_process(sdev);
	if (READ_ONCE(sdev->seq_retired) == READ_ONCE(sdev->seq_emitted))
		return;

	status = sis_queue_status(sdev);
	if (status != sdev->last_status) {
		sdev->last_status = status;
		sdev->last_progress = jiffies;
	}

	if (!READ_ONCE(sdev->hung) &&
	    time_after(jiffies, sdev->last_progress + SIS_LOCKUP_TIMEOUT)) {
		drm_err(&sdev->drm, "engine lockup, status 0x%08x\n", status);
		WRITE_ONCE(sdev->hung, true);
		wake_up_all(&sdev->fence_queue);
	}
	mod_timer(&sdev->fence_timer, jiffies +
		  msecs_to_jiffies(READ_ONCE(sdev->hung) ? 100 : 10));
}

/* Called with submit_lock held after the last register write of a batch */
void sis_batch_emitted(struct sis_device *sdev)
{
	unsigned long flags;

	/* Flush posted writes, the idle check may run on another CPU */
	sis_queue_status(sdev);

	spin_lock_irqsave(&sdev->fence_lock, flags);
	if (sdev->seq_retired == sdev->seq_emitted)
		sdev->last_progress = jiffies;
	sdev->seq_emitted++;
	spin_unlock_irqrestore(&sdev->fence_lock, flags);

	sis_fence_process(sdev);
	if (!timer_pending(&sdev->fence_timer))
		mod_timer(&sdev->fence_timer, jiffies + msecs_to_jiffies(10));
}

/* Allocated before the register writes, which can not be undone */
struct sis_fence *sis_fence_alloc(void)
{
	return kzalloc_obj(struct sis_fence);
}

struct dma_fence *sis_fence_init_seq(struct sis_device *sdev,
				     struct sis_fence *f, u64 seqno)
{
	unsigned long flags;

	dma_fence_init(&f->base, &sis_fence_ops, &sdev->fence_lock,
		       sdev->fence_context, seqno);

	spin_lock_irqsave(&sdev->fence_lock, flags);
	if (seqno <= sdev->seq_retired) {
		dma_fence_signal_locked(&f->base);
	} else {
		/* The pending list holds its own reference */
		dma_fence_get(&f->base);
		list_add_tail(&f->node, &sdev->fence_list);
	}
	spin_unlock_irqrestore(&sdev->fence_lock, flags);

	return &f->base;
}

/* Uninterruptible: a submission is not restartable once batches are
 * emitted.  Waits as long as the engine makes progress.
 */
int sis_seq_wait(struct sis_device *sdev, u64 seqno)
{
	sis_fence_process(sdev);
	if (sis_seq_retired(sdev, seqno))
		return 0;

	wait_event(sdev->fence_queue, sis_seq_retired(sdev, seqno) ||
				      READ_ONCE(sdev->hung));
	return sis_seq_retired(sdev, seqno) ? 0 : -EIO;
}

int sis_engine_init(struct sis_device *sdev)
{
	spin_lock_init(&sdev->fence_lock);
	INIT_LIST_HEAD(&sdev->fence_list);
	init_waitqueue_head(&sdev->fence_queue);
	timer_setup(&sdev->fence_timer, sis_fence_timer, 0);
	hrtimer_setup(&sdev->idle_timer, sis_idle_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_SOFT);
	sdev->fence_context = dma_fence_context_alloc(1);
	sdev->seq_emitted = 0;
	sdev->seq_retired = 0;
	sdev->queue_free = 0;
	return 0;
}

void sis_engine_fini(struct sis_device *sdev)
{
	timer_delete_sync(&sdev->fence_timer);
	hrtimer_cancel(&sdev->idle_timer);
	sis_fence_fail_all(sdev);
}
