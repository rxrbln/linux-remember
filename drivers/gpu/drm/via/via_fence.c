// SPDX-License-Identifier: MIT
/*
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Batch fences.  The engine has no command completion interrupt, batches
 * retire by polling: with AGP the fence page breadcrumb written by the 2D
 * engine at the end of each batch, the newest batch additionally needs an
 * idle engine; with MMIO submission everything emitted is done once the
 * engine is idle.
 */

#include <linux/slab.h>

#include "via_drv.h"

#define VIA_IDLE_POLL_NS	(50 * NSEC_PER_USEC)

static const char *via_fence_get_driver_name(struct dma_fence *fence)
{
	return "via";
}

static const char *via_fence_get_timeline_name(struct dma_fence *fence)
{
	return "via-cr";
}

static const struct dma_fence_ops via_fence_ops = {
	.get_driver_name = via_fence_get_driver_name,
	.get_timeline_name = via_fence_get_timeline_name,
};

bool via_seq_retired(struct via_device *vdev, u64 seqno)
{
	return seqno <= READ_ONCE(vdev->seq_retired);
}

/* Retire batches, true while some are still outstanding */
static bool __via_fence_process(struct via_device *vdev)
{
	struct via_fence *f, *tmp;
	unsigned long flags;
	u64 outstanding, retired;
	LIST_HEAD(done);
	bool poll;

	spin_lock_irqsave(&vdev->fence_lock, flags);

	retired = vdev->seq_retired;
	outstanding = vdev->seq_emitted - retired;
	if (outstanding && via_agp_dma(vdev)) {
		u32 crumb = readl(vdev->fence_map + VIA_FENCE_CRUMB_OFS);
		u32 delta = crumb - lower_32_bits(retired);

		if (delta && delta <= outstanding) {
			/* The fill may pass while 3D work is still running */
			if (retired + delta == vdev->seq_emitted &&
			    !via_engine_idle(vdev))
				delta--;
			retired += delta;
		}
	} else if (outstanding && via_engine_idle(vdev)) {
		retired = vdev->seq_emitted;
	}

	if (retired != vdev->seq_retired) {
		WRITE_ONCE(vdev->seq_retired, retired);
		vdev->last_progress = jiffies;
	}
	poll = vdev->seq_retired != vdev->seq_emitted;

	list_for_each_entry_safe(f, tmp, &vdev->fence_list, node) {
		if (f->base.seqno > vdev->seq_retired)
			break;
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}

	spin_unlock_irqrestore(&vdev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&vdev->fence_queue);
	return poll;
}

void via_fence_process(struct via_device *vdev)
{
	if (__via_fence_process(vdev) && !hrtimer_is_queued(&vdev->idle_timer))
		hrtimer_start(&vdev->idle_timer, ns_to_ktime(VIA_IDLE_POLL_NS),
			      HRTIMER_MODE_REL);
}

static enum hrtimer_restart via_idle_timer(struct hrtimer *t)
{
	struct via_device *vdev = container_of(t, struct via_device, idle_timer);

	if (__via_fence_process(vdev))
		hrtimer_start(t, ns_to_ktime(VIA_IDLE_POLL_NS), HRTIMER_MODE_REL);
	return HRTIMER_NORESTART;
}

void via_fence_emitted(struct via_device *vdev, u64 seq)
{
	unsigned long flags;

	spin_lock_irqsave(&vdev->fence_lock, flags);
	vdev->seq_emitted = seq;
	vdev->last_progress = jiffies;
	spin_unlock_irqrestore(&vdev->fence_lock, flags);

	atomic64_inc(&vdev->stats.batches);
	mod_timer(&vdev->fence_timer, jiffies + msecs_to_jiffies(10));
	via_fence_process(vdev);
}

static void via_fence_fail_all(struct via_device *vdev)
{
	struct via_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&vdev->fence_lock, flags);
	WRITE_ONCE(vdev->seq_retired, vdev->seq_emitted);
	list_for_each_entry_safe(f, tmp, &vdev->fence_list, node) {
		dma_fence_set_error(&f->base, -EIO);
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}
	spin_unlock_irqrestore(&vdev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&vdev->fence_queue);
}

struct dma_fence *via_fence_create(struct via_device *vdev, u64 seqno)
{
	struct via_fence *f;
	unsigned long flags;

	f = kzalloc_obj(*f);
	if (!f)
		return NULL;

	dma_fence_init(&f->base, &via_fence_ops, &vdev->fence_lock,
		       vdev->fence_context, seqno);

	spin_lock_irqsave(&vdev->fence_lock, flags);
	if (seqno <= vdev->seq_retired) {
		dma_fence_signal_locked(&f->base);
	} else {
		/* The pending list holds its own reference */
		dma_fence_get(&f->base);
		list_add_tail(&f->node, &vdev->fence_list);
	}
	spin_unlock_irqrestore(&vdev->fence_lock, flags);

	return &f->base;
}

/* Uninterruptible: a submission is not restartable once batches are emitted */
int via_seq_wait(struct via_device *vdev, u64 seqno)
{
	long ret;

	via_fence_process(vdev);
	if (via_seq_retired(vdev, seqno))
		return 0;

	ret = wait_event_timeout(vdev->fence_queue, via_seq_retired(vdev, seqno),
				 VIA_LOCKUP_TIMEOUT);
	return ret ? 0 : -ETIMEDOUT;
}

/*
 * The engine has no documented reset.  Outstanding batches fail and the
 * command regulator is reprogrammed with the next submission.
 */
void via_engine_recover(struct via_device *vdev)
{
	lockdep_assert_held(&vdev->submit_lock);

	drm_err(&vdev->drm, "engine lockup, status 0x%08x, CR 0x%08x at 0x%08x\n",
		VIA_READ(VIA_REG_STATUS), VIA_READ(VIA_REG_CR_PAUSED),
		VIA_READ(vdev->pause_reg));
	atomic64_inc(&vdev->stats.lockups);

	via_batch_discard(vdev);
	vdev->ring.running = false;
	via_fence_fail_all(vdev);
}

/* Wait for all batches and an idle engine, called with submit_lock held */
int via_wait_idle_locked(struct via_device *vdev)
{
	ktime_t t0 = ktime_get();
	int ret;

	ret = via_batch_kick(vdev);
	if (!ret)
		ret = via_seq_wait(vdev, vdev->seq_emitted);
	if (!ret)
		ret = via_wait_engine_idle(vdev);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)),
		     &vdev->stats.idle_wait_ns);
	if (ret) {
		via_engine_recover(vdev);
		return -EIO;
	}
	return 0;
}

/* Polls for progress and detects lockups */
static void via_fence_timer(struct timer_list *t)
{
	struct via_device *vdev = timer_container_of(vdev, t, fence_timer);

	via_fence_process(vdev);

	if (READ_ONCE(vdev->seq_retired) == READ_ONCE(vdev->seq_emitted))
		return;

	if (time_after(jiffies, vdev->last_progress + VIA_LOCKUP_TIMEOUT))
		schedule_work(&vdev->reset_work);
	else
		mod_timer(&vdev->fence_timer, jiffies + msecs_to_jiffies(10));
}

static void via_reset_work(struct work_struct *work)
{
	struct via_device *vdev = container_of(work, struct via_device,
					       reset_work);

	mutex_lock(&vdev->submit_lock);
	via_fence_process(vdev);
	if (vdev->seq_retired != vdev->seq_emitted &&
	    time_after(jiffies, vdev->last_progress + VIA_LOCKUP_TIMEOUT))
		via_engine_recover(vdev);
	mutex_unlock(&vdev->submit_lock);
}

int via_fence_init(struct via_device *vdev)
{
	spin_lock_init(&vdev->fence_lock);
	INIT_LIST_HEAD(&vdev->fence_list);
	init_waitqueue_head(&vdev->fence_queue);
	timer_setup(&vdev->fence_timer, via_fence_timer, 0);
	hrtimer_setup(&vdev->idle_timer, via_idle_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	INIT_WORK(&vdev->reset_work, via_reset_work);
	vdev->fence_context = dma_fence_context_alloc(1);
	vdev->seq_emitted = 0;
	vdev->seq_retired = 0;
	return 0;
}

void via_fence_fini(struct via_device *vdev)
{
	timer_delete_sync(&vdev->fence_timer);
	hrtimer_cancel(&vdev->idle_timer);
	cancel_work_sync(&vdev->reset_work);
}
