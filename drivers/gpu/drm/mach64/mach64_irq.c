/* mach64_irq.c -- IRQ handling for ATI Mach64 -*- linux-c -*-
 * Created: Tue Feb 25, 2003 by Leif Delgass, based on radeon_irq.c/r128_irq.c
 */
/*-
 * Copyright (C) The Weather Channel, Inc.  2002.
 * Copyright 2003 Leif Delgass
 * Copyright 2026 René Rebe <rene@exactco.de>
 * All Rights Reserved.
 *
 * The Weather Channel (TM) funded Tungsten Graphics to develop the
 * initial release of the Radeon 8500 driver under the XFree86 license.
 * This notice must be preserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the next
 * paragraph) shall be included in all copies or substantial portions of the
 * Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE AUTHORS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors:
 *    Keith Whitwell <keith@tungstengraphics.com>
 *    Eric Anholt <anholt@FreeBSD.org>
 *    Leif Delgass <ldelgass@retinalburn.net>
 */

#include <linux/interrupt.h>
#include <linux/slab.h>

#include "mach64_drv.h"

/* ================================================================
 * Fences
 */

static const char *mach64_fence_get_driver_name(struct dma_fence *fence)
{
	return "mach64";
}

static const char *mach64_fence_get_timeline_name(struct dma_fence *fence)
{
	return "mach64-dma";
}

static const struct dma_fence_ops mach64_fence_ops = {
	.get_driver_name = mach64_fence_get_driver_name,
	.get_timeline_name = mach64_fence_get_timeline_name,
};

bool mach64_seq_retired(struct mach64_device *mdev, u64 seqno)
{
	return seqno <= READ_ONCE(mdev->seq_retired);
}

/* Without end of list interrupts the running batch is polled for */
#define MACH64_POLL_NS		(50 * NSEC_PER_USEC)
#define MACH64_IDLE_POLL_NS	(20 * NSEC_PER_USEC)

/* Retire the running batch once done, true while it still runs */
static bool __mach64_fence_process(struct mach64_device *mdev)
{
	struct mach64_fence *f, *tmp;
	unsigned long flags;
	bool done, poll;
	LIST_HEAD(retired);

	spin_lock_irqsave(&mdev->fence_lock, flags);

	if (mdev->seq_retired != mdev->seq_emitted) {
		spin_lock(&mdev->hw_lock);
		done = mach64_batch_done(mdev);
		spin_unlock(&mdev->hw_lock);
		if (done) {
			WRITE_ONCE(mdev->seq_retired, mdev->seq_emitted);
			mdev->last_progress = jiffies;
		}
	}
	mach64_dma_start_pending(mdev);
	poll = mdev->seq_retired != mdev->seq_emitted;

	list_for_each_entry_safe(f, tmp, &mdev->fence_list, node) {
		if (f->base.seqno > mdev->seq_retired)
			break;
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &retired);
	}

	spin_unlock_irqrestore(&mdev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &retired, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&mdev->fence_queue);
	return poll;
}

/* Called for a newly started batch, fence_lock held */
void mach64_poll_start(struct mach64_device *mdev)
{
	if (!READ_ONCE(mdev->eol_irq_seen) && !hrtimer_is_queued(&mdev->poll_timer))
		hrtimer_start(&mdev->poll_timer, ns_to_ktime(MACH64_POLL_NS),
			      HRTIMER_MODE_REL_HARD);
}

void mach64_fence_process(struct mach64_device *mdev)
{
	if (__mach64_fence_process(mdev) && !hrtimer_is_queued(&mdev->poll_timer))
		hrtimer_start(&mdev->poll_timer,
			      ns_to_ktime(READ_ONCE(mdev->eol_irq_seen) ?
					  MACH64_IDLE_POLL_NS : MACH64_POLL_NS),
			      HRTIMER_MODE_REL_HARD);
}

/* Re-armed by hrtimer_start, the interrupt may have queued it meanwhile */
static enum hrtimer_restart mach64_poll_timer(struct hrtimer *t)
{
	struct mach64_device *mdev = container_of(t, struct mach64_device,
						  poll_timer);

	atomic64_inc(&mdev->stats.polls);
	if (__mach64_fence_process(mdev))
		hrtimer_start(t, ns_to_ktime(READ_ONCE(mdev->eol_irq_seen) ?
					     MACH64_IDLE_POLL_NS : MACH64_POLL_NS),
			      HRTIMER_MODE_REL_HARD);
	return HRTIMER_NORESTART;
}

void mach64_fence_fail_all(struct mach64_device *mdev)
{
	struct mach64_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(failed);

	spin_lock_irqsave(&mdev->fence_lock, flags);
	WRITE_ONCE(mdev->seq_retired, mdev->seq_emitted);
	list_for_each_entry_safe(f, tmp, &mdev->fence_list, node) {
		dma_fence_set_error(&f->base, -EIO);
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &failed);
	}
	spin_unlock_irqrestore(&mdev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &failed, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&mdev->fence_queue);
}

struct dma_fence *mach64_fence_create(struct mach64_device *mdev, u64 seqno)
{
	struct mach64_fence *f;
	unsigned long flags;

	f = kzalloc_obj(*f);
	if (!f)
		return NULL;

	dma_fence_init(&f->base, &mach64_fence_ops, &mdev->fence_lock,
		       mdev->fence_context, seqno);

	spin_lock_irqsave(&mdev->fence_lock, flags);
	if (seqno <= mdev->seq_retired) {
		dma_fence_signal_locked(&f->base);
	} else {
		/* The pending list holds its own reference */
		dma_fence_get(&f->base);
		list_add_tail(&f->node, &mdev->fence_list);
	}
	spin_unlock_irqrestore(&mdev->fence_lock, flags);

	return &f->base;
}

/*
 * Uninterruptible: a submission is not restartable once batches are queued.
 * Retirement is driven by the interrupt and the poll and fallback timers.
 */
int mach64_seq_wait(struct mach64_device *mdev, u64 seqno)
{
	long ret;

	mach64_fence_process(mdev);
	if (mach64_seq_retired(mdev, seqno))
		return 0;

	ret = wait_event_timeout(mdev->fence_queue,
				 mach64_seq_retired(mdev, seqno),
				 MACH64_LOCKUP_TIMEOUT);
	return ret ? 0 : -ETIMEDOUT;
}

/* ================================================================
 * Interrupts
 *
 * CRTC_INT_CNTL is shared with the display driver: only the bus master end
 * of list bits are touched, the other acknowledge bits are written as zero.
 * The enable bits must stay set when acknowledging.
 */

/* Enable the end of list interrupt, the display driver may clear it */
void mach64_irq_enable(struct mach64_device *mdev)
{
	unsigned long flags;
	u32 status;

	if (!mdev->irq_requested)
		return;

	spin_lock_irqsave(&mdev->hw_lock, flags);
	status = MACH64_READ(MACH64_CRTC_INT_CNTL) & ~MACH64_CRTC_INT_ACKS;
	MACH64_WRITE(MACH64_CRTC_INT_CNTL, status |
		     MACH64_CRTC_BUSMASTER_EOL_INT_EN |
		     MACH64_CRTC_BUSMASTER_EOL_INT);
	spin_unlock_irqrestore(&mdev->hw_lock, flags);
}

static irqreturn_t mach64_irq_handler(int irq, void *arg)
{
	struct mach64_device *mdev = arg;
	u32 status;

	spin_lock(&mdev->hw_lock);
	status = MACH64_READ(MACH64_CRTC_INT_CNTL);
	if (!(status & MACH64_CRTC_BUSMASTER_EOL_INT) ||
	    !(status & MACH64_CRTC_BUSMASTER_EOL_INT_EN)) {
		spin_unlock(&mdev->hw_lock);
		return IRQ_NONE;
	}
	MACH64_WRITE(MACH64_CRTC_INT_CNTL, (status & ~MACH64_CRTC_INT_ACKS) |
		     MACH64_CRTC_BUSMASTER_EOL_INT);
	spin_unlock(&mdev->hw_lock);

	WRITE_ONCE(mdev->eol_irq_seen, true);
	atomic64_inc(&mdev->stats.eol_irqs);
	mach64_fence_process(mdev);
	return IRQ_HANDLED;
}

/* Polls for progress in case an interrupt got lost and detects lockups */
static void mach64_fence_timer(struct timer_list *t)
{
	struct mach64_device *mdev = timer_container_of(mdev, t, fence_timer);

	mach64_fence_process(mdev);

	if (READ_ONCE(mdev->seq_retired) == READ_ONCE(mdev->seq_emitted))
		return;

	if (time_after(jiffies, mdev->last_progress + MACH64_LOCKUP_TIMEOUT))
		schedule_work(&mdev->reset_work);
	else
		mod_timer(&mdev->fence_timer, jiffies + msecs_to_jiffies(10));
}

static void mach64_reset_work(struct work_struct *work)
{
	struct mach64_device *mdev = container_of(work, struct mach64_device,
						  reset_work);

	mutex_lock(&mdev->submit_lock);
	mach64_fence_process(mdev);
	if (mdev->seq_retired != mdev->seq_emitted &&
	    time_after(jiffies, mdev->last_progress + MACH64_LOCKUP_TIMEOUT))
		mach64_engine_reset(mdev);
	mutex_unlock(&mdev->submit_lock);
}

int mach64_irq_init(struct mach64_device *mdev)
{
	struct pci_dev *pdev = to_pci_dev(mdev->drm.dev);
	u32 status;
	int ret;

	spin_lock_init(&mdev->fence_lock);
	spin_lock_init(&mdev->hw_lock);
	INIT_LIST_HEAD(&mdev->fence_list);
	init_waitqueue_head(&mdev->fence_queue);
	timer_setup(&mdev->fence_timer, mach64_fence_timer, 0);
	hrtimer_setup(&mdev->poll_timer, mach64_poll_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_HARD);
	INIT_WORK(&mdev->reset_work, mach64_reset_work);
	mdev->fence_context = dma_fence_context_alloc(1);
	mdev->seq_queued = 0;
	mdev->seq_emitted = 0;
	mdev->seq_retired = 0;

	/* Disable and clear a stale end of list interrupt */
	status = MACH64_READ(MACH64_CRTC_INT_CNTL) & ~MACH64_CRTC_INT_ACKS;
	MACH64_WRITE(MACH64_CRTC_INT_CNTL, (status &
		     ~MACH64_CRTC_BUSMASTER_EOL_INT_EN) |
		     MACH64_CRTC_BUSMASTER_EOL_INT);

	if (!pdev->irq) {
		drm_info(&mdev->drm, "no interrupt assigned, polling for fences\n");
		return 0;
	}

	ret = request_irq(pdev->irq, mach64_irq_handler, IRQF_SHARED,
			  DRIVER_NAME, mdev);
	if (ret) {
		drm_warn(&mdev->drm, "no interrupt (%d), polling for fences\n",
			 ret);
		return 0;
	}

	mdev->irq_requested = true;
	return 0;
}

void mach64_irq_fini(struct mach64_device *mdev)
{
	struct pci_dev *pdev = to_pci_dev(mdev->drm.dev);
	unsigned long flags;
	u32 status;

	spin_lock_irqsave(&mdev->hw_lock, flags);
	status = MACH64_READ(MACH64_CRTC_INT_CNTL) & ~MACH64_CRTC_INT_ACKS;
	MACH64_WRITE(MACH64_CRTC_INT_CNTL, status &
		     ~MACH64_CRTC_BUSMASTER_EOL_INT_EN);
	spin_unlock_irqrestore(&mdev->hw_lock, flags);

	if (mdev->irq_requested)
		free_irq(pdev->irq, mdev);
	mdev->irq_requested = false;
	timer_delete_sync(&mdev->fence_timer);
	hrtimer_cancel(&mdev->poll_timer);
	cancel_work_sync(&mdev->reset_work);
}
