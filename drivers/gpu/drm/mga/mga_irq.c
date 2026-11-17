/* mga_irq.c -- IRQ handling for radeon -*- linux-c -*-
 */
/*
 * Copyright (C) The Weather Channel, Inc.  2002.  All Rights Reserved.
 * Copyright 2026 René Rebe <rene@exactco.de>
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
 * PRECISION INSIGHT AND/OR ITS SUPPLIERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 *
 * Authors:
 *    Keith Whitwell <keith@tungstengraphics.com>
 *    Eric Anholt <anholt@FreeBSD.org>
 */

#include <linux/interrupt.h>
#include <linux/slab.h>

#include "mga_drv.h"

/* ================================================================
 * Fences
 */

static const char *mga_fence_get_driver_name(struct dma_fence *fence)
{
	return "mga";
}

static const char *mga_fence_get_timeline_name(struct dma_fence *fence)
{
	return "mga-dma";
}

static const struct dma_fence_ops mga_fence_ops = {
	.get_driver_name = mga_fence_get_driver_name,
	.get_timeline_name = mga_fence_get_timeline_name,
};

bool mga_seq_retired(struct mga_device *mdev, u64 seqno)
{
	return seqno <= READ_ONCE(mdev->seq_retired);
}

#define MGA_IDLE_POLL_NS	(20 * NSEC_PER_USEC)
/* the storm family polls the marker in video memory, an uncached read */
#define MGA_STORM_POLL_NS	(250 * NSEC_PER_USEC)

static ktime_t mga_idle_poll(struct mga_device *mdev)
{
	return ns_to_ktime(mga_is_storm(mdev) ? MGA_STORM_POLL_NS : MGA_IDLE_POLL_NS);
}

/* Retire batches up to the DWGSYNC tag, true while drawing still runs */
static bool __mga_fence_process(struct mga_device *mdev)
{
	struct mga_fence *f, *tmp;
	unsigned long flags;
	bool poll = false;
	LIST_HEAD(done);
	u64 outstanding;
	u32 tag, delta;

	spin_lock_irqsave(&mdev->fence_lock, flags);

	outstanding = mdev->seq_emitted - mdev->seq_retired;
	if (mga_is_storm(mdev)) {
		u64 marked;

		/* Batches are done up to the marker, all of them once the
		 * engine went idle behind the last one written
		 */
		mga_softrap_ack(mdev);
		delta = 0;
		if (outstanding && mga_is_idle(mdev))
			delta = outstanding;
		else if (outstanding && mga_storm_marker_retire(mdev, &marked))
			delta = marked - mdev->seq_retired;
	} else {
		tag = MGA_SYNC_TAG_SEQ(MGA_READ(MGA_DWGSYNC)) & MGA_SYNC_SEQ_MASK;
		delta = (tag - (u32)mdev->seq_retired) & MGA_SYNC_SEQ_MASK;
	}
	if (delta && delta <= outstanding) {
		/* The tag passes with the DMA, drawing may still be running */
		if (mdev->seq_retired + delta == mdev->seq_emitted &&
		    !mga_is_idle(mdev))
			delta--;
		if (delta) {
			WRITE_ONCE(mdev->seq_retired, mdev->seq_retired + delta);
			mdev->last_progress = jiffies;
		}
	}
	mga_dma_start_pending(mdev);
	if (mdev->seq_retired == mdev->seq_queued && !mdev->starved_since)
		mdev->starved_since = ktime_get();
	/* The soft trap interrupt can arrive before the tag, keep looking,
	 * the storm list starts queued batches once the DMA ended.  Batches
	 * with a soft trap are polled from its interrupt on, for the engine
	 * to go idle.
	 */
	poll = mdev->seq_retired != mdev->seq_queued &&
	       (mga_is_storm(mdev) || mdev->pio || mdev->dma_ended);

	list_for_each_entry_safe(f, tmp, &mdev->fence_list, node) {
		if (f->base.seqno > mdev->seq_retired)
			break;
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}

	spin_unlock_irqrestore(&mdev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&mdev->fence_queue);
	return poll;
}

/* Completion without interrupt: poll until the queued batches retired */
void mga_fence_poll_arm(struct mga_device *mdev)
{
	if (!hrtimer_is_queued(&mdev->idle_timer))
		hrtimer_start(&mdev->idle_timer, mga_idle_poll(mdev),
			      HRTIMER_MODE_REL_HARD);
}

void mga_fence_process(struct mga_device *mdev)
{
	if (__mga_fence_process(mdev) && !hrtimer_is_queued(&mdev->idle_timer))
		hrtimer_start(&mdev->idle_timer, mga_idle_poll(mdev),
			      HRTIMER_MODE_REL_HARD);
}

/* Re-armed by hrtimer_start, the interrupt may have queued it meanwhile */
static enum hrtimer_restart mga_idle_timer(struct hrtimer *t)
{
	if (__mga_fence_process(container_of(t, struct mga_device, idle_timer)))
		hrtimer_start(t, mga_idle_poll(container_of(t, struct mga_device, idle_timer)),
			      HRTIMER_MODE_REL_HARD);
	return HRTIMER_NORESTART;
}

void mga_fence_fail_all(struct mga_device *mdev)
{
	struct mga_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&mdev->fence_lock, flags);
	WRITE_ONCE(mdev->seq_retired, mdev->seq_emitted);
	list_for_each_entry_safe(f, tmp, &mdev->fence_list, node) {
		dma_fence_set_error(&f->base, -EIO);
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}
	spin_unlock_irqrestore(&mdev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&mdev->fence_queue);
}

struct dma_fence *mga_fence_create(struct mga_device *mdev, u64 seqno)
{
	struct mga_fence *f;
	unsigned long flags;

	f = kzalloc_obj(*f);
	if (!f)
		return NULL;

	dma_fence_init(&f->base, &mga_fence_ops, &mdev->fence_lock,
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
 * Retirement is driven by the interrupt and the idle and fallback timers;
 * processing inside the wait condition would wake the waiter itself.
 */
int mga_seq_wait(struct mga_device *mdev, u64 seqno)
{
	long ret;

	mga_fence_process(mdev);
	if (mga_seq_retired(mdev, seqno))
		return 0;

	ret = wait_event_timeout(mdev->fence_queue, mga_seq_retired(mdev, seqno),
				 MGA_LOCKUP_TIMEOUT);
	return ret ? 0 : -ETIMEDOUT;
}

/* ================================================================
 * Interrupts
 */

/* Acknowledge a soft trap and continue the primary DMA behind it */
bool mga_softrap_ack(struct mga_device *mdev)
{
	unsigned long flags;
	bool pending;

	spin_lock_irqsave(&mdev->hw_lock, flags);
	pending = MGA_READ(MGA_STATUS) & MGA_SOFTRAPEN;
	if (pending) {
		const u32 prim_start = MGA_READ(MGA_PRIMADDRESS);
		const u32 prim_end = MGA_READ(MGA_PRIMEND);

		MGA_WRITE(MGA_ICLEAR, MGA_SOFTRAPICLR);

		if ((prim_start & ~0x03) != (prim_end & ~0x03))
			MGA_WRITE(MGA_PRIMEND, prim_end);
	}
	spin_unlock_irqrestore(&mdev->hw_lock, flags);

	return pending;
}

static void mga_dma_ended(struct mga_device *mdev)
{
	unsigned long flags;

	spin_lock_irqsave(&mdev->fence_lock, flags);
	mdev->dma_ended = true;
	spin_unlock_irqrestore(&mdev->fence_lock, flags);
}

static irqreturn_t mga_irq_handler(int irq, void *arg)
{
	struct mga_device *mdev = arg;

	if (!mga_softrap_ack(mdev))
		return IRQ_NONE;

	mga_dma_ended(mdev);
	mga_fence_process(mdev);
	return IRQ_HANDLED;
}

/* Polls for progress in case an interrupt got lost and detects lockups */
static void mga_fence_timer(struct timer_list *t)
{
	struct mga_device *mdev = timer_container_of(mdev, t, fence_timer);

	if (mga_softrap_ack(mdev))
		mga_dma_ended(mdev);
	mga_fence_process(mdev);

	if (READ_ONCE(mdev->seq_retired) == READ_ONCE(mdev->seq_emitted))
		return;

	/* A long batch (full screen fills) still moves through its primary list */
	if (time_after(jiffies, mdev->last_progress + MGA_LOCKUP_TIMEOUT) && !mdev->pio) {
		const u32 addr = MGA_READ(MGA_PRIMADDRESS) & ~3u;

		if (addr != mdev->progress_addr) {
			mdev->progress_addr = addr;
			mdev->last_progress = jiffies;
		}
	}

	if (time_after(jiffies, mdev->last_progress + MGA_LOCKUP_TIMEOUT))
		schedule_work(&mdev->reset_work);
	else
		mod_timer(&mdev->fence_timer, jiffies + msecs_to_jiffies(10));
}

static void mga_reset_work(struct work_struct *work)
{
	struct mga_device *mdev = container_of(work, struct mga_device,
					       reset_work);

	mutex_lock(&mdev->submit_lock);
	mga_fence_process(mdev);
	if (mdev->seq_retired != mdev->seq_emitted &&
	    time_after(jiffies, mdev->last_progress + MGA_LOCKUP_TIMEOUT))
		mga_engine_reset(mdev);
	mutex_unlock(&mdev->submit_lock);
}

int mga_irq_init(struct mga_device *mdev)
{
	struct pci_dev *pdev = to_pci_dev(mdev->drm.dev);
	int ret;

	spin_lock_init(&mdev->fence_lock);
	spin_lock_init(&mdev->hw_lock);
	INIT_LIST_HEAD(&mdev->fence_list);
	init_waitqueue_head(&mdev->fence_queue);
	timer_setup(&mdev->fence_timer, mga_fence_timer, 0);
	hrtimer_setup(&mdev->idle_timer, mga_idle_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_HARD);
	INIT_WORK(&mdev->reset_work, mga_reset_work);
	mdev->fence_context = dma_fence_context_alloc(1);
	mdev->seq_queued = 0;
	mdev->seq_emitted = 0;
	mdev->seq_retired = 0;
	ret = mga_queue_init(mdev);
	if (ret)
		return ret;

	/* Disable all interrupts and clear stale ones */
	MGA_WRITE(MGA_IEN, 0);
	MGA_WRITE(MGA_ICLEAR, ~0);

	ret = request_irq(pdev->irq, mga_irq_handler, IRQF_SHARED,
			  DRIVER_NAME, mdev);
	if (ret) {
		drm_warn(&mdev->drm, "no interrupt (%d), polling for fences\n",
			 ret);
		return 0;
	}

	mdev->irq_requested = true;
	MGA_WRITE(MGA_IEN, MGA_SOFTRAPIEN);
	return 0;
}

void mga_irq_fini(struct mga_device *mdev)
{
	struct pci_dev *pdev = to_pci_dev(mdev->drm.dev);

	mga_queue_fini(mdev);
	MGA_WRITE(MGA_IEN, 0);
	if (mdev->irq_requested)
		free_irq(pdev->irq, mdev);
	mdev->irq_requested = false;
	/* The idle poll and the reset re-arm the fence timer, which queues the
	 * reset: shut the timer down for good first, then flush the others
	 */
	timer_shutdown_sync(&mdev->fence_timer);
	cancel_work_sync(&mdev->reset_work);
	hrtimer_cancel(&mdev->idle_timer);
}
