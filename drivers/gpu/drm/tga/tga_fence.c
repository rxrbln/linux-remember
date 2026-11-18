// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Submission fences of the DEC TGA / TGA2 render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The engine executes the register stream in order and has no interrupt
 * the driver uses, so a fence is done once the engine is idle (command
 * status 0, as the vendor waits for it) after its submission was fully
 * written: confirmed idle, every fence emitted before is complete.  Waits
 * spin first, a sleep lasts a whole tick on the periodic tick targets.
 */

#include <linux/delay.h>
#include <linux/slab.h>

#include <drm/drm_drv.h>
#include <drm/drm_print.h>

#include "tga_drv.h"

#define TGA_FENCE_SPIN_US		5000
#define TGA_FENCE_LOCKUP_US		1000000

struct tga_fence {
	struct dma_fence base;
	struct tga_device *tdev;
	struct list_head node;		/* tdev->fence_pending */
};

static struct tga_fence *to_tga_fence(struct dma_fence *f)
{
	return container_of(f, struct tga_fence, base);
}

/* Advances the completed seqno; never signals, may run under the fence lock */
static void tga_fence_update(struct tga_device *tdev)
{
	u64 emitted = atomic64_read_acquire(&tdev->fence_emitted);
	u64 done = atomic64_read(&tdev->fence_done);
	int idx;

	if (done >= emitted)
		return;
	if (READ_ONCE(tdev->dead) || !drm_dev_enter(&tdev->drm, &idx)) {
		atomic64_set(&tdev->fence_done, emitted);
		return;
	}
	if (!tga_read(tdev, TGA_CMD_STAT)) {
		while (done < emitted &&
		       !atomic64_try_cmpxchg(&tdev->fence_done, &done, emitted))
			;
	}
	drm_dev_exit(idx);
}

/* Signals the pending fences that completed */
void tga_fence_process(struct tga_device *tdev)
{
	struct tga_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done_list);
	u64 done;

	tga_fence_update(tdev);
	done = atomic64_read(&tdev->fence_done);

	spin_lock_irqsave(&tdev->fence_lock, flags);
	list_for_each_entry_safe(f, tmp, &tdev->fence_pending, node) {
		if (f->base.seqno > done)
			break;
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done_list);
	}
	spin_unlock_irqrestore(&tdev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &done_list, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}
}

static void tga_fence_worker(struct work_struct *work)
{
	struct tga_device *tdev = container_of(to_delayed_work(work),
					       struct tga_device, fence_work);

	tga_fence_process(tdev);
	if (!list_empty_careful(&tdev->fence_pending))
		schedule_delayed_work(&tdev->fence_work, 1);
}

static const char *tga_fence_driver_name(struct dma_fence *f)
{
	return "tga";
}

static const char *tga_fence_timeline_name(struct dma_fence *f)
{
	return "engine";
}

static bool tga_fence_signaled(struct dma_fence *f)
{
	struct tga_device *tdev = to_tga_fence(f)->tdev;

	tga_fence_update(tdev);
	return f->seqno <= atomic64_read(&tdev->fence_done);
}

/* Callbacks need a signaler: poll every tick until the list drains */
static bool tga_fence_enable_signaling(struct dma_fence *f)
{
	struct tga_device *tdev = to_tga_fence(f)->tdev;

	schedule_delayed_work(&tdev->fence_work, 1);
	return true;
}

static void tga_fence_lockup(struct tga_device *tdev)
{
	drm_err(&tdev->drm, "engine lockup (command status 0x%08x)\n",
		tga_read(tdev, TGA_CMD_STAT));
	WRITE_ONCE(tdev->dead, true);
}

static signed long tga_fence_wait(struct dma_fence *f, bool intr,
				  signed long timeout)
{
	struct tga_device *tdev = to_tga_fence(f)->tdev;
	const ktime_t start = ktime_get();
	unsigned long deadline = jiffies + timeout;
	s64 busy_us;

	for (;;) {
		tga_fence_process(tdev);
		if (dma_fence_is_signaled(f))
			break;

		busy_us = ktime_us_delta(ktime_get(), start);
		if (busy_us < TGA_FENCE_SPIN_US) {
			udelay(1);
			continue;
		}
		if (busy_us > TGA_FENCE_LOCKUP_US) {
			tga_fence_lockup(tdev);
			continue;
		}
		if (timeout != MAX_SCHEDULE_TIMEOUT &&
		    time_after_eq(jiffies, deadline))
			return 0;
		if (intr && signal_pending(current))
			return -ERESTARTSYS;
		usleep_range(100, 200);
	}
	if (timeout == MAX_SCHEDULE_TIMEOUT)
		return timeout;
	return max_t(signed long, deadline - jiffies, 1);
}

static const struct dma_fence_ops tga_fence_ops = {
	.get_driver_name = tga_fence_driver_name,
	.get_timeline_name = tga_fence_timeline_name,
	.enable_signaling = tga_fence_enable_signaling,
	.signaled = tga_fence_signaled,
	.wait = tga_fence_wait,
};

void tga_fence_init(struct tga_device *tdev)
{
	spin_lock_init(&tdev->fence_lock);
	INIT_LIST_HEAD(&tdev->fence_pending);
	INIT_DELAYED_WORK(&tdev->fence_work, tga_fence_worker);
	tdev->fence_context = dma_fence_context_alloc(1);
	atomic64_set(&tdev->fence_emitted, 0);
	atomic64_set(&tdev->fence_done, 0);
}

/* Unplugged: nothing runs any more, signal everything */
void tga_fence_fini(struct tga_device *tdev)
{
	cancel_delayed_work_sync(&tdev->fence_work);
	atomic64_set(&tdev->fence_done, atomic64_read(&tdev->fence_emitted));
	tga_fence_process(tdev);
}

/*
 * The fence of a submission whose words are all written, called with
 * submit_lock held.  Returns a reference for the caller.
 */
struct dma_fence *tga_fence_emit(struct tga_device *tdev)
{
	struct tga_fence *f = kzalloc_obj(*f);
	unsigned long flags;
	u64 seqno;

	if (!f)
		return NULL;
	f->tdev = tdev;
	seqno = atomic64_read(&tdev->fence_emitted) + 1;
	dma_fence_init(&f->base, &tga_fence_ops, &tdev->fence_lock,
		       tdev->fence_context, seqno);

	/* the pending list holds its own reference until signalled */
	dma_fence_get(&f->base);
	spin_lock_irqsave(&tdev->fence_lock, flags);
	list_add_tail(&f->node, &tdev->fence_pending);
	spin_unlock_irqrestore(&tdev->fence_lock, flags);

	atomic64_set_release(&tdev->fence_emitted, seqno);
	return &f->base;
}

/*
 * Before CPU access to video memory: the submissions done and the engine
 * idle in hardware, which also covers what the display driver wrote to the
 * engine itself while owning it (XAA, not fenced).
 */
int tga_cpu_access_wait(struct tga_device *tdev, bool intr)
{
	int ret;

	/* client stores through write combined mappings land first */
	wmb();
	ret = tga_fence_wait_idle(tdev, intr);
	if (!ret)
		ret = tga_wait_idle(tdev);
	return ret;
}

/* Everything emitted so far completed */
int tga_fence_wait_idle(struct tga_device *tdev, bool intr)
{
	u64 emitted = atomic64_read(&tdev->fence_emitted);
	struct dma_fence *last = NULL;
	struct tga_fence *f;
	unsigned long flags;
	long ret;

	spin_lock_irqsave(&tdev->fence_lock, flags);
	list_for_each_entry(f, &tdev->fence_pending, node)
		if (f->base.seqno == emitted)
			last = dma_fence_get(&f->base);
	spin_unlock_irqrestore(&tdev->fence_lock, flags);

	if (!last)
		return READ_ONCE(tdev->dead) ? -EIO : 0;
	ret = dma_fence_wait(last, intr);
	dma_fence_put(last);
	if (ret)
		return ret;
	return READ_ONCE(tdev->dead) ? -EIO : 0;
}
