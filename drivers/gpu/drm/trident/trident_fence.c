// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Submission fences of the Trident 3DImage render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The engine executes the MMIO FIFO in order and signals nothing on a 9750,
 * so a fence is done once the engine is idle after its submission was fully
 * written: confirmed idle, every fence emitted before is complete.  Waits
 * poll the status like trident_wait_status(), spinning first because a
 * sleep lasts a whole tick on the periodic tick target.
 */

#include <linux/delay.h>
#include <linux/slab.h>

#include <drm/drm_drv.h>
#include <drm/drm_print.h>

#include "trident_drv.h"
#include "trident_regs.h"

#define TRIDENT_FENCE_SPIN_US		5000
#define TRIDENT_FENCE_LOCKUP_US		1000000
#define TRIDENT_IDLE_CONFIRM		6

struct trident_fence {
	struct dma_fence base;
	struct trident_device *tdev;
	struct list_head node;		/* tdev->fence_pending */
};

static struct trident_fence *to_trident_fence(struct dma_fence *f)
{
	return container_of(f, struct trident_fence, base);
}

/* Idle as the vendor confirms it before CPU access: six reads in a row */
static bool trident_engine_idle(struct trident_device *tdev)
{
	int i;

	for (i = 0; i < TRIDENT_IDLE_CONFIRM; i++)
		if (readl(tdev->mmio + TGE_STATUS) & TGE_STATUS_BUSY_MASK)
			return false;
	return true;
}

/* Advances the completed seqno; never signals, may run under the fence lock */
static void trident_fence_update(struct trident_device *tdev)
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
	if (trident_engine_idle(tdev)) {
		while (done < emitted &&
		       !atomic64_try_cmpxchg(&tdev->fence_done, &done, emitted))
			;
	}
	drm_dev_exit(idx);
}

/* Signals the pending fences that completed */
void trident_fence_process(struct trident_device *tdev)
{
	struct trident_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done_list);
	u64 done;

	trident_fence_update(tdev);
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

static void trident_fence_worker(struct work_struct *work)
{
	struct trident_device *tdev = container_of(to_delayed_work(work),
						   struct trident_device,
						   fence_work);

	trident_fence_process(tdev);
	if (!list_empty_careful(&tdev->fence_pending))
		schedule_delayed_work(&tdev->fence_work, 1);
}

static const char *trident_fence_driver_name(struct dma_fence *f)
{
	return "trident";
}

static const char *trident_fence_timeline_name(struct dma_fence *f)
{
	return "engine";
}

static bool trident_fence_signaled(struct dma_fence *f)
{
	struct trident_device *tdev = to_trident_fence(f)->tdev;

	trident_fence_update(tdev);
	return f->seqno <= atomic64_read(&tdev->fence_done);
}

/* Callbacks need a signaler: poll every tick until the list drains */
static bool trident_fence_enable_signaling(struct dma_fence *f)
{
	struct trident_device *tdev = to_trident_fence(f)->tdev;

	schedule_delayed_work(&tdev->fence_work, 1);
	return true;
}

static void trident_fence_lockup(struct trident_device *tdev)
{
	drm_err(&tdev->drm, "engine lockup (status 0x%08x)\n",
		readl(tdev->mmio + TGE_STATUS));
	WRITE_ONCE(tdev->dead, true);
}

static signed long trident_fence_wait(struct dma_fence *f, bool intr,
				      signed long timeout)
{
	struct trident_device *tdev = to_trident_fence(f)->tdev;
	const ktime_t start = ktime_get();
	unsigned long deadline = jiffies + timeout;
	s64 busy_us;

	for (;;) {
		trident_fence_process(tdev);
		if (dma_fence_is_signaled(f))
			break;

		busy_us = ktime_us_delta(ktime_get(), start);
		if (busy_us < TRIDENT_FENCE_SPIN_US) {
			udelay(1);
			continue;
		}
		if (busy_us > TRIDENT_FENCE_LOCKUP_US) {
			trident_fence_lockup(tdev);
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

static const struct dma_fence_ops trident_fence_ops = {
	.get_driver_name = trident_fence_driver_name,
	.get_timeline_name = trident_fence_timeline_name,
	.enable_signaling = trident_fence_enable_signaling,
	.signaled = trident_fence_signaled,
	.wait = trident_fence_wait,
};

void trident_fence_init(struct trident_device *tdev)
{
	spin_lock_init(&tdev->fence_lock);
	INIT_LIST_HEAD(&tdev->fence_pending);
	INIT_DELAYED_WORK(&tdev->fence_work, trident_fence_worker);
	tdev->fence_context = dma_fence_context_alloc(1);
	atomic64_set(&tdev->fence_emitted, 0);
	atomic64_set(&tdev->fence_done, 0);
}

/* Unplugged: nothing runs any more, signal everything */
void trident_fence_fini(struct trident_device *tdev)
{
	cancel_delayed_work_sync(&tdev->fence_work);
	atomic64_set(&tdev->fence_done, atomic64_read(&tdev->fence_emitted));
	trident_fence_process(tdev);
}

/*
 * The fence of a submission whose words are all in the engine, called with
 * submit_lock held.  Returns a reference for the caller.
 */
struct dma_fence *trident_fence_emit(struct trident_device *tdev)
{
	struct trident_fence *f = kzalloc(sizeof(*f), GFP_KERNEL);
	unsigned long flags;
	u64 seqno;

	if (!f)
		return NULL;
	f->tdev = tdev;
	seqno = atomic64_read(&tdev->fence_emitted) + 1;
	dma_fence_init(&f->base, &trident_fence_ops, &tdev->fence_lock,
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
 * engine itself while owning it (XAA, not fenced).  The X server's own GL
 * driver creating and moving buffers ran into its unfinished 2D commands.
 */
int trident_cpu_access_wait(struct trident_device *tdev, bool intr)
{
	int ret;

	/* drains the write combining buffers of a client's texel writes
	 * before a move reads the memory back */
	wmb();
	ret = trident_fence_wait_idle(tdev, intr);

	if (!ret)
		ret = trident_check_mmio(tdev);
	if (!ret)
		ret = trident_wait_idle_locked(tdev);
	return ret;
}

/*
 * Everything emitted so far completed: the engine idle, as the vendor HAL
 * waits before any CPU access to video memory (0xB00C5B4F)
 */
int trident_fence_wait_idle(struct trident_device *tdev, bool intr)
{
	u64 emitted = atomic64_read(&tdev->fence_emitted);
	struct dma_fence *last = NULL;
	struct trident_fence *f;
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
