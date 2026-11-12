// SPDX-License-Identifier: GPL-2.0
/*
 * Display flips of the SiS 310 family render driver, the vendor DirectDraw
 * HAL's queue flip (docs/sis315/D3D-NOTES.md "Display flip"): the CPU
 * programs up to eight display start slots (MMIO 0x8540) and CR54 / CR55
 * behind an engine idle and retrace sync, the command queue then selects
 * a slot with the 2D register 0x825c behind the rendering.
 *
 * No flip status register and no vertical blank interrupt are known: a
 * vsync flip counts as shown at the end of the first vertical blank after
 * the engine executed it, from the CRT1 scan line at that time, or one
 * retrace period later (measured during the slot setup's retrace sync)
 * when the scan line does not match the CRTC timing, like the vendor's
 * time based GetFlipStatus.  The image a flip moves away from stays
 * pinned and refuses writes until then, writes queued behind a flip
 * without vsync go at once; flipped images stay pinned while they may be
 * on display.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/hrtimer.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <drm/drm_managed.h>

#include "sis315_submit.h"
#include "sis315_flip.h"

#define SIS315_RETRACE_TIMEOUT_NS	(100 * NSEC_PER_MSEC)
#define SIS315_FRAME_MIN_NS		(5 * NSEC_PER_MSEC)
#define SIS315_FRAME_MAX_NS		(60 * NSEC_PER_MSEC)
#define SIS315_FLIP_UNKNOWN_NS		(50 * NSEC_PER_MSEC)
#define SIS315_SLEEP_SLACK_NS		(20 * NSEC_PER_USEC)

/* One flip in queue order; the first entry is the image shown before */
struct sis315_flip_entry {
	struct list_head node;
	struct sis315_bo *bo;		/* reference, NULL: not a known bo */
	bool pinned;
	u32 addr;
	u32 wait_ns;			/* after execution until surely shown */
	struct dma_fence *fence;	/* NULL for the first entry */
	struct dma_fence_cb cb;
	bool executed;
	u64 done_ns;			/* fence signal time */
	void __iomem *mmio;		/* scan line at the signal, NULL: wait_ns */
	struct sis315_vtiming vt;
	u32 frame_ns;
};

struct sis315_flip {
	struct sis315_device *sdev;

	/* submit_lock */
	struct sis315_flip_slots slots;
	bool on;			/* queue flip programmed by us */
	bool display_off;
	u8 cr54, cr55, cr56;		/* as found before the first setup */
	u8 cr55_set;
	u32 frame_ns;			/* retrace period, 0 unknown */
	struct sis315_vtiming vt;
	bool scan_ok;			/* scan line matches vt */
	bool scan_logged;
	struct drm_file *owner;

	spinlock_t lock;		/* list, release */
	struct list_head list;
	struct list_head release;
	struct work_struct release_work;
};

/* ================================================================
 * Retrace and CRTC state (CRT1)
 */

static bool sis315_retrace_wait(struct sis315_device *sdev, bool in, u64 *t)
{
	u64 start = ktime_get_ns(), now;

	for (;;) {
		bool r = ioread8(sdev->relio + SIS315_RELIO_INPSTAT) &
			 SIS315_INPSTAT_VRETRACE;

		now = ktime_get_ns();
		if (r == in) {
			*t = now;
			return true;
		}
		if (now - start > SIS315_RETRACE_TIMEOUT_NS)
			return false;
		cpu_relax();
	}
}

/* CRTC on and no DPMS standby / suspend (sisfb sisfballowretracecrt1) */
static bool sis315_crt1_scanning(struct sis315_device *sdev)
{
	u8 lock = sis315_unlock(sdev);
	bool on = (sis315_cr_read(sdev, 0x17) & 0x80) &&
		  !(sis315_sr_read(sdev, 0x1f) & 0xc0);

	sis315_relock(sdev, lock);
	return on;
}

/* CRT1 scan line (sisdx32 sub_baa0f160): 0x8514 = 0, read, until two
 * reads agree or differ by one; ~0 when they never do
 */
static u32 sis315_crt1_line(void __iomem *mmio)
{
	u32 a, b;
	int i;

	for (i = 0; i < 8; i++) {
		writel(0, mmio + SIS315_CRT1_COUNTER);
		a = SIS315_CRT1_LINE(readl(mmio + SIS315_CRT1_COUNTER));
		writel(0, mmio + SIS315_CRT1_COUNTER);
		b = SIS315_CRT1_LINE(readl(mmio + SIS315_CRT1_COUNTER));
		if (b == a || b - a == 1)
			return b;
	}
	return ~0u;
}

static void sis315_crt1_vtiming(struct sis315_device *sdev,
				struct sis315_vtiming *t)
{
	u8 lock = sis315_unlock(sdev);

	sis315_vtiming_decode(t, sis315_cr_read(sdev, 0x06),
			      sis315_cr_read(sdev, 0x07),
			      sis315_cr_read(sdev, 0x10),
			      sis315_cr_read(sdev, 0x12),
			      sis315_sr_read(sdev, 0x0a));
	sis315_relock(sdev, lock);
}

/*
 * The vendor's sync before CR55 changes (sub_baa6fff0, FlipToGDISurface):
 * while in retrace, four times until a retrace and through it.  Returns
 * the measured retrace period, 0 when unknown; checks the scan line at
 * the last retrace start against the CRTC timing.
 */
static u32 sis315_flip_retrace_sync(struct sis315_flip *fl)
{
	struct sis315_device *sdev = fl->sdev;
	u64 edge[4], t, period;
	u32 line = ~0u;
	int i;

	fl->display_off = !sis315_crt1_scanning(sdev);
	if (fl->display_off || !sis315_retrace_wait(sdev, false, &t))
		return 0;
	for (i = 0; i < 4; i++) {
		if (!sis315_retrace_wait(sdev, true, &edge[i]))
			return 0;
		if (i == 3)
			line = sis315_crt1_line(sdev->mmio);
		if (!sis315_retrace_wait(sdev, false, &t))
			return 0;
	}
	period = div_u64(edge[3] - edge[0], 3);
	if (period < SIS315_FRAME_MIN_NS || period > SIS315_FRAME_MAX_NS)
		return 0;

	sis315_crt1_vtiming(sdev, &fl->vt);
	fl->scan_ok = sis315_vtiming_check(&fl->vt, line);
	if (!fl->scan_logged) {
		drm_info(&sdev->drm, "flip timing: %u lines, display %u, retrace %u, scan line %u at the retrace: %s\n",
			 fl->vt.total, fl->vt.display, fl->vt.sync_start, line,
			 fl->scan_ok ? "flips shown after the next blank" :
				       "flips shown one period after execution");
		fl->scan_logged = true;
	}
	return period;
}

/* CRTC start address, bytes (xf86-video-sis SISSetStartAddressCRT1) */
static u32 sis315_crtc_start(struct sis315_device *sdev)
{
	u8 lock = sis315_unlock(sdev);
	u32 a = sis315_cr_read(sdev, 0x0d) | sis315_cr_read(sdev, 0x0c) << 8 |
		sis315_sr_read(sdev, 0x0d) << 16 |
		(sis315_sr_read(sdev, 0x37) & 0x01) << 24;

	sis315_relock(sdev, lock);
	return a << 2;
}

static void sis315_cr_mask(struct sis315_device *sdev, u8 index, u8 mask, u8 val)
{
	sis315_cr_write(sdev, index,
			(sis315_cr_read(sdev, index) & ~mask) | (val & mask));
}

/* ================================================================
 * Flip list
 */

static bool sis315_flip_shown(const struct sis315_flip_entry *e, u64 now)
{
	if (!e->fence)
		return true;
	if (!READ_ONCE(e->executed))
		return false;
	smp_rmb();
	return now >= e->done_ns + e->wait_ns;
}

static void sis315_flip_signaled(struct dma_fence *fence, struct dma_fence_cb *cb)
{
	struct sis315_flip_entry *e = container_of(cb, struct sis315_flip_entry, cb);
	u64 ns;

	e->done_ns = ktime_get_ns();
	if (e->mmio && !fence->error) {
		ns = sis315_flip_vblank_ns(&e->vt, e->frame_ns,
					   sis315_crt1_line(e->mmio));
		if (ns < e->wait_ns)
			e->wait_ns = ns;
	}
	smp_wmb();
	WRITE_ONCE(e->executed, true);
}

static struct sis315_flip_entry *sis315_flip_entry_alloc(void)
{
	struct sis315_flip_entry *e = kzalloc_obj(*e);

	if (e)
		INIT_LIST_HEAD(&e->cb.node);
	return e;
}

/* Unpins outside the submission's reservation locks */
static void sis315_flip_release_work(struct work_struct *work)
{
	struct sis315_flip *fl = container_of(work, struct sis315_flip, release_work);
	struct sis315_flip_entry *e, *tmp;
	LIST_HEAD(done);

	spin_lock(&fl->lock);
	list_splice_init(&fl->release, &done);
	spin_unlock(&fl->lock);

	list_for_each_entry_safe(e, tmp, &done, node) {
		if (e->fence) {
			dma_fence_remove_callback(e->fence, &e->cb);
			dma_fence_put(e->fence);
		}
		if (e->bo) {
			if (e->pinned) {
				ttm_bo_reserve(&e->bo->tbo, false, false, NULL);
				ttm_bo_unpin(&e->bo->tbo);
				ttm_bo_unreserve(&e->bo->tbo);
			}
			drm_gem_object_put(&e->bo->tbo.base);
		}
		kfree(e);
	}
}

/* lock held */
static void sis315_flip_drop(struct sis315_flip *fl, struct sis315_flip_entry *e)
{
	list_move_tail(&e->node, &fl->release);
	schedule_work(&fl->release_work);
}

/* An image left the display once a later flip is shown, lock held */
static void sis315_flip_prune(struct sis315_flip *fl, u64 now)
{
	struct sis315_flip_entry *first, *second;

	while (!list_empty(&fl->list) && !list_is_singular(&fl->list)) {
		first = list_first_entry(&fl->list, struct sis315_flip_entry, node);
		second = list_next_entry(first, node);
		if (!sis315_flip_shown(second, now))
			break;
		sis315_flip_drop(fl, first);
	}
}

/* The flip after bo's last one when that moved the display away from bo */
static struct sis315_flip_entry *sis315_flip_leaving(struct sis315_flip *fl,
						     struct sis315_bo *bo)
{
	struct sis315_flip_entry *e, *last = NULL;

	list_for_each_entry(e, &fl->list, node)
		if (e->bo == bo)
			last = e;
	if (!last || list_is_last(&last->node, &fl->list))
		return NULL;
	return list_next_entry(last, node);
}

/* All images off the display bookkeeping, submit_lock held */
static void sis315_flip_forget(struct sis315_flip *fl)
{
	struct sis315_flip_entry *e, *tmp;

	spin_lock(&fl->lock);
	list_for_each_entry_safe(e, tmp, &fl->list, node)
		sis315_flip_drop(fl, e);
	spin_unlock(&fl->lock);
	sis315_flip_slots_init(&fl->slots);
	fl->on = false;
}

static int sis315_sleep_until(u64 until)
{
	ktime_t t = ns_to_ktime(until);

	while (ktime_get_ns() < until) {
		set_current_state(TASK_INTERRUPTIBLE);
		if (signal_pending(current)) {
			__set_current_state(TASK_RUNNING);
			return -ERESTARTSYS;
		}
		schedule_hrtimeout_range(&t, SIS315_SLEEP_SLACK_NS, HRTIMER_MODE_ABS);
	}
	return 0;
}

/*
 * Waits until no flip moving the display away from bo is pending.  Writes
 * queued behind a flip without vsync need no wait: the queue executes the
 * flip first.
 */
static int __sis315_flip_wait_write(struct sis315_device *sdev,
				    struct sis315_bo *bo, bool nowait, bool queued)
{
	struct sis315_flip *fl = sdev->flip;
	struct sis315_flip_entry *next;
	struct dma_fence *fence;
	u64 until = 0;
	int ret;

	if (!fl || list_empty_careful(&fl->list))
		return 0;

	for (;;) {
		fence = NULL;
		spin_lock(&fl->lock);
		sis315_flip_prune(fl, ktime_get_ns());
		next = sis315_flip_leaving(fl, bo);
		if (next && queued && !next->wait_ns)
			next = NULL;
		if (next && READ_ONCE(next->executed)) {
			smp_rmb();
			until = next->done_ns + next->wait_ns;
		} else if (next) {
			fence = dma_fence_get(next->fence);
		}
		spin_unlock(&fl->lock);

		if (!next)
			return 0;
		if (nowait) {
			dma_fence_put(fence);
			return -EBUSY;
		}
		if (fence) {
			ret = dma_fence_wait(fence, true);
			dma_fence_put(fence);
		} else {
			ret = sis315_sleep_until(until);
		}
		if (ret)
			return ret;
	}
}

/* CPU writes */
int sis315_flip_wait_write(struct sis315_device *sdev, struct sis315_bo *bo,
			   bool nowait)
{
	return __sis315_flip_wait_write(sdev, bo, nowait, false);
}

int sis315_flip_wait_writes(struct sis315_device *sdev, struct sis315_submit *s)
{
	u32 i;
	int ret;

	for (i = 0; i < s->nr_bos; i++) {
		if (!(s->bos[i].flags & SIS315_SUBMIT_BO_WRITE))
			continue;
		ret = __sis315_flip_wait_write(sdev, s->bos[i].bo, false, true);
		if (ret)
			return ret;
	}
	return 0;
}

/* ================================================================
 * Queue flip setup and restore, submit_lock held
 */

/* Slot setup of sisdx32 sub_baa6fff0, CRT1, one display, no stereo */
static int sis315_flip_setup(struct sis315_flip *fl, u32 addr, int *pslot)
{
	struct sis315_device *sdev = fl->sdev;
	u32 period;
	u8 lock, v;
	int ret, slot;

	ret = sis315_wait_idle_locked(sdev);
	if (ret)
		return ret;
	period = sis315_flip_retrace_sync(fl);
	if (period)
		fl->frame_ns = period;

	lock = sis315_unlock(sdev);
	if (!fl->on) {
		fl->cr54 = sis315_cr_read(sdev, SIS315_CR_FLIP_MODE);
		fl->cr55 = sis315_cr_read(sdev, SIS315_CR_QUEUE_FLIP);
		fl->cr56 = sis315_cr_read(sdev, SIS315_CR_FLIP_DUAL);
	}
	sis315_cr_mask(sdev, SIS315_CR_QUEUE_FLIP, SIS315_CR55_CRT1_OFF, 0);
	sis315_cr_mask(sdev, SIS315_CR_FLIP_MODE, SIS315_CR54_CRT1,
		       sis315_flip_cr54(&fl->slots));
	v = sis315_flip_cr55(&fl->slots);
	sis315_cr_mask(sdev, SIS315_CR_QUEUE_FLIP, SIS315_CR55_CRT1_MASK, v);
	sis315_cr_mask(sdev, SIS315_CR_FLIP_DUAL, SIS315_CR56_DUAL, 0);
	slot = sis315_flip_slots_add(&fl->slots, addr);
	SIS315_WRITE(SIS315_FLIP_SLOT_REG(slot), addr >> 2);
	sis315_relock(sdev, lock);

	fl->on = true;
	fl->cr55_set = v;
	*pslot = slot;
	drm_dbg_driver(&sdev->drm, "flip slot %d = 0x%x, CR54 %u, CR55 0x%02x, frame %u us%s\n",
		       slot, addr, sis315_flip_cr54(&fl->slots), v,
		       fl->frame_ns / 1000, fl->display_off ? ", display off" : "");
	return 0;
}

static bool sis315_flip_cr55_ours(struct sis315_flip *fl)
{
	struct sis315_device *sdev = fl->sdev;
	u8 lock = sis315_unlock(sdev);
	u8 cr55 = sis315_cr_read(sdev, SIS315_CR_QUEUE_FLIP);

	sis315_relock(sdev, lock);
	return (cr55 & SIS315_CR55_CRT1_MASK) == fl->cr55_set;
}

/* Back to the CRTC start address, FlipToGDISurface sub_baa6fe20 order */
int sis315_flip_restore_locked(struct sis315_device *sdev)
{
	struct sis315_flip *fl = sdev->flip;
	u8 lock;

	if (!fl)
		return 0;
	if (fl->on && sis315_flip_cr55_ours(fl)) {
		/* the X server's own queue writes may follow the kernel's */
		if (!sdev->engine_owner)
			sis315_wait_idle_locked(sdev);
		sis315_flip_retrace_sync(fl);
		lock = sis315_unlock(sdev);
		sis315_cr_mask(sdev, SIS315_CR_QUEUE_FLIP, SIS315_CR55_CRT1_MASK,
			       fl->cr55);
		sis315_cr_mask(sdev, SIS315_CR_FLIP_MODE, SIS315_CR54_CRT1, fl->cr54);
		sis315_cr_mask(sdev, SIS315_CR_FLIP_DUAL, SIS315_CR56_DUAL, fl->cr56);
		sis315_relock(sdev, lock);
		drm_dbg_driver(&sdev->drm, "flips off, CRTC start address shown\n");
	}
	sis315_flip_forget(fl);
	fl->owner = NULL;
	return 0;
}

/* ================================================================
 * Submission hooks
 */

int sis315_flip_prepare(struct sis315_device *sdev, struct sis315_flip_req *req,
			u32 *val)
{
	struct sis315_flip *fl = sdev->flip;
	struct sis315_flip_entry *e, *first = NULL, *last;
	bool novsync = req->flags & SIS315_FLIP_NOVSYNC;
	int slot, ret;
	u32 start;

	if (!fl) {
		drm_dbg_driver(&sdev->drm, "submit rejected: no flips on this chip\n");
		return -EINVAL;
	}
	/* a mode set reprogrammed the queue flip behind our back */
	if (fl->on && !sis315_flip_cr55_ours(fl)) {
		drm_dbg_driver(&sdev->drm, "CR55 changed, queue flip set up again\n");
		sis315_flip_forget(fl);
	}

	e = sis315_flip_entry_alloc();
	if (!e)
		return -ENOMEM;
	if (list_empty_careful(&fl->list)) {
		first = sis315_flip_entry_alloc();
		if (!first) {
			kfree(e);
			return -ENOMEM;
		}
		start = sis315_crtc_start(sdev);
		first->addr = start;
		if (sdev->reserve_bo && start >= sis315_bo_vram_offset(sdev->reserve_bo) &&
		    start - sis315_bo_vram_offset(sdev->reserve_bo) <
		    sdev->reserve_bo->tbo.base.size) {
			first->bo = sdev->reserve_bo;
			drm_gem_object_get(&first->bo->tbo.base);
		}
	}

	spin_lock(&fl->lock);
	if (first)
		list_add(&first->node, &fl->list);
	last = list_last_entry(&fl->list, struct sis315_flip_entry, node);
	req->shown = last->addr;
	spin_unlock(&fl->lock);

	slot = sis315_flip_slots_lookup(&fl->slots, req->addr, novsync);
	if (slot < 0) {
		ret = sis315_flip_setup(fl, req->addr, &slot);
		if (ret) {
			kfree(e);
			return ret;
		}
	}

	e->addr = req->addr;
	if (novsync || fl->display_off) {
		e->wait_ns = 0;
	} else if (fl->frame_ns) {
		e->wait_ns = fl->frame_ns + fl->frame_ns / 64 + SIS315_SLEEP_SLACK_NS;
		if (fl->scan_ok) {
			e->mmio = sdev->mmio;
			e->vt = fl->vt;
			e->frame_ns = fl->frame_ns;
		}
	} else {
		e->wait_ns = SIS315_FLIP_UNKNOWN_NS;
	}
	req->entry = e;
	*val = sis315_flip_value(slot);
	drm_dbg_driver(&sdev->drm, "flip to 0x%x, slot %d%s\n", req->addr, slot,
		       novsync ? ", no vsync" : "");
	return 0;
}

/* After the publication of the flip's submission, its bos still reserved */
void sis315_flip_commit(struct sis315_device *sdev, struct sis315_flip_req *req,
			struct dma_fence *fence, struct drm_file *file_priv)
{
	struct sis315_flip *fl = sdev->flip;
	struct sis315_flip_entry *e = req->entry;

	if (!e)
		return;
	req->entry = NULL;

	ttm_bo_pin(&req->bo->tbo);
	e->pinned = true;
	drm_gem_object_get(&req->bo->tbo.base);
	e->bo = req->bo;
	e->fence = dma_fence_get(fence);
	fl->slots.left = req->shown;
	fl->owner = file_priv;
	/* waiters find the entry with its signal time hooked up */
	if (dma_fence_add_callback(e->fence, &e->cb, sis315_flip_signaled))
		sis315_flip_signaled(e->fence, &e->cb);

	spin_lock(&fl->lock);
	list_add_tail(&e->node, &fl->list);
	spin_unlock(&fl->lock);
}

void sis315_flip_abort(struct sis315_device *sdev, struct sis315_flip_req *req)
{
	kfree(req->entry);
	req->entry = NULL;
}

/* ================================================================
 * ioctl, files, init
 */

int sis315_scanout_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct sis315_device *sdev = to_sis315_device(dev);
	struct drm_sis315_scanout *args = data;
	int ret;

	if (args->pad || args->op != SIS315_SCANOUT_RESTORE || !sdev->flip)
		return -EINVAL;
	ret = sis315_engine_wait(sdev, file_priv);
	if (ret)
		return ret;
	ret = sis315_flip_restore_locked(sdev);
	mutex_unlock(&sdev->submit_lock);
	return ret;
}

void sis315_flip_file_close(struct sis315_device *sdev, struct drm_file *file_priv)
{
	struct sis315_flip *fl = sdev->flip;

	if (!fl)
		return;
	mutex_lock(&sdev->submit_lock);
	if (fl->owner == file_priv)
		sis315_flip_restore_locked(sdev);
	mutex_unlock(&sdev->submit_lock);
}

int sis315_flip_init(struct sis315_device *sdev)
{
	struct sis315_flip *fl;

	if (!sis315_has_3d(sdev))
		return 0;
	fl = drmm_kzalloc(&sdev->drm, sizeof(*fl), GFP_KERNEL);
	if (!fl)
		return -ENOMEM;
	fl->sdev = sdev;
	sis315_flip_slots_init(&fl->slots);
	spin_lock_init(&fl->lock);
	INIT_LIST_HEAD(&fl->list);
	INIT_LIST_HEAD(&fl->release);
	INIT_WORK(&fl->release_work, sis315_flip_release_work);
	sdev->flip = fl;
	return 0;
}

/* After the restore, before the buffer objects go */
void sis315_flip_fini(struct sis315_device *sdev)
{
	if (sdev->flip)
		flush_work(&sdev->flip->release_work);
}
