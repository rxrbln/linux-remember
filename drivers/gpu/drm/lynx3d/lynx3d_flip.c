// SPDX-License-Identifier: GPL-2.0
/*
 * Display flips of the Lynx3D render driver, the vendor DirectDraw HAL's
 * VPR0C flip (D3D-NOTES.md "Flip"): the start address in 64 bit units
 * with a pending flag (0720 bit 31, 0820 bit 20) the chip clears when it
 * latched the address at the vertical retrace (INFERRED).  The executor
 * writes it once the engine finished the image and the previous flip is
 * no longer pending, like the HAL's Flip returning WASSTILLDRAWING.
 *
 * The image a flip moves away from refuses writes until the flag cleared
 * (no wait for LYNX3D_FLIP_NOVSYNC); flipped images stay pinned while
 * they may be on display.  A flag that does not clear within 100 ms
 * (display off) lets flips count as shown until it clears again.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <drm/drm_managed.h>

#include "lynx3d_submit.h"

#define LYNX3D_FLIP_TIMEOUT	(100 * NSEC_PER_MSEC)

/* One flip in display order; the first entry is the image shown before */
struct lynx3d_flip_entry {
	struct list_head node;
	struct lynx3d_bo *bo;		/* reference, NULL: not a known bo */
	bool pinned;
	bool novsync;
	u32 addr;
};

struct lynx3d_flip {
	struct lynx3d_device *ldev;

	/* submit_lock */
	bool on;			/* VPR0C programmed by us */
	u32 saved;			/* display driver's address, 64 bit units */
	u32 written;			/* our last address */
	struct drm_file *owner;

	bool stuck;			/* pending flag did not clear */
	spinlock_t lock;		/* list, release */
	struct list_head list;
	struct list_head release;
	struct work_struct release_work;
};

/* ================================================================
 * VPR0C
 */

static bool lynx3d_flip_pending(struct lynx3d_device *ldev)
{
	return LYNX3D_READ(LYNX3D_VPR_START) & ldev->chip->flip_pending;
}

/* Waits for the pending flag to clear, bounded; 0 or -ERESTARTSYS */
static int lynx3d_flip_wait_latch(struct lynx3d_flip *fl, bool intr)
{
	struct lynx3d_device *ldev = fl->ldev;
	u64 until = ktime_get_ns() + LYNX3D_FLIP_TIMEOUT;

	while (lynx3d_flip_pending(ldev)) {
		if (READ_ONCE(fl->stuck))
			return 0;
		if (ktime_get_ns() > until) {
			drm_dbg_driver(&ldev->drm, "flip: VPR0C 0x%08x still pending, display off?\n",
				       LYNX3D_READ(LYNX3D_VPR_START));
			WRITE_ONCE(fl->stuck, true);
			return 0;
		}
		if (intr && signal_pending(current))
			return -ERESTARTSYS;
		usleep_range(200, 500);
	}
	WRITE_ONCE(fl->stuck, false);
	return 0;
}

static u32 lynx3d_flip_current(struct lynx3d_device *ldev)
{
	return LYNX3D_READ(LYNX3D_VPR_START) & ldev->chip->flip_addr_mask;
}

/* ================================================================
 * Flip list
 */

/* A later flip is written only after this one latched */
static bool lynx3d_flip_shown(struct lynx3d_flip *fl, struct lynx3d_flip_entry *e)
{
	return !list_is_last(&e->node, &fl->list) || e->novsync ||
	       READ_ONCE(fl->stuck) || !lynx3d_flip_pending(fl->ldev);
}

/* Unpins outside the submission's reservation locks */
static void lynx3d_flip_release_work(struct work_struct *work)
{
	struct lynx3d_flip *fl = container_of(work, struct lynx3d_flip, release_work);
	struct lynx3d_flip_entry *e, *tmp;
	LIST_HEAD(done);

	spin_lock(&fl->lock);
	list_splice_init(&fl->release, &done);
	spin_unlock(&fl->lock);

	list_for_each_entry_safe(e, tmp, &done, node) {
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
static void lynx3d_flip_drop(struct lynx3d_flip *fl, struct lynx3d_flip_entry *e)
{
	list_move_tail(&e->node, &fl->release);
	schedule_work(&fl->release_work);
}

/* An image left the display once a later flip is shown, lock held */
static void lynx3d_flip_prune(struct lynx3d_flip *fl)
{
	struct lynx3d_flip_entry *first, *second;

	while (!list_empty(&fl->list) && !list_is_singular(&fl->list)) {
		first = list_first_entry(&fl->list, struct lynx3d_flip_entry, node);
		second = list_next_entry(first, node);
		if (!lynx3d_flip_shown(fl, second))
			break;
		lynx3d_flip_drop(fl, first);
	}
}

/* The flip after bo's last one when that moved the display away from bo */
static struct lynx3d_flip_entry *lynx3d_flip_leaving(struct lynx3d_flip *fl,
						     struct lynx3d_bo *bo)
{
	struct lynx3d_flip_entry *e, *last = NULL;

	list_for_each_entry(e, &fl->list, node)
		if (e->bo == bo)
			last = e;
	if (!last || list_is_last(&last->node, &fl->list))
		return NULL;
	return list_next_entry(last, node);
}

/* All images off the display bookkeeping, submit_lock held */
static void lynx3d_flip_forget(struct lynx3d_flip *fl)
{
	struct lynx3d_flip_entry *e, *tmp;

	spin_lock(&fl->lock);
	list_for_each_entry_safe(e, tmp, &fl->list, node)
		lynx3d_flip_drop(fl, e);
	spin_unlock(&fl->lock);
	fl->on = false;
}

/* Waits until no flip moving the display away from bo is pending */
int lynx3d_flip_wait_write(struct lynx3d_device *ldev, struct lynx3d_bo *bo,
			   bool nowait)
{
	struct lynx3d_flip *fl = ldev->flip;
	struct lynx3d_flip_entry *next;
	int ret;

	if (!fl || list_empty_careful(&fl->list))
		return 0;

	for (;;) {
		spin_lock(&fl->lock);
		lynx3d_flip_prune(fl);
		next = lynx3d_flip_leaving(fl, bo);
		if (next && lynx3d_flip_shown(fl, next))
			next = NULL;
		spin_unlock(&fl->lock);

		if (!next)
			return 0;
		if (nowait)
			return -EBUSY;
		ret = lynx3d_flip_wait_latch(fl, true);
		if (ret)
			return ret;
	}
}

int lynx3d_flip_wait_writes(struct lynx3d_device *ldev, struct lynx3d_submit *s)
{
	u32 i;
	int ret;

	for (i = 0; i < s->nr_bos; i++) {
		if (!(s->bos[i].flags & LYNX3D_SUBMIT_BO_WRITE))
			continue;
		ret = lynx3d_flip_wait_write(ldev, s->bos[i].bo, false);
		if (ret)
			return ret;
	}
	return 0;
}

/* ================================================================
 * Restore, submit_lock held
 */

/* The display driver's start address again once our flips are shown */
int lynx3d_flip_restore_locked(struct lynx3d_device *ldev)
{
	struct lynx3d_flip *fl = ldev->flip;

	if (!fl)
		return 0;
	if (fl->on && lynx3d_mmio_alive(ldev) &&
	    lynx3d_flip_current(ldev) == fl->written) {
		lynx3d_flip_wait_latch(fl, false);
		lynx3d_flip_write(ldev, fl->saved);
		ldev->flip_2d_wait = true;
		/* the last image is scanned out until the latch */
		lynx3d_flip_wait_latch(fl, false);
		drm_dbg_driver(&ldev->drm, "flips off, start address 0x%x shown\n",
			       fl->saved << 3);
	}
	lynx3d_flip_forget(fl);
	fl->owner = NULL;
	return 0;
}

/* ================================================================
 * Submission hooks
 */

/* Validation time: tracking for the flip */
int lynx3d_flip_prepare(struct lynx3d_device *ldev, struct lynx3d_flip_req *req)
{
	struct lynx3d_flip *fl = ldev->flip;
	struct lynx3d_flip_entry *e, *first = NULL;
	u32 start;

	if (!fl)
		return -EINVAL;
	if (!lynx3d_mmio_alive(ldev))
		return -EAGAIN;
	start = lynx3d_flip_current(ldev);
	/* a mode set or pan moved the display behind our back */
	if (fl->on && start != fl->written) {
		drm_dbg_driver(&ldev->drm, "VPR0C changed to 0x%x, flips set up again\n",
			       start << 3);
		lynx3d_flip_forget(fl);
	}

	e = kzalloc_obj(*e);
	if (!e)
		return -ENOMEM;
	if (list_empty_careful(&fl->list)) {
		first = kzalloc_obj(*first);
		if (!first) {
			kfree(e);
			return -ENOMEM;
		}
		first->addr = start << 3;
		if (ldev->reserve_bo && first->addr >= lynx3d_bo_vram_offset(ldev->reserve_bo) &&
		    first->addr - lynx3d_bo_vram_offset(ldev->reserve_bo) <
		    ldev->reserve_bo->tbo.base.size) {
			first->bo = ldev->reserve_bo;
			drm_gem_object_get(&first->bo->tbo.base);
		}
		spin_lock(&fl->lock);
		list_add(&first->node, &fl->list);
		spin_unlock(&fl->lock);
	}
	if (!fl->on)
		fl->saved = start;

	e->addr = req->addr;
	e->novsync = req->flags & LYNX3D_FLIP_NOVSYNC;
	req->entry = e;
	drm_dbg_driver(&ldev->drm, "flip to 0x%x%s\n", req->addr,
		       e->novsync ? ", no vsync" : "");
	return 0;
}

/* Executor, engine idle: the image is complete, the previous flip latched */
int lynx3d_flip_execute(struct lynx3d_device *ldev, struct lynx3d_flip_req *req)
{
	struct lynx3d_flip *fl = ldev->flip;

	/* bounded, the stream is half written */
	lynx3d_flip_wait_latch(fl, false);
	lynx3d_flip_write(ldev, req->addr >> 3);
	fl->written = (req->addr >> 3) & ldev->chip->flip_addr_mask;
	fl->on = true;
	ldev->flip_2d_wait = true;
	req->executed = true;
	return 0;
}

/* After the execution, the flip's bo still reserved */
void lynx3d_flip_commit(struct lynx3d_device *ldev, struct lynx3d_flip_req *req,
			struct drm_file *file_priv)
{
	struct lynx3d_flip *fl = ldev->flip;
	struct lynx3d_flip_entry *e = req->entry;

	if (!e)
		return;
	req->entry = NULL;

	ttm_bo_pin(&req->bo->tbo);
	e->pinned = true;
	drm_gem_object_get(&req->bo->tbo.base);
	e->bo = req->bo;
	fl->owner = file_priv;

	spin_lock(&fl->lock);
	list_add_tail(&e->node, &fl->list);
	spin_unlock(&fl->lock);
}

void lynx3d_flip_abort(struct lynx3d_device *ldev, struct lynx3d_flip_req *req)
{
	kfree(req->entry);
	req->entry = NULL;
}

/* ================================================================
 * ioctl, files, init
 */

int lynx3d_scanout_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct lynx3d_device *ldev = to_lynx3d_device(dev);
	struct drm_lynx3d_scanout *args = data;
	int ret;

	if (args->pad || args->op != LYNX3D_SCANOUT_RESTORE || !ldev->flip)
		return -EINVAL;
	ret = lynx3d_engine_wait(ldev, file_priv);
	if (ret)
		return ret;
	ret = lynx3d_flip_restore_locked(ldev);
	mutex_unlock(&ldev->submit_lock);
	return ret;
}

void lynx3d_flip_file_close(struct lynx3d_device *ldev, struct drm_file *file_priv)
{
	struct lynx3d_flip *fl = ldev->flip;

	if (!fl)
		return;
	mutex_lock(&ldev->submit_lock);
	if (fl->owner == file_priv)
		lynx3d_flip_restore_locked(ldev);
	mutex_unlock(&ldev->submit_lock);
}

int lynx3d_flip_init(struct lynx3d_device *ldev)
{
	struct lynx3d_flip *fl;

	fl = drmm_kzalloc(&ldev->drm, sizeof(*fl), GFP_KERNEL);
	if (!fl)
		return -ENOMEM;
	fl->ldev = ldev;
	spin_lock_init(&fl->lock);
	INIT_LIST_HEAD(&fl->list);
	INIT_LIST_HEAD(&fl->release);
	INIT_WORK(&fl->release_work, lynx3d_flip_release_work);
	ldev->flip = fl;
	return 0;
}

/* After the restore, before the buffer objects go */
void lynx3d_flip_fini(struct lynx3d_device *ldev)
{
	if (ldev->flip)
		flush_work(&ldev->flip->release_work);
}
