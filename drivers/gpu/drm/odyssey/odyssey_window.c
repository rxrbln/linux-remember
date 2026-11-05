// SPDX-License-Identifier: GPL-2.0-only
/*
 * SGI VPro (Odyssey): GL windows of the main layer as IRIX renders them
 * (memory reference §2a): a display ID per double-buffered window whose
 * per-DID state shows buffer A or B, the buffer select of odsyPushBufferSelect
 * before the batches, and swaps by toggling the DID's state at a retrace.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_auth.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_print.h>
#include <drm/drm_vblank.h>

#include "odyssey_drv.h"

static void odsy_swap_work(struct work_struct *work);

int odsy_window_init(struct odsy_device *odsy)
{
	/* the root's DID and the KMS flip slot are not handed out */
	odsy->did_map = BIT(ODSY_ROOT_DID) | BIT(ODSY_SWAP_SLOT);
	ida_init(&odsy->hwctx_ida);
	INIT_LIST_HEAD(&odsy->swaps);
	INIT_LIST_HEAD(&odsy->swaps_done);
	INIT_WORK(&odsy->swap_work, odsy_swap_work);
	init_waitqueue_head(&odsy->swap_wq);
	return 0;
}

void odsy_window_fini(struct odsy_device *odsy)
{
	flush_work(&odsy->swap_work);
	ida_destroy(&odsy->hwctx_ida);
}

/* highest free DID first, away from the low DIDs X loads display modes into */
static int odsy_did_alloc(struct odsy_device *odsy)
{
	unsigned long flags;
	int d;

	spin_lock_irqsave(&odsy->flip_lock, flags);
	for (d = ODSY_NDID - 1; d > 0; d--)
		if (!(odsy->did_map & BIT(d)))
			break;
	if (d > 0)
		odsy->did_map |= BIT(d);
	spin_unlock_irqrestore(&odsy->flip_lock, flags);
	return d > 0 ? d : -ENOSPC;
}

/*
 * gf_OdsySetDisplayMode (S, 0x2900 write T): DBE 0x2900 + d = the mode with
 * bit 30 (B shown) clear, and the state set to A at once with +0x10cc.
 */
static void odsy_did_setup(struct odsy_device *odsy, int d)
{
	mutex_lock(&odsy->hw_lock);
	odsy_dbe_write(odsy, DBE_DPY_MODE(d), ODSY_DPY_MODE_GL & ~0x40000000);
	odsy_wr(odsy, ODSY_SWAP_CLR, BIT(d));
	mutex_unlock(&odsy->hw_lock);
}

int odsy_window_create(struct odsy_device *odsy, struct drm_file *file,
		       struct drm_odyssey_gem_create *a)
{
	struct odsy_window *win;
	struct odsy_bo *bo;
	int ret;

	if (!drm_is_current_master(file))
		return -EACCES;
	if (a->flags & ~(ODYSSEY_WINDOW_DOUBLE | ODYSSEY_WINDOW_STEREO) || a->size || a->pad ||
	    !a->width || !a->height || a->width > 4096 || a->height > 4096)
		return -EINVAL;
	/* no traced display mode word for stereo windows */
	if (a->flags & ODYSSEY_WINDOW_STEREO)
		return -EOPNOTSUPP;
	if (!odsy->screen[0])
		return -ENODEV;
	win = kzalloc(sizeof(*win), GFP_KERNEL);
	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!win || !bo) {
		kfree(win);
		kfree(bo);
		return -ENOMEM;
	}
	win->did = ODSY_ROOT_DID;
	if (a->flags & ODYSSEY_WINDOW_DOUBLE) {
		win->did = odsy_did_alloc(odsy);
		if (win->did < 0) {
			ret = win->did;
			kfree(win);
			kfree(bo);
			return ret;
		}
		odsy_did_setup(odsy, win->did);
	}
	win->flags = a->flags;
	win->x = a->x;
	win->y = a->y;
	win->width = a->width;
	win->height = a->height;
	bo->win = win;
	bo->type = ODYSSEY_GEM_TYPE_COLOR;
	bo->width = a->width;
	bo->height = a->height;
	bo->cpp = 4;
	bo->board_base = odsy->scan_base;
	bo->pitch16 = odsy->scan_pitch16;
	bo->base.funcs = &odsy_board_funcs;
	drm_gem_private_object_init(&odsy->drm, &bo->base, PAGE_SIZE);
	ret = drm_gem_handle_create(file, &bo->base, &a->handle);
	drm_gem_object_put(&bo->base);
	return ret;
}

/* from the GEM free: no swap is pending (it holds a reference) */
void odsy_window_free(struct odsy_device *odsy, struct odsy_bo *bo)
{
	struct odsy_window *win = bo->win;
	unsigned long flags;

	if (win->did != ODSY_ROOT_DID) {
		spin_lock_irqsave(&odsy->flip_lock, flags);
		odsy->did_map &= ~BIT(win->did);
		spin_unlock_irqrestore(&odsy->flip_lock, flags);
	}
	/* may run under submit_lock (DMA retire): the cache only compares identity */
	if (READ_ONCE(odsy->sel_draw) == bo || READ_ONCE(odsy->sel_read) == bo)
		WRITE_ONCE(odsy->sel_valid, false);
	kvfree(win->clips);
	kfree(win);
	bo->win = NULL;
}

int odsy_ioctl_window_update(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct odsy_device *odsy = to_odsy(drm);
	struct drm_odyssey_window_update *a = data;
	struct drm_odyssey_rect *clips = NULL;
	struct drm_gem_object *obj;
	struct odsy_window *win;
	int ret = 0;

	if (a->pad || !a->width || !a->height || a->width > 4096 || a->height > 4096 ||
	    a->nclips > 65536)
		return -EINVAL;
	obj = drm_gem_object_lookup(file, a->handle);
	if (!obj)
		return -ENOENT;
	if (!odsy_is_board(obj) || !to_odsy_bo(obj)->win) {
		ret = -EINVAL;
		goto out;
	}
	win = to_odsy_bo(obj)->win;
	if (a->flags != win->flags) {
		ret = -EINVAL;
		goto out;
	}
	if (a->nclips) {
		clips = kvmalloc_array(a->nclips, sizeof(*clips), GFP_KERNEL);
		if (!clips) {
			ret = -ENOMEM;
			goto out;
		}
		if (copy_from_user(clips, u64_to_user_ptr(a->clips), a->nclips * sizeof(*clips))) {
			kvfree(clips);
			ret = -EFAULT;
			goto out;
		}
	}
	mutex_lock(&odsy->submit_lock);
	kvfree(win->clips);
	win->clips = clips;
	win->nclips = a->nclips;
	win->x = a->x;
	win->y = a->y;
	win->width = a->width;
	win->height = a->height;
	to_odsy_bo(obj)->width = a->width;
	to_odsy_bo(obj)->height = a->height;
	win->serial++;
	mutex_unlock(&odsy->submit_lock);
out:
	drm_gem_object_put(obj);
	return ret;
}

/* parity of what the select addresses: windows their own, the root set the KMS flips */
static u32 odsy_parity(struct odsy_device *odsy, struct odsy_bo *bo)
{
	u32 root = odsy->displayed == 2;

	if (!bo || bo->screen)
		return root;
	if (bo->win)
		return bo->win->did == ODSY_ROOT_DID ? root : READ_ONCE(bo->win->parity);
	return 0;	/* a pbuffer is never swapped */
}

/*
 * Window clipping, origin and DID plane words (memory reference §2b, being
 * traced): none until the words are known.
 */
static u32 odsy_window_emit_clip_origin(struct odsy_device *odsy, struct odsy_bo *bo, u32 *w)
{
	return 0;
}

/*
 * odsyPushBufferSelect (MEM §2a.1, words T): the long flush preamble,
 * 0x10424 S, the preamble, then the 64-bit stores 0x608 D and 0x609 R.
 * S = m, pairs exchanged (bit 0 <-> 2, 1 <-> 3) while the draw side shows B;
 * D/R = base | (A shown) << 31.  Kernel port, after the user port batches
 * before; the caller holds submit_lock.
 */
int odsy_select(struct odsy_device *odsy, struct odsy_bo *draw, struct odsy_bo *read,
		u32 m, bool force)
{
	static const u32 flush[] = {
		0x00010443, 0xfa, 0x00010046, 0x00010046, 0x00010019, 0x00010443, 0x96,
		0x00010046, 0x00010046, 0x00010046, 0x00010046, 0x00010443, 0xfa,
		0x00010046, 0x00010046,
	};
	static const u32 pre[] = {
		0x00010443, 0x96, 0x00010046, 0x00010046, 0x00010046, 0x00010046,
		0x00010443, 0xfa, 0x00010046, 0x00010046,
	};
	u32 pd = odsy_parity(odsy, draw), pr = odsy_parity(odsy, read);
	u32 s = pd ? ((m & 3) << 2) | ((m >> 2) & 3) : m;
	u32 d = (draw ? draw->board_base : odsy->scan_base) | (pd ? 0 : BIT(31));
	u32 r = (read ? read->board_base : odsy->scan_base) | (pr ? 0 : BIT(31));
	u32 serial = draw && draw->win ? draw->win->serial : 0;
	u32 w[ARRAY_SIZE(flush) + 2 + ARRAY_SIZE(pre) + 4 + 64], n = 0;
	int ret;

	lockdep_assert_held(&odsy->submit_lock);
	if (!force && odsy->sel_valid && odsy->sel_s == s && odsy->sel_d == d &&
	    odsy->sel_r == r && odsy->sel_draw == draw && odsy->sel_read == read &&
	    odsy->sel_serial == serial)
		return 0;
	/* batches before still draw with the old select */
	ret = odsy_fence_wait(odsy, ODSY_PORT_USER, odsy->emitted[ODSY_PORT_USER], -1);
	if (ret)
		return ret;
	memcpy(w, flush, sizeof(flush));
	n = ARRAY_SIZE(flush);
	w[n++] = CMD_SELECT;
	w[n++] = s;
	memcpy(w + n, pre, sizeof(pre));
	n += ARRAY_SIZE(pre);
	w[n++] = CMD_DRAW_BASE;
	w[n++] = d;
	w[n++] = CMD_READ_BASE;
	w[n++] = r;
	n += odsy_window_emit_clip_origin(odsy, draw, w + n);
	ret = odsy_kport_write(odsy, w, n);
	if (ret) {
		odsy->sel_valid = false;
		return ret;
	}
	odsy_fence_emit(odsy, ODSY_PORT_KERNEL);
	odsy->sel_valid = true;
	odsy->sel_s = s;
	odsy->sel_d = d;
	odsy->sel_r = r;
	odsy->sel_draw = draw;
	odsy->sel_read = read;
	odsy->sel_serial = serial;
	return 0;
}

void odsy_select_invalidate(struct odsy_device *odsy)
{
	odsy->sel_valid = false;
}

/* the vendor keeps a client unmapped until its swap completed */
int odsy_window_wait_swap(struct odsy_device *odsy, struct odsy_bo *bo)
{
	long t;

	if (!bo || !bo->win)
		return 0;
	t = wait_event_interruptible_timeout(odsy->swap_wq, !READ_ONCE(bo->win->swap), HZ);
	if (t < 0)
		return t;
	return t ? 0 : -EBUSY;
}

int odsy_ioctl_swap(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct odsy_device *odsy = to_odsy(drm);
	struct drm_odyssey_swap *a = data;
	struct drm_gem_object *obj;
	struct odsy_window *win;
	struct odsy_swap *sw;
	unsigned long flags;
	int ret;

	if (a->flags)
		return -EINVAL;
	obj = drm_gem_object_lookup(file, a->handle);
	if (!obj)
		return -ENOENT;
	win = odsy_is_board(obj) ? to_odsy_bo(obj)->win : NULL;
	if (!win || win->did == ODSY_ROOT_DID) {
		ret = -EINVAL;
		goto err_obj;
	}
	sw = kzalloc(sizeof(*sw), GFP_KERNEL);
	if (!sw) {
		ret = -ENOMEM;
		goto err_obj;
	}
	sw->bo = to_odsy_bo(obj);
	sw->target_msc = a->target_msc;
	sw->event.base.type = DRM_ODYSSEY_EVENT_SWAP;
	sw->event.base.length = sizeof(sw->event);
	sw->event.user_data = a->user_data;
	ret = drm_event_reserve_init(drm, file, &sw->base, &sw->event.base);
	if (ret) {
		kfree(sw);
		goto err_obj;
	}
	ret = drm_crtc_vblank_get(&odsy->crtc);
	if (ret)
		goto err_event;

	/* the toggle waits for this token: it follows the window's last batch */
	mutex_lock(&odsy->submit_lock);
	spin_lock_irqsave(&odsy->flip_lock, flags);
	ret = win->swap ? -EBUSY : 0;
	if (!ret)
		win->swap = sw;
	spin_unlock_irqrestore(&odsy->flip_lock, flags);
	if (!ret)
		sw->seq = odsy_fence_emit(odsy, ODSY_PORT_USER);
	mutex_unlock(&odsy->submit_lock);
	if (ret)
		goto err_vblank;
	spin_lock_irqsave(&odsy->flip_lock, flags);
	list_add_tail(&sw->node, &odsy->swaps);
	spin_unlock_irqrestore(&odsy->flip_lock, flags);
	return 0;

err_vblank:
	drm_crtc_vblank_put(&odsy->crtc);
err_event:
	drm_event_cancel_free(drm, &sw->base);
err_obj:
	drm_gem_object_put(obj);
	return ret;
}

/*
 * At each retrace (polled on the vblank timer; the retrace interrupt is not
 * decoded): a queued swap whose token passed and whose msc is reached gets
 * +0x10b4 = 1 << d (odsySwapBuffer); a toggled one completes when +0x10d4
 * bit d took the new state, is re-requested every two retraces and forced
 * after 301 (odsyRetraceHandler, S).  Then the parity toggles and the event
 * goes out.
 */
void odsy_window_vblank(struct odsy_device *odsy)
{
	struct drm_device *drm = &odsy->drm;
	struct odsy_swap *sw, *tmp;
	unsigned long flags;
	bool done_any = false;
	ktime_t now;
	u64 msc;

	msc = drm_crtc_vblank_count_and_time(&odsy->crtc, &now);
	spin_lock_irqsave(&odsy->flip_lock, flags);
	list_for_each_entry_safe(sw, tmp, &odsy->swaps, node) {
		struct odsy_window *win = sw->bo->win;
		u32 bit = BIT(win->did), state;
		bool done;

		if (!sw->toggled) {
			if (msc < sw->target_msc || !odsy_fence_passed(odsy, ODSY_PORT_USER, sw->seq))
				continue;
			sw->expect = (odsy_rd(odsy, ODSY_SWAP_STATE) & bit) ^ bit;
			odsy_wr(odsy, ODSY_SWAP_TOGGLE, bit);
			sw->toggled = true;
			continue;
		}
		state = odsy_rd(odsy, ODSY_SWAP_STATE) & bit;
		done = state == sw->expect;
		sw->waited++;
		if (!done && sw->waited < 301) {
			if (sw->waited % 2 == 0)
				odsy_wr(odsy, ODSY_SWAP_TOGGLE, bit);
			continue;
		}
		if (!done)
			drm_warn_once(drm, "display state of DID %d does not follow +0x10b4\n", win->did);
		WRITE_ONCE(win->parity, !!state);
		sw->event.msc = msc;
		sw->event.ust = ktime_to_us(now);
		spin_lock(&drm->event_lock);
		drm_send_event_timestamp_locked(drm, &sw->base, now);
		spin_unlock(&drm->event_lock);
		WRITE_ONCE(win->swap, NULL);
		list_move_tail(&sw->node, &odsy->swaps_done);
		done_any = true;
	}
	spin_unlock_irqrestore(&odsy->flip_lock, flags);
	if (done_any) {
		wake_up_all(&odsy->swap_wq);
		schedule_work(&odsy->swap_work);
	}
}

static void odsy_swap_work(struct work_struct *work)
{
	struct odsy_device *odsy = container_of(work, struct odsy_device, swap_work);
	struct odsy_swap *sw, *tmp;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&odsy->flip_lock, flags);
	list_splice_init(&odsy->swaps_done, &done);
	spin_unlock_irqrestore(&odsy->flip_lock, flags);
	list_for_each_entry_safe(sw, tmp, &done, node) {
		drm_gem_object_put(&sw->bo->base);
		drm_crtc_vblank_put(&odsy->crtc);
		kfree(sw);
	}
}
