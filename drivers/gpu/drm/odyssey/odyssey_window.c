// SPDX-License-Identifier: GPL-2.0-only
/*
 * SGI VPro (Odyssey): GL windows of the main layer as IRIX renders them
 * (memory reference §2a): a display ID per double-buffered window whose
 * per-DID state shows buffer A or B, the buffer select of odsyPushBufferSelect
 * before the batches, and swaps by toggling the DID's state at a retrace.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/overflow.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_managed.h>

#include <drm/drm_auth.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_print.h>
#include <drm/drm_vblank.h>

#include "odyssey_drv.h"

/* sw leaves its window's queue, the next swap becomes the one that toggles (flip_lock held) */
static void odsy_swap_dequeue(struct odsy_swap *sw)
{
	struct odsy_window *win = sw->bo->win;

	list_del_init(&sw->wnode);
	win->nqueued--;
	WRITE_ONCE(win->swap, list_first_entry_or_null(&win->queue, struct odsy_swap, wnode));
}

/*
 * Swaps not toggled yet of a closing file (file NULL: all, at removal) are
 * dropped with their event and references; toggled ones run to completion
 * (the core frees an event whose file is gone when it is sent).
 */
void odsy_swaps_cancel(struct odsy_device *odsy, struct drm_file *file)
{
	struct odsy_swap *sw, *tmp;
	struct odsy_window *w;
	unsigned long flags;
	LIST_HEAD(drop);

	/* a closing frame-ending client: its windows' swaps no longer wait for it */
	if (file) {
		mutex_lock(&odsy->submit_lock);
		list_for_each_entry(w, &odsy->windows, node) {
			spin_lock_irqsave(&odsy->flip_lock, flags);
			if (w->fe_file == file) {
				w->fe_file = NULL;
				w->fe_pending = 0;
				list_for_each_entry(sw, &w->queue, wnode)
					sw->wait_fe = false;
			}
			spin_unlock_irqrestore(&odsy->flip_lock, flags);
		}
		mutex_unlock(&odsy->submit_lock);
	}
	spin_lock_irqsave(&odsy->flip_lock, flags);
	list_for_each_entry_safe(sw, tmp, &odsy->swaps, node) {
		if (file && sw->file != file)
			continue;
		if (file && sw->toggled) {
			sw->file = NULL;
			continue;
		}
		odsy_swap_dequeue(sw);
		list_move_tail(&sw->node, &drop);
	}
	spin_unlock_irqrestore(&odsy->flip_lock, flags);
	list_for_each_entry_safe(sw, tmp, &drop, node) {
		if (sw->ev)
			drm_event_cancel_free(&odsy->drm, &sw->ev->base);
		drm_gem_object_put(&sw->bo->base);
		drm_crtc_vblank_put(&odsy->crtc);
		kfree(sw);
	}
	wake_up_all(&odsy->swap_wq);
}

static void odsy_swap_work(struct work_struct *work);

/*
 * DRM device release: windows and contexts of files closed after an unbind
 * queue work (without board access, odsy->gone) until here.
 */
static void odsy_window_release(struct drm_device *drm, void *arg)
{
	struct odsy_device *odsy = to_odsy(drm);

	cancel_work_sync(&odsy->window_work);
	cancel_work_sync(&odsy->swap_work);
	cancel_work_sync(&odsy->retire_work);
	ida_destroy(&odsy->ctx_ida);
	ida_destroy(&odsy->hwctx_ida);
}
static void odsy_window_work(struct work_struct *work);
static int odsy_did_paint(struct odsy_device *odsy, const struct drm_odyssey_rect *rc, u32 nr,
			  int did, bool clip);
static int odsy_did_vacate(struct odsy_device *odsy, struct odsy_window *self,
			   const struct drm_odyssey_rect *old, u32 nold,
			   const struct drm_odyssey_rect *new, u32 nnew);
static const struct drm_odyssey_rect *odsy_win_rects(struct odsy_window *win,
						     struct drm_odyssey_rect *tmp, u32 *n);

static enum hrtimer_restart odsy_swap_poll_fn(struct hrtimer *t);

static bool odsy_swap_poll = true;
module_param_named(swap_poll, odsy_swap_poll, bool, 0444);
MODULE_PARM_DESC(swap_poll, "Poll window swaps between retraces every 0.5 ms (default on)");

int odsy_window_init(struct odsy_device *odsy)
{
	/* the root's DID and the KMS flip slot are not handed out */
	odsy->did_map = BIT(ODSY_ROOT_DID) | BIT(ODSY_SWAP_SLOT) | BIT(ODSY_PBUF_DID);
	INIT_LIST_HEAD(&odsy->windows);
	INIT_LIST_HEAD(&odsy->windows_dead);
	INIT_WORK(&odsy->window_work, odsy_window_work);
	ida_init(&odsy->hwctx_ida);
	ida_init(&odsy->ctx_ida);
	INIT_LIST_HEAD(&odsy->swaps);
	INIT_LIST_HEAD(&odsy->swaps_done);
	INIT_WORK(&odsy->swap_work, odsy_swap_work);
	init_waitqueue_head(&odsy->swap_wq);
	hrtimer_setup(&odsy->swap_poll, odsy_swap_poll_fn, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	return drmm_add_action(&odsy->drm, odsy_window_release, NULL);
}

/* at removal: the work queued so far runs with the board still there */
void odsy_window_fini(struct odsy_device *odsy)
{
	hrtimer_cancel(&odsy->swap_poll);
	flush_work(&odsy->window_work);
	flush_work(&odsy->swap_work);
}

static u32 odsy_did_reserved(struct odsy_device *odsy);

/* rrm's order: the lowest free DID above the reserved start table (variants §5f, T) */
static int odsy_did_alloc(struct odsy_device *odsy)
{
	unsigned long flags;
	int d;

	spin_lock_irqsave(&odsy->flip_lock, flags);
	for (d = odsy_did_reserved(odsy); d < ODSY_NDID; d++)
		if (!(odsy->did_map & BIT(d)))
			break;
	if (d < ODSY_NDID)
		odsy->did_map |= BIT(d);
	spin_unlock_irqrestore(&odsy->flip_lock, flags);
	return d < ODSY_NDID ? d : -ENOSPC;
}

/* the visual's full TrueColor word (variants §5f, T; the 32-byte set untraced: the 16-byte word) */
static u32 odsy_window_mode(struct odsy_device *odsy, u32 flags)
{
	if (flags & ODYSSEY_WINDOW_RGBA4)
		return ODSY_DPY_MODE_RGBA4;
	/* a single-buffered window shows as the root (its word of odsy_root_flip_mode or the modeset) */
	if (!(flags & ODYSSEY_WINDOW_DOUBLE) && !odsy->root_db_mode)
		return ODSY_DPY_MODE_TC;
	return odsy->scan_depth == 2 ? ODSY_DPY_MODE_TC : ODSY_DPY_MODE_TC_DB16;
}

/*
 * gf_OdsySetDisplayMode: op 7 DBE 0x2900 + d = mode, A shown (T); the
 * state is only reset (+0x10cc) when a former window left the DID on B (S).
 */
static void odsy_did_setup(struct odsy_device *odsy, int d, u32 mode)
{
	mutex_lock(&odsy->hw_lock);
	odsy_dbe_op7(odsy, DBE_DPY_MODE(d), mode);
	{
		unsigned long flags;

		spin_lock_irqsave(&odsy->port_lock, flags);
		if (odsy_rd(odsy, ODSY_SWAP_STATE) & BIT(d))
			odsy_wr(odsy, ODSY_SWAP_CLR, BIT(d));
		spin_unlock_irqrestore(&odsy->port_lock, flags);
	}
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
	if (a->flags & ~(ODYSSEY_WINDOW_DOUBLE | ODYSSEY_WINDOW_STEREO | ODYSSEY_WINDOW_RGBA4) ||
	    a->size || a->pad ||
	    !a->width || !a->height || a->width > 4096 || a->height > 4096)
		return -EINVAL;
	/* stereo is the video format (coverage audit §9.4): the DID mode as mono */
	if (a->flags & ODYSSEY_WINDOW_STEREO && !READ_ONCE(odsy->stereo))
		return -EINVAL;
	if (!odsy->screen[0])
		return -ENODEV;
	win = kzalloc(sizeof(*win), GFP_KERNEL);
	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!win || !bo) {
		kfree(win);
		kfree(bo);
		return -ENOMEM;
	}
	INIT_LIST_HEAD(&win->queue);
	/* single-buffered windows: the root DID until their clip needs the DID compare (window update) */
	win->did = ODSY_ROOT_DID;
	if (a->flags & ODYSSEY_WINDOW_DOUBLE) {
		win->did = odsy_did_alloc(odsy);
		/* the DIDs of destroyed windows come back from the window work */
		if (win->did == -ENOSPC) {
			flush_work(&odsy->window_work);
			win->did = odsy_did_alloc(odsy);
		}
		if (win->did < 0) {
			ret = win->did;
			kfree(win);
			kfree(bo);
			return ret;
		}
		odsy_did_setup(odsy, win->did, odsy_window_mode(odsy, a->flags));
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
	/* its DID over the window rectangle until X sends the visible part */
	odsy_board_lock(odsy, NULL);
	list_add_tail(&win->node, &odsy->windows);
	if (win->did != ODSY_ROOT_DID) {
		struct drm_odyssey_rect tmp;
		const struct drm_odyssey_rect *rc;
		u32 nr;

		rc = odsy_win_rects(win, &tmp, &nr);
		if (odsy_did_paint(odsy, rc, nr, win->did, true))
			drm_err_ratelimited(&odsy->drm, "DID %d plane paint failed\n", win->did);
	}
	mutex_unlock(&odsy->submit_lock);
	ret = drm_gem_handle_create(file, &bo->base, &a->handle);
	drm_gem_object_put(&bo->base);
	return ret;
}

/*
 * From the GEM free (never under submit_lock: odsy_board_free takes it): no
 * swap is pending (it holds a reference); the DID planes of its area are
 * given back and the DID released from a work item.
 */
void odsy_window_free(struct odsy_device *odsy, struct odsy_bo *bo)
{
	struct odsy_window *win = bo->win;
	unsigned long flags;

	bo->win = NULL;
	spin_lock_irqsave(&odsy->flip_lock, flags);
	list_add_tail(&win->dead, &odsy->windows_dead);
	spin_unlock_irqrestore(&odsy->flip_lock, flags);
	schedule_work(&odsy->window_work);
}

static void odsy_window_work(struct work_struct *work)
{
	struct odsy_device *odsy = container_of(work, struct odsy_device, window_work);
	struct odsy_window *win, *tmp;
	struct drm_odyssey_rect r;
	const struct drm_odyssey_rect *rc;
	unsigned long flags;
	LIST_HEAD(dead);
	u32 nr;

	spin_lock_irqsave(&odsy->flip_lock, flags);
	list_splice_init(&odsy->windows_dead, &dead);
	spin_unlock_irqrestore(&odsy->flip_lock, flags);
	list_for_each_entry_safe(win, tmp, &dead, dead) {
		odsy_board_lock(odsy, NULL);
		list_del(&win->node);
		if (win->did != ODSY_ROOT_DID) {
			rc = odsy_win_rects(win, &r, &nr);
			if (odsy_did_vacate(odsy, win, rc, nr, NULL, 0))
				drm_err_ratelimited(&odsy->drm, "DID %d plane release failed\n", win->did);
		}
		mutex_unlock(&odsy->submit_lock);
		if (win->did != ODSY_ROOT_DID) {
			spin_lock_irqsave(&odsy->flip_lock, flags);
			odsy->did_map &= ~BIT(win->did);
			spin_unlock_irqrestore(&odsy->flip_lock, flags);
		}
		kvfree(win->clips);
		kfree(win);
	}
}

int odsy_ioctl_window_update(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct odsy_device *odsy = to_odsy(drm);
	struct drm_odyssey_window_update *a = data;
	struct drm_odyssey_rect *clips = NULL;
	struct drm_gem_object *obj;
	struct odsy_window *win;
	int ret = 0;

	if (a->pad || !a->width || !a->height || a->width > 4096 || a->height > 4096)
		return -EINVAL;
	if (a->nclips > ODSY_MAX_RECTS)
		return -E2BIG;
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
	odsy_board_lock(odsy, NULL);
	{
		struct drm_odyssey_rect otmp;
		const struct drm_odyssey_rect *old;
		struct drm_odyssey_rect *old_copy = NULL;
		u32 nold;

		old = odsy_win_rects(win, &otmp, &nold);
		if (win->did != ODSY_ROOT_DID && nold) {
			old_copy = kvmalloc_array(nold, sizeof(*old_copy), GFP_KERNEL);
			if (old_copy)
				memcpy(old_copy, old, nold * sizeof(*old_copy));
		}
		kvfree(win->clips);
		win->clips = clips;
		win->nclips = a->nclips;
		win->clip_set = true;
		win->x = a->x;
		win->y = a->y;
		win->width = a->width;
		win->height = a->height;
		to_odsy_bo(obj)->width = a->width;
		to_odsy_bo(obj)->height = a->height;
		win->serial++;
		/*
		 * A single-buffered window whose visible part needs the DID
		 * compare (more than four rectangles) gets a DID of its own: on
		 * the root DID it drew over the X windows on top of it
		 * (gl-fastclear-clip-probe); it keeps it afterwards.
		 */
		if (win->did == ODSY_ROOT_DID && a->nclips > 4) {
			int d = odsy_did_alloc(odsy);

			if (d >= 0) {
				win->did = d;
				odsy_did_setup(odsy, d, odsy_window_mode(odsy, win->flags));
			}
		}
		/* the new visible part takes the window's DID, the rest goes back */
		if (win->did != ODSY_ROOT_DID) {
			if (old_copy)
				ret = odsy_did_vacate(odsy, win, old_copy, nold, clips, a->nclips);
			if (!ret)
				ret = odsy_did_paint(odsy, clips, a->nclips, win->did, true);
		}
		kvfree(old_copy);
	}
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

static const u32 odsy_flush[] = {
	0x00010443, 0xfa, 0x00010046, 0x00010046, 0x00010019, 0x00010443, 0x96,
	0x00010046, 0x00010046, 0x00010046, 0x00010046, 0x00010443, 0xfa,
	0x00010046, 0x00010046,
};

static const u32 odsy_pre[] = {
	0x00010443, 0x96, 0x00010046, 0x00010046, 0x00010046, 0x00010046,
	0x00010443, 0xfa, 0x00010046, 0x00010046,
};

#define SLOT_EMPTY_MIN	0x1001	/* unused 0x1204b slot of odsyClipPush: min > max */
#define CLIP_PUSH_DW	(ARRAY_SIZE(odsy_flush) + 2 + 16 + 2 + ARRAY_SIZE(odsy_pre) + 16)

/* the visible part of a window; without an update yet the window rectangle */
static const struct drm_odyssey_rect *odsy_win_rects(struct odsy_window *win,
						     struct drm_odyssey_rect *tmp, u32 *n)
{
	if (win->clip_set) {
		*n = win->nclips;
		return win->clips;
	}
	*tmp = (struct drm_odyssey_rect){ win->x, win->y, win->x + win->width, win->y + win->height };
	*n = 1;
	return tmp;
}

/* inclusive 12-bit slot of a rectangle, clamped to the main record size */
static void odsy_slot(struct odsy_device *odsy, const struct drm_odyssey_rect *r, u32 *w)
{
	s32 x1 = clamp_t(s32, r->x1, 0, odsy->prom_w), y1 = clamp_t(s32, r->y1, 0, odsy->prom_h);
	s32 x2 = clamp_t(s32, r->x2, 0, odsy->prom_w), y2 = clamp_t(s32, r->y2, 0, odsy->prom_h);

	if (x2 <= x1 || y2 <= y1) {
		w[0] = SLOT_EMPTY_MIN;
		w[1] = 0;
		return;
	}
	w[0] = x1 << 12 | y1;
	w[1] = (x2 - 1) << 12 | (y2 - 1);
}

/*
 * odsyClipPush (MEM §2b.1, words T): flush, GE control 0x31008140 and GE
 * data 0x9000bda2 with the 16 words 0x10019, 0x10841 origin, 0x10840 overlay
 * base + DID compare, 0x1204b four inclusive absolute rectangles; the GE
 * program word 0x31008000 (s = 0 as traced), 0x90008116, preamble, then the
 * 64-bit stores 0x608 D, 0x60a draw origin, 0x609 R, 0x60b read origin,
 * 0x60c..0x60f = 0.  Slots as odsyValidateClip: 1..4 rectangles one each,
 * 5 or more the window bounds with DID compare (0x1f800 | did << 3), fully
 * obscured four empty slots, compare off (0xf800).
 */
static u32 odsy_clip_push(struct odsy_device *odsy, struct odsy_bo *draw, struct odsy_bo *read,
			  u32 d, u32 r, u32 *w)
{
	struct odsy_window *win = draw->win;
	struct drm_odyssey_rect tmp, bounds;
	const struct drm_odyssey_rect *rc;
	u32 nr, n = 0, i, cmp = 0, slots[8], x = 0, y = 0;
	u32 dorg, rorg = read && read->win ?
		((u32)read->win->y & 0xffff) << 16 | ((u32)read->win->x & 0xffff) : 0;

	for (i = 0; i < 4; i++) {
		slots[2 * i] = SLOT_EMPTY_MIN;
		slots[2 * i + 1] = 0;
	}
	/* a pbuffer: origin 0, its own rectangle, DID compare off (MEM §2c.3, T) */
	if (!win) {
		slots[0] = 0;
		slots[1] = (draw->width - 1) << 12 | (draw->height - 1);
		nr = 0;
		rc = NULL;
	} else {
		x = win->x;
		y = win->y;
		rc = odsy_win_rects(win, &tmp, &nr);
	}
	dorg = (y & 0xffff) << 16 | (x & 0xffff);
	if (!win) {
		/* slots above */
	} else if (!nr) {
		cmp = 0xf800;
	} else if (nr <= 4) {
		for (i = 0; i < nr; i++)
			odsy_slot(odsy, &rc[i], &slots[2 * i]);
	} else {
		bounds = (struct drm_odyssey_rect){ win->x, win->y, win->x + win->width,
						    win->y + win->height };
		odsy_slot(odsy, &bounds, slots);
		cmp = 0x10000 | 0xf8 << 8 | win->did << 3;
	}
	memcpy(w, odsy_flush, sizeof(odsy_flush));
	n = ARRAY_SIZE(odsy_flush);
	w[n++] = 0x31008140;
	w[n++] = 0x9000bda2;
	w[n++] = 0x00010019;
	w[n++] = 0x00010841;
	w[n++] = x & 0x1fff;
	w[n++] = y & 0x1fff;
	w[n++] = 0x00010840;
	w[n++] = odsy->ovl_base;
	w[n++] = cmp;
	w[n++] = 0x0001204b;
	for (i = 0; i < 8; i++)
		w[n++] = slots[i];
	w[n++] = 0x31008000;
	w[n++] = 0x90008116;
	memcpy(w + n, odsy_pre, sizeof(odsy_pre));
	n += ARRAY_SIZE(odsy_pre);
	w[n++] = CMD_DRAW_BASE;
	w[n++] = d;
	w[n++] = 0x0000060a;
	w[n++] = dorg;
	w[n++] = CMD_READ_BASE;
	w[n++] = r;
	w[n++] = 0x0000060b;
	w[n++] = rorg;
	for (i = 0x60c; i <= 0x60f; i++) {
		w[n++] = i;
		w[n++] = 0;
	}
	return n;
}

/*
 * Leaving a window for the root set or a pbuffer: the root clip X's context
 * restore loads (0x1204b screen rectangle, unused slots {0xffffff, 0},
 * 0x10841 {0, 0}, 0x10840 {0, 0}, T), the null clip of a texture upload
 * for a pbuffer (I: no pbuffer clip is traced).
 */
static u32 odsy_clip_reset(struct odsy_device *odsy, struct odsy_bo *draw, u32 *w)
{
	u32 n = 0, i;

	w[n++] = 0x0001204b;
	if (draw && !draw->screen) {
		w[n++] = 0;
		w[n++] = 0xffffff;
		for (i = 0; i < 6; i++)
			w[n++] = 0;
	} else {
		w[n++] = 0;
		w[n++] = (odsy->prom_w - 1) << 12 | (odsy->prom_h - 1);
		for (i = 0; i < 3; i++) {
			w[n++] = 0xffffff;
			w[n++] = 0;
		}
	}
	w[n++] = 0x00010841;
	w[n++] = 0;
	w[n++] = 0;
	w[n++] = 0x00010840;
	w[n++] = 0;
	w[n++] = 0;
	return n;
}

/*
 * odsyPushBufferSelect (MEM §2a.1, words T): the long flush preamble,
 * 0x10424 S, the preamble, then the 64-bit stores 0x608 D and 0x609 R;
 * for a window followed by its odsyClipPush.  S = m, pairs exchanged
 * (bit 0 <-> 2, 1 <-> 3) while the draw side shows B; D/R = base | (A shown)
 * << 31.  Kernel port, after the user port batches before; the caller holds
 * submit_lock.
 */
int odsy_select(struct odsy_device *odsy, struct odsy_bo *draw, struct odsy_bo *read,
		u32 m, bool force)
{
	u32 pd = odsy_parity(odsy, draw), pr = odsy_parity(odsy, read);
	u32 s = pd ? ((m & 3) << 2) | ((m >> 2) & 3) : m;
	u32 d = (draw ? draw->board_base : odsy->scan_base) | (pd ? 0 : BIT(31));
	u32 r = (read ? read->board_base : odsy->scan_base) | (pr ? 0 : BIT(31));
	u32 serial = draw && draw->win ? draw->win->serial : 0;
	/* pbuffers are kernel-bound drawables with a clip of their own (MEM §2c.3) */
	bool win = draw && (draw->win || (!draw->screen && draw->type == ODYSSEY_GEM_TYPE_COLOR));
	u32 w[ARRAY_SIZE(odsy_flush) + 2 + ARRAY_SIZE(odsy_pre) + 4 + CLIP_PUSH_DW], n = 0;
	int ret;

	lockdep_assert_held(&odsy->submit_lock);
	if (!force && odsy->sel_valid && odsy->sel_s == s && odsy->sel_d == d &&
	    odsy->sel_r == r && odsy->sel_draw == draw && odsy->sel_read == read &&
	    odsy->sel_serial == serial && !(win && odsy->clip_dirty))
		return 0;
	/* batches before still draw with the old select */
	odsy_stat(odsy, ODSY_ST_SELECT, 1);
	if (!odsy_fence_passed(odsy, ODSY_PORT_USER, odsy->emitted[ODSY_PORT_USER])) {
		ktime_t t0 = ktime_get();

		ret = odsy_fence_wait(odsy, ODSY_PORT_USER, odsy->emitted[ODSY_PORT_USER], -1);
		odsy_stat(odsy, ODSY_ST_SELECT_WAIT, 1);
		odsy_stat(odsy, ODSY_ST_SELECT_WAIT_NS, ktime_to_ns(ktime_sub(ktime_get(), t0)));
		if (ret)
			return ret;
	}
	memcpy(w, odsy_flush, sizeof(odsy_flush));
	n = ARRAY_SIZE(odsy_flush);
	w[n++] = CMD_SELECT;
	w[n++] = s;
	memcpy(w + n, odsy_pre, sizeof(odsy_pre));
	n += ARRAY_SIZE(odsy_pre);
	w[n++] = CMD_DRAW_BASE;
	w[n++] = d;
	w[n++] = CMD_READ_BASE;
	w[n++] = r;
	if (win)
		n += odsy_clip_push(odsy, draw, read, d, r, w + n);
	else if (odsy->sel_win)
		n += odsy_clip_reset(odsy, draw, w + n);
	ret = odsy_fence_room(odsy, ODSY_PORT_KERNEL);
	if (!ret)
		ret = odsy_kport_write(odsy, w, n);
	if (!ret)
		ret = odsy_fence_emit(odsy, ODSY_PORT_KERNEL, NULL);
	if (ret) {
		odsy->sel_valid = false;
		odsy->sel_win |= win;
		return ret;
	}
	odsy->sel_valid = true;
	odsy->sel_win = win;
	odsy->sel_s = s;
	odsy->sel_d = d;
	odsy->sel_r = r;
	odsy->sel_draw = draw;
	odsy->sel_read = read;
	odsy->sel_serial = serial;
	if (win)
		odsy->clip_dirty = false;
	return 0;
}

void odsy_select_invalidate(struct odsy_device *odsy)
{
	odsy->sel_valid = false;
}

/*
 * DID planes, the odsyClearPlanes DID path as traced (X ref "ClearPlanes DID
 * path", T): 0x10404 0x80000, 0x10424 3, 0xce80cc08 {0, 0, 0}, colour
 * 0xc580c406 {did << 3}, plane mask 0x11023 {0xf8 << 12, 1, 0, 0xff}, logic
 * op 0x10422 3, the drawable bracket on the overlay buffer 0x11017 {overlay
 * base, pitch, 0x20080080, 0} / {.., 0, 0} / {.., 0x20880080, 0} /
 * {.., 0x20080080, 0} with the traced preambles, one QUADS per rectangle in
 * screen coordinates.  X's clip is the full screen there: the root clip
 * words go first (a window clip may be loaded).  User port batch from the
 * kernel; the client state it clobbers comes back with the next restore
 * stream.
 */
static u32 odsy_put(u32 *w, u32 n, const u32 *src, u32 cnt)
{
	memcpy(w + n, src, cnt * sizeof(u32));
	return n + cnt;
}

/*
 * odsyInitDefaultHW at Xsgi's start (variants §5a step 6; x-scene for
 * 1280x1024, T): GE and raster state, the drawable bracket and screen clip,
 * then odsyClearPlanes of the main layer (colour 0, plane mask 0x00ff0ff0,
 * select 3, w2 0x20406d50) and of the whole overlay byte (mask 0xff << 12,
 * select 0xf, w2 0x20080080), each one full-screen quad.  The 503 words
 * equal both traces with the set's bases and size; for the set our
 * ConfigFb made (depth code 3).
 */
static const u32 odsy_idhw_state[] = {
	0x20008003, 0x21008010, 0x22008000, 0x23008002, 0x2400800c, 0x2500800e, 0x27008000, 0x28008000,
	0x290080d6, 0x2a0080e0, 0x2c0080ea, 0x2e008380, 0x2f008000, 0x30008000, 0x31008000, 0x32008000,
	0x33008000, 0x34008000, 0x35008000, 0x310081e0,
	0x9080bda2, 0x3f800000, 0x3f000000, 0xbf800000, 0x00000000, 0x4e000000, 0x40400000, 0x4e000000,
	0x4d000000, 0, 0, 0, 0, 0, 0, 0, 0,
	0x34008000,
	0x9080bdc8, 0x3f800000, 0, 0, 0x3f000000, 0, 0x3f800000, 0, 0x3f000000, 0, 0, 0x3f800000,
	0, 0, 0, 0, 0x3f800000,
	0x34008010,
	0x908091df, 0, 0, 0, 0x3f800000,
	0x34008000,
	0x00010845, 0, 0x000076ff,
	0x00010452, 0x01ffffff,
	0x00010841, 0, 0,
	0x00010443, 0xfa, 0x00010046, 0x00010046, 0x00010019, 0x00010443, 0x96, 0x00010046,
	0x00010046, 0x00010046, 0x00010046, 0x00010443, 0xfa, 0x00010046, 0x00010046,
	0x00010840, 0, 0,
	0x00011c16, 0, 0, 0, 0, 0x03000000, 0, 0,
	0x0001141b, 1, 0, 0, 0, 0,
	0x00010405, 0x2000,
	0x00013c38, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0x0001203b, 0x1000, 0, 0x1000, 0, 0x1000, 0, 0x1000, 0,
	0x00010415, 0xa,
	0x0001084a, 0x80, 0x80,
	0x00010443, 0xfa, 0x00010046, 0x00010046, 0x00010019, 0x00010443, 0x96, 0x00010046,
	0x00010046, 0x00010046, 0x00010046, 0x00010443, 0xfa, 0x00010046, 0x00010046,
	0x00010424, 3,
	0x00010443, 0x96, 0x00010046, 0x00010046, 0x00010046, 0x00010046, 0x00010443, 0xfa,
	0x00010046, 0x00010046,
	0x00010451, 1,
	0x00010443, 0xfa, 0x00010046, 0x00010046, 0x00010019, 0x00010443, 0x96, 0x00010046,
	0x00010046, 0x00010046, 0x00010046, 0x00010443, 0xfa, 0x00010046, 0x00010046,
};

static u32 odsy_put_drawable(struct odsy_device *odsy, u32 *w, u32 n, u32 w2)
{
	w[n++] = 0x00011017;
	w[n++] = odsy->ovl_base;
	w[n++] = odsy->scan_pitch16;
	w[n++] = w2;
	w[n++] = 0;
	return n;
}

static int odsy_did_paint(struct odsy_device *odsy, const struct drm_odyssey_rect *rc, u32 nr,
			  int did, bool clip)
{
	static const u32 short_pre[] = { 0x00010443, 0xfa, 0x00010046, 0x00010046 };
	u32 *w, n = 0, i, seq;
	int ret;

	lockdep_assert_held(&odsy->submit_lock);
	if (!nr || !odsy->ovl_base || READ_ONCE(odsy->dead) || READ_ONCE(odsy->gone))
		return 0;
	if (nr > ODSY_MAX_RECTS)
		return -E2BIG;
	w = kvmalloc_array(ARRAY_SIZE(odsy_idhw_state) + 200 + 15 * (size_t)nr + 3, sizeof(u32),
			   GFP_KERNEL);
	if (!w)
		return -ENOMEM;
	/*
	 * X's default GE and raster state and the scissor off (texture ref, T)
	 * first: IRIX paints in the X context, here the last client's state
	 */
	n = odsy_put(w, 0, odsy_idhw_state, ARRAY_SIZE(odsy_idhw_state));
	w[n++] = 0x0001081d;
	w[n++] = 0xfff;
	w[n++] = 0xfff;
	if (clip)
		n += odsy_clip_reset(odsy, NULL, w + n);
	n = odsy_put(w, n, short_pre, ARRAY_SIZE(short_pre));
	w[n++] = 0x00010404;
	w[n++] = 0x00080000;
	/* the integer vertex format of X's context, as odsyInitDefaultHW's DID clear */
	w[n++] = 0x22008001;
	w[n++] = 0x23008003;
	n = odsy_put(w, n, odsy_flush, ARRAY_SIZE(odsy_flush));
	w[n++] = CMD_SELECT;
	w[n++] = 3;
	n = odsy_put(w, n, odsy_pre, ARRAY_SIZE(odsy_pre));
	w[n++] = 0xce80cc08;
	w[n++] = 0;
	w[n++] = 0;
	w[n++] = 0;
	/* main-layer DIDs in bits 7..3, overlay DIDs 32..39 in bits 2..0 (X ref, T) */
	w[n++] = 0xc580c406;
	w[n++] = did < 32 ? did << 3 : did & 7;
	w[n++] = 0x00011023;
	w[n++] = (did < 32 ? 0xf8 : 0x07) << 12;
	w[n++] = 1;
	w[n++] = 0;
	w[n++] = 0xff;
	w[n++] = 0x00010422;
	w[n++] = 3;
	n = odsy_put(w, n, odsy_flush, ARRAY_SIZE(odsy_flush));
	n = odsy_put_drawable(odsy, w, n, 0x20080080);
	n = odsy_put(w, n, odsy_pre, ARRAY_SIZE(odsy_pre));
	n = odsy_put_drawable(odsy, w, n, 0);
	n = odsy_put_drawable(odsy, w, n, 0x20880080);
	n = odsy_put(w, n, odsy_flush, ARRAY_SIZE(odsy_flush));
	n = odsy_put_drawable(odsy, w, n, 0x20080080);
	n = odsy_put(w, n, odsy_pre, ARRAY_SIZE(odsy_pre));
	for (i = 0; i < nr; i++) {
		s32 x1 = clamp_t(s32, rc[i].x1, 0, odsy->prom_w), y1 = clamp_t(s32, rc[i].y1, 0, odsy->prom_h);
		s32 x2 = clamp_t(s32, rc[i].x2, 0, odsy->prom_w), y2 = clamp_t(s32, rc[i].y2, 0, odsy->prom_h);

		if (x2 <= x1 || y2 <= y1)
			continue;
		w[n++] = CMD_BEGIN;
		w[n++] = 7;
		w[n++] = 0x8080c800;
		w[n++] = x1;
		w[n++] = y1;
		w[n++] = 0x8080c800;
		w[n++] = x1;
		w[n++] = y2;
		w[n++] = 0x8080c800;
		w[n++] = x2;
		w[n++] = y2;
		w[n++] = 0x8080c800;
		w[n++] = x2;
		w[n++] = y1;
		w[n++] = CMD_END;
	}
	ret = odsy_fence_wait(odsy, ODSY_PORT_KERNEL, odsy->emitted[ODSY_PORT_KERNEL], -1);
	if (!ret)
		ret = odsy_fence_room(odsy, ODSY_PORT_USER);
	if (!ret) {
		seq = odsy->emitted[ODSY_PORT_USER] + 1;
		w[n++] = CMD_TOKEN;
		w[n++] = odsy_slot_word(odsy, ODSY_PORT_USER);
		w[n++] = seq & 0xffff;
		odsy_fence_advance(odsy, ODSY_PORT_USER, seq);
		ret = odsy_uport_write(odsy, w, n);
	}
	kvfree(w);
	/* the next batch restores its context and selects again */
	odsy->cur_ctx = 0;
	odsy->sel_valid = false;
	odsy->clip_dirty = true;
	return ret;
}

/* an IEEE single holding a pixel coordinate as integer (no FPU use in the kernel) */
static s32 odsy_f2i(u32 b)
{
	s32 e = (s32)((b >> 23) & 0xff) - 150, v;
	u32 m = (b & 0x7fffff) | 0x800000;

	if (((b >> 23) & 0xff) < 127)
		return 0;
	v = e >= 0 ? (s32)(e > 7 ? 0x7fffffff : m << e) : (s32)(m >> -e);
	return b >> 31 ? -v : v;
}

static u32 odsy_i2f(s32 v)
{
	u32 a = v < 0 ? -v : v, p;

	if (!a)
		return 0;
	p = fls(a) - 1;
	a = p > 23 ? a >> (p - 23) : a << (23 - p);
	return (v < 0 ? BIT(31) : 0) | (127 + p) << 23 | (a & 0x7fffff);
}

/* Begin 0x0a, the fast clear rectangle, End at w[i] */
static bool odsy_fast_clear_at(const u32 *w, u32 i, u32 n)
{
	return i + 14 <= n && w[i] == CMD_BEGIN && w[i + 1] == 0x0a &&
	       w[i + 2] == CMD_FAST_CLEAR && w[i + 13] == CMD_END;
}

/*
 * Fast clear strips (Begin 0x0a, 0x8f80a92f) ignore the DID compare of a
 * window with more than four visible rectangles (only the 0x1204b slots
 * clip them): each strip goes again per visible rectangle it meets, a
 * flush between them as between the strips.  Returns the stream to submit
 * (w, or a new one with the same pre words in front; ndw updated), NULL
 * when out of memory; the caller holds submit_lock.
 */
u32 *odsy_fast_clear_clip(struct odsy_device *odsy, struct odsy_bo *draw, u32 *w, u32 pre,
			  u32 *ndw)
{
	const u32 *s = w + pre, n = *ndw;
	const struct drm_odyssey_rect *rc;
	struct drm_odyssey_rect tmp;
	u32 nr, i, j, k, o, nf = 0, *out;

	if (!draw || !draw->win)
		return w;
	rc = odsy_win_rects(draw->win, &tmp, &nr);
	if (nr <= 4)
		return w;
	for (i = 0; i < n; i += 1 + CMD_COUNT(s[i]))
		nf += odsy_fast_clear_at(s, i, n);
	if (!nf)
		return w;
	out = kvmalloc_array(pre + n + (size_t)nf * nr * (14 + ARRAY_SIZE(odsy_flush)) + 3,
			     sizeof(u32), GFP_KERNEL);
	if (!out)
		return NULL;
	o = pre;
	for (i = 0; i < n;) {
		const u32 len = 1 + CMD_COUNT(s[i]);
		bool first = true;

		if (!odsy_fast_clear_at(s, i, n)) {
			for (j = 0; j < len && i + j < n; j++)
				out[o++] = s[i + j];
			i += len;
			continue;
		}
		/* strips are window relative (origin 0x10841), the rectangles absolute */
		for (k = 0; k < nr; k++) {
			const s32 wx = draw->win->x, wy = draw->win->y;
			s32 x0 = max_t(s32, odsy_f2i(s[i + 7]), rc[k].x1 - wx);
			s32 y0 = max_t(s32, odsy_f2i(s[i + 8]), rc[k].y1 - wy);
			s32 x1 = min_t(s32, odsy_f2i(s[i + 10]), rc[k].x2 - wx);
			s32 y1 = min_t(s32, odsy_f2i(s[i + 11]), rc[k].y2 - wy);

			if (x1 <= x0 || y1 <= y0)
				continue;
			if (!first)
				o = odsy_put(out, o, odsy_flush, ARRAY_SIZE(odsy_flush));
			first = false;
			for (j = 0; j < 14; j++)
				out[o++] = s[i + j];
			out[o - 14 + 7] = odsy_i2f(x0);
			out[o - 14 + 8] = odsy_i2f(y0);
			out[o - 14 + 10] = odsy_i2f(x1);
			out[o - 14 + 11] = odsy_i2f(y1);
		}
		i += 14;
	}
	*ndw = o - pre;
	return out;
}

/* a - b as up to four rectangles appended to out */
static u32 odsy_rect_sub(const struct drm_odyssey_rect *a, const struct drm_odyssey_rect *b,
			 struct drm_odyssey_rect *out)
{
	struct drm_odyssey_rect r = *a;
	u32 n = 0;

	if (b->x2 <= a->x1 || b->x1 >= a->x2 || b->y2 <= a->y1 || b->y1 >= a->y2) {
		out[n++] = *a;
		return n;
	}
	if (b->y1 > r.y1) {
		out[n++] = (struct drm_odyssey_rect){ r.x1, r.y1, r.x2, b->y1 };
		r.y1 = b->y1;
	}
	if (b->y2 < r.y2) {
		out[n++] = (struct drm_odyssey_rect){ r.x1, b->y2, r.x2, r.y2 };
		r.y2 = b->y2;
	}
	if (b->x1 > r.x1)
		out[n++] = (struct drm_odyssey_rect){ r.x1, r.y1, b->x1, r.y2 };
	if (b->x2 < r.x2)
		out[n++] = (struct drm_odyssey_rect){ b->x2, r.y1, r.x2, r.y2 };
	return n;
}

/* region a minus region b, both rectangle lists; *out dynamically sized */
static int odsy_region_sub(const struct drm_odyssey_rect *a, u32 na,
			   const struct drm_odyssey_rect *b, u32 nb,
			   struct drm_odyssey_rect **out, u32 *nout)
{
	struct drm_odyssey_rect *cur, *next;
	u32 n = na, i, j, m;

	if (na > ODSY_MAX_RECTS)
		return -E2BIG;
	cur = kvmalloc_array(max(na, 1u), sizeof(*cur), GFP_KERNEL);
	if (!cur)
		return -ENOMEM;
	memcpy(cur, a, na * sizeof(*cur));
	for (j = 0; j < nb && n; j++) {
		/* each subtraction at most quadruples the pieces: keep them bounded */
		if (n > ODSY_MAX_RECTS) {
			kvfree(cur);
			return -E2BIG;
		}
		next = kvmalloc_array(4 * (size_t)n, sizeof(*next), GFP_KERNEL);
		if (!next) {
			kvfree(cur);
			return -ENOMEM;
		}
		for (i = 0, m = 0; i < n; i++)
			m += odsy_rect_sub(&cur[i], &b[j], next + m);
		kvfree(cur);
		cur = next;
		n = m;
		cond_resched();
	}
	*out = cur;
	*nout = n;
	return 0;
}

/* the intersection of a with the rectangles of b */
static int odsy_region_and(const struct drm_odyssey_rect *a, u32 na,
			   const struct drm_odyssey_rect *b, u32 nb,
			   struct drm_odyssey_rect **out, u32 *nout)
{
	struct drm_odyssey_rect *o;
	u32 i, j, n = 0;
	size_t prod;

	if (check_mul_overflow((size_t)na, (size_t)nb, &prod) || prod > 16 * ODSY_MAX_RECTS)
		return -E2BIG;
	o = kvmalloc_array(max_t(size_t, prod, 1), sizeof(*o), GFP_KERNEL);
	if (!o)
		return -ENOMEM;
	for (i = 0; i < na; i++, cond_resched())
		for (j = 0; j < nb; j++) {
			struct drm_odyssey_rect r = {
				max(a[i].x1, b[j].x1), max(a[i].y1, b[j].y1),
				min(a[i].x2, b[j].x2), min(a[i].y2, b[j].y2),
			};

			if (r.x2 > r.x1 && r.y2 > r.y1)
				o[n++] = r;
		}
	*out = o;
	*nout = n;
	return 0;
}

/*
 * The area a window gave up (old minus new) goes back to the root DID 0,
 * then to every other window whose current visible part covers it, so the
 * order of updates between windows does not matter.
 */
static int odsy_did_vacate(struct odsy_device *odsy, struct odsy_window *self,
			   const struct drm_odyssey_rect *old, u32 nold,
			   const struct drm_odyssey_rect *new, u32 nnew)
{
	struct drm_odyssey_rect *vac = NULL, *own, tmp;
	const struct drm_odyssey_rect *rc;
	struct odsy_window *w;
	u32 nvac = 0, nown, nr;
	int ret;

	ret = odsy_region_sub(old, nold, new, nnew, &vac, &nvac);
	if (!ret && nvac)
		ret = odsy_did_paint(odsy, vac, nvac, ODSY_ROOT_DID, true);
	list_for_each_entry(w, &odsy->windows, node) {
		if (ret || !nvac)
			break;
		if (w == self || w->did == ODSY_ROOT_DID)
			continue;
		rc = odsy_win_rects(w, &tmp, &nr);
		ret = odsy_region_and(vac, nvac, rc, nr, &own, &nown);
		if (ret)
			break;
		ret = odsy_did_paint(odsy, own, nown, w->did, true);
		kvfree(own);
	}
	kvfree(vac);
	return ret;
}

static u32 odsy_put_quad(u32 *w, u32 n, u32 x2, u32 y2)
{
	static const u32 q[] = { 0, 0, 0, 1, 1, 1, 1, 0 };
	u32 i;

	w[n++] = CMD_BEGIN;
	w[n++] = 7;
	for (i = 0; i < 4; i++) {
		w[n++] = 0x8080c800;
		w[n++] = q[2 * i] ? x2 : 0;
		w[n++] = q[2 * i + 1] ? y2 : 0;
	}
	w[n++] = CMD_END;
	return n;
}

static u32 odsy_put_bracket(u32 *w, u32 n, u32 base, u32 pitch, u32 w2)
{
	static const u32 d[4][2] = { { 0, 0 }, { 1, 0 }, { 0, 0x00800000 }, { 2, 0 } };
	u32 i;

	/* drawable, pre, w2 = 0, w2 | 0x800000, flush, drawable, pre */
	for (i = 0; i < 4; i++) {
		w[n++] = 0x00011017;
		w[n++] = base;
		w[n++] = pitch;
		w[n++] = d[i][0] == 1 ? 0 : w2 | d[i][1];
		w[n++] = 0;
		if (i == 0 || i == 3)
			n = odsy_put(w, n, odsy_pre, ARRAY_SIZE(odsy_pre));
		if (i == 2)
			n = odsy_put(w, n, odsy_flush, ARRAY_SIZE(odsy_flush));
	}
	return n;
}


/* a kernel batch on the user port with its token; the next client batch restores and selects */
static int odsy_kernel_uport_batch(struct odsy_device *odsy, u32 *w, u32 n)
{
	u32 seq;
	int ret;

	ret = odsy_fence_wait(odsy, ODSY_PORT_KERNEL, odsy->emitted[ODSY_PORT_KERNEL], -1);
	if (!ret)
		ret = odsy_fence_room(odsy, ODSY_PORT_USER);
	if (!ret) {
		seq = odsy->emitted[ODSY_PORT_USER] + 1;
		w[n++] = CMD_TOKEN;
		w[n++] = odsy_slot_word(odsy, ODSY_PORT_USER);
		w[n++] = seq & 0xffff;
		odsy_fence_advance(odsy, ODSY_PORT_USER, seq);
		ret = odsy_uport_write(odsy, w, n);
	}
	odsy->cur_ctx = 0;
	odsy->sel_valid = false;
	odsy->clip_dirty = true;
	return ret;
}

/* state, bracket 55, clip 11, two clears 258, token 3 */
#define IDHW_WORDS	(ARRAY_SIZE(odsy_idhw_state) + 55 + 11 + 258 + 3)

void odsy_init_default_hw(struct odsy_device *odsy)
{
	static const u32 short_pre[] = { 0x00010443, 0xfa, 0x00010046, 0x00010046 };
	u32 *w, n, i, wd = odsy->prom_w, ht = odsy->prom_h;
	int ret = -ENOMEM;

	if (!odsy->ovl_base || READ_ONCE(odsy->dead) || READ_ONCE(odsy->gone))
		return;
	w = kvmalloc_array(IDHW_WORDS, sizeof(u32), GFP_KERNEL);
	if (!w)
		goto out;
	n = odsy_put(w, 0, odsy_idhw_state, ARRAY_SIZE(odsy_idhw_state));
	n = odsy_put_bracket(w, n, odsy->scan_base, odsy->scan_pitch16, 0);
	w[n++] = 0x0001204b;
	w[n++] = 0;
	w[n++] = (wd - 1) << 12 | (ht - 1);
	for (i = 0; i < 3; i++) {
		w[n++] = 0xffffff;
		w[n++] = 0;
	}
	w[n++] = 0x0001044c;
	w[n++] = 0;
	w[n++] = 0x00010404;
	w[n++] = 0x00100000;
	w[n++] = 0xc580cc08;
	w[n++] = 0;
	w[n++] = 0;
	w[n++] = 0;
	w[n++] = 0x00011023;
	w[n++] = 0x00ff0ff0;
	w[n++] = 0x00ff0ff0;
	w[n++] = 0;
	w[n++] = 0xff;
	w[n++] = 0x00010422;
	w[n++] = 3;
	n = odsy_put(w, n, odsy_flush, ARRAY_SIZE(odsy_flush));
	w[n++] = CMD_SELECT;
	w[n++] = 3;
	n = odsy_put(w, n, odsy_pre, ARRAY_SIZE(odsy_pre));
	n = odsy_put(w, n, odsy_flush, ARRAY_SIZE(odsy_flush));
	n = odsy_put_bracket(w, n, odsy->scan_base, odsy->scan_pitch16, 0x20406d50);
	n = odsy_put_quad(w, n, wd, ht);
	n = odsy_put(w, n, short_pre, ARRAY_SIZE(short_pre));
	w[n++] = 0x00010404;
	w[n++] = 0x00080000;
	w[n++] = 0x22008001;
	w[n++] = 0x23008003;
	w[n++] = 0xce80cc08;
	w[n++] = 0;
	w[n++] = 0;
	w[n++] = 0;
	w[n++] = 0xc580c406;
	w[n++] = 0;
	w[n++] = 0x00011023;
	w[n++] = 0xff << 12;
	w[n++] = 1;
	w[n++] = 0;
	w[n++] = 0xff;
	w[n++] = 0x00010422;
	w[n++] = 3;
	n = odsy_put(w, n, odsy_flush, ARRAY_SIZE(odsy_flush));
	w[n++] = CMD_SELECT;
	w[n++] = 0xf;
	n = odsy_put(w, n, odsy_pre, ARRAY_SIZE(odsy_pre));
	n = odsy_put(w, n, odsy_flush, ARRAY_SIZE(odsy_flush));
	n = odsy_put_bracket(w, n, odsy->ovl_base, odsy->scan_pitch16, 0x20080080);
	n = odsy_put_quad(w, n, wd, ht);
	odsy_board_lock(odsy, NULL);
	ret = n + 3 <= IDHW_WORDS ? odsy_kernel_uport_batch(odsy, w, n) : -E2BIG;
	mutex_unlock(&odsy->submit_lock);
	kvfree(w);
out:
	if (ret)
		drm_warn(&odsy->drm, "plane clears failed (%d)\n", ret);
}

/* X init's odsyClearPlanes: the whole screen to DID 0 (the PROM's set) */
void odsy_did_clear_screen(struct odsy_device *odsy)
{
	struct drm_odyssey_rect all = { 0, 0, odsy->prom_w, odsy->prom_h };

	odsy_board_lock(odsy, NULL);
	if (odsy_did_paint(odsy, &all, 1, ODSY_ROOT_DID, true))
		drm_warn(&odsy->drm, "DID plane clear failed\n");
	mutex_unlock(&odsy->submit_lock);
}

/* the root window's realize: DID path, the clip InitDefaultHW loaded (variants §5a step 11) */
void odsy_root_did_clear(struct odsy_device *odsy)
{
	struct drm_odyssey_rect all = { 0, 0, odsy->prom_w, odsy->prom_h };

	odsy_board_lock(odsy, NULL);
	if (odsy_did_paint(odsy, &all, 1, ODSY_ROOT_DID, false))
		drm_warn(&odsy->drm, "root DID clear failed\n");
	mutex_unlock(&odsy->submit_lock);
}

/* X start's odsyBlackCmap: op 7 at LUT 0, 0x1a00 zero words, the 0x70000000 pad (CMAP §2b, T) */
void odsy_black_cmap(struct odsy_device *odsy)
{
	u32 nb = 1 + 0x1a00 + 1, *b;

	b = kvcalloc(nb, sizeof(*b), GFP_KERNEL);
	if (!b)
		return;
	b[0] = DBE_HDR(7, 0, 0x1a00);
	b[nb - 1] = DBE_HDR(7, 0, 0);
	mutex_lock(&odsy->hw_lock);
	if (odsy_dbe_stream(odsy, b, nb))
		drm_warn(&odsy->drm, "colormap clear failed\n");
	mutex_unlock(&odsy->hw_lock);
	kvfree(b);
}

/* reserved DIDs of the start table: 0..0x13 on the 8-byte set, 0..0x17 else (variants §5f, T) */
static u32 odsy_did_reserved(struct odsy_device *odsy)
{
	return odsy->scan_depth == 2 ? 0x14 : 0x18;
}

/*
 * BRDMGRsetDpyMode at X start (MEM §2b.3, variants §5a/§5d, T): DIDs
 * 0..0x0e are common, 0x0f.. hold the layer's double-buffered and stereo
 * visuals (5 on the 8-byte set, 9 else).
 */
void odsy_dpy_mode_table(struct odsy_device *odsy)
{
	static const u32 main_did[] = {
		0x4b5f00, 0x4b5f10, 0x4b5f20, 0x4b5f30, 0x4b5100, 0x4b5c00, 0x4b4600, 0x520e00,
		0x4b59a6, 0x4b57a6, 0x5215a6, 0x5213a6, 0x600da6, 0x521590, 0x4b5f01,
	};
	static const u32 db8[] = { 0x521101, 0x521c01, 0x520601, 0x5219a7, 0x5217a7 };
	static const u32 db16[] = {
		0x965101, 0x965c01, 0x964601, 0x9659a7, 0x9657a7, 0x9655a6, 0x9653a6, 0xa40da6, 0x964e00,
	};
	static const u32 ovl_did[] = { 0xa1, 0xa9, 0xb1, 0xbb, 0xc3 };
	bool b8 = odsy->scan_depth == 2;
	const u32 *db = b8 ? db8 : db16;
	u32 i, ndb = b8 ? ARRAY_SIZE(db8) : ARRAY_SIZE(db16);

	mutex_lock(&odsy->hw_lock);
	for (i = 0; i < ARRAY_SIZE(main_did); i++)
		odsy_dbe_op7(odsy, DBE_DPY_MODE(i), main_did[i]);
	for (i = 0; i < ndb; i++)
		odsy_dbe_op7(odsy, DBE_DPY_MODE(ARRAY_SIZE(main_did) + i), db[i]);
	for (i = 0; i < ARRAY_SIZE(ovl_did); i++)
		odsy_dbe_op7(odsy, DBE_DPY_MODE(ODSY_OVL_DID + i), ovl_did[i]);
	mutex_unlock(&odsy->hw_lock);
	odsy->root_db_mode = false;
}

/*
 * Full-screen flips toggle the root's DID (I: the vendor never flips the
 * root): before the first flip it gets the layer's double-buffered TrueColor
 * word, which on the 8-byte set is the root word itself (variants §5f).
 */
void odsy_root_flip_mode(struct odsy_device *odsy)
{
	if (odsy->root_db_mode)
		return;
	mutex_lock(&odsy->hw_lock);
	odsy_dbe_op7(odsy, DBE_DPY_MODE(ODSY_ROOT_DID),
		     odsy->scan_depth == 2 ? ODSY_DPY_MODE_TC : ODSY_DPY_MODE_TC_DB16);
	mutex_unlock(&odsy->hw_lock);
	odsy->root_db_mode = true;
}

/*
 * A swap pending, or a frame of file's ended that no swap took yet.  A
 * swap that waits for file's next frame end does not hold file (it toggles
 * after that frame: the one before is not shown).
 */
static bool odsy_window_held(struct odsy_window *win, struct drm_file *file)
{
	const struct odsy_swap *sw = READ_ONCE(win->swap);
	const bool own = READ_ONCE(win->fe_file) == file;

	return (sw && !(own && READ_ONCE(sw->wait_fe))) || (own && READ_ONCE(win->fe_pending));
}

/*
 * The vendor keeps a client unmapped until its swap completed.  After a
 * FRAME_END the client waits for the swap X asks for; a frame end that no
 * swap takes within 250 ms (blit swap, failed request) is dropped.
 */
int odsy_window_wait_swap(struct odsy_device *odsy, struct odsy_bo *bo, struct drm_file *file)
{
	struct odsy_window *win;
	unsigned long flags;
	ktime_t t0;
	long t;

	if (!bo || !(win = bo->win) || !odsy_window_held(win, file))
		return 0;
	t0 = ktime_get();
	t = wait_event_interruptible_timeout(odsy->swap_wq, !odsy_window_held(win, file), HZ / 4);
	if (!t) {
		spin_lock_irqsave(&odsy->flip_lock, flags);
		if (!win->swap && win->fe_file == file && win->fe_pending) {
			win->fe_pending = 0;
			odsy_stat(odsy, ODSY_ST_FE_DROPPED, 1);
		}
		spin_unlock_irqrestore(&odsy->flip_lock, flags);
		t = wait_event_interruptible_timeout(odsy->swap_wq, !READ_ONCE(win->swap), HZ);
	}
	odsy_stat(odsy, ODSY_ST_WIN_WAITS, 1);
	odsy_stat(odsy, ODSY_ST_WIN_WAIT_US, ktime_us_delta(ktime_get(), t0));
	if (t < 0)
		return t;
	return t ? 0 : -EBUSY;
}

/*
 * A FRAME_END batch of file into bo's window passed the port with token
 * seq: a swap already asked for toggles after it, else the next one takes
 * the frame without waiting.
 */
void odsy_window_frame_end(struct odsy_device *odsy, struct odsy_bo *bo, struct drm_file *file, u64 seq)
{
	struct odsy_window *win = bo ? bo->win : NULL;
	struct odsy_swap *sw;
	unsigned long flags;

	if (!win)
		return;
	spin_lock_irqsave(&odsy->flip_lock, flags);
	win->fe_file = file;
	/* the oldest swap asked for before its frame ended */
	list_for_each_entry(sw, &win->queue, wnode) {
		if (sw->wait_fe) {
			sw->seq = seq;
			sw->wait_fe = false;
			odsy_stat(odsy, ODSY_ST_FE_BEFORE, 1);
			spin_unlock_irqrestore(&odsy->flip_lock, flags);
			return;
		}
	}
	win->fe_pending++;
	spin_unlock_irqrestore(&odsy->flip_lock, flags);
}

int odsy_ioctl_swap(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct odsy_device *odsy = to_odsy(drm);
	struct drm_odyssey_swap *a = data;
	struct drm_gem_object *obj;
	struct odsy_window *win;
	struct odsy_swap_event *ev;
	struct odsy_swap *sw;
	unsigned long flags;
	int ret;

	if (a->flags & ~ODYSSEY_SWAP_IMMEDIATE)
		return -EINVAL;
	if (a->flags & ODYSSEY_SWAP_IMMEDIATE)
		a->target_msc = 0;
	/* a swap far in the future would pin its window and the vblank */
	if (a->target_msc > drm_crtc_vblank_count(&odsy->crtc) + (1ull << 20))
		return -EINVAL;
	obj = drm_gem_object_lookup(file, a->handle);
	if (!obj)
		return -ENOENT;
	win = odsy_is_board(obj) ? to_odsy_bo(obj)->win : NULL;
	if (!win || win->did == ODSY_ROOT_DID || !(win->flags & ODYSSEY_WINDOW_DOUBLE)) {
		ret = -EINVAL;
		goto err_obj;
	}
	sw = kzalloc(sizeof(*sw), GFP_KERNEL);
	ev = kzalloc(sizeof(*ev), GFP_KERNEL);
	if (!sw || !ev) {
		kfree(sw);
		kfree(ev);
		ret = -ENOMEM;
		goto err_obj;
	}
	sw->bo = to_odsy_bo(obj);
	INIT_LIST_HEAD(&sw->wnode);
	sw->file = file;
	sw->target_msc = a->target_msc;
	sw->immediate = a->flags & ODYSSEY_SWAP_IMMEDIATE;
	sw->t_queue = ktime_get();
	ev->event.base.type = DRM_ODYSSEY_EVENT_SWAP;
	ev->event.base.length = sizeof(ev->event);
	ev->event.user_data = a->user_data;
	ret = drm_event_reserve_init(drm, file, &ev->base, &ev->event.base);
	if (ret) {
		kfree(ev);
		kfree(sw);
		goto err_obj;
	}
	sw->ev = ev;
	ret = drm_crtc_vblank_get(&odsy->crtc);
	if (ret)
		goto err_event;

	/* the toggle waits for this token: it follows the window's last batch */
	odsy_board_lock(odsy, NULL);
	spin_lock_irqsave(&odsy->flip_lock, flags);
	/* queued behind the pending ones: a client ending frames asks before its last one showed */
	ret = win->nqueued >= 3 || (win->swap && !win->fe_file) ? -EBUSY : 0;
	if (!ret) {
		list_add_tail(&sw->wnode, &win->queue);
		win->nqueued++;
		if (!win->swap)
			win->swap = sw;
		/* a client ending its frames: this swap is for its last frame end, or its next one */
		if (win->fe_file && win->fe_pending) {
			win->fe_pending--;
			odsy_stat(odsy, ODSY_ST_FE_AFTER, 1);
		} else if (win->fe_file) {
			sw->wait_fe = true;
		}
	}
	spin_unlock_irqrestore(&odsy->flip_lock, flags);
	if (!ret) {
		ret = odsy_fence_emit(odsy, ODSY_PORT_USER, &sw->seq);
		if (ret) {
			spin_lock_irqsave(&odsy->flip_lock, flags);
			odsy_swap_dequeue(sw);
			spin_unlock_irqrestore(&odsy->flip_lock, flags);
		}
	}
	mutex_unlock(&odsy->submit_lock);
	if (ret)
		goto err_vblank;
	spin_lock_irqsave(&odsy->flip_lock, flags);
	list_add_tail(&sw->node, &odsy->swaps);
	spin_unlock_irqrestore(&odsy->flip_lock, flags);
	if (odsy_swap_poll && !hrtimer_active(&odsy->swap_poll))
		hrtimer_start(&odsy->swap_poll, ns_to_ktime(500 * NSEC_PER_USEC), HRTIMER_MODE_REL);
	return 0;

err_vblank:
	drm_crtc_vblank_put(&odsy->crtc);
err_event:
	drm_event_cancel_free(drm, &ev->base);
	kfree(sw);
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
static bool odsy_window_swaps(struct odsy_device *odsy, bool tick)
{
	struct drm_device *drm = &odsy->drm;
	struct odsy_swap *sw, *tmp;
	unsigned long flags;
	bool done_any = false, more;
	ktime_t now;
	u64 msc;

	msc = drm_crtc_vblank_count_and_time(&odsy->crtc, &now);
	spin_lock_irqsave(&odsy->flip_lock, flags);
	list_for_each_entry_safe(sw, tmp, &odsy->swaps, node) {
		struct odsy_window *win = sw->bo->win;
		u32 bit = BIT(win->did), state;
		bool done;

		if (!sw->toggled) {
			/* one toggle in flight per window, in request order */
			if (sw != win->swap)
				continue;
			/* the frame end did not come within 250 ms: the batches so far */
			if (sw->wait_fe && ktime_us_delta(ktime_get(), sw->t_queue) > 250000) {
				sw->wait_fe = false;
				odsy_stat(odsy, ODSY_ST_FE_DROPPED, 1);
			}
			if (sw->wait_fe || msc < sw->target_msc ||
			    !odsy_fence_passed(odsy, ODSY_PORT_USER, sw->seq))
				continue;
			sw->expect = (odsy_rd(odsy, ODSY_SWAP_STATE) & bit) ^ bit;
			/*
			 * decoupled swap (odsySwapBuffer with the slot's immediate
			 * bit, cursor reference 3h, T): +0x10c4 shows B, +0x10cc A,
			 * complete at the write, no +0x10b4 toggle
			 */
			if (sw->immediate) {
				odsy_wr(odsy, sw->expect ? ODSY_SWAP_SET : ODSY_SWAP_CLR, bit);
				odsy_stat(odsy, ODSY_ST_SWAP_IMM, 1);
				/* when the board applies it is open (3h item 7) */
				if ((odsy_rd(odsy, ODSY_SWAP_STATE) & bit) == sw->expect)
					odsy_stat(odsy, ODSY_ST_SWAP_IMM_AT_ONCE, 1);
				sw->t_toggle = ktime_get();
				odsy_stat(odsy, ODSY_ST_SWAP_QUEUE_US,
					  ktime_us_delta(sw->t_toggle, sw->t_queue));
				state = sw->expect;
				done = true;
				goto complete;
			}
			odsy_wr(odsy, ODSY_SWAP_TOGGLE, bit);
			sw->toggled = true;
			sw->t_toggle = ktime_get();
			odsy_stat(odsy, ODSY_ST_SWAP_QUEUE_US, ktime_us_delta(sw->t_toggle, sw->t_queue));
			continue;
		}
		state = odsy_rd(odsy, ODSY_SWAP_STATE) & bit;
		done = state == sw->expect;
		/* between retraces only completions: the retry count is per retrace */
		if (!done && !tick)
			continue;
		sw->waited += tick;
		if (!done && sw->waited < 301) {
			if (sw->waited % 2 == 0)
				odsy_wr(odsy, ODSY_SWAP_TOGGLE, bit);
			continue;
		}
		if (!done) {
			drm_warn_once(drm, "display state of DID %d does not follow +0x10b4\n", win->did);
			odsy_stat(odsy, ODSY_ST_SWAP_FORCED, 1);
		} else {
			s64 us = ktime_us_delta(ktime_get(), sw->t_toggle);

			odsy_stat(odsy, ODSY_ST_SWAPS, 1);
			odsy_stat(odsy, ODSY_ST_SWAP_US, us);
			odsy_stat(odsy, us < 1000 ? ODSY_ST_SWAP_LT1MS : us < 5000 ? ODSY_ST_SWAP_LT5MS :
					us < 17000 ? ODSY_ST_SWAP_LT17MS : ODSY_ST_SWAPS, us < 17000);
		}
complete:
		WRITE_ONCE(win->parity, !!state);
		sw->ev->event.msc = msc;
		sw->ev->event.ust = ktime_to_us(now);
		/* the event belongs to the DRM core from here on */
		spin_lock(&drm->event_lock);
		drm_send_event_timestamp_locked(drm, &sw->ev->base, now);
		spin_unlock(&drm->event_lock);
		sw->ev = NULL;
		odsy_swap_dequeue(sw);
		list_move_tail(&sw->node, &odsy->swaps_done);
		done_any = true;
	}
	more = !list_empty(&odsy->swaps);
	spin_unlock_irqrestore(&odsy->flip_lock, flags);
	if (done_any) {
		wake_up_all(&odsy->swap_wq);
		schedule_work(&odsy->swap_work);
	}
	return more;
}

/* the caller holds port_lock */
void odsy_window_vblank(struct odsy_device *odsy)
{
	odsy_window_swaps(odsy, true);
}

/*
 * Without the retrace interrupt the vblank timer alone made every swap take
 * two or three frames (fence, toggle, completion on separate ticks): while
 * swaps are pending, toggles and completions are polled every half ms.
 */
static enum hrtimer_restart odsy_swap_poll_fn(struct hrtimer *t)
{
	struct odsy_device *odsy = container_of(t, struct odsy_device, swap_poll);
	bool more = true;

	/* a burst chunk in flight: again in half a ms */
	if (spin_trylock(&odsy->port_lock)) {
		more = odsy_window_swaps(odsy, false);
		spin_unlock(&odsy->port_lock);
	}
	if (!more)
		return HRTIMER_NORESTART;
	hrtimer_forward_now(t, ns_to_ktime(500 * NSEC_PER_USEC));
	return HRTIMER_RESTART;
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
