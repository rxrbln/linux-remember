// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT KMS: CRTC, primary plane (shmem upload or board scanout),
 * VC3 cursor, DAC/13W3 connector with DDC.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/module.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_vblank_helper.h>

#include "impact_drv.h"

static bool retrace_locked;
module_param(retrace_locked, bool, 0444);
MODULE_PARM_DESC(retrace_locked, "Diagnostic: the retrace's flips and DID swaps from a work item under hw_lock instead of the vblank context, serialized with submissions (default off)");

static bool vblank_own_timer;
module_param(vblank_own_timer, bool, 0444);
MODULE_PARM_DESC(vblank_own_timer, "Vblank from the driver's own timer instead of DRM's vblank timer, whose enable waits for a running callback with vblank_time_lock held while that callback takes the lock on the other CPU (default off)");

static bool retrace_irq;
module_param(retrace_irq, bool, 0444);
MODULE_PARM_DESC(retrace_irq, "Vblank from the VC3 retrace interrupt; off: the DRM vblank timer, no VC3 access from the vblank path (default off)");

static bool cursor = true;
module_param(cursor, bool, 0444);
MODULE_PARM_DESC(cursor, "VC3 hardware cursor (sequence T, position transform S, ARGB to two colours I) (default on)");

/*
 * XRGB8888 and BGRX8888 (big-endian host order) converted on upload; RGBX8888
 * is the board word 0x00BBGGRR in memory order.  The others only as board
 * objects (no upload path): they select DID 0's XMAP mode; C8 last, offered
 * with cmap=1 only.
 */
static const u32 impact_primary_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_BGRX8888,
	DRM_FORMAT_RGBX8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_XRGB4444,
	DRM_FORMAT_XRGB1555,
	DRM_FORMAT_C8,
};

static bool impact_format_uploads(u32 format)
{
	return format == DRM_FORMAT_XRGB8888 || format == DRM_FORMAT_BGRX8888 ||
	       format == DRM_FORMAT_RGBX8888;
}

static const u32 impact_cursor_formats[] = {
	DRM_FORMAT_ARGB8888,
};

static bool impact_fb_is_board(struct drm_framebuffer *fb)
{
	return fb && fb->obj[0] && impact_bo_is_board(fb->obj[0]);
}

/* Displayed buffer of a DID: bit of the XMAP buffer mask (RE-PHASE2 §1) [I: DID 0 is the screen] */
void impact_show_bank(struct impact_device *p, u32 did, u32 bank, bool retrace)
{
	unsigned long flags;

	spin_lock_irqsave(&p->swap_lock, flags);
	if (p->did[did].bank != bank) {
		p->did[did].bank = bank;
		atomic64_inc(&p->did[did].gen);
		__impact_did_show(p, retrace ? 5 : 7);
	}
	spin_unlock_irqrestore(&p->swap_lock, flags);
}

static int impact_plane_begin_fb_access(struct drm_plane *plane, struct drm_plane_state *state)
{
	if (impact_fb_is_board(state->fb))
		return 0;
	return drm_gem_begin_shadow_fb_access(plane, state);
}

static void impact_plane_end_fb_access(struct drm_plane *plane, struct drm_plane_state *state)
{
	if (impact_fb_is_board(state->fb))
		return;
	drm_gem_end_shadow_fb_access(plane, state);
}

static int impact_primary_atomic_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *cs = NULL;
	struct impact_bo *bo;
	int ret;

	if (ps->crtc)
		cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	ret = drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING, false, false);
	if (ret || !ps->visible)
		return ret;
	if (!impact_fb_is_board(ps->fb))
		return impact_format_uploads(ps->fb->format->format) ? 0 : -EINVAL;

	/* board scanout: a whole screen bank (0/1) of DID 0 at the mode size */
	bo = to_impact_bo(ps->fb->obj[0]);
	if (bo->did || bo->bank >= 2 || bo->x || bo->y || bo->width != cs->mode.hdisplay ||
	    bo->height != cs->mode.vdisplay || ps->src_x || ps->src_y)
		return -EINVAL;
	return 0;
}

static void impact_primary_atomic_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct impact_device *p = to_impact(plane->dev);
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_shadow_plane_state *shadow = to_drm_shadow_plane_state(ps);
	struct drm_framebuffer *fb = ps->fb;
	struct drm_atomic_helper_damage_iter iter;
	struct drm_crtc_state *cs;
	struct drm_rect clip;
	int sx, sy, idx;

	if (!fb || !ps->visible || !drm_dev_enter(&p->drm, &idx))
		return;

	if (impact_fb_is_board(fb)) {
		u32 bank = to_impact_bo(fb->obj[0])->bank;

		impact_hw_lock(p);
		impact_did_screen_format(p, fb->format->format);
		impact_hw_unlock(p);
		cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
		/* with an event the bank changes at the next (timer) retrace */
		if (cs && cs->event)
			atomic_set(&p->flip_bank, bank);
		else
			impact_show_bank(p, 0, bank, false);
		goto out;
	}

	sx = ps->src.x1 >> 16;
	sy = ps->src.y1 >> 16;
	impact_hw_lock(p);
	impact_did_screen_format(p, fb->format->format);
	impact_show_bank(p, 0, 0, false);
	drm_atomic_helper_damage_iter_init(&iter, old, ps);
	drm_atomic_for_each_plane_damage(&iter, &clip) {
		const u8 *src = shadow->data[0].vaddr;
		int ret;

		src += clip.y1 * fb->pitches[0] + clip.x1 * 4;
		ret = impact_upload_rect(p, src, fb->pitches[0], fb->format->cpp[0],
					 fb->format->format,
					 clip.x1 - sx, clip.y1 - sy,
					 drm_rect_width(&clip), drm_rect_height(&clip));
		if (ret) {
			drm_err_ratelimited(&p->drm, "upload failed: %d\n", ret);
			break;
		}
	}
	impact_hw_unlock(p);
out:
	drm_dev_exit(idx);
}

static const struct drm_plane_helper_funcs impact_primary_helper_funcs = {
	.begin_fb_access = impact_plane_begin_fb_access,
	.end_fb_access = impact_plane_end_fb_access,
	.atomic_check = impact_primary_atomic_check,
	.atomic_update = impact_primary_atomic_update,
};

static const struct drm_plane_funcs impact_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	DRM_GEM_SHADOW_PLANE_FUNCS,
};

static int impact_cursor_atomic_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *cs = NULL;

	if (ps->crtc)
		cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	if (ps->fb && (ps->fb->width != IMPACT_CURSOR_SIZE ||
		       ps->fb->height != IMPACT_CURSOR_SIZE || impact_fb_is_board(ps->fb)))
		return -EINVAL;
	return drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING, true, true);
}

/* MgrasWriteBfifo batch, the Octane DDX's cursor path: credit level 0, then the VC3 words (X §0.5, §8 [T]) */
static void impact_cursor_vc3(struct impact_device *p, u8 reg, u16 data)
{
	if (impact_dcb_wait(p, 1))
		return;
	imp_wr32(p, p->chip->vc3 + IMP_VC3_INDEXDATA, (u32)reg << 24 | (u32)data << 8);
}

/*
 * MgrasPositionCursor [S mgras_retrace.o 0x14cc, T words]: VC3 reg 2/3 =
 * (position - hotspot + 31) & 0xffff after one credit poll (IP30 limit 7,
 * GIO 5).  crtc_x/y are already position - hotspot; the VC3 coordinate is
 * the image's last pixel [I].  The field-stereo branch (board +0x750 ==
 * 0x10) is not ported (no stereo modes).
 */
static void impact_cursor_move(struct impact_device *p, int x, int y)
{
	unsigned long flags;

	impact_mtrace_mark("cursor move");
	/* the DCB lock (swap_lock): a retrace or vblank write must not split the pair */
	spin_lock_irqsave(&p->swap_lock, flags);
	if (!impact_dcb_wait(p, 7)) {
		imp_wr32(p, p->chip->vc3 + IMP_VC3_INDEXDATA,
			 (u32)IMP_VC3_CURSOR_X << 24 | (u32)(u16)(x + 31) << 8);
		imp_wr32(p, p->chip->vc3 + IMP_VC3_INDEXDATA,
			 (u32)IMP_VC3_CURSOR_Y << 24 | (u32)(u16)(y + 31) << 8);
	}
	spin_unlock_irqrestore(&p->swap_lock, flags);
}

/*
 * mgrasDisplayCursor (X §8, Octane DDX through the kernel [T]): reg 0x1d =
 * 0, SRAM address 0x400, 128 halfwords (plane 0 = source & mask, then plane
 * 1 = ~source & mask, 2 halfwords per row, leftmost pixel in bit 15) with a
 * level-0 credit poll per 8, reg 1 = 0x400, reg 0x1d = 3, then CMAP entries
 * 0x1cfd..0x1cff = foreground, background, 0 in one load.  An ARGB image
 * becomes two colours: alpha >= 0x80 shows, bright pixels foreground [I].
 */
static void impact_cursor_load(struct impact_device *p, const void *argb, u32 pitch)
{
	u16 img[128];
	u32 r, x, rgb[3] = { 0, 0xffffff00, 0 };
	unsigned long flags;
	int i;

	memset(img, 0, sizeof(img));
	/*
	 * Host-order ARGB words: the legacy cursor ioctl labels its buffer
	 * ARGB8888, but big-endian user space (Xorg) fills it in host order
	 */
	for (r = 0; r < IMPACT_CURSOR_SIZE; r++) {
		const u32 *row = argb + r * pitch;

		for (x = 0; x < IMPACT_CURSOR_SIZE; x++) {
			u32 v = row[x], lum;
			u16 bit = 0x8000 >> (x & 15);

			if ((v >> 24) < 0x80)
				continue;
			lum = ((v >> 16) & 0xff) * 3 + ((v >> 8) & 0xff) * 6 + (v & 0xff);
			if (lum >= 1280) {
				img[r * 2 + x / 16] |= bit;
				rgb[0] = v << 8;
			} else {
				img[64 + r * 2 + x / 16] |= bit;
				rgb[1] = v << 8;
			}
		}
	}

	/* SRAM address and data words: not interleaved with a DID table load (hw_lock) */
	impact_mtrace_mark("cursor load");
	impact_hw_lock(p);
	spin_lock_irqsave(&p->swap_lock, flags);
	p->cursor_ctl = 0;
	impact_cursor_vc3(p, IMP_VC3_CURSOR_CTL, 0x0000);
	impact_cursor_vc3(p, IMP_VC3_SRAMADDR, IMP_VC3_CURSOR_SRAM);
	for (i = 0; i < ARRAY_SIZE(img); i++) {
		if (!(i % 8) && impact_dcb_wait(p, 1))
			break;
		imp_wr16(p, p->chip->vc3 + IMP_VC3_RAM, img[i]);
	}
	impact_cursor_vc3(p, 0x01, IMP_VC3_CURSOR_SRAM);
	p->cursor_ctl = 3;
	imp_wr32(p, p->chip->vc3 + IMP_VC3_INDEXDATA, (u32)IMP_VC3_CURSOR_CTL << 24 | 0x0003 << 8);
	spin_unlock_irqrestore(&p->swap_lock, flags);
	/* the colours are part of mgrasDisplayCursor's sequence, not of cmap= */
	if (p->chip->cmap)
		impact_cmap_write(p, IMPACT_CMAP_CURSOR << 8 | 0xfd, rgb, 3);
	impact_hw_unlock(p);
}

static void impact_cursor_atomic_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct impact_device *p = to_impact(plane->dev);
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_shadow_plane_state *shadow = to_drm_shadow_plane_state(ps);
	int idx;

	if (!drm_dev_enter(&p->drm, &idx))
		return;
	if (!ps->fb || !ps->visible) {
		p->cursor_ctl = 0;
		impact_cursor_vc3(p, IMP_VC3_CURSOR_CTL, 0x0000);
		goto out;
	}
	impact_cursor_move(p, ps->crtc_x, ps->crtc_y);
	if (ps->fb != old->fb || !old->visible)
		impact_cursor_load(p, shadow->data[0].vaddr, ps->fb->pitches[0]);
out:
	drm_dev_exit(idx);
}

/* mgrasCursorOn(off): reg 0x1d = 0 [T] */
static void impact_cursor_atomic_disable(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct impact_device *p = to_impact(plane->dev);

	p->cursor_ctl = 0;
	impact_cursor_vc3(p, IMP_VC3_CURSOR_CTL, 0x0000);
}

static const struct drm_plane_helper_funcs impact_cursor_helper_funcs = {
	DRM_GEM_SHADOW_PLANE_HELPER_FUNCS,
	.atomic_check = impact_cursor_atomic_check,
	.atomic_update = impact_cursor_atomic_update,
	.atomic_disable = impact_cursor_atomic_disable,
};

static int impact_crtc_atomic_check(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct impact_device *p = to_impact(crtc->dev);
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	int ret;

	if (!cs->enable)
		return 0;
	ret = drm_atomic_helper_check_crtc_primary_plane(cs);
	if (ret)
		return ret;
	if (drm_atomic_crtc_needs_modeset(cs) && impact_mode_valid_timing(p, &cs->mode))
		return -EINVAL;
	if (cs->gamma_lut && drm_color_lut_size(cs->gamma_lut) != 256)
		return -EINVAL;
	return 0;
}

static void impact_crtc_atomic_flush(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct impact_device *p = to_impact(crtc->dev);
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_framebuffer *fb = crtc->primary->state->fb;

	/* a C8 screen's palette is CMAP bank 0x11, TrueColor gamma the DAC ramp */
	if (cs->color_mgmt_changed && cs->gamma_lut) {
		if (p->cmap && fb && fb->format->format == DRM_FORMAT_C8) {
			impact_cmap_palette(p, cs->gamma_lut->data, 256);
		} else {
			/* gamma address and data words on the DCB: not interleaved with other DCB users */
			impact_hw_lock(p);
			impact_set_gamma(p, cs->gamma_lut->data, 256);
			impact_hw_unlock(p);
		}
	}
	drm_crtc_vblank_atomic_flush(crtc, state);
}

static void impact_crtc_atomic_enable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct impact_device *p = to_impact(crtc->dev);
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	int idx, ret;

	if (drm_dev_enter(&p->drm, &idx)) {
		impact_hw_lock(p);
		ret = impact_mode_set(p, &cs->adjusted_mode);
		if (ret)
			drm_err(&p->drm, "mode %s: %d, keeping %ux%u\n", cs->adjusted_mode.name,
				ret, p->width, p->height);
		impact_set_blank(p, false);
		impact_hw_unlock(p);
		drm_dev_exit(idx);
	}
	drm_crtc_vblank_atomic_enable(crtc, state);
}

static void impact_crtc_atomic_disable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct impact_device *p = to_impact(crtc->dev);
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	int idx;

	drm_crtc_vblank_atomic_disable(crtc, state);
	/* X setting the PROM mode again: disable + enable without a timing change, no blank */
	if (cs->active && impact_mode_is_prom_state(p, &cs->adjusted_mode))
		return;
	if (drm_dev_enter(&p->drm, &idx)) {
		impact_hw_lock(p);
		impact_set_blank(p, true);
		impact_hw_unlock(p);
		drm_dev_exit(idx);
	}
}

static void impact_retrace_flips(struct impact_device *p)
{
	int bank = atomic_xchg(&p->flip_bank, -1);
	ktime_t t;
	u64 msc;

	if (bank >= 0)
		impact_show_bank(p, 0, bank, true);
	/* the vblank's own timestamp, as GetMSC / WaitMSC report it (OML UST) */
	msc = drm_crtc_vblank_count_and_time(&p->crtc, &t);
	impact_swap_retrace(p, msc, t);
}

static void impact_swap_token_release(struct drm_device *drm, void *arg)
{
	struct impact_device *p = arg;

	cancel_delayed_work_sync(&p->swap_tok_work);
}

static void impact_retrace_locked_work(struct work_struct *work)
{
	struct impact_device *p = container_of(work, struct impact_device, retrace_work);

	impact_hw_lock(p);
	impact_retrace_flips(p);
	impact_hw_unlock(p);
}

/* Retrace work: pending flip of the screen, vblank, DID swaps (MgrasRetraceHandler) */
static bool impact_retrace_work_body(struct impact_device *p)
{
	bool ret = drm_crtc_handle_vblank(&p->crtc);

	if (retrace_locked)
		queue_work(system_highpri_wq, &p->retrace_work);
	else
		impact_retrace_flips(p);
	return ret;
}

static bool impact_retrace_work(struct impact_device *p)
{
	const char *bc = impact_bc_enter("retrace");
	bool r;

	r = impact_retrace_work_body(p);
	impact_bc_leave(bc);
	return r;
}

void impact_retrace(struct impact_device *p)
{
	/* the handler is installed before the vblank set-up */
	if (p->drm.num_crtcs)
		impact_retrace_work(p);
}

/* Without the retrace interrupt the vblank timer stands in for it */
static bool impact_crtc_vblank_timeout(struct drm_crtc *crtc)
{
	return impact_retrace_work(to_impact(crtc->dev));
}

/*
 * vblank_own_timer: DRM's drm_crtc_vblank_start_timer spins on
 * hrtimer_active() from enable_vblank, inside drm_vblank_enable with
 * vblank_time_lock held and interrupts off, while a running callback on the
 * other CPU (impact_retrace_work -> drm_handle_vblank) waits for that lock.
 * Here enable only arms the timer (hrtimer_start never waits; an arming
 * while the callback runs stays queued), disable clears the flag and the
 * callback stops itself.
 */
struct impact_own_vbl {
	struct hrtimer timer;
	struct impact_device *p;
	atomic_t on;
	atomic_t armed;		/* a callback chain runs: one starter only */
	ktime_t interval;
};

static enum hrtimer_restart impact_own_vbl_fn(struct hrtimer *t)
{
	struct impact_own_vbl *v = container_of(t, struct impact_own_vbl, timer);

	if (!atomic_read(&v->on)) {
		/* stopping: an enable from here on starts the timer itself */
		atomic_set(&v->armed, 0);
		smp_mb__after_atomic();
		if (!atomic_read(&v->on) || atomic_xchg(&v->armed, 1))
			return HRTIMER_NORESTART;
	}
	/* forward first, as DRM's timer: the timestamp is the expiry minus one interval */
	hrtimer_forward_now(t, READ_ONCE(v->interval));
	impact_retrace_work(v->p);
	return HRTIMER_RESTART;
}

static int impact_crtc_enable_vblank_own(struct drm_crtc *crtc)
{
	struct impact_own_vbl *v = to_impact(crtc->dev)->own_vbl;
	u64 ns;

	drm_calc_timestamping_constants(crtc, &crtc->mode);
	ns = drm_crtc_vblank_crtc(crtc)->framedur_ns;
	WRITE_ONCE(v->interval, ns_to_ktime(ns ? ns : NSEC_PER_SEC / 60));
	atomic_set(&v->on, 1);
	smp_mb__after_atomic();
	/* a running chain sees the flag; else this arms it (no forward on a queued timer) */
	if (!atomic_xchg(&v->armed, 1))
		hrtimer_start(&v->timer, READ_ONCE(v->interval), HRTIMER_MODE_REL_HARD);
	return 0;
}

static void impact_crtc_disable_vblank_own(struct drm_crtc *crtc)
{
	atomic_set(&to_impact(crtc->dev)->own_vbl->on, 0);
}

static bool impact_crtc_vblank_own_time(struct drm_crtc *crtc, int *max_error,
					ktime_t *vblank_time, bool in_vblank_irq)
{
	struct impact_own_vbl *v = to_impact(crtc->dev)->own_vbl;

	if (!READ_ONCE(drm_crtc_vblank_crtc(crtc)->enabled) || !atomic_read(&v->on))
		*vblank_time = ktime_get();
	else
		*vblank_time = ktime_sub(hrtimer_get_expires(&v->timer), READ_ONCE(v->interval));
	return true;
}

static void impact_own_vbl_release(struct drm_device *drm, void *arg)
{
	struct impact_own_vbl *v = arg;

	atomic_set(&v->on, 0);
	hrtimer_cancel(&v->timer);
	atomic_set(&v->armed, 0);
}

static int impact_own_vbl_init(struct impact_device *p)
{
	struct impact_own_vbl *v = drmm_kzalloc(&p->drm, sizeof(*v), GFP_KERNEL);

	if (!v)
		return -ENOMEM;
	v->p = p;
	hrtimer_setup(&v->timer, impact_own_vbl_fn, CLOCK_MONOTONIC, HRTIMER_MODE_REL_HARD);
	p->own_vbl = v;
	return drmm_add_action_or_reset(&p->drm, impact_own_vbl_release, v);
}

static int impact_crtc_enable_vblank_irq(struct drm_crtc *crtc)
{
	impact_mtrace_mark("vblank on");
	impact_irq_retrace_enable(to_impact(crtc->dev), true);
	return 0;
}

static void impact_crtc_disable_vblank_irq(struct drm_crtc *crtc)
{
	impact_mtrace_mark("vblank off");
	impact_irq_retrace_enable(to_impact(crtc->dev), false);
}

static const struct drm_crtc_helper_funcs impact_crtc_helper_funcs = {
	.atomic_check = impact_crtc_atomic_check,
	.atomic_flush = impact_crtc_atomic_flush,
	.atomic_enable = impact_crtc_atomic_enable,
	.atomic_disable = impact_crtc_atomic_disable,
	.handle_vblank_timeout = impact_crtc_vblank_timeout,
};

static const struct drm_crtc_funcs impact_crtc_funcs = {
	IMPACT_CRTC_STATE_FUNCS,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	DRM_CRTC_VBLANK_TIMER_FUNCS,
};

static const struct drm_crtc_funcs impact_crtc_own_funcs = {
	IMPACT_CRTC_STATE_FUNCS,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = impact_crtc_enable_vblank_own,
	.disable_vblank = impact_crtc_disable_vblank_own,
	.get_vblank_timestamp = impact_crtc_vblank_own_time,
};

static const struct drm_crtc_funcs impact_crtc_irq_funcs = {
	IMPACT_CRTC_STATE_FUNCS,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = impact_crtc_enable_vblank_irq,
	.disable_vblank = impact_crtc_disable_vblank_irq,
};

static const struct drm_encoder_funcs impact_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int impact_connector_get_modes(struct drm_connector *connector)
{
	struct impact_device *p = to_impact(connector->dev);
	const struct drm_edid *edid = impact_ddc_read_edid(p);
	struct drm_display_mode prom, *m;
	int count;

	drm_edid_connector_update(connector, edid);
	count = drm_edid_connector_add_modes(connector);
	drm_edid_free(edid);

	impact_prom_mode(p, &prom);
	m = drm_mode_duplicate(connector->dev, &prom);
	if (m) {
		drm_mode_probed_add(connector, m);
		count++;
	}
	return count + impact_mode_presets(p, connector);
}

static enum drm_mode_status impact_connector_mode_valid(struct drm_connector *connector,
							const struct drm_display_mode *mode)
{
	return impact_mode_valid_timing(to_impact(connector->dev), mode) ? MODE_BAD : MODE_OK;
}

static const struct drm_connector_helper_funcs impact_connector_helper_funcs = {
	.get_modes = impact_connector_get_modes,
	.mode_valid = impact_connector_mode_valid,
};

static const struct drm_connector_funcs impact_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static struct drm_framebuffer *impact_fb_create(struct drm_device *drm, struct drm_file *file,
						const struct drm_format_info *info,
						const struct drm_mode_fb_cmd2 *cmd)
{
	struct drm_gem_object *obj;
	bool board;

	obj = drm_gem_object_lookup(file, cmd->handles[0]);
	if (!obj)
		return ERR_PTR(-ENOENT);
	board = impact_bo_is_board(obj);
	if (board) {
		struct impact_bo *bo = to_impact_bo(obj);

		if (cmd->width != bo->width || cmd->height != bo->height ||
		    cmd->offsets[0] || cmd->pitches[0] != bo->width * info->cpp[0]) {
			drm_gem_object_put(obj);
			return ERR_PTR(-EINVAL);
		}
	}
	drm_gem_object_put(obj);
	return drm_gem_fb_create_with_dirty(drm, file, info, cmd);
}

static const struct drm_mode_config_funcs impact_mode_config_funcs = {
	.fb_create = impact_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

int impact_kms_init(struct impact_device *p)
{
	struct drm_device *drm = &p->drm;
	struct drm_plane *cursor_plane = NULL;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	/* framebuffer limits, cursor images included (32x32); modes are checked in mode_valid */
	drm->mode_config.min_width = 1;
	drm->mode_config.min_height = 1;
	drm->mode_config.max_width = 2040;	/* VC3 scan length width << 5 in 16 bits */
	drm->mode_config.max_height = 2048;
	drm->mode_config.preferred_depth = 24;
	/* legacy ADDFB, fbdev and ADDFB2 on big-endian hosts use host byte order */
	drm->mode_config.quirk_addfb_prefer_host_byte_order = true;
	drm->mode_config.cursor_width = IMPACT_CURSOR_SIZE;
	drm->mode_config.cursor_height = IMPACT_CURSOR_SIZE;
	drm->mode_config.funcs = &impact_mode_config_funcs;
	atomic_set(&p->flip_bank, -1);
	INIT_WORK(&p->retrace_work, impact_retrace_locked_work);
	impact_swap_token_init(p);
	ret = drmm_add_action_or_reset(drm, impact_swap_token_release, p);
	if (ret)
		return ret;
	if (vblank_own_timer && !(p->irq_ok && retrace_irq)) {
		ret = impact_own_vbl_init(p);
		if (ret)
			return ret;
	}

	ret = drm_universal_plane_init(drm, &p->primary, 0, &impact_plane_funcs,
				       impact_primary_formats,
				       ARRAY_SIZE(impact_primary_formats) - !p->cmap,
				       NULL, DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&p->primary, &impact_primary_helper_funcs);
	drm_plane_enable_fb_damage_clips(&p->primary);

	if (cursor && p->chip->cursor) {
		ret = drm_universal_plane_init(drm, &p->cursor, 0, &impact_plane_funcs,
					       impact_cursor_formats,
					       ARRAY_SIZE(impact_cursor_formats),
					       NULL, DRM_PLANE_TYPE_CURSOR, NULL);
		if (ret)
			return ret;
		drm_plane_helper_add(&p->cursor, &impact_cursor_helper_funcs);
		cursor_plane = &p->cursor;
	}

	ret = drm_crtc_init_with_planes(drm, &p->crtc, &p->primary, cursor_plane,
					p->irq_ok && retrace_irq ? &impact_crtc_irq_funcs :
					p->own_vbl ? &impact_crtc_own_funcs : &impact_crtc_funcs,
					NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&p->crtc, &impact_crtc_helper_funcs);
	if (p->chip->gamma) {
		drm_mode_crtc_set_gamma_size(&p->crtc, 256);
		drm_crtc_enable_color_mgmt(&p->crtc, 0, false, 256);
	}

	ret = drm_encoder_init(drm, &p->encoder, &impact_encoder_funcs, DRM_MODE_ENCODER_DAC, NULL);
	if (ret)
		return ret;
	p->encoder.possible_crtcs = drm_crtc_mask(&p->crtc);

	ret = drm_connector_init_with_ddc(drm, &p->connector, &impact_connector_funcs,
					  DRM_MODE_CONNECTOR_VGA,
					  p->ddc_registered ? &p->ddc : NULL);
	if (ret)
		return ret;
	drm_connector_helper_add(&p->connector, &impact_connector_helper_funcs);
	ret = drm_connector_attach_encoder(&p->connector, &p->encoder);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;
	drm_mode_config_reset(drm);
	return 0;
}
