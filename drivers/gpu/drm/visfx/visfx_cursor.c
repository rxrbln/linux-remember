// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP VISUALIZE-FX5/FX10 cursor plane: 64 x 64, two 1 bit planes (mask,
 * source) and two colours (hp-visualize docs/x-cursor.md, legoDisplayCursor).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * ARGB8888 images become mask = alpha >= 0x80 and source = nearer the
 * brightest than the darkest opaque colour, those two as foreground /
 * background; source bits outside the mask stay 0 (that pair is open).
 */
#include <linux/module.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_plane.h>

#include "visfx_drv.h"

static bool visfx_hw_cursor = true;
module_param_named(cursor, visfx_hw_cursor, bool, 0444);
MODULE_PARM_DESC(cursor, "Hardware cursor plane (default on)");

#define VISFX_CURSOR_SIZE	64
#define VISFX_CURSOR_PLANE_MASK	0x00
#define VISFX_CURSOR_PLANE_SRC	0x80

static const u32 visfx_cursor_formats[] = { DRM_FORMAT_ARGB8888 };

bool visfx_cursor_enabled(void)
{
	return visfx_hw_cursor;
}

/* legoMoveCursor: sign bits 28 / 12 and magnitudes, hotspot already applied */
static u32 visfx_cursor_pos(int x, int y)
{
	u32 v = VISFX_CURSOR_ENABLE;

	if (x < 0) {
		v |= VISFX_CURSOR_XNEG;
		x = -x;
	}
	if (y < 0) {
		v |= VISFX_CURSOR_YNEG;
		y = -y;
	}
	return v | (u32)min(x, 0xfff) << 16 | (u32)min(y, 0xfff);
}

static u32 visfx_luma(u32 px)
{
	return ((px >> 16 & 0xff) * 77 + (px >> 8 & 0xff) * 150 + (px & 0xff) * 29) >> 8;
}

static u32 visfx_cursor_px(const u8 *img, u32 pitch, u32 x, u32 y)
{
	return le32_to_cpup((const __le32 *)(img + y * pitch + 4 * x));
}

/* legoDisplayCursor: disable, mask plane, source plane, background, foreground */
static void visfx_cursor_load(struct visfx_device *vfx, const u8 *img, u32 pitch)
{
	u32 fg = 0x00ffffff, bg = 0, fl = 0, bl = 255, plane, x, y, word;
	bool seen = false;

	for (y = 0; y < VISFX_CURSOR_SIZE; y++)
		for (x = 0; x < VISFX_CURSOR_SIZE; x++) {
			u32 px = visfx_cursor_px(img, pitch, x, y), l = visfx_luma(px);

			if ((px >> 24) < 0x80)
				continue;
			if (!seen || l > fl) {
				fl = l;
				fg = px & 0x00ffffff;
			}
			if (!seen || l < bl) {
				bl = l;
				bg = px & 0x00ffffff;
			}
			seen = true;
		}

	if (visfx_fifo_reserve(vfx, 1))
		return;
	visfx_wr(vfx, VISFX_CURSOR_POS, 0);
	for (plane = 0; plane < 2; plane++) {
		if (visfx_fifo_reserve(vfx, 1))
			return;
		visfx_wr(vfx, VISFX_CURSOR_ADDR, plane ? VISFX_CURSOR_PLANE_SRC : VISFX_CURSOR_PLANE_MASK);
		for (y = 0; y < VISFX_CURSOR_SIZE; y++) {
			if (visfx_fifo_reserve(vfx, 2))
				return;
			for (word = 0; word < 2; word++) {
				u32 v = 0;

				for (x = 0; x < 32; x++) {
					u32 px = visfx_cursor_px(img, pitch, word * 32 + x, y);
					u32 l = visfx_luma(px);
					bool on = (px >> 24) >= 0x80;

					if (plane)
						on = on && fl - l < l - bl + 1;
					v |= (u32)on << (31 - x);
				}
				visfx_wr(vfx, VISFX_CURSOR_DATA, v);
			}
		}
	}
	if (visfx_fifo_reserve(vfx, 2))
		return;
	visfx_wr(vfx, VISFX_CURSOR_BG, bg);
	visfx_wr(vfx, VISFX_CURSOR_FG, fg);
}

static int visfx_cursor_atomic_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *cs = NULL;
	int ret;

	if (ps->crtc)
		cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	ret = drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING, true, true);
	if (ret || !ps->fb)
		return ret;
	if (ps->fb->width != VISFX_CURSOR_SIZE || ps->fb->height != VISFX_CURSOR_SIZE ||
	    ps->src_x || ps->src_y)
		return -EINVAL;
	return 0;
}

static void visfx_cursor_atomic_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct visfx_device *vfx = to_visfx(plane->dev);
	struct drm_plane_state *ps = plane->state;
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_shadow_plane_state *sps = to_drm_shadow_plane_state(ps);

	if (!vfx->screen.bmap)
		return;
	mutex_lock(&vfx->hw_lock);
	if (!ps->fb || !ps->visible) {
		if (!visfx_fifo_reserve(vfx, 1))
			visfx_wr(vfx, VISFX_CURSOR_POS, 0);
	} else {
		if (ps->fb != old->fb || ps->fb_damage_clips) {
			visfx_shmem_sync(ps->fb->obj[0], sps->data[0].vaddr, ps->fb->offsets[0],
					 ps->fb->height * ps->fb->pitches[0]);
			visfx_cursor_load(vfx, (const u8 *)sps->data[0].vaddr + ps->fb->offsets[0],
					  ps->fb->pitches[0]);
		}
		if (!visfx_fifo_reserve(vfx, 1))
			visfx_wr(vfx, VISFX_CURSOR_POS, visfx_cursor_pos(ps->crtc_x, ps->crtc_y));
	}
	mutex_unlock(&vfx->hw_lock);
}

static void visfx_cursor_atomic_disable(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct visfx_device *vfx = to_visfx(plane->dev);

	if (!vfx->screen.bmap)
		return;
	mutex_lock(&vfx->hw_lock);
	if (!visfx_fifo_reserve(vfx, 1))
		visfx_wr(vfx, VISFX_CURSOR_POS, 0);
	mutex_unlock(&vfx->hw_lock);
}

static const struct drm_plane_helper_funcs visfx_cursor_helper_funcs = {
	DRM_GEM_SHADOW_PLANE_HELPER_FUNCS,
	.atomic_check = visfx_cursor_atomic_check,
	.atomic_update = visfx_cursor_atomic_update,
	.atomic_disable = visfx_cursor_atomic_disable,
};

static const struct drm_plane_funcs visfx_cursor_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	DRM_GEM_SHADOW_PLANE_FUNCS,
};

int visfx_cursor_init(struct visfx_device *vfx)
{
	int ret;

	ret = drm_universal_plane_init(&vfx->drm, &vfx->cursor, 0, &visfx_cursor_funcs,
				       visfx_cursor_formats, ARRAY_SIZE(visfx_cursor_formats),
				       NULL, DRM_PLANE_TYPE_CURSOR, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&vfx->cursor, &visfx_cursor_helper_funcs);
	vfx->drm.mode_config.cursor_width = VISFX_CURSOR_SIZE;
	vfx->drm.mode_config.cursor_height = VISFX_CURSOR_SIZE;
	return 0;
}
