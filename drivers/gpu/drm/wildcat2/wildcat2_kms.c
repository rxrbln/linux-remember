// SPDX-License-Identifier: GPL-2.0-only
/*
 * 3Dlabs Wildcat II KMS: one head, the primary plane is a shadow buffer
 * copied into screen A of the frame buffer layout, or one of the screens
 * A and B the 3D engine renders into, presented by the buffer select planes.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/bitrev.h>
#include <linux/io.h>
#include <linux/iosys-map.h>
#include <linux/slab.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_edid.h>
#include <drm/drm_format_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_panic.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_vblank_helper.h>

#include <drm/wildcat2_drm.h>

#include "wildcat2_drv.h"

static bool wc2_modeset = true;
module_param_named(modeset, wc2_modeset, bool, 0444);

static int wc2_planes = 128;
module_param_named(planes, wc2_planes, int, 0444);
MODULE_PARM_DESC(planes, "Frame buffer planes per pixel: 128 (default) or 96 (1920x1200, no destination alpha)");
MODULE_PARM_DESC(modeset, "Program display timings; off keeps the firmware timing (default on)");

/* the display reads B, G, R, X bytes: XRGB8888, swapped for the host order formats */
static const u32 wc2_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_BGRX8888,
};

/* pitch in pixels of the frame buffer layout: a power of two (wcgdd 0x39eac) */
static u32 wc2_layout_pitch(u32 width)
{
	u32 pitch;

	for (pitch = 1024; pitch < width; pitch <<= 1)
		;
	return pitch;
}

/*
 * Frame buffer memory of a mode (FEATURES-NOTES 6, byte 0x30): the windows A,
 * B and depth/stencil (2B + C with their 4 KiB gaps, wcgdd line budget
 * 0x3d728) within the aperture and the frame buffer, and the mode filter
 * 0x61dde over the screen tiles (32 px per unit x 16 lines with 128 planes,
 * 40 with 96; 8 KiB), at most 64 tiles per row (W2K 0x95785).
 * The fourth window (0x808c) lies beyond the aperture at large modes, as in
 * wcgdd; nothing maps it.
 */
static bool wc2_layout_fits(struct wc2_device *wdev, u32 width, u32 height)
{
	u64 fb = wdev->hw.cfg.memfill ? wdev->hw.cfg.memfill : wdev->vram_size;
	u64 b = (u64)height * wc2_layout_pitch(width) * 4 + 0x1000;
	u32 uh = max(wdev->hw.cfg.heads, 1u);
	u32 row = DIV_ROUND_UP(DIV_ROUND_UP(width, uh), wc2_tile_px(&wdev->hw));
	u64 tiles = (u64)DIV_ROUND_UP(height, 16) * row * uh;

	return row <= 64 && 3 * b <= min_t(u64, fb, wdev->vram_size) && tiles * 0x2000 <= fb;
}

static void wc2_firmware_size(struct wc2_device *wdev, u32 *w, u32 *h)
{
	*w = (wc2_rd(wdev, 0x80f8) & 0xffff) * 2;
	*h = (wc2_rd(wdev, 0x8118) & 0xffff) / 2;
}

static int wc2_plane_atomic_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct wc2_device *wdev = to_wc2(plane->dev);
	struct drm_crtc_state *cs = NULL;
	u32 region;
	int ret;

	if (ps->crtc)
		cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	ret = drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING, false, false);
	if (ret || !ps->visible || !wc2_is_bo(ps->fb->obj[0]))
		return ret;
	/* a screen of the layout of this mode, shown through the select planes */
	region = to_wc2_bo(ps->fb->obj[0])->region;
	if (ps->fb->format->format != DRM_FORMAT_XRGB8888 ||
	    (region != WILDCAT2_GEM_SCREEN_A && region != WILDCAT2_GEM_SCREEN_B) ||
	    !wdev->ucode || ps->src.x1 || ps->src.y1 || ps->fb->offsets[0] ||
	    ps->fb->width != cs->mode.hdisplay || ps->fb->height != cs->mode.vdisplay ||
	    ps->fb->pitches[0] != wc2_layout_pitch(cs->mode.hdisplay) * 4)
		return -EINVAL;
	return 0;
}

/*
 * wcgdd 0x3608c flip packet (GL3D-NOTES): a control plane fill with mask 1
 * over the CRTC selects screen A (0) or B (1) per pixel.  The header words
 * behind the 51000008 skip are not used (the vendor's plain flip).
 */
static int wc2_select_screen(struct wc2_device *wdev, int screen)
{
	u32 w[18] = {
		0x00400011, 0x51000008, 0, 0, 0, 0, 0, 0, 0, 0,
		0x54ff00ff, 0x64000200, 0, 0x54ff0101,
		0x13010000 | screen << 8, 0,
		wdev->layout.height << 16 | wdev->layout.width,
		0x5b000003,
	};
	int ret;

	if (wdev->displayed == screen)
		return 0;
	if (!wdev->ucode)
		return -ENODEV;
	mutex_lock(&wdev->hw_lock);
	ret = wc2_fifo_write(wdev, w, ARRAY_SIZE(w));
	mutex_unlock(&wdev->hw_lock);
	wdev->displayed = ret ? -1 : screen;
	return ret;
}

static void wc2_plane_atomic_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct wc2_device *wdev = to_wc2(plane->dev);
	struct drm_plane_state *ps = plane->state;
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_shadow_plane_state *sps = to_drm_shadow_plane_state(ps);
	struct drm_framebuffer *fb = ps->fb;
	unsigned int pitch = wdev->layout.pitch * 4;
	struct drm_atomic_helper_damage_iter iter;
	struct drm_rect damage;

	if (!fb || !wdev->layout.pitch)
		return;
	if (wc2_is_bo(fb->obj[0])) {
		wc2_select_screen(wdev, to_wc2_bo(fb->obj[0])->region == WILDCAT2_GEM_SCREEN_B);
		return;
	}
	/* system memory frame buffers are copied into screen A */
	if (wdev->ucode)
		wc2_select_screen(wdev, 0);
	drm_atomic_helper_damage_iter_init(&iter, old, ps);
	drm_atomic_for_each_plane_damage(&iter, &damage) {
		struct iosys_map dst = IOSYS_MAP_INIT_VADDR_IOMEM(wdev->vram);

		iosys_map_incr(&dst, damage.y1 * pitch + damage.x1 * 4);
		if (fb->format->format == DRM_FORMAT_XRGB8888)
			drm_fb_memcpy(&dst, &pitch, sps->data, fb, &damage);
		else
			drm_fb_swab(&dst, &pitch, sps->data, fb, &damage, false, &sps->fmtcnv_state);
	}
}

static int wc2_plane_get_scanout_buffer(struct drm_plane *plane, struct drm_scanout_buffer *sb)
{
	struct wc2_device *wdev = to_wc2(plane->dev);

	if (!plane->state || !plane->state->fb || !wdev->layout.pitch)
		return -ENODEV;
	sb->format = drm_format_info(DRM_FORMAT_XRGB8888);
	sb->width = plane->state->fb->width;
	sb->height = plane->state->fb->height;
	sb->pitch[0] = wdev->layout.pitch * 4;
	iosys_map_set_vaddr_iomem(&sb->map[0], wdev->vram);
	return 0;
}

static const struct drm_plane_helper_funcs wc2_plane_helper_funcs = {
	DRM_GEM_SHADOW_PLANE_HELPER_FUNCS,
	.atomic_check = wc2_plane_atomic_check,
	.atomic_update = wc2_plane_atomic_update,
	.get_scanout_buffer = wc2_plane_get_scanout_buffer,
};

static const struct drm_plane_funcs wc2_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	DRM_GEM_SHADOW_PLANE_FUNCS,
};

/*
 * Hardware cursor of the display driver (WCGDD-NOTES 0x4a2f8): 32x32 with an
 * AND and an XOR plane, rows MSB first through the 0x80b4 port, mode and hot
 * spot in 0x80ac, position (the hot spot's) in 0x80b0, bit 31 hides it.
 */
#define WC2_CURSOR_SIZE		32
#define WC2_CURSOR_MODE		0xff050000	/* 2 planes, 32x32 */
#define WC2_CURSOR_HIDE		0x80000000

static const u32 wc2_cursor_formats[] = { DRM_FORMAT_ARGB8888 };

/* a cursor reaching left of or above the screen moves its hot spot */
static void wc2_cursor_move(struct wc2_device *wdev, int x, int y)
{
	u32 xhot = x < 0 ? -x : 0, yhot = y < 0 ? -y : 0;

	mutex_lock(&wdev->hw_lock);
	if (xhot < WC2_CURSOR_SIZE && yhot < WC2_CURSOR_SIZE)
		wc2_wr(wdev, 0x80ac, WC2_CURSOR_MODE | yhot << 8 | xhot);
	wc2_unit_select(&wdev->hw, WC2_UNIT(0));
	if (xhot >= WC2_CURSOR_SIZE || yhot >= WC2_CURSOR_SIZE)
		wc2_wr(wdev, 0x80b0, WC2_CURSOR_HIDE);
	else
		wc2_wr(wdev, 0x80b0, (u32)(y + yhot) << 16 | (x + xhot));
	wc2_unit_select(&wdev->hw, WC2_UNIT_ALL);
	mutex_unlock(&wdev->hw_lock);
}

static void wc2_cursor_hide(struct wc2_device *wdev)
{
	mutex_lock(&wdev->hw_lock);
	wc2_unit_select(&wdev->hw, WC2_UNIT(0));
	wc2_wr(wdev, 0x80b0, WC2_CURSOR_HIDE);
	wc2_unit_select(&wdev->hw, WC2_UNIT_ALL);
	mutex_unlock(&wdev->hw_lock);
}

static int wc2_cursor_atomic_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *cs = NULL;
	int ret;

	if (ps->crtc)
		cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	ret = drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING, true, true);
	if (ret || !ps->visible)
		return ret;
	if (ps->fb->width > WC2_CURSOR_SIZE || ps->fb->height > WC2_CURSOR_SIZE)
		return -EINVAL;
	return 0;
}

/* ARGB to the planes: transparent below half alpha, else black or white by luminance */
static void wc2_cursor_atomic_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct wc2_device *wdev = to_wc2(plane->dev);
	struct drm_plane_state *ps = plane->state;
	struct drm_shadow_plane_state *sps = to_drm_shadow_plane_state(ps);
	struct drm_framebuffer *fb = ps->fb;
	u32 and[WC2_CURSOR_SIZE], xor[WC2_CURSOR_SIZE];
	unsigned int x, y;

	if (!fb || !ps->visible || !wdev->layout.pitch) {
		wc2_cursor_hide(wdev);
		return;
	}
	for (y = 0; y < WC2_CURSOR_SIZE; y++) {
		const __le32 *row = sps->data[0].vaddr + y * fb->pitches[0];

		and[y] = ~0u;
		xor[y] = 0;
		for (x = 0; y < fb->height && x < fb->width; x++) {
			u32 p = le32_to_cpu(row[x]), bit = 0x80000000u >> x;

			if ((p >> 24) < 0x80)
				continue;
			and[y] &= ~bit;
			if ((((p >> 16) & 0xff) * 77 + ((p >> 8) & 0xff) * 150 + (p & 0xff) * 29) >= 0x8000)
				xor[y] |= bit;
		}
	}
	/* the image goes out under the broadcast select, only the position per head (wcgdd 0x4a2f8) */
	mutex_lock(&wdev->hw_lock);
	wc2_wr(wdev, 0x80ac, WC2_CURSOR_MODE);
	/* pixel x in bit x: wcgdd bit-reverses the bytes of the GDI rows (table 0x6abc8) */
	for (y = 0; y < WC2_CURSOR_SIZE; y++)
		wc2_wr(wdev, 0x80b4, bitrev32(and[y]));
	for (y = 0; y < WC2_CURSOR_SIZE; y++)
		wc2_wr(wdev, 0x80b4, bitrev32(xor[y]));
	mutex_unlock(&wdev->hw_lock);
	wc2_cursor_move(wdev, ps->crtc_x, ps->crtc_y);
}

static void wc2_cursor_atomic_disable(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	wc2_cursor_hide(to_wc2(plane->dev));
}

/* moves of the same image skip the commit */
static int wc2_cursor_async_check(struct drm_plane *plane, struct drm_atomic_commit *state,
				  bool flip)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);

	if (!plane->state || !plane->state->visible || plane->state->fb != ps->fb ||
	    plane->state->crtc != ps->crtc || ps->crtc_w != plane->state->crtc_w ||
	    ps->crtc_h != plane->state->crtc_h)
		return -EINVAL;
	return 0;
}

static void wc2_cursor_async_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);

	plane->state->crtc_x = ps->crtc_x;
	plane->state->crtc_y = ps->crtc_y;
	plane->state->src_x = ps->src_x;
	plane->state->src_y = ps->src_y;
	swap(plane->state->fb, ps->fb);
	wc2_cursor_move(to_wc2(plane->dev), ps->crtc_x, ps->crtc_y);
}

static const struct drm_plane_helper_funcs wc2_cursor_helper_funcs = {
	DRM_GEM_SHADOW_PLANE_HELPER_FUNCS,
	.atomic_check = wc2_cursor_atomic_check,
	.atomic_update = wc2_cursor_atomic_update,
	.atomic_disable = wc2_cursor_atomic_disable,
	.atomic_async_check = wc2_cursor_async_check,
	.atomic_async_update = wc2_cursor_async_update,
};

static void wc2_drm_mode(struct wc2_mode *m, const struct drm_display_mode *dm)
{
	m->hdisplay = dm->hdisplay;
	m->hsync_start = dm->hsync_start;
	m->hsync_end = dm->hsync_end;
	m->htotal = dm->htotal;
	m->vdisplay = dm->vdisplay;
	m->vsync_start = dm->vsync_start;
	m->vsync_end = dm->vsync_end;
	m->vtotal = dm->vtotal;
	m->clock = dm->clock;
	m->hsync_pos = dm->flags & DRM_MODE_FLAG_PHSYNC;
	m->vsync_pos = dm->flags & DRM_MODE_FLAG_PVSYNC;
}

static void wc2_crtc_mode_set_nofb(struct drm_crtc *crtc)
{
	struct wc2_device *wdev = to_wc2(crtc->dev);
	struct drm_display_mode *dm = &crtc->state->mode;
	static u16 ramp[256];
	struct wc2_mode m;
	int i;

	for (i = 0; i < 256; i++)
		ramp[i] = i << 8 | i;
	wc2_drm_mode(&m, dm);
	mutex_lock(&wdev->hw_lock);
	if (wc2_modeset && wc2_display_mode(&wdev->hw, &m))
		drm_err(&wdev->drm, "no pixel clock for %u kHz\n", dm->clock);
	wdev->layout = (struct wc2_layout) {
		.base = wdev->vram_bus,
		.width = dm->hdisplay,
		.height = dm->vdisplay,
		.cpp = 4,
	};
	wc2_display_layout(&wdev->hw, &wdev->layout);
	wdev->layout.accum = wc2_heap_accum(&wdev->hw, dm->hdisplay, dm->vdisplay);
	/* the engine's window and memory clear follow the layout (wcgdd 0x3949a) */
	if (wdev->ucode && wc2_engine_surface(wdev, dm->hdisplay, dm->vdisplay))
		drm_err(&wdev->drm, "2D surface setup failed\n");
	wc2_display_lut(&wdev->hw, ramp, ramp, ramp);
	mutex_unlock(&wdev->hw_lock);
	wdev->fw_running = false;
	/* the select planes after a mode set are unknown (all A after the memory clear, inf) */
	wdev->displayed = wdev->ucode ? -1 : 0;
	memset_io(wdev->vram, 0, wdev->layout.pitch * 4 * dm->vdisplay);
}

static int wc2_crtc_atomic_check(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);

	if (!cs->enable)
		return 0;
	return drm_atomic_helper_check_crtc_primary_plane(cs);
}

static void wc2_crtc_atomic_enable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	drm_crtc_vblank_on(crtc);
}

static void wc2_crtc_atomic_disable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	drm_crtc_vblank_off(crtc);
}

/*
 * An async flip between the screens is the select plane fill of the plane
 * update: it takes effect in FIFO order with the drawing, so its event is
 * sent now instead of at the next (timer) vblank.
 */
static void wc2_crtc_atomic_flush(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);

	if (!cs->async_flip || !cs->event) {
		drm_crtc_vblank_atomic_flush(crtc, state);
		return;
	}
	spin_lock_irq(&crtc->dev->event_lock);
	drm_crtc_send_vblank_event(crtc, cs->event);
	cs->event = NULL;
	spin_unlock_irq(&crtc->dev->event_lock);
}

static const struct drm_crtc_helper_funcs wc2_crtc_helper_funcs = {
	.mode_set_nofb = wc2_crtc_mode_set_nofb,
	.atomic_check = wc2_crtc_atomic_check,
	.atomic_flush = wc2_crtc_atomic_flush,
	.atomic_enable = wc2_crtc_atomic_enable,
	.atomic_disable = wc2_crtc_atomic_disable,
};

static const struct drm_crtc_funcs wc2_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	DRM_CRTC_VBLANK_TIMER_FUNCS,
};

static const struct drm_encoder_funcs wc2_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

/* No DDC yet (MINIPORT-NOTES.md: bit-banged on 0x31b0): standard modes */
static int wc2_connector_get_modes(struct drm_connector *connector)
{
	struct wc2_device *wdev = to_wc2(connector->dev);
	u32 w = 1280, h = 1024;
	int count;

	count = drm_add_modes_noedid(connector, 2048, 1536);
	if (!wc2_modeset || wdev->fw_running)
		wc2_firmware_size(wdev, &w, &h);
	drm_set_preferred_mode(connector, w, h);
	return count;
}

static const struct drm_connector_helper_funcs wc2_connector_helper_funcs = {
	.get_modes = wc2_connector_get_modes,
};

static const struct drm_connector_funcs wc2_connector_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

/* wcgdd mode filter 0x61dde (pixel clock range, line time) and the memory */
static enum drm_mode_status wc2_mode_valid(struct drm_device *drm, const struct drm_display_mode *dm)
{
	struct wc2_device *wdev = to_wc2(drm);
	const u8 *b = wdev->hw.cfg.blk;
	u32 pclk = wc2_khz_to_mhz16(dm->clock), units = wc2_units_per_head(&wdev->hw);
	u32 w, h;

	if (dm->flags & DRM_MODE_FLAG_INTERLACE || dm->hdisplay & 1)
		return MODE_BAD;
	if (!wc2_modeset) {
		wc2_firmware_size(wdev, &w, &h);
		return dm->hdisplay == w && dm->vdisplay == h ? MODE_OK : MODE_BAD;
	}
	if (b[0x2f] && (pclk < (u32)b[0x2e] << 16 || pclk > ((u32)b[0x2f] + 100) << 16))
		return MODE_CLOCK_RANGE;
	if (b[0x12] && dm->htotal / 2 <= (u32)(((u64)pclk * 0x4c) >> 16) / b[0x12] + units * 160)
		return MODE_HSYNC_NARROW;
	if (!wc2_pclk_ok(&wdev->hw, pclk))
		return MODE_CLOCK_RANGE;
	if (wc2_layout_pitch(dm->hdisplay) > 4096)
		return MODE_BAD_WIDTH;
	if (!wc2_layout_fits(wdev, dm->hdisplay, dm->vdisplay))
		return MODE_MEM;
	return MODE_OK;
}

static const struct drm_mode_config_funcs wc2_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.mode_valid = wc2_mode_valid,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};


int wc2_kms_init(struct wc2_device *wdev)
{
	struct drm_device *drm = &wdev->drm;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	wdev->hw.fb96 = wc2_planes == 96;
	/* pitch up to 4096; wc2_mode_valid checks the memory */
	drm->mode_config.max_width = 4096;
	drm->mode_config.max_height = 4096;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.quirk_addfb_prefer_host_byte_order = true;
	drm->mode_config.async_page_flip = true;
	drm->mode_config.funcs = &wc2_mode_config_funcs;

	ret = drm_universal_plane_init(drm, &wdev->primary, 0, &wc2_plane_funcs,
				       wc2_formats, ARRAY_SIZE(wc2_formats), NULL,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&wdev->primary, &wc2_plane_helper_funcs);
	drm_plane_enable_fb_damage_clips(&wdev->primary);

	ret = drm_universal_plane_init(drm, &wdev->cursor, 0, &wc2_plane_funcs,
				       wc2_cursor_formats, ARRAY_SIZE(wc2_cursor_formats), NULL,
				       DRM_PLANE_TYPE_CURSOR, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&wdev->cursor, &wc2_cursor_helper_funcs);
	drm->mode_config.cursor_width = WC2_CURSOR_SIZE;
	drm->mode_config.cursor_height = WC2_CURSOR_SIZE;

	ret = drm_crtc_init_with_planes(drm, &wdev->crtc, &wdev->primary, &wdev->cursor,
					&wc2_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&wdev->crtc, &wc2_crtc_helper_funcs);

	ret = drm_encoder_init(drm, &wdev->encoder, &wc2_encoder_funcs, DRM_MODE_ENCODER_DAC, NULL);
	if (ret)
		return ret;
	wdev->encoder.possible_crtcs = drm_crtc_mask(&wdev->crtc);

	ret = drm_connector_init(drm, &wdev->connector, &wc2_connector_funcs,
				 DRM_MODE_CONNECTOR_DVII);
	if (ret)
		return ret;
	drm_connector_helper_add(&wdev->connector, &wc2_connector_helper_funcs);
	drm_connector_attach_encoder(&wdev->connector, &wdev->encoder);

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;
	drm_mode_config_reset(drm);
	return 0;
}
