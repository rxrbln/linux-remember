// SPDX-License-Identifier: GPL-2.0-only
/*
 * 3Dlabs Wildcat II KMS: one head, the primary plane is a shadow buffer
 * copied into screen A of the frame buffer layout, or one of the screens
 * A and B the 3D engine renders into, presented by the buffer select planes.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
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
MODULE_PARM_DESC(modeset, "Program display timings; off keeps the firmware timing (default on)");

static bool wc2_scanout_addr;
module_param_named(scanout_addr, wc2_scanout_addr, bool, 0444);
MODULE_PARM_DESC(scanout_addr, "Scan buffer objects out in place by moving 0x8078, which the vendor driver never does (default off: copy)");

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

/* front, back, depth/stencil and auxiliary buffers with their 4 KiB gaps (wcgdd 0x38fa2) */
static u64 wc2_layout_bytes(u32 width, u32 height)
{
	u64 b = (u64)height * wc2_layout_pitch(width) * 4 + 0x1000;

	return 4 * b;
}

static void wc2_firmware_size(struct wc2_device *wdev, u32 *w, u32 *h)
{
	*w = (wc2_rd(wdev, 0x80f8) & 0xffff) * 2;
	*h = (wc2_rd(wdev, 0x8118) & 0xffff) / 2;
}

static int wc2_plane_atomic_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *cs = NULL;

	if (ps->crtc)
		cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	int ret;

	ret = drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING, false, false);
	if (ret || !ps->visible || !wc2_is_bo(ps->fb->obj[0]))
		return ret;
	if (ps->fb->format->format != DRM_FORMAT_XRGB8888)
		return -EINVAL;
	if (to_wc2_bo(ps->fb->obj[0])->region) {
		struct wc2_device *wdev = to_wc2(plane->dev);
		u32 region = to_wc2_bo(ps->fb->obj[0])->region;

		/* a screen of the layout of this mode, shown through the select planes */
		if ((region != WILDCAT2_GEM_SCREEN_A && region != WILDCAT2_GEM_SCREEN_B) ||
		    !wdev->ucode || ps->src.x1 || ps->src.y1 || ps->fb->offsets[0] ||
		    ps->fb->width != cs->mode.hdisplay || ps->fb->height != cs->mode.vdisplay ||
		    ps->fb->pitches[0] != wc2_layout_pitch(cs->mode.hdisplay) * 4)
			return -EINVAL;
		return 0;
	}
	/* in place: the display's pitch and a 4 KiB aligned start */
	if (wc2_scanout_addr &&
	    (ps->src.x1 || ps->src.y1 || (ps->fb->offsets[0] & 0xfff) ||
	     ps->fb->pitches[0] != wc2_layout_pitch(cs->mode.hdisplay) * 4))
		return -EINVAL;
	return 0;
}

static void wc2_scanout(struct wc2_device *wdev, u64 bus)
{
	mutex_lock(&wdev->hw_lock);
	wc2_unit_select(&wdev->hw, WC2_UNIT(0));
	wc2_wr(wdev, WC2_DISP_FRONT, bus & 0x1fffffff);
	wc2_unit_select(&wdev->hw, WC2_UNIT_ALL);
	mutex_unlock(&wdev->hw_lock);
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

/* a buffer object in the aperture into the front buffer, line by line through system memory */
static void wc2_copy_bo(struct wc2_device *wdev, struct drm_framebuffer *fb,
			const struct drm_rect *clip)
{
	struct wc2_bo *bo = to_wc2_bo(fb->obj[0]);
	unsigned int len = drm_rect_width(clip) * 4, pitch = wdev->layout.pitch * 4;
	void __iomem *src = wdev->vram + wc2_bo_offset(bo) + fb->offsets[0] +
			    clip->y1 * fb->pitches[0] + clip->x1 * 4;
	void __iomem *dst = wdev->vram + clip->y1 * pitch + clip->x1 * 4;
	void *line = kmalloc(len, GFP_KERNEL);
	int y;

	if (!line)
		return;
	for (y = clip->y1; y < clip->y2; y++) {
		memcpy_fromio(line, src, len);
		memcpy_toio(dst, line, len);
		src += fb->pitches[0];
		dst += pitch;
	}
	kfree(line);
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
	if (wc2_is_bo(fb->obj[0]) && to_wc2_bo(fb->obj[0])->region) {
		wc2_select_screen(wdev, to_wc2_bo(fb->obj[0])->region == WILDCAT2_GEM_SCREEN_B);
		return;
	}
	/* everything else is copied into screen A */
	if (wdev->ucode)
		wc2_select_screen(wdev, 0);
	if (wc2_is_bo(fb->obj[0]) && wc2_scanout_addr) {
		wc2_scanout(wdev, wc2_bo_bus(wdev, to_wc2_bo(fb->obj[0])) + fb->offsets[0]);
		return;
	}
	if (old->fb && wc2_is_bo(old->fb->obj[0]) && wc2_scanout_addr)
		wc2_scanout(wdev, wdev->layout.base);
	drm_atomic_helper_damage_iter_init(&iter, old, ps);
	drm_atomic_for_each_plane_damage(&iter, &damage) {
		struct iosys_map dst = IOSYS_MAP_INIT_VADDR_IOMEM(wdev->vram);

		if (wc2_is_bo(fb->obj[0])) {
			wc2_copy_bo(wdev, fb, &damage);
			continue;
		}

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

static const struct drm_crtc_helper_funcs wc2_crtc_helper_funcs = {
	.mode_set_nofb = wc2_crtc_mode_set_nofb,
	.atomic_check = wc2_crtc_atomic_check,
	.atomic_flush = drm_crtc_vblank_atomic_flush,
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
	u32 w = 1024, h = 768;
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
	if (!wc2_pclk_word(pclk))
		return MODE_CLOCK_RANGE;
	if (wc2_layout_pitch(dm->hdisplay) > 4096)
		return MODE_BAD_WIDTH;
	if (wc2_layout_bytes(dm->hdisplay, dm->vdisplay) > wdev->layout_reserved)
		return MODE_MEM;
	return MODE_OK;
}

static const struct drm_mode_config_funcs wc2_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.mode_valid = wc2_mode_valid,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * The layout of the largest standard mode that fits in half the aperture and
 * the board memory is reserved; buffer objects get the rest.
 */
static int wc2_layout_reserve(struct wc2_device *wdev)
{
	static const u16 sizes[][2] = {
		{ 2048, 1536 }, { 1920, 1200 }, { 1600, 1200 }, { 1280, 1024 },
		{ 1024, 768 }, { 800, 600 }, { 640, 480 },
	};
	u64 limit = min_t(u64, wdev->vram_size, wdev->hw.cfg.memsize) / 2;
	int i;

	for (i = 0; i < ARRAY_SIZE(sizes); i++) {
		if (wc2_layout_bytes(sizes[i][0], sizes[i][1]) <= limit) {
			wdev->drm.mode_config.max_width = sizes[i][0];
			wdev->drm.mode_config.max_height = sizes[i][1];
			wdev->layout_reserved = PAGE_ALIGN(wc2_layout_bytes(sizes[i][0], sizes[i][1]));
			return wc2_vram_init(wdev, wdev->layout_reserved);
		}
	}
	return -ENOSPC;
}

int wc2_kms_init(struct wc2_device *wdev)
{
	struct drm_device *drm = &wdev->drm;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	ret = wc2_layout_reserve(wdev);
	if (ret)
		return ret;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.quirk_addfb_prefer_host_byte_order = true;
	drm->mode_config.funcs = &wc2_mode_config_funcs;

	ret = drm_universal_plane_init(drm, &wdev->primary, 0, &wc2_plane_funcs,
				       wc2_formats, ARRAY_SIZE(wc2_formats), NULL,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&wdev->primary, &wc2_plane_helper_funcs);
	drm_plane_enable_fb_damage_clips(&wdev->primary);

	ret = drm_crtc_init_with_planes(drm, &wdev->crtc, &wdev->primary, NULL,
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
