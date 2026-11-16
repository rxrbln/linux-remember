// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP VISUALIZE-FX5/FX10 KMS: one CRTC in the video timing the STI ROM's
 * init_graph set up at boot, a primary plane of system memory buffers
 * uploaded through the 2D host data port on damage, one analog connector.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Native mode setting (PLLs 0x8000a0/0x8000b0, timing 0x800048..0x800068
 * from the flash monitor records, hp-visualize docs/hw-init.md) follows
 * once the records are read from a card.
 */
#include <linux/iosys-map.h>
#include <linux/version.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_edid.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_vblank_helper.h>

#include "visfx_drv.h"

#define VISFX_GAMMA_SIZE	256
/* image visuals use LUT 0 or 1, the default colormap LUT 0 (inferred) */
#define VISFX_IMAGE_LUT		0

static const u32 visfx_formats32[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_BGRX8888,
};

/* the ROM's console surface: palette in the image LUT */
static const u32 visfx_formats8[] = {
	DRM_FORMAT_C8,
};

/* ---- primary plane */

static bool visfx_fb_is_screen(struct drm_framebuffer *fb)
{
	struct visfx_card_bo *bo = fb ? visfx_card_bo(fb->obj[0]) : NULL;

	return bo && bo->screen;
}

static int visfx_plane_atomic_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *cs = NULL;

	int ret;

	if (ps->crtc)
		cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	ret = drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING, false, false);
	if (ret || !ps->visible || !visfx_fb_is_screen(ps->fb))
		return ret;
	if (ps->src.x1 || ps->src.y1 || ps->crtc_x || ps->crtc_y || ps->fb->offsets[0])
		return -EINVAL;
	return 0;
}

static int visfx_begin_fb_access(struct drm_plane *plane, struct drm_plane_state *ps)
{
	if (visfx_fb_is_screen(ps->fb))
		return 0;
	return drm_gem_begin_shadow_fb_access(plane, ps);
}

static void visfx_end_fb_access(struct drm_plane *plane, struct drm_plane_state *ps)
{
	if (!visfx_fb_is_screen(ps->fb))
		drm_gem_end_shadow_fb_access(plane, ps);
}

static void visfx_plane_atomic_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct visfx_device *vfx = to_visfx(plane->dev);
	struct drm_plane_state *ps = plane->state;
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_shadow_plane_state *sps = to_drm_shadow_plane_state(ps);
	struct drm_framebuffer *fb = ps->fb;
	struct drm_atomic_helper_damage_iter iter;
	struct drm_rect clip, all;
	int dx, dy;

	if (!fb || !ps->visible || !vfx->screen.bmap)
		return;
	/* screen objects scan out as they are; A / B by attribute entry 0 */
	if (visfx_fb_is_screen(fb)) {
		struct drm_crtc_state *cs = ps->crtc ? drm_atomic_get_new_crtc_state(state, ps->crtc) : NULL;

		vfx->st_flips++;
		if (cs && cs->async_flip)
			vfx->st_flips_async++;
		if (vfx->screen_b.bmap) {
			mutex_lock(&vfx->hw_lock);
			if (!visfx_direct_begin(vfx) && !visfx_fifo_reserve(vfx, 1))
				visfx_wr(vfx, VISFX_ATTR_DBUF,
					 visfx_card_bo(fb->obj[0])->screen_id & VISFX_SCREEN_B);
			mutex_unlock(&vfx->hw_lock);
		}
		return;
	}
	dx = ps->crtc_x - (ps->src.x1 >> 16);
	dy = ps->crtc_y - (ps->src.y1 >> 16);
	if (!drm_atomic_helper_damage_merged(old, ps, &all))
		return;
	visfx_shmem_sync(fb->obj[0], sps->data[0].vaddr,
			 fb->offsets[0] + all.y1 * fb->pitches[0],
			 drm_rect_height(&all) * fb->pitches[0]);

	mutex_lock(&vfx->hw_lock);
	if (visfx_direct_begin(vfx)) {
		mutex_unlock(&vfx->hw_lock);
		return;
	}
	/* uploads land in image buffer A: show it again after a B front */
	if (vfx->screen_b.bmap && old->fb && visfx_fb_is_screen(old->fb) &&
	    !visfx_fifo_reserve(vfx, 1))
		visfx_wr(vfx, VISFX_ATTR_DBUF, 0);
	vfx->st_uploads++;
	drm_atomic_helper_damage_iter_init(&iter, old, ps);
	drm_atomic_for_each_plane_damage(&iter, &clip) {
		const u8 *src = sps->data[0].vaddr;
		int x = clip.x1 + dx, y = clip.y1 + dy;

		src += fb->offsets[0] + clip.y1 * fb->pitches[0] + clip.x1 * fb->format->cpp[0];
		if (visfx_upload_rect(vfx, &vfx->screen, x, y, drm_rect_width(&clip),
				      drm_rect_height(&clip), src, fb->pitches[0],
				      fb->format->format)) {
			drm_err_ratelimited(&vfx->drm, "damage upload failed\n");
			break;
		}
	}
	mutex_unlock(&vfx->hw_lock);
}

static const struct drm_plane_helper_funcs visfx_plane_helper_funcs = {
	.begin_fb_access = visfx_begin_fb_access,
	.end_fb_access = visfx_end_fb_access,
	.atomic_check = visfx_plane_atomic_check,
	.atomic_update = visfx_plane_atomic_update,
};

static const struct drm_plane_funcs visfx_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	DRM_GEM_SHADOW_PLANE_FUNCS,
};

/* ---- CRTC */

static int visfx_crtc_atomic_check(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	struct visfx_device *vfx = to_visfx(crtc->dev);

	if (cs->gamma_lut && drm_color_lut_size(cs->gamma_lut) != VISFX_GAMMA_SIZE)
		return -EINVAL;
	if (!cs->enable)
		return 0;
	if (vfx->num_timings && visfx_mode_find(vfx, &cs->mode) < 0)
		return -EINVAL;
	return drm_atomic_helper_check_crtc_primary_plane(cs);
}

static void visfx_load_gamma(struct visfx_device *vfx, struct drm_property_blob *blob)
{
	mutex_lock(&vfx->hw_lock);
	visfx_load_lut(vfx, VISFX_IMAGE_LUT, blob ? blob->data : NULL, VISFX_GAMMA_SIZE);
	visfx_overlay_lut(vfx, blob ? blob->data : NULL, VISFX_GAMMA_SIZE);
	mutex_unlock(&vfx->hw_lock);
}

static void visfx_crtc_atomic_flush(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);

	if (cs->color_mgmt_changed)
		visfx_load_gamma(to_visfx(crtc->dev), cs->gamma_lut);
	/* async flips: the attribute entry is written, the event goes now */
	if (cs->async_flip && cs->event) {
		spin_lock_irq(&crtc->dev->event_lock);
		drm_crtc_send_vblank_event(crtc, cs->event);
		spin_unlock_irq(&crtc->dev->event_lock);
		cs->event = NULL;
	}
	/* uploads are done when the commit returns: events go with the next tick */
	drm_crtc_vblank_atomic_flush(crtc, state);
}

static void visfx_crtc_atomic_enable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	struct visfx_device *vfx = to_visfx(crtc->dev);
	int idx = visfx_mode_find(vfx, &cs->mode);

	if (!vfx->screen.bmap)
		return;
	mutex_lock(&vfx->hw_lock);
	if (idx >= 0 && idx != vfx->cur_timing &&
	    visfx_mode_program(vfx, idx, visfx_console_layout(vfx)))
		drm_err(&vfx->drm, "mode %s not programmed\n", cs->mode.name);
	visfx_set_video(vfx, VISFX_VIDEO_ON);
	mutex_unlock(&vfx->hw_lock);
	drm_crtc_vblank_on(crtc);
}

static void visfx_crtc_atomic_disable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct visfx_device *vfx = to_visfx(crtc->dev);

	drm_crtc_vblank_off(crtc);
	mutex_lock(&vfx->hw_lock);
	visfx_set_video(vfx, VISFX_VIDEO_OFF);
	mutex_unlock(&vfx->hw_lock);
}

static const struct drm_crtc_helper_funcs visfx_crtc_helper_funcs = {
	.atomic_check = visfx_crtc_atomic_check,
	.atomic_flush = visfx_crtc_atomic_flush,
	.atomic_enable = visfx_crtc_atomic_enable,
	.atomic_disable = visfx_crtc_atomic_disable,
};

static const struct drm_crtc_funcs visfx_crtc_funcs = {
#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 3, 0)
	.atomic_create_state = drm_atomic_helper_crtc_create_state,
#else
	.reset = drm_atomic_helper_crtc_reset,
#endif
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	/* without the EIM interrupt (irq=0) */
	DRM_CRTC_VBLANK_TIMER_FUNCS,
};

static const struct drm_crtc_funcs visfx_crtc_irq_funcs = {
#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 3, 0)
	.atomic_create_state = drm_atomic_helper_crtc_create_state,
#else
	.reset = drm_atomic_helper_crtc_reset,
#endif
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = visfx_enable_vblank,
	.disable_vblank = visfx_disable_vblank,
};

/* ---- encoder, connector */

static const struct drm_encoder_funcs visfx_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

/* the ROM factory timings and flash records; the boot size alone without any */
static int visfx_connector_get_modes(struct drm_connector *connector)
{
	struct visfx_device *vfx = to_visfx(connector->dev);
	const struct drm_edid *edid = connector->ddc ? drm_edid_read(connector) : NULL;
	struct drm_display_mode *m;
	unsigned int i;
	int count = 0;

	/* the EDID property and display info; modes stay the timings the card can be given */
	drm_edid_connector_update(connector, edid);
	/* no monitor answered on the analog DDC: a digital one as HP's FlatPanelEnable */
	if (connector->ddc && !edid)
		visfx_outputs_add(vfx, VISFX_CFG_FP_EN);
	if (edid) {
		char name[16] = "";

		drm_edid_get_monitor_name(drm_edid_raw(edid), name, sizeof(name));
		drm_dbg_kms(connector->dev, "EDID: %s\n", name);
		drm_edid_free(edid);
	}

	for (i = 0; i < vfx->num_timings; i++) {
		struct drm_display_mode t;

		visfx_timing_to_mode(&vfx->timings[i], &t);
		if (!visfx_mode_listed(vfx, i, drm_mode_vrefresh(&t)))
			continue;
		if ((int)i == vfx->cur_timing)
			t.type |= DRM_MODE_TYPE_PREFERRED;
		m = drm_mode_duplicate(connector->dev, &t);
		if (!m)
			continue;
		drm_mode_probed_add(connector, m);
		count++;
	}
	if (count)
		return count;
	m = drm_cvt_mode(connector->dev, vfx->width, vfx->height, 60, false, false, false);
	if (!m)
		return 0;
	m->type |= DRM_MODE_TYPE_PREFERRED | DRM_MODE_TYPE_DRIVER;
	drm_mode_probed_add(connector, m);
	return 1;
}

static const struct drm_connector_helper_funcs visfx_connector_helper_funcs = {
	.get_modes = visfx_connector_get_modes,
};

static const struct drm_connector_funcs visfx_connector_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static enum drm_mode_status visfx_mode_valid(struct drm_device *drm,
					     const struct drm_display_mode *m)
{
	struct visfx_device *vfx = to_visfx(drm);

	if (!vfx->num_timings)
		return m->hdisplay == vfx->width && m->vdisplay == vfx->height ? MODE_OK : MODE_BAD;
	if (m->hdisplay > vfx->max_w || m->vdisplay > vfx->max_h)
		return MODE_MEM;
	return visfx_mode_find(vfx, m) >= 0 ? MODE_OK : MODE_BAD;
}

static const struct drm_mode_config_funcs visfx_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.mode_valid = visfx_mode_valid,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

int visfx_kms_init(struct visfx_device *vfx)
{
	struct drm_device *drm = &vfx->drm;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.min_width = 1;
	drm->mode_config.min_height = 1;
	drm->mode_config.max_width = vfx->max_w;
	/* screen object A / B by attribute entry 0, events at once for async flips */
	drm->mode_config.async_page_flip = true;
	drm->mode_config.max_height = vfx->max_h;
	drm->mode_config.preferred_depth = vfx->screen_cpp == 1 ? 8 : 24;
	drm->mode_config.quirk_addfb_prefer_host_byte_order = true;
	drm->mode_config.funcs = &visfx_mode_config_funcs;

	ret = drm_universal_plane_init(drm, &vfx->primary, 0, &visfx_plane_funcs,
				       vfx->screen_cpp == 1 ? visfx_formats8 : visfx_formats32,
				       vfx->screen_cpp == 1 ? ARRAY_SIZE(visfx_formats8) :
							      ARRAY_SIZE(visfx_formats32), NULL,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&vfx->primary, &visfx_plane_helper_funcs);
	drm_plane_enable_fb_damage_clips(&vfx->primary);

	if (visfx_cursor_enabled()) {
		ret = visfx_cursor_init(vfx);
		if (ret)
			return ret;
	}
	ret = drm_crtc_init_with_planes(drm, &vfx->crtc, &vfx->primary,
					visfx_cursor_enabled() ? &vfx->cursor : NULL,
					vfx->irq >= 0 ? &visfx_crtc_irq_funcs : &visfx_crtc_funcs,
					NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&vfx->crtc, &visfx_crtc_helper_funcs);
	ret = visfx_overlay_init(vfx);
	if (ret)
		return ret;
	drm_mode_crtc_set_gamma_size(&vfx->crtc, VISFX_GAMMA_SIZE);
	drm_crtc_enable_color_mgmt(&vfx->crtc, 0, false, VISFX_GAMMA_SIZE);

	ret = drm_encoder_init(drm, &vfx->encoder, &visfx_encoder_funcs,
			       DRM_MODE_ENCODER_DAC, NULL);
	if (ret)
		return ret;
	vfx->encoder.possible_crtcs = drm_crtc_mask(&vfx->crtc);

	ret = visfx_ddc_init(vfx);
	if (ret)
		return ret;
	ret = drm_connector_init_with_ddc(drm, &vfx->connector, &visfx_connector_funcs,
					  DRM_MODE_CONNECTOR_VGA,
					  visfx_ddc_enabled() ? &vfx->ddc : NULL);
	if (ret)
		return ret;
	drm_connector_helper_add(&vfx->connector, &visfx_connector_helper_funcs);
	ret = drm_connector_attach_encoder(&vfx->connector, &vfx->encoder);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;
	drm_mode_config_reset(drm);
	return 0;
}
