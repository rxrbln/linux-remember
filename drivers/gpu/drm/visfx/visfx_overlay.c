// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP VISUALIZE-FX5/FX10 overlay plane: the 8 overlay planes in static
 * buffer 4 over the X server's 32 bpp layout (hp-visualize docs/overlay.md).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Transparency is a colour key: overlay pixel 255 shows the image where the
 * attribute nibble's bit 3 is set (key registers 0x800248 / 0x80024c).  The
 * overlay is keyed everywhere and filled with the key; the plane uploads C8
 * images (255 transparent) in format 2.  Which of LUT 2 / 3 overlay pixels
 * use is open: both get the CRTC palette.  Opt-in (overlay=1, xinit=1).
 */
#include <linux/module.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>

#include "visfx_drv.h"

static bool visfx_use_overlay;
module_param_named(overlay, visfx_use_overlay, bool, 0444);
MODULE_PARM_DESC(overlay, "KMS overlay plane on the 8 overlay planes (xinit=1; default off)");

#define VISFX_OVERLAY_KEY	0xff
#define VISFX_ATTR_KEY_MASK	0x88888888	/* attribute nibble bit 3: 0 = colour key on (card test) */

static const u32 visfx_overlay_formats[] = { DRM_FORMAT_C8 };

bool visfx_overlay_enabled(struct visfx_device *vfx)
{
	return visfx_use_overlay && !visfx_console_layout(vfx) &&
	       vfx->static_surf[VISFX_STATIC_OVERLAY].bmap;
}

static struct visfx_surface visfx_overlay_surf(struct visfx_device *vfx)
{
	struct visfx_surface s = vfx->static_surf[VISFX_STATIC_OVERLAY];

	s.fmt = VISFX_FMT_OVERLAY;
	return s;
}

/*
 * paintOverlaysTransparent for the whole screen and the key registers; the
 * scanout shows the overlay planes over the image whether or not the
 * overlay KMS plane is enabled (random card memory otherwise).  On the card
 * nibble bit 3 clear keys overlay pixel 255 out, set shows the overlay.
 */
int visfx_overlay_hw_init(struct visfx_device *vfx)
{
	struct visfx_surface ov = visfx_overlay_surf(vfx);
	int ret;

	ret = visfx_fifo_reserve(vfx, 3);
	if (ret)
		return ret;
	visfx_wr(vfx, 0x800248, 0x00ffffff);
	visfx_wr(vfx, 0x80024c, 0x00ffffff);
	visfx_wr(vfx, 0x800264, 0x00010002);
	return visfx_fill_rect(vfx, &ov, 0, 0, vfx->max_w, vfx->max_h, 0xffffffff) ?:
	       visfx_fill_rect_mask(vfx, &vfx->static_surf[VISFX_STATIC_ATTR], 0, 0,
				    vfx->max_w, vfx->max_h, 0, VISFX_ATTR_KEY_MASK);
}

void visfx_overlay_lut(struct visfx_device *vfx, const struct drm_color_lut *c, unsigned int n)
{
	if (!visfx_overlay_enabled(vfx))
		return;
	visfx_load_lut(vfx, 2, c, n);
	visfx_load_lut(vfx, 3, c, n);
}

static int visfx_overlay_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *cs = NULL;

	if (ps->crtc)
		cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	return drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING, true, true);
}

static void visfx_overlay_clear(struct visfx_device *vfx, const struct drm_rect *r)
{
	struct visfx_surface ov = visfx_overlay_surf(vfx);

	if (drm_rect_visible(r))
		visfx_fill_rect(vfx, &ov, r->x1, r->y1, drm_rect_width(r), drm_rect_height(r),
				0xffffffff);
}

static void visfx_overlay_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct visfx_device *vfx = to_visfx(plane->dev);
	struct drm_plane_state *ps = plane->state;
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_shadow_plane_state *sps = to_drm_shadow_plane_state(ps);
	struct drm_framebuffer *fb = ps->fb;
	struct visfx_surface ov = visfx_overlay_surf(vfx);
	const u8 *src;

	mutex_lock(&vfx->hw_lock);
	if (visfx_direct_begin(vfx))
		goto out;
	if (old->visible && !drm_rect_equals(&old->dst, &ps->dst))
		visfx_overlay_clear(vfx, &old->dst);
	if (!fb || !ps->visible)
		goto out;
	visfx_shmem_sync(fb->obj[0], sps->data[0].vaddr,
			 fb->offsets[0] + (ps->src.y1 >> 16) * fb->pitches[0],
			 drm_rect_height(&ps->dst) * fb->pitches[0]);
	src = (const u8 *)sps->data[0].vaddr + fb->offsets[0] +
	      (ps->src.y1 >> 16) * fb->pitches[0] + (ps->src.x1 >> 16);
	if (visfx_upload_rect(vfx, &ov, ps->dst.x1, ps->dst.y1, drm_rect_width(&ps->dst),
			      drm_rect_height(&ps->dst), src, fb->pitches[0], DRM_FORMAT_C8))
		drm_err_ratelimited(&vfx->drm, "overlay upload failed\n");
out:
	mutex_unlock(&vfx->hw_lock);
}

static void visfx_overlay_disable(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct visfx_device *vfx = to_visfx(plane->dev);
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);

	mutex_lock(&vfx->hw_lock);
	if (!visfx_direct_begin(vfx) && old->visible)
		visfx_overlay_clear(vfx, &old->dst);
	mutex_unlock(&vfx->hw_lock);
}

static const struct drm_plane_helper_funcs visfx_overlay_helper_funcs = {
	DRM_GEM_SHADOW_PLANE_HELPER_FUNCS,
	.atomic_check = visfx_overlay_check,
	.atomic_update = visfx_overlay_update,
	.atomic_disable = visfx_overlay_disable,
};

static const struct drm_plane_funcs visfx_overlay_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	DRM_GEM_SHADOW_PLANE_FUNCS,
};

int visfx_overlay_init(struct visfx_device *vfx)
{
	int ret;

	if (!visfx_overlay_enabled(vfx))
		return 0;
	ret = drm_universal_plane_init(&vfx->drm, &vfx->overlay, drm_crtc_mask(&vfx->crtc),
				       &visfx_overlay_funcs, visfx_overlay_formats,
				       ARRAY_SIZE(visfx_overlay_formats), NULL,
				       DRM_PLANE_TYPE_OVERLAY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&vfx->overlay, &visfx_overlay_helper_funcs);
	return 0;
}
