// SPDX-License-Identifier: GPL-2.0-only
/*
 * SGI VPro (Odyssey): hardware cursor plane and the TrueColor gamma ramp
 * (cursor/colour map/interrupt reference §1, §2; T unless noted).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/iosys-map.h>
#include <linux/slab.h>
#include <linux/version.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem.h>
#include <drm/drm_print.h>

#include "odyssey_drv.h"

#define DBE_CURSOR_IMAGE	0x2500	/* 32 x 32 x 4 bits, 128 words */
#define DBE_CURSOR_POS		0x2580
#define DBE_CURSOR_COLOR	0x2590	/* 15 colour registers */
#define DBE_CURSOR_MASK		0x25c0	/* 32 x 32 x 2 bits, 64 words */
#define DBE_GAMMA		0x1a00	/* 0x600 entries */
#define CURSOR_NCOLORS		15

/*
 * Only the traced cursor content is produced: colour nibbles 0/1 (registers
 * 0x2590/0x2591) and mask values 3 (shown) / 0 (transparent); nibbles 2..15
 * and mask values 1/2 are not decoded.  ARGB images with binary alpha and at
 * most two opaque colours map exactly; others are refused (software cursor).
 */
struct odsy_cursor_state {
	struct drm_plane_state base;
	bool on;
	u32 image[128];
	u32 mask[64];
	u32 color[2];
};

#define to_cursor_state(s)	container_of(s, struct odsy_cursor_state, base)

static const u32 odsy_cursor_formats[] = {
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_BGRA8888,	/* host order ARGB on big-endian */
};

/* 8-bit channels to R10 << 20 | G10 << 10 | B10 as (c16 >> 6) of the X server */
static u32 odsy_rgb10(u32 rgb)
{
	u32 r = (rgb >> 16) & 0xff, g = (rgb >> 8) & 0xff, b = rgb & 0xff;

	return (r << 2 | r >> 6) << 20 | (g << 2 | g >> 6) << 10 | (b << 2 | b >> 6);
}

static int odsy_cursor_convert(struct drm_framebuffer *fb, const void *vaddr,
			       struct odsy_cursor_state *cs)
{
	u32 x, y, ncol = 0, rgb[2] = { };

	memset(cs->image, 0, sizeof(cs->image));
	memset(cs->mask, 0, sizeof(cs->mask));
	for (y = 0; y < fb->height; y++) {
		const u8 *row = vaddr + fb->offsets[0] + y * fb->pitches[0];

		for (x = 0; x < fb->width; x++) {
			u32 p = fb->format->format == DRM_FORMAT_ARGB8888 ?
				le32_to_cpup((const __le32 *)(row + 4 * x)) :
				be32_to_cpup((const __be32 *)(row + 4 * x));
			u32 a = p >> 24, c, i;

			if (!a)
				continue;
			if (a != 0xff)
				return -EINVAL;
			c = p & 0xffffff;
			for (i = 0; i < ncol && rgb[i] != c; i++)
				;
			if (i == ncol) {
				if (ncol == 2)
					return -EINVAL;
				rgb[ncol++] = c;
			}
			/* image word y * 4 + x / 8, nibble 4 * (x % 8); mask word y * 2 + x / 16 */
			cs->image[y * 4 + x / 8] |= i << (4 * (x % 8));
			cs->mask[y * 2 + x / 16] |= 3u << (2 * (x % 16));
		}
	}
	cs->color[0] = odsy_rgb10(rgb[0]);
	cs->color[1] = odsy_rgb10(rgb[1]);
	return 0;
}

static int odsy_cursor_atomic_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct odsy_cursor_state *cs = to_cursor_state(ps);
	struct drm_crtc_state *crs = NULL;
	struct drm_framebuffer *fb = ps->fb;
	struct iosys_map map;
	int ret;

	cs->on = false;
	if (ps->crtc)
		crs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	ret = drm_atomic_helper_check_plane_state(ps, crs, DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING, true, true);
	if (ret || !ps->visible)
		return ret;
	if (odsy_is_board(fb->obj[0]) || fb->width > 32 || fb->height > 32)
		return -EINVAL;
	ret = drm_gem_vmap(fb->obj[0], &map);
	if (ret)
		return ret;
	ret = map.is_iomem ? -EINVAL : odsy_cursor_convert(fb, map.vaddr, cs);
	drm_gem_vunmap(fb->obj[0], &map);
	cs->on = !ret;
	return ret;
}

/* reg 0x2580: (x - xhot) << 16 | ((y - yhot) & 0xffff), no clipping (§1e) */
static void odsy_cursor_pos(struct odsy_device *odsy, int x, int y)
{
	odsy_dbe_write(odsy, DBE_CURSOR_POS, ((u32)x & 0xffff) << 16 | ((u32)y & 0xffff));
}

/*
 * DisplayCursor (§1a): control 0, image and mask, control 1 at the first
 * display / 3 afterwards, position, the 15 colours.
 */
static void odsy_cursor_load(struct odsy_device *odsy, const struct odsy_cursor_state *cs,
			     int x, int y)
{
	u32 w[1 + 128 + 1 + 64], col[1 + CURSOR_NCOLORS] = { }, n = 0, i;

	w[n++] = DBE_HDR(3, DBE_CURSOR_IMAGE, 128);
	for (i = 0; i < 128; i++)
		w[n++] = cs->image[i];
	w[n++] = DBE_HDR(3, DBE_CURSOR_MASK, 64);
	for (i = 0; i < 64; i++)
		w[n++] = cs->mask[i];
	/* index 0 background, 1 foreground, 2 black, 3..14 zero, as the X server */
	col[0] = DBE_HDR(3, DBE_CURSOR_COLOR, CURSOR_NCOLORS);
	col[1] = cs->color[0];
	col[2] = cs->color[1];

	mutex_lock(&odsy->hw_lock);
	odsy_dbe_op7(odsy, DBE_CURSOR_ENABLE, 0);
	odsy_dbe_stream(odsy, w, n);
	odsy_dbe_op7(odsy, DBE_CURSOR_ENABLE, odsy->cursor_once ? 3 : 1);
	odsy_cursor_pos(odsy, x, y);
	odsy_dbe_stream(odsy, col, ARRAY_SIZE(col));
	mutex_unlock(&odsy->hw_lock);
	odsy->cursor_once = true;
	odsy->cursor_shown = true;
	memcpy(odsy->cursor_image, cs->image, sizeof(cs->image));
	memcpy(odsy->cursor_mask, cs->mask, sizeof(cs->mask));
	memcpy(odsy->cursor_color, cs->color, sizeof(cs->color));
}

static void odsy_cursor_hide(struct odsy_device *odsy)
{
	mutex_lock(&odsy->hw_lock);
	odsy_dbe_op7(odsy, DBE_CURSOR_ENABLE, 0);
	mutex_unlock(&odsy->hw_lock);
	odsy->cursor_shown = false;
}

static void odsy_cursor_atomic_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct odsy_device *odsy = to_odsy(plane->dev);
	struct drm_plane_state *ps = plane->state;
	struct odsy_cursor_state *cs = to_cursor_state(ps);

	if (!ps->fb || !ps->visible || !cs->on) {
		odsy_cursor_hide(odsy);
		return;
	}
	if (!odsy->cursor_shown || memcmp(odsy->cursor_image, cs->image, sizeof(cs->image)) ||
	    memcmp(odsy->cursor_mask, cs->mask, sizeof(cs->mask)) ||
	    memcmp(odsy->cursor_color, cs->color, sizeof(cs->color))) {
		odsy_cursor_load(odsy, cs, ps->crtc_x, ps->crtc_y);
		return;
	}
	mutex_lock(&odsy->hw_lock);
	odsy_cursor_pos(odsy, ps->crtc_x, ps->crtc_y);
	mutex_unlock(&odsy->hw_lock);
}

static void odsy_cursor_atomic_disable(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	odsy_cursor_hide(to_odsy(plane->dev));
}

/* moves of the same image: one position write */
static int odsy_cursor_async_check(struct drm_plane *plane, struct drm_atomic_commit *state,
				   bool flip)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);

	if (!plane->state || !plane->state->visible || plane->state->fb != ps->fb ||
	    plane->state->crtc != ps->crtc || ps->crtc_w != plane->state->crtc_w ||
	    ps->crtc_h != plane->state->crtc_h || !to_cursor_state(plane->state)->on)
		return -EINVAL;
	return 0;
}

static void odsy_cursor_async_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct odsy_device *odsy = to_odsy(plane->dev);

	plane->state->crtc_x = ps->crtc_x;
	plane->state->crtc_y = ps->crtc_y;
	plane->state->src_x = ps->src_x;
	plane->state->src_y = ps->src_y;
	swap(plane->state->fb, ps->fb);
	mutex_lock(&odsy->hw_lock);
	odsy_cursor_pos(odsy, ps->crtc_x, ps->crtc_y);
	mutex_unlock(&odsy->hw_lock);
}

static const struct drm_plane_helper_funcs odsy_cursor_helper_funcs = {
	.atomic_check = odsy_cursor_atomic_check,
	.atomic_update = odsy_cursor_atomic_update,
	.atomic_disable = odsy_cursor_atomic_disable,
	.atomic_async_check = odsy_cursor_async_check,
	.atomic_async_update = odsy_cursor_async_update,
};

static struct drm_plane_state *odsy_cursor_duplicate_state(struct drm_plane *plane)
{
	struct odsy_cursor_state *cs;

	if (!plane->state)
		return NULL;
	cs = kmemdup(to_cursor_state(plane->state), sizeof(*cs), GFP_KERNEL);
	if (!cs)
		return NULL;
	__drm_atomic_helper_plane_duplicate_state(plane, &cs->base);
	return &cs->base;
}

static void odsy_cursor_destroy_state(struct drm_plane *plane, struct drm_plane_state *s)
{
	__drm_atomic_helper_plane_destroy_state(s);
	kfree(to_cursor_state(s));
}

#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 3, 0)
static struct drm_plane_state *odsy_cursor_create_state(struct drm_plane *plane)
{
	struct odsy_cursor_state *cs = kzalloc(sizeof(*cs), GFP_KERNEL);

	if (!cs)
		return ERR_PTR(-ENOMEM);
	__drm_atomic_helper_plane_state_init(&cs->base, plane);
	return &cs->base;
}
#define ODSY_CURSOR_STATE_FUNCS	.atomic_create_state = odsy_cursor_create_state
#else
static void odsy_cursor_reset(struct drm_plane *plane)
{
	struct odsy_cursor_state *cs = kzalloc(sizeof(*cs), GFP_KERNEL);

	if (plane->state)
		odsy_cursor_destroy_state(plane, plane->state);
	if (cs)
		__drm_atomic_helper_plane_reset(plane, &cs->base);
	else
		plane->state = NULL;
}
#define ODSY_CURSOR_STATE_FUNCS	.reset = odsy_cursor_reset
#endif

static const struct drm_plane_funcs odsy_cursor_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	ODSY_CURSOR_STATE_FUNCS,
	.atomic_duplicate_state = odsy_cursor_duplicate_state,
	.atomic_destroy_state = odsy_cursor_destroy_state,
};

int odsy_cursor_init(struct odsy_device *odsy)
{
	struct drm_device *drm = &odsy->drm;
	int ret;

	ret = drm_universal_plane_init(drm, &odsy->cursor, 0, &odsy_cursor_funcs,
				       odsy_cursor_formats, ARRAY_SIZE(odsy_cursor_formats), NULL,
				       DRM_PLANE_TYPE_CURSOR, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&odsy->cursor, &odsy_cursor_helper_funcs);
	drm->mode_config.cursor_width = 32;
	drm->mode_config.cursor_height = 32;
	/* odsyCursorInit: the initial control word, cursor off */
	mutex_lock(&odsy->hw_lock);
	odsy_dbe_op7(odsy, DBE_CURSOR_ENABLE, 0);
	mutex_unlock(&odsy->hw_lock);
	return 0;
}

/*
 * Gamma: the 0x600 entry ramp at LUT 0x1a00 (§2c).  That TrueColor pixels
 * are shown through it is an inference (the DID mode word selects the LUT,
 * not decoded).  Entry i stands for the 12-bit channel value
 * c(i) = i (i < 0x200), 2 (i - 0x100) (i < 0x300), 4 (i - 0x200), and holds
 * R10/G10/B10 from each channel's own table (16-bit table >> 6), so a
 * 4096-entry GAMMA_LUT indexed by c is sampled exactly.  BRDMGRsetColors
 * packet: op 7 with the run length, odd word totals padded with 0x70000000.
 */
static u32 gamma_c(u32 i)
{
	return i < 0x200 ? i : i < 0x300 ? 2 * (i - 0x100) : 4 * (i - 0x200);
}

void odsy_load_gamma(struct odsy_device *odsy, struct drm_property_blob *blob)
{
	const struct drm_color_lut *lut = blob ? blob->data : NULL;
	u32 n = 0, i, *w;

	w = kvmalloc_array(0x600 + 2, sizeof(u32), GFP_KERNEL);
	if (!w)
		return;
	w[n++] = DBE_HDR(7, DBE_GAMMA, 0x600);
	for (i = 0; i < 0x600; i++) {
		u32 c = gamma_c(i);

		/* without a LUT the shipped exponent 1.0: c >> 2 per channel (odsyInitGammaMap) */
		if (lut)
			w[n++] = (lut[c].red >> 6) << 20 | (lut[c].green >> 6) << 10 | lut[c].blue >> 6;
		else
			w[n++] = (c >> 2) << 20 | (c >> 2) << 10 | c >> 2;
	}
	if (n & 1)
		w[n++] = DBE_HDR(7, 0, 0);
	mutex_lock(&odsy->hw_lock);
	if (odsy_dbe_stream(odsy, w, n))
		drm_err_ratelimited(&odsy->drm, "gamma ramp load failed\n");
	mutex_unlock(&odsy->hw_lock);
	kvfree(w);
}
