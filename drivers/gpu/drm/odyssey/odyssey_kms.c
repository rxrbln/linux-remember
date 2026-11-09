// SPDX-License-Identifier: GPL-2.0-only
/*
 * SGI VPro (Odyssey) KMS: one CRTC driven by the 21-step timing load of
 * BRDMGRloadTimingTable (MS §4), the primary plane uploaded by DMA from
 * system memory or shown from the board's display set, a VGA connector
 * with DDC on I2C port 0.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/delay.h>
#include <linux/iosys-map.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/version.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_edid.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_vblank_helper.h>

#include "odyssey_drv.h"

static bool odsy_prom_mode = true;
module_param_named(prom_mode, odsy_prom_mode, bool, 0444);
MODULE_PARM_DESC(prom_mode, "Keep the PROM's video timing, no timing load (default on, first bring-up)");

static char *odsy_monitor = "";
module_param_named(monitor, odsy_monitor, charp, 0444);
MODULE_PARM_DESC(monitor, "72hz: IRIX's built-in 1280x1024_72 console timing (Buzz B only)");

/*
 * odsy_timings.o default_1280x1024_72_timing (MS §11, T): the shipped
 * 1280x1024_72 geometry with the last vsync line's CSYNC rising at 1H - HSync
 * (block_ser), DAC_Cntrl 6 and no genlock words; IRIX's odsyReset selects it
 * for the textport with monitor=72hz on Buzz B only.
 */
static const struct drm_display_mode odsy_mode_72 = {
	DRM_MODE("1280x1024", DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED, 129250,
		 1280, 1310, 1450, 1680, 0, 1024, 1027, 1030, 1065, 0,
		 DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC)
};

/*
 * Plane formats: RGBX8888 (bytes X, B, G, R) is the board's 32-bit word
 * 0xXXBBGGRR of the IRIX TrueColor visuals and goes out as is; XRGB8888
 * and the host order BGRX8888 (fbcon, legacy AddFB on big-endian) are
 * rearranged into it on the CPU.  All of them use the X server's traced
 * TrueColor image descriptor (X ref: 0x8223305a / 0x3201004c).
 */
static const u32 odsy_formats[] = {
	DRM_FORMAT_RGBX8888,
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_BGRX8888,
	DRM_FORMAT_XBGR8888,
};


/* IRIX fallback format 1280x1024_60 (modesetting reference §1, MS §5 example) */
static const struct drm_display_mode odsy_fallback_mode = {
	DRM_MODE("1280x1024", DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED, 108000,
		 1280, 1328, 1440, 1688, 0, 1024, 1025, 1028, 1066, 0,
		 DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC)
};

/*
 * Stereo video formats: the shipped ODSY presets without option board
 * (VOF records, coverage audit §9.4: DP_Cntrl 0x40, two eye fields, T).
 * The generator reproduces their tables and words byte-exact; the field
 * geometry is the preset's.  KMS mode: field 0 timing, flagged
 * DRM_MODE_FLAG_3D_FIELD_ALTERNATIVE, the closest DRM layout to the two eye
 * fields per frame (DRM has no frame-sequential value).
 */
struct odsy_stereo_preset {
	u32 hact, hfp, hs, hbp, clock_hz;
	struct odsy_field field[2];
};

#define ODSY_EYES(vs0, vbp0, vs1, vbp1, vact, vfp)					\
	{ { vs0, vbp0, vact, vfp, ODSY_VSYNC_SERRATED, ODSY_EYE_LEFT },		\
	  { vs1, vbp1, vact, vfp, ODSY_VSYNC_SERRATED, ODSY_EYE_RIGHT } }

static const struct odsy_stereo_preset odsy_stereo_presets[] = {
	{ 1024, 26, 104, 182, 103502592, ODSY_EYES(6, 30, 3, 33, 768, 3) },	/* 1024x768_96s */
	{ 1280, 40, 148, 104, 162079488, ODSY_EYES(6, 42, 3, 45, 1024, 2) },	/* 1280x1024_96s */
	{ 1280, 62, 200, 268, 194394000, ODSY_EYES(6, 42, 3, 45, 1024, 2) },	/* 1280x1024_100s */
};

static void odsy_stereo_mode(const struct odsy_stereo_preset *p, struct drm_display_mode *m)
{
	const struct odsy_field *f = &p->field[0];

	memset(m, 0, sizeof(*m));
	m->type = DRM_MODE_TYPE_DRIVER;
	m->clock = p->clock_hz / 1000;
	m->hdisplay = p->hact;
	m->hsync_start = p->hact + p->hfp;
	m->hsync_end = m->hsync_start + p->hs;
	m->htotal = m->hsync_end + p->hbp;
	m->vdisplay = f->vact;
	m->vsync_start = f->vact + f->vfp;
	m->vsync_end = m->vsync_start + f->vs;
	m->vtotal = m->vsync_end + f->vbp;
	m->flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC | DRM_MODE_FLAG_3D_FIELD_ALTERNATIVE;
	drm_mode_set_name(m);
}

static const struct odsy_stereo_preset *odsy_stereo_preset_for(const struct drm_display_mode *m)
{
	struct drm_display_mode pm;
	u32 i;

	for (i = 0; i < ARRAY_SIZE(odsy_stereo_presets); i++) {
		odsy_stereo_mode(&odsy_stereo_presets[i], &pm);
		if (drm_mode_match(&pm, m, DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK |
				   DRM_MODE_MATCH_FLAGS | DRM_MODE_MATCH_3D_FLAGS))
			return &odsy_stereo_presets[i];
	}
	return NULL;
}

/* widget revision 2 (Buzz A minor 2) default format 1280x720_72 (VAR §5, DDC §8, T) */
static const struct drm_display_mode odsy_fallback_mode_a2 = {
	DRM_MODE("1280x720", DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED, 90859,
		 1280, 1328, 1424, 1656, 0, 720, 723, 726, 762, 0,
		 DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC)
};

/*
 * What the X server refuses on widget revision 2 (VAR §5, T): the
 * 1280x1024_96s stereo format, and 1280x1024_60 with a 16-byte pixel set.
 */
static bool odsy_a2_refused(struct odsy_device *odsy, const struct drm_display_mode *m)
{
	if (!odsy_buzz_a2(odsy))
		return false;
	if (odsy_stereo_preset_for(m) == &odsy_stereo_presets[1])
		return true;
	return m->hdisplay == 1280 && m->vdisplay == 1024 && drm_mode_vrefresh(m) == 60 &&
	       odsy->scan_depth == 3;
}

struct odsy_crtc_state {
	struct drm_crtc_state base;
	struct odsy_vtg *vtg;		/* tables and records of a new mode */
};

#define to_odsy_crtc_state(s)	container_of(s, struct odsy_crtc_state, base)

/*
 * The fallback modes are shipped presets: their PLL search runs with the
 * VOF DesiredFrequency, not the kHz mode clock (1280x720_72 on V6: AMI
 * b2 04 01 8d 23, lPSD 30069f59 only with 90.858570 MHz; variants §5a, T).
 */
static u32 odsy_preset_hz(const struct drm_display_mode *m)
{
	static const struct { const struct drm_display_mode *m; u32 hz; } p[] = {
		{ &odsy_fallback_mode, 107964480 },	/* 1280x1024_60 */
		{ &odsy_fallback_mode_a2, 90858570 },	/* 1280x720_72 */
	};
	u32 i;

	for (i = 0; i < ARRAY_SIZE(p); i++)
		if (drm_mode_match(m, p[i].m, DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK |
				   DRM_MODE_MATCH_FLAGS))
			return p[i].hz;
	return m->clock * 1000;
}

static int odsy_timing_from_mode(struct odsy_device *odsy, const struct drm_display_mode *m,
				 struct odsy_timing *t)
{
	memset(t, 0, sizeof(*t));
	t->gen_scan = 1;
	if (odsy->monitor72 && drm_mode_match(m, &odsy_mode_72, DRM_MODE_MATCH_TIMINGS |
					      DRM_MODE_MATCH_CLOCK | DRM_MODE_MATCH_FLAGS)) {
		*t = (struct odsy_timing){
			.hact = 1280, .hfp = 30, .hs = 140, .hbp = 230,
			.vact = 1024, .vfp = 3, .vs = 3, .vbp = 35,
			.clock_hz = 129250000,	/* 12 MHz * 517 / 48 */
			.ttl_sync = 1, .style = ODSY_VSYNC_BLOCK_SER, .gen_scan = 1, .builtin = true,
		};
		return 0;
	}
	if (m->flags & DRM_MODE_FLAG_3D_MASK) {
		const struct odsy_stereo_preset *p = odsy_stereo_preset_for(m);
		const struct odsy_field *f;

		if (!p)
			return -EINVAL;
		f = &p->field[0];
		*t = (struct odsy_timing){
			.hact = p->hact, .hfp = p->hfp, .hs = p->hs, .hbp = p->hbp,
			.vact = f->vact, .vfp = f->vfp, .vs = f->vs, .vbp = f->vbp,
			.clock_hz = p->clock_hz, .ttl_sync = 1, .style = f->style,
			.gen_scan = 5, .stereo = true,
			.field = p->field, .nfield = ARRAY_SIZE(p->field),
		};
		return 0;
	}
	t->hact = m->hdisplay;
	t->hfp = m->hsync_start - m->hdisplay;
	t->hs = m->hsync_end - m->hsync_start;
	t->hbp = m->htotal - m->hsync_end;
	t->vact = m->vdisplay;
	t->vfp = m->vsync_start - m->vdisplay;
	t->vs = m->vsync_end - m->vsync_start;
	t->vbp = m->vtotal - m->vsync_end;
	t->clock_hz = odsy_preset_hz(m);
	/* TTL_Sync 3 in the presets with negative VESA syncs (MS §9, I) */
	t->ttl_sync = (m->flags & DRM_MODE_FLAG_NHSYNC) && (m->flags & DRM_MODE_FLAG_NVSYNC) ? 3 : 1;
	t->style = ODSY_VSYNC_BLOCK;
	return 0;
}

static bool odsy_is_prom_mode(struct odsy_device *odsy, const struct drm_display_mode *m)
{
	return odsy->keep_prom && m->hdisplay == odsy->prom_w && m->vdisplay == odsy->prom_h;
}

/* the display set ConfigFb left (MEM §2.1): width and rows it covers */
static bool odsy_fits_fb(struct odsy_device *odsy, u32 w, u32 h)
{
	return w <= odsy->scan_pitch16 * 16 && h <= ALIGN(odsy->prom_h, 16);
}

/* odsyLoadTimingTable stream (MS §4, 71 presets x 2 boards T) and BRDMGRVTGcontrol {1, 0} */
static int odsy_load_timing(struct odsy_device *odsy, const struct odsy_vtg *v)
{
	static const u8 ics_order[8] = { 5, 4, 2, 3, 0, 1, 7, 6 };
	u32 nfw = (v->nframe + 1) / 2, nlw = (v->nline + 1) / 2, n = 0, i, c, c3;
	u32 *w;
	int ret;

	w = kvmalloc_array(4 + 128 + 1024 + nfw + nlw + 1, sizeof(u32), GFP_KERNEL);
	if (!w)
		return -ENOMEM;

	mutex_lock(&odsy->hw_lock);
	c = odsy_dbe_read(odsy, DBE_CONTROL);
	odsy_dbe_write(odsy, DBE_DCB_CLOCK, v->dcb & 7);
	/* DDC divider 14..12, I2C divider 17..15, bit 18 off while the clock changes */
	c3 = (c & ~(0x7000 | 0x38000 | 0x40000)) | (v->ddc & 7) << 12 | (v->i2c & 7) << 15;
	odsy_dbe_write(odsy, DBE_CONTROL, c3);
	odsy_dbe_write(odsy, DBE_27CC, 0);
	mutex_unlock(&odsy->hw_lock);

	/* pixel PLL by the strap (board+0x124): > 0 AMI 0x58, else ICS 0x26 (MS §5, S) */
	ret = 0;
	if (odsy->rev > 0) {
		for (i = 0; i < 8 && !ret; i++)
			ret = odsy_pll_write(odsy, 0x58, i, v->ami[i]);
	} else {
		for (i = 0; i < 8 && !ret; i++)
			ret = odsy_pll_write(odsy, 0x26, ics_order[i], v->ics[i]);
		if (!ret)
			ret = odsy_pll_write(odsy, 0x26, 8, 0x5a);
	}
	if (ret)
		drm_err(&odsy->drm, "pixel PLL write failed (%d)\n", ret);
	/* odsy_usdelay(100000), no lock status is read (S/T) */
	msleep(100);

	mutex_lock(&odsy->hw_lock);
	odsy_dbe_write(odsy, DBE_CONTROL, c3 | 0x40000);
	odsy_dbe_write(odsy, DBE_VTG_CONTROL, 1);
	/* clear 256 frame and 2048 line halfwords, then the tables */
	w[n++] = DBE_HDR(3, DBE_FRAMETAB, 128);
	for (i = 0; i < 128; i++)
		w[n++] = 0;
	w[n++] = DBE_HDR(3, DBE_LINESEQ, 1024);
	for (i = 0; i < 1024; i++)
		w[n++] = 0;
	w[n++] = DBE_HDR(3, DBE_FRAMETAB, nfw);
	for (i = 0; i < nfw; i++)
		w[n++] = (2 * i + 1 < v->nframe ? v->frame[2 * i + 1] : 0) << 16 | v->frame[2 * i];
	w[n++] = DBE_HDR(3, DBE_LINESEQ, nlw);
	for (i = 0; i < nlw; i++)
		w[n++] = (2 * i + 1 < v->nline ? v->line[2 * i + 1] : 0) << 16 | v->line[2 * i];
	/* the load ends on a 64-bit store: empty line table header */
	if (n & 1)
		w[n++] = DBE_HDR(3, DBE_LINESEQ, 0);
	ret = odsy_dbe_stream(odsy, w, n);
	odsy_dbe_write(odsy, DBE_WIDTH, v->width);
	odsy_dbe_write(odsy, DBE_HEIGHT, v->height);
	odsy_dbe_write(odsy, DBE_INTERLACE, 0);
	odsy_dbe_write(odsy, DBE_2805, 0);
	odsy_dbe_write(odsy, DBE_2806, 0);
	odsy_dbe_write(odsy, DBE_2929, 0);
	odsy_dbe_write(odsy, DBE_CURSOR_ENABLE, 0);
	odsy_dbe_write(odsy, DBE_DAC_CNTRL, v->dac);
	/* kernel 0x45f4: stereo enable 0x40 also sets 0x80 (S) */
	odsy_dbe_write(odsy, DBE_DP_CNTRL, v->dp | (v->dp & 0x40 ? 0x80 : 0));
	odsy_dbe_write(odsy, DBE_SM_CNTRL, v->sm);
	for (i = 0; i < 12; i++)
		odsy_dbe_write(odsy, DBE_GENLOCK + i, v->gen[i]);
	odsy_dbe_write(odsy, DBE_VTG_CONTROL, v->vtg_control);
	odsy_dbe_write(odsy, DBE_VTG_INIT, v->vtg_init);
	odsy_dbe_write(odsy, DBE_VTG_CHANEN, v->vtg_chanen);
	mutex_unlock(&odsy->hw_lock);
	/* odsyLoadTimingTable ends with the flag interrupt enable (variants §5a, T) */
	if (odsy->irq)
		odsy_wr(odsy, ODSY_FLAGS_MASK, ODSY_FLAGS_ENABLE);
	kvfree(w);
	return ret;
}

/* BRDMGRVTGcontrol {1} (MS §4, variants §5a: 0x2481 = 0x1f0, 0x2483 = 0x3fffff) */
static void odsy_vtg_control(struct odsy_device *odsy, const struct odsy_vtg *v)
{
	mutex_lock(&odsy->hw_lock);
	odsy_dbe_write(odsy, DBE_VTG_CONTROL, v->vtg_control & ~1);
	odsy_dbe_write(odsy, DBE_VTG_CHANEN, v->vtg_chanen | 0x20000);
	mutex_unlock(&odsy->hw_lock);
}

/*
 * Xsgi's start after its ConfigFb and loadTimingTable, in its order
 * (variants §5a, V6 1280x720/16/0, T): setColors gamma ramp and black
 * colormaps, odsyInitDefaultHW (state and both plane clears), setDpyMode
 * table, cursor control 0x2581 = 0 (op 7), VTGcontrol, rrmSetReservedDID
 * rewriting the TrueColor root's mode (DID 0x0a = 0x5215a6, variants §5d/§5f,
 * T), the root window's DID clear.
 */
static void odsy_x_start(struct odsy_device *odsy, struct drm_property_blob *gamma,
			 const struct odsy_vtg *v)
{
	odsy_load_gamma(odsy, gamma);
	odsy_black_cmap(odsy);
	odsy_init_default_hw(odsy);
	odsy_dpy_mode_table(odsy);
	mutex_lock(&odsy->hw_lock);
	odsy_dbe_op7(odsy, DBE_CURSOR_ENABLE, 0);
	mutex_unlock(&odsy->hw_lock);
	odsy_vtg_control(odsy, v);
	mutex_lock(&odsy->hw_lock);
	odsy_dbe_op7(odsy, DBE_DPY_MODE(ODSY_ROOT_DID), ODSY_DPY_MODE_TC);
	mutex_unlock(&odsy->hw_lock);
	odsy_root_did_clear(odsy);
}

/* BRDMGRsetBlanking (X ref SaveScreen, T) */
static void odsy_blank(struct odsy_device *odsy, bool blank)
{
	mutex_lock(&odsy->hw_lock);
	if (blank) {
		odsy_dbe_write(odsy, DBE_VTG_INIT, 0);
		odsy_dbe_write(odsy, DBE_VTG_CHANEN, 0x3fffdf);
	} else {
		/*
		 * The traced unblank reads 0x26c0 and writes it back (the emulator read
		 * 0, 0 was written): the DAC_Cntrl of our timing load, else the read value.
		 */
		odsy_dbe_write(odsy, DBE_DAC_CNTRL,
			       odsy->dac_valid ? odsy->dac : odsy_dbe_read(odsy, DBE_DAC_CNTRL));
		odsy_dbe_write(odsy, DBE_VTG_CHANEN, 0x3fffff);
	}
	odsy->blanked = blank;
	mutex_unlock(&odsy->hw_lock);
}

/* ---- primary plane */

static int odsy_plane_atomic_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *cs = NULL;
	int ret;

	if (ps->crtc)
		cs = drm_atomic_get_new_crtc_state(state, ps->crtc);
	ret = drm_atomic_helper_check_plane_state(ps, cs, DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING, false, false);
	if (ret || !ps->visible)
		return ret;
	/* a screen object of the display set scans out itself: whole screen only */
	if (odsy_is_board(ps->fb->obj[0])) {
		struct odsy_bo *bo = to_odsy_bo(ps->fb->obj[0]);

		if (!bo->screen || ps->src.x1 || ps->src.y1 || ps->fb->offsets[0] ||
		    ps->crtc_x || ps->crtc_y)
			return -EINVAL;
	}
	return 0;
}

static void odsy_convert_row(u32 format, const void *src, u32 *dst, u32 n)
{
	const __le32 *le = src;
	const u32 *he = src;
	u32 i, v;

	switch (format) {
	case DRM_FORMAT_RGBX8888:
		memcpy(dst, src, n * 4);
		break;
	case DRM_FORMAT_XBGR8888:
		for (i = 0; i < n; i++)
			dst[i] = le32_to_cpu(le[i]);
		break;
	case DRM_FORMAT_XRGB8888:
		for (i = 0; i < n; i++) {
			v = le32_to_cpu(le[i]);
			dst[i] = (v & 0xff) << 16 | (v & 0xff00) | ((v >> 16) & 0xff);
		}
		break;
	default:	/* BGRX8888: host order 0x00RRGGBB */
		for (i = 0; i < n; i++) {
			v = he[i];
			dst[i] = (v & 0xff) << 16 | (v & 0xff00) | ((v >> 16) & 0xff);
		}
		break;
	}
}

/* rows of a damage rectangle through the staging buffer, X TrueColor PutImage words */
static int odsy_upload_rect(struct odsy_device *odsy, struct drm_framebuffer *fb,
			    const struct iosys_map *map, const struct drm_rect *r, int dx, int dy)
{
	u32 w = drm_rect_width(r), h = drm_rect_height(r), rows_max, y;
	struct odsy_bo *front = odsy->screen[0];
	int ret = 0;

	if (!front || !w || !h)
		return 0;
	rows_max = odsy->stage_size / (w * 4);
	if (!rows_max)
		return -EINVAL;
	for (y = 0; y < h && !ret; ) {
		u32 rows = min(rows_max, h - y), i;
		struct odsy_xfer_desc d = {
			.board_base = front->board_base, .x = r->x1 + dx, .y = r->y1 + y + dy,
			.pitch16 = front->pitch16, .width = w, .height = rows,
			.host_pitch = w * 4,
		};
		u64 seq;

		odsy_ximage(odsy, false, &d.fmt, &d.dir);

		for (i = 0; i < rows; i++)
			odsy_convert_row(fb->format->format,
					 map->vaddr + (r->y1 + y + i) * fb->pitches[0] + r->x1 * 4,
					 odsy->stage + i * w * 4, w);
		wmb();
		ret = odsy_dma_stage_upload(odsy, &d, odsy->stage_bus, &seq);
		y += rows;
	}
	return ret;
}

/* request the slot toggle (odsySwapBuffer: +0x10b4 = slot mask, MEM §2.2) */
static void odsy_flip_to(struct odsy_device *odsy, int screen)
{
	u32 bit = BIT(ODSY_SWAP_SLOT);
	unsigned long flags;

	if (odsy->displayed == screen)
		return;
	if (screen == 2)
		odsy_root_flip_mode(odsy);
	spin_lock_irqsave(&odsy->port_lock, flags);
	spin_lock(&odsy->flip_lock);
	odsy->flip_expect = (odsy_rd(odsy, ODSY_SWAP_STATE) & bit) ^ bit;
	odsy->flip_wait = 0;
	odsy_wr(odsy, ODSY_SWAP_TOGGLE, bit);
	odsy->displayed = screen;
	spin_unlock(&odsy->flip_lock);
	spin_unlock_irqrestore(&odsy->port_lock, flags);
}

static void odsy_plane_atomic_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct odsy_device *odsy = to_odsy(plane->dev);
	struct drm_plane_state *ps = plane->state;
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_framebuffer *fb = ps->fb;
	struct drm_atomic_helper_damage_iter iter;
	struct drm_rect damage;

	if (!fb || !ps->visible)
		return;
	if (odsy_is_board(fb->obj[0])) {
		odsy_flip_to(odsy, to_odsy_bo(fb->obj[0])->screen);
		return;
	}
	odsy_flip_to(odsy, 1);
	drm_atomic_helper_damage_iter_init(&iter, old, ps);
	drm_atomic_for_each_plane_damage(&iter, &damage) {
		if (odsy_upload_rect(odsy, fb, &to_drm_shadow_plane_state(ps)->data[0], &damage,
				     ps->crtc_x - (ps->src.x1 >> 16), ps->crtc_y - (ps->src.y1 >> 16)))
			drm_err_ratelimited(&odsy->drm, "damage upload failed\n");
	}
}

static int odsy_begin_fb_access(struct drm_plane *plane, struct drm_plane_state *ps)
{
	if (ps->fb && odsy_is_board(ps->fb->obj[0]))
		return 0;
	return drm_gem_begin_shadow_fb_access(plane, ps);
}

static void odsy_end_fb_access(struct drm_plane *plane, struct drm_plane_state *ps)
{
	if (ps->fb && odsy_is_board(ps->fb->obj[0]))
		return;
	drm_gem_end_shadow_fb_access(plane, ps);
}

static const struct drm_plane_helper_funcs odsy_plane_helper_funcs = {
	.begin_fb_access = odsy_begin_fb_access,
	.end_fb_access = odsy_end_fb_access,
	.atomic_check = odsy_plane_atomic_check,
	.atomic_update = odsy_plane_atomic_update,
};

static const struct drm_plane_funcs odsy_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	DRM_GEM_SHADOW_PLANE_FUNCS,
};

/* ---- CRTC */

static int odsy_crtc_atomic_check(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	struct odsy_crtc_state *ocs = to_odsy_crtc_state(cs);
	struct odsy_device *odsy = to_odsy(crtc->dev);
	struct odsy_timing t;
	int ret;

	if (cs->gamma_lut && drm_color_lut_size(cs->gamma_lut) != ODSY_GAMMA_SIZE)
		return -EINVAL;
	if (!cs->enable)
		return 0;
	ret = drm_atomic_helper_check_crtc_primary_plane(cs);
	if (ret)
		return ret;
	if (!drm_atomic_crtc_needs_modeset(cs) || odsy_is_prom_mode(odsy, &cs->mode) || ocs->vtg)
		return 0;
	/* tables and PLL words now, so the commit cannot fail on them */
	ret = odsy_timing_from_mode(odsy, &cs->mode, &t);
	if (ret)
		return ret;
	ocs->vtg = kzalloc(sizeof(*ocs->vtg), GFP_KERNEL);
	if (!ocs->vtg)
		return -ENOMEM;
	ret = odsy_vtg_build(&t, ocs->vtg);
	if (ret) {
		kfree(ocs->vtg);
		ocs->vtg = NULL;
		drm_dbg_kms(&odsy->drm, "no VTG program for " DRM_MODE_FMT ": %d\n",
			    DRM_MODE_ARG(&cs->mode), ret);
		return ret;
	}
	ocs->vtg->stereo = t.stereo;
	/* the retrace interrupt comes once per frame, i.e. per pair of eye fields */
	if (t.nfield > 1) {
		u32 i, tl = 0;

		for (i = 0; i < t.nfield; i++)
			tl += t.field[i].vs + t.field[i].vbp + t.field[i].vact + t.field[i].vfp;
		cs->adjusted_mode.crtc_vtotal = tl;
	}
	return 0;
}

static void odsy_crtc_atomic_enable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	struct odsy_crtc_state *ocs = to_odsy_crtc_state(cs);
	struct odsy_device *odsy = to_odsy(crtc->dev);

	if (ocs->vtg) {
		if (odsy_load_timing(odsy, ocs->vtg)) {
			drm_err(&odsy->drm, "timing load failed\n");
		} else {
			odsy->keep_prom = false;
			WRITE_ONCE(odsy->stereo, ocs->vtg->stereo);
			/* after our ConfigFb: the rest of Xsgi's start (variants §5a) */
			if (odsy->configured && !odsy->dpy_table) {
				odsy_x_start(odsy, cs->gamma_lut, ocs->vtg);
				odsy->dpy_table = true;
			} else {
				odsy_vtg_control(odsy, ocs->vtg);
			}
			odsy->dac = ocs->vtg->dac;
			odsy->dac_valid = true;
			odsy->blanked = false;
		}
		drm_dbg_kms(&odsy->drm, "timing loaded: pixel clock %u kHz (AMI), %u kHz (ICS)\n",
			    ocs->vtg->ami_khz, ocs->vtg->ics_khz);
	} else if (odsy->blanked) {
		odsy_blank(odsy, false);
	}
	odsy->cur_w = cs->mode.hdisplay;
	odsy->cur_h = cs->mode.vdisplay;
	drm_crtc_vblank_on(crtc);
}

static void odsy_crtc_atomic_disable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct odsy_device *odsy = to_odsy(crtc->dev);
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);

	drm_crtc_vblank_off(crtc);
	/*
	 * A mode set that stays on the PROM's timing needs no blank: unblanking
	 * without a timing load writes DAC_Cntrl back from a DBE read whose
	 * hardware value is unknown (X's start left the screen dark).
	 */
	if (odsy->keep_prom && cs->enable && odsy_is_prom_mode(odsy, &cs->mode))
		return;
	odsy_blank(odsy, true);
}

/* a flip's event waits for the slot's display state; others go with the next vblank */
static void odsy_crtc_atomic_flush(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *cs = drm_atomic_get_new_crtc_state(state, crtc);
	struct odsy_device *odsy = to_odsy(crtc->dev);
	unsigned long flags;
	bool pending;

	if (cs->color_mgmt_changed)
		odsy_load_gamma(odsy, cs->gamma_lut);
	spin_lock_irqsave(&odsy->port_lock, flags);
	spin_lock(&odsy->flip_lock);
	pending = (odsy_rd(odsy, ODSY_SWAP_STATE) & BIT(ODSY_SWAP_SLOT)) != odsy->flip_expect;
	if (cs->event && pending && !odsy->flip_event && !drm_crtc_vblank_get(crtc)) {
		odsy->flip_event = cs->event;
		cs->event = NULL;
	}
	spin_unlock(&odsy->flip_lock);
	spin_unlock_irqrestore(&odsy->port_lock, flags);
	if (cs->event)
		drm_crtc_vblank_atomic_flush(crtc, state);
}

/*
 * Retrace handling on the vblank timer (the retrace interrupt routing is
 * open): odsyRetraceHandler re-requests a slot that still mismatches after
 * two retraces and forces it after 301 (3D §12c, S).
 */
/* per retrace: KMS flip and window swap completion (the retrace interrupt or the timer) */
void odsy_retrace(struct odsy_device *odsy)
{
	struct drm_crtc *crtc = &odsy->crtc;
	struct drm_pending_vblank_event *ev = NULL;
	unsigned long flags;

	/* a burst chunk in flight: the swap poller and the next retrace take it */
	if (!spin_trylock_irqsave(&odsy->port_lock, flags))
		return;
	odsy_window_vblank(odsy);

	spin_lock(&odsy->flip_lock);
	if (odsy->flip_event) {
		u32 bit = BIT(ODSY_SWAP_SLOT);
		bool done = (odsy_rd(odsy, ODSY_SWAP_STATE) & bit) == odsy->flip_expect;

		odsy->flip_wait++;
		if (!done && odsy->flip_wait % 2 == 0 && odsy->flip_wait < 301)
			odsy_wr(odsy, ODSY_SWAP_TOGGLE, bit);
		if (done || odsy->flip_wait >= 301) {
			if (!done)
				drm_warn_once(&odsy->drm, "display state of slot %d does not follow +0x10b4\n",
					      ODSY_SWAP_SLOT);
			ev = odsy->flip_event;
			odsy->flip_event = NULL;
		}
	}
	spin_unlock(&odsy->flip_lock);
	spin_unlock_irqrestore(&odsy->port_lock, flags);
	if (ev) {
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		drm_crtc_send_vblank_event(crtc, ev);
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
		drm_crtc_vblank_put(crtc);
	}
}

static bool odsy_handle_vblank_timeout(struct drm_crtc *crtc)
{
	bool ret = drm_crtc_handle_vblank(crtc);

	odsy_retrace(to_odsy(crtc->dev));
	return ret;
}

static const struct drm_crtc_helper_funcs odsy_crtc_helper_funcs = {
	.atomic_check = odsy_crtc_atomic_check,
	.atomic_flush = odsy_crtc_atomic_flush,
	.atomic_enable = odsy_crtc_atomic_enable,
	.atomic_disable = odsy_crtc_atomic_disable,
	.handle_vblank_timeout = odsy_handle_vblank_timeout,
};

#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 3, 0)
static struct drm_crtc_state *odsy_crtc_create_state(struct drm_crtc *crtc)
{
	struct odsy_crtc_state *ocs = kzalloc(sizeof(*ocs), GFP_KERNEL);

	if (!ocs)
		return ERR_PTR(-ENOMEM);
	__drm_atomic_helper_crtc_state_init(&ocs->base, crtc);
	return &ocs->base;
}
#define ODSY_CRTC_STATE_FUNCS	.atomic_create_state = odsy_crtc_create_state
#else
static void odsy_crtc_reset(struct drm_crtc *crtc)
{
	struct odsy_crtc_state *ocs = kzalloc(sizeof(*ocs), GFP_KERNEL);

	if (crtc->state)
		crtc->funcs->atomic_destroy_state(crtc, crtc->state);
	if (ocs)
		__drm_atomic_helper_crtc_reset(crtc, &ocs->base);
	else
		__drm_atomic_helper_crtc_reset(crtc, NULL);
}
#define ODSY_CRTC_STATE_FUNCS	.reset = odsy_crtc_reset
#endif

static struct drm_crtc_state *odsy_crtc_duplicate_state(struct drm_crtc *crtc)
{
	struct odsy_crtc_state *ocs = kzalloc(sizeof(*ocs), GFP_KERNEL);

	if (!ocs)
		return NULL;
	__drm_atomic_helper_crtc_duplicate_state(crtc, &ocs->base);
	return &ocs->base;
}

static void odsy_crtc_destroy_state(struct drm_crtc *crtc, struct drm_crtc_state *s)
{
	struct odsy_crtc_state *ocs = to_odsy_crtc_state(s);

	if (ocs->vtg) {
		odsy_vtg_free(ocs->vtg);
		kfree(ocs->vtg);
	}
	__drm_atomic_helper_crtc_destroy_state(s);
	kfree(ocs);
}

static const struct drm_crtc_funcs odsy_crtc_funcs = {
	ODSY_CRTC_STATE_FUNCS,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = odsy_crtc_duplicate_state,
	.atomic_destroy_state = odsy_crtc_destroy_state,
	DRM_CRTC_VBLANK_TIMER_FUNCS,
};

/* the retrace interrupt arrives every frame: vblank on/off is bookkeeping only */
static int odsy_enable_vblank(struct drm_crtc *crtc)
{
	return 0;
}

static void odsy_disable_vblank(struct drm_crtc *crtc)
{
}

static const struct drm_crtc_funcs odsy_crtc_irq_funcs = {
	ODSY_CRTC_STATE_FUNCS,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = odsy_crtc_duplicate_state,
	.atomic_destroy_state = odsy_crtc_destroy_state,
	.enable_vblank = odsy_enable_vblank,
	.disable_vblank = odsy_disable_vblank,
};

static const struct drm_encoder_funcs odsy_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

/* ---- connector */

static int odsy_add_mode(struct drm_connector *connector, const struct drm_display_mode *m)
{
	struct drm_display_mode *dup = drm_mode_duplicate(connector->dev, m);

	if (!dup)
		return 0;
	drm_mode_probed_add(connector, dup);
	return 1;
}

/*
 * EDID through DDC port 0 only with the strap > 0 (DDC §1, T); without one
 * the IRIX default 1280x1024_60.  With prom_mode only the PROM's size.
 */
static int odsy_connector_get_modes(struct drm_connector *connector)
{
	struct odsy_device *odsy = to_odsy(connector->dev);
	const struct drm_edid *edid = NULL;
	struct drm_display_mode *m;
	int count = 0;
	u32 i;

	if (odsy->keep_prom) {
		if (odsy->prom_w == 1280 && odsy->prom_h == 1024)
			return odsy_add_mode(connector, &odsy_fallback_mode);
		m = drm_cvt_mode(connector->dev, odsy->prom_w, odsy->prom_h, 60, false, false, false);
		if (!m)
			return 0;
		m->type |= DRM_MODE_TYPE_PREFERRED;
		drm_mode_probed_add(connector, m);
		return 1;
	}
	if (odsy->rev > 0)
		edid = drm_edid_read_ddc(connector, &odsy->i2c[0].adap);
	drm_edid_connector_update(connector, edid);
	if (edid) {
		count = drm_edid_connector_add_modes(connector);
		drm_edid_free(edid);
	}
	if (!count) {
		count = odsy_add_mode(connector, odsy_buzz_a2(odsy) ? &odsy_fallback_mode_a2 :
					      &odsy_fallback_mode);
		count += drm_add_modes_noedid(connector, 1280, 1024);
	}
	/* monitor=72hz: the built-in console timing is the only preferred mode */
	if (odsy->monitor72) {
		list_for_each_entry(m, &connector->probed_modes, head)
			m->type &= ~DRM_MODE_TYPE_PREFERRED;
		count += odsy_add_mode(connector, &odsy_mode_72);
	}
	/* listed to clients with DRM_CLIENT_CAP_STEREO_3D only (DRM core) */
	for (i = 0; i < ARRAY_SIZE(odsy_stereo_presets); i++) {
		struct drm_display_mode pm;

		odsy_stereo_mode(&odsy_stereo_presets[i], &pm);
		count += odsy_add_mode(connector, &pm);
	}
	return count;
}

static const struct drm_connector_helper_funcs odsy_connector_helper_funcs = {
	.get_modes = odsy_connector_get_modes,
};

static const struct drm_connector_funcs odsy_connector_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

/* MS §9 limits, the generator's cheap checks, and the PROM's display set */
static enum drm_mode_status odsy_mode_valid(struct drm_device *drm, const struct drm_display_mode *m)
{
	struct odsy_device *odsy = to_odsy(drm);
	struct odsy_timing t;

	if (m->flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_DBLSCAN))
		return MODE_NO_INTERLACE;
	if (odsy->keep_prom)
		return odsy_is_prom_mode(odsy, m) ? MODE_OK : MODE_BAD;
	if (!odsy_fits_fb(odsy, m->hdisplay, m->vdisplay))
		return MODE_MEM;
	if (odsy_timing_from_mode(odsy, m, &t))
		return MODE_NO_STEREO;
	if (odsy_a2_refused(odsy, m))
		return MODE_BAD;
	switch (odsy_vtg_check(&t)) {
	case 0:
		return MODE_OK;
	case -ERANGE:
		return MODE_CLOCK_RANGE;
	default:
		return MODE_BAD;
	}
}

static const struct drm_mode_config_funcs odsy_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.mode_valid = odsy_mode_valid,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

int odsy_kms_init(struct odsy_device *odsy)
{
	struct drm_device *drm = &odsy->drm;
	int ret;

	/* X's ConfigFb zeroes 0x2802/0x2803: the PROM's timing is gone, a mode load follows */
	odsy->keep_prom = odsy_prom_mode && !odsy->configured;
	if (!strcmp(odsy_monitor, "72hz")) {
		if (odsy->buzz_major == 1) {
			odsy->monitor72 = true;
			odsy->keep_prom = false;
			drm_info(drm, "monitor=72hz: built-in 1280x1024_72 console timing\n");
		} else {
			drm_info(drm, "monitor=72hz applies to Buzz B only (IRIX odsyReset), ignored\n");
		}
	} else if (*odsy_monitor && strcmp(odsy_monitor, "60hz")) {
		drm_warn(drm, "monitor=%s unknown (72hz, 60hz)\n", odsy_monitor);
	}
	odsy->displayed = 1;
	odsy->flip_expect = odsy_rd(odsy, ODSY_SWAP_STATE) & BIT(ODSY_SWAP_SLOT);

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	/* also bounds every framebuffer: the 32x32 cursor images; the primary plane covers the CRTC */
	drm->mode_config.min_width = 1;
	drm->mode_config.min_height = 1;
	drm->mode_config.max_width = 4096;
	drm->mode_config.max_height = 2048;
	drm->mode_config.preferred_depth = 24;
	/* fbcon and legacy AddFB draw host order pixels (BGRX8888 here) */
	drm->mode_config.quirk_addfb_prefer_host_byte_order = true;
	drm->mode_config.funcs = &odsy_mode_config_funcs;

	ret = drm_universal_plane_init(drm, &odsy->primary, 0, &odsy_plane_funcs,
				       odsy_formats, ARRAY_SIZE(odsy_formats), NULL,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&odsy->primary, &odsy_plane_helper_funcs);
	drm_plane_enable_fb_damage_clips(&odsy->primary);

	ret = odsy_cursor_init(odsy);
	if (ret)
		return ret;
	ret = drm_crtc_init_with_planes(drm, &odsy->crtc, &odsy->primary, &odsy->cursor,
					odsy->irq ? &odsy_crtc_irq_funcs : &odsy_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&odsy->crtc, &odsy_crtc_helper_funcs);
	drm_mode_crtc_set_gamma_size(&odsy->crtc, ODSY_GAMMA_SIZE);
	drm_crtc_enable_color_mgmt(&odsy->crtc, 0, false, ODSY_GAMMA_SIZE);
	odsy_load_gamma(odsy, NULL);

	ret = drm_encoder_init(drm, &odsy->encoder, &odsy_encoder_funcs, DRM_MODE_ENCODER_DAC, NULL);
	if (ret)
		return ret;
	odsy->encoder.possible_crtcs = drm_crtc_mask(&odsy->crtc);

	ret = drm_connector_init_with_ddc(drm, &odsy->connector, &odsy_connector_funcs,
					  DRM_MODE_CONNECTOR_VGA, &odsy->i2c[0].adap);
	if (ret)
		return ret;
	drm_connector_helper_add(&odsy->connector, &odsy_connector_helper_funcs);
	odsy->connector.stereo_allowed = true;
	if (odsy->rev > 0)
		odsy->connector.polled = DRM_CONNECTOR_POLL_CONNECT | DRM_CONNECTOR_POLL_DISCONNECT;
	drm_connector_attach_encoder(&odsy->connector, &odsy->encoder);

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;
	drm_mode_config_reset(drm);
	return 0;
}
