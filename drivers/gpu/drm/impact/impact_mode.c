// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT mode setting: MgrasSetTiming (MS §3, §10), VC3, DAC, PCD,
 * blanking and gamma.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_color_mgmt.h>
#include <drm/drm_modes.h>
#include <drm/drm_print.h>

#include "impact_drv.h"
#include "impact_vfc.h"

bool impact_modeset;
module_param_named(modeset, impact_modeset, bool, 0444);
MODULE_PARM_DESC(modeset, "Program generated timings (MgrasSetTiming) for modes other than the PROM mode [T sequence, S tables] (default off)");

static bool cmap;
module_param(cmap, bool, 0444);
MODULE_PARM_DESC(cmap, "CMAP writes (X reference §9c sequence [T], ready bit meaning open): TrueColor ramp in bank 0x1d at probe, C8 screen palette in bank 0x11, CMAP_LOAD (default off)");

static bool sync_polarity;
module_param(sync_polarity, bool, 0444);
MODULE_PARM_DESC(sync_polarity, "Use the mode's sync polarity instead of the fixed active-low rules [I] (default off)");

/* PCD clock chip bytes, first entry with max MHz >= the pixel clock (MS §6) */
static const struct {
	u32 mhz;
	u8 b[7];
} impact_pcd[] = {
	{  12, { 0x05, 0x20, 0x00, 0x25, 0x09, 0x04, 0x00 } },
	{  16, { 0x05, 0x20, 0x00, 0x26, 0x09, 0x04, 0x00 } },
	{  25, { 0x05, 0x10, 0x00, 0x25, 0x04, 0x02, 0x00 } },
	{  32, { 0x05, 0x20, 0x00, 0x26, 0x09, 0x04, 0x00 } },
	{  50, { 0x05, 0x00, 0x00, 0x25, 0x04, 0x02, 0x01 } },
	{  64, { 0x05, 0x00, 0x00, 0x26, 0x04, 0x02, 0x01 } },
	{ 100, { 0x01, 0x00, 0x00, 0x25, 0x04, 0x02, 0x03 } },
	{ 133, { 0x00, 0x00, 0x00, 0x25, 0x05, 0x00, 0x06 } },
	{ 160, { 0x00, 0x00, 0x00, 0x26, 0x05, 0x00, 0x06 } },
};

struct impact_mode_tables {
	struct impact_vfc_out o;
	u32 pixclk;
	u16 width, height;
};

/*
 * DCB sequences (credit wait, then the writes) run under swap_lock, as IRIX
 * holds its board DCB spinlock: a retrace or vblank write on another CPU
 * must not take the credits a sequence counted on, nor split an SRAM load.
 */
void __impact_vc3_write(struct impact_device *p, u8 reg, u16 data)
{
	/* a failed credit poll (DCB FIFO full, board hung): no write */
	if (impact_dcb_wait(p, 8))
		return;
	imp_wr32(p, p->chip->vc3 + IMP_VC3_INDEXDATA, (u32)reg << 24 | (u32)data << 8);
}

void impact_vc3_write(struct impact_device *p, u8 reg, u16 data)
{
	unsigned long flags;

	spin_lock_irqsave(&p->swap_lock, flags);
	__impact_vc3_write(p, reg, data);
	spin_unlock_irqrestore(&p->swap_lock, flags);
}

/*
 * MgrasLoadVC3SRAM: address, then 16-bit words with a DCB poll every 8.
 * swap_lock per credit group, not across the table: the retrace's and the
 * cursor's DCB writes only must not take the credits a group counted on;
 * the other SRAM loaders hold hw_lock (IRIX's X loads its DID tables from
 * user space beside the retrace handler [S]).  A table of 1025 words under
 * one lock kept interrupts off on both CPUs (the retrace spinning) for as
 * long as the DCB took.  A failed poll ends the load: no write into a full
 * DCB FIFO or a hung board.
 */
static void impact_vc3_put(struct impact_device *p, u16 addr, const u16 *w, u16 v, u32 n, u16 term)
{
	unsigned long flags;
	u32 i = 0, k;

	spin_lock_irqsave(&p->swap_lock, flags);
	__impact_vc3_write(p, IMP_VC3_SRAMADDR, addr);
	spin_unlock_irqrestore(&p->swap_lock, flags);
	while (i < n) {
		spin_lock_irqsave(&p->swap_lock, flags);
		if (impact_dcb_wait(p, 8)) {
			spin_unlock_irqrestore(&p->swap_lock, flags);
			return;
		}
		for (k = 0; k < 8 && i < n; k++, i++)
			imp_wr16(p, p->chip->vc3 + IMP_VC3_RAM, w ? w[i] : i + 1 < n ? v : term);
		spin_unlock_irqrestore(&p->swap_lock, flags);
	}
}

void impact_vc3_load(struct impact_device *p, u16 addr, const u16 *w, u32 n)
{
	impact_vc3_put(p, addr, w, 0, n, 0);
}

/* MgrasVerifyVC3SRAM: mismatch count, IRIX ignores it */
static u32 impact_vc3_verify(struct impact_device *p, u16 addr, const u16 *w, u32 n)
{
	unsigned long flags;
	u32 i, bad = 0;

	spin_lock_irqsave(&p->swap_lock, flags);
	__impact_vc3_write(p, IMP_VC3_SRAMADDR, addr);
	for (i = 0; i < n; i++) {
		if (!(i % 8) && impact_dcb_wait(p, 8)) {
			bad += n - i;
			break;
		}
		bad += imp_rd16(p, p->chip->vc3 + IMP_VC3_RAM) != w[i];
	}
	spin_unlock_irqrestore(&p->swap_lock, flags);
	return bad;
}

/* n words of v, then term (n + 1 SRAM words) */
void impact_vc3_fill(struct impact_device *p, u16 addr, u16 v, u32 n, u16 term)
{
	impact_vc3_put(p, addr, NULL, v, n + 1, term);
}

/* XMAP index/data pairs exclude the retrace's buffer mask writes */
void impact_xmap_write(struct impact_device *p, u8 idx, u32 reg, u32 v)
{
	unsigned long flags;

	spin_lock_irqsave(&p->swap_lock, flags);
	imp_wr8(p, p->chip->xmap + IMP_XMAP_INDEX, idx);
	imp_wr32(p, p->chip->xmap + reg, v);
	spin_unlock_irqrestore(&p->swap_lock, flags);
}

static void impact_xmap_dib(struct impact_device *p, u8 idx, u32 v)
{
	impact_xmap_write(p, idx, IMP_XMAP_DIB, v);
}

static void impact_dac_write(struct impact_device *p, u8 idx, u8 v)
{
	imp_wr8(p, p->chip->dac_index, idx);
	imp_wr8(p, p->chip->dac_data, v);
}

/* mgras_pcd_write: 7 bytes LSB first, one bit per byte write, latch bit 1 on the last */
static void impact_pcd_write(struct impact_device *p, u32 mhz)
{
	unsigned int e, i, j;

	for (e = 0; e < ARRAY_SIZE(impact_pcd) - 1; e++)
		if (impact_pcd[e].mhz >= mhz)
			break;
	for (i = 0; i < 7; i++) {
		impact_dcb_wait(p, 8);
		for (j = 0; j < 8; j++) {
			u8 v = (impact_pcd[e].b[i] >> j) & 1;

			if (i == 6 && j == 7)
				v |= 2;
			imp_wr8(p, p->chip->pcd, v);
		}
	}
}

/*
 * Shipped MGRAS formats (usr/gfx/ucode/MGRAS/vof[/2RSS], IRIX 6.5.22) whose tables the
 * generator reproduces byte for byte for 1 and 2 RSS (vfc-verify [T]); the pixel clock
 * in Hz of the format, as the DRM mode's kHz loses it.
 */
static const struct impact_preset {
	u32 pixclk;
	u16 h[4], v[4];		/* active, front porch, sync, back porch */
} impact_presets[] = {
	{ 25163040, { 640, 16, 96, 48 }, { 480, 10, 2, 33 } },	/* 640x480_60 */
};

static void impact_preset_mode(const struct impact_preset *t, struct drm_display_mode *m)
{
	memset(m, 0, sizeof(*m));
	m->clock = DIV_ROUND_CLOSEST(t->pixclk, 1000);
	m->hdisplay = t->h[0];
	m->hsync_start = t->h[0] + t->h[1];
	m->hsync_end = m->hsync_start + t->h[2];
	m->htotal = m->hsync_end + t->h[3];
	m->vdisplay = t->v[0];
	m->vsync_start = t->v[0] + t->v[1];
	m->vsync_end = m->vsync_start + t->v[2];
	m->vtotal = m->vsync_end + t->v[3];
	/* the mgras.def rules drive both syncs active low [S] */
	m->flags = DRM_MODE_FLAG_NHSYNC | DRM_MODE_FLAG_NVSYNC;
	m->type = DRM_MODE_TYPE_DRIVER;
	drm_mode_set_name(m);
}

/* the preset of a DRM mode with its timing, NULL for any other mode */
static const struct impact_preset *impact_mode_find_preset(const struct drm_display_mode *m)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(impact_presets); i++) {
		struct drm_display_mode t;

		impact_preset_mode(&impact_presets[i], &t);
		if (m->hdisplay == t.hdisplay && m->hsync_start == t.hsync_start &&
		    m->hsync_end == t.hsync_end && m->htotal == t.htotal &&
		    m->vdisplay == t.vdisplay && m->vsync_start == t.vsync_start &&
		    m->vsync_end == t.vsync_end && m->vtotal == t.vtotal && m->clock == t.clock)
			return &impact_presets[i];
	}
	return NULL;
}

/* modeset=1: the presets other than the PROM size, for connector get_modes */
int impact_mode_presets(struct impact_device *p, struct drm_connector *connector)
{
	unsigned int i;
	int n = 0;

	if (!impact_modeset || !p->chip->timing)
		return 0;
	for (i = 0; i < ARRAY_SIZE(impact_presets); i++) {
		struct drm_display_mode *m = drm_mode_create(connector->dev);

		if (!m)
			break;
		impact_preset_mode(&impact_presets[i], m);
		drm_mode_probed_add(connector, m);
		n++;
	}
	return n;
}

/* the preset of size w x h (harness, tests) */
/* the largest screen a mode set can lay RDRAM out for: the PROM mode, the presets (modeset=1) */
void impact_mode_max_size(struct impact_device *p, u32 *w, u32 *h)
{
	struct drm_display_mode prom;
	unsigned int i;

	impact_prom_mode(p, &prom);
	*w = max_t(u32, p->width, prom.hdisplay);
	*h = max_t(u32, p->height, prom.vdisplay);
	if (!impact_modeset || !p->chip->timing)
		return;
	for (i = 0; i < ARRAY_SIZE(impact_presets); i++) {
		*w = max_t(u32, *w, impact_presets[i].h[0]);
		*h = max_t(u32, *h, impact_presets[i].v[0]);
	}
}

int impact_mode_preset(struct impact_device *p, int w, int h, struct drm_display_mode *m)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(impact_presets); i++) {
		if (impact_presets[i].h[0] == w && impact_presets[i].v[0] == h) {
			impact_preset_mode(&impact_presets[i], m);
			return 0;
		}
	}
	return -ENOENT;
}

static void impact_mode_to_vfc(const struct drm_display_mode *m, struct impact_vfc_mode *v,
			       u32 rss)
{
	const struct impact_preset *t = impact_mode_find_preset(m);

	v->pixclk = t ? t->pixclk : m->clock * 1000;
	v->hactive = m->hdisplay;
	v->hfp = m->hsync_start - m->hdisplay;
	v->hsync = m->hsync_end - m->hsync_start;
	v->hbp = m->htotal - m->hsync_end;
	v->vactive = m->vdisplay;
	v->vfp = m->vsync_start - m->vdisplay;
	v->vsync = m->vsync_end - m->vsync_start;
	v->vbp = m->vtotal - m->vsync_end;
	v->rss = clamp(rss, 1u, 2u);
	v->hsync_pos = sync_polarity && (m->flags & DRM_MODE_FLAG_PHSYNC);
	v->vsync_pos = sync_polarity && (m->flags & DRM_MODE_FLAG_PVSYNC);
}

/*
 * RDRAM layouts in order of preference: two visible buffers with Z, ..., single.
 * The PROM mode (prom) is taken in the layout of IRIX's built-in table for the
 * RSS count: 2 RSS DB32 + Z, 1 RSS Z without DB32 (1280x1024@60 DIB 0x1bb/
 * 0x37bd/0x124/0x140, drbsize 0x31e, DIR §6.7 [T]; the PROM using it is [I]).
 */
static int impact_mode_compile(struct impact_device *p, const struct drm_display_mode *m,
			       struct impact_vfc_out *o, bool tables, bool prom)
{
	static const bool layout[4][2] = { { 1, 1 }, { 1, 0 }, { 0, 1 }, { 0, 0 } };
	struct impact_vfc_mode v;
	int i = 0, ret = -EINVAL;

	if (m->flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_DBLSCAN | DRM_MODE_FLAG_DBLCLK))
		return -EINVAL;
	impact_mode_to_vfc(m, &v, p->num_rss);
	if (prom && p->num_rss == 1)
		i = 2;
	for (; i < ARRAY_SIZE(layout); i++) {
		v.db32 = layout[i][0];
		v.zbuf = layout[i][1];
		ret = impact_vfc_compile(&v, o, false);
		if (ret == -ENOSPC)
			continue;
		if (ret || !tables)
			return ret;
		return impact_vfc_compile(&v, o, true);
	}
	return ret;
}

/* PROM timing from the monitor ID (DDC §6): IDs 1, 9, 0xb boot 1280x1024@72 [S table] */
void impact_prom_mode(struct impact_device *p, struct drm_display_mode *m)
{
	bool r72 = p->chip->timing && (p->monitor_id == 1 || p->monitor_id == 9 ||
				     p->monitor_id == 0xb);

	memset(m, 0, sizeof(*m));
	m->clock = r72 ? 129250 : 107352;
	m->hdisplay = 1280;
	m->hsync_start = 1280 + (r72 ? 30 : 40);
	m->hsync_end = m->hsync_start + (r72 ? 140 : 120);
	m->htotal = 1680;
	m->vdisplay = 1024;
	m->vsync_start = 1027;
	m->vsync_end = 1030;
	m->vtotal = 1065;
	m->flags = DRM_MODE_FLAG_NHSYNC | DRM_MODE_FLAG_NVSYNC;
	m->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_set_name(m);
}

static bool impact_is_prom_mode(struct impact_device *p, const struct drm_display_mode *m)
{
	struct drm_display_mode prom;

	impact_prom_mode(p, &prom);
	return m->hdisplay == prom.hdisplay && m->vdisplay == prom.vdisplay &&
	       drm_mode_vrefresh(m) == drm_mode_vrefresh(&prom);
}

int impact_mode_valid_timing(struct impact_device *p, const struct drm_display_mode *m)
{
	struct impact_vfc_out *o;
	int ret;

	if (impact_is_prom_mode(p, m))
		return 0;
	if (!impact_modeset || !p->chip->timing)
		return -EINVAL;
	o = kmalloc_obj(*o);
	if (!o)
		return -ENOMEM;
	ret = impact_mode_compile(p, m, o, false, false);
	kfree(o);
	return ret;
}

/* MgrasSetTiming, MS §10; same scanout size as the PROM: X server path (no RDRAM change) */
/*
 * full: after a board reset (ge_reset=1) as MgrasInitRasterBackend's boot
 * MgrasSetTiming: RDRAM geometry and DIB pointers always, the kernel's DID
 * frame tables 0x500/0x93e (MgrasInitVC3 writes them next) [T].
 */
static int impact_set_timing(struct impact_device *p, const struct impact_mode_tables *t, bool full)
{
	const struct impact_chip *c = p->chip;
	const struct impact_vfc_out *o = &t->o;
	u32 mhz = (t->pixclk + 500000) / 1000000;
	bool xpath = !full && t->width == p->width && t->height == p->height;
	unsigned long flags;
	u32 bad;
	int ret;

	/* MgrasSetTiming waits for nothing; the boot path after a reset runs as IRIX does */
	ret = full ? 0 : impact_wait_idle(p);
	if (ret)
		return ret;

	impact_dcb_wait(p, 8);
	impact_xmap_dib(p, 0x20, 0);
	impact_xmap_dib(p, 0x0c, 0);
	impact_dcb_wait(p, 8);
	imp_wr32(p, c->clockcfg, c->clk_pll);

	impact_dcb_wait(p, 8);
	impact_dac_write(p, 0x0c, o->pll[0]);
	impact_dac_write(p, 0x0f, o->pll[1]);
	impact_dac_write(p, 0x09, o->pll[2]);
	msleep(101);

	/* Indigo2: no PCD clock chip (§7.2.2 [T]) */
	if (c->pcd)
		impact_pcd_write(p, mhz);
	impact_dcb_wait(p, 8);
	imp_wr32(p, c->clockcfg, c->clk_run);

	impact_vc3_write(p, IMP_VC3_CONFIG, 1);
	impact_vc3_write(p, IMP_VC3_CONFIG, mhz < 85 ? 3 : 1);
	impact_vc3_load(p, 0, o->lineseq, o->nline);
	bad = impact_vc3_verify(p, 0, o->lineseq, o->nline);
	impact_vc3_write(p, IMP_VC3_FRAMETAB, IMP_VC3_FRAMETAB_SRAM);
	impact_vc3_load(p, IMP_VC3_FRAMETAB_SRAM, o->frametab, o->nframe);
	bad += impact_vc3_verify(p, IMP_VC3_FRAMETAB_SRAM, o->frametab, o->nframe);
	if (bad)
		drm_warn(&p->drm, "VC3 SRAM readback: %u mismatches\n", bad);

	/* DID tables in the X server layout (RE-PHASE2 §1) for a new height */
	if (full) {
		p->did_frame[0] = 0x500;
		p->did_frame[1] = 0x93e;
		p->did_tables = false;
	} else if (!xpath) {
		impact_did_layout(p, t->height);
	}
	impact_vc3_write(p, IMP_VC3_SCANLEN, (t->width << 5) & 0xffff);
	impact_vc3_write(p, IMP_VC3_DIDFRAME0, p->did_frame[0]);
	impact_vc3_write(p, IMP_VC3_DIDFRAME1, p->did_frame[1]);
	impact_vc3_dctl_write(p);

	if (!xpath) {
		/* RDRAM geometry; drbsize from the rules, the kernel derives it from boardinfo [S] */
		impact_vc3_write(p, IMP_VC3_DISPLAY_CTL, 0);
		/* IP22 MgrasSetRSSTiming: credit level 0, then PIO (§7.2.5 [S]) */
		ret = p->rss_pio ? impact_dcb_wait(p, 1) : impact_wait_fifo(p, 4);
		if (ret)
			return ret;
		impact_rss_set(p, IMP_HDR_RSS(RSS_DRBSIZE), o->drb_size);
		impact_rss_set(p, IMP_HDR_RSS(RSS_DRBPOINTERS), o->drb_main);
		impact_vc3_dctl_write(p);
		/* the GE screen height next, before the XMAP timing (IRIX 640x480_60 trace [T]) */
		if (!full) {
			p->height = t->height;
			ret = impact_ge_screenres(p);
			if (ret)
				return ret;
		}
	}

	impact_dcb_wait(p, 8);
	spin_lock_irqsave(&p->swap_lock, flags);
	imp_wr8(p, c->xmap + IMP_XMAP_PP1SELECT, 1);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 1);
	imp_wr8(p, c->xmap + IMP_XMAP_CONFIGB, 0x48);
	spin_unlock_irqrestore(&p->swap_lock, flags);
	impact_dcb_wait(p, 8);
	impact_xmap_dib(p, 0x20, o->ref_ctl);
	impact_xmap_dib(p, 0x08, o->dib_skip);
	if (!xpath) {
		impact_dcb_wait(p, 8);
		impact_xmap_dib(p, 0x00, o->dib_pointer);
		impact_dcb_wait(p, 8);
		impact_xmap_dib(p, 0x04, o->dib_topscan);
		p->dib_topscan = o->dib_topscan;
	}
	impact_dcb_wait(p, 8);
	impact_xmap_dib(p, 0x0c, o->dib_ctl[0] | 0x100);
	impact_xmap_dib(p, 0x10, o->dib_ctl[1]);
	impact_dcb_wait(p, 8);
	impact_xmap_dib(p, 0x14, o->dib_ctl[2]);
	impact_xmap_dib(p, 0x18, o->dib_ctl[3]);
	impact_dcb_wait(p, 8);
	/* bits 21:20 = RSS count - 1 (DIR §6.7 [S code, T values 0x8073f/0x18073f]) */
	impact_xmap_write(p, 0, IMP_XMAP_CONFIG, 0x8073f | ((p->num_rss - 1) & 3) << 20);

	impact_vc3_dctl_write(p);

	/*
	 * What the DDX writes after a live load (MS §3a [T]): DIBTopScan of the
	 * start format (the X path above skipped it), the cursor control (DDX
	 * |= 3; here the cursor plane's state [I]), DAC index 4 = 0xff unless
	 * blanked.  VC3 reg 4/5 (DID frame tables) were written above.
	 */
	if (xpath)
		impact_xmap_dib(p, 0x04, p->dib_topscan);
	impact_vc3_write(p, IMP_VC3_CURSOR_CTL, p->cursor_ctl);
	if (!p->blanked) {
		impact_dcb_wait(p, 8);
		impact_dac_write(p, 4, 0xff);
	}
	if (!xpath)
		p->drb_draw = o->drb_main;
	p->width = t->width;
	p->height = t->height;
	return 0;
}

/* Called with hw_lock held */
int impact_mode_set(struct impact_device *p, const struct drm_display_mode *m)
{
	struct impact_mode_tables *t;
	unsigned long flags;
	u32 i;
	int ret;

	if (impact_is_prom_mode(p, m) && !p->mode_tables)
		return 0;
	if (!impact_modeset || !p->chip->timing)
		return -EINVAL;

	t = kzalloc_obj(*t);
	if (!t)
		return -ENOMEM;
	/* the X-server path keeps the RDRAM layout: the PROM's while no tables were set */
	ret = impact_mode_compile(p, m, &t->o, true, !p->mode_tables &&
				  m->hdisplay == p->width && m->vdisplay == p->height);
	if (ret) {
		kfree(t);
		return ret;
	}
	t->pixclk = m->clock * 1000;
	t->width = m->hdisplay;
	t->height = m->vdisplay;
	p->vc3_ctl = IMP_VC3_DCTL_NORMAL;

	impact_hw_recover(p);
	ret = impact_ge_x_ctx(p) ?: impact_set_timing(p, t, false);
	if (ret) {
		kfree(t);
		return ret;
	}
	/* readers without hw_lock copy the banks under swap_lock (impact_mode_drb_banks) */
	spin_lock_irqsave(&p->swap_lock, flags);
	swap(p->mode_tables, t);
	spin_unlock_irqrestore(&p->swap_lock, flags);
	kfree(t);
	t = p->mode_tables;
	/* the window words of every DID follow the new screen: GE contexts load them again */
	for (i = 0; i < IMPACT_HW_DIDS; i++)
		atomic64_inc(&p->did[i].gen);
	/* default DID modes follow the new layout (DB32 or not) at the next table update */
	p->did_moded = 0;
	impact_rss_init(p);
	drm_info(&p->drm, "mode %ux%u %u kHz: PLL %02x %02x %02x, %u/%u table words, DB32 %u Z %u, %u visible of %u banks\n",
		 t->width, t->height, m->clock, t->o.pll[0], t->o.pll[1], t->o.pll[2],
		 t->o.nline, t->o.nframe, !!(t->o.flag & BIT(17)), !!(t->o.flag & BIT(16)),
		 t->o.visible_banks, t->o.total_banks);
	return 0;
}

/* DRB_total_bank_count of the mode (mgras.def banks [S], 4 at 1280x1024 DB32 Z [T]) */
u32 impact_mode_drb_banks(struct impact_device *p, u32 banks[6])
{
	struct drm_display_mode prom;
	struct impact_vfc_out *o;
	unsigned long flags;
	u32 n = 2;

	memset(banks, 0, 6 * sizeof(*banks));
	spin_lock_irqsave(&p->swap_lock, flags);
	if (p->mode_tables) {
		memcpy(banks, p->mode_tables->o.banks, sizeof(p->mode_tables->o.banks));
		n = p->mode_tables->o.total_banks;
		spin_unlock_irqrestore(&p->swap_lock, flags);
		return n;
	}
	spin_unlock_irqrestore(&p->swap_lock, flags);
	if (!p->chip->timing)
		return n;
	o = kmalloc_obj(*o);
	if (!o)
		return n;
	impact_prom_mode(p, &prom);
	if (!impact_mode_compile(p, &prom, o, false, true)) {
		memcpy(banks, o->banks, sizeof(o->banks));
		n = o->total_banks;
	}
	kfree(o);
	return n;
}

/* DRBpointers_main of the PROM mode's layout; 0xc8240 (fbdev, 2 RSS [T]) otherwise */
u32 impact_mode_prom_drb(struct impact_device *p)
{
	struct drm_display_mode prom;
	struct impact_vfc_out *o;
	u32 drb = 0xc8240;

	if (!p->chip->timing)
		return drb;
	o = kmalloc_obj(*o);
	if (!o)
		return drb;
	impact_prom_mode(p, &prom);
	if (!impact_mode_compile(p, &prom, o, false, true))
		drb = o->drb_main;
	kfree(o);
	return drb;
}

/*
 * IMPACT_PARAM_FB_LAYOUT of the current mode (the PROM mode's before a mode
 * set): one visible bank without DB32 (1 RSS at 1280x1024 [T hw]); boards
 * without timing tables keep the 2-RSS layout [I]
 */
u32 impact_mode_layout(struct impact_device *p)
{
	struct drm_display_mode prom;
	struct impact_vfc_out *o;
	unsigned long flags;
	u32 v = 2 | IMPACT_LAYOUT_DB32 | IMPACT_LAYOUT_Z;

	spin_lock_irqsave(&p->swap_lock, flags);
	if (p->mode_tables) {
		o = &p->mode_tables->o;
		v = o->visible_banks | (o->flag & BIT(17) ? IMPACT_LAYOUT_DB32 : 0) |
		    (o->flag & BIT(16) ? IMPACT_LAYOUT_Z : 0);
		spin_unlock_irqrestore(&p->swap_lock, flags);
		return v;
	}
	spin_unlock_irqrestore(&p->swap_lock, flags);
	if (!p->chip->timing)
		return v;
	o = kmalloc_obj(*o);
	if (!o)
		return v;
	impact_prom_mode(p, &prom);
	if (!impact_mode_compile(p, &prom, o, false, true))
		v = o->visible_banks | (o->flag & BIT(17) ? IMPACT_LAYOUT_DB32 : 0) |
		    (o->flag & BIT(16) ? IMPACT_LAYOUT_Z : 0);
	kfree(o);
	return v;
}

u32 impact_mode_banks(struct impact_device *p)
{
	u32 banks[6];

	return impact_mode_drb_banks(p, banks);
}

void impact_mode_fini(struct impact_device *p)
{
	kfree(p->mode_tables);
	p->mode_tables = NULL;
}

/*
 * Blank with the fbdev driver's fixed values, no readback [fbdev, run on
 * hardware]: DAC index 4 = 0 / 0xff, display enable 1 / 3.  IRIX's
 * MgrasInitCMAP writes 1 to the enable byte at boot [T], so 1 alone is not
 * known to blank.  With DPMS (EDID 0x18 bit 5, DDC §9) also the VC3 timing.
 */
void impact_set_blank(struct impact_device *p, bool blank)
{
	const struct impact_chip *c = p->chip;

	if (blank == p->blanked)
		return;
	if (!blank && p->edid_dpms && c->ddc)
		impact_vc3_dctl_write(p);
	impact_dcb_wait(p, 8);
	imp_wr8(p, c->dac_index, 4);
	imp_wr8(p, c->dac_data, blank ? 0 : 0xff);
	imp_wr8(p, c->dispen, blank ? 1 : 3);
	if (blank && p->edid_dpms && c->ddc)
		impact_vc3_write(p, IMP_VC3_DISPLAY_CTL, 0);
	p->blanked = blank;
}

/* The PROM timing with no tables of ours: a mode set to m writes nothing */
bool impact_mode_is_prom_state(struct impact_device *p, const struct drm_display_mode *m)
{
	return impact_is_prom_mode(p, m) && !p->mode_tables;
}

/* MgrasInitRasterBackend's boot timing: the PROM mode in IRIX's built-in layout, full path; hw_lock held */
int impact_mode_boot_timing(struct impact_device *p)
{
	struct impact_mode_tables *t = kzalloc_obj(*t);
	struct drm_display_mode prom;
	int ret = -ENOMEM;

	impact_prom_mode(p, &prom);
	if (t)
		ret = impact_mode_compile(p, &prom, &t->o, true, true);
	if (!ret) {
		drm_info(&p->drm, "PROM mode %ux%u layout: DB32 %u Z %u, %u visible of %u banks\n",
			 prom.hdisplay, prom.vdisplay, !!(t->o.flag & BIT(17)), !!(t->o.flag & BIT(16)),
			 t->o.visible_banks, t->o.total_banks);
		t->pixclk = prom.clock * 1000;
		t->width = prom.hdisplay;
		t->height = prom.vdisplay;
		p->vc3_ctl = IMP_VC3_DCTL_NORMAL;
		ret = impact_set_timing(p, t, true);
	}
	kfree(t);
	impact_mode_fini(p);
	p->drb_draw = impact_mode_prom_drb(p);
	return ret;
}

/* Back to the PROM timing in IRIX's built-in layout before unload; hw_lock held */
void impact_mode_restore(struct impact_device *p)
{
	struct impact_mode_tables *t;
	struct drm_display_mode prom;

	if (!p->mode_tables)
		return;
	t = kzalloc_obj(*t);
	impact_prom_mode(p, &prom);
	if (t && !impact_mode_compile(p, &prom, &t->o, true, true)) {
		t->pixclk = prom.clock * 1000;
		t->width = prom.hdisplay;
		t->height = prom.vdisplay;
		p->vc3_ctl = IMP_VC3_DCTL_NORMAL;
		impact_set_timing(p, t, false);
	}
	kfree(t);
	impact_mode_fini(p);
	p->drb_draw = impact_mode_prom_drb(p);
}

/* MgrasSetGammaRamp: address 0, then r, g, b halfwords per entry (X §8, reverse notes) */
void impact_set_gamma(struct impact_device *p, const struct drm_color_lut *lut, u32 n)
{
	u32 i;

	if (!p->chip->gamma)
		return;
	p->gamma_set = true;
	impact_dcb_wait(p, 8);
	imp_wr16(p, p->chip->gamma_addr, 0);
	for (i = 0; i < n; i++) {
		impact_dcb_wait(p, 6);
		imp_wr16(p, p->chip->gamma_data, (lut[i].red & 0xff00) | ((lut[i].red >> 6) & 3));
		imp_wr16(p, p->chip->gamma_data, (lut[i].green & 0xff00) | ((lut[i].green >> 6) & 3));
		imp_wr16(p, p->chip->gamma_data, (lut[i].blue & 0xff00) | ((lut[i].blue >> 6) & 3));
	}
}

/*
 * CMAP load as the kernel's MgrasSetColors (private 0x6d670023, the Octane
 * DDX's path; X reference §0.1 D3, §9c.2, DIR §7.5 [T IP30 and IP28 kernel]):
 * FIFO level 0, then per burst of 32 entries XMAP DIB index 4 = DIBTopScan
 * twice, FIFO 0, ready bit 3 of 0x71208 polled until set [M value, meaning
 * open], swab16(bank << 8 | index) of the burst's first entry twice to
 * 0x70c30, DIBTopScan | 0x4000, FIFO 0; per entry R << 24 | G << 16 | B << 8
 * to 0x70d18 with the address incrementing [I], FIFO 0 before every third
 * entry of a burst; DIBTopScan twice at the end.  Called with hw_lock held.
 */
static void impact_cmap_topscan(struct impact_device *p, u32 v)
{
	impact_xmap_write(p, 4, IMP_XMAP_DIB, v);
	impact_xmap_write(p, 4, IMP_XMAP_DIB, v);
}

void impact_cmap_write(struct impact_device *p, u32 addr, const u32 *rgb, u32 n)
{
	u32 top = p->dib_topscan, i, k;

	impact_dcb_wait(p, 1);
	for (i = 0; i < n; i++) {
		if (!(i % 32)) {
			impact_dcb_wait(p, 1);
			impact_cmap_topscan(p, top);
			impact_dcb_wait(p, 1);
			for (k = 0; k < 1000 && !(imp_rd8(p, p->chip->cmap_status) & 8); k++)
				cpu_relax();
			if (k == 1000)
				dev_warn_once(p->dev, "CMAP ready bit never set, writing anyway\n");
			imp_wr16(p, p->chip->cmap_addr, swab16(addr + i));
			imp_wr16(p, p->chip->cmap_addr, swab16(addr + i));
			impact_xmap_write(p, 4, IMP_XMAP_DIB, top | 0x4000);
			impact_dcb_wait(p, 1);
		} else if (!(i % 32 % 3)) {
			impact_dcb_wait(p, 1);
		}
		imp_wr32(p, p->chip->cmap_data, rgb[i] & 0xffffff00);
	}
	impact_cmap_topscan(p, top);
}

/* mgrasBlackCmap's TrueColor bank: entry k = k << 24 | k << 16 | k << 8 [T] */
void impact_cmap_init(struct impact_device *p)
{
	u32 *ramp, k;

	p->cmap = cmap && p->chip->cmap;
	if (!p->cmap)
		return;
	ramp = kmalloc_array(256, sizeof(*ramp), GFP_KERNEL);
	if (!ramp) {
		p->cmap = false;
		return;
	}
	for (k = 0; k < 256; k++)
		ramp[k] = k << 24 | k << 16 | k << 8;
	impact_hw_lock(p);
	impact_cmap_write(p, IMPACT_CMAP_RAMP << 8, ramp, 256);
	impact_hw_unlock(p);
	kfree(ramp);
}

/* Palette of a C8 screen: CMAP bank 0x11, the IRIX root's default map [T] */
void impact_cmap_palette(struct impact_device *p, const struct drm_color_lut *lut, u32 n)
{
	u32 *rgb, i;

	rgb = kmalloc_array(n, sizeof(*rgb), GFP_KERNEL);
	if (!rgb)
		return;
	for (i = 0; i < n; i++)
		rgb[i] = (lut[i].red >> 8) << 24 | (lut[i].green >> 8) << 16 | (lut[i].blue >> 8) << 8;
	impact_hw_lock(p);
	impact_cmap_write(p, IMPACT_CMAP_ROOT << 8, rgb, n);
	impact_hw_unlock(p);
	kfree(rgb);
}

int impact_ioctl_cmap_load(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_device *p = to_impact(drm);
	struct drm_impact_cmap *args = data;
	u32 first, last, *rgb;

	if (!p->cmap)
		return -ENODEV;
	if (args->pad || !args->count || args->bank > 31 || args->start > 32 * 256 ||
	    args->count > 32 * 256)
		return -EINVAL;
	/* a 12-bit map: address = bank base + index, a plain sum (X §9c.2 [T]) */
	first = args->bank + (args->start >> 8);
	last = args->bank + ((args->start + args->count - 1) >> 8);
	if (last > 31)
		return -EINVAL;
	if (first <= IMPACT_CMAP_RAMP && last >= IMPACT_CMAP_CURSOR)
		return -EBUSY;
	rgb = memdup_array_user(u64_to_user_ptr(args->entries), args->count, sizeof(*rgb));
	if (IS_ERR(rgb))
		return PTR_ERR(rgb);
	impact_hw_lock(p);
	impact_cmap_write(p, (args->bank << 8) + args->start, rgb, args->count);
	impact_hw_unlock(p);
	kfree(rgb);
	return 0;
}
