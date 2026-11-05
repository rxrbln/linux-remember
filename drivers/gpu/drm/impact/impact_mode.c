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

#include <drm/drm_color_mgmt.h>
#include <drm/drm_modes.h>
#include <drm/drm_print.h>

#include "impact_drv.h"
#include "impact_vfc.h"

bool impact_modeset;
module_param_named(modeset, impact_modeset, bool, 0444);
MODULE_PARM_DESC(modeset, "Program generated timings (MgrasSetTiming) for modes other than the PROM mode [T sequence, S tables] (default off)");

static unsigned int xmap_cfg_rss;
module_param(xmap_cfg_rss, uint, 0444);
MODULE_PARM_DESC(xmap_cfg_rss, "boardinfo+0x2c bits for XMAP 0x71d00 bits 21:20 [M] (default 0)");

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

void impact_vc3_write(struct impact_device *p, u8 reg, u16 data)
{
	impact_dcb_wait(p, 8);
	imp_wr32(p, p->chip->vc3 + IMP_VC3_INDEXDATA, (u32)reg << 24 | (u32)data << 8);
}

/* MgrasLoadVC3SRAM: address, then 16-bit words with a DCB poll every 8 */
void impact_vc3_load(struct impact_device *p, u16 addr, const u16 *w, u32 n)
{
	u32 i;

	impact_vc3_write(p, IMP_VC3_SRAMADDR, addr);
	for (i = 0; i < n; i++) {
		if (!(i % 8))
			impact_dcb_wait(p, 8);
		imp_wr16(p, p->chip->vc3 + IMP_VC3_RAM, w[i]);
	}
}

/* MgrasVerifyVC3SRAM: mismatch count, IRIX ignores it */
static u32 impact_vc3_verify(struct impact_device *p, u16 addr, const u16 *w, u32 n)
{
	u32 i, bad = 0;

	impact_vc3_write(p, IMP_VC3_SRAMADDR, addr);
	for (i = 0; i < n; i++) {
		if (!(i % 8))
			impact_dcb_wait(p, 8);
		bad += imp_rd16(p, p->chip->vc3 + IMP_VC3_RAM) != w[i];
	}
	return bad;
}

void impact_vc3_fill(struct impact_device *p, u16 addr, u16 v, u32 n, u16 term)
{
	u32 i;

	impact_vc3_write(p, IMP_VC3_SRAMADDR, addr);
	for (i = 0; i <= n; i++) {
		impact_dcb_wait(p, 8);
		imp_wr16(p, p->chip->vc3 + IMP_VC3_RAM, i < n ? v : term);
	}
}

/* XMAP index/data pairs exclude the retrace's buffer mask writes */
void impact_xmap_write(struct impact_device *p, u8 idx, u32 reg, u32 v)
{
	unsigned long flags;

	spin_lock_irqsave(&p->swap_lock, flags);
	p->xmap_index = idx;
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
			imp_wr8(p, IMP4_PCD, v);
		}
	}
}

static void impact_mode_to_vfc(const struct drm_display_mode *m, struct impact_vfc_mode *v,
			       u32 rss)
{
	v->pixclk = m->clock * 1000;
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

/* RDRAM layouts in order of preference: two visible buffers with Z, ..., single */
static int impact_mode_compile(struct impact_device *p, const struct drm_display_mode *m,
			       struct impact_vfc_out *o, bool tables)
{
	static const bool layout[4][2] = { { 1, 1 }, { 1, 0 }, { 0, 1 }, { 0, 0 } };
	struct impact_vfc_mode v;
	int i, ret = -EINVAL;

	if (m->flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_DBLSCAN | DRM_MODE_FLAG_DBLCLK))
		return -EINVAL;
	impact_mode_to_vfc(m, &v, p->num_rss);
	for (i = 0; i < ARRAY_SIZE(layout); i++) {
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
	bool r72 = p->chip->hq4 && (p->monitor_id == 1 || p->monitor_id == 9 ||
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
	if (!impact_modeset || !p->chip->hq4)
		return -EINVAL;
	o = kmalloc_obj(*o);
	if (!o)
		return -ENOMEM;
	ret = impact_mode_compile(p, m, o, false);
	kfree(o);
	return ret;
}

/* MgrasSetTiming, MS §10; same scanout size as the PROM: X server path (no RDRAM change) */
static int impact_set_timing(struct impact_device *p, const struct impact_mode_tables *t)
{
	const struct impact_chip *c = p->chip;
	const struct impact_vfc_out *o = &t->o;
	u32 mhz = (t->pixclk + 500000) / 1000000;
	bool xpath = t->width == p->width && t->height == p->height;
	unsigned long flags;
	u32 bad;
	int ret;

	ret = impact_wait_idle(p);
	if (ret)
		return ret;

	impact_dcb_wait(p, 8);
	impact_xmap_dib(p, 0x20, 0);
	impact_xmap_dib(p, 0x0c, 0);
	impact_dcb_wait(p, 8);
	imp_wr32(p, IMP4_CLOCKCFG, 0xc8000000);

	impact_dcb_wait(p, 8);
	impact_dac_write(p, 0x0c, o->pll[0]);
	impact_dac_write(p, 0x0f, o->pll[1]);
	impact_dac_write(p, 0x09, o->pll[2]);
	msleep(101);

	impact_pcd_write(p, mhz);
	impact_dcb_wait(p, 8);
	imp_wr32(p, IMP4_CLOCKCFG, 0xe8000000);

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
	if (!xpath)
		impact_did_layout(p, t->height);
	impact_vc3_write(p, IMP_VC3_SCANLEN, (t->width << 5) & 0xffff);
	impact_vc3_write(p, IMP_VC3_DIDFRAME0, p->did_frame[0]);
	impact_vc3_write(p, IMP_VC3_DIDFRAME1, p->did_frame[1]);
	impact_vc3_write(p, IMP_VC3_DISPLAY_CTL, p->vc3_ctl);

	if (!xpath) {
		/* RDRAM geometry; drbsize from the rules, the kernel derives it from boardinfo [S] */
		impact_vc3_write(p, IMP_VC3_DISPLAY_CTL, 0);
		ret = impact_wait_fifo(p, 4);
		if (ret)
			return ret;
		impact_fifo_cmd(p, IMP_WRITERSS(RSS_DRBSIZE, o->drb_size));
		impact_fifo_cmd(p, IMP_WRITERSS(RSS_DRBPOINTERS, o->drb_main));
		impact_vc3_write(p, IMP_VC3_DISPLAY_CTL, p->vc3_ctl);
	}

	impact_dcb_wait(p, 8);
	spin_lock_irqsave(&p->swap_lock, flags);
	imp_wr8(p, c->xmap + IMP_XMAP_PP1SELECT, 1);
	p->xmap_index = 1;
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
	}
	impact_dcb_wait(p, 8);
	impact_xmap_dib(p, 0x0c, o->dib_ctl[0] | 0x100);
	impact_xmap_dib(p, 0x10, o->dib_ctl[1]);
	impact_dcb_wait(p, 8);
	impact_xmap_dib(p, 0x14, o->dib_ctl[2]);
	impact_xmap_dib(p, 0x18, o->dib_ctl[3]);
	impact_dcb_wait(p, 8);
	impact_xmap_write(p, 0, IMP_XMAP_CONFIG, 0x8073f | (xmap_cfg_rss & 3) << 20);

	impact_vc3_write(p, IMP_VC3_DISPLAY_CTL, p->vc3_ctl);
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
	int ret;

	if (impact_is_prom_mode(p, m) && !p->mode_tables)
		return 0;
	if (!impact_modeset || !p->chip->hq4)
		return -EINVAL;

	t = kzalloc_obj(*t);
	if (!t)
		return -ENOMEM;
	ret = impact_mode_compile(p, m, &t->o, true);
	if (ret) {
		kfree(t);
		return ret;
	}
	t->pixclk = m->clock * 1000;
	t->width = m->hdisplay;
	t->height = m->vdisplay;
	p->vc3_ctl = IMP_VC3_DCTL_NORMAL | (p->vc3_ctl & IMP_VC3_DCTL_RETRACE_IRQ);

	ret = impact_set_timing(p, t);
	if (ret) {
		kfree(t);
		return ret;
	}
	kfree(p->mode_tables);
	p->mode_tables = t;
	impact_rss_init(p);
	drm_info(&p->drm, "mode %ux%u %u kHz: PLL %02x %02x %02x, %u/%u table words\n",
		 t->width, t->height, m->clock, t->o.pll[0], t->o.pll[1], t->o.pll[2],
		 t->o.nline, t->o.nframe);
	return 0;
}

/* DRB_total_bank_count of the mode (mgras.def banks [S], 4 at 1280x1024 DB32 Z [T]) */
u32 impact_mode_drb_banks(struct impact_device *p, u32 banks[6])
{
	struct drm_display_mode prom;
	struct impact_vfc_out *o;
	u32 n = 2;

	memset(banks, 0, 6 * sizeof(*banks));
	if (p->mode_tables) {
		memcpy(banks, p->mode_tables->o.banks, sizeof(p->mode_tables->o.banks));
		return p->mode_tables->o.total_banks;
	}
	if (!p->chip->hq4)
		return n;
	o = kmalloc_obj(*o);
	if (!o)
		return n;
	impact_prom_mode(p, &prom);
	if (!impact_mode_compile(p, &prom, o, false)) {
		memcpy(banks, o->banks, sizeof(o->banks));
		n = o->total_banks;
	}
	kfree(o);
	return n;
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
 * Blank: DAC register 4 read-modify-write (X §8, T sequence, value M); with
 * DPMS (EDID 0x18 bit 5, DDC §9) also stop the VC3 timing (reg 0x1e = 0).
 */
void impact_set_blank(struct impact_device *p, bool blank)
{
	const struct impact_chip *c = p->chip;

	if (blank == p->blanked)
		return;
	impact_dcb_wait(p, 8);
	imp_wr8(p, c->dac_index, 4);
	if (blank) {
		p->dac_mask = imp_rd8(p, c->dac_data);
		imp_wr8(p, c->dac_data, 0);
		if (p->edid_dpms && c->hq4)
			impact_vc3_write(p, IMP_VC3_DISPLAY_CTL, 0);
	} else {
		if (p->edid_dpms && c->hq4)
			impact_vc3_write(p, IMP_VC3_DISPLAY_CTL, p->vc3_ctl);
		impact_dcb_wait(p, 8);
		imp_wr8(p, c->dac_index, 4);
		imp_wr8(p, c->dac_data, p->dac_mask ? p->dac_mask : 0xff);
	}
	p->blanked = blank;
}

/* MgrasSetGammaRamp: address 0, then r, g, b halfwords per entry (X §8, reverse notes) */
void impact_set_gamma(struct impact_device *p, const struct drm_color_lut *lut, u32 n)
{
	u32 i;

	if (!p->chip->hq4)
		return;
	impact_dcb_wait(p, 8);
	imp_wr16(p, IMP4_GAMMA_ADDR, 0);
	for (i = 0; i < n; i++) {
		impact_dcb_wait(p, 6);
		imp_wr16(p, IMP4_GAMMA_DATA, (lut[i].red & 0xff00) | ((lut[i].red >> 6) & 3));
		imp_wr16(p, IMP4_GAMMA_DATA, (lut[i].green & 0xff00) | ((lut[i].green >> 6) & 3));
		imp_wr16(p, IMP4_GAMMA_DATA, (lut[i].blue & 0xff00) | ((lut[i].blue >> 6) & 3));
	}
}
