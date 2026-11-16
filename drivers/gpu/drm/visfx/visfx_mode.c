// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP VISUALIZE-FX5/FX10 mode setting: the timing blocks of the card ROM's
 * factory table, of the flash monitor records and setmon's pre-encoded
 * blocks, programmed as STI sti_util op 2 does (hp-visualize docs/outputs.md,
 * timing-encoding.md, mode-setting.md, data/timing-setmon-blocks.txt).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The card computes no timing itself and 0x800058 has no HP derivation: HP's
 * blocks and, unless cvt_modes=0, generated modes inside the fitted 0x800058 range.
 */
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include <video/sticore.h>

#include <drm/drm_modes.h>
#include <drm/drm_print.h>

#include "visfx_drv.h"

#define VISFX_BLOCK_SIZE	0x60
#define VISFX_BLOCK_TAG		0x0060
#define VISFX_ROM_TABLE_HDR	0x54	/* user data: PLL config table first */
#define VISFX_PLL_TRIES		30	/* the ROM tries 999 times */
/* 0x31704 ticks of the 20.25 MHz reference (inferred unit) */
#define VISFX_PLL_DELAY_MS	10
#define  VISFX_PLL_STROBE	0x00010000
#define  VISFX_PLL_LOCK		0x01000000

/* one 0x60 byte timing block, big endian words */
static void visfx_block_decode(const u8 *b, struct visfx_timing *t)
{
	t->w = get_unaligned_be16(b + 0x02);
	t->h = get_unaligned_be16(b + 0x04);
	t->pll0 = get_unaligned_be32(b + 0x08);
	t->pll1 = get_unaligned_be32(b + 0x0c);
	t->htim = get_unaligned_be32(b + 0x18);
	t->vtim = get_unaligned_be32(b + 0x1c);
	t->output = get_unaligned_be32(b + 0x20);
	t->r58 = get_unaligned_be32(b + 0x24);
	t->r48 = get_unaligned_be32(b + 0x2c);
	t->attr_bmap = get_unaligned_be32(b + 0x30);
	t->console_bmap = get_unaligned_be32(b + 0x34);
}

static bool visfx_timing_sane(const struct visfx_timing *t)
{
	return t->w >= 320 && t->w <= 4096 && t->h >= 200 && t->h <= 4096 &&
	       (t->pll1 & 0xff00) && (t->pll1 & 0xff) != 0xff;
}

static bool visfx_timing_same(const struct visfx_timing *a, const struct visfx_timing *b)
{
	return a->w == b->w && a->h == b->h && a->pll1 == b->pll1 && a->htim == b->htim &&
	       a->vtim == b->vtim && a->output == b->output && a->r58 == b->r58;
}

static int visfx_timing_add(struct visfx_device *vfx, const struct visfx_timing *t)
{
	struct visfx_timing *n;
	unsigned int i;

	if (!visfx_timing_sane(t))
		return -1;
	for (i = 0; i < vfx->num_timings; i++)
		if (visfx_timing_same(&vfx->timings[i], t))
			return i;
	n = krealloc_array(vfx->timings, vfx->num_timings + 1, sizeof(*n), GFP_KERNEL);
	if (!n)
		return -1;
	vfx->timings = n;
	vfx->timings[vfx->num_timings] = *t;
	return vfx->num_timings++;
}

/* factory table: header at user_data_addr (0x54 bytes), 0x60 byte blocks */
static void visfx_rom_timings(struct visfx_device *vfx)
{
	const struct sti_rom *raw = vfx->sti->rom ? vfx->sti->rom->raw : NULL;
	const u8 *b;
	u32 off, n;

	if (!raw || !raw->user_data_addr)
		return;
	/* num_mons bounds the table (blocks 4 / 5 are placeholders of width 0) */
	for (n = 0, off = raw->user_data_addr + VISFX_ROM_TABLE_HDR;
	     n < raw->num_mons && off + VISFX_BLOCK_SIZE <= raw->last_addr;
	     n++, off += VISFX_BLOCK_SIZE) {
		struct visfx_timing t = { .source = VISFX_TIMING_ROM };

		b = (const u8 *)raw + off;
		if (get_unaligned_be16(b) != VISFX_BLOCK_TAG || !get_unaligned_be16(b + 2))
			continue;
		visfx_block_decode(b, &t);
		visfx_timing_add(vfx, &t);
	}
}

/*
 * setmon's FX5 blocks (PHSS_32939 file 0x69708..): the 'U' records setmon writes to the
 * flash unchanged, decoded (w, h, p0, p1, 0x800060, 0x800068, 0x800044, 0x800058,
 * 0x800048, attribute and console descriptors)
 */
static const struct visfx_timing visfx_setmon_blocks[] = {
	{ 1600, 1200, 0x00524f07, 0x00522703, 0x12f2fc3f, 0x002d0200, 0x000c0000, 0x0001211b, 0x00000000, 0x000001a0, 0x01f00320 },	/* 202.5 MHz, setmon 0x69708 */
	{ 1600, 1024, 0x00522904, 0x00522904, 0x12f27c1f, 0x00270202, 0x00000000, 0x000120d6, 0x00000000, 0x000001a0, 0x01a00320 },	/* 170.1 MHz, setmon 0x69768 */
	{ 1920, 1200, 0x00527b0c, 0x00527b0c, 0x14f33c7f, 0x00250200, 0x00000000, 0x00012260, 0x00000000, 0x000001e0, 0x024003c0 },	/* 193.2 MHz, setmon 0x697c8 */
	{ 1920, 1080, 0x00525708, 0x00525708, 0x14f33c7f, 0x00260200, 0x00000000, 0x00012260, 0x00000000, 0x000001e0, 0x020003c0 },	/* 198.0 MHz, setmon 0x69828 */
	{ 1280, 1024, 0x00524106, 0x00524106, 0x0ef23c5f, 0x00380200, 0x00080000, 0x0001213b, 0x00000000, 0x00000140, 0x01400280 },	/* 190.9 MHz, setmon 0x69888 */
	{ 1024,  768, 0x00522f06, 0x00522f06, 0x0bf1bc4f, 0x00320200, 0x00080000, 0x000120c3, 0x00000000, 0x00000100, 0x00c00200 },	/* 138.9 MHz, setmon 0x698e8 */
	{ 1280, 1024, 0x00524508, 0x00524508, 0x0df27c3f, 0x002b0200, 0x000c0000, 0x000120d0, 0x00000000, 0x00000140, 0x01400280 },	/* 157.5 MHz, setmon 0x69948 */
	{ 1024,  768, 0x0052370b, 0x00521b05, 0x0cf17c2f, 0x00230200, 0x000c0000, 0x00012029, 0x00000000, 0x00000100, 0x00c00200 },	/* 94.5 MHz, setmon 0x699a8 */
	{ 1280, 1024, 0x00524f0b, 0x00522705, 0x0f723c0f, 0x00250200, 0x00010000, 0x0001209a, 0x00000000, 0x00000140, 0x01400280 },	/* 135.0 MHz, setmon 0x69a08 */
	{ 1600, 1200, 0x00523f07, 0x00521f03, 0x12f2fc3f, 0x002d0200, 0x000d0000, 0x00012073, 0x00000000, 0x000001a0, 0x01f00320 },	/* 162.0 MHz, setmon 0x69a68 */
	{ 1920, 1200, 0x00524b09, 0x00522504, 0x04f07c2f, 0x00190502, 0x00050000, 0x00012260, 0x00000000, 0x000001e0, 0x024003c0 },	/* 153.9 MHz, setmon 0x69ac8 */
};

static void visfx_setmon_timings(struct visfx_device *vfx)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(visfx_setmon_blocks); i++) {
		struct visfx_timing t = visfx_setmon_blocks[i];

		t.source = VISFX_TIMING_SETMON;
		visfx_timing_add(vfx, &t);
	}
}

static bool visfx_cvt_modes = true;
module_param_named(cvt_modes, visfx_cvt_modes, bool, 0444);
MODULE_PARM_DESC(cvt_modes, "Also offer generated 640x480, 800x600, 1280x720 modes from the fitted 0x800058 rule and VESA 640x480@60 (default on, 0: HP blocks only)");

static bool visfx_dvi;
module_param_named(dvi, visfx_dvi, bool, 0444);
MODULE_PARM_DESC(dvi, "Digital (DVI) output on: B2_CFG FP_EN as HP's Linux FlatPanelEnable (default off: analog only)");

static unsigned int visfx_max_refresh = 90;
module_param_named(max_refresh, visfx_max_refresh, uint, 0444);
MODULE_PARM_DESC(max_refresh, "Highest refresh in Hz the connector lists, the boot timing always (default 90, 0: no limit)");

/*
 * hp-visualize mode-640x480.md section 5, a fit (exact for HP's 12 blocks narrower than 1920),
 * not HP code: v = clock_kHz * 25 / 6000 - hblank in 0x800058 bits 11..0 over 0x00012000.
 * The blanking time is therefore below 4.17 us; generated timings keep v in HP's range, the
 * PLL inside HP's M / N ranges and CRT retraces of at least 2.9 us and 550 us.
 */
#define VISFX_GEN_V_MIN		0x028
#define VISFX_GEN_V_MAX		0x13b
#define VISFX_GEN_CLOCK_MAX	202500	/* kHz, HP's fastest block */
#define VISFX_GEN_HFREQ_MAX	108	/* kHz, HP's 1280x1024 at 100 Hz */
#define VISFX_GEN_HBLANK_NS	2900
#define VISFX_GEN_VBLANK_US	550
#define VISFX_PLL_REF		20250	/* kHz */

/*
 * B2_ETG 0x800058 of HP's Linux X driver for this chip (legoLnxSetVideoTiming, hp-visualize
 * hp-linux-driver.md): T = 750 cycles of the 180 MHz core clock in pixels, porch and sync
 * pixel counts + 1; HP-UX's blocks hold T - hblank, 3 more
 */
static u32 visfx_etg(u32 clock_khz, u32 hfp, u32 hsw, u32 hbp)
{
	const u32 t = clock_khz * 25 / 6000, a = hfp + 1, b = hsw + 1, c = hbp + 1;

	if (t >= a + b + c)
		return 0x12000 | (t - a - b - c);
	if (t >= b + c)
		return 0x12001;
	if (t >= c)
		return 0x12000 | (t - c);
	return 0x1000 | t;
}

/* p1 (and p0, HP doubles M + 1 and N + 1 for M + 1 <= 40) of (M + 1) / (N + 1) */
static void visfx_pll_words(u32 m, u32 n, u32 *p0, u32 *p1)
{
	*p1 = 0x00520000 | (m - 1) << 8 | (n - 1);
	*p0 = m <= 40 && 2 * n <= 18 ? 0x00520000 | (2 * m - 1) << 8 | (2 * n - 1) : *p1;
}

static u32 visfx_round8(u32 x)
{
	return max_t(u32, 8, DIV_ROUND_CLOSEST(x, 8) * 8);
}

/*
 * The timing of w x h at rate Hz with the least vertical blanking, then the longest horizontal
 * blanking, over the clocks the PLL reaches: sync about 1 us, front porch about 0.3 us, extra
 * vertical blanking split between the porches
 */
static bool visfx_gen_timing(u32 w, u32 h, u32 rate, struct visfx_timing *t)
{
	const u32 vsw = w * 3 == h * 4 ? 4 : w * 9 == h * 16 ? 5 : 6;
	u32 m, n, hb, best_vt = U32_MAX, best_hb = 0;

	for (n = 4; n <= 18; n++)
		for (m = 28; m <= 124; m++) {
			const u32 clock = VISFX_PLL_REF * m / n;

			if (clock > VISFX_GEN_CLOCK_MAX)
				continue;
			for (hb = 400; hb >= 64; hb -= 8) {
				const u32 ht = w + hb, vt = DIV_ROUND_CLOSEST(clock * 1000, ht * rate);
				const u32 vmin = DIV_ROUND_UP(VISFX_GEN_VBLANK_US * clock, ht * 1000);
				const int v = (int)(clock * 25 / 6000) - (int)hb;
				u32 hfp, hsw, vfp;

				if (hb * 1000000 < VISFX_GEN_HBLANK_NS * clock)
					break;
				if (v < VISFX_GEN_V_MIN || v > VISFX_GEN_V_MAX ||
				    clock / ht > VISFX_GEN_HFREQ_MAX || vt < h + vmin || vt > h * 3 / 2 ||
				    vt > best_vt || (vt == best_vt && hb <= best_hb))
					continue;
				hfp = visfx_round8(clock * 3 / 10000);
				hsw = visfx_round8(clock / 1000);
				if (hfp + hsw + 8 > hb || hb - hfp - hsw > 1024)
					continue;
				vfp = 3 + (vt - h - vmin) / 2;
				if (vfp + vsw + 1 > vt - h || vfp > 256 || vt - h - vfp - vsw > 256)
					continue;
				best_vt = vt;
				best_hb = hb;
				t->w = w;
				t->h = h;
				visfx_pll_words(m, n, &t->pll0, &t->pll1);
				t->htim = (hb - hfp - hsw - 1) << 20 | (hsw - 1) << 10 | (hfp - 1);
				t->vtim = (vt - h - vfp - vsw - 1) << 16 | (vsw - 1) << 8 | (vfp - 1);
				t->r58 = visfx_etg(clock, hfp, hsw, hb - hfp - hsw);
			}
		}
	return best_vt != U32_MAX;
}

/*
 * VESA DMT timings whose blanking is longer than the HP-UX fit allows: B2_ETG by HP's Linux
 * rule from the nominal clock (640x480: 0x12037, the lead before the back porch); the PLL
 * setting is below HP's M + 1 range, the lock bit decides
 */
static const struct visfx_dmt {
	u32 clock;	/* nominal kHz */
	u16 w, h, hfp, hsw, hbp, vfp, vsw, vbp;
	u8 m, n;	/* (M + 1) / (N + 1) */
} visfx_dmt_timings[] = {
	{ 25175, 640, 480, 16, 96, 48, 10, 2, 33, 20, 16 },	/* PLL 25.3125 MHz */
	{ 65000, 1024, 768, 24, 136, 160, 3, 6, 29, 45, 14 },	/* PLL 65.089 MHz, panels */
};

static void visfx_dmt_add(struct visfx_device *vfx)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(visfx_dmt_timings); i++) {
		const struct visfx_dmt *d = &visfx_dmt_timings[i];
		struct visfx_timing t = { .source = VISFX_TIMING_GEN, .w = d->w, .h = d->h };

		visfx_pll_words(d->m, d->n, &t.pll0, &t.pll1);
		t.htim = (d->hbp - 1) << 20 | (d->hsw - 1) << 10 | (d->hfp - 1);
		t.vtim = (d->vbp - 1) << 16 | (d->vsw - 1) << 8 | (d->vfp - 1);
		/* DMT: both syncs negative, analog */
		t.output = 0;
		t.r58 = visfx_etg(d->clock, d->hfp, d->hsw, d->hbp);
		t.r48 = 0;
		t.attr_bmap = DIV_ROUND_UP(d->w, 128) << 5;
		t.console_bmap = (round_up(DIV_ROUND_UP(d->w, 128) * 64 * round_up(d->h, 32), 0x8000) /
				  0x800) << 16 | DIV_ROUND_UP(d->w, 64) << 5;
		visfx_timing_add(vfx, &t);
	}
}

static void visfx_gen_timings(struct visfx_device *vfx)
{
	static const u16 sizes[][2] = { { 640, 480 }, { 800, 600 }, { 1280, 720 } };
	static const u8 rates[] = { 60, 72, 75, 85 };
	unsigned int i, j;

	if (!visfx_cvt_modes)
		return;
	for (i = 0; i < ARRAY_SIZE(sizes); i++)
		for (j = 0; j < ARRAY_SIZE(rates); j++) {
			struct visfx_timing t = { .source = VISFX_TIMING_GEN };
			const u32 w = sizes[i][0], h = sizes[i][1];

			if (visfx_max_refresh && rates[j] > visfx_max_refresh)
				continue;
			if (!visfx_gen_timing(w, h, rates[j], &t)) {
				drm_dbg_kms(&vfx->drm, "no timing for %ux%u@%u\n", w, h, rates[j]);
				continue;
			}
			/* CVT polarity: hsync negative, vsync positive (bit 19), analog */
			t.output = BIT(19);
			t.r48 = 0;
			/* HP's size rules (mode-640x480.md section 3) */
			t.attr_bmap = DIV_ROUND_UP(w, 128) << 5;
			t.console_bmap = (round_up(DIV_ROUND_UP(w, 128) * 64 * round_up(h, 32), 0x8000) /
					  0x800) << 16 | DIV_ROUND_UP(w, 64) << 5;
			visfx_timing_add(vfx, &t);
		}
	visfx_dmt_add(vfx);
}

/* output enables on top of every timing's B2_CFG word, applied to the running one at once */
void visfx_outputs_add(struct visfx_device *vfx, u32 bits)
{
	if ((vfx->cfg_outputs & bits) == bits)
		return;
	mutex_lock(&vfx->hw_lock);
	vfx->cfg_outputs |= bits;
	if (!visfx_direct_begin(vfx) && !visfx_wait_idle(vfx))
		visfx_wr(vfx, VISFX_OUTPUT_CTRL, visfx_rd(vfx, VISFX_OUTPUT_CTRL) | bits);
	mutex_unlock(&vfx->hw_lock);
	drm_info(&vfx->drm, "B2_CFG outputs 0x%08x\n", vfx->cfg_outputs);
}

bool visfx_mode_listed(const struct visfx_device *vfx, unsigned int idx, int vrefresh)
{
	return !visfx_max_refresh || vrefresh <= visfx_max_refresh || (int)idx == vfx->cur_timing;
}

/* flash records in STI region 0, timing block at record + 0x20 */
static void visfx_flash_timings(struct visfx_device *vfx)
{
	unsigned int i, j;

	for (i = 0; i < VISFX_NUM_MON_RECORDS; i++) {
		u32 rec = visfx_mon_record_addr(i);
		struct visfx_timing t = { .source = VISFX_TIMING_FLASH };
		u8 b[VISFX_BLOCK_SIZE];
		int idx;

		if (!visfx_mon_valid(vfx, rec))
			continue;
		for (j = 0; j < VISFX_BLOCK_SIZE; j += 4)
			put_unaligned_be32(visfx_flash_rd(vfx, rec + 0x20 + j), b + j);
		visfx_block_decode(b, &t);
		idx = visfx_timing_add(vfx, &t);
		if (rec == vfx->mon_rec && idx >= 0)
			vfx->cur_timing = idx;
	}
}

int visfx_modes_init(struct visfx_device *vfx)
{
	unsigned int i;

	vfx->cur_timing = -1;
	vfx->cfg_boot = visfx_rd(vfx, VISFX_OUTPUT_CTRL);
	vfx->cfg_outputs = (vfx->cfg_boot & (VISFX_CFG_FP_EN | VISFX_CFG_DUAL_MON)) |
			   (visfx_dvi ? VISFX_CFG_FP_EN : 0);
	visfx_flash_timings(vfx);
	visfx_rom_timings(vfx);
	visfx_setmon_timings(vfx);
	visfx_gen_timings(vfx);
	vfx->max_w = vfx->width;
	vfx->max_h = vfx->height;
	for (i = 0; i < vfx->num_timings; i++) {
		const struct visfx_timing *t = &vfx->timings[i];

		vfx->max_w = max(vfx->max_w, t->w);
		vfx->max_h = max(vfx->max_h, t->h);
		if (vfx->cur_timing < 0 && t->w == vfx->width && t->h == vfx->height)
			vfx->cur_timing = i;
		drm_dbg_kms(&vfx->drm, "timing %u (%s): %ux%u pll 0x%08x 0x800044 0x%08x\n", i,
			    t->source == VISFX_TIMING_ROM ? "ROM" :
			    t->source == VISFX_TIMING_SETMON ? "setmon" :
			    t->source == VISFX_TIMING_GEN ? "generated" : "flash", t->w, t->h,
			    t->pll1, t->output);
	}
	drm_info(&vfx->drm, "%u timings, boot %d, B2_CFG 0x%08x%s\n", vfx->num_timings,
		 vfx->cur_timing, vfx->cfg_boot,
		 vfx->cfg_outputs & VISFX_CFG_FP_EN ? ", digital output on" : "");
	return 0;
}

void visfx_modes_fini(struct visfx_device *vfx)
{
	kfree(vfx->timings);
	vfx->timings = NULL;
	vfx->num_timings = 0;
}

/* pixel clock 20.25 MHz * (M + 1) / (N + 1) from p1, porches and syncs - 1 */
void visfx_timing_to_mode(const struct visfx_timing *t, struct drm_display_mode *m)
{
	memset(m, 0, sizeof(*m));
	m->clock = 20250 * ((t->pll1 >> 8 & 0xff) + 1) / ((t->pll1 & 0xff) + 1);
	m->hdisplay = t->w;
	m->hsync_start = m->hdisplay + (t->htim & 0x3ff) + 1;
	m->hsync_end = m->hsync_start + (t->htim >> 10 & 0x3ff) + 1;
	m->htotal = m->hsync_end + (t->htim >> 20 & 0x3ff) + 1;
	m->vdisplay = t->h;
	m->vsync_start = m->vdisplay + (t->vtim & 0xff) + 1;
	m->vsync_end = m->vsync_start + (t->vtim >> 8 & 0xff) + 1;
	m->vtotal = m->vsync_end + (t->vtim >> 16 & 0xff) + 1;
	m->flags = (t->output & BIT(18) ? DRM_MODE_FLAG_PHSYNC : DRM_MODE_FLAG_NHSYNC) |
		   (t->output & BIT(19) ? DRM_MODE_FLAG_PVSYNC : DRM_MODE_FLAG_NVSYNC);
	m->type = DRM_MODE_TYPE_DRIVER;
	drm_mode_set_name(m);
}

int visfx_mode_find(struct visfx_device *vfx, const struct drm_display_mode *m)
{
	unsigned int i;

	for (i = 0; i < vfx->num_timings; i++) {
		struct drm_display_mode t;

		visfx_timing_to_mode(&vfx->timings[i], &t);
		if (drm_mode_match(&t, m, DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK |
				   DRM_MODE_MATCH_FLAGS))
			return i;
	}
	return -1;
}

/* ROM helper 0x1bc8: p0, p1, p0 | strobe with delays, until the lock bit */
static int visfx_pll_program(struct visfx_device *vfx, u32 reg, u32 p0, u32 p1)
{
	unsigned int i;

	for (i = 0; i < VISFX_PLL_TRIES; i++) {
		visfx_wr(vfx, reg, p0);
		msleep(VISFX_PLL_DELAY_MS);
		visfx_wr(vfx, reg, p1);
		msleep(VISFX_PLL_DELAY_MS);
		visfx_wr(vfx, reg, p0 | VISFX_PLL_STROBE);
		msleep(VISFX_PLL_DELAY_MS);
		if (visfx_rd(vfx, reg) & VISFX_PLL_LOCK)
			return 0;
	}
	drm_err(&vfx->drm, "PLL 0x%06x not locked (0x%08x / 0x%08x)\n", reg, p0, p1);
	return -ETIMEDOUT;
}

/*
 * sti_util op 2 with the timing generator stopped (0x800040 bit 25): PLL,
 * 0x800060, 0x800068, 0x80005c, 0x800058, 0x800048.  The output type
 * 0x800044 (op 2 leaves it) and, on the ROM's console layout, the
 * init_graph video block with the new console surface are written while
 * stopped as well; init_graph ends that block with 0x800040 = 0.
 */
int visfx_mode_program(struct visfx_device *vfx, unsigned int idx, bool console)
{
	const struct visfx_timing *t = &vfx->timings[idx];
	unsigned int i;
	u32 ctl;
	int ret;

	lockdep_assert_held(&vfx->hw_lock);
	if (!vfx->screen.bmap)
		return -ENODEV;
	ret = visfx_direct_begin(vfx) ?: visfx_wait_idle(vfx);
	if (ret)
		return ret;
	ctl = visfx_rd(vfx, VISFX_VIDEO_STATE);
	if (!(ctl & VISFX_VIDEO_STATE_LATCH)) {
		ret = visfx_sti_reg_write(vfx, VISFX_VIDEO_STATE, ctl | VISFX_VIDEO_STATE_LATCH);
		if (ret)
			return ret;
	}

	ret = visfx_pll_program(vfx, VISFX_PIXEL_PLL, t->pll0, t->pll1);
	/* a clock that does not lock: the previous timing's PLL back, the mode set fails */
	if (ret && vfx->cur_timing >= 0)
		visfx_pll_program(vfx, VISFX_PIXEL_PLL, vfx->timings[vfx->cur_timing].pll0,
				  vfx->timings[vfx->cur_timing].pll1);
	if (!ret) {
		visfx_wr(vfx, VISFX_TIMING_H, t->htim);
		visfx_wr(vfx, VISFX_TIMING_V, t->vtim);
		visfx_wr(vfx, VISFX_TIMING_SIZE, (t->h - 1) << 16 | (t->w - 1));
		visfx_wr(vfx, VISFX_TIMING_58, t->r58);
		visfx_wr(vfx, VISFX_TIMING_48, t->r48);
		/* inferred: bit 16 digital output, bits 19 / 18 sync polarity */
		/* the outputs the ROM enabled at boot stay on (its block may have the digital one) */
		visfx_wr(vfx, VISFX_OUTPUT_CTRL, t->output | vfx->cfg_outputs);
		if (console) {
			visfx_wr(vfx, VISFX_VIDEO_SCREEN, t->console_bmap);
			visfx_wr(vfx, 0x800288, 2);
			visfx_wr(vfx, VISFX_SCREEN_BMAP, t->console_bmap);
			for (i = 0; i < VISFX_ATTR_ENTRIES; i++) {
				visfx_wr(vfx, VISFX_ATTR_DBUF + 4 * i, 0);
				visfx_wr(vfx, VISFX_ATTR_TABLE + 4 * i, VISFX_ATTR_BOOT);
			}
			visfx_wr(vfx, 0x800240, 0);
			visfx_wr(vfx, 0x800268, 0);
			visfx_wr(vfx, VISFX_VIDEO_ATTR, t->attr_bmap);
		}
	}
	visfx_wr(vfx, VISFX_VIDEO_STATE, console ? 0 : ctl);
	if (ret)
		return ret;

	vfx->cur_timing = idx;
	vfx->width = t->w;
	vfx->height = t->h;
	if (console)
		vfx->screen.bmap = t->console_bmap;
	return 0;
}
