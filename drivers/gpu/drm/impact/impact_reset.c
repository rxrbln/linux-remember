// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT on the Octane (HQ4): MgrasReset with the Xbow link reset and
 * the raster back end the board needs after it (MgrasInitRasterBackend
 * with the MgrasInitCCR clock-phase calibration), behind ge_reset=1.
 * Sequences from IRIX 6.5.22 IP30 mgras_init.o / mgras_ccv.o [S] and the
 * emulator capture of mgrasInitBoard on the 2-GE/2-RSS board [T].
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/slab.h>

#include <drm/drm_print.h>

#include "impact_drv.h"

bool impact_ge_reset;
module_param_named(ge_reset, impact_ge_reset, bool, 0444);
MODULE_PARM_DESC(ge_reset, "Octane: reset the board as IRIX's MgrasReset (Xbow link reset) at probe and before the GE download, then bring up the raster back end incl. the CCR calibration itself [S code, T accesses] (default off)");

static bool ccr = true;
module_param(ccr, bool, 0444);
MODULE_PARM_DESC(ccr, "With ge_reset=1: run the MgrasInitCCR clock-phase calibration (default on)");

/* Xbow (widget 0) link registers of port x, IRIX sys/xtalk/xbow.h layout (ip30-xtalk.c uses 0x114) */
#define XBOW_PHYS		0x10000000	/* IP30_SWIN_BASE(0) */
#define XB_LINK_CTRL(x)		(0x10c + 0x40 * ((x) & 7))
#define XB_LINK_STATUS(x)	(0x114 + 0x40 * ((x) & 7))
#define XB_LINK_RESET(x)	(0x134 + 0x40 * ((x) & 7))
#define XB_LINK_ALIVE		BIT(31)

#define IMP4_WIDGET_CTRL	0x000020
#define IMP4_DAC_CTL		0x071988
#define IMP4_DISPEN		0x070d88
#define IMP4_RSS_15D		0x02c574	/* RSS PIO window: 0x15c/0x15d device readback */

#define RSS_CC_SELECT		0x15c
#define RSS_CC_DATA		0x15d

/* MgrasInitDCBctrl on IP30 (3D §3.3.2 [T]) */
void impact_dcb_ctrl(struct impact_device *p)
{
	static const u32 dcb[][2] = {
		{ 0x061048, 0x1090 }, { 0x061008, 0x1088 }, { 0x061040, 0x210a }, { 0x061028, 0x108c },
		{ 0x061020, 0x108c }, { 0x061018, 0x108c }, { 0x061030, 0x1084 }, { 0x061038, 0x318c },
		{ 0x011088, 0x068f }, { 0x060008, 2 }, { 0x061078, 0x14a58 },
	};
	u32 i;

	for (i = 0; i < ARRAY_SIZE(dcb); i++)
		imp_wr32(p, dcb[i][0], dcb[i][1]);
}

/* The widget control word before any reset; MgrasReset writes it back (board table +0x30) */
void impact_widget_save(struct impact_device *p)
{
	if (p->chip->xio)
		p->widget_ctrl = imp_rd32(p, IMP4_WIDGET_CTRL);
}

/*
 * MgrasReset (IP30 mgras_init.o 0x1248 [S], T accesses): Xbow link reset of
 * the board's port (XB_LINK_CTRL saved, XB_LINK_RESET = 1, 1 ms, control
 * back; then link alive polled as xbow_reset_link does), widget control =
 * the saved word, MgrasInitDCBctrl, credit poll, clock register
 * 0x40000000, HQ config 0x108d, companion 0x765b900f.  hw_lock held.
 */
int impact_board_reset(struct impact_device *p)
{
	const struct impact_chip *c = p->chip;
	u32 port = (p->mmio_phys >> 24) & 0xf, ctrl, i;
	void __iomem *xb;
	bool alive;

	if (!c->xio)
		return -ENODEV;
	xb = ioremap(XBOW_PHYS, 0x400);
	if (!xb)
		return -ENOMEM;
	drm_info(&p->drm, "board reset: Xbow port %u (widget control 0x%08x)\n", port, p->widget_ctrl);
	ctrl = __raw_readl(xb + XB_LINK_CTRL(port));
	__raw_writel(1, xb + XB_LINK_RESET(port));
	usleep_range(1000, 1100);
	__raw_writel(ctrl, xb + XB_LINK_CTRL(port));
	for (i = 0; i < 1000 && !(__raw_readl(xb + XB_LINK_STATUS(port)) & XB_LINK_ALIVE); i++)
		udelay(100);
	alive = __raw_readl(xb + XB_LINK_STATUS(port)) & XB_LINK_ALIVE;
	iounmap(xb);
	if (!alive) {
		drm_err(&p->drm, "board reset: Xbow link %u not alive\n", port);
		return -EIO;
	}

	imp_wr32(p, IMP4_WIDGET_CTRL, p->widget_ctrl);
	impact_dcb_ctrl(p);
	p->hung = false;
	impact_dcb_wait(p, 8);
	imp_wr32(p, c->clockcfg, 0x40000000);
	imp_wr32(p, c->hq_cfg0, 0x108d);
	imp_wr32(p, c->hq_cfg1, IMP_HQ_CFG1_RUN);
	return 0;
}

/* mgrasConfigureXMAP [T]: index 1, config B 0x48, index 0, XMAP config */
static void impact_xmap_configure(struct impact_device *p, u32 cfg)
{
	const struct impact_chip *c = p->chip;

	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 1);
	imp_wr8(p, c->xmap + IMP_XMAP_CONFIGB, 0x48);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
	imp_wr32(p, c->xmap + IMP_XMAP_CONFIG, cfg);
}

static void impact_dac_idx16(struct impact_device *p, u16 addr, u8 v)
{
	imp_wr16(p, p->chip->gamma_addr, addr);
	imp_wr8(p, p->chip->dac_data, v);
}

/* MgrasInitDac [T, 922 accesses]: control, set-up registers, the 256-entry ramp (k << 8 | 2) */
static void impact_init_dac(struct impact_device *p)
{
	const struct impact_chip *c = p->chip;
	u32 k, j;

	impact_dcb_wait(p, 3);
	imp_wr8(p, IMP4_DAC_CTL, 3);
	imp_wr8(p, IMP4_DAC_CTL, 2);
	imp_wr8(p, IMP4_DAC_CTL, 3);
	impact_dcb_wait(p, 3);
	imp_wr8(p, c->dac_index, 5);
	imp_wr8(p, c->dac_data, 0x89);
	impact_dac_idx16(p, 0xd00, 0x40);
	impact_dcb_wait(p, 3);
	impact_dac_idx16(p, 0x400, 0xff);
	impact_dcb_wait(p, 3);
	impact_dac_idx16(p, 0x500, 0x89);
	impact_dac_idx16(p, 0x600, 0xec);
	impact_dac_idx16(p, 0x700, 0xc0);
	impact_dcb_wait(p, 3);
	impact_dac_idx16(p, 0x800, 0x06);
	impact_dac_idx16(p, 0x402, 0x01);
	imp_wr16(p, c->gamma_addr, 0);
	for (k = 0; k < 256; k++) {
		if (!(k & 1))
			impact_dcb_wait(p, 3);
		for (j = 0; j < 3; j++)
			imp_wr16(p, c->gamma_data, k << 8 | 2);
	}
}

/*
 * MgrasInitVC3 and MgrasClearCursor [T]: frame table 0 at 0x500 = 1024 x
 * 0xd7c, frame table 1 at 0x93e = 1024 x 0x46be, each ended by 0xffff, one
 * credit poll per SRAM word; cursor regs 1/2/3 = 0x400/0x280/0x200, reg
 * 0x1d = 0xfffc, display enable byte 1.  IRIX writes no run list here.
 */
static void impact_init_vc3(struct impact_device *p)
{
	static const u16 frame[2][2] = { { 0x500, 0xd7c }, { 0x93e, 0x46be } };
	const struct impact_chip *c = p->chip;
	u32 t, i;

	for (t = 0; t < 2; t++) {
		imp_wr32(p, c->vc3 + IMP_VC3_INDEXDATA, (u32)IMP_VC3_SRAMADDR << 24 | (u32)frame[t][0] << 8);
		for (i = 0; i <= 1024; i++) {
			impact_dcb_wait(p, 8);
			imp_wr16(p, c->vc3 + IMP_VC3_RAM, i < 1024 ? frame[t][1] : 0xffff);
		}
	}
	impact_vc3_write(p, 0x01, 0x400);
	impact_vc3_write(p, IMP_VC3_CURSOR_X, 0x280);
	impact_vc3_write(p, IMP_VC3_CURSOR_Y, 0x200);
	impact_vc3_write(p, IMP_VC3_CURSOR_CTL, 0xfffc);
	imp_wr8(p, IMP4_DISPEN, 1);
}

/*
 * MgrasInitXMAP [T, 106 accesses]: PP1 select 1, config B 0x48, DIB 0x1c =
 * 0x653, 0x?f80 = 0x10214, config | 0x400000, buffer selects 0, main modes
 * of DID 0..31 = 8, overlay modes of 32..39 = 0, then the config.
 */
static void impact_init_xmap(struct impact_device *p, u32 cfg)
{
	const struct impact_chip *c = p->chip;
	u32 d;

	impact_dcb_wait(p, 8);
	imp_wr8(p, c->xmap + IMP_XMAP_PP1SELECT, 1);
	impact_dcb_wait(p, 8);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 1);
	imp_wr8(p, c->xmap + IMP_XMAP_CONFIGB, 0x48);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0x1c);
	imp_wr32(p, c->xmap + IMP_XMAP_DIB, 0x653);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
	imp_wr32(p, c->xmap + IMP_XMAP_DIB + 0x80, 0x10214);
	impact_dcb_wait(p, 8);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
	imp_wr32(p, c->xmap + IMP_XMAP_CONFIG, cfg | 0x400000);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
	imp_wr32(p, c->xmap + IMP_XMAP_BUF_SELECT, 0);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 4);
	imp_wr32(p, c->xmap + IMP_XMAP_BUF_SELECT, 0);
	for (d = 0; d < 32; d++) {
		if (!(d % 8))
			impact_dcb_wait(p, 8);
		imp_wr8(p, c->xmap + IMP_XMAP_INDEX, d << 2);
		imp_wr32(p, c->xmap + IMP_XMAP_MAIN_MODE, 8);
	}
	for (d = 0; d < 8; d++) {
		if (!d)
			impact_dcb_wait(p, 8);
		imp_wr8(p, c->xmap + IMP_XMAP_INDEX, d << 2);
		imp_wr32(p, c->xmap + IMP_XMAP_OVL_MODE, 0);
	}
	impact_dcb_wait(p, 8);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
	imp_wr32(p, c->xmap + IMP_XMAP_CONFIG, cfg);
}

/* MgrasInitCCR's FIFO access: CFIFO level (0x20008 & 0xff) below 0x70 before every store */
struct impact_ccr {
	struct impact_device *p;
	u32 cc_select, data_select;
	int err;
};

static void impact_ccr_put(struct impact_ccr *cc, u32 reg, u32 v)
{
	struct impact_device *p = cc->p;
	ktime_t end = ktime_add_ms(ktime_get(), 100);

	while ((imp_rd32(p, p->chip->fifostatus) & 0xff) >= 0x70) {
		if (ktime_after(ktime_get(), end)) {
			cc->err = -ETIMEDOUT;
			return;
		}
		cpu_relax();
	}
	impact_fifo_cmd(p, IMP_WRITERSS(reg, v));
}

/* writeCC (mgras_ccv.o 0x0 [S, T words]): select, then the 6-bit phase ^ 0x3f spread over bits 30/22/14/31/23/15 */
static void impact_ccr_write_cc(struct impact_ccr *cc, u32 v, u32 mode)
{
	u32 b = v ^ 0x3f;

	impact_ccr_put(cc, RSS_CC_SELECT, cc->cc_select);
	impact_ccr_put(cc, RSS_CC_DATA, (mode == 1 ? 0xc2 : 0x42) | (b & 1) << 30 | (b & 2) << 21 |
		       (b & 4) << 12 | (b & 8) << 28 | (b & 0x10) << 19 | (b & 0x20) << 10);
}

/* readCC: select, read 0x2c574, gather the six bits back (no ^ 0x3f, as IRIX) */
static u32 impact_ccr_read_cc(struct impact_ccr *cc)
{
	u32 r;

	impact_ccr_put(cc, RSS_CC_SELECT, cc->cc_select);
	r = imp_rd32(cc->p, IMP4_RSS_15D);
	return (r >> 30 & 1) | (r >> 21 & 2) | (r >> 12 & 4) | (r >> 28 & 8) | (r >> 19 & 0x10) |
	       (r >> 10 & 0x20);
}

static void impact_ccr_write_data(struct impact_ccr *cc, u32 v)
{
	impact_ccr_put(cc, RSS_CC_SELECT, cc->data_select);
	impact_ccr_put(cc, RSS_CC_DATA, v);
}

static u32 impact_ccr_read_data(struct impact_ccr *cc)
{
	impact_ccr_put(cc, RSS_CC_SELECT, cc->data_select);
	return imp_rd32(cc->p, IMP4_RSS_15D);
}

/*
 * PhaseOne [S]: for phase s = 0.. (mode 2) count the ones of 10 data
 * readbacks after writing ~0, until a phase reaches 80; returns
 * 43 * sum(s * (count(s) - count(s - 1))) - 1720, -1 if no phase does.
 */
static int impact_ccr_phase_one(struct impact_ccr *cc)
{
	int s, j, cnt, prev = 0, sum = 0;

	for (s = 0; s < 64 && !cc->err; s++) {
		impact_ccr_write_cc(cc, s, 2);
		cnt = 0;
		for (j = 0; j < 10; j++) {
			impact_ccr_write_data(cc, 0xffffffff);
			cnt += hweight32(impact_ccr_read_data(cc));
		}
		sum += s * (cnt - prev);
		prev = cnt;
		if (cnt >= 80)
			return 43 * sum - 1720;
	}
	return -1;
}

/*
 * PhaseTwo [S]: target <= 0 gives 0; else for s = 0.. (mode 1) value =
 * 1600 * readCC, the phase nearest to the target is kept, at the first
 * value >= target the result is (s + best) / 2; -2 when none reaches it.
 */
static int impact_ccr_phase_two(struct impact_ccr *cc, int target)
{
	int best = 999999, best_s = 0, s, val, d;

	if (target <= 0)
		return 0;
	for (s = 0; s < 64 && !cc->err; s++) {
		impact_ccr_write_cc(cc, s, 1);
		val = 1600 * impact_ccr_read_cc(cc);
		d = abs(val - target);
		if (d < best) {
			best = d;
			best_s = s;
		}
		if (val >= target)
			return (s + best_s) / 2;
	}
	return -2;
}

/* median [S]: partial selection sort of n/2 + 1 entries; odd n the middle one */
static int impact_ccr_median(int *a, int n)
{
	int i, j, m, t;

	for (i = 0; i <= n / 2; i++) {
		m = i;
		for (j = i + 1; j < n; j++)
			if (a[j] < a[m])
				m = j;
		t = a[i];
		a[i] = a[m];
		a[m] = t;
	}
	return n & 1 ? a[n / 2] : (a[n / 2 - 1] + a[n / 2]) / 2;
}

/* CCInit(51, 100) [S]: 51 x PhaseTwo(PhaseOne()), the median * 100 / 100 written in mode 1 */
static int impact_ccr_init(struct impact_ccr *cc, int *samples, int n, int scale)
{
	int i, v;

	for (i = 0; i < n; i++)
		samples[i] = impact_ccr_phase_two(cc, impact_ccr_phase_one(cc));
	v = impact_ccr_median(samples, n) * scale / 100;
	impact_ccr_write_cc(cc, v, 1);
	return v;
}

/*
 * MgrasInitCCR(B, info, 100) [S mgras_ccv.o 0x708, T structure and words]:
 * 0x161 = 0x4300; per RSS: 0x112 = RSS; per half (select bit 28) and PP k
 * of 3: credit 0 and CFIFO 0, cc_select = half << 28 | k << 24 | 0xc,
 * data_select = half << 28 | (4 + k) << 24 | 2, save the data, CCInit,
 * restore the data; a failed CCInit writes phase 0x19; then 0x112 = 4.
 * About 2.9 M FIFO stores and reads.  hw_lock held.
 */
static int impact_init_ccr(struct impact_device *p)
{
	struct impact_ccr cc = { .p = p };
	u32 re, half, k, saved;
	ktime_t t0 = ktime_get();
	int *samples, v;

	samples = kmalloc_array(51, sizeof(*samples), GFP_KERNEL);
	if (!samples)
		return -ENOMEM;
	impact_ccr_put(&cc, RSS_PP1FILLMODE, 0x4300);
	for (re = 0; re < p->num_rss && !cc.err; re++) {
		impact_ccr_put(&cc, RSS_CONFIG, re);
		for (half = 0; half < 2; half++) {
			for (k = 0; k < 3 && !cc.err; k++) {
				impact_dcb_wait(p, 1);
				impact_wait_fifo_empty(p);
				cc.cc_select = half << 28 | k << 24 | 0xc;
				cc.data_select = half << 28 | (4 + k) << 24 | 2;
				saved = impact_ccr_read_data(&cc);
				v = impact_ccr_init(&cc, samples, 51, 100);
				if (v < 0)
					impact_ccr_write_cc(&cc, 0x19, 1);
				impact_ccr_write_data(&cc, saved);
				drm_dbg_driver(&p->drm, "CCR RSS %u half %u PP %u: phase %d\n", re, half, k, v);
			}
		}
	}
	impact_ccr_put(&cc, RSS_CONFIG, 4);
	kfree(samples);
	drm_info(&p->drm, "CCR calibration %s in %lld ms\n", cc.err ? "stopped (FIFO)" : "done",
		 ktime_ms_delta(ktime_get(), t0));
	return cc.err;
}

/*
 * After a reset (mgrasInitBoard order [T]): mgrasConfigureXMAP, MgrasInitHQ,
 * MgrasInitDCBctrl, then MgrasInitRasterBackend: MgrasInitDac, the boot
 * MgrasSetTiming (PROM mode, full path), MgrasInitVC3, MgrasInitXMAP,
 * MgrasInitCCR, MgrasInitRSS, MgrasInitCMAP, MgrasBlankScreen(0).  Not
 * ported: MgrasSyncREPPs / MgrasSyncPPRDRAMs (never traced, the model skips
 * them), the DDC probe.  hw_lock held.
 */
int impact_raster_init(struct impact_device *p, bool board)
{
	const struct impact_chip *c = p->chip;
	u32 cfg = 0x8073f | ((p->num_rss - 1) & 3) << 20;
	int ret;

	if (board) {
		impact_xmap_configure(p, cfg);
		impact_hq_init(p);
		impact_dcb_ctrl(p);
	}
	impact_init_dac(p);
	ret = impact_mode_boot_timing(p);
	if (ret) {
		/* the raster back end did not come up: no CCR calibration on a dead RE */
		drm_err(&p->drm, "raster init: boot timing %d, stopping before InitCCR\n", ret);
		return ret;
	}
	impact_init_vc3(p);
	impact_init_xmap(p, cfg);
	ret = ccr ? impact_init_ccr(p) : 0;
	impact_init_rss_send(p);
	impact_dcb_wait(p, 8);
	imp_wr8(p, IMP4_DISPEN, 1);
	impact_dcb_wait(p, 8);
	imp_wr8(p, c->dac_index, 4);
	imp_wr8(p, c->dac_data, 0xff);
	imp_wr8(p, IMP4_DISPEN, 3);
	p->blanked = false;
	p->cursor_ctl = 0xfc;
	return ret;
}
