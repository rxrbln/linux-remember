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

#ifdef CONFIG_SGI_IP30
#include <asm/sgi/heart.h>
#include <asm/traps.h>
#endif

bool impact_ge_reset;
module_param_named(ge_reset, impact_ge_reset, bool, 0444);
MODULE_PARM_DESC(ge_reset, "Octane: at probe mgras_attach's mgrasInitBoard up to MgrasInitDac from the IRIX table (fallback link reset, GatherInfo with the GE-alive program sgi/mgras/ge11_probe.bin, MgrasInitHQ, MgrasInitDMA), then the raster back end incl. the CCR calibration [T, S]; boards the table does not fit or without the probe image get the driver's MgrasReset, whose link reset clears config bit 7 [T hw] (default off)");

static unsigned int train_stop;
module_param(train_stop, uint, 0444);
MODULE_PARM_DESC(train_stop, "With ge_reset=1: stop the bring-up right before step N (1 SyncREPPs, 2 SyncPPRDRAMs, 3 SetTiming, 4 CCR) and give up the probe, for bisecting (default 0: off)");

static bool ccr = true;
module_param(ccr, bool, 0444);
MODULE_PARM_DESC(ccr, "With ge_reset=1: run the MgrasInitCCR clock-phase calibration (default on)");

/* Xbow (widget 0) link registers of port x, IRIX sys/xtalk/xbow.h layout (ip30-xtalk.c uses 0x114) */
#define XBOW_PHYS		0x10000000	/* IP30_SWIN_BASE(0) */
#define XB_LINK_CTRL(x)		(0x10c + 0x40 * ((x) & 7))
#define XB_LINK_STATUS(x)	(0x114 + 0x40 * ((x) & 7))
#define XB_LINK_RESET(x)	(0x134 + 0x40 * ((x) & 7))
#define XB_LINK_ALIVE		BIT(31)

/* HEART registers of CPU 0's flow control (gfx_flow.o [S]) */
#define HEART_FC_MODE		0x40
#define HEART_FC0_ADDR		0x50
#define HEART_FC0_CREDIT	0x60
#define HEART_STATUS		0x80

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
 * xbow_reset_link, which MgrasReset's xwidget_reset reaches (IRIX 6.5.22
 * IP30 xbow.o 0x1e3c [S]): link control saved, 0 to the link reset
 * register, then every xbow_reset_delay (20 us) link status bit 31 for at
 * most 1 ms (HEART count calibrated); alive: link control written back.
 * IRIX goes on with a dead link; the caller here gives up instead [I].
 */
int impact_xbow_reset_link(struct impact_device *p)
{
	u32 port = (p->mmio_phys >> 24) & 0xf, ctrl, st;
	void __iomem *xb;
	ktime_t end;
	int ret = -EIO;

	xb = ioremap(XBOW_PHYS, 0x400);
	if (!xb)
		return -ENOMEM;
	ctrl = __raw_readl(xb + XB_LINK_CTRL(port));
	IMP_MT('Y', 4, XB_LINK_CTRL(port), ctrl);
	IMP_MT('X', 4, XB_LINK_RESET(port), 0);
	__raw_writel(0, xb + XB_LINK_RESET(port));
	end = ktime_add_us(ktime_get(), 1000);
	for (;;) {
		udelay(20);
		st = __raw_readl(xb + XB_LINK_STATUS(port));
		IMP_MT('Y', 4, XB_LINK_STATUS(port), st);
		if (st & XB_LINK_ALIVE) {
			IMP_MT('X', 4, XB_LINK_CTRL(port), ctrl);
			__raw_writel(ctrl, xb + XB_LINK_CTRL(port));
			ret = 0;
			break;
		}
		if (ktime_after(ktime_get(), end))
			break;
	}
	iounmap(xb);
	if (ret)
		drm_err(&p->drm, "board reset: Xbow link %u not alive after 1 ms\n", port);
	return ret;
}

/*
 * MgrasReset without switch info, as mgras_attach's mgrasInitBoard runs it
 * (mgras_init.o 0x1354..0x1378 [S]): link control saved, link reset = 1,
 * us_delay(1000), control back; no link status poll.
 */
int impact_xbow_reset_fallback(struct impact_device *p)
{
	u32 port = (p->mmio_phys >> 24) & 0xf, ctrl;
	void __iomem *xb;

	xb = ioremap(XBOW_PHYS, 0x400);
	if (!xb)
		return -ENOMEM;
	ctrl = __raw_readl(xb + XB_LINK_CTRL(port));
	IMP_MT('Y', 4, XB_LINK_CTRL(port), ctrl);
	IMP_MT('X', 4, XB_LINK_RESET(port), 1);
	__raw_writel(1, xb + XB_LINK_RESET(port));
	udelay(1000);
	IMP_MT('X', 4, XB_LINK_CTRL(port), ctrl);
	__raw_writel(ctrl, xb + XB_LINK_CTRL(port));
	iounmap(xb);
	return 0;
}

/*
 * MgrasReset (IP30 mgras_init.o 0x1248 [S], T accesses), the probe fallback
 * when the IRIX table does not apply: xwidget_reset's link reset (the
 * attach form, link reset = 1 without a poll, is the table's), widget
 * control = the saved word, MgrasInitDCBctrl, credit poll, clock register
 * 0x40000000, HQ config 0x108d, companion 0x765b900f.  hw_lock held.
 */
int impact_board_reset(struct impact_device *p)
{
	const struct impact_chip *c = p->chip;
	int ret;

	if (!c->xio)
		return -ENODEV;
	drm_info(&p->drm, "board reset: widget control 0x%08x\n", p->widget_ctrl);
	ret = impact_xbow_reset_link(p);
	if (ret)
		return ret;

	imp_wr32(p, IMP4_WIDGET_CTRL, p->widget_ctrl);
	impact_dcb_ctrl(p);
	p->hung = false;
	p->was_reset = true;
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
 * 0x1d = 0xfffc, display enable byte 1.  MgrasVerifyVC3SRAM's readback is skipped.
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
	/* MgrasLoadVC3SRAM: run lists {0, 0xffe0} at 0xd7c and 0x46be, the cursor image cleared [T] */
	impact_vc3_fill(p, 0xd7c, 0, 1, 0xffe0);
	impact_vc3_fill(p, 0x46be, 0, 1, 0xffe0);
	impact_vc3_fill(p, IMP_VC3_CURSOR_SRAM, 0, 127, 0);
	impact_vc3_write(p, 0x01, 0x400);
	impact_vc3_write(p, IMP_VC3_CURSOR_X, 0x280);
	impact_vc3_write(p, IMP_VC3_CURSOR_Y, 0x200);
	impact_vc3_write(p, IMP_VC3_CURSOR_CTL, 0xfffc);
	imp_wr8(p, IMP4_DISPEN, 1);
}

/*
 * MgrasInitXMAP [T, 106 accesses; S waits mgras_init.o 0x2c2c..0x3000]:
 * PP1 select 1, config B 0x48, DIB 0x1c = 0x653, 0x?f80 = 0x10214, config
 * | 0x400000, buffer selects 0, main modes of DID 0..31 = 8, overlay modes
 * of 32..39 = 0, then the config.  DCB credit waits as IRIX (L =
 * ((0x20100 & 0x1f) + 1) >> 1): L < 8, L < 3, L < 3, L == 0 before and
 * after every eight mode words, L < 7 before the final config.  A failed
 * wait ends the sequence.
 */
static void impact_init_xmap(struct impact_device *p, u32 cfg)
{
	const struct impact_chip *c = p->chip;
	u32 d;

	if (impact_dcb_wait(p, 8))
		return;
	imp_wr8(p, c->xmap + IMP_XMAP_PP1SELECT, 1);
	if (impact_dcb_wait(p, 3))
		return;
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 1);
	imp_wr8(p, c->xmap + IMP_XMAP_CONFIGB, 0x48);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0x1c);
	imp_wr32(p, c->xmap + IMP_XMAP_DIB, 0x653);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
	imp_wr32(p, c->xmap + IMP_XMAP_DIB + 0x80, 0x10214);
	if (impact_dcb_wait(p, 3))
		return;
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
	imp_wr32(p, c->xmap + IMP_XMAP_CONFIG, cfg | 0x400000);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
	imp_wr32(p, c->xmap + IMP_XMAP_BUF_SELECT, 0);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 4);
	imp_wr32(p, c->xmap + IMP_XMAP_BUF_SELECT, 0);
	if (impact_dcb_wait(p, 1))
		return;
	for (d = 0; d < 32; d++) {
		imp_wr8(p, c->xmap + IMP_XMAP_INDEX, d << 2);
		imp_wr32(p, c->xmap + IMP_XMAP_MAIN_MODE, 8);
		if (d % 8 == 7 && impact_dcb_wait(p, 1))
			return;
	}
	for (d = 0; d < 8; d++) {
		imp_wr8(p, c->xmap + IMP_XMAP_INDEX, d << 2);
		imp_wr32(p, c->xmap + IMP_XMAP_OVL_MODE, 0);
	}
	if (impact_dcb_wait(p, 1) || impact_dcb_wait(p, 7))
		return;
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

	if (cc->err)
		return;
	while ((imp_rd32(p, p->chip->fifostatus) & 0xff) >= 0x70) {
		if (ktime_after(ktime_get(), end)) {
			drm_err(&p->drm, "bring-up: CFIFO full (0x%x)\n", imp_rd32(p, p->chip->fifostatus));
			cc->err = -ETIMEDOUT;
			return;
		}
		cpu_relax();
	}
	impact_fifo_cmd(p, IMP_WRITERSS(reg, v));
}

/* CFIFO level 0 (0x20008 & 0xff), bounded at 100 ms */
static int impact_ccr_level0(struct impact_ccr *cc)
{
	struct impact_device *p = cc->p;
	ktime_t end = ktime_add_ms(ktime_get(), 100);

	while (imp_rd32(p, p->chip->fifostatus) & 0xff) {
		if (ktime_after(ktime_get(), end)) {
			drm_err(&p->drm, "bring-up: CFIFO not empty (0x%x)\n",
				imp_rd32(p, p->chip->fifostatus));
			return -ETIMEDOUT;
		}
		cpu_relax();
	}
	return 0;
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

	impact_mtrace_quiet(true);
	for (i = 0; i < n; i++)
		samples[i] = impact_ccr_phase_two(cc, impact_ccr_phase_one(cc));
	impact_mtrace_quiet(false);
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
				cc.err = impact_dcb_wait(p, 1) ?: impact_ccr_level0(&cc);
				if (cc.err)
					break;
				if (!re && !half && !k)
					impact_trace(p, "CCR: first 0x2c574 read", false);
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

/* 0x15c/0x15d pair through the FIFO */
static void impact_cc_pair(struct impact_ccr *cc, u32 sel, u32 v)
{
	impact_ccr_put(cc, RSS_CC_SELECT, sel);
	impact_ccr_put(cc, RSS_CC_DATA, v);
}

/*
 * MgrasSyncREPP(B, numRSS, r, pp) (IP30 mgras_init.o 0x3598, 3D §3.3.2.1
 * [S code]): PP1 select ((r << 1) | pp) << 1, XMAP config, 0x?f80 = 0x50214,
 * idx 0x1c = 0x653, RSS 0x112 = 4, 0x15c = 0x40000000 / 0x50000000, 0x15d =
 * 0x74140; then until the 2-of-3 vote of the XMAP index-7 readback (DCB 0x61038
 * = 0x1010 around it) is 1: 0x?f80 = 0x70214, 5 ms, 0x50214.  IRIX loops
 * without bound; here 400 pulses.  Then 0x15d = 0x54140, 0x?f80 = 0x10214,
 * PP1 select 1.
 */
static int impact_sync_repp(struct impact_ccr *cc, u32 cfg, u32 r, u32 pp)
{
	struct impact_device *p = cc->p;
	const struct impact_chip *c = p->chip;
	u32 sel = pp ? 0x50000000 : 0x40000000, v, a, b, n;

	impact_dcb_wait(p, 5);
	imp_wr8(p, c->xmap + IMP_XMAP_PP1SELECT, ((r << 1) | pp) << 1);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 1);
	imp_wr8(p, c->xmap + IMP_XMAP_CONFIGB, 8);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
	imp_wr32(p, c->xmap + IMP_XMAP_CONFIG, cfg);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
	imp_wr32(p, c->xmap + IMP_XMAP_DIB + 0x80, 0x50214);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0x1c);
	imp_wr32(p, c->xmap + IMP_XMAP_DIB + 0x80, 0x653);
	impact_ccr_put(cc, RSS_CONFIG, 4);
	impact_cc_pair(cc, sel, 0x74140);
	if (cc->err)
		return cc->err;
	for (n = 0; n < 400; n++) {
		impact_dcb_wait(p, 7);
		imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 1);
		imp_wr8(p, c->xmap + IMP_XMAP_CONFIGB, 0);
		imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 7);
		imp_wr32(p, 0x061038, 0x1010);
		if (!n)
			impact_trace(p, "SyncREPP: first XMAP index-7 read", false);
		v = imp_rd32(p, c->xmap + IMP_XMAP_DIB + 0x80);
		imp_wr32(p, 0x061038, 0x318c);
		imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 1);
		imp_wr8(p, c->xmap + IMP_XMAP_CONFIGB, 8);
		imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
		imp_wr32(p, c->xmap + IMP_XMAP_CONFIG, cfg);
		a = v & 0xf;
		b = (v >> 8) & 0xf;
		if ((a == b ? a : (v >> 16) & 0xf) == 1)
			break;
		impact_dcb_wait(p, 8);
		imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
		imp_wr32(p, c->xmap + IMP_XMAP_DIB + 0x80, 0x70214);
		usleep_range(5000, 5100);
		imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
		imp_wr32(p, c->xmap + IMP_XMAP_DIB + 0x80, 0x50214);
	}
	if (n == 400) {
		drm_err(&p->drm, "SyncREPP RSS %u PP %u: no sync after 400 pulses (index 7 = 0x%x)\n",
			r, pp, v);
		return -ETIMEDOUT;
	}
	impact_cc_pair(cc, sel, 0x54140);
	impact_dcb_wait(p, 8);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
	imp_wr32(p, c->xmap + IMP_XMAP_DIB + 0x80, 0x10214);
	imp_wr8(p, c->xmap + IMP_XMAP_PP1SELECT, 1);
	drm_dbg_driver(&p->drm, "SyncREPP RSS %u PP %u: %u pulses\n", r, pp, n);
	return cc->err;
}

static int impact_sync_repps(struct impact_device *p, u32 cfg)
{
	struct impact_ccr cc = { .p = p };
	u32 r, pp;
	int ret = 0;

	for (r = 0; r < p->num_rss && !ret; r++)
		for (pp = 0; pp < 2 && !ret; pp++)
			ret = impact_sync_repp(&cc, cfg, r, pp);
	return ret;
}

/*
 * MgrasSyncPPRDRAMs (IP30 mgras_init.o 0x3d58 [S entry], the emulator pass
 * with readback 0 [T, M loop counts]; the readback-dependent repeats are not
 * decoded): CFIFO level 0, status bit 1 (IRIX unbounded, here 3 s), the RSS
 * set-up words, XMAP DIB 0x1c = 0x653, the 0x28000000 / 0x23000008 /
 * 0x23000004 select pairs with IRIX's delays, 64 x {0x2300000c, 0x4000c0c2}
 * with 1 ms, then per RSS and half the per-PP 0x2c574 reads and 0x04120c08,
 * and the eight 0x27000000 + n * 0x800 reads.
 */
static int impact_sync_pprdrams(struct impact_device *p)
{
	static const u32 setup[][2] = {
		{ RSS_CONFIG, 4 }, { RSS_CC_SELECT, 0x28000000 }, { RSS_CC_DATA, 0x244 },
		{ 0x160, 0 }, { RSS_PP1FILLMODE, 0x6300 }, { 0x17b, 0 }, { 0x16f, 0 },
		{ RSS_DRBPOINTERS, 0 }, { RSS_DRBSIZE, 0x31e },
	};
	struct impact_ccr cc = { .p = p };
	const struct impact_chip *c = p->chip;
	u32 i, r, half, k, n;
	ktime_t end;

	cc.err = impact_ccr_level0(&cc);
	end = ktime_add_ms(ktime_get(), 3000);
	while (!cc.err && !(imp_rd32(p, c->status) & 2)) {
		if (ktime_after(ktime_get(), end)) {
			drm_err(&p->drm, "SyncPPRDRAMs: RSS idle (status bit 1) not set, status 0x%x\n",
				imp_rd32(p, c->status));
			return -ETIMEDOUT;
		}
		cpu_relax();
	}
	for (i = 0; i < ARRAY_SIZE(setup); i++)
		impact_ccr_put(&cc, setup[i][0], setup[i][1]);
	impact_dcb_wait(p, 8);
	imp_wr8(p, c->xmap + IMP_XMAP_PP1SELECT, 1);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0x1c);
	imp_wr32(p, c->xmap + IMP_XMAP_DIB, 0x653);
	cc.err = cc.err ?: impact_ccr_level0(&cc);
	udelay(200);
	udelay(3);
	impact_cc_pair(&cc, 0x28000000, 0x344);
	impact_cc_pair(&cc, 0x28000000, 0x244);
	impact_cc_pair(&cc, 0x28000000, 0x80244);
	cc.err = cc.err ?: impact_ccr_level0(&cc);
	udelay(288);
	impact_cc_pair(&cc, 0x28000000, 0x244);
	impact_cc_pair(&cc, 0x28000000, 0x40244);
	cc.err = cc.err ?: impact_ccr_level0(&cc);
	udelay(66);
	udelay(3);
	impact_cc_pair(&cc, 0x28000000, 0x40344);
	impact_cc_pair(&cc, 0x28000000, 0x40244);
	impact_cc_pair(&cc, 0x23000008, 0x800);
	impact_cc_pair(&cc, 0x28000000, 0x344);
	impact_cc_pair(&cc, 0x28000000, 0x244);
	impact_cc_pair(&cc, 0x23000008, 0x08183828);
	impact_cc_pair(&cc, 0x28000000, 0x344);
	impact_cc_pair(&cc, 0x28000000, 0x244);
	impact_cc_pair(&cc, 0x23000004, 0);
	impact_cc_pair(&cc, 0x28000000, 0x344);
	impact_cc_pair(&cc, 0x28000000, 0x244);
	cc.err = cc.err ?: impact_ccr_level0(&cc);
	for (n = 0; n < 64 && !cc.err; n++) {
		impact_cc_pair(&cc, 0x2300000c, 0x4000c0c2);
		udelay(1000);
	}
	cc.err = cc.err ?: impact_ccr_level0(&cc);
	for (r = 0; r < p->num_rss && !cc.err; r++) {
		impact_ccr_put(&cc, RSS_CONFIG, r);
		for (half = 0; half < 2 && !cc.err; half++) {
			impact_dcb_wait(p, 8);
			imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 4);
			imp_rd32(p, c->xmap + IMP_XMAP_CONFIG);
			for (k = 0; k < 3 && !cc.err; k++) {
				impact_cc_pair(&cc, half << 28 | 0x08000000, 0x344);
				impact_cc_pair(&cc, half << 28 | 0x08000000, 0x244);
				impact_ccr_put(&cc, RSS_CC_SELECT, half << 28 | k << 24 | 0x24);
				if (cc.err)
					break;
				if (!r && !half && !k)
					impact_trace(p, "SyncPPRDRAMs: first 0x2c574 read", false);
				imp_rd32(p, IMP4_RSS_15D);
				impact_ccr_put(&cc, RSS_CC_SELECT, half << 28 | k << 24);
				if (cc.err)
					break;
				imp_rd32(p, IMP4_RSS_15D);
				impact_cc_pair(&cc, half << 28 | k << 24 | 0x18, 0x04120c08);
			}
		}
	}
	impact_ccr_put(&cc, RSS_CONFIG, 4);
	impact_cc_pair(&cc, 0x28000000, 0x30244);
	for (n = 0; n < 8 && !cc.err; n++) {
		impact_ccr_put(&cc, RSS_CC_SELECT, 0x27000000 + n * 0x800);
		if (!cc.err)
			imp_rd32(p, IMP4_RSS_15D);
	}
	return cc.err;
}

/*
 * MgrasGatherInfo after the reset, the parts that touch the board before the
 * training [T accesses]: DCBctrl, widget ID, HQ config 0x108d / companion,
 * credit poll, the probe bytes, mgrasConfigureXMAP, XMAP config read, RSS
 * 0x15e = 0 and the RE4 revision read 0x2c578.  The MCO probe and the GE
 * diagnostic (ge_probe=1 on the GE path) are not run here.
 */
void impact_gather_info(struct impact_device *p)
{
	const struct impact_chip *c = p->chip;
	struct impact_ccr cc = { .p = p };
	u32 cfg = 0x8073f | ((p->num_rss - 1) & 3) << 20, re;

	impact_dcb_ctrl(p);
	imp_rd32(p, 0);
	imp_wr32(p, c->hq_cfg0, 0x108d);
	imp_wr32(p, c->hq_cfg1, IMP_HQ_CFG1_RUN);
	impact_dcb_wait(p, 8);
	imp_rd32(p, c->vc3 + 0x488);
	imp_rd32(p, c->vc3 + 0x408);
	imp_rd8(p, c->monitor_id);
	imp_rd8(p, c->monitor_id + 0x400);
	impact_xmap_configure(p, cfg);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 4);
	imp_rd32(p, c->xmap + IMP_XMAP_CONFIG);
	impact_ccr_put(&cc, 0x15e, 0);
	impact_trace(p, "GatherInfo: RE revision read 0x2c578", false);
	re = imp_rd32(p, c->rss + RSS_RESTATUS);
	drm_info(&p->drm, "bring-up: RE status/revision word 0x%08x\n", re);
}

/* train_stop=N: give up right before step N */
static int impact_train_stop(struct impact_device *p, u32 step, const char *what)
{
	if (train_stop != step)
		return 0;
	drm_info(&p->drm, "train_stop=%u: stopping before %s\n", step, what);
	return -ECANCELED;
}

/*
 * After a reset, IRIX's order (3D §3.3.2.1 [S order, T accesses]): with
 * board (mgrasInitBoard at probe) MgrasGatherInfo, MgrasInitHQ(0) with
 * InitDMA and DCBctrl first, unless the IRIX table ran them (board_irix);
 * without (MgrasStart's tail) only MgrasInitRasterBackend: MgrasInitDac,
 * MgrasSyncREPPs, MgrasSyncPPRDRAMs, the boot MgrasSetTiming, MgrasInitVC3,
 * MgrasInitXMAP, MgrasInitCCR, MgrasInitRSS, MgrasInitCMAP,
 * MgrasBlankScreen(0).  No status bit 0 wait anywhere (IRIX has none in
 * board init).  A failed step returns its error.  hw_lock held.
 */
int impact_raster_init(struct impact_device *p, bool board)
{
	const struct impact_chip *c = p->chip;
	u32 cfg = 0x8073f | ((p->num_rss - 1) & 3) << 20;
	int ret;

	/* the IRIX table already ran mgrasInitBoard up to MgrasInitDac */
	if (board && !p->board_irix) {
		impact_gather_info(p);
		impact_hq_init(p, 0);
		impact_dma_reset_irix(p);
		impact_dcb_ctrl(p);
	}
	impact_trace(p, "bring-up: InitDac", false);
	impact_init_dac(p);
	ret = impact_train_stop(p, 1, "SyncREPPs");
	if (ret)
		return ret;
	impact_trace(p, "bring-up: SyncREPPs", false);
	ret = impact_sync_repps(p, cfg) ?: impact_train_stop(p, 2, "SyncPPRDRAMs");
	if (ret)
		return ret;
	impact_trace(p, "bring-up: SyncPPRDRAMs", false);
	ret = impact_sync_pprdrams(p) ?: impact_train_stop(p, 3, "SetTiming");
	if (ret)
		return ret;
	impact_trace(p, "bring-up: SetTiming", false);
	ret = impact_mode_boot_timing(p);
	if (ret) {
		drm_err(&p->drm, "raster init: boot timing %d, stopping before InitCCR\n", ret);
		return ret;
	}
	impact_trace(p, "bring-up: InitVC3, InitXMAP", false);
	impact_init_vc3(p);
	impact_init_xmap(p, cfg);
	ret = impact_train_stop(p, 4, "InitCCR");
	if (ret)
		return ret;
	if (ccr) {
		impact_trace(p, "bring-up: InitCCR", false);
		ret = impact_init_ccr(p);
		if (ret)
			return ret;
	}
	impact_trace(p, "bring-up: InitRSS, CMAP, unblank", false);
	ret = impact_init_rss_send(p);
	impact_dcb_wait(p, 8);
	imp_wr8(p, IMP4_DISPEN, 1);
	impact_dcb_wait(p, 8);
	imp_wr8(p, c->dac_index, 4);
	imp_wr8(p, c->dac_data, 0xff);
	imp_wr8(p, IMP4_DISPEN, 3);
	p->blanked = false;
	p->cursor_ctl = 0xfffc;
	return ret;
}

#ifdef CONFIG_SGI_IP30
/*
 * HEART flow control of the board's user port as IRIX's gfx_flow.o, per
 * CPU [S]: GFX_INITIALIZE's set-up and MgrasStart's attach run from the
 * IRIX table; impact_fc_attach / impact_fc_detach for the writer's CPU
 * (impact_flow_own, the context switch).  The IMR bits of the flow-control
 * interrupts stay Linux's: FIFO levels are polled instead.
 */
u64 impact_heart_rd(u32 off)
{
	u64 v = heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + off));

	IMP_MT('G', 8, off, v);
	return v;
}

void impact_heart_wr(u32 off, u64 v)
{
	IMP_MT('H', 8, off, v);
	heart_write(v, (u64 __iomem *)(HEART_XKPHYS_BASE + off));
}

/* FC0 address: gfx_flow_alloc's 0x00880f00 << 32 | the widget's user port +0x020400 */
u64 impact_fc_addr(struct impact_device *p)
{
	return 0x00880f0000000000ull | (u32)(p->mmio_phys + 0x020400);
}

/*
 * gfx_flow_attach_me for cpu (gfx_flow.o 0x53c [S]): FC[cpu] address, the
 * saved credit count, mode pipe field 10 + 2 cpu = cpu and enable 8 + cpu.
 * heart_flow_control_enable's IMR bit is Linux's: FIFO levels are polled.
 */
void impact_fc_attach(struct impact_device *p, int cpu)
{
	u64 m;

	impact_heart_wr(HEART_FC0_ADDR + 8 * cpu, impact_fc_addr(p));
	impact_heart_wr(HEART_FC0_CREDIT + 8 * cpu, p->fc_credit);
	m = impact_heart_rd(HEART_FC_MODE) & ~(3ull << (10 + 2 * cpu));
	impact_heart_wr(HEART_FC_MODE, m | (u64)cpu << (10 + 2 * cpu) | BIT_ULL(8 + cpu));
	p->fc_cpu = cpu;
	p->fc_on = true;
}

static bool fc_check;
module_param(fc_check, bool, 0644);
MODULE_PARM_DESC(fc_check, "Diagnostic: when the board went idle, report HEART credits of the attached CPU that differ from 0x80 - CFIFO level, with the user port stores since (default off)");

/*
 * fc_check: HEART reads only; an idle board has returned the credits of all
 * stores, so credits + level should be 0x80 [I: HEART's per-store count]
 */
void impact_fc_check(struct impact_device *p)
{
	u32 credit, lvl;

	if (!fc_check || !p->fc_on)
		return;
	credit = (u32)impact_heart_rd(HEART_FC0_CREDIT + 8 * p->fc_cpu);
	lvl = imp_rd32_untraced(p, p->chip->fifostatus) & 0xff;
	if (credit + lvl != 0x80 || credit < 0x20)
		pr_emerg("impact-drm: fc_check cpu %d: HEART credits %u, CFIFO level %u (%d off) after %u 32-bit and %u 64-bit stores, %u kernel port\n",
			 p->fc_cpu, credit, lvl, (int)(credit + lvl) - 0x80, p->fc_st32, p->fc_st64, p->fc_kp);
	p->fc_st32 = p->fc_st64 = p->fc_kp = 0;
}

static bool flow_resync;
module_param(flow_resync, bool, 0644);
MODULE_PARM_DESC(flow_resync, "When the board went idle with HEART credits other than 0x80, reset them with MgrasCtxsw's traced flow hand-over (credits 0x80 - CFIFO level) (default off)");

/* the idle fence poll, hw_lock held: MgrasCtxsw's count reset at an idle board [T hw sequence, I site] */
void impact_fc_resync(struct impact_device *p)
{
	u32 credit;

	if (!flow_resync || !p->fc_on || p->hung || p->board_dead)
		return;
	preempt_disable();
	impact_flow_own(p);
	credit = (u32)impact_heart_rd(HEART_FC0_CREDIT + 8 * p->fc_cpu);
	if (credit != 0x80 && !(imp_rd32_untraced(p, p->chip->fifostatus) & 0xff)) {
		impact_flow_handover(p, p->fc_cpu);
		dev_info_ratelimited(p->dev, "flow_resync cpu %d: HEART credits %u -> %u\n",
				     p->fc_cpu, credit, p->fc_credit);
	}
	preempt_enable();
}

/*
 * xio_timeout: HEART's XIO request timeout as IRIX heart_startup sets it
 * (40000; 128 with kdebug) [S, heart.o 0x5dc..0x608 / 0x7bc..0x7c0]; Linux
 * leaves the PROM's value.  A PIO read the widget does not answer then ends
 * in a bus error (HEART returns an error response) instead of a stalled
 * CPU.  xio_errmask adds heart_mlreset's widget error set-up [S, heart.o
 * 0x4c8..0x568]: error mask 0, error type cleared (read, written back),
 * error command word 0, error mask 0x3ff62c07 (PIO write timeout, LLP and
 * crossbar errors; PIO read timeout is not in IRIX's mask): HEART's error
 * interrupt then reports them (Linux: "HEART ATTACK", panic).
 */
static bool xio_timeout;
module_param(xio_timeout, bool, 0444);
MODULE_PARM_DESC(xio_timeout, "HEART XIO request timeout 40000 as IRIX heart_startup, so an unanswered PIO read is a bus error, not a stalled CPU; bus errors report the driver's last board access (default off)");
static bool xio_errmask;
module_param(xio_errmask, bool, 0444);
MODULE_PARM_DESC(xio_errmask, "With xio_timeout: HEART widget error mask 0x3ff62c07 as IRIX heart_mlreset (PIO write timeouts, LLP and crossbar errors raise HEART's error interrupt) (default off)");

#define HEART_WID_BASE		(IO_BASE | 0x18000000UL)
#define HEART_WID_ERR_CMDWORD	0x44
#define HEART_WID_REQ_TIMEOUT	0x2c
#define HEART_WID_ERR_TYPE	0x60
#define HEART_WID_ERR_MASK	0x68

static void __iomem *impact_heart_wid(u32 off)
{
	return (void __iomem *)(HEART_WID_BASE + off);
}

static int impact_xio_be(struct pt_regs *regs, int is_fixup)
{
	unsigned int i;

	pr_emerg("impact-drm: bus error at epc %pS, HEART widget error type %llx\n",
		 (void *)regs->cp0_epc, heart_read(impact_heart_wid(HEART_WID_ERR_TYPE)));
	for (i = 0; i < IMPACT_BC_CPUS && i < nr_cpu_ids; i++)
		pr_emerg("impact-drm: cpu %u last board access %c%u 0x%06x in %s\n", i,
			 impact_bc[i].op ? impact_bc[i].op : '-', 8 * impact_bc[i].size,
			 impact_bc[i].off, impact_bc[i].where ? impact_bc[i].where : "no driver entry");
	return is_fixup ? MIPS_BE_FIXUP : MIPS_BE_FATAL;
}

/* the bus error report goes with the device (probe failure, unbind) */
static void impact_xio_release(void *data)
{
	struct impact_device *p = data;

	if (p->xio_be)
		mips_set_be_handler(NULL);
	p->xio_be = false;
}

void impact_xio_setup(struct impact_device *p)
{
	u64 et;

	if (!p->chip->xio)
		return;
	/* the PROM's value: a 32-bit read as IRIX giobr_attach does [S] */
	dev_info(p->dev, "HEART XIO request timeout %u (PROM)\n",
		 __raw_readl(impact_heart_wid(HEART_WID_REQ_TIMEOUT)));
	/* error latches before any board work: a later lock-up report compares against these */
	dev_info(p->dev, "HEART at load: memerr %llx/%llx berr %llx/%llx cause %llx\n",
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + 0x98)),
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + 0xa0)),
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + 0x88)),
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + 0x90)),
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + 0x10040)));
	if (!xio_timeout)
		return;
	if (xio_errmask) {
		heart_write(0, impact_heart_wid(HEART_WID_ERR_MASK));
		et = heart_read(impact_heart_wid(HEART_WID_ERR_TYPE));
		heart_write(et, impact_heart_wid(HEART_WID_ERR_TYPE));
		__raw_writel(0, impact_heart_wid(HEART_WID_ERR_CMDWORD));
		heart_write(0x3ff62c07, impact_heart_wid(HEART_WID_ERR_MASK));
		dev_info(p->dev, "HEART widget error type %llx cleared, error mask 0x3ff62c07\n", et);
	}
	__raw_writel(40000, impact_heart_wid(HEART_WID_REQ_TIMEOUT));
	dev_info(p->dev, "HEART XIO request timeout 40000 (IRIX heart_startup)\n");
	if (devm_add_action_or_reset(p->dev, impact_xio_release, p))
		return;
	mips_set_be_handler(impact_xio_be);
	p->xio_be = true;
}

/* the lock-up watch: HEART's widget error type (read by IRIX heart_mlreset) */
u64 impact_xio_err_type(struct impact_device *p)
{
	return p->xio_be ? heart_read(impact_heart_wid(HEART_WID_ERR_TYPE)) : 0;
}

/*
 * Lock-up report: HEART status bits 12 + pipe = credits out (polled by
 * mgras_hq4_hiwater_intr [S]) and both CPUs' credit counts; HEART reads only
 */
void impact_fc_report(struct impact_device *p)
{
	u64 st;

	if (!p->chip->xio)
		return;
	st = heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + HEART_STATUS));
	pr_emerg("impact-drm: watch: HEART status %llx (credits out cpu0 %d cpu1 %d), FC mode %llx, credits %llu / %llu, flow %s cpu %d\n",
		 st, !!(st & BIT_ULL(12)), !!(st & BIT_ULL(13)),
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + HEART_FC_MODE)),
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + HEART_FC0_CREDIT)),
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + HEART_FC0_CREDIT + 8)),
		 p->fc_on ? "on" : "off", p->fc_cpu);
	/* HEART-local reads: pending and masked interrupts, cause and error latches */
	pr_emerg("impact-drm: watch: HEART isr %llx imr0 %llx imr1 %llx cause %llx berr %llx/%llx memerr %llx/%llx piur %llx\n",
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + 0x10030)),
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + 0x10000)),
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + 0x10008)),
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + 0x10040)),
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + 0x88)),
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + 0x90)),
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + 0x98)),
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + 0xa0)),
		 heart_read((u64 __iomem *)(HEART_XKPHYS_BASE + 0xa8)));
}

/* gfx_flow_detach_me (0x620 [S]): pipe field 3, enable off, the credit count kept */
void impact_fc_detach(struct impact_device *p)
{
	int cpu = p->fc_cpu;

	if (!p->fc_on)
		return;
	impact_heart_wr(HEART_FC_MODE, (impact_heart_rd(HEART_FC_MODE) | 3ull << (10 + 2 * cpu)) &
		       ~BIT_ULL(8 + cpu));
	p->fc_credit = (u32)impact_heart_rd(HEART_FC0_CREDIT + 8 * cpu);
	p->fc_on = false;
}
#else
void impact_fc_resync(struct impact_device *p)
{
}

void impact_xio_setup(struct impact_device *p)
{
}

u64 impact_xio_err_type(struct impact_device *p)
{
	return 0;
}

void impact_fc_report(struct impact_device *p)
{
}

u64 impact_heart_rd(u32 off)
{
	return 0;
}

void impact_heart_wr(u32 off, u64 v)
{
}

u64 impact_fc_addr(struct impact_device *p)
{
	return 0;
}

void impact_fc_attach(struct impact_device *p, int cpu)
{
}

void impact_fc_detach(struct impact_device *p)
{
}

void impact_fc_check(struct impact_device *p)
{
}
#endif
