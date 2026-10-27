// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Voodoo2 (CVG) chip setup of the tdfx driver: chip and memory
 * initialization, memory sizing, video modes, the command FIFO in frame
 * buffer memory and linear frame buffer reads.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The initialization order, register values, memory sizing and command
 * FIFO setup follow Glide2x cvg/init (sst1InitRegisters, sst1InitResetTmus,
 * sst1InitFillDeviceInfo, sst1InitVideoBuffers, sst1InitCmdFifoDirect);
 * DAC detection and PLL programming follow linux sstfb.
 */

#include <linux/delay.h>
#include <linux/pci.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "tdfx_drv.h"

/* PCI configuration of the CVG */
#define CVG_CFG_INIT_ENABLE	0x40
#	define CVG_INIT_WR_EN		(1 << 0)
#	define CVG_INIT_FIFOWR_EN	(1 << 1)
#	define CVG_INIT_REMAP		(1 << 2)	/* fbiInit2/3 read the DAC */
#define CVG_CFG_BUS_SNOOP0	0x44
#define CVG_CFG_BUS_SNOOP1	0x48
#define CVG_CFG_VCLK_ENABLE	0xc0
#define CVG_CFG_VCLK_DISABLE	0xe0

/* Glide sst1init.h defaults */
#define CVG_FBIINIT0_DEFAULT	(0x410 | CVG_I0_TEX_MEMFIFO | CVG_I0_LFB_MEMFIFO)
#define CVG_FBIINIT1_DEFAULT	0x00201102
#define CVG_FBIINIT2_DEFAULT	0x80000040
#define CVG_FBIINIT3_DEFAULT	(0x001e4000 | CVG_I3_TEXMAP_DISABLE)
#define CVG_FBIINIT4_DEFAULT	0x00000001
#define CVG_FBIINIT5_DEFAULT	(CVG_I5_HVRETRACE_SYNC | CVG_I5_GAMMA_16BPP | \
				 CVG_I5_GPIO_1_SEL)
#define CVG_FBIINIT7_DEFAULT	(CVG_I7_TEXBURST | CVG_I7_TMU_CHROMA)
#define CVG_TREXINIT0_DEFAULT	((1 << 0) | (0x020 << 1) | (1 << 10) | (1 << 12) | \
				 (1 << 14))
#define CVG_TREXINIT1_DEFAULT	((0x8 << 2) | (0x8 << 7) | (0xf << 12))
#define CVG_T1_SEND_CONFIG	(1 << 18)
#define CVG_T1_RESET_FIFO	(1 << 19)
#define CVG_T1_RESET_GRX	(1 << 20)
#define CVG_T1_TF_CLKDEL_SHIFT	12
#define CVG_T1_TF_CLKDEL	(0xf << 12)
#define CVG_T1_CONFIG_SEL_SHIFT	23

/* Rendering for the memory and TMU sensing (Glide info.c) */
#define CVG_VERTEXAX		0x008
#define CVG_VERTEXAY		0x00c
#define CVG_VERTEXBX		0x010
#define CVG_VERTEXBY		0x014
#define CVG_VERTEXCX		0x018
#define CVG_VERTEXCY		0x01c
#define CVG_STARTS		0x034
#define CVG_STARTT		0x038
#define CVG_STARTW		0x03c
#define CVG_DSDX		0x054
#define CVG_DTDX		0x058
#define CVG_DWDX		0x05c
#define CVG_DSDY		0x074
#define CVG_DTDY		0x078
#define CVG_DWDY		0x07c
#define CVG_TRIANGLECMD		0x080
#define CVG_CP_RGBSEL_TMU	1
#define CVG_CP_RGBSEL_C1	2
#define CVG_CP_TEXTUREMAP	(1 << 27)
#define CVG_FBZ_RGBWR		(1 << 9)
#define CVG_FBZ_ZAWR		(1 << 10)
#define CVG_TM_RGB565		(10 << 8)
#define CVG_TM_AI88		(13 << 8)
#define CVG_TM_REPLACE		((1 << 12) | (1 << 18) | (1 << 21) | (1 << 27))
#define CVG_XY_ONE		(1 << 4)
#define CVG_ST_ONE		(1 << 18)

/* DAC registers (sstfb) */
#define DACREG_WMA		0x0
#define DACREG_RMR		0x2
#define DACREG_ADDR_I		DACREG_WMA
#define DACREG_DATA_I		DACREG_RMR
#define DACREG_CR0_I		0x01
#	define DACREG_CR0_EN_INDEXED	(1 << 0)
#	define DACREG_CR0_8BIT		(1 << 1)
#	define DACREG_CR0_PWDOWN	(1 << 3)
#	define DACREG_CR0_16BPP		0x30
#define DACREG_CC_I		0x06
#	define DACREG_CC_CLKA		(1 << 7)
#	define DACREG_CC_CLKA_C		(2 << 4)
#	define DACREG_CC_CLKB		(1 << 3)
#	define DACREG_CC_CLKB_D		3
#define DACREG_AC0_I		0x48
#define DACREG_AC1_I		0x49
#define DACREG_BD0_I		0x6c
#define DACREG_BD1_I		0x6d
#define DACREG_MIR_TI		0x97
#define DACREG_DIR_TI		0x09
#define DACREG_MIR_ATT		0x84
#define DACREG_DIR_ATT		0x09
#define DACREG_ICS_PLLWMA	0x04
#define DACREG_ICS_PLLDATA	0x05
#define DACREG_ICS_CMD		0x06
#	define DACREG_ICS_CMD_16BPP	0x50
#define DACREG_ICS_PLLRMA	0x07
#define DACREG_ICS_PLL_CLK0_1_INI 0x55
#define DACREG_ICS_PLL_CLK0_7_INI 0x71
#define DACREG_ICS_PLL_CLK1_B_INI 0x79
#define DACREG_ICS_PLL_CTRL	0x0e
#	define DACREG_ICS_CLK0		(1 << 5)
#define DAC_FREF		14318	/* kHz */
#define VCO_MAX			260000

enum { TDFX_CVG_DAC_NONE, TDFX_CVG_DAC_ICS, TDFX_CVG_DAC_ATT, TDFX_CVG_DAC_TI };
enum { CVG_CLK_VIDEO, CVG_CLK_GFX };

#define CVG_IDLE_LOOPS		10000000
#define CVG_RING_RESERVE	CVG_FIFO_MAX	/* top of frame buffer memory */

static void cvg_cfg_wr(struct tdfx_device *tdev, int off, u32 val)
{
	pci_write_config_dword(to_pci_dev(tdev->drm.dev), off, val);
}

static u32 cvg_cfg_rd(struct tdfx_device *tdev, int off)
{
	u32 val = 0;

	pci_read_config_dword(to_pci_dev(tdev->drm.dev), off, &val);
	return val;
}

static void cvg_stall(struct tdfx_device *tdev, unsigned int n)
{
	while (n--)
		TDFX_READ(CVG_STATUS);
}

/* Glide sst1InitIdleFBINoNOP: FBI not busy six times in a row */
static int cvg_idle_fbi(struct tdfx_device *tdev)
{
	unsigned int cnt = 0, loops = 0;

	while (cnt <= 5) {
		if (++loops > CVG_IDLE_LOOPS)
			return -EBUSY;
		cnt = (TDFX_READ(CVG_STATUS) & CVG_ST_FBI_BUSY) ? 0 : cnt + 1;
	}
	return 0;
}

/* Glide sst1InitIdle: a NOP, then the whole chip idle three times in a row;
 * the NOP write only works without the command FIFO
 */
static int cvg_idle(struct tdfx_device *tdev, bool nop)
{
	unsigned int cnt = 0, loops = 0;

	if (nop)
		TDFX_WRITE(CVG_NOPCMD, 0);
	while (cnt < 3) {
		if (++loops > CVG_IDLE_LOOPS)
			return -EBUSY;
		cnt = (TDFX_READ(CVG_STATUS) & CVG_ST_BUSY) ? 0 : cnt + 1;
	}
	return 0;
}

bool tdfx_cvg_idle(struct tdfx_device *tdev)
{
	int i;

	/* The depth counts pending words of our installed FIFO only */
	if (tdev->fifo_installed && (TDFX_READ(CVG_FIFO_DEPTH) & 0xffff))
		return false;
	for (i = 0; i < 3; i++)
		if (TDFX_READ(CVG_STATUS) & CVG_ST_BUSY)
			return false;
	return true;
}

/* ================================================================
 * DAC (sstfb)
 */

static u8 cvg_dac_rd(struct tdfx_device *tdev, u8 reg)
{
	TDFX_WRITE(CVG_DACDATA, ((u32)(reg & 7) << 8) | CVG_DAC_RD);
	cvg_idle_fbi(tdev);
	return TDFX_READ(CVG_DACREAD) & 0xff;
}

static void cvg_dac_wr(struct tdfx_device *tdev, u8 reg, u8 val)
{
	TDFX_WRITE(CVG_DACDATA, ((u32)(reg & 7) << 8) | val);
	cvg_idle_fbi(tdev);
}

static u8 cvg_dac_i_rd(struct tdfx_device *tdev, u8 reg)
{
	cvg_dac_wr(tdev, DACREG_ADDR_I, reg);
	return cvg_dac_rd(tdev, DACREG_DATA_I);
}

static void cvg_dac_i_wr(struct tdfx_device *tdev, u8 reg, u8 val)
{
	cvg_dac_wr(tdev, DACREG_ADDR_I, reg);
	cvg_dac_wr(tdev, DACREG_DATA_I, val);
}

/* Backdoor to CR0: four reads of the pixel mask register, the fifth is CR0 */
static u8 cvg_dac_backdoor(struct tdfx_device *tdev)
{
	int i;

	cvg_dac_wr(tdev, DACREG_WMA, 0);
	for (i = 0; i < 4; i++)
		cvg_dac_rd(tdev, DACREG_RMR);
	return cvg_dac_rd(tdev, DACREG_RMR);
}

static bool cvg_detect_att_ti(struct tdfx_device *tdev, u8 mir_want, u8 dir_want)
{
	int i, mir, dir;

	for (i = 0; i < 3; i++) {
		cvg_dac_backdoor(tdev);
		mir = cvg_dac_rd(tdev, DACREG_RMR);
		dir = cvg_dac_rd(tdev, DACREG_RMR);
		if (mir == mir_want && dir == dir_want)
			return true;
	}
	return false;
}

/* The power on M values of the ICS5342 PLL frequencies f1, f7 and fB */
static bool cvg_detect_ics(struct tdfx_device *tdev)
{
	static const u8 regs[3] = { 0x1, 0x7, 0xb };
	static const u8 init[3] = { DACREG_ICS_PLL_CLK0_1_INI, DACREG_ICS_PLL_CLK0_7_INI,
				    DACREG_ICS_PLL_CLK1_B_INI };
	int i, j;

	for (i = 0; i < 5; i++) {
		for (j = 0; j < 3; j++) {
			u8 m;

			cvg_dac_wr(tdev, DACREG_ICS_PLLRMA, regs[j]);
			m = cvg_dac_rd(tdev, DACREG_ICS_PLLDATA);
			cvg_dac_rd(tdev, DACREG_ICS_PLLDATA);
			if (m != init[j])
				break;
		}
		if (j == 3)
			return true;
	}
	return false;
}

/* Glide sst1InitDacDetect: video reset, no refresh, fbiInit2/3 remapped */
static int cvg_dac_detect(struct tdfx_device *tdev)
{
	u32 i1 = TDFX_READ(CVG_FBIINIT1), i2 = TDFX_READ(CVG_FBIINIT2);
	struct tdfx_cvg *cvg = &tdev->cvg;

	cvg_idle_fbi(tdev);
	TDFX_WRITE(CVG_FBIINIT1, i1 | CVG_I1_VIDEO_RESET);
	TDFX_WRITE(CVG_FBIINIT2, i2 & ~CVG_I2_REFRESH);
	cvg_idle_fbi(tdev);
	cvg_cfg_wr(tdev, CVG_CFG_INIT_ENABLE, CVG_INIT_WR_EN | CVG_INIT_REMAP);
	cvg_idle_fbi(tdev);
	if (cvg_detect_ics(tdev))
		cvg->dac = TDFX_CVG_DAC_ICS;
	else if (cvg_detect_att_ti(tdev, DACREG_MIR_ATT, DACREG_DIR_ATT))
		cvg->dac = TDFX_CVG_DAC_ATT;
	else if (cvg_detect_att_ti(tdev, DACREG_MIR_TI, DACREG_DIR_TI))
		cvg->dac = TDFX_CVG_DAC_TI;
	else
		cvg->dac = TDFX_CVG_DAC_NONE;
	cvg_cfg_wr(tdev, CVG_CFG_INIT_ENABLE, CVG_INIT_WR_EN | CVG_INIT_FIFOWR_EN);
	cvg_idle_fbi(tdev);
	TDFX_WRITE(CVG_FBIINIT1, i1);
	TDFX_WRITE(CVG_FBIINIT2, i2);
	cvg_idle_fbi(tdev);
	return cvg->dac == TDFX_CVG_DAC_NONE ? -ENODEV : 0;
}

/* sstfb sst_calc_pll: Fout = Fref * (M + 2) / (2^P * (N + 2)) */
static int cvg_calc_pll(int freq, int *m_out, int *n_out, int *p_out)
{
	int m, m2, n, p = 3, best_err = freq, fout, best_n = -1, best_m = -1;

	while (p >= 0 && (1 << p) * freq > VCO_MAX)
		p--;
	if (p < 0)
		return -EINVAL;
	for (n = 1; n < 32; n++) {
		m2 = (2 * freq * (1 << p) * (n + 2)) / DAC_FREF - 4;
		m = (m2 % 2) ? m2 / 2 + 1 : m2 / 2;
		if (m >= 128)
			break;
		fout = (DAC_FREF * (m + 2)) / ((1 << p) * (n + 2));
		if (abs(fout - freq) < best_err && m > 0) {
			best_n = n;
			best_m = m;
			best_err = abs(fout - freq);
			if (200 * best_err < freq)
				break;
		}
	}
	if (best_n < 0)
		return -EINVAL;
	*m_out = best_m;
	*n_out = best_n;
	*p_out = p;
	return (DAC_FREF * (best_m + 2)) / ((1 << p) * (best_n + 2));
}

static void cvg_set_pll_att_ti(struct tdfx_device *tdev, int clk, int m, int n, int p)
{
	u8 cr0, cc;

	cr0 = cvg_dac_backdoor(tdev);
	cvg_dac_wr(tdev, DACREG_WMA, 0);
	cvg_dac_rd(tdev, DACREG_RMR);
	cvg_dac_rd(tdev, DACREG_RMR);
	cvg_dac_rd(tdev, DACREG_RMR);
	cvg_dac_rd(tdev, DACREG_RMR);
	cvg_dac_wr(tdev, DACREG_RMR, (cr0 & 0xf0) | DACREG_CR0_EN_INDEXED |
		   DACREG_CR0_8BIT | DACREG_CR0_PWDOWN);
	udelay(300);
	cc = cvg_dac_i_rd(tdev, DACREG_CC_I);
	if (clk == CVG_CLK_VIDEO) {
		cvg_dac_i_wr(tdev, DACREG_AC0_I, m);
		cvg_dac_i_wr(tdev, DACREG_AC1_I, p << 6 | n);
		cvg_dac_i_wr(tdev, DACREG_CC_I, (cc & 0x0f) | DACREG_CC_CLKA |
			     DACREG_CC_CLKA_C);
	} else {
		cvg_dac_i_wr(tdev, DACREG_BD0_I, m);
		cvg_dac_i_wr(tdev, DACREG_BD1_I, p << 6 | n);
		cvg_dac_i_wr(tdev, DACREG_CC_I, (cc & 0xf0) | DACREG_CC_CLKB |
			     DACREG_CC_CLKB_D);
	}
	udelay(300);
	/* power up, back to direct mode */
	cvg_dac_i_wr(tdev, DACREG_CR0_I, cr0 & ~DACREG_CR0_PWDOWN & ~DACREG_CR0_EN_INDEXED);
}

static void cvg_set_pll_ics(struct tdfx_device *tdev, int clk, int m, int n, int p)
{
	u8 ctrl;

	cvg_dac_wr(tdev, DACREG_ICS_PLLRMA, DACREG_ICS_PLL_CTRL);
	ctrl = cvg_dac_rd(tdev, DACREG_ICS_PLLDATA);
	cvg_dac_wr(tdev, DACREG_ICS_PLLWMA, clk == CVG_CLK_VIDEO ? 0x0 : 0xa);
	cvg_dac_wr(tdev, DACREG_ICS_PLLDATA, m);
	cvg_dac_wr(tdev, DACREG_ICS_PLLDATA, p << 5 | n);
	cvg_dac_wr(tdev, DACREG_ICS_PLLWMA, DACREG_ICS_PLL_CTRL);
	if (clk == CVG_CLK_VIDEO)
		cvg_dac_wr(tdev, DACREG_ICS_PLLDATA, (ctrl & 0xd8) | DACREG_ICS_CLK0);
	else
		cvg_dac_wr(tdev, DACREG_ICS_PLLDATA, ctrl & 0xef);
	udelay(300);
}

/* Write video mode bits or a PLL with video reset, no refresh and the DAC
 * read remap; the graphics clock also resets the graphics unit
 * (Glide sst1InitSetGrxClkICS)
 */
static void cvg_dac_begin(struct tdfx_device *tdev, u32 *i1, u32 *i2, u32 *ie)
{
	*i1 = TDFX_READ(CVG_FBIINIT1);
	*i2 = TDFX_READ(CVG_FBIINIT2);
	*ie = cvg_cfg_rd(tdev, CVG_CFG_INIT_ENABLE);
	TDFX_WRITE(CVG_FBIINIT1, *i1 | CVG_I1_VIDEO_RESET);
	TDFX_WRITE(CVG_FBIINIT2, *i2 & ~CVG_I2_REFRESH);
	cvg_idle_fbi(tdev);
	cvg_cfg_wr(tdev, CVG_CFG_INIT_ENABLE, *ie | CVG_INIT_REMAP);
	cvg_idle_fbi(tdev);
}

static void cvg_dac_end(struct tdfx_device *tdev, u32 i1, u32 i2, u32 ie)
{
	cvg_idle_fbi(tdev);
	cvg_cfg_wr(tdev, CVG_CFG_INIT_ENABLE, ie);
	cvg_idle_fbi(tdev);
	TDFX_WRITE(CVG_FBIINIT1, i1);
	TDFX_WRITE(CVG_FBIINIT2, i2);
	cvg_idle_fbi(tdev);
}

static int cvg_set_clock(struct tdfx_device *tdev, int clk, int khz)
{
	int m, n, p, out = cvg_calc_pll(khz, &m, &n, &p);
	u32 i1, i2, ie;

	if (out < 0)
		return out;
	if (clk == CVG_CLK_GFX) {
		TDFX_WRITE(CVG_FBIINIT0, TDFX_READ(CVG_FBIINIT0) | CVG_I0_GRX_RESET |
			   CVG_I0_FIFO_RESET);
		cvg_idle_fbi(tdev);
	}
	cvg_dac_begin(tdev, &i1, &i2, &ie);
	if (tdev->cvg.dac == TDFX_CVG_DAC_ICS)
		cvg_set_pll_ics(tdev, clk, m, n, p);
	else
		cvg_set_pll_att_ti(tdev, clk, m, n, p);
	cvg_dac_end(tdev, i1, i2, ie);
	if (clk == CVG_CLK_GFX) {
		cvg_stall(tdev, 200000);
		TDFX_WRITE(CVG_FBIINIT0, TDFX_READ(CVG_FBIINIT0) & ~CVG_I0_FIFO_RESET);
		cvg_idle_fbi(tdev);
		TDFX_WRITE(CVG_FBIINIT0, TDFX_READ(CVG_FBIINIT0) & ~CVG_I0_GRX_RESET);
		cvg_idle_fbi(tdev);
	}
	drm_dbg_driver(&tdev->drm, "%s clock %d kHz (M %d N %d P %d)\n",
		       clk == CVG_CLK_GFX ? "graphics" : "video", out, m, n, p);
	return 0;
}

static void cvg_dac_16bpp(struct tdfx_device *tdev)
{
	u32 i1, i2, ie;
	u8 cr0;

	cvg_dac_begin(tdev, &i1, &i2, &ie);
	if (tdev->cvg.dac == TDFX_CVG_DAC_ICS) {
		cvg_dac_wr(tdev, DACREG_ICS_CMD, DACREG_ICS_CMD_16BPP);
	} else {
		cr0 = cvg_dac_backdoor(tdev);
		cvg_dac_wr(tdev, DACREG_WMA, 0);
		cvg_dac_rd(tdev, DACREG_RMR);
		cvg_dac_rd(tdev, DACREG_RMR);
		cvg_dac_rd(tdev, DACREG_RMR);
		cvg_dac_rd(tdev, DACREG_RMR);
		cvg_dac_wr(tdev, DACREG_RMR, (cr0 & 0x0f) | DACREG_CR0_16BPP);
	}
	cvg_dac_end(tdev, i1, i2, ie);
}

/* ================================================================
 * Resets
 */

/* Glide sst1InitResetFbi */
static void cvg_reset_fbi(struct tdfx_device *tdev)
{
	u32 i0 = TDFX_READ(CVG_FBIINIT0) | CVG_I0_GRX_RESET | CVG_I0_FIFO_RESET;

	TDFX_WRITE(CVG_FBIINIT0, i0);
	udelay(20);
	i0 &= ~CVG_I0_FIFO_RESET;
	TDFX_WRITE(CVG_FBIINIT0, i0);
	udelay(20);
	i0 &= ~CVG_I0_GRX_RESET;
	TDFX_WRITE(CVG_FBIINIT0, i0);
	udelay(20);
}

/* Glide sst1InitResetTmus: configuration words, TMU resets, FBI reset */
static int cvg_reset_tmus(struct tdfx_device *tdev)
{
	struct tdfx_cvg *cvg = &tdev->cvg;
	unsigned int d;
	int tries;

	TDFX_WRITE(CVG_FBIINIT3, TDFX_READ(CVG_FBIINIT3) | CVG_I3_TEXMAP_DISABLE);
	udelay(20);
	for (tries = 0; tries < 10; tries++) {
		TDFX_WRITE(CVG_CHIP_TMU(0) | CVG_TREXINIT0, cvg->tmuinit0[0]);
		TDFX_WRITE(CVG_CHIP_TMU(1) | CVG_TREXINIT0, cvg->tmuinit0[1]);
		udelay(20);
		TDFX_WRITE(CVG_CHIP_TMU(0) | CVG_TREXINIT1, cvg->tmuinit1[0]);
		TDFX_WRITE(CVG_CHIP_TMU(1) | CVG_TREXINIT1, cvg->tmuinit1[1]);
		udelay(20);
		TDFX_WRITE(CVG_CHIP_TMU(0) | CVG_TREXINIT1, cvg->tmuinit1[0] |
			   CVG_T1_RESET_FIFO | CVG_T1_RESET_GRX);
		TDFX_WRITE(CVG_CHIP_TMU(1) | CVG_TREXINIT1, cvg->tmuinit1[1] |
			   CVG_T1_RESET_FIFO | CVG_T1_RESET_GRX);
		udelay(20);
		TDFX_WRITE(CVG_CHIP_TMU(1) | CVG_TREXINIT1, cvg->tmuinit1[1]);
		udelay(20);
		TDFX_WRITE(CVG_CHIP_TMU(0) | CVG_TREXINIT1, cvg->tmuinit1[0]);
		udelay(20);
		cvg_reset_fbi(tdev);
		TDFX_WRITE(CVG_FBIINIT3, TDFX_READ(CVG_FBIINIT3) & ~CVG_I3_TEXMAP_DISABLE);
		udelay(20);
		for (d = 0; d < 50000; d++)
			if (!(TDFX_READ(CVG_STATUS) & (CVG_ST_TMU_BUSY | CVG_ST_FBI_BUSY)))
				break;
		if (d < 50000)
			break;
	}
	if (tries == 10)
		return -EBUSY;
	/* Glide writes a texture word after the reset */
	writel(0xdeadbeef, tdev->texport + 0x700000);
	return cvg_idle(tdev, true);
}

/* Glide sst1InitSetResolution: buffer offset in pages, tiles in x */
static void cvg_set_resolution(struct tdfx_device *tdev, u32 mem_offset, u32 tiles,
			       bool banked)
{
	struct tdfx_cvg *cvg = &tdev->cvg;
	u32 i2 = (TDFX_READ(CVG_FBIINIT2) & ~CVG_I2_BUFOFFSET) |
		 (mem_offset << CVG_I2_BUFOFFSET_SHIFT);

	if (banked)
		i2 |= CVG_I2_BANKING_CFG | CVG_I2_DRAM_BANKED;
	TDFX_WRITE(CVG_FBIINIT2, i2);
	TDFX_WRITE(CVG_FBIINIT1, (TDFX_READ(CVG_FBIINIT1) & ~CVG_I1_TILES_MASK) |
		   (((tiles >> 1) & 0xf) << CVG_I1_TILES_SHIFT) |
		   (((tiles >> 5) & 1) << CVG_I1_TILES_MSB_SHIFT));
	cvg->fbiinit6 = (cvg->fbiinit6 & ~(1u << CVG_I6_TILES_LSB_SHIFT)) |
			((tiles & 1u) << CVG_I6_TILES_LSB_SHIFT);
	TDFX_WRITE(CVG_FBIINIT6, cvg->fbiinit6);
}

/* ================================================================
 * Memory and TMU sensing (Glide info.c)
 */

/* A right triangle of size pixels, s and t step one texel per pixel */
static void cvg_draw_tri(struct tdfx_device *tdev, int size)
{
	TDFX_WRITE(CVG_VERTEXAX, 0);
	TDFX_WRITE(CVG_VERTEXAY, 0);
	TDFX_WRITE(CVG_VERTEXBX, CVG_XY_ONE * size);
	TDFX_WRITE(CVG_VERTEXBY, 0);
	TDFX_WRITE(CVG_VERTEXCX, 0);
	TDFX_WRITE(CVG_VERTEXCY, CVG_XY_ONE * size);
	TDFX_WRITE(CVG_STARTS, 0);
	TDFX_WRITE(CVG_STARTT, 0);
	TDFX_WRITE(CVG_STARTW, 0);
	TDFX_WRITE(CVG_DSDX, CVG_ST_ONE);
	TDFX_WRITE(CVG_DTDX, 0);
	TDFX_WRITE(CVG_DWDX, 0);
	TDFX_WRITE(CVG_DSDY, 0);
	TDFX_WRITE(CVG_DTDY, CVG_ST_ONE);
	TDFX_WRITE(CVG_DWDY, 0);
	TDFX_WRITE(CVG_TRIANGLECMD, 0);
}

static u16 cvg_lfb_pixel(struct tdfx_device *tdev, int x, int y)
{
	u32 v = readl(tdev->lfb + y * CVG_LFB_STRIDE + (x & ~1) * 2);

	return (x & 1) ? v >> 16 : v & 0xffff;
}

/* Dithered 4x4 sums of the rendered colors 0..255 map back to the color */
struct cvg_sums {
	s16 rb[0x1000], g[0x1000];
};

static void cvg_sum4x4(struct tdfx_device *tdev, u32 *r, u32 *g, u32 *b)
{
	int i, j;

	TDFX_WRITE(CVG_LFBMODE, CVG_LFB_565);
	cvg_idle(tdev, true);
	*r = *g = *b = 0;
	for (j = 0; j < 4; j++) {
		for (i = 0; i < 4; i++) {
			u16 c = cvg_lfb_pixel(tdev, i, j);

			*r += ((c >> 11) & 0x1f) << 3;
			*g += ((c >> 5) & 0x3f) << 2;
			*b += (c & 0x1f) << 3;
		}
	}
}

static int cvg_init_sums(struct tdfx_device *tdev, struct cvg_sums *t)
{
	u32 c, r, g, b;

	memset(t, 0xff, sizeof(*t));
	TDFX_WRITE(CVG_FBZCOLORPATH, CVG_CP_RGBSEL_C1);
	TDFX_WRITE(CVG_FBZMODE, CVG_FBZ_RGBWR | CVG_FBZ_DITHER);
	for (c = 0; c <= 255; c++) {
		TDFX_WRITE(CVG_COLOR1, c << 16 | c << 8 | c);
		cvg_draw_tri(tdev, 36);
		cvg_sum4x4(tdev, &r, &g, &b);
		if (r != b || r >= 0x1000 || g >= 0x1000 || t->rb[r] >= 0 || t->g[g] >= 0)
			return -EIO;
		t->rb[r] = c;
		t->g[g] = c;
	}
	return 0;
}

static int cvg_undither(const struct cvg_sums *t, u32 r, u32 g, u32 b, u32 *out)
{
	if (r >= 0x1000 || g >= 0x1000 || b >= 0x1000 ||
	    t->rb[r] < 0 || t->g[g] < 0 || t->rb[b] < 0)
		return -EIO;
	*out = t->rb[r] << 16 | t->g[g] << 8 | t->rb[b];
	return 0;
}

/* Glide getTmuConfigData: the TMUs send their configuration as texels */
static int cvg_tmu_config(struct tdfx_device *tdev, const struct cvg_sums *t)
{
	struct tdfx_cvg *cvg = &tdev->cvg;
	u32 r, g, b, rev, config;

	TDFX_WRITE(CVG_CHIP_TMU(0) | CVG_TREXINIT1, cvg->tmuinit1[0] | CVG_T1_SEND_CONFIG);
	TDFX_WRITE(CVG_CHIP_TMU(1) | CVG_TREXINIT1, cvg->tmuinit1[1] | CVG_T1_SEND_CONFIG);
	TDFX_WRITE(CVG_FBZCOLORPATH, CVG_CP_RGBSEL_TMU | CVG_CP_TEXTUREMAP);
	TDFX_WRITE(CVG_TEXBASEADDR, 0);
	TDFX_WRITE(CVG_TEXTUREMODE, CVG_TM_AI88);
	TDFX_WRITE(CVG_TLOD, 0);
	cvg_draw_tri(tdev, 36);
	cvg_sum4x4(tdev, &r, &g, &b);
	if (cvg_undither(t, r, g, b, &config))
		return -EIO;
	TDFX_WRITE(CVG_CHIP_TMU(0) | CVG_TREXINIT1, cvg->tmuinit1[0] | CVG_T1_SEND_CONFIG |
		   (5 << CVG_T1_CONFIG_SEL_SHIFT));
	TDFX_WRITE(CVG_CHIP_TMU(1) | CVG_TREXINIT1, cvg->tmuinit1[1] | CVG_T1_SEND_CONFIG);
	cvg_draw_tri(tdev, 36);
	cvg_sum4x4(tdev, &r, &g, &b);
	if (cvg_undither(t, r, g, b, &rev))
		return -EIO;
	config &= ~(0x7 | (0x7 << 7) | (0x7 << 14));
	config |= ((rev & 0x7) + 3) | ((((rev >> 8) & 0x7) + 3) << 7);
	TDFX_WRITE(CVG_CHIP_TMU(0) | CVG_TREXINIT1, cvg->tmuinit1[0]);
	TDFX_WRITE(CVG_CHIP_TMU(1) | CVG_TREXINIT1, cvg->tmuinit1[1]);
	cvg->tmu_config = config;
	return 0;
}

#define CVG_SENSE2		0x92f56eb0
#define CVG_SENSE1		0xf2a916b5
#define CVG_SENSE0		0xbadbeef1

/* Glide sense(): texels at 2, 1 and 0 MB, render the one at mem */
static u32 cvg_sense(struct tdfx_device *tdev, int tmu, u32 mem, u32 init)
{
	struct tdfx_cvg *cvg = &tdev->cvg;
	void __iomem *texaddr = tdev->texport + (tmu << 21);
	u32 v;

	cvg_idle(tdev, true);
	TDFX_WRITE(CVG_CHIP_TMU(tmu) | CVG_TREXINIT0, init | (cvg->tmuinit0[tmu] & ~0x7000));
	cvg_idle(tdev, true);
	TDFX_WRITE(CVG_TEXBASEADDR, 0x200000 >> 3);
	writel(CVG_SENSE2, texaddr);
	TDFX_WRITE(CVG_TEXBASEADDR, 0x100000 >> 3);
	writel(CVG_SENSE1, texaddr);
	TDFX_WRITE(CVG_TEXBASEADDR, 0);
	writel(CVG_SENSE0, texaddr);
	TDFX_WRITE(CVG_TEXBASEADDR, mem >> 3);
	cvg_draw_tri(tdev, 4);
	cvg_idle(tdev, true);
	v = readl(tdev->lfb);
	cvg_idle(tdev, true);
	TDFX_WRITE(CVG_CHIP_TMU(tmu) | CVG_TREXINIT0, cvg->tmuinit0[tmu]);
	cvg_idle(tdev, true);
	return v;
}

static u32 cvg_tmu_memory(struct tdfx_device *tdev, int tmu)
{
	int i;

	TDFX_WRITE(CVG_LFBMODE, CVG_LFB_565);
	TDFX_WRITE(CVG_FBZMODE, CVG_FBZ_RGBWR);
	TDFX_WRITE(CVG_FBZCOLORPATH, CVG_CP_RGBSEL_TMU | CVG_CP_TEXTUREMAP);
	TDFX_WRITE(CVG_TEXTUREMODE, CVG_TM_RGB565 | CVG_TM_REPLACE);
	TDFX_WRITE(CVG_TLOD, 0);
	for (i = 0; i < tmu; i++)
		TDFX_WRITE(CVG_CHIP_TMU(i) | CVG_TEXTUREMODE, 0);
	if (cvg_sense(tdev, tmu, 0x200000, 0x5000) == CVG_SENSE2)
		return SZ_4M;
	if (cvg_sense(tdev, tmu, 0x100000, 0x2000) == CVG_SENSE1)
		return SZ_2M;
	if (cvg_sense(tdev, tmu, 0, 0x2000) == CVG_SENSE0)
		return SZ_1M;
	return 0;
}

/* Glide fbiMemSize: depth plane pixels of 800x600 land in the upper 2 MB */
static u32 cvg_fbi_memory(struct tdfx_device *tdev)
{
	u32 i0 = TDFX_READ(CVG_FBIINIT0), i1 = TDFX_READ(CVG_FBIINIT1);
	u32 i2 = TDFX_READ(CVG_FBIINIT2);
	u32 size = SZ_1M;

#define PUT(x, y, d)	writew(d, tdev->lfb + (y) * CVG_LFB_STRIDE + (x) * 2)
#define GET(x, y)	readw(tdev->lfb + (y) * CVG_LFB_STRIDE + (x) * 2)
	TDFX_WRITE(CVG_FBIINIT0, i0 & ~CVG_I0_MEMFIFO);
	TDFX_WRITE(CVG_FBIINIT2, i2 | CVG_I2_REFRESH);
	cvg_idle(tdev, true);
	TDFX_WRITE(CVG_FBZCOLORPATH, 0);
	TDFX_WRITE(CVG_FOGMODE, 0);
	TDFX_WRITE(CVG_FBZMODE, CVG_FBZ_RGBWR | CVG_FBZ_ZAWR);
	cvg_idle(tdev, true);
	cvg_set_resolution(tdev, 247, 26, true);
	cvg_idle(tdev, true);
	TDFX_WRITE(CVG_LFBMODE, CVG_LFB_ZZ | (2 << CVG_LFB_RDBUF_SHIFT));
	cvg_idle(tdev, true);
	PUT(128, 100, 0xdead);
	PUT(0, 0, 0);
	PUT(798, 599, 0xffff);
	PUT(200, 200, 0x55aa);
	PUT(20, 20, 0xffff);
	PUT(400, 400, 0);
	cvg_idle(tdev, true);
	if (GET(128, 100) == 0xdead && GET(200, 200) == 0x55aa) {
		size = SZ_4M;
		goto done;
	}
	cvg_set_resolution(tdev, 150, 20, false);
	TDFX_WRITE(CVG_LFBMODE, CVG_LFB_565);
	cvg_idle(tdev, true);
	PUT(50, 100, 0xdead);
	PUT(0, 0, 0);
	PUT(638, 479, 0xffff);
	TDFX_WRITE(CVG_LFBMODE, CVG_LFB_565 | (1 << CVG_LFB_WRBUF_SHIFT));
	cvg_idle(tdev, true);
	PUT(178, 436, 0xaa55);
	PUT(20, 20, 0);
	PUT(400, 400, 0xffff);
	cvg_idle(tdev, true);
	if (GET(50, 100) != 0xdead)
		goto done;
	TDFX_WRITE(CVG_LFBMODE, CVG_LFB_565 | (1 << CVG_LFB_RDBUF_SHIFT));
	cvg_idle(tdev, true);
	if (GET(178, 436) == 0xaa55)
		size = SZ_2M;
done:
#undef PUT
#undef GET
	TDFX_WRITE(CVG_LFBMODE, CVG_LFB_565);
	TDFX_WRITE(CVG_FBIINIT0, i0);
	TDFX_WRITE(CVG_FBIINIT1, i1);
	TDFX_WRITE(CVG_FBIINIT2, i2);
	cvg_idle(tdev, true);
	return size;
}

/* ================================================================
 * Initialization
 */

/* Glide sst1InitRegisters */
static int cvg_init_registers(struct tdfx_device *tdev)
{
	u32 i3 = (CVG_FBIINIT3_DEFAULT & ~(CVG_I3_FT_CLKDEL | CVG_I3_TF_FIFO)) |
		 (8 << CVG_I3_FT_CLKDEL_SHIFT) | (8 << CVG_I3_TF_FIFO_SHIFT);
	struct tdfx_cvg *cvg = &tdev->cvg;
	int ret;

	cvg_cfg_wr(tdev, CVG_CFG_VCLK_DISABLE, 0);
	cvg_cfg_wr(tdev, CVG_CFG_INIT_ENABLE, CVG_INIT_WR_EN);
	cvg_cfg_wr(tdev, CVG_CFG_BUS_SNOOP0, 0);
	cvg_cfg_wr(tdev, CVG_CFG_BUS_SNOOP1, 0);
	cvg_stall(tdev, 3);
	TDFX_WRITE(CVG_FBIINIT3, i3);
	cvg_stall(tdev, 3);
	TDFX_WRITE(CVG_FBIINIT1, TDFX_READ(CVG_FBIINIT1) | CVG_I1_VIDEO_RESET);
	cvg_stall(tdev, 3);
	TDFX_WRITE(CVG_FBIINIT0, TDFX_READ(CVG_FBIINIT0) | CVG_I0_GRX_RESET | CVG_I0_FIFO_RESET);
	cvg_idle_fbi(tdev);
	TDFX_WRITE(CVG_FBIINIT0, TDFX_READ(CVG_FBIINIT0) & ~CVG_I0_FIFO_RESET);
	cvg_idle_fbi(tdev);
	TDFX_WRITE(CVG_FBIINIT0, TDFX_READ(CVG_FBIINIT0) & ~CVG_I0_GRX_RESET);
	ret = cvg_idle_fbi(tdev);
	if (ret)
		return ret;

	TDFX_WRITE(CVG_FBIINIT0, CVG_FBIINIT0_DEFAULT);
	TDFX_WRITE(CVG_FBIINIT1, CVG_FBIINIT1_DEFAULT);
	TDFX_WRITE(CVG_FBIINIT2, CVG_FBIINIT2_DEFAULT);
	TDFX_WRITE(CVG_FBIINIT3, i3);
	TDFX_WRITE(CVG_FBIINIT4, CVG_FBIINIT4_DEFAULT);
	TDFX_WRITE(CVG_FBIINIT5, CVG_FBIINIT5_DEFAULT);
	cvg->fbiinit6 = 0;
	TDFX_WRITE(CVG_FBIINIT6, cvg->fbiinit6);
	TDFX_WRITE(CVG_FBIINIT7, CVG_FBIINIT7_DEFAULT);
	cvg_idle_fbi(tdev);
	cvg_cfg_wr(tdev, CVG_CFG_INIT_ENABLE, CVG_INIT_WR_EN | CVG_INIT_FIFOWR_EN);

	ret = cvg_dac_detect(tdev);
	if (ret) {
		drm_err(&tdev->drm, "unknown DAC\n");
		return ret;
	}
	cvg->tmuinit0[0] = cvg->tmuinit0[1] = CVG_TREXINIT0_DEFAULT;
	cvg->tmuinit1[0] = cvg->tmuinit1[1] = CVG_TREXINIT1_DEFAULT;

	/* 16 MHz while the TMUs take their configuration */
	ret = cvg_set_clock(tdev, CVG_CLK_GFX, 16000);
	if (!ret)
		ret = cvg_reset_tmus(tdev);
	if (ret)
		return ret;

	TDFX_WRITE(CVG_FBIINIT1, TDFX_READ(CVG_FBIINIT1) & ~CVG_I1_PCI_WRWS);
	cvg_idle_fbi(tdev);
	TDFX_WRITE(CVG_FBIINIT1, TDFX_READ(CVG_FBIINIT1) | CVG_I1_LFB_READ);
	TDFX_WRITE(CVG_FBIINIT2, TDFX_READ(CVG_FBIINIT2) & ~CVG_I2_SWAP_ALG);
	TDFX_WRITE(CVG_FBIINIT4, TDFX_READ(CVG_FBIINIT4) | (1 << 1));
	TDFX_WRITE(CVG_FBIINIT3, TDFX_READ(CVG_FBIINIT3) | CVG_I3_ALT_REGMAP);
	TDFX_WRITE(CVG_FBIINIT0, TDFX_READ(CVG_FBIINIT0) | CVG_I0_ENDIAN_SWAP);
	TDFX_WRITE(CVG_FBIINIT2, (TDFX_READ(CVG_FBIINIT2) & ~CVG_I2_REFRESH_CNTR) |
		   CVG_I2_REFRESH_16MS);
	cvg_idle_fbi(tdev);
	TDFX_WRITE(CVG_FBIINIT2, TDFX_READ(CVG_FBIINIT2) | CVG_I2_REFRESH);
	cvg_idle_fbi(tdev);
	TDFX_WRITE(CVG_FBIINIT2, TDFX_READ(CVG_FBIINIT2) | CVG_I2_RDAHEAD_FIFO |
		   CVG_I2_FAST_RDAHEAD_WR);
	cvg_stall(tdev, 1);
	cvg_idle_fbi(tdev);
	cvg_set_resolution(tdev, 150, 20, false);
	cvg_idle_fbi(tdev);
	TDFX_WRITE(CVG_COLOR1, 0);
	TDFX_WRITE(CVG_COLOR0, 0);
	TDFX_WRITE(CVG_ZACOLOR, 0);
	TDFX_WRITE(CVG_CLIPLEFTRIGHT, 100);
	TDFX_WRITE(CVG_CLIPLOWYHIGHY, 100);
	TDFX_WRITE(CVG_FBZMODE, CVG_FBZ_RGBWR | CVG_FBZ_ZAWR);
	TDFX_WRITE(CVG_FASTFILLCMD, 0);
	TDFX_WRITE(CVG_NOPCMD, 1);
	return cvg_idle_fbi(tdev);
}

/* Glide sst1InitFillDeviceInfo: frame buffer, TMU count and memory */
static int cvg_fill_device_info(struct tdfx_device *tdev)
{
	struct cvg_sums *sums;
	int ret, t;

	tdev->vram_size = cvg_fbi_memory(tdev);
	TDFX_WRITE(CVG_CLIPLEFTRIGHT, 640);
	TDFX_WRITE(CVG_CLIPLOWYHIGHY, 480);

	sums = kvmalloc(sizeof(*sums), GFP_KERNEL);
	if (!sums)
		return -ENOMEM;
	ret = cvg_init_sums(tdev, sums);
	if (!ret)
		ret = cvg_tmu_config(tdev, sums);
	kvfree(sums);
	if (ret) {
		drm_err(&tdev->drm, "TMU configuration not readable\n");
		return ret;
	}

	tdev->num_tmus = (tdev->cvg.tmu_config & (1 << 6)) ? 2 : 1;
	tdev->tmu_size[1] = 0;
	for (t = 0; t < tdev->num_tmus; t++) {
		tdev->tmu_size[t] = cvg_tmu_memory(tdev, t);
		if (!tdev->tmu_size[t]) {
			drm_err(&tdev->drm, "TMU%d memory not detected\n", t);
			return -EIO;
		}
	}
	return 0;
}

int tdfx_cvg_init(struct tdfx_device *tdev)
{
	struct pci_dev *pdev = to_pci_dev(tdev->drm.dev);
	u32 i;
	int ret;

	tdev->lfb = devm_ioremap(&pdev->dev, pci_resource_start(pdev, 0) + CVG_LFB,
				 CVG_LFB_SIZE);
	tdev->texport = devm_ioremap(&pdev->dev, pci_resource_start(pdev, 0) + CVG_TEXMEM,
				     CVG_TEXMEM_SIZE);
	if (!tdev->lfb || !tdev->texport)
		return -ENOMEM;

	/* Linear gamma; entry 32 ends the interpolation of the top values */
	for (i = 0; i < TDFX_CVG_GAMMA_SIZE; i++)
		tdev->cvg.gamma[i] = min(i * 8, 255u) * 0x010101;

	ret = cvg_init_registers(tdev);
	if (!ret)
		ret = cvg_fill_device_info(tdev);
	if (ret) {
		drm_err(&tdev->drm, "Voodoo2 initialization failed (%d), status 0x%08x\n",
			ret, TDFX_READ(CVG_STATUS));
		return ret;
	}

	/* The memory FIFO conflicts with the command FIFO; counters of an
	 * earlier session are dropped
	 */
	TDFX_WRITE(CVG_FBIINIT0, TDFX_READ(CVG_FBIINIT0) &
		   ~(CVG_I0_LFB_MEMFIFO | CVG_I0_TEX_MEMFIFO));
	TDFX_WRITE(CVG_FIFO_DEPTH, 0);
	TDFX_WRITE(CVG_FIFO_HOLES, 0);
	TDFX_WRITE(CVG_VRETRACE, 0);
	TDFX_WRITE(CVG_BACKPORCH, 0);
	TDFX_WRITE(CVG_VIDEODIMENSIONS, 0);
	TDFX_WRITE(CVG_HSYNC, 0);
	TDFX_WRITE(CVG_VSYNC, 0);
	cvg_idle_fbi(tdev);
	tdev->cvg.lfbmode = ~0u;

	drm_info(&tdev->drm, "Voodoo2: %s DAC, TMU config 0x%06x, TMU memory %u + %u KiB\n",
		 tdev->cvg.dac == TDFX_CVG_DAC_ICS ? "ICS5342" :
		 tdev->cvg.dac == TDFX_CVG_DAC_ATT ? "ATT20C409" : "TI TVP3409",
		 tdev->cvg.tmu_config, tdev->tmu_size[0] >> 10, tdev->tmu_size[1] >> 10);
	return 0;
}

static void cvg_vga_pass(struct tdfx_device *tdev, bool vga);

void tdfx_cvg_fini(struct tdfx_device *tdev)
{
	tdfx_cvg_fifo_off(tdev);
	cvg_vga_pass(tdev, true);
	TDFX_WRITE(CVG_FBIINIT1, TDFX_READ(CVG_FBIINIT1) | CVG_I1_VIDEO_RESET);
	cvg_cfg_wr(tdev, CVG_CFG_VCLK_DISABLE, 0);
}

/* ================================================================
 * Command FIFO (Glide sst1InitCmdFifoDirect, hole counting)
 */

void tdfx_cvg_fifo_install(struct tdfx_device *tdev, u32 start)
{
	u32 base = tdev->ring_gpu, rdptr = base + start * 4;
	u32 end = base + tdev->ring_dw * 4 - 1;
	u32 i7, ie;

	cvg_idle(tdev, false);
	TDFX_WRITE(CVG_FBIINIT0, TDFX_READ(CVG_FBIINIT0) &
		   ~(CVG_I0_MEMFIFO | CVG_I0_LFB_MEMFIFO | CVG_I0_TEX_MEMFIFO));
	cvg_stall(tdev, 1);
	i7 = TDFX_READ(CVG_FBIINIT7) & ~(CVG_I7_CMDFIFO | CVG_I7_CMDFIFO_OFFSCREEN |
					 CVG_I7_DISABLE_HOLES | CVG_I7_SYNC_WRITES |
					 CVG_I7_SYNC_READS | CVG_I7_RDFETCH |
					 CVG_I7_PCI_TIMEOUT);
	i7 |= CVG_I7_SYNC_WRITES | CVG_I7_SYNC_READS | (0x10 << CVG_I7_RDFETCH_SHIFT) |
	      (127u << CVG_I7_PCI_TIMEOUT_SHIFT);
	TDFX_WRITE(CVG_FBIINIT7, i7);
	cvg_stall(tdev, 1);
	ie = cvg_cfg_rd(tdev, CVG_CFG_INIT_ENABLE);
	cvg_cfg_wr(tdev, CVG_CFG_INIT_ENABLE,
		   (ie & ~(CVG_INIT_WR_EN | CVG_INIT_FIFOWR_EN)) | CVG_INIT_WR_EN);
	TDFX_WRITE(CVG_FIFO_BASEADDR, (end >> 12) << 16 | base >> 12);
	cvg_stall(tdev, 1);
	TDFX_WRITE(CVG_FIFO_RDPTR, rdptr);
	cvg_stall(tdev, 1);
	TDFX_WRITE(CVG_FIFO_AMIN, rdptr - 4);
	cvg_stall(tdev, 1);
	TDFX_WRITE(CVG_FIFO_AMAX, rdptr - 4);
	cvg_stall(tdev, 1);
	TDFX_WRITE(CVG_FIFO_DEPTH, 0);
	cvg_stall(tdev, 1);
	TDFX_WRITE(CVG_FIFO_HOLES, 0);
	cvg_stall(tdev, 1);
	cvg_idle(tdev, false);
	TDFX_WRITE(CVG_FBIINIT7, i7 | CVG_I7_CMDFIFO | CVG_I7_CMDFIFO_OFFSCREEN);
	cvg_stall(tdev, 1);
	cvg_cfg_wr(tdev, CVG_CFG_INIT_ENABLE, ie | CVG_INIT_WR_EN | CVG_INIT_FIFOWR_EN);
	tdev->last_rdptr = rdptr;
	tdev->fifo_installed = true;
	tdev->cvg.lfbmode = ~0u;
}

/* Glide sst1InitCmdFifo(FXFALSE): back to the register address map */
void tdfx_cvg_fifo_off(struct tdfx_device *tdev)
{
	if (!(TDFX_READ(CVG_FBIINIT7) & CVG_I7_CMDFIFO))
		return;
	cvg_idle(tdev, false);
	TDFX_WRITE(CVG_FBIINIT7, TDFX_READ(CVG_FBIINIT7) & ~CVG_I7_CMDFIFO);
	TDFX_WRITE(CVG_FBIINIT0, TDFX_READ(CVG_FBIINIT0) | CVG_I0_GRX_RESET);
	cvg_stall(tdev, 3);
	TDFX_WRITE(CVG_FBIINIT0, TDFX_READ(CVG_FBIINIT0) & ~CVG_I0_GRX_RESET);
	tdev->fifo_installed = false;
}

static int cvg_apply_mode(struct tdfx_device *tdev, const struct drm_tdfx_cvg_mode *m);

/* Lockup recovery, submit_lock held: command FIFO off, the registers and
 * the current mode programmed anew as for a mode set
 */
void tdfx_cvg_reset(struct tdfx_device *tdev)
{
	struct drm_tdfx_cvg_mode off = { 0 };

	TDFX_WRITE(CVG_FBIINIT7, TDFX_READ(CVG_FBIINIT7) & ~CVG_I7_CMDFIFO);
	cvg_stall(tdev, 3);
	tdev->fifo_installed = false;
	if (cvg_apply_mode(tdev, tdev->cvg.width ? &tdev->cvg.mode : &off))
		drm_err(&tdev->drm, "Voodoo2 reinitialization failed, status 0x%08x\n",
			TDFX_READ(CVG_STATUS));
}

/* ================================================================
 * Video modes
 */

/* Glide sst1InitVgaPassCtrl: the pass through relay and blanking */
static void cvg_vga_pass(struct tdfx_device *tdev, bool vga)
{
	if (vga) {
		TDFX_WRITE(CVG_FBIINIT0, TDFX_READ(CVG_FBIINIT0) & ~CVG_I0_VGA_PASS);
		TDFX_WRITE(CVG_FBIINIT1, TDFX_READ(CVG_FBIINIT1) | CVG_I1_BLANK);
	} else {
		TDFX_WRITE(CVG_FBIINIT0, TDFX_READ(CVG_FBIINIT0) | CVG_I0_VGA_PASS);
		TDFX_WRITE(CVG_FBIINIT1, TDFX_READ(CVG_FBIINIT1) & ~CVG_I1_BLANK);
	}
}

/* Program a mode with the engine stopped, submit_lock held: the register
 * init of Glide, then sst1InitVideoBuffers; clock 0 blanks
 */
static int cvg_apply_mode(struct tdfx_device *tdev, const struct drm_tdfx_cvg_mode *m)
{
	struct tdfx_cvg *cvg = &tdev->cvg;
	u32 hsync = m->hsync_end - m->hsync_start;
	u32 vsync = m->vsync_end - m->vsync_start;
	u32 tiles = DIV_ROUND_UP(m->hdisplay, 64) * 2;
	u32 mem_offset = tiles * DIV_ROUND_UP(m->vdisplay, 32) / 2;
	u32 i1, i5, i;
	int ret = 0;

	tdfx_cvg_fifo_off(tdev);

	cvg_vga_pass(tdev, true);
	TDFX_WRITE(CVG_FBIINIT1, TDFX_READ(CVG_FBIINIT1) | CVG_I1_VIDEO_RESET);
	cvg_cfg_wr(tdev, CVG_CFG_VCLK_DISABLE, 0);
	cvg->width = 0;
	if (!m->clock)
		return 0;

	/* Glide re-initializes all registers before the video buffers of a
	 * new mode (grSstWinOpen: sst1InitRegisters, sst1InitVideoBuffers)
	 */
	ret = cvg_init_registers(tdev);
	if (ret)
		return ret;
	TDFX_WRITE(CVG_FBIINIT0, TDFX_READ(CVG_FBIINIT0) &
		   ~(CVG_I0_LFB_MEMFIFO | CVG_I0_TEX_MEMFIFO));
	TDFX_WRITE(CVG_FIFO_DEPTH, 0);
	TDFX_WRITE(CVG_FIFO_HOLES, 0);
	TDFX_WRITE(CVG_FBIINIT1, TDFX_READ(CVG_FBIINIT1) | CVG_I1_VIDEO_RESET);

	/* Glide sst1InitVideoBuffers, 2 color + 1 aux buffer, 16 bpp video */
	TDFX_WRITE(CVG_HSYNC, (m->htotal - hsync - 1) << 16 | (hsync - 1));
	TDFX_WRITE(CVG_VSYNC, (m->vtotal - vsync) << 16 | vsync);
	TDFX_WRITE(CVG_BACKPORCH, (m->vtotal - m->vsync_end) << 16 |
		   (m->htotal - m->hsync_end - 2));
	TDFX_WRITE(CVG_VIDEODIMENSIONS, m->vdisplay << 16 | (m->hdisplay - 1));
	cvg_set_resolution(tdev, mem_offset, tiles, tdev->vram_size == SZ_4M);
	TDFX_WRITE(CVG_FBIINIT3, (TDFX_READ(CVG_FBIINIT3) & ~CVG_I3_VFIFO) |
		   ((m->hdisplay <= 640 ? 25 : 23) - (cvg->grxclk && cvg->grxclk < 45 ? 4 : 0))
		   << CVG_I3_VFIFO_SHIFT);
	cvg_idle_fbi(tdev);
	TDFX_WRITE(CVG_FBIINIT3, (TDFX_READ(CVG_FBIINIT3) & ~CVG_I3_YORIGIN) |
		   ((m->vdisplay - 1) << CVG_I3_YORIGIN_SHIFT));
	cvg_idle_fbi(tdev);
	TDFX_WRITE(CVG_FBIINIT4, TDFX_READ(CVG_FBIINIT4) &
		   ~((0x3ff << 8) | (0x3ffu << 18) | (0x3f << 2)));
	TDFX_WRITE(CVG_FBIINIT4, TDFX_READ(CVG_FBIINIT4) |
		   (((tdev->vram_size >> 12) - 1) << 18));
	cvg_idle_fbi(tdev);
	TDFX_WRITE(CVG_FBIINIT5, TDFX_READ(CVG_FBIINIT5) & ~CVG_I5_BUFALLOC);
	TDFX_WRITE(CVG_FBIINIT4, TDFX_READ(CVG_FBIINIT4) | ((3 * mem_offset) << 8) | (23 << 2));
	cvg_idle_fbi(tdev);
	TDFX_WRITE(CVG_FBIINIT0, (TDFX_READ(CVG_FBIINIT0) & ~CVG_I0_PCI_LWM) |
		   (13 << CVG_I0_PCI_LWM_SHIFT));
	cvg_idle_fbi(tdev);
	i1 = (TDFX_READ(CVG_FBIINIT1) & ~CVG_I1_VIDEO_MASK) | CVG_I1_DATA_OE |
	     CVG_I1_BLANK_OE | CVG_I1_HVSYNC_OE | CVG_I1_DCLK_OE | CVG_I1_VCLK_SEL |
	     (1u << CVG_I1_VCLK_IN_DEL_SHIFT);
	TDFX_WRITE(CVG_FBIINIT1, i1);
	cvg_idle_fbi(tdev);
	i5 = TDFX_READ(CVG_FBIINIT5) & ~(CVG_I5_HSYNC_HIGH | CVG_I5_VSYNC_HIGH);
	if (m->flags & TDFX_CVG_HSYNC_HIGH)
		i5 |= CVG_I5_HSYNC_HIGH;
	if (m->flags & TDFX_CVG_VSYNC_HIGH)
		i5 |= CVG_I5_VSYNC_HIGH;
	TDFX_WRITE(CVG_FBIINIT5, i5);

	/* Clock delays of the generic board, the graphics clock once */
	TDFX_WRITE(CVG_FBIINIT3, (TDFX_READ(CVG_FBIINIT3) & ~CVG_I3_FT_CLKDEL) |
		   (4 << CVG_I3_FT_CLKDEL_SHIFT));
	cvg_idle_fbi(tdev);
	cvg->tmuinit1[0] = (cvg->tmuinit1[0] & ~CVG_T1_TF_CLKDEL) | (6 << CVG_T1_TF_CLKDEL_SHIFT);
	cvg->tmuinit1[1] = (cvg->tmuinit1[1] & ~CVG_T1_TF_CLKDEL) | (6 << CVG_T1_TF_CLKDEL_SHIFT);
	ret = cvg_reset_tmus(tdev);
	if (!ret) {
		/* Glide sst1InitCalcGrxClk, after the 16 MHz of the register init */
		u32 mhz = (tdev->num_tmus == 1 && tdev->vram_size == SZ_2M &&
			   tdev->tmu_size[0] == SZ_2M) ? 83 :
			  50 + ((TDFX_READ(CVG_FBIINIT7) >> 2) & 0x3f);

		ret = cvg_set_clock(tdev, CVG_CLK_GFX, mhz * 1000);
		if (!ret)
			ret = cvg_reset_tmus(tdev);
		if (!ret)
			cvg->grxclk = mhz;
	}
	if (ret)
		return ret;
	cvg_dac_16bpp(tdev);
	ret = cvg_set_clock(tdev, CVG_CLK_VIDEO, m->clock);
	if (ret)
		return ret;
	cvg_stall(tdev, 200000);
	TDFX_WRITE(CVG_FBIINIT1, TDFX_READ(CVG_FBIINIT1) & ~CVG_I1_VIDEO_RESET);
	cvg_idle_fbi(tdev);
	TDFX_WRITE(CVG_FBIINIT2, TDFX_READ(CVG_FBIINIT2) | CVG_I2_REFRESH);
	cvg_idle_fbi(tdev);
	cvg_cfg_wr(tdev, CVG_CFG_VCLK_ENABLE, 0);
	cvg_vga_pass(tdev, false);

	/* Glide sst1InitGammaRGB: with the video unit running */
	for (i = 0; i < TDFX_CVG_GAMMA_SIZE; i++)
		TDFX_WRITE(CVG_CLUTDATA, (i << CVG_CLUT_INDEX_SHIFT) | cvg->gamma[i]);
	cvg_idle_fbi(tdev);

	/* Clear the buffers, the ring at the top stays */
	TDFX_WRITE(CVG_BLTCOLOR, 0);
	TDFX_WRITE(CVG_BLTDSTXY, 0);
	TDFX_WRITE(CVG_BLTSIZE, ((3 * mem_offset - 1) << 16) | 511);
	TDFX_WRITE(CVG_BLTCOMMAND, CVG_BLT_SGRAMFILL | CVG_BLT_GO);
	ret = cvg_idle(tdev, true);

	cvg->tiles = tiles;
	cvg->mem_offset = mem_offset;
	cvg->front = 0;
	cvg->height = m->vdisplay;
	cvg->width = m->hdisplay;
	drm_info(&tdev->drm, "Voodoo2 mode %ux%u, %u kHz, graphics clock %u MHz\n",
		 m->hdisplay, m->vdisplay, m->clock, cvg->grxclk);
	return ret;
}

int tdfx_cvg_mode_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct tdfx_device *tdev = to_tdfx_device(dev);
	struct drm_tdfx_cvg_mode *m = data;
	u32 hsync = m->hsync_end - m->hsync_start;
	u32 tiles, mem_offset, pages;
	int ret;

	if (!tdfx_is_cvg(tdev) || m->pad || (m->flags & ~(TDFX_CVG_HSYNC_HIGH |
							   TDFX_CVG_VSYNC_HIGH)))
		return -EINVAL;
	if (m->clock && (m->hdisplay < 64 || m->hdisplay > 2048 || m->vdisplay < 32 ||
			 m->vdisplay >= 1024 || m->hsync_start < m->hdisplay ||
			 m->hsync_end <= m->hsync_start || m->htotal <= m->hsync_end + 2 ||
			 m->vsync_start < m->vdisplay || m->vsync_end <= m->vsync_start ||
			 m->vtotal <= m->vsync_end || hsync > 256 || m->htotal > 2048 ||
			 m->vtotal >= 4096 || m->htotal - m->hsync_end - 2 >= 512 ||
			 m->vtotal - m->vsync_end >= 512 || m->clock > 135000))
		return -EINVAL;

	/* Glide: 32x32 tiles, an even number in x, one buffer per offset */
	tiles = DIV_ROUND_UP(m->hdisplay, 64) * 2;
	mem_offset = tiles * DIV_ROUND_UP(m->vdisplay, 32) / 2;
	pages = (tdev->vram_size - CVG_RING_RESERVE) >> 12;
	if (m->clock && 3 * mem_offset > pages)
		return -ENOSPC;

	mutex_lock(&tdev->submit_lock);
	ret = tdfx_wait_idle_locked(tdev);
	if (!ret)
		ret = cvg_apply_mode(tdev, m);
	if (!ret)
		tdev->cvg.mode = *m;
	mutex_unlock(&tdev->submit_lock);
	return ret;
}

/*
 * The gamma table of the running video unit; with the command FIFO in use
 * clutData is only written through it (spec 11.2)
 */
int tdfx_cvg_gamma_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct tdfx_device *tdev = to_tdfx_device(dev);
	struct drm_tdfx_cvg_gamma *g = data;
	u32 cmd[1 + TDFX_CVG_GAMMA_SIZE], i;
	int ret = 0;

	if (!tdfx_is_cvg(tdev) || g->pad)
		return -EINVAL;
	for (i = 0; i < TDFX_CVG_GAMMA_SIZE; i++)
		if (g->entry[i] > 0xffffff)
			return -EINVAL;

	cmd[0] = TDFX_CP_PKT1 | (TDFX_CVG_GAMMA_SIZE << 16) | CVG_PKT_FBI |
		 (CVG_CLUTDATA / 4) << 3;
	for (i = 0; i < TDFX_CVG_GAMMA_SIZE; i++)
		cmd[1 + i] = (i << CVG_CLUT_INDEX_SHIFT) | g->entry[i];

	mutex_lock(&tdev->submit_lock);
	memcpy(tdev->cvg.gamma, g->entry, sizeof(tdev->cvg.gamma));
	if (tdev->cvg.width) {
		ret = tdfx_ring_begin(tdev, ARRAY_SIZE(cmd));
		if (!ret) {
			tdfx_ring_write(tdev, cmd, ARRAY_SIZE(cmd));
			ret = tdfx_ring_kick(tdev);
		}
	}
	mutex_unlock(&tdev->submit_lock);
	return ret;
}

/* ================================================================
 * Linear frame buffer reads
 */

/* lfbMode for reads of a buffer, set through the command FIFO */
static int cvg_lfb_read_mode(struct tdfx_device *tdev, u32 buffer)
{
	u32 mode = (buffer == TDFX_CVG_AUX ? CVG_LFB_ZZ : CVG_LFB_565) |
		   (buffer << CVG_LFB_RDBUF_SHIFT);
	const u32 cmd[2] = {
		TDFX_CP_PKT1 | (1 << 16) | CVG_PKT_FBI | (CVG_LFBMODE / 4) << 3, mode,
	};
	int ret;

	ret = tdfx_ring_begin(tdev, ARRAY_SIZE(cmd));
	if (ret)
		return ret;
	tdfx_ring_write(tdev, cmd, ARRAY_SIZE(cmd));
	tdev->cvg.lfbmode = mode;
	return tdfx_wait_idle_locked(tdev);
}

int tdfx_cvg_read_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct tdfx_device *tdev = to_tdfx_device(dev);
	struct drm_tdfx_cvg_read *r = data;
	struct tdfx_cvg *cvg = &tdev->cvg;
	u8 __user *dst = u64_to_user_ptr(r->data);
	u32 *row, y, i;
	int ret = 0;

	if (!tdfx_is_cvg(tdev) || r->buffer > TDFX_CVG_AUX || !r->width || !r->height ||
	    r->pitch < r->width * 2)
		return -EINVAL;
	row = kvmalloc(ALIGN(r->width + 2, 2) * 2, GFP_KERNEL);
	if (!row)
		return -ENOMEM;

	mutex_lock(&tdev->submit_lock);
	if (!cvg->width || (u64)r->x + r->width > cvg->width ||
	    (u64)r->y + r->height > cvg->height) {
		ret = -EINVAL;
		goto out;
	}
	ret = cvg_lfb_read_mode(tdev, r->buffer);
	for (y = 0; !ret && y < r->height; y++) {
		const void __iomem *src = tdev->lfb + (r->y + y) * CVG_LFB_STRIDE +
					  (r->x & ~1) * 2;
		u32 n = DIV_ROUND_UP((r->x & 1) + r->width, 2);

		for (i = 0; i < n; i++)
			row[i] = readl(src + i * 4);
		if (copy_to_user(dst + (u64)y * r->pitch, (u8 *)row + (r->x & 1) * 2,
				 r->width * 2))
			ret = -EFAULT;
	}
out:
	mutex_unlock(&tdev->submit_lock);
	kvfree(row);
	return ret;
}
