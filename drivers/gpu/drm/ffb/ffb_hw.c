// SPDX-License-Identifier: GPL-2.0 OR MIT
/* ffb_hw.c: Creator/Creator3D/Elite3D FBC access and context handling.
 *
 * Copyright (C) 2000 David S. Miller (davem@redhat.com)
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The register save/restore lists follow the DRI1 context switching code
 * of ffb_context.c, the frame buffer access sequences the DRI1 Mesa driver.
 */

#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_print.h>

#include "ffb_drv.h"

#define FFB_TIMEOUT		(2 * HZ)

#define FFB_PPC_RAW		(FFB_PPC_FW_DISABLE | FFB_PPC_ACE_DISABLE | \
				 FFB_PPC_DCE_DISABLE | FFB_PPC_ABE_DISABLE | \
				 FFB_PPC_VCE_DISABLE | FFB_PPC_APE_DISABLE | \
				 FFB_PPC_TBE_OPAQUE | FFB_PPC_YS_CONST | \
				 FFB_PPC_XS_WID)
#define FFB_FBC_RAW		(FFB_FBC_WE_FORCEON | FFB_FBC_WM_COMBINED | \
				 FFB_FBC_SB_BOTH | FFB_FBC_ZE_OFF | \
				 FFB_FBC_YE_OFF | FFB_FBC_XE_OFF)
#define FFB_ROP_ALL_NEW		((FFB_ROP_NEW << 16) | (FFB_ROP_NEW << 8) | \
				 FFB_ROP_NEW)
#define FFB_CMP_ALL_ALWAYS	0x80808080
#define FFB_CMP_WID		((FFB_CMP_MATCH_ALWAYS << 24) | \
				 (FFB_CMP_MAGN_ALWAYS << 16) | \
				 (FFB_CMP_MATCH_EQ << FFB_CMP_MATCHAB_SHIFT) | \
				 FFB_CMP_MAGN_ALWAYS)

static void ffb_clear_errors(struct ffb_device *fdev, u32 ucsr)
{
	if (ucsr & FFB_UCSR_ALL_ERRORS) {
		drm_dbg(&fdev->drm, "FBC error status 0x%08x\n", ucsr);
		ffb_wreg(fdev, FFB_REG_UCSR, FFB_UCSR_ALL_ERRORS);
	}
}

/* Wait for room for n register writes in the FBC input FIFO */
int ffb_fifo_reserve(struct ffb_device *fdev, int n)
{
	unsigned long timeout;
	int cache = fdev->fifo_cache;
	u32 ucsr;

	if (cache >= n) {
		fdev->fifo_cache = cache - n;
		return 0;
	}

	timeout = jiffies + FFB_TIMEOUT;
	for (;;) {
		ucsr = ffb_rreg(fdev, FFB_REG_UCSR);
		cache = (int)(ucsr & FFB_UCSR_FIFO_MASK) - 8;
		if (cache >= n)
			break;
		ffb_clear_errors(fdev, ucsr);
		if (time_after(jiffies, timeout)) {
			drm_err(&fdev->drm, "FIFO stalled, status 0x%08x\n", ucsr);
			fdev->fifo_cache = 0;
			return -EIO;
		}
		cpu_relax();
	}
	fdev->fifo_cache = cache - n;
	return 0;
}

int ffb_wait_raster_idle(struct ffb_device *fdev)
{
	unsigned long timeout = jiffies + FFB_TIMEOUT;
	u32 ucsr;

	for (;;) {
		ucsr = ffb_rreg(fdev, FFB_REG_UCSR);
		if (!(ucsr & FFB_UCSR_ALL_BUSY))
			break;
		ffb_clear_errors(fdev, ucsr);
		if (time_after(jiffies, timeout)) {
			drm_err(&fdev->drm, "engine busy, status 0x%08x\n", ucsr);
			fdev->fifo_cache = 0;
			return -EIO;
		}
		udelay(1);
	}
	fdev->fifo_cache = (int)(ucsr & FFB_UCSR_FIFO_MASK) - 8;
	return 0;
}

/* Queued float work still feeds the raster processor after UCSR idle */
int ffb_wait_idle(struct ffb_device *fdev)
{
	int ret = ffb_afb_drain(fdev);

	return ret ? ret : ffb_wait_raster_idle(fdev);
}

static int ffb_wregs(struct ffb_device *fdev, const u32 *pairs, unsigned int n)
{
	unsigned int i;
	int ret;

	ret = ffb_fifo_reserve(fdev, n);
	if (ret)
		return ret;
	for (i = 0; i < n; i++)
		ffb_wreg(fdev, pairs[2 * i], pairs[2 * i + 1]);
	return 0;
}

void ffb_hw_init(struct ffb_device *fdev)
{
	ffb_clear_errors(fdev, ffb_rreg(fdev, FFB_REG_UCSR));
	fdev->fifo_cache = 0;
	fdev->hw_ctx = NULL;
}

#define R(off)	ctx->regs[FFB_REG_IDX(off)]

/* Defaults of the DRI1 Mesa driver, everything enabled to pass */
void ffb_ctx_init_regs(struct ffb_device *fdev, struct ffb_ctx *ctx)
{
	memset(ctx, 0, sizeof(*ctx));

	R(FFB_REG_DRAWOP) = FFB_DRAWOP_RECTANGLE;
	R(FFB_REG_PPC) = FFB_PPC_FW_DISABLE | FFB_PPC_ACE_DISABLE |
			 FFB_PPC_DCE_DISABLE | FFB_PPC_ABE_DISABLE |
			 FFB_PPC_VCE_3D | FFB_PPC_APE_DISABLE |
			 FFB_PPC_TBE_OPAQUE | FFB_PPC_ZS_CONST |
			 FFB_PPC_YS_CONST | FFB_PPC_XS_WID | FFB_PPC_CS_VAR;
	R(FFB_REG_XCLIP) = FFB_XCLIP_TEST_ALWAYS;
	R(FFB_REG_VCLIPMAX) = 0x7fff7fff;
	R(FFB_REG_VCLIPZMAX) = 0x0fffffff;
	R(FFB_REG_BLENDC) = 0x1;	/* source ONE, destination ZERO */
	R(FFB_REG_FBC) = FFB_FBC_WB_A | FFB_FBC_RB_A | FFB_FBC_RAW |
			 FFB_FBC_RGBE_ON;
	R(FFB_REG_ROP) = FFB_ROP_ALL_NEW;
	R(FFB_REG_CMP) = FFB_CMP_WID;
	R(FFB_REG_PMASK) = 0xffffffff;
	R(FFB_REG_YPMASK) = 0x0000000f;
	R(FFB_REG_ZPMASK) = 0x0fffffff;
	R(FFB_REG_FONTW) = 32;
	R(FFB_REG_FONTINC) = 1 << 16;
	R(FFB_REG_STENCIL) = FFB_STENCIL_DEFAULT;
	R(FFB_REG_STENCILCTL) = FFB_STENCILCTL_OFF;
	R(FFB_REG_AFB_MER) = 0x03;
	R(FFB_REG_AFB_INMODE) = 0x17;
	R(FFB_REG_AFB_RASTER) = 0x04000016;
}

static const u16 ffb_state_regs[] = {
	FFB_REG_DRAWOP, FFB_REG_PPC, FFB_REG_FG, FFB_REG_BG,
	FFB_REG_CONSTY, FFB_REG_CONSTZ, FFB_REG_XCLIP, FFB_REG_DCSS,
	FFB_REG_VCLIPZMIN, FFB_REG_VCLIPZMAX, FFB_REG_DCSF, FFB_REG_DCSB,
	FFB_REG_DCZF, FFB_REG_DCZB, FFB_REG_BLENDC, FFB_REG_BLENDC1,
	FFB_REG_BLENDC2, FFB_REG_ROP, FFB_REG_CMP, FFB_REG_MATCHC,
	FFB_REG_MAGNAB, FFB_REG_MAGNC, FFB_REG_PMASK, FFB_REG_YPMASK,
	FFB_REG_ZPMASK,
	FFB_REG_AUXCLIP(0), FFB_REG_AUXCLIP(0) + 4,
	FFB_REG_AUXCLIP(1), FFB_REG_AUXCLIP(1) + 4,
	FFB_REG_AUXCLIP(2), FFB_REG_AUXCLIP(2) + 4,
	FFB_REG_AUXCLIP(3), FFB_REG_AUXCLIP(3) + 4,
	FFB_REG_LPAT, FFB_REG_FONTXY, FFB_REG_FONTW, FFB_REG_FONTINC,
};

static const u16 ffb_stencil_regs[] = {
	FFB_REG_STENCIL, FFB_REG_STENCILCTL,
};

/* Elite3D float processor and texture state */
static const u16 ffb_afb_state_regs[] = {
	FFB_REG_AFB_TPPCR, FFB_REG_AFB_TEXENV, FFB_REG_AFB_TEXFMT,
	FFB_REG_AFB_TEXLVL, FFB_REG_AFB_FCO(0), FFB_REG_AFB_FCO(1),
	FFB_REG_AFB_FCO(2), FFB_REG_AFB_FCO(3), FFB_REG_AFB_RASTER,
	FFB_REG_AFB_SHADE, FFB_REG_AFB_DLADDR, FFB_REG_AFB_DLCTL,
	FFB_REG_AFB_MER, FFB_REG_AFB_INMODE,
};

/* These registers only exist on FFB2 and later chips */
static const u16 ffb2_state_regs[] = {
	FFB_REG_DCSS1, FFB_REG_DCSS2, FFB_REG_DCSS3, FFB_REG_DCS2,
	FFB_REG_DCS3, FFB_REG_DCS4, FFB_REG_DCD2, FFB_REG_DCD3, FFB_REG_DCD4,
};

static int ffb_write_list(struct ffb_device *fdev, const struct ffb_ctx *ctx,
			  const u16 *list, unsigned int n)
{
	unsigned int i;
	int ret;

	ret = ffb_fifo_reserve(fdev, n);
	if (ret)
		return ret;
	for (i = 0; i < n; i++)
		ffb_wreg(fdev, list[i], ctx->regs[FFB_REG_IDX(list[i])]);
	return 0;
}

/* Hardware FBC value: the WB/RB slots mapped to the planes of the bound
 * views, writes disabled while the binding does not cover them.
 */
u32 ffb_effective_fbc(const struct ffb_ctx *ctx)
{
	const struct ffb_binding *b = &ctx->bind;
	u32 fbc = ctx->regs[FFB_REG_IDX(FFB_REG_FBC)];
	u32 wb = fbc & FFB_FBC_WB_MASK, rb, hw;
	int slot;

	hw = fbc & ~(FFB_FBC_WB_MASK | FFB_FBC_RB_MASK);
	if (!wb || (wb & ~b->slots) || b->x2 <= b->x1 || b->y2 <= b->y1) {
		hw = (hw & ~FFB_FBC_ENABLES_MASK) | FFB_FBC_DISABLED |
		     FFB_FBC_WB_A;
	} else {
		for (slot = 0; slot < FFB_BIND_SLOTS; slot++)
			if (wb & (1U << (FFB_FBC_WB_SHIFT + slot)))
				hw |= 1U << (FFB_FBC_WB_SHIFT + b->plane[slot]);
	}

	rb = (fbc & FFB_FBC_RB_MASK) >> FFB_FBC_RB_SHIFT;
	slot = rb ? rb - 1 : 0;
	if (!(b->slots & (1U << (FFB_FBC_WB_SHIFT + slot))))
		slot = 0;
	rb = (b->slots & (1U << (FFB_FBC_WB_SHIFT + slot))) ? b->plane[slot] :
							       FFB_PLANE_A;
	return hw | ((rb + 1) << FFB_FBC_RB_SHIFT);
}

/* Inclusive view clip registers limited to the bound window */
void ffb_clip_vclip(const struct ffb_ctx *ctx, u32 *vmin, u32 *vmax)
{
	const struct ffb_binding *b = &ctx->bind;
	u32 umin = ctx->regs[FFB_REG_IDX(FFB_REG_VCLIPMIN)];
	u32 umax = ctx->regs[FFB_REG_IDX(FFB_REG_VCLIPMAX)];
	s32 x1 = (s16)(umin & 0xffff), y1 = (s16)(umin >> 16);
	s32 x2 = (s16)(umax & 0xffff), y2 = (s16)(umax >> 16);

	if (b->x2 <= b->x1 || b->y2 <= b->y1) {
		*vmin = 0x00010001;
		*vmax = 0;
		return;
	}

	x1 = max(x1, b->x1);
	y1 = max(y1, b->y1);
	x2 = min(x2, b->x2 - 1);
	y2 = min(y2, b->y2 - 1);
	if (x2 < x1 || y2 < y1) {
		*vmin = 0x00010001;
		*vmax = 0;
		return;
	}
	*vmin = ((u32)y1 << 16) | (u32)x1;
	*vmax = ((u32)y2 << 16) | (u32)x2;
}

/* Program the kernel owned registers for the current binding */
int ffb_apply_binding(struct ffb_device *fdev, struct ffb_ctx *ctx)
{
	u32 regs[2 * 6];
	u32 vmin, vmax;

	ffb_clip_vclip(ctx, &vmin, &vmax);
	regs[0] = FFB_REG_WID;		regs[1] = ctx->bind.wid;
	regs[2] = FFB_REG_MATCHAB;	regs[3] = FFB_MATCHAB_WID;
	regs[4] = FFB_REG_XPMASK;	regs[5] = 0;
	regs[6] = FFB_REG_VCLIPMIN;	regs[7] = vmin;
	regs[8] = FFB_REG_VCLIPMAX;	regs[9] = vmax;
	regs[10] = FFB_REG_FBC;		regs[11] = ffb_effective_fbc(ctx);
	return ffb_wregs(fdev, regs, 6);
}

/*
 * Pick hits belong to the context of the occlusion query: other rendering
 * runs with pick disabled, a hit so far is kept in the context.
 */
int ffb_pick_suspend(struct ffb_device *fdev)
{
	struct ffb_ctx *ctx = fdev->pick_ctx;
	int ret;

	if (!ctx)
		return 0;
	fdev->pick_ctx = NULL;
	ret = ffb_wait_idle(fdev);
	if (ret)
		return ret;
	if ((ffb_rreg(fdev, FFB_REG_UCSR) & FFB_UCSR_PICK_HIT) == FFB_UCSR_PICK_HIT)
		ctx->pick_hit = true;
	ret = ffb_fifo_reserve(fdev, 2);
	if (ret)
		return ret;
	ffb_wreg(fdev, FFB_REG_UCSR, FFB_UCSR_PICK_CLEAR);
	ffb_wreg(fdev, FFB_REG_UCSR, FFB_UCSR_PICK_DISABLE);
	return 0;
}

int ffb_pick_resume(struct ffb_device *fdev, struct ffb_ctx *ctx)
{
	int ret;

	if (!ctx->pick_active || fdev->pick_ctx == ctx)
		return 0;
	ret = ffb_pick_suspend(fdev);
	if (!ret)
		ret = ffb_wait_idle(fdev);
	if (!ret)
		ret = ffb_fifo_reserve(fdev, 2);
	if (ret)
		return ret;
	ffb_wreg(fdev, FFB_REG_UCSR, FFB_UCSR_PICK_CLEAR);
	ffb_wreg(fdev, FFB_REG_UCSR, FFB_UCSR_PICK_ENABLE);
	fdev->pick_ctx = ctx;
	return 0;
}

/* Reload the complete register state of a context, like a DRI1 switch */
int ffb_ctx_restore(struct ffb_device *fdev, struct ffb_ctx *ctx)
{
	unsigned int i;
	int ret;

	fdev->hw_ctx = NULL;
	ret = ffb_pick_suspend(fdev);
	if (ret)
		return ret;

	ret = ffb_write_list(fdev, ctx, ffb_state_regs,
			     ARRAY_SIZE(ffb_state_regs));
	if (!ret && fdev->board != FFB_BOARD_FFB1)
		ret = ffb_write_list(fdev, ctx, ffb2_state_regs,
				     ARRAY_SIZE(ffb2_state_regs));
	if (!ret && (fdev->caps & FFB_CAP_STENCIL))
		ret = ffb_write_list(fdev, ctx, ffb_stencil_regs,
				     ARRAY_SIZE(ffb_stencil_regs));
	if (!ret && fdev->float_ctx != ctx)
		ret = ffb_afb_restore(fdev, ctx);
	if (!ret && ffb_afb_floats(fdev))
		ret = ffb_write_list(fdev, ctx, ffb_afb_state_regs,
				     ARRAY_SIZE(ffb_afb_state_regs));
	if (ret)
		return ret;

	/*
	 * Stencil stays disabled.  FFB2+ does not update the stencil control
	 * of buffer C, which has to be written raw with FBC selecting it.
	 */
	if (fdev->board == FFB_BOARD_FFB2PLUS) {
		const u32 stencilctl = 0x33300000;
		const u32 regs[] = {
			FFB_REG_STENCIL, 0xf0000000,
			FFB_REG_STENCILCTL, stencilctl,
			FFB_REG_FBC, FFB_FBC_WB_C,
			FFB_REG_RAWSTENCILCTL, stencilctl | 0x80000,
		};

		ret = ffb_wregs(fdev, regs, ARRAY_SIZE(regs) / 2);
		if (ret)
			return ret;
	}

	ret = ffb_fifo_reserve(fdev, 32);
	if (ret)
		return ret;
	for (i = 0; i < 32; i++)
		ffb_wreg(fdev, FFB_REG_PATTERN(i),
			 ctx->regs[FFB_REG_IDX(FFB_REG_PATTERN(i))]);

	ret = ffb_apply_binding(fdev, ctx);
	if (!ret)
		ret = ffb_pick_resume(fdev, ctx);
	if (!ret)
		fdev->hw_ctx = ctx;
	return ret;
}

#undef R

static u32 ffb_fbc_rb(u32 plane)
{
	return (plane + 1) << FFB_FBC_RB_SHIFT;
}

static u32 ffb_fbc_wb(u32 plane)
{
	return 1U << (FFB_FBC_WB_SHIFT + plane);
}

/* Raw state for CPU frame buffer access, writes are WID tested */
static int ffb_raw_setup(struct ffb_device *fdev, u32 fbc, u32 ppc, u32 wid,
			 u32 pmask)
{
	const u32 regs[] = {
		FFB_REG_PPC, ppc,
		FFB_REG_FBC, fbc,
		FFB_REG_WID, wid,
		FFB_REG_XCLIP, FFB_XCLIP_TEST_ALWAYS,
		FFB_REG_CMP, FFB_CMP_WID,
		FFB_REG_MATCHAB, FFB_MATCHAB_WID,
		FFB_REG_ROP, FFB_ROP_ALL_NEW,
		FFB_REG_PMASK, pmask,
		FFB_REG_XPMASK, 0,
		FFB_REG_ZPMASK, 0x0fffffff,
		/* the view clip limits raw rectangles despite VCE_DISABLE */
		FFB_REG_VCLIPMIN, 0,
		FFB_REG_VCLIPMAX, 0x7fff7fff,
	};
	int ret;

	fdev->hw_ctx = NULL;
	ret = ffb_pick_suspend(fdev);
	if (!ret)
		ret = ffb_wregs(fdev, regs, ARRAY_SIZE(regs) / 2);
	if (!ret)
		ret = ffb_wait_idle(fdev);
	return ret;
}

static void __iomem *ffb_sfb_addr(struct ffb_device *fdev, s32 x, s32 y)
{
	return fdev->sfb32 + ((unsigned long)y << FFB_SFB_STRIDE_SHIFT) +
	       ((unsigned long)x << 2);
}

/*
 * A row of SFB32 pixels, two per bus transaction where 8 byte aligned
 * (big endian: the first pixel is the high word)
 */
static void ffb_sfb_read_row(const void __iomem *s, u32 *buf, s32 w)
{
	s32 i = 0;

	if (((unsigned long)s & 4) && w)
		buf[i++] = __raw_readl(s);
	for (; i + 1 < w; i += 2) {
		u64 v = __raw_readq(s + 4 * i);

		buf[i] = v >> 32;
		buf[i + 1] = v;
	}
	if (i < w)
		buf[i] = __raw_readl(s + 4 * i);
}

static void ffb_sfb_write_row(void __iomem *d, const u32 *buf, s32 w)
{
	s32 i = 0;

	if (((unsigned long)d & 4) && w) {
		__raw_writel(buf[0], d);
		i = 1;
	}
	for (; i + 1 < w; i += 2)
		__raw_writeq((u64)buf[i] << 32 | buf[i + 1], d + 4 * i);
	if (i < w)
		__raw_writel(buf[i], d + 4 * i);
}

/*
 * Fast fills, Sun's afb_fast_fill with the standard resolution parameters
 * of the X driver's ffb_fastfill_parms (see tools/afb-poke.c zfill): the
 * block fill writes the enabled planes, the page fill all of every plane
 * in WB including X, which then takes the window's WID.  Neither honors
 * the plane masks, the WID test or the clips.
 */
#define FFB_DRAWOP_FASTFILL	0x09
#define FFB_BY_PAGE		1
#define FFB_BY_BLOCK		2
#define FFB_BY_COLOR_BLK	3
#define FFB_BY_COLOR_PAGE	4
#define FFB_FF_SMALL		0xc0	/* fewer pixels: rectangle */
#define FFB_PF_SMALL		0x1400	/* fewer page aligned pixels: block */
#define FFB_PF_W		80
#define FFB_PF_H		16
/* Sun's clear PPC 0x699ff with X from the WID register */
#define FFB_PPC_FILL		0x699f7
#define FFB_FBC_RGB_WRITE	0x2a	/* upper bit of each RGBE field */

enum { FFB_FILL_RECT, FFB_FILL_BLOCK, FFB_FILL_PAGE };

static int ffb_fastfill = FFB_FILL_PAGE;
module_param_named(fastfill, ffb_fastfill, int, 0644);
MODULE_PARM_DESC(fastfill, "Elite3D clears: 0 rectangles, 1 block fills, 2 also page fills (default 2)");

#define CR(off)	ctx->regs[FFB_REG_IDX(off)]

/* A fill equals the rectangle when it overwrites with constants */
static int ffb_fill_mode(const struct ffb_device *fdev, const struct ffb_ctx *ctx)
{
	const u32 fbc = CR(FFB_REG_FBC), ppc = CR(FFB_REG_PPC);
	const bool rgb = fbc & FFB_FBC_RGB_WRITE, z = fbc & FFB_FBC_ZE_ON;
	const bool y = fbc & FFB_FBC_YE_ON;
	u32 wb = fbc & FFB_FBC_WB_MASK;

	if (!(fdev->caps & FFB_CAP_FAST_FILL) || !ctx->bind.unobscured ||
	    (fbc & FFB_FBC_WE_MASK) != FFB_FBC_WE_FORCEON ||
	    (ppc & FFB_PPC_ACE_MASK) != FFB_PPC_ACE_DISABLE ||
	    (ppc & FFB_PPC_DCE_MASK) != FFB_PPC_DCE_DISABLE ||
	    (ppc & FFB_PPC_ABE_MASK) != FFB_PPC_ABE_DISABLE ||
	    (ppc & FFB_PPC_APE_MASK) != FFB_PPC_APE_DISABLE ||
	    CR(FFB_REG_XCLIP) != FFB_XCLIP_TEST_ALWAYS ||
	    (CR(FFB_REG_CMP) & ~(0xffU << FFB_CMP_MATCHAB_SHIFT)) !=
	    (FFB_CMP_WID & ~(0xffU << FFB_CMP_MATCHAB_SHIFT)))
		return FFB_FILL_RECT;
	if (rgb && ((ppc & FFB_PPC_CS_CONST) != FFB_PPC_CS_CONST ||
		    (CR(FFB_REG_ROP) & 0xffffff) != FFB_ROP_ALL_NEW ||
		    (CR(FFB_REG_PMASK) & 0xffffff) != 0xffffff))
		return FFB_FILL_RECT;
	if (z && ((ppc & FFB_PPC_ZS_CONST) != FFB_PPC_ZS_CONST ||
		  (CR(FFB_REG_ZPMASK) & 0x0fffffff) != 0x0fffffff))
		return FFB_FILL_RECT;
	if (y && ((ppc & FFB_PPC_YS_MASK) != FFB_PPC_YS_CONST ||
		  (CR(FFB_REG_YPMASK) & 0xf) != 0xf))
		return FFB_FILL_RECT;
	/* the stencil function passes, Y is replaced where written */
	if (fdev->caps & FFB_CAP_STENCIL) {
		u32 sc = CR(FFB_REG_STENCILCTL) & ~FFB_STENCILCTL_RSVD;

		if (sc != FFB_STENCILCTL_REPLACE &&
		    (y || sc != FFB_STENCILCTL_OFF))
			return FFB_FILL_RECT;
	}

	/* page fills write every bound plane completely */
	if ((wb & (FFB_FBC_WB_A | FFB_FBC_WB_B)) &&
	    (fbc & FFB_FBC_RGB_WRITE) != FFB_FBC_RGB_WRITE)
		return FFB_FILL_BLOCK;
	if ((wb & FFB_FBC_WB_C) && !(z && y))
		return FFB_FILL_BLOCK;
	return FFB_FILL_PAGE;
}

/* Prime the color block, with the page also the color page */
static int ffb_fill_prime(struct ffb_device *fdev, const struct ffb_ctx *ctx,
			  bool page)
{
	const u32 regs[] = {
		FFB_REG_FG, CR(FFB_REG_FG),
		FFB_REG_DRAWOP, FFB_DRAWOP_FASTFILL,
		FFB_REG_BY, FFB_BY_COLOR_BLK,
		FFB_REG_DY, 0,
		FFB_REG_DX, 0,
		FFB_REG_BH, 4,
		FFB_REG_BW, 0x20,
		FFB_REG_BY, FFB_BY_COLOR_PAGE,
		FFB_REG_DY, 0,
		FFB_REG_DX, 0,
		FFB_REG_BH, FFB_PF_H,
		FFB_REG_BW, 4 * FFB_PF_W,
	};

	return ffb_wregs(fdev, regs, page ? 12 : 7);
}

/* Block fill: DX/DY unaligned, the alignment remainder added to BH and BX */
static int ffb_fill_block(struct ffb_device *fdev, s32 x, s32 y, s32 w, s32 h,
			  bool go)
{
	const u32 regs[] = {
		FFB_REG_BY, FFB_BY_BLOCK,
		FFB_REG_DY, y,
		FFB_REG_DX, x,
		FFB_REG_BH, h + (y & 3),
		go ? FFB_REG_BX : FFB_REG_BW, w + (x & 7),
	};

	return ffb_wregs(fdev, regs, ARRAY_SIZE(regs) / 2);
}

/*
 * Page fill of the page aligned part, then the border strips exactly as
 * Sun's page_fill_std: left, right, top, bottom, the color block primed
 * again, all but the last strip end in BW, the last one in BX.
 */
static int ffb_fill_page(struct ffb_device *fdev, s32 x, s32 y, s32 w, s32 h,
			 s32 px0, s32 py0, s32 pw, s32 ph)
{
	const u32 page[] = {
		FFB_REG_BY, FFB_BY_PAGE,
		FFB_REG_DY, py0,
		FFB_REG_DX, px0,
		FFB_REG_BH, ph,
		FFB_REG_BX, pw,
	};
	const u32 reprime[] = {
		FFB_REG_BY, FFB_BY_COLOR_BLK,
		FFB_REG_DY, 0,
		FFB_REG_DX, 0,
		FFB_REG_BH, 4,
		FFB_REG_BW, 0x20,
	};
	s32 sx[4], sy[4], sw[4], sh[4];
	int n = 0, i, ret;

	ret = ffb_wregs(fdev, page, ARRAY_SIZE(page) / 2);
	if (ret)
		return ret;
	if (px0 > x) {
		sx[n] = x; sy[n] = y; sw[n] = px0 - x; sh[n++] = h;
	}
	if (x + w > px0 + pw) {
		sx[n] = px0 + pw; sy[n] = y; sw[n] = x + w - px0 - pw; sh[n++] = h;
	}
	if (py0 > y) {
		sx[n] = px0; sy[n] = y; sw[n] = pw; sh[n++] = py0 - y;
	}
	if (y + h > py0 + ph) {
		sx[n] = px0; sy[n] = py0 + ph; sw[n] = pw; sh[n++] = y + h - py0 - ph;
	}
	if (!n)
		return 0;
	ret = ffb_wregs(fdev, reprime, ARRAY_SIZE(reprime) / 2);
	for (i = 0; i < n && !ret; i++)
		ret = ffb_fill_block(fdev, sx[i], sy[i], sw[i], sh[i], i + 1 == n);
	return ret;
}

/* FFB_PKT_FILL: a rectangle, or a fast fill inside an unobscured window */
int ffb_hw_fill(struct ffb_device *fdev, struct ffb_ctx *ctx,
		const struct drm_ffb_pkt_fill *pkt)
{
	s32 x1, y1, x2, y2, w, h, px0, py0, px1, py1;
	u32 vmin, vmax, fbc;
	int mode, ret;

	if (pkt->width > FFB_MAX_COORD || pkt->height > FFB_MAX_COORD ||
	    abs(pkt->x) > FFB_MAX_COORD || abs(pkt->y) > FFB_MAX_COORD)
		return -EINVAL;

	/* fast fills ignore the clips: limit to the view clip */
	ffb_clip_vclip(ctx, &vmin, &vmax);
	x1 = max_t(s32, pkt->x, vmin & 0xffff);
	y1 = max_t(s32, pkt->y, vmin >> 16);
	x2 = min_t(s32, pkt->x + (s32)pkt->width, (s32)(vmax & 0xffff) + 1);
	y2 = min_t(s32, pkt->y + (s32)pkt->height, (s32)(vmax >> 16) + 1);
	w = x2 - x1;
	h = y2 - y1;
	if (w <= 0 || h <= 0)
		return 0;

	mode = min(ffb_fill_mode(fdev, ctx), ffb_fastfill);
	if (mode != FFB_FILL_RECT && w * h < FFB_FF_SMALL)
		mode = FFB_FILL_RECT;
	px0 = DIV_ROUND_UP(x1, FFB_PF_W) * FFB_PF_W;
	px1 = x2 / FFB_PF_W * FFB_PF_W;
	py0 = ALIGN(y1, FFB_PF_H);
	py1 = ALIGN_DOWN(y2, FFB_PF_H);
	if (mode == FFB_FILL_PAGE &&
	    (px1 <= px0 || py1 <= py0 || (px1 - px0) * (py1 - py0) < FFB_PF_SMALL))
		mode = FFB_FILL_BLOCK;

	if (mode == FFB_FILL_RECT) {
		const u32 regs[] = {
			FFB_REG_DRAWOP, FFB_DRAWOP_RECTANGLE,
			FFB_REG_BY, y1,
			FFB_REG_BX, x1,
			FFB_REG_BH, h,
			FFB_REG_BW, w,
			FFB_REG_DRAWOP, CR(FFB_REG_DRAWOP),
		};

		return ffb_wregs(fdev, regs, ARRAY_SIZE(regs) / 2);
	}

	/* Like Sun's clear: the raster idle before the fill */
	ret = ffb_wait_idle(fdev);
	if (ret)
		return ret;

	/* Sun's clear state: enables 10 or 01 only, no tests, full masks */
	fbc = ffb_effective_fbc(ctx);
	{
		const u32 ufbc = CR(FFB_REG_FBC);
		const bool page = mode == FFB_FILL_PAGE;
		u32 rgbe = 0;
		int c;

		for (c = 0; c < 3; c++)
			rgbe |= (ufbc & (2U << (2 * c)) ? 2U : 1U) << (2 * c);
		fbc = (fbc & (FFB_FBC_WB_MASK | FFB_FBC_RB_MASK)) |
		      FFB_FBC_WE_FORCEON | FFB_FBC_WM_COMBINED | FFB_FBC_SB_BOTH |
		      (ufbc & FFB_FBC_ZE_ON ? FFB_FBC_ZE_ON : FFB_FBC_ZE_OFF) |
		      (ufbc & FFB_FBC_YE_ON ? FFB_FBC_YE_ON : FFB_FBC_YE_OFF) |
		      (page ? FFB_FBC_XE_ON : FFB_FBC_XE_OFF) | rgbe;
	}
	{
		const u32 regs[] = {
			FFB_REG_FBC, fbc,
			FFB_REG_PPC, FFB_PPC_FILL,
			FFB_REG_CMP, FFB_CMP_ALL_ALWAYS,
			FFB_REG_ROP, FFB_ROP_ALL_NEW,
			FFB_REG_PMASK, 0xffffffff,
			FFB_REG_YPMASK, 0xf,
			FFB_REG_ZPMASK, 0x0fffffff,
			FFB_REG_XCLIP, FFB_XCLIP_TEST_ALWAYS,
			FFB_REG_XPMASK, mode == FFB_FILL_PAGE ? 0xff : 0,
			FFB_REG_STENCILCTL, fbc & FFB_FBC_YE_ON ?
				FFB_STENCILCTL_REPLACE : FFB_STENCILCTL_OFF,
		};

		ret = ffb_wregs(fdev, regs, ARRAY_SIZE(regs) / 2 -
				!(fdev->caps & FFB_CAP_STENCIL));
	}
	if (!ret)
		ret = ffb_fill_prime(fdev, ctx, mode == FFB_FILL_PAGE);
	if (!ret)
		ret = mode == FFB_FILL_PAGE ?
		      ffb_fill_page(fdev, x1, y1, w, h, px0, py0, px1 - px0,
				    py1 - py0) :
		      ffb_fill_block(fdev, x1, y1, w, h, true);
	if (!ret) {
		const u32 regs[] = {
			FFB_REG_FBC, ffb_effective_fbc(ctx),
			FFB_REG_PPC, CR(FFB_REG_PPC),
			FFB_REG_CMP, CR(FFB_REG_CMP),
			FFB_REG_ROP, CR(FFB_REG_ROP),
			FFB_REG_PMASK, CR(FFB_REG_PMASK),
			FFB_REG_YPMASK, CR(FFB_REG_YPMASK),
			FFB_REG_ZPMASK, CR(FFB_REG_ZPMASK),
			FFB_REG_XCLIP, CR(FFB_REG_XCLIP),
			FFB_REG_XPMASK, 0,
			FFB_REG_DRAWOP, CR(FFB_REG_DRAWOP),
			FFB_REG_STENCILCTL, CR(FFB_REG_STENCILCTL),
		};

		ret = ffb_wregs(fdev, regs, ARRAY_SIZE(regs) / 2 -
				!(fdev->caps & FFB_CAP_STENCIL));
	}
	return ret;
}

#undef CR

/* SFB read-ahead along the rows, FFB2 only (the X driver; AFB locks up) */
static int ffb_sfb_read_ahead(struct ffb_device *fdev, bool on)
{
	int ret;

	if (fdev->board != FFB_BOARD_FFB2 && fdev->board != FFB_BOARD_FFB2PLUS)
		return 0;
	ret = ffb_fifo_reserve(fdev, 1);
	if (ret)
		return ret;
	ffb_wreg(fdev, FFB_REG_MER, on ? FFB_MER_EIRA : FFB_MER_DRA);
	return ffb_wait_idle(fdev);
}

struct ffb_rect {
	s32 x1, y1, x2, y2;
};

static bool ffb_rect_clip(struct ffb_rect *r, s32 x1, s32 y1, s32 x2, s32 y2)
{
	r->x1 = max(r->x1, x1);
	r->y1 = max(r->y1, y1);
	r->x2 = min(r->x2, x2);
	r->y2 = min(r->y2, y2);
	return r->x1 < r->x2 && r->y1 < r->y2;
}

static bool ffb_rect_clip_view(struct ffb_device *fdev, struct ffb_rect *r,
			       const struct ffb_view *view)
{
	return ffb_rect_clip(r, view->x, view->y,
			     view->x + (s32)view->width,
			     view->y + (s32)view->height) &&
	       ffb_rect_clip(r, 0, 0, fdev->width, fdev->height);
}

int ffb_hw_copy(struct ffb_device *fdev, struct ffb_view *src,
		struct ffb_view *dst, const struct drm_ffb_pkt_copy *copy)
{
	struct ffb_rect r;
	s32 dx, dy, row, w, step, end;
	u32 *buf, fbc;
	int ret;

	if (src->plane == FFB_PLANE_C || dst->plane == FFB_PLANE_C)
		return -EINVAL;
	if (copy->width > FFB_MAX_DIM || copy->height > FFB_MAX_DIM ||
	    abs(copy->src_x) > FFB_MAX_COORD || abs(copy->src_y) > FFB_MAX_COORD ||
	    abs(copy->dst_x) > FFB_MAX_COORD || abs(copy->dst_y) > FFB_MAX_COORD)
		return -EINVAL;

	/* Clip in destination screen coordinates against both views */
	dx = (dst->x + copy->dst_x) - (src->x + copy->src_x);
	dy = (dst->y + copy->dst_y) - (src->y + copy->src_y);
	r.x1 = dst->x + copy->dst_x;
	r.y1 = dst->y + copy->dst_y;
	r.x2 = r.x1 + (s32)copy->width;
	r.y2 = r.y1 + (s32)copy->height;
	if (!ffb_rect_clip_view(fdev, &r, dst))
		return 0;
	r.x1 -= dx; r.x2 -= dx; r.y1 -= dy; r.y2 -= dy;
	if (!ffb_rect_clip_view(fdev, &r, src))
		return 0;
	r.x1 += dx; r.x2 += dx; r.y1 += dy; r.y2 += dy;

	w = r.x2 - r.x1;
	buf = kvmalloc_array(w, sizeof(u32), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	fbc = ffb_fbc_rb(src->plane) | ffb_fbc_wb(dst->plane) | FFB_FBC_RAW |
	      FFB_FBC_RGBE_ON;
	ret = ffb_raw_setup(fdev, fbc, FFB_PPC_RAW | FFB_PPC_ZS_CONST |
			    FFB_PPC_CS_VAR, dst->wid, 0x00ffffff);
	if (ret)
		goto out;
	ret = ffb_sfb_read_ahead(fdev, true);
	if (ret)
		goto out;

	/* Rows go away from an overlapping destination */
	if (src->plane == dst->plane && dy > 0) {
		row = r.y2 - 1;
		end = r.y1 - 1;
		step = -1;
	} else {
		row = r.y1;
		end = r.y2;
		step = 1;
	}
	for (; row != end; row += step) {
		ffb_sfb_read_row(ffb_sfb_addr(fdev, r.x1 - dx, row - dy), buf, w);
		ffb_sfb_write_row(ffb_sfb_addr(fdev, r.x1, row), buf, w);
		cond_resched();
	}
	ret = ffb_sfb_read_ahead(fdev, false);
out:
	kvfree(buf);
	return ret;
}

int ffb_hw_pixels(struct ffb_device *fdev, struct ffb_view *view,
		  const struct drm_ffb_pixels *args)
{
	const bool depth = view->plane == FFB_PLANE_C;
	const bool stencil = depth && (args->flags & FFB_PIXELS_STENCIL);
	u8 __user *data = u64_to_user_ptr(args->data);
	struct ffb_rect r;
	u32 *buf, fbc, ppc;
	s32 x0, y0, row;
	int ret;

	if (args->width > view->width || args->height > view->height ||
	    args->x < 0 || args->y < 0 ||
	    args->x > (s32)(view->width - args->width) ||
	    args->y > (s32)(view->height - args->height))
		return -EINVAL;
	if (!args->width || !args->height)
		return 0;
	if (args->stride < args->width * 4)
		return -EINVAL;

	x0 = view->x + args->x;
	y0 = view->y + args->y;
	buf = kvmalloc_array(args->width, sizeof(u32), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	fbc = ffb_fbc_rb(view->plane) | ffb_fbc_wb(view->plane) |
	      FFB_FBC_WM_COMBINED | FFB_FBC_SB_BOTH;
	ppc = FFB_PPC_RAW | (depth ? FFB_PPC_ZS_VAR | FFB_PPC_CS_CONST :
				     FFB_PPC_ZS_CONST | FFB_PPC_CS_VAR);
	if (args->op == FFB_PIXELS_READ)
		fbc |= FFB_FBC_DISABLED;
	else if (stencil)
		fbc |= FFB_FBC_WE_FORCEON | FFB_FBC_ZE_OFF | FFB_FBC_YE_ON |
		       FFB_FBC_XE_OFF | FFB_FBC_RGBE_OFF;
	else if (depth)
		fbc |= FFB_FBC_WE_FORCEON | FFB_FBC_ZE_ON | FFB_FBC_YE_OFF |
		       FFB_FBC_XE_OFF | FFB_FBC_RGBE_OFF;
	else
		fbc |= FFB_FBC_RAW | FFB_FBC_RGBE_ON;

	ret = ffb_raw_setup(fdev, fbc, ppc, view->wid,
			    depth ? 0xffffffff : 0x00ffffff);
	if (!ret && stencil) {
		/* Y of the written words replaces the stencil value */
		const u32 regs[] = {
			FFB_REG_PPC, (FFB_PPC_RAW & ~FFB_PPC_YS_MASK) |
				     FFB_PPC_YS_VAR | FFB_PPC_ZS_CONST |
				     FFB_PPC_CS_CONST,
			FFB_REG_STENCIL, FFB_STENCIL_DEFAULT,
			FFB_REG_STENCILCTL, FFB_STENCILCTL_REPLACE,
			FFB_REG_YPMASK, 0xf,
		};

		ret = ffb_wregs(fdev, regs, ARRAY_SIZE(regs) / 2);
		if (!ret)
			ret = ffb_wait_idle(fdev);
	}
	if (!ret && args->op == FFB_PIXELS_READ)
		ret = ffb_sfb_read_ahead(fdev, true);
	if (ret)
		goto out;

	r.x1 = x0;
	r.y1 = y0;
	r.x2 = x0 + (s32)args->width;
	r.y2 = y0 + (s32)args->height;
	if (!ffb_rect_clip(&r, 0, 0, fdev->width, fdev->height))
		memset(&r, 0, sizeof(r));

	for (row = 0; row < (s32)args->height; row++) {
		s32 y = y0 + row;
		bool visible = y >= r.y1 && y < r.y2;
		u8 __user *line = data + (size_t)row * args->stride;

		if (args->op == FFB_PIXELS_READ) {
			memset(buf, 0, args->width * 4);
			if (visible)
				ffb_sfb_read_row(ffb_sfb_addr(fdev, r.x1, y),
						 buf + r.x1 - x0, r.x2 - r.x1);
			if (copy_to_user(line, buf, args->width * 4)) {
				ret = -EFAULT;
				break;
			}
		} else if (visible) {
			void __iomem *d = ffb_sfb_addr(fdev, r.x1, y);

			if (copy_from_user(buf, line, args->width * 4)) {
				ret = -EFAULT;
				break;
			}
			ffb_sfb_write_row(d, buf + r.x1 - x0, r.x2 - r.x1);
		}
		cond_resched();
	}
	if (args->op == FFB_PIXELS_READ) {
		int err = ffb_sfb_read_ahead(fdev, false);

		if (!ret)
			ret = err;
	}
out:
	kvfree(buf);
	return ret;
}

int ffb_hw_paint_wid(struct ffb_device *fdev, const struct drm_clip_rect *rects,
		     u32 nr_rects, u32 wid, u32 planes)
{
	u32 fbc = FFB_FBC_RB_A | FFB_FBC_WE_FORCEON | FFB_FBC_WM_COMBINED |
		  FFB_FBC_SB_BOTH | FFB_FBC_XE_ON | FFB_FBC_RGBE_OFF |
		  FFB_FBC_ZE_OFF | FFB_FBC_YE_OFF;
	u32 i;
	int ret;

	if (planes & FFB_PAINT_PLANE_A)
		fbc |= FFB_FBC_WB_A;
	if (planes & FFB_PAINT_PLANE_B)
		fbc |= FFB_FBC_WB_B;

	{
		const u32 regs[] = {
			FFB_REG_PPC, FFB_PPC_RAW | FFB_PPC_ZS_CONST |
				     FFB_PPC_CS_CONST,
			FFB_REG_FBC, fbc,
			FFB_REG_WID, wid,
			FFB_REG_XPMASK, 0xff,
			FFB_REG_CMP, 0x80808080,
			FFB_REG_ROP, FFB_ROP_ALL_NEW,
			FFB_REG_PMASK, 0xffffffff,
			FFB_REG_DRAWOP, FFB_DRAWOP_RECTANGLE,
			FFB_REG_XCLIP, FFB_XCLIP_TEST_ALWAYS,
			FFB_REG_VCLIPMIN, 0,
			FFB_REG_VCLIPMAX, 0x7fff7fff,
		};

		fdev->hw_ctx = NULL;
		ret = ffb_pick_suspend(fdev);
		if (!ret)
			ret = ffb_wregs(fdev, regs, ARRAY_SIZE(regs) / 2);
		if (ret)
			return ret;
	}

	for (i = 0; i < nr_rects; i++) {
		struct ffb_rect r = {
			rects[i].x1, rects[i].y1, rects[i].x2, rects[i].y2
		};

		if (!ffb_rect_clip(&r, 0, 0, fdev->width, fdev->height))
			continue;
		ret = ffb_fifo_reserve(fdev, 4);
		if (ret)
			return ret;
		ffb_wreg(fdev, FFB_REG_BY, r.y1);
		ffb_wreg(fdev, FFB_REG_BX, r.x1);
		ffb_wreg(fdev, FFB_REG_BH, r.y2 - r.y1);
		ffb_wreg(fdev, FFB_REG_BW, r.x2 - r.x1);
	}
	return ffb_wait_idle(fdev);
}
