/* mga_submit.c -- Command submission for MGA 1064SG/2164W/G200/G400 -*- linux-c -*-
 * Created: Thu Jan 27 02:53:43 2000 by jhartmann@precisioninsight.com
 *
 * Copyright 1999 Precision Insight, Inc., Cedar Park, Texas.
 * Copyright 2000 VA Linux Systems, Inc., Sunnyvale, California.
 * Copyright 2026 René Rebe <rene@exactco.de>
 * All Rights Reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the next
 * paragraph) shall be included in all copies or substantial portions of the
 * Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * VA LINUX SYSTEMS AND/OR ITS SUPPLIERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors:
 *    Jeff Hartmann <jhartmann@valinux.com>
 *    Keith Whitwell <keith@tungstengraphics.com>
 *
 * Rewritten by:
 *    Gareth Hughes <gareth@valinux.com>
 */

#include <linux/dma-resv.h>
#include <linux/log2.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_drv.h>
#include <drm/drm_exec.h>

#include "mga_drv.h"

#define MGA_UPLOAD_CONTEXT	0x1
#define MGA_UPLOAD_TEX0		0x2
#define MGA_UPLOAD_TEX1		0x4

struct mga_submit_bo {
	struct drm_gem_object *gem;
	struct mga_bo *bo;		/* NULL for a vertex buffer object */
	struct mga_vtx_obj *vtx;	/* MGA_GEM_DOMAIN_VERTEX */
	u32 flags;
	u32 offset;		/* VRAM or AGP bus address once validated */
	bool agp;		/* placed in AGP memory */
	bool vram_only;		/* used other than as texture */
};

struct mga_tex_regs {
	u32 texorg[5];
	u32 texctl;
	u32 texctl2;
	u32 texfilter;
	u32 texbordercol;
	u32 texwidth;
	u32 texheight;
};

struct mga_submit {
	struct mga_device *mdev;
	struct mga_submit_bo *bos;
	u32 nr_bos;
	bool emit;

	struct drm_mga_pkt_context ctx;
	bool ctx_valid;
	u32 dstorg;		/* 1064SG/2164W: YDSTORG in pixels */
	u32 zorg;
	struct mga_tex_regs tex[2];
	u32 pipe;
	u32 dirty;
	struct drm_mga_pkt_clip clip;
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define MGA_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->mdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

static bool mga_is_g400(struct mga_device *mdev)
{
	return mdev->chipset >= MGA_CARD_TYPE_G400;
}

/* ================================================================
 * DMA hardware state programming functions
 */

static void mga_emit_clip_rect(struct mga_submit *s)
{
	struct mga_device *mdev = s->mdev;
	struct drm_mga_pkt_clip *box = &s->clip;
	unsigned int pitch = s->ctx.pitch;

	/* The clipper compares linear addresses including the origin */
	if (mga_is_storm(mdev)) {
		DMA_BLOCK(MGA_DMAPAD, 0x00000000,
			  MGA_CXBNDRY, ((box->x2 - 1) << 16) | box->x1,
			  MGA_YTOP, box->y1 * pitch + s->dstorg,
			  MGA_YBOT, (box->y2 - 1) * pitch + s->dstorg);
		return;
	}

	/* Force reset of DWGCTL on G400 (eliminates clip disable bit).
	 */
	if (mga_is_g400(mdev)) {
		DMA_BLOCK(MGA_DWGCTL, s->ctx.dwgctl,
			  MGA_LEN + MGA_EXEC, 0x80000000,
			  MGA_DWGCTL, s->ctx.dwgctl,
			  MGA_LEN + MGA_EXEC, 0x80000000);
	}
	DMA_BLOCK(MGA_DMAPAD, 0x00000000,
		  MGA_CXBNDRY, ((box->x2 - 1) << 16) | box->x1,
		  MGA_YTOP, box->y1 * pitch, MGA_YBOT, (box->y2 - 1) * pitch);
}

static void mga_storm_emit_context(struct mga_submit *s)
{
	struct mga_device *mdev = s->mdev;
	struct drm_mga_pkt_context *ctx = &s->ctx;

	DMA_BLOCK(MGA_MACCESS, ctx->maccess,
		  MGA_PITCH, ctx->pitch,
		  MGA_YDSTORG, s->dstorg, MGA_ZORG, s->zorg);
	mdev->storm_maccess = ctx->maccess;

	DMA_BLOCK(MGA_PLNWT, ctx->plnwt,
		  MGA_DWGCTL, ctx->dwgctl,
		  MGA_FCOL, ctx->fcol, MGA_DMAPAD, 0x00000000);

	mga_emit_clip_rect(s);
}

static void mga_emit_context(struct mga_submit *s)
{
	struct mga_device *mdev = s->mdev;
	struct drm_mga_pkt_context *ctx = &s->ctx;

	if (mga_is_storm(mdev)) {
		mga_storm_emit_context(s);
		return;
	}

	DMA_BLOCK(MGA_DSTORG, s->dstorg,
		  MGA_MACCESS, ctx->maccess,
		  MGA_PLNWT, ctx->plnwt, MGA_DWGCTL, ctx->dwgctl);

	DMA_BLOCK(MGA_ALPHACTRL, ctx->alphactrl,
		  MGA_FOGCOL, ctx->fogcolor,
		  MGA_WFLAG, ctx->wflag, MGA_ZORG, s->zorg);

	/* Per drawable pitch, the DRI1 X server programmed these once */
	DMA_BLOCK(MGA_PITCH, ctx->pitch,
		  MGA_YDSTORG, 0x00000000,
		  MGA_SRCORG, s->dstorg, MGA_DMAPAD, 0x00000000);

	if (mga_is_g400(mdev)) {
		DMA_BLOCK(MGA_WFLAG1, ctx->wflag,
			  MGA_TDUALSTAGE0, ctx->tdualstage0,
			  MGA_TDUALSTAGE1, ctx->tdualstage1, MGA_FCOL, ctx->fcol);

		DMA_BLOCK(MGA_STENCIL, ctx->stencil,
			  MGA_STENCILCTL, ctx->stencilctl,
			  MGA_DMAPAD, 0x00000000, MGA_DMAPAD, 0x00000000);
	} else {
		DMA_BLOCK(MGA_FCOL, ctx->fcol,
			  MGA_DMAPAD, 0x00000000,
			  MGA_DMAPAD, 0x00000000, MGA_DMAPAD, 0x00000000);
	}
}

static void mga_storm_emit_tex0(struct mga_submit *s)
{
	struct mga_device *mdev = s->mdev;
	struct mga_tex_regs *tex = &s->tex[0];

	DMA_BLOCK(MGA_TEXORG, tex->texorg[0],
		  MGA_TEXCTL, tex->texctl,
		  MGA_TEXWIDTH, tex->texwidth, MGA_TEXHEIGHT, tex->texheight);

	DMA_BLOCK(MGA_TEXTRANS, 0x0000ffff,
		  MGA_DMAPAD, 0x00000000,
		  MGA_DMAPAD, 0x00000000, MGA_DMAPAD, 0x00000000);
}

static void mga_g200_emit_tex0(struct mga_submit *s)
{
	struct mga_device *mdev = s->mdev;
	struct mga_tex_regs *tex = &s->tex[0];

	DMA_BLOCK(MGA_TEXCTL2, tex->texctl2,
		  MGA_TEXCTL, tex->texctl,
		  MGA_TEXFILTER, tex->texfilter,
		  MGA_TEXBORDERCOL, tex->texbordercol);

	DMA_BLOCK(MGA_TEXORG, tex->texorg[0],
		  MGA_TEXORG1, tex->texorg[1],
		  MGA_TEXORG2, tex->texorg[2], MGA_TEXORG3, tex->texorg[3]);

	DMA_BLOCK(MGA_TEXORG4, tex->texorg[4],
		  MGA_TEXWIDTH, tex->texwidth,
		  MGA_TEXHEIGHT, tex->texheight, MGA_WR24, tex->texwidth);

	DMA_BLOCK(MGA_WR34, tex->texheight,
		  MGA_TEXTRANS, 0x0000ffff,
		  MGA_TEXTRANSHIGH, 0x0000ffff, MGA_DMAPAD, 0x00000000);
}

static void mga_g400_emit_tex0(struct mga_submit *s)
{
	struct mga_device *mdev = s->mdev;
	struct mga_tex_regs *tex = &s->tex[0];

	DMA_BLOCK(MGA_TEXCTL2, tex->texctl2 | MGA_G400_TC2_MAGIC,
		  MGA_TEXCTL, tex->texctl,
		  MGA_TEXFILTER, tex->texfilter,
		  MGA_TEXBORDERCOL, tex->texbordercol);

	DMA_BLOCK(MGA_TEXORG, tex->texorg[0],
		  MGA_TEXORG1, tex->texorg[1],
		  MGA_TEXORG2, tex->texorg[2], MGA_TEXORG3, tex->texorg[3]);

	DMA_BLOCK(MGA_TEXORG4, tex->texorg[4],
		  MGA_TEXWIDTH, tex->texwidth,
		  MGA_TEXHEIGHT, tex->texheight, MGA_WR49, 0x00000000);

	DMA_BLOCK(MGA_WR57, 0x00000000,
		  MGA_WR53, 0x00000000,
		  MGA_WR61, 0x00000000, MGA_WR52, MGA_G400_WR_MAGIC);

	DMA_BLOCK(MGA_WR60, MGA_G400_WR_MAGIC,
		  MGA_WR54, tex->texwidth | MGA_G400_WR_MAGIC,
		  MGA_WR62, tex->texheight | MGA_G400_WR_MAGIC,
		  MGA_DMAPAD, 0x00000000);

	DMA_BLOCK(MGA_DMAPAD, 0x00000000,
		  MGA_DMAPAD, 0x00000000,
		  MGA_TEXTRANS, 0x0000ffff, MGA_TEXTRANSHIGH, 0x0000ffff);
}

static void mga_g400_emit_tex1(struct mga_submit *s)
{
	struct mga_device *mdev = s->mdev;
	struct mga_tex_regs *tex = &s->tex[1];

	DMA_BLOCK(MGA_TEXCTL2, (tex->texctl2 |
				MGA_MAP1_ENABLE |
				MGA_G400_TC2_MAGIC),
		  MGA_TEXCTL, tex->texctl,
		  MGA_TEXFILTER, tex->texfilter,
		  MGA_TEXBORDERCOL, tex->texbordercol);

	DMA_BLOCK(MGA_TEXORG, tex->texorg[0],
		  MGA_TEXORG1, tex->texorg[1],
		  MGA_TEXORG2, tex->texorg[2], MGA_TEXORG3, tex->texorg[3]);

	DMA_BLOCK(MGA_TEXORG4, tex->texorg[4],
		  MGA_TEXWIDTH, tex->texwidth,
		  MGA_TEXHEIGHT, tex->texheight, MGA_WR49, 0x00000000);

	DMA_BLOCK(MGA_WR57, 0x00000000,
		  MGA_WR53, 0x00000000,
		  MGA_WR61, 0x00000000,
		  MGA_WR52, tex->texwidth | MGA_G400_WR_MAGIC);

	DMA_BLOCK(MGA_WR60, tex->texheight | MGA_G400_WR_MAGIC,
		  MGA_TEXTRANS, 0x0000ffff,
		  MGA_TEXTRANSHIGH, 0x0000ffff,
		  MGA_TEXCTL2, tex->texctl2 | MGA_G400_TC2_MAGIC);
}

static void mga_g200_emit_pipe(struct mga_submit *s)
{
	struct mga_device *mdev = s->mdev;
	unsigned int pipe = s->pipe;

	DMA_BLOCK(MGA_WIADDR, MGA_WMODE_SUSPEND,
		  MGA_WVRTXSZ, 0x00000007,
		  MGA_WFLAG, 0x00000000, MGA_WR24, 0x00000000);

	DMA_BLOCK(MGA_WR25, 0x00000100,
		  MGA_WR34, 0x00000000,
		  MGA_WR42, 0x0000ffff, MGA_WR60, 0x0000ffff);

	/* Padding required due to hardware bug.
	 */
	DMA_BLOCK(MGA_DMAPAD, 0xffffffff,
		  MGA_DMAPAD, 0xffffffff,
		  MGA_DMAPAD, 0xffffffff,
		  MGA_WIADDR, (mdev->warp_pipe_phys[pipe] |
			       MGA_WMODE_START | mdev->wagp_enable));
}

static void mga_g400_emit_pipe(struct mga_submit *s)
{
	struct mga_device *mdev = s->mdev;
	unsigned int pipe = s->pipe;

	DMA_BLOCK(MGA_WIADDR2, MGA_WMODE_SUSPEND,
		  MGA_DMAPAD, 0x00000000,
		  MGA_DMAPAD, 0x00000000, MGA_DMAPAD, 0x00000000);

	if (pipe & MGA_T2) {
		DMA_BLOCK(MGA_WVRTXSZ, 0x00001e09,
			  MGA_DMAPAD, 0x00000000,
			  MGA_DMAPAD, 0x00000000, MGA_DMAPAD, 0x00000000);

		DMA_BLOCK(MGA_WACCEPTSEQ, 0x00000000,
			  MGA_WACCEPTSEQ, 0x00000000,
			  MGA_WACCEPTSEQ, 0x00000000,
			  MGA_WACCEPTSEQ, 0x1e000000);
	} else {
		/* Unknown previous pipe after reset or MMIO use counts as T2 */
		if (mdev->warp_pipe & MGA_T2) {
			/* Flush the WARP pipe */
			DMA_BLOCK(MGA_YDST, 0x00000000,
				  MGA_FXLEFT, 0x00000000,
				  MGA_FXRIGHT, 0x00000001,
				  MGA_DWGCTL, MGA_DWGCTL_FLUSH);

			DMA_BLOCK(MGA_LEN + MGA_EXEC, 0x00000001,
				  MGA_DWGSYNC, MGA_SYNC_TAG(mdev->seq_queued &
							    MGA_SYNC_SEQ_MASK),
				  MGA_TEXCTL2, MGA_G400_TC2_MAGIC,
				  MGA_LEN + MGA_EXEC, 0x00000000);

			DMA_BLOCK(MGA_TEXCTL2, (MGA_DUALTEX |
						MGA_G400_TC2_MAGIC),
				  MGA_LEN + MGA_EXEC, 0x00000000,
				  MGA_TEXCTL2, MGA_G400_TC2_MAGIC,
				  MGA_DMAPAD, 0x00000000);
		}

		DMA_BLOCK(MGA_WVRTXSZ, 0x00001807,
			  MGA_DMAPAD, 0x00000000,
			  MGA_DMAPAD, 0x00000000, MGA_DMAPAD, 0x00000000);

		DMA_BLOCK(MGA_WACCEPTSEQ, 0x00000000,
			  MGA_WACCEPTSEQ, 0x00000000,
			  MGA_WACCEPTSEQ, 0x00000000,
			  MGA_WACCEPTSEQ, 0x18000000);
	}

	DMA_BLOCK(MGA_WFLAG, 0x00000000,
		  MGA_WFLAG1, 0x00000000,
		  MGA_WR56, MGA_G400_WR56_MAGIC, MGA_DMAPAD, 0x00000000);

	DMA_BLOCK(MGA_WR49, 0x00000000,	/* tex0              */
		  MGA_WR57, 0x00000000,	/* tex0              */
		  MGA_WR53, 0x00000000,	/* tex1              */
		  MGA_WR61, 0x00000000);	/* tex1              */

	DMA_BLOCK(MGA_WR54, MGA_G400_WR_MAGIC,	/* tex0 width        */
		  MGA_WR62, MGA_G400_WR_MAGIC,	/* tex0 height       */
		  MGA_WR52, MGA_G400_WR_MAGIC,	/* tex1 width        */
		  MGA_WR60, MGA_G400_WR_MAGIC);	/* tex1 height       */

	/* Padding required due to hardware bug */
	DMA_BLOCK(MGA_DMAPAD, 0xffffffff,
		  MGA_DMAPAD, 0xffffffff,
		  MGA_DMAPAD, 0xffffffff,
		  MGA_WIADDR2, (mdev->warp_pipe_phys[pipe] |
				MGA_WMODE_START | mdev->wagp_enable));
}

/* Worst case number of DMA blocks emitted by mga_emit_state() */
#define MGA_STATE_BLOCKS	(10 + 5 + 6 + 5)

/* The G200 WARP starts a pipe only on an idle engine (WIADDR start mode):
 * a pipe change ends the batch and waits for it first
 */
static int mga_pipe_ready(struct mga_submit *s)
{
	struct mga_device *mdev = s->mdev;
	int ret;

	if (!s->emit || mga_is_storm(mdev) || mga_is_g400(mdev) ||
	    s->pipe == mdev->warp_pipe || mdev->warp_pipe == ~0u)
		return 0;
	ret = mga_ring_kick(mdev);
	if (ret)
		return ret;
	return mga_wait_idle_locked(mdev);
}

static void mga_emit_state(struct mga_submit *s)
{
	struct mga_device *mdev = s->mdev;
	bool multitex = s->pipe & MGA_T2;

	if (mga_is_storm(mdev)) {
		if (s->dirty & MGA_UPLOAD_CONTEXT)
			mga_storm_emit_context(s);
		if (s->dirty & MGA_UPLOAD_TEX0)
			mga_storm_emit_tex0(s);
		s->dirty &= ~(MGA_UPLOAD_CONTEXT | MGA_UPLOAD_TEX0);
		return;
	}

	if (s->pipe != mdev->warp_pipe) {
		if (mga_is_g400(mdev))
			mga_g400_emit_pipe(s);
		else
			mga_g200_emit_pipe(s);
		mdev->warp_pipe = s->pipe;
	}

	if (s->dirty & MGA_UPLOAD_CONTEXT) {
		mga_emit_context(s);
		s->dirty &= ~MGA_UPLOAD_CONTEXT;
	}

	if (s->dirty & MGA_UPLOAD_TEX0) {
		if (mga_is_g400(mdev))
			mga_g400_emit_tex0(s);
		else
			mga_g200_emit_tex0(s);
		s->dirty &= ~MGA_UPLOAD_TEX0;
	}

	if ((s->dirty & MGA_UPLOAD_TEX1) && multitex) {
		mga_g400_emit_tex1(s);
		s->dirty &= ~MGA_UPLOAD_TEX1;
	}
}

/* Wait for drawing to finish, tags of completed batches keep fences intact */
static void mga_emit_dwgsync(struct mga_submit *s)
{
	struct mga_device *mdev = s->mdev;
	u32 tag = MGA_SYNC_TAG(mdev->seq_queued & MGA_SYNC_SEQ_MASK);

	/* The 1064SG/2164W draw in order without a separate setup engine */
	if (mga_is_storm(mdev))
		return;

	DMA_BLOCK(MGA_DMAPAD, 0x00000000,
		  MGA_DMAPAD, 0x00000000,
		  MGA_DWGSYNC, tag, MGA_DWGSYNC, tag);
}

/* ================================================================
 * Packet validation
 */

static int mga_check_bo(struct mga_submit *s, u32 index, u32 offset,
			u64 size, u32 flags, struct mga_submit_bo **psbo)
{
	struct mga_submit_bo *sbo;

	if (index >= s->nr_bos)
		return MGA_REJECT(s, "bo index %u of %u", index, s->nr_bos);

	sbo = &s->bos[index];
	if (!sbo->bo)
		return MGA_REJECT(s, "bo %u is a vertex bo", index);
	if (!(sbo->flags & flags))
		return MGA_REJECT(s, "bo %u flags 0x%x, need 0x%x", index,
				  sbo->flags, flags);
	if ((u64)offset + size > sbo->bo->tbo.base.size)
		return MGA_REJECT(s, "bo %u access 0x%x+0x%llx beyond 0x%zx",
				  index, offset, size, sbo->bo->tbo.base.size);

	*psbo = sbo;
	return 0;
}

/* Render targets and blits only work in video memory */
static int mga_lookup_bo(struct mga_submit *s, u32 index, u32 offset,
			 u64 size, u32 flags, u32 *addr)
{
	struct mga_submit_bo *sbo;
	int ret;

	ret = mga_check_bo(s, index, offset, size, flags, &sbo);
	if (ret)
		return ret;

	sbo->vram_only = true;
	*addr = sbo->offset + offset;
	return 0;
}

/* Textures are fetched from video or AGP memory, map bits included */
static int mga_lookup_texture(struct mga_submit *s, u32 index, u32 offset,
			      u64 size, u32 *texorg)
{
	struct mga_submit_bo *sbo;
	int ret;

	ret = mga_check_bo(s, index, offset, size, MGA_SUBMIT_BO_READ, &sbo);
	if (ret)
		return ret;

	*texorg = sbo->offset + offset;
	if (sbo->agp)
		*texorg |= MGA_TEXORGMAP_SYSMEM | MGA_TEXORGACC_AGP;
	return 0;
}

static int mga_cpp_of_maccess(u32 maccess)
{
	switch (maccess & MGA_MA_PWIDTH_MASK) {
	case MGA_MA_PWIDTH_16:
		return 2;
	case MGA_MA_PWIDTH_32:
		return 4;
	default:
		return 0;
	}
}

static int mga_zcpp_of_maccess(u32 maccess)
{
	switch (maccess & MGA_MA_ZWIDTH_MASK) {
	case MGA_MA_ZWIDTH_32:
	case MGA_MA_ZWIDTH_24:
		return 4;
	default:
		return 2;
	}
}

static int mga_maccess_for_cpp(u32 cpp)
{
	switch (cpp) {
	case 1:
		return MGA_MA_PWIDTH_8;
	case 2:
		return MGA_MA_PWIDTH_16;
	case 4:
		return MGA_MA_PWIDTH_32;
	default:
		return -EINVAL;
	}
}

/* The 1064SG/2164W linearize y addresses for these pitches only */
static bool mga_storm_pitch_ok(u32 pitch)
{
	static const u16 pitches[] = {
		512, 640, 768, 800, 832, 960, 1024, 1152, 1280, 1600, 1664,
		1920, 2048
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(pitches); i++)
		if (pitch == pitches[i])
			return true;
	return false;
}

static bool mga_storm_dwgctl_ok(u32 dwgctl)
{
	u32 opcod = dwgctl & MGA_OPCOD_MASK;

	switch (dwgctl & MGA_ATYPE_MASK) {
	case MGA_ATYPE_RPL:
	case MGA_ATYPE_RSTR:
	case MGA_ATYPE_ZI:
	case MGA_ATYPE_I:
		break;
	default:
		return false;
	}
	return (opcod == MGA_OPCOD_TRAP || opcod == MGA_OPCOD_TEXTURE_TRAP) &&
	       !(dwgctl & (MGA_LINEAR | MGA_CLIPDIS));
}

/* YDSTORG is a pixel offset, ZORG a byte offset from it scaled by the Z size:
 * Z of pixel p is at zorg + p * zcpp.  A depth buffer below the color buffer
 * relies on the 24 bit address arithmetic wrapping around.
 */
static int mga_storm_context(struct mga_submit *s, struct drm_mga_pkt_context *ctx,
			     u32 cpp, u32 zcpp)
{
	u64 zbase;

	if (!mga_storm_pitch_ok(ctx->pitch) || ctx->color_offset % 512 ||
	    (cpp == 4 && zcpp == 2 && ctx->color_offset % 1024))
		return MGA_REJECT(s, "context pitch %u color offset 0x%x",
				  ctx->pitch, ctx->color_offset);
	if (!mga_storm_dwgctl_ok(ctx->dwgctl))
		return MGA_REJECT(s, "context dwgctl 0x%x", ctx->dwgctl);

	zbase = (u64)(s->dstorg / cpp) * zcpp;
	s->dstorg /= cpp;
	s->zorg = (s->zorg - zbase) & 0xffffff;
	return 0;
}

static int mga_pkt_context(struct mga_submit *s, const u32 *data)
{
	struct drm_mga_pkt_context ctx;
	u32 opcod, cpp, zcpp;
	u64 extent;
	int ret;

	memcpy(&ctx, data, sizeof(ctx));

	/* Memory reset and palette load are left to the display driver */
	if (mga_is_storm(s->mdev))
		ctx.maccess &= MGA_MA_PWIDTH_MASK | MGA_MA_ZWIDTH_32 |
			       MGA_MA_NODITHER | MGA_MA_DIT555;
	else
		ctx.maccess &= MGA_MA_PWIDTH_MASK | MGA_MA_ZWIDTH_MASK | MGA_MA_FOGEN |
			       MGA_MA_NODITHER | MGA_MA_DIT555;
	cpp = mga_cpp_of_maccess(ctx.maccess);
	zcpp = mga_zcpp_of_maccess(ctx.maccess);
	if (!cpp)
		return MGA_REJECT(s, "context maccess 0x%x", ctx.maccess);

	opcod = ctx.dwgctl & MGA_OPCOD_MASK;
	if (opcod != MGA_OPCOD_TRAP && opcod != MGA_OPCOD_TEXTURE_TRAP)
		return MGA_REJECT(s, "context dwgctl 0x%x", ctx.dwgctl);
	ctx.dwgctl &= ~MGA_CLIPDIS;

	if (!ctx.pitch || ctx.pitch % 32 || ctx.pitch >= 4096 ||
	    !ctx.width || ctx.width > ctx.pitch ||
	    !ctx.height || ctx.height > 4096)
		return MGA_REJECT(s, "context %ux%u pitch %u", ctx.width,
				  ctx.height, ctx.pitch);
	if (ctx.color_offset % 64)
		return MGA_REJECT(s, "context color offset 0x%x", ctx.color_offset);

	extent = (u64)ctx.pitch * ctx.height;
	ret = mga_lookup_bo(s, ctx.color_bo, ctx.color_offset, extent * cpp,
			    MGA_SUBMIT_BO_WRITE, &s->dstorg);
	if (ret)
		return ret;

	if (ctx.depth_bo != MGA_NO_BO) {
		if (ctx.depth_offset % 512)
			return MGA_REJECT(s, "context depth offset 0x%x",
					  ctx.depth_offset);
		ret = mga_lookup_bo(s, ctx.depth_bo, ctx.depth_offset,
				    extent * zcpp, MGA_SUBMIT_BO_WRITE, &s->zorg);
		if (ret)
			return ret;
	} else {
		/* Stray depth accesses must stay inside the color buffer */
		if (zcpp > cpp)
			return MGA_REJECT(s, "context zwidth %u > cpp %u without depth",
					  zcpp, cpp);
		s->zorg = s->dstorg;
	}

	if (mga_is_storm(s->mdev)) {
		ret = mga_storm_context(s, &ctx, cpp, zcpp);
		if (ret)
			return ret;
	}

	s->ctx = ctx;
	s->ctx_valid = true;
	s->dirty |= MGA_UPLOAD_CONTEXT;
	s->clip.x1 = 0;
	s->clip.y1 = 0;
	s->clip.x2 = ctx.width;
	s->clip.y2 = ctx.height;
	return 0;
}

static u32 mga_texel_bytes(u32 texctl)
{
	switch (texctl & MGA_TMC_TFORMAT_MASK) {
	case 0x2: /* tw15 */
	case 0x3: /* tw16 */
	case 0x4: /* tw12 */
	case 0xa: /* tw422 */
	case 0xb: /* tw422uyvy */
		return 2;
	case 0x6: /* tw32 */
		return 4;
	default:
		return 1;
	}
}

/* Mip levels in use, the G400 encodes levels - 1 in four split bits */
static u32 mga_texture_levels(u32 texfilter)
{
	u32 n = (texfilter >> MGA_TF_MAPNB_SHIFT) |
		((texfilter & MGA_TF_MAPNBHIGH) ? 8 : 0);

	return min_t(u32, n + 1, 11);
}

/* TEXWIDTH/TEXHEIGHT as the Win9x HAL writes them: a power of two mask,
 * rfw = (2 - log2) & 63 and the low byte 0x40 | log2 at setup or
 * 0x80 | (log2 + 4) before each trapezoid; nothing else is known
 */
static bool mga_storm_tex_size_ok(u32 val, bool trap)
{
	u32 mask = (val & MGA_TW_TWMASK_MASK) >> MGA_TW_TWMASK_SHIFT;
	u32 log2, low;

	if (!is_power_of_2(mask + 1))
		return false;
	log2 = ilog2(mask + 1);
	low = trap ? 0x80 | (log2 + 4) : 0x40 | log2;
	return val == ((mask << MGA_TW_TWMASK_SHIFT) |
		       (((2 - log2) & 63) << 9) | low);
}

static int mga_storm_pkt_texture(struct mga_submit *s,
				 const struct drm_mga_pkt_texture *pkt)
{
	struct mga_tex_regs *tex = &s->tex[0];
	u32 pitch, width, height, bpt, base;
	u64 extent;
	int ret;

	if (pkt->unit || pkt->reloc_mask != 1 || pkt->texctl & MGA_TMC_TPITCHLIN)
		return MGA_REJECT(s, "texture unit %u reloc mask 0x%x texctl 0x%x",
				  pkt->unit, pkt->reloc_mask, pkt->texctl);
	if (!mga_storm_tex_size_ok(pkt->texwidth, false) ||
	    !mga_storm_tex_size_ok(pkt->texheight, false))
		return MGA_REJECT(s, "texture size 0x%x x 0x%x", pkt->texwidth,
				  pkt->texheight);

	switch (pkt->texctl & MGA_TMC_TFORMAT_MASK) {
	case 0x1: /* tw8, palettized */
		bpt = 1;
		break;
	case 0x2: /* tw15 */
	case 0x3: /* tw16 */
	case 0x4: /* tw12 */
		bpt = 2;
		break;
	case 0x6: /* tw32 */
		bpt = 4;
		break;
	default:
		return MGA_REJECT(s, "texture texctl 0x%x", pkt->texctl);
	}

	/* Masked coordinates reach (height - 1) lines plus one width */
	pitch = 8 << ((pkt->texctl & MGA_TMC_TPITCH_MASK) >> MGA_TMC_TPITCH_SHIFT);
	width = ((pkt->texwidth & MGA_TW_TWMASK_MASK) >> MGA_TW_TWMASK_SHIFT) + 1;
	height = ((pkt->texheight & MGA_TH_THMASK_MASK) >> MGA_TH_THMASK_SHIFT) + 1;
	extent = ((u64)(height - 1) * pitch + max(width, pitch)) * bpt;
	ret = mga_lookup_texture(s, pkt->bo, pkt->texorg[0] & MGA_TEXORG_ADDR_MASK,
				 extent, &base);
	if (ret)
		return ret;

	tex->texorg[0] = base;
	tex->texctl = pkt->texctl;
	tex->texwidth = pkt->texwidth;
	tex->texheight = pkt->texheight;
	s->dirty |= MGA_UPLOAD_TEX0;
	return 0;
}

static int mga_pkt_texture(struct mga_submit *s, const u32 *data)
{
	struct mga_device *mdev = s->mdev;
	struct drm_mga_pkt_texture pkt;
	struct mga_tex_regs *tex;
	u32 pitch, height, level0, base;
	bool offsetsel;
	u64 extent;
	int i, ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (mga_is_storm(mdev))
		return mga_storm_pkt_texture(s, &pkt);

	if (pkt.unit > 1 || (pkt.unit == 1 && !mga_is_g400(mdev)))
		return MGA_REJECT(s, "texture unit %u", pkt.unit);
	if (pkt.reloc_mask & ~0x1f || !(pkt.reloc_mask & 1))
		return MGA_REJECT(s, "texture reloc mask 0x%x", pkt.reloc_mask);
	if (!(pkt.texctl & MGA_TMC_TPITCHLIN))
		return MGA_REJECT(s, "texture texctl 0x%x", pkt.texctl);

	pitch = (pkt.texctl & MGA_TMC_TPITCHEXT_MASK) >> MGA_TMC_TPITCHEXT_SHIFT;
	if (!pitch)
		pitch = 2048;
	height = ((pkt.texheight & MGA_TH_THMASK_MASK) >> MGA_TH_THMASK_SHIFT) + 1;
	level0 = pitch * height * mga_texel_bytes(pkt.texctl);

	offsetsel = mga_is_g400(mdev) && (pkt.texorg[0] & MGA_TEXORGOFFSETSEL);
	tex = &s->tex[pkt.unit];

	if (offsetsel) {
		/* texorg[1] is the size of the base level, the hardware
		 * derives all further levels from it
		 */
		u32 nlev = mga_texture_levels(pkt.texfilter);
		u64 lsize;

		if (pkt.reloc_mask != 1 || pkt.texorg[1] > mdev->vram_size)
			return MGA_REJECT(s, "texture offsetsel mask 0x%x size 0x%x",
					  pkt.reloc_mask, pkt.texorg[1]);
		lsize = max_t(u64, level0, pkt.texorg[1]);
		for (extent = 0, i = 0; i < nlev; i++, lsize >>= 2)
			extent += max_t(u64, lsize, 32);
		ret = mga_lookup_texture(s, pkt.bo,
					 pkt.texorg[0] & MGA_TEXORG_ADDR_MASK,
					 extent, &base);
		if (ret)
			return ret;
		tex->texorg[0] = base | MGA_TEXORGOFFSETSEL;
		tex->texorg[1] = pkt.texorg[1];
		tex->texorg[2] = 0;
		tex->texorg[3] = 0;
		tex->texorg[4] = 0;
	} else {
		for (i = 0; i < 5; i++) {
			u32 lsize = max_t(u32, level0 >> (2 * i), 32);

			if (!(pkt.reloc_mask & (1 << i))) {
				tex->texorg[i] = tex->texorg[0];
				continue;
			}
			ret = mga_lookup_texture(s, pkt.bo,
						 pkt.texorg[i] & MGA_TEXORG_ADDR_MASK,
						 lsize, &base);
			if (ret)
				return ret;
			tex->texorg[i] = base;
		}
	}

	tex->texctl = pkt.texctl;
	tex->texctl2 = pkt.texctl2 & ~(MGA_MAP1_ENABLE | MGA_G400_TC2_MAGIC);
	tex->texfilter = pkt.texfilter;
	tex->texbordercol = pkt.texbordercol;
	tex->texwidth = pkt.texwidth;
	tex->texheight = pkt.texheight;
	s->dirty |= pkt.unit ? MGA_UPLOAD_TEX1 : MGA_UPLOAD_TEX0;
	return 0;
}

static int mga_pkt_pipe(struct mga_submit *s, const u32 *data)
{
	const struct drm_mga_pkt_pipe *pkt = (const void *)data;
	u32 max = mga_is_g400(s->mdev) ? MGA_MAX_G400_PIPES : MGA_MAX_G200_PIPES;

	if (pkt->pipe >= max || mga_is_storm(s->mdev))
		return MGA_REJECT(s, "pipe %u", pkt->pipe);
	s->pipe = pkt->pipe;
	return 0;
}

static int mga_pkt_clip(struct mga_submit *s, const u32 *data)
{
	const struct drm_mga_pkt_clip *pkt = (const void *)data;

	if (!s->ctx_valid)
		return MGA_REJECT(s, "clip without context");
	if (pkt->x1 >= pkt->x2 || pkt->x2 > s->ctx.width ||
	    pkt->y1 >= pkt->y2 || pkt->y2 > s->ctx.height)
		return MGA_REJECT(s, "clip %u,%u-%u,%u in %ux%u", pkt->x1,
				  pkt->y1, pkt->x2, pkt->y2, s->ctx.width,
				  s->ctx.height);
	s->clip = *pkt;
	/* The 1064SG/2164W clip with the context state */
	if (mga_is_storm(s->mdev))
		s->dirty |= MGA_UPLOAD_CONTEXT;
	return 0;
}

static int mga_pkt_vertex(struct mga_submit *s, const u32 *data, u32 ndw)
{
	struct mga_device *mdev = s->mdev;
	struct mga_vtx_chunk *chunk;
	u32 bytes = ndw * sizeof(u32);
	ktime_t tc;
	int ret;

	if (!s->ctx_valid || !bytes || bytes > MGA_VTX_CHUNK_SIZE ||
	    mga_is_storm(mdev))
		return MGA_REJECT(s, "vertex packet of %u bytes, context %d",
				  bytes, s->ctx_valid);
	if (!s->emit)
		return 0;

	ret = mga_pipe_ready(s);
	if (ret)
		return ret;
	ret = mga_vtx_alloc(mdev, &chunk);
	if (ret)
		return ret;
	atomic64_add(bytes, &mdev->stats.vtx_bytes);
	tc = ktime_get();
#ifdef __BIG_ENDIAN
	{
		/* Vertices are 32-bit floats and packed colors */
		__le32 *dst = chunk->cpu;
		u32 i;

		for (i = 0; i < ndw; i++)
			dst[i] = cpu_to_le32(data[i]);
	}
#else
	/* coherent memory is uncached on non-coherent hosts: no ppc dcbz */
	memcpy_toio((void __iomem *)chunk->cpu, data, bytes);
#endif
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), tc)), &mdev->stats.copy_ns);

	ret = mga_ring_begin(mdev, MGA_STATE_BLOCKS + 3);
	if (ret)
		return ret;
	chunk->seqno = mdev->seq_queued + 1;

	mga_emit_state(s);
	mga_emit_clip_rect(s);

	DMA_BLOCK(MGA_DMAPAD, 0x00000000,
		  MGA_DMAPAD, 0x00000000,
		  MGA_SECADDRESS, (chunk->bus | MGA_DMA_VERTEX),
		  MGA_SECEND, (chunk->bus + bytes) | mdev->dma_access);
	return 0;
}

/* Vertices from a vertex buffer object, fetched over PCI in place */
static int mga_pkt_vertex_bo(struct mga_submit *s, const u32 *data, u32 ndw)
{
	struct drm_mga_pkt_vertex_bo pkt;
	struct mga_device *mdev = s->mdev;
	struct mga_submit_bo *sbo;
	u32 addr;
	int ret;

	if (!s->ctx_valid || mga_is_storm(mdev))
		return MGA_REJECT(s, "vertex bo packet without context");
	memcpy(&pkt, data, sizeof(pkt));
	if (pkt.bo >= s->nr_bos || !s->bos[pkt.bo].vtx)
		return MGA_REJECT(s, "vertex bo index %u", pkt.bo);
	sbo = &s->bos[pkt.bo];
	if (pkt.offset % MGA_VTX_ALIGN || !pkt.size || pkt.size % 4 ||
	    pkt.size > MGA_VTX_CHUNK_SIZE || (u64)pkt.offset + pkt.size > sbo->gem->size)
		return MGA_REJECT(s, "vertex bo %u range 0x%x+0x%x of 0x%zx", pkt.bo,
				  pkt.offset, pkt.size, sbo->gem->size);
	if (!s->emit)
		return 0;

	ret = mga_pipe_ready(s);
	if (ret)
		return ret;
	ret = mga_vtx_fetch(mdev, pkt.size);
	if (ret)
		return ret;
	atomic64_add(pkt.size, &mdev->stats.vtx_bytes);
	mga_vtx_sync_for_device(sbo->vtx, pkt.offset, pkt.size);
	ret = mga_ring_begin(mdev, MGA_STATE_BLOCKS + 3);
	if (ret)
		return ret;
	mga_emit_state(s);
	mga_emit_clip_rect(s);

	/* system memory over PCI: no PAGPXFER (mga_vtx_supported excludes AGP) */
	addr = sbo->vtx->bus + pkt.offset;
	DMA_BLOCK(MGA_DMAPAD, 0x00000000,
		  MGA_DMAPAD, 0x00000000,
		  MGA_SECADDRESS, addr | MGA_DMA_VERTEX,
		  MGA_SECEND, addr + pkt.size);
	return 0;
}

/* Room for a setup DMA list of bytes: lists share a chunk until it is full,
 * the chunk is stamped with each batch reading it.  Lists start 32 byte
 * aligned, as the vendor HAL places them (unaligned starts misdraw).
 */
static int mga_setup_list(struct mga_device *mdev, u32 bytes,
			  struct mga_vtx_chunk **chunk, u32 *offset)
{
	struct mga_vtx_chunk *c;
	int ret;

	if (!mdev->list_chunk || mdev->list_used + bytes > MGA_VTX_CHUNK_SIZE) {
		ret = mga_vtx_alloc(mdev, &c);
		if (ret)
			return ret;
		mdev->list_chunk = c;
		mdev->list_used = 0;
	}
	*chunk = mdev->list_chunk;
	*offset = mdev->list_used;
	mdev->list_used = ALIGN(mdev->list_used + bytes, 32);
	return 0;
}

/* Indexed triangles by the setup DMA channel (G200 spec 4.1.9.3): each
 * entry of a list built here from the indices is the bus address of one
 * vertex, fetched as WVRTXSZ + 1 dwords.  Indices are checked as they are
 * read, a vertex out of range becomes vertex 0.
 */
static int mga_pkt_vertex_indexed(struct mga_submit *s, const u32 *data, u32 ndw)
{
	struct drm_mga_pkt_vertex_indexed pkt;
	struct mga_device *mdev = s->mdev;
	const u32 stride = mga_vtx_indexed_stride(mdev);
	struct mga_vtx_chunk *chunk;
	struct mga_submit_bo *sbo;
	const u16 *idx;
	__le32 *list;
	u32 vbase, i, bad = 0, loff;
	int ret;

	if (!s->ctx_valid || !stride)
		return MGA_REJECT(s, "indexed vertex packet, context %d", s->ctx_valid);
	memcpy(&pkt, data, sizeof(pkt));
	if (pkt.bo >= s->nr_bos || !s->bos[pkt.bo].vtx)
		return MGA_REJECT(s, "indexed vertex bo index %u", pkt.bo);
	sbo = &s->bos[pkt.bo];
	if (pkt.vtx_offset % MGA_VTX_ALIGN || !pkt.vtx_count || pkt.vtx_count > 0x10000 ||
	    (u64)pkt.vtx_offset + (u64)pkt.vtx_count * stride > sbo->gem->size ||
	    pkt.idx_offset % 2 || !pkt.idx_count || pkt.idx_count % 3 ||
	    pkt.idx_count > MGA_VTX_IDX_MAX ||
	    (u64)pkt.idx_offset + pkt.idx_count * 2 > sbo->gem->size)
		return MGA_REJECT(s, "indexed vertices %u at 0x%x, indices %u at 0x%x of 0x%zx",
				  pkt.vtx_count, pkt.vtx_offset, pkt.idx_count,
				  pkt.idx_offset, sbo->gem->size);
	if (!s->emit)
		return 0;

	ret = mga_vtx_fetch(mdev, (u64)pkt.idx_count * stride);
	if (ret)
		return ret;
	ret = mga_pipe_ready(s);
	if (ret)
		return ret;
	ret = mga_setup_list(mdev, pkt.idx_count * 4, &chunk, &loff);
	if (ret)
		return ret;
	idx = mga_vtx_vaddr(sbo->vtx) + pkt.idx_offset;
	list = chunk->cpu + loff;
	vbase = sbo->vtx->bus + pkt.vtx_offset;
	for (i = 0; i < pkt.idx_count; i++) {
		u32 v = READ_ONCE(idx[i]);

		if (unlikely(v >= pkt.vtx_count)) {
			v = 0;
			bad++;
		}
		list[i] = cpu_to_le32(vbase + v * stride);
	}
	if (bad)
		drm_dbg_driver(&mdev->drm, "indexed vertices: %u of %u indices out of range\n",
			       bad, pkt.idx_count);

	atomic64_add((u64)pkt.vtx_count * stride + pkt.idx_count * 4, &mdev->stats.vtx_bytes);
	mga_vtx_sync_for_device(sbo->vtx, pkt.vtx_offset, pkt.vtx_count * stride);
	ret = mga_ring_begin(mdev, MGA_STATE_BLOCKS + 3);
	if (ret)
		return ret;
	chunk->seqno = mdev->seq_queued + 1;
	mga_emit_state(s);
	mga_emit_clip_rect(s);

	/* setupmod 00: vertex fixed length list; PCI only (no setupagpxfer) */
	DMA_BLOCK(MGA_DMAPAD, 0x00000000,
		  MGA_DMAPAD, 0x00000000,
		  MGA_SETUPADDRESS, chunk->bus + loff,
		  MGA_SETUPEND, chunk->bus + loff + pkt.idx_count * 4);
	return 0;
}

/* Registers of MGA_PKT_DRAW, origins, pitch and clipping stay kernel owned */
static bool mga_storm_draw_reg(u32 reg)
{
	if ((reg >= MGA_TMR0 && reg <= MGA_TMR8) ||
	    reg == MGA_TEXWIDTH || reg == MGA_TEXHEIGHT)
		return true;
	if (reg > DWGREG0_END)
		return false;

	/* The 1dxx aliases start the drawing engine */
	reg &= ~MGA_EXEC;
	if ((reg >= MGA_AR0 && reg <= MGA_AR6) ||
	    (reg >= MGA_DR0 && reg <= MGA_DR15))
		return true;
	switch (reg) {
	case MGA_DWGCTL:
	case MGA_FCOL:
	case MGA_BCOL:
	case MGA_DMAPAD:
	case MGA_SGN:
	case MGA_LEN:
	case MGA_FXBNDRY:
	case MGA_YDSTLEN:
	case MGA_YDST:
	case MGA_FXLEFT:
	case MGA_FXRIGHT:
	case MGA_XDST:
		return true;
	default:
		return false;
	}
}

static int mga_storm_check_draw(struct mga_submit *s, u32 reg, u32 val)
{
	struct mga_tex_regs *tex = &s->tex[0];

	if (!mga_storm_draw_reg(reg))
		return MGA_REJECT(s, "draw register 0x%x", reg);

	switch (reg & ~MGA_EXEC) {
	case MGA_DWGCTL:
		if (!mga_storm_dwgctl_ok(val))
			return MGA_REJECT(s, "draw dwgctl 0x%x", val);
		break;
	case MGA_TEXWIDTH:
		if ((val ^ tex->texwidth) & MGA_TW_TWMASK_MASK ||
		    !(mga_storm_tex_size_ok(val, true) ||
		      mga_storm_tex_size_ok(val, false)))
			return MGA_REJECT(s, "draw texwidth 0x%x for 0x%x", val,
					  tex->texwidth);
		break;
	case MGA_TEXHEIGHT:
		if ((val ^ tex->texheight) & MGA_TH_THMASK_MASK ||
		    !(mga_storm_tex_size_ok(val, true) ||
		      mga_storm_tex_size_ok(val, false)))
			return MGA_REJECT(s, "draw texheight 0x%x for 0x%x", val,
					  tex->texheight);
		break;
	}
	return 0;
}

/* Blocks per primary DMA chunk, a slot holds 3276 */
#define MGA_DRAW_CHUNK_BLOCKS	1024

static int mga_pkt_draw(struct mga_submit *s, const u32 *data, u32 ndw)
{
	struct mga_device *mdev = s->mdev;
	u32 nblocks = ndw / 5, i, j, n;
	int ret;

	if (!mga_is_storm(mdev) || !s->ctx_valid || !ndw || ndw % 5)
		return MGA_REJECT(s, "draw packet of %u dwords, context %d",
				  ndw, s->ctx_valid);

	for (i = 0; i < ndw; i += 5) {
		for (j = 0; j < 4; j++) {
			u32 idx = (data[i] >> (8 * j)) & 0xff;
			u32 reg = (idx & 0x80) ? DWGREG1 + 4 * (idx & 0x7f) :
						  DWGREG0 + 4 * idx;

			ret = mga_storm_check_draw(s, reg, data[i + 1 + j]);
			if (ret)
				return ret;
		}
	}
	if (!s->emit)
		return 0;

	ret = mga_ring_begin(mdev, MGA_STATE_BLOCKS);
	if (ret)
		return ret;
	mga_emit_state(s);

	for (i = 0; i < nblocks; i += n) {
		n = min_t(u32, nblocks - i, MGA_DRAW_CHUNK_BLOCKS);
		ret = mga_ring_begin(mdev, n);
		if (ret)
			return ret;
		mga_ring_raw(mdev, data + 5 * i, n);
	}
	return 0;
}

static int mga_check_rect(struct mga_submit *s, u32 index, u32 offset,
			  u32 pitch, u32 cpp, u32 x, u32 y, u32 w, u32 h,
			  u32 flags, u32 *addr)
{
	u64 extent;

	if (!pitch || pitch % 8 || pitch >= 4096 || !w || !h ||
	    (u64)x + w > pitch || (u64)y + h > 4096 || offset % 8)
		return MGA_REJECT(s, "rect %u,%u %ux%u pitch %u offset 0x%x",
				  x, y, w, h, pitch, offset);

	extent = ((u64)(y + h - 1) * pitch + x + w) * cpp;
	return mga_lookup_bo(s, index, offset, extent, flags, addr);
}

static int mga_pkt_clear(struct mga_submit *s, const u32 *data)
{
	struct mga_device *mdev = s->mdev;
	struct drm_mga_pkt_clear pkt;
	int maccess, ret;
	u32 dst;

	memcpy(&pkt, data, sizeof(pkt));

	maccess = mga_maccess_for_cpp(pkt.cpp);
	if (maccess < 0)
		return MGA_REJECT(s, "cpp %u", pkt.cpp);
	if (mga_is_storm(mdev) &&
	    (!mga_storm_pitch_ok(pkt.pitch) || pkt.offset % 512))
		return MGA_REJECT(s, "clear pitch %u offset 0x%x", pkt.pitch,
				  pkt.offset);
	ret = mga_check_rect(s, pkt.bo, pkt.offset, pkt.pitch, pkt.cpp,
			     pkt.x, pkt.y, pkt.width, pkt.height,
			     MGA_SUBMIT_BO_WRITE, &dst);
	if (ret || !s->emit)
		return ret;

	if (mga_is_storm(mdev)) {
		u32 org = dst / pkt.cpp;
		u32 cmd = mdev->clear_cmd;

		ret = mga_ring_begin(mdev, 3);
		if (ret)
			return ret;

		/* No clipper disable: clip to the rectangle itself */
		DMA_BLOCK(MGA_MACCESS, maccess,
			  MGA_PITCH, pkt.pitch,
			  MGA_YDSTORG, org, MGA_PLNWT, pkt.mask);
		mdev->storm_maccess = maccess;

		DMA_BLOCK(MGA_CXBNDRY, ((pkt.x + pkt.width - 1) << 16) | pkt.x,
			  MGA_YTOP, pkt.y * pkt.pitch + org,
			  MGA_YBOT, (pkt.y + pkt.height - 1) * pkt.pitch + org,
			  MGA_FCOL, pkt.value);

		/* WRAM block mode fills write whole planes only (2164W
		 * 4.5.5.2), the origin and pitch alignment hold for buffers
		 * at 512 byte addresses with the linearized pitches
		 */
		if (pkt.mask == ~0u)
			cmd = (cmd & ~MGA_ATYPE_MASK) | MGA_ATYPE_BLK;

		DMA_BLOCK(MGA_YDSTLEN, (pkt.y << 16) | pkt.height,
			  MGA_FXBNDRY, ((pkt.x + pkt.width) << 16) | pkt.x,
			  MGA_DMAPAD, 0x00000000,
			  MGA_DWGCTL + MGA_EXEC, cmd);
		s->dirty |= MGA_UPLOAD_CONTEXT;
		return 0;
	}

	ret = mga_ring_begin(mdev, 4);
	if (ret)
		return ret;

	mga_emit_dwgsync(s);

	DMA_BLOCK(MGA_MACCESS, maccess,
		  MGA_PITCH, pkt.pitch,
		  MGA_YDSTORG, 0x00000000, MGA_DMAPAD, 0x00000000);

	DMA_BLOCK(MGA_DMAPAD, 0x00000000,
		  MGA_PLNWT, pkt.mask,
		  MGA_YDSTLEN, (pkt.y << 16) | pkt.height,
		  MGA_FXBNDRY, ((pkt.x + pkt.width) << 16) | pkt.x);

	DMA_BLOCK(MGA_DMAPAD, 0x00000000,
		  MGA_FCOL, pkt.value,
		  MGA_DSTORG, dst,
		  MGA_DWGCTL + MGA_EXEC, mdev->clear_cmd);

	/* Make sure we restore the 3D state next time.
	 */
	s->dirty |= MGA_UPLOAD_CONTEXT;
	return 0;
}

#define BLIT_LEFT	1
#define BLIT_UP		4

/* WRAM fast bitblt (2164W 4.5.6.3): plain forward copies with every row
 * of source and destination aligned alike (the X driver's masks) inside
 * the memory of one chip
 */
static bool mga_storm_fastblt(struct mga_device *mdev,
			      const struct drm_mga_pkt_blit *p, u32 src, u32 dst,
			      u32 sgn)
{
	const u32 align = p->cpp == 1 ? 128 : p->cpp == 2 ? 64 : 32;
	u64 s0, d0;

	if (!mdev->storm_fastblt || sgn || p->planemask != 0xffffffff ||
	    ((p->src_pitch - p->dst_pitch) & (align - 1)))
		return false;
	s0 = src / p->cpp + (u64)p->src_y * p->src_pitch + p->src_x;
	d0 = dst / p->cpp + (u64)p->dst_y * p->dst_pitch + p->dst_x;
	if ((s0 - d0) & (align - 1))
		return false;
	return (s0 + (u64)(p->height - 1) * p->src_pitch + p->width) * p->cpp <=
		mdev->storm_fastblt &&
	       (d0 + (u64)(p->height - 1) * p->dst_pitch + p->width) * p->cpp <=
		mdev->storm_fastblt;
}

static int mga_pkt_blit(struct mga_submit *s, const u32 *data)
{
	struct mga_device *mdev = s->mdev;
	struct drm_mga_pkt_blit pkt;
	u32 src, dst, sgn = 0, w;
	u32 srcy, dsty, start, end;
	int maccess, ret;
	bool fast;

	memcpy(&pkt, data, sizeof(pkt));

	maccess = mga_maccess_for_cpp(pkt.cpp);
	if (maccess < 0)
		return MGA_REJECT(s, "cpp %u", pkt.cpp);
	ret = mga_check_rect(s, pkt.src_bo, pkt.src_offset, pkt.src_pitch,
			     pkt.cpp, pkt.src_x, pkt.src_y, pkt.width,
			     pkt.height, MGA_SUBMIT_BO_READ, &src);
	if (ret)
		return ret;
	if (mga_is_storm(mdev) &&
	    (!mga_storm_pitch_ok(pkt.dst_pitch) || pkt.dst_offset % 512))
		return MGA_REJECT(s, "blit pitch %u offset 0x%x", pkt.dst_pitch,
				  pkt.dst_offset);
	/* PITCH takes multiples of 32 pixels: others land every row on the first */
	if (!mga_is_storm(mdev) && pkt.dst_pitch % 32)
		return MGA_REJECT(s, "blit pitch %u", pkt.dst_pitch);
	ret = mga_check_rect(s, pkt.dst_bo, pkt.dst_offset, pkt.dst_pitch,
			     pkt.cpp, pkt.dst_x, pkt.dst_y, pkt.width,
			     pkt.height, MGA_SUBMIT_BO_WRITE, &dst);
	if (ret || !s->emit)
		return ret;

	/* Overlapping copies inside one surface run against the move */
	if (src == dst && pkt.src_pitch == pkt.dst_pitch) {
		if (pkt.src_y < pkt.dst_y)
			sgn |= BLIT_UP;
		else if (pkt.src_y == pkt.dst_y && pkt.src_x < pkt.dst_x)
			sgn |= BLIT_LEFT;
	}

	ret = mga_ring_begin(mdev, 4);
	if (ret)
		return ret;

	w = pkt.width - 1;
	srcy = pkt.src_y;
	dsty = pkt.dst_y;
	if (sgn & BLIT_UP) {
		srcy += pkt.height - 1;
		dsty += pkt.height - 1;
	}
	start = end = srcy * pkt.src_pitch + pkt.src_x;
	if (sgn & BLIT_LEFT)
		start += w;
	else
		end += w;

	/* Source addresses are absolute pixel addresses, the destination is
	 * relative to YDSTORG
	 */
	if (mga_is_storm(mdev)) {
		u32 org = dst / pkt.cpp;

		start += src / pkt.cpp;
		end += src / pkt.cpp;

		/* SGN follows, its write is undefined with sgnzero set: the
		 * fast bitblt runs forward only and leaves it out
		 */
		fast = mga_storm_fastblt(mdev, &pkt, src, dst, sgn);
		DMA_BLOCK(MGA_DWGCTL, fast ? MGA_DWGCTL_FBITBLT :
			  MGA_DWGCTL_COPY & ~(MGA_CLIPDIS | MGA_SGNZERO),
			  MGA_PLNWT, pkt.planemask,
			  MGA_MACCESS, maccess, MGA_PITCH, pkt.dst_pitch);
		mdev->storm_maccess = maccess;

		DMA_BLOCK(MGA_YDSTORG, org,
			  fast ? MGA_DMAPAD : MGA_SGN, sgn,
			  MGA_AR5, (sgn & BLIT_UP) ? -pkt.src_pitch : pkt.src_pitch,
			  MGA_CXBNDRY, ((pkt.dst_x + w) << 16) | pkt.dst_x);

		DMA_BLOCK(MGA_YTOP, pkt.dst_y * pkt.dst_pitch + org,
			  MGA_YBOT, (pkt.dst_y + pkt.height - 1) * pkt.dst_pitch + org,
			  MGA_AR0, end, MGA_AR3, start);

		DMA_BLOCK(MGA_DMAPAD, 0x00000000,
			  MGA_DMAPAD, 0x00000000,
			  MGA_FXBNDRY, ((pkt.dst_x + w) << 16) | pkt.dst_x,
			  MGA_YDSTLEN + MGA_EXEC, (dsty << 16) | pkt.height);
		s->dirty |= MGA_UPLOAD_CONTEXT;
		return 0;
	}

	mga_emit_dwgsync(s);

	DMA_BLOCK(MGA_DWGCTL, MGA_DWGCTL_COPY,
		  MGA_PLNWT, pkt.planemask,
		  MGA_SRCORG, src, MGA_DSTORG, dst);

	DMA_BLOCK(MGA_SGN, sgn,
		  MGA_MACCESS, maccess,
		  MGA_AR5, (sgn & BLIT_UP) ? -pkt.src_pitch : pkt.src_pitch,
		  MGA_PITCH, pkt.dst_pitch);

	DMA_BLOCK(MGA_AR0, end,
		  MGA_AR3, start,
		  MGA_FXBNDRY, ((pkt.dst_x + w) << 16) | pkt.dst_x,
		  MGA_YDSTLEN + MGA_EXEC, (dsty << 16) | pkt.height);

	s->dirty |= MGA_UPLOAD_CONTEXT;
	return 0;
}

static const u32 mga_pkt_size[] = {
	[MGA_PKT_CONTEXT] = sizeof(struct drm_mga_pkt_context) / 4,
	[MGA_PKT_TEXTURE] = sizeof(struct drm_mga_pkt_texture) / 4,
	[MGA_PKT_PIPE] = sizeof(struct drm_mga_pkt_pipe) / 4,
	[MGA_PKT_CLIP] = sizeof(struct drm_mga_pkt_clip) / 4,
	[MGA_PKT_CLEAR] = sizeof(struct drm_mga_pkt_clear) / 4,
	[MGA_PKT_BLIT] = sizeof(struct drm_mga_pkt_blit) / 4,
	[MGA_PKT_VERTEX_BO] = sizeof(struct drm_mga_pkt_vertex_bo) / 4,
	[MGA_PKT_VERTEX_INDEXED] = sizeof(struct drm_mga_pkt_vertex_indexed) / 4,
};

static void mga_submit_reset_state(struct mga_submit *s)
{
	memset(&s->ctx, 0, sizeof(s->ctx));
	memset(s->tex, 0, sizeof(s->tex));
	s->ctx_valid = false;
	s->pipe = 0;
	/* Textures default to the reserved area at the start of VRAM */
	s->dirty = MGA_UPLOAD_TEX0 | MGA_UPLOAD_TEX1;
}

static int mga_submit_parse(struct mga_submit *s, const u32 *cmds, u32 ndw)
{
	u32 pos = 0;
	int ret;

	mga_submit_reset_state(s);

	while (pos < ndw) {
		u32 hdr = cmds[pos++];
		u32 type = MGA_PKT_TYPE(hdr);
		u32 len = MGA_PKT_NDW(hdr);
		const u32 *data = &cmds[pos];

		if (len > ndw - pos)
			return MGA_REJECT(s, "packet 0x%x at %u overruns %u dwords",
					  hdr, pos - 1, ndw);
		if (type != MGA_PKT_VERTEX && type != MGA_PKT_DRAW &&
		    (type >= ARRAY_SIZE(mga_pkt_size) || !mga_pkt_size[type] ||
		     len != mga_pkt_size[type]))
			return MGA_REJECT(s, "packet 0x%x at %u", hdr, pos - 1);

		switch (type) {
		case MGA_PKT_CONTEXT:
			ret = mga_pkt_context(s, data);
			break;
		case MGA_PKT_TEXTURE:
			ret = mga_pkt_texture(s, data);
			break;
		case MGA_PKT_PIPE:
			ret = mga_pkt_pipe(s, data);
			break;
		case MGA_PKT_CLIP:
			ret = mga_pkt_clip(s, data);
			break;
		case MGA_PKT_VERTEX:
			ret = mga_pkt_vertex(s, data, len);
			break;
		case MGA_PKT_VERTEX_BO:
			ret = mga_pkt_vertex_bo(s, data, len);
			break;
		case MGA_PKT_VERTEX_INDEXED:
			ret = mga_pkt_vertex_indexed(s, data, len);
			break;
		case MGA_PKT_CLEAR:
			ret = mga_pkt_clear(s, data);
			break;
		case MGA_PKT_BLIT:
			ret = mga_pkt_blit(s, data);
			break;
		case MGA_PKT_DRAW:
			ret = mga_pkt_draw(s, data, len);
			break;
		default:
			ret = -EINVAL;
		}
		if (ret)
			return ret;
		pos += len;
	}
	return 0;
}

/* ================================================================
 * Submission
 */

static int mga_engine_wait(struct mga_device *mdev, struct drm_file *file_priv)
{
	int ret;

	for (;;) {
		ret = wait_event_interruptible(mdev->engine_queue,
				!mdev->engine_owner ||
				mdev->engine_owner == file_priv);
		if (ret)
			return ret;

		mutex_lock(&mdev->submit_lock);
		if (!mdev->engine_owner || mdev->engine_owner == file_priv)
			return 0;
		mutex_unlock(&mdev->submit_lock);
	}
}

/* Buffers in VRAM or AGP memory, offsets for the stream, reserved or pinned */
static int mga_submit_place(struct mga_submit *s, struct ttm_operation_ctx *ctx)
{
	struct mga_device *mdev = s->mdev;
	ktime_t tv = ktime_get();
	u32 i;
	int ret;

	for (i = 0; i < s->nr_bos; i++) {
		struct mga_bo *bo = s->bos[i].bo;

		if (!bo)
			continue;
		if (s->bos[i].vram_only)
			mga_bo_placement(bo, MGA_GEM_DOMAIN_VRAM);
		else
			mga_bo_placement_texture(bo);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, ctx);
		if (ret) {
			drm_dbg_driver(&mdev->drm, "submit: bo %u of %zu bytes not placed: %d\n",
				       i, bo->tbo.base.size, ret);
			return ret;
		}
	}

	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), tv)),
		     &mdev->stats.validate_ns);

	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s->nr_bos; i++) {
		struct mga_bo *bo = s->bos[i].bo;

		if (!bo)
			continue;
		s->bos[i].agp = mga_bo_in_agp(bo);
		s->bos[i].offset = s->bos[i].agp ? mdev->agp_base +
			(bo->tbo.resource->start << PAGE_SHIFT) :
			mga_bo_vram_offset(bo);
	}
	return 0;
}

/* The placed stream to the engine with submit_lock held; *fence covers the
 * batches queued, also before a failure, NULL if none or waited for
 */
static int mga_submit_emit(struct mga_submit *s, const u32 *cmds, u32 ndw,
			   struct dma_fence **fence)
{
	struct mga_device *mdev = s->mdev;
	u64 seq_start = mdev->seq_queued;
	int ret;

	s->emit = true;
	ret = mga_submit_parse(s, cmds, ndw);
	if (!ret)
		ret = mga_ring_kick_final(mdev);
	if (ret) {
		mdev->prim_tail = 0;
		mdev->warp_pipe = ~0;
	}

	*fence = NULL;
	if (mdev->seq_queued != seq_start) {
		*fence = mga_fence_create(mdev, mdev->seq_queued);
		if (!*fence)
			mga_wait_idle_locked(mdev);
	}
	return ret;
}

/* One fence per object: a listed duplicate has only one reserved slot */
static void mga_submit_fence_bos(struct mga_submit *s, struct dma_fence *fence)
{
	u32 i;

	for (i = 0; i < s->nr_bos; i++)
		if (s->bos[i].bo)
			s->bos[i].bo->submit_flags = 0;
	for (i = 0; i < s->nr_bos; i++)
		if (s->bos[i].bo)
			s->bos[i].bo->submit_flags |= s->bos[i].flags;
	for (i = 0; i < s->nr_bos; i++) {
		struct mga_bo *bo = s->bos[i].bo;

		/* the engine only reads vertex buffers, a duplicate replaces its fence */
		if (!bo) {
			dma_resv_add_fence(s->bos[i].gem->resv, fence, DMA_RESV_USAGE_READ);
			continue;
		}
		if (!bo->submit_flags)
			continue;
		dma_resv_add_fence(bo->tbo.base.resv, fence,
				   (bo->submit_flags & MGA_SUBMIT_BO_WRITE) ?
				   DMA_RESV_USAGE_WRITE : DMA_RESV_USAGE_READ);
		if (bo->submit_flags & MGA_SUBMIT_BO_WRITE) {
			bo->gpu_written = true;
			if (bo->sys_valid) {
				mga_bo_set_sys_valid(bo, false);
				ttm_bo_move_to_lru_tail_unlocked(&bo->tbo);
			}
		}
		bo->submit_flags = 0;
	}
}

/*
 * A submission behind an importer's render (PRIME) or behind queued ones:
 * validated, placed and pinned at submit, its fence published then, handed
 * to the engine by the queue once the dependencies signalled and the 2D
 * driver does not own the engine.
 */
struct mga_job {
	struct drm_ttm_vram_prime_job base;
	struct mga_submit s;
	u32 *cmds;
	u32 ndw;
};

/* Engine free of the 2D driver, submit_lock held; false once unplugged */
static bool mga_engine_wait_free(struct mga_device *mdev)
{
	for (;;) {
		wait_event(mdev->engine_queue, !READ_ONCE(mdev->engine_owner) ||
			   drm_dev_is_unplugged(&mdev->drm));
		if (drm_dev_is_unplugged(&mdev->drm))
			return false;
		mutex_lock(&mdev->submit_lock);
		if (!mdev->engine_owner)
			return true;
		mutex_unlock(&mdev->submit_lock);
	}
}

static int mga_job_run(struct drm_ttm_vram_prime_job *base, struct dma_fence **hw)
{
	struct mga_job *job = container_of(base, struct mga_job, base);
	struct mga_device *mdev = job->s.mdev;
	int idx, ret;

	if (!mga_engine_wait_free(mdev))
		return -ENODEV;
	if (!drm_dev_enter(&mdev->drm, &idx)) {
		mutex_unlock(&mdev->submit_lock);
		return -ENODEV;
	}
	if (mga_is_storm(mdev) && mdev->storm_vga_mode)
		ret = -EBUSY;
	else
		ret = mga_submit_emit(&job->s, job->cmds, job->ndw, hw);
	mutex_unlock(&mdev->submit_lock);
	drm_dev_exit(idx);
	return ret;
}

/* Unpinned one at a time: no reservation is held while taking another */
static void mga_job_free(struct drm_ttm_vram_prime_job *base)
{
	struct mga_job *job = container_of(base, struct mga_job, base);
	u32 i;

	for (i = 0; i < job->s.nr_bos; i++) {
		struct ttm_buffer_object *tbo;

		if (!job->s.bos[i].bo) {
			drm_gem_object_put(job->s.bos[i].gem);
			continue;
		}
		tbo = &job->s.bos[i].bo->tbo;
		ttm_bo_reserve(tbo, false, false, NULL);
		ttm_bo_unpin(tbo);
		ttm_bo_unreserve(tbo);
		drm_gem_object_put(&tbo->base);
	}
	kvfree(job->s.bos);
	kvfree(job->cmds);
	kfree(job);
}

static const struct drm_ttm_vram_prime_queue_ops mga_queue_ops = {
	.run = mga_job_run,
	.free = mga_job_free,
};

int mga_queue_init(struct mga_device *mdev)
{
	mdev->prime_queue = drm_ttm_vram_prime_queue_create(dev_name(mdev->drm.dev),
							    &mga_queue_ops);
	return PTR_ERR_OR_ZERO(mdev->prime_queue);
}

/* After drm_dev_unplug(): a job waiting for the engine gives up */
void mga_queue_fini(struct mga_device *mdev)
{
	wake_up_all(&mdev->engine_queue);
	drm_ttm_vram_prime_queue_destroy(mdev->prime_queue);
	mdev->prime_queue = NULL;
}

/* Queued when an importer's fence is pending or earlier jobs are queued */
static bool mga_submit_must_queue(struct mga_submit *s)
{
	struct mga_device *mdev = s->mdev;
	u32 i;

	if (drm_ttm_vram_prime_queue_busy(mdev->prime_queue))
		return true;
	for (i = 0; i < s->nr_bos; i++)
		if (drm_ttm_vram_prime_queue_waits(mdev->prime_queue,
						   s->bos[i].gem,
						   mdev->fence_context,
						   s->bos[i].flags & MGA_SUBMIT_BO_WRITE))
			return true;
	return false;
}

/* Takes over the stream and the bo list of @s with its references */
static int mga_submit_queue(struct mga_submit *s, u32 **cmds, u32 ndw)
{
	struct mga_device *mdev = s->mdev;
	struct dma_fence *fence;
	struct mga_job *job;
	u32 i;
	int ret;

	job = kzalloc_obj(*job);
	if (!job)
		return -ENOMEM;
	ret = drm_ttm_vram_prime_job_init(mdev->prime_queue, &job->base);
	for (i = 0; !ret && i < s->nr_bos; i++)
		ret = drm_ttm_vram_prime_job_add_deps(&job->base, s->bos[i].gem,
						      mdev->fence_context,
						      s->bos[i].flags & MGA_SUBMIT_BO_WRITE);
	if (ret) {
		drm_ttm_vram_prime_job_cleanup(&job->base);
		kfree(job);
		return ret;
	}

	for (i = 0; i < s->nr_bos; i++)
		if (s->bos[i].bo)
			ttm_bo_pin(&s->bos[i].bo->tbo);
	job->s = *s;
	job->cmds = *cmds;
	job->ndw = ndw;
	s->bos = NULL;
	s->nr_bos = 0;
	*cmds = NULL;

	fence = drm_ttm_vram_prime_job_push(&job->base);
	mga_submit_fence_bos(&job->s, fence);
	return 0;
}

int mga_submit_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct mga_device *mdev = to_mga_device(dev);
	struct drm_mga_submit *args = data;
	struct drm_mga_submit_bo *ubos = NULL;
	struct mga_submit s = { .mdev = mdev };
	struct dma_fence *fence;
	struct drm_exec exec;
	u32 *cmds = NULL;
	u32 i;
	int ret;

	ktime_t t0 = ktime_get(), tv;

	if (args->flags || args->pad || !args->cmds_size ||
	    args->cmds_size % 4 || args->cmds_size > MGA_MAX_SUBMIT_SIZE ||
	    args->nr_bos > MGA_MAX_SUBMIT_BOS)
		return MGA_REJECT(&s, "flags 0x%x, %u bytes, %u bos", args->flags,
				  args->cmds_size, args->nr_bos);

	cmds = kvmalloc(args->cmds_size, GFP_KERNEL);
	ubos = kvmalloc_array(args->nr_bos, sizeof(*ubos), GFP_KERNEL);
	s.bos = kvcalloc(args->nr_bos, sizeof(*s.bos), GFP_KERNEL);
	if (!cmds || (args->nr_bos && (!ubos || !s.bos))) {
		ret = -ENOMEM;
		goto out_free;
	}

	tv = ktime_get();
	if (copy_from_user(cmds, u64_to_user_ptr(args->cmds), args->cmds_size) ||
	    copy_from_user(ubos, u64_to_user_ptr(args->bos),
			   args->nr_bos * sizeof(*ubos))) {
		ret = -EFAULT;
		goto out_free;
	}
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), tv)), &mdev->stats.copy_ns);

	for (i = 0; i < args->nr_bos; i++) {
		struct drm_gem_object *gem;

		if (!ubos[i].flags ||
		    ubos[i].flags & ~(MGA_SUBMIT_BO_READ | MGA_SUBMIT_BO_WRITE)) {
			ret = MGA_REJECT(&s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s.bos[s.nr_bos].gem = gem;
		s.bos[s.nr_bos].flags = ubos[i].flags;
		s.nr_bos++;
		if (mga_is_vtx(gem)) {
			s.bos[s.nr_bos - 1].vtx = to_mga_vtx(gem);
			if (ubos[i].flags != MGA_SUBMIT_BO_READ) {
				ret = MGA_REJECT(&s, "vertex bo %u flags 0x%x", i, ubos[i].flags);
				goto out_put;
			}
			continue;
		}
		s.bos[s.nr_bos - 1].bo = to_mga_bo(gem);
		if (to_mga_bo(gem)->domain != MGA_GEM_DOMAIN_VRAM) {
			ret = MGA_REJECT(&s, "bo %u is a system memory bo", i);
			goto out_put;
		}
	}

	ret = mga_engine_wait(mdev, file_priv);
	if (ret)
		goto out_put;

	/* In VGA emulation blits, fills and triangles go wrong (measured) */
	if (mga_is_storm(mdev) && mdev->storm_vga_mode) {
		mutex_unlock(&mdev->submit_lock);
		drm_dbg_driver(dev, "submit rejected: display in VGA emulation mode\n");
		ret = -EBUSY;
		goto out_put;
	}

	drm_exec_init(&exec, DRM_EXEC_INTERRUPTIBLE_WAIT |
		      DRM_EXEC_IGNORE_DUPLICATES, s.nr_bos);
	drm_exec_until_all_locked(&exec) {
		for (i = 0; i < s.nr_bos; i++) {
			ret = drm_exec_prepare_obj(&exec,
						   s.bos[i].gem, 1);
			drm_exec_retry_on_contention(&exec);
			if (ret)
				goto out_unlock;
		}
	}

	/* Validate the whole stream before anything reaches the engine, this
	 * also finds the buffers used only as textures
	 */
	ret = mga_submit_parse(&s, cmds, args->cmds_size / 4);
	if (ret)
		goto out_unlock;

	/* Any non texture use of a buffer listed twice keeps it in VRAM */
	for (i = 0; i < s.nr_bos; i++)
		if (s.bos[i].bo)
			s.bos[i].bo->submit_vram_only = false;
	for (i = 0; i < s.nr_bos; i++)
		if (s.bos[i].bo)
			s.bos[i].bo->submit_vram_only |= s.bos[i].vram_only;
	for (i = 0; i < s.nr_bos; i++)
		if (s.bos[i].bo)
			s.bos[i].vram_only = s.bos[i].bo->submit_vram_only;

	ret = mga_submit_place(&s, &ctx);
	if (ret)
		goto out_unlock;

	if (mga_submit_must_queue(&s)) {
		ret = mga_submit_queue(&s, &cmds, args->cmds_size / 4);
		goto out_unlock;
	}

	ret = mga_submit_emit(&s, cmds, args->cmds_size / 4, &fence);
	if (fence) {
		mga_submit_fence_bos(&s, fence);
		dma_fence_put(fence);
	}

out_unlock:
	drm_exec_fini(&exec);
	mutex_unlock(&mdev->submit_lock);
	atomic64_inc(&mdev->stats.submits);
	atomic64_add(args->cmds_size, &mdev->stats.cmd_bytes);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)), &mdev->stats.submit_ns);
out_put:
	for (i = 0; i < s.nr_bos; i++)
		drm_gem_object_put(s.bos[i].gem);
out_free:
	kvfree(s.bos);
	kvfree(ubos);
	kvfree(cmds);
	return ret;
}

/* ================================================================
 * MMIO engine ownership of the 2D display driver
 */

int mga_engine_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv)
{
	struct mga_device *mdev = to_mga_device(dev);
	struct drm_mga_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	switch (args->op) {
	case MGA_ENGINE_ACQUIRE:
		/* Queued submissions reach the engine before the 2D driver draws */
		mutex_lock(&mdev->submit_lock);
		while (!mdev->engine_owner &&
		       drm_ttm_vram_prime_queue_busy(mdev->prime_queue)) {
			mutex_unlock(&mdev->submit_lock);
			ret = drm_ttm_vram_prime_queue_wait_idle(mdev->prime_queue);
			if (ret)
				return ret;
			mutex_lock(&mdev->submit_lock);
		}
		if (mdev->engine_owner && mdev->engine_owner != file_priv) {
			ret = -EBUSY;
		} else {
			ret = mga_wait_idle_locked(mdev);
			if (!ret && mdev->engine_owner != file_priv) {
				mga_dma_restore_swap(mdev);
				mdev->engine_owner = file_priv;
				mdev->engine_since = ktime_get();
				atomic64_inc(&mdev->stats.engine_acquires);
			}
		}
		mutex_unlock(&mdev->submit_lock);
		return ret;
	case MGA_ENGINE_RELEASE:
		if (mdev->engine_owner != file_priv)
			return -EINVAL;
		mga_engine_release(mdev, file_priv);
		return 0;
	case MGA_ENGINE_GRAPHIC_MODE:
	case MGA_ENGINE_VGA_MODE:
		/* queued drawing finishes before the display returns to VGA */
		mutex_lock(&mdev->submit_lock);
		if (args->op == MGA_ENGINE_VGA_MODE && !mdev->storm_vga_mode)
			ret = mga_wait_idle_locked(mdev);
		mdev->storm_vga_mode = args->op == MGA_ENGINE_VGA_MODE;
		mutex_unlock(&mdev->submit_lock);
		return ret;
	default:
		return -EINVAL;
	}
}

void mga_engine_release(struct mga_device *mdev, struct drm_file *file_priv)
{
	mutex_lock(&mdev->submit_lock);
	if (mdev->engine_owner == file_priv) {
		mga_dma_save_swap(mdev);
		mdev->ddx_dmadatasiz_saved = true;
		mdev->engine_owner = NULL;
		atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), mdev->engine_since)),
			     &mdev->stats.engine_held_ns);
		/* The 2D driver may have clobbered any engine state */
		mdev->warp_pipe = ~0;
	}
	mutex_unlock(&mdev->submit_lock);
	wake_up_all(&mdev->engine_queue);
}
