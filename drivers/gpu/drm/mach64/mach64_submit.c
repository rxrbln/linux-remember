/* mach64_submit.c -- Command submission for mach64 (Rage Pro) driver -*- linux-c -*-
 * Created: Sun Dec 03 19:20:26 2000 by gareth@valinux.com
 */
/*
 * Copyright 2000 Gareth Hughes
 * Copyright 2002-2003 Leif Delgass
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
 * THE COPYRIGHT OWNER(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors:
 *    Gareth Hughes <gareth@valinux.com>
 *    Leif Delgass <ldelgass@retinalburn.net>
 *    José Fonseca <j_r_fonseca@yahoo.co.uk>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_exec.h>

#include "mach64_drv.h"

#define MACH64_UPLOAD_CONTEXT	0x1
#define MACH64_UPLOAD_TEXTURE	0x2
#define MACH64_UPLOAD_CLIP	0x4

/* The engine x range is 4096 pixels like in the X driver, y 16384 lines */
#define MACH64_MAX_PITCH	4088
#define MACH64_MAX_HEIGHT	16384
#define MACH64_MAX_TEX_LOG2	10
static_assert(MACH64_TEX_MAX_LEVELS == MACH64_TEX_LEVELS);

struct mach64_submit_bo {
	struct mach64_bo *bo;
	u32 flags;
	u32 offset;		/* VRAM or AGP aperture offset once validated */
	u32 group;		/* union-find of buffers sharing a memory */
	bool agp;		/* placed in AGP memory */
	bool vram_only;		/* used other than as texture */
	bool group_vram;	/* group root: a member needs video memory */
	bool group_mixed;	/* group root: members in VRAM and AGP */
};

struct mach64_submit {
	struct mach64_device *mdev;
	struct mach64_submit_bo *bos;
	u32 nr_bos;
	bool emit;

	struct drm_mach64_pkt_context ctx;
	bool ctx_valid;
	u32 color_format;
	u32 dst_off_pitch;
	u32 z_off_pitch;
	u32 z_cntl;

	bool tex_valid[2];
	bool tex_agp;
	u32 tex_format[2];
	u32 tex_offset[2];
	u32 tex_levels;
	u32 tex_level_offset[MACH64_TEX_MAX_LEVELS];
	u32 tex_size_pitch;
	u32 tex_cntl;

	struct drm_mach64_pkt_clip clip;
	u32 dirty;
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define MACH64_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->mdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

static u32 mach64_group_find(struct mach64_submit *s, u32 i)
{
	while (s->bos[i].group != i) {
		s->bos[i].group = s->bos[s->bos[i].group].group;
		i = s->bos[i].group;
	}
	return i;
}

static void mach64_group_union(struct mach64_submit *s, u32 a, u32 b)
{
	a = mach64_group_find(s, a);
	b = mach64_group_find(s, b);
	if (a != b)
		s->bos[max(a, b)].group = min(a, b);
}

/* ================================================================
 * State emission
 */

static u32 mach64_pix_width(u32 dst, u32 comp, u32 scale)
{
	return (dst << MACH64_DP_DST_PIX_WIDTH_SHIFT) |
	       (comp << MACH64_DP_COMP_PIX_WIDTH_SHIFT) |
	       (dst << MACH64_DP_SRC_PIX_WIDTH_SHIFT) |
	       (dst << MACH64_DP_HOST_PIX_WIDTH_SHIFT) |
	       (scale << MACH64_DP_SCALE_PIX_WIDTH_SHIFT);
}

static void mach64_emit_context(struct mach64_submit *s)
{
	struct mach64_device *mdev = s->mdev;
	struct drm_mach64_pkt_context *ctx = &s->ctx;

	mach64_out_reg(mdev, MACH64_DST_OFF_PITCH, s->dst_off_pitch);
	mach64_out_reg(mdev, MACH64_Z_OFF_PITCH, s->z_off_pitch);
	mach64_out_reg(mdev, MACH64_Z_CNTL, s->z_cntl);
	mach64_out_reg(mdev, MACH64_ALPHA_TST_CNTL, ctx->alpha_tst_cntl);
	mach64_out_reg(mdev, MACH64_DP_FOG_CLR, ctx->dp_fog_clr);
	mach64_out_reg(mdev, MACH64_DP_WRITE_MASK, ctx->dp_write_mask);
	mach64_out_reg(mdev, MACH64_SETUP_CNTL, ctx->setup_cntl);
	mach64_out_reg(mdev, MACH64_DP_MIX, ctx->dp_mix);
	mach64_out_reg(mdev, MACH64_DP_SRC, MACH64_BKGD_SRC_3D |
		       MACH64_FRGD_SRC_3D | MACH64_MONO_SRC_ONE);
	mach64_out_reg(mdev, MACH64_CLR_CMP_CNTL, 0);
	mach64_out_reg(mdev, MACH64_DST_CNTL, MACH64_DST_X_LEFT_TO_RIGHT |
		       MACH64_DST_Y_TOP_TO_BOTTOM);
}

static void mach64_emit_texture(struct mach64_submit *s)
{
	struct mach64_device *mdev = s->mdev;
	u32 scale = s->ctx.scale_3d_cntl;
	u32 tex0 = s->color_format, tex1 = s->color_format;
	u32 levels[MACH64_TEX_LEVELS];
	u32 tex_cntl, max_log2;
	int i;

	/* Texturing without a texture falls back to shading */
	if ((scale & MACH64_SCALE_3D_FCN_MASK) == MACH64_SCALE_3D_FCN_TEXTURE &&
	    !s->tex_valid[0])
		scale |= MACH64_SCALE_3D_FCN_SHADE;
	if (s->tex_valid[0])
		tex0 = s->tex_format[0];
	if (s->tex_valid[1])
		tex1 = s->tex_format[1];

	mach64_out_reg(mdev, MACH64_SCALE_3D_CNTL, scale);
	mach64_out_reg(mdev, MACH64_DP_PIX_WIDTH,
		       mach64_pix_width(s->color_format, tex1, tex0));

	/* No composite texture either, TEX_n_OFF hold stale addresses */
	if (!s->tex_valid[0]) {
		mach64_out_reg(mdev, MACH64_TEX_CNTL, 0);
		return;
	}

	tex_cntl = s->tex_cntl | MACH64_TEX_CACHE_FLUSH;
	if (s->tex_agp)
		tex_cntl |= MACH64_TEX_SRC_AGP;
	if (!s->tex_valid[1])
		tex_cntl &= ~MACH64_TEXTURE_COMPOSITE;

	/* TEX_n_OFF holds the level whose larger dimension is 2^n; levels
	 * smaller than the last one given read inside it
	 */
	max_log2 = (s->tex_size_pitch >> 4) & 0xf;
	for (i = 0; i < MACH64_TEX_LEVELS; i++) {
		u32 level = i > max_log2 ? 0 : max_log2 - i;

		levels[i] = s->tex_level_offset[min(level, s->tex_levels - 1)];
	}

	mach64_out_reg(mdev, MACH64_TEX_SIZE_PITCH, s->tex_size_pitch);
	mach64_out_reg(mdev, MACH64_TEX_CNTL, tex_cntl);
	mach64_out_regs(mdev, MACH64_TEX_0_OFF, MACH64_TEX_LEVELS, levels);
	mach64_out_reg(mdev, MACH64_SECONDARY_TEX_OFF,
		       s->tex_valid[1] ? s->tex_offset[1] : s->tex_offset[0]);
}

static void mach64_emit_clip(struct mach64_submit *s)
{
	struct mach64_device *mdev = s->mdev;
	struct drm_mach64_pkt_clip *box = &s->clip;

	/* The scissor is inclusive */
	mach64_out_reg(mdev, MACH64_SC_LEFT_RIGHT, ((box->x2 - 1) << 16) | box->x1);
	mach64_out_reg(mdev, MACH64_SC_TOP_BOTTOM, ((box->y2 - 1) << 16) | box->y1);
}

static void mach64_emit_state(struct mach64_submit *s)
{
	if (s->dirty & (MACH64_UPLOAD_CONTEXT | MACH64_UPLOAD_TEXTURE))
		mach64_emit_texture(s);
	if (s->dirty & MACH64_UPLOAD_CONTEXT)
		mach64_emit_context(s);
	if (s->dirty & MACH64_UPLOAD_CLIP)
		mach64_emit_clip(s);
	s->dirty = 0;
}

/* ================================================================
 * Packet validation
 */

static int mach64_check_bo(struct mach64_submit *s, u32 index, u32 offset,
			   u64 size, u32 flags, struct mach64_submit_bo **psbo)
{
	struct mach64_submit_bo *sbo;

	if (index >= s->nr_bos)
		return MACH64_REJECT(s, "bo index %u of %u", index, s->nr_bos);

	sbo = &s->bos[index];
	if (!(sbo->flags & flags))
		return MACH64_REJECT(s, "bo %u flags 0x%x, need 0x%x", index,
				     sbo->flags, flags);
	if ((u64)offset + size > sbo->bo->tbo.base.size)
		return MACH64_REJECT(s, "bo %u access 0x%x+0x%llx beyond 0x%zx",
				     index, offset, size, sbo->bo->tbo.base.size);

	*psbo = sbo;
	return 0;
}

/* Render targets and blits only work in video memory */
static int mach64_lookup_bo(struct mach64_submit *s, u32 index, u32 offset,
			    u64 size, u32 flags, u32 *addr)
{
	struct mach64_submit_bo *sbo;
	int ret;

	ret = mach64_check_bo(s, index, offset, size, flags, &sbo);
	if (ret)
		return ret;

	sbo->vram_only = true;
	*addr = sbo->offset + offset;
	return 0;
}

static bool mach64_rt_format(u32 format)
{
	return format == MACH64_DATATYPE_ARGB1555 ||
	       format == MACH64_DATATYPE_RGB565 ||
	       format == MACH64_DATATYPE_ARGB8888;
}

/* Offset and pitch of the DST/SRC/Z_OFF_PITCH registers */
static int mach64_check_surface(struct mach64_submit *s, u32 offset, u32 pitch)
{
	if (offset % 8 || !pitch || pitch % 8 || pitch > MACH64_MAX_PITCH)
		return MACH64_REJECT(s, "surface offset 0x%x pitch %u", offset,
				     pitch);
	return 0;
}

static u32 mach64_off_pitch(u32 addr, u32 pitch)
{
	return ((pitch / 8) << 22) | (addr >> 3);
}

static int mach64_pkt_context(struct mach64_submit *s, const u32 *data)
{
	struct drm_mach64_pkt_context ctx;
	u32 cpp, color, depth;
	int ret;

	memcpy(&ctx, data, sizeof(ctx));

	if (!mach64_rt_format(ctx.color_format))
		return MACH64_REJECT(s, "context format %u", ctx.color_format);
	cpp = mach64_format_cpp(ctx.color_format);

	ret = mach64_check_surface(s, ctx.color_offset, ctx.color_pitch);
	if (ret)
		return ret;
	if (!ctx.width || ctx.width > ctx.color_pitch ||
	    !ctx.height || ctx.height > MACH64_MAX_HEIGHT)
		return MACH64_REJECT(s, "context %ux%u pitch %u", ctx.width,
				     ctx.height, ctx.color_pitch);

	ret = mach64_lookup_bo(s, ctx.color_bo, ctx.color_offset,
			       (u64)ctx.color_pitch * ctx.height * cpp,
			       MACH64_SUBMIT_BO_WRITE, &color);
	if (ret)
		return ret;
	s->dst_off_pitch = mach64_off_pitch(color, ctx.color_pitch);

	/* The depth buffer is always 16 bit */
	ctx.z_cntl &= MACH64_Z_EN | MACH64_Z_TEST_MASK | MACH64_Z_MASK_EN;
	if (ctx.depth_bo != MACH64_NO_BO) {
		ret = mach64_check_surface(s, ctx.depth_offset, ctx.depth_pitch);
		if (ret)
			return ret;
		if (ctx.width > ctx.depth_pitch)
			return MACH64_REJECT(s, "context width %u depth pitch %u",
					     ctx.width, ctx.depth_pitch);
		ret = mach64_lookup_bo(s, ctx.depth_bo, ctx.depth_offset,
				       (u64)ctx.depth_pitch * ctx.height * 2,
				       MACH64_SUBMIT_BO_WRITE, &depth);
		if (ret)
			return ret;
		s->z_off_pitch = mach64_off_pitch(depth, ctx.depth_pitch);
		s->z_cntl = ctx.z_cntl;
	} else {
		s->z_off_pitch = s->dst_off_pitch;
		s->z_cntl = 0;
	}

	switch (ctx.scale_3d_cntl & MACH64_SCALE_3D_FCN_MASK) {
	case MACH64_SCALE_3D_FCN_TEXTURE:
	case MACH64_SCALE_3D_FCN_SHADE:
		break;
	default:
		return MACH64_REJECT(s, "context scale_3d_cntl 0x%x",
				     ctx.scale_3d_cntl);
	}
	/* The source must not be the host data FIFO */
	ctx.scale_3d_cntl &= ~MACH64_SRC_3D_HOST_FIFO;
	ctx.setup_cntl &= MACH64_SETUP_CNTL_MASK;
	ctx.dp_mix &= MACH64_DP_MIX_MASK;

	s->ctx = ctx;
	s->ctx_valid = true;
	s->color_format = ctx.color_format;
	s->tex_valid[0] = false;
	s->tex_valid[1] = false;
	s->clip.x1 = 0;
	s->clip.y1 = 0;
	s->clip.x2 = ctx.width;
	s->clip.y2 = ctx.height;
	s->dirty = MACH64_UPLOAD_CONTEXT | MACH64_UPLOAD_TEXTURE |
		   MACH64_UPLOAD_CLIP;
	return 0;
}

static int mach64_pkt_texture(struct mach64_submit *s,
			      const struct drm_mach64_pkt_texture_mip *mip)
{
	const struct drm_mach64_pkt_texture pkt = mip->tex;
	struct mach64_submit_bo *sbo[2] = { NULL, NULL };
	u32 size_pitch = 0;
	int i, ret;

	if (!s->ctx_valid)
		return MACH64_REJECT(s, "texture without context");
	if (pkt.pad || (pkt.unit[0].bo == MACH64_NO_BO &&
			pkt.unit[1].bo != MACH64_NO_BO))
		return MACH64_REJECT(s, "texture units");

	for (i = 0; i < 2; i++) {
		const struct drm_mach64_tex_unit *u = &pkt.unit[i];
		u32 cpp = mach64_format_cpp(u->format);

		s->tex_valid[i] = false;
		if (u->bo == MACH64_NO_BO)
			continue;

		if (!cpp || u->offset % 8 ||
		    u->log2_width > MACH64_MAX_TEX_LOG2 ||
		    u->log2_height > MACH64_MAX_TEX_LOG2)
			return MACH64_REJECT(s, "texture unit %d format %u offset 0x%x %ux%u",
					     i, u->format, u->offset,
					     u->log2_width, u->log2_height);

		ret = mach64_check_bo(s, u->bo, u->offset,
				      (u64)cpp << (u->log2_width + u->log2_height),
				      MACH64_SUBMIT_BO_READ, &sbo[i]);
		if (ret)
			return ret;

		if (i == 0) {
			u32 max_log2 = max(u->log2_width, u->log2_height);
			u32 l;

			if (!mip->levels || mip->levels > max_log2 + 1 ||
			    mip->level_offset[0] != u->offset)
				return MACH64_REJECT(s, "texture levels %u", mip->levels);
			for (l = 1; l < mip->levels; l++) {
				u32 w = u->log2_width - min(l, u->log2_width);
				u32 h = u->log2_height - min(l, u->log2_height);

				if (mip->level_offset[l] % 8)
					return MACH64_REJECT(s, "texture level %u offset 0x%x",
							     l, mip->level_offset[l]);
				ret = mach64_check_bo(s, u->bo, mip->level_offset[l],
						      (u64)cpp << (w + h),
						      MACH64_SUBMIT_BO_READ, &sbo[0]);
				if (ret)
					return ret;
			}
		}

		/* Log2 of pitch, of the larger dimension and of the height */
		size_pitch |= (u->log2_width |
			       (max(u->log2_width, u->log2_height) << 4) |
			       (u->log2_height << 8)) << (16 * i);
		s->tex_format[i] = u->format;
		s->tex_offset[i] = sbo[i]->offset + u->offset;
		s->tex_valid[i] = true;
	}

	if (s->tex_valid[0]) {
		s->tex_levels = mip->levels;
		for (i = 0; i < mip->levels; i++)
			s->tex_level_offset[i] = sbo[0]->offset + mip->level_offset[i];
	}

	if (s->tex_valid[1]) {
		mach64_group_union(s, sbo[0] - s->bos, sbo[1] - s->bos);
		if (s->emit && sbo[0]->agp != sbo[1]->agp)
			return MACH64_REJECT(s, "textures in VRAM and AGP");
	}

	s->tex_agp = s->tex_valid[0] && sbo[0]->agp;
	s->tex_size_pitch = size_pitch;
	/* Only linear uncompressed images are validated */
	s->tex_cntl = pkt.tex_cntl & ~(MACH64_TEX_SRC_AGP | MACH64_TEX_CACHE_FLUSH |
				       MACH64_TEXTURE_TILING |
				       MACH64_COMPOSITE_TEX_TILING |
				       MACH64_TEX_VQ_COMPRESSED |
				       MACH64_COMP_TEX_VQ_COMPRESSED);
	s->dirty |= MACH64_UPLOAD_TEXTURE;
	return 0;
}

static int mach64_pkt_clip(struct mach64_submit *s, const u32 *data)
{
	const struct drm_mach64_pkt_clip *pkt = (const void *)data;

	if (!s->ctx_valid)
		return MACH64_REJECT(s, "clip without context");
	if (pkt->x1 >= pkt->x2 || pkt->x2 > s->ctx.width ||
	    pkt->y1 >= pkt->y2 || pkt->y2 > s->ctx.height)
		return MACH64_REJECT(s, "clip %u,%u-%u,%u in %ux%u", pkt->x1,
				     pkt->y1, pkt->x2, pkt->y2, s->ctx.width,
				     s->ctx.height);
	s->clip = *pkt;
	s->dirty |= MACH64_UPLOAD_CLIP;
	return 0;
}

static bool mach64_vtx_regs(u32 first, u32 last)
{
	return (first >= MACH64_VTX_REG_FIRST && last <= MACH64_VTX_REG_LAST) ||
	       (first >= MACH64_VTX_REG2_FIRST && last <= MACH64_VTX_REG2_LAST);
}

/* Vertex data are register writes to the setup engine, verified to stay
 * inside its registers
 */
static int mach64_pkt_vertex(struct mach64_submit *s, const u32 *data, u32 ndw)
{
	struct mach64_device *mdev = s->mdev;
	const __le32 *p = (const __le32 *)data;
	u32 pos = 0;
	int ret;

	if (!s->ctx_valid || !ndw || ndw * sizeof(u32) > MACH64_VERTEX_MAX)
		return MACH64_REJECT(s, "vertex packet of %u dwords, context %d",
				     ndw, s->ctx_valid);

	if (!s->emit) {
		while (pos < ndw) {
			u32 hdr = le32_to_cpu(p[pos]);
			u32 count = (hdr >> 16) + 1;
			u32 reg = hdr & 0xffff;

			if (count > ndw - pos - 1 ||
			    !mach64_vtx_regs(reg, reg + count - 1))
				return MACH64_REJECT(s, "vertex register 0x%x count %u at %u",
						     reg, count, pos);
			pos += count + 1;
		}
		return 0;
	}

	ret = mach64_ring_begin(mdev, MACH64_STATE_DWORDS + ndw);
	if (ret)
		return ret;

	mach64_emit_state(s);
	mach64_out_le(mdev, data, ndw);
	atomic64_add(ndw * sizeof(u32), &mdev->stats.vtx_bytes);
	return 0;
}

static int mach64_check_rect(struct mach64_submit *s, u32 index, u32 offset,
			     u32 pitch, u32 cpp, u32 x, u32 y, u32 w, u32 h,
			     u32 flags, u32 *addr)
{
	u64 extent;
	int ret;

	ret = mach64_check_surface(s, offset, pitch);
	if (ret)
		return ret;
	if (!w || !h || (u64)x + w > pitch || (u64)y + h > MACH64_MAX_HEIGHT)
		return MACH64_REJECT(s, "rect %u,%u %ux%u pitch %u", x, y, w, h,
				     pitch);

	extent = ((u64)(y + h - 1) * pitch + x + w) * cpp;
	return mach64_lookup_bo(s, index, offset, extent, flags, addr);
}

/* 2D state shared by clears and blits */
static void mach64_emit_2d(struct mach64_device *mdev, u32 format, u32 x,
			   u32 y, u32 w, u32 h, u32 dst_cntl, u32 write_mask)
{
	mach64_out_reg(mdev, MACH64_Z_CNTL, 0);
	mach64_out_reg(mdev, MACH64_SCALE_3D_CNTL, 0);
	mach64_out_reg(mdev, MACH64_SC_LEFT_RIGHT, ((x + w - 1) << 16) | x);
	mach64_out_reg(mdev, MACH64_SC_TOP_BOTTOM, ((y + h - 1) << 16) | y);
	mach64_out_reg(mdev, MACH64_CLR_CMP_CNTL, 0);
	mach64_out_reg(mdev, MACH64_DST_CNTL, dst_cntl);
	mach64_out_reg(mdev, MACH64_DP_PIX_WIDTH,
		       mach64_pix_width(format, format, format));
	mach64_out_reg(mdev, MACH64_DP_WRITE_MASK, write_mask);
	mach64_out_reg(mdev, MACH64_DP_MIX, MACH64_BKGD_MIX_D | MACH64_FRGD_MIX_S);
}

#define MACH64_2D_DWORDS	(9 * 2)

static int mach64_pkt_clear(struct mach64_submit *s, const u32 *data)
{
	struct mach64_device *mdev = s->mdev;
	struct drm_mach64_pkt_clear pkt;
	u32 dst;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (!mach64_rt_format(pkt.format))
		return MACH64_REJECT(s, "clear format %u", pkt.format);
	ret = mach64_check_rect(s, pkt.bo, pkt.offset, pkt.pitch,
				mach64_format_cpp(pkt.format), pkt.x, pkt.y,
				pkt.width, pkt.height, MACH64_SUBMIT_BO_WRITE,
				&dst);
	if (ret || !s->emit)
		return ret;

	ret = mach64_ring_begin(mdev, MACH64_2D_DWORDS + 4 * 2);
	if (ret)
		return ret;

	mach64_emit_2d(mdev, pkt.format, pkt.x, pkt.y, pkt.width, pkt.height,
		       MACH64_DST_X_LEFT_TO_RIGHT | MACH64_DST_Y_TOP_TO_BOTTOM,
		       pkt.write_mask);
	mach64_out_reg(mdev, MACH64_DP_FRGD_CLR, pkt.value);
	mach64_out_reg(mdev, MACH64_DP_SRC, MACH64_BKGD_SRC_FRGD_CLR |
		       MACH64_FRGD_SRC_FRGD_CLR | MACH64_MONO_SRC_ONE);
	mach64_out_reg(mdev, MACH64_DST_OFF_PITCH, mach64_off_pitch(dst, pkt.pitch));
	mach64_out_reg(mdev, MACH64_DST_Y_X, (pkt.x << 16) | pkt.y);
	mach64_out_reg(mdev, MACH64_DST_HEIGHT_WIDTH, (pkt.width << 16) | pkt.height);

	/* Make sure we restore the 3D state next time */
	s->dirty |= MACH64_UPLOAD_CONTEXT | MACH64_UPLOAD_TEXTURE |
		    MACH64_UPLOAD_CLIP;
	return 0;
}

static int mach64_pkt_blit(struct mach64_submit *s, const u32 *data)
{
	struct mach64_device *mdev = s->mdev;
	struct drm_mach64_pkt_blit pkt;
	u32 src, dst, cpp, dst_cntl;
	u32 sx, sy, dx, dy;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (!mach64_rt_format(pkt.format))
		return MACH64_REJECT(s, "blit format %u", pkt.format);
	cpp = mach64_format_cpp(pkt.format);
	ret = mach64_check_rect(s, pkt.src_bo, pkt.src_offset, pkt.src_pitch,
				cpp, pkt.src_x, pkt.src_y, pkt.width,
				pkt.height, MACH64_SUBMIT_BO_READ, &src);
	if (ret)
		return ret;
	ret = mach64_check_rect(s, pkt.dst_bo, pkt.dst_offset, pkt.dst_pitch,
				cpp, pkt.dst_x, pkt.dst_y, pkt.width,
				pkt.height, MACH64_SUBMIT_BO_WRITE, &dst);
	if (ret || !s->emit)
		return ret;

	/* Overlapping copies inside one surface run against the move, like
	 * the X driver: without X or Y direction bit start at the far edge
	 */
	dst_cntl = MACH64_DST_X_LEFT_TO_RIGHT | MACH64_DST_Y_TOP_TO_BOTTOM;
	if (src == dst && pkt.src_pitch == pkt.dst_pitch) {
		if (pkt.src_y < pkt.dst_y)
			dst_cntl &= ~MACH64_DST_Y_TOP_TO_BOTTOM;
		else if (pkt.src_y == pkt.dst_y && pkt.src_x < pkt.dst_x)
			dst_cntl &= ~MACH64_DST_X_LEFT_TO_RIGHT;
	}
	sx = pkt.src_x;
	sy = pkt.src_y;
	dx = pkt.dst_x;
	dy = pkt.dst_y;
	if (!(dst_cntl & MACH64_DST_X_LEFT_TO_RIGHT)) {
		sx += pkt.width - 1;
		dx += pkt.width - 1;
	}
	if (!(dst_cntl & MACH64_DST_Y_TOP_TO_BOTTOM)) {
		sy += pkt.height - 1;
		dy += pkt.height - 1;
	}

	ret = mach64_ring_begin(mdev, MACH64_2D_DWORDS + 7 * 2);
	if (ret)
		return ret;

	mach64_emit_2d(mdev, pkt.format, pkt.dst_x, pkt.dst_y, pkt.width,
		       pkt.height, dst_cntl, pkt.write_mask);
	mach64_out_reg(mdev, MACH64_DP_SRC, MACH64_BKGD_SRC_BKGD_CLR |
		       MACH64_FRGD_SRC_BLIT | MACH64_MONO_SRC_ONE);
	mach64_out_reg(mdev, MACH64_SRC_OFF_PITCH, mach64_off_pitch(src, pkt.src_pitch));
	mach64_out_reg(mdev, MACH64_DST_OFF_PITCH, mach64_off_pitch(dst, pkt.dst_pitch));
	mach64_out_reg(mdev, MACH64_SRC_Y_X, (sx << 16) | sy);
	mach64_out_reg(mdev, MACH64_SRC_WIDTH1, pkt.width);
	mach64_out_reg(mdev, MACH64_DST_Y_X, (dx << 16) | dy);
	mach64_out_reg(mdev, MACH64_DST_HEIGHT_WIDTH, (pkt.width << 16) | pkt.height);

	s->dirty |= MACH64_UPLOAD_CONTEXT | MACH64_UPLOAD_TEXTURE |
		    MACH64_UPLOAD_CLIP;
	return 0;
}

static const u32 mach64_pkt_size[] = {
	[MACH64_PKT_CONTEXT] = sizeof(struct drm_mach64_pkt_context) / 4,
	[MACH64_PKT_TEXTURE] = sizeof(struct drm_mach64_pkt_texture) / 4,
	[MACH64_PKT_CLIP] = sizeof(struct drm_mach64_pkt_clip) / 4,
	[MACH64_PKT_CLEAR] = sizeof(struct drm_mach64_pkt_clear) / 4,
	[MACH64_PKT_BLIT] = sizeof(struct drm_mach64_pkt_blit) / 4,
	[MACH64_PKT_TEXTURE_MIP] = sizeof(struct drm_mach64_pkt_texture_mip) / 4,
};

static int mach64_submit_parse(struct mach64_submit *s, const u32 *cmds, u32 ndw)
{
	u32 pos = 0;
	int ret;

	s->ctx_valid = false;
	s->tex_valid[0] = false;
	s->tex_valid[1] = false;
	s->dirty = 0;

	while (pos < ndw) {
		u32 hdr = cmds[pos++];
		u32 type = MACH64_PKT_TYPE(hdr);
		u32 len = MACH64_PKT_NDW(hdr);
		const u32 *data = &cmds[pos];

		if (len > ndw - pos)
			return MACH64_REJECT(s, "packet 0x%x at %u overruns %u dwords",
					     hdr, pos - 1, ndw);
		if (type != MACH64_PKT_VERTEX &&
		    (type >= ARRAY_SIZE(mach64_pkt_size) || !mach64_pkt_size[type] ||
		     len != mach64_pkt_size[type]))
			return MACH64_REJECT(s, "packet 0x%x at %u", hdr, pos - 1);

		switch (type) {
		case MACH64_PKT_CONTEXT:
			ret = mach64_pkt_context(s, data);
			break;
		case MACH64_PKT_TEXTURE: {
			struct drm_mach64_pkt_texture_mip mip = { .levels = 1 };

			memcpy(&mip.tex, data, sizeof(mip.tex));
			mip.level_offset[0] = mip.tex.unit[0].offset;
			ret = mach64_pkt_texture(s, &mip);
			break;
		}
		case MACH64_PKT_TEXTURE_MIP: {
			struct drm_mach64_pkt_texture_mip mip;

			memcpy(&mip, data, sizeof(mip));
			ret = mach64_pkt_texture(s, &mip);
			break;
		}
		case MACH64_PKT_CLIP:
			ret = mach64_pkt_clip(s, data);
			break;
		case MACH64_PKT_VERTEX:
			ret = mach64_pkt_vertex(s, data, len);
			break;
		case MACH64_PKT_CLEAR:
			ret = mach64_pkt_clear(s, data);
			break;
		case MACH64_PKT_BLIT:
			ret = mach64_pkt_blit(s, data);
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
 * Buffer placement
 */

/* Duplicate list entries share the memory, so they join one group and the
 * video memory need of any member applies to the whole group
 */
static void mach64_submit_groups(struct mach64_submit *s)
{
	u32 i;

	for (i = 0; i < s->nr_bos; i++)
		s->bos[i].bo->submit_first = U32_MAX;
	for (i = 0; i < s->nr_bos; i++) {
		struct mach64_bo *bo = s->bos[i].bo;

		if (bo->submit_first == U32_MAX)
			bo->submit_first = i;
		else
			mach64_group_union(s, i, bo->submit_first);
	}

	for (i = 0; i < s->nr_bos; i++)
		if (s->bos[i].vram_only)
			s->bos[mach64_group_find(s, i)].group_vram = true;
	for (i = 0; i < s->nr_bos; i++)
		s->bos[i].vram_only = s->bos[mach64_group_find(s, i)].group_vram;
}

static int mach64_submit_place(struct mach64_submit *s)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct mach64_device *mdev = s->mdev;
	u32 i, g;
	int ret;

	for (i = 0; i < s->nr_bos; i++) {
		struct mach64_bo *bo = s->bos[i].bo;

		if (s->bos[i].vram_only)
			mach64_bo_placement(bo, MACH64_GEM_DOMAIN_VRAM);
		else
			mach64_bo_placement_texture(bo, false);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(&mdev->drm, "submit: bo %u of %zu bytes not placed: %d\n",
				       i, bo->tbo.base.size, ret);
			return ret;
		}
	}

	/* Textures used together must share VRAM or AGP, move groups to AGP */
	for (i = 0; i < s->nr_bos; i++) {
		struct mach64_submit_bo *root = &s->bos[mach64_group_find(s, i)];

		if (mach64_bo_in_agp(root->bo) != mach64_bo_in_agp(s->bos[i].bo))
			root->group_mixed = true;
	}
	for (i = 0; i < s->nr_bos; i++) {
		struct mach64_bo *bo = s->bos[i].bo;

		g = mach64_group_find(s, i);
		if (!s->bos[g].group_mixed || mach64_bo_in_agp(bo))
			continue;
		mach64_bo_placement_texture(bo, true);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(&mdev->drm, "submit: bo %u of %zu bytes not placed in AGP: %d\n",
				       i, bo->tbo.base.size, ret);
			return ret;
		}
	}

	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s->nr_bos; i++) {
		s->bos[i].agp = mach64_bo_in_agp(s->bos[i].bo);
		s->bos[i].offset = mach64_bo_offset(s->bos[i].bo);
	}
	return 0;
}

/* ================================================================
 * Submission
 */

static int mach64_engine_wait(struct mach64_device *mdev,
			      struct drm_file *file_priv)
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

int mach64_submit_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct mach64_device *mdev = to_mach64_device(dev);
	struct drm_mach64_submit *args = data;
	struct drm_mach64_submit_bo *ubos = NULL;
	struct mach64_submit s = { .mdev = mdev };
	struct dma_fence *fence, *foreign = NULL;
	struct drm_exec exec;
	ktime_t t0, tv;
	u64 seq_start;
	u32 *cmds = NULL;
	u32 i;
	int ret;

	t0 = ktime_get();

	if (args->flags || args->pad || !args->cmds_size ||
	    args->cmds_size % 4 || args->cmds_size > MACH64_MAX_SUBMIT_SIZE ||
	    args->nr_bos > MACH64_MAX_SUBMIT_BOS)
		return MACH64_REJECT(&s, "flags 0x%x, %u bytes, %u bos",
				     args->flags, args->cmds_size, args->nr_bos);

	cmds = kvmalloc(args->cmds_size, GFP_KERNEL);
	ubos = kvmalloc_array(args->nr_bos, sizeof(*ubos), GFP_KERNEL);
	s.bos = kvcalloc(args->nr_bos, sizeof(*s.bos), GFP_KERNEL);
	if (!cmds || (args->nr_bos && (!ubos || !s.bos))) {
		ret = -ENOMEM;
		goto out_free;
	}

	if (copy_from_user(cmds, u64_to_user_ptr(args->cmds), args->cmds_size) ||
	    copy_from_user(ubos, u64_to_user_ptr(args->bos),
			   args->nr_bos * sizeof(*ubos))) {
		ret = -EFAULT;
		goto out_free;
	}

	for (i = 0; i < args->nr_bos; i++) {
		struct drm_gem_object *gem;

		if (!ubos[i].flags ||
		    ubos[i].flags & ~(MACH64_SUBMIT_BO_READ | MACH64_SUBMIT_BO_WRITE)) {
			ret = MACH64_REJECT(&s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s.bos[s.nr_bos].bo = to_mach64_bo(gem);
		s.bos[s.nr_bos].flags = ubos[i].flags;
		s.bos[s.nr_bos].group = s.nr_bos;
		s.nr_bos++;
		if (to_mach64_bo(gem)->domain != MACH64_GEM_DOMAIN_VRAM) {
			ret = MACH64_REJECT(&s, "bo %u is a system memory bo", i);
			goto out_put;
		}
	}

retry:
	ret = mach64_engine_wait(mdev, file_priv);
	if (ret)
		goto out_put;

	drm_exec_init(&exec, DRM_EXEC_INTERRUPTIBLE_WAIT |
		      DRM_EXEC_IGNORE_DUPLICATES, s.nr_bos);
	drm_exec_until_all_locked(&exec) {
		for (i = 0; i < s.nr_bos; i++) {
			ret = drm_exec_prepare_obj(&exec,
						   &s.bos[i].bo->tbo.base, 1);
			drm_exec_retry_on_contention(&exec);
			if (ret)
				goto out_unlock;
		}
	}

	/* Renders of an importer (PRIME) finish first, waited for unlocked */
	for (i = 0; i < s.nr_bos && !foreign; i++)
		foreign = drm_ttm_vram_prime_foreign_fence(&s.bos[i].bo->tbo.base,
							   mdev->fence_context,
							   s.bos[i].flags & MACH64_SUBMIT_BO_WRITE);
	if (foreign) {
		drm_exec_fini(&exec);
		mutex_unlock(&mdev->submit_lock);
		ret = dma_fence_wait(foreign, true);
		dma_fence_put(foreign);
		foreign = NULL;
		if (ret)
			goto out_put;
		goto retry;
	}

	/* Validate the whole stream before anything reaches the engine, this
	 * also finds the buffers used only as textures and their pairing
	 */
	ret = mach64_submit_parse(&s, cmds, args->cmds_size / 4);
	if (ret)
		goto out_unlock;

	tv = ktime_get();
	mach64_submit_groups(&s);
	ret = mach64_submit_place(&s);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), tv)),
		     &mdev->stats.validate_ns);
	if (ret)
		goto out_unlock;

	seq_start = mdev->seq_queued;
	s.emit = true;
	ret = mach64_submit_parse(&s, cmds, args->cmds_size / 4);
	if (!ret)
		ret = mach64_ring_kick(mdev);
	if (ret)
		mdev->tail = 0;

	/* Batches queued before a failure still reference the buffers */
	if (mdev->seq_queued != seq_start) {
		fence = mach64_fence_create(mdev, mdev->seq_queued);
		if (!fence) {
			mach64_wait_idle_locked(mdev);
		} else {
			/* One fence per object: a listed duplicate has only
			 * one reserved slot, its uses are combined
			 */
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags = 0;
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags |= s.bos[i].flags;
			for (i = 0; i < s.nr_bos; i++) {
				struct mach64_bo *bo = s.bos[i].bo;

				if (!bo->submit_flags)
					continue;
				dma_resv_add_fence(bo->tbo.base.resv, fence,
						   (bo->submit_flags & MACH64_SUBMIT_BO_WRITE) ?
						   DMA_RESV_USAGE_WRITE :
						   DMA_RESV_USAGE_READ);
				bo->submit_flags = 0;
			}
			dma_fence_put(fence);
		}
	}

out_unlock:
	drm_exec_fini(&exec);
	mutex_unlock(&mdev->submit_lock);
	atomic64_inc(&mdev->stats.submits);
	atomic64_add(args->cmds_size, &mdev->stats.cmd_bytes);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)), &mdev->stats.submit_ns);
out_put:
	for (i = 0; i < s.nr_bos; i++)
		drm_gem_object_put(&s.bos[i].bo->tbo.base);
out_free:
	kvfree(s.bos);
	kvfree(ubos);
	kvfree(cmds);
	return ret;
}

/* ================================================================
 * MMIO engine ownership of the 2D display driver
 */

int mach64_engine_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct mach64_device *mdev = to_mach64_device(dev);
	struct drm_mach64_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	switch (args->op) {
	case MACH64_ENGINE_ACQUIRE:
		mutex_lock(&mdev->submit_lock);
		if (mdev->engine_owner && mdev->engine_owner != file_priv) {
			ret = -EBUSY;
		} else {
			ret = mach64_wait_idle_locked(mdev);
			if (!ret && mdev->engine_owner != file_priv) {
				mach64_dma_stop(mdev);
				mdev->engine_owner = file_priv;
				mdev->engine_since = ktime_get();
				atomic64_inc(&mdev->stats.engine_acquires);
			}
		}
		mutex_unlock(&mdev->submit_lock);
		return ret;
	case MACH64_ENGINE_RELEASE:
		if (mdev->engine_owner != file_priv)
			return -EINVAL;
		mach64_engine_release(mdev, file_priv);
		return 0;
	default:
		return -EINVAL;
	}
}

void mach64_engine_release(struct mach64_device *mdev, struct drm_file *file_priv)
{
	mutex_lock(&mdev->submit_lock);
	if (mdev->engine_owner == file_priv) {
		mdev->engine_owner = NULL;
		atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), mdev->engine_since)),
			     &mdev->stats.engine_held_ns);
		/* The 2D driver may have reset or reprogrammed the engine */
		mdev->hw_dirty = true;
	}
	mutex_unlock(&mdev->submit_lock);
	wake_up_all(&mdev->engine_queue);
}
