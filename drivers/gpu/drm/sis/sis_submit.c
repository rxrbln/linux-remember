// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Validated command submission for the SiS 300 series 3D and 2D engines.
 *
 * The DRI1 driver programmed the engines by MMIO from user space.  Here the
 * kernel parses a packet stream, checks every buffer access against the
 * buffer object bounds and writes the registers itself, using the register
 * sequences of the DRI1 Mesa driver and the X driver.
 *
 * Copyright 2003 Eric Anholt
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_auth.h>
#include <drm/drm_exec.h>

#include "sis_drv.h"

#define SIS_DIRTY_CONTEXT	0x1
#define SIS_DIRTY_TEX0		0x2
#define SIS_DIRTY_TEX1		0x4
#define SIS_DIRTY_CLIP		0x8

/* Limits of the 12 bit pitch fields (dwords) and the 13 bit clip fields */
#define SIS_MAX_PITCH		(SIS_DST_PITCH_MASK * 4)
#define SIS_MAX_DIM		4096
#define SIS_2D_MAX_PITCH	0xfffc
#define SIS_2D_MAX_HEIGHT	2048
#define SIS_TEX_MAX_LOG2	10	/* 1024 texels like the DRI1 driver */

struct sis_submit_bo {
	struct sis_bo *bo;
	u32 flags;
	u32 addr;		/* video memory offset or AGP bus address */
	bool agp;		/* placed in AGP memory */
	bool vram_only;		/* used other than as texture */
};

struct sis_tex_regs {
	bool valid;
	u32 set;
	u32 mip;
	u32 border;
	u32 nlevels;
	u32 addr[SIS_TEX_LEVELS];
	u32 pitch[SIS_TEX_LEVELS];	/* hardware encoding */
};

struct sis_submit {
	struct sis_device *sdev;
	struct sis_submit_bo *bos;
	u32 nr_bos;
	bool emit;
	bool wrote;		/* registers written in the emit pass */

	/* Sanitized 3D state */
	bool ctx_valid;
	u32 width, height;
	u32 tenable, tenable2, zset, zbias, zmask, zaddr;
	u32 alphaset, dstset, dstmask, dstaddr;
	u32 fogset, fogfar, foginv, fogdensity;
	u32 stencilset, stencilset2, blend;
	u32 texblend[5];
	struct sis_tex_regs tex[2];
	struct drm_sis_pkt_clip clip;
	u32 dirty;
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define SIS_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->sdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

/* ================================================================
 * Register emission
 */

#define OUT(reg, val)	sis_out(sdev, reg, val)

static int sis_emit_context(struct sis_submit *s)
{
	struct sis_device *sdev = s->sdev;

	/* Buffers may have moved or been written by the CPU */
	OUT(SIS_3D_TEnable, s->tenable | SIS_TE_TEX_CACHE_CLEAR);
	OUT(SIS_3D_TEnable, s->tenable);
	OUT(SIS_3D_TEnable2, s->tenable2);
	OUT(SIS_3D_ZSet, s->zset);
	OUT(SIS_3D_ZBias, s->zbias);
	OUT(SIS_3D_ZStWriteMask, s->zmask);
	OUT(SIS_3D_ZAddress, s->zaddr);
	OUT(SIS_3D_AlphaSet, s->alphaset);
	OUT(SIS_3D_DstSet, s->dstset);
	OUT(SIS_3D_DstAlphaWriteMask, s->dstmask);
	OUT(SIS_3D_DstAddress, s->dstaddr);
	OUT(SIS_3D_FogSet, s->fogset);
	OUT(SIS_3D_FogInverseDistance, s->foginv);
	OUT(SIS_3D_FogFarDistance, s->fogfar);
	OUT(SIS_3D_FogFactorDensity, s->fogdensity);
	OUT(SIS_3D_StencilSet, s->stencilset);
	OUT(SIS_3D_StencilSet2, s->stencilset2);
	OUT(SIS_3D_BlendMode, s->blend);
	OUT(SIS_3D_TextureBlendFactor, s->texblend[0]);
	OUT(SIS_3D_TextureColorBlendSet0, s->texblend[1]);
	OUT(SIS_3D_TextureColorBlendSet1, s->texblend[2]);
	OUT(SIS_3D_TextureAlphaBlendSet0, s->texblend[3]);
	OUT(SIS_3D_TextureAlphaBlendSet1, s->texblend[4]);
	return sis_queue_error(sdev);
}

static int sis_emit_texture(struct sis_submit *s, unsigned int unit)
{
	struct sis_device *sdev = s->sdev;
	struct sis_tex_regs *tex = &s->tex[unit];
	u32 base = unit * SIS_3D_TEXTURE1_OFFSET;
	u32 i;

	OUT(SIS_3D_TEnable, s->tenable | SIS_TE_TEX_CACHE_CLEAR);
	OUT(SIS_3D_TEnable, s->tenable);
	OUT(SIS_3D_TextureSet + base, tex->set);
	OUT(SIS_3D_TextureMip + base, tex->mip);
	OUT(SIS_3D_TextureBorderColor + base, tex->border);

	/* Even levels in the upper, odd levels in the lower half, unused
	 * levels repeat the last one so no stale address is ever fetched
	 */
	for (i = 0; i < SIS_TEX_LEVELS; i++) {
		u32 l = min(i, tex->nlevels - 1);

		OUT(SIS_3D_TextureAddress0 + base + i * 4, tex->addr[l]);
		if (i & 1)
			continue;
		OUT(SIS_3D_TexturePitch0 + base + i * 2, (tex->pitch[l] << 16) |
		    tex->pitch[min(i + 1, tex->nlevels - 1)]);
	}
	return sis_queue_error(sdev);
}

static int sis_emit_clip(struct sis_submit *s)
{
	struct sis_device *sdev = s->sdev;
	struct drm_sis_pkt_clip *c = &s->clip;

	/* Inclusive bounds */
	OUT(SIS_3D_ClipTopBottom, (c->y1 << 13) | (c->y2 - 1));
	OUT(SIS_3D_ClipLeftRight, (c->x1 << 13) | (c->x2 - 1));
	return sis_queue_error(sdev);
}

static int sis_emit_state(struct sis_submit *s)
{
	int ret;

	if (s->dirty & SIS_DIRTY_CONTEXT) {
		ret = sis_emit_context(s);
		if (ret)
			return ret;
		s->dirty &= ~SIS_DIRTY_CONTEXT;
	}
	if (s->dirty & SIS_DIRTY_TEX0) {
		ret = sis_emit_texture(s, 0);
		if (ret)
			return ret;
		s->dirty &= ~SIS_DIRTY_TEX0;
	}
	if (s->dirty & SIS_DIRTY_TEX1) {
		ret = sis_emit_texture(s, 1);
		if (ret)
			return ret;
		s->dirty &= ~SIS_DIRTY_TEX1;
	}
	if (s->dirty & SIS_DIRTY_CLIP) {
		ret = sis_emit_clip(s);
		if (ret)
			return ret;
		s->dirty &= ~SIS_DIRTY_CLIP;
	}
	return 0;
}

/* Closes a primitive list like mEndPrimitive() of the DRI1 driver */
static void sis_end_primitive(struct sis_device *sdev)
{
	sis_out8(sdev, SIS_3D_EndPrimitiveList, 0xff);
	sis_out(sdev, SIS_3D_Stipple0, 0xffffffff);
}

/* ================================================================
 * Packet validation
 */

static int sis_check_bo(struct sis_submit *s, u32 index, u32 offset,
			u64 size, u32 flags, struct sis_submit_bo **psbo)
{
	struct sis_submit_bo *sbo;

	if (index >= s->nr_bos)
		return SIS_REJECT(s, "bo index %u of %u", index, s->nr_bos);

	sbo = &s->bos[index];
	if (!(sbo->flags & flags))
		return SIS_REJECT(s, "bo %u flags 0x%x, need 0x%x", index,
				  sbo->flags, flags);
	if (!size || (u64)offset + size > sbo->bo->tbo.base.size)
		return SIS_REJECT(s, "bo %u access 0x%x+0x%llx beyond 0x%zx",
				  index, offset, size, sbo->bo->tbo.base.size);

	*psbo = sbo;
	return 0;
}

/* Render targets and 2D operations only work in video memory */
static int sis_lookup_bo(struct sis_submit *s, u32 index, u32 offset,
			 u64 size, u32 flags, u32 *addr)
{
	struct sis_submit_bo *sbo;
	int ret;

	ret = sis_check_bo(s, index, offset, size, flags, &sbo);
	if (ret)
		return ret;

	sbo->vram_only = true;
	*addr = sbo->addr + offset;
	return 0;
}

/* Bytes from the first to past the last pixel of a w x h rectangle */
static u64 sis_rect_extent(u32 pitch, u32 cpp, u32 w, u32 h)
{
	return (u64)(h - 1) * pitch + (u64)w * cpp;
}

static int sis_pkt_context(struct sis_submit *s, const u32 *data)
{
	struct drm_sis_pkt_context ctx;
	u32 cpp, zcpp = 0, dstfmt, zfmt = 0, zpitch;
	int ret;

	memcpy(&ctx, data, sizeof(ctx));

	switch (ctx.color_format) {
	case SIS_COLOR_RGB565:
		cpp = 2;
		dstfmt = SIS_DST_FORMAT_RGB565;
		break;
	case SIS_COLOR_ARGB8888:
		cpp = 4;
		dstfmt = SIS_DST_FORMAT_ARGB8888;
		break;
	default:
		return SIS_REJECT(s, "context color format %u", ctx.color_format);
	}

	if (!ctx.width || ctx.width > SIS_MAX_DIM ||
	    !ctx.height || ctx.height > SIS_MAX_DIM ||
	    !ctx.color_pitch || ctx.color_pitch % 4 ||
	    ctx.color_pitch > SIS_MAX_PITCH || ctx.width * cpp > ctx.color_pitch)
		return SIS_REJECT(s, "context %ux%u pitch %u", ctx.width,
				  ctx.height, ctx.color_pitch);
	if (ctx.color_offset % 16)
		return SIS_REJECT(s, "context color offset 0x%x", ctx.color_offset);

	ret = sis_lookup_bo(s, ctx.color_bo, ctx.color_offset,
			    sis_rect_extent(ctx.color_pitch, cpp, ctx.width,
					    ctx.height),
			    SIS_SUBMIT_BO_WRITE, &s->dstaddr);
	if (ret)
		return ret;

	if (ctx.depth_bo != SIS_NO_BO) {
		switch (ctx.depth_format) {
		case SIS_DEPTH_Z16:
			zcpp = 2;
			zfmt = SIS_ZFORMAT_Z16;
			break;
		case SIS_DEPTH_Z32:
			zcpp = 4;
			zfmt = SIS_ZFORMAT_Z32;
			break;
		case SIS_DEPTH_S8Z24:
			zcpp = 4;
			zfmt = SIS_ZFORMAT_S8Z24;
			break;
		default:
			return SIS_REJECT(s, "context depth format %u",
					  ctx.depth_format);
		}
		if (!ctx.depth_pitch || ctx.depth_pitch % 4 ||
		    ctx.depth_pitch > SIS_MAX_PITCH ||
		    ctx.width * zcpp > ctx.depth_pitch || ctx.depth_offset % 16)
			return SIS_REJECT(s, "context depth pitch %u offset 0x%x",
					  ctx.depth_pitch, ctx.depth_offset);
		ret = sis_lookup_bo(s, ctx.depth_bo, ctx.depth_offset,
				    sis_rect_extent(ctx.depth_pitch, zcpp,
						    ctx.width, ctx.height),
				    SIS_SUBMIT_BO_WRITE, &s->zaddr);
		if (ret)
			return ret;
		zpitch = ctx.depth_pitch;
	} else {
		/* Stray depth accesses stay inside the color buffer */
		zfmt = SIS_ZFORMAT_Z16;
		zpitch = ctx.color_pitch;
		s->zaddr = s->dstaddr;
	}

	s->tenable = ctx.tenable & (SIS_TE_DITHER | SIS_TE_BLEND | SIS_TE_FOG |
				    SIS_TE_SPECULAR | SIS_TE_FOG_PERSPECTIVE |
				    SIS_TE_TEX_CACHE | SIS_TE_TEX_PERSPECTIVE |
				    SIS_TE_TEXTURE | SIS_TE_CULL |
				    SIS_TE_TEX_NUM_USED | SIS_TE_ALPHA_TEST);
	if (ctx.depth_bo != SIS_NO_BO)
		s->tenable |= ctx.tenable & (SIS_TE_Z_TEST | SIS_TE_Z_WRITE);
	if (zfmt == SIS_ZFORMAT_S8Z24 && ctx.depth_bo != SIS_NO_BO)
		s->tenable |= ctx.tenable & (SIS_TE_STENCIL_BUFFER |
					     SIS_TE_STENCIL_TEST |
					     SIS_TE_STENCIL_WRITE);
	if (s->tenable & SIS_TE_TEXTURE) {
		u32 units = (s->tenable & SIS_TE_TEX_NUM_USED) >> 12;

		if (units < 1 || units > 2)
			return SIS_REJECT(s, "context tenable 0x%x", ctx.tenable);
	}
	s->tenable2 = ctx.tenable2 & (SIS_TE2_MIPMAP_BIAS | SIS_TE2_Z_MASK_WRITE |
				      SIS_TE2_STENCIL_MASK_WRITE |
				      SIS_TE2_ALPHA_MASK_WRITE |
				      SIS_TE2_COLOR_MASK_WRITE);

	s->zset = (ctx.zset & SIS_ZSET_TEST_MASK) | zfmt | (zpitch >> 2);
	s->zbias = ctx.zbias;
	s->zmask = ctx.zmask;
	s->alphaset = ctx.alphaset & SIS_ALPHA_KEEP_MASK;
	s->dstset = (ctx.dstset & SIS_DST_ROP_MASK) | dstfmt |
		    (ctx.color_pitch >> 2);
	s->dstmask = ctx.dstmask;
	s->fogset = ctx.fogset & SIS_FOG_KEEP_MASK;
	s->fogfar = ctx.fogfar & SIS_FOG_DIST_MASK;
	s->foginv = ctx.foginv & SIS_FOG_DIST_MASK;
	s->fogdensity = ctx.fogdensity & SIS_FOG_DENSITY_MASK;
	s->stencilset = (ctx.stencilset & SIS_STENCIL_KEEP_MASK) |
			SIS_STENCIL_FORMAT_8;
	s->stencilset2 = (ctx.stencilset2 & SIS_STENCIL2_KEEP_MASK) |
			 (zpitch >> 2);
	s->blend = ctx.blend & 0xff;
	s->texblend[0] = ctx.texblend_factor;
	s->texblend[1] = ctx.texblend_color0;
	s->texblend[2] = ctx.texblend_color1;
	s->texblend[3] = ctx.texblend_alpha0;
	s->texblend[4] = ctx.texblend_alpha1;

	/* The DRI1 driver addressed color in words and depth in dwords */
	s->dstaddr >>= 1;
	s->zaddr >>= 2;

	s->width = ctx.width;
	s->height = ctx.height;
	s->ctx_valid = true;
	s->clip.x1 = 0;
	s->clip.y1 = 0;
	s->clip.x2 = ctx.width;
	s->clip.y2 = ctx.height;
	s->dirty |= SIS_DIRTY_CONTEXT | SIS_DIRTY_CLIP;
	return 0;
}

static u32 sis_texel_bytes(u32 format)
{
	switch (format) {
	case SIS_TEXEL_A8:
	case SIS_TEXEL_I8:
	case SIS_TEXEL_L8:
	case SIS_TEXEL_RGB332:
		return 1;
	case SIS_TEXEL_AL88:
	case SIS_TEXEL_RGB565:
	case SIS_TEXEL_ARGB1555:
	case SIS_TEXEL_ARGB4444:
	case SIS_TEXEL_YUV422:
	case SIS_TEXEL_VUY422:
		return 2;
	case SIS_TEXEL_ARGB8888:
		return 4;
	default:
		return 0;
	}
}

/* Pitch as mantissa and power of two shift, like TransferTexturePitch() */
static int sis_texture_pitch(u32 pitch, u32 *enc)
{
	u32 shift;

	if (!pitch)
		return -EINVAL;
	shift = __ffs(pitch);
	if ((pitch >> shift) > 511 || shift > 15)
		return -EINVAL;
	*enc = (pitch >> shift) | (shift << 9);
	return 0;
}

static int sis_pkt_texture(struct sis_submit *s, const u32 *data)
{
	struct drm_sis_pkt_texture pkt;
	struct sis_submit_bo *sbo;
	struct sis_tex_regs *tex;
	u32 bpp, wlog2, hlog2, last, i, sysbits = 0;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (pkt.unit > 1 || pkt.pad)
		return SIS_REJECT(s, "texture unit %u", pkt.unit);

	bpp = sis_texel_bytes(pkt.set >> 24);
	wlog2 = (pkt.set & SIS_TEXSET_WIDTH_MASK) >> 4;
	hlog2 = pkt.set & SIS_TEXSET_HEIGHT_MASK;
	last = (pkt.set & SIS_TEXSET_LEVEL_MASK) >> 8;
	if (!bpp || wlog2 > SIS_TEX_MAX_LOG2 || hlog2 > SIS_TEX_MAX_LOG2 ||
	    last >= SIS_TEX_LEVELS ||
	    last > max(wlog2, hlog2))
		return SIS_REJECT(s, "texture set 0x%x", pkt.set);

	tex = &s->tex[pkt.unit];
	for (i = 0; i <= last; i++) {
		u32 w = max(1u, (1u << wlog2) >> i);
		u32 h = max(1u, (1u << hlog2) >> i);
		u32 rowbytes = w * bpp;

		/* YUV texels come in pairs */
		if ((pkt.set >> 24) == SIS_TEXEL_YUV422 ||
		    (pkt.set >> 24) == SIS_TEXEL_VUY422)
			rowbytes = ALIGN(w, 2) * 2;
		if (pkt.offset[i] % 4 || pkt.pitch[i] < rowbytes ||
		    sis_texture_pitch(pkt.pitch[i], &tex->pitch[i]))
			return SIS_REJECT(s, "texture level %u offset 0x%x pitch %u",
					  i, pkt.offset[i], pkt.pitch[i]);
		ret = sis_check_bo(s, pkt.bo, pkt.offset[i],
				   (u64)(h - 1) * pkt.pitch[i] + rowbytes,
				   SIS_SUBMIT_BO_READ, &sbo);
		if (ret)
			return ret;
		tex->addr[i] = sbo->addr + pkt.offset[i];
		if (sbo->agp)
			sysbits |= SIS_TEXMIP_LEVEL0_SYSTEM << i;
	}

	tex->valid = true;
	tex->nlevels = last + 1;
	tex->set = pkt.set & (SIS_TEXSET_FORMAT_MASK | SIS_TEXSET_MAPPING_MASK |
			      SIS_TEXSET_LEVEL_MASK | SIS_TEXSET_WIDTH_MASK |
			      SIS_TEXSET_HEIGHT_MASK);
	tex->mip = (pkt.mip & SIS_TEXMIP_KEEP_MASK) | sysbits;
	tex->border = pkt.border;
	s->dirty |= pkt.unit ? SIS_DIRTY_TEX1 : SIS_DIRTY_TEX0;
	return 0;
}

static int sis_pkt_clip(struct sis_submit *s, const u32 *data)
{
	const struct drm_sis_pkt_clip *pkt = (const void *)data;

	if (!s->ctx_valid)
		return SIS_REJECT(s, "clip without context");
	if (pkt->x1 >= pkt->x2 || pkt->x2 > s->width ||
	    pkt->y1 >= pkt->y2 || pkt->y2 > s->height)
		return SIS_REJECT(s, "clip %u,%u-%u,%u in %ux%u", pkt->x1,
				  pkt->y1, pkt->x2, pkt->y2, s->width, s->height);
	s->clip = *pkt;
	s->dirty |= SIS_DIRTY_CLIP;
	return 0;
}

static u32 sis_vertex_dwords(u32 flags)
{
	return 4 + !!(flags & SIS_VTX_W) + !!(flags & SIS_VTX_SPEC) +
	       ((flags & SIS_VTX_UV0) ? 2 : 0) + ((flags & SIS_VTX_UV1) ? 2 : 0);
}

/* Writes one primitive to the vertex registers, the color of the last
 * vertex starts the engine
 */
static void sis_emit_prim_mmio(struct sis_device *sdev, const u32 *v, u32 nv,
			       u32 vsize, u32 flags)
{
	u32 k;

	for (k = 0; k < nv; k++, v += vsize) {
		u32 base = k * SIS_3D_VERTEX_STRIDE, i = 0, color;

		OUT(SIS_3D_TSXa + base, v[i++]);
		OUT(SIS_3D_TSYa + base, v[i++]);
		OUT(SIS_3D_TSZa + base, v[i++]);
		if (flags & SIS_VTX_W)
			OUT(SIS_3D_TSWGa + base, v[i++]);
		color = v[i++];
		if (flags & SIS_VTX_SPEC)
			OUT(SIS_3D_TSFSa + base, v[i++]);
		if (flags & SIS_VTX_UV0) {
			OUT(SIS_3D_TSUAa + base, v[i++]);
			OUT(SIS_3D_TSVAa + base, v[i++]);
		}
		if (flags & SIS_VTX_UV1) {
			OUT(SIS_3D_TSUBa + base, v[i++]);
			OUT(SIS_3D_TSVBa + base, v[i++]);
		}
		if (k == nv - 1 || !(flags & SIS_VTX_FLAT))
			OUT(SIS_3D_TSARGBa + base, color);
	}
}

static int sis_emit_vertex_mmio(struct sis_submit *s, u32 prim, u32 flags,
				const u32 *v, u32 nvtx, u32 vsize)
{
	static const u32 fire[] = {
		SIS_OP_FIRE_TSARGBa, SIS_OP_FIRE_TSARGBb, SIS_OP_FIRE_TSARGBc
	};
	static const u32 flat[] = {
		SIS_OP_SHADE_FLAT_A, SIS_OP_SHADE_FLAT_B, SIS_OP_SHADE_FLAT_C
	};
	struct sis_device *sdev = s->sdev;
	u32 nv = prim + 1, primset, i;

	primset = prim | fire[prim] | SIS_OP_TEX1_FROM_B | SIS_OP_BUMP_FROM_C |
		  ((flags & SIS_VTX_FLAT) ? flat[prim] : SIS_OP_SHADE_GOURAUD) |
		  ((flags & SIS_VTX_CULL_CCW) ? SIS_OP_CULL_CCW : 0);

	OUT(SIS_3D_PrimitiveSet, primset);

	for (i = 0; i < nvtx && !READ_ONCE(sdev->hung); i += nv, v += nv * vsize)
		sis_emit_prim_mmio(sdev, v, nv, vsize, flags);

	sis_end_primitive(sdev);
	return sis_queue_error(sdev);
}

static int sis_emit_vertex_agp(struct sis_submit *s, u32 prim, u32 flags,
			       const u32 *v, u32 ndw, u32 vsize)
{
	static const u32 type[] = {
		SIS_PS_POINT_LIST, SIS_PS_LINE_LIST, SIS_PS_TRIANGLE_LIST
	};
	static const u32 flat[] = {
		SIS_PS_SHADE_FLAT_A, SIS_PS_SHADE_FLAT_B, SIS_PS_SHADE_FLAT_C
	};
	struct sis_device *sdev = s->sdev;
	struct sis_vtx_chunk *chunk;
	__le32 *dst;
	u32 parse, i;
	int ret;

	ret = sis_vtx_alloc(sdev, &chunk);
	if (ret)
		return ret;

	/* The engine fetches little-endian dwords */
	dst = chunk->cpu;
	for (i = 0; i < ndw; i++)
		dst[i] = cpu_to_le32(v[i]);
	wmb();

	parse = (vsize << 28) | SIS_PS_HAS_XYZ | SIS_PS_HAS_DIFFUSE |
		((flags & SIS_VTX_W) ? SIS_PS_HAS_W : 0) |
		((flags & SIS_VTX_SPEC) ? SIS_PS_HAS_SPECULAR : 0) |
		((flags & SIS_VTX_UV0) ? SIS_PS_HAS_UV0 : 0) |
		((flags & SIS_VTX_UV1) ? SIS_PS_HAS_UV1 : 0) |
		((flags & SIS_VTX_CULL_CCW) ? SIS_PS_CULL_CCW : 0) |
		((flags & SIS_VTX_FLAT) ? flat[prim] : SIS_PS_SHADE_SMOOTH) |
		SIS_PS_TEX1_FROM_B | SIS_PS_BUMP_FROM_C | type[prim];

	sis_end_primitive(sdev);
	OUT(SIS_3D_AGPCmBase, chunk->bus);
	OUT(SIS_3D_AGPTtDwNum, ndw | SIS_AGP_TT_DW_FLAGS);
	OUT(SIS_3D_ParsingSet, parse);
	OUT(SIS_3D_AGPCmFire, 0xffffffff);
	sis_end_primitive(sdev);
	return sis_queue_error(sdev);
}

static int sis_pkt_vertex(struct sis_submit *s, const u32 *data, u32 ndw)
{
	const struct drm_sis_pkt_vertex *hdr = (const void *)data;
	const u32 hdw = sizeof(*hdr) / 4;
	u32 vsize, nvtx, units;
	int ret;

	if (!s->ctx_valid)
		return SIS_REJECT(s, "vertices without context");
	if (ndw < hdw || hdr->prim > SIS_PRIM_TRIANGLES ||
	    hdr->flags & ~(SIS_VTX_W | SIS_VTX_SPEC | SIS_VTX_UV0 |
			   SIS_VTX_UV1 | SIS_VTX_FLAT | SIS_VTX_CULL_CCW))
		return SIS_REJECT(s, "vertex packet prim %u flags 0x%x",
				  ndw < hdw ? 0 : hdr->prim,
				  ndw < hdw ? 0 : hdr->flags);

	/* Zero vertices lock up the engine */
	vsize = sis_vertex_dwords(hdr->flags);
	ndw -= hdw;
	nvtx = ndw / vsize;
	if (!ndw || ndw % vsize || nvtx % (hdr->prim + 1) ||
	    ndw * 4 > SIS_VTX_CHUNK_SIZE)
		return SIS_REJECT(s, "vertex packet of %u dwords, %u per vertex",
				  ndw, vsize);

	/* Enabled texture units need their state from this submission */
	if (s->tenable & SIS_TE_TEXTURE) {
		units = (s->tenable & SIS_TE_TEX_NUM_USED) >> 12;
		if (!s->tex[0].valid || (units > 1 && !s->tex[1].valid))
			return SIS_REJECT(s, "%u texture units without state",
					  units);
	}

	if (!s->emit)
		return 0;

	s->wrote = true;
	ret = sis_emit_state(s);
	if (ret)
		return ret;

	if (s->sdev->agp_vertex)
		return sis_emit_vertex_agp(s, hdr->prim, hdr->flags,
					   data + hdw, ndw, vsize);
	return sis_emit_vertex_mmio(s, hdr->prim, hdr->flags, data + hdw,
				    nvtx, vsize);
}

/*
 * Checks a 2D rectangle and returns the engine base address and the y
 * coordinate relative to it.  The X driver uses coordinates up to 4095 on
 * the 300 series, beyond the base moves down to a 16 byte aligned row.
 */
static int sis_check_rect(struct sis_submit *s, u32 index, u32 offset,
			  u32 pitch, u32 cpp, u32 x, u32 y, u32 w, u32 h,
			  u32 flags, u32 *addr, u32 *ry)
{
	u32 rows, base_y = 0;
	u64 row;
	int ret;

	if (!pitch || pitch % 4 || pitch > SIS_2D_MAX_PITCH || !w || !h ||
	    (u64)x + w > SIS_MAX_DIM || h > SIS_2D_MAX_HEIGHT ||
	    ((u64)x + w) * cpp > pitch || offset % 16 ||
	    (u64)offset + (u64)y * pitch > U32_MAX)
		return SIS_REJECT(s, "rect %u,%u %ux%u pitch %u offset 0x%x",
				  x, y, w, h, pitch, offset);

	if ((u64)y + h > SIS_MAX_DIM) {
		rows = 16 / (1 << min(__ffs(pitch), 4ul));
		base_y = y - y % rows;
	}
	row = (u64)offset + (u64)base_y * pitch;

	ret = sis_lookup_bo(s, index, row,
			    sis_rect_extent(pitch, cpp, x + w, y - base_y + h),
			    flags, addr);
	*ry = y - base_y;
	return ret;
}

static u32 sis_blit_depth(u32 cpp)
{
	return cpp == 4 ? SIS_BLIT_DEPTH_32 : SIS_BLIT_DEPTH_16;
}

static int sis_pkt_fill(struct sis_submit *s, const u32 *data)
{
	struct sis_device *sdev = s->sdev;
	struct drm_sis_pkt_fill pkt;
	u32 dst, dy;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if ((pkt.cpp != 2 && pkt.cpp != 4) || pkt.pad)
		return SIS_REJECT(s, "fill cpp %u", pkt.cpp);
	ret = sis_check_rect(s, pkt.bo, pkt.offset, pkt.pitch, pkt.cpp,
			     pkt.x, pkt.y, pkt.width, pkt.height,
			     SIS_SUBMIT_BO_WRITE, &dst, &dy);
	if (ret || !s->emit)
		return ret;

	s->wrote = true;
	OUT(SIS_SRC_PITCH, sis_blit_depth(pkt.cpp));
	OUT(SIS_DST_XY, (pkt.x << 16) | dy);
	OUT(SIS_DST_ADDR, dst);
	OUT(SIS_DST_PITCH_HEIGHT, 0xffff0000 | pkt.pitch);
	OUT(SIS_WIDTH_HEIGHT, (pkt.height << 16) | pkt.width);
	OUT(SIS_PATFG, pkt.value);
	OUT(SIS_BLIT_CMD, SIS_CMD_X_INC | SIS_CMD_Y_INC | SIS_CMD_ROP_PAT);
	OUT(SIS_COMMAND_QUEUE, 0);
	return sis_queue_error(sdev);
}

static int sis_pkt_blit(struct sis_submit *s, const u32 *data)
{
	struct sis_device *sdev = s->sdev;
	struct drm_sis_pkt_blit pkt;
	u32 src, dst, cmd = SIS_CMD_ROP_SRC | SIS_CMD_X_INC | SIS_CMD_Y_INC;
	u32 sx, sy, dx, dy;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if ((pkt.cpp != 2 && pkt.cpp != 4) || pkt.pad)
		return SIS_REJECT(s, "blit cpp %u", pkt.cpp);
	ret = sis_check_rect(s, pkt.src_bo, pkt.src_offset, pkt.src_pitch,
			     pkt.cpp, pkt.src_x, pkt.src_y, pkt.width,
			     pkt.height, SIS_SUBMIT_BO_READ, &src, &sy);
	if (ret)
		return ret;
	ret = sis_check_rect(s, pkt.dst_bo, pkt.dst_offset, pkt.dst_pitch,
			     pkt.cpp, pkt.dst_x, pkt.dst_y, pkt.width,
			     pkt.height, SIS_SUBMIT_BO_WRITE, &dst, &dy);
	if (ret || !s->emit)
		return ret;

	s->wrote = true;
	sx = pkt.src_x;
	dx = pkt.dst_x;

	/* Overlapping copies inside one surface run against the move */
	if (s->bos[pkt.src_bo].bo == s->bos[pkt.dst_bo].bo &&
	    pkt.src_pitch == pkt.dst_pitch && pkt.src_offset == pkt.dst_offset) {
		if (pkt.src_y < pkt.dst_y) {
			cmd &= ~SIS_CMD_Y_INC;
			sy += pkt.height - 1;
			dy += pkt.height - 1;
		} else if (pkt.src_y == pkt.dst_y && pkt.src_x < pkt.dst_x) {
			cmd &= ~SIS_CMD_X_INC;
			sx += pkt.width - 1;
			dx += pkt.width - 1;
		}
	}

	OUT(SIS_SRC_ADDR, src);
	OUT(SIS_SRC_PITCH, sis_blit_depth(pkt.cpp) | pkt.src_pitch);
	OUT(SIS_SRC_XY, (sx << 16) | sy);
	OUT(SIS_DST_XY, (dx << 16) | dy);
	OUT(SIS_DST_ADDR, dst);
	OUT(SIS_DST_PITCH_HEIGHT, 0xffff0000 | pkt.dst_pitch);
	OUT(SIS_WIDTH_HEIGHT, (pkt.height << 16) | pkt.width);
	OUT(SIS_BLIT_CMD, cmd);
	OUT(SIS_COMMAND_QUEUE, 0);
	return sis_queue_error(sdev);
}

static const u32 sis_pkt_size[] = {
	[SIS_PKT_CONTEXT] = sizeof(struct drm_sis_pkt_context) / 4,
	[SIS_PKT_TEXTURE] = sizeof(struct drm_sis_pkt_texture) / 4,
	[SIS_PKT_CLIP] = sizeof(struct drm_sis_pkt_clip) / 4,
	[SIS_PKT_FILL] = sizeof(struct drm_sis_pkt_fill) / 4,
	[SIS_PKT_BLIT] = sizeof(struct drm_sis_pkt_blit) / 4,
};

static void sis_submit_reset_state(struct sis_submit *s)
{
	s->ctx_valid = false;
	s->tex[0].valid = false;
	s->tex[1].valid = false;
	s->dirty = 0;
}

static int sis_submit_parse(struct sis_submit *s, const u32 *cmds, u32 ndw)
{
	u32 pos = 0;
	int ret;

	sis_submit_reset_state(s);

	while (pos < ndw) {
		u32 hdr = cmds[pos++];
		u32 type = SIS_PKT_TYPE(hdr);
		u32 len = SIS_PKT_NDW(hdr);
		const u32 *data = &cmds[pos];

		if (len > ndw - pos)
			return SIS_REJECT(s, "packet 0x%x at %u overruns %u dwords",
					  hdr, pos - 1, ndw);
		if (type != SIS_PKT_VERTEX &&
		    (type >= ARRAY_SIZE(sis_pkt_size) || !sis_pkt_size[type] ||
		     len != sis_pkt_size[type]))
			return SIS_REJECT(s, "packet 0x%x at %u", hdr, pos - 1);

		switch (type) {
		case SIS_PKT_CONTEXT:
			ret = sis_pkt_context(s, data);
			break;
		case SIS_PKT_TEXTURE:
			ret = sis_pkt_texture(s, data);
			break;
		case SIS_PKT_CLIP:
			ret = sis_pkt_clip(s, data);
			break;
		case SIS_PKT_VERTEX:
			ret = sis_pkt_vertex(s, data, len);
			break;
		case SIS_PKT_FILL:
			ret = sis_pkt_fill(s, data);
			break;
		case SIS_PKT_BLIT:
			ret = sis_pkt_blit(s, data);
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

static int sis_engine_wait(struct sis_device *sdev, struct drm_file *file_priv)
{
	int ret;

	for (;;) {
		ret = wait_event_interruptible(sdev->engine_queue,
				!sdev->engine_owner ||
				sdev->engine_owner == file_priv);
		if (ret)
			return ret;

		mutex_lock(&sdev->submit_lock);
		if (!sdev->engine_owner || sdev->engine_owner == file_priv)
			return 0;
		mutex_unlock(&sdev->submit_lock);
	}
}

int sis_submit_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct sis_device *sdev = to_sis_device(dev);
	struct drm_sis_submit *args = data;
	struct drm_sis_submit_bo *ubos = NULL;
	struct sis_submit s = { .sdev = sdev };
	struct sis_fence *sfence = NULL;
	struct dma_fence *fence;
	struct drm_exec exec;
	u64 seq_start;
	u32 *cmds = NULL;
	u32 i;
	int ret;

	if (args->flags || args->pad || !args->cmds_size ||
	    args->cmds_size % 4 || args->cmds_size > SIS_MAX_SUBMIT_SIZE ||
	    args->nr_bos > SIS_MAX_SUBMIT_BOS)
		return SIS_REJECT(&s, "flags 0x%x, %u bytes, %u bos", args->flags,
				  args->cmds_size, args->nr_bos);

	sfence = sis_fence_alloc();
	cmds = kvmalloc(args->cmds_size, GFP_KERNEL);
	ubos = kvmalloc_array(args->nr_bos, sizeof(*ubos), GFP_KERNEL);
	s.bos = kvcalloc(args->nr_bos, sizeof(*s.bos), GFP_KERNEL);
	if (!sfence || !cmds || (args->nr_bos && (!ubos || !s.bos))) {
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
		    ubos[i].flags & ~(SIS_SUBMIT_BO_READ | SIS_SUBMIT_BO_WRITE)) {
			ret = SIS_REJECT(&s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s.bos[s.nr_bos].bo = to_sis_bo(gem);
		s.bos[s.nr_bos].flags = ubos[i].flags;
		s.nr_bos++;
		if (to_sis_bo(gem)->domain != SIS_GEM_DOMAIN_VRAM) {
			ret = SIS_REJECT(&s, "bo %u is a system memory bo", i);
			goto out_put;
		}
	}

	ret = sis_engine_wait(sdev, file_priv);
	if (ret)
		goto out_put;

	/* The 2D driver holding the engine filled the queue meanwhile */
	if (sdev->engine_owner == file_priv)
		sdev->queue_free = 0;

	if (sdev->reserve_lost || READ_ONCE(sdev->hung)) {
		mutex_unlock(&sdev->submit_lock);
		ret = -EIO;
		goto out_put;
	}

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

	/* Validate the whole stream before anything reaches the engine, this
	 * also finds the buffers used only as textures
	 */
	ret = sis_submit_parse(&s, cmds, args->cmds_size / 4);
	if (ret)
		goto out_unlock;

	/* Any non texture use of a buffer listed twice keeps it in VRAM */
	for (i = 0; i < s.nr_bos; i++)
		s.bos[i].bo->submit_vram_only = false;
	for (i = 0; i < s.nr_bos; i++)
		s.bos[i].bo->submit_vram_only |= s.bos[i].vram_only;
	for (i = 0; i < s.nr_bos; i++)
		s.bos[i].vram_only = s.bos[i].bo->submit_vram_only;

	for (i = 0; i < s.nr_bos; i++) {
		struct sis_bo *bo = s.bos[i].bo;

		if (s.bos[i].vram_only)
			sis_bo_placement(bo, SIS_GEM_DOMAIN_VRAM);
		else
			sis_bo_placement_texture(bo);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(dev, "submit: bo %u of %zu bytes not placed: %d\n",
				       i, bo->tbo.base.size, ret);
			goto out_unlock;
		}
	}

	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s.nr_bos; i++) {
		struct sis_bo *bo = s.bos[i].bo;

		s.bos[i].agp = sis_bo_in_agp(bo);
		s.bos[i].addr = (bo->tbo.resource->start << PAGE_SHIFT) +
				(s.bos[i].agp ? sdev->agp_base : 0);
	}

	/* Retirement needs an idle engine, bound the batches in flight */
	if (sdev->seq_emitted - READ_ONCE(sdev->seq_retired) >= SIS_MAX_INFLIGHT) {
		ret = sis_seq_wait(sdev, sdev->seq_emitted);
		if (ret)
			goto out_unlock;
	}

	seq_start = sdev->seq_emitted;
	s.emit = true;
	ret = sis_submit_parse(&s, cmds, args->cmds_size / 4);

	/* Register writes done before a failure still reference the buffers */
	if (s.wrote)
		sis_batch_emitted(sdev);
	if (sdev->seq_emitted != seq_start) {
		fence = sis_fence_init_seq(sdev, sfence, sdev->seq_emitted);
		sfence = NULL;

		/* One fence per object, a buffer may be listed twice */
		for (i = 0; i < s.nr_bos; i++)
			s.bos[i].bo->submit_flags = 0;
		for (i = 0; i < s.nr_bos; i++)
			s.bos[i].bo->submit_flags |= s.bos[i].flags;
		for (i = 0; i < s.nr_bos; i++) {
			struct sis_bo *bo = s.bos[i].bo;

			if (!bo->submit_flags)
				continue;
			dma_resv_add_fence(bo->tbo.base.resv, fence,
					   (bo->submit_flags & SIS_SUBMIT_BO_WRITE) ?
					   DMA_RESV_USAGE_WRITE :
					   DMA_RESV_USAGE_READ);
			bo->submit_flags = 0;
		}
		dma_fence_put(fence);
	}

out_unlock:
	drm_exec_fini(&exec);
	mutex_unlock(&sdev->submit_lock);
out_put:
	for (i = 0; i < s.nr_bos; i++)
		drm_gem_object_put(&s.bos[i].bo->tbo.base);
out_free:
	kfree(sfence);
	kvfree(s.bos);
	kvfree(ubos);
	kvfree(cmds);
	return ret;
}

/* ================================================================
 * MMIO engine ownership of the 2D display driver
 */

int sis_engine_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv)
{
	struct sis_device *sdev = to_sis_device(dev);
	struct drm_sis_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	switch (args->op) {
	case SIS_ENGINE_ACQUIRE:
		if (!drm_is_current_master(file_priv))
			return -EACCES;
		mutex_lock(&sdev->submit_lock);
		if (sdev->engine_owner && sdev->engine_owner != file_priv) {
			ret = -EBUSY;
		} else {
			ret = sis_wait_idle_locked(sdev);
			if (!ret)
				sdev->engine_owner = file_priv;
		}
		mutex_unlock(&sdev->submit_lock);
		return ret;
	case SIS_ENGINE_RELEASE:
		if (sdev->engine_owner != file_priv)
			return -EINVAL;
		sis_engine_release(sdev, file_priv);
		return 0;
	default:
		return -EINVAL;
	}
}

void sis_engine_release(struct sis_device *sdev, struct drm_file *file_priv)
{
	mutex_lock(&sdev->submit_lock);
	if (sdev->engine_owner == file_priv) {
		sdev->engine_owner = NULL;
		/* The 2D driver used the queue meanwhile */
		sdev->queue_free = 0;
	}
	mutex_unlock(&sdev->submit_lock);
	wake_up_all(&sdev->engine_queue);
}
