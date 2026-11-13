/* r128_submit.c -- Command submission for r128 -*- linux-c -*-
 * Created: Thu Jan 27 02:53:43 2000 by gareth@valinux.com
 */
/*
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
 * PRECISION INSIGHT AND/OR ITS SUPPLIERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 *
 * Authors:
 *    Gareth Hughes <gareth@valinux.com>
 *
 * The client packet stream is validated and translated into CCE packets,
 * the state emission follows the DRI1 driver.
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_auth.h>
#include <drm/drm_drv.h>
#include <drm/drm_exec.h>

#include "r128_drv.h"

#define R128_DIRTY_CONTEXT	0x1	/* context, core, setup, masks, window */
#define R128_DIRTY_TEX0		0x2	/* also TEX_SIZE_PITCH_C of both units */
#define R128_DIRTY_TEX1		0x4
#define R128_DIRTY_CLIP		0x8
#define R128_DIRTY_ALL		0xf

/* Worst case dwords of r128_emit_state() */
#define R128_STATE_DW		(13 + 2 + 3 + 5 + 2 + 2 + 3 + 17 + 15)

#define R128_MAX_PITCH		8184
#define R128_MAX_COORD		8191

struct r128_submit_bo {
	struct r128_bo *bo;
	u32 flags;
	u32 addr;		/* engine address once validated */
	bool vram_only;		/* used other than as texture */
};

struct r128_tex_regs {
	u32 tex_cntl;
	u32 combine;
	u32 size_pitch;
	u32 border;
	u32 offset[R128_MAX_TEXTURE_LEVELS];
};

struct r128_submit {
	struct r128_device *rdev;
	struct r128_submit_bo *bos;
	u32 nr_bos;
	bool emit;
	bool master;		/* may show buffers with R128_PKT_FLIP */
	struct r128_bo *flip_bo;	/* shown by the last emitted flip */

	struct drm_r128_pkt_context ctx;
	bool ctx_valid;
	u32 dst_pitch_offset;
	u32 z_offset;
	u32 z_pitch;
	u32 gui_master;
	struct r128_tex_regs tex[2];
	bool tex_valid[2];
	struct drm_r128_pkt_clip clip;
	u32 dirty;
	bool tex_flush;

	/* Vertex buffer of index packets */
	u32 vb_count;		/* vertices, 0 without vertex buffer */
	u32 vb_format;
	u32 vb_addr;		/* bus master address once emitted */
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define R128_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->rdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

#define OUT_RING(x)	r128_ring_out(rdev, x)

/* ================================================================
 * State emission
 */

static void r128_emit_context(struct r128_submit *s)
{
	struct r128_device *rdev = s->rdev;
	struct drm_r128_pkt_context *ctx = &s->ctx;
	u32 tex_cntl_c = ctx->tex_cntl_c;

	if (!s->tex_valid[0])
		tex_cntl_c &= ~R128_TEXMAP_ENABLE;
	if (!s->tex_valid[1])
		tex_cntl_c &= ~R128_SEC_TEXMAP_ENABLE;
	if (ctx->depth_bo == R128_NO_BO)
		tex_cntl_c &= ~(R128_Z_ENABLE | R128_Z_WRITE_ENABLE |
				R128_STENCIL_ENABLE);
	if (s->tex_flush)
		tex_cntl_c |= R128_TEX_CACHE_FLUSH;
	else
		tex_cntl_c &= ~R128_TEX_CACHE_FLUSH;
	s->tex_flush = false;

	OUT_RING(CCE_PACKET0(R128_DST_PITCH_OFFSET_C, 11));
	OUT_RING(s->dst_pitch_offset);
	OUT_RING(s->gui_master);
	OUT_RING((s->clip.y1 << 16) | s->clip.x1);
	OUT_RING(((s->clip.y2 - 1) << 16) | (s->clip.x2 - 1));
	OUT_RING(s->z_offset);
	OUT_RING(s->z_pitch);
	OUT_RING(ctx->z_sten_cntl_c);
	OUT_RING(tex_cntl_c);
	OUT_RING(ctx->misc_3d_state_cntl_reg);
	OUT_RING(ctx->texture_clr_cmp_clr_c);
	OUT_RING(ctx->texture_clr_cmp_msk_c);
	OUT_RING(ctx->fog_color_c);

	OUT_RING(CCE_PACKET0(R128_SCALE_3D_CNTL, 0));
	OUT_RING(ctx->scale_3d_cntl);

	OUT_RING(CCE_PACKET1(R128_SETUP_CNTL, R128_PM4_VC_FPU_SETUP));
	OUT_RING(ctx->setup_cntl);
	OUT_RING(ctx->pm4_vc_fpu_setup);

	OUT_RING(CCE_PACKET0(R128_DP_WRITE_MASK, 0));
	OUT_RING(ctx->dp_write_mask);
	OUT_RING(CCE_PACKET0(R128_STEN_REF_MASK_C, 1));
	OUT_RING(ctx->sten_ref_mask_c);
	OUT_RING(ctx->plane_3d_mask_c);

	OUT_RING(CCE_PACKET0(R128_WINDOW_XY_OFFSET, 0));
	OUT_RING(0);

	/* Only the 3D scissor clips, no auxiliary scissors of the 2D driver */
	OUT_RING(CCE_PACKET0(R128_AUX_SC_CNTL, 0));
	OUT_RING(0);
}

static void r128_emit_clip(struct r128_submit *s)
{
	struct r128_device *rdev = s->rdev;

	OUT_RING(CCE_PACKET0(R128_SC_TOP_LEFT_C, 1));
	OUT_RING((s->clip.y1 << 16) | s->clip.x1);
	OUT_RING(((s->clip.y2 - 1) << 16) | (s->clip.x2 - 1));
}

static void r128_emit_tex0(struct r128_submit *s)
{
	struct r128_device *rdev = s->rdev;
	struct r128_tex_regs *tex = &s->tex[0];
	int i;

	OUT_RING(CCE_PACKET0(R128_PRIM_TEX_CNTL_C, 2 + R128_MAX_TEXTURE_LEVELS));
	OUT_RING(tex->tex_cntl);
	OUT_RING(tex->combine);
	OUT_RING(tex->size_pitch |
		 (s->tex[1].size_pitch << R128_SEC_TEX_SIZE_PITCH_SHIFT));
	for (i = 0; i < R128_MAX_TEXTURE_LEVELS; i++)
		OUT_RING(tex->offset[i]);

	OUT_RING(CCE_PACKET0(R128_CONSTANT_COLOR_C, 1));
	OUT_RING(s->ctx.constant_color_c);
	OUT_RING(tex->border);
}

static void r128_emit_tex1(struct r128_submit *s)
{
	struct r128_device *rdev = s->rdev;
	struct r128_tex_regs *tex = &s->tex[1];
	int i;

	OUT_RING(CCE_PACKET0(R128_SEC_TEX_CNTL_C, 1 + R128_MAX_TEXTURE_LEVELS));
	OUT_RING(tex->tex_cntl);
	OUT_RING(tex->combine);
	for (i = 0; i < R128_MAX_TEXTURE_LEVELS; i++)
		OUT_RING(tex->offset[i]);

	OUT_RING(CCE_PACKET0(R128_SEC_TEXTURE_BORDER_COLOR_C, 0));
	OUT_RING(tex->border);
}

static void r128_emit_state(struct r128_submit *s)
{
	if (s->dirty & R128_DIRTY_CONTEXT)
		r128_emit_context(s);
	else if (s->dirty & R128_DIRTY_CLIP)
		r128_emit_clip(s);
	if (s->dirty & R128_DIRTY_TEX0)
		r128_emit_tex0(s);
	if (s->dirty & R128_DIRTY_TEX1)
		r128_emit_tex1(s);
	s->dirty = 0;
}

/* ================================================================
 * Validation helpers
 */

static int r128_check_bo(struct r128_submit *s, u32 index, u32 offset,
			 u64 size, u32 flags, u32 domain,
			 struct r128_submit_bo **psbo)
{
	struct r128_submit_bo *sbo;

	if (index >= s->nr_bos)
		return R128_REJECT(s, "bo index %u of %u", index, s->nr_bos);

	sbo = &s->bos[index];
	if (!(sbo->flags & flags))
		return R128_REJECT(s, "bo %u flags 0x%x, need 0x%x", index,
				   sbo->flags, flags);
	if (sbo->bo->domain != domain)
		return R128_REJECT(s, "bo %u domain %u, need %u", index,
				   sbo->bo->domain, domain);
	if ((u64)offset + size > sbo->bo->tbo.base.size)
		return R128_REJECT(s, "bo %u access 0x%x+0x%llx beyond 0x%zx",
				   index, offset, size, sbo->bo->tbo.base.size);

	*psbo = sbo;
	return 0;
}

/* Render targets and blits only work in video memory */
static int r128_lookup_bo(struct r128_submit *s, u32 index, u32 offset,
			  u64 size, u32 flags, u32 *addr)
{
	struct r128_submit_bo *sbo;
	int ret;

	ret = r128_check_bo(s, index, offset, size, flags,
			    R128_GEM_DOMAIN_VRAM, &sbo);
	if (ret)
		return ret;

	sbo->vram_only = true;
	*addr = sbo->addr + offset;
	return 0;
}

/* Bytes per pixel of render target, clear and blit formats */
static u32 r128_cpp_2d(u32 format)
{
	switch (format) {
	case R128_DATATYPE_RGB8:
		return 1;
	case R128_DATATYPE_ARGB1555:
	case R128_DATATYPE_RGB565:
		return 2;
	case R128_DATATYPE_ARGB8888:
		return 4;
	default:
		return 0;
	}
}

static u32 r128_cpp_texture(u32 format)
{
	switch (format) {
	case R128_DATATYPE_RGB332:
	case R128_DATATYPE_RGB8:
		return 1;
	case R128_DATATYPE_ARGB1555:
	case R128_DATATYPE_RGB565:
	case R128_DATATYPE_ARGB4444:
	case R128_DATATYPE_YVYU422:
	case R128_DATATYPE_VYUY422:
		return 2;
	case R128_DATATYPE_ARGB8888:
		return 4;
	default:
		return 0;
	}
}

static u32 r128_cpp_depth(u32 z_sten_cntl)
{
	switch (z_sten_cntl & R128_Z_PIX_WIDTH_MASK) {
	case R128_Z_PIX_WIDTH_16:
		return 2;
	case R128_Z_PIX_WIDTH_24:
	case R128_Z_PIX_WIDTH_32:
		return 4;
	default:
		return 0;
	}
}

static u32 r128_pitch_offset(u32 pitch, u32 addr)
{
	return ((pitch / 8) << R128_PITCH_SHIFT) | (addr >> 5);
}

/* ================================================================
 * Packets
 */

static int r128_pkt_context(struct r128_submit *s, const u32 *data)
{
	struct drm_r128_pkt_context ctx;
	u32 cpp, zcpp, color, depth, lines;
	bool tiled;
	int ret;

	memcpy(&ctx, data, sizeof(ctx));

	cpp = r128_cpp_2d(ctx.color_format);
	if (!cpp)
		return R128_REJECT(s, "context color format %u", ctx.color_format);
	if (!ctx.color_pitch || ctx.color_pitch % 8 ||
	    ctx.color_pitch > R128_MAX_PITCH || !ctx.width ||
	    ctx.width > ctx.color_pitch || !ctx.height ||
	    ctx.height > R128_MAX_COORD || ctx.color_offset % 32)
		return R128_REJECT(s, "context %ux%u pitch %u offset 0x%x",
				   ctx.width, ctx.height, ctx.color_pitch,
				   ctx.color_offset);

	ret = r128_lookup_bo(s, ctx.color_bo, ctx.color_offset,
			     (u64)ctx.color_pitch * ctx.height * cpp,
			     R128_SUBMIT_BO_WRITE, &color);
	if (ret)
		return ret;
	if (s->bos[ctx.color_bo].bo->tiled)
		return R128_REJECT(s, "context color bo %u is tiled", ctx.color_bo);

	if (ctx.depth_bo != R128_NO_BO) {
		zcpp = r128_cpp_depth(ctx.z_sten_cntl_c);
		tiled = ctx.depth_bo < s->nr_bos && s->bos[ctx.depth_bo].bo->tiled;
		if (!zcpp || !ctx.depth_pitch || ctx.depth_pitch % 8 ||
		    ctx.depth_pitch > R128_MAX_PITCH ||
		    ctx.width > ctx.depth_pitch || ctx.depth_offset % 32 ||
		    (tiled && (ctx.depth_offset ||
			       ctx.depth_pitch % R128_TILE_PITCH)))
			return R128_REJECT(s, "context depth 0x%x pitch %u offset 0x%x tiled %d",
					   ctx.z_sten_cntl_c, ctx.depth_pitch,
					   ctx.depth_offset, tiled);
		lines = tiled ? ALIGN(ctx.height, R128_TILE_LINES) : ctx.height;
		ret = r128_lookup_bo(s, ctx.depth_bo, ctx.depth_offset,
				     (u64)ctx.depth_pitch * lines * zcpp,
				     R128_SUBMIT_BO_WRITE, &depth);
		if (ret)
			return ret;
		s->z_offset = depth;
		s->z_pitch = ctx.depth_pitch / 8 | (tiled ? R128_Z_TILE : 0);
	} else {
		/* Depth accesses are disabled, keep the registers sane */
		s->z_offset = color;
		s->z_pitch = ctx.color_pitch / 8;
	}

	s->dst_pitch_offset = r128_pitch_offset(ctx.color_pitch, color);
	s->gui_master = (ctx.dp_gui_master_cntl_c &
			 ~(R128_GMC_SRC_PITCH_OFFSET_CNTL |
			   R128_GMC_SRC_CLIPPING |
			   R128_GMC_DST_DATATYPE_MASK |
			   R128_DP_SRC_SOURCE_MASK)) |
			R128_GMC_DST_PITCH_OFFSET_CNTL |
			R128_GMC_DST_CLIPPING |
			R128_DP_SRC_SOURCE_MEMORY |
			(ctx.color_format << R128_GMC_DST_DATATYPE_SHIFT);

	/* Only the texture/shade function, scaling reads other memory */
	ctx.scale_3d_cntl = (ctx.scale_3d_cntl & ~R128_SCALE_3D_FCN_MASK) |
			    R128_SCALE_3D_TEXMAP_SHADE;
	ctx.misc_3d_state_cntl_reg =
		(ctx.misc_3d_state_cntl_reg & ~R128_MISC_SCALE_3D_FCN_MASK) |
		R128_MISC_SCALE_3D_TEXMAP_SHADE;

	s->ctx = ctx;
	s->ctx_valid = true;
	s->clip.x1 = 0;
	s->clip.y1 = 0;
	s->clip.x2 = ctx.width;
	s->clip.y2 = ctx.height;
	/* The constant color is emitted with the primary texture */
	s->dirty |= R128_DIRTY_CONTEXT | R128_DIRTY_TEX0;
	return 0;
}

static int r128_pkt_texture(struct r128_submit *s, const u32 *data)
{
	struct drm_r128_pkt_texture pkt;
	struct r128_submit_bo *sbo;
	struct r128_tex_regs *tex;
	u32 lp, ls, lh, lmin, cpp, n, k, j;
	u32 addr[R128_MAX_TEXTURE_LEVELS];
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (pkt.unit > 1)
		return R128_REJECT(s, "texture unit %u", pkt.unit);

	cpp = r128_cpp_texture((pkt.tex_cntl & R128_TEX_DATATYPE_MASK) >>
			       R128_TEX_DATATYPE_SHIFT);
	lp = (pkt.tex_size_pitch >> R128_TEX_PITCH_SHIFT) & 0xf;
	ls = (pkt.tex_size_pitch >> R128_TEX_SIZE_SHIFT) & 0xf;
	lh = (pkt.tex_size_pitch >> R128_TEX_HEIGHT_SHIFT) & 0xf;
	lmin = (pkt.tex_size_pitch >> R128_TEX_MIN_SIZE_SHIFT) & 0xf;
	if (!cpp || pkt.tex_size_pitch > 0xffff || lp > 10 || lh > 10 ||
	    ls != max(lp, lh) || lmin > ls)
		return R128_REJECT(s, "texture cntl 0x%x size_pitch 0x%x",
				   pkt.tex_cntl, pkt.tex_size_pitch);

	n = (pkt.tex_cntl & R128_MIP_MAP_DISABLE) ? 1 : ls - lmin + 1;
	for (k = 0; k < n; k++) {
		u64 bytes = (u64)max(1u, (1u << lp) >> k) *
			    max(1u, (1u << lh) >> k) * cpp;

		if (pkt.offset[k] % 32)
			return R128_REJECT(s, "texture level %u offset 0x%x",
					   k, pkt.offset[k]);
		/* Levels are fetched in units of at least 32 bytes */
		ret = r128_check_bo(s, pkt.bo, pkt.offset[k],
				    max_t(u64, bytes, 32), R128_SUBMIT_BO_READ,
				    R128_GEM_DOMAIN_VRAM, &sbo);
		if (ret)
			return ret;
		if (sbo->bo->tiled)
			return R128_REJECT(s, "texture bo %u is tiled", pkt.bo);
		addr[k] = (sbo->addr + pkt.offset[k]) & R128_TEX_OFFSET_ADDR_MASK;
	}

	/* The hardware counts levels from the smallest one */
	tex = &s->tex[pkt.unit];
	for (j = 0; j < R128_MAX_TEXTURE_LEVELS; j++)
		tex->offset[j] = j < n ? addr[n - 1 - j] : addr[0];
	tex->tex_cntl = pkt.tex_cntl;
	tex->combine = pkt.tex_combine_cntl;
	tex->size_pitch = pkt.tex_size_pitch;
	tex->border = pkt.tex_border_color;

	/* The texture cache is tagged by address, it is flushed at the start
	 * of the submission and after clears and blits; the context carries
	 * the unit enables
	 */
	if (!s->tex_valid[pkt.unit])
		s->dirty |= R128_DIRTY_CONTEXT;
	s->tex_valid[pkt.unit] = true;
	s->dirty |= R128_DIRTY_TEX0 | (pkt.unit ? R128_DIRTY_TEX1 : 0);
	return 0;
}

static int r128_pkt_clip(struct r128_submit *s, const u32 *data)
{
	const struct drm_r128_pkt_clip *pkt = (const void *)data;

	if (!s->ctx_valid)
		return R128_REJECT(s, "clip without context");
	if (pkt->x1 >= pkt->x2 || pkt->x2 > s->ctx.width ||
	    pkt->y1 >= pkt->y2 || pkt->y2 > s->ctx.height)
		return R128_REJECT(s, "clip %u,%u-%u,%u in %ux%u", pkt->x1,
				   pkt->y1, pkt->x2, pkt->y2, s->ctx.width,
				   s->ctx.height);
	s->clip = *pkt;
	s->dirty |= R128_DIRTY_CLIP;
	return 0;
}

static u32 r128_vertex_dwords(u32 format)
{
	const u32 known = R128_VC_FRMT_RHW | R128_VC_FRMT_DIFFUSE_ARGB |
			  R128_VC_FRMT_SPEC_FRGB | R128_VC_FRMT_S_T |
			  R128_VC_FRMT_S2_T2;

	if (format & ~known)
		return 0;
	return 3 + !!(format & R128_VC_FRMT_RHW) +
	       !!(format & R128_VC_FRMT_DIFFUSE_ARGB) +
	       !!(format & R128_VC_FRMT_SPEC_FRGB) +
	       2 * !!(format & R128_VC_FRMT_S_T) +
	       2 * !!(format & R128_VC_FRMT_S2_T2);
}

static bool r128_prim_valid(u32 prim)
{
	return prim >= R128_PRIM_POINTS && prim <= R128_PRIM_TRIANGLE_STRIP;
}

/* Copy vertices to a vertex chunk, the engine fetches little-endian */
static int r128_vtx_upload(struct r128_device *rdev, const u32 *vtx,
			   u32 bytes, u32 *gart)
{
	__le32 *dst;
	void *cpu;
	u32 i;
	int ret;

	ret = r128_vtx_alloc(rdev, bytes, gart, &cpu);
	if (ret)
		return ret;

	dst = cpu;
	for (i = 0; i < bytes / 4; i++)
		dst[i] = cpu_to_le32(vtx[i]);
	drm_dma_writeback(dst, bytes);
	atomic64_add(bytes, &rdev->stats.vtx_bytes);
	return 0;
}

static int r128_pkt_vertex(struct r128_submit *s, const u32 *data, u32 ndw)
{
	struct r128_device *rdev = s->rdev;
	const struct drm_r128_pkt_vertex *pkt = (const void *)data;
	const u32 *vtx = data + sizeof(*pkt) / 4;
	u32 vsize, bytes, gart;
	int ret;

	if (ndw < sizeof(*pkt) / 4)
		return R128_REJECT(s, "vertex packet of %u dwords", ndw);
	vsize = r128_vertex_dwords(pkt->format);
	if (!s->ctx_valid || !vsize || !r128_prim_valid(pkt->prim) ||
	    !pkt->count || pkt->count > 0xffff ||
	    (u64)pkt->count * vsize != ndw - sizeof(*pkt) / 4)
		return R128_REJECT(s, "vertex prim %u format 0x%x count %u in %u dwords, context %d",
				   pkt->prim, pkt->format, pkt->count, ndw,
				   s->ctx_valid);
	bytes = pkt->count * vsize * 4;
	if (bytes > R128_VTX_CHUNK_SIZE)
		return R128_REJECT(s, "vertex data of %u bytes", bytes);
	if (!s->emit)
		return 0;

	ret = r128_vtx_upload(rdev, vtx, bytes, &gart);
	if (ret)
		return ret;

	ret = r128_ring_begin(rdev, R128_STATE_DW + 5);
	if (ret)
		return ret;

	r128_emit_state(s);

	OUT_RING(CCE_PACKET3(R128_3D_RNDR_GEN_INDX_PRIM, 3));
	OUT_RING(gart);
	OUT_RING(pkt->count);
	OUT_RING(pkt->format);
	OUT_RING(pkt->prim | R128_CCE_VC_CNTL_PRIM_WALK_LIST |
		 (pkt->count << R128_CCE_VC_CNTL_NUM_SHIFT));
	return 0;
}

static int r128_pkt_vertex_buffer(struct r128_submit *s, const u32 *data,
				  u32 ndw)
{
	const struct drm_r128_pkt_vertex_buffer *pkt = (const void *)data;
	const u32 *vtx = data + sizeof(*pkt) / 4;
	u32 vsize, bytes;
	int ret;

	if (ndw < sizeof(*pkt) / 4)
		return R128_REJECT(s, "vertex buffer packet of %u dwords", ndw);
	vsize = r128_vertex_dwords(pkt->format);
	if (!vsize || !pkt->count || pkt->count > 0xffff ||
	    (u64)pkt->count * vsize != ndw - sizeof(*pkt) / 4)
		return R128_REJECT(s, "vertex buffer format 0x%x count %u in %u dwords",
				   pkt->format, pkt->count, ndw);
	bytes = pkt->count * vsize * 4;
	if (bytes > R128_VTX_CHUNK_SIZE)
		return R128_REJECT(s, "vertex buffer of %u bytes", bytes);

	s->vb_count = pkt->count;
	s->vb_format = pkt->format;
	if (!s->emit)
		return 0;

	ret = r128_vtx_upload(s->rdev, vtx, bytes, &s->vb_addr);
	if (ret)
		return ret;
	r128_vtx_hold(s->rdev, true);
	return 0;
}

/* Read in place, no copy and no byte swapping */
static int r128_pkt_vertex_bo(struct r128_submit *s, const u32 *data)
{
	struct drm_r128_pkt_vertex_bo pkt;
	struct r128_submit_bo *sbo;
	u32 vsize;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	vsize = r128_vertex_dwords(pkt.format);
	if (!vsize || !pkt.count || pkt.count > 0xffff ||
	    pkt.offset % R128_VTX_ALIGN)
		return R128_REJECT(s, "vertex bo format 0x%x count %u offset 0x%x",
				   pkt.format, pkt.count, pkt.offset);
	ret = r128_check_bo(s, pkt.bo, pkt.offset, (u64)pkt.count * vsize * 4,
			    R128_SUBMIT_BO_READ, R128_GEM_DOMAIN_GART, &sbo);
	if (ret)
		return ret;

	s->vb_count = pkt.count;
	s->vb_format = pkt.format;
	if (!s->emit)
		return 0;

	/* Bus master address like the vertex chunks */
	s->vb_addr = r128_bo_offset(sbo->bo) + pkt.offset;
	r128_vtx_hold(s->rdev, false);
	atomic64_add(pkt.count * vsize * 4, &s->rdev->stats.vtx_bo_bytes);
	return 0;
}

static int r128_pkt_indices(struct r128_submit *s, const u32 *data, u32 ndw)
{
	struct r128_device *rdev = s->rdev;
	const struct drm_r128_pkt_indices *pkt = (const void *)data;
	const u32 *idx = data + sizeof(*pkt) / 4;
	u32 n, words, i, len, gart;
	__le32 *dst;
	void *cpu;
	int ret;

	if (ndw < sizeof(*pkt) / 4)
		return R128_REJECT(s, "index packet of %u dwords", ndw);
	n = pkt->count;
	words = ndw - sizeof(*pkt) / 4;
	if (!s->ctx_valid || !s->vb_count || !r128_prim_valid(pkt->prim) ||
	    !n || n > R128_MAX_INDICES || words != (n + 1) / 2)
		return R128_REJECT(s, "indices prim %u count %u in %u dwords, context %d, %u vertices",
				   pkt->prim, n, ndw, s->ctx_valid, s->vb_count);

	/* The engine must not fetch outside the vertex buffer */
	if (!s->emit) {
		for (i = 0; i < n / 2; i++)
			if ((idx[i] & 0xffff) >= s->vb_count ||
			    (idx[i] >> 16) >= s->vb_count)
				break;
		if (i < n / 2 ||
		    (n & 1 && (idx[n / 2] & 0xffff) >= s->vb_count))
			return R128_REJECT(s, "index beyond %u vertices",
					   s->vb_count);
		return 0;
	}

	/* The engine locks up with index lists inline in the ring at times:
	 * like DRI1 run the primitive as an indirect buffer of even length
	 */
	len = ALIGN(5 + words, 2);
	ret = r128_vtx_alloc(rdev, len * 4, &gart, &cpu);
	if (ret)
		return ret;
	dst = cpu;
	dst[0] = cpu_to_le32(CCE_PACKET3(R128_3D_RNDR_GEN_INDX_PRIM, 3 + words));
	dst[1] = cpu_to_le32(s->vb_addr);
	dst[2] = cpu_to_le32(R128_MAX_VB_VERTS);
	dst[3] = cpu_to_le32(s->vb_format);
	dst[4] = cpu_to_le32(pkt->prim | R128_CCE_VC_CNTL_PRIM_WALK_IND |
			     (n << R128_CCE_VC_CNTL_NUM_SHIFT));
	for (i = 0; i < n / 2; i++)
		dst[5 + i] = cpu_to_le32(idx[i]);
	if (n & 1)
		dst[5 + n / 2] = cpu_to_le32(idx[n / 2] & 0xffff);
	if (len > 5 + words)
		dst[len - 1] = cpu_to_le32(R128_CCE_PACKET2);
	drm_dma_writeback(dst, len * 4);

	ret = r128_ring_begin(rdev, R128_STATE_DW + 3);
	if (ret)
		return ret;

	r128_emit_state(s);
	r128_vtx_touch(rdev);

	OUT_RING(CCE_PACKET0(R128_PM4_IW_INDOFF, 1));
	OUT_RING(gart);
	OUT_RING(len);
	atomic64_add(n, &rdev->stats.indices);
	return 0;
}

/* A tiled buffer is accessed in whole tile rows */
static int r128_check_rect(struct r128_submit *s, u32 index, u32 offset,
			   u32 pitch, u32 cpp, u32 x, u32 y, u32 w, u32 h,
			   u32 flags, u32 *addr, bool *tiled)
{
	u64 extent;

	*tiled = index < s->nr_bos && s->bos[index].bo->tiled;
	if (!pitch || pitch % 8 || pitch > R128_MAX_PITCH || !w || !h ||
	    (u64)x + w > pitch || (u64)y + h > R128_MAX_COORD ||
	    offset % 32 || (*tiled && (offset || pitch % R128_TILE_PITCH)))
		return R128_REJECT(s, "rect %u,%u %ux%u pitch %u offset 0x%x tiled %d",
				   x, y, w, h, pitch, offset, *tiled);

	if (*tiled)
		extent = (u64)ALIGN(y + h, R128_TILE_LINES) * pitch * cpp;
	else
		extent = ((u64)(y + h - 1) * pitch + x + w) * cpp;
	return r128_lookup_bo(s, index, offset, extent, flags, addr);
}

static void r128_emit_2d_state(struct r128_submit *s, u32 gmc, u32 mask,
			       u32 dp_cntl, u32 dst, u32 src)
{
	struct r128_device *rdev = s->rdev;

	OUT_RING(CCE_PACKET0(R128_DEFAULT_SC_BOTTOM_RIGHT, 0));
	OUT_RING(R128_DEFAULT_SC_RIGHT_MAX | R128_DEFAULT_SC_BOTTOM_MAX);
	OUT_RING(CCE_PACKET0(R128_DP_GUI_MASTER_CNTL, 0));
	OUT_RING(gmc);
	OUT_RING(CCE_PACKET0(R128_DP_WRITE_MASK, 0));
	OUT_RING(mask);
	OUT_RING(CCE_PACKET0(R128_DP_CNTL, 0));
	OUT_RING(dp_cntl);
	OUT_RING(CCE_PACKET0(R128_DST_PITCH_OFFSET, 0));
	OUT_RING(dst);
	OUT_RING(CCE_PACKET0(R128_SRC_PITCH_OFFSET, 0));
	OUT_RING(src);
}

static int r128_pkt_clear(struct r128_submit *s, const u32 *data)
{
	struct r128_device *rdev = s->rdev;
	struct drm_r128_pkt_clear pkt;
	u32 cpp, dst, po;
	bool tiled;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	cpp = r128_cpp_2d(pkt.format);
	if (!cpp)
		return R128_REJECT(s, "clear format %u", pkt.format);
	ret = r128_check_rect(s, pkt.bo, pkt.offset, pkt.pitch, cpp,
			      pkt.x, pkt.y, pkt.width, pkt.height,
			      R128_SUBMIT_BO_WRITE, &dst, &tiled);
	if (ret || !s->emit)
		return ret;

	ret = r128_ring_begin(rdev, 12 + 2 + 6);
	if (ret)
		return ret;

	/* Tiled depth clears like the DRI1 r128_cce_dispatch_clear() */
	po = r128_pitch_offset(pkt.pitch, dst) | (tiled ? R128_DST_TILE : 0);
	r128_emit_2d_state(s, R128_GMC_DST_PITCH_OFFSET_CNTL |
			   R128_GMC_BRUSH_SOLID_COLOR |
			   (pkt.format << R128_GMC_DST_DATATYPE_SHIFT) |
			   R128_GMC_SRC_DATATYPE_COLOR | R128_ROP3_P |
			   R128_GMC_CLR_CMP_CNTL_DIS | R128_GMC_AUX_CLIP_DIS,
			   pkt.write_mask,
			   R128_DST_X_LEFT_TO_RIGHT | R128_DST_Y_TOP_TO_BOTTOM,
			   po, po);
	OUT_RING(CCE_PACKET0(R128_DP_BRUSH_FRGD_CLR, 0));
	OUT_RING(pkt.value);
	OUT_RING(CCE_PACKET0(R128_DST_Y_X, 0));
	OUT_RING((pkt.y << 16) | pkt.x);
	OUT_RING(CCE_PACKET0(R128_DST_WIDTH_HEIGHT, 0));
	OUT_RING((pkt.width << 16) | pkt.height);

	/* DP_WRITE_MASK is shared with the 3D engine */
	s->tex_flush = true;
	s->dirty |= R128_DIRTY_ALL;
	return 0;
}

static int r128_pkt_blit(struct r128_submit *s, const u32 *data)
{
	struct r128_device *rdev = s->rdev;
	struct drm_r128_pkt_blit pkt;
	u32 cpp, src, dst, sx, sy, dx, dy, dp_cntl;
	bool backwards = false, stiled, dtiled;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	cpp = r128_cpp_2d(pkt.format);
	if (!cpp)
		return R128_REJECT(s, "blit format %u", pkt.format);
	ret = r128_check_rect(s, pkt.src_bo, pkt.src_offset, pkt.src_pitch,
			      cpp, pkt.src_x, pkt.src_y, pkt.width,
			      pkt.height, R128_SUBMIT_BO_READ, &src, &stiled);
	if (ret)
		return ret;
	ret = r128_check_rect(s, pkt.dst_bo, pkt.dst_offset, pkt.dst_pitch,
			      cpp, pkt.dst_x, pkt.dst_y, pkt.width,
			      pkt.height, R128_SUBMIT_BO_WRITE, &dst, &dtiled);
	if (ret)
		return ret;
	/* Tiled copies only run forward, between distinct buffers */
	if ((stiled || dtiled) && s->bos[pkt.src_bo].bo == s->bos[pkt.dst_bo].bo)
		return R128_REJECT(s, "blit within tiled bo %u", pkt.src_bo);
	if (!s->emit)
		return 0;

	/* Overlapping copies with a common pitch run against the move */
	if (pkt.src_pitch == pkt.dst_pitch && !stiled && !dtiled) {
		u64 sl = src + ((u64)pkt.src_y * pkt.src_pitch + pkt.src_x) * cpp;
		u64 dl = dst + ((u64)pkt.dst_y * pkt.dst_pitch + pkt.dst_x) * cpp;

		backwards = dl > sl;
	}

	sx = pkt.src_x;
	sy = pkt.src_y;
	dx = pkt.dst_x;
	dy = pkt.dst_y;
	if (backwards) {
		sx += pkt.width - 1;
		dx += pkt.width - 1;
		sy += pkt.height - 1;
		dy += pkt.height - 1;
		dp_cntl = 0;
	} else {
		dp_cntl = R128_DST_X_LEFT_TO_RIGHT | R128_DST_Y_TOP_TO_BOTTOM;
	}

	ret = r128_ring_begin(rdev, 12 + 6);
	if (ret)
		return ret;

	r128_emit_2d_state(s, R128_GMC_DST_PITCH_OFFSET_CNTL |
			   R128_GMC_SRC_PITCH_OFFSET_CNTL |
			   R128_GMC_BRUSH_NONE |
			   (pkt.format << R128_GMC_DST_DATATYPE_SHIFT) |
			   R128_GMC_SRC_DATATYPE_COLOR | R128_ROP3_S |
			   R128_DP_SRC_SOURCE_MEMORY |
			   R128_GMC_CLR_CMP_CNTL_DIS | R128_GMC_AUX_CLIP_DIS,
			   pkt.write_mask, dp_cntl,
			   r128_pitch_offset(pkt.dst_pitch, dst) |
			   (dtiled ? R128_DST_TILE : 0),
			   r128_pitch_offset(pkt.src_pitch, src) |
			   (stiled ? R128_SRC_TILE : 0));
	OUT_RING(CCE_PACKET0(R128_SRC_Y_X, 0));
	OUT_RING((sy << 16) | sx);
	OUT_RING(CCE_PACKET0(R128_DST_Y_X, 0));
	OUT_RING((dy << 16) | dx);
	OUT_RING(CCE_PACKET0(R128_DST_HEIGHT_WIDTH, 0));
	OUT_RING((pkt.height << 16) | pkt.width);

	s->tex_flush = true;
	s->dirty |= R128_DIRTY_ALL;
	return 0;
}

static int r128_pkt_stipple(struct r128_submit *s, const u32 *data)
{
	struct r128_device *rdev = s->rdev;
	int i, ret;

	if (!s->emit)
		return 0;

	ret = r128_ring_begin(rdev, 33);
	if (ret)
		return ret;

	OUT_RING(CCE_PACKET0(R128_BRUSH_DATA0, 31));
	for (i = 0; i < 32; i++)
		OUT_RING(data[i]);
	return 0;
}

/* The table takes writes only with table fog enabled, the context is
 * restored before the next drawing; the index auto-increments
 */
static int r128_pkt_fog_table(struct r128_submit *s, const u32 *data)
{
	const struct drm_r128_pkt_fog_table *pkt = (const void *)data;
	struct r128_device *rdev = s->rdev;
	int i, ret;

	if (!s->ctx_valid)
		return R128_REJECT(s, "fog table without context");
	if (!s->emit)
		return 0;

	ret = r128_ring_begin(rdev, 7 + 256);
	if (ret)
		return ret;

	OUT_RING(CCE_PACKET0(R128_SCALE_3D_CNTL, 0));
	OUT_RING(s->ctx.scale_3d_cntl | R128_FOG_TABLE);
	OUT_RING(CCE_PACKET0(R128_MISC_3D_STATE_CNTL_REG, 0));
	OUT_RING(s->ctx.misc_3d_state_cntl_reg | R128_FOG_TABLE);
	OUT_RING(CCE_PACKET0(R128_FOG_TABLE_INDEX, 0));
	OUT_RING(0);
	OUT_RING(CCE_PACKET0(R128_FOG_TABLE_DATA, 255) | R128_CCE_PACKET0_ONE_REG_WR);
	for (i = 0; i < 256; i++)
		OUT_RING(pkt->factor[i]);
	s->dirty |= R128_DIRTY_CONTEXT;
	return 0;
}

/* Scanout through the CCE behind the preceding commands, like the DRI1
 * r128_cce_dispatch_flip().  With CRTC_OFFSET_FLIP_CNTL the offset is
 * latched at the vertical blank and WAIT_UNTIL holds the CCE until then, so
 * no later command draws into the buffer still shown (both from the DRI1
 * driver, not documented).  Waiting for a rewritten current offset first
 * delays the flip by one more vertical blank each (inferred).
 */
static int r128_pkt_flip(struct r128_submit *s, const u32 *data)
{
	struct r128_device *rdev = s->rdev;
	struct drm_r128_pkt_flip pkt;
	struct r128_submit_bo *sbo;
	u32 addr, cntl, interval, i;
	u64 extent;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (!s->master)
		return R128_REJECT(s, "flip without DRM master");
	extent = r128_scanout_extent(rdev);
	if (pkt.pad || pkt.interval > R128_FLIP_MAX_INTERVAL ||
	    pkt.offset % 32 || !extent)
		return R128_REJECT(s, "flip offset 0x%x interval %u, scanout of %llu bytes",
				   pkt.offset, pkt.interval, extent);
	ret = r128_check_bo(s, pkt.bo, pkt.offset, extent, R128_SUBMIT_BO_READ,
			    R128_GEM_DOMAIN_VRAM, &sbo);
	if (ret)
		return ret;
	/* A released reservation is no longer pinned */
	if (!sbo->bo->scanout || !sbo->bo->tbo.pin_count)
		return R128_REJECT(s, "flip of bo %u, not a pinned scanout buffer",
				   pkt.bo);
	sbo->vram_only = true;
	if (!s->emit)
		return 0;

	/* A disabled CRTC or sync may not produce the vertical blank waited
	 * for (inferred), switch at once then
	 */
	interval = pkt.interval;
	if (!(R128_READ(R128_CRTC_GEN_CNTL) & R128_CRTC_EN) ||
	    (R128_READ(R128_CRTC_EXT_CNTL) &
	     (R128_CRTC_DISPLAY_DIS | R128_CRTC_VSYNC_DIS)))
		interval = 0;

	/* The X driver owns the other bits, it only changes them with the
	 * engine acquired
	 */
	cntl = R128_READ(R128_CRTC_OFFSET_CNTL) & ~R128_CRTC_OFFSET_FLIP_CNTL;
	if (interval)
		cntl |= R128_CRTC_OFFSET_FLIP_CNTL;

	if (!rdev->flip_bo && !s->flip_bo) {
		rdev->flip_saved_offset = R128_READ(R128_CRTC_OFFSET);
		rdev->flip_saved_offset_cntl = R128_READ(R128_CRTC_OFFSET_CNTL);
		rdev->flip_addr = rdev->flip_saved_offset;
	}

	ret = r128_ring_begin(rdev, 8 + 4 * interval);
	if (ret)
		return ret;

	/* The rendered image leaves the pixel cache before it is shown */
	OUT_RING(CCE_PACKET0(R128_PC_GUI_CTLSTAT, 0));
	OUT_RING(R128_PC_FLUSH_GUI);
	OUT_RING(CCE_PACKET0(R128_CRTC_OFFSET_CNTL, 0));
	OUT_RING(cntl);
	for (i = 1; i < interval; i++) {
		OUT_RING(CCE_PACKET0(R128_CRTC_OFFSET, 0));
		OUT_RING(rdev->flip_addr);
		OUT_RING(CCE_PACKET0(R128_WAIT_UNTIL, 0));
		OUT_RING(R128_EVENT_CRTC_OFFSET);
	}
	addr = sbo->addr + pkt.offset;
	OUT_RING(CCE_PACKET0(R128_CRTC_OFFSET, 0));
	OUT_RING(addr);
	if (interval) {
		OUT_RING(CCE_PACKET0(R128_WAIT_UNTIL, 0));
		OUT_RING(R128_EVENT_CRTC_OFFSET);
	}

	rdev->flip_addr = addr;
	s->flip_bo = sbo->bo;
	return 0;
}

static const u32 r128_pkt_size[] = {
	[R128_PKT_CONTEXT] = sizeof(struct drm_r128_pkt_context) / 4,
	[R128_PKT_TEXTURE] = sizeof(struct drm_r128_pkt_texture) / 4,
	[R128_PKT_CLIP] = sizeof(struct drm_r128_pkt_clip) / 4,
	[R128_PKT_CLEAR] = sizeof(struct drm_r128_pkt_clear) / 4,
	[R128_PKT_BLIT] = sizeof(struct drm_r128_pkt_blit) / 4,
	[R128_PKT_STIPPLE] = sizeof(struct drm_r128_pkt_stipple) / 4,
	[R128_PKT_VERTEX_BO] = sizeof(struct drm_r128_pkt_vertex_bo) / 4,
	[R128_PKT_FOG_TABLE] = sizeof(struct drm_r128_pkt_fog_table) / 4,
	[R128_PKT_FLIP] = sizeof(struct drm_r128_pkt_flip) / 4,
};

static void r128_submit_reset_state(struct r128_submit *s)
{
	memset(&s->ctx, 0, sizeof(s->ctx));
	memset(s->tex, 0, sizeof(s->tex));
	s->ctx_valid = false;
	s->tex_valid[0] = false;
	s->tex_valid[1] = false;
	s->tex_flush = true;
	s->dirty = R128_DIRTY_ALL;
	s->vb_count = 0;
}

static bool r128_pkt_variable(u32 type)
{
	return type == R128_PKT_VERTEX || type == R128_PKT_VERTEX_BUFFER ||
	       type == R128_PKT_INDICES;
}

static int r128_submit_parse(struct r128_submit *s, const u32 *cmds, u32 ndw)
{
	u32 pos = 0;
	int ret;

	r128_submit_reset_state(s);

	while (pos < ndw) {
		u32 hdr = cmds[pos++];
		u32 type = R128_PKT_TYPE(hdr);
		u32 len = R128_PKT_NDW(hdr);
		const u32 *data = &cmds[pos];

		if (len > ndw - pos)
			return R128_REJECT(s, "packet 0x%x at %u overruns %u dwords",
					   hdr, pos - 1, ndw);
		if (!r128_pkt_variable(type) &&
		    (type >= ARRAY_SIZE(r128_pkt_size) || !r128_pkt_size[type] ||
		     len != r128_pkt_size[type]))
			return R128_REJECT(s, "packet 0x%x at %u", hdr, pos - 1);

		switch (type) {
		case R128_PKT_CONTEXT:
			ret = r128_pkt_context(s, data);
			break;
		case R128_PKT_TEXTURE:
			ret = r128_pkt_texture(s, data);
			break;
		case R128_PKT_CLIP:
			ret = r128_pkt_clip(s, data);
			break;
		case R128_PKT_VERTEX:
			ret = r128_pkt_vertex(s, data, len);
			break;
		case R128_PKT_CLEAR:
			ret = r128_pkt_clear(s, data);
			break;
		case R128_PKT_BLIT:
			ret = r128_pkt_blit(s, data);
			break;
		case R128_PKT_STIPPLE:
			ret = r128_pkt_stipple(s, data);
			break;
		case R128_PKT_VERTEX_BUFFER:
			ret = r128_pkt_vertex_buffer(s, data, len);
			break;
		case R128_PKT_INDICES:
			ret = r128_pkt_indices(s, data, len);
			break;
		case R128_PKT_VERTEX_BO:
			ret = r128_pkt_vertex_bo(s, data);
			break;
		case R128_PKT_FOG_TABLE:
			ret = r128_pkt_fog_table(s, data);
			break;
		case R128_PKT_FLIP:
			ret = r128_pkt_flip(s, data);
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

/* Keep the newly shown buffer, the one shown before stays in use by the
 * display until the flip batch retired.  No reservation is held.
 */
static void r128_flip_shown(struct r128_device *rdev, struct r128_submit *s,
			    struct drm_file *file_priv, struct dma_fence *fence)
{
	struct r128_bo *old = rdev->flip_bo;
	bool listed = false;
	u32 i;

	rdev->flip_file = file_priv;
	if (old == s->flip_bo)
		return;

	drm_gem_object_get(&s->flip_bo->tbo.base);
	rdev->flip_bo = s->flip_bo;
	if (!old)
		return;

	/* Listed buffers got the fence of the submission already */
	for (i = 0; i < s->nr_bos; i++)
		listed |= s->bos[i].bo == old;
	if (fence && !listed) {
		struct dma_resv *resv = old->tbo.base.resv;

		dma_resv_lock(resv, NULL);
		if (!dma_resv_reserve_fences(resv, 1))
			dma_resv_add_fence(resv, fence, DMA_RESV_USAGE_READ);
		else
			r128_wait_idle_locked(rdev);
		dma_resv_unlock(resv);
	}
	drm_gem_object_put(&old->tbo.base);
}

/* Restore the scanout of a DRM master that closes while showing a buffer
 * of its own; with the reservation shown it restored the console itself.
 */
void r128_flip_file_close(struct r128_device *rdev, struct drm_file *file_priv)
{
	int idx;

	mutex_lock(&rdev->submit_lock);
	if (rdev->flip_file != file_priv || !rdev->flip_bo) {
		mutex_unlock(&rdev->submit_lock);
		return;
	}

	if (rdev->flip_bo != rdev->reserve_bo &&
	    drm_dev_enter(&rdev->drm, &idx)) {
		/* Pending flips land first */
		if (rdev->cce_running)
			r128_wait_idle_locked(rdev);
		R128_WRITE(R128_CRTC_OFFSET_CNTL, rdev->flip_saved_offset_cntl);
		R128_WRITE(R128_CRTC_OFFSET, rdev->flip_saved_offset);
		drm_dev_exit(idx);
	}
	drm_gem_object_put(&rdev->flip_bo->tbo.base);
	rdev->flip_bo = NULL;
	rdev->flip_file = NULL;
	mutex_unlock(&rdev->submit_lock);
}

void r128_flip_fini(struct r128_device *rdev)
{
	mutex_lock(&rdev->submit_lock);
	if (rdev->flip_bo)
		drm_gem_object_put(&rdev->flip_bo->tbo.base);
	rdev->flip_bo = NULL;
	rdev->flip_file = NULL;
	mutex_unlock(&rdev->submit_lock);
}

static int r128_engine_wait(struct r128_device *rdev,
			    struct drm_file *file_priv)
{
	int ret;

	for (;;) {
		ret = wait_event_interruptible(rdev->engine_queue,
				!rdev->engine_owner ||
				rdev->engine_owner == file_priv);
		if (ret)
			return ret;

		mutex_lock(&rdev->submit_lock);
		if (!rdev->engine_owner || rdev->engine_owner == file_priv)
			return 0;
		mutex_unlock(&rdev->submit_lock);
	}
}

int r128_submit_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct r128_device *rdev = to_r128_device(dev);
	struct drm_r128_submit *args = data;
	struct drm_r128_submit_bo *ubos = NULL;
	struct r128_submit s = { .rdev = rdev };
	struct dma_fence *fence = NULL, *foreign = NULL;
	struct drm_exec exec;
	ktime_t t0 = ktime_get(), tv;
	u64 seq_start = 0;
	u32 *cmds = NULL;
	u32 i;
	int ret;

	if (args->flags || args->pad || !args->cmds_size ||
	    args->cmds_size % 4 || args->cmds_size > R128_MAX_SUBMIT_SIZE ||
	    args->nr_bos > R128_MAX_SUBMIT_BOS)
		return R128_REJECT(&s, "flags 0x%x, %u bytes, %u bos",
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
		    ubos[i].flags & ~(R128_SUBMIT_BO_READ | R128_SUBMIT_BO_WRITE)) {
			ret = R128_REJECT(&s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s.bos[s.nr_bos].bo = to_r128_bo(gem);
		s.bos[s.nr_bos].flags = ubos[i].flags;
		s.nr_bos++;
		if (to_r128_bo(gem)->domain == R128_GEM_DOMAIN_SYSTEM) {
			ret = R128_REJECT(&s, "bo %u is a system memory bo", i);
			goto out_put;
		}
	}

	s.master = drm_is_current_master(file_priv);

retry:
	ret = r128_engine_wait(rdev, file_priv);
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
							   rdev->fence_context,
							   s.bos[i].flags & R128_SUBMIT_BO_WRITE);
	if (foreign) {
		drm_exec_fini(&exec);
		mutex_unlock(&rdev->submit_lock);
		ret = dma_fence_wait(foreign, true);
		dma_fence_put(foreign);
		foreign = NULL;
		if (ret)
			goto out_put;
		goto retry;
	}

	/* Validate the whole stream before anything reaches the engine, this
	 * also finds the buffers used only as textures
	 */
	ret = r128_submit_parse(&s, cmds, args->cmds_size / 4);
	if (ret)
		goto out_unlock;

	/* Any non texture use of a buffer listed twice keeps it in VRAM */
	for (i = 0; i < s.nr_bos; i++)
		s.bos[i].bo->submit_vram_only = false;
	for (i = 0; i < s.nr_bos; i++)
		s.bos[i].bo->submit_vram_only |= s.bos[i].vram_only;
	for (i = 0; i < s.nr_bos; i++)
		s.bos[i].vram_only = s.bos[i].bo->submit_vram_only;

	/* Vertex buffer objects first, textures may still go to VRAM */
	tv = ktime_get();
	for (i = 0; i < 2 * s.nr_bos; i++) {
		struct r128_bo *bo = s.bos[i % s.nr_bos].bo;

		if ((bo->domain == R128_GEM_DOMAIN_GART) != (i < s.nr_bos))
			continue;
		if (bo->domain == R128_GEM_DOMAIN_GART)
			r128_bo_placement(bo, R128_GEM_DOMAIN_GART);
		else if (s.bos[i % s.nr_bos].vram_only)
			r128_bo_placement(bo, R128_GEM_DOMAIN_VRAM);
		else
			r128_bo_placement_texture(bo);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(dev, "submit: bo %u of %zu bytes not placed: %d\n",
				       i % s.nr_bos, bo->tbo.base.size, ret);
			goto out_unlock;
		}
	}
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), tv)),
		     &rdev->stats.validate_ns);

	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s.nr_bos; i++) {
		struct r128_bo *bo = s.bos[i].bo;

		s.bos[i].addr = r128_bo_offset(bo);
		if (r128_bo_in_gart(bo))
			s.bos[i].addr += R128_AGP_OFFSET;
	}

	ret = r128_cce_resume(rdev);
	if (ret)
		goto out_unlock;

	seq_start = rdev->seq_emitted;
	s.emit = true;
	ret = r128_submit_parse(&s, cmds, args->cmds_size / 4);
	r128_vtx_hold(rdev, false);
	r128_batch_end(rdev);

	/* The engine owner keeps MMIO access, it gets the engine back idle */
	if (rdev->engine_owner == file_priv) {
		int err = r128_cce_stop(rdev);

		if (!ret)
			ret = err;
	}

	/* Batches emitted before a failure still reference the buffers */
	if (rdev->seq_emitted != seq_start) {
		fence = r128_fence_create(rdev, rdev->seq_emitted);
		if (!fence) {
			r128_wait_idle_locked(rdev);
		} else {
			/* One fence per buffer listed several times */
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags = 0;
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags |= s.bos[i].flags;
			for (i = 0; i < s.nr_bos; i++) {
				struct r128_bo *bo = s.bos[i].bo;

				if (!bo->submit_flags)
					continue;
				dma_resv_add_fence(bo->tbo.base.resv, fence,
						   (bo->submit_flags & R128_SUBMIT_BO_WRITE) ?
						   DMA_RESV_USAGE_WRITE :
						   DMA_RESV_USAGE_READ);
				bo->submit_flags = 0;
			}
		}
	}

out_unlock:
	drm_exec_fini(&exec);
	/* A flip dropped by an engine reset did not take place */
	if (s.flip_bo && rdev->reset_seq <= seq_start)
		r128_flip_shown(rdev, &s, file_priv, fence);
	if (fence)
		dma_fence_put(fence);
	mutex_unlock(&rdev->submit_lock);
	atomic64_inc(&rdev->stats.submits);
	atomic64_add(args->cmds_size, &rdev->stats.cmd_bytes);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)),
		     &rdev->stats.submit_ns);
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

int r128_engine_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv)
{
	struct r128_device *rdev = to_r128_device(dev);
	struct drm_r128_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	switch (args->op) {
	case R128_ENGINE_ACQUIRE:
		mutex_lock(&rdev->submit_lock);
		if (rdev->engine_owner && rdev->engine_owner != file_priv) {
			ret = -EBUSY;
		} else {
			ret = r128_cce_stop(rdev);
			if (!ret && rdev->engine_owner != file_priv) {
				rdev->engine_owner = file_priv;
				rdev->engine_since = ktime_get();
				atomic64_inc(&rdev->stats.engine_acquires);
			}
		}
		mutex_unlock(&rdev->submit_lock);
		return ret;
	case R128_ENGINE_RELEASE:
		if (rdev->engine_owner != file_priv)
			return -EINVAL;
		r128_engine_release(rdev, file_priv);
		return 0;
	default:
		return -EINVAL;
	}
}

void r128_engine_release(struct r128_device *rdev, struct drm_file *file_priv)
{
	mutex_lock(&rdev->submit_lock);
	if (rdev->engine_owner == file_priv) {
		rdev->engine_owner = NULL;
		atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), rdev->engine_since)),
			     &rdev->stats.engine_held_ns);
	}
	mutex_unlock(&rdev->submit_lock);
	wake_up_all(&rdev->engine_queue);
}
