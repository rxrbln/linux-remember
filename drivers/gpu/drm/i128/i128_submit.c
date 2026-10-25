// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Command submission of the Number Nine Revolution IV driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Packets are validated in a first pass with the buffers locked, the
 * buffers placed, and translated into display list register writes in a
 * second pass.  All addresses and surface extents are built by the kernel;
 * every drawing command runs with the rectangle clip inside its target.
 */

#include <linux/delay.h>
#include <linux/dma-resv.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_exec.h>

#include "i128_drv.h"

#define I128_UPLOAD_CONTEXT	0x1
#define I128_UPLOAD_TEXTURE	0x2
#define I128_UPLOAD_CLIP	0x4

#define I128_MAX_DIM		2048
#define I128_MAX_2D_X		4096	/* 2D coordinates as the X driver's clip */
#define I128_MAX_2D_Y		2048
#define I128_TEX_MAX_LOG2	9
#define I128_TEX_GUARD		128	/* cache line fetch behind a level */

/* Bits of 3D_CTRL depending on a depth buffer: ZE, ZRO, ZOP, YOP, HOP */
#define I128_TC_DEPTH		0x00003fe3

/* Vertex components omitted by triangle packets, set by the context */
#define I128_DEF_W		0x3f800000	/* 1.0 */
#define I128_DEF_S		0xff000000	/* no fog, no specular */

struct i128_submit_bo {
	struct i128_bo *bo;
	u32 flags;
	u32 offset;		/* VRAM offset once validated */
};

struct i128_submit {
	struct i128_device *idev;
	struct drm_file *file_priv;
	bool flip_wait;		/* writes into the image a flip replaces */
	struct i128_submit_bo *bos;
	u32 nr_bos;
	bool emit;

	/* render target and 3D state of the last context packet */
	bool ctx_valid;
	u32 format;
	u32 color_addr;
	u32 color_pitch;
	u32 depth_addr;
	u32 depth_pitch;
	u32 width, height;
	u32 ctrl_3d;
	u32 acntrl;
	u32 alpha;
	u32 hith, yon;
	u32 fog_color;
	u32 key_low, key_high;
	u32 cmd_3d;

	u32 clip_tl, clip_br;

	bool tex_valid;
	bool trilinear;		/* MLM: every triangle drawn in two passes */
	u32 tex_cntl;
	u32 tex_pitch;
	u32 tex_border;
	u32 tex_levels;
	u32 tex_lod[I128_TEX_MAX_LEVELS];

	u32 vtx_set;		/* components away from the context defaults */
	u32 dirty;
	u64 triangles;
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define I128_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->idev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

static const u8 i128_format_cpp[] = {
	[I128_FORMAT_RGB332] = 1,
	[I128_FORMAT_ARGB1555] = 2,
	[I128_FORMAT_ARGB8888] = 4,
	[I128_FORMAT_RGB565] = 2,
};

static u32 i128_texfmt_bpp(u32 format)
{
	switch (format) {
	case I128_TEXFMT_RGB332:
	case I128_TEXFMT_A8:
	case I128_TEXFMT_L8:
	case I128_TEXFMT_I8:
		return 1;
	case I128_TEXFMT_ARGB4444:
	case I128_TEXFMT_ARGB1555:
	case I128_TEXFMT_RGB565:
	case I128_TEXFMT_ARGB8332:
	case I128_TEXFMT_A8L8:
		return 2;
	case I128_TEXFMT_ARGB8888:
		return 4;
	default:
		return 0;
	}
}

/* ================================================================
 * State emission
 */

static int i128_emit_context(struct i128_submit *s)
{
	struct i128_device *idev = s->idev;
	int ret, v;

	ret = i128_ring_begin(idev, 16 + 12);
	if (ret)
		return ret;

	i128_ring_reg(idev, I128_BUF_CTRL, s->format << I128_BC_DSIZE_SHIFT);
	i128_ring_reg(idev, I128_DE_DORG, s->color_addr);
	i128_ring_reg(idev, I128_DE_DPTCH, s->color_pitch);
	i128_ring_reg(idev, I128_DE_ZORG, s->depth_addr);
	i128_ring_reg(idev, I128_DE_ZPTCH, s->depth_pitch);
	i128_ring_reg(idev, I128_MASK, 0xffffffff);
	i128_ring_reg(idev, I128_3D_CTRL, s->ctrl_3d);
	i128_ring_reg(idev, I128_ACNTRL, s->acntrl);
	i128_ring_reg(idev, I128_ALPHA, s->alpha);
	i128_ring_reg(idev, I128_HITH, s->hith);
	i128_ring_reg(idev, I128_YON, s->yon);
	i128_ring_reg(idev, I128_FOG_COL, s->fog_color);
	i128_ring_reg(idev, I128_KEY_3D_LOW, s->key_low);
	i128_ring_reg(idev, I128_KEY_3D_HI, s->key_high);
	i128_ring_reg(idev, I128_CMD, s->cmd_3d);
	i128_ring_reg(idev, I128_CP(0), 0);
	for (v = 0; v < 3; v++) {
		u32 b = I128_CP_VERTEX(v);

		i128_ring_reg(idev, I128_CP(b + I128_VC_W), I128_DEF_W);
		i128_ring_reg(idev, I128_CP(b + I128_VC_S), I128_DEF_S);
		i128_ring_reg(idev, I128_CP(b + I128_VC_U), 0);
		i128_ring_reg(idev, I128_CP(b + I128_VC_V), 0);
	}
	s->vtx_set = 0;
	return 0;
}

/* The scissor registers are inclusive */
static int i128_emit_clip(struct i128_submit *s)
{
	struct i128_device *idev = s->idev;
	int ret;

	ret = i128_ring_begin(idev, 2);
	if (ret)
		return ret;
	i128_ring_reg(idev, I128_CLPTL, s->clip_tl);
	i128_ring_reg(idev, I128_CLPBR, s->clip_br);
	return 0;
}

/* TEX_CNTRL, origins and pitch, then the cache invalidation */
static int i128_emit_texture(struct i128_submit *s)
{
	struct i128_device *idev = s->idev;
	u32 i;
	int ret;

	ret = i128_ring_begin(idev, 7 + I128_TEX_MAX_LEVELS);
	if (ret)
		return ret;

	/* With MLM, FEN is the composite mode bit of both passes */
	i128_ring_reg(idev, I128_3D_CTRL,
		      s->ctrl_3d | (s->trilinear ? I128_TC_FEN : 0));
	if (!s->tex_valid) {
		i128_ring_reg(idev, I128_TEX_CNTRL, 0);
		return 0;
	}

	i128_ring_reg(idev, I128_TEX_CNTRL, s->tex_cntl);
	i128_ring_reg(idev, I128_DE_TPTCH, s->tex_pitch);
	i128_ring_reg(idev, I128_TEX_BORDER, s->tex_border);
	for (i = 0; i < I128_TEX_MAX_LEVELS; i++)
		i128_ring_reg(idev, I128_LOD_ORG(i),
			      s->tex_lod[min(i, s->tex_levels - 1)]);
	i128_ring_reg(idev, I128_CMD, I128_OPC_TEX_INV);
	i128_ring_trigger(idev, I128_XY1, 0);
	i128_ring_reg(idev, I128_CMD, s->cmd_3d);
	return 0;
}

static int i128_emit_state(struct i128_submit *s)
{
	int ret = 0;

	if (s->dirty & I128_UPLOAD_CONTEXT)
		ret = i128_emit_context(s);
	if (!ret && (s->dirty & I128_UPLOAD_CLIP))
		ret = i128_emit_clip(s);
	if (!ret && (s->dirty & (I128_UPLOAD_CONTEXT | I128_UPLOAD_TEXTURE)))
		ret = i128_emit_texture(s);
	if (!ret)
		s->dirty = 0;
	return ret;
}

/* ================================================================
 * Packet validation
 */

static int i128_check_bo(struct i128_submit *s, u32 index, u32 offset,
			 u64 size, u32 flags, struct i128_submit_bo **psbo)
{
	struct i128_submit_bo *sbo;

	if (index >= s->nr_bos)
		return I128_REJECT(s, "bo index %u of %u", index, s->nr_bos);

	sbo = &s->bos[index];
	if ((sbo->flags & flags) != flags)
		return I128_REJECT(s, "bo %u flags 0x%x, need 0x%x", index,
				   sbo->flags, flags);
	if (offset % 16 || (u64)offset + size > sbo->bo->tbo.base.size)
		return I128_REJECT(s, "bo %u access 0x%x+0x%llx beyond 0x%zx",
				   index, offset, size, sbo->bo->tbo.base.size);

	/* The image shown stays until the display takes a flip in flight */
	if ((flags & I128_SUBMIT_BO_WRITE) && sbo->bo == s->idev->reserve_bo &&
	    !s->flip_wait && i128_flip_busy(s->idev) &&
	    offset < s->idev->flip_shown + s->idev->flip_size &&
	    offset + size > s->idev->flip_shown)
		s->flip_wait = true;

	*psbo = sbo;
	return 0;
}

/* A surface of width x height pixels with the given pitch inside a buffer */
static int i128_check_surface(struct i128_submit *s, u32 index, u32 offset,
			      u32 pitch, u32 cpp, u32 width, u32 height,
			      u32 flags, u32 *addr)
{
	struct i128_submit_bo *sbo;
	int ret;

	if (!pitch || pitch % 16 || pitch < width * cpp ||
	    pitch > I128_MAX_2D_X * cpp)
		return I128_REJECT(s, "surface pitch %u for %u pixels", pitch, width);

	ret = i128_check_bo(s, index, offset, (u64)pitch * height, flags, &sbo);
	if (ret)
		return ret;

	*addr = sbo->offset + offset;
	return 0;
}

static int i128_pkt_context(struct i128_submit *s, const u32 *data)
{
	struct drm_i128_pkt_context ctx;
	u32 cpp;
	int ret;

	memcpy(&ctx, data, sizeof(ctx));

	if (ctx.color_format >= ARRAY_SIZE(i128_format_cpp) || ctx.rop > 15 ||
	    !ctx.width || ctx.width > I128_MAX_DIM ||
	    !ctx.height || ctx.height > I128_MAX_DIM)
		return I128_REJECT(s, "context format %u rop %u %ux%u",
				   ctx.color_format, ctx.rop, ctx.width, ctx.height);
	cpp = i128_format_cpp[ctx.color_format];

	ret = i128_check_surface(s, ctx.color_bo, ctx.color_offset, ctx.color_pitch,
				 cpp, ctx.width, ctx.height,
				 I128_SUBMIT_BO_READ | I128_SUBMIT_BO_WRITE,
				 &s->color_addr);
	if (ret)
		return ret;

	s->ctrl_3d = ctx.ctrl_3d & I128_CTRL_3D_USER;
	if (ctx.depth_bo != I128_NO_BO) {
		/* Depth is 24 bit in 32 bit words or 16 bit, as the colour */
		if (cpp == 1)
			return I128_REJECT(s, "depth buffer with RGB332");
		ret = i128_check_surface(s, ctx.depth_bo, ctx.depth_offset,
					 ctx.depth_pitch, cpp, ctx.width,
					 ctx.height,
					 I128_SUBMIT_BO_READ | I128_SUBMIT_BO_WRITE,
					 &s->depth_addr);
		if (ret)
			return ret;
		s->depth_pitch = ctx.depth_pitch;
	} else {
		s->ctrl_3d &= ~I128_TC_DEPTH;
		s->depth_addr = 0;
		s->depth_pitch = 0;
	}

	s->format = ctx.color_format;
	s->color_pitch = ctx.color_pitch;
	s->width = ctx.width;
	s->height = ctx.height;
	s->acntrl = ctx.acntrl & I128_ACNTRL_USER;
	s->alpha = ctx.alpha;
	s->hith = ctx.hith;
	s->yon = ctx.yon;
	s->fog_color = ctx.fog_color;
	s->key_low = ctx.key_low;
	s->key_high = ctx.key_high;
	s->cmd_3d = I128_OPC_TRIAN_3D | (ctx.rop << I128_CMD_ROP_SHIFT) |
		    I128_CMD_CLP_RECT_IN;
	s->clip_tl = 0;
	s->clip_br = ((ctx.width - 1) << 16) | (ctx.height - 1);
	s->tex_valid = false;
	s->trilinear = false;
	s->ctx_valid = true;
	s->dirty |= I128_UPLOAD_CONTEXT | I128_UPLOAD_CLIP | I128_UPLOAD_TEXTURE;
	return 0;
}

static int i128_pkt_texture(struct i128_submit *s, const u32 *data)
{
	struct drm_i128_pkt_texture pkt;
	struct i128_submit_bo *sbo;
	u32 bpp, lw, lh, l;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (!s->ctx_valid)
		return I128_REJECT(s, "texture without context");

	s->dirty |= I128_UPLOAD_TEXTURE;
	if (pkt.bo == I128_NO_BO) {
		s->tex_valid = false;
		s->trilinear = false;
		return 0;
	}

	bpp = i128_texfmt_bpp(pkt.format);
	lw = pkt.log2_width;
	lh = pkt.log2_height;
	if (!bpp || lw > I128_TEX_MAX_LOG2 || lh > I128_TEX_MAX_LOG2 ||
	    !pkt.levels || pkt.levels > max(lw, lh) + 1 ||
	    !pkt.pitch || pkt.pitch % 16 || pkt.pitch > 16384)
		return I128_REJECT(s, "texture format 0x%x %ux%u levels %u pitch %u",
				   pkt.format, lw, lh, pkt.levels, pkt.pitch);

	/* Each level has the derived pitch and a fetch guard behind it */
	for (l = 0; l < pkt.levels; l++) {
		u32 w = 1u << (lw - min(l, lw));
		u32 h = 1u << (lh - min(l, lh));
		u32 pitch = pkt.pitch >> l;

		if (pitch < w * bpp)
			return I128_REJECT(s, "texture level %u pitch %u for %u texels",
					   l, pitch, w);
		ret = i128_check_bo(s, pkt.bo, pkt.level_offset[l],
				    (u64)pitch * h + I128_TEX_GUARD,
				    I128_SUBMIT_BO_READ, &sbo);
		if (ret)
			return ret;
		s->tex_lod[l] = sbo->offset + pkt.level_offset[l];
	}

	s->tex_cntl = I128_TX_TM | (pkt.tex_cntl & I128_TEX_CNTRL_USER) |
		      (pkt.levels > 1 ? I128_TX_MM : 0) |
		      ((pkt.levels - 1) << I128_TX_MMN_SHIFT) |
		      (lw << I128_TX_MMSIZEX_SHIFT) | (lh << I128_TX_MMSIZEY_SHIFT) |
		      (pkt.format << I128_TX_FMT_SHIFT);
	if (pkt.levels == 1)
		s->tex_cntl &= ~I128_TX_MLM;
	/* The tiled cache line shape fetches 2D neighbourhoods, 7% in q3a */
	s->tex_cntl |= I128_TX_TCT;
	s->trilinear = s->tex_cntl & I128_TX_MLM;
	s->tex_pitch = pkt.pitch;
	s->tex_border = pkt.border;
	s->tex_levels = pkt.levels;
	s->tex_valid = true;
	return 0;
}

static int i128_pkt_clip(struct i128_submit *s, const u32 *data)
{
	struct drm_i128_pkt_clip clip;

	memcpy(&clip, data, sizeof(clip));

	if (!s->ctx_valid || clip.x1 >= clip.x2 || clip.y1 >= clip.y2 ||
	    clip.x2 > s->width || clip.y2 > s->height)
		return I128_REJECT(s, "clip %u,%u-%u,%u", clip.x1, clip.y1,
				   clip.x2, clip.y2);

	s->clip_tl = (clip.x1 << 16) | clip.y1;
	s->clip_br = ((clip.x2 - 1) << 16) | (clip.y2 - 1);
	s->dirty |= I128_UPLOAD_CLIP;
	return 0;
}

/* Bounds keeping the floating point setup in range, see i128_drm.h */
static bool i128_vertex_ok(const u32 *v, u32 fmt)
{
	u32 i = 3;

	if ((v[0] & 0x7fffffff) > 0x45800000 ||	/* |X| <= 4096 */
	    (v[1] & 0x7fffffff) > 0x45800000 ||
	    (v[2] > 0x3f800000 && v[2] != 0x80000000))	/* Z in [0, 1] */
		return false;
	if (fmt & I128_TRI_W) {
		if (v[i] < 0x37800000 || v[i] > 0x47800000)	/* 2^-16 .. 2^16 */
			return false;
		i++;
	}
	i++;			/* C */
	if (fmt & I128_TRI_S)
		i++;
	if (fmt & I128_TRI_UV)
		return (v[i] & 0x7fffffff) <= 0x47000000 &&	/* 32768 */
		       (v[i + 1] & 0x7fffffff) <= 0x47000000;
	return true;
}

/*
 * Trilinear filtering needs a second pass of the triangle in the vertex
 * registers: MLP2 selects the other level, weighted by the composite mode,
 * and is added to the first; the depth test passes the first pass' pixels.
 * The weights apply to RGB only, the second pass adds no alpha: vertex
 * alpha, zeroed in the colour registers (the shadow restores them).
 */
static void i128_trilinear_pass2(struct i128_submit *s, u32 c1)
{
	struct i128_device *idev = s->idev;
	u32 c2 = c1 & ~I128_TC_SPE, v;

	if ((c1 & I128_TC_ZE) && !(c1 & I128_TC_ZRO))
		c2 = (c2 & ~I128_TC_ZOP_MASK) | I128_TC_ZRO |
		     (I128_CMP_EQUAL << I128_TC_ZOP_SHIFT);

	i128_ring_reg(idev, I128_ALPHA, 0);
	i128_ring_reg(idev, I128_ACNTRL, I128_AC_BE | I128_AC_ASL |
		      (s->acntrl & I128_AC_DAB) |
		      (I128_BLEND_ONE << I128_AC_SRC_SHIFT) |
		      (I128_BLEND_ONE << I128_AC_DST_SHIFT));
	for (v = 0; v < 3; v++) {
		u32 r = I128_CP(I128_CP_VERTEX(v) + I128_VC_C);

		i128_ring_reg(idev, r, idev->shadow[r / 4] & 0x00ffffff);
	}
	i128_ring_reg(idev, I128_3D_CTRL, c2);
	i128_ring_reg(idev, I128_TEX_CNTRL, s->tex_cntl | I128_TX_MLP2);
	i128_ring_trigger(idev, I128_3D_TRIG, 1);
	i128_ring_reg(idev, I128_ALPHA, s->alpha);
	i128_ring_reg(idev, I128_ACNTRL, s->acntrl);
	i128_ring_reg(idev, I128_3D_CTRL, c1);
	i128_ring_reg(idev, I128_TEX_CNTRL, s->tex_cntl);
}

/* Vertex orders onto the slots, the parity of each in [3] */
static const u8 i128_perms[6][4] = {
	{ 0, 1, 2, 0 }, { 1, 2, 0, 0 }, { 2, 0, 1, 0 },
	{ 0, 2, 1, 1 }, { 2, 1, 0, 1 }, { 1, 0, 2, 1 },
};

/* Whether vertex q is what the registers of slot v hold */
static bool i128_vtx_in_slot(struct i128_device *idev, const u32 *q, u32 v,
			     const u8 *comp, u32 nc)
{
	u32 i;

	for (i = 0; i < nc; i++) {
		u32 r = I128_CP(I128_CP_VERTEX(v) + comp[i]) / 4;

		if (!test_bit(r, idev->shadow_valid) || idev->shadow[r] != q[i])
			return false;
	}
	return true;
}

/*
 * Assign the vertices of a triangle to the slots holding most of them
 * already: the shared vertices of strips, fans and indexed meshes are not
 * written again.  The engine takes the vertices in any order.
 */
static const u8 *i128_vtx_perm_nc(struct i128_device *idev, const u32 *p,
				  u32 stride, const u8 *comp, u32 nc)
{
	bool in[3][3];
	u32 v, sl, k, best = 0, score, best_score = 0;

	for (v = 0; v < 3; v++)
		for (sl = 0; sl < 3; sl++)
			in[v][sl] = i128_vtx_in_slot(idev, p + v * stride, sl, comp, nc);
	for (k = 0; k < ARRAY_SIZE(i128_perms); k++) {
		for (score = 0, sl = 0; sl < 3; sl++)
			score += in[i128_perms[k][sl]][sl];
		if (score > best_score) {
			best_score = score;
			best = k;
		}
	}
	return i128_perms[best];
}

static int i128_pkt_triangles(struct i128_submit *s, const u32 *data, u32 ndw)
{
	struct i128_device *idev = s->idev;
	u32 fmt, stride, ntri, t, v, nw, nc = 0;
	u8 comp[8];
	const u32 *p;
	int ret;

	if (!s->ctx_valid || !ndw)
		return I128_REJECT(s, "triangles without context");

	fmt = data[0];
	stride = 4 + !!(fmt & I128_TRI_W) + !!(fmt & I128_TRI_S) +
		 2 * !!(fmt & I128_TRI_UV);
	if (fmt & ~(I128_TRI_W | I128_TRI_S | I128_TRI_UV) ||
	    (ndw - 1) % (3 * stride))
		return I128_REJECT(s, "triangles format 0x%x, %u dwords", fmt, ndw);
	ntri = (ndw - 1) / (3 * stride);

	if (!s->emit) {
		for (p = data + 1, t = 0; t < ntri * 3; t++, p += stride)
			if (!i128_vertex_ok(p, fmt))
				return I128_REJECT(s, "vertex %u out of range", t);
		return 0;
	}

	ret = i128_emit_state(s);
	if (ret)
		return ret;

	/* Omitted components back to the defaults the format implies */
	if (s->vtx_set & ~fmt) {
		ret = i128_ring_begin(idev, 13);
		if (ret)
			return ret;
		for (v = 0; v < 3; v++) {
			u32 b = I128_CP_VERTEX(v);

			if (s->vtx_set & ~fmt & I128_TRI_W)
				i128_ring_reg(idev, I128_CP(b + I128_VC_W), I128_DEF_W);
			if (s->vtx_set & ~fmt & I128_TRI_S)
				i128_ring_reg(idev, I128_CP(b + I128_VC_S), I128_DEF_S);
			if (s->vtx_set & ~fmt & I128_TRI_UV) {
				i128_ring_reg(idev, I128_CP(b + I128_VC_U), 0);
				i128_ring_reg(idev, I128_CP(b + I128_VC_V), 0);
			}
		}
		s->vtx_set &= fmt;
	}
	s->vtx_set |= fmt;

	/* Vertex component registers in packet order */
	comp[nc++] = I128_VC_X;
	comp[nc++] = I128_VC_Y;
	comp[nc++] = I128_VC_Z;
	if (fmt & I128_TRI_W)
		comp[nc++] = I128_VC_W;
	comp[nc++] = I128_VC_C;
	if (fmt & I128_TRI_S)
		comp[nc++] = I128_VC_S;
	if (fmt & I128_TRI_UV) {
		comp[nc++] = I128_VC_U;
		comp[nc++] = I128_VC_V;
	}

	/* Registers in ascending order, W before U and V of each vertex */
	nw = 3 * stride + 2 + (s->trilinear ? 12 : 0);
	for (p = data + 1, t = 0; t < ntri; t++, p += 3 * stride) {
		const u8 *perm = i128_vtx_perm_nc(idev, p, stride, comp, nc);
		u32 c = s->ctrl_3d | (s->trilinear ? I128_TC_FEN : 0);

		ret = i128_ring_begin(idev, nw);
		if (ret)
			return ret;
		/* Slots reordered oddly flip the winding culling sees */
		if ((perm[3] & 1) && (c & I128_TC_BCE))
			c ^= I128_TC_CW;
		i128_ring_reg(idev, I128_3D_CTRL, c);
		for (v = 0; v < 3; v++) {
			const u32 *q = p + perm[v] * stride;
			u32 b = I128_CP_VERTEX(v), i;

			for (i = 0; i < nc; i++)
				i128_ring_reg(idev, I128_CP(b + comp[i]), q[i]);
		}
		i128_ring_trigger(idev, I128_3D_TRIG, 1);
		if (s->trilinear)
			i128_trilinear_pass2(s, c);
	}
	s->triangles += ntri;
	return 0;
}

/* 2D target, clip to the destination rectangle and the command */
static void i128_emit_2d(struct i128_device *idev, u32 format, u32 dst,
			 u32 dpitch, u32 x, u32 y, u32 w, u32 h, u32 cmd)
{
	i128_ring_reg(idev, I128_BUF_CTRL, format << I128_BC_DSIZE_SHIFT);
	i128_ring_reg(idev, I128_DE_DORG, dst);
	i128_ring_reg(idev, I128_DE_DPTCH, dpitch);
	i128_ring_reg(idev, I128_MASK, 0xffffffff);
	/* 2D commands blend with ACNTRL too (BE is sticky across 2D/3D) */
	i128_ring_reg(idev, I128_ACNTRL, 0);
	i128_ring_reg(idev, I128_CLPTL, (x << 16) | y);
	i128_ring_reg(idev, I128_CLPBR, ((x + w - 1) << 16) | (y + h - 1));
	i128_ring_reg(idev, I128_CMD, cmd);
}

static int i128_check_rect(struct i128_submit *s, u32 format, u32 x, u32 y,
			   u32 w, u32 h)
{
	if (format >= ARRAY_SIZE(i128_format_cpp) || !w || !h ||
	    x + w > I128_MAX_2D_X || y + h > I128_MAX_2D_Y ||
	    x >= I128_MAX_2D_X || y >= I128_MAX_2D_Y)
		return I128_REJECT(s, "rect format %u %u,%u %ux%u", format, x, y, w, h);
	return 0;
}

static int i128_pkt_clear(struct i128_submit *s, const u32 *data)
{
	struct i128_device *idev = s->idev;
	struct drm_i128_pkt_clear pkt;
	u32 dst, cpp;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	ret = i128_check_rect(s, pkt.format, pkt.x, pkt.y, pkt.width, pkt.height);
	if (ret)
		return ret;
	cpp = i128_format_cpp[pkt.format];
	ret = i128_check_surface(s, pkt.bo, pkt.offset, pkt.pitch, cpp,
				 pkt.x + pkt.width, pkt.y + pkt.height,
				 I128_SUBMIT_BO_WRITE, &dst);
	if (ret || !s->emit)
		return ret;

	ret = i128_ring_begin(idev, 13);
	if (ret)
		return ret;
	i128_emit_2d(idev, pkt.format, dst, pkt.pitch, pkt.x, pkt.y, pkt.width,
		     pkt.height, I128_OPC_BITBLT | (I128_ROP_COPY << I128_CMD_ROP_SHIFT) |
		     I128_CMD_STYLE_SOLID | I128_CMD_CLP_RECT_IN);
	i128_ring_reg(idev, I128_FORE, pkt.value);
	i128_ring_reg(idev, I128_XY3, 0);
	i128_ring_reg(idev, I128_XY2, (pkt.width << 16) | pkt.height);
	i128_ring_reg(idev, I128_XY0, 0);
	i128_ring_trigger(idev, I128_XY1, (pkt.x << 16) | pkt.y);

	/* The 3D state is restored before the next triangles */
	s->dirty |= I128_UPLOAD_CONTEXT | I128_UPLOAD_CLIP;
	return 0;
}

static int i128_pkt_blit(struct i128_submit *s, const u32 *data)
{
	struct i128_device *idev = s->idev;
	struct drm_i128_pkt_blit pkt;
	u32 src, dst, cpp, dir = 0;
	u32 sx, sy, dx, dy;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	ret = i128_check_rect(s, pkt.format, pkt.src_x, pkt.src_y, pkt.width,
			      pkt.height);
	if (!ret)
		ret = i128_check_rect(s, pkt.format, pkt.dst_x, pkt.dst_y,
				      pkt.width, pkt.height);
	if (ret)
		return ret;
	cpp = i128_format_cpp[pkt.format];
	ret = i128_check_surface(s, pkt.src_bo, pkt.src_offset, pkt.src_pitch,
				 cpp, pkt.src_x + pkt.width, pkt.src_y + pkt.height,
				 I128_SUBMIT_BO_READ, &src);
	if (!ret)
		ret = i128_check_surface(s, pkt.dst_bo, pkt.dst_offset,
					 pkt.dst_pitch, cpp, pkt.dst_x + pkt.width,
					 pkt.dst_y + pkt.height,
					 I128_SUBMIT_BO_WRITE, &dst);
	if (ret || !s->emit)
		return ret;

	/*
	 * Overlapping copies run backwards: right to left from one past the
	 * last column, bottom to top from the last row (measured)
	 */
	sx = pkt.src_x;
	sy = pkt.src_y;
	dx = pkt.dst_x;
	dy = pkt.dst_y;
	if (src == dst && pkt.src_pitch == pkt.dst_pitch) {
		if (dy > sy || (dy == sy && dx > sx)) {
			if (dy == sy) {
				dir |= I128_DIR_RL;
				sx += pkt.width;
				dx += pkt.width;
			} else {
				dir |= I128_DIR_BT;
				sy += pkt.height - 1;
				dy += pkt.height - 1;
			}
		}
	}

	ret = i128_ring_begin(idev, 15);
	if (ret)
		return ret;
	i128_emit_2d(idev, pkt.format, dst, pkt.dst_pitch, pkt.dst_x, pkt.dst_y,
		     pkt.width, pkt.height,
		     I128_OPC_BITBLT | (I128_ROP_COPY << I128_CMD_ROP_SHIFT) |
		     I128_CMD_CLP_RECT_IN);
	i128_ring_reg(idev, I128_DE_SORG, src);
	i128_ring_reg(idev, I128_DE_SPTCH, pkt.src_pitch);
	i128_ring_reg(idev, I128_XY3, dir);
	i128_ring_reg(idev, I128_XY2, (pkt.width << 16) | pkt.height);
	i128_ring_reg(idev, I128_XY0, (sx << 16) | sy);
	i128_ring_trigger(idev, I128_XY1, (dx << 16) | dy);

	s->dirty |= I128_UPLOAD_CONTEXT | I128_UPLOAD_CLIP;
	return 0;
}

static const u32 i128_pkt_size[] = {
	[I128_PKT_CONTEXT] = sizeof(struct drm_i128_pkt_context) / 4,
	[I128_PKT_TEXTURE] = sizeof(struct drm_i128_pkt_texture) / 4,
	[I128_PKT_CLIP] = sizeof(struct drm_i128_pkt_clip) / 4,
	[I128_PKT_CLEAR] = sizeof(struct drm_i128_pkt_clear) / 4,
	[I128_PKT_BLIT] = sizeof(struct drm_i128_pkt_blit) / 4,
	[I128_PKT_FLIP] = sizeof(struct drm_i128_pkt_flip) / 4,
};

/*
 * Scanout switch inside the display driver's reservation: the address is
 * written once the batch holding the preceding commands retired.  A flip
 * not written yet is replaced (its image never shown), so the display
 * driver is never blocked; the image shown until the display takes the
 * new address stays protected.
 */
static int i128_pkt_flip(struct i128_submit *s, const u32 *data)
{
	struct i128_device *idev = s->idev;
	struct drm_i128_pkt_flip f;
	struct i128_submit_bo *sbo;
	unsigned long flags;
	int ret;

	memcpy(&f, data, sizeof(f));

	if (idev->reserve_owner != s->file_priv || !idev->reserve_bo)
		return I128_REJECT(s, "flip without the scanout reservation");
	if (!f.pitch || f.pitch % 16 || !f.height || f.height > I128_MAX_DIM)
		return I128_REJECT(s, "flip pitch %u height %u", f.pitch, f.height);
	ret = i128_check_bo(s, f.bo, f.offset, (u64)f.pitch * f.height,
			    I128_SUBMIT_BO_READ, &sbo);
	if (ret)
		return ret;
	if (sbo->bo != idev->reserve_bo)
		return I128_REJECT(s, "flip of bo %u, not the reservation", f.bo);
	if (!s->emit)
		return 0;

	ret = i128_ring_kick(idev);
	if (ret)
		return ret;

	i128_flip_busy(idev);
	spin_lock_irqsave(&idev->fence_lock, flags);
	/* A full queue drops its oldest flip, never shown */
	if (idev->flipq_n == I128_FLIP_QUEUE) {
		memmove(idev->flipq, idev->flipq + 1,
			sizeof(idev->flipq[0]) * (I128_FLIP_QUEUE - 1));
		idev->flipq_n--;
	}
	idev->flipq[idev->flipq_n].addr = sbo->offset + f.offset;
	idev->flipq[idev->flipq_n].offset = f.offset;
	idev->flipq[idev->flipq_n].seq = idev->seq_queued;
	idev->flipq_n++;
	idev->flip_size = f.pitch * f.height;
	i128_flip_write(idev);
	spin_unlock_irqrestore(&idev->fence_lock, flags);
	return 0;
}

/*
 * Wait until the display shows another image than the one shown now: a
 * queued flip is written once its batch retired and taken at the next
 * retrace, which stops while the display is off; the wait ends after
 * 100 ms then.
 */
static int i128_flip_wait(struct i128_device *idev)
{
	ktime_t end = ktime_add_ms(ktime_get(), 100);
	u32 shown = idev->flip_shown;
	int ret;

	atomic64_inc(&idev->stats.flip_waits);
	if (idev->flipq_n && !idev->flip_latch) {
		ret = i128_ring_wait(idev, idev->flipq[0].seq);
		if (ret)
			return ret;
	}
	while (i128_flip_busy(idev) && idev->flip_shown == shown &&
	       ktime_before(ktime_get(), end))
		usleep_range(250, 500);
	return 0;
}

static int i128_submit_parse(struct i128_submit *s, const u32 *cmds, u32 ndw)
{
	u32 pos = 0;
	int ret;

	s->ctx_valid = false;
	s->tex_valid = false;
	s->trilinear = false;
	s->dirty = 0;

	while (pos < ndw) {
		u32 hdr = cmds[pos++];
		u32 type = I128_PKT_TYPE(hdr);
		u32 len = I128_PKT_NDW(hdr);
		const u32 *data = cmds + pos;

		if (len > ndw - pos ||
		    (type != I128_PKT_TRIANGLES &&
		     (type >= ARRAY_SIZE(i128_pkt_size) || !i128_pkt_size[type] ||
		      len != i128_pkt_size[type])))
			return I128_REJECT(s, "packet 0x%x at %u", hdr, pos - 1);

		switch (type) {
		case I128_PKT_CONTEXT:
			ret = i128_pkt_context(s, data);
			break;
		case I128_PKT_TEXTURE:
			ret = i128_pkt_texture(s, data);
			break;
		case I128_PKT_CLIP:
			ret = i128_pkt_clip(s, data);
			break;
		case I128_PKT_TRIANGLES:
			ret = i128_pkt_triangles(s, data, len);
			break;
		case I128_PKT_CLEAR:
			ret = i128_pkt_clear(s, data);
			break;
		case I128_PKT_BLIT:
			ret = i128_pkt_blit(s, data);
			break;
		case I128_PKT_FLIP:
			ret = i128_pkt_flip(s, data);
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

static int i128_submit_place(struct i128_submit *s)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	u32 i;
	int ret;

	for (i = 0; i < s->nr_bos; i++) {
		struct i128_bo *bo = s->bos[i].bo;

		i128_bo_placement(bo, I128_GEM_DOMAIN_VRAM);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(&s->idev->drm, "submit: bo %u of %zu bytes not placed: %d\n",
				       i, bo->tbo.base.size, ret);
			return ret;
		}
	}

	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s->nr_bos; i++)
		s->bos[i].offset = i128_bo_vram_offset(s->bos[i].bo);
	return 0;
}

/* ================================================================
 * Submission
 */

static int i128_engine_wait(struct i128_device *idev,
			    struct drm_file *file_priv)
{
	int ret;

	for (;;) {
		ret = wait_event_interruptible(idev->engine_queue,
				!idev->engine_owner ||
				idev->engine_owner == file_priv);
		if (ret)
			return ret;

		mutex_lock(&idev->submit_lock);
		if (!idev->engine_owner || idev->engine_owner == file_priv)
			return 0;
		mutex_unlock(&idev->submit_lock);
	}
}

int i128_submit_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv)
{
	struct i128_device *idev = to_i128_device(dev);
	struct drm_i128_submit *args = data;
	struct drm_i128_submit_bo *ubos = NULL;
	struct i128_submit s = { .idev = idev, .file_priv = file_priv };
	struct dma_fence *fence;
	struct drm_exec exec;
	ktime_t t0, tv;
	u64 seq_start;
	u32 *cmds = NULL;
	u32 i;
	int ret;

	t0 = ktime_get();

	if (args->flags || args->pad || !args->cmds_size ||
	    args->cmds_size % 4 || args->cmds_size > I128_MAX_SUBMIT_SIZE ||
	    args->nr_bos > I128_MAX_SUBMIT_BOS)
		return I128_REJECT(&s, "flags 0x%x, %u bytes, %u bos",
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
		    ubos[i].flags & ~(I128_SUBMIT_BO_READ | I128_SUBMIT_BO_WRITE)) {
			ret = I128_REJECT(&s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s.bos[s.nr_bos].bo = to_i128_bo(gem);
		s.bos[s.nr_bos].flags = ubos[i].flags;
		s.nr_bos++;
		if (to_i128_bo(gem)->domain != I128_GEM_DOMAIN_VRAM) {
			ret = I128_REJECT(&s, "bo %u is a system memory bo", i);
			goto out_put;
		}
	}

	ret = i128_engine_wait(idev, file_priv);
	if (ret)
		goto out_put;

	/* Video memory is only reachable while the X driver drives the card */
	if (idev->dead || !i128_hw_ready(idev)) {
		mutex_unlock(&idev->submit_lock);
		ret = idev->dead ? -EIO : -ENODEV;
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

	/* Validate the whole stream before anything reaches the engine */
	ret = i128_submit_parse(&s, cmds, args->cmds_size / 4);
	if (ret)
		goto out_unlock;

	tv = ktime_get();
	ret = i128_submit_place(&s);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), tv)),
		     &idev->stats.validate_ns);
	if (ret)
		goto out_unlock;

	if (s.flip_wait) {
		ret = i128_flip_wait(idev);
		if (ret)
			goto out_unlock;
	}

	/* With the addresses known the second pass emits the lists; the
	 * window swap applies to the list words written through it
	 */
	idev->swap = i128_aperture_swap(idev);
	seq_start = idev->seq_queued;
	i128_ring_shadow_reset(idev);
	s.emit = true;
	ret = i128_submit_parse(&s, cmds, args->cmds_size / 4);
	if (!ret)
		ret = i128_ring_kick(idev);
	if (ret) {
		idev->wptr = 0;
		idev->pend_n = 0;
	}
	atomic64_add(s.triangles, &idev->stats.triangles);

	/* Batches queued before a failure still reference the buffers */
	if (idev->seq_queued != seq_start) {
		fence = i128_fence_create(idev, idev->seq_queued);
		if (!fence) {
			i128_wait_idle_locked(idev);
		} else {
			/* One fence per object: a listed duplicate has only
			 * one reserved slot, its uses are combined
			 */
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags = 0;
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags |= s.bos[i].flags;
			for (i = 0; i < s.nr_bos; i++) {
				struct i128_bo *bo = s.bos[i].bo;

				if (!bo->submit_flags)
					continue;
				dma_resv_add_fence(bo->tbo.base.resv, fence,
						   (bo->submit_flags & I128_SUBMIT_BO_WRITE) ?
						   DMA_RESV_USAGE_WRITE :
						   DMA_RESV_USAGE_READ);
				bo->submit_flags = 0;
			}
			dma_fence_put(fence);
		}
	}

out_unlock:
	drm_exec_fini(&exec);
	mutex_unlock(&idev->submit_lock);
	atomic64_inc(&idev->stats.submits);
	atomic64_add(args->cmds_size, &idev->stats.cmd_bytes);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)), &idev->stats.submit_ns);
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

int i128_engine_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv)
{
	struct i128_device *idev = to_i128_device(dev);
	struct drm_i128_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	switch (args->op) {
	case I128_ENGINE_ACQUIRE:
		mutex_lock(&idev->submit_lock);
		if (idev->engine_owner && idev->engine_owner != file_priv) {
			ret = -EBUSY;
		} else {
			ret = i128_wait_idle_locked(idev);
			mutex_lock(&idev->access_lock);
			if (!ret && idev->engine_owner != file_priv) {
				idev->engine_owner = file_priv;
				idev->engine_since = ktime_get();
				atomic64_inc(&idev->stats.engine_acquires);
			}
			mutex_unlock(&idev->access_lock);
		}
		mutex_unlock(&idev->submit_lock);
		return ret;
	case I128_ENGINE_RELEASE:
		if (idev->engine_owner != file_priv)
			return -EINVAL;
		i128_engine_release(idev, file_priv);
		return 0;
	default:
		return -EINVAL;
	}
}

void i128_engine_release(struct i128_device *idev, struct drm_file *file_priv)
{
	mutex_lock(&idev->submit_lock);
	mutex_lock(&idev->access_lock);
	if (idev->engine_owner == file_priv) {
		idev->engine_owner = NULL;
		atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), idev->engine_since)),
			     &idev->stats.engine_held_ns);
		i128_start_locked(idev);
	}
	mutex_unlock(&idev->access_lock);
	mutex_unlock(&idev->submit_lock);
	wake_up_all(&idev->engine_queue);
}
