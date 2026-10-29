// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Validated command submission of the CL-GD5465 (Laguna3D) render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * 3D state, texture, palette and primitive packets follow the Cirrus Win95
 * D3D HAL (CLVMD3D.DLL v1.70c), the 2D fill and copy its DirectDraw HAL
 * (CLGDD32.DLL), see docs/cl-gd5465 of the remember project.
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_exec.h>

#include "laguna_drv.h"

#define LG_RENDER_USER_MASK	(LAGUNA_RENDER_BLEND_MASK | LAGUNA_RENDER_ZFUNC_MASK | \
				 LAGUNA_RENDER_ZWRITE_DISABLE | LAGUNA_RENDER_ZALWAYS)
#define LG_RENDER_DEFAULT	LAGUNA_RENDER_ZFUNC_LEQUAL

#define LG_TEX_USER_MASK	(0x7 << LAGUNA_TEX_WIDTH_SHIFT | LAGUNA_TEX_CLAMP_U | \
				 0x7 << LAGUNA_TEX_HEIGHT_SHIFT | LAGUNA_TEX_CLAMP_V | \
				 LAGUNA_TEX_FORMAT_MASK | LAGUNA_TEX_PALETTE_LOAD | \
				 LAGUNA_TEX_BILINEAR)
#define LG_TEX_MAX_CODE		5	/* 512 texels */

/* Header flags seen on triangles in the vendor packets; line and point
 * packets are not accepted until their lengths are hardware verified
 */
#define LG_TRI_FLAGS		0x00ff7000

/* Triangle setup words (lg_setup.c), all 16.16 */
#define LG_TRI_X		0	/* 28 bit long edge x + 0xffff, bit 31 right major */
#define LG_TRI_Y		1	/* first row << 16 */
#define LG_TRI_SLOPE		5
#define LG_TRI_ROWS		6	/* lower << 16 | upper (rows - 1) */
#define LG_TRI_W0		7
#define LG_TRI_WM		8
#define LG_TRI_DW_UP		9
#define LG_TRI_DW_LO		10

/* 2D register writes in display lists, (reg - 0x400) / 4 << 8 | count */
#define LG_DL2D(reg)		(LG_DL_WRITE_400 | (((reg) - 0x400) / 4) << 8 | 1)
#define LG_DL_PAL(reg)		(LG_DL_WRITE_000 | ((reg) / 4) << 8 | 1)
#define LG_DL_4000(reg)		(LG_DL_WRITE_4000 | (((reg) - 0x4000) / 4) << 8 | 1)

struct lg_submit_bo {
	struct lg_bo *bo;
	u32 flags;
	u32 offset;		/* VRAM address once validated */
};

struct lg_submit {
	struct lg_device *ldev;
	struct lg_submit_bo *bos;
	u32 nr_bos;
	bool emit;
	u32 pitch;

	bool ctx_valid;
	bool depth;
	u32 width, height, cpp;
	u32 render;		/* user bits of LG_3D_RENDER */
	bool tex_valid;
	bool tex_dirty;		/* first triangle after a texture change */
	u32 tex_control;	/* pending palette load bit clear */
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define LG_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->ldev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

static int lg_out(struct lg_submit *s, const u32 *dw, u32 n)
{
	return s->emit ? lg_emit(s->ldev, dw, n) : 0;
}

/* ================================================================
 * Buffer validation
 */

static int lg_lookup_bo(struct lg_submit *s, u32 index, u32 offset,
			u64 size, u32 flags, u32 *addr)
{
	struct lg_submit_bo *sbo;

	if (index >= s->nr_bos)
		return LG_REJECT(s, "bo index %u of %u", index, s->nr_bos);

	sbo = &s->bos[index];
	if (!(sbo->flags & flags))
		return LG_REJECT(s, "bo %u flags 0x%x, need 0x%x", index,
				 sbo->flags, flags);
	if ((u64)offset + size > sbo->bo->tbo.base.size)
		return LG_REJECT(s, "bo %u access 0x%x+0x%llx beyond 0x%zx",
				 index, offset, size, sbo->bo->tbo.base.size);

	*addr = sbo->offset + offset;
	return 0;
}

/* A rectangle of bytes x lines at the global pitch inside a buffer object */
static int lg_check_rect(struct lg_submit *s, const char *what, u32 index,
			 u32 offset, u32 bytes, u32 lines, u32 flags,
			 u32 *x, u32 *y)
{
	u32 addr;
	int ret;

	if (!bytes || !lines || bytes > s->pitch)
		return LG_REJECT(s, "%s %ux%u at pitch %u", what, bytes, lines,
				 s->pitch);
	ret = lg_lookup_bo(s, index, offset,
			   (u64)(lines - 1) * s->pitch + bytes, flags, &addr);
	if (ret)
		return ret;
	*x = addr % s->pitch;
	*y = addr / s->pitch;
	if (*x + bytes > s->pitch)
		return LG_REJECT(s, "%s x %u + %u beyond pitch %u", what, *x,
				 bytes, s->pitch);
	return 0;
}

/* ================================================================
 * 3D packets
 */

static u32 lg_depth_code(u32 cpp)
{
	return cpp == 1 ? 1 : cpp == 2 ? 2 : 4;
}

static int lg_emit_render(struct lg_submit *s)
{
	/* Without a depth buffer Z addresses the colour rows: never write */
	u32 z = s->depth ? 0 : LAGUNA_RENDER_ZWRITE_DISABLE | LAGUNA_RENDER_ZALWAYS;
	u32 dw[2] = { LG_DL_WRITE3D(LG_3D_RENDER, 1),
		      s->render | z | lg_depth_code(s->cpp) };

	return lg_out(s, dw, 2);
}

static int lg_pkt_context(struct lg_submit *s, const u32 *data)
{
	struct drm_laguna_pkt_context ctx;
	u32 cx, cy, zx = 0, zy, dw[12];
	int ret;

	memcpy(&ctx, data, sizeof(ctx));

	if (ctx.pad || (ctx.cpp != 1 && ctx.cpp != 2 && ctx.cpp != 4) ||
	    !ctx.width || ctx.width > LG_MAX_COORD ||
	    !ctx.height || ctx.height > LG_MAX_COORD)
		return LG_REJECT(s, "context %ux%u cpp %u", ctx.width,
				 ctx.height, ctx.cpp);

	/* Whole rows of the pitch: triangles are bounded by the pitch */
	ret = lg_check_rect(s, "color", ctx.color_bo, ctx.color_offset,
			    s->pitch, ctx.height, LAGUNA_SUBMIT_BO_WRITE,
			    &cx, &cy);
	if (ret)
		return ret;
	zy = cy;
	if (ctx.depth_bo != LAGUNA_NO_BO) {
		ret = lg_check_rect(s, "depth", ctx.depth_bo, ctx.depth_offset,
				    s->pitch, ctx.height,
				    LAGUNA_SUBMIT_BO_WRITE, &zx, &zy);
		if (ret)
			return ret;
	}
	/* Render target and depth start at x = 0 on 32 line boundaries,
	 * the depth x offset is not programmable
	 */
	if (cx || zx || cy % 32 || zy % 32 || cy > 0xffff || zy > 0xffff ||
	    ctx.width * max(ctx.cpp, 2u) > s->pitch)
		return LG_REJECT(s, "context color %u,%u depth %u,%u", cx, cy,
				 zx, zy);

	s->ctx_valid = true;
	s->depth = ctx.depth_bo != LAGUNA_NO_BO;
	s->width = ctx.width;
	s->height = ctx.height;
	s->cpp = ctx.cpp;
	s->render = LG_RENDER_DEFAULT;
	s->tex_valid = false;
	s->tex_dirty = false;
	s->tex_control = 0;

	dw[0] = LG_DL_WRITE3D(0x4100, 1);
	dw[1] = 0;
	dw[2] = LG_DL_WRITE3D(LG_3D_RT_X, 2);
	dw[3] = 0;
	dw[4] = (zy << 16) | cy;
	dw[5] = LG_DL_WRITE3D(LG_3D_CLIP_X, 3);
	dw[6] = 0x80000000 | ((ctx.width - 1) << 16);
	dw[7] = 0x80000000 | ((ctx.height - 1) << 16);
	dw[8] = 0;
	dw[9] = LG_DL_WRITE3D(0x401c, 1);
	dw[10] = 0x10000;
	ret = lg_out(s, dw, 11);
	if (!ret)
		ret = lg_emit_render(s);
	return ret;
}

static bool lg_state_reg_ok(u32 reg)
{
	return reg == LAGUNA_REG_RENDER || reg == LAGUNA_REG_COLORKEY_LOW ||
	       reg == LAGUNA_REG_COLORKEY_HIGH || reg == LAGUNA_REG_FOG_COLOR ||
	       (reg >= LAGUNA_REG_DITHER && reg < LAGUNA_REG_DITHER + 32 &&
		!(reg & 3));
}

static int lg_pkt_state(struct lg_submit *s, const u32 *data, u32 ndw)
{
	u32 i;
	int ret;

	if (!s->ctx_valid || !ndw || ndw % 2)
		return LG_REJECT(s, "state packet of %u dwords", ndw);

	for (i = 0; i < ndw; i += 2) {
		u32 reg = data[i], val = data[i + 1];

		if (!lg_state_reg_ok(reg))
			return LG_REJECT(s, "state register 0x%x", reg);
		if (reg == LAGUNA_REG_RENDER) {
			if (val & ~LG_RENDER_USER_MASK)
				return LG_REJECT(s, "render 0x%x", val);
			s->render = val;
			ret = lg_emit_render(s);
		} else {
			u32 dw[2] = { LG_DL_WRITE3D(reg, 1), val };

			ret = lg_out(s, dw, 2);
		}
		if (ret)
			return ret;
	}
	return 0;
}

static u32 lg_texel_bits(u32 control)
{
	switch (control & LAGUNA_TEX_FORMAT_MASK) {
	case LAGUNA_TEX_FORMAT_PAL4:
		return 4;
	case LAGUNA_TEX_FORMAT_PAL8:
	case LAGUNA_TEX_FORMAT_RGB332:
		return 8;
	case LAGUNA_TEX_FORMAT_RGB565:
	case LAGUNA_TEX_FORMAT_ARGB1555:
	case LAGUNA_TEX_FORMAT_ARGB4444:
		return 16;
	case LAGUNA_TEX_FORMAT_ARGB8888:
		return 32;
	default:
		return 0;
	}
}

static int lg_pkt_texture(struct lg_submit *s, const u32 *data)
{
	struct drm_laguna_pkt_texture pkt;
	u32 wcode, hcode, bits, bytes, x, y, dw[11];
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (!s->ctx_valid)
		return LG_REJECT(s, "texture without context");
	wcode = (pkt.control >> LAGUNA_TEX_WIDTH_SHIFT) & 0x7;
	hcode = (pkt.control >> LAGUNA_TEX_HEIGHT_SHIFT) & 0x7;
	bits = lg_texel_bits(pkt.control);
	if (pkt.pad || (pkt.control & ~LG_TEX_USER_MASK) || !bits ||
	    wcode > LG_TEX_MAX_CODE || hcode > LG_TEX_MAX_CODE)
		return LG_REJECT(s, "texture control 0x%x", pkt.control);

	bytes = DIV_ROUND_UP((16 << wcode) * bits, 8);
	ret = lg_check_rect(s, "texture", pkt.bo, pkt.offset, bytes,
			    16 << hcode, LAGUNA_SUBMIT_BO_READ, &x, &y);
	if (ret)
		return ret;
	if (x % 32 || y % 16 || x > 0x1fe0 || y > LG_MAX_TEX_LINE)
		return LG_REJECT(s, "texture at %u,%u", x, y);

	s->tex_valid = true;
	s->tex_dirty = true;
	s->tex_control = pkt.control & LAGUNA_TEX_PALETTE_LOAD;

	/* Level switch of the HAL (CLVMD3D 0xb00bad17): tiled texture */
	dw[0] = LG_DL_TEX_INVALIDATE;
	dw[1] = LG_DL_WRITE3D(LG_3D_TEX_CONTROL, 2);
	dw[2] = pkt.control | LG_TEX_ENABLE;
	dw[3] = ((y >> 4) << 20) | x;
	dw[4] = LG_DL_WRITE3D(LG_3D_RT_X, 1);
	dw[5] = 0;
	dw[6] = LG_DL_4000(LG_3D_TEX_LINEAR);
	dw[7] = 0;
	if (s->tex_control)
		s->tex_control = pkt.control | LG_TEX_ENABLE;
	return lg_out(s, dw, 8);
}

/* 0x9C texture palette load (CLVMD3D 0xb00b2ba1..2c4d) */
static int lg_pkt_palette(struct lg_submit *s, const u32 *data, u32 ndw)
{
	struct lg_device *ldev = s->ldev;
	u32 first, n, i, pal, dw[4];
	int ret;

	if (!ndw)
		return LG_REJECT(s, "empty palette packet");
	first = data[0];
	n = ndw - 1;
	if (first > 255 || n > 256 - first)
		return LG_REJECT(s, "palette %u + %u", first, n);
	if (!s->emit)
		return 0;

	/* The X driver keeps its cursor colour select bit in there */
	pal = LG_READ(LG_PAL_STATE);
	dw[0] = LG_DL_WAIT | LG_ES_BUSY;
	dw[1] = LG_DL_PAL(LG_PAL_STATE);
	dw[2] = pal & ~LG_PAL_STATE_SELECT;
	ret = lg_out(s, dw, 3);
	for (i = 0; !ret && i < n; i++) {
		dw[0] = LG_DL_PAL(LG_TEX_PALETTE);
		dw[1] = ((first + i) << 24) | (data[1 + i] & 0xffffff);
		ret = lg_out(s, dw, 2);
	}
	if (ret)
		return ret;
	dw[0] = LG_DL_PAL(LG_PAL_STATE);
	dw[1] = pal;
	return lg_out(s, dw, 2);
}

/* Setup words per header, as composed by the HAL (CLVMD3D 0xb00bbab0) */
static int lg_prim_words(struct lg_submit *s, u32 hdr)
{
	u32 alpha = !!(hdr & LAGUNA_PRIM_ALPHA);
	u32 spec = (hdr & LAGUNA_PRIM_SPECULAR) ? 9 + alpha : 0;
	u32 z = !!(hdr & LAGUNA_PRIM_Z), g = !!(hdr & LAGUNA_PRIM_GOURAUD);

	switch (hdr & LAGUNA_PRIM_OPCODE_MASK) {
	case LAGUNA_PRIM_TRIANGLE:
		if (hdr & ~(LAGUNA_PRIM_OPCODE_MASK | LG_TRI_FLAGS |
			    LAGUNA_PRIM_COUNT_MASK))
			return -1;
		if ((hdr & LAGUNA_PRIM_PERSPECTIVE) && !(hdr & LAGUNA_PRIM_TEXTURE))
			return -1;
		return 11 + 6 * g + 3 * z + 3 * alpha + spec +
			((hdr & LAGUNA_PRIM_TEXTURE) ?
			 ((hdr & LAGUNA_PRIM_PERSPECTIVE) ? 12 : 6) : 0);
	default:
		return -1;
	}
}

/* Pixels [*lo, *hi] of a row: long edge x word and span width, 16.16 */
static void lg_tri_span(s64 x, s64 width, bool right, s64 *lo, s64 *hi)
{
	s64 first = x >> 16, n = max_t(s64, width >> 16, 1);

	if (right) {
		*lo = first - n + 1;
		*hi = first;
	} else {
		*lo = first;
		*hi = first + n - 1;
	}
}

/*
 * The engine's clip minimum is not known, so every row and pixel a triangle
 * covers must lie inside the render target: rows below its height, x inside
 * the pitch of the colour and depth rows.  Edges and widths are linear per
 * part, their extremes are at the first and last row.
 */
static int lg_check_tri(struct lg_submit *s, const u32 *w)
{
	const s64 xs = (s32)(w[LG_TRI_X] << 4) >> 4;
	const s64 slope = (s32)w[LG_TRI_SLOPE];
	const s32 ys = (s32)w[LG_TRI_Y] >> 16;
	const u32 upper = w[LG_TRI_ROWS] & 0xffff, lower = w[LG_TRI_ROWS] >> 16;
	const bool right = w[LG_TRI_X] & 0x80000000;
	const s64 maxx = s->pitch / max(s->cpp, 2u) - 1;
	s64 r[4], wd[4], lo, hi;
	int i, n = 2;

	if ((w[LG_TRI_Y] & 0xffff) || ys < 0 ||
	    (u64)ys + upper + 1 + lower > s->height)
		return LG_REJECT(s, "triangle rows %d + %u + %u of %u", ys,
				 upper + 1, lower, s->height);

	r[0] = 0;
	wd[0] = (s32)w[LG_TRI_W0];
	r[1] = upper;
	wd[1] = wd[0] + (s64)upper * (s32)w[LG_TRI_DW_UP];
	if (lower) {
		r[2] = upper + 1;
		wd[2] = (s32)w[LG_TRI_WM];
		r[3] = upper + lower;
		wd[3] = wd[2] + (s64)(lower - 1) * (s32)w[LG_TRI_DW_LO];
		n = 4;
	}
	for (i = 0; i < n; i++) {
		/* Rounding leaves spans that end in a vertex slightly negative */
		if (wd[i] < -0x10000)
			return LG_REJECT(s, "triangle width 0x%llx", wd[i]);
		lg_tri_span(xs + r[i] * slope, wd[i], right, &lo, &hi);
		if (lo < 0 || hi > maxx)
			return LG_REJECT(s, "triangle row %lld pixels %lld..%lld",
					 r[i], lo, hi);
	}
	return 0;
}

static int lg_pkt_prim(struct lg_submit *s, u32 *data, u32 ndw)
{
	u32 pos = 0;
	int ret;

	if (!s->ctx_valid)
		return LG_REJECT(s, "primitives without context");

	while (pos < ndw) {
		u32 hdr = data[pos], op = hdr & LAGUNA_PRIM_OPCODE_MASK;
		int n = lg_prim_words(s, hdr);

		if (n < 0 || n != (hdr & LAGUNA_PRIM_COUNT_MASK) ||
		    n > ndw - pos - 1)
			return LG_REJECT(s, "primitive 0x%08x at %u of %u", hdr,
					 pos, ndw);
		if ((hdr & LAGUNA_PRIM_TEXTURE) && !s->tex_valid)
			return LG_REJECT(s, "textured primitive without texture");
		if ((hdr & LAGUNA_PRIM_Z) && !s->depth)
			return LG_REJECT(s, "depth primitive without depth buffer");
		ret = lg_check_tri(s, &data[pos + 1]);
		if (ret)
			return ret;

		if (s->emit) {
			if (op == LAGUNA_PRIM_TRIANGLE && s->tex_dirty) {
				u32 w[2] = { LG_DL_WAIT | LG_ES_TEX_BUSY,
					     LG_DL_WAIT | LG_ES_TEX_BUSY };

				ret = lg_out(s, w, 2);
				if (ret)
					return ret;
				data[pos] |= LG_PRIM_TEX_INVALIDATE;
				s->tex_dirty = false;
			}
			ret = lg_out(s, &data[pos], n + 1);
			if (ret)
				return ret;
			data[pos] &= ~LG_PRIM_TEX_INVALIDATE;
			/* The palette load bit is one shot (CLVMD3D 0xb00b234a) */
			if (s->tex_control) {
				u32 w[2] = { LG_DL_WRITE3D(LG_3D_TEX_CONTROL, 1),
					     s->tex_control & ~LAGUNA_TEX_PALETTE_LOAD };

				ret = lg_out(s, w, 2);
				if (ret)
					return ret;
				s->tex_control = 0;
			}
		}
		pos += n + 1;
	}
	return 0;
}

/* ================================================================
 * 2D packets: byte addressed fill and copy of the DirectDraw HAL
 */

static int lg_2d_begin(struct lg_submit *s, u32 dbd)
{
	u32 dw[5] = { LG_DL_WAIT | LG_ES_BUSY,
		      LG_DL2D(LG_BITMASK), 0xffffffff,
		      LG_DL2D(LG_DRAWDEF), dbd };

	return lg_out(s, dw, 5);
}

static int lg_2d_end(struct lg_submit *s)
{
	u32 dw = LG_DL_WAIT | 0x3e0;

	return lg_out(s, &dw, 1);
}

static int lg_pkt_fill(struct lg_submit *s, const u32 *data)
{
	struct drm_laguna_pkt_fill pkt;
	u32 x, y, dw[6];
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (pkt.pad)
		return LG_REJECT(s, "fill pad");
	ret = lg_check_rect(s, "fill", pkt.bo, pkt.offset, pkt.width,
			    pkt.height, LAGUNA_SUBMIT_BO_WRITE, &x, &y);
	if (ret || !s->emit)
		return ret;

	ret = lg_2d_begin(s, LG_DBD_FILL);
	if (ret)
		return ret;
	dw[0] = LG_DL2D(LG_BGCOLOR);
	dw[1] = pkt.color;
	dw[2] = LG_DL2D(LG_OP0_MRDRAM);
	dw[3] = (y << 16) | x;
	dw[4] = LG_DL2D(LG_MBLTEXT_EX);
	dw[5] = (pkt.height << 16) | pkt.width;
	ret = lg_out(s, dw, 6);
	return ret ? ret : lg_2d_end(s);
}

static int lg_copy(struct lg_submit *s, u32 sx, u32 sy, u32 dx, u32 dy,
		   u32 w, u32 h)
{
	u32 dw[6] = { LG_DL2D(LG_OP1_MRDRAM), (sy << 16) | sx,
		      LG_DL2D(LG_OP0_MRDRAM), (dy << 16) | dx,
		      LG_DL2D(LG_MBLTEXT_EX), (h << 16) | w };

	return lg_out(s, dw, 6);
}

static int lg_pkt_blit(struct lg_submit *s, const u32 *data)
{
	struct drm_laguna_pkt_blit pkt;
	u32 sx, sy, dx, dy, dbd = LG_DBD_COPY;
	bool overlap;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	ret = lg_check_rect(s, "blit source", pkt.src_bo, pkt.src_offset,
			    pkt.width, pkt.height, LAGUNA_SUBMIT_BO_READ,
			    &sx, &sy);
	if (ret)
		return ret;
	ret = lg_check_rect(s, "blit destination", pkt.dst_bo, pkt.dst_offset,
			    pkt.width, pkt.height, LAGUNA_SUBMIT_BO_WRITE,
			    &dx, &dy);
	if (ret || !s->emit)
		return ret;

	overlap = dx < sx + pkt.width && sx < dx + pkt.width &&
		  dy < sy + pkt.height && sy < dy + pkt.height;

	/* Moving down: bottom to top (DD 0xb00b65c8) */
	if (overlap && dy > sy) {
		dbd |= LG_DBD_BLITUP;
		sy += pkt.height - 1;
		dy += pkt.height - 1;
	}
	ret = lg_2d_begin(s, dbd);
	if (ret)
		return ret;

	/* No right to left mode: moving right in stripes of the move
	 * distance from the right (DD 0xb00b65fa), also across rows as the
	 * engine may walk tile columns
	 */
	if (overlap && dx > sx) {
		u32 step = dx - sx, end = pkt.width;

		while (!ret && end) {
			u32 cw = min(step, end);

			end -= cw;
			ret = lg_copy(s, sx + end, sy, dx + end, dy, cw,
				      pkt.height);
		}
	} else {
		ret = lg_copy(s, sx, sy, dx, dy, pkt.width, pkt.height);
	}
	return ret ? ret : lg_2d_end(s);
}

/* ================================================================
 * Stream parsing
 */

static const u32 lg_pkt_size[] = {
	[LAGUNA_PKT_CONTEXT] = sizeof(struct drm_laguna_pkt_context) / 4,
	[LAGUNA_PKT_TEXTURE] = sizeof(struct drm_laguna_pkt_texture) / 4,
	[LAGUNA_PKT_FILL] = sizeof(struct drm_laguna_pkt_fill) / 4,
	[LAGUNA_PKT_BLIT] = sizeof(struct drm_laguna_pkt_blit) / 4,
};

static int lg_submit_parse(struct lg_submit *s, u32 *cmds, u32 ndw)
{
	u32 pos = 0;
	int ret;

	s->ctx_valid = false;
	s->tex_valid = false;
	s->tex_dirty = false;
	s->tex_control = 0;

	while (pos < ndw) {
		u32 hdr = cmds[pos++];
		u32 type = LAGUNA_PKT_TYPE(hdr);
		u32 len = LAGUNA_PKT_NDW(hdr);
		u32 *data = &cmds[pos];

		if (len > ndw - pos)
			return LG_REJECT(s, "packet 0x%x at %u overruns %u dwords",
					 hdr, pos - 1, ndw);
		if (type < ARRAY_SIZE(lg_pkt_size) && lg_pkt_size[type] &&
		    len != lg_pkt_size[type])
			return LG_REJECT(s, "packet 0x%x at %u", hdr, pos - 1);

		switch (type) {
		case LAGUNA_PKT_CONTEXT:
			ret = lg_pkt_context(s, data);
			break;
		case LAGUNA_PKT_STATE:
			ret = lg_pkt_state(s, data, len);
			break;
		case LAGUNA_PKT_TEXTURE:
			ret = lg_pkt_texture(s, data);
			break;
		case LAGUNA_PKT_PALETTE:
			ret = lg_pkt_palette(s, data, len);
			break;
		case LAGUNA_PKT_PRIM:
			ret = lg_pkt_prim(s, data, len);
			break;
		case LAGUNA_PKT_FILL:
			ret = lg_pkt_fill(s, data);
			break;
		case LAGUNA_PKT_BLIT:
			ret = lg_pkt_blit(s, data);
			break;
		default:
			ret = LG_REJECT(s, "packet type %u at %u", type, pos - 1);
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

static int lg_engine_wait(struct lg_device *ldev, struct drm_file *file_priv)
{
	int ret;

	for (;;) {
		/* The owner programs the engine by MMIO meanwhile */
		if (ldev->engine_owner == file_priv)
			return -EBUSY;
		ret = wait_event_interruptible(ldev->engine_queue,
				!ldev->engine_owner);
		if (ret)
			return ret;

		mutex_lock(&ldev->submit_lock);
		if (!ldev->engine_owner)
			return 0;
		mutex_unlock(&ldev->submit_lock);
	}
}

int lg_submit_ioctl(struct drm_device *dev, void *data,
		    struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct lg_device *ldev = to_lg_device(dev);
	struct drm_laguna_submit *args = data;
	struct drm_laguna_submit_bo *ubos = NULL;
	struct lg_submit s = { .ldev = ldev };
	struct dma_fence *fence;
	struct drm_exec exec;
	u64 seq_start;
	u32 *cmds = NULL;
	u32 i;
	int ret;

	if (args->flags || args->pad || !args->cmds_size ||
	    args->cmds_size % 4 || args->cmds_size > LG_MAX_SUBMIT_SIZE ||
	    args->nr_bos > LG_MAX_SUBMIT_BOS)
		return LG_REJECT(&s, "flags 0x%x, %u bytes, %u bos", args->flags,
				 args->cmds_size, args->nr_bos);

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
		    ubos[i].flags & ~(LAGUNA_SUBMIT_BO_READ | LAGUNA_SUBMIT_BO_WRITE)) {
			ret = LG_REJECT(&s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s.bos[s.nr_bos].bo = to_lg_bo(gem);
		s.bos[s.nr_bos].flags = ubos[i].flags;
		s.nr_bos++;
		if (to_lg_bo(gem)->domain != LAGUNA_GEM_DOMAIN_VRAM) {
			ret = LG_REJECT(&s, "bo %u is a system memory bo", i);
			goto out_put;
		}
	}

	ret = lg_engine_wait(ldev, file_priv);
	if (ret)
		goto out_put;

	/* Surfaces are laid out at the pitch of the current display mode */
	s.pitch = lg_pitch(ldev);
	if (!s.pitch || s.pitch > LG_MAX_PITCH) {
		ret = LG_REJECT(&s, "pitch %u: no tiled mode for 3D", s.pitch);
		goto out_unlock_engine;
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

	for (i = 0; i < s.nr_bos; i++) {
		struct lg_bo *bo = s.bos[i].bo;

		lg_bo_placement(bo, LAGUNA_GEM_DOMAIN_VRAM);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(dev, "submit: bo %u of %zu bytes not placed: %d\n",
				       i, bo->tbo.base.size, ret);
			goto out_unlock;
		}
	}

	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s.nr_bos; i++)
		s.bos[i].offset = lg_bo_vram_offset(s.bos[i].bo);

	/* Validate the whole stream before anything reaches the engine */
	ret = lg_submit_parse(&s, cmds, args->cmds_size / 4);
	if (ret)
		goto out_unlock;

	seq_start = ldev->seq_queued;
	s.emit = true;
	ret = lg_submit_parse(&s, cmds, args->cmds_size / 4);
	if (!ret)
		ret = lg_kick(ldev);
	if (ret)
		ldev->tail = 0;

	/* Batches queued before a failure still reference the buffers */
	if (ldev->seq_queued != seq_start) {
		fence = lg_fence_create(ldev, ldev->seq_queued);
		if (!fence) {
			lg_wait_idle_locked(ldev);
		} else {
			/* One fence per object: a listed duplicate has only
			 * one reserved slot, its uses are combined
			 */
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags = 0;
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags |= s.bos[i].flags;
			for (i = 0; i < s.nr_bos; i++) {
				struct lg_bo *bo = s.bos[i].bo;

				if (!bo->submit_flags)
					continue;
				dma_resv_add_fence(bo->tbo.base.resv, fence,
						   (bo->submit_flags & LAGUNA_SUBMIT_BO_WRITE) ?
						   DMA_RESV_USAGE_WRITE :
						   DMA_RESV_USAGE_READ);
				bo->submit_flags = 0;
			}
			dma_fence_put(fence);
		}
	}

out_unlock:
	drm_exec_fini(&exec);
out_unlock_engine:
	mutex_unlock(&ldev->submit_lock);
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
 * MMIO engine ownership of the display driver
 */

int lg_engine_ioctl(struct drm_device *dev, void *data,
		    struct drm_file *file_priv)
{
	struct lg_device *ldev = to_lg_device(dev);
	struct drm_laguna_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	switch (args->op) {
	case LAGUNA_ENGINE_ACQUIRE:
		mutex_lock(&ldev->submit_lock);
		if (ldev->engine_owner && ldev->engine_owner != file_priv) {
			ret = -EBUSY;
		} else {
			/* A lockup was reset, the engine is idle either way */
			if (!lg_kick(ldev))
				lg_wait_idle_locked(ldev);
			ldev->engine_owner = file_priv;
		}
		mutex_unlock(&ldev->submit_lock);
		return ret;
	case LAGUNA_ENGINE_RELEASE:
		if (ldev->engine_owner != file_priv)
			return -EINVAL;
		lg_engine_release(ldev, file_priv);
		return 0;
	default:
		return -EINVAL;
	}
}

void lg_engine_release(struct lg_device *ldev, struct drm_file *file_priv)
{
	mutex_lock(&ldev->submit_lock);
	if (ldev->engine_owner == file_priv) {
		ldev->engine_owner = NULL;
		/* The X driver may have set a mode or reset the chip */
		lg_engine_setup(ldev);
		ldev->pio_render = 0;
	}
	mutex_unlock(&ldev->submit_lock);
	wake_up_all(&ldev->engine_queue);
}
