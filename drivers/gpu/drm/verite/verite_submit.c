// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Command submission of the Rendition Verite driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Packets are validated in a first pass with the buffers locked, the
 * buffers placed, and translated into the microcode command stream in a
 * second pass.  All addresses, strides and formats reaching the pixel
 * engine are built by the kernel; drawing runs with the scissor inside its
 * target, the depth buffer is only accessed when the context has one, and
 * microcode commands that leave the module, touch the display or wait for
 * synchronisation tokens are never emitted.
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_exec.h>

#include "verite_drv.h"

#define VERITE_UPLOAD_CONTEXT	0x1
#define VERITE_UPLOAD_TEXTURE	0x2
#define VERITE_UPLOAD_SCISSOR	0x4
#define VERITE_TEX_MAX_LOG2	11

struct verite_submit_bo {
	struct verite_bo *bo;
	u32 flags;
	u32 offset;		/* VRAM offset once validated */
};

struct verite_submit {
	struct verite_device *vdev;
	struct drm_file *file_priv;
	struct verite_submit_bo *bos;
	u32 nr_bos;
	bool emit;

	/* render target and pixel state of the last context packet */
	bool ctx_valid;
	u32 color_addr, color_format, dst_stride;
	u32 depth_addr, z_stride;
	u32 width, height;
	u32 dst_mode, pmask, fog_color, alpha_thres, fg_color;
	u32 scissor_x, scissor_y;

	bool tex_valid;
	u32 tex_addr, src_stride, src_mode, src_mask, uscale, vscale;
	u32 palette[8];

	u32 dirty;
	u64 triangles;

	/* microcode words of the second pass */
	u32 *out;
	u32 nout, out_size;
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define VERITE_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->vdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

/* ================================================================
 * Pixel engine encodings
 */

/*
 * Stride codes (spec table 4.3a): the pitch is the sum of the shifts of
 * both 3 bit codes.  Returns code0 | code1 << 4, or -1.
 */
static const u8 verite_stride0[8][2] = {
	{ 0, 0 }, { 8, 0 }, { 9, 0 }, { 10, 0 }, { 2, 0 }, { 8, 9 }, { 9, 6 }, { 10, 7 },
};
static const u8 verite_stride1[8] = { 0, 4, 5, 6, 7, 10, 11, 12 };

static int verite_stride_code(u32 pitch)
{
	int c0, c1;

	for (c0 = 0; c0 < 8; c0++)
		for (c1 = 0; c1 < 8; c1++) {
			u32 p = 0;

			if (verite_stride0[c0][0])
				p += 1u << verite_stride0[c0][0];
			if (verite_stride0[c0][1])
				p += 1u << verite_stride0[c0][1];
			if (verite_stride1[c1])
				p += 1u << verite_stride1[c1];
			if (p == pitch)
				return c0 | c1 << 4;
		}
	return -1;
}

static u32 verite_fmt_bits(u32 fmt)
{
	switch (fmt) {
	case VERITE_FMT_RGB332:
	case VERITE_FMT_I8:
	case VERITE_FMT_A8:
		return 8;
	case VERITE_FMT_RGB565:
	case VERITE_FMT_ARGB4444:
	case VERITE_FMT_ARGB1555:
		return 16;
	case VERITE_FMT_PAL4_565:
	case VERITE_FMT_PAL4_4444:
	case VERITE_FMT_PAL4_1555:
		return 4;
	case VERITE_FMT_ARGB8888:
	case VERITE_FMT_YCRCB422:
		return 32;
	default:
		return 0;
	}
}

static bool verite_target_fmt(u32 fmt)
{
	return fmt == VERITE_FMT_RGB332 || fmt == VERITE_FMT_RGB565 ||
	       fmt == VERITE_FMT_ARGB4444 || fmt == VERITE_FMT_ARGB1555 ||
	       fmt == VERITE_FMT_ARGB8888;
}

/* Vertex words of a microcode format 1 ... 24 */
static u32 verite_vtx_words(u32 fmt)
{
	static const u8 attr[6] = { 0, 3, 4, 1, 4, 5 };
	static const u8 geom[4] = { 2, 3, 5, 6 };

	return attr[VERITE_VTX_ATTR(fmt)] + geom[VERITE_VTX_GEOM(fmt)];
}

/* ================================================================
 * Output
 */

static int verite_out_reserve(struct verite_submit *s, u32 n)
{
	u32 *p;
	u32 size;

	if (s->nout + n <= s->out_size)
		return 0;
	size = max(s->out_size * 2, s->nout + n + 256);
	p = kvrealloc(s->out, size * sizeof(u32), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	s->out = p;
	s->out_size = size;
	return 0;
}

static void verite_out(struct verite_submit *s, u32 w)
{
	s->out[s->nout++] = w;
}

static void verite_spr(struct verite_submit *s, u32 reg, u32 val)
{
	verite_out(s, VUC_STATE(VUC_GRP_SPR, 0, reg));
	verite_out(s, val);
}

static u32 verite_stride_reg(struct verite_submit *s)
{
	return s->src_stride | s->dst_stride << 8 | s->z_stride << 16;
}

static int verite_emit_state(struct verite_submit *s)
{
	int i, ret;

	ret = verite_out_reserve(s, 64);
	if (ret)
		return ret;

	if (s->dirty & VERITE_UPLOAD_CONTEXT) {
		verite_spr(s, VPE_DSTBASE, s->color_addr);
		verite_spr(s, VPE_DSTFMT, s->color_format);
		verite_spr(s, VPE_ZBASE, s->depth_addr);
		verite_spr(s, VPE_DSTMODE, s->dst_mode);
		verite_spr(s, VPE_PMASK, s->pmask);
		verite_spr(s, VPE_FOGCOLOR, s->fog_color);
		verite_spr(s, VPE_ALPHATHRES, s->alpha_thres);
		verite_spr(s, VPE_FGCOLOR, s->fg_color);
	}
	if (s->dirty & (VERITE_UPLOAD_CONTEXT | VERITE_UPLOAD_TEXTURE)) {
		verite_spr(s, VPE_STRIDE, verite_stride_reg(s));
		if (s->tex_valid) {
			verite_spr(s, VPE_SRCBASE, s->tex_addr);
			verite_spr(s, VPE_SRCMASK, s->src_mask);
			verite_spr(s, VPE_SRCMODE, s->src_mode);
			for (i = 0; i < 8; i++)
				verite_spr(s, VPE_TEX4PAL(i), s->palette[i]);
			verite_out(s, VUC_STATE(VUC_GRP_USCALE, 0, 0));
			verite_out(s, s->uscale);
			verite_out(s, VUC_STATE(VUC_GRP_USCALE, 0, 1));
			verite_out(s, s->vscale);
			verite_out(s, VUC_STATE(VUC_GRP_UOFFSET, 0, 0));
			verite_out(s, 0);
			verite_out(s, VUC_STATE(VUC_GRP_UOFFSET, 0, 1));
			verite_out(s, 0);
		} else {
			/* no texture: the source is the colour, reads at the target */
			verite_spr(s, VPE_SRCBASE, s->color_addr);
			verite_spr(s, VPE_SRCMASK, 0);
			verite_spr(s, VPE_SRCMODE, 0);
		}
	}
	if (s->dirty & (VERITE_UPLOAD_CONTEXT | VERITE_UPLOAD_SCISSOR)) {
		verite_spr(s, VPE_SCISSORX, s->scissor_x);
		verite_spr(s, VPE_SCISSORY, s->scissor_y);
	}
	s->dirty = 0;
	return 0;
}

/* ================================================================
 * Packet validation
 */

static int verite_check_bo(struct verite_submit *s, u32 index, u32 offset,
			   u64 size, u32 flags, struct verite_submit_bo **psbo)
{
	struct verite_submit_bo *sbo;

	if (index >= s->nr_bos)
		return VERITE_REJECT(s, "bo index %u of %u", index, s->nr_bos);

	sbo = &s->bos[index];
	if ((sbo->flags & flags) != flags)
		return VERITE_REJECT(s, "bo %u flags 0x%x, need 0x%x", index,
				     sbo->flags, flags);
	if ((u64)offset + size > sbo->bo->tbo.base.size)
		return VERITE_REJECT(s, "bo %u access 0x%x+0x%llx beyond 0x%zx",
				     index, offset, size, sbo->bo->tbo.base.size);
	*psbo = sbo;
	return 0;
}

/* A surface of height rows with an encodable pitch inside a buffer */
static int verite_check_surface(struct verite_submit *s, u32 index, u32 offset,
				u32 pitch, u32 row_bytes, u32 height, u32 flags,
				u32 *addr, u32 *code)
{
	struct verite_submit_bo *sbo;
	int c, ret;

	c = verite_stride_code(pitch);
	if (c < 0 || pitch < row_bytes || offset % 4)
		return VERITE_REJECT(s, "surface pitch %u for %u bytes, offset 0x%x",
				     pitch, row_bytes, offset);

	ret = verite_check_bo(s, index, offset, (u64)pitch * (height - 1) + row_bytes,
			      flags, &sbo);
	if (ret)
		return ret;

	*addr = sbo->offset + offset;
	*code = c;
	return 0;
}

static int verite_pkt_context(struct verite_submit *s, const u32 *data)
{
	struct drm_verite_pkt_context ctx;
	u32 bits;
	int ret;

	memcpy(&ctx, data, sizeof(ctx));

	if (!verite_target_fmt(ctx.color_format) ||
	    !ctx.width || ctx.width > VERITE_MAX_DIM ||
	    !ctx.height || ctx.height > VERITE_MAX_DIM)
		return VERITE_REJECT(s, "context format %u %ux%u",
				     ctx.color_format, ctx.width, ctx.height);
	bits = verite_fmt_bits(ctx.color_format);

	ret = verite_check_surface(s, ctx.color_bo, ctx.color_offset, ctx.color_pitch,
				   ctx.width * bits / 8, ctx.height,
				   VERITE_SUBMIT_BO_READ | VERITE_SUBMIT_BO_WRITE,
				   &s->color_addr, &s->dst_stride);
	if (ret)
		return ret;

	s->dst_mode = ctx.dst_mode & VPE_DSTMODE_USER;
	if (ctx.depth_bo != VERITE_NO_BO) {
		ret = verite_check_surface(s, ctx.depth_bo, ctx.depth_offset,
					   ctx.depth_pitch, ctx.width * 2, ctx.height,
					   VERITE_SUBMIT_BO_READ | VERITE_SUBMIT_BO_WRITE,
					   &s->depth_addr, &s->z_stride);
		if (ret)
			return ret;
	} else {
		/* no Z read or write: ZBufMode 0 (replace, no read), no write */
		s->dst_mode &= ~(VPE_DSTMODE_ZBUFMODE | VPE_DSTMODE_ZBUFWR);
		s->depth_addr = s->color_addr;
		s->z_stride = s->dst_stride;
	}

	s->color_format = ctx.color_format;
	s->width = ctx.width;
	s->height = ctx.height;
	s->pmask = ctx.pmask;
	s->fog_color = ctx.fog_color & 0x00ffffff;
	s->alpha_thres = ctx.alpha_thres & 0xff;
	s->fg_color = ctx.fg_color;
	s->scissor_x = ctx.width;
	s->scissor_y = ctx.height;
	s->tex_valid = false;
	s->src_stride = 0;
	s->ctx_valid = true;
	s->dirty |= VERITE_UPLOAD_CONTEXT | VERITE_UPLOAD_TEXTURE | VERITE_UPLOAD_SCISSOR;
	return 0;
}

static int verite_pkt_texture(struct verite_submit *s, const u32 *data)
{
	struct drm_verite_pkt_texture t;
	u32 bits, w, h, code;
	int ret;

	memcpy(&t, data, sizeof(t));

	if (!s->ctx_valid)
		return VERITE_REJECT(s, "texture without context");
	if (t.bo == VERITE_NO_BO) {
		s->tex_valid = false;
		s->src_stride = 0;
		s->dirty |= VERITE_UPLOAD_TEXTURE;
		return 0;
	}

	bits = verite_fmt_bits(t.format);
	if (!bits || t.log2_width > VERITE_TEX_MAX_LOG2 ||
	    t.log2_height > VERITE_TEX_MAX_LOG2)
		return VERITE_REJECT(s, "texture format %u %ux%u log2", t.format,
				     t.log2_width, t.log2_height);
	w = 1u << t.log2_width;
	h = 1u << t.log2_height;

	ret = verite_check_surface(s, t.bo, t.offset, t.pitch, DIV_ROUND_UP(w * bits, 8),
				   h, VERITE_SUBMIT_BO_READ, &s->tex_addr, &code);
	if (ret)
		return ret;

	s->src_stride = code;
	s->src_mode = (t.src_mode & VPE_SRCMODE_USER) | t.format;
	/* U/V wrap with the masks inside the level (clamps stay inside too) */
	s->src_mask = (h - 1) << 16 | (w - 1);
	s->uscale = w << 16;
	s->vscale = h << 16;
	memcpy(s->palette, t.palette, sizeof(s->palette));
	s->tex_valid = true;
	s->dirty |= VERITE_UPLOAD_TEXTURE;
	return 0;
}

static int verite_pkt_scissor(struct verite_submit *s, const u32 *data)
{
	struct drm_verite_pkt_scissor c;

	memcpy(&c, data, sizeof(c));
	if (!s->ctx_valid)
		return VERITE_REJECT(s, "scissor without context");
	if (c.x1 > c.x2 || c.y1 > c.y2 || c.x2 > s->width || c.y2 > s->height)
		return VERITE_REJECT(s, "scissor %u,%u-%u,%u", c.x1, c.y1, c.x2, c.y2);
	s->scissor_x = c.x1 << 16 | c.x2;
	s->scissor_y = c.y1 << 16 | c.y2;
	s->dirty |= VERITE_UPLOAD_SCISSOR;
	return 0;
}

/*
 * Primitives: the vertex words pass through, the microcode converts them
 * (floats beyond the range saturate and are clipped by the scissor).
 */
static int verite_pkt_prims(struct verite_submit *s, u32 type, const u32 *data, u32 ndw)
{
	u32 fmt, vw, nv, v, i;
	int ret;

	if (!s->ctx_valid || !ndw)
		return VERITE_REJECT(s, "primitives without context");
	fmt = data[0];
	if (!s->vdev->has_3d || fmt < 1 || fmt > VERITE_VTX_MAX_FMT)
		return VERITE_REJECT(s, "vertex format %u", fmt);
	vw = verite_vtx_words(fmt);
	if ((ndw - 1) % vw)
		return VERITE_REJECT(s, "primitive packet of %u words, format %u", ndw, fmt);
	nv = (ndw - 1) / vw;
	if (type == VERITE_PKT_TRIANGLES ? nv % 3 : nv < 3)
		return VERITE_REJECT(s, "%u vertices for packet type %u", nv, type);
	if (!s->emit)
		return 0;

	ret = verite_emit_state(s);
	ret = ret ?: verite_out_reserve(s, ndw + nv + 1);
	if (ret)
		return ret;

	data++;
	if (type == VERITE_PKT_TRIANGLES) {
		for (v = 0; v < nv; v += 3) {
			verite_out(s, fmt << 16 | VUC_CMD_TRIANGLE);
			for (i = 0; i < 3 * vw; i++)
				verite_out(s, *data++);
		}
		s->triangles += nv / 3;
		return 0;
	}

	verite_out(s, fmt << 16 | (type == VERITE_PKT_STRIP ? VUC_CMD_TRISTRIP :
						    VUC_CMD_TRIFAN));
	for (v = 0; v < nv; v++) {
		if (v >= 3)
			verite_out(s, type == VERITE_PKT_STRIP ? VUC_CMD_STRIP_NEXT :
								 VUC_CMD_FAN_NEXT);
		for (i = 0; i < vw; i++)
			verite_out(s, *data++);
	}
	s->triangles += nv - 2;
	return 0;
}

/* Fill engine clear of a checked rectangle (no scissor, no masks) */
static int verite_pkt_clear(struct verite_submit *s, const u32 *data)
{
	struct drm_verite_pkt_clear c;
	struct verite_submit_bo *sbo;
	u32 fill;
	u64 end;
	int ret;

	memcpy(&c, data, sizeof(c));

	if ((c.cpp != 1 && c.cpp != 2 && c.cpp != 4) || !c.width || !c.height ||
	    !c.pitch || c.width > VERITE_MAX_DIM || c.height > VERITE_MAX_DIM ||
	    (u64)(c.x + c.width) * c.cpp > c.pitch || c.offset % c.cpp)
		return VERITE_REJECT(s, "clear %ux%u at %u,%u cpp %u pitch %u",
				     c.width, c.height, c.x, c.y, c.cpp, c.pitch);
	end = (u64)(c.y + c.height - 1) * c.pitch + (u64)(c.x + c.width) * c.cpp;
	ret = verite_check_bo(s, c.bo, c.offset, end, VERITE_SUBMIT_BO_WRITE, &sbo);
	if (ret || !s->emit)
		return ret;

	ret = verite_out_reserve(s, 6);
	if (ret)
		return ret;
	fill = c.cpp == 1 ? (c.value & 0xff) * 0x01010101 :
	       c.cpp == 2 ? (c.value & 0xffff) * 0x00010001 : c.value;
	verite_out(s, VUC_CMD_CLEAR);
	verite_out(s, sbo->offset + c.offset + c.y * c.pitch + c.x * c.cpp);
	verite_out(s, c.pitch);
	verite_out(s, c.width * c.cpp);
	verite_out(s, c.height);
	verite_out(s, fill);
	return 0;
}

/*
 * Next_Bitblt with the state the ICD's swaps use: the source as an
 * unfiltered, unclamped "same format as destination" texture, replace,
 * copy logic op, no depth, all planes, the scissor at the destination.
 */
static int verite_pkt_blit(struct verite_submit *s, const u32 *data)
{
	struct drm_verite_pkt_blit b;
	struct verite_submit_bo *src, *dst;
	int sc, dc, ret;
	u32 fmt;

	memcpy(&b, data, sizeof(b));

	fmt = b.cpp == 1 ? VERITE_FMT_RGB332 : b.cpp == 2 ? VERITE_FMT_RGB565 :
	      b.cpp == 4 ? VERITE_FMT_ARGB8888 : 0;
	sc = verite_stride_code(b.src_pitch);
	dc = verite_stride_code(b.dst_pitch);
	if (!fmt || sc < 0 || dc < 0 || !b.width || !b.height ||
	    b.width > VERITE_MAX_DIM || b.height > VERITE_MAX_DIM ||
	    b.src_x + b.width > VERITE_MAX_DIM || b.dst_x + b.width > VERITE_MAX_DIM ||
	    b.src_y + b.height > VERITE_MAX_DIM || b.dst_y + b.height > VERITE_MAX_DIM ||
	    (u64)(b.src_x + b.width) * b.cpp > b.src_pitch ||
	    (u64)(b.dst_x + b.width) * b.cpp > b.dst_pitch ||
	    b.src_offset % 4 || b.dst_offset % 4)
		return VERITE_REJECT(s, "blit %ux%u cpp %u pitches %u %u", b.width, b.height,
				     b.cpp, b.src_pitch, b.dst_pitch);
	ret = verite_check_bo(s, b.src_bo, b.src_offset,
			      (u64)(b.src_y + b.height - 1) * b.src_pitch +
			      (u64)(b.src_x + b.width) * b.cpp, VERITE_SUBMIT_BO_READ, &src);
	ret = ret ?: verite_check_bo(s, b.dst_bo, b.dst_offset,
				     (u64)(b.dst_y + b.height - 1) * b.dst_pitch +
				     (u64)(b.dst_x + b.width) * b.cpp, VERITE_SUBMIT_BO_WRITE, &dst);
	if (ret || !s->emit)
		return ret;

	ret = verite_out_reserve(s, 32);
	if (ret)
		return ret;
	verite_spr(s, VPE_SRCBASE, src->offset + b.src_offset);
	verite_spr(s, VPE_SRCMASK, 0x07ff07ff);
	verite_spr(s, VPE_SRCMODE, 1 << 4);		/* replace, SrcFmt = DstFmt */
	verite_spr(s, VPE_DSTBASE, dst->offset + b.dst_offset);
	verite_spr(s, VPE_DSTFMT, fmt);
	verite_spr(s, VPE_STRIDE, sc | dc << 8);
	verite_spr(s, VPE_DSTMODE, 0xc | 0x7 << 4 | 0x6 << 8);
	verite_spr(s, VPE_PMASK, 0xffffffff);
	verite_spr(s, VPE_SCISSORX, b.dst_x << 16 | (b.dst_x + b.width));
	verite_spr(s, VPE_SCISSORY, b.dst_y << 16 | (b.dst_y + b.height));
	verite_out(s, VUC_CMD_BLIT);
	verite_out(s, b.dst_x << 16 | b.dst_y);
	verite_out(s, b.width << 16 | b.height);
	verite_out(s, b.src_x << 16 | b.src_y);

	/* the context state comes back before later drawing */
	if (s->ctx_valid)
		s->dirty |= VERITE_UPLOAD_CONTEXT | VERITE_UPLOAD_TEXTURE | VERITE_UPLOAD_SCISSOR;
	return 0;
}

static int verite_pkt_state(struct verite_submit *s, const u32 *data)
{
	struct drm_verite_pkt_state st;
	int ret;

	memcpy(&st, data, sizeof(st));
	switch (st.reg) {
	case VERITE_STATE_DITHER_OFFSET:
	case VERITE_STATE_BG_COLOR:
	case VERITE_STATE_CHROMA_COLOR:
	case VERITE_STATE_CHROMA_MASK:
	case VERITE_STATE_SPEC_COLOR:
	case VERITE_STATE_PATTERN:
	case VERITE_STATE_PAT_MODE:
	case VERITE_STATE_PAT_OFFSET:
		break;
	default:
		return VERITE_REJECT(s, "state register %u", st.reg);
	}
	if (!s->ctx_valid)
		return VERITE_REJECT(s, "state without context");
	if (!s->emit)
		return 0;
	ret = verite_emit_state(s);
	ret = ret ?: verite_out_reserve(s, 2);
	if (ret)
		return ret;
	verite_spr(s, st.reg, st.value);
	return 0;
}

static const u32 verite_pkt_size[] = {
	[VERITE_PKT_CONTEXT] = sizeof(struct drm_verite_pkt_context) / 4,
	[VERITE_PKT_TEXTURE] = sizeof(struct drm_verite_pkt_texture) / 4,
	[VERITE_PKT_SCISSOR] = sizeof(struct drm_verite_pkt_scissor) / 4,
	[VERITE_PKT_CLEAR] = sizeof(struct drm_verite_pkt_clear) / 4,
	[VERITE_PKT_STATE] = sizeof(struct drm_verite_pkt_state) / 4,
	[VERITE_PKT_BLIT] = sizeof(struct drm_verite_pkt_blit) / 4,
};

static int verite_submit_parse(struct verite_submit *s, const u32 *cmds, u32 ndw)
{
	u32 pos = 0;
	int ret;

	s->ctx_valid = false;
	s->tex_valid = false;
	s->dirty = 0;

	while (pos < ndw) {
		u32 hdr = cmds[pos++];
		u32 type = VERITE_PKT_TYPE(hdr);
		u32 len = VERITE_PKT_NDW(hdr);
		const u32 *data = cmds + pos;
		bool prim = type == VERITE_PKT_TRIANGLES || type == VERITE_PKT_STRIP ||
			    type == VERITE_PKT_FAN;

		if (len > ndw - pos ||
		    (!prim && (type >= ARRAY_SIZE(verite_pkt_size) || !verite_pkt_size[type] ||
			       len != verite_pkt_size[type])))
			return VERITE_REJECT(s, "packet 0x%x at %u", hdr, pos - 1);

		switch (type) {
		case VERITE_PKT_CONTEXT:
			ret = verite_pkt_context(s, data);
			break;
		case VERITE_PKT_TEXTURE:
			ret = verite_pkt_texture(s, data);
			break;
		case VERITE_PKT_SCISSOR:
			ret = verite_pkt_scissor(s, data);
			break;
		case VERITE_PKT_TRIANGLES:
		case VERITE_PKT_STRIP:
		case VERITE_PKT_FAN:
			ret = verite_pkt_prims(s, type, data, len);
			break;
		case VERITE_PKT_CLEAR:
			ret = verite_pkt_clear(s, data);
			break;
		case VERITE_PKT_STATE:
			ret = verite_pkt_state(s, data);
			break;
		case VERITE_PKT_BLIT:
			ret = verite_pkt_blit(s, data);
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

static int verite_submit_place(struct verite_submit *s)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	u32 i;
	int ret;

	for (i = 0; i < s->nr_bos; i++) {
		struct verite_bo *bo = s->bos[i].bo;

		verite_bo_placement(bo, VERITE_GEM_DOMAIN_VRAM);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(&s->vdev->drm, "submit: bo %u of %zu bytes not placed: %d\n",
				       i, bo->tbo.base.size, ret);
			return ret;
		}
	}

	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s->nr_bos; i++)
		s->bos[i].offset = verite_bo_vram_offset(s->bos[i].bo);
	return 0;
}

/* ================================================================
 * Submission
 */

static int verite_engine_wait(struct verite_device *vdev, struct drm_file *file_priv)
{
	int ret;

	for (;;) {
		ret = wait_event_interruptible(vdev->engine_queue,
					       !vdev->engine_owner ||
					       vdev->engine_owner == file_priv);
		if (ret)
			return ret;

		mutex_lock(&vdev->submit_lock);
		if (!vdev->engine_owner || vdev->engine_owner == file_priv)
			return 0;
		mutex_unlock(&vdev->submit_lock);
	}
}

int verite_submit_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct verite_device *vdev = to_verite_device(dev);
	struct drm_verite_submit *args = data;
	struct drm_verite_submit_bo *ubos = NULL;
	struct verite_submit s = { .vdev = vdev, .file_priv = file_priv };
	struct dma_fence *fence;
	struct drm_exec exec;
	ktime_t t0;
	u32 *cmds = NULL;
	u32 i;
	int ret;

	t0 = ktime_get();

	if (args->flags || args->pad || !args->cmds_size ||
	    args->cmds_size % 4 || args->cmds_size > VERITE_MAX_SUBMIT_SIZE ||
	    args->nr_bos > VERITE_MAX_SUBMIT_BOS)
		return VERITE_REJECT(&s, "flags 0x%x, %u bytes, %u bos",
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
		    ubos[i].flags & ~(VERITE_SUBMIT_BO_READ | VERITE_SUBMIT_BO_WRITE)) {
			ret = VERITE_REJECT(&s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s.bos[s.nr_bos].bo = to_verite_bo(gem);
		s.bos[s.nr_bos].flags = ubos[i].flags;
		s.nr_bos++;
		if (to_verite_bo(gem)->domain != VERITE_GEM_DOMAIN_VRAM) {
			ret = VERITE_REJECT(&s, "bo %u is a system memory bo", i);
			goto out_put;
		}
	}

	ret = verite_engine_wait(vdev, file_priv);
	if (ret)
		goto out_put;

	/* Local memory and the RISC are only usable in native mode */
	if (vdev->dead || !verite_hw_ready(vdev)) {
		mutex_unlock(&vdev->submit_lock);
		ret = vdev->dead ? -EIO : -ENODEV;
		goto out_put;
	}

	drm_exec_init(&exec, DRM_EXEC_INTERRUPTIBLE_WAIT |
		      DRM_EXEC_IGNORE_DUPLICATES, s.nr_bos);
	drm_exec_until_all_locked(&exec) {
		for (i = 0; i < s.nr_bos; i++) {
			ret = drm_exec_prepare_obj(&exec, &s.bos[i].bo->tbo.base, 1);
			drm_exec_retry_on_contention(&exec);
			if (ret)
				goto out_unlock;
		}
	}

	/* Validate the whole stream before anything reaches the engine */
	ret = verite_submit_parse(&s, cmds, args->cmds_size / 4);
	if (ret)
		goto out_unlock;

	ret = verite_submit_place(&s);
	if (ret)
		goto out_unlock;

	s.emit = true;
	ret = verite_submit_parse(&s, cmds, args->cmds_size / 4);
	ret = ret ?: verite_out_reserve(&s, 1);
	if (ret)
		goto out_unlock;
	/*
	 * A RISC waiting on an empty input FIFO does not finish the instructions
	 * in front of the read (the last triangle's launch stays pending): end
	 * with a command whose effects complete before it reads again.
	 */
	verite_out(&s, (u32)(vdev->seq_emitted + 1) << 16 | VUC_CMD_SYNC);

	verite_keep_last(vdev, s.out, s.nout);
	mutex_lock(&vdev->access_lock);
	ret = verite_ucode_start(vdev);
	if (!ret)
		ret = verite_fifo_write(vdev, s.out, s.nout);
	mutex_unlock(&vdev->access_lock);
	atomic64_add(s.triangles, &vdev->stats.triangles);

	if (!ret) {
		fence = verite_fence_emit(vdev);
		if (!fence) {
			verite_wait_idle_locked(vdev);
		} else {
			/* One fence per object: a listed duplicate has one slot */
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags = 0;
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags |= s.bos[i].flags;
			for (i = 0; i < s.nr_bos; i++) {
				struct verite_bo *bo = s.bos[i].bo;

				if (!bo->submit_flags)
					continue;
				dma_resv_add_fence(bo->tbo.base.resv, fence,
						   (bo->submit_flags & VERITE_SUBMIT_BO_WRITE) ?
						   DMA_RESV_USAGE_WRITE : DMA_RESV_USAGE_READ);
				bo->submit_flags = 0;
			}
			dma_fence_put(fence);
		}
	}

out_unlock:
	drm_exec_fini(&exec);
	mutex_unlock(&vdev->submit_lock);
	atomic64_inc(&vdev->stats.submits);
	atomic64_add(args->cmds_size, &vdev->stats.cmd_bytes);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)), &vdev->stats.submit_ns);
out_put:
	for (i = 0; i < s.nr_bos; i++)
		drm_gem_object_put(&s.bos[i].bo->tbo.base);
out_free:
	kvfree(s.out);
	kvfree(s.bos);
	kvfree(ubos);
	kvfree(cmds);
	return ret;
}

/* ================================================================
 * Engine ownership of the display driver
 */

int verite_engine_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct verite_device *vdev = to_verite_device(dev);
	struct drm_verite_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	switch (args->op) {
	case VERITE_ENGINE_ACQUIRE:
		mutex_lock(&vdev->submit_lock);
		if (vdev->engine_owner && vdev->engine_owner != file_priv) {
			ret = -EBUSY;
		} else {
			ret = verite_wait_idle_locked(vdev);
			mutex_lock(&vdev->access_lock);
			if (!ret && vdev->engine_owner != file_priv) {
				verite_ucode_stop(vdev);
				vdev->engine_owner = file_priv;
				atomic64_inc(&vdev->stats.engine_acquires);
			}
			mutex_unlock(&vdev->access_lock);
		}
		mutex_unlock(&vdev->submit_lock);
		return ret;
	case VERITE_ENGINE_RELEASE:
		if (vdev->engine_owner != file_priv)
			return -EINVAL;
		verite_engine_release(vdev, file_priv);
		return 0;
	default:
		return -EINVAL;
	}
}

/* The microcode is reloaded by the next submission */
void verite_engine_release(struct verite_device *vdev, struct drm_file *file_priv)
{
	mutex_lock(&vdev->submit_lock);
	if (vdev->engine_owner == file_priv) {
		vdev->engine_owner = NULL;
		vdev->uc_running = false;
	}
	mutex_unlock(&vdev->submit_lock);
	wake_up_all(&vdev->engine_queue);
}
