// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Validated command submission of the S3 ViRGE 3D render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The 3D register blocks follow the experimental s3v DRI driver by Max
 * Lingua <sunmax@libero.it>, the 2D BitBLT setup the xf86-video-s3virge
 * X driver.
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_exec.h>

#include "s3virge_drv.h"

#define S3V_DIRTY_TRI		0x1
#define S3V_DIRTY_LINE		0x2

#define S3V_CMD_USER_MASK	(S3VIRGE_CMD_DEST_MASK | S3VIRGE_CMD_TEX_MASK | \
				 S3VIRGE_CMD_MIP_LEVEL_MASK |		\
				 S3VIRGE_CMD_FILTER_MASK |		\
				 S3VIRGE_CMD_TEXBLEND_MASK | S3VIRGE_CMD_FOG | \
				 S3VIRGE_CMD_ALPHA_MASK | S3VIRGE_CMD_ZCMP_MASK | \
				 S3VIRGE_CMD_ZUPDATE | S3VIRGE_CMD_ZBUF_MASK | \
				 S3VIRGE_CMD_TEX_WRAP)

/* Largest texture level, 512x512 (ViRGE databook 19-31, ViRGE/VX 19-32) */
#define S3V_MAX_TEX_LEVEL	9

struct s3v_submit_bo {
	struct s3v_bo *bo;
	u32 flags;
	u32 offset;		/* VRAM address once validated */
};

struct s3v_submit {
	struct s3v_device *sdev;
	struct s3v_submit_bo *bos;
	u32 nr_bos;
	bool emit;

	struct drm_s3virge_pkt_context ctx;
	bool ctx_valid;
	bool tex_valid;
	u32 color_addr;
	u32 depth_addr;
	u32 depth_pitch;
	u32 tex_addr;
	u32 cmd;
	struct drm_s3virge_pkt_clip clip;
	u32 dirty;
	u32 tri_do;		/* drawing command of the triangle register set */
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define S3V_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->sdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

/* ================================================================
 * Buffer validation
 */

static int s3v_lookup_bo(struct s3v_submit *s, u32 index, u32 offset,
			 u64 size, u32 flags, u32 *addr)
{
	struct s3v_submit_bo *sbo;

	if (index >= s->nr_bos)
		return S3V_REJECT(s, "bo index %u of %u", index, s->nr_bos);

	sbo = &s->bos[index];
	if (!(sbo->flags & flags))
		return S3V_REJECT(s, "bo %u flags 0x%x, need 0x%x", index,
				  sbo->flags, flags);
	if ((u64)offset + size > sbo->bo->tbo.base.size)
		return S3V_REJECT(s, "bo %u access 0x%x+0x%llx beyond 0x%zx",
				  index, offset, size, sbo->bo->tbo.base.size);

	*addr = sbo->offset + offset;
	return 0;
}

static int s3v_check_surface(struct s3v_submit *s, const char *what,
			     u32 offset, u32 pitch, u32 bytes_per_line)
{
	if (offset % 8 || !pitch || pitch % 8 || pitch >= S3V_MAX_PITCH ||
	    bytes_per_line > pitch)
		return S3V_REJECT(s, "%s offset 0x%x pitch %u line %u", what,
				  offset, pitch, bytes_per_line);
	return 0;
}

static u32 s3v_dest_cpp(u32 cmd)
{
	switch (cmd & S3VIRGE_CMD_DEST_MASK) {
	case S3VIRGE_CMD_DEST_PAL8:
		return 1;
	case S3VIRGE_CMD_DEST_ZRGB1555:
		return 2;
	case S3VIRGE_CMD_DEST_RGB888:
		return 3;
	default:
		return 0;
	}
}

static u32 s3v_texel_bits(u32 cmd)
{
	switch (cmd & S3VIRGE_CMD_TEX_MASK) {
	case S3VIRGE_CMD_TEX_ARGB8888:
		return 32;
	case S3VIRGE_CMD_TEX_ARGB4444:
	case S3VIRGE_CMD_TEX_ARGB1555:
	case S3VIRGE_CMD_TEX_YUV422:
		return 16;
	case S3VIRGE_CMD_TEX_BLEND4_LOW:
	case S3VIRGE_CMD_TEX_BLEND4_HIGH:
		return 4;
	default:
		return 8;
	}
}

/* ================================================================
 * Packets
 */

static int s3v_pkt_context(struct s3v_submit *s, const u32 *data)
{
	struct drm_s3virge_pkt_context ctx;
	u32 cmd, cpp, filter, zbuf;
	int ret;

	memcpy(&ctx, data, sizeof(ctx));
	cmd = ctx.cmd;

	if (cmd & ~S3V_CMD_USER_MASK)
		return S3V_REJECT(s, "context cmd 0x%x", cmd);

	/* The mip map layout is not known: only flat levels, chosen by Mesa */
	filter = cmd & S3VIRGE_CMD_FILTER_MASK;
	if (filter != S3VIRGE_CMD_FILTER_NEAREST &&
	    filter != S3VIRGE_CMD_FILTER_LINEAR &&
	    !(filter == S3VIRGE_CMD_FILTER_FAST_BILINEAR &&
	      (cmd & S3VIRGE_CMD_TEX_MASK) == S3VIRGE_CMD_TEX_YUV422))
		return S3V_REJECT(s, "context filter 0x%x", filter);

	cpp = s3v_dest_cpp(cmd);
	if (!cpp || !ctx.width || ctx.width > S3V_MAX_COORD ||
	    !ctx.height || ctx.height > S3V_MAX_COORD)
		return S3V_REJECT(s, "context %ux%u cmd 0x%x", ctx.width,
				  ctx.height, cmd);

	ret = s3v_check_surface(s, "color", ctx.color_offset, ctx.color_pitch,
				ctx.width * cpp);
	if (ret)
		return ret;
	ret = s3v_lookup_bo(s, ctx.color_bo, ctx.color_offset,
			    (u64)(ctx.height - 1) * ctx.color_pitch + ctx.width * cpp,
			    S3VIRGE_SUBMIT_BO_WRITE, &s->color_addr);
	if (ret)
		return ret;

	/* The multiplexed depth modes are not known, only on and off */
	zbuf = cmd & S3VIRGE_CMD_ZBUF_MASK;
	if (zbuf == S3VIRGE_CMD_ZBUF_ON) {
		ret = s3v_check_surface(s, "depth", ctx.depth_offset,
					ctx.depth_pitch, ctx.width * 2);
		if (ret)
			return ret;
		ret = s3v_lookup_bo(s, ctx.depth_bo, ctx.depth_offset,
				    (u64)(ctx.height - 1) * ctx.depth_pitch +
				    ctx.width * 2,
				    S3VIRGE_SUBMIT_BO_WRITE, &s->depth_addr);
		if (ret)
			return ret;
		s->depth_pitch = ctx.depth_pitch;
	} else if (zbuf == S3VIRGE_CMD_ZBUF_OFF) {
		cmd &= ~S3VIRGE_CMD_ZUPDATE;
		s->depth_addr = s->color_addr;
		s->depth_pitch = ctx.color_pitch;
	} else {
		return S3V_REJECT(s, "context z buffer mode 0x%x", zbuf);
	}

	s->tex_valid = false;
	s->tex_addr = s->color_addr;
	if (ctx.tex_bo != S3VIRGE_NO_BO) {
		u32 level = (cmd & S3VIRGE_CMD_MIP_LEVEL_MASK) >>
			    S3VIRGE_CMD_MIP_LEVEL_SHIFT;
		u32 size = 1 << level, bits = s3v_texel_bits(cmd);
		u32 line = DIV_ROUND_UP(size * bits, 8);

		if (level > S3V_MAX_TEX_LEVEL)
			return S3V_REJECT(s, "texture level %u", level);
		ret = s3v_check_surface(s, "texture", ctx.tex_offset,
					ctx.tex_pitch, line);
		if (ret)
			return ret;
		ret = s3v_lookup_bo(s, ctx.tex_bo, ctx.tex_offset,
				    (u64)(size - 1) * ctx.tex_pitch + line,
				    S3VIRGE_SUBMIT_BO_READ, &s->tex_addr);
		if (ret)
			return ret;
		s->tex_valid = true;
	} else {
		ctx.tex_pitch = 0;
	}

	s->ctx = ctx;
	s->ctx_valid = true;
	s->cmd = cmd | S3V_CMD_AUTOEXEC | S3V_CMD_HWCLIP | S3V_CMD_3D;
	s->dirty |= S3V_DIRTY_TRI | S3V_DIRTY_LINE;
	s->clip.x1 = 0;
	s->clip.y1 = 0;
	s->clip.x2 = ctx.width;
	s->clip.y2 = ctx.height;
	return 0;
}

static int s3v_pkt_clip(struct s3v_submit *s, const u32 *data)
{
	const struct drm_s3virge_pkt_clip *pkt = (const void *)data;

	if (!s->ctx_valid)
		return S3V_REJECT(s, "clip without context");
	if (pkt->x1 >= pkt->x2 || pkt->x2 > s->ctx.width ||
	    pkt->y1 >= pkt->y2 || pkt->y2 > s->ctx.height)
		return S3V_REJECT(s, "clip %u,%u-%u,%u in %ux%u", pkt->x1,
				  pkt->y1, pkt->x2, pkt->y2, s->ctx.width,
				  s->ctx.height);
	s->clip = *pkt;
	s->dirty |= S3V_DIRTY_TRI | S3V_DIRTY_LINE;
	return 0;
}

/* Z_BASE, DEST_BASE, CLIP_L_R, CLIP_T_B, DEST_SRC_STRIDE, Z_STRIDE,
 * TEX_BASE, TEX_BDR_COLOR, FOG_COLOR, COLOR0, COLOR1, CMD_SET
 */
static int s3v_emit_3d_state(struct s3v_submit *s, u32 reg, u32 drawing)
{
	u32 st[S3V_3D_STATE_REGS];

	st[0] = s->depth_addr;
	st[1] = s->color_addr;
	st[2] = (s->clip.x1 << 16) | (s->clip.x2 - 1);
	st[3] = (s->clip.y1 << 16) | (s->clip.y2 - 1);
	st[4] = (s->ctx.color_pitch << 16) | s->ctx.tex_pitch;
	st[5] = s->depth_pitch;
	st[6] = s->tex_addr;
	st[7] = s->ctx.tex_border_color;
	st[8] = s->ctx.fog_color;
	st[9] = 0;
	st[10] = 0;
	st[11] = s->cmd | (drawing << S3V_DO_SHIFT);
	s->sdev->dirty_3d = true;
	return s3v_emit(s->sdev, reg, st, S3V_3D_STATE_REGS);
}

static int s3v_pkt_tri(struct s3v_submit *s, const u32 *data, u32 ndw)
{
	u32 prim, block, reg, i;
	int ret;

	if (!s->ctx_valid || !ndw)
		return S3V_REJECT(s, "triangles without context");

	prim = data[0];
	switch (prim) {
	case S3VIRGE_TRI_GOURAUD:
		block = S3VIRGE_TRI_GOURAUD_DWORDS;
		reg = S3V_3DTRI_GOURAUD;
		break;
	case S3VIRGE_TRI_TEX_LIT_AFFINE:
	case S3VIRGE_TRI_TEX_UNLIT_AFFINE:
	case S3VIRGE_TRI_TEX_LIT:
	case S3VIRGE_TRI_TEX_UNLIT:
		if (!s->tex_valid)
			return S3V_REJECT(s, "textured triangles without texture");
		block = S3VIRGE_TRI_TEX_DWORDS;
		reg = S3V_3DTRI_TEX;
		break;
	default:
		return S3V_REJECT(s, "triangle command %u", prim);
	}
	if ((ndw - 1) % block)
		return S3V_REJECT(s, "triangle packet of %u dwords", ndw);
	if (!s->emit)
		return 0;

	if ((s->dirty & S3V_DIRTY_TRI) || s->tri_do != prim) {
		ret = s3v_emit_3d_state(s, S3V_3DTRI_STATE, prim);
		if (ret)
			return ret;
		s->dirty &= ~S3V_DIRTY_TRI;
		s->tri_do = prim;
	}

	/* The last register of a block starts the drawing */
	for (i = 1; i < ndw; i += block) {
		ret = s3v_emit(s->sdev, reg, &data[i], block);
		if (ret)
			return ret;
	}
	return 0;
}

static int s3v_pkt_line(struct s3v_submit *s, const u32 *data, u32 ndw)
{
	u32 i;
	int ret;

	if (!s->ctx_valid || !ndw || ndw % S3VIRGE_LINE_DWORDS)
		return S3V_REJECT(s, "line packet of %u dwords, context %d", ndw,
				  s->ctx_valid);
	if (!s->emit)
		return 0;

	if (s->dirty & S3V_DIRTY_LINE) {
		ret = s3v_emit_3d_state(s, S3V_3DLINE_STATE, S3V_DO_3D_LINE);
		if (ret)
			return ret;
		s->dirty &= ~S3V_DIRTY_LINE;
	}

	for (i = 0; i < ndw; i += S3VIRGE_LINE_DWORDS) {
		ret = s3v_emit(s->sdev, S3V_3DLINE_VERTEX, &data[i],
			       S3VIRGE_LINE_DWORDS);
		if (ret)
			return ret;
	}
	return 0;
}

static u32 s3v_blt_format(u32 cpp)
{
	switch (cpp) {
	case 1:
		return S3V_CMD_DST_8BPP;
	case 2:
		return S3V_CMD_DST_16BPP;
	default:
		return S3V_CMD_DST_24BPP;
	}
}

static int s3v_check_rect(struct s3v_submit *s, u32 index, u32 offset,
			  u32 pitch, u32 cpp, u32 x, u32 y, u32 w, u32 h,
			  u32 flags, u32 *addr)
{
	int ret;

	if (cpp < 1 || cpp > 3 || !w || !h || (u64)x + w > S3V_MAX_COORD ||
	    (u64)y + h > S3V_MAX_COORD)
		return S3V_REJECT(s, "rect %u,%u %ux%u cpp %u", x, y, w, h, cpp);
	ret = s3v_check_surface(s, "rect", offset, pitch, (x + w) * cpp);
	if (ret)
		return ret;
	return s3v_lookup_bo(s, index, offset,
			     (u64)(y + h - 1) * pitch + (x + w) * cpp, flags, addr);
}

/* SRC_BASE to RDEST_XY, the destination write starts the operation */
/*
 * After 3D work the first 2D command of a ViRGE/DX wrote pixels of the last
 * triangle into every second 8 byte word of its first scanline; a 1x1 fill
 * into the scratch page takes them.  Called with submit_lock held.
 */
int s3v_flush_3d(struct s3v_device *sdev)
{
	u32 addr, b[S3V_BLT_REGS] = { 0 };

	if (!sdev->dirty_3d)
		return 0;

	addr = s3v_bo_vram_offset(sdev->scratch_bo);
	b[0] = addr;
	b[1] = addr;
	b[4] = (8 << 16) | 8;
	b[5] = ~0;
	b[6] = ~0;
	b[11] = S3V_CMD_DRAW | S3V_CMD_DST_16BPP |
		(S3V_ROP_PAT << S3V_CMD_ROP_SHIFT) | S3V_CMD_XP | S3V_CMD_YP |
		S3V_CMD_AUTOEXEC | S3V_CMD_HWCLIP | S3V_CMD_BITBLT |
		S3V_CMD_MIX_MONO_PATT;
	b[12] = 1;		/* 1x1 */
	sdev->dirty_3d = false;
	return s3v_emit(sdev, S3V_BLT_SRC_BASE, b, S3V_BLT_REGS);
}

static int s3v_emit_blt(struct s3v_submit *s, u32 src, u32 dst, u32 src_pitch,
			u32 dst_pitch, u32 x, u32 y, u32 w, u32 h, u32 color,
			u32 cmd, u32 src_xy, u32 dst_xy)
{
	u32 b[S3V_BLT_REGS];
	int ret;

	ret = s3v_flush_3d(s->sdev);
	if (ret)
		return ret;

	b[0] = src;
	b[1] = dst;
	b[2] = (x << 16) | (x + w - 1);
	b[3] = (y << 16) | (y + h - 1);
	b[4] = (dst_pitch << 16) | src_pitch;
	b[5] = ~0;		/* MONO_PAT_0 */
	b[6] = ~0;		/* MONO_PAT_1 */
	b[7] = 0;		/* PAT_BG_CLR */
	b[8] = color;		/* PAT_FG_CLR */
	b[9] = 0;		/* SRC_BG_CLR */
	b[10] = 0;		/* SRC_FG_CLR */
	b[11] = cmd;
	b[12] = ((w - 1) << 16) | h;
	b[13] = src_xy;
	b[14] = dst_xy;

	ret = s3v_emit(s->sdev, S3V_BLT_SRC_BASE, b, S3V_BLT_REGS);
	/* Shared engine, make sure the 3D state is restored */
	s->dirty |= S3V_DIRTY_TRI | S3V_DIRTY_LINE;
	return ret;
}

static int s3v_pkt_fill(struct s3v_submit *s, const u32 *data)
{
	struct drm_s3virge_pkt_fill pkt;
	u32 dst, cmd;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	ret = s3v_check_rect(s, pkt.bo, pkt.offset, pkt.pitch, pkt.cpp, pkt.x,
			     pkt.y, pkt.width, pkt.height,
			     S3VIRGE_SUBMIT_BO_WRITE, &dst);
	if (ret || !s->emit)
		return ret;

	cmd = S3V_CMD_DRAW | s3v_blt_format(pkt.cpp) |
	      (S3V_ROP_PAT << S3V_CMD_ROP_SHIFT) | S3V_CMD_XP | S3V_CMD_YP |
	      S3V_CMD_AUTOEXEC | S3V_CMD_HWCLIP | S3V_CMD_BITBLT |
	      S3V_CMD_MIX_MONO_PATT;

	return s3v_emit_blt(s, dst, dst, pkt.pitch, pkt.pitch, pkt.x, pkt.y,
			    pkt.width, pkt.height, pkt.color, cmd, 0,
			    (pkt.x << 16) | pkt.y);
}

static int s3v_pkt_blit(struct s3v_submit *s, const u32 *data)
{
	struct drm_s3virge_pkt_blit pkt;
	u32 src, dst, cmd, sx, sy, dx, dy;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	ret = s3v_check_rect(s, pkt.src_bo, pkt.src_offset, pkt.src_pitch,
			     pkt.cpp, pkt.src_x, pkt.src_y, pkt.width,
			     pkt.height, S3VIRGE_SUBMIT_BO_READ, &src);
	if (ret)
		return ret;
	ret = s3v_check_rect(s, pkt.dst_bo, pkt.dst_offset, pkt.dst_pitch,
			     pkt.cpp, pkt.dst_x, pkt.dst_y, pkt.width,
			     pkt.height, S3VIRGE_SUBMIT_BO_WRITE, &dst);
	if (ret || !s->emit)
		return ret;

	cmd = S3V_CMD_DRAW | s3v_blt_format(pkt.cpp) |
	      (S3V_ROP_SRC << S3V_CMD_ROP_SHIFT) | S3V_CMD_AUTOEXEC |
	      S3V_CMD_HWCLIP | S3V_CMD_BITBLT;

	sx = pkt.src_x;
	sy = pkt.src_y;
	dx = pkt.dst_x;
	dy = pkt.dst_y;

	/* Overlapping copies run against the move, compared in memory order */
	if (pkt.src_pitch == pkt.dst_pitch) {
		u64 sa = src + (u64)sy * pkt.src_pitch + sx * pkt.cpp;
		u64 da = dst + (u64)dy * pkt.dst_pitch + dx * pkt.cpp;
		u64 srow = sa / pkt.src_pitch, drow = da / pkt.dst_pitch;

		if (srow >= drow)
			cmd |= S3V_CMD_YP;
		if (srow != drow || sa % pkt.src_pitch >= da % pkt.dst_pitch)
			cmd |= S3V_CMD_XP;
	} else {
		cmd |= S3V_CMD_XP | S3V_CMD_YP;
	}

	if (!(cmd & S3V_CMD_YP)) {
		sy += pkt.height - 1;
		dy += pkt.height - 1;
	}
	if (!(cmd & S3V_CMD_XP)) {
		sx += pkt.width - 1;
		dx += pkt.width - 1;
	}

	return s3v_emit_blt(s, src, dst, pkt.src_pitch, pkt.dst_pitch,
			    pkt.dst_x, pkt.dst_y, pkt.width, pkt.height, 0, cmd,
			    (sx << 16) | sy, (dx << 16) | dy);
}

static const u32 s3v_pkt_size[] = {
	[S3VIRGE_PKT_CONTEXT] = sizeof(struct drm_s3virge_pkt_context) / 4,
	[S3VIRGE_PKT_CLIP] = sizeof(struct drm_s3virge_pkt_clip) / 4,
	[S3VIRGE_PKT_FILL] = sizeof(struct drm_s3virge_pkt_fill) / 4,
	[S3VIRGE_PKT_BLIT] = sizeof(struct drm_s3virge_pkt_blit) / 4,
};

static int s3v_submit_parse(struct s3v_submit *s, const u32 *cmds, u32 ndw)
{
	u32 pos = 0;
	int ret;

	s->ctx_valid = false;
	s->tex_valid = false;
	s->dirty = S3V_DIRTY_TRI | S3V_DIRTY_LINE;
	s->tri_do = ~0;

	while (pos < ndw) {
		u32 hdr = cmds[pos++];
		u32 type = S3VIRGE_PKT_TYPE(hdr);
		u32 len = S3VIRGE_PKT_NDW(hdr);
		const u32 *data = &cmds[pos];

		if (len > ndw - pos)
			return S3V_REJECT(s, "packet 0x%x at %u overruns %u dwords",
					  hdr, pos - 1, ndw);
		if (type != S3VIRGE_PKT_TRI && type != S3VIRGE_PKT_LINE &&
		    (type >= ARRAY_SIZE(s3v_pkt_size) || !s3v_pkt_size[type] ||
		     len != s3v_pkt_size[type]))
			return S3V_REJECT(s, "packet 0x%x at %u", hdr, pos - 1);

		switch (type) {
		case S3VIRGE_PKT_CONTEXT:
			ret = s3v_pkt_context(s, data);
			break;
		case S3VIRGE_PKT_CLIP:
			ret = s3v_pkt_clip(s, data);
			break;
		case S3VIRGE_PKT_TRI:
			ret = s3v_pkt_tri(s, data, len);
			break;
		case S3VIRGE_PKT_LINE:
			ret = s3v_pkt_line(s, data, len);
			break;
		case S3VIRGE_PKT_FILL:
			ret = s3v_pkt_fill(s, data);
			break;
		case S3VIRGE_PKT_BLIT:
			ret = s3v_pkt_blit(s, data);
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

static int s3v_engine_wait(struct s3v_device *sdev, struct drm_file *file_priv)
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

int s3v_submit_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct s3v_device *sdev = to_s3v_device(dev);
	struct drm_s3virge_submit *args = data;
	struct drm_s3virge_submit_bo *ubos = NULL;
	struct s3v_submit s = { .sdev = sdev };
	struct dma_fence *fence, *foreign = NULL;
	struct drm_exec exec;
	u64 seq_start;
	u32 *cmds = NULL;
	u32 i;
	int ret;

	if (args->flags || args->pad || !args->cmds_size ||
	    args->cmds_size % 4 || args->cmds_size > S3V_MAX_SUBMIT_SIZE ||
	    args->nr_bos > S3V_MAX_SUBMIT_BOS)
		return S3V_REJECT(&s, "flags 0x%x, %u bytes, %u bos", args->flags,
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
		    ubos[i].flags & ~(S3VIRGE_SUBMIT_BO_READ | S3VIRGE_SUBMIT_BO_WRITE)) {
			ret = S3V_REJECT(&s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s.bos[s.nr_bos].bo = to_s3v_bo(gem);
		s.bos[s.nr_bos].flags = ubos[i].flags;
		s.nr_bos++;
		if (to_s3v_bo(gem)->domain != S3VIRGE_GEM_DOMAIN_VRAM) {
			ret = S3V_REJECT(&s, "bo %u is a system memory bo", i);
			goto out_put;
		}
	}

retry:
	ret = s3v_engine_wait(sdev, file_priv);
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
							   sdev->fence_context,
							   s.bos[i].flags & S3VIRGE_SUBMIT_BO_WRITE);
	if (foreign) {
		drm_exec_fini(&exec);
		mutex_unlock(&sdev->submit_lock);
		ret = dma_fence_wait(foreign, true);
		dma_fence_put(foreign);
		foreign = NULL;
		if (ret)
			goto out_put;
		goto retry;
	}

	for (i = 0; i < s.nr_bos; i++) {
		struct s3v_bo *bo = s.bos[i].bo;

		s3v_bo_placement(bo, S3VIRGE_GEM_DOMAIN_VRAM);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(dev, "submit: bo %u of %zu bytes not placed: %d\n",
				       i, bo->tbo.base.size, ret);
			goto out_unlock;
		}
	}

	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s.nr_bos; i++)
		s.bos[i].offset = s3v_bo_vram_offset(s.bos[i].bo);

	/* Validate the whole stream before anything reaches the engine */
	ret = s3v_submit_parse(&s, cmds, args->cmds_size / 4);
	if (ret)
		goto out_unlock;

	seq_start = sdev->seq_queued;
	s.emit = true;
	ret = s3v_submit_parse(&s, cmds, args->cmds_size / 4);
	if (!ret)
		ret = s3v_kick(sdev);
	if (ret)
		sdev->tail = 0;

	/* Batches queued before a failure still reference the buffers */
	if (sdev->seq_queued != seq_start) {
		fence = s3v_fence_create(sdev, sdev->seq_queued);
		if (!fence) {
			s3v_wait_idle_locked(sdev);
		} else {
			/* One fence per object: a listed duplicate has only
			 * one reserved slot, its uses are combined
			 */
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags = 0;
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags |= s.bos[i].flags;
			for (i = 0; i < s.nr_bos; i++) {
				struct s3v_bo *bo = s.bos[i].bo;

				if (!bo->submit_flags)
					continue;
				dma_resv_add_fence(bo->tbo.base.resv, fence,
						   (bo->submit_flags & S3VIRGE_SUBMIT_BO_WRITE) ?
						   DMA_RESV_USAGE_WRITE :
						   DMA_RESV_USAGE_READ);
				bo->submit_flags = 0;
			}
			dma_fence_put(fence);
		}
	}

out_unlock:
	drm_exec_fini(&exec);
	mutex_unlock(&sdev->submit_lock);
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

int s3v_engine_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv)
{
	struct s3v_device *sdev = to_s3v_device(dev);
	struct drm_s3virge_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	switch (args->op) {
	case S3VIRGE_ENGINE_ACQUIRE:
		mutex_lock(&sdev->submit_lock);
		if (sdev->engine_owner && sdev->engine_owner != file_priv) {
			ret = -EBUSY;
		} else {
			/* the X driver draws 2D next */
			ret = s3v_flush_3d(sdev);
			if (!ret)
				ret = s3v_kick(sdev);
			if (!ret)
				ret = s3v_wait_idle_locked(sdev);
			if (!ret)
				sdev->engine_owner = file_priv;
		}
		mutex_unlock(&sdev->submit_lock);
		return ret;
	case S3VIRGE_ENGINE_RELEASE:
		if (sdev->engine_owner != file_priv)
			return -EINVAL;
		s3v_engine_release(sdev, file_priv);
		return 0;
	default:
		return -EINVAL;
	}
}

void s3v_engine_release(struct s3v_device *sdev, struct drm_file *file_priv)
{
	mutex_lock(&sdev->submit_lock);
	if (sdev->engine_owner == file_priv) {
		sdev->engine_owner = NULL;
		/* The X driver restores text mode before it lets go */
		s3v_linear_setup(sdev);
	}
	mutex_unlock(&sdev->submit_lock);
	wake_up_all(&sdev->engine_queue);
}
