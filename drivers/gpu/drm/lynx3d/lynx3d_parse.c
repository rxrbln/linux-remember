// SPDX-License-Identifier: GPL-2.0
/*
 * Command stream validation of the Lynx3D render driver.
 *
 * User space builds the mask / data stream of the 2D/3D bus master DMA
 * (lynx3d_drm.h): register packets, vertex packets and kernel packets.
 * The whole stream is checked before the executor writes a register: the
 * register whitelist, the address registers patched in place from the
 * relocation list, every draw bounded by the frame buffer, Z and texture
 * buffer objects on the IEEE bit patterns of the vertex coordinates (no
 * FPU use), and the kernel packets resolved into video memory addresses.
 * Kept free of submission plumbing for the host test tools/lynx3d/parse-test.c.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include "lynx3d_submit.h"

/* ================================================================
 * Helpers
 */

/* IEEE single bit pattern of n, rounded down; exact below 2^24 */
u32 lynx3d_f32_bits(u32 n)
{
	u32 e, m;

	if (!n)
		return 0;
	e = fls(n) - 1;
	m = e <= 23 ? n << (23 - e) : n >> (e - 23);
	return (e + 127) << 23 | (m & 0x7fffff);
}

/* 0 <= v < lim for an IEEE v and the bits of a positive integer limit;
 * NaN and infinity fail as their patterns exceed every finite limit
 */
static bool lynx3d_coord_ok(u32 v, u32 lim)
{
	if (v == 0x80000000)
		return true;
	return !(v & 0x80000000) && v < lim;
}

/*
 * Bytes of the texture level chain of CMD0 (format [10:8], log2 width
 * [7:4], log2 height [3:0], mipmap enable bit 25), D3D-NOTES.md "Tiling":
 * the hardware reads at least 8 x 8 texels, uncompressed levels are
 * whole 16 byte x 8 row tiles, DXT levels whole 8 x 8 texel tiles of four
 * blocks, levels follow each other from the largest one down to 1 x 1
 * (the smallest levels' addressing is OPEN, each counts as a full 8 x 8).
 * 0 beyond the vendor's 256 texel limit.
 */
#define LYNX3D_TEX_MAX_LOG2	8
#define LYNX3D_TEX_MIN		8

static const u8 lynx3d_tex_bits[8] = {
	32, 16, 16, 16,		/* 8888, 4444, 1555, 565 */
	8,			/* CI8 */
	4, 8, 8,		/* DXT1, DXT2, DXT3 */
};

u64 lynx3d_tex_extent(u32 cmd0)
{
	u32 fmt = LYNX3D_CMD0_TEX_FMT(cmd0), lw = LYNX3D_CMD0_TEX_LOGW(cmd0);
	u32 lh = LYNX3D_CMD0_TEX_LOGH(cmd0), bits = lynx3d_tex_bits[fmt];
	u32 levels, l, w, h, tw;
	u64 extent = 0;

	if (lw > LYNX3D_TEX_MAX_LOG2 || lh > LYNX3D_TEX_MAX_LOG2)
		return 0;
	/* tile width in texels: 16 bytes, DXT 8 texels */
	tw = fmt >= 5 ? 8 : 128 / bits;
	levels = cmd0 & LYNX3D_CMD0_MIPMAP ? max(lw, lh) + 1 : 1;
	for (l = 0; l < levels; l++) {
		w = ALIGN(max(1u << lw >> l, (u32)LYNX3D_TEX_MIN), tw);
		h = ALIGN(max(1u << lh >> l, (u32)LYNX3D_TEX_MIN), 8);
		extent += (u64)w * h * bits / 8;
	}
	return extent;
}

/* ================================================================
 * Relocations and buffer bounds
 */

/* The buffer address of value dword idx in units of 1 << shift */
static int lynx3d_reloc(struct lynx3d_submit *s, u32 idx, u32 shift, u32 mask,
			struct lynx3d_addr *a, u32 *val)
{
	const struct drm_lynx3d_reloc *r;
	struct lynx3d_submit_bo *sbo;
	u32 bo, addr;

	if (s->next_reloc >= s->nr_relocs || s->relocs[s->next_reloc].dword != idx)
		return LYNX3D_REJECT(s, "address dword %u without relocation", idx);
	r = &s->relocs[s->next_reloc++];

	bo = r->bo;
	if (bo == LYNX3D_NO_BO) {
		if (r->offset)
			return LYNX3D_REJECT(s, "dword %u: scratch bo offset 0x%x",
					     idx, r->offset);
		bo = s->nr_user;
	} else if (bo >= s->nr_user) {
		return LYNX3D_REJECT(s, "dword %u: bo index %u of %u", idx, bo,
				     s->nr_user);
	}
	sbo = &s->bos[bo];
	addr = sbo->addr + r->offset;
	if (sbo->system)
		return LYNX3D_REJECT(s, "dword %u: bo %u in system memory", idx, bo);
	if (r->offset >= sbo->bo->tbo.base.size || addr & ((1u << shift) - 1) ||
	    (addr >> shift) & ~mask)
		return LYNX3D_REJECT(s, "dword %u: bo %u offset 0x%x", idx, bo,
				     r->offset);

	a->bo = bo;
	a->offset = r->offset;
	*val |= addr >> shift;
	return 0;
}

/* Lynx3D: [start, end) of video memory on one side of the internal /
 * external memory split (pinned display areas may straddle it)
 */
static int lynx3d_split_check(struct lynx3d_submit *s, const char *what,
			      u64 start, u64 end)
{
	u32 split = s->ldev->chip->mem_split;

	if (!split || end <= split || start >= split)
		return 0;
	return LYNX3D_REJECT(s, "%s 0x%llx..0x%llx crosses the memory split at 0x%x",
			     what, start, end, split);
}

static u64 lynx3d_addr_vram(struct lynx3d_submit *s, const struct lynx3d_addr *a)
{
	return (u64)s->bos[a->bo].addr + a->offset;
}

/* Bytes of the buffer object behind a from its offset, checking flags */
static int lynx3d_addr_room(struct lynx3d_submit *s, const char *what,
			    const struct lynx3d_addr *a, u32 flags, u64 *room)
{
	struct lynx3d_submit_bo *sbo;

	if (a->bo == LYNX3D_ADDR_UNSET)
		return LYNX3D_REJECT(s, "%s address not set in this submission", what);
	sbo = &s->bos[a->bo];
	if (a->bo < s->nr_user && (sbo->flags & flags) != flags)
		return LYNX3D_REJECT(s, "%s bo %d flags 0x%x, need 0x%x", what,
				     a->bo, sbo->flags, flags);
	*room = sbo->bo->tbo.base.size - a->offset;
	return 0;
}

/* ================================================================
 * Register writes
 */

enum lynx3d_reg_class {
	LYNX3D_R_DENY = 0,
	LYNX3D_R_FREE,
	LYNX3D_R_CMD0,
	LYNX3D_R_CMD1,
	LYNX3D_R_CMD2,
	LYNX3D_R_STRIDES,
	LYNX3D_R_FB_ADDR,
	LYNX3D_R_Z_ADDR,
	LYNX3D_R_TEX1_ADDR,
	LYNX3D_R_TEX2_ADDR,
};

/* uAPI register list: 3D state and fog / palette, no 2D, vertex, render,
 * display address or bus master registers
 */
static enum lynx3d_reg_class lynx3d_reg_class(const struct lynx3d_device *ldev,
					      u32 reg)
{
	const struct lynx3d_chip *chip = ldev->chip;

	if (reg >= LYNX3D_REG_FOG_LUT && reg <= LYNX3D_REG_FOG_LUT_LAST)
		return LYNX3D_R_FREE;
	switch (reg) {
	case LYNX3D_REG_Z_INIT:
	case LYNX3D_REG_DST_CK ... LYNX3D_REG_CLIP_MAX:
	case LYNX3D_REG_CMP_COLOR:
	case LYNX3D_REG_FOG_COLOR:
		return LYNX3D_R_FREE;
	/* the 0820 HAL writes neither, its texture combine is CMD0 [21:17] */
	case LYNX3D_REG_ALPHA_REF:
	case LYNX3D_REG_TEX1_BLEND:
		return chip->cmd2 ? LYNX3D_R_FREE : LYNX3D_R_DENY;
	case LYNX3D_REG_TEX2_BLEND:
		return ldev->tex2 ? LYNX3D_R_FREE : LYNX3D_R_DENY;
	case LYNX3D_REG_TEX2_BASE:
		return ldev->tex2 ? LYNX3D_R_TEX2_ADDR : LYNX3D_R_DENY;
	case LYNX3D_REG_TEX1_BASE:
		return LYNX3D_R_TEX1_ADDR;
	case LYNX3D_REG_Z_BASE:
		return LYNX3D_R_Z_ADDR;
	case LYNX3D_REG_FB_BASE:
		return LYNX3D_R_FB_ADDR;
	case LYNX3D_REG_STRIDES:
		return LYNX3D_R_STRIDES;
	case LYNX3D_REG_CMD0:
		return LYNX3D_R_CMD0;
	case LYNX3D_REG_CMD1:
		return LYNX3D_R_CMD1;
	/* texture 2 size CMD2 [23:16] also on the 0820 with texture 2 */
	case LYNX3D_REG_CMD2:
		return chip->cmd2 || ldev->tex2 ? LYNX3D_R_CMD2 : LYNX3D_R_DENY;
	}
	return LYNX3D_R_DENY;
}

static int lynx3d_check_reg(struct lynx3d_submit *s, u32 reg, u32 *val, u32 idx)
{
	const struct lynx3d_chip *chip = s->ldev->chip;
	u32 v = *val;
	int ret;

	switch (lynx3d_reg_class(s->ldev, reg)) {
	case LYNX3D_R_FREE:
		return 0;
	case LYNX3D_R_CMD0:
		/* Caps3D bit 23: "Always turn on Z-buffer update for Lynx3DM
		 * Rev-BA to avoid hw hangs" (vendor README)
		 */
		if (s->ldev->caps3d & LYNX3D_CAPS3D_FORCE_ZUPDATE)
			*val = v |= LYNX3D_CMD0_Z_UPDATE;
		s->hw.cmd0 = v;
		s->hw.known |= LYNX3D_HW_CMD0;
		s->draw_ok = false;
		return 0;
	case LYNX3D_R_CMD1:
		if (v & (LYNX3D_CMD1_SETUP_OFF | LYNX3D_CMD1_DMA_CTL) ||
		    (v & LYNX3D_CMD1_OGL && !chip->ogl_vertex))
			return LYNX3D_REJECT(s, "CMD1 0x%08x", v);
		s->hw.cmd1 = v;
		s->hw.known |= LYNX3D_HW_CMD1;
		s->draw_ok = false;
		return 0;
	case LYNX3D_R_CMD2:
		s->hw.cmd2 = v;
		s->hw.known |= LYNX3D_HW_CMD2;
		s->draw_ok = false;
		return 0;
	case LYNX3D_R_STRIDES:
		if (v & LYNX3D_STRIDES_RSVD)
			return LYNX3D_REJECT(s, "strides 0x%08x", v);
		s->strides = v;
		s->written |= LYNX3D_W_STRIDES;
		s->draw_ok = false;
		return 0;
	case LYNX3D_R_FB_ADDR:
		if (v)
			return LYNX3D_REJECT(s, "frame buffer address flags 0x%x", v);
		ret = lynx3d_reloc(s, idx, 3, LYNX3D_FB_ADDR_MASK, &s->fb, val);
		s->written |= LYNX3D_W_FB;
		break;
	case LYNX3D_R_Z_ADDR:
		if (v)
			return LYNX3D_REJECT(s, "Z address flags 0x%x", v);
		ret = lynx3d_reloc(s, idx, 3, LYNX3D_FB_ADDR_MASK, &s->z, val);
		s->written |= LYNX3D_W_Z;
		break;
	case LYNX3D_R_TEX1_ADDR:
		if (v & ~LYNX3D_TEX_FLUSH)
			return LYNX3D_REJECT(s, "texture 1 address flags 0x%x", v);
		ret = lynx3d_reloc(s, idx, chip->tex_shift, LYNX3D_TEX_ADDR_MASK,
				   &s->tex1, val);
		s->written |= LYNX3D_W_TEX1;
		break;
	case LYNX3D_R_TEX2_ADDR:
		if (v)
			return LYNX3D_REJECT(s, "texture 2 address flags 0x%x", v);
		ret = lynx3d_reloc(s, idx, chip->tex_shift, LYNX3D_TEX_ADDR_MASK,
				   &s->tex2, val);
		s->written |= LYNX3D_W_TEX2;
		break;
	default:
		return LYNX3D_REJECT(s, "register 0x%03x", reg);
	}
	s->draw_ok = false;
	return ret;
}

static int lynx3d_check_regs(struct lynx3d_submit *s, u32 reg, u32 *vals,
			     u32 n, u32 idx)
{
	u32 i;
	int ret;

	/* fog table / palette bursts are checked once */
	if (reg >= LYNX3D_REG_FOG_LUT && reg + 4 * (n - 1) <= LYNX3D_REG_FOG_LUT_LAST)
		return 0;
	for (i = 0; i < n; i++) {
		ret = lynx3d_check_reg(s, reg + 4 * i, &vals[i], idx + i);
		if (ret)
			return ret;
	}
	return 0;
}

/* ================================================================
 * Draw checks
 */

/*
 * Rows of pitch bytes from the address recorded in a, leaving one line
 * plus 2 KB of the bo: the engine draws past the surface border (vendor
 * README, D3D-NOTES.md "Targets")
 */
#define LYNX3D_DRAW_SLACK	2048

static int lynx3d_surface_rows(struct lynx3d_submit *s, const char *what,
			       const struct lynx3d_addr *a, u32 pitch,
			       u32 flags, u32 *rows)
{
	u64 room, r;
	int ret;

	if (!pitch)
		return LYNX3D_REJECT(s, "%s stride 0", what);
	ret = lynx3d_addr_room(s, what, a, flags, &room);
	if (ret)
		return ret;
	r = room > LYNX3D_DRAW_SLACK ? div_u64(room - LYNX3D_DRAW_SLACK, pitch) : 0;
	if (r < 2)
		return LYNX3D_REJECT(s, "%s bo %d: 0x%llx bytes for a pitch of %u",
				     what, a->bo, room, pitch);
	*rows = min_t(u64, r - 1, U32_MAX);
	/* the rows, the line and 2 KB the engine may draw beyond them */
	return lynx3d_split_check(s, what, lynx3d_addr_vram(s, a), lynx3d_addr_vram(s, a) +
				  min(room, (u64)r * pitch + LYNX3D_DRAW_SLACK));
}

/*
 * Vertex sets a draw command reads (CMD1 [2:0], databook chapter 25):
 * triangles all three; lines v0 / v1 (the vendor's line path,
 * sub_baa01850); points INFERRED, all three bounded
 */
static u32 lynx3d_draw_sets(u32 draw)
{
	switch (draw) {
	case LYNX3D_DRAW_LINE_Y:
	case LYNX3D_DRAW_LINE_X:
	case LYNX3D_DRAW_AA_LINE_Y:
	case LYNX3D_DRAW_AA_LINE_X:
		return LYNX3D_W_VTX(0) | LYNX3D_W_VTX(1);
	}
	return LYNX3D_W_VTX_ALL;
}

/* A texture chain of cmd0 at a inside its bo and on one side of the split */
static int lynx3d_check_texture(struct lynx3d_submit *s, const char *what,
				const struct lynx3d_addr *a, u32 cmd0)
{
	u64 room, extent = lynx3d_tex_extent(cmd0);
	int ret;

	ret = lynx3d_addr_room(s, what, a, LYNX3D_SUBMIT_BO_READ, &room);
	if (ret)
		return ret;
	if (!extent || extent > room)
		return LYNX3D_REJECT(s, "%s: 0x%08x needs 0x%llx, bo %d has 0x%llx",
				     what, cmd0, extent, a->bo, room);
	return lynx3d_split_check(s, what, lynx3d_addr_vram(s, a),
				  lynx3d_addr_vram(s, a) + extent);
}

/*
 * Bounds of the draw state, cached until a state register changes.  The
 * colour stride of DPRD8 is in pixels for the 16 bit formats and the byte
 * pitch for 8888, as the vendor programs it (D3D-NOTES.md "Targets"); Z
 * is 16 bit with its stride in pixels.
 */
static int lynx3d_draw_state(struct lynx3d_submit *s)
{
	const u32 need = LYNX3D_HW_CMD0 | LYNX3D_HW_CMD1;
	u32 cmd0 = s->hw.cmd0, cmd1 = s->hw.cmd1;
	u32 draw = LYNX3D_CMD1_DRAW(cmd1), fmt = LYNX3D_CMD1_FB_FMT(cmd1);
	u32 stride, xmax, ymax, zstride, rows, zrows, flags;
	int ret;

	if ((s->hw.known & need) != need)
		return LYNX3D_REJECT(s, "draw: command sets unknown (0x%x)", s->hw.known);
	if (draw == LYNX3D_DRAW_RSVD || fmt == 3)
		return LYNX3D_REJECT(s, "draw: CMD1 0x%08x", cmd1);
	if (!(s->written & LYNX3D_W_FB) || !(s->written & LYNX3D_W_STRIDES))
		return LYNX3D_REJECT(s, "draw: frame buffer not set in this submission");

	stride = LYNX3D_STRIDE_FB(s->strides);
	if (fmt == LYNX3D_FB_FMT_8888) {
		xmax = stride / 4;
		ret = lynx3d_surface_rows(s, "frame buffer", &s->fb, stride,
					  LYNX3D_SUBMIT_BO_WRITE, &rows);
	} else {
		xmax = stride;
		ret = lynx3d_surface_rows(s, "frame buffer", &s->fb, stride * 2,
					  LYNX3D_SUBMIT_BO_WRITE, &rows);
	}
	if (ret)
		return ret;
	if (!xmax)
		return LYNX3D_REJECT(s, "frame buffer stride %u", stride);
	ymax = rows;

	if (cmd0 & LYNX3D_CMD0_Z_ENABLE) {
		if (!(s->written & LYNX3D_W_Z))
			return LYNX3D_REJECT(s, "draw: Z buffer not set in this submission");
		zstride = LYNX3D_STRIDE_Z(s->strides);
		flags = LYNX3D_SUBMIT_BO_READ |
			(cmd0 & LYNX3D_CMD0_Z_UPDATE ? LYNX3D_SUBMIT_BO_WRITE : 0);
		ret = lynx3d_surface_rows(s, "Z", &s->z, zstride * 2, flags, &zrows);
		if (ret)
			return ret;
		xmax = min(xmax, zstride);
		ymax = min(ymax, zrows);
	}

	if (cmd0 & LYNX3D_CMD0_TEXTURE) {
		if (!(s->written & LYNX3D_W_TEX1))
			return LYNX3D_REJECT(s, "draw: texture 1 not set in this submission");
		ret = lynx3d_check_texture(s, "texture 1", &s->tex1, cmd0);
		if (ret)
			return ret;
	}

	s->sets = lynx3d_draw_sets(draw);
	s->swap_xy = draw == LYNX3D_DRAW_LINE_X || draw == LYNX3D_DRAW_AA_LINE_X;
	s->xlim = lynx3d_f32_bits(xmax);
	s->ylim = lynx3d_f32_bits(ymax);
	s->tex2_ok = false;
	s->draw_ok = true;
	return 0;
}

/*
 * Texture 2 of a two texture draw: base written in this submission, the
 * chain of CMD2 [23:20] / [19:16] (log2 width / height) with the mipmap
 * bit of CMD0 inside its bo; its format is not documented (INFERRED: as
 * texture 1), bounded as 32 bit texels
 */
static int lynx3d_check_tex2(struct lynx3d_submit *s)
{
	u32 cmd2 = s->hw.cmd2;
	int ret;

	if (!(s->hw.known & LYNX3D_HW_CMD2) || !(s->written & LYNX3D_W_TEX2))
		return LYNX3D_REJECT(s, "two texture draw: CMD2 or texture 2 base not set");
	ret = lynx3d_check_texture(s, "texture 2", &s->tex2, LYNX3D_CMD0_TEXTURE |
				   (s->hw.cmd0 & LYNX3D_CMD0_MIPMAP) |
				   ((cmd2 >> 20) & 0xf) << 4 | ((cmd2 >> 16) & 0xf));
	if (!ret)
		s->tex2_ok = true;
	return ret;
}

/* The vertex sets the draw command reads, as the setup engine sees them */
static int lynx3d_check_draw(struct lynx3d_submit *s, u32 go)
{
	u32 xlim, ylim, i;
	int ret;

	if (!s->draw_ok) {
		ret = lynx3d_draw_state(s);
		if (ret)
			return ret;
	}
	if (go & LYNX3D_GO_TWO_TEX && !s->tex2_ok) {
		ret = lynx3d_check_tex2(s);
		if (ret)
			return ret;
	}
	if ((s->written & s->sets) != s->sets)
		return LYNX3D_REJECT(s, "draw: vertex sets 0x%x of 0x%x loaded in this submission",
				     s->written / LYNX3D_W_VTX(0) & 7, s->sets / LYNX3D_W_VTX(0));
	/* X major lines hold y in the x registers */
	xlim = s->swap_xy ? s->ylim : s->xlim;
	ylim = s->swap_xy ? s->xlim : s->ylim;
	for (i = 0; i < 3; i++) {
		if (!(s->sets & LYNX3D_W_VTX(i)))
			continue;
		if (!lynx3d_coord_ok(s->vx[i], xlim) || !lynx3d_coord_ok(s->vy[i], ylim))
			return LYNX3D_REJECT(s, "draw: vertex %u at 0x%08x, 0x%08x outside 0x%08x, 0x%08x",
					     i, s->vx[i], s->vy[i], xlim, ylim);
	}
	s->nr_draws++;
	return 0;
}

static int lynx3d_check_verts(struct lynx3d_submit *s, u32 hdr, const u32 *data,
			      u32 avail, u32 *ndw)
{
	u32 vs = LYNX3D_VERTS_VS(hdr), fvf = LYNX3D_VERTS_FVF(hdr);
	u32 go = hdr & 0x3ff, per = lynx3d_fvf_dwords(fvf);
	u32 nv = vs == LYNX3D_VS_ALL ? 3 : 1, i, set;

	if (hdr & LYNX3D_VERTS_RSVD)
		return LYNX3D_REJECT(s, "vertex header 0x%08x", hdr);
	/* shading 1x and flat colour vertex 3 are reserved */
	if (go & 0x20 || (go & 0xc) == 0xc)
		return LYNX3D_REJECT(s, "vertex header 0x%08x: go 0x%x", hdr, go);
	if ((fvf & LYNX3D_FVF_TEX2 || go & LYNX3D_GO_TWO_TEX) && !s->ldev->tex2)
		return LYNX3D_REJECT(s, "vertex header 0x%08x: no texture 2", hdr);
	/* s2 / t2 only reach the chip in DMA vertex packets: no D3D register
	 * is known for them (databook vertex table)
	 */
	if (fvf & LYNX3D_FVF_TEX2 && !s->ldev->dma_active)
		return LYNX3D_REJECT(s, "vertex header 0x%08x: texture 2 coordinates need DMA", hdr);
	if (nv * per > avail)
		return LYNX3D_REJECT(s, "vertex packet 0x%08x truncated", hdr);

	/* DMA vertex layout: all three positions first */
	for (i = 0; i < nv; i++) {
		set = vs == LYNX3D_VS_ALL ? i : vs;
		s->vx[set] = data[i * 3];
		s->vy[set] = data[i * 3 + 1];
		s->written |= LYNX3D_W_VTX(set);
	}
	*ndw = nv * per;
	if (go & (LYNX3D_GO_XY | LYNX3D_GO_ALL))
		return lynx3d_check_draw(s, go);
	return 0;
}

/* ================================================================
 * 2D kernel packets (xf86-video-siliconmotion smi_xaa.c sequences)
 */

int lynx3d_kops_grow(struct lynx3d_submit *s)
{
	struct lynx3d_kop *k;
	u32 cap;

	if (s->nr_kops < s->kops_cap)
		return 0;
	cap = max(16u, s->kops_cap * 2);
	k = kvmalloc_array(cap, sizeof(*k), GFP_KERNEL);
	if (!k)
		return -ENOMEM;
	if (s->nr_kops)
		memcpy(k, s->kops, s->nr_kops * sizeof(*k));
	kvfree(s->kops);
	s->kops = k;
	s->kops_cap = cap;
	return 0;
}

static struct lynx3d_kop *lynx3d_kop_add(struct lynx3d_submit *s, u32 type)
{
	struct lynx3d_kop *k;

	if (lynx3d_kops_grow(s))
		return NULL;
	k = &s->kops[s->nr_kops++];
	memset(k, 0, sizeof(*k));
	k->type = type;
	return k;
}

/*
 * A 2D rectangle in video memory: pitch in bytes, base returned with the
 * rows folded in when the pitch keeps the base's 8 byte unit.  The
 * engine's base registers hold 20 bits of 8 bytes (DOC): the whole
 * rectangle stays below 8 MB.
 */
static int lynx3d_check_2d(struct lynx3d_submit *s, u32 bo, u32 offset,
			   u32 pitch, u32 cpp, u32 x, u32 *y, u32 w, u32 h,
			   u32 flags, u32 *base)
{
	struct lynx3d_submit_bo *sbo;
	u64 end;

	if (bo >= s->nr_user)
		return LYNX3D_REJECT(s, "2D bo index %u of %u", bo, s->nr_user);
	sbo = &s->bos[bo];
	if ((sbo->flags & flags) != flags || sbo->system)
		return LYNX3D_REJECT(s, "2D bo %u flags 0x%x%s", bo, sbo->flags,
				     sbo->system ? ", system memory" : "");
	if ((cpp != 1 && cpp != 2 && cpp != 4) || !pitch || pitch % cpp ||
	    pitch / cpp > LYNX3D_2D_MAX_DIM || offset % 16 || !w || !h ||
	    w > LYNX3D_2D_MAX_DIM || h > LYNX3D_2D_MAX_DIM ||
	    x >= LYNX3D_2D_MAX_X || x + w > LYNX3D_2D_MAX_X)
		return LYNX3D_REJECT(s, "2D bo %u: offset 0x%x pitch %u cpp %u %ux%u+%u",
				     bo, offset, pitch, cpp, w, h, x);

	end = (u64)offset + (u64)(*y + (u64)h - 1) * pitch + (u64)(x + w) * cpp;
	if (end > sbo->bo->tbo.base.size)
		return LYNX3D_REJECT(s, "2D bo %u: rows %u..%u beyond 0x%zx", bo,
				     *y, *y + h, sbo->bo->tbo.base.size);
	if (sbo->addr + end > LYNX3D_2D_MAX_BASE)
		return LYNX3D_REJECT(s, "2D bo %u: 0x%llx beyond the 2D engine's 8 MB",
				     bo, sbo->addr + end);
	if (lynx3d_split_check(s, "2D", sbo->addr + offset + (u64)*y * pitch,
			       sbo->addr + end))
		return -EINVAL;

	*base = sbo->addr + offset;
	if (pitch % 8 == 0) {
		*base += *y * pitch;
		*y = 0;
	} else if ((u64)*y + h > LYNX3D_2D_MAX_Y) {
		return LYNX3D_REJECT(s, "2D rows %u..%u, pitch %u", *y, *y + h, pitch);
	}
	return 0;
}

static int lynx3d_kpkt_fill(struct lynx3d_submit *s, const u32 *data)
{
	const struct drm_lynx3d_kpkt_fill *f = (const void *)data;
	struct lynx3d_kop *k;
	u32 y = f->y, base;
	int ret;

	if (f->pad)
		return LYNX3D_REJECT(s, "fill pad");
	ret = lynx3d_check_2d(s, f->bo, f->offset, f->pitch, f->cpp, f->x, &y,
			      f->width, f->height, LYNX3D_SUBMIT_BO_WRITE, &base);
	if (ret)
		return ret;

	k = lynx3d_kop_add(s, LYNX3D_KPKT_FILL);
	if (!k)
		return -ENOMEM;
	k->dst = base;
	k->dst_pitch = f->pitch / f->cpp;
	k->cpp = f->cpp;
	k->dx = f->x;
	k->dy = y;
	k->w = f->width;
	k->h = f->height;
	k->value = f->cpp == 4 ? f->value : f->value & ((1u << (8 * f->cpp)) - 1);
	return 0;
}

static int lynx3d_kpkt_blit(struct lynx3d_submit *s, const u32 *data)
{
	const struct drm_lynx3d_kpkt_blit *b = (const void *)data;
	u32 sy = b->src_y, dy = b->dst_y, sbase, dbase, top, x, w;
	bool same = b->src_bo == b->dst_bo && b->src_offset == b->dst_offset &&
		    b->src_pitch == b->dst_pitch;
	struct lynx3d_kop *k;
	int ret;

	if (b->pad)
		return LYNX3D_REJECT(s, "blit pad");

	if (same) {
		/* One base for both, the copy direction follows the overlap */
		top = min(sy, dy);
		x = min(b->src_x, b->dst_x);
		w = max(b->src_x, b->dst_x) + b->width - x;
		sy -= top;
		dy -= top;
		if (b->width > LYNX3D_2D_MAX_DIM || b->height > LYNX3D_2D_MAX_DIM)
			return LYNX3D_REJECT(s, "blit %ux%u", b->width, b->height);
		ret = lynx3d_check_2d(s, b->src_bo, b->src_offset, b->src_pitch,
				      b->cpp, x, &top, w, max(sy, dy) + b->height,
				      LYNX3D_SUBMIT_BO_READ | LYNX3D_SUBMIT_BO_WRITE,
				      &sbase);
		dbase = sbase;
		sy += top;
		dy += top;
	} else {
		ret = lynx3d_check_2d(s, b->src_bo, b->src_offset, b->src_pitch,
				      b->cpp, b->src_x, &sy, b->width, b->height,
				      LYNX3D_SUBMIT_BO_READ, &sbase);
		if (!ret)
			ret = lynx3d_check_2d(s, b->dst_bo, b->dst_offset,
					      b->dst_pitch, b->cpp, b->dst_x, &dy,
					      b->width, b->height,
					      LYNX3D_SUBMIT_BO_WRITE, &dbase);
		if (!ret && b->src_bo == b->dst_bo) {
			u64 s0 = b->src_offset, d0 = b->dst_offset;
			u64 s1 = s0 + (u64)(b->src_y + b->height) * b->src_pitch;
			u64 d1 = d0 + (u64)(b->dst_y + b->height) * b->dst_pitch;

			if (s0 < d1 && d0 < s1)
				return LYNX3D_REJECT(s, "blit overlap of two surfaces");
		}
	}
	if (ret)
		return ret;
	/* Lynx3D: source and destination on one side of the memory split */
	if (s->ldev->chip->mem_split &&
	    (sbase >= s->ldev->chip->mem_split) != (dbase >= s->ldev->chip->mem_split))
		return LYNX3D_REJECT(s, "blit 0x%x -> 0x%x across the memory split", sbase, dbase);

	k = lynx3d_kop_add(s, LYNX3D_KPKT_BLIT);
	if (!k)
		return -ENOMEM;
	k->src = sbase;
	k->dst = dbase;
	k->src_pitch = b->src_pitch / b->cpp;
	k->dst_pitch = b->dst_pitch / b->cpp;
	k->cpp = b->cpp;
	k->sx = b->src_x;
	k->sy = sy;
	k->dx = b->dst_x;
	k->dy = dy;
	k->w = b->width;
	k->h = b->height;
	k->r2l = same && (dy > sy || (dy == sy && b->dst_x > b->src_x));
	return 0;
}

/* VPR0C holds 22 (0720) / 20 (0820) bits of 8 bytes; the X driver aligns
 * the Lynx3D series start address to 16 bytes (smilynx_crtc.c)
 */
static int lynx3d_kpkt_flip(struct lynx3d_submit *s, const u32 *data)
{
	const struct drm_lynx3d_kpkt_flip *f = (const void *)data;
	struct lynx3d_submit_bo *sbo;
	struct lynx3d_kop *k;
	u32 addr;
	int ret;

	if (!s->master)
		return LYNX3D_REJECT(s, "flip without being DRM master");
	if (s->flip.bo)
		return LYNX3D_REJECT(s, "second flip in one submission");
	if (f->pad || f->flags & ~LYNX3D_FLIP_NOVSYNC || f->bo >= s->nr_user ||
	    f->offset % 16 || !f->pitch || !f->height)
		return LYNX3D_REJECT(s, "flip bo %u offset 0x%x pitch %u height %u flags 0x%x",
				     f->bo, f->offset, f->pitch, f->height, f->flags);
	sbo = &s->bos[f->bo];
	addr = sbo->addr + f->offset;
	if (!(sbo->flags & LYNX3D_SUBMIT_BO_READ) || sbo->system ||
	    (u64)f->offset + (u64)f->pitch * f->height > sbo->bo->tbo.base.size ||
	    addr % 16 || (addr >> 3) & ~s->ldev->chip->flip_addr_mask)
		return LYNX3D_REJECT(s, "flip image outside bo %u", f->bo);

	k = lynx3d_kop_add(s, LYNX3D_KPKT_FLIP);
	if (!k)
		return -ENOMEM;
	s->flip.bo = sbo->bo;
	s->flip.addr = addr;
	s->flip.flags = f->flags;
	ret = lynx3d_flip_prepare(s->ldev, &s->flip);
	if (ret)
		s->flip.bo = NULL;
	return ret;
}

/* ================================================================
 * Upload
 */

static int lynx3d_kpkt_upload(struct lynx3d_submit *s, const u32 *data)
{
	const struct drm_lynx3d_kpkt_upload *u = (const void *)data;
	struct lynx3d_submit_bo *src, *dst;
	struct lynx3d_kop *k;
	int ret;

	if (u->pad || u->src_bo >= s->nr_user || u->dst_bo >= s->nr_user ||
	    u->src_offset % 16 || u->dst_offset % 16 || !u->size || u->size % 16)
		return LYNX3D_REJECT(s, "upload bo %u + 0x%x -> bo %u + 0x%x, 0x%x bytes",
				     u->src_bo, u->src_offset, u->dst_bo, u->dst_offset,
				     u->size);
	src = &s->bos[u->src_bo];
	dst = &s->bos[u->dst_bo];
	if (!(src->flags & LYNX3D_SUBMIT_BO_READ) ||
	    !(dst->flags & LYNX3D_SUBMIT_BO_WRITE) || dst->system ||
	    (u64)u->src_offset + u->size > src->bo->tbo.base.size ||
	    (u64)u->dst_offset + u->size > dst->bo->tbo.base.size ||
	    (src->bo == dst->bo && u->src_offset < u->dst_offset + u->size &&
	     u->dst_offset < u->src_offset + u->size))
		return LYNX3D_REJECT(s, "upload bo %u -> bo %u: flags, bounds or overlap",
				     u->src_bo, u->dst_bo);
	ret = lynx3d_split_check(s, "upload", (u64)dst->addr + u->dst_offset,
				 (u64)dst->addr + u->dst_offset + u->size);
	if (ret)
		return ret;

	k = lynx3d_kop_add(s, LYNX3D_KPKT_UPLOAD);
	if (!k)
		return -ENOMEM;
	k->src_bo = src->bo;
	k->dst_bo = dst->bo;
	k->src_off = u->src_offset;
	k->dst_off = u->dst_offset;
	k->dst = dst->addr + u->dst_offset;
	k->size = u->size;
	k->src_system = src->system;
	return 0;
}

/* ================================================================
 * Motion compensation (MC-NOTES.md section 3)
 */

#define LYNX3D_MC_A_MC		0x8000
#define LYNX3D_MC_A_RSVD	0x4000
#define LYNX3D_MC_A_ISL		0x2000
#define LYNX3D_MC_A_IM8		0x1000
#define LYNX3D_MC_A_MRD		0x0800
#define LYNX3D_MC_A_IMM		0x0400
#define LYNX3D_MC_A_MWR		0x0100
#define LYNX3D_MC_B_RSVD	0xc0c0
#define LYNX3D_MC_B_HSIZE(b)	(((b) >> 9) & 0x1f)
#define LYNX3D_MC_B_HHP		0x0100
#define LYNX3D_MC_B_VSIZE(b)	(((b) >> 1) & 0x1f)
#define LYNX3D_MC_B_VHP		0x0001
#define LYNX3D_MC_FLUSH_B	0x2000
#define LYNX3D_MC_ADDR_RSVD	0xe000	/* D / F words */
#define LYNX3D_MC_STEP2		0x1000	/* RVS / WVS */
#define LYNX3D_MC_PLANE_Y	0
#define LYNX3D_MC_PLANE_CBCR	3

struct lynx3d_mc_check {
	const struct drm_lynx3d_kpkt_mc *m;
	u32 bound;		/* slots with a picture */
	u32 rd, wr;		/* slots readable / writable */
};

/* C / D or E / F: a rectangle of w pels and h lines in a bound slot's plane */
static int lynx3d_mc_rect(struct lynx3d_submit *s, const struct lynx3d_mc_check *c,
			  u16 cw, u16 dw, u32 w, u32 h, bool write)
{
	u32 slot = cw >> 14, plane = (cw >> 12) & 3, x = cw & 0xfff, y = dw & 0xfff;
	u32 step = dw & LYNX3D_MC_STEP2 ? 2 : 1, pw = c->m->width, ph = c->m->height;

	if (dw & LYNX3D_MC_ADDR_RSVD)
		return LYNX3D_REJECT(s, "MC address word 0x%04x", dw);
	if (!((write ? c->wr : c->rd) & 1u << slot))
		return LYNX3D_REJECT(s, "MC %s slot %u (0x%04x 0x%04x) not bound for it",
				     write ? "write" : "read", slot, cw, dw);
	if (plane == LYNX3D_MC_PLANE_CBCR) {
		/* x in Cb / Cr pairs, width bytes per line, half the lines */
		x *= 2;
		ph /= 2;
	} else if (plane != LYNX3D_MC_PLANE_Y) {
		return LYNX3D_REJECT(s, "MC plane %u (no Cb / Cr slot registers)", plane);
	}
	if (x + w > pw || y + (h - 1) * step >= ph)
		return LYNX3D_REJECT(s, "MC rectangle %ux%u at %u,%u step %u outside %ux%u",
				     w, h, x, y, step, pw, ph);
	return 0;
}

/* The instruction words; idct_bytes the immediate data they take */
static int lynx3d_mc_icmd(struct lynx3d_submit *s, const struct lynx3d_mc_check *c,
			  const u32 *dw, u32 ndw, u64 *idct_bytes)
{
	u32 nw = 2 * ndw, i = 0, hs, vs, need;
	u16 a, b;
	int ret;

#define W(n)	((u16)(dw[(n) / 2] >> ((n) % 2 * 16)))
	*idct_bytes = 0;
	while (i < nw) {
		if (nw - i < 2)
			return LYNX3D_REJECT(s, "MC instruction truncated at word %u", i);
		a = W(i);
		b = W(i + 1);
		if (!(a & LYNX3D_MC_A_MC)) {
			if (a || b != LYNX3D_MC_FLUSH_B)
				return LYNX3D_REJECT(s, "MC controller command 0x%04x 0x%04x", a, b);
			i += 2;
			continue;
		}
		hs = LYNX3D_MC_B_HSIZE(b);
		vs = LYNX3D_MC_B_VSIZE(b);
		if (a & (LYNX3D_MC_A_RSVD | LYNX3D_MC_A_ISL) || b & LYNX3D_MC_B_RSVD)
			return LYNX3D_REJECT(s, "MC instruction 0x%04x 0x%04x", a, b);
		if (a & (LYNX3D_MC_A_MRD | LYNX3D_MC_A_MWR) ?
		    (hs != 8 && hs != 16) || (vs != 4 && vs != 8) : hs > 16 || vs > 8)
			return LYNX3D_REJECT(s, "MC rectangle %ux%u (0x%04x 0x%04x)", hs, vs, a, b);
		need = 2 + (a & LYNX3D_MC_A_MRD ? 2 : 0) + (a & LYNX3D_MC_A_MWR ? 2 : 0);
		if (nw - i < need)
			return LYNX3D_REJECT(s, "MC instruction truncated at word %u", i);
		i += 2;
		if (a & LYNX3D_MC_A_MRD) {
			/* half pel reads take one more pel / line */
			ret = lynx3d_mc_rect(s, c, W(i), W(i + 1),
					     hs + (b & LYNX3D_MC_B_HHP ?
						   (((W(i) >> 12) & 3) == LYNX3D_MC_PLANE_CBCR ? 2 : 1) : 0),
					     vs + (b & LYNX3D_MC_B_VHP ? 1 : 0), false);
			if (ret)
				return ret;
			i += 2;
		}
		if (a & LYNX3D_MC_A_MWR) {
			ret = lynx3d_mc_rect(s, c, W(i), W(i + 1), hs, vs, true);
			if (ret)
				return ret;
			i += 2;
		}
		/* immediate data of the coded blocks, in whole 64 bit units */
		if (a & LYNX3D_MC_A_IMM) {
			need = lynx3d_mc_imm_bytes(a, b);
			if (!need || need % 8)
				return LYNX3D_REJECT(s, "MC immediate data of %u bytes", need);
			*idct_bytes += need;
		}
	}
#undef W
	return 0;
}

static int lynx3d_kpkt_mc(struct lynx3d_submit *s, const u32 *data, u32 ndw, u32 pos)
{
	const struct drm_lynx3d_kpkt_mc *m = (const void *)data;
	const u32 hdr_dw = sizeof(*m) / 4;
	struct lynx3d_mc_check c = { .m = m };
	struct lynx3d_kop *k;
	u64 idct_bytes, end;
	u32 i, addr;
	int ret;

	if (!s->ldev->mc)
		return LYNX3D_REJECT(s, "no motion compensation (LYNX3D_PARAM_MC 0)");
	if (ndw < hdr_dw || m->flags || (u64)hdr_dw + m->nr_icmd + m->nr_idct != ndw ||
	    !m->pitch || m->pitch % 16 || m->pitch >> 4 > 0x1ff || m->width < 2 ||
	    m->width % 2 || m->width > m->pitch || m->width > 4096 || !m->height ||
	    m->height % 2 || m->height > 4096)
		return LYNX3D_REJECT(s, "MC packet: %u dwords, pitch %u, %ux%u, %u + %u data",
				     ndw, m->pitch, m->width, m->height, m->nr_icmd, m->nr_idct);

	k = lynx3d_kop_add(s, LYNX3D_KPKT_MC);
	if (!k)
		return -ENOMEM;
	for (i = 0; i < LYNX3D_MC_SLOTS; i++) {
		const struct drm_lynx3d_mc_slot *sl = &m->slot[i];
		struct lynx3d_submit_bo *sbo;

		k->slot[i] = ~0u;
		if (sl->bo == LYNX3D_NO_BO)
			continue;
		if (sl->bo >= s->nr_user)
			return LYNX3D_REJECT(s, "MC slot %u bo %u of %u", i, sl->bo, s->nr_user);
		sbo = &s->bos[sl->bo];
		addr = sbo->addr + sl->offset;
		/* Y pitch x height, then CbCr pitch x height / 2 */
		end = (u64)sl->offset + (u64)m->pitch * m->height * 3 / 2;
		if (sbo->system || sl->offset % 8 || end > sbo->bo->tbo.base.size ||
		    sbo->addr + end > LYNX3D_2D_MAX_BASE)
			return LYNX3D_REJECT(s, "MC slot %u: bo %u offset 0x%x", i, sl->bo,
					     sl->offset);
		ret = lynx3d_split_check(s, "MC picture", addr, sbo->addr + end);
		if (ret)
			return ret;
		c.bound |= 1u << i;
		if (sbo->flags & LYNX3D_SUBMIT_BO_READ)
			c.rd |= 1u << i;
		if (sbo->flags & LYNX3D_SUBMIT_BO_WRITE)
			c.wr |= 1u << i;
		k->slot[i] = addr;
	}
	ret = lynx3d_mc_icmd(s, &c, data + hdr_dw, m->nr_icmd, &idct_bytes);
	if (ret)
		return ret;
	if (idct_bytes != (u64)m->nr_idct * 4)
		return LYNX3D_REJECT(s, "MC immediate data: instructions take %llu bytes, %u given",
				     idct_bytes, m->nr_idct * 4);

	k->dst_pitch = m->pitch;
	k->w = m->width;
	k->h = m->height;
	k->icmd = pos + 1 + hdr_dw;
	k->nr_icmd = m->nr_icmd;
	k->idct = k->icmd + m->nr_icmd;
	k->nr_idct = m->nr_idct;
	return 0;
}

static int lynx3d_kpkt(struct lynx3d_submit *s, u32 hdr, const u32 *data, u32 pos)
{
	u32 type = LYNX3D_KPKT_TYPE(hdr), ndw = LYNX3D_KPKT_NDW(hdr);

	switch (type) {
	case LYNX3D_KPKT_FILL:
		if (ndw != sizeof(struct drm_lynx3d_kpkt_fill) / 4)
			break;
		return lynx3d_kpkt_fill(s, data);
	case LYNX3D_KPKT_BLIT:
		if (ndw != sizeof(struct drm_lynx3d_kpkt_blit) / 4)
			break;
		return lynx3d_kpkt_blit(s, data);
	case LYNX3D_KPKT_FLIP:
		if (ndw != sizeof(struct drm_lynx3d_kpkt_flip) / 4)
			break;
		return lynx3d_kpkt_flip(s, data);
	case LYNX3D_KPKT_UPLOAD:
		if (ndw != sizeof(struct drm_lynx3d_kpkt_upload) / 4)
			break;
		return lynx3d_kpkt_upload(s, data);
	case LYNX3D_KPKT_MC:
		return lynx3d_kpkt_mc(s, data, ndw, pos);
	}
	return LYNX3D_REJECT(s, "kernel packet 0x%08x", hdr);
}

/* ================================================================
 * Stream parser
 */

/* Hardware state as left by the previous submission, no addresses yet */
void lynx3d_parse_init(struct lynx3d_submit *s, const struct lynx3d_hw_state *hw)
{
	s->hw = *hw;
	s->strides = 0;
	s->written = 0;
	s->fb.bo = LYNX3D_ADDR_UNSET;
	s->z.bo = LYNX3D_ADDR_UNSET;
	s->tex1.bo = LYNX3D_ADDR_UNSET;
	s->tex2.bo = LYNX3D_ADDR_UNSET;
	memset(s->vx, 0, sizeof(s->vx));
	memset(s->vy, 0, sizeof(s->vy));
	s->draw_ok = false;
	s->next_reloc = 0;
	s->nr_kops = 0;
	s->nr_draws = 0;
	memset(&s->flip, 0, sizeof(s->flip));
}

/* Validates and patches cmds in place; nothing is written to the chip */
int lynx3d_parse(struct lynx3d_submit *s, u32 *cmds, u32 ndw)
{
	u32 pos = 0, hdr, n, avail;
	int ret;

	while (pos < ndw) {
		hdr = cmds[pos];
		avail = ndw - pos - 1;
		if (hdr & LYNX3D_PKT_CTL_MASK)
			return LYNX3D_REJECT(s, "packet 0x%08x at %u: DMA control bits",
					     hdr, pos);

		switch (LYNX3D_PKT_TYPE(hdr)) {
		case LYNX3D_PKT_REGS:
			n = LYNX3D_REGS_COUNT(hdr);
			if (!n || n > avail || LYNX3D_REGS_REG(hdr) & 3)
				return LYNX3D_REJECT(s, "register packet 0x%08x at %u",
						     hdr, pos);
			ret = lynx3d_check_regs(s, LYNX3D_REGS_REG(hdr), &cmds[pos + 1],
						n, pos + 1);
			break;
		case LYNX3D_PKT_VERTS:
			ret = lynx3d_check_verts(s, hdr, &cmds[pos + 1], avail, &n);
			break;
		case LYNX3D_PKT_KERNEL:
			n = LYNX3D_KPKT_NDW(hdr);
			if (hdr & 0x0f000000 || n > avail)
				return LYNX3D_REJECT(s, "kernel packet 0x%08x at %u", hdr, pos);
			ret = lynx3d_kpkt(s, hdr, &cmds[pos + 1], pos);
			break;
		default:
			return LYNX3D_REJECT(s, "packet 0x%08x at %u", hdr, pos);
		}
		if (ret)
			return ret;
		pos += 1 + n;
	}

	if (s->next_reloc != s->nr_relocs)
		return LYNX3D_REJECT(s, "relocation %u at dword %u unused",
				     s->next_reloc, s->relocs[s->next_reloc].dword);
	return 0;
}
