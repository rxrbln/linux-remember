// SPDX-License-Identifier: GPL-2.0
/*
 * Command stream validation of the SiS 310 family render driver.
 *
 * User space builds the vendor ICD's queue packets itself (3D register
 * writes, bursts, vertex data); the kernel checks every register against
 * the family's whitelist, patches the address registers from the
 * relocation list, bounds every draw by the colour, Z and texture buffer
 * objects and expands the 2D kernel packets into the X driver's register
 * sequences.  Validated packets go straight into the command queue at its
 * software write pointer, published only once the whole submission passed.
 * Kept free of submission plumbing for the host test tools/sis315/parse-test.c.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include "sis315_submit.h"
#include "sis315_flip.h"

/* ================================================================
 * Register shadow
 */

void sis315_hw_track(const struct sis315_family *f, struct sis315_hw_state *hw,
		     u32 reg, u32 val)
{
	u32 e = sis315_reg_entry(f, reg);

	if (SIS315_REG_TRACKED(SIS315_REG_CLASS(e)))
		hw->dw[SIS315_REG_SLOT(e)] = val;
}

static void sis315_track(struct sis315_submit *s, u32 e, u32 v)
{
	if (s->hw.dw[SIS315_REG_SLOT(e)] != v) {
		s->hw.dw[SIS315_REG_SLOT(e)] = v;
		s->draw_ok = false;
	}
}

/* ================================================================
 * Queue output
 */

static __always_inline int sis315_out_room(struct sis315_submit *s, u32 bytes)
{
	if (likely(s->q.len + bytes <= s->q.avail))
		return 0;
	return sis315_queue_reserve(s->sdev, &s->q, bytes);
}

/* Every 3D header on an even dword: one NIL like the ICD's Check_64Boundary,
 * kernel packet expansions change the parity of the client stream
 */
static __always_inline void sis315_out_even(struct sis315_submit *s)
{
	if (s->q.len & 4)
		sis315_q_put(&s->q, SIS315_NIL);
}

/* ================================================================
 * Relocations and buffer bounds
 */

/* Resolves the relocation of value dword idx into a video memory address */
static int sis315_reloc(struct sis315_submit *s, u32 idx, bool texture,
			struct sis315_addr *a, u32 *addr)
{
	const struct drm_sis315_reloc *r;
	struct sis315_submit_bo *sbo;
	u32 bo;

	if (s->next_reloc >= s->nr_relocs ||
	    s->relocs[s->next_reloc].dword != idx)
		return SIS315_REJECT(s, "address dword %u without relocation", idx);
	r = &s->relocs[s->next_reloc++];

	bo = r->bo;
	if (bo == SIS315_NO_BO) {
		if (!texture || r->offset)
			return SIS315_REJECT(s, "dword %u: scratch bo use", idx);
		bo = s->nr_user;
	} else if (bo >= s->nr_user) {
		return SIS315_REJECT(s, "dword %u: bo index %u of %u", idx, bo,
				     s->nr_user);
	}
	sbo = &s->bos[bo];
	if (r->offset >= sbo->bo->tbo.base.size || (sbo->addr + r->offset) % 16)
		return SIS315_REJECT(s, "dword %u: bo %u offset 0x%x", idx, bo,
				     r->offset);

	a->bo = bo;
	a->offset = r->offset;
	*addr = sbo->addr + r->offset;
	return 0;
}

/* extent bytes from the address recorded in a lie in its bo */
static int sis315_check_extent(struct sis315_submit *s, const char *what,
			       const struct sis315_addr *a, u64 extent, u32 flags)
{
	struct sis315_submit_bo *sbo;

	if (a->bo == SIS315_ADDR_UNSET)
		return SIS315_REJECT(s, "%s address not set in this submission", what);
	sbo = &s->bos[a->bo];
	if (a->bo < s->nr_user && !(sbo->flags & flags))
		return SIS315_REJECT(s, "%s bo %d flags 0x%x, need 0x%x", what,
				     a->bo, sbo->flags, flags);
	if (!extent || a->offset + extent > sbo->bo->tbo.base.size)
		return SIS315_REJECT(s, "%s bo %d: 0x%x + 0x%llx beyond 0x%zx",
				     what, a->bo, a->offset, extent,
				     sbo->bo->tbo.base.size);
	return 0;
}

/* ================================================================
 * Coarse Z (3D-NOTES.md "Coarse Z"): ICD mode 1 of the 315 class, one 8
 * byte entry per 8x4 pixel block, modes 3 / 4 and the 330 path refused
 */

static bool sis315_cz_mode_ok(const struct sis315_family *f, u32 v)
{
	u32 cz = v & SIS315_8A84_CZ_MASK;

	if (!cz)
		return true;
	return f->coarse_z && (cz == SIS315_8A84_CZ_MODE1 ||
			       cz == (SIS315_8A84_CZ_MODE1 | SIS315_8A84_CZ_ZWRITE));
}

/* The 8a9c grid and the blocks up to x / y max in the coarse Z bo of this
 * submission (the ICD's 3D clear clips one pixel beyond its grid)
 */
static int sis315_check_cz(struct sis315_submit *s, u32 xmax, u32 ymax)
{
	u32 grid = s->hw.r8a9c, pitch = SIS315_CZ_PITCH(s->hw.r8a98);
	u32 bw = SIS315_CZ_BLOCKS_W(grid), bh = SIS315_CZ_BLOCKS_H(grid);
	u64 extent;

	if (!bw || !bh || pitch < bw * SIS315_CZ_ENTRY)
		return SIS315_REJECT(s, "coarse Z grid 0x%x pitch %u", grid, pitch);
	extent = max((u64)(bh - 1) * pitch + bw * SIS315_CZ_ENTRY,
		     (u64)(ymax / SIS315_CZ_BLOCK_H) * pitch +
		     (xmax / SIS315_CZ_BLOCK_W + 1) * SIS315_CZ_ENTRY);
	return sis315_check_extent(s, "coarse Z", &s->cz, extent,
				   SIS315_SUBMIT_BO_WRITE);
}

/* ================================================================
 * Register writes
 */

static int sis315_check_reg(struct sis315_submit *s, u32 reg, u32 *val, u32 idx)
{
	struct sis315_device *sdev = s->sdev;
	u32 v = *val, addr, off, stage, level, e;
	int ret;

	e = sis315_reg_entry(sdev->fam, reg);
	switch (SIS315_REG_CLASS(e)) {
	case SIS315_R_FREE:
		return 0;
	case SIS315_R_TRACK:
		sis315_track(s, e, v);
		return 0;
	case SIS315_R_SHADOW:
		s->hw.dw[SIS315_REG_SLOT(e)] = v;
		return 0;
	case SIS315_R_ZERO:
		if (v)
			return SIS315_REJECT(s, "reg 0x%x = 0x%x, only 0", reg, v);
		return 0;
	case SIS315_R_ENDLIST:
		if (v != sdev->fam->endlist_val)
			return SIS315_REJECT(s, "end of list 0x%x", v);
		return 0;
	case SIS315_R_PRIMEND:
		if (v != SIS315_PRIMEND_VAL)
			return SIS315_REJECT(s, "primitive end 0x%x", v);
		return 0;
	case SIS315_R_8A84:
		if (!sis315_cz_mode_ok(sdev->fam, v))
			return SIS315_REJECT(s, "8a84 = 0x%x", v);
		sis315_track(s, e, v);
		return 0;
	case SIS315_R_CZ_ADDR:
		if (v)
			return SIS315_REJECT(s, "coarse Z address flags 0x%x", v);
		ret = sis315_reloc(s, idx, false, &s->cz, &addr);
		if (ret)
			return ret;
		*val = addr;
		s->draw_ok = false;
		return 0;
	case SIS315_R_CZ_PITCH:
		if (!SIS315_CZ_PITCH(v) ||
		    v != (SIS315_CZ_PITCH(v) << 14 | SIS315_CZ_PITCH(v)))
			return SIS315_REJECT(s, "coarse Z pitch 0x%x", v);
		sis315_track(s, e, v);
		return 0;
	case SIS315_R_CZ_CLEAR:
		if (v != SIS315_CZ_CLEAR_VAL ||
		    (s->hw.r8a84 & SIS315_8A84_CZ_MASK) !=
		    (SIS315_8A84_CZ_MODE1 | SIS315_8A84_CZ_ZWRITE))
			return SIS315_REJECT(s, "coarse Z clear 0x%x, 8a84 0x%x",
					     v, s->hw.r8a84);
		return sis315_check_cz(s, 0, 0);
	case SIS315_R_TEXFILTER:
		if (v & SIS315_TEX_AGP_LEVELS)
			return SIS315_REJECT(s, "AGP texture level 0x%x", v);
		return 0;
	case SIS315_R_COLOR_ADDR:
		if (v && v != SIS315_COLOR_ADDR_FLAGS)
			return SIS315_REJECT(s, "colour address flags 0x%x", v);
		ret = sis315_reloc(s, idx, false, &s->color, &addr);
		if (ret)
			return ret;
		*val = v | addr >> 1;
		s->draw_ok = false;
		return 0;
	case SIS315_R_Z_ADDR:
		if (v && v != SIS315_Z_ADDR_FLAGS)
			return SIS315_REJECT(s, "Z address flags 0x%x", v);
		ret = sis315_reloc(s, idx, false, &s->z, &addr);
		if (ret)
			return ret;
		*val = v | addr >> 2;
		s->draw_ok = false;
		return 0;
	case SIS315_R_VB_ADDR:
		if (v)
			return SIS315_REJECT(s, "vertex buffer address flags 0x%x", v);
		ret = sis315_reloc(s, idx, false, &s->vb, &addr);
		if (ret)
			return ret;
		*val = addr;
		return 0;
	case SIS315_R_VB_CTL:
		if (v != SIS315_VB_CTL_INDEXED)
			return SIS315_REJECT(s, "8ac8 = 0x%x", v);
		s->hw.dw[SIS315_REG_SLOT(e)] = v;
		return 0;
	case SIS315_R_VB_MODE:
		if (v > SIS315_VB_MODE_INDEXED)
			return SIS315_REJECT(s, "8ad0 = 0x%x", v);
		s->hw.dw[SIS315_REG_SLOT(e)] = v;
		return 0;
	case SIS315_R_TEX_ADDR:
		if (v)
			return SIS315_REJECT(s, "texture address flags 0x%x", v);
		off = reg - SIS315_REG_TEX_STAGE(0);
		stage = off / SIS315_TEX_STAGE_SIZE;
		level = (off % SIS315_TEX_STAGE_SIZE - 0x18) / 4;
		ret = sis315_reloc(s, idx, true, &s->tex[stage][level], &addr);
		if (ret)
			return ret;
		*val = addr;
		s->draw_ok = false;
		return 0;
	}
	return SIS315_REJECT(s, "register 0x%x", reg);
}

/* ================================================================
 * Draw checks
 */

static int sis315_clip(struct sis315_submit *s, u32 *xmax, u32 *ymax)
{
	u32 x = s->hw.r8b68, y = s->hw.r8b64;

	if ((x | y) & SIS315_CLIP_RSVD ||
	    SIS315_CLIP_MIN(x) > SIS315_CLIP_MAX(x) ||
	    SIS315_CLIP_MIN(y) > SIS315_CLIP_MAX(y))
		return SIS315_REJECT(s, "clip 0x%x 0x%x", x, y);
	*xmax = SIS315_CLIP_MAX(x);
	*ymax = SIS315_CLIP_MAX(y);
	return 0;
}

/* ================================================================
 * Memory layouts (TILING-NOTES.md): Morton textures, one 8a84 bit for all
 * stages on the 315 class, bits 21 / 9 / 7 / 5 per stage on the 330 class
 * (D3D HAL); Z swizzle (8a84 bit 12) with Z in whole 8x4 blocks
 */
#define SIS315_8A84_TEX_SWIZZLE	0x00200000
#define SIS315_8A84_Z_SWIZZLE	0x00001000
#define SIS315_ZSWZ_BLOCK_W	8
#define SIS315_ZSWZ_BLOCK_H	4

static bool sis315_tex_swizzled(const struct sis315_submit *s, u32 st)
{
	static const u32 bits_330[SIS315_TEX_STAGES] = {
		0x00200000, 0x00000200, 0x00000080, 0x00000020 };

	if (s->sdev->fam->family == SIS315_FAMILY_330)
		return s->hw.r8a84 & bits_330[st];
	return s->hw.r8a84 & SIS315_8A84_TEX_SWIZZLE;
}

/* Bytes of a Morton element: DXT 4x4 block, 16 bit formats, else at most 4 */
static u32 sis315_tex_elem(u32 fmt)
{
	if (fmt == SIS315_TEX_FMT_DXT1)
		return 8;
	if (fmt > SIS315_TEX_FMT_DXT1 && fmt <= SIS315_TEX_FMT_DXT5)
		return 16;
	if (fmt >= 0x60 && fmt <= 0x63)
		return 2;
	return 4;
}

/* Level l pitch code e << 9 | m (pitch m << e), even levels in [31:16];
 * code 0 (ICD stipple texture) repeats one row.  -1 for reserved bits
 */
static s64 sis315_tex_pitch(const u32 *st, u32 l)
{
	u32 v = st[18 + l / 2];

	v = (l & 1) ? v & 0xffff : v >> 16;
	if (v & 0xe000)
		return -1;
	return (v & 0x1ff) << ((v >> 9) & 0xf);
}

/* 8b00 [14:12] counts the stages in use (one 0x16a1, two 0x26a1 traced),
 * bits 9/10 alone (stipple) use stage 0
 */
static int sis315_check_textures(struct sis315_submit *s)
{
	u32 n = SIS315_EN_STAGES(s->hw.r8b00), st, l, levels, w, h, rows, fmt;
	u64 extent, cols;
	s64 pitch;
	bool dxt, swz;
	int ret;

	if (n > SIS315_TEX_STAGES)
		return SIS315_REJECT(s, "8b00 0x%x: %u texture stages", s->hw.r8b00, n);
	for (st = 0; st < max(n, 1u); st++) {
		const u32 *r = s->hw.stage[st];

		levels = ((r[0] >> 8) & 0xf) + 1;
		w = (r[2] >> 12) & 0xfff;
		h = r[2] & 0xfff;
		fmt = SIS315_TEX_FMT(r[0]);
		dxt = fmt >= SIS315_TEX_FMT_DXT1 && fmt <= SIS315_TEX_FMT_DXT5;
		/* 3D and cube textures address more than the level list */
		if (levels > SIS315_TEX_LEVELS || !h || r[0] & SIS315_TEX_TYPE_MASK)
			return SIS315_REJECT(s, "stage %u: 0x%x, %u levels, height %u",
					     st, r[0], levels, h);
		/* The vendor swizzles power of two sizes only */
		swz = sis315_tex_swizzled(s, st);
		if (swz && (!w || (w & (w - 1)) || (h & (h - 1))))
			return SIS315_REJECT(s, "stage %u: swizzled %ux%u", st, w, h);
		for (l = 0; l < levels; l++) {
			pitch = sis315_tex_pitch(r, l);
			if (pitch < 0)
				return SIS315_REJECT(s, "stage %u level %u pitch code",
						     st, l);
			rows = max(h >> l, 1u);
			if (dxt)
				rows = DIV_ROUND_UP(rows, 4);
			/* The last row up to 4 bytes per texel of the level width */
			extent = (u64)(rows - 1) * pitch +
				 max_t(u64, pitch, 4 * max(w >> l, 1u));
			/* Morton: all elements of the level, no pitch */
			if (swz) {
				cols = max(w >> l, 1u);
				if (dxt)
					cols = DIV_ROUND_UP(cols, 4);
				extent = max_t(u64, extent,
					       cols * rows * sis315_tex_elem(fmt));
			}
			ret = sis315_check_extent(s, "texture", &s->tex[st][l],
						  extent, SIS315_SUBMIT_BO_READ);
			if (ret)
				return ret;
		}
	}
	return 0;
}

/* Indices of an indexed buffer mode draw inside the vertex buffer */
static int sis315_check_indices(struct sis315_submit *s, const u32 *idx, u32 n,
				u32 stride)
{
	u32 count = s->hw.r8ae0 & SIS315_VB_COUNT_MASK, i, max = 0;

	if (s->hw.r8ac8 != SIS315_VB_CTL_INDEXED ||
	    (s->hw.r8ae8 & (SIS315_PRIM_INDEXED | SIS315_PRIM_INLINE)) !=
	    SIS315_PRIM_INDEXED)
		return SIS315_REJECT(s, "indexed draw: 8ac8 0x%x, 8ae8 0x%x",
				     s->hw.r8ac8, s->hw.r8ae8);
	if (!count || (count + 1) / 2 != n)
		return SIS315_REJECT(s, "%u indices in %u dwords", count, n);
	for (i = 0; i < count / 2; i++)
		max = max(max, max(idx[i] & 0xffff, idx[i] >> 16));
	if (count & 1)
		max = max(max, idx[i] & 0xffff);
	return sis315_check_extent(s, "vertex buffer", &s->vb,
				   (u64)(max + 1) * stride * 4,
				   SIS315_SUBMIT_BO_READ);
}

static int sis315_check_draw(struct sis315_submit *s, const u32 *data, u32 n)
{
	const struct sis315_chip *chip = s->sdev->chip;
	u32 stride = SIS315_VTX_DWORDS(s->hw.r8ae0);
	u32 xmax, ymax, cpp, pitch, fmt, zx, zy;
	int ret;

	if (s->hw.r8ad0 == SIS315_VB_MODE_INDEXED) {
		ret = stride ? sis315_check_indices(s, data, n, stride) :
			       SIS315_REJECT(s, "indexed draw, vertex size 0");
		if (ret)
			return ret;
	} else if (!stride || !n || n % stride ||
		   (s->sdev->fam->vbuf &&
		    (s->hw.r8ae0 & SIS315_VB_COUNT_MASK ||
		     s->hw.r8ae8 & SIS315_PRIM_INDEXED))) {
		return SIS315_REJECT(s, "%u vertex dwords, 8ae0 0x%x, 8ae8 0x%x",
				     n, s->hw.r8ae0, s->hw.r8ae8);
	}
	if (s->draw_ok)
		return 0;

	ret = sis315_clip(s, &xmax, &ymax);
	if (ret)
		return ret;

	fmt = SIS315_DST_FMT(s->hw.r8b20);
	if (fmt == SIS315_DST_FMT_RGB565)
		cpp = 2;
	else if (fmt == SIS315_DST_FMT_ARGB8888)
		cpp = 4;
	else
		return SIS315_REJECT(s, "colour format 0x%x", fmt);
	pitch = (s->hw.r8b20 & SIS315_PITCH_MASK) * 4;
	if (!pitch)
		return SIS315_REJECT(s, "colour pitch 0");
	ret = sis315_check_extent(s, "colour", &s->color,
				  (u64)ymax * pitch + (u64)(xmax + 1) * cpp,
				  SIS315_SUBMIT_BO_WRITE);
	if (ret)
		return ret;

	if (s->hw.r8b00 & SIS315_EN_Z_USED) {
		cpp = (s->hw.r8b08 & SIS315_ZSET_32) ? 4 : 2;
		pitch = (s->hw.r8b08 & SIS315_PITCH_MASK) * 4;
		if (!pitch)
			return SIS315_REJECT(s, "Z pitch 0");
		zx = xmax + 1 + chip->z_extra_px;
		zy = ymax;
		if (s->hw.r8a84 & SIS315_8A84_Z_SWIZZLE) {
			zx = (zx + SIS315_ZSWZ_BLOCK_W - 1) & ~(SIS315_ZSWZ_BLOCK_W - 1);
			zy |= SIS315_ZSWZ_BLOCK_H - 1;
		}
		ret = sis315_check_extent(s, "Z", &s->z, (u64)zy * pitch + (u64)zx * cpp,
				(s->hw.r8b00 & SIS315_EN_Z_WRITES) ?
				SIS315_SUBMIT_BO_WRITE : SIS315_SUBMIT_BO_READ);
		if (ret)
			return ret;
	}

	if (s->hw.r8a84 & SIS315_8A84_CZ_MASK) {
		ret = sis315_check_cz(s, xmax, ymax);
		if (ret)
			return ret;
	}

	if (s->hw.r8b00 & SIS315_EN_TEXTURE) {
		ret = sis315_check_textures(s);
		if (ret)
			return ret;
	}
	s->draw_ok = true;
	return 0;
}

/* ================================================================
 * 2D kernel packets (xf86-video-sis sis310_accel.c, SISVRAMQ)
 */

/* Largest kernel packet expansion: alignment and eight register writes */
#define SIS315_KPKT_OUT_MAX	((3 + 16) * 4)

static void sis315_out_align(struct sis315_submit *s)
{
	while (s->q.len % 16)
		sis315_q_put(&s->q, SIS315_NIL);
}

static void sis315_out_2d(struct sis315_submit *s, u32 reg, u32 val)
{
	sis315_q_put(&s->q, SIS315_HDR_REG2D | reg);
	sis315_q_put(&s->q, val);
}

/* Checks a 2D rectangle, returns its base address with y rebased to 0 when
 * the pitch keeps the 16 byte alignment
 */
static int sis315_check_2d(struct sis315_submit *s, u32 bo, u32 offset,
			   u32 pitch, u32 cpp, u32 x, u32 *y, u32 w, u32 h,
			   u32 flags, u32 *base)
{
	struct sis315_submit_bo *sbo;
	u64 end;

	if (bo >= s->nr_user)
		return SIS315_REJECT(s, "2D bo index %u of %u", bo, s->nr_user);
	sbo = &s->bos[bo];
	if ((sbo->flags & flags) != flags)
		return SIS315_REJECT(s, "2D bo %u flags 0x%x", bo, sbo->flags);
	if ((cpp != 1 && cpp != 2 && cpp != 4) || !pitch || pitch % 4 ||
	    pitch > SIS315_2D_MAX_PITCH || offset % 16 || !w || !h ||
	    x + w > SIS315_2D_MAX_X || x + w < x || h > SIS315_2D_MAX_ROWS)
		return SIS315_REJECT(s, "2D bo %u: offset 0x%x pitch %u cpp %u %ux%u+%u",
				     bo, offset, pitch, cpp, w, h, x);

	end = (u64)offset + (u64)(*y + h - 1) * pitch + (u64)(x + w) * cpp;
	if (*y + h < *y || end > sbo->bo->tbo.base.size)
		return SIS315_REJECT(s, "2D bo %u: rows %u..%u beyond 0x%zx", bo,
				     *y, *y + h, sbo->bo->tbo.base.size);

	*base = sbo->addr + offset;
	if (pitch % 16 == 0) {
		*base += *y * pitch;
		*y = 0;
	} else if (*y + h > SIS315_2D_MAX_ROWS) {
		return SIS315_REJECT(s, "2D rows %u..%u, pitch %u", *y, *y + h, pitch);
	}
	return 0;
}

static int sis315_kpkt_fill(struct sis315_submit *s, const u32 *data)
{
	const struct drm_sis315_kpkt_fill *f = (const void *)data;
	u32 y = f->y, base;
	int ret;

	if (f->pad)
		return SIS315_REJECT(s, "fill pad");
	ret = sis315_check_2d(s, f->bo, f->offset, f->pitch, f->cpp, f->x, &y,
			      f->width, f->height, SIS315_SUBMIT_BO_WRITE, &base);
	if (ret)
		return ret;

	sis315_out_align(s);
	sis315_out_2d(s, SIS315_2D_PAT_FG, f->value);
	sis315_out_2d(s, SIS315_2D_DST_PITCH,
		      SIS315_2D_DEV_HEIGHT << 16 | f->pitch);
	sis315_out_2d(s, SIS315_2D_DST_Y, f->x << 16 | y);
	sis315_out_2d(s, SIS315_2D_RECT, f->height << 16 | f->width);
	sis315_out_2d(s, SIS315_2D_DST_ADDR, base);
	sis315_out_2d(s, SIS315_2D_COMMAND,
		      SIS315_2D_DEPTH(f->cpp) | SIS315_2D_ROP_PAT);
	s->has_2d = true;
	return 0;
}

static int sis315_kpkt_blit(struct sis315_submit *s, const u32 *data)
{
	const struct drm_sis315_kpkt_blit *b = (const void *)data;
	u32 sy = b->src_y, dy = b->dst_y, sbase, dbase, top, x, w;
	bool same = b->src_bo == b->dst_bo && b->src_offset == b->dst_offset &&
		    b->src_pitch == b->dst_pitch;
	int ret;

	if (b->pad)
		return SIS315_REJECT(s, "blit pad");

	if (same && b->src_pitch % 16 == 0) {
		/* One base for both, the engine picks the overlap direction */
		top = min(sy, dy);
		x = min(b->src_x, b->dst_x);
		w = max(b->src_x, b->dst_x) + b->width - x;
		sy -= top;
		dy -= top;
		ret = sis315_check_2d(s, b->src_bo, b->src_offset, b->src_pitch,
				      b->cpp, x, &top, w, max(sy, dy) + b->height,
				      SIS315_SUBMIT_BO_READ | SIS315_SUBMIT_BO_WRITE,
				      &sbase);
		dbase = sbase;
	} else {
		ret = sis315_check_2d(s, b->src_bo, b->src_offset, b->src_pitch,
				      b->cpp, b->src_x, &sy, b->width, b->height,
				      SIS315_SUBMIT_BO_READ, &sbase);
		if (!ret)
			ret = sis315_check_2d(s, b->dst_bo, b->dst_offset,
					      b->dst_pitch, b->cpp, b->dst_x, &dy,
					      b->width, b->height,
					      SIS315_SUBMIT_BO_WRITE, &dbase);
		if (!ret && !same && b->src_bo == b->dst_bo) {
			u64 s0 = b->src_offset, d0 = b->dst_offset;
			u64 s1 = s0 + (u64)(b->src_y + b->height) * b->src_pitch;
			u64 d1 = d0 + (u64)(b->dst_y + b->height) * b->dst_pitch;

			if (s0 < d1 && d0 < s1)
				return SIS315_REJECT(s, "blit overlap of two surfaces");
		}
	}
	if (ret)
		return ret;

	sis315_out_align(s);
	sis315_out_2d(s, SIS315_2D_SRC_PITCH, b->src_pitch);
	sis315_out_2d(s, SIS315_2D_DST_PITCH,
		      SIS315_2D_DEV_HEIGHT << 16 | b->dst_pitch);
	sis315_out_2d(s, SIS315_2D_SRC_ADDR, sbase);
	sis315_out_2d(s, SIS315_2D_DST_ADDR, dbase);
	sis315_out_2d(s, SIS315_2D_SRC_Y, b->src_x << 16 | sy);
	sis315_out_2d(s, SIS315_2D_DST_Y, b->dst_x << 16 | dy);
	sis315_out_2d(s, SIS315_2D_RECT, b->height << 16 | b->width);
	sis315_out_2d(s, SIS315_2D_COMMAND,
		      SIS315_2D_DEPTH(b->cpp) | SIS315_2D_ROP_COPY);
	s->has_2d = true;
	return 0;
}

/* The vendor's queued flip unit (sisdx32 sub_baa70490): two 2D NILs and
 * 0x825c = slot select, processed after the preceding work
 */
static int sis315_kpkt_flip(struct sis315_submit *s, const u32 *data)
{
	const struct drm_sis315_kpkt_flip *f = (const void *)data;
	struct sis315_submit_bo *sbo;
	u32 val;
	int ret;

	if (!s->master)
		return SIS315_REJECT(s, "flip without being DRM master");
	if (s->flip.bo)
		return SIS315_REJECT(s, "second flip in one submission");
	if (f->pad || f->flags & ~SIS315_FLIP_NOVSYNC || f->bo >= s->nr_user ||
	    f->offset % 16 || !f->pitch || f->pitch % 4 || !f->height)
		return SIS315_REJECT(s, "flip bo %u offset 0x%x pitch %u height %u flags 0x%x",
				     f->bo, f->offset, f->pitch, f->height, f->flags);
	sbo = &s->bos[f->bo];
	if (!(sbo->flags & SIS315_SUBMIT_BO_READ) ||
	    (u64)f->offset + (u64)f->pitch * f->height > sbo->bo->tbo.base.size ||
	    (sbo->addr + f->offset) % 16)
		return SIS315_REJECT(s, "flip image outside bo %u", f->bo);

	s->flip.bo = sbo->bo;
	s->flip.addr = sbo->addr + f->offset;
	s->flip.flags = f->flags;
	ret = sis315_flip_prepare(s->sdev, &s->flip, &val);
	if (ret)
		return ret;

	sis315_out_align(s);
	sis315_q_put(&s->q, SIS315_NIL);
	sis315_q_put(&s->q, SIS315_NIL);
	sis315_out_2d(s, SIS315_2D_FLIP, val);
	s->has_2d = true;
	return 0;
}

static int sis315_kpkt(struct sis315_submit *s, u32 hdr, const u32 *data)
{
	u32 type = SIS315_KPKT_TYPE(hdr), ndw = SIS315_KPKT_NDW(hdr);

	switch (type) {
	case SIS315_KPKT_FILL:
		if (ndw != sizeof(struct drm_sis315_kpkt_fill) / 4)
			break;
		return sis315_kpkt_fill(s, data);
	case SIS315_KPKT_BLIT:
		if (ndw != sizeof(struct drm_sis315_kpkt_blit) / 4)
			break;
		return sis315_kpkt_blit(s, data);
	case SIS315_KPKT_FLIP:
		if (ndw != sizeof(struct drm_sis315_kpkt_flip) / 4)
			break;
		return sis315_kpkt_flip(s, data);
	}
	return SIS315_REJECT(s, "kernel packet 0x%08x", hdr);
}

/* ================================================================
 * Stream parser
 */

/* Second header dword of bursts and vertex data, the dword count */
static int sis315_burst_len(struct sis315_submit *s, const u32 *cmds, u32 ndw,
			    u32 pos, u32 *n)
{
	u32 hdr2;

	if (ndw - pos < 2)
		return SIS315_REJECT(s, "truncated burst at %u", pos);
	hdr2 = cmds[pos + 1];
	*n = hdr2 & SIS315_LEN_MASK;
	if ((hdr2 & ~SIS315_LEN_MASK) != SIS315_LEN(0) || !*n ||
	    *n > ndw - pos - 2)
		return SIS315_REJECT(s, "burst length 0x%08x at %u", hdr2, pos);
	return 0;
}

/* Hardware state as left by the previous submission, no addresses yet */
void sis315_parse_init(struct sis315_submit *s, const struct sis315_hw_state *hw)
{
	u32 st, l;

	s->hw = *hw;
	s->color.bo = SIS315_ADDR_UNSET;
	s->z.bo = SIS315_ADDR_UNSET;
	s->cz.bo = SIS315_ADDR_UNSET;
	s->vb.bo = SIS315_ADDR_UNSET;
	for (st = 0; st < SIS315_TEX_STAGES; st++)
		for (l = 0; l < SIS315_TEX_LEVELS; l++)
			s->tex[st][l].bo = SIS315_ADDR_UNSET;
	s->next_reloc = 0;
	s->draw_ok = false;
	s->has_2d = false;
	memset(&s->flip, 0, sizeof(s->flip));
}

/* Register burst: one check when all registers are free ones */
static int sis315_check_burst(struct sis315_submit *s, u32 reg, u32 *vals,
			      u32 n, u32 idx)
{
	const struct sis315_family *f = s->sdev->fam;
	u32 i = (reg - SIS315_REG_FIRST) / 4;
	int ret;

	if (!(reg & 3) && i < SIS315_NR_REGS && f->free_run[i] >= n)
		return 0;
	for (i = 0; i < n; i++) {
		ret = sis315_check_reg(s, reg + 4 * i, &vals[i], idx + i);
		if (ret)
			return ret;
	}
	return 0;
}

int sis315_parse(struct sis315_submit *s, u32 *cmds, u32 ndw)
{
	const struct sis315_family *f = s->sdev->fam;
	u32 pos = 0, hdr, reg, n;
	int ret;

	while (pos < ndw) {
		hdr = cmds[pos];

		if (SIS315_IS_KPKT(hdr)) {
			n = SIS315_KPKT_NDW(hdr);
			if (n > ndw - pos - 1)
				return SIS315_REJECT(s, "kernel packet at %u overruns", pos);
			ret = sis315_out_room(s, SIS315_KPKT_OUT_MAX);
			if (ret)
				return ret;
			ret = sis315_kpkt(s, hdr, &cmds[pos + 1]);
			if (ret)
				return ret;
			pos += 1 + n;
			continue;
		}

		if (hdr == SIS315_NIL || hdr == SIS315_NIL_3D) {
			ret = sis315_out_room(s, 4);
			if (ret)
				return ret;
			sis315_q_put(&s->q, hdr);
			pos++;
			continue;
		}
		if (!f)
			return SIS315_REJECT(s, "3D packet 0x%08x without 3D", hdr);

		if ((hdr & SIS315_HDR_REG_MASK) == SIS315_REG(0)) {
			if (ndw - pos < 2)
				return SIS315_REJECT(s, "truncated write at %u", pos);
			reg = hdr & 0xffff;
			ret = SIS315_REG_CLASS(sis315_reg_entry(f, reg)) == SIS315_R_FREE ?
			      0 : sis315_check_reg(s, reg, &cmds[pos + 1], pos + 1);
			if (!ret)
				ret = sis315_out_room(s, 12);
			if (ret)
				return ret;
			sis315_out_even(s);
			sis315_q_put(&s->q, hdr);
			sis315_q_put(&s->q, cmds[pos + 1]);
			pos += 2;
			continue;
		}

		if ((hdr & SIS315_HDR_REG_MASK) == SIS315_BURST(0)) {
			ret = sis315_burst_len(s, cmds, ndw, pos, &n);
			if (!ret)
				ret = sis315_check_burst(s, hdr & 0xffff, &cmds[pos + 2],
							 n, pos + 2);
		} else if (hdr == SIS315_VERTICES) {
			ret = sis315_burst_len(s, cmds, ndw, pos, &n);
			if (!ret)
				ret = sis315_check_draw(s, &cmds[pos + 2], n);
		} else {
			return SIS315_REJECT(s, "packet 0x%08x at %u", hdr, pos);
		}
		if (!ret)
			ret = sis315_out_room(s, (n + 3) * 4);
		if (ret)
			return ret;
		/* Two headers and n dwords in one copy */
		sis315_out_even(s);
		sis315_q_copy(&s->q, &cmds[pos], n + 2);
		pos += n + 2;
	}

	if (s->next_reloc != s->nr_relocs)
		return SIS315_REJECT(s, "relocation %u at dword %u unused",
				     s->next_reloc, s->relocs[s->next_reloc].dword);
	return 0;
}

/* Pads to a 16 byte unit and appends the fence write, returns the new end */
static u32 sis315_fence_dwords(struct sis315_device *sdev, u32 *dw, u32 pos,
			       u64 seqno)
{
	/* D3D HAL batch end (sisdx32 0xbaa57d90): fence write and 3D NILs */
	u32 nil = sis315_has_3d(sdev) ? SIS315_NIL_3D : SIS315_NIL;

	while (pos % 4)
		dw[pos++] = nil;
	if (sis315_has_3d(sdev)) {
		dw[pos++] = SIS315_REG(SIS315_FENCE_REG);
		dw[pos++] = lower_32_bits(seqno);
		dw[pos++] = SIS315_NIL_3D;
		dw[pos++] = SIS315_NIL_3D;
	}
	return pos;
}

/* Packet mode again for the next client after an indexed buffer mode draw */
static int sis315_restore_packet_mode(struct sis315_submit *s)
{
	struct sis315_hw_state *hw = &s->hw;
	int ret;

	if (!s->sdev->fam || !s->sdev->fam->vbuf ||
	    (!hw->r8ad0 && !(hw->r8ae0 & SIS315_VB_COUNT_MASK) &&
	     !(hw->r8ae8 & SIS315_PRIM_INDEXED)))
		return 0;
	ret = sis315_out_room(s, 7 * 4);
	if (ret)
		return ret;
	hw->r8ad0 = 0;
	hw->r8ae0 &= ~SIS315_VB_COUNT_MASK;
	hw->r8ae8 &= ~SIS315_PRIM_INDEXED;
	sis315_out_even(s);
	sis315_q_put(&s->q, SIS315_REG(SIS315_3D_VB_MODE));
	sis315_q_put(&s->q, 0);
	sis315_q_put(&s->q, SIS315_REG(SIS315_3D_VTX_FORMAT));
	sis315_q_put(&s->q, hw->r8ae0);
	sis315_q_put(&s->q, SIS315_REG(SIS315_3D_PRIM));
	sis315_q_put(&s->q, hw->r8ae8);
	return 0;
}

/* Ends the output with the fence of seqno */
int sis315_parse_finish(struct sis315_submit *s, u64 seqno)
{
	u32 tail[8], p, end;
	int ret;

	ret = sis315_restore_packet_mode(s);
	if (ret)
		return ret;
	p = s->q.len / 4 % 4;
	end = sis315_fence_dwords(s->sdev, tail, p, seqno);
	ret = sis315_out_room(s, (end - p) * 4);
	if (ret)
		return ret;
	sis315_q_copy(&s->q, tail + p, end - p);
	return 0;
}
