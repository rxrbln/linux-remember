// SPDX-License-Identifier: GPL-2.0
/*
 * Command stream validation and submission of the SiS 310 family render
 * driver.
 *
 * User space builds the vendor ICD's queue packets itself (3D register
 * writes, bursts, vertex data); the kernel checks every register against
 * the family's whitelist, patches the address registers from the
 * relocation list, bounds every draw by the colour, Z and texture buffer
 * objects, expands the 2D kernel packets into the X driver's register
 * sequences and appends its fence.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_exec.h>

#include "sis315_drv.h"

#define SIS315_ADDR_UNSET	-1

struct sis315_submit_bo {
	struct sis315_bo *bo;
	u32 flags;
	u32 addr;		/* video memory offset */
};

struct sis315_addr {
	int bo;			/* submit bo index, SIS315_ADDR_UNSET */
	u32 offset;
};

struct sis315_submit {
	struct sis315_device *sdev;
	struct sis315_submit_bo *bos;
	u32 nr_bos;		/* user bos, the scratch bo follows when used */
	u32 nr_user;
	const struct drm_sis315_reloc *relocs;
	u32 nr_relocs;
	u32 next_reloc;

	struct sis315_hw_state hw;
	struct sis315_addr color, z;
	struct sis315_addr tex[SIS315_TEX_STAGES][SIS315_TEX_LEVELS];

	u32 *out;
	u32 out_pos;
	bool has_2d;
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define SIS315_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->sdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

/* ================================================================
 * Register shadow
 */

void sis315_hw_track(struct sis315_hw_state *hw, u32 reg, u32 val)
{
	u32 off;

	switch (reg) {
	case SIS315_3D_VTX_FORMAT:
		hw->r8ae0 = val;
		return;
	case SIS315_3D_ENABLE:
		hw->r8b00 = val;
		return;
	case SIS315_3D_ZSET:
		hw->r8b08 = val;
		return;
	case SIS315_3D_DSTSET:
		hw->r8b20 = val;
		return;
	case SIS315_3D_CLIP_Y:
		hw->r8b64 = val;
		return;
	case SIS315_3D_CLIP_X:
		hw->r8b68 = val;
		return;
	}

	off = reg - SIS315_REG_TEX_STAGE(0);
	if (reg >= SIS315_REG_TEX_STAGE(0) &&
	    off < SIS315_TEX_STAGES * SIS315_TEX_STAGE_SIZE)
		hw->stage[off / SIS315_TEX_STAGE_SIZE]
			 [(off % SIS315_TEX_STAGE_SIZE) / 4] = val;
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
 * Register writes
 */

static int sis315_check_reg(struct sis315_submit *s, u32 reg, u32 *val, u32 idx)
{
	struct sis315_device *sdev = s->sdev;
	u32 v = *val, addr, off, stage, level;
	int ret;

	switch (sis315_reg_class(sdev, reg)) {
	case SIS315_R_FREE:
		return 0;
	case SIS315_R_TRACK:
		sis315_hw_track(&s->hw, reg, v);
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
		if (v & SIS315_8A84_REFUSED)
			return SIS315_REJECT(s, "8a84 = 0x%x", v);
		return 0;
	case SIS315_R_COLOR_ADDR:
		if (v && v != SIS315_COLOR_ADDR_FLAGS)
			return SIS315_REJECT(s, "colour address flags 0x%x", v);
		ret = sis315_reloc(s, idx, false, &s->color, &addr);
		if (ret)
			return ret;
		*val = v | addr >> 1;
		return 0;
	case SIS315_R_Z_ADDR:
		if (v && v != SIS315_Z_ADDR_FLAGS)
			return SIS315_REJECT(s, "Z address flags 0x%x", v);
		ret = sis315_reloc(s, idx, false, &s->z, &addr);
		if (ret)
			return ret;
		*val = v | addr >> 2;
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

/* Level l pitch: 16 bits per level, even levels in the high half */
static u32 sis315_tex_pitch_log2(const u32 *st, u32 l)
{
	u32 v = st[18 + l / 2];

	v = (l & 1) ? v & 0xffff : v >> 16;
	return (v >> 9) & 0x7f;
}

static int sis315_check_textures(struct sis315_submit *s)
{
	u32 st, l, levels, h, log2p;
	int ret;

	for (st = 0; st < SIS315_TEX_STAGES; st++) {
		const u32 *r = s->hw.stage[st];

		levels = ((r[0] >> 8) & 0xf) + 1;
		h = r[2] & 0xfff;
		if (levels > SIS315_TEX_LEVELS || !h)
			return SIS315_REJECT(s, "stage %u: %u levels, height %u",
					     st, levels, h);
		for (l = 0; l < levels; l++) {
			log2p = sis315_tex_pitch_log2(r, l);
			if (log2p > 16)
				return SIS315_REJECT(s, "stage %u level %u pitch 2^%u",
						     st, l, log2p);
			ret = sis315_check_extent(s, "texture", &s->tex[st][l],
						  (u64)max(h >> l, 1u) << log2p,
						  SIS315_SUBMIT_BO_READ);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static int sis315_check_draw(struct sis315_submit *s, u32 n)
{
	const struct sis315_chip *chip = s->sdev->chip;
	u32 stride = SIS315_VTX_DWORDS(s->hw.r8ae0);
	u32 xmax, ymax, cpp, pitch, fmt;
	int ret;

	if (!stride || !n || n % stride)
		return SIS315_REJECT(s, "%u vertex dwords, vertex size %u", n, stride);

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
		ret = sis315_check_extent(s, "Z", &s->z, (u64)ymax * pitch +
				(u64)(xmax + 1 + chip->z_extra_px) * cpp,
				(s->hw.r8b00 & SIS315_EN_Z_WRITES) ?
				SIS315_SUBMIT_BO_WRITE : SIS315_SUBMIT_BO_READ);
		if (ret)
			return ret;
	}

	if (s->hw.r8b00 & SIS315_EN_TEXTURE)
		return sis315_check_textures(s);
	return 0;
}

/* ================================================================
 * 2D kernel packets (xf86-video-sis sis310_accel.c, SISVRAMQ)
 */

static void sis315_out_align(struct sis315_submit *s)
{
	while (s->out_pos % 4)
		s->out[s->out_pos++] = SIS315_NIL;
}

static void sis315_out_2d(struct sis315_submit *s, u32 reg, u32 val)
{
	s->out[s->out_pos++] = SIS315_HDR_REG2D | reg;
	s->out[s->out_pos++] = val;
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

static int sis315_parse(struct sis315_submit *s, u32 *cmds, u32 ndw)
{
	bool has_3d = sis315_has_3d(s->sdev);
	u32 pos = 0, hdr, reg, n, i;
	int ret;

	while (pos < ndw) {
		hdr = cmds[pos];

		if (SIS315_IS_KPKT(hdr)) {
			n = SIS315_KPKT_NDW(hdr);
			if (n > ndw - pos - 1)
				return SIS315_REJECT(s, "kernel packet at %u overruns", pos);
			ret = sis315_kpkt(s, hdr, &cmds[pos + 1]);
			if (ret)
				return ret;
			pos += 1 + n;
			continue;
		}

		if (hdr == SIS315_NIL || hdr == SIS315_NIL_3D) {
			s->out[s->out_pos++] = hdr;
			pos++;
			continue;
		}
		if (!has_3d)
			return SIS315_REJECT(s, "3D packet 0x%08x without 3D", hdr);

		if ((hdr & SIS315_HDR_REG_MASK) == SIS315_REG(0)) {
			if (ndw - pos < 2)
				return SIS315_REJECT(s, "truncated write at %u", pos);
			reg = hdr & 0xffff;
			ret = sis315_check_reg(s, reg, &cmds[pos + 1], pos + 1);
			if (ret)
				return ret;
			n = 0;
		} else if ((hdr & SIS315_HDR_REG_MASK) == SIS315_BURST(0)) {
			ret = sis315_burst_len(s, cmds, ndw, pos, &n);
			if (ret)
				return ret;
			reg = hdr & 0xffff;
			for (i = 0; i < n; i++) {
				ret = sis315_check_reg(s, reg + 4 * i,
						       &cmds[pos + 2 + i], pos + 2 + i);
				if (ret)
					return ret;
			}
		} else if (hdr == SIS315_VERTICES) {
			ret = sis315_burst_len(s, cmds, ndw, pos, &n);
			if (ret)
				return ret;
			ret = sis315_check_draw(s, n);
			if (ret)
				return ret;
		} else {
			return SIS315_REJECT(s, "packet 0x%08x at %u", hdr, pos);
		}

		/* Register write: header and value; bursts: two headers and n */
		i = n ? n + 2 : 2;
		memcpy(&s->out[s->out_pos], &cmds[pos], i * 4);
		s->out_pos += i;
		pos += i;
	}

	if (s->next_reloc != s->nr_relocs)
		return SIS315_REJECT(s, "relocation %u at dword %u unused",
				     s->next_reloc, s->relocs[s->next_reloc].dword);
	return 0;
}

/* ================================================================
 * Submission
 */

int sis315_submit_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct sis315_device *sdev = to_sis315_device(dev);
	struct drm_sis315_submit *args = data;
	struct drm_sis315_submit_bo *ubos = NULL;
	struct drm_sis315_reloc *relocs = NULL;
	struct sis315_submit *s;
	struct sis315_fence *sfence = NULL;
	struct dma_fence *fence;
	struct drm_exec exec;
	u32 max_submit = sdev->qsize / 4, ndw, i, l;
	bool scratch = false;
	u32 *cmds = NULL;
	u64 seqno;
	int ret;

	if (args->flags || !args->cmds_size || args->cmds_size % 4 ||
	    args->cmds_size > max_submit || args->nr_bos > SIS315_MAX_SUBMIT_BOS ||
	    args->nr_relocs > args->cmds_size / 4) {
		drm_dbg_driver(dev, "submit rejected: flags 0x%x, %u bytes, %u bos, %u relocs\n",
			       args->flags, args->cmds_size, args->nr_bos,
			       args->nr_relocs);
		return -EINVAL;
	}
	ndw = args->cmds_size / 4;

	s = kzalloc_obj(*s);
	if (!s)
		return -ENOMEM;
	s->sdev = sdev;

	sfence = sis315_fence_alloc();
	cmds = kvmalloc_array(ndw, sizeof(u32), GFP_KERNEL);
	/* 2D packets grow by less than twice, plus padding and the fence */
	s->out = kvmalloc_array(2 * ndw + 8, sizeof(u32), GFP_KERNEL);
	ubos = kvmalloc_array(args->nr_bos, sizeof(*ubos), GFP_KERNEL);
	relocs = kvmalloc_array(args->nr_relocs, sizeof(*relocs), GFP_KERNEL);
	s->bos = kvcalloc(args->nr_bos + 1, sizeof(*s->bos), GFP_KERNEL);
	if (!sfence || !cmds || !s->out || !s->bos ||
	    (args->nr_bos && !ubos) || (args->nr_relocs && !relocs)) {
		ret = -ENOMEM;
		goto out_free;
	}

	if (copy_from_user(cmds, u64_to_user_ptr(args->cmds), args->cmds_size) ||
	    copy_from_user(ubos, u64_to_user_ptr(args->bos),
			   (size_t)args->nr_bos * sizeof(*ubos)) ||
	    copy_from_user(relocs, u64_to_user_ptr(args->relocs),
			   (size_t)args->nr_relocs * sizeof(*relocs))) {
		ret = -EFAULT;
		goto out_free;
	}

	for (i = 0; i < args->nr_relocs; i++) {
		if (relocs[i].pad || relocs[i].dword >= ndw ||
		    (i && relocs[i].dword <= relocs[i - 1].dword)) {
			ret = SIS315_REJECT(s, "relocation %u", i);
			goto out_free;
		}
		scratch |= relocs[i].bo == SIS315_NO_BO;
	}
	s->relocs = relocs;
	s->nr_relocs = args->nr_relocs;

	for (i = 0; i < args->nr_bos; i++) {
		struct drm_gem_object *gem;

		if (!ubos[i].flags || ubos[i].flags &
		    ~(SIS315_SUBMIT_BO_READ | SIS315_SUBMIT_BO_WRITE)) {
			ret = SIS315_REJECT(s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s->bos[s->nr_bos].bo = to_sis315_bo(gem);
		s->bos[s->nr_bos].flags = ubos[i].flags;
		s->nr_bos++;
		if (to_sis315_bo(gem)->domain != SIS315_GEM_DOMAIN_VRAM) {
			ret = SIS315_REJECT(s, "bo %u is a system memory bo", i);
			goto out_put;
		}
	}
	s->nr_user = s->nr_bos;
	if (scratch) {
		drm_gem_object_get(&sdev->scratch_bo->tbo.base);
		s->bos[s->nr_bos].bo = sdev->scratch_bo;
		s->bos[s->nr_bos].flags = SIS315_SUBMIT_BO_READ;
		s->nr_bos++;
	}

	ret = sis315_engine_wait(sdev, file_priv);
	if (ret)
		goto out_put;

	if (sdev->reserve_lost || READ_ONCE(sdev->hung)) {
		mutex_unlock(&sdev->submit_lock);
		ret = -EIO;
		goto out_put;
	}

	drm_exec_init(&exec, DRM_EXEC_INTERRUPTIBLE_WAIT |
		      DRM_EXEC_IGNORE_DUPLICATES, s->nr_bos);
	drm_exec_until_all_locked(&exec) {
		for (i = 0; i < s->nr_bos; i++) {
			ret = drm_exec_prepare_obj(&exec, &s->bos[i].bo->tbo.base, 1);
			drm_exec_retry_on_contention(&exec);
			if (ret)
				goto out_unlock;
		}
	}

	for (i = 0; i < s->nr_bos; i++) {
		struct sis315_bo *bo = s->bos[i].bo;

		sis315_bo_placement(bo, SIS315_GEM_DOMAIN_VRAM);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(dev, "submit: bo %u of %zu bytes not placed: %d\n",
				       i, bo->tbo.base.size, ret);
			goto out_unlock;
		}
	}
	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s->nr_bos; i++)
		s->bos[i].addr = sis315_bo_vram_offset(s->bos[i].bo);

	s->hw = sdev->hw;
	s->color.bo = SIS315_ADDR_UNSET;
	s->z.bo = SIS315_ADDR_UNSET;
	for (i = 0; i < SIS315_TEX_STAGES; i++)
		for (l = 0; l < SIS315_TEX_LEVELS; l++)
			s->tex[i][l].bo = SIS315_ADDR_UNSET;
	ret = sis315_parse(s, cmds, ndw);
	if (ret)
		goto out_unlock;

	/* Completion is polled, bound the submissions in flight */
	if (sdev->seq_emitted - READ_ONCE(sdev->seq_retired) >= SIS315_MAX_INFLIGHT) {
		ret = sis315_seq_wait(sdev, sdev->seq_emitted - SIS315_MAX_INFLIGHT / 2,
				      true, MAX_SCHEDULE_TIMEOUT);
		if (ret)
			goto out_unlock;
	}

	seqno = sdev->seq_emitted + 1;
	s->out_pos = sis315_fence_dwords(sdev, s->out, s->out_pos, seqno);
	ret = sis315_emit(sdev, s->out, s->out_pos);
	if (ret)
		goto out_unlock;

	sdev->hw = s->hw;
	sfence->has_2d = s->has_2d;
	fence = sis315_fence_publish(sdev, sfence, seqno);
	sfence = NULL;
	args->seqno = seqno;

	/* One fence per object, a buffer may be listed twice */
	for (i = 0; i < s->nr_bos; i++)
		s->bos[i].bo->submit_flags = 0;
	for (i = 0; i < s->nr_bos; i++)
		s->bos[i].bo->submit_flags |= s->bos[i].flags;
	for (i = 0; i < s->nr_bos; i++) {
		struct sis315_bo *bo = s->bos[i].bo;

		if (!bo->submit_flags)
			continue;
		dma_resv_add_fence(bo->tbo.base.resv, fence,
				   (bo->submit_flags & SIS315_SUBMIT_BO_WRITE) ?
				   DMA_RESV_USAGE_WRITE : DMA_RESV_USAGE_READ);
		bo->submit_flags = 0;
	}
	dma_fence_put(fence);

out_unlock:
	drm_exec_fini(&exec);
	mutex_unlock(&sdev->submit_lock);
out_put:
	for (i = 0; i < s->nr_bos; i++)
		drm_gem_object_put(&s->bos[i].bo->tbo.base);
out_free:
	kfree(sfence);
	kvfree(s->bos);
	kvfree(s->out);
	kvfree(relocs);
	kvfree(ubos);
	kvfree(cmds);
	kfree(s);
	return ret;
}
