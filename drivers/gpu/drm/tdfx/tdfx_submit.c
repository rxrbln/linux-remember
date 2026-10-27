// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Command stream validation and submission of the 3dfx Voodoo2/Banshee/
 * Voodoo3/Voodoo4/5 driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Register semantics, texture memory layout (Glide _grTexCalcBaseAddress,
 * _grMipMapOffset, _grMipMapOffset_Tsplit), the texel cache flush and the
 * 2D blit programming follow Glide3 h3/h5 and xf86-video-tdfx.
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>
#include <linux/sort.h>
#include <linux/uaccess.h>

#include <drm/drm_auth.h>
#include <drm/drm_exec.h>

#include "tdfx_drv.h"

enum tdfx_reg_kind {
	R_NONE = 0,		/* rejected */
	R_FREE,			/* any value, any chip */
	R_FBZCOLORPATH,
	R_FBZMODE,
	R_CLIPLR,
	R_CLIPBT,
	R_FASTFILL,
	R_RENDERMODE,
	R_STENCILMODE,
	R_COMBINEMODE,
	R_COLADDR,
	R_COLSTRIDE,
	R_AUXADDR,
	R_AUXSTRIDE,
	R_TEXMODE,
	R_TLOD,
	R_TEXBASE,
	R_KIND_MASK = 0x3f,
	R_NAPALM = 0x40,	/* VSA-100 only */
	R_TMU = 0x80,		/* per TMU state */
};

#define R_RANGE(first, n, kind) [(first) ... (first) + (n) - 1] = (kind)

static const u8 tdfx_reg_kind[TDFX_3D_NREGS] = {
	[TDFX_REG_FBZCOLORPATH] = R_FBZCOLORPATH,
	[TDFX_REG_FOGMODE] = R_FREE,
	[TDFX_REG_ALPHAMODE] = R_FREE,
	[TDFX_REG_FBZMODE] = R_FBZMODE,
	[TDFX_REG_CLIPLEFTRIGHT] = R_CLIPLR,
	[TDFX_REG_CLIPBOTTOMTOP] = R_CLIPBT,
	[TDFX_REG_NOPCMD] = R_FREE,
	[TDFX_REG_FASTFILLCMD] = R_FASTFILL,
	R_RANGE(TDFX_REG_FOGCOLOR, 4, R_FREE),	/* fogColor ... chromaRange */
	R_RANGE(TDFX_REG_STIPPLE, 3, R_FREE),	/* stipple, c0, c1 */
	R_RANGE(TDFX_REG_FOGTABLE, 32, R_FREE),
	[TDFX_REG_RENDERMODE] = R_RENDERMODE | R_NAPALM,
	[TDFX_REG_STENCILMODE] = R_STENCILMODE | R_NAPALM,
	[TDFX_REG_STENCILOP] = R_FREE | R_NAPALM,
	[TDFX_REG_COLBUFFERADDR] = R_COLADDR,
	[TDFX_REG_COLBUFFERSTRIDE] = R_COLSTRIDE,
	[TDFX_REG_AUXBUFFERADDR] = R_AUXADDR,
	[TDFX_REG_AUXBUFFERSTRIDE] = R_AUXSTRIDE,
	[TDFX_REG_COMBINEMODE] = R_COMBINEMODE | R_NAPALM,
	[TDFX_REG_SSETUPMODE] = R_FREE,
	[TDFX_REG_TEXTUREMODE] = R_TEXMODE | R_TMU,
	[TDFX_REG_TLOD] = R_TLOD | R_TMU,
	[TDFX_REG_TDETAIL] = R_FREE,
	[TDFX_REG_TEXBASEADDR] = R_TEXBASE | R_TMU,
	R_RANGE(TDFX_REG_NCCTABLE0, 24, R_FREE),
};

/* Registers that must be written in a submission before drawing */
#define S_FBZCOLORPATH	(1 << 0)
#define S_FBZMODE	(1 << 1)
#define S_CLIPLR	(1 << 2)
#define S_CLIPBT	(1 << 3)
#define S_COLADDR	(1 << 4)
#define S_COLSTRIDE	(1 << 5)
#define S_AUXADDR	(1 << 6)
#define S_AUXSTRIDE	(1 << 7)
#define S_RENDERMODE	(1 << 8)
#define S_STENCILMODE	(1 << 9)
#define S_DRAW_BASE	(S_FBZCOLORPATH | S_FBZMODE | S_CLIPLR | S_CLIPBT | \
			 S_COLADDR | S_COLSTRIDE)
#define S_DRAW_NAPALM	(S_RENDERMODE | S_STENCILMODE)
#define S_AUX		(S_AUXADDR | S_AUXSTRIDE)

#define T_MODE		(1 << 0)
#define T_LOD		(1 << 1)
#define T_BASE		(1 << 2)
#define T_ALL		(T_MODE | T_LOD | T_BASE)

struct tdfx_submit_bo {
	struct tdfx_bo *bo;
	u32 flags;
	u32 addr;		/* video (Voodoo2: TMU) memory address once validated */
	u64 size;
};

struct tdfx_buf_state {
	u32 bo;
	u32 offset;
};

struct tdfx_tmu_state {
	u32 set;		/* T_* */
	u32 mode;
	u32 lod;
	u32 bo;
	s32 offset;		/* of the 256x256 level */
};

struct tdfx_submit {
	struct tdfx_device *tdev;
	bool master;		/* may show buffers with TDFX_PKT_FLIP */
	struct tdfx_submit_bo *bos;
	u32 nr_bos;
	u32 *cmds;
	u32 ndw;
	const struct drm_tdfx_reloc *relocs;
	u32 nr_relocs;
	u32 reloc_pos;

	/* Shadow of the validated 3D state */
	u32 set;		/* S_* */
	u32 fbzcolorpath;
	u32 fbzmode;
	u32 cliplr;
	u32 clipbt;
	u32 rendermode;
	u32 stencilmode;
	struct tdfx_buf_state col, aux;
	u32 colstride, auxstride;
	struct tdfx_tmu_state tmu[2];
	bool draw_ok;		/* the state above passed the draw checks */

	/* Emission */
	u32 texbase[2];		/* last texBaseAddr written to each TMU */
	u32 texbase_set;	/* bit per TMU */
};

#define TDFX_MODE_3D	1
#define TDFX_MODE_2D	2

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define TDFX_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->tdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

/* ================================================================
 * Draw checks
 */

static u32 tdfx_cpp(struct tdfx_submit *s)
{
	if (tdfx_is_napalm(s->tdev) &&
	    (s->rendermode & TDFX_RM_3D_MODE) == TDFX_RM_32BPP)
		return 4;
	return 2;
}

/* The clip rectangle stays inside the buffer, which is linear */
static int tdfx_check_buffer(struct tdfx_submit *s, const char *name,
			     const struct tdfx_buf_state *buf, u32 stride,
			     u32 cpp)
{
	u32 x1 = s->cliplr & 0xfff, y1 = s->clipbt & 0xfff;
	u32 x0 = (s->cliplr >> 16) & 0xfff, y0 = (s->clipbt >> 16) & 0xfff;
	u64 end;

	if (x0 >= x1 || y0 >= y1)
		return 0;

	end = (u64)buf->offset + (u64)(y1 - 1) * stride + (u64)x1 * cpp;
	if (end > s->bos[buf->bo].size)
		return TDFX_REJECT(s, "%s clip %u,%u-%u,%u stride %u offset 0x%x beyond 0x%llx",
				   name, x0, y0, x1, y1, stride, buf->offset,
				   s->bos[buf->bo].size);
	return 0;
}

/* Banshee and Avenger alpha planes hold one byte per pixel */
static u32 tdfx_aux_cpp(struct tdfx_submit *s)
{
	if (!tdfx_is_napalm(s->tdev) && (s->fbzmode & TDFX_FBZ_ALPHABUFFER) &&
	    !(s->fbzmode & TDFX_FBZ_DEPTHBUFFER))
		return 1;
	return tdfx_cpp(s);
}

static bool tdfx_aux_used(struct tdfx_submit *s)
{
	if (s->fbzmode & (TDFX_FBZ_DEPTHBUFFER | TDFX_FBZ_ZAWRMASK |
			  TDFX_FBZ_ALPHABUFFER | TDFX_FBZ_ALPHAMASK))
		return true;
	/* Disabled stencil writes the reference value under its write mask */
	return tdfx_is_napalm(s->tdev) &&
	       (s->stencilmode & (TDFX_STENCIL_ENABLE | 0x00ff0000));
}

/* Texels of a mip level, log2 size of the wider side l */
static u64 tdfx_level_texels(u32 l, u32 aspect)
{
	return (1ULL << l) << (l > aspect ? l - aspect : 0);
}

/*
 * Offset in texels of mip level l from the 256x256 level texBaseAddr points
 * at; larger levels (VSA-100 big textures) precede it.  A split chain only
 * holds levels of one parity, the odd one starting at 128x128.
 */
static s64 tdfx_level_offset(u32 l, u32 aspect, bool split)
{
	s64 off = 0;
	u32 i;

	if (l <= 8) {
		for (i = l + 1; i <= 8; i++)
			if (!split || (i & 1) == (l & 1))
				off += tdfx_level_texels(i, aspect);
	} else {
		for (i = 9; i <= l; i++)
			if (!split || (i & 1) == (l & 1))
				off -= tdfx_level_texels(i, aspect);
	}
	return off;
}

static int tdfx_check_texture(struct tdfx_submit *s, u32 t)
{
	struct tdfx_tmu_state *tmu = &s->tmu[t];
	u32 fmt = (tmu->mode & TDFX_TM_FORMAT) >> TDFX_TM_FORMAT_SHIFT;
	u32 bpp = fmt < 8 ? 1 : (fmt == 15 ? 4 : 2);
	bool split = tmu->lod & TDFX_TLOD_TSPLIT;
	u32 parity = (tmu->lod & TDFX_TLOD_ODD) ? 1 : 0;
	u32 aspect = TDFX_TLOD_ASPECT(tmu->lod);
	u32 top = (tmu->lod & TDFX_TLOD_TBIG) ? 11 : 8;
	u32 lmin = TDFX_TLOD_LODMIN(tmu->lod), lmax = TDFX_TLOD_LODMAX(tmu->lod);
	u32 i, ifirst, ilast;
	s64 lo = S64_MAX, hi = S64_MIN, base;
	struct tdfx_submit_bo *sbo;

	if ((tmu->set & T_ALL) != T_ALL)
		return TDFX_REJECT(s, "texturing without TMU%u state 0x%x", t,
				   tmu->set);

	/* LOD values are 4.2 fixed point, blending reaches the next level */
	if (lmin > lmax)
		swap(lmin, lmax);
	ifirst = min(lmin >> 2, top);
	ilast = min((lmax + 3) >> 2, top);

	for (i = ifirst; i <= ilast; i++) {
		u32 l = top - i;
		s64 off;

		if (split && (l & 1) != parity)
			continue;
		off = tdfx_level_offset(l, aspect, split);
		lo = min(lo, off);
		hi = max_t(s64, hi, off + tdfx_level_texels(l, aspect));
	}
	if (lo > hi)
		return 0;

	sbo = &s->bos[tmu->bo];
	base = tmu->offset;
	if (base + lo * bpp < 0 || base + hi * bpp > (s64)sbo->size)
		return TDFX_REJECT(s, "TMU%u texture levels %u-%u at %lld..%lld outside 0x%llx",
				   t, ifirst, ilast, base + lo * bpp,
				   base + hi * bpp, sbo->size);

	/* texBaseAddr holds 26 bit addresses, the Voodoo2 one wraps */
	base += sbo->addr;
	if (tdfx_is_cvg(s->tdev))
		return 0;
	if (base < 0 || base > TDFX_BUFFER_ADDR_MASK)
		return TDFX_REJECT(s, "TMU%u texture base 0x%llx not addressable", t,
				   base);
	return 0;
}

/* Voodoo2: the fixed buffers of the mode, the clip rectangle on screen */
static int tdfx_cvg_check_draw(struct tdfx_submit *s, bool fastfill)
{
	const u32 need = S_FBZCOLORPATH | S_FBZMODE | S_CLIPLR | S_CLIPBT;
	struct tdfx_cvg *cvg = &s->tdev->cvg;
	u32 x1 = s->cliplr & 0xfff, y1 = s->clipbt & 0xfff;
	int ret;
	u32 t;

	if ((s->set & need) != need)
		return TDFX_REJECT(s, "drawing without state, have 0x%x need 0x%x",
				   s->set, need);
	if (!cvg->width)
		return TDFX_REJECT(s, "drawing without a video mode");
	if (x1 > cvg->width || y1 > cvg->height)
		return TDFX_REJECT(s, "clip to %u,%u outside the %ux%u screen", x1, y1,
				   cvg->width, cvg->height);
	if (fastfill)
		return 0;
	/* TMU memory holds only textures: an unset TMU reads harmless texels */
	if (s->fbzcolorpath & TDFX_FBZCP_TEXTUREMAP) {
		for (t = 0; t < s->tdev->num_tmus; t++) {
			if ((s->tmu[t].set & T_ALL) != T_ALL)
				continue;
			ret = tdfx_check_texture(s, t);
			if (ret)
				return ret;
		}
	}
	s->draw_ok = true;
	return 0;
}

static int tdfx_check_draw(struct tdfx_submit *s, bool fastfill)
{
	struct tdfx_device *tdev = s->tdev;
	u32 need = S_DRAW_BASE | (tdfx_is_napalm(tdev) ? S_DRAW_NAPALM : 0);
	bool color = !fastfill || (s->fbzmode & TDFX_FBZ_RGBWRMASK);
	int ret;
	u32 t;

	if (s->draw_ok && !fastfill)
		return 0;
	if (tdfx_is_cvg(tdev))
		return tdfx_cvg_check_draw(s, fastfill);

	if ((s->set & need) != need)
		return TDFX_REJECT(s, "drawing without state, have 0x%x need 0x%x",
				   s->set, need);

	if (color) {
		ret = tdfx_check_buffer(s, "color", &s->col, s->colstride,
					tdfx_cpp(s));
		if (ret)
			return ret;
	}

	if (tdfx_aux_used(s)) {
		if ((s->set & S_AUX) != S_AUX)
			return TDFX_REJECT(s, "aux buffer used without state");
		ret = tdfx_check_buffer(s, "aux", &s->aux, s->auxstride,
					tdfx_aux_cpp(s));
		if (ret)
			return ret;
	}

	if (fastfill)
		return 0;

	if (s->fbzcolorpath & TDFX_FBZCP_TEXTUREMAP) {
		for (t = 0; t < tdev->num_tmus; t++) {
			ret = tdfx_check_texture(s, t);
			if (ret)
				return ret;
		}
	}

	s->draw_ok = true;
	return 0;
}

/* ================================================================
 * Register writes
 */

static int tdfx_reloc(struct tdfx_submit *s, u32 pos, bool want, u32 *bo)
{
	bool have = s->reloc_pos < s->nr_relocs &&
		    s->relocs[s->reloc_pos].offset == pos;

	if (have != want)
		return TDFX_REJECT(s, "dword %u %s a relocation", pos,
				   want ? "needs" : "may not have");
	if (have)
		*bo = s->relocs[s->reloc_pos++].bo;
	return 0;
}

/* Validate the write of val to reg, *val is replaced by the value to emit */
static int tdfx_reg_write(struct tdfx_submit *s, u32 reg, u32 chip, u32 pos,
			  u32 *val)
{
	struct tdfx_device *tdev = s->tdev;
	u32 kind = tdfx_reg_kind[reg];
	u32 tmus, t, bo = 0, v = *val;
	int ret;

	if ((kind & R_KIND_MASK) == R_NONE ||
	    ((kind & R_NAPALM) && !tdfx_is_napalm(tdev)))
		return TDFX_REJECT(s, "register 0x%x", reg);
	/* The Voodoo2 draws into the fixed buffers of the mode */
	if (tdfx_is_cvg(tdev) && ((kind & R_KIND_MASK) == R_COLADDR ||
				  (kind & R_KIND_MASK) == R_COLSTRIDE ||
				  (kind & R_KIND_MASK) == R_AUXADDR ||
				  (kind & R_KIND_MASK) == R_AUXSTRIDE))
		return TDFX_REJECT(s, "buffer register 0x%x on the Voodoo2", reg);

	if (kind & R_TMU) {
		tmus = chip ? chip >> 1 : (1 << tdev->num_tmus) - 1;
		if ((chip & TDFX_CHIP_FIELD_FBI) || (tmus & ~((1 << tdev->num_tmus) - 1)))
			return TDFX_REJECT(s, "register 0x%x chip field 0x%x", reg, chip);
	} else if ((kind & R_KIND_MASK) != R_FREE &&
		   (kind & R_KIND_MASK) != R_COMBINEMODE &&
		   chip && !(chip & TDFX_CHIP_FIELD_FBI)) {
		return TDFX_REJECT(s, "register 0x%x chip field 0x%x", reg, chip);
	} else {
		tmus = 0;
	}

	ret = tdfx_reloc(s, pos, (kind & R_KIND_MASK) == R_COLADDR ||
			 (kind & R_KIND_MASK) == R_AUXADDR ||
			 (kind & R_KIND_MASK) == R_TEXBASE, &bo);
	if (ret)
		return ret;
	if ((kind & R_KIND_MASK) == R_COLADDR ||
	    (kind & R_KIND_MASK) == R_AUXADDR ||
	    (kind & R_KIND_MASK) == R_TEXBASE) {
		u32 need = (kind & R_KIND_MASK) == R_TEXBASE ?
			   TDFX_SUBMIT_BO_READ : TDFX_SUBMIT_BO_WRITE;

		if (bo >= s->nr_bos)
			return TDFX_REJECT(s, "relocation to bo %u of %u", bo,
					   s->nr_bos);
		if (!(s->bos[bo].flags & need))
			return TDFX_REJECT(s, "bo %u flags 0x%x, need 0x%x", bo,
					   s->bos[bo].flags, need);
	}

	s->draw_ok = false;

	switch (kind & R_KIND_MASK) {
	case R_FREE:
		break;
	case R_FBZCOLORPATH:
		s->fbzcolorpath = v;
		s->set |= S_FBZCOLORPATH;
		break;
	case R_FBZMODE:
		if (tdfx_is_cvg(tdev) && (v & CVG_FBZ_DRAWBUFFER) > CVG_FBZ_DRAW_BACK)
			return TDFX_REJECT(s, "fbzMode draw buffer 0x%x", v);
		v = (v | TDFX_FBZ_RECTCLIP) & ~TDFX_FBZ_YORIGIN;
		s->fbzmode = v;
		s->set |= S_FBZMODE;
		break;
	case R_CLIPLR:
		s->cliplr = v;
		s->set |= S_CLIPLR;
		break;
	case R_CLIPBT:
		s->clipbt = v;
		s->set |= S_CLIPBT;
		break;
	case R_FASTFILL:
		if (v & ~TDFX_FASTFILL_NODITHER)
			return TDFX_REJECT(s, "fastfillCMD 0x%x", v);
		ret = tdfx_check_draw(s, true);
		if (ret)
			return ret;
		break;
	case R_RENDERMODE:
		if ((v & TDFX_RM_3D_MODE) == TDFX_RM_3D_MODE)
			return TDFX_REJECT(s, "renderMode 0x%x", v);
		v &= ~(TDFX_RM_YORIGIN | TDFX_RM_GUARDBAND);
		s->rendermode = v;
		s->set |= S_RENDERMODE;
		break;
	case R_STENCILMODE:
		s->stencilmode = v;
		s->set |= S_STENCILMODE;
		break;
	case R_COMBINEMODE:
		v &= ~TDFX_CM_2PPC;
		break;
	case R_COLADDR:
	case R_AUXADDR:
		if (v % 16 || v >= s->bos[bo].size)
			return TDFX_REJECT(s, "buffer offset 0x%x in bo %u", v, bo);
		if ((kind & R_KIND_MASK) == R_COLADDR) {
			s->col.bo = bo;
			s->col.offset = v;
			s->set |= S_COLADDR;
		} else {
			s->aux.bo = bo;
			s->aux.offset = v;
			s->set |= S_AUXADDR;
		}
		v += s->bos[bo].addr;
		break;
	case R_COLSTRIDE:
	case R_AUXSTRIDE:
		/* Linear only, tiled buffers would need the tile math */
		if (v & ~TDFX_BUFFER_STRIDE)
			return TDFX_REJECT(s, "buffer stride 0x%x", v);
		if ((kind & R_KIND_MASK) == R_COLSTRIDE) {
			s->colstride = v;
			s->set |= S_COLSTRIDE;
		} else {
			s->auxstride = v;
			s->set |= S_AUXSTRIDE;
		}
		break;
	case R_TEXMODE: {
		u32 fmt = (v & TDFX_TM_FORMAT) >> TDFX_TM_FORMAT_SHIFT;

		if ((v & TDFX_TM_COMPRESSED) || fmt == 7 ||
		    (fmt == 15 && !tdfx_is_napalm(tdev)))
			return TDFX_REJECT(s, "textureMode 0x%x", v);
		for (t = 0; t < 2; t++) {
			if (tmus & (1 << t)) {
				s->tmu[t].mode = v;
				s->tmu[t].set |= T_MODE;
			}
		}
		break;
	}
	case R_TLOD:
		if ((v & TDFX_TLOD_MULTIBASE) ||
		    ((v & TDFX_TLOD_TBIG) && (!tdfx_is_napalm(tdev) ||
					      (v & TDFX_TLOD_TSPLIT))))
			return TDFX_REJECT(s, "tLOD 0x%x", v);
		for (t = 0; t < 2; t++) {
			if (tmus & (1 << t)) {
				s->tmu[t].lod = v;
				s->tmu[t].set |= T_LOD;
			}
		}
		break;
	case R_TEXBASE: {
		s64 abs = (s64)(s32)v + s->bos[bo].addr;

		if (tdfx_is_cvg(tdev)) {
			/* A texture lives in the memory of the TMU sampling it */
			for (t = 0; t < 2; t++) {
				if ((tmus & (1 << t)) && s->bos[bo].bo->domain !=
				    (t ? TDFX_GEM_DOMAIN_TMU1 : TDFX_GEM_DOMAIN_TMU0))
					return TDFX_REJECT(s, "TMU%u texture in bo %u of domain 0x%x",
							   t, bo, s->bos[bo].bo->domain);
			}
			if (v % 8)
				return TDFX_REJECT(s, "texture base offset 0x%x", v);
			for (t = 0; t < 2; t++) {
				if (tmus & (1 << t)) {
					s->tmu[t].bo = bo;
					s->tmu[t].offset = (s32)v;
					s->tmu[t].set |= T_BASE;
				}
			}
			v = (u32)(abs >> 3) & CVG_TEXBASE_MASK;
			break;
		}
		if (v % 16)
			return TDFX_REJECT(s, "texture base offset 0x%x", v);
		for (t = 0; t < 2; t++) {
			if (tmus & (1 << t)) {
				s->tmu[t].bo = bo;
				s->tmu[t].offset = (s32)v;
				s->tmu[t].set |= T_BASE;
			}
		}
		/* The draw checks reject unaddressable bases before use */
		if (abs < 0 || abs > TDFX_BUFFER_ADDR_MASK)
			abs = 0;
		v = ((u32)abs & TDFX_TEXBASE_ADDR) | (((u32)abs >> 24) & TDFX_TEXBASE_HI);
		break;
	}
	default:
		return TDFX_REJECT(s, "register 0x%x", reg);
	}

	*val = v;
	return 0;
}

/* Data dwords of a packet 3 vertex for the parameter mask */
static u32 tdfx_vertex_dw(u32 pmask, bool packed)
{
	u32 n = 2;

	if (packed) {
		if (pmask & (TDFX_SETUP_RGB | TDFX_SETUP_A))
			n += 1;
	} else {
		n += (pmask & TDFX_SETUP_RGB) ? 3 : 0;
		n += (pmask & TDFX_SETUP_A) ? 1 : 0;
	}
	n += hweight32(pmask & (TDFX_SETUP_Z | TDFX_SETUP_WFBI |
				TDFX_SETUP_W0 | TDFX_SETUP_W1));
	n += (pmask & TDFX_SETUP_ST0) ? 2 : 0;
	n += (pmask & TDFX_SETUP_ST1) ? 2 : 0;
	return n;
}

/* Length in dwords of the command FIFO packet at p, 0 if malformed */
static u32 tdfx_hw_packet_len(const u32 *p, u32 avail)
{
	u32 hdr = p[0], n;

	switch (hdr & TDFX_PKT_TYPE_MASK) {
	case TDFX_CP_PKT1:
		n = TDFX_PKT1_NWORDS(hdr);
		break;
	case TDFX_CP_PKT3:
		n = TDFX_PKT3_NVERTEX(hdr) *
		    tdfx_vertex_dw(TDFX_PKT3_PMASK(hdr),
				   hdr & TDFX_PKT3_PACKEDCOLOR);
		break;
	case TDFX_CP_PKT4:
		n = hweight32(TDFX_PKT4_MASK(hdr));
		break;
	default:
		return 0;
	}
	return n + 1 <= avail ? n + 1 : 0;
}

/* Validate one command FIFO packet at stream position pos */
static int tdfx_check_hw_packet(struct tdfx_submit *s, u32 pos, u32 len)
{
	u32 *p = &s->cmds[pos];
	u32 hdr = p[0];
	u32 reg = TDFX_PKT_REG(hdr), chip = TDFX_PKT_CHIP(hdr);
	u32 i, n, mask;
	int ret;

	ret = tdfx_reloc(s, pos, false, &i);
	if (ret)
		return ret;

	switch (hdr & TDFX_PKT_TYPE_MASK) {
	case TDFX_CP_PKT1:
		n = TDFX_PKT1_NWORDS(hdr);
		if (hdr & TDFX_PKT_2D || !n || n > TDFX_PKT1_MAX_WORDS ||
		    reg + ((hdr & TDFX_PKT1_INC) ? n - 1 : 0) >= TDFX_3D_NREGS)
			return TDFX_REJECT(s, "packet 1 0x%08x at %u", hdr, pos);
		for (i = 0; i < n; i++) {
			ret = tdfx_reg_write(s, reg + ((hdr & TDFX_PKT1_INC) ? i : 0),
					     chip, pos + 1 + i, &p[1 + i]);
			if (ret)
				return ret;
		}
		return 0;

	case TDFX_CP_PKT4:
		mask = TDFX_PKT4_MASK(hdr);
		if (hdr & (TDFX_PKT_2D | TDFX_PKT4_BOGUS) || !mask ||
		    reg + __fls(mask) >= TDFX_3D_NREGS)
			return TDFX_REJECT(s, "packet 4 0x%08x at %u", hdr, pos);
		for (i = 0, n = 1; mask; i++, mask >>= 1) {
			if (!(mask & 1))
				continue;
			ret = tdfx_reg_write(s, reg + i, chip, pos + n, &p[n]);
			if (ret)
				return ret;
			n++;
		}
		return 0;

	case TDFX_CP_PKT3:
		if ((hdr & TDFX_PKT3_RESERVED) ||
		    TDFX_PKT3_CMD(hdr) > TDFX_PKT3_DDDDDD ||
		    (TDFX_PKT3_PMASK(hdr) & ~0xff))
			return TDFX_REJECT(s, "packet 3 0x%08x at %u", hdr, pos);
		ret = tdfx_check_draw(s, false);
		if (ret)
			return ret;
		/* Vertex data holds no addresses */
		if (s->reloc_pos < s->nr_relocs &&
		    s->relocs[s->reloc_pos].offset < pos + len)
			return TDFX_REJECT(s, "relocation in vertex data at %u",
					   s->relocs[s->reloc_pos].offset);
		return 0;
	}

	return TDFX_REJECT(s, "packet 0x%08x at %u", hdr, pos);
}

/* ================================================================
 * 2D blits
 */

static int tdfx_check_rect(struct tdfx_submit *s, u32 index, u32 offset,
			   u32 pitch, u32 cpp, u32 x, u32 y, u32 w, u32 h,
			   u32 flags, u32 *addr)
{
	struct tdfx_submit_bo *sbo;
	u64 extent;

	if (index >= s->nr_bos)
		return TDFX_REJECT(s, "blit bo %u of %u", index, s->nr_bos);
	sbo = &s->bos[index];
	if (!(sbo->flags & flags))
		return TDFX_REJECT(s, "blit bo %u flags 0x%x, need 0x%x", index,
				   sbo->flags, flags);
	if (!pitch || pitch > TDFX_2D_MAX_PITCH || !w || !h || offset % 16 ||
	    (u64)x + w > TDFX_2D_MAX_COORD || (u64)y + h > TDFX_2D_MAX_COORD ||
	    ((u64)x + w) * cpp > pitch)
		return TDFX_REJECT(s, "blit rect %u,%u %ux%u pitch %u offset 0x%x",
				   x, y, w, h, pitch, offset);

	extent = (u64)offset + (u64)(y + h - 1) * pitch + (u64)(x + w) * cpp;
	if (extent > sbo->size)
		return TDFX_REJECT(s, "blit to 0x%llx beyond bo %u of 0x%llx",
				   extent, index, sbo->size);

	*addr = sbo->addr + offset;
	return 0;
}

static int tdfx_check_blit(struct tdfx_submit *s, u32 pos)
{
	struct drm_tdfx_pkt_blit *pkt = (void *)&s->cmds[pos];
	u32 src, dst;
	int ret;

	if (!pkt->cpp || pkt->cpp > 4)
		return TDFX_REJECT(s, "blit cpp %u", pkt->cpp);

	ret = tdfx_check_rect(s, pkt->src_bo, pkt->src_offset, pkt->src_pitch,
			      pkt->cpp, pkt->src_x, pkt->src_y, pkt->width,
			      pkt->height, TDFX_SUBMIT_BO_READ, &src);
	if (ret)
		return ret;
	ret = tdfx_check_rect(s, pkt->dst_bo, pkt->dst_offset, pkt->dst_pitch,
			      pkt->cpp, pkt->dst_x, pkt->dst_y, pkt->width,
			      pkt->height, TDFX_SUBMIT_BO_WRITE, &dst);
	if (ret)
		return ret;

	/* Emission uses the video memory addresses */
	pkt->src_offset = src;
	pkt->dst_offset = dst;
	return 0;
}

/* The shown area lies inside a scanout buffer, only the display driver flips */
static int tdfx_check_flip(struct tdfx_submit *s, u32 pos, u32 *addr)
{
	const struct drm_tdfx_pkt_flip *pkt = (void *)&s->cmds[pos];
	struct tdfx_submit_bo *sbo;

	if (!s->master)
		return TDFX_REJECT(s, "flip without DRM master");
	if (pkt->bo >= s->nr_bos || pkt->pad || pkt->interval > 256)
		return TDFX_REJECT(s, "flip bo %u interval %u", pkt->bo,
				   pkt->interval);
	sbo = &s->bos[pkt->bo];
	if (!sbo->bo->scanout || !(sbo->flags & TDFX_SUBMIT_BO_READ))
		return TDFX_REJECT(s, "flip of bo %u, no readable scanout buffer",
				   pkt->bo);
	if (!pkt->pitch || pkt->pitch % 16 || pkt->offset % 16 || !pkt->height ||
	    (u64)pkt->offset + (u64)pkt->pitch * pkt->height > sbo->size)
		return TDFX_REJECT(s, "flip offset 0x%x pitch %u height %u beyond 0x%llx",
				   pkt->offset, pkt->pitch, pkt->height, sbo->size);

	*addr = sbo->addr + pkt->offset;
	return 0;
}

/* ================================================================
 * Voodoo2 packets
 */

/* Geometry of a texload level: texels per row and rows, dwords per row */
static void tdfx_texload_size(const struct drm_tdfx_pkt_texload *pkt, u32 *w, u32 *h,
			      u32 *words)
{
	u32 aspect = TDFX_TLOD_ASPECT(pkt->tlod), big = 1 << pkt->level;
	u32 small = max(1u, big >> aspect);
	u32 bpp = pkt->format < 8 ? 1 : 2;

	*w = (pkt->tlod & TDFX_TLOD_S_WIDER) ? big : small;
	*h = (pkt->tlod & TDFX_TLOD_S_WIDER) ? small : big;
	*words = max(1u, *w * bpp / 4);
}

static int tdfx_check_texload(struct tdfx_submit *s, u32 pos, u32 len)
{
	const struct drm_tdfx_pkt_texload *pkt = (void *)&s->cmds[pos];
	const u32 hdr = sizeof(*pkt) / 4;
	struct tdfx_submit_bo *sbo;
	u32 w, h, words, t, bpp;
	s64 lo, hi;

	if (len < hdr || pkt->level > 8 || pkt->format == 7 ||
	    pkt->format > 14 || pkt->base % 8 || pkt->bo >= s->nr_bos ||
	    (pkt->tlod & ~(TDFX_TLOD_S_WIDER | (3 << 21))))
		return TDFX_REJECT(s, "texload bo %u base %d tlod 0x%x format %u level %u",
				   pkt->bo, pkt->base, pkt->tlod, pkt->format, pkt->level);
	tdfx_texload_size(pkt, &w, &h, &words);
	if (len == hdr || (len - hdr) % words || pkt->row >= h ||
	    (len - hdr) / words > h - pkt->row)
		return TDFX_REJECT(s, "texload of %ux%u from row %u in %u dwords", w, h,
				   pkt->row, len - hdr);

	/* The level lies inside the buffer object */
	sbo = &s->bos[pkt->bo];
	bpp = pkt->format < 8 ? 1 : 2;
	lo = pkt->base + tdfx_level_offset(pkt->level, TDFX_TLOD_ASPECT(pkt->tlod), false) * bpp;
	hi = lo + tdfx_level_texels(pkt->level, TDFX_TLOD_ASPECT(pkt->tlod)) * bpp;
	if (!(sbo->flags & TDFX_SUBMIT_BO_WRITE) ||
	    (sbo->bo->domain != TDFX_GEM_DOMAIN_TMU0 &&
	     sbo->bo->domain != TDFX_GEM_DOMAIN_TMU1) || lo < 0 || hi > (s64)sbo->size)
		return TDFX_REJECT(s, "texload into bo %u flags 0x%x domain 0x%x at %lld..%lld of 0x%llx",
				   pkt->bo, sbo->flags, sbo->bo->domain, lo, hi, sbo->size);

	/* The download state replaces the texture state of the TMU */
	t = sbo->bo->domain == TDFX_GEM_DOMAIN_TMU1;
	s->tmu[t].set = 0;
	s->draw_ok = false;
	return 0;
}

static int tdfx_check_cvg_rect(struct tdfx_submit *s, u32 x, u32 y, u32 w, u32 h)
{
	struct tdfx_cvg *cvg = &s->tdev->cvg;

	if (!w || !h || (u64)x + w > cvg->width || (u64)y + h > cvg->height)
		return TDFX_REJECT(s, "rectangle %u,%u %ux%u outside the %ux%u screen",
				   x, y, w, h, cvg->width, cvg->height);
	return 0;
}

static int tdfx_check_lfb(struct tdfx_submit *s, u32 pos, u32 len)
{
	const struct drm_tdfx_pkt_lfb *pkt = (void *)&s->cmds[pos];
	const u32 hdr = sizeof(*pkt) / 4;

	if (len < hdr || pkt->pad || pkt->buffer > TDFX_CVG_AUX || pkt->x % 2 ||
	    pkt->width % 2)
		return TDFX_REJECT(s, "lfb write buffer %u at %u width %u", pkt->buffer,
				   pkt->x, pkt->width);
	if (tdfx_check_cvg_rect(s, pkt->x, pkt->y, pkt->width, pkt->height))
		return -EINVAL;
	if (len - hdr != pkt->height * (pkt->width / 2))
		return TDFX_REJECT(s, "lfb write of %ux%u in %u dwords", pkt->width,
				   pkt->height, len - hdr);
	return 0;
}

static int tdfx_check_swap(struct tdfx_submit *s, u32 pos, u32 len)
{
	const struct drm_tdfx_pkt_swap *pkt = (void *)&s->cmds[pos];

	if (!s->master)
		return TDFX_REJECT(s, "swap without DRM master");
	if (len != sizeof(*pkt) / 4 || pkt->pad || pkt->interval > 255)
		return TDFX_REJECT(s, "swap interval %u", pkt->interval);
	if (!s->tdev->cvg.width)
		return TDFX_REJECT(s, "swap without a video mode");
	return 0;
}

static int tdfx_check_copy(struct tdfx_submit *s, u32 pos, u32 len)
{
	const struct drm_tdfx_pkt_copy *pkt = (void *)&s->cmds[pos];

	if (len != sizeof(*pkt) / 4 || pkt->src > TDFX_CVG_BACK ||
	    pkt->dst > TDFX_CVG_BACK || pkt->src == pkt->dst)
		return TDFX_REJECT(s, "copy from buffer %u to %u", pkt->src, pkt->dst);
	if (tdfx_check_cvg_rect(s, pkt->src_x, pkt->src_y, pkt->width, pkt->height) ||
	    tdfx_check_cvg_rect(s, pkt->dst_x, pkt->dst_y, pkt->width, pkt->height))
		return -EINVAL;
	return 0;
}

/* ================================================================
 * Emission
 */

static int tdfx_emit(struct tdfx_device *tdev, const u32 *data, u32 ndw)
{
	int ret = tdfx_ring_begin(tdev, ndw);

	if (!ret)
		tdfx_ring_write(tdev, data, ndw);
	return ret;
}

/* Batches of the 2D and the 3D engine are executed one after the other */
static int tdfx_engine_mode(struct tdfx_device *tdev, int *mode, int want)
{
	int ret = 0;

	if (*mode && *mode != want)
		ret = tdfx_ring_kick(tdev);
	*mode = want;
	return ret;
}

/*
 * Drop texels cached from memory the CPU or the 2D engine may have
 * written: Glide toggles texBaseAddr around a 3D nop, as the nop alone does
 * not flush on Banshee, followed by a 2D nop.
 */
static int tdfx_emit_tex_flush(struct tdfx_submit *s)
{
	struct tdfx_device *tdev = s->tdev;
	u32 t, n = 0, buf[8 * 2];
	int ret;

	for (t = 0; t < tdev->num_tmus; t++) {
		u32 chip = TDFX_CHIP_FIELD_TMU0 << t;
		u32 base = (s->texbase_set & (1 << t)) ? s->texbase[t] : 0;

		buf[n++] = TDFX_CP_PKT1 | (1 << 16) | (TDFX_REG_TEXBASEADDR << 3) |
			   (chip << 11);
		buf[n++] = ~base & (TDFX_TEXBASE_ADDR | TDFX_TEXBASE_HI);
		buf[n++] = TDFX_CP_PKT1 | (1 << 16) | (TDFX_REG_NOPCMD << 3);
		buf[n++] = 0;
		buf[n++] = TDFX_CP_PKT1 | (1 << 16) | (TDFX_REG_TEXBASEADDR << 3) |
			   (chip << 11);
		buf[n++] = base;
	}
	buf[n++] = TDFX_CP_PKT2 | (TDFX_2D_COMMAND << TDFX_PKT2_SHIFT);
	buf[n++] = TDFX_2D_CMD_NOP | TDFX_2D_CMD_GO;

	ret = tdfx_emit(tdev, buf, n);
	if (ret)
		return ret;

	/* VSA-100: the secondary clip rectangle is not validated, disable it */
	if (tdfx_is_napalm(tdev)) {
		const u32 clip1[3] = {
			TDFX_CP_PKT1 | (2 << 16) | TDFX_PKT1_INC | (0x080 << 3),
			0, 0,
		};

		ret = tdfx_emit(tdev, clip1, ARRAY_SIZE(clip1));
	}
	return ret;
}

/* Remember the texBaseAddr values written for a later texel flush */
static void tdfx_track_texbase(struct tdfx_submit *s, const u32 *p)
{
	u32 hdr = p[0], reg = TDFX_PKT_REG(hdr), chip = TDFX_PKT_CHIP(hdr);
	u32 tmus = chip ? chip >> 1 : 3, i, n, mask, val = 0;
	bool hit = false;

	switch (hdr & TDFX_PKT_TYPE_MASK) {
	case TDFX_CP_PKT1:
		n = TDFX_PKT1_NWORDS(hdr);
		for (i = 0; i < n; i++) {
			if (reg + ((hdr & TDFX_PKT1_INC) ? i : 0) == TDFX_REG_TEXBASEADDR) {
				val = p[1 + i];
				hit = true;
			}
		}
		break;
	case TDFX_CP_PKT4:
		mask = TDFX_PKT4_MASK(hdr);
		for (i = 0, n = 1; mask; i++, mask >>= 1) {
			if (!(mask & 1))
				continue;
			if (reg + i == TDFX_REG_TEXBASEADDR) {
				val = p[n];
				hit = true;
			}
			n++;
		}
		break;
	}

	if (!hit)
		return;
	for (i = 0; i < 2; i++) {
		if (tmus & (1 << i)) {
			s->texbase[i] = val;
			s->texbase_set |= 1 << i;
		}
	}
}

static int tdfx_emit_hw(struct tdfx_submit *s, u32 pos, u32 ndw)
{
	struct tdfx_device *tdev = s->tdev;
	u32 end = pos + ndw;
	int ret;

	while (pos < end) {
		u32 len = tdfx_hw_packet_len(&s->cmds[pos], end - pos);

		tdfx_track_texbase(s, &s->cmds[pos]);
		ret = tdfx_emit(tdev, &s->cmds[pos], len);
		if (ret)
			return ret;
		pos += len;
	}
	return 0;
}

static int tdfx_emit_blit(struct tdfx_submit *s, u32 pos, bool same_bo)
{
	struct tdfx_device *tdev = s->tdev;
	const struct drm_tdfx_pkt_blit *pkt = (void *)&s->cmds[pos];
	u32 fmt = (pkt->cpp == 1 ? 1 : pkt->cpp + 1) << TDFX_2D_FMT_SHIFT;
	u32 cmd = TDFX_2D_CMD_BLT | TDFX_2D_CMD_GO |
		  (TDFX_2D_ROP_SRC << TDFX_2D_CMD_ROP_SHIFT);
	u32 sx = pkt->src_x, sy = pkt->src_y;
	u32 dx = pkt->dst_x, dy = pkt->dst_y;
	u32 buf[2 + 12];
	int ret;

	/* Overlapping copies inside one surface run against the move */
	if (pkt->src_offset == pkt->dst_offset && pkt->src_pitch == pkt->dst_pitch) {
		if (sy < dy)
			cmd |= TDFX_2D_CMD_YBT;
		else if (sy == dy && sx < dx)
			cmd |= TDFX_2D_CMD_XRL;
	}
	if (cmd & TDFX_2D_CMD_YBT) {
		sy += pkt->height - 1;
		dy += pkt->height - 1;
	}
	if (cmd & TDFX_2D_CMD_XRL) {
		sx += pkt->width - 1;
		dx += pkt->width - 1;
	}

	/* The X driver waits for idle before copies within one surface */
	if (same_bo) {
		ret = tdfx_ring_kick(tdev);
		if (ret)
			return ret;
	}

	buf[0] = TDFX_CP_PKT2 | (TDFX_2D_COMMAND << TDFX_PKT2_SHIFT);
	buf[1] = TDFX_2D_CMD_NOP | TDFX_2D_CMD_GO;
	buf[2] = TDFX_CP_PKT2 | ((TDFX_2D_CLIP0MIN | TDFX_2D_CLIP0MAX |
				  TDFX_2D_DSTBASEADDR | TDFX_2D_DSTFORMAT |
				  TDFX_2D_SRCBASEADDR | TDFX_2D_COMMANDEXTRA |
				  TDFX_2D_SRCFORMAT | TDFX_2D_SRCXY |
				  TDFX_2D_DSTSIZE | TDFX_2D_DSTXY |
				  TDFX_2D_COMMAND) << TDFX_PKT2_SHIFT);
	buf[3] = (pkt->dst_y << 16) | pkt->dst_x;
	buf[4] = ((pkt->dst_y + pkt->height) << 16) | (pkt->dst_x + pkt->width);
	buf[5] = pkt->dst_offset;
	buf[6] = pkt->dst_pitch | fmt;
	buf[7] = pkt->src_offset;
	buf[8] = 0;			/* no color keys */
	buf[9] = pkt->src_pitch | fmt;
	buf[10] = (sy << 16) | sx;
	buf[11] = (pkt->height << 16) | pkt->width;
	buf[12] = (dy << 16) | dx;
	buf[13] = cmd;

	ret = tdfx_emit(tdev, buf, ARRAY_SIZE(buf));
	if (!ret && same_bo)
		ret = tdfx_ring_kick(tdev);
	return ret;
}

/*
 * Glide grTexDownloadMipMapLevelPartial: the texture's own textureMode,
 * tLOD and texBaseAddr, one packet 5 per row addressed by LOD and T; 8 bit
 * texels download sequentially (SST_SEQ_8_DOWNLD)
 */
#define CVG_TM_SEQ_8_DOWNLD	(1u << 31)

static int tdfx_emit_texload(struct tdfx_submit *s, u32 pos)
{
	const struct drm_tdfx_pkt_texload *pkt = (void *)&s->cmds[pos];
	const u32 *data = &s->cmds[pos + sizeof(*pkt) / 4];
	struct tdfx_submit_bo *sbo = &s->bos[pkt->bo];
	u32 t = sbo->bo->domain == TDFX_GEM_DOMAIN_TMU1;
	u32 lod = 8 - pkt->level, w, h, words, row;
	const u32 state[4] = {
		TDFX_CP_PKT4 | (0xb << 15) | ((CVG_CHIP_TMU(t) >> 10) << 11) |
		(CVG_TEXTUREMODE / 4) << 3,
		pkt->format << TDFX_TM_FORMAT_SHIFT |
		(pkt->format < 8 ? CVG_TM_SEQ_8_DOWNLD : 0),
		(lod << 2) | (8 << 8) | pkt->tlod,
		(u32)(((s64)sbo->addr + pkt->base) >> 3) & CVG_TEXBASE_MASK,
	};
	int ret;

	tdfx_texload_size(pkt, &w, &h, &words);
	/* the rows from pkt->row, as many as the packet carries */
	h = (TDFX_PKT_NDW(s->cmds[pos - 1]) - sizeof(*pkt) / 4) / words;
	ret = tdfx_emit(s->tdev, state, ARRAY_SIZE(state));
	for (row = 0; !ret && row < h; row++) {
		const u32 hdr[2] = {
			CVG_PKT5_TEXTURE | (words << CVG_PKT5_NWORDS_SHIFT) | CVG_PKT5,
			(t << 21) | (lod << 17) | ((pkt->row + row) << 9),
		};

		ret = tdfx_ring_begin(s->tdev, 2 + words);
		if (ret)
			break;
		tdfx_ring_write(s->tdev, hdr, 2);
		tdfx_ring_write(s->tdev, data + row * words, words);
	}
	return ret;
}

/* Pixel rows by packet 5 into the LFB space, lfbMode set before */
static int tdfx_emit_lfb(struct tdfx_submit *s, u32 pos)
{
	const struct drm_tdfx_pkt_lfb *pkt = (void *)&s->cmds[pos];
	const u32 *data = &s->cmds[pos + sizeof(*pkt) / 4];
	u32 n = pkt->width / 2, y;
	u32 mode = pkt->buffer == TDFX_CVG_AUX ? CVG_LFB_ZZ :
		   CVG_LFB_565 | (pkt->buffer << CVG_LFB_WRBUF_SHIFT);
	const u32 cmd[2] = {
		TDFX_CP_PKT1 | (1 << 16) | CVG_PKT_FBI | (CVG_LFBMODE / 4) << 3, mode,
	};
	int ret;

	ret = tdfx_emit(s->tdev, cmd, ARRAY_SIZE(cmd));
	if (ret)
		return ret;
	s->tdev->cvg.lfbmode = mode;
	for (y = 0; y < pkt->height; y++) {
		const u32 hdr[2] = {
			CVG_PKT5_LFB | (n << CVG_PKT5_NWORDS_SHIFT) | CVG_PKT5,
			(pkt->y + y) * CVG_LFB_STRIDE + pkt->x * 2,
		};

		ret = tdfx_ring_begin(s->tdev, 2 + n);
		if (ret)
			return ret;
		tdfx_ring_write(s->tdev, hdr, 2);
		tdfx_ring_write(s->tdev, data + y * n, n);
	}
	return 0;
}

/* swapbufferCMD exchanges the roles of the two color buffers */
static int tdfx_emit_swap(struct tdfx_submit *s, u32 pos)
{
	const struct drm_tdfx_pkt_swap *pkt = (void *)&s->cmds[pos];
	const u32 cmd[2] = {
		TDFX_CP_PKT1 | (1 << 16) | CVG_PKT_FBI | (TDFX_REG_SWAPBUFFERCMD << 3),
		pkt->interval ? TDFX_SWAP_VSYNC |
				((pkt->interval - 1) << TDFX_SWAP_INTERVAL_SHIFT) : 0,
	};
	int ret = tdfx_emit(s->tdev, cmd, ARRAY_SIZE(cmd));

	if (!ret)
		s->tdev->cvg.front ^= 1;
	return ret;
}

/* Screen to screen blit between the tiled color buffers */
static int tdfx_emit_copy(struct tdfx_submit *s, u32 pos)
{
	const struct drm_tdfx_pkt_copy *pkt = (void *)&s->cmds[pos];
	struct tdfx_cvg *cvg = &s->tdev->cvg;
	u32 src = (pkt->src == TDFX_CVG_FRONT ? cvg->front : cvg->front ^ 1) * cvg->mem_offset;
	u32 dst = (pkt->dst == TDFX_CVG_FRONT ? cvg->front : cvg->front ^ 1) * cvg->mem_offset;
	const u32 cmd[9] = {
		TDFX_CP_PKT1 | (3 << 16) | TDFX_PKT1_INC | CVG_PKT_FBI |
		(CVG_BLTSRCBASEADDR / 4) << 3,
		src, dst, cvg->tiles | cvg->tiles << 16,
		TDFX_CP_PKT1 | (4 << 16) | TDFX_PKT1_INC | CVG_PKT_FBI |
		(CVG_BLTSRCXY / 4) << 3,
		pkt->src_y << 16 | pkt->src_x,
		pkt->dst_y << 16 | pkt->dst_x,
		(pkt->height - 1) << 16 | (pkt->width - 1),
		CVG_BLTROP_COPY,
	};
	const u32 go[2] = {
		TDFX_CP_PKT1 | (1 << 16) | CVG_PKT_FBI | (CVG_BLTCOMMAND / 4) << 3,
		CVG_BLT_SCR2SCR | CVG_BLT_SRC_TILED | CVG_BLT_DST_TILED | CVG_BLT_GO,
	};
	int ret = tdfx_emit(s->tdev, cmd, ARRAY_SIZE(cmd));

	if (!ret)
		ret = tdfx_emit(s->tdev, go, ARRAY_SIZE(go));
	return ret;
}

static int tdfx_emit_flip(struct tdfx_submit *s, u32 pos)
{
	const struct drm_tdfx_pkt_flip *pkt = (void *)&s->cmds[pos];
	u32 swap = 0, buf[4];

	if (pkt->interval)
		swap = TDFX_SWAP_VSYNC |
		       ((pkt->interval - 1) << TDFX_SWAP_INTERVAL_SHIFT);

	buf[0] = TDFX_CP_PKT1 | (1 << 16) | (TDFX_REG_LEFTOVERLAYBUF << 3);
	buf[1] = pkt->offset;
	buf[2] = TDFX_CP_PKT1 | (1 << 16) | (TDFX_REG_SWAPBUFFERCMD << 3);
	buf[3] = swap;
	return tdfx_emit(s->tdev, buf, ARRAY_SIZE(buf));
}

/* ================================================================
 * Parsing
 */

static int tdfx_submit_parse(struct tdfx_submit *s, bool emit)
{
	struct tdfx_device *tdev = s->tdev;
	int mode = 0, ret;
	u32 pos = 0;

	s->reloc_pos = 0;
	s->set = 0;
	s->draw_ok = false;
	memset(s->tmu, 0, sizeof(s->tmu));
	s->texbase_set = 0;

	while (pos < s->ndw) {
		u32 hdr = s->cmds[pos];
		u32 type = TDFX_PKT_TYPE(hdr), len = TDFX_PKT_NDW(hdr);
		u32 data = pos + 1;

		if (!emit) {
			u32 unused;

			ret = tdfx_reloc(s, pos, false, &unused);
			if (ret)
				return ret;
		}

		if (len > s->ndw - data)
			return TDFX_REJECT(s, "packet 0x%x at %u overruns %u dwords",
					   hdr, pos, s->ndw);

		switch (type) {
		case TDFX_PKT_HW:
			if (emit && tdfx_is_cvg(tdev)) {
				ret = tdfx_emit_hw(s, data, len);
				break;
			}
			if (emit) {
				if (!mode) {
					mode = TDFX_MODE_3D;
					ret = tdfx_emit_tex_flush(s);
				} else {
					ret = tdfx_engine_mode(tdev, &mode, TDFX_MODE_3D);
					if (!ret && !tdev->batch_ndw)
						ret = tdfx_emit_tex_flush(s);
				}
				if (!ret)
					ret = tdfx_emit_hw(s, data, len);
				break;
			}
			ret = 0;
			while (!ret && data < pos + 1 + len) {
				u32 n = tdfx_hw_packet_len(&s->cmds[data],
							   pos + 1 + len - data);

				if (!n)
					return TDFX_REJECT(s, "malformed command packet 0x%08x at %u",
							   s->cmds[data], data);
				ret = tdfx_check_hw_packet(s, data, n);
				data += n;
			}
			break;

		case TDFX_PKT_BLIT:
			if (len != sizeof(struct drm_tdfx_pkt_blit) / 4 || tdfx_is_cvg(tdev))
				return TDFX_REJECT(s, "blit packet of %u dwords", len);
			if (emit) {
				const struct drm_tdfx_pkt_blit *pkt =
					(void *)&s->cmds[data];

				ret = tdfx_engine_mode(tdev, &mode, TDFX_MODE_2D);
				if (!ret)
					ret = tdfx_emit_blit(s, data,
							     pkt->src_bo == pkt->dst_bo);
				break;
			}
			if (s->reloc_pos < s->nr_relocs &&
			    s->relocs[s->reloc_pos].offset < data + len)
				return TDFX_REJECT(s, "relocation in blit packet");
			ret = tdfx_check_blit(s, data);
			break;

		case TDFX_PKT_FLIP:
			if (len != sizeof(struct drm_tdfx_pkt_flip) / 4 || tdfx_is_cvg(tdev))
				return TDFX_REJECT(s, "flip packet of %u dwords", len);
			if (emit) {
				ret = tdfx_engine_mode(tdev, &mode, TDFX_MODE_3D);
				if (!ret)
					ret = tdfx_emit_flip(s, data);
				break;
			}
			if (s->reloc_pos < s->nr_relocs &&
			    s->relocs[s->reloc_pos].offset < data + len)
				return TDFX_REJECT(s, "relocation in flip packet");
			ret = tdfx_check_flip(s, data, &s->cmds[data + 1]);
			break;

		case TDFX_PKT_TEXLOAD:
		case TDFX_PKT_LFB:
		case TDFX_PKT_SWAP:
		case TDFX_PKT_COPY:
			if (!tdfx_is_cvg(tdev))
				return TDFX_REJECT(s, "packet 0x%x at %u", hdr, pos);
			if (emit) {
				ret = type == TDFX_PKT_TEXLOAD ? tdfx_emit_texload(s, data) :
				      type == TDFX_PKT_LFB ? tdfx_emit_lfb(s, data) :
				      type == TDFX_PKT_SWAP ? tdfx_emit_swap(s, data) :
				      tdfx_emit_copy(s, data);
				break;
			}
			if (s->reloc_pos < s->nr_relocs &&
			    s->relocs[s->reloc_pos].offset < data + len)
				return TDFX_REJECT(s, "relocation in packet 0x%x", hdr);
			ret = type == TDFX_PKT_TEXLOAD ? tdfx_check_texload(s, data, len) :
			      type == TDFX_PKT_LFB ? tdfx_check_lfb(s, data, len) :
			      type == TDFX_PKT_SWAP ? tdfx_check_swap(s, data, len) :
			      tdfx_check_copy(s, data, len);
			break;

		default:
			return TDFX_REJECT(s, "packet 0x%x at %u", hdr, pos);
		}
		if (ret)
			return ret;
		pos += 1 + len;
	}

	if (!emit && s->reloc_pos != s->nr_relocs)
		return TDFX_REJECT(s, "relocation at %u outside address registers",
				   s->relocs[s->reloc_pos].offset);
	return 0;
}

/* ================================================================
 * Submission
 */

static int tdfx_engine_wait(struct tdfx_device *tdev, struct drm_file *file_priv)
{
	int ret;

	for (;;) {
		ret = wait_event_interruptible(tdev->engine_queue,
				!tdev->engine_owner ||
				tdev->engine_owner == file_priv);
		if (ret)
			return ret;

		mutex_lock(&tdev->submit_lock);
		if (!tdev->engine_owner || tdev->engine_owner == file_priv)
			return 0;
		mutex_unlock(&tdev->submit_lock);
	}
}

int tdfx_submit_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct tdfx_device *tdev = to_tdfx_device(dev);
	struct drm_tdfx_submit *args = data;
	struct drm_tdfx_submit_bo *ubos = NULL;
	struct drm_tdfx_reloc *relocs = NULL;
	struct tdfx_submit s = {
		.tdev = tdev,
		.master = drm_is_current_master(file_priv),
	};
	struct dma_fence *fence;
	struct drm_exec exec;
	ktime_t t0 = ktime_get(), tv;
	u64 seq_start;
	u32 i;
	int ret;

	if (args->flags || !args->cmds_size || args->cmds_size % 4 ||
	    args->cmds_size > TDFX_MAX_SUBMIT_SIZE ||
	    args->nr_bos > TDFX_MAX_SUBMIT_BOS ||
	    args->nr_relocs > TDFX_MAX_SUBMIT_SIZE / 4)
		return TDFX_REJECT(&s, "flags 0x%x, %u bytes, %u bos, %u relocs",
				   args->flags, args->cmds_size, args->nr_bos,
				   args->nr_relocs);

	s.ndw = args->cmds_size / 4;
	s.cmds = kvmalloc(args->cmds_size, GFP_KERNEL);
	ubos = kvmalloc_array(args->nr_bos, sizeof(*ubos), GFP_KERNEL);
	relocs = kvmalloc_array(args->nr_relocs, sizeof(*relocs), GFP_KERNEL);
	s.bos = kvcalloc(args->nr_bos, sizeof(*s.bos), GFP_KERNEL);
	if (!s.cmds || (args->nr_bos && (!ubos || !s.bos)) ||
	    (args->nr_relocs && !relocs)) {
		ret = -ENOMEM;
		goto out_free;
	}

	if (copy_from_user(s.cmds, u64_to_user_ptr(args->cmds), args->cmds_size) ||
	    copy_from_user(ubos, u64_to_user_ptr(args->bos),
			   args->nr_bos * sizeof(*ubos)) ||
	    copy_from_user(relocs, u64_to_user_ptr(args->relocs),
			   args->nr_relocs * sizeof(*relocs))) {
		ret = -EFAULT;
		goto out_free;
	}

	for (i = 0; i < args->nr_relocs; i++) {
		if (relocs[i].offset >= s.ndw ||
		    (i && relocs[i].offset <= relocs[i - 1].offset)) {
			ret = TDFX_REJECT(&s, "relocation %u at %u unsorted or outside",
					  i, relocs[i].offset);
			goto out_free;
		}
	}
	s.relocs = relocs;
	s.nr_relocs = args->nr_relocs;

	for (i = 0; i < args->nr_bos; i++) {
		struct drm_gem_object *gem;

		if (!ubos[i].flags ||
		    ubos[i].flags & ~(TDFX_SUBMIT_BO_READ | TDFX_SUBMIT_BO_WRITE)) {
			ret = TDFX_REJECT(&s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s.bos[s.nr_bos].bo = to_tdfx_bo(gem);
		s.bos[s.nr_bos].flags = ubos[i].flags;
		s.bos[s.nr_bos].size = gem->size;
		s.nr_bos++;
		if (tdfx_is_cvg(tdev) ? (to_tdfx_bo(gem)->domain != TDFX_GEM_DOMAIN_TMU0 &&
					 to_tdfx_bo(gem)->domain != TDFX_GEM_DOMAIN_TMU1) :
		    to_tdfx_bo(gem)->domain != TDFX_GEM_DOMAIN_VRAM) {
			ret = TDFX_REJECT(&s, "bo %u of domain 0x%x not usable by the engine",
					  i, to_tdfx_bo(gem)->domain);
			goto out_put;
		}
	}

	ret = tdfx_engine_wait(tdev, file_priv);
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

	/* Everything lives in video memory, addresses are known up front */
	tv = ktime_get();
	for (i = 0; i < s.nr_bos; i++) {
		struct tdfx_bo *bo = s.bos[i].bo;

		/* Voodoo2 textures stay where they were created */
		tdfx_bo_placement(bo, tdfx_is_cvg(tdev) ? bo->domain : TDFX_GEM_DOMAIN_VRAM);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(dev, "submit: bo %u of %zu bytes not placed: %d\n",
				       i, bo->tbo.base.size, ret);
			goto out_unlock;
		}
	}
	for (i = 0; i < s.nr_bos; i++)
		s.bos[i].addr = tdfx_bo_vram_offset(s.bos[i].bo);

	/* Validate the whole stream before anything reaches the engine */
	ret = tdfx_submit_parse(&s, false);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), tv)),
		     &tdev->stats.validate_ns);
	if (ret)
		goto out_unlock;

	tdev->swizzle = tdfx_aperture_swizzle(tdev);
	seq_start = tdev->seq_queued;
	ret = tdfx_submit_parse(&s, true);
	if (!ret)
		ret = tdfx_ring_kick(tdev);
	if (ret) {
		/* Drop a partially built batch */
		tdev->wptr = tdev->batch_start;
		tdev->batch_ndw = 0;
	}

	/* Batches queued before a failure still reference the buffers */
	if (tdev->seq_queued != seq_start) {
		fence = tdfx_fence_create(tdev, tdev->seq_queued);
		if (!fence) {
			tdfx_wait_idle_locked(tdev);
		} else {
			/* One fence per object: a listed duplicate has only
			 * one reserved slot, its uses are combined
			 */
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags = 0;
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags |= s.bos[i].flags;
			for (i = 0; i < s.nr_bos; i++) {
				struct tdfx_bo *bo = s.bos[i].bo;

				if (!bo->submit_flags)
					continue;
				dma_resv_add_fence(bo->tbo.base.resv, fence,
						   (bo->submit_flags & TDFX_SUBMIT_BO_WRITE) ?
						   DMA_RESV_USAGE_WRITE :
						   DMA_RESV_USAGE_READ);
				bo->submit_flags = 0;
			}
			dma_fence_put(fence);
		}
	}

out_unlock:
	drm_exec_fini(&exec);
	mutex_unlock(&tdev->submit_lock);
	atomic64_inc(&tdev->stats.submits);
	atomic64_add(args->cmds_size, &tdev->stats.cmd_bytes);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)), &tdev->stats.submit_ns);
out_put:
	for (i = 0; i < s.nr_bos; i++)
		drm_gem_object_put(&s.bos[i].bo->tbo.base);
out_free:
	kvfree(s.bos);
	kvfree(relocs);
	kvfree(ubos);
	kvfree(s.cmds);
	return ret;
}

/* ================================================================
 * Engine ownership of the 2D display driver
 */

int tdfx_engine_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv)
{
	struct tdfx_device *tdev = to_tdfx_device(dev);
	struct drm_tdfx_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	switch (args->op) {
	case TDFX_ENGINE_ACQUIRE:
		mutex_lock(&tdev->submit_lock);
		if (tdev->engine_owner && tdev->engine_owner != file_priv) {
			ret = -EBUSY;
		} else if (tdev->engine_owner != file_priv) {
			ret = tdfx_wait_idle_locked(tdev);
			if (!ret) {
				/* The display driver installs its own FIFO */
				tdfx_fifo_uninstall(tdev);
				tdev->engine_owner = file_priv;
				tdev->engine_since = ktime_get();
				atomic64_inc(&tdev->stats.engine_acquires);
			}
		}
		mutex_unlock(&tdev->submit_lock);
		return ret;
	case TDFX_ENGINE_RELEASE:
		if (tdev->engine_owner != file_priv)
			return -EINVAL;
		tdfx_engine_release(tdev, file_priv);
		return 0;
	default:
		return -EINVAL;
	}
}

void tdfx_engine_release(struct tdfx_device *tdev, struct drm_file *file_priv)
{
	mutex_lock(&tdev->submit_lock);
	if (tdev->engine_owner == file_priv) {
		tdev->engine_owner = NULL;
		atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), tdev->engine_since)),
			     &tdev->stats.engine_held_ns);
		/* Our ring is installed anew from its start */
		tdev->wptr = 0;
		tdev->batch_start = 0;
		tdev->batch_ndw = 0;
		tdfx_check_lfb_tiling(tdev);
	}
	mutex_unlock(&tdev->submit_lock);
	wake_up_all(&tdev->engine_queue);
}
