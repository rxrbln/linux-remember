// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Command submission of the 3Dlabs GLINT driver, GLINT Gamma stream.
 *
 * Clients send GLINT commands (tag/data writes) restricted to the tags of
 * the rendering units, the kernel owns all registers that address memory
 * and derives them from validated buffer objects.  Rendering is confined
 * to the render target by the always enabled screen scissor, local buffer
 * writes require a depth buffer and texel downloads go through the
 * TEXUPLOAD packet.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/dma-resv.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_exec.h>

#include "glint_drv.h"

enum glint_tag_class {
	GLINT_TAG_DENY = 0,
	GLINT_TAG_OK,
	GLINT_TAG_C_RASTERIZERMODE,
	GLINT_TAG_C_SCISSORMODE,
	GLINT_TAG_C_FBREADMODE,
	GLINT_TAG_C_LBREADMODE,
	GLINT_TAG_C_FBWRITEMODE,
	GLINT_TAG_C_LBWRITEMODE,
};

/* Tags accepted in REGS packets, names after the gamma register database */
static const u8 glint_tag_class[GLINT_NUM_TAGS] = {
	/* MX rasterizer */
	[0x000 ... 0x00d] = GLINT_TAG_OK,	/* coordinates, Render, Continue */
	[0x010 ... 0x013] = GLINT_TAG_OK,	/* PointTable */
	[GLINT_TAG_RASTERIZERMODE] = GLINT_TAG_C_RASTERIZERMODE,
	[0x015] = GLINT_TAG_OK,			/* YLimits */
	[0x017] = GLINT_TAG_OK,			/* WaitForCompletion */
	[GLINT_TAG_SCISSORMODE] = GLINT_TAG_C_SCISSORMODE,
	[0x031 ... 0x032] = GLINT_TAG_OK,	/* ScissorMinXY, ScissorMaxXY */
	[0x034 ... 0x038] = GLINT_TAG_OK,	/* stipple modes and counters */
	[0x040 ... 0x05f] = GLINT_TAG_OK,	/* AreaStipplePattern */
	[0x070 ... 0x07d] = GLINT_TAG_OK,	/* texture address unit */
	[0x091 ... 0x092] = GLINT_TAG_OK,	/* TextureFormat, TextureCacheControl */
	[0x095] = GLINT_TAG_OK,			/* GLINTBorderColor */
	[0x098 ... 0x099] = GLINT_TAG_OK,	/* TexelLUTIndex, TexelLUTData */
	[0x09c ... 0x09e] = GLINT_TAG_OK,	/* TextureFilterMode, chroma */
	[0x0c0 ... 0x0cd] = GLINT_TAG_OK,	/* Texel, Interp, TextureFilter */
	[0x0d0 ... 0x0d6] = GLINT_TAG_OK,	/* texture color, fog */
	[0x0d9 ... 0x0de] = GLINT_TAG_OK,	/* Ks, Kd */
	[0x0f0 ... 0x0fe] = GLINT_TAG_OK,	/* color DDA */
	[0x100 ... 0x106] = GLINT_TAG_OK,	/* alpha, blend, dither, logic op */
	[0x108] = GLINT_TAG_OK,			/* RouterMode */
	[GLINT_TAG_LBREADMODE] = GLINT_TAG_C_LBREADMODE,
	[0x111] = GLINT_TAG_OK,			/* LBReadFormat */
	[GLINT_TAG_LBWRITEMODE] = GLINT_TAG_C_LBWRITEMODE,
	[0x119] = GLINT_TAG_OK,			/* LBWriteFormat */
	[0x130 ... 0x13c] = GLINT_TAG_OK,	/* window, stencil, depth */
	[GLINT_TAG_FBREADMODE] = GLINT_TAG_C_FBREADMODE,
	[0x153 ... 0x155] = GLINT_TAG_OK,	/* FBColor, FBData, FBSourceData */
	[GLINT_TAG_FBWRITEMODE] = GLINT_TAG_C_FBWRITEMODE,
	[0x158 ... 0x159] = GLINT_TAG_OK,	/* FBHardwareWriteMask, FBBlockColor */
	[0x15f ... 0x17f] = GLINT_TAG_OK,	/* pattern RAM */
	[0x18d ... 0x18e] = GLINT_TAG_OK,	/* FBBlockColorU/L */
	[0x190 ... 0x198] = GLINT_TAG_OK,	/* specular texture DDA */
	[0x1a0 ... 0x1a8] = GLINT_TAG_OK,	/* diffuse texture DDA */
	[0x1d0 ... 0x1df] = GLINT_TAG_OK,	/* TexelLUT */
	[0x1e1 ... 0x1e3] = GLINT_TAG_OK,	/* chroma test */

	/* Gamma geometry processor */
	[0x200 ... 0x20c] = GLINT_TAG_OK,	/* V0Fixed */
	[0x210 ... 0x21c] = GLINT_TAG_OK,	/* V1Fixed */
	[0x220 ... 0x22c] = GLINT_TAG_OK,	/* V2Fixed */
	[0x230 ... 0x23c] = GLINT_TAG_OK,	/* V0Float */
	[0x240 ... 0x24c] = GLINT_TAG_OK,	/* V1Float */
	[0x250 ... 0x25c] = GLINT_TAG_OK,	/* V2Float */
	[0x260 ... 0x265] = GLINT_TAG_OK,	/* DeltaMode, triangle and line setup */
	[0x290 ... 0x29e] = GLINT_TAG_OK,	/* bias, point, line, triangle, rectangle */
	[0x2a1 ... 0x2a6] = GLINT_TAG_OK,	/* transform, geometry, lighting modes */
	[0x2b2 ... 0x2b4] = GLINT_TAG_OK,	/* Begin, End, EdgeFlag */
	[0x2b7] = GLINT_TAG_OK,			/* TransformCurrent */
	[0x2b9 ... 0x2ba] = GLINT_TAG_OK,	/* SaveCurrent, RestoreCurrent */
	[0x2d4] = GLINT_TAG_OK,			/* GeomRectangle */
	[0x2f4] = GLINT_TAG_OK,			/* DrawRectangle2D */
	[0x300 ... 0x348] = GLINT_TAG_OK,	/* vertex data, matrices */
	[0x350 ... 0x37e] = GLINT_TAG_OK,	/* texture matrix, viewport, fog */
	[0x380 ... 0x397] = GLINT_TAG_OK,	/* user clip planes */
	[0x39d ... 0x4ff] = GLINT_TAG_OK,	/* raster position, lights */
	[0x500 ... 0x502] = GLINT_TAG_OK,	/* scene ambient color */
	[0x510 ... 0x51d] = GLINT_TAG_OK,	/* front material */
	[0x520 ... 0x52d] = GLINT_TAG_OK,	/* back material */
	[0x550 ... 0x563] = GLINT_TAG_OK,	/* mode And/Or */
};

/* Partial products of the supported widths, indexed by width / 32, from
 * the X driver; -1 marks widths the hardware cannot address
 */
static const s16 glint_partprod[] = {
	-1, 1, 2, 10, 3, 11, 19, 83,
	4, 12, 20, 84, 28, 92, 156, -1,
	5, 13, 21, 85, 29, 93, 157, -1,
	37, 101, 165, 229, -1, -1, -1, -1,
	6, 14, 22, 86, 30, 94, 158, -1,
	38, 102, 166, -1, 230, -1, -1, -1,
	46, 110, 174, -1, 238, -1, -1, -1,
	302, -1, -1, -1, -1, -1, -1, -1,
	7, -1, 23, 87, 31, 95, 159, -1,
	39, 103, 167, -1, 231, -1, -1, -1,
	47, 111, 175, -1, 239, -1, -1, -1,
	303, -1, -1, -1, -1, -1, -1, -1,
	55, 119, 183, -1, 247, -1, -1, -1,
	311, -1, -1, -1, -1, -1, -1, -1,
	375, -1, -1, -1, -1, -1, -1, -1,
	-1, -1, -1, -1, -1, -1, -1, -1,
	63,
};

#define GLINT_MAX_HEIGHT	4096

static bool glint_dual(struct glint_submit *s)
{
	return s->gdev->num_rast == 2;
}

static void glint_reg(struct glint_submit *s, u32 tag, u32 val)
{
	glint_ring_reg(s->gdev, tag, val);
}

/* ================================================================
 * Kernel owned state
 */

/* Worst case dwords emitted by glint_gamma_emit_reset() */
#define GLINT_RESET_DWORDS	(2 * (10 + 34 + GLINT_TXBASEADDR_COUNT))

static void glint_state_reset(struct glint_submit *s)
{
	s->has_color = false;
	s->has_depth = false;
	s->fb_pprod = 0;
	s->lb_pprod = 0;
	s->lb_base = s->lb_dummy;
}

/* Engine defaults of the X driver, no render target */
int glint_gamma_emit_reset(struct glint_submit *s)
{
	struct glint_device *gdev = s->gdev;
	int ret, i;

	ret = glint_ring_begin(gdev, GLINT_RESET_DWORDS);
	if (ret)
		return ret;

	if (glint_dual(s)) {
		glint_reg(s, GLINT_TAG_BROADCASTMASK, 1);
		glint_reg(s, GLINT_TAG_SCANLINEOWNERSHIP, 1);
		glint_reg(s, GLINT_TAG_BROADCASTMASK, 2);
		glint_reg(s, GLINT_TAG_SCANLINEOWNERSHIP, 5);
		glint_reg(s, GLINT_TAG_BROADCASTMASK, 3);
	}
	glint_reg(s, GLINT_TAG_FILTERMODE, GLINT_FILTER_PASS_SYNC);
	glint_reg(s, GLINT_TAG_RASTERIZERMODE,
		  glint_dual(s) ? GLINT_RM_MULTIGLINT : 0);
	glint_reg(s, GLINT_TAG_SCISSORMODE, GLINT_SCISSOR_SCREEN);
	glint_reg(s, GLINT_TAG_SCREENSIZE, 0);
	glint_reg(s, GLINT_TAG_PIXELSIZE, 0);

	glint_reg(s, GLINT_TAG_WINDOWORIGIN, 0);
	glint_reg(s, GLINT_TAG_FBREADMODE, 0);
	glint_reg(s, GLINT_TAG_LBREADMODE, 0);
	glint_reg(s, GLINT_TAG_FBWRITEMODE, 0);
	glint_reg(s, GLINT_TAG_LBWRITEMODE, 0);
	glint_reg(s, GLINT_TAG_FBPIXELOFFSET, 0);
	glint_reg(s, GLINT_TAG_FBSOURCEOFFSET, 0);
	glint_reg(s, GLINT_TAG_LBSOURCEOFFSET, 0);
	glint_reg(s, GLINT_TAG_LBWINDOWOFFSET, 0);
	glint_reg(s, GLINT_TAG_FBWINDOWBASE, 0);
	glint_reg(s, GLINT_TAG_LBWINDOWBASE, s->lb_dummy);
	glint_reg(s, GLINT_TAG_TEXTUREDOWNLOADOFFSET, 0);
	glint_reg(s, GLINT_TAG_TEXTUREREADMODE, 0);
	for (i = 0; i < GLINT_TXBASEADDR_COUNT; i++)
		glint_reg(s, GLINT_TAG_TXBASEADDR(i), s->lb_dummy << 5);

	glint_reg(s, GLINT_TAG_DITHERMODE, 0);
	glint_reg(s, GLINT_TAG_ALPHABLENDMODE, 0);
	glint_reg(s, GLINT_TAG_COLORDDAMODE, 0);
	glint_reg(s, GLINT_TAG_TEXTURECOLORMODE, 0);
	glint_reg(s, GLINT_TAG_TEXTUREADDRESSMODE, 0);
	glint_reg(s, GLINT_TAG_WINDOW, 0);
	glint_reg(s, GLINT_TAG_DEPTHMODE, 0);
	glint_reg(s, GLINT_TAG_STENCILMODE, 0);
	glint_reg(s, GLINT_TAG_ROUTERMODE, 0);
	glint_reg(s, GLINT_TAG_FOGMODE, 0);
	glint_reg(s, GLINT_TAG_ANTIALIASMODE, 0);
	glint_reg(s, GLINT_TAG_ALPHATESTMODE, 0);
	glint_reg(s, GLINT_TAG_AREASTIPPLEMODE, 0);
	glint_reg(s, GLINT_TAG_LINESTIPPLEMODE, 0);
	glint_reg(s, GLINT_TAG_UPDATELINESTIPPLE, 0);
	glint_reg(s, GLINT_TAG_LOGICALOPMODE, 0);
	glint_reg(s, GLINT_TAG_STATISTICMODE, 0);
	glint_reg(s, GLINT_TAG_PATTERNRAMMODE, 0);
	glint_reg(s, GLINT_TAG_CHROMATESTMODE, 0);
	glint_reg(s, GLINT_TAG_FBHARDWAREWRITEMASK, 0xffffffff);
	glint_reg(s, GLINT_TAG_FBSOFTWAREWRITEMASK, 0xffffffff);

	glint_state_reset(s);
	return 0;
}

static u32 glint_gamma_fixup(struct glint_submit *s, u8 cls, u32 val)
{
	switch (cls) {
	case GLINT_TAG_C_RASTERIZERMODE:
		val &= ~GLINT_RM_MULTIGLINT;
		return glint_dual(s) ? val | GLINT_RM_MULTIGLINT : val;
	case GLINT_TAG_C_SCISSORMODE:
		return (val & GLINT_SCISSOR_USER) | GLINT_SCISSOR_SCREEN;
	case GLINT_TAG_C_FBREADMODE:
		return (s->has_color ? val & GLINT_FBRM_USER : 0) | s->fb_pprod;
	case GLINT_TAG_C_LBREADMODE:
		return (s->has_depth ? val & GLINT_LBRM_USER : 0) | s->lb_pprod;
	case GLINT_TAG_C_FBWRITEMODE:
		return s->has_color ? val & 1 : 0;
	case GLINT_TAG_C_LBWRITEMODE:
		return s->has_depth ? val & 1 : 0;
	default:
		return val;
	}
}

/* ================================================================
 * Buffer validation
 */

int glint_check_bo(struct glint_submit *s, u32 index, u32 domain,
		   u32 offset, u64 size, u32 flags,
		   struct glint_submit_bo **psbo)
{
	struct glint_submit_bo *sbo;

	if (index >= s->nr_bos)
		return GLINT_REJECT(s, "bo index %u of %u", index, s->nr_bos);

	sbo = &s->bos[index];
	if (sbo->bo->domain != domain)
		return GLINT_REJECT(s, "bo %u in domain %u, need %u", index,
				    sbo->bo->domain, domain);
	if (!(sbo->flags & flags))
		return GLINT_REJECT(s, "bo %u flags 0x%x, need 0x%x", index,
				    sbo->flags, flags);
	if ((u64)offset + size > sbo->bo->tbo.base.size)
		return GLINT_REJECT(s, "bo %u access 0x%x+0x%llx beyond 0x%zx",
				    index, offset, size, sbo->bo->tbo.base.size);

	*psbo = sbo;
	return 0;
}

static int glint_pprod(u32 pitch)
{
	if (!pitch || pitch % 32 || pitch / 32 >= ARRAY_SIZE(glint_partprod))
		return -1;
	return glint_partprod[pitch / 32];
}

/* Engine pixel address of an FB surface whose first rows are used */
static int glint_fb_surface(struct glint_submit *s, u32 index, u32 offset,
			    u32 pitch, u32 cpp, u32 rows, u32 flags, u32 *base)
{
	const struct glint_fb_layout *l = &s->layout;
	struct glint_submit_bo *sbo;
	u64 extent, addr;
	int ret;

	if (glint_dual(s)) {
		if (!s->layout_valid)
			return GLINT_REJECT(s, "interleaved aperture not set up");
		if (pitch * cpp != l->pitch)
			return GLINT_REJECT(s, "pitch %u x %u, engine pitch %u",
					    pitch, cpp, l->pitch);
		extent = (u64)round_up(rows, 2) * l->stride;
	} else {
		extent = (u64)rows * pitch * cpp;
	}

	ret = glint_check_bo(s, index, GLINT_GEM_DOMAIN_FB, offset, extent,
			     flags, &sbo);
	if (ret)
		return ret;

	addr = sbo->offset + offset;
	if (glint_dual(s)) {
		if (addr % (2 * l->stride))
			return GLINT_REJECT(s, "fb address 0x%llx not at an even scanline",
					    addr);
		*base = div_u64(addr, 2 * l->stride) * pitch;
	} else {
		if (addr % cpp)
			return GLINT_REJECT(s, "fb address 0x%llx cpp %u", addr, cpp);
		*base = div_u64(addr, cpp);
	}
	return 0;
}

/* Local buffer pixel address of an LB buffer range */
static int glint_lb_address(struct glint_submit *s, u32 index, u32 offset,
			    u64 pixels, u32 flags, u32 *addr)
{
	struct glint_submit_bo *sbo;
	int ret;

	if (offset % GLINT_LB_PIXEL_BYTES)
		return GLINT_REJECT(s, "lb offset 0x%x", offset);

	ret = glint_check_bo(s, index, GLINT_GEM_DOMAIN_LB, offset,
			     pixels * GLINT_LB_PIXEL_BYTES, flags, &sbo);
	if (ret)
		return ret;

	*addr = div_u64(sbo->offset + offset, GLINT_LB_PIXEL_BYTES);
	return 0;
}

/* ================================================================
 * Packets
 */

/* GLINT commands checked against a tag class table, 0 denies the tag */
int glint_pkt_regs(struct glint_submit *s, const u32 *data, u32 ndw,
		   const u8 *tag_class, u32 num_tags,
		   u32 (*fixup)(struct glint_submit *s, u8 cls, u32 val))
{
	struct glint_device *gdev = s->gdev;
	u32 pos = 0;
	int ret;

	while (pos < ndw) {
		u32 cmd = data[pos++];
		u32 tag = GLINT_CMD_TAG(cmd);
		u32 count = GLINT_CMD_COUNT(cmd);
		u32 mask = 0, n, i, t;

		if (cmd & GLINT_CMD_RESERVED)
			return GLINT_REJECT(s, "command 0x%08x", cmd);

		switch (GLINT_CMD_MODE(cmd)) {
		case 0:		/* hold */
			n = count + 1;
			if (tag >= num_tags || !tag_class[tag])
				return GLINT_REJECT(s, "tag 0x%03x", tag);
			break;
		case 1:		/* increment */
			n = count + 1;
			if (tag + n > num_tags)
				return GLINT_REJECT(s, "command 0x%08x", cmd);
			for (i = 0; i < n; i++)
				if (!tag_class[tag + i])
					return GLINT_REJECT(s, "tag 0x%03x", tag + i);
			break;
		case 2:		/* indexed */
			mask = count;
			if ((tag & 0xf) || !mask || (tag | __fls(mask)) >= num_tags)
				return GLINT_REJECT(s, "command 0x%08x", cmd);
			n = hweight16(mask);
			for (i = 0; i < 16; i++)
				if ((mask & BIT(i)) && !tag_class[tag | i])
					return GLINT_REJECT(s, "tag 0x%03x", tag | i);
			break;
		default:
			return GLINT_REJECT(s, "command 0x%08x", cmd);
		}

		if (n > GLINT_MAX_CMD || n > ndw - pos)
			return GLINT_REJECT(s, "command 0x%08x with %u of %u dwords",
					    cmd, n, ndw - pos);

		if (s->emit) {
			ret = glint_ring_begin(gdev, 1 + n);
			if (ret)
				return ret;
			glint_ring_emit(gdev, cmd);
			for (i = 0, t = tag; i < n; i++) {
				if (mask) {
					t = tag | __ffs(mask);
					mask &= mask - 1;
				} else if (GLINT_CMD_MODE(cmd) == 1) {
					t = tag + i;
				}
				glint_ring_emit(gdev, fixup(s, tag_class[t], data[pos + i]));
			}
		}
		pos += n;
	}
	return 0;
}

static int glint_pkt_target(struct glint_submit *s, const u32 *data)
{
	struct drm_glint_pkt_target pkt;
	u32 fb_base, lb_base = s->lb_dummy;
	int pprod, ret;
	u64 rows;

	memcpy(&pkt, data, sizeof(pkt));

	pprod = glint_pprod(pkt.pitch);
	if (pprod < 0 || (pkt.cpp != 2 && pkt.cpp != 4) ||
	    !pkt.width || pkt.width > pkt.pitch ||
	    !pkt.height || pkt.height > GLINT_MAX_HEIGHT)
		return GLINT_REJECT(s, "target %ux%u pitch %u cpp %u", pkt.width,
				    pkt.height, pkt.pitch, pkt.cpp);

	ret = glint_fb_surface(s, pkt.color_bo, pkt.color_offset, pkt.pitch,
			       pkt.cpp, pkt.height, GLINT_SUBMIT_BO_WRITE,
			       &fb_base);
	if (ret)
		return ret;

	if (pkt.depth_bo != GLINT_NO_BO) {
		rows = glint_dual(s) ? DIV_ROUND_UP(pkt.height, 2) : pkt.height;
		ret = glint_lb_address(s, pkt.depth_bo, pkt.depth_offset,
				       rows * pkt.pitch, GLINT_SUBMIT_BO_WRITE,
				       &lb_base);
		if (ret)
			return ret;
	}

	s->has_color = true;
	s->has_depth = pkt.depth_bo != GLINT_NO_BO;
	s->fb_pprod = pprod | (glint_dual(s) ? GLINT_FBRM_SCANLINEINT2 : 0);
	s->lb_pprod = pprod | (glint_dual(s) ? GLINT_LBRM_SCANLINEINT2 : 0);
	s->lb_base = lb_base;
	if (!s->emit)
		return 0;

	ret = glint_ring_begin(s->gdev, 2 * 9);
	if (ret)
		return ret;
	glint_reg(s, GLINT_TAG_PIXELSIZE, pkt.cpp == 4 ? 0 : 1);
	glint_reg(s, GLINT_TAG_FBWINDOWBASE, fb_base);
	glint_reg(s, GLINT_TAG_LBWINDOWBASE, lb_base);
	glint_reg(s, GLINT_TAG_SCREENSIZE, (pkt.height << 16) | pkt.width);
	glint_reg(s, GLINT_TAG_SCISSORMODE, GLINT_SCISSOR_SCREEN);
	glint_reg(s, GLINT_TAG_FBREADMODE, s->fb_pprod);
	glint_reg(s, GLINT_TAG_LBREADMODE, s->lb_pprod);
	glint_reg(s, GLINT_TAG_FBWRITEMODE, 1);
	glint_reg(s, GLINT_TAG_LBWRITEMODE, 0);
	return 0;
}

static int glint_pkt_texture(struct glint_submit *s, const u32 *data)
{
	struct drm_glint_pkt_texture pkt;
	u32 base[GLINT_TXBASEADDR_COUNT];
	u32 rm = 0, w, h, border, wl, hl, i;
	u64 texels;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (pkt.bo == GLINT_NO_BO) {
		for (i = 0; i < GLINT_TXBASEADDR_COUNT; i++)
			base[i] = s->lb_dummy << 5;
	} else {
		if (!pkt.num_levels || pkt.num_levels > GLINT_TEX_MAXLEVELS)
			return GLINT_REJECT(s, "texture levels %u", pkt.num_levels);

		rm = pkt.read_mode & ~GLINT_TRM_FBSOURCEADDR_MASK;
		wl = (rm & GLINT_TRM_WIDTH_MASK) >> GLINT_TRM_WIDTH_SHIFT;
		hl = (rm & GLINT_TRM_HEIGHT_MASK) >> GLINT_TRM_HEIGHT_SHIFT;
		if (wl >= GLINT_TEX_MAXLEVELS || hl >= GLINT_TEX_MAXLEVELS)
			return GLINT_REJECT(s, "texture read mode 0x%x", rm);
		border = (rm & GLINT_TRM_BORDER) ? 2 : 0;

		for (i = 0; i < pkt.num_levels; i++) {
			w = max(BIT(wl) >> i, 1UL) + border;
			h = max(BIT(hl) >> i, 1UL) + border;
			texels = (u64)w * h;
			ret = glint_lb_address(s, pkt.bo, pkt.offset[i], texels,
					       GLINT_SUBMIT_BO_READ, &base[i]);
			if (ret)
				return ret;
			/* Texture base addresses as the DRI1 driver set them */
			base[i] <<= 5;
		}
		for (; i < GLINT_TXBASEADDR_COUNT; i++)
			base[i] = base[pkt.num_levels - 1];
	}

	if (!s->emit)
		return 0;

	ret = glint_ring_begin(s->gdev, 2 * (1 + GLINT_TXBASEADDR_COUNT));
	if (ret)
		return ret;
	for (i = 0; i < GLINT_TXBASEADDR_COUNT; i++)
		glint_reg(s, GLINT_TAG_TXBASEADDR(i), base[i]);
	glint_reg(s, GLINT_TAG_TEXTUREREADMODE, rm);
	return 0;
}

static int glint_pkt_texupload(struct glint_submit *s, const u32 *data, u32 ndw)
{
	const u32 hdr = sizeof(struct drm_glint_pkt_texupload) / 4;
	struct glint_device *gdev = s->gdev;
	struct drm_glint_pkt_texupload pkt;
	u32 addr, n, chunk, i;
	int ret;

	if (ndw <= hdr)
		return GLINT_REJECT(s, "texupload of %u dwords", ndw);
	memcpy(&pkt, data, sizeof(pkt));
	data += hdr;
	n = ndw - hdr;

	ret = glint_lb_address(s, pkt.bo, pkt.offset, n,
			       GLINT_SUBMIT_BO_WRITE, &addr);
	if (ret || !s->emit)
		return ret;

	ret = glint_ring_begin(gdev, 2 * 3);
	if (ret)
		return ret;
	glint_reg(s, GLINT_TAG_WAITFORCOMPLETION, 0);
	glint_reg(s, GLINT_TAG_LBWINDOWBASE, addr);
	glint_reg(s, GLINT_TAG_TEXTUREDOWNLOADOFFSET, 0);

	while (n) {
		chunk = min_t(u32, n, GLINT_MAX_CMD);
		ret = glint_ring_begin(gdev, 1 + chunk);
		if (ret)
			return ret;
		glint_ring_emit(gdev, GLINT_CMD_HOLD(GLINT_TAG_TEXTUREDATA, chunk));
		for (i = 0; i < chunk; i++)
			glint_ring_emit(gdev, data[i]);
		data += chunk;
		n -= chunk;
	}

	ret = glint_ring_begin(gdev, 2 * 2);
	if (ret)
		return ret;
	glint_reg(s, GLINT_TAG_WAITFORCOMPLETION, 0);
	glint_reg(s, GLINT_TAG_LBWINDOWBASE, s->lb_base);
	return 0;
}

/* Copy one column strip of the destination rectangle */
static void glint_blit_strip(struct glint_submit *s, u32 dx, u32 width,
			     u32 y, u32 h, bool up)
{
	glint_reg(s, GLINT_TAG_STARTXDOM, dx << 16);
	glint_reg(s, GLINT_TAG_STARTXSUB, (dx + width) << 16);
	glint_reg(s, GLINT_TAG_STARTY, y << 16);
	glint_reg(s, GLINT_TAG_COUNT, h);
	glint_reg(s, GLINT_TAG_DXDOM, 0);
	glint_reg(s, GLINT_TAG_DXSUB, 0);
	glint_reg(s, GLINT_TAG_DY, (up ? -1 : 1) << 16);
	glint_reg(s, GLINT_TAG_RENDER, GLINT_RENDER_TRAPEZOID |
		  GLINT_RENDER_FASTFILL | GLINT_RENDER_SPAN);
}

#define GLINT_STRIP_DWORDS	(2 * 8)

static int glint_pkt_blit(struct glint_submit *s, const u32 *data)
{
	struct drm_glint_pkt_blit pkt;
	u32 src, dst, x, strip, y;
	int pprod, ret;
	bool up = false, left = false;
	s64 delta;

	memcpy(&pkt, data, sizeof(pkt));

	pprod = glint_pprod(pkt.pitch);
	if (pprod < 0 || (pkt.cpp != 2 && pkt.cpp != 4) ||
	    !pkt.width || !pkt.height ||
	    (u64)pkt.src_x + pkt.width > pkt.pitch ||
	    (u64)pkt.dst_x + pkt.width > pkt.pitch ||
	    (u64)pkt.src_y + pkt.height > GLINT_MAX_HEIGHT ||
	    (u64)pkt.dst_y + pkt.height > GLINT_MAX_HEIGHT)
		return GLINT_REJECT(s, "blit %ux%u pitch %u cpp %u", pkt.width,
				    pkt.height, pkt.pitch, pkt.cpp);

	/* Each rasterizer copies within its own scanlines */
	if (glint_dual(s) && (pkt.src_y ^ pkt.dst_y) & 1)
		return GLINT_REJECT(s, "blit between rows %u and %u", pkt.src_y,
				    pkt.dst_y);

	ret = glint_fb_surface(s, pkt.src_bo, pkt.src_offset, pkt.pitch,
			       pkt.cpp, pkt.src_y + pkt.height,
			       GLINT_SUBMIT_BO_READ, &src);
	if (ret)
		return ret;
	ret = glint_fb_surface(s, pkt.dst_bo, pkt.dst_offset, pkt.pitch,
			       pkt.cpp, pkt.dst_y + pkt.height,
			       GLINT_SUBMIT_BO_WRITE, &dst);
	if (ret)
		return ret;

	/* Source minus destination pixel address, constant over the copy */
	delta = (s64)src - dst + (s64)pkt.src_x - pkt.dst_x;
	if (glint_dual(s))
		delta += ((s64)pkt.src_y - pkt.dst_y) / 2 * pkt.pitch;
	else
		delta += ((s64)pkt.src_y - pkt.dst_y) * pkt.pitch;
	if (delta < S32_MIN || delta > S32_MAX)
		return GLINT_REJECT(s, "blit source offset %lld", delta);

	/* Overlapping copies within a buffer run against the move: bottom
	 * up when the source lies before the destination, rows are copied
	 * left to right, so a move to the right within a row uses strips
	 */
	if (s->bos[pkt.src_bo].bo == s->bos[pkt.dst_bo].bo && delta < 0) {
		up = true;
		left = -delta < pkt.width;
	}

	if (!s->emit) {
		glint_state_reset(s);
		return 0;
	}

	ret = glint_gamma_emit_reset(s);
	if (ret)
		return ret;

	ret = glint_ring_begin(s->gdev, 2 * 8);
	if (ret)
		return ret;
	glint_reg(s, GLINT_TAG_PIXELSIZE, pkt.cpp == 4 ? 0 : 1);
	glint_reg(s, GLINT_TAG_FBWINDOWBASE, dst);
	glint_reg(s, GLINT_TAG_SCREENSIZE, ((pkt.dst_y + pkt.height) << 16) |
		  (pkt.dst_x + pkt.width));
	glint_reg(s, GLINT_TAG_FBREADMODE, pprod | GLINT_FBRM_SRCENABLE |
		  (glint_dual(s) ? GLINT_FBRM_SCANLINEINT2 : 0));
	glint_reg(s, GLINT_TAG_FBWRITEMODE, 1);
	glint_reg(s, GLINT_TAG_LOGICALOPMODE, GLINT_LOGICOP_COPY);
	glint_reg(s, GLINT_TAG_FBSOURCEOFFSET, (u32)(s32)delta);
	glint_reg(s, GLINT_TAG_WAITFORCOMPLETION, 0);

	y = up ? pkt.dst_y + pkt.height - 1 : pkt.dst_y;
	if (!left) {
		ret = glint_ring_begin(s->gdev, GLINT_STRIP_DWORDS);
		if (ret)
			return ret;
		glint_blit_strip(s, pkt.dst_x, pkt.width, y, pkt.height, up);
	} else {
		strip = -delta;
		for (x = pkt.width; x; x -= min(x, strip)) {
			u32 w = min(x, strip);

			ret = glint_ring_begin(s->gdev, GLINT_STRIP_DWORDS + 2);
			if (ret)
				return ret;
			glint_blit_strip(s, pkt.dst_x + x - w, w, y, pkt.height, up);
			glint_reg(s, GLINT_TAG_WAITFORCOMPLETION, 0);
		}
	}

	/* The engine is left without render target */
	return glint_gamma_emit_reset(s);
}

static const u32 glint_pkt_size[] = {
	[GLINT_PKT_TARGET] = sizeof(struct drm_glint_pkt_target) / 4,
	[GLINT_PKT_TEXTURE] = sizeof(struct drm_glint_pkt_texture) / 4,
	[GLINT_PKT_BLIT] = sizeof(struct drm_glint_pkt_blit) / 4,
};

int glint_gamma_submit_parse(struct glint_submit *s, const u32 *cmds, u32 ndw)
{
	u32 pos = 0;
	int ret;

	/* The emit pass starts from the state set by glint_gamma_emit_reset() */
	glint_state_reset(s);

	while (pos < ndw) {
		u32 hdr = cmds[pos++];
		u32 type = GLINT_PKT_TYPE(hdr);
		u32 len = GLINT_PKT_NDW(hdr);
		const u32 *data = &cmds[pos];

		if (len > ndw - pos)
			return GLINT_REJECT(s, "packet 0x%x at %u overruns %u dwords",
					    hdr, pos - 1, ndw);
		if (type != GLINT_PKT_REGS && type != GLINT_PKT_TEXUPLOAD &&
		    (type >= ARRAY_SIZE(glint_pkt_size) || !glint_pkt_size[type] ||
		     len != glint_pkt_size[type]))
			return GLINT_REJECT(s, "packet 0x%x at %u", hdr, pos - 1);

		switch (type) {
		case GLINT_PKT_REGS:
			ret = glint_pkt_regs(s, data, len, glint_tag_class,
					     GLINT_NUM_TAGS, glint_gamma_fixup);
			break;
		case GLINT_PKT_TARGET:
			ret = glint_pkt_target(s, data);
			break;
		case GLINT_PKT_TEXTURE:
			ret = glint_pkt_texture(s, data);
			break;
		case GLINT_PKT_TEXUPLOAD:
			ret = glint_pkt_texupload(s, data, len);
			break;
		case GLINT_PKT_BLIT:
			ret = glint_pkt_blit(s, data);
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

static int glint_engine_wait(struct glint_device *gdev,
			     struct drm_file *file_priv)
{
	int ret;

	for (;;) {
		ret = wait_event_interruptible(gdev->engine_queue,
				!gdev->engine_owner ||
				gdev->engine_owner == file_priv);
		if (ret)
			return ret;

		mutex_lock(&gdev->submit_lock);
		if (!gdev->engine_owner || gdev->engine_owner == file_priv)
			return 0;
		mutex_unlock(&gdev->submit_lock);
	}
}

int glint_submit_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct glint_device *gdev = to_glint_device(dev);
	struct drm_glint_submit *args = data;
	struct drm_glint_submit_bo *ubos = NULL;
	struct glint_submit s = { .gdev = gdev };
	struct dma_fence *fence;
	struct drm_exec exec;
	u64 seq_start;
	u32 *cmds = NULL;
	u32 i;
	int ret;

	if (args->flags || args->pad || !args->cmds_size ||
	    args->cmds_size % 4 || args->cmds_size > GLINT_MAX_SUBMIT_SIZE ||
	    args->nr_bos > GLINT_MAX_SUBMIT_BOS)
		return GLINT_REJECT(&s, "flags 0x%x, %u bytes, %u bos", args->flags,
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
		    ubos[i].flags & ~(GLINT_SUBMIT_BO_READ | GLINT_SUBMIT_BO_WRITE)) {
			ret = GLINT_REJECT(&s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s.bos[s.nr_bos].bo = to_glint_bo(gem);
		s.bos[s.nr_bos].flags = ubos[i].flags;
		s.nr_bos++;
	}

	ret = glint_engine_wait(gdev, file_priv);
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

	/* FB buffers move into the aperture, LB buffers are resident */
	for (i = 0; i < s.nr_bos; i++) {
		struct glint_bo *bo = s.bos[i].bo;

		if (bo->domain == GLINT_GEM_DOMAIN_FB) {
			glint_bo_placement(bo, GLINT_GEM_DOMAIN_FB);
			ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
			if (ret) {
				drm_dbg_driver(dev, "submit: bo %u of %zu bytes not placed: %d\n",
					       i, bo->tbo.base.size, ret);
				goto out_unlock;
			}
		}
	}

	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s.nr_bos; i++)
		s.bos[i].offset = glint_bo_offset(s.bos[i].bo);

	s.layout_valid = glint_fb_layout(gdev, &s.layout);
	s.lb_dummy = gdev->lb_dummy ?
		div_u64(glint_bo_offset(gdev->lb_dummy), GLINT_LB_PIXEL_BYTES) : 0;

	/* Validate the whole stream before anything reaches the engine */
	ret = gdev->ops->submit_parse(&s, cmds, args->cmds_size / 4);
	if (ret)
		goto out_unlock;

	seq_start = gdev->seq_queued;
	s.emit = true;
	ret = gdev->ops->emit_reset(&s);
	if (!ret)
		ret = gdev->ops->submit_parse(&s, cmds, args->cmds_size / 4);
	if (!ret)
		ret = glint_ring_kick(gdev);
	if (ret)
		gdev->slot_tail = 0;

	/* Batches queued before a failure still reference the buffers */
	if (gdev->seq_queued != seq_start) {
		fence = glint_fence_create(gdev, gdev->seq_queued);
		if (!fence) {
			glint_wait_idle_locked(gdev);
		} else {
			/* One fence per object: a listed duplicate has only
			 * one reserved slot, its uses are combined
			 */
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags = 0;
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags |= s.bos[i].flags;
			for (i = 0; i < s.nr_bos; i++) {
				struct glint_bo *bo = s.bos[i].bo;

				if (!bo->submit_flags)
					continue;
				dma_resv_add_fence(bo->tbo.base.resv, fence,
						   (bo->submit_flags & GLINT_SUBMIT_BO_WRITE) ?
						   DMA_RESV_USAGE_WRITE :
						   DMA_RESV_USAGE_READ);
				bo->submit_flags = 0;
			}
			dma_fence_put(fence);
		}
	}

out_unlock:
	drm_exec_fini(&exec);
	mutex_unlock(&gdev->submit_lock);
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

int glint_engine_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv)
{
	struct glint_device *gdev = to_glint_device(dev);
	struct drm_glint_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	switch (args->op) {
	case GLINT_ENGINE_ACQUIRE:
		mutex_lock(&gdev->submit_lock);
		if (gdev->engine_owner && gdev->engine_owner != file_priv)
			ret = -EBUSY;
		else
			ret = glint_wait_idle_locked(gdev);
		if (!ret) {
			spin_lock_irq(&gdev->fence_lock);
			gdev->fifo_owned = true;
			spin_unlock_irq(&gdev->fence_lock);
			gdev->engine_owner = file_priv;
		}
		mutex_unlock(&gdev->submit_lock);
		return ret;
	case GLINT_ENGINE_RELEASE:
		if (gdev->engine_owner != file_priv)
			return -EINVAL;
		glint_engine_release(gdev, file_priv);
		return 0;
	default:
		return -EINVAL;
	}
}

void glint_engine_release(struct glint_device *gdev, struct drm_file *file_priv)
{
	unsigned long flags;

	mutex_lock(&gdev->submit_lock);
	if (gdev->engine_owner == file_priv) {
		/* Drop what the display driver left in the output FIFOs, it
		 * may also have cleared the secondary register file mapping
		 */
		spin_lock_irqsave(&gdev->fence_lock, flags);
		spin_lock(&gdev->hw_lock);
		glint_drain_output(gdev);
		gdev->ops->dma_hw_init(gdev);
		spin_unlock(&gdev->hw_lock);
		glint_sync_reset(gdev);
		gdev->fifo_owned = false;
		spin_unlock_irqrestore(&gdev->fence_lock, flags);
		gdev->engine_owner = NULL;
	}
	mutex_unlock(&gdev->submit_lock);
	wake_up_all(&gdev->engine_queue);
}

/* ================================================================
 * Page flips of the display driver, Permedia 2 and 3
 */

struct glint_flip_release {
	struct work_struct work;
	struct glint_device *gdev;
	struct glint_bo *bo;
	struct dma_fence *fence;
};

/* After the next flip ran, two frame starts latch it at a vertical blank */
static void glint_flip_release_work(struct work_struct *work)
{
	struct glint_flip_release *r =
		container_of(work, struct glint_flip_release, work);
	struct glint_device *gdev = r->gdev;
	u32 line, last, starts = 0;
	int i;

	if (r->fence) {
		dma_fence_wait(r->fence, false);
		dma_fence_put(r->fence);
	}

	/* Bounded for a stopped video timing generator */
	last = GLINT_READ(PM2_LINECOUNT);
	for (i = 0; i < 200 && starts < 2; i++) {
		usleep_range(500, 1000);
		line = GLINT_READ(PM2_LINECOUNT);
		starts += line < last;
		last = line;
	}

	glint_bo_put(r->bo);
	kfree(r);
}

int glint_flip_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct glint_device *gdev = to_glint_device(dev);
	struct drm_glint_flip *args = data;
	struct glint_flip_release *r;
	struct dma_fence *fence = NULL;
	struct drm_gem_object *gem;
	struct glint_bo *bo;
	u64 seq_start, addr;
	bool screen;
	int ret;

	/* ScreenBase counts 64 bit words, 128 bit words on the Permedia 3 */
	const unsigned int shift = gdev->family == GLINT_FAMILY_PERMEDIA3 ? 4 : 3;

	if (!gdev->flip_wq)
		return -EOPNOTSUPP;
	if (args->pad || args->offset % BIT(shift))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;
	bo = to_glint_bo(gem);
	r = kzalloc_obj(*r);
	if (!r) {
		ret = -ENOMEM;
		goto out_put;
	}
	if (bo->domain != GLINT_GEM_DOMAIN_FB || args->offset >= gem->size) {
		ret = -EINVAL;
		goto out_put;
	}

	ret = glint_engine_wait(gdev, file_priv);
	if (ret)
		goto out_put;
	if (gdev->engine_owner == file_priv) {
		ret = -EBUSY;
		goto out_unlock;
	}

	/*
	 * One pin per flip, dropped by the release after the next flip; the
	 * pinned display reservation needs none
	 */
	screen = bo == gdev->reserve_bo;
	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto out_unlock;
	if (!bo->tbo.pin_count) {
		glint_bo_placement(bo, GLINT_GEM_DOMAIN_FB);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	}
	if (!ret && !screen)
		ttm_bo_pin(&bo->tbo);
	addr = glint_bo_offset(bo) + args->offset;
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto out_unlock;

	/* Windows display driver flips the Permedia 3 the same way (glintdd) */
	seq_start = gdev->seq_queued;
	ret = glint_ring_begin(gdev, 2);
	if (!ret) {
		glint_ring_reg(gdev, PM2_TAG_SUSPENDUNTILFRAMEBLANK, addr >> shift);
		ret = glint_ring_kick(gdev);
	}
	if (gdev->seq_queued != seq_start) {
		fence = glint_fence_create(gdev, gdev->seq_queued);
		if (!fence)
			glint_wait_idle_locked(gdev);
	}
	if (ret) {
		dma_fence_put(fence);
		if (!screen) {
			ttm_bo_reserve(&bo->tbo, false, false, NULL);
			ttm_bo_unpin(&bo->tbo);
			ttm_bo_unreserve(&bo->tbo);
		}
		goto out_unlock;
	}

	if (gdev->scanout_bo) {
		INIT_WORK(&r->work, glint_flip_release_work);
		r->gdev = gdev;
		r->bo = gdev->scanout_bo;
		r->fence = fence;
		queue_work(gdev->flip_wq, &r->work);
		r = NULL;
	} else {
		dma_fence_put(fence);
	}
	/* The lookup reference stays with the displayed frame */
	if (!screen) {
		gdev->scanout_bo = bo;
		gem = NULL;
	} else {
		gdev->scanout_bo = NULL;
	}

out_unlock:
	mutex_unlock(&gdev->submit_lock);
out_put:
	kfree(r);
	if (gem)
		drm_gem_object_put(gem);
	return ret;
}

void glint_flip_fini(struct glint_device *gdev)
{
	if (!gdev->flip_wq)
		return;
	destroy_workqueue(gdev->flip_wq);
	gdev->flip_wq = NULL;
	if (gdev->scanout_bo)
		glint_bo_put(gdev->scanout_bo);
	gdev->scanout_bo = NULL;
}
