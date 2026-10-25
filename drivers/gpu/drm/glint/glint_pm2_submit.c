// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Command submission of the GLINT driver, TI TVP4020 / 3Dlabs Permedia 2
 * stream.
 *
 * Clients send GLINT commands restricted to the tags of the rendering
 * units and the Delta setup unit (TVP4020 PRM table E3, p.300-302); every
 * register that addresses memory is owned by the kernel and derived from
 * validated buffer objects.  Rendering is confined to the render target by
 * the always enabled screen scissor (PRM p.77, p.247) with WindowOrigin 0
 * and the top left origin, local buffer access needs a depth buffer,
 * texture maps are bounded by their size and stride, texel downloads go
 * through the TEXUPLOAD packet and nothing is fetched from system memory.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include "glint_drv.h"

enum glint_pm2_tag_class {
	PM2_TAG_DENY = 0,
	PM2_TAG_OK,
	PM2_TAG_C_RENDER,
	PM2_TAG_C_SCISSORMODE,
	PM2_TAG_C_FBREADMODE,
	PM2_TAG_C_LBREADMODE,
	PM2_TAG_C_FBWRITEMODE,
	PM2_TAG_C_LBWRITEMODE,
	PM2_TAG_C_WINDOW,
};

static const u8 glint_pm2_tag_class[PM2_NUM_TAGS] = {
	/* rasterizer */
	[0x000 ... 0x006] = PM2_TAG_OK,		/* StartXDom ... Count */
	[GLINT_TAG_RENDER] = PM2_TAG_C_RENDER,
	[0x008 ... 0x00b] = PM2_TAG_OK,		/* ContinueNewLine ... Continue */
	[0x00d] = PM2_TAG_OK,			/* BitMaskPattern */
	[GLINT_TAG_RASTERIZERMODE] = PM2_TAG_OK,
	[0x015] = PM2_TAG_OK,			/* YLimits */
	[GLINT_TAG_WAITFORCOMPLETION] = PM2_TAG_OK,
	[0x019] = PM2_TAG_OK,			/* XLimits */
	[PM2_TAG_RECTANGLEORIGIN] = PM2_TAG_OK,
	[PM2_TAG_RECTANGLESIZE] = PM2_TAG_OK,
	/* scissor, stipple */
	[GLINT_TAG_SCISSORMODE] = PM2_TAG_C_SCISSORMODE,
	[0x031 ... 0x032] = PM2_TAG_OK,		/* ScissorMinXY, ScissorMaxXY */
	[GLINT_TAG_AREASTIPPLEMODE] = PM2_TAG_OK,
	[0x040 ... 0x047] = PM2_TAG_OK,		/* AreaStipplePattern */
	/* texture address, texture read, YUV */
	[0x070 ... 0x079] = PM2_TAG_OK,		/* TextureAddressMode, S/T/Q DDA */
	[0x098 ... 0x099] = PM2_TAG_OK,		/* TexelLUTIndex, TexelLUTData */
	[0x0b2] = PM2_TAG_OK,			/* TextureDataFormat */
	[0x0c0] = PM2_TAG_OK,			/* Texel0 */
	[PM2_TAG_TEXELLUTMODE] = PM2_TAG_OK,
	[0x1d0 ... 0x1df] = PM2_TAG_OK,		/* TexelLUT0-15 */
	[0x1e0 ... 0x1e4] = PM2_TAG_OK,		/* YUVMode, chroma and alpha map bounds */
	/* texture color, fog, Ks/Kd, color DDA */
	[GLINT_TAG_TEXTURECOLORMODE] = PM2_TAG_OK,
	[0x0d2 ... 0x0d6] = PM2_TAG_OK,		/* FogMode, FogColor, F DDA */
	[0x0d9 ... 0x0de] = PM2_TAG_OK,		/* Ks, Kd DDA */
	[0x0f0 ... 0x0f9] = PM2_TAG_OK,		/* R, G, B DDA, AStart */
	[0x0fc ... 0x0fe] = PM2_TAG_OK,		/* ColorDDAMode, ConstantColor, Color */
	/* blend, dither, logic op */
	[0x102 ... 0x105] = PM2_TAG_OK,
	/* local buffer, stencil, depth */
	[GLINT_TAG_LBREADMODE] = PM2_TAG_C_LBREADMODE,
	[0x111] = PM2_TAG_OK,			/* LBReadFormat */
	[0x113] = PM2_TAG_OK,			/* LBData */
	[GLINT_TAG_LBWRITEMODE] = PM2_TAG_C_LBWRITEMODE,
	[0x119] = PM2_TAG_OK,			/* LBWriteFormat */
	[GLINT_TAG_WINDOW] = PM2_TAG_C_WINDOW,
	[0x131 ... 0x13b] = PM2_TAG_OK,		/* stencil, depth, Z DDA */
	/* frame buffer */
	[GLINT_TAG_FBREADMODE] = PM2_TAG_C_FBREADMODE,
	[0x154 ... 0x155] = PM2_TAG_OK,		/* FBData, FBSourceData */
	[GLINT_TAG_FBWRITEMODE] = PM2_TAG_C_FBWRITEMODE,
	[0x158 ... 0x159] = PM2_TAG_OK,		/* FBHardwareWriteMask, FBBlockColor */
	[0x18d ... 0x18e] = PM2_TAG_OK,		/* FBBlockColorU/L */
	/* Delta setup unit */
	[0x200 ... 0x20d] = PM2_TAG_OK,		/* V0Fixed */
	[0x210 ... 0x21d] = PM2_TAG_OK,		/* V1Fixed */
	[0x220 ... 0x22d] = PM2_TAG_OK,		/* V2Fixed */
	[0x230 ... 0x23d] = PM2_TAG_OK,		/* V0Float */
	[0x240 ... 0x24d] = PM2_TAG_OK,		/* V1Float */
	[0x250 ... 0x25d] = PM2_TAG_OK,		/* V2Float */
	[PM2_TAG_DELTAMODE] = PM2_TAG_OK,
	[PM2_TAG_DRAWTRIANGLE] = PM2_TAG_C_RENDER,
	[0x262] = PM2_TAG_OK,			/* RepeatTriangle */
	[PM2_TAG_DRAWLINE01] = PM2_TAG_C_RENDER,
	[PM2_TAG_DRAWLINE10] = PM2_TAG_C_RENDER,
	[0x265] = PM2_TAG_OK,			/* RepeatLine */
};

/* Widths of the partial products (PRM Appendix C, p.283; pm2fb pp_table) */
#define PM2_PP(p0, p1, p2)	((p0) | ((p1) << 3) | ((p2) << 6))

static const struct {
	u16 width;
	u16 pp;
} glint_pm2_pp_table[] = {
	{ 32, PM2_PP(1, 0, 0) }, { 64, PM2_PP(1, 1, 0) },
	{ 96, PM2_PP(1, 1, 1) }, { 128, PM2_PP(2, 1, 1) },
	{ 160, PM2_PP(2, 2, 1) }, { 192, PM2_PP(2, 2, 2) },
	{ 224, PM2_PP(3, 2, 1) }, { 256, PM2_PP(3, 2, 2) },
	{ 288, PM2_PP(3, 3, 1) }, { 320, PM2_PP(3, 3, 2) },
	{ 384, PM2_PP(3, 3, 3) }, { 416, PM2_PP(4, 3, 1) },
	{ 448, PM2_PP(4, 3, 2) }, { 512, PM2_PP(4, 3, 3) },
	{ 544, PM2_PP(4, 4, 1) }, { 576, PM2_PP(4, 4, 2) },
	{ 640, PM2_PP(4, 4, 3) }, { 768, PM2_PP(4, 4, 4) },
	{ 800, PM2_PP(5, 4, 1) }, { 832, PM2_PP(5, 4, 2) },
	{ 896, PM2_PP(5, 4, 3) }, { 1024, PM2_PP(5, 4, 4) },
	{ 1056, PM2_PP(5, 5, 1) }, { 1088, PM2_PP(5, 5, 2) },
	{ 1152, PM2_PP(5, 5, 3) }, { 1280, PM2_PP(5, 5, 4) },
	{ 1536, PM2_PP(5, 5, 5) }, { 1568, PM2_PP(6, 5, 1) },
	{ 1600, PM2_PP(6, 5, 2) }, { 1664, PM2_PP(6, 5, 3) },
	{ 1792, PM2_PP(6, 5, 4) }, { 2048, PM2_PP(6, 5, 5) },
};

static int glint_pm2_pprod(u32 pitch)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(glint_pm2_pp_table); i++)
		if (glint_pm2_pp_table[i].width == pitch)
			return glint_pm2_pp_table[i].pp;
	return -1;
}

/* Texel bits of the TextureMapFormat texel size field, 0 if reserved */
static u32 glint_pm2_texel_bits(u32 map_format)
{
	static const u8 bits[] = { 8, 16, 32, 4, 24 };
	u32 size = (map_format & PM2_TMF_TEXEL_SIZE_MASK) >> PM2_TMF_TEXEL_SIZE_SHIFT;

	return size < ARRAY_SIZE(bits) ? bits[size] : 0;
}

static void glint_pm2_reg(struct glint_submit *s, u32 tag, u32 val)
{
	glint_ring_reg(s->gdev, tag, val);
}

/* ================================================================
 * Kernel owned state
 */

#define PM2_RESET_DWORDS	(2 * 36)

static void glint_pm2_state_reset(struct glint_submit *s)
{
	s->has_color = false;
	s->has_depth = false;
	s->fb_pprod = 0;
	s->lb_pprod = 0;
	s->lb_base = 0;
}

/* Units disabled, no render target and no texture (pm2fb reset_config, X driver) */
int glint_pm2_emit_reset(struct glint_submit *s)
{
	int ret;

	ret = glint_ring_begin(s->gdev, PM2_RESET_DWORDS);
	if (ret)
		return ret;

	glint_pm2_reg(s, GLINT_TAG_FILTERMODE, PM2_FILTER_SYNC_TAG_DATA);
	glint_pm2_reg(s, GLINT_TAG_STATISTICMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_RASTERIZERMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_SCISSORMODE, GLINT_SCISSOR_SCREEN);
	glint_pm2_reg(s, GLINT_TAG_SCREENSIZE, 0);
	glint_pm2_reg(s, GLINT_TAG_WINDOWORIGIN, 0);
	glint_pm2_reg(s, GLINT_TAG_FBREADMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_LBREADMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_FBWRITEMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_LBWRITEMODE, 0);
	glint_pm2_reg(s, PM2_TAG_FBREADPIXEL, 0);
	glint_pm2_reg(s, GLINT_TAG_FBPIXELOFFSET, 0);
	glint_pm2_reg(s, GLINT_TAG_FBSOURCEOFFSET, 0);
	glint_pm2_reg(s, GLINT_TAG_LBSOURCEOFFSET, 0);
	/* FBSourceBase follows FBWindowBase (PRM p.214) */
	glint_pm2_reg(s, GLINT_TAG_FBWINDOWBASE, 0);
	glint_pm2_reg(s, GLINT_TAG_LBWINDOWBASE, 0);
	glint_pm2_reg(s, PM2_TAG_TEXTUREREADMODE, 0);
	glint_pm2_reg(s, PM2_TAG_TEXTUREBASEADDRESS, 0);
	glint_pm2_reg(s, PM2_TAG_TEXTUREMAPFORMAT, 0);
	glint_pm2_reg(s, PM2_TAG_TEXELLUTMODE, 0);
	glint_pm2_reg(s, PM2_TAG_YUVMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_DITHERMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_ALPHABLENDMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_COLORDDAMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_TEXTURECOLORMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_TEXTUREADDRESSMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_WINDOW, PM2_WINDOW_DISABLELBUPDATE);
	glint_pm2_reg(s, GLINT_TAG_DEPTHMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_STENCILMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_FOGMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_AREASTIPPLEMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_LOGICALOPMODE, 0);
	glint_pm2_reg(s, PM2_TAG_DELTAMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_FBHARDWAREWRITEMASK, 0xffffffff);
	glint_pm2_reg(s, GLINT_TAG_FBSOFTWAREWRITEMASK, 0xffffffff);

	glint_pm2_state_reset(s);
	return 0;
}

static u32 glint_pm2_fixup(struct glint_submit *s, u8 cls, u32 val)
{
	switch (cls) {
	case PM2_TAG_C_RENDER:
		/* A primitive waiting for host data or bit masks blocks the stream */
		return val & ~(PM2_RENDER_SYNCONBITMASK | PM2_RENDER_SYNCONHOSTDATA);
	case PM2_TAG_C_SCISSORMODE:
		return (val & GLINT_SCISSOR_USER) | GLINT_SCISSOR_SCREEN;
	case PM2_TAG_C_FBREADMODE:
		return (s->has_color ? val & PM2_FBRM_USER : 0) | s->fb_pprod;
	case PM2_TAG_C_LBREADMODE:
		return (s->has_depth ? val & PM2_LBRM_USER : 0) | s->lb_pprod;
	case PM2_TAG_C_FBWRITEMODE:
		return s->has_color ? val & 1 : 0;
	case PM2_TAG_C_LBWRITEMODE:
		return s->has_depth ? val & 1 : 0;
	case PM2_TAG_C_WINDOW:
		if (s->has_depth)
			return val;
		return (val & ~PM2_WINDOW_FORCELBUPDATE) | PM2_WINDOW_DISABLELBUPDATE;
	default:
		return val;
	}
}

/* ================================================================
 * Buffers
 */

/* Address in units of 'bytes' of a buffer range, which must be aligned to it */
static int glint_pm2_address(struct glint_submit *s, u32 index, u32 offset,
			     u64 size, u32 bytes, u32 flags, u32 *addr)
{
	struct glint_submit_bo *sbo;
	u64 a;
	int ret;

	ret = glint_check_bo(s, index, GLINT_GEM_DOMAIN_VRAM, offset, size,
			     flags, &sbo);
	if (ret)
		return ret;

	a = sbo->offset + offset;
	if (a % bytes)
		return GLINT_REJECT(s, "address 0x%llx not a multiple of %u", a, bytes);
	*addr = div_u64(a, bytes);
	return 0;
}

/* ================================================================
 * Packets
 */

static int glint_pm2_pkt_target(struct glint_submit *s, const u32 *data)
{
	struct drm_glint_pkt_target pkt;
	u32 fb_base, lb_base = 0;
	int pprod, ret;

	memcpy(&pkt, data, sizeof(pkt));

	pprod = glint_pm2_pprod(pkt.pitch);
	if (pprod < 0 || (pkt.cpp != 2 && pkt.cpp != 4) ||
	    !pkt.width || pkt.width > pkt.pitch || pkt.width > PM2_MAX_SCREEN ||
	    !pkt.height || pkt.height > PM2_MAX_SCREEN)
		return GLINT_REJECT(s, "target %ux%u pitch %u cpp %u", pkt.width,
				    pkt.height, pkt.pitch, pkt.cpp);

	ret = glint_pm2_address(s, pkt.color_bo, pkt.color_offset,
				(u64)pkt.height * pkt.pitch * pkt.cpp, pkt.cpp,
				GLINT_SUBMIT_BO_WRITE, &fb_base);
	if (ret)
		return ret;

	if (pkt.depth_bo != GLINT_NO_BO) {
		ret = glint_pm2_address(s, pkt.depth_bo, pkt.depth_offset,
					(u64)pkt.height * pkt.pitch *
					GLINT_PM2_LB_PIXEL_BYTES,
					GLINT_PM2_LB_PIXEL_BYTES,
					GLINT_SUBMIT_BO_WRITE, &lb_base);
		if (ret)
			return ret;
	}

	s->has_color = true;
	s->has_depth = pkt.depth_bo != GLINT_NO_BO;
	s->fb_pprod = pprod;
	s->lb_pprod = pprod;
	s->lb_base = lb_base;
	if (!s->emit)
		return 0;

	ret = glint_ring_begin(s->gdev, 2 * 10);
	if (ret)
		return ret;
	glint_pm2_reg(s, PM2_TAG_FBREADPIXEL, pkt.cpp == 4 ? 2 : 1);
	glint_pm2_reg(s, GLINT_TAG_FBWINDOWBASE, fb_base);
	glint_pm2_reg(s, GLINT_TAG_LBWINDOWBASE, lb_base);
	glint_pm2_reg(s, GLINT_TAG_SCREENSIZE, (pkt.height << 16) | pkt.width);
	glint_pm2_reg(s, GLINT_TAG_SCISSORMODE, GLINT_SCISSOR_SCREEN);
	glint_pm2_reg(s, GLINT_TAG_FBREADMODE, s->fb_pprod);
	glint_pm2_reg(s, GLINT_TAG_LBREADMODE, s->lb_pprod);
	glint_pm2_reg(s, GLINT_TAG_FBWRITEMODE, 1);
	glint_pm2_reg(s, GLINT_TAG_LBWRITEMODE, 0);
	glint_pm2_reg(s, GLINT_TAG_WINDOW, PM2_WINDOW_DISABLELBUPDATE);
	return 0;
}

static int glint_pm2_pkt_texture(struct glint_submit *s, const u32 *data)
{
	struct drm_glint_pkt_pm2_texture pkt;
	u32 rm = 0, fmt = 0, base = 0, wl, hl, bits;
	u64 texels;
	int pprod, ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (pkt.bo != GLINT_NO_BO) {
		rm = pkt.read_mode;
		wl = (rm >> PM2_TRM_WIDTH_SHIFT) & PM2_TRM_LOG2_MASK;
		hl = (rm >> PM2_TRM_HEIGHT_SHIFT) & PM2_TRM_LOG2_MASK;
		bits = glint_pm2_texel_bits(pkt.map_format);
		pprod = glint_pm2_pprod(pkt.pitch);
		if (pkt.pad || (rm & ~PM2_TRM_USER) || wl > PM2_TRM_MAX_LOG2 ||
		    hl > PM2_TRM_MAX_LOG2 || !bits || pprod < 0 ||
		    (pkt.map_format & ~(PM2_TMF_TEXEL_SIZE_MASK | PM2_TMF_SUBPATCH)) ||
		    ((pkt.map_format & PM2_TMF_SUBPATCH) && bits != 16 && bits != 32))
			return GLINT_REJECT(s, "texture read mode 0x%x format 0x%x pitch %u",
					    rm, pkt.map_format, pkt.pitch);

		/* Wrapping stays inside the map (PRM p.97-98).  Subpatched maps
		 * consist of 32x32 texel patches, row by row (measured): the
		 * last patch row and column are addressed in full.
		 */
		if (pkt.map_format & PM2_TMF_SUBPATCH)
			texels = (u64)(DIV_ROUND_UP(BIT(hl), 32) - 1) * 32 * pkt.pitch +
				 DIV_ROUND_UP(BIT(wl), 32) * 1024;
		else
			texels = (u64)(BIT(hl) - 1) * pkt.pitch + BIT(wl);
		if (bits == 4)
			ret = glint_pm2_address(s, pkt.bo, pkt.offset,
						DIV_ROUND_UP(texels, 2), 1,
						GLINT_SUBMIT_BO_READ, &base);
		else
			ret = glint_pm2_address(s, pkt.bo, pkt.offset,
						texels * bits / 8, bits / 8,
						GLINT_SUBMIT_BO_READ, &base);
		if (ret)
			return ret;
		if (bits == 4)
			base *= 2;
		/* Bit 30 (texels in system memory) and bit 31 stay clear */
		if (base >> 24)
			return GLINT_REJECT(s, "texture address 0x%x", base);
		fmt = pkt.map_format | pprod;
	} else if (pkt.pad) {
		return GLINT_REJECT(s, "texture pad 0x%x", pkt.pad);
	}

	if (!s->emit)
		return 0;

	ret = glint_ring_begin(s->gdev, 2 * 3);
	if (ret)
		return ret;
	glint_pm2_reg(s, PM2_TAG_TEXTUREMAPFORMAT, fmt);
	glint_pm2_reg(s, PM2_TAG_TEXTUREBASEADDRESS, base);
	glint_pm2_reg(s, PM2_TAG_TEXTUREREADMODE, rm);
	return 0;
}

static int glint_pm2_pkt_texupload(struct glint_submit *s, const u32 *data,
				   u32 ndw)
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
	if (pkt.pad[0] || pkt.pad[1])
		return GLINT_REJECT(s, "texupload pad");

	/* TextureDownloadOffset counts 32 bit words (PRM p.111, p.265) */
	ret = glint_pm2_address(s, pkt.bo, pkt.offset, (u64)n * 4, 4,
				GLINT_SUBMIT_BO_WRITE, &addr);
	if (ret || !s->emit)
		return ret;

	/* Reads of the old texels finish before, the download before use (PRM p.154) */
	ret = glint_ring_begin(gdev, 2 * 2);
	if (ret)
		return ret;
	glint_pm2_reg(s, GLINT_TAG_WAITFORCOMPLETION, 0);
	glint_pm2_reg(s, GLINT_TAG_TEXTUREDOWNLOADOFFSET, addr);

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

	ret = glint_ring_begin(gdev, 2);
	if (ret)
		return ret;
	glint_pm2_reg(s, GLINT_TAG_WAITFORCOMPLETION, 0);
	return 0;
}

/*
 * Rectangle copy through FBSourceOffset (PRM p.98-99, p.109), state reset after.
 * 16 bit copies run packed, two pixels per word (PRM p.92, p.144, p.211).
 */
static int glint_pm2_pkt_blit(struct glint_submit *s, const u32 *data)
{
	struct drm_glint_pkt_blit pkt;
	u32 src, dst, dir, x, w, words, rmode, limits = 0;
	int pprod, ret;
	s64 delta;

	memcpy(&pkt, data, sizeof(pkt));

	pprod = glint_pm2_pprod(pkt.pitch);
	if (pprod < 0 || (pkt.cpp != 2 && pkt.cpp != 4) ||
	    !pkt.width || !pkt.height ||
	    (u64)pkt.src_x + pkt.width > pkt.pitch ||
	    (u64)pkt.dst_x + pkt.width > pkt.pitch ||
	    (u64)pkt.dst_x + pkt.width > PM2_MAX_SCREEN ||
	    (u64)pkt.src_y + pkt.height > PM2_MAX_SCREEN ||
	    (u64)pkt.dst_y + pkt.height > PM2_MAX_SCREEN)
		return GLINT_REJECT(s, "blit %ux%u pitch %u cpp %u", pkt.width,
				    pkt.height, pkt.pitch, pkt.cpp);

	ret = glint_pm2_address(s, pkt.src_bo, pkt.src_offset,
				(u64)(pkt.src_y + pkt.height) * pkt.pitch * pkt.cpp,
				pkt.cpp, GLINT_SUBMIT_BO_READ, &src);
	if (ret)
		return ret;
	ret = glint_pm2_address(s, pkt.dst_bo, pkt.dst_offset,
				(u64)(pkt.dst_y + pkt.height) * pkt.pitch * pkt.cpp,
				pkt.cpp, GLINT_SUBMIT_BO_WRITE, &dst);
	if (ret)
		return ret;

	x = pkt.dst_x;
	w = pkt.width;
	rmode = pprod | GLINT_FBRM_SRCENABLE;
	/*
	 * Words between the destination edges, the source words must lie in its
	 * row; a source shifted left takes one more word for the last pixels
	 */
	words = ((x + w + 1) >> 1) - (x >> 1) + ((pkt.src_x & 1) > (x & 1));
	if (pkt.cpp == 2 && !((src | dst) & 1) &&
	    (pkt.src_x & ~1u) + 2 * words <= pkt.pitch) {
		rmode |= PM2_FBRM_PACKED;
		limits = (((x & 1) - (pkt.src_x & 1)) & 7) << 29 | x << 16 | (x + w);
		w = words;
		x >>= 1;
	}

	/* Source minus destination pixel address, 24 bit signed (PRM p.210) */
	delta = (s64)src - dst + ((s64)pkt.src_y - pkt.dst_y) * pkt.pitch;
	if (rmode & PM2_FBRM_PACKED)
		delta += (s64)(pkt.src_x & ~1u) - (pkt.dst_x & ~1u);
	else
		delta += (s64)pkt.src_x - pkt.dst_x;
	if (delta < -(1 << 23) || delta >= (1 << 23))
		return GLINT_REJECT(s, "blit source offset %lld", delta);

	/* Overlapping copies run against the move, as the X driver's copies */
	dir = PM2_RENDER_INCREASEX | PM2_RENDER_INCREASEY;
	if (s->bos[pkt.src_bo].bo == s->bos[pkt.dst_bo].bo && delta < 0)
		dir = 0;

	if (!s->emit) {
		glint_pm2_state_reset(s);
		return 0;
	}

	ret = glint_pm2_emit_reset(s);
	if (ret)
		return ret;

	ret = glint_ring_begin(s->gdev, 2 * 12);
	if (ret)
		return ret;
	glint_pm2_reg(s, PM2_TAG_FBREADPIXEL, pkt.cpp == 4 ? 2 : 1);
	glint_pm2_reg(s, GLINT_TAG_FBWINDOWBASE, dst);
	glint_pm2_reg(s, GLINT_TAG_SCREENSIZE, ((pkt.dst_y + pkt.height) << 16) |
		      (pkt.dst_x + pkt.width));
	glint_pm2_reg(s, GLINT_TAG_FBREADMODE, rmode);
	glint_pm2_reg(s, PM2_TAG_PACKEDDATALIMITS, limits);
	glint_pm2_reg(s, GLINT_TAG_FBWRITEMODE, 1);
	glint_pm2_reg(s, GLINT_TAG_LOGICALOPMODE, GLINT_LOGICOP_COPY);
	glint_pm2_reg(s, GLINT_TAG_FBSOURCEOFFSET, (u32)delta & 0xffffff);
	glint_pm2_reg(s, GLINT_TAG_WAITFORCOMPLETION, 0);
	glint_pm2_reg(s, PM2_TAG_RECTANGLEORIGIN, (pkt.dst_y << 16) | x);
	glint_pm2_reg(s, PM2_TAG_RECTANGLESIZE, (pkt.height << 16) | w);
	glint_pm2_reg(s, GLINT_TAG_RENDER, PM2_RENDER_RECTANGLE | dir);

	/* The engine is left without render target */
	return glint_pm2_emit_reset(s);
}

static const u32 glint_pm2_pkt_size[] = {
	[GLINT_PKT_TARGET] = sizeof(struct drm_glint_pkt_target) / 4,
	[GLINT_PKT_BLIT] = sizeof(struct drm_glint_pkt_blit) / 4,
	[GLINT_PKT_PM2_TEXTURE] = sizeof(struct drm_glint_pkt_pm2_texture) / 4,
};

int glint_pm2_submit_parse(struct glint_submit *s, const u32 *cmds, u32 ndw)
{
	u32 pos = 0;
	int ret;

	/* The emit pass starts from the state set by glint_pm2_emit_reset() */
	glint_pm2_state_reset(s);

	while (pos < ndw) {
		u32 hdr = cmds[pos++];
		u32 type = GLINT_PKT_TYPE(hdr);
		u32 len = GLINT_PKT_NDW(hdr);
		const u32 *data = &cmds[pos];

		if (len > ndw - pos)
			return GLINT_REJECT(s, "packet 0x%x at %u overruns %u dwords",
					    hdr, pos - 1, ndw);
		if (type != GLINT_PKT_REGS && type != GLINT_PKT_TEXUPLOAD &&
		    (type >= ARRAY_SIZE(glint_pm2_pkt_size) ||
		     !glint_pm2_pkt_size[type] || len != glint_pm2_pkt_size[type]))
			return GLINT_REJECT(s, "packet 0x%x at %u", hdr, pos - 1);

		switch (type) {
		case GLINT_PKT_REGS:
			ret = glint_pkt_regs(s, data, len, glint_pm2_tag_class,
					     PM2_NUM_TAGS, glint_pm2_fixup);
			break;
		case GLINT_PKT_TARGET:
			ret = glint_pm2_pkt_target(s, data);
			break;
		case GLINT_PKT_PM2_TEXTURE:
			ret = glint_pm2_pkt_texture(s, data);
			break;
		case GLINT_PKT_TEXUPLOAD:
			ret = glint_pm2_pkt_texupload(s, data, len);
			break;
		case GLINT_PKT_BLIT:
			ret = glint_pm2_pkt_blit(s, data);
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
