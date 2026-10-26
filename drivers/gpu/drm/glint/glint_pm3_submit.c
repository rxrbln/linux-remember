// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Command submission of the GLINT driver, 3Dlabs Permedia 3 stream.
 *
 * As on the Permedia 2 (glint_pm2_submit.c) clients send GLINT commands
 * restricted to the tags of the rendering units and the Delta setup unit.
 * The memory addressing registers of the Permedia 3 (the FB write, FB
 * source/destination read, LB write/read buffer address, offset and width
 * registers, PixelSize and the layout fields of the read and write modes)
 * are owned by the kernel and derived from validated buffer objects.
 * Rendering is confined to the render target by the always enabled screen
 * scissor with WindowOrigin 0 and the top left origin; the And/Or bit
 * modify registers, the 2D unit, texture addressing and host or DMA fed
 * units are not available to clients.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include "glint_drv.h"

enum glint_pm3_tag_class {
	PM3_TAG_DENY = 0,
	PM3_TAG_OK,
	PM3_TAG_C_RENDER,
	PM3_TAG_C_SCISSORMODE,
	PM3_TAG_C_FBWRITEMODE,
	PM3_TAG_C_FBDESTREADMODE,
	PM3_TAG_C_FBSOURCEREADMODE,
	PM3_TAG_C_LBWRITEMODE,
	PM3_TAG_C_LBDESTREADMODE,
	PM3_TAG_C_TEXCOORDMODE,
	PM3_TAG_C_TEXINDEXMODE0,
	PM3_TAG_C_TEXINDEXMODE1,
};

static const u8 glint_pm3_tag_class[PM3_NUM_TAGS] = {
	/* rasterizer */
	[0x000 ... 0x006] = PM3_TAG_OK,		/* StartXDom ... Count */
	[GLINT_TAG_RENDER] = PM3_TAG_C_RENDER,
	[0x008 ... 0x00b] = PM3_TAG_OK,		/* ContinueNewLine ... Continue */
	[0x00c ... 0x00d] = PM3_TAG_OK,		/* FlushSpan, BitMaskPattern */
	[0x010 ... 0x013] = PM3_TAG_OK,		/* PointTable0-3 (antialiased points) */
	[GLINT_TAG_RASTERIZERMODE] = PM3_TAG_OK,
	[0x015] = PM3_TAG_OK,			/* YLimits */
	[GLINT_TAG_WAITFORCOMPLETION] = PM3_TAG_OK,
	[PM3_TAG_SPANCOLORMASK] = PM3_TAG_OK,
	/* scissor, stipple */
	[GLINT_TAG_SCISSORMODE] = PM3_TAG_C_SCISSORMODE,
	[0x031 ... 0x032] = PM3_TAG_OK,		/* ScissorMinXY, ScissorMaxXY */
	[0x034 ... 0x038] = PM3_TAG_OK,		/* Area/LineStippleMode, line stipple counters */
	[0x040 ... 0x05f] = PM3_TAG_OK,		/* AreaStipplePattern0-31 */
	/* texture coordinates, chroma keys, LUT data, application */
	[0x071 ... 0x07d] = PM3_TAG_OK,		/* S/T/Q DDA, LOD, dS/dT/dQdy */
	[0x080 ... 0x08b] = PM3_TAG_OK,		/* S1/T1/Q1 DDA, LOD1, LOD bias */
	[PM3_TAG_TEXTURECOORDMODE] = PM3_TAG_C_TEXCOORDMODE,
	[PM3_TAG_TEXTUREINDEXMODE(0)] = PM3_TAG_C_TEXINDEXMODE0,
	[PM3_TAG_TEXTUREINDEXMODE(1)] = PM3_TAG_C_TEXINDEXMODE1,
	[PM3_TAG_TEXTUREFILTERMODE] = PM3_TAG_OK,	/* texel formats */
	[0x092] = PM3_TAG_OK,			/* TextureCacheControl */
	[0x095] = PM3_TAG_OK,			/* TextureBorderColor0 */
	[0x09f] = PM3_TAG_OK,			/* TextureBorderColor1 */
	[0x098 ... 0x099] = PM3_TAG_OK,		/* LUTIndex, LUTData */
	[0x09d ... 0x09e] = PM3_TAG_OK,		/* TextureChromaUpper0/Lower0 */
	[0x0c0 ... 0x0c1] = PM3_TAG_OK,		/* TextureChromaUpper1/Lower1 */
	[PM3_TAG_TEXTUREAPPLICATIONMODE] = PM3_TAG_OK,
	[0x0d1] = PM3_TAG_OK,			/* TextureEnvColor */
	[0x660 ... 0x666] = PM3_TAG_OK,		/* TextureComposite modes and factors */
	[PM3_TAG_LODRANGE(0)] = PM3_TAG_OK,
	[PM3_TAG_LODRANGE(1)] = PM3_TAG_OK,
	[PM3_TAG_TEXTURECACHEREPLACEMENTMODE] = PM3_TAG_OK,
	/* fog, color DDA */
	[0x0d2 ... 0x0d7] = PM3_TAG_OK,		/* FogMode, FogColor, F DDA, ZFogBias */
	[0x0f0 ... 0x0fe] = PM3_TAG_OK,		/* R/G/B/A DDA, ColorDDAMode, ConstantColor, Color */
	[0x5f6] = PM3_TAG_OK,			/* ConstantColorDDA */
	/* alpha test, antialias, dither, write masks, logic op, router */
	[0x100 ... 0x101] = PM3_TAG_OK,
	[0x103 ... 0x105] = PM3_TAG_OK,
	[0x108] = PM3_TAG_OK,			/* RouterMode */
	/* blend */
	[0x5f0 ... 0x5f1] = PM3_TAG_OK,		/* AlphaSourceColor, AlphaDestColor */
	[PM3_TAG_ALPHABLENDCOLORMODE] = PM3_TAG_OK,
	[PM3_TAG_ALPHABLENDALPHAMODE] = PM3_TAG_OK,
	/* local buffer, stencil, depth */
	[0x111] = PM3_TAG_OK,			/* LBReadFormat */
	[GLINT_TAG_LBWRITEMODE] = PM3_TAG_C_LBWRITEMODE,
	[0x119] = PM3_TAG_OK,			/* LBWriteFormat */
	[GLINT_TAG_WINDOW] = PM3_TAG_OK,
	[0x131 ... 0x13c] = PM3_TAG_OK,		/* stencil, depth, Z DDA, FastClearDepth */
	[PM3_TAG_LBDESTREADMODE] = PM3_TAG_C_LBDESTREADMODE,
	[PM3_TAG_LBDESTREADENABLES] = PM3_TAG_OK,
	[PM3_TAG_GIDMODE] = PM3_TAG_OK,
	/* frame buffer */
	[0x154 ... 0x155] = PM3_TAG_OK,		/* FBData, FBSourceData */
	[GLINT_TAG_FBWRITEMODE] = PM3_TAG_C_FBWRITEMODE,
	[0x158 ... 0x159] = PM3_TAG_OK,		/* FBHardwareWriteMask, FBBlockColor */
	[PM3_TAG_FBDESTREADMODE] = PM3_TAG_C_FBDESTREADMODE,
	[PM3_TAG_FBDESTREADENABLES] = PM3_TAG_OK,
	[PM3_TAG_FBSOURCEREADMODE] = PM3_TAG_C_FBSOURCEREADMODE,
	[0x60c ... 0x614] = PM3_TAG_OK,		/* FBBlockColor0-3, FBBlockColorBack0-3, Back */
	[0x618 ... 0x619] = PM3_TAG_OK,		/* ForegroundColor, BackgroundColor */
	/* chroma test */
	[PM3_TAG_YUVMODE] = PM3_TAG_OK,
	[0x1e1 ... 0x1e3] = PM3_TAG_OK,		/* ChromaUpper, ChromaLower, ChromaTestMode */
	/* Delta setup unit */
	[0x200 ... 0x25f] = PM3_TAG_OK,		/* V0-V2 Fixed and Float */
	[PM3_TAG_DELTAMODE] = PM3_TAG_OK,
	[PM3_TAG_DRAWTRIANGLE] = PM3_TAG_C_RENDER,
	[0x262] = PM3_TAG_OK,			/* RepeatTriangle */
	[PM3_TAG_DRAWLINE01] = PM3_TAG_C_RENDER,
	[PM3_TAG_DRAWLINE10] = PM3_TAG_C_RENDER,
	[0x265] = PM3_TAG_OK,			/* RepeatLine */
	[PM3_TAG_DELTACONTROL] = PM3_TAG_OK,
	[PM3_TAG_XBIAS] = PM3_TAG_OK,
	[PM3_TAG_YBIAS] = PM3_TAG_OK,
	[0x294] = PM3_TAG_OK,			/* AAPointsize */
	[0x298] = PM3_TAG_OK,			/* AALineWidth */
};

static void glint_pm3_reg(struct glint_submit *s, u32 tag, u32 val)
{
	glint_ring_reg(s->gdev, tag, val);
}

/* ================================================================
 * Kernel owned state
 */

static const struct {
	u16 tag;
	u32 val;
} glint_pm3_reset_regs[] = {
	{ GLINT_TAG_FILTERMODE, PM2_FILTER_SYNC_TAG_DATA },
	{ GLINT_TAG_STATISTICMODE, 0 },
	{ GLINT_TAG_RASTERIZERMODE, 0 },
	{ GLINT_TAG_SCISSORMODE, GLINT_SCISSOR_SCREEN },
	{ GLINT_TAG_SCREENSIZE, 0 },
	{ GLINT_TAG_WINDOWORIGIN, 0 },
	{ PM3_TAG_PIXELSIZE, 0 },
	{ PM3_TAG_CONFIG2D, 0 },
	{ GLINT_TAG_FBWRITEMODE, 0 },
	{ PM3_TAG_FBDESTREADMODE, 0 },
	{ PM3_TAG_FBSOURCEREADMODE, 0 },
	{ GLINT_TAG_LBWRITEMODE, 0 },
	{ PM3_TAG_LBDESTREADMODE, 0 },
	{ PM3_TAG_LBSOURCEREADMODE, 0 },
	{ PM3_TAG_FBWRITEBUFFERADDR(0), 0 },
	{ PM3_TAG_FBWRITEBUFFERADDR(1), 0 },
	{ PM3_TAG_FBWRITEBUFFERADDR(2), 0 },
	{ PM3_TAG_FBWRITEBUFFERADDR(3), 0 },
	{ PM3_TAG_FBWRITEBUFFEROFFSET(0), 0 },
	{ PM3_TAG_FBWRITEBUFFEROFFSET(1), 0 },
	{ PM3_TAG_FBWRITEBUFFEROFFSET(2), 0 },
	{ PM3_TAG_FBWRITEBUFFEROFFSET(3), 0 },
	{ PM3_TAG_FBDESTREADBUFFERADDR(0), 0 },
	{ PM3_TAG_FBDESTREADBUFFERADDR(1), 0 },
	{ PM3_TAG_FBDESTREADBUFFERADDR(2), 0 },
	{ PM3_TAG_FBDESTREADBUFFERADDR(3), 0 },
	{ PM3_TAG_FBDESTREADBUFFEROFFSET(0), 0 },
	{ PM3_TAG_FBDESTREADBUFFEROFFSET(1), 0 },
	{ PM3_TAG_FBDESTREADBUFFEROFFSET(2), 0 },
	{ PM3_TAG_FBDESTREADBUFFEROFFSET(3), 0 },
	{ PM3_TAG_FBSOURCEREADBUFFERADDR, 0 },
	{ PM3_TAG_FBSOURCEREADBUFFEROFFSET, 0 },
	{ PM3_TAG_LBWRITEBUFFERADDR, 0 },
	{ PM3_TAG_LBWRITEBUFFEROFFSET, 0 },
	{ PM3_TAG_LBDESTREADBUFFERADDR, 0 },
	{ PM3_TAG_LBDESTREADBUFFEROFFSET, 0 },
	{ PM3_TAG_LBSOURCEREADBUFFERADDR, 0 },
	{ PM3_TAG_LBSOURCEREADBUFFEROFFSET, 0 },
	{ PM3_TAG_TEXTUREREADMODE01(0), 0 },
	{ PM3_TAG_TEXTUREREADMODE01(1), 0 },
	{ PM3_TAG_TEXTUREREADMODE, 0 },
	{ PM3_TAG_TEXTUREMAPWIDTH(0), 0 },
	{ PM3_TAG_TEXTUREMAPWIDTH(1), 0 },
	{ PM3_TAG_TEXTURECOORDMODE, 0 },
	{ PM3_TAG_TEXTUREFILTERMODE, 0 },
	{ PM3_TAG_TEXTUREINDEXMODE(0), 0 },
	{ PM3_TAG_TEXTUREINDEXMODE(1), 0 },
	{ PM3_TAG_TEXTUREAPPLICATIONMODE, 0 },
	{ PM3_TAG_TEXTURECOMPOSITEMODE, 0 },
	{ PM3_TAG_LUTMODE, PM3_LUTMODE_DEFAULT },
	{ PM3_TAG_TEXTURELAYOUTMODE, PM3_TLM_DEFAULT },
	{ PM3_TAG_TEXTURECACHEREPLACEMENTMODE, PM3_TCRM_DEFAULT },
	{ PM3_TAG_TEXTURELODBIAS(0), 0 },
	{ PM3_TAG_TEXTURELODBIAS(1), 0 },
	{ PM3_TAG_LODRANGE(0), PM3_LODRANGE_DEFAULT },
	{ PM3_TAG_LODRANGE(1), PM3_LODRANGE_DEFAULT },
	{ PM3_TAG_YUVMODE, 0 },
	{ PM3_TAG_CHROMATESTMODE, 0 },
	{ GLINT_TAG_ALPHATESTMODE, 0 },
	{ GLINT_TAG_ANTIALIASMODE, 0 },
	{ PM3_TAG_ALPHABLENDCOLORMODE, 0 },
	{ PM3_TAG_ALPHABLENDALPHAMODE, 0 },
	{ GLINT_TAG_DITHERMODE, 0 },
	{ GLINT_TAG_LOGICALOPMODE, 0 },
	{ GLINT_TAG_COLORDDAMODE, 0 },
	{ GLINT_TAG_FOGMODE, 0 },
	{ GLINT_TAG_AREASTIPPLEMODE, 0 },
	{ GLINT_TAG_LINESTIPPLEMODE, 0 },
	{ GLINT_TAG_ROUTERMODE, 0 },
	{ GLINT_TAG_WINDOW, 0 },
	{ GLINT_TAG_DEPTHMODE, 0 },
	{ GLINT_TAG_STENCILMODE, 0 },
	{ PM3_TAG_GIDMODE, 0 },
	{ PM3_TAG_DELTAMODE, 0 },
	{ PM3_TAG_DELTACONTROL, 0 },
	{ PM3_TAG_XBIAS, 0 },
	{ PM3_TAG_YBIAS, 0 },
	{ GLINT_TAG_FBHARDWAREWRITEMASK, 0xffffffff },
	{ GLINT_TAG_FBSOFTWAREWRITEMASK, 0xffffffff },
	{ PM3_TAG_SPANCOLORMASK, 0xffffffff },
	/* all color channels and reference alpha read (X driver) */
	{ PM3_TAG_FBDESTREADENABLES, 0xff00ffff },
};

static void glint_pm3_state_reset(struct glint_submit *s)
{
	s->has_color = false;
	s->has_depth = false;
	s->pm3_lb_mode = 0;
	s->pm3_fb_addr = 0;
	s->pm3_pitch = 0;
	s->pm3_tex_size[0] = s->pm3_tex_size[1] = 0;
	s->pm3_tex_slots[0] = s->pm3_tex_slots[1] = 0;
	s->pm3_tex_rm0 = 0;
	s->pm3_tex_share = false;
	s->pm3_tex_3d = false;
}

/* Units disabled, no render target and no texture (X driver Permedia3InitializeEngine) */
int glint_pm3_emit_reset(struct glint_submit *s)
{
	unsigned int i;
	int ret;

	ret = glint_ring_begin(s->gdev, 2 * ARRAY_SIZE(glint_pm3_reset_regs));
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(glint_pm3_reset_regs); i++)
		glint_pm3_reg(s, glint_pm3_reset_regs[i].tag, glint_pm3_reset_regs[i].val);

	glint_pm3_state_reset(s);
	return 0;
}

static u32 glint_pm3_fixup(struct glint_submit *s, u8 cls, u32 val)
{
	switch (cls) {
	case PM3_TAG_C_RENDER:
		/* A primitive waiting for host data or bit masks blocks the stream */
		return val & ~(PM2_RENDER_SYNCONBITMASK | PM2_RENDER_SYNCONHOSTDATA);
	case PM3_TAG_C_SCISSORMODE:
		return (val & GLINT_SCISSOR_USER) | GLINT_SCISSOR_SCREEN;
	case PM3_TAG_C_FBWRITEMODE:
		return s->has_color ? (val & PM3_FBWM_USER) | PM3_FBWM_ENABLE0 : 0;
	case PM3_TAG_C_FBDESTREADMODE:
		return s->has_color ? val & PM3_FBDRM_USER : 0;
	case PM3_TAG_C_FBSOURCEREADMODE:
		return s->has_color ? val & (PM3_FBSRM_READENABLE | PM3_FBSRM_BLOCKING) : 0;
	case PM3_TAG_C_LBWRITEMODE:
		return s->has_depth ? (val & (PM3_LBM_ENABLE | PM3_LBWM_BYTEENABLES)) |
				      s->pm3_lb_mode : 0;
	case PM3_TAG_C_LBDESTREADMODE:
		return s->has_depth ? (val & (PM3_LBM_ENABLE | PM3_LBDRM_USERREADENABLES)) |
				      s->pm3_lb_mode : 0;
	/* Texel indices stay within the bound map: sizes follow the texture */
	case PM3_TAG_C_TEXCOORDMODE:
		return (val & ~PM3_TCM_SIZE_MASK) |
		       (s->pm3_tex_size[0] << PM3_TCM_SIZE_SHIFT);
	case PM3_TAG_C_TEXINDEXMODE0:
	case PM3_TAG_C_TEXINDEXMODE1:
		return (val & ~(PM3_TIM_SIZE_MASK | PM3_TIM_BORDER |
				(s->pm3_tex_3d ? 0 : PM3_TIM_3D))) |
		       (s->pm3_tex_size[cls - PM3_TAG_C_TEXINDEXMODE0] << 1);
	default:
		return val;
	}
}

/* ================================================================
 * Buffers
 */

/* needs hw test: buffer addresses count bytes */
static int glint_pm3_address(struct glint_submit *s, u32 index, u32 offset,
			     u64 size, u32 align, u32 flags, u32 *addr)
{
	struct glint_submit_bo *sbo;
	u64 a;
	int ret;

	ret = glint_check_bo(s, index, GLINT_GEM_DOMAIN_VRAM, offset, size,
			     flags, &sbo);
	if (ret)
		return ret;

	a = sbo->offset + offset;
	if (a % align)
		return GLINT_REJECT(s, "address 0x%llx not a multiple of %u", a, align);
	*addr = a;
	return 0;
}

/* ================================================================
 * Packets
 */

/* Global size, or each unit's with a local buffer of other pixel size (pm3fb.h) */
static u32 glint_pm3_pixel_size(u32 cpp, u32 depth_cpp)
{
	u32 g = cpp == 4 ? 0 : 1, lb = depth_cpp == 4 ? 0 : 1;

	if (!depth_cpp || lb == g)
		return g;
	return PM3_PIXELSIZE_INDIVIDUAL | (g * PM3_PIXELSIZE_ALL_UNITS) |
	       (lb << PM3_PIXELSIZE_LB_SHIFT);
}

static int glint_pm3_pkt_target(struct glint_submit *s, const u32 *data)
{
	struct drm_glint_pkt_pm3_target pkt;
	u32 fb_addr, lb_addr = 0, lb_mode = 0;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if ((pkt.cpp != 2 && pkt.cpp != 4) || pkt.pad ||
	    !pkt.pitch || pkt.pitch > PM3_MAX_SCREEN ||
	    !pkt.width || pkt.width > pkt.pitch ||
	    !pkt.height || pkt.height > PM3_MAX_SCREEN ||
	    (pkt.depth_bo != GLINT_NO_BO && pkt.depth_cpp != 2 && pkt.depth_cpp != 4))
		return GLINT_REJECT(s, "target %ux%u pitch %u cpp %u depth cpp %u",
				    pkt.width, pkt.height, pkt.pitch, pkt.cpp,
				    pkt.depth_cpp);

	ret = glint_pm3_address(s, pkt.color_bo, pkt.color_offset,
				(u64)pkt.height * pkt.pitch * pkt.cpp,
				GLINT_PM3_ADDR_ALIGN, GLINT_SUBMIT_BO_WRITE, &fb_addr);
	if (ret)
		return ret;

	if (pkt.depth_bo != GLINT_NO_BO) {
		ret = glint_pm3_address(s, pkt.depth_bo, pkt.depth_offset,
					(u64)pkt.height * pkt.pitch * pkt.depth_cpp,
					GLINT_PM3_ADDR_ALIGN, GLINT_SUBMIT_BO_WRITE,
					&lb_addr);
		if (ret)
			return ret;
		lb_mode = pkt.pitch << PM3_LBM_WIDTH_SHIFT;
		if (pkt.depth_cpp == 2)
			lb_mode |= PM3_LBM_PACKED16;
	}

	s->has_color = true;
	s->has_depth = pkt.depth_bo != GLINT_NO_BO;
	s->pm3_lb_mode = lb_mode;
	s->pm3_fb_addr = fb_addr;
	s->pm3_pitch = pkt.pitch;
	if (!s->emit)
		return 0;

	ret = glint_ring_begin(s->gdev, 2 * 21);
	if (ret)
		return ret;
	glint_pm3_reg(s, PM3_TAG_PIXELSIZE,
		      glint_pm3_pixel_size(pkt.cpp, s->has_depth ? pkt.depth_cpp : 0));
	glint_pm3_reg(s, PM3_TAG_FBWRITEBUFFERADDR(0), fb_addr);
	glint_pm3_reg(s, PM3_TAG_FBWRITEBUFFEROFFSET(0), 0);
	glint_pm3_reg(s, PM3_TAG_FBWRITEBUFFERWIDTH(0), pkt.pitch);
	glint_pm3_reg(s, PM3_TAG_FBDESTREADBUFFERADDR(0), fb_addr);
	glint_pm3_reg(s, PM3_TAG_FBDESTREADBUFFEROFFSET(0), 0);
	glint_pm3_reg(s, PM3_TAG_FBDESTREADBUFFERWIDTH(0), pkt.pitch);
	glint_pm3_reg(s, PM3_TAG_FBSOURCEREADBUFFERADDR, fb_addr);
	glint_pm3_reg(s, PM3_TAG_FBSOURCEREADBUFFEROFFSET, 0);
	glint_pm3_reg(s, PM3_TAG_FBSOURCEREADBUFFERWIDTH, pkt.pitch);
	glint_pm3_reg(s, PM3_TAG_LBWRITEBUFFERADDR, lb_addr);
	glint_pm3_reg(s, PM3_TAG_LBWRITEBUFFEROFFSET, 0);
	glint_pm3_reg(s, PM3_TAG_LBDESTREADBUFFERADDR, lb_addr);
	glint_pm3_reg(s, PM3_TAG_LBDESTREADBUFFEROFFSET, 0);
	glint_pm3_reg(s, GLINT_TAG_SCREENSIZE, (pkt.height << 16) | pkt.width);
	glint_pm3_reg(s, GLINT_TAG_SCISSORMODE, GLINT_SCISSOR_SCREEN);
	glint_pm3_reg(s, GLINT_TAG_FBWRITEMODE, PM3_FBWM_WRITEENABLE | PM3_FBWM_ENABLE0);
	glint_pm3_reg(s, PM3_TAG_FBDESTREADMODE, 0);
	glint_pm3_reg(s, PM3_TAG_FBSOURCEREADMODE, 0);
	glint_pm3_reg(s, GLINT_TAG_LBWRITEMODE, 0);
	glint_pm3_reg(s, PM3_TAG_LBDESTREADMODE, 0);
	return 0;
}

/*
 * Texture of one unit: TextureReadMode, the base address and map width of
 * each level slot between the base and maximum level.  Each level lies in
 * the buffer: linear rows of the map width, or 2x2 texel patches.  The
 * slots of the two units do not overlap.
 */
static int glint_pm3_pkt_texture(struct glint_submit *s, const u32 *data)
{
	struct drm_glint_pkt_pm3_texture pkt;
	u32 rm = 0, wl = 0, hl = 0, dl, base = 0, max = 0, bpt, type, slots = 0;
	u32 addr[PM3_TEXTURE_SLOTS];
	bool is3d;
	unsigned int i;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));
	dl = (pkt.flags >> 8) & 0xf;
	is3d = pkt.flags & GLINT_PM3_TEXTURE_3D;
	if (pkt.unit > 1 ||
	    (pkt.flags & ~(GLINT_PM3_TEXTURE_SHARE | GLINT_PM3_TEXTURE_3D |
			   GLINT_PM3_TEXTURE_DEPTH(0xf))) ||
	    ((pkt.flags & GLINT_PM3_TEXTURE_SHARE) &&
	     (pkt.unit != 1 || pkt.bo != GLINT_NO_BO || pkt.read_mode || is3d)) ||
	    (is3d && (pkt.unit || pkt.bo == GLINT_NO_BO || dl > PM3_TRM_MAX_LOG2)) ||
	    (!is3d && dl))
		return GLINT_REJECT(s, "texture unit %u flags 0x%x", pkt.unit, pkt.flags);

	if (pkt.flags & GLINT_PM3_TEXTURE_SHARE) {
		if (s->pm3_tex_3d)
			return GLINT_REJECT(s, "texture share with a 3D texture");
		s->pm3_tex_share = true;
		s->pm3_tex_size[1] = s->pm3_tex_size[0];
		s->pm3_tex_slots[1] = 0;
		if (!s->emit)
			return 0;
		ret = glint_ring_begin(s->gdev, 2);
		if (ret)
			return ret;
		glint_pm3_reg(s, PM3_TAG_TEXTUREREADMODE01(1), s->pm3_tex_rm0);
		return 0;
	}

	/* both units read a 3D texture, unit 1 has none of its own */
	if (pkt.unit == 1 && s->pm3_tex_3d && pkt.bo != GLINT_NO_BO)
		return GLINT_REJECT(s, "unit 1 texture with a 3D texture");
	if (is3d && s->pm3_tex_slots[1])
		return GLINT_REJECT(s, "3D texture with unit 1 bound");

	if (pkt.bo != GLINT_NO_BO) {
		rm = pkt.read_mode;
		wl = (rm >> PM3_TRM_WIDTH_SHIFT) & PM3_TRM_LOG2_MASK;
		hl = (rm >> (PM3_TRM_WIDTH_SHIFT + 4)) & PM3_TRM_LOG2_MASK;
		bpt = 1u << ((rm & PM3_TRM_TEXELSIZE_MASK) >> PM3_TRM_TEXELSIZE_SHIFT);
		base = (rm >> PM3_TRM_BASELEVEL_SHIFT) & 0xf;
		max = (rm >> PM3_TRM_MAXLEVEL_SHIFT) & 0xf;
		type = (rm & PM3_TRM_TYPE_MASK) >> PM3_TRM_TYPE_SHIFT;
		/* the LUT type is not supported, 4:2:2 YUV needs 16 bit texels */
		if (type == 1 || (type && bpt != 2) ||
		    (rm & ~PM3_TRM_USER) || (!is3d && (rm & PM3_TRM_3D)) || bpt > 4 ||
		    wl > PM3_TRM_MAX_LOG2 || hl > PM3_TRM_MAX_LOG2 || max < base ||
		    (is3d && max != base))
			return GLINT_REJECT(s, "texture read mode 0x%x", rm);
		if (is3d)
			rm |= PM3_TRM_3D;
		slots = GENMASK(max, base);
		if (slots & s->pm3_tex_slots[!pkt.unit])
			return GLINT_REJECT(s, "texture slots 0x%x in use", slots);

		for (i = base; i <= max; i++) {
			u32 mw = pkt.map_width[i] & PM3_TMW_WIDTH_MASK;
			u32 layout = (pkt.map_width[i] & PM3_TMW_LAYOUT_MASK) >>
				     PM3_TMW_LAYOUT_SHIFT;
			/* levels are read as at least 2x2 texels (Windows driver padding) */
			u32 w = max_t(u32, BIT(wl) >> (i - base), 2);
			u32 h = max_t(u32, BIT(hl) >> (i - base), 2);
			u64 texels;

			if ((pkt.map_width[i] & ~(PM3_TMW_WIDTH_MASK | PM3_TMW_LAYOUT_MASK)) ||
			    layout == 1 || mw < w || (is3d && (layout || mw != w)))
				return GLINT_REJECT(s, "texture map width 0x%x level %u",
						    pkt.map_width[i], i);
			if (is3d)	/* the slices and the one fetched after the last */
				texels = ((u64)BIT(dl) + 1) * mw * h;
			else if (layout == PM3_TMW_LAYOUT_PATCH32_2)
				texels = (u64)ALIGN(h, 32) * ALIGN(mw, 32);
			else if (layout == PM3_TMW_LAYOUT_PATCH2)
				texels = (u64)ALIGN(h, 2) * ALIGN(mw, 2);
			else
				texels = (u64)(h - 1) * mw + w;
			ret = glint_pm3_address(s, pkt.bo, pkt.offset[i], texels * bpt,
						bpt, GLINT_SUBMIT_BO_READ, &addr[i]);
			if (ret)
				return ret;
		}
	} else if (pkt.read_mode) {
		return GLINT_REJECT(s, "texture read mode 0x%x without buffer",
				    pkt.read_mode);
	}

	s->pm3_tex_size[pkt.unit] = slots ? (hl << 4) | wl : 0;
	s->pm3_tex_slots[pkt.unit] = slots;
	if (pkt.unit == 1) {
		s->pm3_tex_share = false;
	} else {
		s->pm3_tex_rm0 = rm;
		/* a 3D texture is read by both units, unit 1 over the depth */
		if (s->pm3_tex_3d && !is3d)
			s->pm3_tex_share = false;
		s->pm3_tex_3d = is3d;
		if (is3d) {
			s->pm3_tex_share = true;
			s->pm3_tex_size[1] = (hl << 4) | dl;
		}
	}
	/* a sharing unit 1 follows unit 0 to its new levels */
	if (pkt.unit == 0 && s->pm3_tex_share && !is3d)
		s->pm3_tex_size[1] = s->pm3_tex_size[0];
	if (!s->emit)
		return 0;

	ret = glint_ring_begin(s->gdev, 2 * (6 + 2 * (slots ? max - base + 1 : 0)));
	if (ret)
		return ret;
	/*
	 * Reads of the previous texture finish before its slots change, the
	 * texture cache is invalidated as the Windows drivers do before
	 * texture changes
	 */
	glint_pm3_reg(s, GLINT_TAG_WAITFORCOMPLETION, 0);
	glint_pm3_reg(s, PM3_TAG_TEXTURECACHECONTROL, PM3_TCC_INVALIDATE);
	glint_pm3_reg(s, PM3_TAG_TEXTURECACHEREPLACEMENTMODE, PM3_TCRM_DEFAULT);
	for (i = base; slots && i <= max; i++) {
		glint_pm3_reg(s, PM3_TAG_TEXTUREBASEADDR(i), addr[i]);
		glint_pm3_reg(s, PM3_TAG_TEXTUREMAPWIDTH(i), pkt.map_width[i]);
	}
	glint_pm3_reg(s, PM3_TAG_TEXTUREREADMODE01(pkt.unit), rm);
	if (pkt.unit == 0 && s->pm3_tex_share)
		glint_pm3_reg(s, PM3_TAG_TEXTUREREADMODE01(1), rm);
	if (pkt.unit == 0)	/* the slice stride of 3D textures */
		glint_pm3_reg(s, PM3_TAG_TEXTUREMAPSIZE, is3d ?
			      (pkt.map_width[base] & PM3_TMW_WIDTH_MASK) << hl : 0);
	return 0;
}

/*
 * Rectangle copy by the 2D unit as the X driver's screen to screen copy:
 * the span operation reads from a 32 pixel aligned source column, the user
 * scissor clips the widened rectangle.  State reset after.
 */
static int glint_pm3_pkt_blit(struct glint_submit *s, const u32 *data)
{
	struct drm_glint_pkt_blit pkt;
	u32 src, dst, align, dir, blocking;
	u64 rows, sa, da;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if ((pkt.cpp != 2 && pkt.cpp != 4) || !pkt.pitch || pkt.pitch > PM3_MAX_SCREEN ||
	    !pkt.width || !pkt.height ||
	    (u64)pkt.src_x + pkt.width > pkt.pitch ||
	    (u64)pkt.dst_x + pkt.width > pkt.pitch ||
	    (u64)pkt.src_y + pkt.height > PM3_MAX_SCREEN ||
	    (u64)pkt.dst_y + pkt.height > PM3_MAX_SCREEN)
		return GLINT_REJECT(s, "blit %ux%u pitch %u cpp %u", pkt.width,
				    pkt.height, pkt.pitch, pkt.cpp);

	rows = (u64)pkt.pitch * pkt.cpp;
	ret = glint_pm3_address(s, pkt.src_bo, pkt.src_offset,
				(pkt.src_y + pkt.height) * rows,
				GLINT_PM3_ADDR_ALIGN, GLINT_SUBMIT_BO_READ, &src);
	if (ret)
		return ret;
	ret = glint_pm3_address(s, pkt.dst_bo, pkt.dst_offset,
				(pkt.dst_y + pkt.height) * rows,
				GLINT_PM3_ADDR_ALIGN, GLINT_SUBMIT_BO_WRITE, &dst);
	if (ret)
		return ret;

	/* Overlapping copies run against the move */
	sa = src + pkt.src_y * rows + pkt.src_x * pkt.cpp;
	da = dst + pkt.dst_y * rows + pkt.dst_x * pkt.cpp;

	/*
	 * 16 bit pixel pairs copy as 32 bit pixels: 110 instead of 77 Mpixel/s
	 * of 16 bit pixels (measured, tools/pm3-drm-test 20)
	 */
	if (pkt.cpp == 2 && !((pkt.pitch | pkt.src_x | pkt.dst_x | pkt.width) & 1)) {
		pkt.cpp = 4;
		pkt.pitch /= 2;
		pkt.src_x /= 2;
		pkt.dst_x /= 2;
		pkt.width /= 2;
	}
	dir = PM3_RENDER2D_XPOSITIVE | PM3_RENDER2D_YPOSITIVE;
	if (s->bos[pkt.src_bo].bo == s->bos[pkt.dst_bo].bo && sa < da)
		dir = 0;
	/* reads finish before writes where they may overlap: 45 vs 66 Mpixel/s */
	blocking = s->bos[pkt.src_bo].bo == s->bos[pkt.dst_bo].bo ?
		   PM3_CONFIG2D_BLOCKING : 0;
	align = pkt.src_x & 31;

	if (!s->emit) {
		glint_pm3_state_reset(s);
		return 0;
	}

	ret = glint_pm3_emit_reset(s);
	if (ret)
		return ret;

	ret = glint_ring_begin(s->gdev, 2 * 19);
	if (ret)
		return ret;
	glint_pm3_reg(s, PM3_TAG_PIXELSIZE, glint_pm3_pixel_size(pkt.cpp, 0));
	glint_pm3_reg(s, PM3_TAG_FBWRITEBUFFERADDR(0), dst);
	glint_pm3_reg(s, PM3_TAG_FBWRITEBUFFEROFFSET(0), 0);
	glint_pm3_reg(s, PM3_TAG_FBWRITEBUFFERWIDTH(0), pkt.pitch);
	glint_pm3_reg(s, PM3_TAG_FBSOURCEREADBUFFERADDR, src);
	glint_pm3_reg(s, PM3_TAG_FBSOURCEREADBUFFEROFFSET,
		      ((pkt.src_y - pkt.dst_y) & 0xffff) << 16 |
		      ((pkt.src_x - pkt.dst_x) & 0xffff));
	glint_pm3_reg(s, PM3_TAG_FBSOURCEREADBUFFERWIDTH, pkt.pitch);
	glint_pm3_reg(s, PM3_TAG_FBSOURCEREADMODE, PM3_FBSRM_READENABLE | PM3_FBSRM_BLOCKING);
	glint_pm3_reg(s, GLINT_TAG_FBWRITEMODE, PM3_FBWM_WRITEENABLE |
		      PM3_FBWM_OPAQUESPAN | PM3_FBWM_ENABLE0);
	glint_pm3_reg(s, GLINT_TAG_SCREENSIZE, ((pkt.dst_y + pkt.height) << 16) |
		      (pkt.dst_x + pkt.width));
	glint_pm3_reg(s, GLINT_TAG_SCISSORMODE, GLINT_SCISSOR_USER | GLINT_SCISSOR_SCREEN);
	glint_pm3_reg(s, 0x031, (pkt.dst_y << 16) | pkt.dst_x);	/* ScissorMinXY */
	glint_pm3_reg(s, 0x032, ((pkt.dst_y + pkt.height) << 16) |
		      (pkt.dst_x + pkt.width));			/* ScissorMaxXY */
	glint_pm3_reg(s, PM3_TAG_CONFIG2D, PM3_CONFIG2D_FOREGROUNDROP(3) |
		      PM3_CONFIG2D_FBWRITEENABLE | blocking |
		      (1u << 2) /* UserScissorEnable */);
	glint_pm3_reg(s, GLINT_TAG_WAITFORCOMPLETION, 0);
	glint_pm3_reg(s, PM3_TAG_RECTANGLEPOSITION,
		      (pkt.dst_y << 16) | ((pkt.dst_x - align) & 0xffff));
	glint_pm3_reg(s, PM3_TAG_RENDER2D, PM3_RENDER2D_SPANOPERATION |
		      PM3_RENDER2D_FBSOURCEREAD | dir | (pkt.height << 16) |
		      (pkt.width + align));
	glint_pm3_reg(s, GLINT_TAG_WAITFORCOMPLETION, 0);
	glint_pm3_reg(s, PM3_TAG_CONFIG2D, 0);

	/* The engine is left without render target */
	return glint_pm3_emit_reset(s);
}

/*
 * One rectangle of host data dwords through the 2D unit at (x, y) of a
 * 1024 pixel pitch, all in one DMA slot: the trailer ending a slot would
 * go to the 2D unit waiting for host data
 */
static int glint_pm3_upload_rect(struct glint_submit *s, u32 x, u32 y, u32 w, u32 h,
				 const u32 *data)
{
	u32 n = w * h, chunk;
	int ret;

	ret = glint_ring_begin(s->gdev, 2 * 4 + n + DIV_ROUND_UP(n, GLINT_MAX_CMD));
	if (ret)
		return ret;
	glint_pm3_reg(s, 0x031, (y << 16) | x);			/* ScissorMinXY */
	glint_pm3_reg(s, 0x032, ((y + h) << 16) | (x + w));	/* ScissorMaxXY */
	glint_pm3_reg(s, PM3_TAG_RECTANGLEPOSITION, (y << 16) | x);
	glint_pm3_reg(s, PM3_TAG_RENDER2D, PM3_RENDER2D_SPANOPERATION |
		      PM3_RENDER2D_SYNCONHOSTDATA | PM3_RENDER2D_XPOSITIVE |
		      PM3_RENDER2D_YPOSITIVE | (h << 16) | w);
	while (n) {
		chunk = min_t(u32, n, GLINT_MAX_CMD);
		glint_ring_emit(s->gdev, GLINT_CMD_HOLD(PM3_TAG_FBSOURCEDATA, chunk));
		glint_ring_emit_data(s->gdev, data, chunk);
		data += chunk;
		n -= chunk;
	}
	return 0;
}

#define PM3_UPLOAD_PITCH	1024
#define PM3_UPLOAD_ROWS		14	/* 14336 dwords fit a DMA slot */

/*
 * Data dwords to consecutive 32 bit words of a VRAM buffer: host data of
 * the 2D unit (SyncOnHostData, FBSourceData) into 32 bit pixels of a
 * 1024 pixel pitch surface, fed by the bus master DMA with the commands
 */
static int glint_pm3_pkt_texupload(struct glint_submit *s, const u32 *data, u32 ndw)
{
	const u32 hdr = sizeof(struct drm_glint_pkt_texupload) / 4;
	struct drm_glint_pkt_texupload pkt;
	u32 addr, base, x, n, w, rows;
	int ret;

	if (ndw <= hdr)
		return GLINT_REJECT(s, "texupload of %u dwords", ndw);
	memcpy(&pkt, data, sizeof(pkt));
	data += hdr;
	n = ndw - hdr;
	if (pkt.pad[0] || pkt.pad[1])
		return GLINT_REJECT(s, "texupload pad");
	ret = glint_pm3_address(s, pkt.bo, pkt.offset, (u64)n * 4, 4,
				GLINT_SUBMIT_BO_WRITE, &addr);
	if (ret)
		return ret;
	if (!s->emit) {
		glint_pm3_state_reset(s);
		return 0;
	}

	ret = glint_pm3_emit_reset(s);
	if (ret)
		return ret;
	ret = glint_ring_begin(s->gdev, 2 * 8);
	if (ret)
		return ret;
	/* reads of the old texels finish first */
	glint_pm3_reg(s, GLINT_TAG_WAITFORCOMPLETION, 0);
	glint_pm3_reg(s, PM3_TAG_PIXELSIZE, glint_pm3_pixel_size(4, 0));
	glint_pm3_reg(s, PM3_TAG_FBWRITEBUFFEROFFSET(0), 0);
	glint_pm3_reg(s, PM3_TAG_FBWRITEBUFFERWIDTH(0), PM3_UPLOAD_PITCH);
	glint_pm3_reg(s, GLINT_TAG_FBWRITEMODE, PM3_FBWM_WRITEENABLE |
		      PM3_FBWM_OPAQUESPAN | PM3_FBWM_ENABLE0);
	glint_pm3_reg(s, GLINT_TAG_SCREENSIZE, ((PM3_UPLOAD_ROWS + 1) << 16) |
		      PM3_UPLOAD_PITCH);
	glint_pm3_reg(s, GLINT_TAG_SCISSORMODE, GLINT_SCISSOR_USER | GLINT_SCISSOR_SCREEN);
	glint_pm3_reg(s, PM3_TAG_CONFIG2D, PM3_CONFIG2D_FOREGROUNDROP(3) |
		      PM3_CONFIG2D_FBWRITEENABLE | (1u << 2) /* UserScissorEnable */);

	/* a partial row up to the pitch, else whole rows, from each segment start */
	while (n) {
		base = addr & ~(GLINT_PM3_ADDR_ALIGN - 1);
		x = (addr - base) / 4;
		ret = glint_ring_begin(s->gdev, 2);
		if (ret)
			return ret;
		glint_pm3_reg(s, PM3_TAG_FBWRITEBUFFERADDR(0), base);
		if (x || n < PM3_UPLOAD_PITCH) {
			w = min_t(u32, n, PM3_UPLOAD_PITCH - x);
			ret = glint_pm3_upload_rect(s, x, 0, w, 1, data);
		} else {
			rows = min_t(u32, n / PM3_UPLOAD_PITCH, PM3_UPLOAD_ROWS);
			w = rows * PM3_UPLOAD_PITCH;
			ret = glint_pm3_upload_rect(s, 0, 0, PM3_UPLOAD_PITCH, rows, data);
		}
		if (ret)
			return ret;
		data += w;
		n -= w;
		addr += w * 4;
	}

	ret = glint_ring_begin(s->gdev, 2 * 2);
	if (ret)
		return ret;
	glint_pm3_reg(s, GLINT_TAG_WAITFORCOMPLETION, 0);
	glint_pm3_reg(s, PM3_TAG_CONFIG2D, 0);
	return glint_pm3_emit_reset(s);
}

static const u32 glint_pm3_pkt_size[] = {
	[GLINT_PKT_BLIT] = sizeof(struct drm_glint_pkt_blit) / 4,
	[GLINT_PKT_PM3_TARGET] = sizeof(struct drm_glint_pkt_pm3_target) / 4,
	[GLINT_PKT_PM3_TEXTURE] = sizeof(struct drm_glint_pkt_pm3_texture) / 4,
};

int glint_pm3_submit_parse(struct glint_submit *s, const u32 *cmds, u32 ndw)
{
	u32 pos = 0;
	int ret;

	/* The emit pass starts from the state set by glint_pm3_emit_reset() */
	glint_pm3_state_reset(s);

	while (pos < ndw) {
		u32 hdr = cmds[pos++];
		u32 type = GLINT_PKT_TYPE(hdr);
		u32 len = GLINT_PKT_NDW(hdr);
		const u32 *data = &cmds[pos];

		if (len > ndw - pos)
			return GLINT_REJECT(s, "packet 0x%x at %u overruns %u dwords",
					    hdr, pos - 1, ndw);
		if (type != GLINT_PKT_REGS && type != GLINT_PKT_TEXUPLOAD &&
		    (type >= ARRAY_SIZE(glint_pm3_pkt_size) ||
		     !glint_pm3_pkt_size[type] || len != glint_pm3_pkt_size[type]))
			return GLINT_REJECT(s, "packet 0x%x at %u", hdr, pos - 1);

		switch (type) {
		case GLINT_PKT_REGS:
			ret = glint_pkt_regs(s, data, len, glint_pm3_tag_class,
					     PM3_NUM_TAGS, glint_pm3_fixup);
			break;
		case GLINT_PKT_PM3_TARGET:
			ret = glint_pm3_pkt_target(s, data);
			break;
		case GLINT_PKT_BLIT:
			ret = glint_pm3_pkt_blit(s, data);
			break;
		case GLINT_PKT_PM3_TEXTURE:
			ret = glint_pm3_pkt_texture(s, data);
			break;
		case GLINT_PKT_TEXUPLOAD:
			ret = glint_pm3_pkt_texupload(s, data, len);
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
