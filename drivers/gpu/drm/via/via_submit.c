// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Command submission of the VIA UniChrome driver.
 *
 * The packet stream is validated completely before anything is emitted,
 * then the buffers are placed and the stream is translated into 3D engine
 * sections and 2D engine operations with kernel owned addresses.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_exec.h>

#include "via_submit.h"

/* ================================================================
 * Buffer lookup
 */

static int via_check_bo(struct via_submit *s, u32 index, u32 offset,
			u64 size, u32 flags, struct via_submit_bo **psbo)
{
	struct via_submit_bo *sbo;

	if (index >= s->nr_bos)
		return VIA_REJECT(s, "bo index %u of %u", index, s->nr_bos);

	sbo = &s->bos[index];
	if (!(sbo->flags & flags))
		return VIA_REJECT(s, "bo %u flags 0x%x, need 0x%x", index,
				  sbo->flags, flags);
	if ((u64)offset + size > sbo->bo->tbo.base.size)
		return VIA_REJECT(s, "bo %u access 0x%x+0x%llx beyond 0x%zx",
				  index, offset, size, sbo->bo->tbo.base.size);

	*psbo = sbo;
	return 0;
}

/* Render targets and 2D operations only work in video memory */
static int via_lookup_bo(struct via_submit *s, u32 index, u32 offset,
			 u64 size, u32 flags, u32 *addr)
{
	struct via_submit_bo *sbo;
	int ret;

	ret = via_check_bo(s, index, offset, size, flags, &sbo);
	if (ret)
		return ret;

	sbo->vram_only = true;
	*addr = sbo->addr + offset;
	return 0;
}

/* ================================================================
 * Surface and clip rectangle
 */

static int via_color_cpp(u32 format)
{
	switch (format & HC_HDBFM_MASK) {
	case HC_HDBFM_RGB555:
	case HC_HDBFM_RGB565:
	case HC_HDBFM_ARGB4444:
	case HC_HDBFM_ARGB1555:
	case HC_HDBFM_BGR555:
	case HC_HDBFM_BGR565:
	case HC_HDBFM_ABGR4444:
	case HC_HDBFM_ABGR1555:
		return 2;
	case HC_HDBFM_ARGB0888:
	case HC_HDBFM_ARGB8888:
	case HC_HDBFM_ABGR0888:
	case HC_HDBFM_ABGR8888:
		return 4;
	default:
		return 0;
	}
}

static int via_depth_cpp(u32 format)
{
	switch (format & HC_HZWBFM_MASK) {
	case HC_HZWBFM_16:
		return 2;
	case HC_HZWBFM_32:
	case HC_HZWBFM_24:
		return 4;
	default:
		return 0;
	}
}

#define VIA_HDBFM_USER		0x007f0000	/* format and 16 bpp extension */
#define VIA_HZWBTYPE_USER	(HC_HZWBType_MASK | HC_HZBiasedWB_MASK | \
				 HC_HZONEasFF_MASK | HC_HZOONEasFF_MASK | \
				 HC_HZWBFM_MASK)

static int via_check_surface(struct via_submit *s, u32 index, u32 offset,
			     u32 pitch, u32 cpp, u32 *addr)
{
	u64 extent;

	if (offset % 64 || pitch % 16 || pitch > HC_HDBPit_MASK ||
	    pitch < s->width * cpp)
		return VIA_REJECT(s, "surface offset 0x%x pitch %u for %u x %u bytes",
				  offset, pitch, s->width, cpp);

	extent = (u64)pitch * (s->height - 1) + (u64)s->width * cpp;
	return via_lookup_bo(s, index, offset, extent, VIA_SUBMIT_BO_WRITE, addr);
}

static void via_emit_clip(struct via_submit *s, const struct drm_via_pkt_clip *c)
{
	via_emit_reg(s->vdev, HC_SubA_HClipTB, (c->y1 << 12) | c->y2);
	via_emit_reg(s->vdev, HC_SubA_HClipLR, (c->x1 << 12) | c->x2);
}

static int via_pkt_surface(struct via_submit *s, const u32 *data)
{
	struct via_device *vdev = s->vdev;
	struct drm_via_pkt_surface pkt;
	struct drm_via_pkt_clip clip;
	u32 color_fmt, depth_fmt, depth_pitch;
	u32 color_addr, depth_addr;
	int cpp, zcpp, ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (!pkt.width || pkt.width > VIA_MAX_SURFACE ||
	    !pkt.height || pkt.height > VIA_MAX_SURFACE)
		return VIA_REJECT(s, "surface %u x %u", pkt.width, pkt.height);
	s->width = pkt.width;
	s->height = pkt.height;

	color_fmt = pkt.color_format & VIA_HDBFM_USER;
	cpp = via_color_cpp(color_fmt);
	if (!cpp || pkt.color_format & ~VIA_HDBFM_USER)
		return VIA_REJECT(s, "color format 0x%x", pkt.color_format);
	ret = via_check_surface(s, pkt.color_bo, pkt.color_offset,
				pkt.color_pitch, cpp, &color_addr);
	if (ret)
		return ret;

	depth_fmt = pkt.depth_format & VIA_HZWBTYPE_USER;
	zcpp = via_depth_cpp(depth_fmt);
	if (pkt.depth_format & ~VIA_HZWBTYPE_USER)
		return VIA_REJECT(s, "depth format 0x%x", pkt.depth_format);

	if (pkt.depth_bo != VIA_NO_BO) {
		depth_pitch = pkt.depth_pitch;
		ret = via_check_surface(s, pkt.depth_bo, pkt.depth_offset,
					depth_pitch, zcpp, &depth_addr);
		if (ret)
			return ret;
	} else {
		/* Stray depth accesses must stay inside the color buffer */
		if (zcpp > cpp)
			return VIA_REJECT(s, "depth format 0x%x without depth buffer",
					  depth_fmt);
		depth_addr = color_addr;
		depth_pitch = pkt.color_pitch;
	}

	s->surface_valid = true;
	clip.x1 = 0;
	clip.y1 = 0;
	clip.x2 = min_t(u32, pkt.width, VIA_MAX_CLIP);
	clip.y2 = min_t(u32, pkt.height, VIA_MAX_CLIP);
	if (!s->emit)
		return 0;

	ret = via_batch_reserve(vdev, 2 + 8);
	if (ret)
		return ret;
	via_emit_h2(vdev, HC_ParaType_NotTex << 16);
	via_emit_reg(vdev, HC_SubA_HDBBasL, color_addr & 0xffffff);
	via_emit_reg(vdev, HC_SubA_HDBBasH, color_addr >> 24);
	via_emit_reg(vdev, HC_SubA_HDBFM, color_fmt | HC_HDBLoc_Local |
		     pkt.color_pitch);
	via_emit_reg(vdev, HC_SubA_HZWBBasL, depth_addr & 0xffffff);
	via_emit_reg(vdev, HC_SubA_HZWBBasH, depth_addr >> 24);
	via_emit_reg(vdev, HC_SubA_HZWBType, depth_fmt | HC_HZWBLoc_Local |
		     depth_pitch);
	via_emit_clip(s, &clip);
	return 0;
}

static int via_pkt_clip(struct via_submit *s, const u32 *data)
{
	const struct drm_via_pkt_clip *pkt = (const void *)data;
	int ret;

	if (!s->surface_valid)
		return VIA_REJECT(s, "clip without surface");
	if (pkt->x1 >= pkt->x2 || pkt->x2 > min_t(u32, s->width, VIA_MAX_CLIP) ||
	    pkt->y1 >= pkt->y2 || pkt->y2 > min_t(u32, s->height, VIA_MAX_CLIP))
		return VIA_REJECT(s, "clip %u,%u-%u,%u in %ux%u", pkt->x1,
				  pkt->y1, pkt->x2, pkt->y2, s->width, s->height);
	if (!s->emit)
		return 0;

	ret = via_batch_reserve(s->vdev, 4);
	if (ret)
		return ret;
	via_emit_h2(s->vdev, HC_ParaType_NotTex << 16);
	via_emit_clip(s, pkt);
	return 0;
}

/* ================================================================
 * Textures
 */

/* Bits per texel of the supported formats, 0 for the rejected ones */
static u32 via_texel_bits(u32 format)
{
	switch (format & HC_HTXnFM_MASK) {
	case HC_HTXnFM_Index1: case HC_HTXnFM_T1: case HC_HTXnFM_L1:
	case HC_HTXnFM_A1:
		return 1;
	case HC_HTXnFM_Index2: case HC_HTXnFM_T2: case HC_HTXnFM_L2:
	case HC_HTXnFM_A2:
		return 2;
	case HC_HTXnFM_Index4: case HC_HTXnFM_T4: case HC_HTXnFM_L4:
	case HC_HTXnFM_A4:
		return 4;
	case HC_HTXnFM_Index8: case HC_HTXnFM_T8: case HC_HTXnFM_L8:
	case HC_HTXnFM_A8: case HC_HTXnFM_AL44:
		return 8;
	case HC_HTXnFM_AL88:
	case HC_HTXnFM_RGB555: case HC_HTXnFM_RGB565:
	case HC_HTXnFM_ARGB1555: case HC_HTXnFM_ARGB4444:
	case HC_HTXnFM_BGR555: case HC_HTXnFM_BGR565:
	case HC_HTXnFM_ABGR1555: case HC_HTXnFM_ABGR4444:
	case HC_HTXnFM_RGBA5550: case HC_HTXnFM_RGBA5551:
	case HC_HTXnFM_RGBA4444:
	case HC_HTXnFM_BGRA5550: case HC_HTXnFM_BGRA5551:
	case HC_HTXnFM_BGRA4444:
		return 16;
	case HC_HTXnFM_ARGB0888: case HC_HTXnFM_ARGB8888:
	case HC_HTXnFM_ABGR0888: case HC_HTXnFM_ABGR8888:
	case HC_HTXnFM_RGBA8880: case HC_HTXnFM_RGBA8888:
	case HC_HTXnFM_BGRA8880: case HC_HTXnFM_BGRA8888:
		return 32;
	default:
		return 0;
	}
}

/* Emit the image registers of a unit for levels at the given addresses */
static int via_emit_texture(struct via_submit *s, u32 unit, u32 format,
			    u32 loc, u32 l0os, u32 levels,
			    const struct drm_via_tex_level *level,
			    const u32 *addr)
{
	struct via_device *vdev = s->vdev;
	u32 we[2] = { 0 }, he[2] = { 0 }, bash[4] = { 0 };
	u32 i;
	int ret;

	ret = via_batch_reserve(vdev, 2 + 2 + 4 + 4 + 2 * VIA_MAX_TEX_LEVELS + 1);
	if (ret)
		return ret;

	for (i = 0; i < levels; i++) {
		we[i / 6] |= level[i].width_log2 << ((i % 6) * 4);
		he[i / 6] |= level[i].height_log2 << ((i % 6) * 4);
		bash[i / 3] |= (addr[i] >> 24) << ((i % 3) * 8);
	}

	via_emit_h2(vdev, (HC_ParaType_Tex << 16) | (unit << 24));
	via_emit_reg(vdev, HC_SubA_HTXnFM, format | loc);
	via_emit_reg(vdev, HC_SubA_HTXnL0OS, l0os |
		     ((levels - 1) << HC_HTXnLVmax_SHIFT));
	for (i = 0; i < DIV_ROUND_UP(levels, 6); i++) {
		via_emit_reg(vdev, HC_SubA_HTXnL0_5WE + i, we[i]);
		via_emit_reg(vdev, HC_SubA_HTXnL0_5HE + i, he[i]);
	}
	for (i = 0; i < DIV_ROUND_UP(levels, 3); i++)
		via_emit_reg(vdev, HC_SubA_HTXnL012BasH + i, bash[i]);
	for (i = 0; i < levels; i++) {
		via_emit_reg(vdev, HC_SubA_HTXnL0BasL + i, addr[i] & 0xffffff);
		via_emit_reg(vdev, HC_SubA_HTXnL0Pit + i,
			     level[i].pitch_log2 << HC_HTXnLnPitE_SHIFT);
	}
	return 0;
}

static int via_pkt_texture(struct via_submit *s, const u32 *data)
{
	struct drm_via_pkt_texture pkt;
	struct via_submit_bo *sbo = NULL;
	u32 addr[VIA_MAX_TEX_LEVELS];
	u32 bits, i;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (pkt.unit > 1 || pkt.pad)
		return VIA_REJECT(s, "texture unit %u", pkt.unit);
	if (pkt.bo == VIA_NO_BO) {
		s->tex_valid[pkt.unit] = false;
		return 0;
	}

	bits = via_texel_bits(pkt.format);
	if (!bits || pkt.format & ~HC_HTXnFM_MASK ||
	    !pkt.levels || pkt.levels > VIA_MAX_TEX_LEVELS ||
	    pkt.l0os & ~HC_HTXnL0OS_MASK)
		return VIA_REJECT(s, "texture format 0x%x, %u levels, l0os 0x%x",
				  pkt.format, pkt.levels, pkt.l0os);

	for (i = 0; i < pkt.levels; i++) {
		const struct drm_via_tex_level *l = &pkt.level[i];
		u64 extent;

		if (l->pitch_log2 < 5 || l->pitch_log2 > 13 ||
		    l->width_log2 > 11 || l->height_log2 > 11 ||
		    l->offset % 32 ||
		    ((u64)bits << l->width_log2) > (8ULL << l->pitch_log2))
			return VIA_REJECT(s, "texture level %u: %u x %u, pitch %u, offset 0x%x",
					  i, 1 << l->width_log2,
					  1 << l->height_log2,
					  1 << l->pitch_log2, l->offset);

		extent = (u64)1 << (l->height_log2 + l->pitch_log2);
		ret = via_check_bo(s, pkt.bo, l->offset, extent,
				   VIA_SUBMIT_BO_READ, &sbo);
		if (ret)
			return ret;
		addr[i] = sbo->addr + l->offset;
	}

	s->tex_valid[pkt.unit] = true;
	if (!s->emit)
		return 0;

	return via_emit_texture(s, pkt.unit, pkt.format,
				sbo->agp ? HC_HTXnLoc_AGP : HC_HTXnLoc_Local,
				pkt.l0os, pkt.levels, pkt.level, addr);
}

/* Before the first primitive of a submission: unbound units sample the
 * dummy image of the fence page
 */
int via_submit_prepare_draw(struct via_submit *s)
{
	static const struct drm_via_tex_level dummy = { .pitch_log2 = 5 };
	struct via_device *vdev = s->vdev;
	u32 addr = vdev->fence_addr + VIA_FENCE_TEX_OFS;
	u32 unit;
	int ret;

	if (s->tex_dummy_done)
		return 0;
	s->tex_dummy_done = true;

	for (unit = 0; unit < 2; unit++) {
		if (s->tex_valid[unit])
			continue;
		ret = via_emit_texture(s, unit, HC_HTXnFM_ARGB8888,
				       HC_HTXnLoc_Local, 0, 1, &dummy, &addr);
		if (ret)
			return ret;
	}
	return 0;
}

/* Two texture mode off and the texture cache dropped, buffers may have moved */
static int via_emit_submit_start(struct via_submit *s)
{
	struct via_device *vdev = s->vdev;
	int ret;

	ret = via_batch_reserve(vdev, 4);
	if (ret)
		return ret;
	via_emit_h2(vdev, (HC_ParaType_Tex << 16) | (HC_SubType_TexGeneral << 24));
	via_emit_reg(vdev, HC_SubA_HTXSMD, HC_HTXCHCLR_MASK);
	via_emit_reg(vdev, HC_SubA_HTXSMD, 0);
	return 0;
}

/* ================================================================
 * 2D engine operations
 */

static u32 via_gemode(u32 cpp)
{
	return cpp == 2 ? VIA_GEM_16bpp : VIA_GEM_32bpp;
}

/* The engine limits: 12 bit positions and dimensions, 11 bit pitch in qwords */
static int via_check_rect(struct via_submit *s, u32 index, u32 offset,
			  u32 pitch, u32 cpp, u32 x, u32 y, u32 w, u32 h,
			  u32 flags, u32 *addr)
{
	u64 extent;
	int ret;

	if (!pitch || pitch % 16 || pitch > 0x7ff * 8 || offset % cpp || !w || !h ||
	    w > 2048 || h > 4096 || ((u64)x + w) * cpp > pitch ||
	    (u64)y + h > 0x10000)
		return VIA_REJECT(s, "rect %u,%u %ux%u pitch %u offset 0x%x",
				  x, y, w, h, pitch, offset);

	extent = ((u64)y + h - 1) * pitch + ((u64)x + w) * cpp;
	ret = via_lookup_bo(s, index, offset, extent, flags, addr);
	if (ret)
		return ret;

	/* First pixel of the rectangle */
	*addr += y * pitch + x * cpp;
	return 0;
}

static int via_check_cpp(struct via_submit *s, u32 cpp)
{
	if (cpp != 2 && cpp != 4)
		return VIA_REJECT(s, "cpp %u", cpp);
	return 0;
}

static int via_pkt_clear(struct via_submit *s, const u32 *data)
{
	struct via_device *vdev = s->vdev;
	struct drm_via_pkt_clear pkt;
	u32 dst, key;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	ret = via_check_cpp(s, pkt.cpp);
	if (ret)
		return ret;
	if (pkt.write_mask & ~0xf || !pkt.write_mask ||
	    (pkt.cpp == 2 && (pkt.write_mask & 0x3) != 0x3))
		return VIA_REJECT(s, "clear mask 0x%x for cpp %u",
				  pkt.write_mask, pkt.cpp);
	ret = via_check_rect(s, pkt.bo, pkt.offset, pkt.pitch, pkt.cpp,
			     pkt.x, pkt.y, pkt.width, pkt.height,
			     VIA_SUBMIT_BO_WRITE, &dst);
	if (ret || !s->emit)
		return ret;

	key = pkt.cpp == 4 ?
		(~pkt.write_mask & 0xf) << VIA_KEY_BYTE_DISABLE_SHIFT : 0;

	ret = via_batch_reserve(vdev, 2 * 10 + 1);
	if (ret)
		return ret;
	via_emit_2d_begin(vdev);
	via_emit_h1(vdev, VIA_REG_GEMODE, via_gemode(pkt.cpp));
	via_emit_h1(vdev, VIA_REG_FGCOLOR, pkt.value);
	via_emit_h1(vdev, VIA_REG_KEYCONTROL, key);
	via_emit_h1(vdev, VIA_REG_DSTBASE, (dst & ~31) >> 3);
	via_emit_h1(vdev, VIA_REG_PITCH, VIA_PITCH_ENABLE |
		    (pkt.pitch >> 3) | ((pkt.pitch >> 3) << 16));
	via_emit_h1(vdev, VIA_REG_DSTPOS, (dst & 31) / pkt.cpp);
	via_emit_h1(vdev, VIA_REG_DIMENSION,
		    ((pkt.height - 1) << 16) | (pkt.width - 1));
	via_emit_h1(vdev, VIA_REG_GECMD, VIA_GEC_BLT | VIA_GEC_FIXCOLOR_PAT |
		    (VIA_ROP_PATCOPY << 24));
	via_emit_h1(vdev, VIA_REG_KEYCONTROL, 0);
	return 0;
}

static int via_pkt_blit(struct via_submit *s, const u32 *data)
{
	struct via_device *vdev = s->vdev;
	struct drm_via_pkt_blit pkt;
	u32 src, dst, cmd, sx, dx, sy = 0, dy = 0;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	ret = via_check_cpp(s, pkt.cpp);
	if (ret)
		return ret;
	ret = via_check_rect(s, pkt.src_bo, pkt.src_offset, pkt.src_pitch,
			     pkt.cpp, pkt.src_x, pkt.src_y, pkt.width,
			     pkt.height, VIA_SUBMIT_BO_READ, &src);
	if (ret)
		return ret;
	ret = via_check_rect(s, pkt.dst_bo, pkt.dst_offset, pkt.dst_pitch,
			     pkt.cpp, pkt.dst_x, pkt.dst_y, pkt.width,
			     pkt.height, VIA_SUBMIT_BO_WRITE, &dst);
	if (ret || !s->emit)
		return ret;

	cmd = VIA_GEC_BLT | (VIA_ROP_SRCCOPY << 24);
	sx = (src & 31) / pkt.cpp;
	dx = (dst & 31) / pkt.cpp;

	/* Overlapping copies inside one buffer run against the move */
	if (s->bos[pkt.src_bo].bo == s->bos[pkt.dst_bo].bo &&
	    pkt.src_pitch == pkt.dst_pitch) {
		u64 src_row = pkt.src_offset + (u64)pkt.src_y * pkt.src_pitch;
		u64 dst_row = pkt.dst_offset + (u64)pkt.dst_y * pkt.dst_pitch;

		if (dst_row > src_row) {
			cmd |= VIA_GEC_DECY;
			sy = pkt.height - 1;
			dy = pkt.height - 1;
		} else if (dst_row == src_row && pkt.dst_x > pkt.src_x) {
			cmd |= VIA_GEC_DECX;
			sx += pkt.width - 1;
			dx += pkt.width - 1;
		}
	}

	ret = via_batch_reserve(vdev, 2 * 11 + 1);
	if (ret)
		return ret;
	via_emit_2d_begin(vdev);
	via_emit_h1(vdev, VIA_REG_GEMODE, via_gemode(pkt.cpp));
	via_emit_h1(vdev, VIA_REG_KEYCONTROL, 0);
	via_emit_h1(vdev, VIA_REG_SRCBASE, (src & ~31) >> 3);
	via_emit_h1(vdev, VIA_REG_DSTBASE, (dst & ~31) >> 3);
	via_emit_h1(vdev, VIA_REG_PITCH, VIA_PITCH_ENABLE |
		    (pkt.src_pitch >> 3) | ((pkt.dst_pitch >> 3) << 16));
	via_emit_h1(vdev, VIA_REG_SRCPOS, (sy << 16) | sx);
	via_emit_h1(vdev, VIA_REG_DSTPOS, (dy << 16) | dx);
	via_emit_h1(vdev, VIA_REG_DIMENSION,
		    ((pkt.height - 1) << 16) | (pkt.width - 1));
	via_emit_h1(vdev, VIA_REG_GECMD, cmd);
	return 0;
}

/* ================================================================
 * Packet stream
 */

static const u32 via_pkt_size[] = {
	[VIA_PKT_SURFACE] = sizeof(struct drm_via_pkt_surface) / 4,
	[VIA_PKT_CLIP] = sizeof(struct drm_via_pkt_clip) / 4,
	[VIA_PKT_TEXTURE] = sizeof(struct drm_via_pkt_texture) / 4,
	[VIA_PKT_CLEAR] = sizeof(struct drm_via_pkt_clear) / 4,
	[VIA_PKT_BLIT] = sizeof(struct drm_via_pkt_blit) / 4,
};

static int via_submit_parse(struct via_submit *s, const u32 *cmds, u32 ndw)
{
	u32 pos = 0;
	int ret;

	s->surface_valid = false;
	s->multitex = false;
	s->tex_valid[0] = false;
	s->tex_valid[1] = false;
	s->tex_dummy_done = false;

	if (s->emit) {
		ret = via_emit_submit_start(s);
		if (ret)
			return ret;
	}

	while (pos < ndw) {
		u32 hdr = cmds[pos++];
		u32 type = VIA_PKT_TYPE(hdr);
		u32 len = VIA_PKT_NDW(hdr);
		const u32 *data = &cmds[pos];

		if (len > ndw - pos)
			return VIA_REJECT(s, "packet 0x%x at %u overruns %u dwords",
					  hdr, pos - 1, ndw);
		if (type == VIA_PKT_HC) {
			if (!len || len > VIA_HC_MAX_DW)
				return VIA_REJECT(s, "command packet of %u dwords", len);
		} else if (type >= ARRAY_SIZE(via_pkt_size) || !via_pkt_size[type] ||
			   len != via_pkt_size[type]) {
			return VIA_REJECT(s, "packet 0x%x at %u", hdr, pos - 1);
		}

		switch (type) {
		case VIA_PKT_SURFACE:
			ret = via_pkt_surface(s, data);
			break;
		case VIA_PKT_CLIP:
			ret = via_pkt_clip(s, data);
			break;
		case VIA_PKT_TEXTURE:
			ret = via_pkt_texture(s, data);
			break;
		case VIA_PKT_HC:
			ret = via_verify_hc(s, data, len);
			break;
		case VIA_PKT_CLEAR:
			ret = via_pkt_clear(s, data);
			break;
		case VIA_PKT_BLIT:
			ret = via_pkt_blit(s, data);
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

static int via_engine_wait(struct via_device *vdev, struct drm_file *file_priv)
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

int via_submit_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct via_device *vdev = to_via_device(dev);
	struct drm_via_submit *args = data;
	struct drm_via_submit_bo *ubos = NULL;
	struct via_submit s = { .vdev = vdev };
	struct dma_fence *fence;
	struct drm_exec exec;
	ktime_t t0 = ktime_get(), tv;
	u64 seq_start;
	u32 *cmds = NULL;
	u32 i;
	int ret;

	if (args->flags || args->pad || !args->cmds_size ||
	    args->cmds_size % 4 || args->cmds_size > VIA_MAX_SUBMIT_SIZE ||
	    args->nr_bos > VIA_MAX_SUBMIT_BOS)
		return VIA_REJECT(&s, "flags 0x%x, %u bytes, %u bos", args->flags,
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
		    ubos[i].flags & ~(VIA_SUBMIT_BO_READ | VIA_SUBMIT_BO_WRITE)) {
			ret = VIA_REJECT(&s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s.bos[s.nr_bos].bo = to_via_bo(gem);
		s.bos[s.nr_bos].flags = ubos[i].flags;
		s.nr_bos++;
		if (to_via_bo(gem)->domain != VIA_GEM_DOMAIN_VRAM) {
			ret = VIA_REJECT(&s, "bo %u is a system memory bo", i);
			goto out_put;
		}
	}

	ret = via_engine_wait(vdev, file_priv);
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

	/* Validate the whole stream before anything reaches the engine, this
	 * also finds the buffers used only as textures
	 */
	ret = via_submit_parse(&s, cmds, args->cmds_size / 4);
	if (ret)
		goto out_unlock;

	/* Any non texture use of a buffer listed twice keeps it in VRAM */
	for (i = 0; i < s.nr_bos; i++)
		s.bos[i].bo->submit_vram_only = false;
	for (i = 0; i < s.nr_bos; i++)
		s.bos[i].bo->submit_vram_only |= s.bos[i].vram_only;
	for (i = 0; i < s.nr_bos; i++)
		s.bos[i].vram_only = s.bos[i].bo->submit_vram_only;

	tv = ktime_get();
	for (i = 0; i < s.nr_bos; i++) {
		struct via_bo *bo = s.bos[i].bo;

		if (s.bos[i].vram_only)
			via_bo_placement(bo, VIA_GEM_DOMAIN_VRAM);
		else
			via_bo_placement_texture(bo);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(dev, "submit: bo %u of %zu bytes not placed: %d\n",
				       i, bo->tbo.base.size, ret);
			goto out_unlock;
		}
	}
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), tv)),
		     &vdev->stats.validate_ns);

	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s.nr_bos; i++) {
		struct via_bo *bo = s.bos[i].bo;

		s.bos[i].agp = via_bo_in_agp(bo);
		s.bos[i].addr = s.bos[i].agp ? vdev->agp_base +
			(bo->tbo.resource->start << PAGE_SHIFT) :
			via_bo_vram_offset(bo);
	}

	seq_start = vdev->seq_emitted;
	s.emit = true;
	ret = via_submit_parse(&s, cmds, args->cmds_size / 4);
	if (!ret)
		ret = via_batch_kick(vdev);
	if (ret) {
		via_batch_discard(vdev);
		/* MMIO commands of a failed parse already reached the engine */
		if (!via_agp_dma(vdev))
			via_fence_emitted(vdev, vdev->seq_emitted + 1);
	}

	/* The engine owner continues with MMIO access afterwards */
	if (vdev->engine_owner == file_priv && !via_wait_idle_locked(vdev))
		via_ring_stop(vdev);

	/* Batches emitted before a failure still reference the buffers */
	if (vdev->seq_emitted != seq_start) {
		fence = via_fence_create(vdev, vdev->seq_emitted);
		if (!fence) {
			via_wait_idle_locked(vdev);
		} else {
			/* One fence per object: a listed duplicate has only
			 * one reserved slot, its uses are combined
			 */
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags = 0;
			for (i = 0; i < s.nr_bos; i++)
				s.bos[i].bo->submit_flags |= s.bos[i].flags;
			for (i = 0; i < s.nr_bos; i++) {
				struct via_bo *bo = s.bos[i].bo;

				if (!bo->submit_flags)
					continue;
				dma_resv_add_fence(bo->tbo.base.resv, fence,
						   (bo->submit_flags & VIA_SUBMIT_BO_WRITE) ?
						   DMA_RESV_USAGE_WRITE :
						   DMA_RESV_USAGE_READ);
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
	kvfree(s.bos);
	kvfree(ubos);
	kvfree(cmds);
	return ret;
}

/* ================================================================
 * Engine ownership of the display driver
 */

int via_engine_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv)
{
	struct via_device *vdev = to_via_device(dev);
	struct drm_via_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	switch (args->op) {
	case VIA_ENGINE_ACQUIRE:
		mutex_lock(&vdev->submit_lock);
		if (vdev->engine_owner && vdev->engine_owner != file_priv) {
			ret = -EBUSY;
		} else if (vdev->engine_owner != file_priv) {
			ret = via_wait_idle_locked(vdev);
			via_ring_stop(vdev);
			if (!ret) {
				vdev->engine_owner = file_priv;
				vdev->engine_since = ktime_get();
				atomic64_inc(&vdev->stats.engine_acquires);
			}
		}
		mutex_unlock(&vdev->submit_lock);
		return ret;
	case VIA_ENGINE_RELEASE:
		if (vdev->engine_owner != file_priv)
			return -EINVAL;
		via_engine_release(vdev, file_priv);
		return 0;
	default:
		return -EINVAL;
	}
}

void via_engine_release(struct via_device *vdev, struct drm_file *file_priv)
{
	mutex_lock(&vdev->submit_lock);
	if (vdev->engine_owner == file_priv) {
		vdev->engine_owner = NULL;
		atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), vdev->engine_since)),
			     &vdev->stats.engine_held_ns);
	}
	mutex_unlock(&vdev->submit_lock);
	wake_up_all(&vdev->engine_queue);
}
