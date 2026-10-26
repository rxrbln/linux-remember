/* SPDX-License-Identifier: MIT */
/*
 * glint_drm.h -- Public header for the 3Dlabs GLINT Gamma, Permedia 2 and
 * Permedia 3 DRM driver
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the next
 * paragraph) shall be included in all copies or substantial portions of the
 * Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 */

#ifndef __GLINT_DRM_H__
#define __GLINT_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

/*
 * Render-only GEM/TTM interface for the GLINT Gamma geometry processor with
 * one or two GLINT MX rasterizers (3Dlabs Oxygen GMX 2000 and similar
 * boards), the configuration the removed DRI1 gamma driver supported.
 *
 * Memory: the rasterizers have a frame buffer (FB, color buffers, CPU
 * visible through the PCI aperture) and a local buffer (LB, depth, stencil
 * and texture maps, not CPU visible).  With two rasterizers the scanlines
 * are interleaved between them; the FB aperture then shows each scanline
 * at a stride of GLINT_PARAM_FB_STRIDE bytes, while the engine addresses
 * GLINT_PARAM_FB_PITCH bytes per scanline.  All render targets share that
 * layout and LB buffers hold half of the scanlines of a surface.
 *
 * The same interface drives the TI TVP4020 / 3Dlabs Permedia 2
 * (GLINT_PARAM_CHIP GLINT_CHIP_PERMEDIA2), with the differences described
 * in the "Permedia 2" sections below, and the 3Dlabs GLINT R3 / Permedia 3
 * (GLINT_CHIP_PERMEDIA3) as described in the "Permedia 3" sections.
 */

#define DRM_GLINT_GETPARAM	0x00
#define DRM_GLINT_GEM_CREATE	0x01
#define DRM_GLINT_GEM_MMAP	0x02
#define DRM_GLINT_GEM_WAIT	0x03
#define DRM_GLINT_SUBMIT	0x04
#define DRM_GLINT_FB_RESERVE	0x05
#define DRM_GLINT_ENGINE	0x06
#define DRM_GLINT_FLIP		0x07

#define DRM_IOCTL_GLINT_GETPARAM   DRM_IOWR(DRM_COMMAND_BASE + DRM_GLINT_GETPARAM, struct drm_glint_getparam)
#define DRM_IOCTL_GLINT_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_GLINT_GEM_CREATE, struct drm_glint_gem_create)
#define DRM_IOCTL_GLINT_GEM_MMAP   DRM_IOWR(DRM_COMMAND_BASE + DRM_GLINT_GEM_MMAP, struct drm_glint_gem_mmap)
#define DRM_IOCTL_GLINT_GEM_WAIT   DRM_IOW(DRM_COMMAND_BASE + DRM_GLINT_GEM_WAIT, struct drm_glint_gem_wait)
#define DRM_IOCTL_GLINT_SUBMIT	   DRM_IOW(DRM_COMMAND_BASE + DRM_GLINT_SUBMIT, struct drm_glint_submit)
#define DRM_IOCTL_GLINT_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_GLINT_FB_RESERVE, struct drm_glint_fb_reserve)
#define DRM_IOCTL_GLINT_ENGINE	   DRM_IOW(DRM_COMMAND_BASE + DRM_GLINT_ENGINE, struct drm_glint_engine)
#define DRM_IOCTL_GLINT_FLIP	   DRM_IOW(DRM_COMMAND_BASE + DRM_GLINT_FLIP, struct drm_glint_flip)

#define GLINT_CHIP_GAMMA_MX	1
#define GLINT_CHIP_PERMEDIA2	2	/* TI TVP4020, 3Dlabs Permedia 2 and 2v */
#define GLINT_CHIP_PERMEDIA3	3	/* 3Dlabs GLINT R3 / Permedia 3 */

#define GLINT_PARAM_CHIP	1	/* GLINT_CHIP_* */
#define GLINT_PARAM_RASTERIZERS	2	/* number of MX rasterizers, 1 or 2 */
#define GLINT_PARAM_FB_SIZE	3	/* bytes of the FB aperture for buffers */
#define GLINT_PARAM_LB_SIZE	4	/* bytes of LB per rasterizer, 0 if unknown */
#define GLINT_PARAM_FB_STRIDE	5	/* two rasterizers: aperture bytes per scanline */
#define GLINT_PARAM_FB_PITCH	6	/* two rasterizers: engine bytes per scanline */
#define GLINT_PARAM_MAX_CMD	7	/* max data dwords of one GLINT command */
#define GLINT_PARAM_AGP		8	/* command DMA uses AGP */
#define GLINT_PARAM_VRAM_SIZE	9	/* Permedia 2: bytes of unified memory, Gamma: FB_SIZE */
#define GLINT_PARAM_DEVICE_ID	10	/* PCI vendor << 16 | device of the chip */
#define GLINT_PARAM_FB_AVAIL	11	/* FB_SIZE minus the scanout reservation */
#define GLINT_PARAM_PM2_SUBPATCH 12	/* 1: TextureMapFormat subpatch mode accepted */
#define GLINT_PARAM_FLIP	13	/* 1: DRM_IOCTL_GLINT_FLIP available */

/* The FB_STRIDE and FB_PITCH values are 0 with one rasterizer or until the
 * display driver programmed the interleaved aperture.
 */

struct drm_glint_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define GLINT_GEM_DOMAIN_FB	0x0	/* color buffers, evicted to system memory */
#define GLINT_GEM_DOMAIN_LB	0x1	/* depth/stencil and textures, see below */
#define GLINT_GEM_DOMAIN_VRAM	GLINT_GEM_DOMAIN_FB	/* Permedia 2 */

/*
 * LB buffers are placed at creation and stay resident, creation fails with
 * -ENOSPC when the local buffer is exhausted.  They cannot be mapped, their
 * content is written by the engine only (TEXUPLOAD packets, rendering).
 * Sizes and offsets in LB buffers are in bytes, one LB pixel or texel
 * accounts for GLINT_LB_PIXEL_BYTES bytes.
 *
 * FB buffers on boards with two rasterizers are aligned to two scanlines of
 * the aperture.
 */
#define GLINT_LB_PIXEL_BYTES	8

/*
 * Permedia 2 memory: one unified video memory (2 to 8 MiB, the
 * GLINT_PARAM_VRAM_SIZE) holds the screen, color, depth/stencil and texture
 * buffers.  All buffers are GLINT_GEM_DOMAIN_VRAM, CPU visible through the
 * first linear aperture without byte swapping (pixels little-endian) and
 * evicted to system memory when space runs out; GLINT_GEM_DOMAIN_LB is
 * rejected.  The depth/stencil buffer ("local buffer") holds 16 bits per
 * pixel: 16 bit depth, or 15 bit depth with the stencil bit in bit 15.
 */
#define GLINT_PM2_LB_PIXEL_BYTES	2

struct drm_glint_gem_create {
	__u64 size;
	__u32 flags;		/* GLINT_GEM_DOMAIN_* */
	__u32 handle;		/* out */
};

struct drm_glint_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2), FB buffers only */
};

#define GLINT_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define GLINT_GEM_WAIT_READ	0x2	/* CPU only reads, wait for GPU writes */

struct drm_glint_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Byte order.
 *
 * Packets and command data are host endian 32-bit words, the kernel
 * converts them for the little-endian DMA engine.  The FB aperture is used
 * without byte swapping, pixels are stored little-endian.
 */

/*
 * Command submission.
 *
 * The command stream is a sequence of packets, each starting with a header
 * dword built by GLINT_PKT().  The kernel validates every packet and copies
 * the resulting GLINT commands into its DMA buffers.  Hardware state is not
 * preserved between submissions: each submission starts with the engine in
 * a reset state without render target, and with the BLIT packet the engine
 * state is reset again.
 */
#define GLINT_PKT(type, ndw)	((type) | ((ndw) << 16))
#define GLINT_PKT_TYPE(hdr)	((hdr) & 0xffff)
#define GLINT_PKT_NDW(hdr)	((hdr) >> 16)

#define GLINT_PKT_REGS		0x1	/* GLINT commands, ndw dwords */
#define GLINT_PKT_TARGET	0x2	/* struct drm_glint_pkt_target */
#define GLINT_PKT_TEXTURE	0x3	/* struct drm_glint_pkt_texture */
#define GLINT_PKT_TEXUPLOAD	0x4	/* struct drm_glint_pkt_texupload + texels */
#define GLINT_PKT_BLIT		0x5	/* struct drm_glint_pkt_blit */
#define GLINT_PKT_PM2_TEXTURE	0x6	/* struct drm_glint_pkt_pm2_texture */
#define GLINT_PKT_PM3_TARGET	0x7	/* struct drm_glint_pkt_pm3_target */
#define GLINT_PKT_PM3_TEXTURE	0x8	/* struct drm_glint_pkt_pm3_texture */

#define GLINT_NO_BO		0xffffffff

/*
 * REGS packets carry GLINT DMA commands: a command dword selecting tags
 * (register numbers) followed by the data dwords.  In hold mode all data
 * goes to one tag, in increment mode to consecutive tags and in indexed mode
 * to the tags of one group of 16 selected by a mask.  At most
 * GLINT_PARAM_MAX_CMD data dwords may follow one command dword.
 */
#define GLINT_CMD_HOLD(tag, n)		((tag) | (((n) - 1) << 16))
#define GLINT_CMD_INCREMENT(tag, n)	((tag) | (1 << 14) | (((n) - 1) << 16))
#define GLINT_CMD_INDEXED(tag, mask)	((tag) | (2 << 14) | ((mask) << 16))

#define GLINT_CMD_TAG(cmd)	((cmd) & 0x7ff)
#define GLINT_CMD_MODE(cmd)	(((cmd) >> 14) & 0x3)
#define GLINT_CMD_COUNT(cmd)	((cmd) >> 16)

/*
 * GLINT Gamma REGS packets: the rasterizer, scissor, stipple, texture
 * address and filter, color, fog, alpha, blend, dither, logic op, depth,
 * stencil and pattern units of the MX and the geometry, lighting and
 * material units of the Gamma.
 *
 * Owned by the kernel and rejected: ScanLineOwnership, PixelSize,
 * ScreenSize, WindowOrigin, TextureReadMode (TEXTURE packet),
 * TexelLUTAddress/Transfer, TxBaseAddr*, LBSourceOffset, LBWindowBase,
 * TextureData, TextureDownloadOffset (TEXUPLOAD packet), LBWindowOffset,
 * FBSourceOffset, FBPixelOffset, FBWindowBase, FilterMode, StatisticMode,
 * the picking and Sync tags, SuspendUntilFrameBlank, ContextDump/Restore/
 * Data, the feedback tags, EpilogueTag/Data, BroadcastMask, the DMA tags,
 * DMAFeedback, WindowAnd/Or and LBReadModeAnd/Or.
 *
 * Accepted with kernel controlled bits:
 *   RasterizerMode  the MultiGLINT bit follows the board
 *   ScissorMode     the screen scissor is always enabled
 *   FBReadMode      partial products, window origin (top left), scanline
 *                   interleave and source address mode are set by the
 *                   kernel, only the source/destination read enables and
 *                   the data type pass
 *   LBReadMode      as FBReadMode, the read enables and data type pass only
 *                   with a depth buffer
 *   FBWriteMode     only the enable bit, and only with a render target
 *   LBWriteMode     only the enable bit, and only with a depth buffer
 */

/*
 * Permedia 2 REGS packets: the tags of the rasterizer, scissor, stipple,
 * texture address, texture read (TextureDataFormat, Texel0, TexelLUTMode,
 * TexelLUTIndex/Data, TexelLUT0-15), YUV, color DDA, texture color, fog,
 * blend, dither, logic op, depth, stencil and Delta units.
 *
 * Owned by the kernel and rejected: PackedDataLimits, ScreenSize,
 * WindowOrigin, TexelLUTAddress/Transfer,
 * TextureBaseAddress, TextureMapFormat, TextureReadMode (PM2_TEXTURE
 * packet), TextureID, TexelLUTID, LBSourceOffset, LBWindowBase, LBStencil,
 * LBDepth, TextureData, TextureDownloadOffset (TEXUPLOAD packet),
 * FBSourceOffset, FBPixelOffset, FBColor, FBWindowBase, FBReadPixel,
 * FBSourceBase, FBSourceDelta, Config, FilterMode, StatisticMode, the
 * picking tags, Sync and SuspendUntilFrameBlank.
 *
 * Accepted with kernel controlled bits:
 *   Render, DrawTriangle, DrawLine01, DrawLine10
 *                   SyncOnBitMask and SyncOnHostData are cleared
 *   ScissorMode     the screen scissor is always enabled
 *   FBReadMode      only ReadSource, ReadDestination and the data type pass,
 *                   partial products and top left origin are set by the
 *                   kernel; patched and packed addressing are not available
 *   LBReadMode      as FBReadMode, the read enables and the data type pass
 *                   only with a depth buffer
 *   FBWriteMode     only the enable bit, and only with a render target
 *   LBWriteMode     only the enable bit, and only with a depth buffer
 *   Window          without depth buffer ForceLBUpdate is cleared and
 *                   DisableLBUpdate set
 */

/*
 * Permedia 3 REGS packets: the tags of the rasterizer, scissor, stipple,
 * texture coordinate, chroma key, LUT data, texture application and
 * composite, fog, color DDA, alpha test, antialias, dither, write mask,
 * logic op, router, alpha blend (AlphaBlendColorMode/AlphaMode, source and
 * destination colors), stencil, depth, GID, chroma test and Delta units,
 * FBData/FBSourceData, block and foreground/background colors.
 *
 * Owned by the kernel and rejected: PixelSize, ScreenSize, WindowOrigin,
 * all buffer address, offset and width registers of the FB write, FB
 * source/destination read and LB write, source/destination read units,
 * SizeOfFramebuffer, LBSourceReadMode, the texture addressing registers
 * (TextureBaseAddr*, TextureMapWidth*, TextureMapSize, TextureReadMode*
 * set by the PM3_TEXTURE packet, LUTMode, LUTAddress/Transfer,
 * SetLogicalTexturePage), TextureData,
 * TextureDownloadOffset, the Fill* and 2D unit tags (Config2D, Render2D,
 * RectanglePosition, ...), all And/Or bit modify registers, FilterMode,
 * StatisticMode, Sync, the context and picking tags and BroadcastMask.
 *
 * Accepted with kernel controlled bits:
 *   Render, DrawTriangle, DrawLine01, DrawLine10
 *                   SyncOnBitMask and SyncOnHostData are cleared
 *   ScissorMode     the screen scissor is always enabled
 *   FBWriteMode     WriteEnable, Replicate and OpaqueSpan pass with a render
 *                   target, buffer 0 enabled, linear top left layout
 *   FBDestReadMode  ReadEnable, Enable0, UseReadEnabled and AlphaFiltering
 *                   pass with a render target
 *   FBSourceReadMode ReadEnable and Blocking pass with a render target, the
 *                   source is the color buffer itself
 *   LBWriteMode     the enable and the byte enable bits 24-27 (all needed
 *                   for writes), with a depth buffer; width and Packed16
 *                   follow the render target
 *   LBDestReadMode  the enable and UserReadEnables bits, with a depth
 *                   buffer; width and Packed16 follow the render target
 *   TextureCoordMode the unit 0 log2 width and height (bits 9-16) follow
 *                   the bound texture of unit 0
 *   TextureIndexMode0/1 log2 width and height (bits 1-8) follow the bound
 *                   texture of the unit, border and 3D bits are cleared
 */

/*
 * Render target.  Color (FB) and depth (LB) buffer share the pitch, which
 * must be a width supported by the partial products (a multiple of 32 up
 * to 4096, not all of them) and with two rasterizers equal to
 * GLINT_PARAM_FB_PITCH / cpp.  Coordinates have the origin at the top left
 * corner of the buffer; the screen scissor is set to width x height.
 *
 * With one rasterizer the color buffer holds height rows of pitch * cpp
 * bytes.  With two, the color buffer offset is a multiple of two aperture
 * scanlines and the buffer holds the height rounded up to even rows of
 * GLINT_PARAM_FB_STRIDE bytes; the depth buffer holds half the rows,
 * rounded up.  Depth rows are pitch * GLINT_LB_PIXEL_BYTES bytes.
 */
struct drm_glint_pkt_target {
	__u32 color_bo;		/* FB buffer */
	__u32 color_offset;	/* bytes */
	__u32 depth_bo;		/* LB buffer or GLINT_NO_BO */
	__u32 depth_offset;	/* bytes, multiple of GLINT_LB_PIXEL_BYTES */
	__u32 pitch;		/* pixels */
	__u32 width;
	__u32 height;
	__u32 cpp;		/* 2 or 4 */
};

/*
 * Permedia 2 render target: both buffers are VRAM buffers, the pitch is
 * one of the widths of the partial products (Appendix C of the TVP4020
 * manual: 32, 64, 96, 128, 160, 192, 224, 256, 288, 320, 384, 416, 448,
 * 512, 544, 576, 640, 768, 800, 832, 896, 1024, 1056, 1088, 1152, 1280,
 * 1536, 1568, 1600, 1664, 1792, 2048) and width and height are at most
 * 2047 (the screen scissor size).  The color buffer holds height rows of
 * pitch * cpp bytes from color_offset (a multiple of cpp), the depth buffer
 * height rows of pitch * GLINT_PM2_LB_PIXEL_BYTES bytes from depth_offset
 * (a multiple of GLINT_PM2_LB_PIXEL_BYTES).  The origin is the top left
 * corner; FBWindowBase and LBWindowBase (in pixels of the buffer, 16 bit
 * pixels for the depth buffer), FBReadPixel and the screen scissor are set
 * by the kernel.
 */

/*
 * Permedia 3 render target (GLINT_PKT_PM3_TARGET): VRAM buffers, pitch,
 * width and height up to 4095 pixels, color cpp 2 or 4, depth_cpp 2 (16 bit
 * local buffer pixels, Packed16) or 4.  The color buffer holds height rows
 * of pitch * cpp bytes from color_offset, the depth buffer height rows of
 * pitch * depth_cpp bytes from depth_offset; both buffer addresses must be
 * multiples of GLINT_PM3_ADDR_ALIGN.  The origin is the top left corner;
 * the buffer addresses, widths, PixelSize and the screen scissor are set by
 * the kernel.  The color buffer is also the FB source read buffer.
 */
#define GLINT_PM3_ADDR_ALIGN	16

/*
 * Permedia 3 texture of one unit (GLINT_PKT_PM3_TEXTURE).  read_mode is
 * TextureReadMode0/1: enable (bit 0), log2 width (bits 1-4) and height
 * (5-8) up to 11, texel size (9-10: 0 8 bit, 1 16 bit, 2 32 bit), bit 12,
 * the base (13-16) and maximum (17-20) level slot, the texture type
 * (23-24) 0 or with 16 bit texels 2 (UYVY 4:2:2 pairs) or 3 (YUYV),
 * unpacked to B = Y, G = Cb, R = Cr (YUVMode converts them to RGB);
 * 3D, logical (page table) addressing (bit 21), the LUT type 1 and the
 * other bits are rejected.  Level slot i (base <= i <= max)
 * holds level i - base of max(width >> l, 2) x max(height >> l, 2) texels
 * (the hardware reads at least 2x2 texels of a level) at offset[i] (a multiple of the texel size) of the buffer, map_width[i]
 * is TextureMapWidth: the width in texels (bits 0-11, at least the level
 * width) and the layout (bits 13-14: 0 linear rows, 2 32x32 texel patches
 * of 2x2 texel subpatches, texel (x, y) at (y & ~31) * W + (y & 0x1e) * 32
 * + (y & 1) * 2 + (x & ~31) * 32 + (x & 0x1e) * 2 + (x & 1) for map width
 * W, bounded as whole patches; 3 2x2 texel patches; the patch layouts
 * take the map width down to a multiple of 8 texels for 8 bit texels, of
 * 4 texels otherwise).
 * The level slots of the two units must not overlap.  bo GLINT_NO_BO with
 * read_mode 0 disables the unit.
 *
 * GLINT_PM3_TEXTURE_3D (unit 0): a 3D texture of one level, 1 << depth
 * slices (GLINT_PM3_TEXTURE_DEPTH) of width x height texels in linear
 * rows (map width = width) one after the other; the buffer holds one
 * more slice, read after the last one when the R wrap (the S wrap of
 * TextureIndexMode1: 1 repeat, 2 mirror, 3 clamp to edge) is 0.  Both
 * read units read it (TextureReadMode bit 11 is accepted, unit 1 shares
 * unit 0, the two neighbouring slices of linear filtering), and
 * TextureIndexMode1 gets log2 depth as its width.
 *
 * GLINT_PM3_TEXTURE_SHARE (unit 1, bo GLINT_NO_BO, read_mode 0): unit 1
 * reads the texture of unit 0 (TextureReadMode1 = TextureReadMode0, as
 * the Windows driver sets up mipmapped textures: the read units serve
 * alternate levels); it follows later unit 0 textures until unit 1 is
 * bound again.
 */
#define GLINT_PM3_TEXTURE_SLOTS	16
#define GLINT_PM3_TEXTURE_SHARE	0x1
#define GLINT_PM3_TEXTURE_3D	0x2
#define GLINT_PM3_TEXTURE_DEPTH(log2)	((log2) << 8)	/* 3D: log2 depth, 0-11 */

struct drm_glint_pkt_pm3_texture {
	__u32 unit;		/* 0 or 1 */
	__u32 bo;		/* VRAM buffer or GLINT_NO_BO */
	__u32 read_mode;	/* TextureReadMode */
	__u32 flags;		/* GLINT_PM3_TEXTURE_* */
	__u32 offset[GLINT_PM3_TEXTURE_SLOTS];		/* bytes */
	__u32 map_width[GLINT_PM3_TEXTURE_SLOTS];	/* TextureMapWidth */
};

struct drm_glint_pkt_pm3_target {
	__u32 color_bo;		/* VRAM buffer */
	__u32 color_offset;	/* bytes */
	__u32 depth_bo;		/* VRAM buffer or GLINT_NO_BO */
	__u32 depth_offset;	/* bytes */
	__u32 pitch;		/* pixels */
	__u32 width;
	__u32 height;
	__u32 cpp;		/* 2 or 4 */
	__u32 depth_cpp;	/* 2 or 4 */
	__u32 pad;
};

/*
 * Texture map.  The width and height (log2) fields of read_mode bound the
 * levels; level i holds max(width >> i, 1) * max(height >> i, 1) texels
 * (plus the border with TRM_Border) at offset[i].  Unused levels repeat the
 * last one.  bo GLINT_NO_BO disables texture reads.  The FB source address
 * bits of read_mode are cleared.
 */
#define GLINT_TEX_MAXLEVELS	12

struct drm_glint_pkt_texture {
	__u32 bo;		/* LB buffer or GLINT_NO_BO */
	__u32 read_mode;	/* TextureReadMode */
	__u32 num_levels;	/* 1 .. GLINT_TEX_MAXLEVELS */
	__u32 pad;
	__u32 offset[GLINT_TEX_MAXLEVELS];	/* bytes, multiple of GLINT_LB_PIXEL_BYTES */
};

/*
 * Permedia 2 texture map, one level (the chip has no mipmapping): the texel
 * at (s, t) is at texel (offset / texel size) + t * pitch + s of the buffer.
 * read_mode is TextureReadMode (enable, wrap modes, log2 width and height
 * up to 11, bilinear filter, packed data); map_format is TextureMapFormat
 * with only the texel size field (bits 19-21: 0 8 bit, 1 16 bit, 2 32 bit,
 * 3 4 bit, 4 24 bit) and the subpatch bit 17 (16 and 32 bit texels,
 * GLINT_PARAM_PM2_SUBPATCH), the partial products follow from pitch (one of
 * the render target widths, in texels).  The map must lie in the buffer:
 * ((1 << log2 height) - 1) * pitch + (1 << log2 width) texels from offset,
 * which must be a multiple of the texel size (a byte for 4 bit texels).
 * Subpatched maps consist of 32x32 texel patches stored row by row, patch
 * (px, py) at texel (py * 32 * pitch + px * 1024), the texels of a patch in
 * Morton order (s in the even, t in the odd bits of the index); the map
 * covers ((rows - 1) * 32 * pitch + columns * 1024) texels for its patch
 * rows and columns.
 * bo GLINT_NO_BO disables texture reads.  TextureBaseAddress is set by the
 * kernel, texels are never fetched from system memory.
 */
struct drm_glint_pkt_pm2_texture {
	__u32 bo;		/* VRAM buffer or GLINT_NO_BO */
	__u32 offset;		/* bytes */
	__u32 read_mode;	/* TextureReadMode */
	__u32 map_format;	/* TextureMapFormat texel size, subpatch */
	__u32 pitch;		/* texels */
	__u32 pad;
};

/*
 * Texel download into an LB buffer, one texel per data dword following the
 * structure (ndw - 4 of them), written to consecutive LB pixels from offset.
 * The texture cache is not invalidated.
 *
 * Permedia 2: into a VRAM buffer, the data dwords are written unchanged to
 * consecutive 32 bit words of video memory from offset (a multiple of 4)
 * through TextureDownloadOffset/TextureData, followed by a
 * WaitForCompletion; texels are packed into the dwords with the first texel
 * in the least significant bits.
 *
 * Permedia 3: likewise into a VRAM buffer (offset a multiple of 4), written
 * by the 2D unit as host data (SyncOnHostData, FBSourceData) after earlier
 * reads finished; the engine state is reset afterwards as after a BLIT.
 */
struct drm_glint_pkt_texupload {
	__u32 bo;		/* LB buffer */
	__u32 offset;		/* bytes, multiple of GLINT_LB_PIXEL_BYTES */
	__u32 pad[2];
};

/*
 * Copy between FB buffers of the same pitch (pixels, rules as for the render
 * target) and format; source and destination may overlap.  With two
 * rasterizers src_y and dst_y must have the same parity.
 *
 * Permedia 2: between VRAM buffers, dst_x + width and dst_y + height at
 * most 2047.
 *
 * Permedia 3: between VRAM buffers (offsets multiples of
 * GLINT_PM3_ADDR_ALIGN), pitch up to 4095, src_y/dst_y + height at most
 * 4095.
 */
struct drm_glint_pkt_blit {
	__u32 src_bo;
	__u32 src_offset;	/* bytes */
	__u32 dst_bo;
	__u32 dst_offset;	/* bytes */
	__u32 pitch;		/* pixels */
	__u32 cpp;		/* 2 or 4 */
	__u32 src_x, src_y;
	__u32 dst_x, dst_y;
	__u32 width, height;
};

#define GLINT_SUBMIT_BO_READ	0x1
#define GLINT_SUBMIT_BO_WRITE	0x2

struct drm_glint_submit_bo {
	__u32 handle;
	__u32 flags;		/* GLINT_SUBMIT_BO_* */
};

struct drm_glint_submit {
	__u64 bos;		/* struct drm_glint_submit_bo array */
	__u64 cmds;		/* packet stream */
	__u32 nr_bos;
	__u32 cmds_size;	/* bytes */
	__u32 flags;		/* must be zero */
	__u32 pad;
};

/* DRM master only: pin the scanout area at the start of the FB for the
 * display driver, replacing the reservation made at load.  Released by a
 * request with size 0 or when the file is closed.  On the Permedia 2 the
 * area is at the start of the unified video memory.
 */
struct drm_glint_fb_reserve {
	__u64 size;
	__u32 handle;		/* out */
	__u32 pad;
};

/* DRM master only: exclusive MMIO engine access for the display driver,
 * command submission is stalled until released or the file is closed.
 */
#define GLINT_ENGINE_ACQUIRE	1
#define GLINT_ENGINE_RELEASE	2

struct drm_glint_engine {
	__u32 op;
	__u32 pad;
};

/* DRM master only, Permedia 2 and 3: display the frame at offset in the
 * buffer object from the next vertical blank on, queued behind all
 * submitted commands (SuspendUntilFrameBlank, PRM p.35, p.244); later frame
 * buffer accesses wait for that blank.  The offset is a multiple of 8
 * bytes, 16 on the Permedia 3.  The buffer stays pinned in video memory
 * while it may be displayed.  The caller must not hold the engine.
 */
struct drm_glint_flip {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* bytes, multiple of 8 (16 on the Permedia 3) */
};

#if defined(__cplusplus)
}
#endif

#endif
