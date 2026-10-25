/* SPDX-License-Identifier: MIT */
/* savage_drm.h -- Public header for the savage driver
 *
 * Copyright 2004  Felix Kuehling
 * Copyright 2026 René Rebe <rene@exactco.de>
 * All Rights Reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sub license,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the
 * next paragraph) shall be included in all copies or substantial portions
 * of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 * NON-INFRINGEMENT. IN NO EVENT SHALL FELIX KUEHLING BE LIABLE FOR
 * ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF
 * CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION
 * WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * GEM/TTM based DRI2 interface (driver version 3.x):
 *    René Rebe <rene@exactco.de>
 */

#ifndef __SAVAGE_DRM_H__
#define __SAVAGE_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_SAVAGE_GETPARAM	0x00
#define DRM_SAVAGE_GEM_CREATE	0x01
#define DRM_SAVAGE_GEM_MMAP	0x02
#define DRM_SAVAGE_GEM_WAIT	0x03
#define DRM_SAVAGE_SUBMIT	0x04
#define DRM_SAVAGE_FB_RESERVE	0x05
#define DRM_SAVAGE_ENGINE	0x06

#define DRM_IOCTL_SAVAGE_GETPARAM   DRM_IOWR(DRM_COMMAND_BASE + DRM_SAVAGE_GETPARAM, struct drm_savage_getparam)
#define DRM_IOCTL_SAVAGE_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_SAVAGE_GEM_CREATE, struct drm_savage_gem_create)
#define DRM_IOCTL_SAVAGE_GEM_MMAP   DRM_IOWR(DRM_COMMAND_BASE + DRM_SAVAGE_GEM_MMAP, struct drm_savage_gem_mmap)
#define DRM_IOCTL_SAVAGE_GEM_WAIT   DRM_IOW(DRM_COMMAND_BASE + DRM_SAVAGE_GEM_WAIT, struct drm_savage_gem_wait)
#define DRM_IOCTL_SAVAGE_SUBMIT     DRM_IOW(DRM_COMMAND_BASE + DRM_SAVAGE_SUBMIT, struct drm_savage_submit)
#define DRM_IOCTL_SAVAGE_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_SAVAGE_FB_RESERVE, struct drm_savage_fb_reserve)
#define DRM_IOCTL_SAVAGE_ENGINE     DRM_IOW(DRM_COMMAND_BASE + DRM_SAVAGE_ENGINE, struct drm_savage_engine)

/* Chip families, as numbered by the X driver */
#define SAVAGE_FAMILY_SAVAGE3D		1
#define SAVAGE_FAMILY_SAVAGE_MX		2	/* Savage/MX, Savage/IX */
#define SAVAGE_FAMILY_SAVAGE4		3
#define SAVAGE_FAMILY_PROSAVAGE		4
#define SAVAGE_FAMILY_TWISTER		5
#define SAVAGE_FAMILY_PROSAVAGEDDR	6
#define SAVAGE_FAMILY_SUPERSAVAGE	7

/* Savage3D and Savage/MX/IX: one texture unit, 8 dword vertices */
#define SAVAGE_FAMILY_IS_S3D(f)		((f) <= SAVAGE_FAMILY_SAVAGE_MX)

#define SAVAGE_PARAM_CHIP_ID		1	/* PCI device id */
#define SAVAGE_PARAM_FAMILY		2	/* SAVAGE_FAMILY_* */
#define SAVAGE_PARAM_VRAM_SIZE		3	/* bytes of video memory for buffer objects */
#define SAVAGE_PARAM_AGP_SIZE		4	/* bytes of AGP memory for textures, 0 without */
#define SAVAGE_PARAM_APERTURE_SWAP	5	/* aperture byte swap unit: 0, 2 or 4 bytes */
#define SAVAGE_PARAM_CMD_DMA		6	/* 1 with command DMA, 0 with BCI writes */
#define SAVAGE_PARAM_PRIM_MAX		7	/* max dwords of one packet */
#define SAVAGE_PARAM_VERTEX_DMA		8	/* 1 with SAVAGE_PKT_VTX_IDX support */
#define SAVAGE_PARAM_PAGE_FLIP		9	/* 1 with SAVAGE_PKT_FLIP support */
#define SAVAGE_PARAM_PRIM_RUNS		10	/* 1 with SAVAGE_PKT_PRIM_RUNS support */
#define SAVAGE_PARAM_VRAM_AVAIL		11	/* VRAM_SIZE minus the scanout reservation */

struct drm_savage_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define SAVAGE_GEM_DOMAIN_VRAM		0x0	/* GPU usable, evicted to system memory */
#define SAVAGE_GEM_DOMAIN_SYSTEM	0x1	/* CPU only staging memory */
#define SAVAGE_GEM_DOMAIN_VERTEX	0x2	/* bus master vertex buffer, see VTX_IDX */

/* Vertex buffers are contiguous DMA memory, write-combined CPU mappings */
#define SAVAGE_VERTEX_BO_MAX		(512 * 1024)

struct drm_savage_gem_create {
	__u64 size;
	__u32 flags;		/* SAVAGE_GEM_DOMAIN_* */
	__u32 handle;		/* out */
};

struct drm_savage_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define SAVAGE_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define SAVAGE_GEM_WAIT_READ	0x2	/* CPU only reads, wait for GPU writes */

struct drm_savage_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Byte order.
 *
 * Packets are host endian 32-bit words (index arrays host endian 16-bit
 * words), the kernel converts them for the engine.  Video and AGP memory
 * hold little-endian data; CPU mappings go through the linear aperture,
 * SAVAGE_PARAM_APERTURE_SWAP reports its byte swapping (currently always
 * 0, no swapping is configured).
 */

/*
 * Surfaces.
 *
 * 3D render targets (color and depth) are tiled: 2048 byte tiles of 16
 * rows of 128 bytes (64x16 pixels at 2 bytes, 32x16 pixels at 4 bytes
 * per pixel), stored row of tiles by row of tiles.  A tiled surface starts
 * 2048 byte aligned and its pitch is a multiple of 128 bytes (the width in
 * tiles times 128); it occupies ALIGN(height, 16) * pitch bytes.  The 3D
 * engine addresses the first 32 MiB of video memory, which is all the
 * kernel hands out (SAVAGE_PARAM_VRAM_SIZE).
 *
 * The 2D engine (FILL, BLIT) converts between tiled and linear surfaces,
 * which is the way to get CPU access to the contents of a tiled surface.
 * Linear surfaces start 16 byte aligned with a pitch of a multiple of 32
 * bytes.  2D coordinates are below 4096.
 *
 * Textures use the tiled texture layout of the Savage DRI driver; the
 * kernel checks that the mip map chain described by the texture registers
 * fits SAVAGE_TEX_LEVEL_BOUND() bytes per level, see below.
 */
#define SAVAGE_TILE_SIZE		2048
#define SAVAGE_TILE_ROWS		16
#define SAVAGE_TILE_PITCH		128

/*
 * Command submission.
 *
 * The command stream is a sequence of packets, each starting with a header
 * dword built by SAVAGE_PKT().  The kernel translates them into BCI
 * commands, resolves buffer object references (indices into the bo list)
 * into engine addresses and validates every access against the buffer
 * bounds.  Hardware state is not preserved between submissions: each
 * submission starts with texturing disabled and default state, a TARGET
 * packet must precede any primitive.
 */
#define SAVAGE_PKT(type, ndw)		((type) | ((ndw) << 16))
#define SAVAGE_PKT_TYPE(hdr)		((hdr) & 0xffff)
#define SAVAGE_PKT_NDW(hdr)		((hdr) >> 16)

#define SAVAGE_PKT_STATE	0x1	/* first register, values */
#define SAVAGE_PKT_TARGET	0x2	/* struct drm_savage_pkt_target */
#define SAVAGE_PKT_CLIP		0x3	/* struct drm_savage_pkt_clip */
#define SAVAGE_PKT_TEXTURE	0x4	/* struct drm_savage_pkt_texture */
#define SAVAGE_PKT_PRIM		0x5	/* prim, count, vertices */
#define SAVAGE_PKT_PRIM_IDX	0x6	/* prim, vertex count, index count, vertices, indices */
#define SAVAGE_PKT_FILL		0x7	/* struct drm_savage_pkt_fill */
#define SAVAGE_PKT_BLIT		0x8	/* struct drm_savage_pkt_blit */
#define SAVAGE_PKT_VTX_IDX	0x9	/* prim, vertex bo, offset, vertex count, index count, indices */
#define SAVAGE_PKT_FLIP		0xa	/* struct drm_savage_pkt_flip */
#define SAVAGE_PKT_PRIM_RUNS	0xb	/* skip, vertex count, run count, index count, vertices, runs, indices */

#define SAVAGE_NO_BO		0xffffffff

/*
 * 3D state registers (BCI register indices) of SAVAGE_PKT_STATE: the first
 * payload dword is the index of the first register, the following dwords
 * are written to consecutive registers.
 *
 * Savage4 family (Savage4, ProSavage, Twister, ProSavageDDR, SuperSavage):
 * registers 0x1e (DrawLocalCtrl) to 0x39 (TexBlendColor).
 * Savage3D family: 0x18 (TexPalAddr) to 0x1c (TexCtrl) and 0x20
 * (FogTable) to 0x38 (DestTexWatermarks).
 *
 * The kernel owns the address registers: the texture address registers
 * (from TEXTURE packets), TexPalAddr, ZBufOffset and DestCtrl (from the
 * TARGET packet) and the scissor fields of DrawCtrl0/1 (Savage4) or
 * ScissorsStart/End (Savage3D), which it sets to the intersection of the
 * CLIP rectangle and the render target.  Values written by the client to
 * those are ignored.  It also clears the palette load bit of TexDescr,
 * xyOffsetEn and autoZEnable, depth and stencil writes without a depth
 * buffer, and rejects palettized texture formats.
 */
#define SAVAGE_REG_TEXPALADDR_S3D	0x18
#define SAVAGE_REG_TEXXPRCLR_S3D	0x19
#define SAVAGE_REG_TEXADDR_S3D		0x1a
#define SAVAGE_REG_TEXDESCR_S3D		0x1b
#define SAVAGE_REG_TEXCTRL_S3D		0x1c
#define SAVAGE_REG_FOGTABLE_S3D		0x20	/* 16 registers */
#define SAVAGE_REG_FOGCTRL_S3D		0x30
#define SAVAGE_REG_DRAWCTRL_S3D		0x31
#define SAVAGE_REG_ZBUFCTRL_S3D		0x32
#define SAVAGE_REG_ZBUFOFF_S3D		0x33
#define SAVAGE_REG_DESTCTRL_S3D		0x34
#define SAVAGE_REG_SCSTART_S3D		0x35
#define SAVAGE_REG_SCEND_S3D		0x36
#define SAVAGE_REG_ZWATERMARK_S3D	0x37
#define SAVAGE_REG_DESTTEXRWWATERMARK_S3D 0x38

#define SAVAGE_REG_DRAWLOCALCTRL_S4	0x1e
#define SAVAGE_REG_TEXPALADDR_S4	0x1f
#define SAVAGE_REG_TEXCTRL0_S4		0x20
#define SAVAGE_REG_TEXCTRL1_S4		0x21
#define SAVAGE_REG_TEXADDR0_S4		0x22
#define SAVAGE_REG_TEXADDR1_S4		0x23
#define SAVAGE_REG_TEXBLEND0_S4		0x24
#define SAVAGE_REG_TEXBLEND1_S4		0x25
#define SAVAGE_REG_TEXXPRCLR_S4		0x26
#define SAVAGE_REG_TEXDESCR_S4		0x27
#define SAVAGE_REG_FOGTABLE_S4		0x28	/* 8 registers */
#define SAVAGE_REG_FOGCTRL_S4		0x30
#define SAVAGE_REG_STENCILCTRL_S4	0x31
#define SAVAGE_REG_ZBUFCTRL_S4		0x32
#define SAVAGE_REG_ZBUFOFF_S4		0x33
#define SAVAGE_REG_DESTCTRL_S4		0x34
#define SAVAGE_REG_DRAWCTRL0_S4		0x35
#define SAVAGE_REG_DRAWCTRL1_S4		0x36
#define SAVAGE_REG_ZWATERMARK_S4	0x37
#define SAVAGE_REG_DESTTEXRWWATERMARK_S4 0x38
#define SAVAGE_REG_TEXBLENDCOLOR_S4	0x39

#define SAVAGE_REG_FIRST		0x18
#define SAVAGE_REG_LAST			0x39

/* Render target and depth buffer, both tiled (see above).  Width and
 * height are 1..2048, the color pitch at most 127 tiles, the depth pitch
 * at most 63 tiles.  The color format is RGB565 (cpp 2) or ARGB8888 (cpp
 * 4), the depth format 16 bit (cpp 2) or 24 bit depth with 8 bit stencil
 * (cpp 4).  Without a depth buffer (depth_bo SAVAGE_NO_BO) depth and
 * stencil writes are disabled.
 */
struct drm_savage_pkt_target {
	__u32 color_bo;
	__u32 color_offset;
	__u32 color_pitch;	/* bytes */
	__u32 color_cpp;
	__u32 width;
	__u32 height;
	__u32 depth_bo;
	__u32 depth_offset;
	__u32 depth_pitch;	/* bytes */
	__u32 depth_cpp;
};

/* Scissor of the following primitives, exclusive x2/y2, clamped to the
 * render target.  An empty rectangle drops the primitives.
 */
struct drm_savage_pkt_clip {
	__u32 x1, y1;
	__u32 x2, y2;
};

/* Texture image of a unit (1 only on the Savage4 family), 2048 byte
 * aligned.  The engine fetches it from video or AGP memory, chosen by the
 * kernel.  The mip map chain described by TexDescr and TexCtrl is checked
 * against the buffer when a primitive is drawn with the unit enabled.
 */
struct drm_savage_pkt_texture {
	__u32 unit;
	__u32 bo;
	__u32 offset;
	__u32 pad;
};

/*
 * Texture formats (TexDescr), their tile size and the byte bound of one
 * mip level of w x h texels the kernel uses: each level is counted as the
 * number of (partial) 2048 byte tiles it touches.  Compressed formats
 * count 4x4 texel blocks.
 */
#define SAVAGE_TEXFMT_DXT1		0
#define SAVAGE_TEXFMT_PAL8_565		1	/* rejected */
#define SAVAGE_TEXFMT_PAL8_1555		2	/* rejected */
#define SAVAGE_TEXFMT_ARGB8888		3
#define SAVAGE_TEXFMT_ARGB1555		4
#define SAVAGE_TEXFMT_ARGB4444		5
#define SAVAGE_TEXFMT_RGB565		6
#define SAVAGE_TEXFMT_PAL8_4444		7	/* rejected */
#define SAVAGE_TEXFMT_DXT3		8	/* Savage4 family */
#define SAVAGE_TEXFMT_DXT5		9	/* Savage4 family */
#define SAVAGE_TEXFMT_L8		12	/* Savage4 family */
#define SAVAGE_TEXFMT_A4L4		13	/* Savage4 family */
#define SAVAGE_TEXFMT_I8		14	/* Savage4 family */
#define SAVAGE_TEXFMT_A8		15	/* Savage4 family */

#define SAVAGE_TEX_MAX_LOG2		11	/* 2048 texels */

#define SAVAGE_TEX_TILE_W(fmt)						\
	((fmt) == SAVAGE_TEXFMT_DXT1 || (fmt) == SAVAGE_TEXFMT_DXT3 ||	\
	 (fmt) == SAVAGE_TEXFMT_DXT5 ? 16 :				\
	 (fmt) == SAVAGE_TEXFMT_ARGB8888 ? 32 : 64)
#define SAVAGE_TEX_TILE_H(fmt)						\
	((fmt) == SAVAGE_TEXFMT_DXT1 ? 16 :				\
	 (fmt) == SAVAGE_TEXFMT_DXT3 || (fmt) == SAVAGE_TEXFMT_DXT5 ? 8 : \
	 (fmt) >= SAVAGE_TEXFMT_L8 ? 32 : 16)
#define SAVAGE_TEX_UNITS(fmt, n)					\
	((fmt) == SAVAGE_TEXFMT_DXT1 || (fmt) == SAVAGE_TEXFMT_DXT3 ||	\
	 (fmt) == SAVAGE_TEXFMT_DXT5 ? ((n) + 3) / 4 : (n))
#define SAVAGE_TEX_LEVEL_BOUND(fmt, w, h)				\
	((__u64)((SAVAGE_TEX_UNITS(fmt, w) + SAVAGE_TEX_TILE_W(fmt) - 1) / \
		 SAVAGE_TEX_TILE_W(fmt)) *				\
	 ((SAVAGE_TEX_UNITS(fmt, h) + SAVAGE_TEX_TILE_H(fmt) - 1) /	\
	  SAVAGE_TEX_TILE_H(fmt)) * SAVAGE_TILE_SIZE)

/*
 * Primitives.  The first payload dword holds the primitive type and the
 * skip flags of the vertex format, the second the number of vertices
 * (SAVAGE_PKT_PRIM) or vertices and indices (SAVAGE_PKT_PRIM_IDX, third
 * dword).  Vertices follow, each with the dwords of the full vertex
 * x, y, z, rhw, diffuse, specular, s0, t0, s1, t1 (s1/t1 on the Savage4
 * family only) not removed by a skip flag.  Indices into the vertex
 * array are 16-bit, packed two per dword, the last dword padded.
 *
 * SAVAGE_PRIM_TRILIST_201 is a triangle list drawn with its vertices
 * rotated (2, 0, 1) for the flat shading convention of the Savage3D.
 */
#define SAVAGE_PRIM_TRILIST	0
#define SAVAGE_PRIM_TRISTRIP	1
#define SAVAGE_PRIM_TRIFAN	2
#define SAVAGE_PRIM_TRILIST_201	3

#define SAVAGE_PRIM(prim, skip)	((prim) | ((skip) << 8))

/*
 * Several primitives drawn from one vertex array (SAVAGE_PKT_PRIM_RUNS):
 * the first payload dword holds the skip flags as for SAVAGE_PRIM with
 * type 0, then the number of vertices, of runs and of indices.  Vertices
 * follow, then one dword per run with its primitive type (TRILIST,
 * TRISTRIP or TRIFAN) and its number of indices, then the indices of all
 * runs in order as for SAVAGE_PKT_PRIM_IDX.
 */
#define SAVAGE_RUN(prim, count)		(((prim) << 24) | (count))
#define SAVAGE_RUN_PRIM(run)		((run) >> 24)
#define SAVAGE_RUN_COUNT(run)		((run) & 0xffffff)

/*
 * Indexed primitives from a vertex buffer the engine fetches by bus
 * mastering (SAVAGE_GEM_DOMAIN_VERTEX, SAVAGE_PARAM_VERTEX_DMA): the first
 * payload dword holds the primitive type and skip flags, followed by the
 * vertex bo index, the byte offset of vertex 0 (a multiple of 32), the
 * number of vertices from there and the number of indices, then the 16-bit
 * indices packed two per dword.  Vertices are always 8 dwords: all fields
 * on the Savage3D (skip 0), on the Savage4 family exactly two fields
 * skipped.
 */
#define SAVAGE_VERTEX_DMA_DWORDS	8

#define SAVAGE_SKIP_Z		0x01
#define SAVAGE_SKIP_W		0x02
#define SAVAGE_SKIP_C0		0x04
#define SAVAGE_SKIP_C1		0x08
#define SAVAGE_SKIP_S0		0x10
#define SAVAGE_SKIP_T0		0x20
#define SAVAGE_SKIP_ST0		0x30
#define SAVAGE_SKIP_S1		0x40
#define SAVAGE_SKIP_T1		0x80
#define SAVAGE_SKIP_ST1		0xc0
#define SAVAGE_SKIP_ALL_S3D	0x3f
#define SAVAGE_SKIP_ALL_S4	0xff

/* Solid fill of a rectangle through the bit plane write mask, also used
 * for depth and stencil.  cpp 2 or 4 for tiled, 1, 2 or 4 for linear
 * surfaces.
 */
struct drm_savage_pkt_fill {
	__u32 bo;
	__u32 offset;
	__u32 pitch;		/* bytes */
	__u32 cpp;
	__u32 tiled;
	__u32 x, y;
	__u32 width, height;
	__u32 color;
	__u32 mask;
};

/* Copy of a rectangle between two surfaces of the same cpp, each tiled or
 * linear.  Overlapping copies inside one surface are handled.
 */
struct drm_savage_pkt_blit {
	__u32 src_bo;
	__u32 src_offset;
	__u32 src_pitch;	/* bytes */
	__u32 src_tiled;
	__u32 dst_bo;
	__u32 dst_offset;
	__u32 dst_pitch;	/* bytes */
	__u32 dst_tiled;
	__u32 cpp;
	__u32 src_x, src_y;
	__u32 dst_x, dst_y;
	__u32 width, height;
};

/* DRM master only, holding the scanout reservation (FB_RESERVE): show the
 * tiled screen image at offset of the reservation once the engine finished
 * the preceding commands.  The switch is immediate (no vertical retrace
 * synchronization).  Savage4, ProSavage, Twister and ProSavageDDR.
 */
struct drm_savage_pkt_flip {
	__u32 bo;		/* the reservation */
	__u32 offset;		/* 2048 byte aligned */
	__u32 pitch;		/* bytes, multiple of 128 */
	__u32 height;
};

#define SAVAGE_SUBMIT_BO_READ		0x1
#define SAVAGE_SUBMIT_BO_WRITE		0x2

struct drm_savage_submit_bo {
	__u32 handle;
	__u32 flags;		/* SAVAGE_SUBMIT_BO_* */
};

struct drm_savage_submit {
	__u64 bos;		/* struct drm_savage_submit_bo array */
	__u64 cmds;		/* packet stream */
	__u32 nr_bos;
	__u32 cmds_size;	/* bytes */
	__u32 flags;		/* must be zero */
	__u32 pad;
};

/* DRM master only: pin the scanout area at the start of video memory for
 * the display driver, replacing the console reservation made at load.
 * Released by a request with size 0 or when the file is closed.
 */
struct drm_savage_fb_reserve {
	__u64 size;
	__u32 handle;		/* out */
	__u32 pad;
};

/* DRM master only: exclusive engine access (MMIO, BCI) for the display
 * driver, command submission is stalled until released or the file is
 * closed.  The acquire waits for the kernel's work to finish.
 */
#define SAVAGE_ENGINE_ACQUIRE		1
#define SAVAGE_ENGINE_RELEASE		2

struct drm_savage_engine {
	__u32 op;
	__u32 pad;
};

#if defined(__cplusplus)
}
#endif

#endif
