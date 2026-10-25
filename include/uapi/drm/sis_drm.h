/* SPDX-License-Identifier: MIT */
/* sis_drm.h -- Public header for the SiS 300 series and 6326 3D driver
 *
 * Copyright 2005 Eric Anholt
 * Copyright 2026 René Rebe <rene@exactco.de>
 * All Rights Reserved.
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
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 *
 * GEM/TTM based DRI2 interface (driver version 2.x), the DRI1 memory
 * manager interface (1.x) is gone.
 */

#ifndef __SIS_DRM_H__
#define __SIS_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define SIS_CHIP_300		1	/* SiS 300/305 */
#define SIS_CHIP_540		2	/* SiS 540 */
#define SIS_CHIP_630		3	/* SiS 630/730 */
#define SIS_CHIP_6326		4	/* SiS 6326, own 3D register layout */

#define DRM_SIS_GETPARAM	0x00
#define DRM_SIS_GEM_CREATE	0x01
#define DRM_SIS_GEM_MMAP	0x02
#define DRM_SIS_GEM_WAIT	0x03
#define DRM_SIS_SUBMIT		0x04
#define DRM_SIS_FB_RESERVE	0x05
#define DRM_SIS_ENGINE		0x06

#define DRM_IOCTL_SIS_GETPARAM	 DRM_IOWR(DRM_COMMAND_BASE + DRM_SIS_GETPARAM, struct drm_sis_getparam)
#define DRM_IOCTL_SIS_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_SIS_GEM_CREATE, struct drm_sis_gem_create)
#define DRM_IOCTL_SIS_GEM_MMAP	 DRM_IOWR(DRM_COMMAND_BASE + DRM_SIS_GEM_MMAP, struct drm_sis_gem_mmap)
#define DRM_IOCTL_SIS_GEM_WAIT	 DRM_IOW(DRM_COMMAND_BASE + DRM_SIS_GEM_WAIT, struct drm_sis_gem_wait)
#define DRM_IOCTL_SIS_SUBMIT	 DRM_IOW(DRM_COMMAND_BASE + DRM_SIS_SUBMIT, struct drm_sis_submit)
#define DRM_IOCTL_SIS_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_SIS_FB_RESERVE, struct drm_sis_fb_reserve)
#define DRM_IOCTL_SIS_ENGINE	 DRM_IOW(DRM_COMMAND_BASE + DRM_SIS_ENGINE, struct drm_sis_engine)

#define SIS_PARAM_CHIPSET	1	/* SIS_CHIP_* */
#define SIS_PARAM_VRAM_SIZE	2	/* bytes of video memory */
#define SIS_PARAM_AGP_SIZE	3	/* bytes of AGP memory for textures, 0 without */
#define SIS_PARAM_VERTEX_MAX	4	/* max vertex data bytes of one vertex packet */
#define SIS_PARAM_AGP_VERTEX	5	/* 1 if vertices are fetched from AGP memory */
#define SIS_PARAM_VRAM_AVAIL	6	/* VRAM_SIZE minus the pinned display areas */

struct drm_sis_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define SIS_GEM_DOMAIN_VRAM	0x0	/* GPU usable, evicted to system memory */
#define SIS_GEM_DOMAIN_SYSTEM	0x1	/* CPU only staging memory */

struct drm_sis_gem_create {
	__u64 size;
	__u32 flags;		/* SIS_GEM_DOMAIN_* */
	__u32 handle;		/* out */
};

struct drm_sis_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define SIS_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define SIS_GEM_WAIT_READ	0x2	/* CPU only reads, wait for GPU writes */

struct drm_sis_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Byte order.
 *
 * Packets and vertex data are host endian 32-bit words, the kernel converts
 * them for the engine.  Video and AGP memory hold little-endian pixels and
 * texels, the frame buffer aperture does not swap bytes.
 */

/*
 * Command submission.
 *
 * The command stream is a sequence of packets, each starting with a header
 * dword built by SIS_PKT().  The kernel validates every packet, resolves
 * buffer object references (indices into the bo list) into video or AGP
 * memory addresses, checks all accesses against the buffer bounds and
 * writes the engine registers itself.  Hardware state is not preserved
 * between submissions; a context packet must precede any rendering.
 */
#define SIS_PKT(type, ndw)	((type) | ((ndw) << 16))
#define SIS_PKT_TYPE(hdr)	((hdr) & 0xffff)
#define SIS_PKT_NDW(hdr)	((hdr) >> 16)

#define SIS_PKT_CONTEXT		0x1	/* struct drm_sis_pkt_context */
#define SIS_PKT_TEXTURE		0x2	/* struct drm_sis_pkt_texture */
#define SIS_PKT_CLIP		0x3	/* struct drm_sis_pkt_clip */
#define SIS_PKT_VERTEX		0x4	/* struct drm_sis_pkt_vertex + vertices */
#define SIS_PKT_FILL		0x5	/* struct drm_sis_pkt_fill */
#define SIS_PKT_BLIT		0x6	/* struct drm_sis_pkt_blit */
#define SIS_PKT_CONTEXT_6326	0x7	/* struct drm_sis_pkt_context_6326 */
#define SIS_PKT_TEXTURE_6326	0x8	/* struct drm_sis_pkt_texture_6326 */

#define SIS_NO_BO		0xffffffff

/* Color buffer formats */
#define SIS_COLOR_RGB565	1
#define SIS_COLOR_ARGB8888	2

/* Depth buffer formats, stencil is only available interleaved */
#define SIS_DEPTH_NONE		0
#define SIS_DEPTH_Z16		1
#define SIS_DEPTH_Z32		2
#define SIS_DEPTH_S8Z24		3

/*
 * Render target and 3D state.  The register values use the 3D engine
 * layout (REG_3D_* of the Mesa driver); pitch, format, buffer address and
 * system memory fields are owned by the kernel and derived from the buffer
 * description, enable bits for features without kernel support (bump
 * mapping, separate alpha and stencil buffers, block textures, stipple,
 * line patterns, caches) are cleared.  Pitches are in bytes, offsets are
 * byte offsets inside the buffer objects.
 */
struct drm_sis_pkt_context {
	__u32 color_bo;
	__u32 color_offset;
	__u32 color_pitch;
	__u32 color_format;	/* SIS_COLOR_* */
	__u32 depth_bo;		/* SIS_NO_BO without depth buffer */
	__u32 depth_offset;
	__u32 depth_pitch;
	__u32 depth_format;	/* SIS_DEPTH_* */
	__u32 width;		/* render target size, bounds the clip rectangle */
	__u32 height;
	__u32 tenable;		/* 0x8a00 */
	__u32 tenable2;		/* 0x8a04 */
	__u32 zset;		/* 0x8a08, test function */
	__u32 zbias;		/* 0x8a0c */
	__u32 zmask;		/* 0x8a10 */
	__u32 alphaset;		/* 0x8a18, reference and test function */
	__u32 dstset;		/* 0x8a20, raster operation */
	__u32 dstmask;		/* 0x8a24 */
	__u32 fogset;		/* 0x8a30 */
	__u32 fogfar;		/* 0x8a34 */
	__u32 foginv;		/* 0x8a38 */
	__u32 fogdensity;	/* 0x8a3c */
	__u32 stencilset;	/* 0x8a44 */
	__u32 stencilset2;	/* 0x8a48, operations and write mask */
	__u32 blend;		/* 0x8a50 */
	__u32 texblend_factor;	/* 0x8b3c */
	__u32 texblend_color0;	/* 0x8b40 */
	__u32 texblend_color1;	/* 0x8b44 */
	__u32 texblend_alpha0;	/* 0x8b48 */
	__u32 texblend_alpha1;	/* 0x8b4c */
};

/*
 * SIS_CHIP_6326 render target and 3D state, replacing SIS_PKT_CONTEXT
 * (the 6326 rejects the 300 series context and texture packets).  The
 * values use the 6326 register layout; pitch, format and address fields
 * are owned by the kernel, stipple and line pattern enables are cleared.
 * Colour is RGB565 or ARGB8888, depth only SIS_DEPTH_Z16.  The optional
 * alpha buffer holds 8 bit destination alpha next to an RGB565 target.
 */
struct drm_sis_pkt_context_6326 {
	__u32 color_bo;
	__u32 color_offset;
	__u32 color_pitch;
	__u32 color_format;	/* SIS_COLOR_* */
	__u32 depth_bo;		/* SIS_NO_BO without depth buffer */
	__u32 depth_offset;
	__u32 depth_pitch;
	__u32 depth_format;	/* SIS_DEPTH_Z16 */
	__u32 width;		/* render target size, bounds the clip rectangle */
	__u32 height;
	__u32 tenable;		/* 0x8a00 */
	__u32 zset;		/* 0x8a04, test function */
	__u32 alphaset;		/* 0x8a0c, reference and test function */
	__u32 dstset;		/* 0x8a14, raster operation */
	__u32 fogset;		/* 0x8a20, mode and colour */
	__u32 trans_low;	/* 0x8a24, transparency colour low range */
	__u32 blend;		/* 0x8a28, factors and transparency high range */
	__u32 alpha_bo;		/* SIS_NO_BO without alpha buffer */
	__u32 alpha_offset;
	__u32 alpha_pitch;	/* bytes, one per pixel */
	__u32 pad;
};

#define SIS_TEX_LEVELS_6326	10

/*
 * SIS_CHIP_6326 texture state.  set is 0x8a38 (format, mapping mode,
 * index of the last level, filters), blend 0x8a3c (blend mode,
 * transparency low range), size 0x8a80 (log2 width and height in bits
 * 31:24, mix colour base).  Level n starts at offset[n] in the buffer
 * object with a pitch of pitch[n] bytes, a power of two of at least 4
 * covering the level row: the engine combines row and column offsets by
 * a bitwise or.  Images are up to 512 texels wide and high, in video
 * memory.
 */
struct drm_sis_pkt_texture_6326 {
	__u32 bo;
	__u32 set;
	__u32 blend;
	__u32 trans_high;	/* 0x8a40 */
	__u32 size;
	__u32 color0;		/* 0x8a84, mix mode colour 0 */
	__u32 color1;		/* 0x8a88, mix mode colour 1 */
	__u32 lum_color;	/* 0x8a8c, colour of luminance textures */
	__u32 border;		/* 0x8a90 */
	__u32 pad;
	__u32 offset[SIS_TEX_LEVELS_6326];
	__u32 pitch[SIS_TEX_LEVELS_6326];
};

#define SIS_TEX_LEVELS		12

/*
 * Texture unit state.  set is REG_3D_TextureSet (format, log2 size, index
 * of the last level, wrap modes), mip REG_3D_TextureMip (filters, LOD bias).
 * Level n starts at offset[n] in the buffer object with a pitch of pitch[n]
 * bytes, a power of two multiple of at most 511.  Images are up to 1024
 * texels wide and high.  The kernel chooses video
 * or AGP memory for textures and sets the system memory bits.
 */
struct drm_sis_pkt_texture {
	__u32 unit;
	__u32 bo;
	__u32 set;
	__u32 mip;
	__u32 border;
	__u32 pad;
	__u32 offset[SIS_TEX_LEVELS];
	__u32 pitch[SIS_TEX_LEVELS];
};

/* Clip rectangle for following vertex packets, exclusive x2/y2 */
struct drm_sis_pkt_clip {
	__u32 x1, y1;
	__u32 x2, y2;
};

#define SIS_PRIM_POINTS		0
#define SIS_PRIM_LINES		1
#define SIS_PRIM_TRIANGLES	2

#define SIS_VTX_W		0x01	/* rhw after x, y, z */
#define SIS_VTX_SPEC		0x02	/* specular BGR and fog after the color */
#define SIS_VTX_UV0		0x04	/* texture coordinate set 0 */
#define SIS_VTX_UV1		0x08	/* texture coordinate set 1 */
#define SIS_VTX_FLAT		0x10	/* flat shading from the last vertex */
#define SIS_VTX_CULL_CCW	0x20	/* cull counter clockwise primitives */
#define SIS_VTX_DIR		0x40	/* a direction dword before each primitive */

/*
 * Independent points, lines or triangles.  Each vertex is x, y, z as
 * floats in window coordinates, [rhw], the BGRA color as one dword,
 * [specular/fog dword], [u0, v0], [u1, v1].  The packet length minus the
 * header must be a non-zero multiple of the primitive size.
 *
 * The 6326 does not order vertices itself and needs SIS_VTX_DIR: vertices
 * come top to bottom (triangles) or start to end (lines), each primitive
 * preceded by a dword whose bit 0 is set for triangles with the middle
 * vertex left of the long edge and for Y major lines.  It has no UV1, no
 * flat shading and no culling (SIS_VTX_UV1, _FLAT, _CULL_CCW are refused).
 */
struct drm_sis_pkt_vertex {
	__u32 prim;		/* SIS_PRIM_* */
	__u32 flags;		/* SIS_VTX_* */
};

/* 2D engine operations: offsets are 16 byte aligned, pitches dword aligned,
 * rectangles up to 4096x2048 pixels.
 */

/* Solid fill by the 2D engine, also used for depth/stencil buffers */
struct drm_sis_pkt_fill {
	__u32 bo;
	__u32 offset;
	__u32 pitch;		/* bytes */
	__u32 cpp;		/* 2 or 4 */
	__u32 x, y;
	__u32 width, height;
	__u32 value;
	__u32 pad;
};

/* Screen to screen copy, source and destination may overlap */
struct drm_sis_pkt_blit {
	__u32 src_bo;
	__u32 src_offset;
	__u32 src_pitch;	/* bytes */
	__u32 dst_bo;
	__u32 dst_offset;
	__u32 dst_pitch;	/* bytes */
	__u32 cpp;		/* 2 or 4 */
	__u32 src_x, src_y;
	__u32 dst_x, dst_y;
	__u32 width, height;
	__u32 pad;
};

#define SIS_SUBMIT_BO_READ	0x1
#define SIS_SUBMIT_BO_WRITE	0x2

struct drm_sis_submit_bo {
	__u32 handle;
	__u32 flags;		/* SIS_SUBMIT_BO_* */
};

struct drm_sis_submit {
	__u64 bos;		/* struct drm_sis_submit_bo array */
	__u64 cmds;		/* packet stream */
	__u32 nr_bos;
	__u32 cmds_size;	/* bytes */
	__u32 flags;		/* must be zero */
	__u32 pad;
};

/*
 * DRM master only: pin the display driver's video memory, size bytes at
 * the start (front buffer, offscreen memory) and top bytes at the end
 * (turbo queue, hardware cursor), replacing the console reservation made
 * at load.  The handle refers to the area at the start.  Released by a
 * request with both sizes 0 or when the file is closed.  An enabled turbo
 * queue always stays reserved.
 */
struct drm_sis_fb_reserve {
	__u64 size;
	__u64 top;
	__u32 handle;		/* out */
	__u32 pad;
};

/* Exclusive MMIO engine access for the 2D display driver, acquired by the
 * DRM master; command submission is stalled until released (also after
 * dropping master) or the file is closed.
 */
#define SIS_ENGINE_ACQUIRE	1
#define SIS_ENGINE_RELEASE	2

struct drm_sis_engine {
	__u32 op;
	__u32 pad;
};

#if defined(__cplusplus)
}
#endif

#endif				/* __SIS_DRM_H__ */
