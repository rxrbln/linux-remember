/* SPDX-License-Identifier: MIT */
/*
 * Public header for the Cirrus Logic CL-GD5465 (Laguna3D) render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The hardware packet formats were traced from the Cirrus Win95 driver
 * v1.70c, see docs/cl-gd5465/3D-NOTES.md of the remember project.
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

#ifndef __LAGUNA_DRM_H__
#define __LAGUNA_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_LAGUNA_GETPARAM	0x00
#define DRM_LAGUNA_GEM_CREATE	0x01
#define DRM_LAGUNA_GEM_MMAP	0x02
#define DRM_LAGUNA_GEM_WAIT	0x03
#define DRM_LAGUNA_SUBMIT	0x04
#define DRM_LAGUNA_FB_RESERVE	0x05
#define DRM_LAGUNA_ENGINE	0x06

#define DRM_IOCTL_LAGUNA_GETPARAM   DRM_IOWR(DRM_COMMAND_BASE + DRM_LAGUNA_GETPARAM, struct drm_laguna_getparam)
#define DRM_IOCTL_LAGUNA_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_LAGUNA_GEM_CREATE, struct drm_laguna_gem_create)
#define DRM_IOCTL_LAGUNA_GEM_MMAP   DRM_IOWR(DRM_COMMAND_BASE + DRM_LAGUNA_GEM_MMAP, struct drm_laguna_gem_mmap)
#define DRM_IOCTL_LAGUNA_GEM_WAIT   DRM_IOW(DRM_COMMAND_BASE + DRM_LAGUNA_GEM_WAIT, struct drm_laguna_gem_wait)
#define DRM_IOCTL_LAGUNA_SUBMIT     DRM_IOW(DRM_COMMAND_BASE + DRM_LAGUNA_SUBMIT, struct drm_laguna_submit)
#define DRM_IOCTL_LAGUNA_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_LAGUNA_FB_RESERVE, struct drm_laguna_fb_reserve)
#define DRM_IOCTL_LAGUNA_ENGINE     DRM_IOW(DRM_COMMAND_BASE + DRM_LAGUNA_ENGINE, struct drm_laguna_engine)

#define LAGUNA_PARAM_CHIP_ID		1	/* PCI device id */
#define LAGUNA_PARAM_CHIP_REV		2	/* PCI revision */
#define LAGUNA_PARAM_VRAM_SIZE		3	/* bytes of video memory for buffer objects */
#define LAGUNA_PARAM_VRAM_AVAIL		4	/* VRAM_SIZE minus the pinned scanout */
#define LAGUNA_PARAM_PITCH		5	/* bytes, 0 while no tiled mode is set */
#define LAGUNA_PARAM_DISPLAY_LIST	6	/* 1 with bus master display lists */
#define LAGUNA_PARAM_GTT_SIZE		7	/* bytes of AGP / PCI pool memory for textures */

struct drm_laguna_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/*
 * Video memory.
 *
 * The frame buffer aperture presents the tiled video memory linearly with
 * one global pitch, set by the display driver with the mode (TILE tiles per
 * line times the tile width).  The engine addresses a byte offset o of video
 * memory as x = o % pitch, y = o / pitch; buffer objects are byte ranges and
 * surfaces inside them rectangles at the global pitch.  Render targets and
 * depth buffers start at x = 0 on a multiple of 32 lines, textures on a
 * multiple of 16 lines and 32 bytes; LAGUNA_GEM_CREATE_ALIGN32 places a
 * buffer object on a 32 line boundary.
 *
 * AGP memory or, without AGP, a contiguous PCI memory pool
 * (LAGUNA_PARAM_GTT_SIZE non-zero) holds linear textures only.
 */
#define LAGUNA_GEM_DOMAIN_VRAM		0x0	/* GPU usable, evicted to system memory */
#define LAGUNA_GEM_DOMAIN_SYSTEM	0x1	/* CPU only staging memory */
#define LAGUNA_GEM_CREATE_ALIGN32	0x2	/* start on a 32 line boundary */
#define LAGUNA_GEM_DOMAIN_GTT		0x4	/* AGP aperture or PCI pool, textures */

struct drm_laguna_gem_create {
	__u64 size;
	__u32 flags;		/* LAGUNA_GEM_* */
	__u32 handle;		/* out */
};

struct drm_laguna_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define LAGUNA_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define LAGUNA_GEM_WAIT_READ	0x2	/* CPU only reads, wait for GPU writes */

struct drm_laguna_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Command submission.
 *
 * The command stream is a sequence of packets, each starting with a header
 * dword built by LAGUNA_PKT().  Surfaces are referenced by an index into the
 * bo list and a byte offset; the kernel computes the engine coordinates and
 * checks every access against the buffer bounds.  Hardware state is not
 * preserved between submissions, a context packet precedes any primitive.
 * All dwords are host endian.
 */
#define LAGUNA_PKT(type, ndw)		((type) | ((ndw) << 16))
#define LAGUNA_PKT_TYPE(hdr)		((hdr) & 0xffff)
#define LAGUNA_PKT_NDW(hdr)		((hdr) >> 16)

#define LAGUNA_PKT_CONTEXT		0x1	/* struct drm_laguna_pkt_context */
#define LAGUNA_PKT_STATE		0x2	/* (register, value) pairs */
#define LAGUNA_PKT_TEXTURE		0x3	/* struct drm_laguna_pkt_texture */
#define LAGUNA_PKT_PALETTE		0x4	/* first index, then 0x00RRGGBB per entry */
#define LAGUNA_PKT_PRIM			0x5	/* hardware primitive packets */
#define LAGUNA_PKT_FILL			0x6	/* struct drm_laguna_pkt_fill */
#define LAGUNA_PKT_BLIT			0x7	/* struct drm_laguna_pkt_blit */

#define LAGUNA_NO_BO			0xffffffff

/* Render target (and the 3D clip rectangle) and 16 bit depth buffer */
struct drm_laguna_pkt_context {
	__u32 color_bo;
	__u32 color_offset;	/* x = 0, 32 line aligned */
	__u32 width;		/* 1..2048 */
	__u32 height;		/* 1..2048 */
	__u32 cpp;		/* 1, 2 or 4 */
	__u32 depth_bo;		/* LAGUNA_NO_BO without depth buffer */
	__u32 depth_offset;	/* x = 0, 32 line aligned */
	__u32 pad;
};

/*
 * 3D registers accepted in LAGUNA_PKT_STATE.  The kernel owns the colour
 * depth field of RENDER, the clip, surface and texture address registers
 * and the top byte of COLORKEY_HIGH (it follows the texture's bilinear
 * filter, the value written takes RGB only).  RENDER takes the blend modes
 * of the vendor driver only, BLEND_SRC / BLEND_DST RGB only.
 */
#define LAGUNA_REG_RENDER		0x4104
#	define LAGUNA_RENDER_BLEND_SRCALPHA	0x00009000	/* src alpha, 1 - src alpha */
#	define LAGUNA_RENDER_BLEND_TEXALPHA	0x00008800	/* the same, alpha of 4444 / 8888 textures */
#	define LAGUNA_RENDER_FOG		0x0000b000
#	define LAGUNA_RENDER_BLEND_CONST	0x00008000	/* src * BLEND_SRC + dst * BLEND_DST */
#	define LAGUNA_RENDER_BLEND_MASK		0x0000f800
#	define LAGUNA_RENDER_ZFUNC_SHIFT	20
#	define LAGUNA_RENDER_ZFUNC_MASK		(0x7 << 20)
#	define LAGUNA_RENDER_ZFUNC_GEQUAL	(0x0 << 20)
#	define LAGUNA_RENDER_ZFUNC_GREATER	(0x1 << 20)
#	define LAGUNA_RENDER_ZFUNC_LEQUAL	(0x2 << 20)
#	define LAGUNA_RENDER_ZFUNC_LESS		(0x3 << 20)
#	define LAGUNA_RENDER_ZFUNC_NOTEQUAL	(0x4 << 20)
#	define LAGUNA_RENDER_ZFUNC_EQUAL	(0x5 << 20)
#	define LAGUNA_RENDER_ZWRITE_DISABLE	0x10000000
#	define LAGUNA_RENDER_ZALWAYS		0x20000000
#define LAGUNA_REG_COLORKEY_LOW		0x4128	/* enables 27:24 (0xf), RGB888 */
#define LAGUNA_REG_COLORKEY_HIGH	0x412c	/* RGB888; 31:24 filter tuning (kernel) */
#define LAGUNA_REG_FOG_COLOR		0x4130	/* RGB888 */
#define LAGUNA_REG_DITHER		0x4140	/* 8 registers, 4x4 matrix */
/* Factors of LAGUNA_RENDER_BLEND_CONST, RGB888: the vendor uses 0 and
 * 0xffffff (ZERO / ONE)
 */
#define LAGUNA_REG_BLEND_SRC		0x40c4
#define LAGUNA_REG_BLEND_DST		0x40c8

/*
 * Texture of the following primitives, a tiled rectangle at the global
 * pitch in video memory, or in an AGP / pool buffer object linear with
 * rows of the stored width packed (offset 4 byte aligned).  Widths and
 * heights below 16 texels occupy 16 (store replicated).
 */
#define LAGUNA_TEX_WIDTH_SHIFT		0	/* log2(width) - 4, 0..5 */
#define LAGUNA_TEX_CLAMP_U		0x00000008
#define LAGUNA_TEX_HEIGHT_SHIFT		4	/* log2(height) - 4, 0..5 */
#define LAGUNA_TEX_CLAMP_V		0x00000080
#define LAGUNA_TEX_FORMAT_MASK		(0xf << 8)
#define LAGUNA_TEX_FORMAT_PAL4		(0x0 << 8)
#define LAGUNA_TEX_FORMAT_PAL8		(0x2 << 8)
#define LAGUNA_TEX_FORMAT_RGB332	(0x3 << 8)
#define LAGUNA_TEX_FORMAT_RGB565	(0x4 << 8)
#define LAGUNA_TEX_FORMAT_ARGB1555	(0x5 << 8)
#define LAGUNA_TEX_FORMAT_ARGB8888	(0x6 << 8)
#define LAGUNA_TEX_FORMAT_ARGB4444	(0xc << 8)
#define LAGUNA_TEX_PALETTE_LOAD		0x00010000	/* after a palette packet */
#define LAGUNA_TEX_ALPHA1		0x00300000	/* 1555 alpha bit in blending */
#define LAGUNA_TEX_BILINEAR		0x00040000

struct drm_laguna_pkt_texture {
	__u32 bo;
	__u32 offset;		/* video memory: 16 line, 32 byte aligned */
	__u32 control;		/* LAGUNA_TEX_* */
	__u32 flags;		/* LAGUNA_TEXPKT_* */
};

/* The texture has mip levels (the register path waits like the vendor's) */
#define LAGUNA_TEXPKT_MIPMAP		0x1

/*
 * Hardware primitive packets (triangle 0x11, line 0x08, point 0x00), each a
 * header followed by its setup words as traced from the vendor driver.  The
 * kernel checks the word count against the header flags, that textured
 * primitives follow a texture packet and that every pixel lies inside the
 * render target.
 *
 * Line: x, y of the start (16.16), r g b, dx, steps, dy, then with GOURAUD
 * dr dg db, with Z z dz, with TEXTURE v u dv du (and the second differences
 * ddv ddu with PERSPECTIVE), with ALPHA a da 0, with SPECULAR the second
 * colour block as on triangles; positions x + i * dx, y + i * dy for
 * i = 0..steps.
 * Point: x, y (16.16, the pixel is the integer part), r g b, then z, v u,
 * a 0 0 and the second colour block as enabled.
 */
#define LAGUNA_PRIM_OPCODE_MASK		0xff000000
#define LAGUNA_PRIM_POINT		0x00000000
#define LAGUNA_PRIM_LINE		0x08000000
#define LAGUNA_PRIM_TRIANGLE		0x11000000
#define LAGUNA_PRIM_COUNT_MASK		0x0000003f
#define LAGUNA_PRIM_GOURAUD		0x00001000	/* colour gradients */
#define LAGUNA_PRIM_Z			0x00002000
#define LAGUNA_PRIM_SPECULAR		0x00004000	/* second colour */
#define LAGUNA_PRIM_PERSPECTIVE		0x00010000	/* with TEXTURE */
#define LAGUNA_PRIM_TEXTURE		0x00020000
#define LAGUNA_PRIM_MODULATE		0x00040000
#define LAGUNA_PRIM_DITHER		0x00200000
#define LAGUNA_PRIM_ALPHA		0x00400000	/* alpha / fog factor */
#define LAGUNA_PRIM_BLEND		0x00800000

/* Solid fill of a rectangle in bytes (colour replicated to 32 bits) */
struct drm_laguna_pkt_fill {
	__u32 bo;
	__u32 offset;		/* first byte, line = offset / pitch */
	__u32 width;		/* bytes */
	__u32 height;		/* lines */
	__u32 color;
	__u32 pad;
};

/* Copy of a rectangle in bytes, source and destination may overlap */
struct drm_laguna_pkt_blit {
	__u32 src_bo;
	__u32 src_offset;
	__u32 dst_bo;
	__u32 dst_offset;
	__u32 width;		/* bytes */
	__u32 height;		/* lines */
};

#define LAGUNA_SUBMIT_BO_READ		0x1
#define LAGUNA_SUBMIT_BO_WRITE		0x2

struct drm_laguna_submit_bo {
	__u32 handle;
	__u32 flags;		/* LAGUNA_SUBMIT_BO_* */
};

struct drm_laguna_submit {
	__u64 bos;		/* struct drm_laguna_submit_bo array */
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
struct drm_laguna_fb_reserve {
	__u64 size;
	__u32 handle;		/* out */
	__u32 pad;
};

/* DRM master only: exclusive MMIO engine access for the display driver,
 * command submission is stalled until released or the file is closed.
 */
#define LAGUNA_ENGINE_ACQUIRE		1
#define LAGUNA_ENGINE_RELEASE		2

struct drm_laguna_engine {
	__u32 op;
	__u32 pad;
};

#if defined(__cplusplus)
}
#endif

#endif
