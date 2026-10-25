/* SPDX-License-Identifier: MIT */
/*
 * Public header for the S3 ViRGE 3D render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The 3D command bits and register blocks are derived from the experimental
 * s3v DRI driver by Max Lingua <sunmax@libero.it>.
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

#ifndef __S3VIRGE_DRM_H__
#define __S3VIRGE_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_S3VIRGE_GETPARAM	0x00
#define DRM_S3VIRGE_GEM_CREATE	0x01
#define DRM_S3VIRGE_GEM_MMAP	0x02
#define DRM_S3VIRGE_GEM_WAIT	0x03
#define DRM_S3VIRGE_SUBMIT	0x04
#define DRM_S3VIRGE_FB_RESERVE	0x05
#define DRM_S3VIRGE_ENGINE	0x06

#define DRM_IOCTL_S3VIRGE_GETPARAM   DRM_IOWR(DRM_COMMAND_BASE + DRM_S3VIRGE_GETPARAM, struct drm_s3virge_getparam)
#define DRM_IOCTL_S3VIRGE_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_S3VIRGE_GEM_CREATE, struct drm_s3virge_gem_create)
#define DRM_IOCTL_S3VIRGE_GEM_MMAP   DRM_IOWR(DRM_COMMAND_BASE + DRM_S3VIRGE_GEM_MMAP, struct drm_s3virge_gem_mmap)
#define DRM_IOCTL_S3VIRGE_GEM_WAIT   DRM_IOW(DRM_COMMAND_BASE + DRM_S3VIRGE_GEM_WAIT, struct drm_s3virge_gem_wait)
#define DRM_IOCTL_S3VIRGE_SUBMIT     DRM_IOW(DRM_COMMAND_BASE + DRM_S3VIRGE_SUBMIT, struct drm_s3virge_submit)
#define DRM_IOCTL_S3VIRGE_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_S3VIRGE_FB_RESERVE, struct drm_s3virge_fb_reserve)
#define DRM_IOCTL_S3VIRGE_ENGINE     DRM_IOW(DRM_COMMAND_BASE + DRM_S3VIRGE_ENGINE, struct drm_s3virge_engine)

#define S3VIRGE_PARAM_CHIP_ID		1	/* PCI device id */
#define S3VIRGE_PARAM_VRAM_SIZE		2	/* bytes of video memory for buffer objects */
#define S3VIRGE_PARAM_APERTURE_SWAP	3	/* aperture byte swap unit: 0, 2 or 4 bytes */
#define S3VIRGE_PARAM_CMD_DMA		4	/* 1 with command DMA, 0 with register writes */
#define S3VIRGE_PARAM_TRI_AFFINE	5	/* 1: S3VIRGE_TRI_TEX_*_AFFINE accepted */
#define S3VIRGE_PARAM_VRAM_AVAIL	6	/* VRAM_SIZE minus the pinned scanout and scratch */

struct drm_s3virge_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define S3VIRGE_GEM_DOMAIN_VRAM		0x0	/* GPU usable, evicted to system memory */
#define S3VIRGE_GEM_DOMAIN_SYSTEM	0x1	/* CPU only staging memory */

struct drm_s3virge_gem_create {
	__u64 size;
	__u32 flags;		/* S3VIRGE_GEM_DOMAIN_* */
	__u32 handle;		/* out */
};

struct drm_s3virge_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define S3VIRGE_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define S3VIRGE_GEM_WAIT_READ	0x2	/* CPU only reads, wait for GPU writes */

struct drm_s3virge_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Byte order.
 *
 * Packets are host endian 32-bit words, the kernel converts them for the
 * engine.  Video memory is little-endian; CPU mappings of buffers go through
 * the linear aperture, S3VIRGE_PARAM_APERTURE_SWAP reports the byte swapping
 * of that path (currently always 0, no swapping is configured).
 */

/*
 * 3D command bits (S3VIRGE_PKT_CONTEXT cmd).  The kernel always enables
 * auto execute and hardware clipping and selects the drawing command from
 * the primitive packets.
 */
#define S3VIRGE_CMD_DEST_MASK		(0x7 << 2)
#define S3VIRGE_CMD_DEST_PAL8		(0x0 << 2)	/* 8 bpp palettized */
#define S3VIRGE_CMD_DEST_ZRGB1555	(0x1 << 2)	/* 16 bpp */
#define S3VIRGE_CMD_DEST_RGB888		(0x2 << 2)	/* 24 bpp packed */
#define S3VIRGE_CMD_TEX_MASK		(0x7 << 5)
#define S3VIRGE_CMD_TEX_ARGB8888	(0x0 << 5)
#define S3VIRGE_CMD_TEX_ARGB4444	(0x1 << 5)
#define S3VIRGE_CMD_TEX_ARGB1555	(0x2 << 5)
#define S3VIRGE_CMD_TEX_ALPHA4		(0x3 << 5)	/* 8 bpp */
#define S3VIRGE_CMD_TEX_BLEND4_LOW	(0x4 << 5)	/* 4 bpp */
#define S3VIRGE_CMD_TEX_BLEND4_HIGH	(0x5 << 5)	/* 4 bpp */
#define S3VIRGE_CMD_TEX_PAL8		(0x6 << 5)
#define S3VIRGE_CMD_TEX_YUV422		(0x7 << 5)	/* 16 bpp */
#define S3VIRGE_CMD_MIP_LEVEL_SHIFT	8		/* log2 of the texture size */
#define S3VIRGE_CMD_MIP_LEVEL_MASK	(0xf << 8)
#define S3VIRGE_CMD_FILTER_MASK		(0x7 << 12)
#define S3VIRGE_CMD_FILTER_NEAREST	(0x4 << 12)
#define S3VIRGE_CMD_FILTER_FAST_BILINEAR (0x5 << 12)	/* V2TPP, YUV422 textures only */
#define S3VIRGE_CMD_FILTER_LINEAR	(0x6 << 12)
#define S3VIRGE_CMD_TEXBLEND_MASK	(0x3 << 15)
#define S3VIRGE_CMD_TEXBLEND_REFLECT	(0x0 << 15)
#define S3VIRGE_CMD_TEXBLEND_MODULATE	(0x1 << 15)
#define S3VIRGE_CMD_TEXBLEND_DECAL	(0x2 << 15)
#define S3VIRGE_CMD_FOG			(0x1 << 17)
#define S3VIRGE_CMD_ALPHA_MASK		(0x3 << 18)
#define S3VIRGE_CMD_ALPHA_OFF		(0x0 << 18)
#define S3VIRGE_CMD_ALPHA_TEX		(0x2 << 18)
#define S3VIRGE_CMD_ALPHA_SRC		(0x3 << 18)
#define S3VIRGE_CMD_ZCMP_MASK		(0x7 << 20)
#define S3VIRGE_CMD_ZCMP_NEVER		(0x0 << 20)
#define S3VIRGE_CMD_ZCMP_GREATER	(0x1 << 20)
#define S3VIRGE_CMD_ZCMP_EQUAL		(0x2 << 20)
#define S3VIRGE_CMD_ZCMP_GEQUAL		(0x3 << 20)
#define S3VIRGE_CMD_ZCMP_LESS		(0x4 << 20)
#define S3VIRGE_CMD_ZCMP_NOTEQUAL	(0x5 << 20)
#define S3VIRGE_CMD_ZCMP_LEQUAL		(0x6 << 20)
#define S3VIRGE_CMD_ZCMP_ALWAYS		(0x7 << 20)
#define S3VIRGE_CMD_ZUPDATE		(0x1 << 23)
#define S3VIRGE_CMD_ZBUF_MASK		(0x3 << 24)
#define S3VIRGE_CMD_ZBUF_ON		(0x0 << 24)
#define S3VIRGE_CMD_ZBUF_OFF		(0x3 << 24)
#define S3VIRGE_CMD_TEX_WRAP		(0x1 << 26)

/*
 * Command submission.
 *
 * The command stream is a sequence of packets, each starting with a header
 * dword built by S3VIRGE_PKT().  The kernel translates them into engine
 * register writes, resolves buffer object references (indices into the bo
 * list) into video memory addresses and validates all accesses against the
 * buffer bounds.  Hardware state is not preserved between submissions; a
 * context packet must precede any 3D primitive.
 */
#define S3VIRGE_PKT(type, ndw)		((type) | ((ndw) << 16))
#define S3VIRGE_PKT_TYPE(hdr)		((hdr) & 0xffff)
#define S3VIRGE_PKT_NDW(hdr)		((hdr) >> 16)

#define S3VIRGE_PKT_CONTEXT		0x1	/* struct drm_s3virge_pkt_context */
#define S3VIRGE_PKT_CLIP		0x2	/* struct drm_s3virge_pkt_clip */
#define S3VIRGE_PKT_TRI			0x3	/* primitive dword + register blocks */
#define S3VIRGE_PKT_LINE		0x4	/* register blocks */
#define S3VIRGE_PKT_FILL		0x5	/* struct drm_s3virge_pkt_fill */
#define S3VIRGE_PKT_BLIT		0x6	/* struct drm_s3virge_pkt_blit */

#define S3VIRGE_NO_BO			0xffffffff

/* Render target and 3D state.  Offsets are byte offsets inside the buffer
 * objects and 8 byte aligned, pitches are in bytes, multiples of 8 and
 * below 4096.  The depth buffer holds 16 bit values.
 */
struct drm_s3virge_pkt_context {
	__u32 color_bo;
	__u32 color_offset;
	__u32 color_pitch;
	__u32 width;		/* 1..2048 */
	__u32 height;		/* 1..2048 */
	__u32 depth_bo;		/* S3VIRGE_NO_BO with S3VIRGE_CMD_ZBUF_OFF */
	__u32 depth_offset;
	__u32 depth_pitch;
	__u32 tex_bo;		/* S3VIRGE_NO_BO without textured primitives */
	__u32 tex_offset;
	__u32 tex_pitch;	/* covers 2^level texels of the bound level */
	__u32 cmd;		/* S3VIRGE_CMD_* */
	__u32 tex_border_color;
	__u32 fog_color;
};

/* Clip rectangle of the following primitives, exclusive x2/y2 */
struct drm_s3virge_pkt_clip {
	__u32 x1, y1;
	__u32 x2, y2;
};

/*
 * Triangles: the first payload dword selects the drawing command, followed
 * by one register block per triangle with the setup values of the 3D
 * triangle registers, written in register order:
 *  - S3VIRGE_TRI_GOURAUD: 17 dwords, 0xb53c (GBX) to 0xb57c (TY01_Y12)
 *  - S3VIRGE_TRI_TEX_*: 31 dwords, 0xb504 (BASEV) to 0xb57c (TY01_Y12)
 * Lines: blocks of 15 dwords, 0xb144 (GBD) to 0xb17c (YCNT).
 */
#define S3VIRGE_TRI_GOURAUD		0x0
#define S3VIRGE_TRI_TEX_LIT_AFFINE	0x1	/* U/V S12.8.11, W ignored */
#define S3VIRGE_TRI_TEX_UNLIT_AFFINE	0x2
#define S3VIRGE_TRI_TEX_LIT		0x5	/* perspective corrected */
#define S3VIRGE_TRI_TEX_UNLIT		0x6

#define S3VIRGE_TRI_GOURAUD_DWORDS	17
#define S3VIRGE_TRI_TEX_DWORDS		31
#define S3VIRGE_LINE_DWORDS		15

/* Solid fill of a rectangle, also used for depth buffers */
struct drm_s3virge_pkt_fill {
	__u32 bo;
	__u32 offset;
	__u32 pitch;		/* bytes */
	__u32 cpp;		/* 1, 2 or 3 */
	__u32 x, y;
	__u32 width, height;	/* x + width, y + height <= 2048 */
	__u32 color;
};

/* Screen to screen copy, source and destination may overlap */
struct drm_s3virge_pkt_blit {
	__u32 src_bo;
	__u32 src_offset;
	__u32 src_pitch;	/* bytes */
	__u32 dst_bo;
	__u32 dst_offset;
	__u32 dst_pitch;	/* bytes */
	__u32 cpp;		/* 1, 2 or 3 */
	__u32 src_x, src_y;
	__u32 dst_x, dst_y;
	__u32 width, height;
};

#define S3VIRGE_SUBMIT_BO_READ		0x1
#define S3VIRGE_SUBMIT_BO_WRITE		0x2

struct drm_s3virge_submit_bo {
	__u32 handle;
	__u32 flags;		/* S3VIRGE_SUBMIT_BO_* */
};

struct drm_s3virge_submit {
	__u64 bos;		/* struct drm_s3virge_submit_bo array */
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
struct drm_s3virge_fb_reserve {
	__u64 size;
	__u32 handle;		/* out */
	__u32 pad;
};

/* DRM master only: exclusive MMIO engine access for the display driver,
 * command submission is stalled until released or the file is closed.
 */
#define S3VIRGE_ENGINE_ACQUIRE		1
#define S3VIRGE_ENGINE_RELEASE		2

struct drm_s3virge_engine {
	__u32 op;
	__u32 pad;
};

#if defined(__cplusplus)
}
#endif

#endif
