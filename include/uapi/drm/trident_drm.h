/* SPDX-License-Identifier: MIT */
/*
 * Public header for the Trident 3DImage 9750/9850 render driver.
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

#ifndef __TRIDENT_DRM_H__
#define __TRIDENT_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_TRIDENT_GETPARAM	0x00
#define DRM_TRIDENT_GEM_CREATE	0x01
#define DRM_TRIDENT_GEM_MMAP	0x02
#define DRM_TRIDENT_GEM_WAIT	0x03
#define DRM_TRIDENT_SUBMIT	0x04
#define DRM_TRIDENT_FB_RESERVE	0x05
#define DRM_TRIDENT_ENGINE	0x06

#define DRM_IOCTL_TRIDENT_GETPARAM   DRM_IOWR(DRM_COMMAND_BASE + DRM_TRIDENT_GETPARAM, struct drm_trident_getparam)
#define DRM_IOCTL_TRIDENT_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_TRIDENT_GEM_CREATE, struct drm_trident_gem_create)
#define DRM_IOCTL_TRIDENT_GEM_MMAP   DRM_IOWR(DRM_COMMAND_BASE + DRM_TRIDENT_GEM_MMAP, struct drm_trident_gem_mmap)
#define DRM_IOCTL_TRIDENT_GEM_WAIT   DRM_IOW(DRM_COMMAND_BASE + DRM_TRIDENT_GEM_WAIT, struct drm_trident_gem_wait)
#define DRM_IOCTL_TRIDENT_SUBMIT     DRM_IOW(DRM_COMMAND_BASE + DRM_TRIDENT_SUBMIT, struct drm_trident_submit)
#define DRM_IOCTL_TRIDENT_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_TRIDENT_FB_RESERVE, struct drm_trident_fb_reserve)
#define DRM_IOCTL_TRIDENT_ENGINE     DRM_IOW(DRM_COMMAND_BASE + DRM_TRIDENT_ENGINE, struct drm_trident_engine)

#define TRIDENT_PARAM_CHIP_ID		1	/* PCI device id */
#define TRIDENT_PARAM_VRAM_SIZE		2	/* bytes of video memory for buffer objects */
#define TRIDENT_PARAM_VRAM_AVAIL	3	/* VRAM_SIZE minus the pinned display area */

struct drm_trident_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define TRIDENT_GEM_DOMAIN_VRAM		0x0	/* GPU usable, evicted to system memory */
#define TRIDENT_GEM_DOMAIN_SYSTEM	0x1	/* CPU only staging memory */

struct drm_trident_gem_create {
	__u64 size;
	__u32 flags;		/* TRIDENT_GEM_DOMAIN_* */
	__u32 handle;		/* out */
};

struct drm_trident_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define TRIDENT_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */

/* Submission is synchronous, so a buffer is idle once SUBMIT returns; the
 * wait exists for interface stability with an asynchronous engine path.
 */
struct drm_trident_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Command submission.
 *
 * The command stream is a sequence of packets, each starting with a header
 * dword built by TRIDENT_PKT().  The kernel validates the whole stream,
 * resolves buffer object references (indices into the bo list) into video
 * memory addresses, checks every access against the buffer bounds and then
 * translates the packets into graphics engine register writes.  Hardware
 * state is not preserved between submissions; a context packet must precede
 * any triangle.  Packets are host endian 32-bit words.
 */
#define TRIDENT_PKT(type, ndw)		((type) | ((ndw) << 16))
#define TRIDENT_PKT_TYPE(hdr)		((hdr) & 0xffff)
#define TRIDENT_PKT_NDW(hdr)		((hdr) >> 16)

#define TRIDENT_PKT_CONTEXT		0x1	/* struct drm_trident_pkt_context */
#define TRIDENT_PKT_TRI			0x2	/* n * 3 * struct drm_trident_vertex */
#define TRIDENT_PKT_FILL		0x3	/* struct drm_trident_pkt_fill */
#define TRIDENT_PKT_BLIT		0x4	/* struct drm_trident_pkt_blit */

#define TRIDENT_NO_BO			0xffffffff

/* Depth compare (the D3DCMP value minus one, as the engine takes it) */
#define TRIDENT_ZCMP_NEVER		0
#define TRIDENT_ZCMP_LESS		1
#define TRIDENT_ZCMP_EQUAL		2
#define TRIDENT_ZCMP_LEQUAL		3
#define TRIDENT_ZCMP_GREATER		4
#define TRIDENT_ZCMP_NOTEQUAL		5
#define TRIDENT_ZCMP_GEQUAL		6
#define TRIDENT_ZCMP_ALWAYS		7

#define TRIDENT_CTX_PERSPECTIVE		0x1	/* textured vertices carry W */
#define TRIDENT_CTX_MODULATE		0x2	/* texels modulated by the vertex colour */
#define TRIDENT_CTX_ZWRITE		0x4	/* depth writes, with a depth buffer */
#define TRIDENT_CTX_FLAGS		0x7

/*
 * Render target, depth buffer and texture of the following triangles.
 * Offsets are byte offsets inside the buffer objects and 8 byte aligned,
 * pitches are in bytes and multiples of 8.  The depth buffer holds 16 bit
 * values with the pixel pitch of the colour buffer (2 * color_pitch / cpp
 * bytes per line).  Textures are 2^log2_width x 2^log2_height texels of the
 * colour buffer's cpp, stored without padding.  Triangle vertices must lie
 * inside [0, width] x [0, height] of the render target.
 */
struct drm_trident_pkt_context {
	__u32 color_bo;
	__u32 color_offset;
	__u32 color_pitch;
	__u32 width;		/* 1..2048 */
	__u32 height;		/* 1..2048 */
	__u32 cpp;		/* 1, 2 or 4 */
	__u32 depth_bo;		/* TRIDENT_NO_BO without depth test */
	__u32 depth_offset;
	__u32 zfunc;		/* TRIDENT_ZCMP_*, ignored without depth buffer */
	__u32 tex_bo;		/* TRIDENT_NO_BO without texturing */
	__u32 tex_offset;
	__u32 tex_log2_width;	/* 0..10 */
	__u32 tex_log2_height;	/* 0..10 */
	__u32 flags;		/* TRIDENT_CTX_* */
};

/*
 * Triangle vertex, in the engine's fixed point formats:
 *  - x, y: window coordinates, unsigned 12.4
 *  - z: depth in [0, 1] scaled by 2^20 (depth buffer only)
 *  - argb: diffuse colour (untextured or TRIDENT_CTX_MODULATE)
 *  - u, v: texel coordinates (texture coordinate times texture size), 12.4,
 *    premultiplied by w with TRIDENT_CTX_PERSPECTIVE (textured only)
 *  - w: 1/w normalised per triangle into (0.5, 1] and scaled by 2^15
 *    (TRIDENT_CTX_PERSPECTIVE only)
 */
struct drm_trident_vertex {
	__u32 x, y;
	__u32 z;
	__u32 argb;
	__s32 u, v;
	__u32 w;
};

#define TRIDENT_VERTEX_DWORDS		7
#define TRIDENT_TRI_DWORDS		(3 * TRIDENT_VERTEX_DWORDS)

/* Solid fill of a rectangle */
struct drm_trident_pkt_fill {
	__u32 bo;
	__u32 offset;
	__u32 pitch;		/* bytes */
	__u32 cpp;		/* 1, 2 or 4 */
	__u32 x, y;
	__u32 width, height;	/* x + width, y + height <= 2048 */
	__u32 color;
};

/* Screen to screen copy, source and destination may overlap */
struct drm_trident_pkt_blit {
	__u32 src_bo;
	__u32 src_offset;
	__u32 src_pitch;	/* bytes */
	__u32 dst_bo;
	__u32 dst_offset;
	__u32 dst_pitch;	/* bytes */
	__u32 cpp;		/* 1, 2 or 4 */
	__u32 src_x, src_y;
	__u32 dst_x, dst_y;
	__u32 width, height;
};

#define TRIDENT_SUBMIT_BO_READ		0x1
#define TRIDENT_SUBMIT_BO_WRITE		0x2

struct drm_trident_submit_bo {
	__u32 handle;
	__u32 flags;		/* TRIDENT_SUBMIT_BO_* */
};

struct drm_trident_submit {
	__u64 bos;		/* struct drm_trident_submit_bo array */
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
struct drm_trident_fb_reserve {
	__u64 size;
	__u32 handle;		/* out */
	__u32 pad;
};

/* DRM master only: exclusive MMIO engine access for the display driver,
 * command submission is stalled until released or the file is closed.
 */
#define TRIDENT_ENGINE_ACQUIRE		1
#define TRIDENT_ENGINE_RELEASE		2

struct drm_trident_engine {
	__u32 op;
	__u32 pad;
};

#if defined(__cplusplus)
}
#endif

#endif
