/* SPDX-License-Identifier: MIT */
/*
 * Copyright 1998-2003 VIA Technologies, Inc. All Rights Reserved.
 * Copyright 2001-2003 S3 Graphics, Inc. All Rights Reserved.
 * Copyright 2026 René Rebe <rene@exactco.de>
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
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT. IN NO EVENT SHALL
 * VIA, S3 GRAPHICS, AND/OR ITS SUPPLIERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 *
 * GEM/TTM based DRI2 interface of the UniChrome 3D engine (driver 3.x).
 */
#ifndef _VIA_DRM_H_
#define _VIA_DRM_H_

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_VIA_GETPARAM	0x00
#define DRM_VIA_GEM_CREATE	0x01
#define DRM_VIA_GEM_MMAP	0x02
#define DRM_VIA_GEM_WAIT	0x03
#define DRM_VIA_SUBMIT		0x04
#define DRM_VIA_FB_RESERVE	0x05
#define DRM_VIA_ENGINE		0x06

#define DRM_IOCTL_VIA_GETPARAM	 DRM_IOWR(DRM_COMMAND_BASE + DRM_VIA_GETPARAM, struct drm_via_getparam)
#define DRM_IOCTL_VIA_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_VIA_GEM_CREATE, struct drm_via_gem_create)
#define DRM_IOCTL_VIA_GEM_MMAP	 DRM_IOWR(DRM_COMMAND_BASE + DRM_VIA_GEM_MMAP, struct drm_via_gem_mmap)
#define DRM_IOCTL_VIA_GEM_WAIT	 DRM_IOW(DRM_COMMAND_BASE + DRM_VIA_GEM_WAIT, struct drm_via_gem_wait)
#define DRM_IOCTL_VIA_SUBMIT	 DRM_IOW(DRM_COMMAND_BASE + DRM_VIA_SUBMIT, struct drm_via_submit)
#define DRM_IOCTL_VIA_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_VIA_FB_RESERVE, struct drm_via_fb_reserve)
#define DRM_IOCTL_VIA_ENGINE	 DRM_IOW(DRM_COMMAND_BASE + DRM_VIA_ENGINE, struct drm_via_engine)

#define VIA_PARAM_CHIP_ID	1	/* PCI device ID of the graphics function */
#define VIA_PARAM_CHIP_REV	2	/* chip revision */
#define VIA_PARAM_VRAM_SIZE	3	/* bytes of video memory */
#define VIA_PARAM_AGP_SIZE	4	/* bytes of AGP memory for textures, 0 without */
#define VIA_PARAM_AGP_DMA	5	/* 1: commands fetched over AGP, 0: MMIO */
#define VIA_PARAM_HC_MAX	6	/* max payload bytes of one VIA_PKT_HC */
#define VIA_PARAM_VRAM_AVAIL	7	/* VRAM_SIZE minus the pinned scanout and fence page */

struct drm_via_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define VIA_GEM_DOMAIN_VRAM	0x0	/* GPU usable, evicted to system memory */
#define VIA_GEM_DOMAIN_SYSTEM	0x1	/* CPU only staging memory */

struct drm_via_gem_create {
	__u64 size;
	__u32 flags;		/* VIA_GEM_DOMAIN_* */
	__u32 handle;		/* out */
};

struct drm_via_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define VIA_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define VIA_GEM_WAIT_READ	0x2	/* CPU only reads, wait for GPU writes */

struct drm_via_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Byte order.
 * Packets are host endian 32-bit words, the kernel converts them for the
 * engine.  Video and AGP memory hold little-endian data, there is no
 * aperture byte swapping.
 */

/*
 * Command submission.
 * The command stream is a sequence of packets, each starting with a header
 * dword built by VIA_PKT().  Buffer objects are referenced by their index in
 * the bo list; the kernel owns all memory addresses and locations of the 3D
 * and 2D engine and validates every access against the buffer bounds.
 * Hardware state is not preserved between submissions: a surface packet
 * must precede rendering, texture units not set up in a submission sample
 * a kernel owned dummy image.
 */
#define VIA_PKT(type, ndw)	((type) | ((ndw) << 16))
#define VIA_PKT_TYPE(hdr)	((hdr) & 0xffff)
#define VIA_PKT_NDW(hdr)	((hdr) >> 16)

#define VIA_PKT_SURFACE		0x1	/* struct drm_via_pkt_surface */
#define VIA_PKT_CLIP		0x2	/* struct drm_via_pkt_clip */
#define VIA_PKT_TEXTURE		0x3	/* struct drm_via_pkt_texture */
#define VIA_PKT_HC		0x4	/* 3D engine command stream, ndw dwords */
#define VIA_PKT_CLEAR		0x5	/* struct drm_via_pkt_clear */
#define VIA_PKT_BLIT		0x6	/* struct drm_via_pkt_blit */

#define VIA_NO_BO		0xffffffff

/* Maximum render target and clip coordinates of the 3D engine */
#define VIA_MAX_SURFACE		2048
#define VIA_MAX_CLIP		2047

/*
 * Render target.  Pitches are in bytes, multiples of 16; offsets inside the
 * buffer objects multiples of 64.  color_format holds the HC_HDBFM_* bits
 * 22:16 of HDBFM, depth_format the HZWBType bits 23:20 and 17:16.  Without
 * a depth buffer stray depth accesses go to the color buffer, which then
 * needs at least the size of the depth format.  Resets the clip rectangle
 * to the surface.
 */
struct drm_via_pkt_surface {
	__u32 color_bo;
	__u32 color_offset;
	__u32 color_pitch;
	__u32 color_format;
	__u32 depth_bo;		/* VIA_NO_BO without depth buffer */
	__u32 depth_offset;
	__u32 depth_pitch;
	__u32 depth_format;
	__u32 width;
	__u32 height;
};

/* 3D clip rectangle, exclusive x2/y2, at most VIA_MAX_CLIP */
struct drm_via_pkt_clip {
	__u32 x1, y1;
	__u32 x2, y2;
};

/*
 * Texture image of unit 0 or 1.  The levels are programmed as hardware
 * levels 0..levels-1, offsets are multiples of 32 bytes, pitches 32 bytes
 * to 8 KiB.  format holds the HC_HTXnFM_* bits 23:16, the kernel adds the
 * memory location.  l0os holds the level 0 offset bits 21:12 of HTXnL0OS.
 */
#define VIA_MAX_TEX_LEVELS	10

struct drm_via_tex_level {
	__u32 offset;
	__u32 pitch_log2;
	__u32 width_log2;
	__u32 height_log2;
};

struct drm_via_pkt_texture {
	__u32 unit;
	__u32 bo;
	__u32 format;
	__u32 levels;
	__u32 l0os;
	__u32 pad;
	struct drm_via_tex_level level[VIA_MAX_TEX_LEVELS];
};

/*
 * Raw 3D engine commands (VIA_PKT_HC): HALCYON_HEADER2 sections of the
 * parameter types 00h (command and vertex data), 01h (attributes other than
 * texture), 02h (texture attributes of unit 0/1 and texture general) and
 * 03h with the stipple sub type.  Each section starts at an even dword
 * offset of the payload, primitive lists end on an even dword offset (a
 * repeated fire command pads), the payload has an even length.  Address,
 * format, location and clip registers are rejected, they are set up by the
 * surface, clip and texture packets.
 */

/* Solid fill by the 2D engine; write_mask bit n enables byte n of a pixel,
 * partial masks are only supported for 4 byte pixels.
 */
struct drm_via_pkt_clear {
	__u32 bo;
	__u32 offset;
	__u32 pitch;		/* bytes */
	__u32 cpp;		/* 2 or 4 */
	__u32 x, y;
	__u32 width, height;
	__u32 value;
	__u32 write_mask;
};

/* Screen to screen copy by the 2D engine, source and destination may overlap */
struct drm_via_pkt_blit {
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
};

#define VIA_SUBMIT_BO_READ	0x1
#define VIA_SUBMIT_BO_WRITE	0x2

struct drm_via_submit_bo {
	__u32 handle;
	__u32 flags;		/* VIA_SUBMIT_BO_* */
};

struct drm_via_submit {
	__u64 bos;		/* struct drm_via_submit_bo array */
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
struct drm_via_fb_reserve {
	__u64 size;
	__u32 handle;		/* out */
	__u32 pad;
};

/* DRM master only: exclusive MMIO engine access for the display driver,
 * command submission is stalled until released or the file is closed.  The
 * command regulator is stopped while the engine is held, its AGP and
 * virtual queue setup may be changed by the owner.
 */
#define VIA_ENGINE_ACQUIRE	1
#define VIA_ENGINE_RELEASE	2

struct drm_via_engine {
	__u32 op;
	__u32 pad;
};

#if defined(__cplusplus)
}
#endif

#endif /* _VIA_DRM_H_ */
