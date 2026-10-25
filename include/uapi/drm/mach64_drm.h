/* mach64_drm.h -- Public header for the mach64 driver -*- linux-c -*-
 * Created: Thu Nov 30 20:04:32 2000 by gareth@valinux.com
 */
/*
 * Copyright 2000 Gareth Hughes
 * Copyright 2002 Frank C. Earl
 * Copyright 2002-2003 Leif Delgass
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
 * THE COPYRIGHT OWNER(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors:
 *    Gareth Hughes <gareth@valinux.com>
 *    Frank C. Earl <fearl@airmail.net>
 *    Leif Delgass <ldelgass@retinalburn.net>
 *
 * GEM/TTM based DRI2 interface (driver version 3.x):
 *    René Rebe <rene@exactco.de>
 */

#ifndef __MACH64_DRM_H__
#define __MACH64_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_MACH64_GETPARAM	0x00
#define DRM_MACH64_GEM_CREATE	0x01
#define DRM_MACH64_GEM_MMAP	0x02
#define DRM_MACH64_GEM_WAIT	0x03
#define DRM_MACH64_SUBMIT	0x04
#define DRM_MACH64_FB_RESERVE	0x05
#define DRM_MACH64_ENGINE	0x06

#define DRM_IOCTL_MACH64_GETPARAM   DRM_IOWR(DRM_COMMAND_BASE + DRM_MACH64_GETPARAM, struct drm_mach64_getparam)
#define DRM_IOCTL_MACH64_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_MACH64_GEM_CREATE, struct drm_mach64_gem_create)
#define DRM_IOCTL_MACH64_GEM_MMAP   DRM_IOWR(DRM_COMMAND_BASE + DRM_MACH64_GEM_MMAP, struct drm_mach64_gem_mmap)
#define DRM_IOCTL_MACH64_GEM_WAIT   DRM_IOW(DRM_COMMAND_BASE + DRM_MACH64_GEM_WAIT, struct drm_mach64_gem_wait)
#define DRM_IOCTL_MACH64_SUBMIT     DRM_IOW(DRM_COMMAND_BASE + DRM_MACH64_SUBMIT, struct drm_mach64_submit)
#define DRM_IOCTL_MACH64_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_MACH64_FB_RESERVE, struct drm_mach64_fb_reserve)
#define DRM_IOCTL_MACH64_ENGINE     DRM_IOW(DRM_COMMAND_BASE + DRM_MACH64_ENGINE, struct drm_mach64_engine)

#define MACH64_PARAM_CHIP_ID		1	/* PCI device ID */
#define MACH64_PARAM_VRAM_SIZE		2	/* bytes of video memory */
#define MACH64_PARAM_VERTEX_MAX		3	/* max payload bytes of one vertex packet */
#define MACH64_PARAM_AGP_SIZE		4	/* bytes of AGP memory for textures, 0 without */
#define MACH64_PARAM_APERTURE_SWAP	5	/* aperture byte swap unit: 0, 2 or 4 bytes */
#define MACH64_PARAM_TEX_LEVELS		6	/* levels of MACH64_PKT_TEXTURE_MIP */
#define MACH64_PARAM_VRAM_AVAIL		7	/* VRAM_SIZE minus the scanout reservation */

struct drm_mach64_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define MACH64_GEM_DOMAIN_VRAM		0x0	/* GPU usable, evicted to system memory */
#define MACH64_GEM_DOMAIN_SYSTEM	0x1	/* CPU only staging memory */

struct drm_mach64_gem_create {
	__u64 size;
	__u32 flags;		/* MACH64_GEM_DOMAIN_* */
	__u32 handle;		/* out */
};

struct drm_mach64_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define MACH64_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define MACH64_GEM_WAIT_READ	0x2	/* CPU only reads, wait for GPU writes */

struct drm_mach64_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/* Pixel formats of render targets, textures, clears and blits (the
 * datatypes of DP_PIX_WIDTH).  Render targets, clears and blits use
 * ARGB1555, RGB565 or ARGB8888; depth buffers are 16-bit and cleared as
 * RGB565.
 */
#define MACH64_DATATYPE_ARGB1555	3
#define MACH64_DATATYPE_RGB565		4
#define MACH64_DATATYPE_ARGB8888	6
#define MACH64_DATATYPE_RGB332		7
#define MACH64_DATATYPE_VYUY422		11
#define MACH64_DATATYPE_YVYU422		12
#define MACH64_DATATYPE_ARGB4444	15

/*
 * Byte order.
 *
 * Packet headers and packet structures are host endian 32-bit words.  The
 * payload of a vertex packet is a register write stream in the little-endian
 * format fetched by the GUI bus master, independent of the host byte order.
 * CPU mappings of buffers in video memory go through the little-endian frame
 * buffer aperture, whose byte swapping is reported as
 * MACH64_PARAM_APERTURE_SWAP (normally 0).  Buffers only used as textures may
 * be placed in AGP memory, which is not swapped; this is only done while no
 * aperture swapping is active, so the CPU view of a buffer does not depend on
 * its placement.
 */

/*
 * Command submission.
 *
 * The command stream is a sequence of packets, each starting with a header
 * dword built by MACH64_PKT().  The kernel translates the packets into
 * register write streams for the GUI bus master, resolves buffer object
 * references (indices into the bo list) into video or AGP memory addresses
 * and validates all accesses against the buffer bounds.  Hardware state is
 * not preserved between submissions; a context packet must precede any
 * rendering.  A context packet resets the clip rectangle to the full render
 * target and disables texturing until the next texture packet.
 */
#define MACH64_PKT(type, ndw)	((type) | ((ndw) << 16))
#define MACH64_PKT_TYPE(hdr)	((hdr) & 0xffff)
#define MACH64_PKT_NDW(hdr)	((hdr) >> 16)

#define MACH64_PKT_CONTEXT	0x1	/* struct drm_mach64_pkt_context */
#define MACH64_PKT_TEXTURE	0x2	/* struct drm_mach64_pkt_texture */
#define MACH64_PKT_CLIP		0x3	/* struct drm_mach64_pkt_clip */
#define MACH64_PKT_VERTEX	0x4	/* setup engine register writes, ndw dwords */
#define MACH64_PKT_CLEAR	0x5	/* struct drm_mach64_pkt_clear */
#define MACH64_PKT_BLIT		0x6	/* struct drm_mach64_pkt_blit */
#define MACH64_PKT_TEXTURE_MIP	0x7	/* struct drm_mach64_pkt_texture_mip */

#define MACH64_NO_BO		0xffffffff

/* Render target and 3D state.  Offsets are byte offsets inside the buffer
 * objects (multiples of 8), pitches are in pixels (multiples of 8, at most
 * 4088, the x range of the engine is 4096 pixels).  The
 * register values are masked to the bits not affecting memory accesses,
 * DP_PIX_WIDTH, DP_SRC and DST_CNTL are programmed by the kernel.
 */
struct drm_mach64_pkt_context {
	__u32 color_bo;
	__u32 color_offset;
	__u32 color_pitch;
	__u32 color_format;	/* MACH64_DATATYPE_* */
	__u32 depth_bo;		/* MACH64_NO_BO without depth buffer */
	__u32 depth_offset;
	__u32 depth_pitch;
	__u32 width;
	__u32 height;
	__u32 z_cntl;
	__u32 alpha_tst_cntl;
	__u32 scale_3d_cntl;
	__u32 setup_cntl;
	__u32 dp_mix;
	__u32 dp_write_mask;
	__u32 dp_fog_clr;
};

/* One level texture images with a pitch of their width */
struct drm_mach64_tex_unit {
	__u32 bo;		/* MACH64_NO_BO for an unused unit */
	__u32 offset;		/* bytes, multiple of 8 */
	__u32 format;		/* MACH64_DATATYPE_* */
	__u32 log2_width;	/* <= 10 */
	__u32 log2_height;	/* <= 10 */
};

/* Primary and secondary (composite) texture.  Both are fetched from the
 * same memory, TEX_SRC_AGP and TEX_CACHE_FLUSH of tex_cntl are set by the
 * kernel, tiling and VQ compression are not supported.
 */
struct drm_mach64_pkt_texture {
	__u32 tex_cntl;
	__u32 pad;
	struct drm_mach64_tex_unit unit[2];
};

/* Texture packet with a mipmap chain for the primary texture.  Level n has
 * the log2 sizes of unit[0] reduced by n (at least 0) and a pitch of its
 * width, level_offset[0] equals unit[0].offset.  At most one level per log2
 * of the larger dimension; the engine samples the smaller levels from the
 * last one given.
 */
#define MACH64_TEX_MAX_LEVELS	11

struct drm_mach64_pkt_texture_mip {
	struct drm_mach64_pkt_texture tex;
	__u32 levels;		/* 1 ... MACH64_TEX_MAX_LEVELS */
	__u32 level_offset[MACH64_TEX_MAX_LEVELS];	/* bytes, multiples of 8 */
};

/* Scissor rectangle for following vertex packets, exclusive x2/y2 */
struct drm_mach64_pkt_clip {
	__u32 x1, y1;
	__u32 x2, y2;
};

/* Solid fill, also used for depth buffers */
struct drm_mach64_pkt_clear {
	__u32 bo;
	__u32 offset;
	__u32 pitch;		/* pixels */
	__u32 format;		/* MACH64_DATATYPE_* */
	__u32 x, y;
	__u32 width, height;
	__u32 value;
	__u32 write_mask;
};

/* Screen to screen copy, source and destination may overlap */
struct drm_mach64_pkt_blit {
	__u32 src_bo;
	__u32 src_offset;
	__u32 src_pitch;	/* pixels */
	__u32 dst_bo;
	__u32 dst_offset;
	__u32 dst_pitch;	/* pixels */
	__u32 format;		/* MACH64_DATATYPE_* */
	__u32 src_x, src_y;
	__u32 dst_x, dst_y;
	__u32 width, height;
	__u32 write_mask;
};

#define MACH64_SUBMIT_BO_READ	0x1
#define MACH64_SUBMIT_BO_WRITE	0x2

struct drm_mach64_submit_bo {
	__u32 handle;
	__u32 flags;		/* MACH64_SUBMIT_BO_* */
};

struct drm_mach64_submit {
	__u64 bos;		/* struct drm_mach64_submit_bo array */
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
struct drm_mach64_fb_reserve {
	__u64 size;
	__u32 handle;		/* out */
	__u32 pad;
};

/* DRM master only: exclusive MMIO engine access for the 2D display driver,
 * command submission is stalled until released or the file is closed.  On
 * acquire the engine is idle and bus mastering is stopped.
 */
#define MACH64_ENGINE_ACQUIRE	1
#define MACH64_ENGINE_RELEASE	2

struct drm_mach64_engine {
	__u32 op;
	__u32 pad;
};

#if defined(__cplusplus)
}
#endif

#endif
