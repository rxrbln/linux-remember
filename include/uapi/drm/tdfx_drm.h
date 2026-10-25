/* SPDX-License-Identifier: MIT */
/*
 * Public header for the 3dfx Voodoo Banshee / Voodoo3 / Voodoo4/5 render
 * driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The command FIFO packet formats and register layout follow the Glide3
 * h3/h5 sources and the xf86-video-tdfx X driver.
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

#ifndef __TDFX_DRM_H__
#define __TDFX_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_TDFX_GETPARAM	0x00
#define DRM_TDFX_GEM_CREATE	0x01
#define DRM_TDFX_GEM_MMAP	0x02
#define DRM_TDFX_GEM_WAIT	0x03
#define DRM_TDFX_SUBMIT		0x04
#define DRM_TDFX_FB_RESERVE	0x05
#define DRM_TDFX_ENGINE		0x06

#define DRM_IOCTL_TDFX_GETPARAM	  DRM_IOWR(DRM_COMMAND_BASE + DRM_TDFX_GETPARAM, struct drm_tdfx_getparam)
#define DRM_IOCTL_TDFX_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_TDFX_GEM_CREATE, struct drm_tdfx_gem_create)
#define DRM_IOCTL_TDFX_GEM_MMAP	  DRM_IOWR(DRM_COMMAND_BASE + DRM_TDFX_GEM_MMAP, struct drm_tdfx_gem_mmap)
#define DRM_IOCTL_TDFX_GEM_WAIT	  DRM_IOW(DRM_COMMAND_BASE + DRM_TDFX_GEM_WAIT, struct drm_tdfx_gem_wait)
#define DRM_IOCTL_TDFX_SUBMIT	  DRM_IOW(DRM_COMMAND_BASE + DRM_TDFX_SUBMIT, struct drm_tdfx_submit)
#define DRM_IOCTL_TDFX_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_TDFX_FB_RESERVE, struct drm_tdfx_fb_reserve)
#define DRM_IOCTL_TDFX_ENGINE	  DRM_IOW(DRM_COMMAND_BASE + DRM_TDFX_ENGINE, struct drm_tdfx_engine)

#define TDFX_PARAM_CHIP		1	/* TDFX_CHIP_* */
#define TDFX_PARAM_DEVICE_ID	2	/* PCI device id */
#define TDFX_PARAM_VRAM_SIZE	3	/* bytes of video memory of the driven chip */
#define TDFX_PARAM_NUM_TMUS	4	/* texture units, 1 or 2 */
#define TDFX_PARAM_APERTURE_SWIZZLE 5	/* TDFX_SWIZZLE_* of CPU accesses to video memory */
#define TDFX_PARAM_NUM_CHIPS	6	/* chips on the board, only the first one is driven */
#define TDFX_PARAM_FIFO_AGP	7	/* 1 if the command FIFO lives in AGP memory */
#define TDFX_PARAM_MAX_SUBMIT	8	/* bytes of one command stream */
#define TDFX_PARAM_FLIP		9	/* 1 with TDFX_PKT_FLIP and TDFX_GEM_SCANOUT */
#define TDFX_PARAM_VRAM_AVAIL	10	/* VRAM_SIZE minus pinned buffers (display, ring) */

#define TDFX_CHIP_BANSHEE	1	/* Voodoo Banshee, one TMU, 16 bpp */
#define TDFX_CHIP_VOODOO3	2	/* Avenger: Voodoo3, Velocity */
#define TDFX_CHIP_VSA100	3	/* Napalm: Voodoo4, Voodoo5 */

/*
 * Byte order of CPU accesses to video memory.
 *
 * The display driver may enable byte swizzling of the linear frame buffer
 * aperture on big-endian hosts.  With TDFX_SWIZZLE_BYTE the bytes of every
 * 32-bit word written through the aperture are reversed, with
 * TDFX_SWIZZLE_WORD the 16-bit halves are exchanged afterwards; both
 * together swap the bytes of each 16-bit half.  Video memory itself holds
 * little-endian data.  Buffer mappings and the kernel are subject to the
 * same setting.
 */
#define TDFX_SWIZZLE_BYTE	0x1
#define TDFX_SWIZZLE_WORD	0x2

struct drm_tdfx_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define TDFX_GEM_DOMAIN_VRAM	0x0	/* GPU usable, evicted to system memory */
#define TDFX_GEM_DOMAIN_SYSTEM	0x1	/* CPU only staging memory */
#define TDFX_GEM_SCANOUT	0x2	/* pinned in video memory for display, DRM master only */
#define TDFX_GEM_TOPDOWN	0x4	/* placed from the top of video memory, away
					 * from the color buffers (depth, alpha) */

struct drm_tdfx_gem_create {
	__u64 size;
	__u32 flags;		/* TDFX_GEM_DOMAIN_* */
	__u32 handle;		/* out */
};

struct drm_tdfx_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define TDFX_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define TDFX_GEM_WAIT_READ	0x2	/* CPU only reads, wait for GPU writes */

struct drm_tdfx_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Command submission.
 *
 * The command stream is a sequence of packets, each starting with a header
 * built by TDFX_PKT().  Hardware state is not preserved between
 * submissions.
 *
 * TDFX_PKT_HW carries command FIFO packets of the 3D engine as documented
 * for Glide3: type 1 (register writes, at most TDFX_PKT1_MAX_WORDS), type 4
 * (masked register writes, no padding words) and type 3 (triangle setup
 * vertices).  All register numbers are dword indices into the 3D register
 * space, the chip field selects the FBI (1), TMU0 (2), TMU1 (4) or all
 * units (0).  Only the TDFX_REG_* registers below may be written:
 *
 * - colBufferAddr, auxBufferAddr and texBaseAddr hold byte offsets into a
 *   buffer object and need a struct drm_tdfx_reloc naming the dword.  The
 *   texBaseAddr offset is signed and points at the 256x256 level of the
 *   mip map chain as computed by Glide (_grTexCalcBaseAddress), multiple
 *   base addresses and compressed textures are not supported.
 * - Buffers are linear (no tiled bit in the strides); rectangle clipping is
 *   always enabled and the y origin is the top of the buffer.
 * - Before a triangle packet or fastfillCMD the color buffer, its stride,
 *   the clip rectangle and fbzMode (and renderMode on VSA-100) must have
 *   been written in this submission, the aux buffer and stride too when
 *   fbzMode or stencilMode use it, and with texture mapping enabled the
 *   textureMode, tLOD and texBaseAddr of every TMU.  The clip rectangle
 *   must lie inside all buffers drawn to, the texture mip levels selected
 *   by tLOD inside the texture buffer.
 * - With the alpha planes enabled (fbzMode bit 18) and no depth buffering
 *   Banshee and Voodoo3 keep one byte of destination alpha per pixel in the
 *   aux buffer.
 *
 * The kernel splits the stream into separately executed batches where the
 * 2D engine (TDFX_PKT_BLIT) and the 3D engine alternate.
 */
#define TDFX_PKT(type, ndw)	((type) | ((ndw) << 8))
#define TDFX_PKT_TYPE(hdr)	((hdr) & 0xff)
#define TDFX_PKT_NDW(hdr)	((hdr) >> 8)

#define TDFX_PKT_HW		0x1	/* ndw dwords of command FIFO packets */
#define TDFX_PKT_BLIT		0x2	/* struct drm_tdfx_pkt_blit */
#define TDFX_PKT_FLIP		0x3	/* struct drm_tdfx_pkt_flip, DRM master only */

#define TDFX_PKT1_MAX_WORDS	64

/* 3D registers accepted in TDFX_PKT_HW, dword indices */
#define TDFX_REG_FBZCOLORPATH	0x041
#define TDFX_REG_FOGMODE	0x042
#define TDFX_REG_ALPHAMODE	0x043
#define TDFX_REG_FBZMODE	0x044
#define TDFX_REG_CLIPLEFTRIGHT	0x046
#define TDFX_REG_CLIPBOTTOMTOP	0x047
#define TDFX_REG_NOPCMD		0x048
#define TDFX_REG_FASTFILLCMD	0x049
#define TDFX_REG_FOGCOLOR	0x04b
#define TDFX_REG_ZACOLOR	0x04c
#define TDFX_REG_CHROMAKEY	0x04d
#define TDFX_REG_CHROMARANGE	0x04e
#define TDFX_REG_STIPPLE	0x050
#define TDFX_REG_COLOR0		0x051
#define TDFX_REG_COLOR1		0x052
#define TDFX_REG_FOGTABLE	0x058	/* 32 registers */
#define TDFX_REG_RENDERMODE	0x078	/* VSA-100 */
#define TDFX_REG_STENCILMODE	0x079	/* VSA-100 */
#define TDFX_REG_STENCILOP	0x07a	/* VSA-100 */
#define TDFX_REG_COLBUFFERADDR	0x07b
#define TDFX_REG_COLBUFFERSTRIDE 0x07c
#define TDFX_REG_AUXBUFFERADDR	0x07d
#define TDFX_REG_AUXBUFFERSTRIDE 0x07e
#define TDFX_REG_COMBINEMODE	0x082	/* VSA-100 */
#define TDFX_REG_SSETUPMODE	0x098
#define TDFX_REG_TEXTUREMODE	0x0c0
#define TDFX_REG_TLOD		0x0c1
#define TDFX_REG_TDETAIL	0x0c2
#define TDFX_REG_TEXBASEADDR	0x0c3
#define TDFX_REG_NCCTABLE0	0x0c9	/* 12 registers */
#define TDFX_REG_NCCTABLE1	0x0d5	/* 12 registers */

#define TDFX_CHIP_FIELD_FBI	0x1
#define TDFX_CHIP_FIELD_TMU0	0x2
#define TDFX_CHIP_FIELD_TMU1	0x4

/* Screen to screen copy by the 2D engine, pitches in bytes, linear only */
struct drm_tdfx_pkt_blit {
	__u32 src_bo;
	__u32 src_offset;
	__u32 src_pitch;
	__u32 dst_bo;
	__u32 dst_offset;
	__u32 dst_pitch;
	__u32 cpp;		/* 1, 2, 3 or 4 */
	__u32 src_x, src_y;
	__u32 dst_x, dst_y;
	__u32 width, height;
};

/*
 * Show a scanout buffer object (TDFX_GEM_SCANOUT or the FB_RESERVE area)
 * through the video overlay: leftOverlayBuf and swapbufferCMD are queued
 * behind the preceding rendering.  interval 0 swaps at once, n swaps at the
 * n-th vertical retrace; without triple buffering (dramInit1) the 3D engine
 * waits for the swap.  The X driver programs the overlay window, format
 * and stride; pitch and height bound the displayed area.
 */
struct drm_tdfx_pkt_flip {
	__u32 bo;
	__u32 offset;
	__u32 pitch;
	__u32 height;
	__u32 interval;		/* 0 ... 256 */
	__u32 pad;
};

#define TDFX_NO_BO		0xffffffff

#define TDFX_SUBMIT_BO_READ	0x1
#define TDFX_SUBMIT_BO_WRITE	0x2

struct drm_tdfx_submit_bo {
	__u32 handle;
	__u32 flags;		/* TDFX_SUBMIT_BO_* */
};

/* The dword at offset is a byte offset into buffer bo, sorted by offset */
struct drm_tdfx_reloc {
	__u32 offset;		/* dword index into the command stream */
	__u32 bo;		/* index into the bo list */
};

struct drm_tdfx_submit {
	__u64 bos;		/* struct drm_tdfx_submit_bo array */
	__u64 cmds;		/* packet stream */
	__u64 relocs;		/* struct drm_tdfx_reloc array */
	__u32 nr_bos;
	__u32 cmds_size;	/* bytes */
	__u32 nr_relocs;
	__u32 flags;		/* must be zero */
};

/* DRM master only: pin the scanout area at the start of video memory for
 * the display driver, replacing the console reservation made at load.
 * Released by a request with size 0 or when the file is closed.
 */
struct drm_tdfx_fb_reserve {
	__u64 size;
	__u32 handle;		/* out */
	__u32 pad;
};

/* DRM master only: exclusive engine access for the 2D display driver,
 * which then installs its own command FIFO.  Command submission is stalled
 * until released or the file is closed.
 */
#define TDFX_ENGINE_ACQUIRE	1
#define TDFX_ENGINE_RELEASE	2

struct drm_tdfx_engine {
	__u32 op;
	__u32 pad;
};

#if defined(__cplusplus)
}
#endif

#endif
