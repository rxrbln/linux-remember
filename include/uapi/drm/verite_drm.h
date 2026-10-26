/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * Public header of the Rendition Verite (V1000, V2000/V2100/V2200) render
 * driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#ifndef __VERITE_DRM_H__
#define __VERITE_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_VERITE_GETPARAM	0x00
#define DRM_VERITE_GEM_CREATE	0x01
#define DRM_VERITE_GEM_MMAP	0x02
#define DRM_VERITE_GEM_WAIT	0x03
#define DRM_VERITE_SUBMIT	0x04
#define DRM_VERITE_FB_RESERVE	0x05
#define DRM_VERITE_ENGINE	0x06

#define DRM_IOCTL_VERITE_GETPARAM   DRM_IOWR(DRM_COMMAND_BASE + DRM_VERITE_GETPARAM, struct drm_verite_getparam)
#define DRM_IOCTL_VERITE_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_VERITE_GEM_CREATE, struct drm_verite_gem_create)
#define DRM_IOCTL_VERITE_GEM_MMAP   DRM_IOWR(DRM_COMMAND_BASE + DRM_VERITE_GEM_MMAP, struct drm_verite_gem_mmap)
#define DRM_IOCTL_VERITE_GEM_WAIT   DRM_IOW(DRM_COMMAND_BASE + DRM_VERITE_GEM_WAIT, struct drm_verite_gem_wait)
#define DRM_IOCTL_VERITE_SUBMIT     DRM_IOW(DRM_COMMAND_BASE + DRM_VERITE_SUBMIT, struct drm_verite_submit)
#define DRM_IOCTL_VERITE_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_VERITE_FB_RESERVE, struct drm_verite_fb_reserve)
#define DRM_IOCTL_VERITE_ENGINE     DRM_IOW(DRM_COMMAND_BASE + DRM_VERITE_ENGINE, struct drm_verite_engine)

#define VERITE_PARAM_CHIP_ID		1	/* PCI device ID */
#define VERITE_PARAM_CHIP_REV		2	/* PCI revision */
#define VERITE_PARAM_VRAM_SIZE		3	/* bytes of local memory */
#define VERITE_PARAM_VRAM_AVAIL		4	/* VRAM_SIZE minus pinned buffers */
#define VERITE_PARAM_MAX_SUBMIT		5	/* max bytes of one command stream */
#define VERITE_PARAM_APERTURE_SWAP	6	/* MemEndian mode of CPU mappings, see below */
#define VERITE_PARAM_3D			7	/* 1: the chip has the triangle engine (V2x00) */

struct drm_verite_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define VERITE_GEM_DOMAIN_VRAM		0x0	/* GPU usable, evicted to system memory */
#define VERITE_GEM_DOMAIN_SYSTEM	0x1	/* CPU only staging memory */

struct drm_verite_gem_create {
	__u64 size;
	__u32 flags;		/* VERITE_GEM_DOMAIN_* */
	__u32 handle;		/* out */
};

struct drm_verite_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define VERITE_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define VERITE_GEM_WAIT_READ	0x2	/* CPU only reads, wait for GPU writes */

struct drm_verite_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Byte order.
 *
 * The engine is big-endian: in local memory the most significant byte of a
 * word, and the left (lower x) pixel of a 16 or 8 bit pair, comes first.
 * CPU mappings of video memory go through the aperture with the MemEndian
 * byte swap the display driver set up (VERITE_PARAM_APERTURE_SWAP):
 *   0  none: a 32 bit word reads as the engine word
 *   1  bytes 3<->0, 2<->1: byte addresses equal on both sides
 *   2  bytes 3<->2, 1<->0
 *   3  half words 3,2<->1,0: 16 bit pixel addresses equal on both sides
 * Packets and vertex data are host endian 32-bit words.
 */

/*
 * Formats: render targets and textures use the pixel engine codes (spec
 * table 4.1/4.5): 1 RGB332, 2 I8, 3 A8, 4 RGB565, 5 ARGB4444, 6 ARGB1555,
 * 8-10 4 bit palettised (565/4444/1555), 12 ARGB8888, 13 YCrCb 4:2:2.
 */
#define VERITE_FMT_RGB332	1
#define VERITE_FMT_I8		2
#define VERITE_FMT_A8		3
#define VERITE_FMT_RGB565	4
#define VERITE_FMT_ARGB4444	5
#define VERITE_FMT_ARGB1555	6
#define VERITE_FMT_PAL4_565	8
#define VERITE_FMT_PAL4_4444	9
#define VERITE_FMT_PAL4_1555	10
#define VERITE_FMT_ARGB8888	12
#define VERITE_FMT_YCRCB422	13

/*
 * Command submission.
 *
 * The command stream is a sequence of packets, each starting with a header
 * dword built by VERITE_PKT().  The kernel translates the packets into the
 * microcode command stream, resolves buffer object references (indices into
 * the bo list) into local memory addresses and validates all accesses
 * against the buffer bounds.  Hardware state is not preserved between
 * submissions: a context packet must precede any drawing.
 */
#define VERITE_PKT(type, ndw)	((type) | ((ndw) << 16))
#define VERITE_PKT_TYPE(hdr)	((hdr) & 0xffff)
#define VERITE_PKT_NDW(hdr)	((hdr) >> 16)

#define VERITE_PKT_CONTEXT	0x1	/* struct drm_verite_pkt_context */
#define VERITE_PKT_TEXTURE	0x2	/* struct drm_verite_pkt_texture */
#define VERITE_PKT_SCISSOR	0x3	/* struct drm_verite_pkt_scissor */
#define VERITE_PKT_TRIANGLES	0x4	/* format dword, then 3 vertices per triangle */
#define VERITE_PKT_STRIP	0x5	/* format dword, then >= 3 vertices */
#define VERITE_PKT_FAN		0x6	/* format dword, then >= 3 vertices */
#define VERITE_PKT_CLEAR	0x7	/* struct drm_verite_pkt_clear */
#define VERITE_PKT_STATE	0x8	/* struct drm_verite_pkt_state */
#define VERITE_PKT_BLIT		0x9	/* struct drm_verite_pkt_blit */

#define VERITE_NO_BO		0xffffffff

/*
 * Render target.  Offsets are bytes; the pitch is one the stride encoding
 * of the pixel engine reaches (spec table 4.3b, e.g. 1024, 1280, 2048 bytes
 * at 16 bpp for 512, 640, 1024 pixels).  Depth is a 16 bit buffer of the
 * same width and height.  dst_mode is the DstMode register (blend functions,
 * ALU mode, depth test and write, dither, fog, transparency reject); its
 * depth bits are cleared without a depth buffer.  The scissor is reset to
 * the whole target.
 */
struct drm_verite_pkt_context {
	__u32 color_bo;
	__u32 color_offset;
	__u32 color_pitch;	/* bytes */
	__u32 color_format;	/* VERITE_FMT_RGB565, ARGB1555, ARGB4444, ARGB8888, RGB332 */
	__u32 depth_bo;		/* VERITE_NO_BO without depth buffer */
	__u32 depth_offset;
	__u32 depth_pitch;	/* bytes */
	__u32 width;		/* <= 2048 */
	__u32 height;		/* <= 2048 */
	__u32 dst_mode;		/* DstMode */
	__u32 pmask;		/* plane write mask, replicated to 32 bits */
	__u32 fog_color;	/* 0x00RRGGBB */
	__u32 alpha_thres;	/* TranspReject threshold */
	__u32 fg_color;		/* colour of formats without per vertex colour */
};

/*
 * Texture: one level of 2^log2_width x 2^log2_height texels at offset with
 * the given pitch (as for render targets).  src_mode carries the SrcMode
 * function, filter, clamp, swap and specular bits; the format comes from
 * format.  palette holds the 16 colours of 4 bit formats, two per word
 * (even index in bits 31:16).  bo VERITE_NO_BO disables texturing.
 */
struct drm_verite_pkt_texture {
	__u32 bo;
	__u32 offset;
	__u32 pitch;		/* bytes */
	__u32 format;		/* VERITE_FMT_* */
	__u32 log2_width;	/* <= 11 */
	__u32 log2_height;	/* <= 11 */
	__u32 src_mode;		/* SrcMode bits other than SrcFmt */
	__u32 palette[8];
};

/* Scissor rectangle for following drawing, exclusive x2/y2, inside the target */
struct drm_verite_pkt_scissor {
	__u32 x1, y1;
	__u32 x2, y2;
};

/*
 * Triangle, strip and fan packets: a format dword (1 ... 24, the vertex
 * formats of the microcode) followed by the vertices.  A vertex is IEEE
 * floats in the order [R G B | R A G B] [F] X Y [Z] [U V Q] (see
 * VERITE_VTX_*): colours and fog 0 ... 255, X/Y window coordinates with
 * the pixel centre at .5 offsets already applied by the client, Z
 * 0 ... 65535, U/V normalised texture coordinates, Q the perspective
 * divisor (1 for affine).
 */
#define VERITE_VTX_ATTR(fmt)	(((fmt) - 1) % 6)	/* 0 -, 1 K, 2 Ka, 3 F, 4 KF, 5 KaF */
#define VERITE_VTX_GEOM(fmt)	(((fmt) - 1) / 6)	/* 0 XY, 1 XYZ, 2 XYUVQ, 3 XYZUVQ */
#define VERITE_VTX_MAX_FMT	24

/* Solid fill of a rectangle, also used for depth buffers (as 16 bpp) */
struct drm_verite_pkt_clear {
	__u32 bo;
	__u32 offset;
	__u32 pitch;		/* bytes */
	__u32 cpp;		/* 1, 2 or 4 */
	__u32 x, y;
	__u32 width, height;
	__u32 value;		/* pixel value, replicated by the kernel */
};

/*
 * Screen to screen copy of the pixel engine, source and destination may
 * overlap; both pitches must be encodable.  The pixel engine state of the
 * context is restored for later drawing in the same submission.
 */
struct drm_verite_pkt_blit {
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

/* Pixel engine registers or fields without memory addresses (spec table 4) */
#define VERITE_STATE_DITHER_OFFSET	17
#define VERITE_STATE_BG_COLOR		20
#define VERITE_STATE_CHROMA_COLOR	23
#define VERITE_STATE_CHROMA_MASK	26
#define VERITE_STATE_SPEC_COLOR		30
#define VERITE_STATE_PATTERN		8
#define VERITE_STATE_PAT_MODE		12
#define VERITE_STATE_PAT_OFFSET		13

struct drm_verite_pkt_state {
	__u32 reg;		/* VERITE_STATE_* */
	__u32 value;
};

#define VERITE_SUBMIT_BO_READ	0x1
#define VERITE_SUBMIT_BO_WRITE	0x2

struct drm_verite_submit_bo {
	__u32 handle;
	__u32 flags;		/* VERITE_SUBMIT_BO_* */
};

struct drm_verite_submit {
	__u64 bos;		/* struct drm_verite_submit_bo array */
	__u64 cmds;		/* packet stream */
	__u32 nr_bos;
	__u32 cmds_size;	/* bytes */
	__u32 flags;		/* must be zero */
	__u32 pad;
};

/*
 * DRM master only: pin the scanout area for the display driver behind the
 * area the kernel keeps for the microcode at the start of local memory;
 * the display driver's frame buffer offset is the returned offset.
 * Released by a request with size 0 or when the file is closed.
 */
struct drm_verite_fb_reserve {
	__u64 size;
	__u32 handle;		/* out */
	__u32 offset;		/* out, local memory address */
};

/*
 * DRM master only: exclusive engine access for the 2D display driver (and
 * around its mode switches), command submission is stalled until released
 * or the file is closed.  On acquire the RISC is held with all engines idle;
 * after release the kernel reloads and restarts the microcode, since a mode
 * switch or the VGA core may have overwritten it.
 */
#define VERITE_ENGINE_ACQUIRE	1
#define VERITE_ENGINE_RELEASE	2

struct drm_verite_engine {
	__u32 op;
	__u32 pad;
};

#if defined(__cplusplus)
}
#endif

#endif
