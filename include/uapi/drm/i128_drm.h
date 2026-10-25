/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * Public header of the Number Nine Imagine 128 Series 4 (Revolution IV,
 * T2R4) render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#ifndef __I128_DRM_H__
#define __I128_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_I128_GETPARAM	0x00
#define DRM_I128_GEM_CREATE	0x01
#define DRM_I128_GEM_MMAP	0x02
#define DRM_I128_GEM_WAIT	0x03
#define DRM_I128_SUBMIT		0x04
#define DRM_I128_FB_RESERVE	0x05
#define DRM_I128_ENGINE		0x06
#define DRM_I128_VBLANK		0x07

#define DRM_IOCTL_I128_GETPARAM   DRM_IOWR(DRM_COMMAND_BASE + DRM_I128_GETPARAM, struct drm_i128_getparam)
#define DRM_IOCTL_I128_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_I128_GEM_CREATE, struct drm_i128_gem_create)
#define DRM_IOCTL_I128_GEM_MMAP   DRM_IOWR(DRM_COMMAND_BASE + DRM_I128_GEM_MMAP, struct drm_i128_gem_mmap)
#define DRM_IOCTL_I128_GEM_WAIT   DRM_IOW(DRM_COMMAND_BASE + DRM_I128_GEM_WAIT, struct drm_i128_gem_wait)
#define DRM_IOCTL_I128_SUBMIT     DRM_IOW(DRM_COMMAND_BASE + DRM_I128_SUBMIT, struct drm_i128_submit)
#define DRM_IOCTL_I128_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_I128_FB_RESERVE, struct drm_i128_fb_reserve)
#define DRM_IOCTL_I128_ENGINE     DRM_IOW(DRM_COMMAND_BASE + DRM_I128_ENGINE, struct drm_i128_engine)
#define DRM_IOCTL_I128_VBLANK     DRM_IOWR(DRM_COMMAND_BASE + DRM_I128_VBLANK, struct drm_i128_vblank)

#define I128_PARAM_CHIP_ID		1	/* PCI device ID */
#define I128_PARAM_VRAM_SIZE		2	/* bytes of video memory */
#define I128_PARAM_MAX_SUBMIT		3	/* max bytes of one command stream */
#define I128_PARAM_APERTURE_SWAP	4	/* aperture byte swap unit: 0, 2 or 4 bytes */
#define I128_PARAM_VRAM_AVAIL		5	/* VRAM_SIZE minus pinned buffers (display, ring) */
#define I128_PARAM_PAGE_FLIP		6	/* 1 with I128_PKT_FLIP support */
#define I128_PARAM_VBLANK		7	/* 1 with DRM_I128_VBLANK support */

struct drm_i128_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define I128_GEM_DOMAIN_VRAM		0x0	/* GPU usable, evicted to system memory */
#define I128_GEM_DOMAIN_SYSTEM		0x1	/* CPU only staging memory */

struct drm_i128_gem_create {
	__u64 size;
	__u32 flags;		/* I128_GEM_DOMAIN_* */
	__u32 handle;		/* out */
};

struct drm_i128_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define I128_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define I128_GEM_WAIT_READ	0x2	/* CPU only reads, wait for GPU writes */

struct drm_i128_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Render target, clear and blit formats, the BUF_CTRL DSIZE codes.  Depth
 * follows the colour format: 24 bit in 32 bit words with 8888 targets,
 * 16 bit with 16 bpp targets, none with RGB332.
 */
#define I128_FORMAT_RGB332	0
#define I128_FORMAT_ARGB1555	1
#define I128_FORMAT_ARGB8888	2
#define I128_FORMAT_RGB565	3

/* Direct texture formats, the TEX_CNTRL TSIZE codes */
#define I128_TEXFMT_RGB332	0x0d
#define I128_TEXFMT_ARGB4444	0x10
#define I128_TEXFMT_ARGB1555	0x11
#define I128_TEXFMT_RGB565	0x12
#define I128_TEXFMT_ARGB8332	0x13
#define I128_TEXFMT_ARGB8888	0x14
#define I128_TEXFMT_A8		0x21
#define I128_TEXFMT_L8		0x25
#define I128_TEXFMT_A8L8	0x2a
#define I128_TEXFMT_I8		0x2d

/*
 * Byte order.
 *
 * Packet headers, packet structures and vertex data are host endian 32-bit
 * words; the kernel writes them to the little-endian display lists.  CPU
 * mappings of buffers go through memory window 0 of the frame buffer,
 * whose byte swapping is reported as I128_PARAM_APERTURE_SWAP.
 */

/*
 * Command submission.
 *
 * The command stream is a sequence of packets, each starting with a header
 * dword built by I128_PKT().  The kernel translates the packets into
 * display list register writes, resolves buffer object references (indices
 * into the bo list) into video memory addresses and validates all accesses
 * against the buffer bounds.  Hardware state is not preserved between
 * submissions; a context packet must precede any rendering.  A context
 * packet resets the clip rectangle to the full render target, disables
 * texturing until the next texture packet and sets the vertex components
 * omitted by triangle packets to W 1.0, specular/fog 0xff000000, U and V 0.
 */
#define I128_PKT(type, ndw)	((type) | ((ndw) << 16))
#define I128_PKT_TYPE(hdr)	((hdr) & 0xffff)
#define I128_PKT_NDW(hdr)	((hdr) >> 16)

#define I128_PKT_CONTEXT	0x1	/* struct drm_i128_pkt_context */
#define I128_PKT_TEXTURE	0x2	/* struct drm_i128_pkt_texture */
#define I128_PKT_CLIP		0x3	/* struct drm_i128_pkt_clip */
#define I128_PKT_TRIANGLES	0x4	/* format dword, then vertices */
#define I128_PKT_CLEAR		0x5	/* struct drm_i128_pkt_clear */
#define I128_PKT_BLIT		0x6	/* struct drm_i128_pkt_blit */
#define I128_PKT_FLIP		0x7	/* struct drm_i128_pkt_flip */

#define I128_NO_BO		0xffffffff

/*
 * Render target and 3D state.  Offsets and pitches are bytes, multiples of
 * 16; targets are at most 2048x2048.  The register values are masked to
 * the bits not affecting memory accesses, the depth test bits are cleared
 * without a depth buffer.  rop is the logic operation of the drawing
 * command, 0xc copies.
 */
struct drm_i128_pkt_context {
	__u32 color_bo;
	__u32 color_offset;
	__u32 color_pitch;
	__u32 color_format;	/* I128_FORMAT_* */
	__u32 depth_bo;		/* I128_NO_BO without depth buffer */
	__u32 depth_offset;
	__u32 depth_pitch;
	__u32 width;
	__u32 height;
	__u32 ctrl_3d;		/* 3D_CTRL */
	__u32 acntrl;		/* ACNTRL */
	__u32 alpha;		/* ALPHA */
	__u32 hith;
	__u32 yon;
	__u32 fog_color;
	__u32 key_low;		/* KEY_3D_LOW */
	__u32 key_high;		/* KEY_3D_HI */
	__u32 rop;
};

/*
 * Texture with up to 10 mipmap levels.  Level n has the log2 sizes reduced
 * by n (at least 0) and the pitch of level 0 shifted right by n, as the
 * engine derives it; level offsets are 16 byte aligned and each level
 * needs 128 bytes of fetch guard behind its last row inside the buffer.
 * bo I128_NO_BO disables texturing.  The kernel invalidates the texture
 * cache after every texture packet.
 */
#define I128_TEX_MAX_LEVELS	10

/*
 * Trilinear filtering (TEX_CNTRL MLM, more than one level) draws every
 * triangle twice: the first pass with 3D_CTRL FEN as the composite mode bit,
 * the second selecting the other level (MLP2) added with blending ONE, ONE
 * and depth test EQUAL without depth writes (unless ZRO already) and without
 * specular.  Context blending, fog and alpha test must be off.
 */

struct drm_i128_pkt_texture {
	__u32 bo;
	__u32 format;		/* I128_TEXFMT_* */
	__u32 log2_width;	/* <= 9 */
	__u32 log2_height;	/* <= 9 */
	__u32 pitch;		/* bytes of level 0 */
	__u32 levels;		/* 1 ... I128_TEX_MAX_LEVELS */
	__u32 tex_cntl;		/* TEX_CNTRL filter, clamp and modulation bits */
				/* MLM: trilinear, see below */
	__u32 border;		/* TEX_BORDER */
	__u32 level_offset[I128_TEX_MAX_LEVELS];
};

/* Scissor rectangle for following triangle packets, exclusive x2/y2 */
struct drm_i128_pkt_clip {
	__u32 x1, y1;
	__u32 x2, y2;
};

/*
 * Triangle packet: a format dword followed by 3 vertices per triangle.  A
 * vertex is X, Y, Z, (W), C, (S), (U, V) as in the TRIAN_3D parameter
 * registers, the components in parentheses only with their format bit.
 * X, Y, Z, W, U and V are IEEE floats: |X|, |Y| at most 4096, Z within
 * [0, 1] (scaled with 3D_CTRL ZS), W the reciprocal of the clip w within
 * [2^-16, 2^16], |U|, |V| at most 32768.  C and S are packed ARGB and
 * {fog, R, G, B}.  Untextured triangles take C only with 3D_CTRL SH set,
 * otherwise the 2D foreground colour left by an earlier clear.
 */
#define I128_TRI_W		0x1
#define I128_TRI_S		0x2
#define I128_TRI_UV		0x4

/* Solid fill, also used for depth buffers (as 32 or 16 bpp) */
struct drm_i128_pkt_clear {
	__u32 bo;
	__u32 offset;
	__u32 pitch;		/* bytes */
	__u32 format;		/* I128_FORMAT_* */
	__u32 x, y;
	__u32 width, height;
	__u32 value;
};

/* Screen to screen copy, source and destination may overlap */
struct drm_i128_pkt_blit {
	__u32 src_bo;
	__u32 src_offset;
	__u32 src_pitch;	/* bytes */
	__u32 dst_bo;
	__u32 dst_offset;
	__u32 dst_pitch;	/* bytes */
	__u32 format;		/* I128_FORMAT_* */
	__u32 src_x, src_y;
	__u32 dst_x, dst_y;
	__u32 width, height;
};

/*
 * DRM master holding the scanout reservation (FB_RESERVE) only: show the
 * image at offset of the reservation once the preceding commands finished.
 * The display takes the new address at the next vertical retrace; later
 * submissions writing into the image it replaces wait for that.
 */
struct drm_i128_pkt_flip {
	__u32 bo;		/* the reservation */
	__u32 offset;		/* 16 byte aligned */
	__u32 pitch;		/* bytes */
	__u32 height;
};

#define I128_SUBMIT_BO_READ	0x1
#define I128_SUBMIT_BO_WRITE	0x2

struct drm_i128_submit_bo {
	__u32 handle;
	__u32 flags;		/* I128_SUBMIT_BO_* */
};

struct drm_i128_submit {
	__u64 bos;		/* struct drm_i128_submit_bo array */
	__u64 cmds;		/* packet stream */
	__u32 nr_bos;
	__u32 cmds_size;	/* bytes */
	__u32 flags;		/* must be zero */
	__u32 pad;
};

/* DRM master only: pin the scanout area at the start of video memory for
 * the display driver.  Released by a request with size 0 or when the file
 * is closed.
 */
struct drm_i128_fb_reserve {
	__u64 size;
	__u32 handle;		/* out */
	__u32 pad;
};

/* DRM master only: exclusive MMIO engine access for the 2D display driver,
 * command submission is stalled until released or the file is closed.  On
 * acquire the display list processor and the engine are idle.
 */
#define I128_ENGINE_ACQUIRE	1
#define I128_ENGINE_RELEASE	2

struct drm_i128_engine {
	__u32 op;
	__u32 pad;
};

/*
 * Vertical blank counter of the display, counting from driver load, and
 * the CLOCK_MONOTONIC time of its last increment.  QUERY returns them,
 * WAIT blocks until sequence is reached, EVENT queues a struct
 * drm_i128_event_vblank on the file for when sequence is reached (at
 * once if already).
 */
#define I128_VBLANK_QUERY	0
#define I128_VBLANK_WAIT	1
#define I128_VBLANK_EVENT	2

struct drm_i128_vblank {
	__u32 op;		/* I128_VBLANK_* */
	__u32 pad;
	__u64 sequence;		/* in: target of WAIT and EVENT, out: current */
	__u64 time_ns;		/* out: time of the current sequence */
	__u64 user_data;	/* EVENT: returned in the event */
};

#define I128_EVENT_VBLANK	0x80000000

struct drm_i128_event_vblank {
	struct drm_event base;	/* type I128_EVENT_VBLANK */
	__u64 user_data;
	__u64 sequence;
	__u64 time_ns;
};

#if defined(__cplusplus)
}
#endif

#endif
