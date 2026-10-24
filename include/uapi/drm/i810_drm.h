/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Public header for the Intel i810/i815 driver.
 *
 * Copyright 1999 Precision Insight, Inc., Cedar Park, Texas.
 * Copyright 2000 VA Linux Systems, Inc., Sunnyvale, California.
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * GEM/TTM based DRI2 interface (driver version 2.x):
 *    René Rebe <rene@exactco.de>
 */

#ifndef _I810_DRM_H_
#define _I810_DRM_H_

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_I810_GETPARAM	0x00
#define DRM_I810_GEM_CREATE	0x01
#define DRM_I810_GEM_MMAP	0x02
#define DRM_I810_GEM_WAIT	0x03
#define DRM_I810_SUBMIT		0x04
#define DRM_I810_FB_RESERVE	0x05
#define DRM_I810_ENGINE		0x06

#define DRM_IOCTL_I810_GETPARAM		DRM_IOWR(DRM_COMMAND_BASE + DRM_I810_GETPARAM, struct drm_i810_getparam)
#define DRM_IOCTL_I810_GEM_CREATE	DRM_IOWR(DRM_COMMAND_BASE + DRM_I810_GEM_CREATE, struct drm_i810_gem_create)
#define DRM_IOCTL_I810_GEM_MMAP		DRM_IOWR(DRM_COMMAND_BASE + DRM_I810_GEM_MMAP, struct drm_i810_gem_mmap)
#define DRM_IOCTL_I810_GEM_WAIT		DRM_IOW(DRM_COMMAND_BASE + DRM_I810_GEM_WAIT, struct drm_i810_gem_wait)
#define DRM_IOCTL_I810_SUBMIT		DRM_IOW(DRM_COMMAND_BASE + DRM_I810_SUBMIT, struct drm_i810_submit)
#define DRM_IOCTL_I810_FB_RESERVE	DRM_IOWR(DRM_COMMAND_BASE + DRM_I810_FB_RESERVE, struct drm_i810_fb_reserve)
#define DRM_IOCTL_I810_ENGINE		DRM_IOW(DRM_COMMAND_BASE + DRM_I810_ENGINE, struct drm_i810_engine)

#define I810_PARAM_CHIPSET	1	/* PCI device ID */
#define I810_PARAM_APERTURE_SIZE 2	/* bytes of the graphics aperture */
#define I810_PARAM_DISPLAY_SIZE	3	/* bytes at the aperture start left to the display driver */
#define I810_PARAM_TT_SIZE	4	/* bytes of aperture for buffer objects */
#define I810_PARAM_VERTEX_MAX	5	/* max vertex bytes of one vertex packet */

struct drm_i810_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/*
 * Memory.
 *
 * The chip has no video memory, everything lives in system memory mapped
 * through the GTT of the intel-agp driver.  The aperture is split: the
 * first I810_PARAM_DISPLAY_SIZE bytes are left to the display driver (the X
 * server binds its frame buffer, cursor and ring there through agpgart),
 * buffer objects are bound into the rest when a submission uses them.  CPU
 * mappings of buffer objects are write-combined mappings of their pages.
 */

struct drm_i810_gem_create {
	__u64 size;
	__u32 flags;		/* must be zero */
	__u32 handle;		/* out */
};

struct drm_i810_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define I810_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define I810_GEM_WAIT_READ	0x2	/* CPU only reads, wait for GPU writes */

struct drm_i810_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Command submission.
 *
 * The command stream is a sequence of packets, each starting with a header
 * dword built by I810_PKT().  The kernel validates every packet, resolves
 * buffer object references (indices into the bo list) into aperture
 * addresses and writes the resulting instructions into its own ring buffer.
 * Data is host endian.  Hardware state is not preserved between
 * submissions: a DEST packet must precede any VERTEX packet, texture maps
 * not set by a TEXTURE packet point to a kernel scratch page.
 */
#define I810_PKT(type, ndw)	((type) | ((ndw) << 16))
#define I810_PKT_TYPE(hdr)	((hdr) & 0xffff)
#define I810_PKT_NDW(hdr)	((hdr) >> 16)

#define I810_PKT_DEST		0x1	/* struct drm_i810_pkt_dest */
#define I810_PKT_STATE		0x2	/* render state instructions, ndw dwords */
#define I810_PKT_TEXTURE	0x3	/* struct drm_i810_pkt_texture */
#define I810_PKT_VERTEX		0x4	/* primitive dword + vertex data */
#define I810_PKT_CLEAR		0x5	/* struct drm_i810_pkt_clear */
#define I810_PKT_BLIT		0x6	/* struct drm_i810_pkt_blit */

#define I810_NO_BO		0xffffffff

/* Render target.  Color and depth buffer are 16 bits per pixel and share
 * the pitch, offsets are 4 KiB aligned.  Rendering is clipped to the
 * drawing rectangle (exclusive x2/y2), which must lie inside the surface.
 * Without a depth buffer depth accesses go to the color buffer, depth test
 * and depth writes have to be disabled then.
 */
#define I810_DEST_ARGB1555	1
#define I810_DEST_RGB565	2

struct drm_i810_pkt_dest {
	__u32 color_bo;
	__u32 color_offset;
	__u32 depth_bo;		/* I810_NO_BO without depth buffer */
	__u32 depth_offset;
	__u32 pitch;		/* bytes: 512, 1024, 2048 or 4096 */
	__u32 width;		/* surface size in pixels */
	__u32 height;
	__u32 format;		/* I810_DEST_* */
	__u32 dither;		/* x/y dither bias, bits 27:24 of DRAWRECT_INFO dword 1 */
	__u32 x1, y1;		/* drawing rectangle */
	__u32 x2, y2;
	__s32 xorg, yorg;	/* drawing origin, may lie outside the surface */
};

/*
 * I810_PKT_STATE carries 3D render state instructions as built by the
 * client (GFXRENDERSTATE, instruction type 3).  Accepted are, with all
 * reserved bits clear:
 *   single dword: MAP_COLOR_STAGES, MAP_ALPHA_STAGES, LINEWIDTH_CULL_SHADE,
 *     BOOL_1, BOOL_2, VERTEX_FMT, ANTIALIAS, PV_RULE, SRC_DEST_MONO,
 *     ZBIAS_ALPHAFUNC, FOG_COLOR, MAP_TEXELS, SCISSOR_ENABLE
 *   multi dword: COLOR_FACTOR (2), STIPPLE (2), SCISSOR_INFO (3),
 *     MAP_PALETTE_LOAD (257, 16 bit entries)
 * Texture map instructions are generated by the kernel from TEXTURE
 * packets, destination buffer state from DEST packets.
 */

/* Texture map state of one unit, the instruction dwords of the matching
 * GFXRENDERSTATE instructions; the map and coordinate set IDs are taken
 * from the unit.  Dimensions are log2 or exact (MI2), all mip levels share
 * the pitch and follow each other, the last level is the min mip of mll.
 */
struct drm_i810_pkt_texture {
	__u32 unit;		/* 0 or 1 */
	__u32 bo;
	__u32 offset;		/* 16 byte aligned */
	__u32 mi1;		/* MAP_INFO dword 1: format and pitch */
	__u32 mi2;		/* MAP_INFO dword 2: dimensions */
	__u32 mf;		/* MAP_FILTER */
	__u32 mlc;		/* MAP_LOD_CTL */
	__u32 mll;		/* MAP_LOD_LIMITS */
	__u32 mcs;		/* MAP_COORD_SETS */
};

/* I810_PKT_VERTEX: dword 0 is the primitive type, followed by 1 to
 * I810_PARAM_VERTEX_MAX / 4 dwords of vertices in the current vertex format.
 */
#define I810_PRIM_TRIANGLES	0
#define I810_PRIM_TRISTRIP	1
#define I810_PRIM_TRISTRIP_RVS	2
#define I810_PRIM_TRIFAN	3
#define I810_PRIM_POLYGON	4
#define I810_PRIM_LINES		5
#define I810_PRIM_LINESTRIP	6
#define I810_PRIM_RECTS		7

/* Solid fill of a 16 bpp buffer by the blitter, also for depth buffers */
struct drm_i810_pkt_clear {
	__u32 bo;
	__u32 offset;
	__u32 pitch;		/* bytes */
	__u32 x, y;
	__u32 width, height;
	__u32 value;
};

/* Copy by the blitter, source and destination may overlap */
struct drm_i810_pkt_blit {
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

#define I810_SUBMIT_BO_READ	0x1
#define I810_SUBMIT_BO_WRITE	0x2

struct drm_i810_submit_bo {
	__u32 handle;
	__u32 flags;		/* I810_SUBMIT_BO_* */
};

struct drm_i810_submit {
	__u64 bos;		/* struct drm_i810_submit_bo array */
	__u64 cmds;		/* packet stream */
	__u32 nr_bos;
	__u32 cmds_size;	/* bytes */
	__u32 flags;		/* must be zero */
	__u32 pad;
};

/* DRM master only: describe [offset, offset + size) of the display range,
 * e.g. the front buffer of the X server, as a buffer object.  It is not
 * moved or backed by kernel pages, the display driver owns the memory bound
 * there.  Released by a request with size 0 or when the file is closed.
 */
struct drm_i810_fb_reserve {
	__u64 offset;		/* page aligned */
	__u64 size;
	__u32 handle;		/* out */
	__u32 pad;
};

/*
 * DRM master only: exclusive engine access for the 2D display driver.
 * Acquiring waits for the kernel's commands and hands over the low priority
 * ring: the display driver programs its own ring buffer before use.  Before
 * the release it waits for its ring to drain, the kernel then programs its
 * ring again.  Submissions of others wait meanwhile, those of the owner
 * fail with -EBUSY.  Closing the file releases the engine.
 */
#define I810_ENGINE_ACQUIRE	1
#define I810_ENGINE_RELEASE	2

struct drm_i810_engine {
	__u32 op;
	__u32 pad;
};

#if defined(__cplusplus)
}
#endif

#endif				/* _I810_DRM_H_ */
