/* r128_drm.h -- Public header for the r128 driver -*- linux-c -*-
 * Created: Wed Apr  5 19:24:19 2000 by kevin@precisioninsight.com
 */
/*
 * Copyright 2000 Precision Insight, Inc., Cedar Park, Texas.
 * Copyright 2000 VA Linux Systems, Inc., Sunnyvale, California.
 * Copyright 2026 René Rebe <rene@exactco.de>
 * All rights reserved.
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
 * PRECISION INSIGHT AND/OR ITS SUPPLIERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 *
 * Authors:
 *    Gareth Hughes <gareth@valinux.com>
 *    Kevin E. Martin <martin@valinux.com>
 *
 * GEM/TTM based DRI2 interface (driver version 3.x):
 *    René Rebe <rene@exactco.de>
 */

#ifndef __R128_DRM_H__
#define __R128_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_R128_GETPARAM	0x00
#define DRM_R128_GEM_CREATE	0x01
#define DRM_R128_GEM_MMAP	0x02
#define DRM_R128_GEM_WAIT	0x03
#define DRM_R128_SUBMIT		0x04
#define DRM_R128_FB_RESERVE	0x05
#define DRM_R128_ENGINE		0x06

#define DRM_IOCTL_R128_GETPARAM	  DRM_IOWR(DRM_COMMAND_BASE + DRM_R128_GETPARAM, struct drm_r128_getparam)
#define DRM_IOCTL_R128_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_R128_GEM_CREATE, struct drm_r128_gem_create)
#define DRM_IOCTL_R128_GEM_MMAP	  DRM_IOWR(DRM_COMMAND_BASE + DRM_R128_GEM_MMAP, struct drm_r128_gem_mmap)
#define DRM_IOCTL_R128_GEM_WAIT	  DRM_IOW(DRM_COMMAND_BASE + DRM_R128_GEM_WAIT, struct drm_r128_gem_wait)
#define DRM_IOCTL_R128_SUBMIT	  DRM_IOW(DRM_COMMAND_BASE + DRM_R128_SUBMIT, struct drm_r128_submit)
#define DRM_IOCTL_R128_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_R128_FB_RESERVE, struct drm_r128_fb_reserve)
#define DRM_IOCTL_R128_ENGINE	  DRM_IOW(DRM_COMMAND_BASE + DRM_R128_ENGINE, struct drm_r128_engine)

#define R128_FAMILY_R128		1	/* Rage 128 GL/VR */
#define R128_FAMILY_R128_PRO		2	/* Rage 128 Pro */
#define R128_FAMILY_R128_MOBILITY	3	/* Rage 128 Mobility (M3/M4) */

#define R128_PARAM_CHIP_ID		1	/* PCI device ID */
#define R128_PARAM_FAMILY		2	/* R128_FAMILY_* */
#define R128_PARAM_VRAM_SIZE		3	/* bytes of video memory */
#define R128_PARAM_VERTEX_MAX		4	/* max vertex data bytes of one vertex packet */
#define R128_PARAM_GART_SIZE		5	/* bytes of AGP/PCI GART memory for textures, 0 without */
#define R128_PARAM_APERTURE_SWAP	6	/* aperture byte swap unit: 0, 2 or 4 bytes */
#define R128_PARAM_IS_AGP		7	/* 1 for AGP, 0 for PCI GART bus mastering */
#define R128_PARAM_VRAM_AVAIL		8	/* VRAM_SIZE minus the scanout reservation */
#define R128_PARAM_INDEXED		9	/* 1: vertex buffer and index packets */
#define R128_PARAM_VERTEX_BO		10	/* bytes of GART memory for vertex buffer objects */
#define R128_PARAM_PAGE_FLIP		11	/* 1 with R128_PKT_FLIP and R128_GEM_SCANOUT */
#define R128_PARAM_DEPTH_TILE		12	/* 1 with R128_GEM_TILED depth buffers */
#define R128_PARAM_FOG_TABLE		16	/* 1 with R128_PKT_FOG_TABLE */

struct drm_r128_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define R128_GEM_DOMAIN_VRAM	0x0	/* GPU usable, evicted to system memory */
#define R128_GEM_DOMAIN_SYSTEM	0x1	/* CPU only staging memory */
#define R128_GEM_DOMAIN_GART	0x2	/* vertex buffers in AGP or PCI GART memory */
#define R128_GEM_DOMAIN_MASK	0x3
#define R128_GEM_SCANOUT	0x4	/* pinned in video memory for display, DRM master only */
#define R128_GEM_TILED		0x8	/* tiled depth buffer in video memory, see below */

/*
 * A tiled buffer holds a depth buffer in the tiled layout of the 3D engine
 * (Z_PITCH_C.Z_TILE, as the DRI1 driver used it).  The kernel tiles every
 * engine access to it: as depth buffer of a context packet, as clear
 * destination and as blit source or destination, the CPU accesses its
 * contents through blits to and from a linear buffer.  The tile layout is
 * not documented: tiled buffers are accessed at offset 0 with a pitch of a
 * multiple of R128_TILE_PITCH pixels (the DRI1 driver used the screen
 * pitch, a multiple of 64) and have to cover the accessed lines rounded up
 * to R128_TILE_LINES, a conservative bound.  They are no render targets,
 * textures, scanout buffers or blit source and destination at once.
 */
#define R128_TILE_PITCH		64	/* pixels */
#define R128_TILE_LINES		64

struct drm_r128_gem_create {
	__u64 size;
	__u32 flags;		/* R128_GEM_DOMAIN_* | R128_GEM_SCANOUT | R128_GEM_TILED */
	__u32 handle;		/* out */
};

struct drm_r128_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define R128_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define R128_GEM_WAIT_READ	0x2	/* CPU only reads, wait for GPU writes */

/* Batches retire with the pixel cache of the drawing engine flushed, wait
 * before reading a buffer the GPU wrote.  A wait for rendering lost to an
 * engine reset after a lockup fails with EIO.
 */
struct drm_r128_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/* Pixel formats (the datatypes of DP_GUI_MASTER_CNTL and PRIM_TEX_CNTL).
 * Render targets, clears and blits use RGB8, ARGB1555, RGB565 or ARGB8888;
 * depth buffers are cleared as RGB565 (16-bit) or ARGB8888 (24-bit depth
 * with stencil, 32-bit).  Textures also take RGB332 (3:3:2), ARGB4444 and
 * the YUV formats; RGB8 has 8 bits per pixel, its channel layout is unknown.
 */
#define R128_DATATYPE_ARGB1555		3
#define R128_DATATYPE_RGB565		4
#define R128_DATATYPE_ARGB8888		6
#define R128_DATATYPE_RGB332		7
#define R128_DATATYPE_RGB8		9
#define R128_DATATYPE_YVYU422		11
#define R128_DATATYPE_VYUY422		12
#define R128_DATATYPE_ARGB4444		15

/*
 * Byte order.
 *
 * Packet headers, packet structures, vertex data and index dwords are host
 * endian 32-bit words, the kernel converts them for the little-endian
 * command engine.  CPU mappings of buffers in video memory go through frame
 * buffer aperture 0, whose byte swapping is configured by the display
 * driver and reported as R128_PARAM_APERTURE_SWAP (also on big-endian hosts
 * it may be 0).  Buffers only used as textures may be placed in AGP or PCI
 * GART memory, which is not swapped; this is only done while no aperture
 * swapping is active, so the CPU view of a buffer does not depend on its
 * placement.  Vertex buffer objects (R128_GEM_DOMAIN_GART) always live in
 * the GART and are read by the engine as stored, their vertex data must be
 * little-endian in memory.
 */

/*
 * Command submission.
 *
 * The command stream is a sequence of packets, each starting with a header
 * dword built by R128_PKT().  The kernel translates the packets into CCE
 * (PM4) packets on the ring, resolves buffer object references (indices into
 * the bo list) into video, AGP or PCI GART addresses and validates all
 * accesses against the buffer bounds.  Hardware state is not preserved
 * between submissions; a context packet must precede any rendering.  A
 * context packet resets the clip rectangle to the full render target.
 * Texturing of a unit is disabled until a texture packet for it was given
 * in the same submission.
 */
#define R128_PKT(type, ndw)	((type) | ((ndw) << 16))
#define R128_PKT_TYPE(hdr)	((hdr) & 0xffff)
#define R128_PKT_NDW(hdr)	((hdr) >> 16)

#define R128_PKT_CONTEXT	0x1	/* struct drm_r128_pkt_context */
#define R128_PKT_TEXTURE	0x2	/* struct drm_r128_pkt_texture */
#define R128_PKT_CLIP		0x3	/* struct drm_r128_pkt_clip */
#define R128_PKT_VERTEX		0x4	/* struct drm_r128_pkt_vertex + vertex data */
#define R128_PKT_CLEAR		0x5	/* struct drm_r128_pkt_clear */
#define R128_PKT_BLIT		0x6	/* struct drm_r128_pkt_blit */
#define R128_PKT_STIPPLE	0x7	/* struct drm_r128_pkt_stipple */
#define R128_PKT_VERTEX_BUFFER	0x8	/* struct drm_r128_pkt_vertex_buffer + vertex data */
#define R128_PKT_INDICES	0x9	/* struct drm_r128_pkt_indices + indices */
#define R128_PKT_VERTEX_BO	0xa	/* struct drm_r128_pkt_vertex_bo */
#define R128_PKT_FLIP		0xb	/* struct drm_r128_pkt_flip, DRM master only */
#define R128_PKT_FOG_TABLE	0xc	/* struct drm_r128_pkt_fog_table */

#define R128_NO_BO		0xffffffff

/* Render target and 3D state.  Offsets are byte offsets inside the buffer
 * objects (multiples of 32), pitches are in pixels (multiples of 8, at most
 * 8184), width and height at most 8191.  The color format is one of the
 * render target datatypes; the depth format follows Z_PIX_WIDTH of
 * z_sten_cntl_c.  Color buffers are linear, depth buffers linear or tiled
 * (R128_GEM_TILED).  DST_PITCH_OFFSET_C, Z_OFFSET_C, Z_PITCH_C, the scissor and
 * WINDOW_XY_OFFSET are programmed by the kernel; the pitch/offset and
 * clipping controls and the destination datatype of dp_gui_master_cntl_c
 * are overridden.  Without depth buffer depth and stencil test and writes
 * are disabled.
 */
struct drm_r128_pkt_context {
	__u32 color_bo;
	__u32 color_offset;
	__u32 color_pitch;
	__u32 color_format;	/* R128_DATATYPE_* */
	__u32 depth_bo;		/* R128_NO_BO without depth buffer */
	__u32 depth_offset;
	__u32 depth_pitch;
	__u32 width;
	__u32 height;
	__u32 dp_gui_master_cntl_c;
	__u32 z_sten_cntl_c;
	__u32 tex_cntl_c;
	__u32 misc_3d_state_cntl_reg;
	__u32 texture_clr_cmp_clr_c;
	__u32 texture_clr_cmp_msk_c;
	__u32 fog_color_c;
	__u32 constant_color_c;
	__u32 pm4_vc_fpu_setup;
	__u32 setup_cntl;
	__u32 dp_write_mask;
	__u32 sten_ref_mask_c;
	__u32 plane_3d_mask_c;
	__u32 scale_3d_cntl;
	__u32 pad;
};

#define R128_MAX_TEXTURE_LEVELS	11

/* Texture unit state.  tex_cntl is PRIM_TEX_CNTL_C or SEC_TEX_CNTL_C with
 * the datatype in bits 16-19, tex_size_pitch the 16 bits of the unit in
 * TEX_SIZE_PITCH_C (log2 pitch, size, height and minimum size).  offset[n]
 * is the byte offset of mip level n (0 is the base level) inside the buffer
 * object, a multiple of 32; levels are linear with a pitch of their width.
 * With MIP_MAP_DISABLE only offset[0] is used.  The kernel orders the levels
 * for the hardware and adds the memory location.
 */
struct drm_r128_pkt_texture {
	__u32 unit;		/* 0 primary, 1 secondary */
	__u32 bo;
	__u32 tex_cntl;
	__u32 tex_combine_cntl;
	__u32 tex_size_pitch;
	__u32 tex_border_color;
	__u32 offset[R128_MAX_TEXTURE_LEVELS];
	__u32 pad;
};

/* Scissor rectangle for following vertex packets, exclusive x2/y2 */
struct drm_r128_pkt_clip {
	__u32 x1, y1;
	__u32 x2, y2;
};

/* Primitive types of a vertex packet */
#define R128_PRIM_POINTS	0x1
#define R128_PRIM_LINES		0x2
#define R128_PRIM_LINE_STRIP	0x3
#define R128_PRIM_TRIANGLES	0x4
#define R128_PRIM_TRIANGLE_FAN	0x5
#define R128_PRIM_TRIANGLE_STRIP 0x6

/* Vertex format bits, a vertex holds x, y, z and the enabled fields in this
 * order: rhw, diffuse ARGB, specular/fog FRGB, s/t, s2/t2.
 */
#define R128_VC_FRMT_RHW		0x00000001
#define R128_VC_FRMT_DIFFUSE_ARGB	0x00000008
#define R128_VC_FRMT_SPEC_FRGB		0x00000040
#define R128_VC_FRMT_S_T		0x00000080
#define R128_VC_FRMT_S2_T2		0x00000100

/* Followed by count vertices of the format, the packet holds
 * 3 + count * vertex dwords.
 */
struct drm_r128_pkt_vertex {
	__u32 prim;		/* R128_PRIM_* */
	__u32 format;		/* R128_VC_FRMT_* */
	__u32 count;		/* vertices */
};

/* Followed by count vertices of the format, the packet holds
 * 2 + count * vertex dwords of at most R128_PARAM_VERTEX_MAX bytes.  The
 * vertices become the vertex buffer of following index packets until the
 * next vertex buffer packet or the end of the submission.
 */
struct drm_r128_pkt_vertex_buffer {
	__u32 format;		/* R128_VC_FRMT_* */
	__u32 count;		/* vertices, at most 65535 */
};

/* Vertex buffer of following index packets like R128_PKT_VERTEX_BUFFER,
 * read in place from a R128_GEM_DOMAIN_GART buffer object listed with
 * R128_SUBMIT_BO_READ: count little-endian vertices of the format at offset,
 * a multiple of 32.  Such buffer objects can not be used otherwise.
 */
struct drm_r128_pkt_vertex_bo {
	__u32 bo;
	__u32 offset;		/* bytes */
	__u32 format;		/* R128_VC_FRMT_* */
	__u32 count;		/* vertices, at most 65535 */
};

#define R128_MAX_INDICES	16384

/* Primitive drawn from the current vertex buffer, followed by
 * (count + 1) / 2 dwords holding two 16-bit indices each: index 2n in bits
 * 0-15 and index 2n+1 in bits 16-31 of dword n, the order the engine reads
 * them in little-endian memory.  Bits 16-31 of the last dword of an odd
 * count are ignored.  Every index must be below the vertex count of the
 * vertex buffer.
 */
struct drm_r128_pkt_indices {
	__u32 prim;		/* R128_PRIM_* */
	__u32 count;		/* indices, at most R128_MAX_INDICES */
};

/* Solid fill, also used for depth buffers */
struct drm_r128_pkt_clear {
	__u32 bo;
	__u32 offset;		/* bytes, multiple of 32 */
	__u32 pitch;		/* pixels, multiple of 8 */
	__u32 format;		/* R128_DATATYPE_* */
	__u32 x, y;
	__u32 width, height;
	__u32 value;
	__u32 write_mask;
};

/* Screen to screen copy, source and destination may overlap */
struct drm_r128_pkt_blit {
	__u32 src_bo;
	__u32 src_offset;	/* bytes, multiple of 32 */
	__u32 src_pitch;	/* pixels, multiple of 8 */
	__u32 dst_bo;
	__u32 dst_offset;
	__u32 dst_pitch;
	__u32 format;		/* R128_DATATYPE_* */
	__u32 src_x, src_y;
	__u32 dst_x, dst_y;
	__u32 width, height;
	__u32 write_mask;
};

/* 32x32 polygon stipple pattern (BRUSH_DATA0-31) */
struct drm_r128_pkt_stipple {
	__u32 mask[32];
};

/* Table fog (R128_FOG_TABLE in SCALE_3D_CNTL and MISC_3D_STATE_CNTL_REG):
 * fog factors indexed by window Z * 255, 255 keeps the fragment color, 0
 * gives the fog color.
 */
struct drm_r128_pkt_fog_table {
	__u8 factor[256];
};

/*
 * Show a scanout buffer object (R128_GEM_SCANOUT or the FB_RESERVE area) on
 * the primary CRTC.  CRTC_OFFSET is written by the CCE behind the preceding
 * commands: interval 0 changes it at once, n at the n-th vertical blank
 * from now, the CCE holding back all later commands until then.  The area
 * the X driver's mode displays from offset (CRTC_PITCH times the displayed
 * lines) must lie inside the buffer.  The shown buffer is kept until another
 * one is shown; if the DRM master that flipped closes while not showing the
 * FB_RESERVE area, the offset found at the first flip is restored.
 */
#define R128_FLIP_MAX_INTERVAL	8

struct drm_r128_pkt_flip {
	__u32 bo;
	__u32 offset;		/* bytes, multiple of 32 */
	__u32 interval;		/* 0 ... R128_FLIP_MAX_INTERVAL */
	__u32 pad;
};

#define R128_SUBMIT_BO_READ	0x1
#define R128_SUBMIT_BO_WRITE	0x2

struct drm_r128_submit_bo {
	__u32 handle;
	__u32 flags;		/* R128_SUBMIT_BO_* */
};

struct drm_r128_submit {
	__u64 bos;		/* struct drm_r128_submit_bo array */
	__u64 cmds;		/* packet stream */
	__u32 nr_bos;
	__u32 cmds_size;	/* bytes */
	__u32 flags;		/* must be zero */
	__u32 pad;
};

/* DRM master only: pin the scanout area at the start of video memory for
 * the display driver, replacing the console reservation made at load.
 * Released by a request with size 0 or when the file is closed.  The area
 * is a scanout buffer for R128_PKT_FLIP.
 */
struct drm_r128_fb_reserve {
	__u64 size;
	__u32 handle;		/* out */
	__u32 pad;
};

/* DRM master only: exclusive MMIO engine access for the 2D display driver,
 * command submission is stalled until released or the file is closed.  On
 * acquire the engine is idle and the CCE is stopped, a running CCE is
 * stopped with an engine reset; the CCE is restarted by the next
 * submission.  A submission of the owner
 * runs synchronously and leaves the engine in the same state as an acquire,
 * the owner restores its 2D state afterwards.  The display driver must keep
 * bus mastering enabled (BUS_CNTL) and must not reprogram the AGP and PCI
 * GART registers.
 */
#define R128_ENGINE_ACQUIRE	1
#define R128_ENGINE_RELEASE	2

struct drm_r128_engine {
	__u32 op;
	__u32 pad;
};

#if defined(__cplusplus)
}
#endif

#endif
