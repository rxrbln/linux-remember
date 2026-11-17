/* mga_drm.h -- Public header for the Matrox 1064SG/2164W/G200/G400 driver -*- linux-c -*-
 * Created: Tue Jan 25 01:50:01 1999 by jhartmann@precisioninsight.com
 *
 * Copyright 1999 Precision Insight, Inc., Cedar Park, Texas.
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
 * VA LINUX SYSTEMS AND/OR ITS SUPPLIERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors:
 *    Jeff Hartmann <jhartmann@valinux.com>
 *    Keith Whitwell <keith@tungstengraphics.com>
 *
 * Rewritten by:
 *    Gareth Hughes <gareth@valinux.com>
 *
 * GEM/TTM based DRI2 interface (driver version 4.x):
 *    René Rebe <rene@exactco.de>
 */

#ifndef __MGA_DRM_H__
#define __MGA_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

/* WARP pipe selection, see drm_mga_pkt_pipe */
#define MGA_F			0x1	/* fog */
#define MGA_A			0x2	/* alpha */
#define MGA_S			0x4	/* specular */
#define MGA_T2			0x8	/* multitexture */

#define MGA_WARP_TGZ		0
#define MGA_WARP_TGZF		(MGA_F)
#define MGA_WARP_TGZA		(MGA_A)
#define MGA_WARP_TGZAF		(MGA_F|MGA_A)
#define MGA_WARP_TGZS		(MGA_S)
#define MGA_WARP_TGZSF		(MGA_S|MGA_F)
#define MGA_WARP_TGZSA		(MGA_S|MGA_A)
#define MGA_WARP_TGZSAF		(MGA_S|MGA_F|MGA_A)
#define MGA_WARP_T2GZ		(MGA_T2)
#define MGA_WARP_T2GZF		(MGA_T2|MGA_F)
#define MGA_WARP_T2GZA		(MGA_T2|MGA_A)
#define MGA_WARP_T2GZAF		(MGA_T2|MGA_A|MGA_F)
#define MGA_WARP_T2GZS		(MGA_T2|MGA_S)
#define MGA_WARP_T2GZSF		(MGA_T2|MGA_S|MGA_F)
#define MGA_WARP_T2GZSA		(MGA_T2|MGA_S|MGA_A)
#define MGA_WARP_T2GZSAF	(MGA_T2|MGA_S|MGA_F|MGA_A)

#define MGA_MAX_G200_PIPES	8	/* no multitex */
#define MGA_MAX_G400_PIPES	16
#define MGA_MAX_WARP_PIPES	MGA_MAX_G400_PIPES

#define MGA_CARD_TYPE_G200	1
#define MGA_CARD_TYPE_G400	2
#define MGA_CARD_TYPE_G450	3	/* not currently used */
#define MGA_CARD_TYPE_G550	4
#define MGA_CARD_TYPE_1064SG	5	/* Mystique: no WARP, drawn with MGA_PKT_DRAW */
#define MGA_CARD_TYPE_2164W	6	/* Millennium II: likewise */

#define DRM_MGA_GETPARAM	0x00
#define DRM_MGA_GEM_CREATE	0x01
#define DRM_MGA_GEM_MMAP	0x02
#define DRM_MGA_GEM_WAIT	0x03
#define DRM_MGA_SUBMIT		0x04
#define DRM_MGA_FB_RESERVE	0x05
#define DRM_MGA_ENGINE		0x06
#define DRM_MGA_SCANOUT		0x07

#define DRM_IOCTL_MGA_GETPARAM	 DRM_IOWR(DRM_COMMAND_BASE + DRM_MGA_GETPARAM, struct drm_mga_getparam)
#define DRM_IOCTL_MGA_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_MGA_GEM_CREATE, struct drm_mga_gem_create)
#define DRM_IOCTL_MGA_GEM_MMAP	 DRM_IOWR(DRM_COMMAND_BASE + DRM_MGA_GEM_MMAP, struct drm_mga_gem_mmap)
#define DRM_IOCTL_MGA_GEM_WAIT	 DRM_IOW(DRM_COMMAND_BASE + DRM_MGA_GEM_WAIT, struct drm_mga_gem_wait)
#define DRM_IOCTL_MGA_SUBMIT	 DRM_IOW(DRM_COMMAND_BASE + DRM_MGA_SUBMIT, struct drm_mga_submit)
#define DRM_IOCTL_MGA_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_MGA_FB_RESERVE, struct drm_mga_fb_reserve)
#define DRM_IOCTL_MGA_ENGINE	 DRM_IOW(DRM_COMMAND_BASE + DRM_MGA_ENGINE, struct drm_mga_engine)
#define DRM_IOCTL_MGA_SCANOUT	 DRM_IOWR(DRM_COMMAND_BASE + DRM_MGA_SCANOUT, struct drm_mga_scanout)

#define MGA_PARAM_CARD_TYPE	2	/* MGA_CARD_TYPE_* */
#define MGA_PARAM_VRAM_SIZE	3	/* bytes of video memory */
#define MGA_PARAM_VERTEX_MAX	4	/* max payload bytes of one vertex packet */
#define MGA_PARAM_SGRAM		5	/* block mode fills available */
#define MGA_PARAM_AGP_SIZE	6	/* bytes of AGP memory for textures, 0 without */
#define MGA_PARAM_APERTURE_SWAP	7	/* aperture byte swap unit: 0, 2 or 4 bytes */
#define MGA_PARAM_VRAM_AVAIL	8	/* VRAM_SIZE minus the scanout reservation */
#define MGA_PARAM_VERTEX_BO	9	/* MGA_GEM_DOMAIN_VERTEX and MGA_PKT_VERTEX_BO available */
#define MGA_PARAM_VERTEX_INDEXED 10	/* MGA_PKT_VERTEX_INDEXED vertex stride in bytes, 0: none */

struct drm_mga_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define MGA_GEM_DOMAIN_VRAM	0x0	/* GPU usable, evicted to system memory */
#define MGA_GEM_DOMAIN_SYSTEM	0x1	/* CPU only staging memory */
/* Vertex data the engine fetches by DMA, CPU mapped and cached: contiguous,
 * at most MGA_VTX_BO_MAX bytes, holding little-endian 32-bit words (the
 * engine's byte order, unlike the inline MGA_PKT_VERTEX payload).
 */
#define MGA_GEM_DOMAIN_VERTEX	0x2
#define MGA_VTX_BO_MAX		(256 * 1024)

struct drm_mga_gem_create {
	__u64 size;
	__u32 flags;		/* MGA_GEM_DOMAIN_* */
	__u32 handle;		/* out */
};

struct drm_mga_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define MGA_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define MGA_GEM_WAIT_READ	0x2	/* CPU only reads, wait for GPU writes */

/* A successful wait also makes GPU writes visible to CPU reads of video
 * memory, wait before reading a buffer the GPU wrote.
 */

struct drm_mga_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Byte order.
 *
 * Packets and vertex data are host endian 32-bit words, the kernel converts
 * them for the engine.  CPU mappings of buffers in video memory go through
 * the frame buffer aperture, whose byte swapping is configured by the display
 * driver (MGA_PARAM_APERTURE_SWAP, also on little-endian hosts it is usually
 * 0).  Buffers only used as textures may be placed in AGP memory, which is
 * not swapped; this is only done while no aperture swapping is active, so the
 * CPU view of a buffer does not depend on its placement.
 */

/*
 * Command submission.
 *
 * The command stream is a sequence of packets, each starting with a header
 * dword built by MGA_PKT().  The kernel translates the packets into primary
 * DMA, resolves buffer object references (indices into the bo list) into
 * video memory addresses and validates all accesses against the buffer
 * bounds.  Hardware state is not preserved between submissions; a context
 * packet must precede any rendering.
 */
#define MGA_PKT(type, ndw)	((type) | ((ndw) << 16))
#define MGA_PKT_TYPE(hdr)	((hdr) & 0xffff)
#define MGA_PKT_NDW(hdr)	((hdr) >> 16)

#define MGA_PKT_CONTEXT		0x1	/* struct drm_mga_pkt_context */
#define MGA_PKT_TEXTURE		0x2	/* struct drm_mga_pkt_texture */
#define MGA_PKT_PIPE		0x3	/* struct drm_mga_pkt_pipe */
#define MGA_PKT_CLIP		0x4	/* struct drm_mga_pkt_clip */
#define MGA_PKT_VERTEX		0x5	/* WARP vertex data, ndw dwords */
#define MGA_PKT_CLEAR		0x6	/* struct drm_mga_pkt_clear */
#define MGA_PKT_BLIT		0x7	/* struct drm_mga_pkt_blit */
#define MGA_PKT_DRAW		0x8	/* 1064SG/2164W register blocks, see below */
#define MGA_PKT_VERTEX_BO	0x9	/* struct drm_mga_pkt_vertex_bo */
#define MGA_PKT_VERTEX_INDEXED	0xa	/* struct drm_mga_pkt_vertex_indexed */

#define MGA_NO_BO		0xffffffff

/* Render target and 3D state.  Pitch is in pixels and shared by color and
 * depth buffer; offsets are byte offsets inside the buffer objects.  The
 * 1064SG/2164W use maccess, plnwt, dwgctl and fcol only and need color and
 * depth buffers at 512 byte aligned video memory addresses.
 */
struct drm_mga_pkt_context {
	__u32 color_bo;
	__u32 color_offset;
	__u32 depth_bo;		/* MGA_NO_BO without depth buffer */
	__u32 depth_offset;
	__u32 pitch;
	__u32 width;
	__u32 height;
	__u32 maccess;
	__u32 plnwt;
	__u32 dwgctl;
	__u32 alphactrl;
	__u32 fogcolor;
	__u32 wflag;
	__u32 tdualstage0;	/* G400 only */
	__u32 tdualstage1;	/* G400 only */
	__u32 fcol;
	__u32 stencil;		/* G400 only */
	__u32 stencilctl;	/* G400 only */
};

/* Texture unit state.  texorg[n] with bit n set in reloc_mask is a byte
 * offset into the buffer object, otherwise it is passed through (G400
 * offset selection mode, texorg[1] holding the size of the base level).
 * The 1064SG/2164W have one level (reloc_mask 1) with a power of two pitch
 * in texctl bits 18:16 (8 << n texels) and ignore texctl2, texfilter and
 * texbordercol.
 */
struct drm_mga_pkt_texture {
	__u32 unit;
	__u32 bo;
	__u32 texorg[5];
	__u32 reloc_mask;
	__u32 texctl;
	__u32 texctl2;
	__u32 texfilter;
	__u32 texbordercol;
	__u32 texwidth;
	__u32 texheight;
};

struct drm_mga_pkt_pipe {
	__u32 pipe;		/* MGA_WARP_* */
};

/* WARP vertex data from a MGA_GEM_DOMAIN_VERTEX buffer: offset a multiple
 * of MGA_VTX_ALIGN (a cache line), size a multiple of 4 bytes and at most
 * MGA_PARAM_VERTEX_MAX, the buffer listed with MGA_SUBMIT_BO_READ.  The
 * client must not write the range again before the batch retired
 * (DRM_IOCTL_MGA_GEM_WAIT).
 */
#define MGA_VTX_ALIGN		32

struct drm_mga_pkt_vertex_bo {
	__u32 bo;
	__u32 offset;
	__u32 size;		/* bytes */
};

/* An indexed triangle list (G200 setup DMA): vtx_count vertices of the
 * MGA_PARAM_VERTEX_INDEXED stride at vtx_offset (MGA_VTX_ALIGN aligned)
 * and idx_count host-endian __u16 indices into them at idx_offset (2 byte
 * aligned), three per triangle, both in one MGA_GEM_DOMAIN_VERTEX buffer.
 * At most MGA_VTX_IDX_MAX indices per packet.
 */
#define MGA_VTX_IDX_MAX		16384

struct drm_mga_pkt_vertex_indexed {
	__u32 bo;
	__u32 vtx_offset;
	__u32 vtx_count;
	__u32 idx_offset;
	__u32 idx_count;
};

/* Clip rectangle for following vertex packets, exclusive x2/y2 */
struct drm_mga_pkt_clip {
	__u32 x1, y1;
	__u32 x2, y2;
};

/* Solid fill, also used for depth/stencil buffers */
struct drm_mga_pkt_clear {
	__u32 bo;
	__u32 offset;
	__u32 pitch;		/* pixels */
	__u32 cpp;
	__u32 x, y;
	__u32 width, height;
	__u32 value;
	__u32 mask;
};

/* Screen to screen copy, source and destination may overlap */
struct drm_mga_pkt_blit {
	__u32 src_bo;
	__u32 src_offset;
	__u32 src_pitch;	/* pixels */
	__u32 dst_bo;
	__u32 dst_offset;
	__u32 dst_pitch;	/* pixels */
	__u32 cpp;
	__u32 src_x, src_y;
	__u32 dst_x, dst_y;
	__u32 width, height;
	__u32 planemask;
};

/*
 * Drawing engine register blocks (MGA_PKT_DRAW, 1064SG/2164W only).  The
 * payload is a multiple of five dwords, each block a header of four register
 * indices (bits 7:0 the first) followed by the four values, the general
 * purpose pseudo-DMA format: an index below 0x80 is register 0x1c00 + 4 *
 * index, others 0x2c00 + 4 * (index & 0x7f).  Allowed are DWGCTL (TRAP or
 * TEXTURE_TRAP), FCOL, BCOL, DMAPAD, SGN, LEN, AR0-AR6, FXBNDRY, YDSTLEN,
 * YDST, FXLEFT, FXRIGHT, XDST, DR0-DR15, their engine starting aliases at
 * 0x1d00 + 4 * n, TMR0-TMR8 and TEXWIDTH/TEXHEIGHT, whose mask fields must
 * match the last texture packet.  Origins, pitch, clipping and the texture
 * origin come from the context, clip and texture packets.
 */
#define MGA_DRAW_INDEX(reg)	((reg) >= 0x2c00 ? (((reg) - 0x2c00) >> 2) | 0x80 : \
				 ((reg) - 0x1c00) >> 2)

#define MGA_SUBMIT_BO_READ	0x1
#define MGA_SUBMIT_BO_WRITE	0x2

struct drm_mga_submit_bo {
	__u32 handle;
	__u32 flags;		/* MGA_SUBMIT_BO_* */
};

struct drm_mga_submit {
	__u64 bos;		/* struct drm_mga_submit_bo array */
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
struct drm_mga_fb_reserve {
	__u64 size;
	__u32 handle;		/* out */
	__u32 pad;
};

/* DRM master only: pin a buffer object in video memory as page flip
 * scanout buffer and return its offset there, or unpin it again.  Unpin
 * with handle 0 or closing the file releases all pins of the file.
 */
#define MGA_SCANOUT_PIN		1
#define MGA_SCANOUT_UNPIN	2

struct drm_mga_scanout {
	__u32 handle;
	__u32 flags;		/* MGA_SCANOUT_PIN or MGA_SCANOUT_UNPIN */
	__u64 offset;		/* out: byte offset in video memory */
};

/* DRM master only: exclusive MMIO engine access for the 2D display driver,
 * command submission is stalled until released or the file is closed.
 *
 * MGA_ENGINE_GRAPHIC_MODE / MGA_ENGINE_VGA_MODE: the display driver reports
 * that it set the 1064SG/2164W to MGA (power graphic) mode, or is about to
 * restore VGA emulation (queued drawing is finished first).  The drawing
 * engine of these chips is only right in MGA mode: submissions fail with
 * -EBUSY in VGA emulation.  The state starts as found at driver load.
 */
#define MGA_ENGINE_ACQUIRE	1
#define MGA_ENGINE_RELEASE	2
#define MGA_ENGINE_GRAPHIC_MODE	3
#define MGA_ENGINE_VGA_MODE	4

struct drm_mga_engine {
	__u32 op;
	__u32 pad;
};

#if defined(__cplusplus)
}
#endif

#endif
