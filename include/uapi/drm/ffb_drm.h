/* SPDX-License-Identifier: MIT */
/* ffb_drm.h -- Public header for the Sun Creator/Creator3D/Elite3D driver
 *
 * Copyright (C) 2000 David S. Miller (davem@redhat.com)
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

#ifndef __FFB_DRM_H__
#define __FFB_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

/*
 * The FFB renders by writes to the frame buffer controller (FBC) registers,
 * there is no DMA engine.  Render targets are the fixed frame buffer planes:
 * A and B (32-bit xBGR, the X byte holding the window ID planes) and C
 * (28-bit Z, 4-bit Y/stencil on top), all addressed in screen coordinates.
 *
 * The DRM master (the X server) describes the part of a plane belonging to
 * a window as a "view" buffer object: plane, screen rectangle and window ID
 * (WID).  Clients get views by GEM name and bind them for rendering; the
 * kernel then keeps the WID match test, the WID register and the view clip
 * in force, so every pixel write is limited to pixels of that window.
 */

#define DRM_FFB_GETPARAM	0x00
#define DRM_FFB_CTX_CREATE	0x01
#define DRM_FFB_CTX_DESTROY	0x02
#define DRM_FFB_SUBMIT		0x03
#define DRM_FFB_WAIT		0x04
#define DRM_FFB_PIXELS		0x05
#define DRM_FFB_VIEW_INFO	0x06
#define DRM_FFB_VIEW_CREATE	0x07
#define DRM_FFB_VIEW_UPDATE	0x08
#define DRM_FFB_VIEW_EXCHANGE	0x09
#define DRM_FFB_PAINT_WID	0x0a
#define DRM_FFB_ENGINE		0x0b
#define DRM_FFB_PICK		0x0c

#define DRM_IOCTL_FFB_GETPARAM	   DRM_IOWR(DRM_COMMAND_BASE + DRM_FFB_GETPARAM, struct drm_ffb_getparam)
#define DRM_IOCTL_FFB_CTX_CREATE   DRM_IOWR(DRM_COMMAND_BASE + DRM_FFB_CTX_CREATE, struct drm_ffb_ctx)
#define DRM_IOCTL_FFB_CTX_DESTROY  DRM_IOW(DRM_COMMAND_BASE + DRM_FFB_CTX_DESTROY, struct drm_ffb_ctx)
#define DRM_IOCTL_FFB_SUBMIT	   DRM_IOW(DRM_COMMAND_BASE + DRM_FFB_SUBMIT, struct drm_ffb_submit)
#define DRM_IOCTL_FFB_WAIT	   DRM_IOW(DRM_COMMAND_BASE + DRM_FFB_WAIT, struct drm_ffb_wait)
#define DRM_IOCTL_FFB_PIXELS	   DRM_IOW(DRM_COMMAND_BASE + DRM_FFB_PIXELS, struct drm_ffb_pixels)
#define DRM_IOCTL_FFB_VIEW_INFO	   DRM_IOWR(DRM_COMMAND_BASE + DRM_FFB_VIEW_INFO, struct drm_ffb_view_info)
#define DRM_IOCTL_FFB_VIEW_CREATE  DRM_IOWR(DRM_COMMAND_BASE + DRM_FFB_VIEW_CREATE, struct drm_ffb_view_create)
#define DRM_IOCTL_FFB_VIEW_UPDATE  DRM_IOW(DRM_COMMAND_BASE + DRM_FFB_VIEW_UPDATE, struct drm_ffb_view_update)
#define DRM_IOCTL_FFB_VIEW_EXCHANGE DRM_IOW(DRM_COMMAND_BASE + DRM_FFB_VIEW_EXCHANGE, struct drm_ffb_view_exchange)
#define DRM_IOCTL_FFB_PAINT_WID	   DRM_IOW(DRM_COMMAND_BASE + DRM_FFB_PAINT_WID, struct drm_ffb_paint_wid)
#define DRM_IOCTL_FFB_ENGINE	   DRM_IOW(DRM_COMMAND_BASE + DRM_FFB_ENGINE, struct drm_ffb_engine)
#define DRM_IOCTL_FFB_PICK	   DRM_IOWR(DRM_COMMAND_BASE + DRM_FFB_PICK, struct drm_ffb_pick)

#define FFB_PARAM_BOARD		1	/* FFB_BOARD_* */
#define FFB_PARAM_CAPS		2	/* FFB_CAP_* */
#define FFB_PARAM_WIDTH		3	/* screen size in pixels */
#define FFB_PARAM_HEIGHT	4
#define FFB_PARAM_OF_NODE	5	/* OpenFirmware phandle of the board */
#define FFB_PARAM_CMDS_MAX	6	/* max bytes of one command stream */

#define FFB_BOARD_FFB1		1	/* Creator, Creator3D (FFB1) */
#define FFB_BOARD_FFB2		2	/* Creator3D series 2 (FFB2) */
#define FFB_BOARD_FFB2PLUS	3	/* FFB2+, 3DRAM-III with stencil */
#define FFB_BOARD_AFB		4	/* Elite3D */

#define FFB_CAP_DOUBLE_BUFFER	0x1	/* plane B available */
#define FFB_CAP_Z_BUFFER	0x2	/* plane C available */
#define FFB_CAP_STENCIL		0x4	/* 4-bit stencil test in plane C (Elite3D) */
#define FFB_CAP_FLOATS		0x8	/* Elite3D float processors with microcode */
#define FFB_CAP_PICK		0x10	/* pick hit detection (Elite3D) */
#define FFB_CAP_FAST_FILL	0x20	/* FFB_PKT_FILL may use fast fills */

struct drm_ffb_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Rendering context: the kernel keeps and restores the register state */
struct drm_ffb_ctx {
	__u32 ctx_id;		/* out for CREATE */
	__u32 pad;
};

#define FFB_PLANE_A		0
#define FFB_PLANE_B		1
#define FFB_PLANE_C		2

/*
 * Command submission.
 *
 * The stream consists of 32-bit host endian words.  A header built by
 * FFB_CMD_REGS(reg, n) is followed by n values written to the n consecutive
 * registers starting at byte offset reg; a header built by
 * FFB_CMD_PKT(type, n) is followed by an n word kernel packet.
 *
 * Register writes are executed in order, each one is checked against the
 * register class and the current binding.  A rejected stream may have been
 * executed partially.  Coordinates in vertex, clip and font registers are
 * screen coordinates; FFB_PKT_BIND must precede drawing in each submission,
 * without a binding no plane is written.  The WB and RB fields of the FBC
 * register select the bound views instead of planes: A is color[0], B is
 * color[1] and C the depth view, so the stream stays valid when the views
 * are exchanged by a buffer flip.  Other fields of zero in the FBC, PPC,
 * CMP and ROP registers keep their previous value, as on the hardware.
 * The register state of a context is kept by the kernel across
 * submissions.
 */
#define FFB_CMD_REGS(reg, n)	(((__u32)(n) << 16) | (((reg) >> 2) & 0x7ff))
#define FFB_CMD_PKT(type, n)	(((__u32)(n) << 16) | 0x8000 | (type))
#define FFB_CMD_COUNT(hdr)	((hdr) >> 16)
#define FFB_CMD_IS_PKT(hdr)	(((hdr) & 0x8000) != 0)
#define FFB_CMD_REG(hdr)	(((hdr) & 0x7ff) << 2)
#define FFB_CMD_TYPE(hdr)	((hdr) & 0x7fff)

/* Bind views (indices into the submit bo list) as render targets: up to two
 * color views (planes A/B) and a depth view (plane C) of the same window.
 */
#define FFB_PKT_BIND		1	/* struct drm_ffb_pkt_bind */
/* Copy a rectangle between color views, coordinates relative to the views */
#define FFB_PKT_COPY		2	/* struct drm_ffb_pkt_copy */
/*
 * FFB_CAP_FLOATS: a float processor command, word 0 the opcode followed by
 * its parameter words.  The kernel keeps the last command of each kind
 * (and light or clip plane slot) per context and restores them.
 * FFB_AFB_TEX_LOAD_END {0} ends a texture tile download.
 */
#define FFB_PKT_FLOAT		3
#define FFB_AFB_TEX_LOAD_END	0x0c000021
/* FFB_CAP_FLOATS: words for the float input stream port, routed by FCO */
#define FFB_PKT_STREAM		4
/*
 * Fill a screen rectangle like DRAWOP RECTANGLE with the current state.
 * With FFB_CAP_FAST_FILL the kernel uses the frame buffer's block or page
 * fill when the state overwrites with constant color, Z and Y under full
 * plane masks and all bound views are FFB_VIEW_UNOBSCURED.  A page fill
 * needs every bound plane written completely: RGB of color views, Z and
 * Y of the depth view.
 */
#define FFB_PKT_FILL		5	/* struct drm_ffb_pkt_fill */

#define FFB_NO_BO		0xffffffff

struct drm_ffb_pkt_bind {
	__u32 color[2];
	__u32 depth;
	__u32 pad;
};

struct drm_ffb_pkt_fill {
	__s32 x, y;
	__u32 width, height;
};

struct drm_ffb_pkt_copy {
	__u32 src;
	__u32 dst;
	__s32 src_x, src_y;
	__s32 dst_x, dst_y;
	__u32 width, height;
};

struct drm_ffb_submit {
	__u64 bos;		/* __u32 GEM handle array */
	__u64 cmds;		/* command stream */
	__u32 nr_bos;
	__u32 cmds_size;	/* bytes */
	__u32 ctx_id;
	__u32 flags;		/* must be zero */
};

/* Wait until the engine has executed all submitted commands */
struct drm_ffb_wait {
	__u32 flags;		/* must be zero */
	__u32 pad;
};

/*
 * CPU pixel transfer between user memory and a view, coordinates relative
 * to the view, rows top to bottom, one host endian 32-bit word per pixel.
 * Color views: 0xXXBBGGRR, the X (WID) byte is ignored on writes and writes
 * only reach pixels of the view's window.  Depth views: Z in bits 0-27 and
 * Y in bits 28-31 on reads, writes only update Z.  Pixels outside the
 * screen read as zero.  With FFB_PIXELS_STENCIL depth view writes update
 * only Y (FFB_CAP_STENCIL).
 */
#define FFB_PIXELS_READ		0
#define FFB_PIXELS_WRITE	1

#define FFB_PIXELS_STENCIL	0x1	/* flags */

struct drm_ffb_pixels {
	__u32 handle;
	__u32 op;		/* FFB_PIXELS_* */
	__s32 x, y;
	__u32 width, height;
	__u64 data;
	__u32 stride;		/* bytes */
	__u32 flags;		/* must be zero */
};

/* Current geometry of a view, seq changes with every update */
struct drm_ffb_view_info {
	__u32 handle;
	__u32 plane;		/* out, FFB_PLANE_* */
	__s32 x, y;		/* out, screen position */
	__u32 width, height;	/* out, zero when revoked */
	__u32 wid;		/* out */
	__u32 seq;		/* out */
};

/* DRM master only: create a view of a window */
struct drm_ffb_view_create {
	__u32 plane;
	__u32 wid;
	__s32 x, y;
	__u32 width, height;
	__u32 handle;		/* out */
	__u32 pad;
};

/* DRM master only: move/resize a view, a size of zero revokes it.
 * FFB_VIEW_UNOBSCURED: the window's clip list is its whole rectangle on
 * the screen, fast fills ignoring the window IDs stay inside it.
 */
#define FFB_VIEW_UNOBSCURED	0x1

struct drm_ffb_view_update {
	__u32 handle;
	__u32 wid;
	__s32 x, y;
	__u32 width, height;
	__u32 flags;
	__u32 pad;
};

/* DRM master only: exchange the planes of two views after a buffer flip,
 * waits for the engine to finish rendering to them first.
 */
struct drm_ffb_view_exchange {
	__u32 handle[2];
};

/* DRM master only: write a WID into the X planes of the given rectangles */
#define FFB_PAINT_PLANE_A	0x1
#define FFB_PAINT_PLANE_B	0x2

struct drm_ffb_paint_wid {
	__u64 rects;		/* struct drm_clip_rect array, screen coordinates */
	__u32 nr_rects;
	__u32 wid;
	__u32 planes;		/* FFB_PAINT_PLANE_* */
	__u32 pad;
};

/* DRM master only: exclusive access to the FBC for the X server, command
 * submission is stalled until released or the file is closed.
 */
#define FFB_ENGINE_ACQUIRE	1
#define FFB_ENGINE_RELEASE	2

struct drm_ffb_engine {
	__u32 op;
	__u32 pad;
};

/*
 * FFB_CAP_PICK: detect whether any pixel passed the tests between BEGIN
 * and END, for occlusion queries.  Commands submitted before BEGIN do not
 * count, END waits for the engine and returns result 1 for a hit.
 */
#define FFB_PICK_BEGIN		1
#define FFB_PICK_END		2

struct drm_ffb_pick {
	__u32 ctx_id;
	__u32 op;		/* FFB_PICK_* */
	__u32 result;		/* out for END */
	__u32 pad;
};

/* Register byte offsets in the FBC */
#define FFB_REG_ALPHA		0x00c
#define FFB_REG_RED		0x010
#define FFB_REG_GREEN		0x014
#define FFB_REG_BLUE		0x018
#define FFB_REG_Z		0x01c
#define FFB_REG_Y		0x020
#define FFB_REG_X		0x024
#define FFB_REG_RYF		0x030
#define FFB_REG_RXF		0x034
#define FFB_REG_DMYF		0x040
#define FFB_REG_DMXF		0x044
#define FFB_REG_EBYI		0x050
#define FFB_REG_EBXI		0x054
#define FFB_REG_BY		0x060
#define FFB_REG_BX		0x064
#define FFB_REG_DY		0x068
#define FFB_REG_DX		0x06c
#define FFB_REG_BH		0x070
#define FFB_REG_BW		0x074
#define FFB_REG_PPC		0x200
#define FFB_REG_WID		0x204	/* kernel only */
#define FFB_REG_FG		0x208
#define FFB_REG_BG		0x20c
#define FFB_REG_CONSTY		0x210
#define FFB_REG_CONSTZ		0x214
#define FFB_REG_XCLIP		0x218
#define FFB_REG_DCSS		0x21c
#define FFB_REG_VCLIPMIN	0x220
#define FFB_REG_VCLIPMAX	0x224
#define FFB_REG_VCLIPZMIN	0x228
#define FFB_REG_VCLIPZMAX	0x22c
#define FFB_REG_DCSF		0x230
#define FFB_REG_DCSB		0x234
#define FFB_REG_DCZF		0x238
#define FFB_REG_DCZB		0x23c
#define FFB_REG_BLENDC		0x244
#define FFB_REG_BLENDC1		0x248
#define FFB_REG_BLENDC2		0x24c
#define FFB_REG_FBC		0x254
#define FFB_REG_ROP		0x258
#define FFB_REG_CMP		0x25c
#define FFB_REG_MATCHAB		0x260	/* kernel only */
#define FFB_REG_MATCHC		0x264
#define FFB_REG_MAGNAB		0x268
#define FFB_REG_MAGNC		0x26c
#define FFB_REG_PMASK		0x290
#define FFB_REG_XPMASK		0x294	/* kernel only */
#define FFB_REG_YPMASK		0x298
#define FFB_REG_ZPMASK		0x29c
#define FFB_REG_AUXCLIP(n)	(0x2a0 + (n) * 8)	/* min, max */
#define FFB_REG_DRAWOP		0x300
#define FFB_REG_LPAT		0x30c
#define FFB_REG_FONTXY		0x314
#define FFB_REG_FONTW		0x318
#define FFB_REG_FONTINC		0x31c
#define FFB_REG_FONT		0x320
#define FFB_REG_STENCIL		0x338	/* FFB_CAP_STENCIL */
#define FFB_REG_STENCILCTL	0x33c	/* FFB_CAP_STENCIL */
#define FFB_REG_DCSS1		0x350	/* FFB2 and later */
#define FFB_REG_DCSS2		0x354
#define FFB_REG_DCSS3		0x358
#define FFB_REG_DCS2		0x360
#define FFB_REG_DCS3		0x364
#define FFB_REG_DCS4		0x368
#define FFB_REG_DCD2		0x370
#define FFB_REG_DCD3		0x374
#define FFB_REG_DCD4		0x378
#define FFB_REG_PATTERN(n)	(0x380 + (n) * 4)	/* 32 words */

/* Elite3D float processors and texture unit, FFB_CAP_FLOATS */
#define FFB_REG_AFB_TPPCR	0x340	/* texture pixel processor control */
#define FFB_REG_AFB_TEXENV	0x344	/* GL_BLEND env color, ABGR */
#define FFB_REG_AFB_TEXFMT	0x348
#define FFB_REG_AFB_TEXLVL	0x34c
#define FFB_REG_AFB_MER		0x980	/* 0x03, texturing 0x20 off / 0x30 on */
#define FFB_REG_AFB_ATTR	0x1000	/* vertex attributes, +0x200 launches */
#define FFB_REG_AFB_XHR		0x1080	/* vertex header / sequencing */
#define FFB_REG_AFB_FCO(n)	(0x1510 + (n) * 4)	/* stream routing, 4 words */
#define FFB_REG_AFB_PRIM	0x1530	/* primitive header */
#define FFB_REG_AFB_RASTER	0x1538	/* raster primitive kind */
#define FFB_REG_AFB_SHADE	0x153c	/* flat shading */
#define FFB_REG_AFB_INMODE	0x1554	/* 0x17 geometry, 0x3e texture load */
#define FFB_REG_AFB_DLADDR	0x1558
#define FFB_REG_AFB_DLCTL	0x155c

/* Draw operations available to clients */
#define FFB_DRAWOP_DOT		0x00
#define FFB_DRAWOP_AADOT	0x01
#define FFB_DRAWOP_BRLINECAP	0x02
#define FFB_DRAWOP_BRLINEOPEN	0x03
#define FFB_DRAWOP_DDLINE	0x04
#define FFB_DRAWOP_AALINE	0x05
#define FFB_DRAWOP_TRIANGLE	0x06
#define FFB_DRAWOP_POLYGON	0x07
#define FFB_DRAWOP_RECTANGLE	0x08

#if defined(__cplusplus)
}
#endif

#endif
