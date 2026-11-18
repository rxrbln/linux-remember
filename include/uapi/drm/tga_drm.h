/* SPDX-License-Identifier: MIT */
/*
 * Public header for the DEC TGA (21030) / TGA2 (21130) render driver.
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

#ifndef __TGA_DRM_H__
#define __TGA_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_TGA_GETPARAM	0x00
#define DRM_TGA_GEM_CREATE	0x01
#define DRM_TGA_GEM_MMAP	0x02
#define DRM_TGA_GEM_WAIT	0x03
#define DRM_TGA_SUBMIT		0x04
#define DRM_TGA_FB_RESERVE	0x05
#define DRM_TGA_ENGINE		0x06
#define DRM_TGA_DMA		0x07

#define DRM_IOCTL_TGA_GETPARAM   DRM_IOWR(DRM_COMMAND_BASE + DRM_TGA_GETPARAM, struct drm_tga_getparam)
#define DRM_IOCTL_TGA_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_TGA_GEM_CREATE, struct drm_tga_gem_create)
#define DRM_IOCTL_TGA_GEM_MMAP   DRM_IOWR(DRM_COMMAND_BASE + DRM_TGA_GEM_MMAP, struct drm_tga_gem_mmap)
#define DRM_IOCTL_TGA_GEM_WAIT   DRM_IOW(DRM_COMMAND_BASE + DRM_TGA_GEM_WAIT, struct drm_tga_gem_wait)
#define DRM_IOCTL_TGA_SUBMIT     DRM_IOW(DRM_COMMAND_BASE + DRM_TGA_SUBMIT, struct drm_tga_submit)
#define DRM_IOCTL_TGA_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_TGA_FB_RESERVE, struct drm_tga_fb_reserve)
#define DRM_IOCTL_TGA_ENGINE     DRM_IOW(DRM_COMMAND_BASE + DRM_TGA_ENGINE, struct drm_tga_engine)
#define DRM_IOCTL_TGA_DMA        DRM_IOW(DRM_COMMAND_BASE + DRM_TGA_DMA, struct drm_tga_dma)

#define TGA_PARAM_CHIP_ID		1	/* PCI device id: 0x0004 TGA, 0x000d TGA2 */
#define TGA_PARAM_REVISION		2	/* PCI revision */
#define TGA_PARAM_BOARD			3	/* TGA_BOARD_* */
#define TGA_PARAM_VRAM_SIZE		4	/* bytes of video memory for buffer objects */
#define TGA_PARAM_VRAM_AVAIL		5	/* VRAM_SIZE minus the pinned display area */
#define TGA_PARAM_DISPLAY_CPP		6	/* bytes per pixel of the display: 1 or 4 */
#define TGA_PARAM_TRAP			7	/* 1: TGA_PKT_TRAP accepted */
#define TGA_PARAM_DMA			8	/* 1: DRM_IOCTL_TGA_DMA available */
#define TGA_PARAM_FLIP			9	/* 1: flips at the end of frame, 0: at once */

/* Board type as tgafb and the X driver name it */
#define TGA_BOARD_8PLANE		0	/* 8 bpp */
#define TGA_BOARD_24PLANE		1	/* 32 bpp */
#define TGA_BOARD_24PLUSZ		3	/* 32 bpp, Z planes: hardware Z test */

struct drm_tga_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define TGA_GEM_DOMAIN_VRAM		0x0	/* GPU usable, evicted to system memory */
#define TGA_GEM_DOMAIN_SYSTEM		0x1	/* CPU only (CPU Z buffer, staging) */
/* DRM master only: pinned in VRAM at a display base boundary, TGA_PKT_FLIP */
#define TGA_GEM_SCANOUT			0x2

struct drm_tga_gem_create {
	__u64 size;
	__u32 flags;		/* TGA_GEM_DOMAIN_* */
	__u32 handle;		/* out */
};

struct drm_tga_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define TGA_GEM_WAIT_NOWAIT		0x1	/* return -EBUSY instead of waiting */

/* SUBMIT returns while the engine still works on it: wait before CPU
 * access to a buffer.  The wait also lets the whole engine run idle
 * (command status 0), as the vendor driver does before CPU reads.
 */
struct drm_tga_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Command submission.
 *
 * The stream is a sequence of packets, each starting with a header dword
 * built by TGA_PKT().  The kernel checks the whole stream, computes every
 * video memory address from the surface of the last TGA_PKT_STATE and
 * coordinates checked against it, and then writes the engine registers in
 * the vendor driver's order (docs/tga/3D-NOTES.md).  Engine state is not
 * preserved between submissions: TGA_PKT_STATE comes before any primitive.
 * The engine is left in simple mode at the end.  Host endian 32-bit words.
 */
#define TGA_PKT(type, ndw)		((type) | ((ndw) << 16))
#define TGA_PKT_TYPE(hdr)		((hdr) & 0xffff)
#define TGA_PKT_NDW(hdr)		((hdr) >> 16)

#define TGA_PKT_STATE			0x1	/* struct drm_tga_pkt_state */
#define TGA_PKT_SPANS			0x2	/* struct drm_tga_pkt_spans + spans */
#define TGA_PKT_LINES			0x3	/* struct drm_tga_pkt_lines + lines */
#define TGA_PKT_TRAP			0x4	/* struct drm_tga_pkt_trap + scan lines */
#define TGA_PKT_FILL			0x5	/* struct drm_tga_pkt_fill */
#define TGA_PKT_COPY			0x6	/* struct drm_tga_pkt_copy */
#define TGA_PKT_FLIP			0x7	/* struct drm_tga_pkt_flip */

#define TGA_NO_BO			0xffffffff

/* Surface formats */
#define TGA_FMT_8			0	/* 8 bpp packed, 8-plane boards */
#define TGA_FMT_32			1	/* 32 bit pixels or Z/stencil words */

/*
 * Engine mode (register 0x30 bits 7:0), the span and line modes of the
 * vendor's mode list: line base 0x02 opaque / 0x06 transparent, | 0x10 Z,
 * | 0x08 colour interpolation, | 0x20 dither (with 0x08), 0x40 sequential
 * (colour index) interpolation.  Accepted values: 0x02 0x06 0x0e 0x12 0x16
 * 0x1a 0x1e 0x2e 0x3a 0x3e 0x4e 0x5a 0x5e.  Z modes need a depth buffer.
 */
#define TGA_MODE_LINE_OPAQUE		0x02
#define TGA_MODE_LINE_TRANSPARENT	0x06
#define TGA_MODE_CINTER			0x08
#define TGA_MODE_Z			0x10
#define TGA_MODE_DITHER			0x20
#define TGA_MODE_SEQ			0x40
#define TGA_MODE_TGA2_LINE		0x80	/* TGA2 only, the vendor's line bit */
#define TGA_MODE_WIN32			0x2000	/* the vendor driver's base mode */
#define TGA_MODE_CAP_ENDS		0x8000

/*
 * Render target and fragment state of the following primitives.  Offsets
 * and pitches in bytes; colour pitch a multiple of 4 bytes, the Z buffer
 * holds 32-bit words (Z in bits 23:0, stencil in 31:24) with its own pitch.
 * rop is the GX logic op (3 = copy), stencil the stencil mode register
 * (0x58: masks, functions and ops, see docs), stencil_ref the reference
 * value ORed into every Z value (bits 31:24 of its high word).  fg is the
 * flat colour (8 bpp: the index in every byte), data the line pattern
 * (0xffff solid).
 */
struct drm_tga_pkt_state {
	__u32 color_bo;
	__u32 color_offset;
	__u32 color_pitch;
	__u32 width;		/* 1..TGA_MAX_COORD */
	__u32 height;		/* 1..TGA_MAX_COORD */
	__u32 format;		/* TGA_FMT_* */
	__u32 depth_bo;		/* TGA_NO_BO without Z modes */
	__u32 depth_offset;
	__u32 depth_pitch;
	__u32 mode;		/* TGA_MODE_* */
	__u32 rop;		/* 0..15 */
	__u32 planemask;
	__u32 stencil;
	__u32 stencil_ref;	/* 0..255 */
	__u32 fg;
	__u32 data;
};

#define TGA_MAX_COORD			2048

/* x, y coordinate word of a span or line start */
#define TGA_XY(x, y)			(((__u32)(y) << 16) | ((x) & 0xffff))

/*
 * Horizontal spans, left to right, each n pixels (1..TGA_MAX_COORD) from
 * x, y inside the target.  Words per span:
 *
 *   TGA_XY(x, y)
 *   n | z_hi << 16         z_hi: Z bits 35:32 (TGA_SPANS_Z, else 0)
 *   [z_lo]                 Z bits 31:0, 24.12 fixed (TGA_SPANS_Z)
 *   [r, g, b]              8.12 start colour (TGA_SPANS_SMOOTH), the
 *                          sequential (colour index) modes use r only
 *   [data]                 stipple row for register 0x80 (TGA_SPANS_DATA)
 *   [masks]                TGA_SPANS_MASK: (n + 15) / 16 16-bit pixel masks,
 *                          two per word, low half first; the first covers
 *                          the first ((n - 1) & 15) + 1 pixels, each later
 *                          one 16 (CPU Z test, a mode without Z)
 *
 * In a TGA_SPANS_MASK packet, n | TGA_SPAN_FULL is a span of n passing
 * pixels without mask words (driver 1.1).
 *
 * Colour bits 31:27 belong to the engine: in dither modes the kernel puts
 * the dither row (y) into R and the column (x) into G, else 0.  The
 * packet's colour and Z x increments apply to all its spans; TGA_SPANS_Z
 * and TGA_SPANS_SMOOTH must match the state's Z and interpolation modes.
 */
#define TGA_SPANS_Z			0x1
#define TGA_SPANS_SMOOTH		0x2
#define TGA_SPANS_DATA			0x4
#define TGA_SPANS_MASK			0x8
#define TGA_SPANS_FG			0x10	/* fg: the flat colour of these spans */

#define TGA_SPAN_FULL			0x8000	/* n flag, TGA_SPANS_MASK */

struct drm_tga_pkt_spans {
	__u32 flags;		/* TGA_SPANS_* */
	__u32 count;
	__s32 drdx, dgdx, dbdx;	/* 8.12, TGA_SPANS_SMOOTH */
	__u32 dzdx_lo;		/* 36-bit 24.12, TGA_SPANS_Z */
	__u32 dzdx_hi;
	__u32 fg;		/* TGA_SPANS_FG */
};

/*
 * Lines through the slope registers, as the vendor draws them: from x, y
 * for max(|dx|, |dy|) pixels, the end point itself not drawn.  Words per
 * line:
 *
 *   TGA_XY(x, y)
 *   (dy << 16) | (dx & 0xffff)    signed, not both 0
 *   [z_lo, z_hi, dz_lo, dz_hi]    TGA_LINES_Z, per major step
 *   [r, g, b, dr, dg, db]         TGA_LINES_SMOOTH, per major step
 *
 * Every pixel between start and end must be inside the target.
 */
#define TGA_LINES_Z			0x1
#define TGA_LINES_SMOOTH		0x2
#define TGA_LINES_FG			0x4	/* fg: the flat colour of these lines */

struct drm_tga_pkt_lines {
	__u32 flags;		/* TGA_LINES_* */
	__u32 count;
	__u32 fg;		/* TGA_LINES_FG */
};

/*
 * TGA2 trapezoid engine (docs/tga/3D-NOTES.md section 11, only with
 * TGA_PARAM_TRAP).  The first scan line starts at x, y; every following
 * scan line steps by the programmed edge increments, x by step pixels, or
 * by those plus one pixel along the span (step + 1 left to right, step - 1
 * right to left).  The colour and Z edge increments are those of the
 * programmed step; TGA_TRAP_CARRY says the programmed step is the carry
 * step (x step trunc(dx/dy) plus the edge sign), so the engine derives
 * the dither column.  Scan line words, one per line:
 *
 *   TGA_TRAP_LINE(code, n)  code 0: the first line, 1: step, 2: step + 1
 *                           pixel along the span; n pixels (0: none)
 *
 * Every pixel must be inside the target.  No stencil reference (the
 * vendor's trapezoid path has none), no colour bits 31:27 (as spans).
 */
#define TGA_TRAP_Z			0x1
#define TGA_TRAP_SMOOTH			0x2
#define TGA_TRAP_RTL			0x4	/* spans right to left */
#define TGA_TRAP_CARRY			0x8

#define TGA_TRAP_LINE(code, n)		(((__u32)(code) << 28) | (n))

struct drm_tga_pkt_trap {
	__u32 flags;		/* TGA_TRAP_* */
	__u32 x, y;
	__s32 step;
	__u32 nlines;
	__u32 r, g, b;		/* 8.12 start, TGA_TRAP_SMOOTH */
	__s32 drdx, dgdx, dbdx;
	__s32 dre, dge, dbe;	/* edge increments */
	__u32 z_lo, z_hi;	/* TGA_TRAP_Z, 36-bit 24.12 */
	__u32 dzdx_lo, dzdx_hi;
	__u32 dze_lo, dze_hi;
};

/* Solid fill of a rectangle in block fill mode (colour or Z clear) */
struct drm_tga_pkt_fill {
	__u32 bo;
	__u32 offset;
	__u32 pitch;		/* bytes */
	__u32 format;		/* TGA_FMT_* */
	__u32 x, y;
	__u32 width, height;	/* x + width, y + height <= TGA_MAX_COORD */
	__u32 color;
	__u32 planemask;
};

/*
 * Screen to screen copy in copy mode, line by line in 32 (16) pixel chunks
 * as the X driver copies forwards.  Source and destination must not
 * overlap; no destination line may start in the first 8 bytes of video
 * memory unless its alignment within 8 bytes is at least the source's
 * (the residue priming store lands 8 bytes before it).
 */
struct drm_tga_pkt_copy {
	__u32 src_bo;
	__u32 src_offset;
	__u32 src_pitch;	/* bytes */
	__u32 dst_bo;
	__u32 dst_offset;
	__u32 dst_pitch;	/* bytes */
	__u32 format;		/* TGA_FMT_* */
	__u32 src_x, src_y;
	__u32 dst_x, dst_y;
	__u32 width, height;	/* x + width, y + height <= TGA_MAX_COORD */
};

/*
 * DRM master only: display start at a TGA_GEM_SCANOUT buffer or at offset
 * 0 of the reservation (the screen), after the preceding packets: the new
 * start is written at the first end of frame with the engine idle.  The
 * buffer shown before stays on screen until then; later submissions
 * writing it wait for the flip.  The offset is a multiple of the video
 * base unit (2048 or 4096 pixels, DEEP bit 9), the buffer has the
 * display's pitch.
 */
struct drm_tga_pkt_flip {
	__u32 bo;
	__u32 offset;
};

#define TGA_SUBMIT_BO_READ		0x1
#define TGA_SUBMIT_BO_WRITE		0x2

struct drm_tga_submit_bo {
	__u32 handle;
	__u32 flags;		/* TGA_SUBMIT_BO_* */
};

struct drm_tga_submit {
	__u64 bos;		/* struct drm_tga_submit_bo array */
	__u64 cmds;		/* packet stream */
	__u32 nr_bos;
	__u32 cmds_size;	/* bytes */
	__u32 flags;		/* must be zero */
	__u32 pad;
};

/* DRM master only: pin the scanout area (with the chip cursor image at
 * offset 0) at the start of video memory for the display driver, replacing
 * the console reservation made at load.  Released by a request with size 0
 * or when the file is closed.
 */
struct drm_tga_fb_reserve {
	__u64 size;
	__u32 handle;		/* out */
	__u32 pad;
};

/* DRM master only: exclusive engine access for the display driver,
 * command submission is stalled until released or the file is closed.
 */
#define TGA_ENGINE_ACQUIRE		1
#define TGA_ENGINE_RELEASE		2

struct drm_tga_engine {
	__u32 op;
	__u32 pad;
};

/*
 * DRM master only, TGA2: host to video memory copy by bus master DMA as
 * the vendor driver does it (DMA read copy mode, one transfer per source
 * page, at most 8 KiB).  The rectangle at x, y of the buffer object gets
 * height rows of width pixels from user memory; the call returns when the
 * transfer is done.  -EINVAL for a first destination longword the
 * alignment shift would move below video memory.
 */
struct drm_tga_dma {
	__u64 src;		/* user pointer */
	__u32 src_pitch;	/* bytes */
	__u32 dst_bo;
	__u32 dst_offset;
	__u32 dst_pitch;	/* bytes */
	__u32 format;		/* TGA_FMT_* */
	__u32 x, y;
	__u32 width, height;
	__u32 flags;		/* must be zero */
};

#if defined(__cplusplus)
}
#endif

#endif
