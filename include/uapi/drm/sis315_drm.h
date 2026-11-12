/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Public header of the SiS 310 family (315, 315PRO, 330, 650/740,
 * 660/661/760) render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Packet framing, registers and fences as documented in docs/sis315
 * (QUEUE-NOTES.md, 3D-NOTES.md, TRACE-NOTES.md) of the remember project.
 */

#ifndef __SIS315_DRM_H__
#define __SIS315_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_SIS315_GETPARAM	0x00
#define DRM_SIS315_GEM_CREATE	0x01
#define DRM_SIS315_GEM_MMAP	0x02
#define DRM_SIS315_GEM_WAIT	0x03
#define DRM_SIS315_SUBMIT	0x04
#define DRM_SIS315_WAIT		0x05
#define DRM_SIS315_FB_RESERVE	0x06
#define DRM_SIS315_ENGINE	0x07
#define DRM_SIS315_SCANOUT	0x08

#define DRM_IOCTL_SIS315_GETPARAM   DRM_IOWR(DRM_COMMAND_BASE + DRM_SIS315_GETPARAM, struct drm_sis315_getparam)
#define DRM_IOCTL_SIS315_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_SIS315_GEM_CREATE, struct drm_sis315_gem_create)
#define DRM_IOCTL_SIS315_GEM_MMAP   DRM_IOWR(DRM_COMMAND_BASE + DRM_SIS315_GEM_MMAP, struct drm_sis315_gem_mmap)
#define DRM_IOCTL_SIS315_GEM_WAIT   DRM_IOW(DRM_COMMAND_BASE + DRM_SIS315_GEM_WAIT, struct drm_sis315_gem_wait)
#define DRM_IOCTL_SIS315_SUBMIT     DRM_IOWR(DRM_COMMAND_BASE + DRM_SIS315_SUBMIT, struct drm_sis315_submit)
#define DRM_IOCTL_SIS315_WAIT       DRM_IOW(DRM_COMMAND_BASE + DRM_SIS315_WAIT, struct drm_sis315_wait)
#define DRM_IOCTL_SIS315_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_SIS315_FB_RESERVE, struct drm_sis315_fb_reserve)
#define DRM_IOCTL_SIS315_ENGINE     DRM_IOWR(DRM_COMMAND_BASE + DRM_SIS315_ENGINE, struct drm_sis315_engine)
#define DRM_IOCTL_SIS315_SCANOUT    DRM_IOW(DRM_COMMAND_BASE + DRM_SIS315_SCANOUT, struct drm_sis315_scanout)

/* Family codes of the vendor ICD (GetChipVer), SIS315_PARAM_FAMILY */
#define SIS315_FAMILY_UNKNOWN	0x000	/* variant without vendor 3D table */
#define SIS315_FAMILY_310	0x100	/* 0x0310: no 3D in the vendor ICD */
#define SIS315_FAMILY_315	0x200	/* 0x0315: no 3D in the vendor ICD */
#define SIS315_FAMILY_325	0x400	/* 315PRO/315E, 650/651/M650/740, 661 */
#define SIS315_FAMILY_330	0x800	/* 330 (Xabre), 660, 760 */

/* Vendor sub id, SIS315_PARAM_CHIP; 0 where the ICD sets none */
#define SIS315_CHIP_NONE	0x000	/* 310, 315, 315PRO */
#define SIS315_CHIP_740		0x401
#define SIS315_CHIP_640		0x402
#define SIS315_CHIP_650		0x403	/* 650, 651, M650 */
#define SIS315_CHIP_330		0x800
#define SIS315_CHIP_660		0x801
#define SIS315_CHIP_661		0x802
#define SIS315_CHIP_760		0x803

#define SIS315_PARAM_PCI_ID		1	/* PCI device id */
#define SIS315_PARAM_PCI_REV		2	/* PCI revision */
#define SIS315_PARAM_HOST_ID		3	/* SiS north bridge device id of IGPs, else 0 */
#define SIS315_PARAM_FAMILY		4	/* SIS315_FAMILY_* */
#define SIS315_PARAM_CHIP		5	/* SIS315_CHIP_* */
#define SIS315_PARAM_3D			6	/* 1: 3D packets accepted */
#define SIS315_PARAM_TESTED		7	/* 1: chip verified on hardware */
#define SIS315_PARAM_VRAM_SIZE		8	/* bytes of video memory */
#define SIS315_PARAM_VRAM_AVAIL		9	/* VRAM_SIZE minus pinned areas */
#define SIS315_PARAM_QUEUE_OFFSET	10	/* command queue, video memory offset */
#define SIS315_PARAM_QUEUE_SIZE		11	/* command queue bytes */
#define SIS315_PARAM_MAX_SUBMIT		12	/* max cmds_size of one submission */
#define SIS315_PARAM_FLIP		13	/* 1: SIS315_KPKT_FLIP and SCANOUT available */
#define SIS315_PARAM_COARSE_Z		14	/* 1: coarse Z registers accepted (see below) */
#define SIS315_PARAM_VBUF		15	/* 1: indexed buffer mode accepted (see below) */

struct drm_sis315_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define SIS315_GEM_DOMAIN_VRAM		0x0	/* GPU usable, evicted to system memory */
#define SIS315_GEM_DOMAIN_SYSTEM	0x1	/* CPU only staging memory */

struct drm_sis315_gem_create {
	__u64 size;
	__u32 flags;		/* SIS315_GEM_DOMAIN_* */
	__u32 handle;		/* out */
};

struct drm_sis315_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define SIS315_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define SIS315_GEM_WAIT_READ	0x2	/* CPU only reads, wait for GPU writes */

struct drm_sis315_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Command stream.
 *
 * Host endian dwords, the kernel stores them little endian into the
 * command queue.  The stream consists of the hardware packets below and
 * kernel packets; the kernel validates every packet, patches buffer
 * addresses from the relocation list and appends its fence.  The total
 * length need not be a multiple of 16 bytes, the kernel pads with NIL.
 *
 * Hardware packets (QUEUE-NOTES.md "Packet framing"):
 *   SIS315_REG(reg), value                  one 3D register
 *   SIS315_BURST(reg), SIS315_LEN(n), n     registers reg, reg + 4, ...
 *   SIS315_VERTICES, SIS315_LEN(n), n       vertex data (draws)
 *   SIS315_NIL / SIS315_NIL_3D              one padding dword
 * 2D register writes and 2D packets from user space are refused, 2D
 * operations are kernel packets.
 */
#define SIS315_REG(reg)		(0x36800000u | (reg))
#define SIS315_BURST(reg)	(0x768a0000u | (reg))
#define SIS315_VERTICES		0xb68a0000u
#define SIS315_LEN(n)		(0x62100000u | (n))
#define SIS315_LEN_MASK		0x000fffffu
#define SIS315_NIL		0x168f0000u
#define SIS315_NIL_3D		0x368f0000u

/* Kernel packet: header, then ndw dwords of the packet structure */
#define SIS315_KPKT(type, ndw)	(0xc0000000u | ((type) << 16) | (ndw))
#define SIS315_KPKT_TYPE(hdr)	(((hdr) >> 16) & 0xff)
#define SIS315_KPKT_NDW(hdr)	((hdr) & 0xffff)
#define SIS315_IS_KPKT(hdr)	(((hdr) & 0xff000000u) == 0xc0000000u)

#define SIS315_KPKT_FILL	0x1	/* struct drm_sis315_kpkt_fill */
#define SIS315_KPKT_BLIT	0x2	/* struct drm_sis315_kpkt_blit */
#define SIS315_KPKT_FLIP	0x3	/* struct drm_sis315_kpkt_flip, DRM master only */

/*
 * 3D registers whose value is a video memory address.  Every write of one
 * (also inside a burst) needs a relocation for its value dword; the value
 * written by user space holds only the flag bits listed, the kernel adds
 * the address of the buffer object at reloc offset.  Addresses are 16 byte
 * aligned.
 */
#define SIS315_REG_Z_ADDR	0x8b14	/* address >> 2, flags 0 or 0x2c000000 */
#define SIS315_REG_COLOR_ADDR	0x8b28	/* address >> 1, flags 0 or 0x58000000 */
#define SIS315_TEX_STAGES	4
#define SIS315_TEX_LEVELS	12
#define SIS315_REG_TEX_STAGE(s)	 (0x8ba0 + 0x60 * (s))
#define SIS315_REG_TEX_LEVEL(s, l) (SIS315_REG_TEX_STAGE(s) + 0x18 + 4 * (l))	/* address, flags 0 */
#define SIS315_REG_VB_ADDR	0x8ac0	/* vertex buffer, flags 0 (family 0x400) */

/*
 * Registers tracked for the draw checks (TRACE-NOTES.md "Frame buffer /
 * Z setup", "Texture stage registers"):
 *   0x8b00 enables: bits 19 depth test, 20 Z write, 22 stencil test (Z
 *          buffer used); [14:12] number of texture stages in use, bits
 *          9 / 10 alone use stage 0
 *   0x8b20 [11:0] colour pitch / 4, [23:16] format 0x11 RGB565, 0x33 ARGB8888
 *   0x8b08 [11:0] Z pitch / 4, bit 23 32 bit Z (Z24S8, Z32), else Z16
 *   0x8b64 / 0x8b68 y / x clip: [25:13] min, [12:0] max inclusive,
 *          bits 31:26 must be 0 at a draw
 *   stage +0x00 [31:24] format, [15:12] texture type (must be 0: no 3D or
 *          cube maps), [11:8] mip levels - 1; +0x04 bits 31:20 (AGP level
 *          flags) must be 0; +0x08 width << 12 | height; +0x48 + 4 (l / 2)
 *          level pitch codes e << 9 | m (pitch m << e), even level in
 *          [31:16], bits 15:13 0; code 0 repeats one row
 *   0x8ae0 [25:20] dwords per vertex
 *
 * Draws (SIS315_VERTICES): the vertex dword count is a non-zero multiple
 * of the vertex size.  Colour address and both clip registers must have
 * been written in the same submission; rows 0..ymax of the colour buffer
 * up to pixel xmax lie inside its buffer object (clip maxima are
 * inclusive: a 640x480 buffer takes 639 / 479).  With depth test, Z write
 * or stencil test the same holds for the Z address (on the 660 and 760
 * the Z rows extend 8 pixels further).  Each texture stage in use has
 * every level 0..n written in the submission, (rows - 1) * pitch + max(
 * pitch, 4 * level width) inside its buffer object (DXT: rows of 4x4
 * blocks).
 *
 * Coarse Z (family 0x400 except the 661, vendor mode 1): 0x8a84 [30:27]
 * 0, 0x2 or 0x3 (bit 28 mode 1, bit 27 with Z writes / clears); 0x8a90
 * the coarse Z buffer (relocated, value 0), 0x8a94 0, 0x8a98 pitch << 14
 * | pitch (bytes), 0x8a9c clear value << 16 | (blocks w / 4) << 8 |
 * (blocks h / 4), one 8 byte entry per 8x4 pixel block.  With bit 28 at a
 * draw, and for 0x8d5c = 0x40 (coarse Z clear, bits 28 and 27 set), the
 * coarse Z address is written in the same submission and rows 0..h - 1
 * of w entries plus the block of the clip maxima lie inside its writable
 * buffer object.
 *
 * Indexed buffer mode (family 0x400, SIS315_PARAM_VBUF; 3D-NOTES.md
 * "Vertex buffer and indexed buffer mode"): 0x8ac0 the vertex buffer
 * (relocated, value 0, READ bo), 0x8ac8 = SIS315_VB_CTL_INDEXED, 0x8ad0 =
 * 1, 0x8ae8 with SIS315_PRIM_INDEXED and without SIS315_PRIM_INLINE, 0x8ae0
 * [19:0] the index count.  SIS315_VERTICES then carries 16 bit indices,
 * two per dword, the first in bits 15:0 of the host endian dword, an odd
 * count padded: count + 1 = 2 * dwords or count = 2 * dwords.  The address
 * is written in the same submission and (largest index + 1) vertices of
 * 0x8ae0 [25:20] dwords lie inside its bo.  Draws with 0x8ad0 = 0 take
 * 0x8ae0 [19:0] = 0 and 0x8ae8 without SIS315_PRIM_INDEXED; the kernel
 * ends a submission that left 0x8ad0 = 1 with 0x8ad0 = 0 and both bits
 * cleared.
 *
 * Refused: 0x8b70-0x8b78 (kernel fences), 0x8ac4, 0x8acc (non-indexed
 * vertex buffer mode), 0x8ac0-0x8ad0 on family 0x800,
 * 0x8a90-0x8a9c and 0x8d5c outside the coarse Z rules, the stereo targets
 * 0x8b10, 0x8b1c, 0x8b2c-0x8b34 and parameters 0x8aec-0x8af4, other 0x8a84
 * coarse Z bits 0x58000000, 0x8b60 other than 0, 0x8d60 values other than
 * the end of list (2 on family 0x400, 3 on 0x800), registers of the other
 * family and anything not written by the vendor ICD.  0x8d64 takes 2 only,
 * 0x8ad4 / 0x8ad8 0 only.
 *
 * Hardware state is kept between submissions, but other clients may
 * change it: emit the full state in every submission like the vendor ICD
 * does after each dispatch, and end each list with the family's end of
 * list and cache clear sequences (3D-NOTES.md "Per chip differences").
 */

#define SIS315_VB_CTL_INDEXED	0x40000000u	/* 0x8ac8 */
#define SIS315_PRIM_INDEXED	0x00000040u	/* 0x8ae8: indices in the stream */
#define SIS315_PRIM_INLINE	0x00000080u	/* 0x8ae8: vertices in the stream */
#define SIS315_VB_COUNT_MASK	0x000fffffu	/* 0x8ae0: index count */

/* Address relocation, sorted by dword */
#define SIS315_NO_BO		0xffffffffu	/* kernel scratch page, offset 0 */

struct drm_sis315_reloc {
	__u32 dword;		/* index of the value dword in cmds */
	__u32 bo;		/* index into the bo list or SIS315_NO_BO */
	__u32 offset;		/* byte offset in the buffer object */
	__u32 pad;
};

/*
 * 2D operations, video memory only: offsets 16 byte aligned, pitches
 * multiples of 4 up to 0xfffc bytes, cpp 1, 2 or 4, x + width <= 4096,
 * height <= 2048 (with pitches not a multiple of 16 also y + height).
 * The kernel emits the register sequences of the xf86-video-sis 315 VRAM
 * queue path (ROP copy).
 */
struct drm_sis315_kpkt_fill {
	__u32 bo;
	__u32 offset;
	__u32 pitch;		/* bytes */
	__u32 cpp;
	__u32 x, y;
	__u32 width, height;
	__u32 value;		/* pixel value, also for Z / stencil buffers */
	__u32 pad;
};

/* Screen to screen copy, source and destination may overlap */
struct drm_sis315_kpkt_blit {
	__u32 src_bo;
	__u32 src_offset;
	__u32 src_pitch;	/* bytes */
	__u32 dst_bo;
	__u32 dst_offset;
	__u32 dst_pitch;	/* bytes */
	__u32 cpp;
	__u32 src_x, src_y;
	__u32 dst_x, dst_y;
	__u32 width, height;
	__u32 pad;
};

/*
 * Display flip (docs/sis315/D3D-NOTES.md "Display flip"), at most one per
 * submission: once the engine reaches the packet, CRT1 shows the image at
 * offset in bo, which has the display's pitch and format; pitch and
 * height only bound it inside the bo (READ flag).  Vsync flips take effect
 * at the vertical retrace.  Submissions and GEM_WAIT writing an image a
 * flip moved away from wait until that flip took effect.  The kernel
 * keeps flipped images in place; SIS315_SCANOUT_RESTORE shows the CRTC
 * start address of the display driver again.
 */
#define SIS315_FLIP_NOVSYNC	0x1	/* switch at once, may tear */

struct drm_sis315_kpkt_flip {
	__u32 bo;
	__u32 offset;		/* bytes, 16 byte aligned */
	__u32 pitch;		/* bytes */
	__u32 height;
	__u32 flags;		/* SIS315_FLIP_* */
	__u32 pad;
};

#define SIS315_SUBMIT_BO_READ	0x1
#define SIS315_SUBMIT_BO_WRITE	0x2

struct drm_sis315_submit_bo {
	__u32 handle;
	__u32 flags;		/* SIS315_SUBMIT_BO_* */
};

struct drm_sis315_submit {
	__u64 bos;		/* struct drm_sis315_submit_bo array */
	__u64 relocs;		/* struct drm_sis315_reloc array */
	__u64 cmds;		/* command stream */
	__u32 nr_bos;
	__u32 nr_relocs;
	__u32 cmds_size;	/* bytes, multiple of 4, <= SIS315_PARAM_MAX_SUBMIT */
	__u32 flags;		/* must be zero */
	__u64 seqno;		/* out, fence sequence number of the submission */
};

/* Waits for a submission's seqno, 0 for all submitted work (idle) */
#define SIS315_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */

struct drm_sis315_wait {
	__u64 seqno;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
	__u32 flags;
	__u32 pad;
};

/*
 * DRM master only: pin the display driver's video memory, size bytes at
 * the start (front buffer, offscreen memory) and top bytes at the end
 * (hardware cursor, the command queue), replacing the console reservation
 * made at load.  The command queue always stays reserved.  The handle
 * refers to the area at the start.  Released by a request with both sizes
 * 0 or when the file is closed.
 */
struct drm_sis315_fb_reserve {
	__u64 size;
	__u64 top;
	__u32 handle;		/* out */
	__u32 pad;
};

/*
 * DRM master only: the X server's 2D acceleration writes the command
 * queue itself while it holds the engine; submissions wait meanwhile.
 * ACQUIRE returns the queue write offset to continue at, with at least
 * the rest of its quarter of the queue free (the xf86-video-sis VRAM
 * queue rule).  ACQUIRE_IDLE also waits for the engine to drain, before
 * the queue is reset or reprogrammed (mode set, VT switch).  RELEASE takes
 * the write offset after the server's last Q_WRITE_PTR update; the kernel
 * re-initialises a queue found disabled or moved.
 */
#define SIS315_ENGINE_ACQUIRE		1
#define SIS315_ENGINE_RELEASE		2
#define SIS315_ENGINE_ACQUIRE_IDLE	3

struct drm_sis315_engine {
	__u32 op;
	__u32 wp;		/* ACQUIRE: out, RELEASE: in; byte offset in the queue */
};

/*
 * DRM master only, not while holding the engine: RESTORE waits for the
 * queued flips, then the CRTC start address is shown again (before mode
 * sets, VT switches, server exit; also done when the flipping file closes).
 */
#define SIS315_SCANOUT_RESTORE		1

struct drm_sis315_scanout {
	__u32 op;
	__u32 pad;
};

#if defined(__cplusplus)
}
#endif

#endif
