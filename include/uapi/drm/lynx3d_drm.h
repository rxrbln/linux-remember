/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Public header of the Silicon Motion Lynx3D / Lynx3DM / Lynx3DM+ render
 * driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Registers and stream format as documented in docs/lynx3d (README.md,
 * 3D-NOTES.md, D3D-NOTES.md) of the remember project.
 */

#ifndef __LYNX3D_DRM_H__
#define __LYNX3D_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_LYNX3D_GETPARAM	0x00
#define DRM_LYNX3D_GEM_CREATE	0x01
#define DRM_LYNX3D_GEM_MMAP	0x02
#define DRM_LYNX3D_GEM_WAIT	0x03
#define DRM_LYNX3D_SUBMIT	0x04
#define DRM_LYNX3D_WAIT		0x05
#define DRM_LYNX3D_FB_RESERVE	0x06
#define DRM_LYNX3D_ENGINE	0x07
#define DRM_LYNX3D_SCANOUT	0x08
#define DRM_LYNX3D_GEM_PIN	0x09

#define DRM_IOCTL_LYNX3D_GETPARAM   DRM_IOWR(DRM_COMMAND_BASE + DRM_LYNX3D_GETPARAM, struct drm_lynx3d_getparam)
#define DRM_IOCTL_LYNX3D_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_LYNX3D_GEM_CREATE, struct drm_lynx3d_gem_create)
#define DRM_IOCTL_LYNX3D_GEM_MMAP   DRM_IOWR(DRM_COMMAND_BASE + DRM_LYNX3D_GEM_MMAP, struct drm_lynx3d_gem_mmap)
#define DRM_IOCTL_LYNX3D_GEM_WAIT   DRM_IOW(DRM_COMMAND_BASE + DRM_LYNX3D_GEM_WAIT, struct drm_lynx3d_gem_wait)
#define DRM_IOCTL_LYNX3D_SUBMIT     DRM_IOWR(DRM_COMMAND_BASE + DRM_LYNX3D_SUBMIT, struct drm_lynx3d_submit)
#define DRM_IOCTL_LYNX3D_WAIT       DRM_IOW(DRM_COMMAND_BASE + DRM_LYNX3D_WAIT, struct drm_lynx3d_wait)
#define DRM_IOCTL_LYNX3D_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_LYNX3D_FB_RESERVE, struct drm_lynx3d_fb_reserve)
#define DRM_IOCTL_LYNX3D_ENGINE     DRM_IOWR(DRM_COMMAND_BASE + DRM_LYNX3D_ENGINE, struct drm_lynx3d_engine)
#define DRM_IOCTL_LYNX3D_SCANOUT    DRM_IOW(DRM_COMMAND_BASE + DRM_LYNX3D_SCANOUT, struct drm_lynx3d_scanout)
#define DRM_IOCTL_LYNX3D_GEM_PIN    DRM_IOWR(DRM_COMMAND_BASE + DRM_LYNX3D_GEM_PIN, struct drm_lynx3d_gem_pin)

/* LYNX3D_PARAM_CHIP */
#define LYNX3D_CHIP_LYNX3D	1	/* 126f:0820 */
#define LYNX3D_CHIP_LYNX3DM	2	/* 126f:0720 before revision 0xca */
#define LYNX3D_CHIP_LYNX3DMP	3	/* 126f:0720 revision 0xca (SM722) */

#define LYNX3D_PARAM_PCI_ID		1	/* PCI device id */
#define LYNX3D_PARAM_PCI_REV		2	/* PCI revision */
#define LYNX3D_PARAM_CHIP		3	/* LYNX3D_CHIP_* */
#define LYNX3D_PARAM_TESTED		4	/* 1: chip verified on hardware */
#define LYNX3D_PARAM_VRAM_SIZE		5	/* bytes of video memory */
#define LYNX3D_PARAM_VRAM_AVAIL		6	/* VRAM_SIZE minus pinned areas */
#define LYNX3D_PARAM_MAX_SUBMIT		7	/* max cmds_size of one submission */
#define LYNX3D_PARAM_DMA		8	/* 1: submissions run by bus master DMA, 0: by the kernel's register writes */
#define LYNX3D_PARAM_FLIP		9	/* 1: LYNX3D_KPKT_FLIP and SCANOUT available */
#define LYNX3D_PARAM_TEX2		10	/* 1: second texture (DPRC0, DPRBC, two texture Go, CMD2 [23:16]) accepted */
#define LYNX3D_PARAM_OGL_VERTEX		11	/* 1: OpenGL vertex register layout (CMD1 bit 31) accepted */
#define LYNX3D_PARAM_CAPS3D		12	/* LYNX3D_CAPS3D_* quirk word of the chip / revision */
#define LYNX3D_PARAM_UPLOAD_DMA		13	/* 1: LYNX3D_KPKT_UPLOAD runs by bus master DMA, 0: CPU copy */
#define LYNX3D_PARAM_MC			14	/* 1: LYNX3D_KPKT_MC accepted (motion compensation) */

/*
 * Per chip / revision quirk word: the vendor HAL's default Caps3D
 * (D3D-NOTES.md "Default Caps3D word"), 0820 rev 0xa2 0x88003, rev 0xa3
 * 0x3 (0x80003 with SR71 bit 7), 0720 0x1, 0720 rev 0xb0 0x1800001; the
 * kernel module parameter caps3d replaces it like the vendor registry
 * value.  Bits the kernel applies itself are marked (kernel).
 */
#define LYNX3D_CAPS3D_IDLE_FLUSH	(1u << 0)	/* (kernel) idle wait before every state block */
#define LYNX3D_CAPS3D_IDLE_LIMIT	(1u << 1)	/* (kernel) bounded idle wait, 3D abort pulse on timeout */
#define LYNX3D_CAPS3D_NO_RETILE		(1u << 9)	/* textures linear, not tiled */
#define LYNX3D_CAPS3D_NO_TEXTURE	(1u << 12)
#define LYNX3D_CAPS3D_NO_Z		(1u << 13)
#define LYNX3D_CAPS3D_NO_BLEND		(1u << 14)
#define LYNX3D_CAPS3D_NO_BILINEAR	(1u << 15)	/* nearest filtering, texel offset 0 */
#define LYNX3D_CAPS3D_HALF_TEX		(1u << 16)	/* driver mip generation, halved size for non mipmapped > 8 */
#define LYNX3D_CAPS3D_NO_MIPMAP		(1u << 17)
#define LYNX3D_CAPS3D_CI8		(1u << 18)	/* 0720: palettised textures */
#define LYNX3D_CAPS3D_ALT_TEXCONV	(1u << 19)	/* box filtered mip chain from the last supplied level */
#define LYNX3D_CAPS3D_DMA		(1u << 21)	/* 0720 bus master DMA, inverted on rev >= 0xb1 */
#define LYNX3D_CAPS3D_DXT		(1u << 22)	/* 0720: DXT1 / DXT2 / DXT3 textures */
#define LYNX3D_CAPS3D_FORCE_ZUPDATE	(1u << 23)	/* (kernel) CMD0 bit 27 at every state block (rev 0xb0 hang) */
#define LYNX3D_CAPS3D_ZFILL_KEEP_ZE	(1u << 24)	/* Z clear by CMD2 bit 29 without toggling Z enable */
#define LYNX3D_CAPS3D_PSR		(1u << 25)	/* 0720 rev >= 0xb1: CMD2 bit 8, CMD1 bit 30 with nearest filtering */

struct drm_lynx3d_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define LYNX3D_GEM_DOMAIN_VRAM		0x0	/* GPU usable, evicted to system memory */
#define LYNX3D_GEM_DOMAIN_SYSTEM	0x1	/* CPU only staging memory */

struct drm_lynx3d_gem_create {
	__u64 size;
	__u32 flags;		/* LYNX3D_GEM_DOMAIN_* */
	__u32 handle;		/* out */
};

struct drm_lynx3d_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define LYNX3D_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define LYNX3D_GEM_WAIT_READ	0x2	/* CPU only reads, wait for GPU writes */

struct drm_lynx3d_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Command stream.
 *
 * Host endian dwords in the mask / data layout of the 2D/3D bus master
 * DMA stream (databook appendix G): every packet is a 32 bit mask followed
 * by its data.  The kernel validates every packet, patches buffer
 * addresses from the relocation list and runs the stream either by bus
 * master DMA or by writing the registers itself (LYNX3D_PARAM_DMA); the
 * semantics below are the same for both.  The DMA control bits 29:28 (end
 * of block / buffer) are set by the kernel and must be 0.
 *
 * LYNX3D_REGS(reg, n), n values
 *	registers reg, reg + 4, ... (byte offsets in the 2D/3D register
 *	port, 1 <= n <= LYNX3D_REGS_MAX)
 * LYNX3D_VERTS(vs, fvf, go), vertex data
 *	vs LYNX3D_VS_V0..V2: one vertex into vertex register set 0..2:
 *	x, y, z, then diffuse ARGB (LYNX3D_FVF_DIFFUSE), specular ARGB
 *	(LYNX3D_FVF_SPECULAR), 1/w, s, t (LYNX3D_FVF_TEX1), s2, t2
 *	(LYNX3D_FVF_TEX2).  LYNX3D_VS_ALL: three vertices, sets 0, 1, 2:
 *	x, y, z of all three first, then per vertex the optional fields in
 *	the same order (the hardware DMA vertex layout, D3D-NOTES.md "Vertex
 *	data").  All IEEE floats except the colours.  go: LYNX3D_GO_* bits,
 *	with LYNX3D_GO_ALL the setup engine draws the primitive of CMD1
 *	[2:0] from the three vertex register sets as they are after this
 *	packet, so strips and fans replace one vertex set per primitive
 *	(round robin, flat colour vertex = the replaced set).
 * LYNX3D_KPKT(type, ndw), ndw dwords
 *	kernel packet (2D fill / blit, flip), see below.
 * Host blit data and low level engine packets are refused.
 */
#define LYNX3D_REGS_MAX		0xfff
#define LYNX3D_REGS(reg, n)	(0x40000000u | ((__u32)(reg) << 12) | (n))
#define LYNX3D_VERTS(vs, fvf, go) (((__u32)(vs) << 26) | ((__u32)(fvf) << 22) | (go))

#define LYNX3D_PKT_TYPE(hdr)	((hdr) >> 30)
#define LYNX3D_PKT_VERTS	0x0
#define LYNX3D_PKT_REGS		0x1
#define LYNX3D_PKT_HBLT		0x2	/* refused */
#define LYNX3D_PKT_KERNEL	0x3
#define LYNX3D_PKT_CTL_MASK	0x30000000u
#define LYNX3D_REGS_REG(hdr)	(((hdr) >> 12) & 0xffff)
#define LYNX3D_REGS_COUNT(hdr)	((hdr) & 0xfff)

#define LYNX3D_VS_V0		0
#define LYNX3D_VS_V1		1
#define LYNX3D_VS_V2		2
#define LYNX3D_VS_ALL		3
#define LYNX3D_VERTS_VS(hdr)	(((hdr) >> 26) & 0x3)
#define LYNX3D_VERTS_FVF(hdr)	(((hdr) >> 22) & 0xf)
#define LYNX3D_VERTS_RSVD	0x003ffcc0u	/* must be 0 */

#define LYNX3D_FVF_TEX2		0x1	/* only with LYNX3D_PARAM_TEX2 = 1 and LYNX3D_PARAM_DMA = 1 */
#define LYNX3D_FVF_TEX1		0x2
#define LYNX3D_FVF_SPECULAR	0x4
#define LYNX3D_FVF_DIFFUSE	0x8

#define LYNX3D_GO_XY		0x001
#define LYNX3D_GO_ALL		0x002
#define LYNX3D_GO_FLAT_V(n)	((n) << 2)	/* flat colour from vertex n */
#define LYNX3D_GO_FLAT		0x010
#define LYNX3D_GO_TWO_TEX	0x100	/* not with LYNX3D_PARAM_TEX2 = 0 */
#define LYNX3D_GO_PERSP_OFF	0x200

/* Kernel packet: header, then ndw dwords of the packet structure */
#define LYNX3D_KPKT(type, ndw)	(0xc0000000u | ((__u32)(type) << 16) | (ndw))
#define LYNX3D_KPKT_TYPE(hdr)	(((hdr) >> 16) & 0xff)
#define LYNX3D_KPKT_NDW(hdr)	((hdr) & 0xffff)

#define LYNX3D_KPKT_FILL	0x1	/* struct drm_lynx3d_kpkt_fill */
#define LYNX3D_KPKT_BLIT	0x2	/* struct drm_lynx3d_kpkt_blit */
#define LYNX3D_KPKT_FLIP	0x3	/* struct drm_lynx3d_kpkt_flip, DRM master only */
#define LYNX3D_KPKT_UPLOAD	0x4	/* struct drm_lynx3d_kpkt_upload */
#define LYNX3D_KPKT_MC		0x5	/* struct drm_lynx3d_kpkt_mc + data, LYNX3D_PARAM_MC */

/*
 * Registers (3D-NOTES.md "Command registers").
 *
 * Address registers need a relocation for their value dword; user space
 * writes only the flag bits listed, the kernel adds the buffer's offset
 * from the frame buffer start in the register's unit (chip specific,
 * D3D-NOTES.md "Formats", "Targets"):
 *   DPRD0 Z base, flags 0 (local Z only)
 *   DPRD4 frame buffer base, flags 0
 *   DPRCC texture 1 base, flags 0 or LYNX3D_TEX_FLUSH
 *   DPRC0 texture 2 base, flags 0 (LYNX3D_PARAM_TEX2)
 *
 * Accepted without relocation: DPR94 (Z init value), DPR9C-DPRB0 (alpha
 * reference, morph alpha, colour keys, 3D clip DPRAC / DPRB0), DPRBC
 * (LYNX3D_PARAM_TEX2), DPRC8 (texture 1 blend), DPRD8 (strides),
 * DPRDC-DPRE8 (command sets, compare colour), DPREC (fog colour),
 * DPR300-DPR4FC (fog table / palette).  The Lynx3D 0820 takes neither
 * DPR9C, DPRC8 nor CMD2 (its texture blend is CMD0 [21:17]; CMD2 only
 * with LYNX3D_PARAM_TEX2 for the texture 2 size).  CMD1 bits
 * 29 (setup engine disable) and 24:23 (DMA control) must be 0, bit 31
 * only with LYNX3D_PARAM_OGL_VERTEX.  Everything else (2D registers,
 * vertex and rendering registers, DPRC4, DPRFC, the bus master
 * registers) is refused; vertices go through LYNX3D_VERTS.
 *
 * Draw checks: at a LYNX3D_GO_ALL (or XY_GO) the frame buffer base and
 * stride and, with Z enabled (CMD0 bit 26), the Z base and stride were
 * written in the same submission, CMD0 / CMD1 in this or an earlier
 * submission, and the vertex sets the draw command of CMD1 [2:0] reads
 * were loaded in this submission: lines (1, 2, 5, 6) v0 and v1, triangles
 * (0, 4) and points (3) all three.  Every x of those sets lies in
 * [0, width) and every y in [0, rows) of the frame buffer's (and Z
 * buffer's) buffer object, with x and y exchanged for the X major lines 2
 * and 6 (their vertex registers hold y in x); width is the DPRD8 colour
 * stride in pixels for the 16 bit formats, the stride / 4 for 8888, whose
 * DPRD8 stride is the byte pitch (vendor); rows = (bytes behind the base
 * - 2048) / pitch - 1, one line plus 2 KB of the buffer object unused (the
 * engine draws past the surface border, D3D-NOTES.md "Targets").  With
 * texture 1 enabled (CMD0 bit 24) its base was written in the submission
 * and the level chain of CMD0 [10:0] fits its buffer object (D3D-NOTES.md
 * "Tiling"); with LYNX3D_GO_TWO_TEX the texture 2 base and CMD2 were
 * written, and the chain of CMD2 [23:20] / [19:16] (log2 width / height,
 * mipmaps with CMD0 bit 25) counted with 4 bytes per texel fits.
 *
 * Hardware state is kept between submissions, but other clients may
 * change it: emit the full state in every submission.
 */
#define LYNX3D_REG_Z_INIT	0x094
#define LYNX3D_REG_TEX2_BASE	0x0c0
#define LYNX3D_REG_TEX1_BLEND	0x0c8
#define LYNX3D_REG_TEX1_BASE	0x0cc
#define LYNX3D_REG_Z_BASE	0x0d0
#define LYNX3D_REG_FB_BASE	0x0d4
#define LYNX3D_REG_STRIDES	0x0d8	/* [27:16] fb, [11:0] Z, pixels */
#define LYNX3D_REG_CMD0		0x0dc
#define LYNX3D_REG_CMD1		0x0e0
#define LYNX3D_REG_CMD2		0x0e4
#define LYNX3D_REG_FOG_LUT	0x300	/* 0x300-0x4fc */
#define LYNX3D_TEX_FLUSH	0x40000000u	/* DPRCC bit 30 */

/* Address relocation, sorted by dword */
#define LYNX3D_NO_BO		0xffffffffu	/* kernel scratch page, offset 0 */

struct drm_lynx3d_reloc {
	__u32 dword;		/* index of the value dword in cmds */
	__u32 bo;		/* index into the bo list or LYNX3D_NO_BO */
	__u32 offset;		/* byte offset in the buffer object */
	__u32 pad;
};

/*
 * 2D operations, video memory only: offsets 16 byte aligned, pitches in
 * bytes, multiples of the pixel size, cpp 1, 2 or 4.  The kernel emits the
 * drawing engine sequences of xf86-video-siliconmotion.
 */
struct drm_lynx3d_kpkt_fill {
	__u32 bo;
	__u32 offset;
	__u32 pitch;		/* bytes */
	__u32 cpp;
	__u32 x, y;
	__u32 width, height;
	__u32 value;		/* pixel value, also for Z buffers */
	__u32 pad;
};

/* Screen to screen copy, source and destination may overlap */
struct drm_lynx3d_kpkt_blit {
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
 * Display flip, at most one per submission: once the engine reaches the
 * packet, the display shows the image at offset in bo, which has the
 * display's pitch and format; pitch and height only bound it inside the
 * bo (READ flag).  Vsync flips take effect at the vertical retrace.
 * Submissions and GEM_WAIT writing an image a flip moved away from wait
 * until that flip took effect.  LYNX3D_SCANOUT_RESTORE shows the display
 * driver's start address again.
 */
#define LYNX3D_FLIP_NOVSYNC	0x1	/* switch at once, may tear */

struct drm_lynx3d_kpkt_flip {
	__u32 bo;
	__u32 offset;		/* bytes, 16 byte aligned */
	__u32 pitch;		/* bytes */
	__u32 height;
	__u32 flags;		/* LYNX3D_FLIP_* */
	__u32 pad;
};

/*
 * Copy of size bytes from src_bo to a VRAM dst_bo, in stream order: the
 * data is already in its final (tiled) layout.  The source may be a
 * LYNX3D_GEM_DOMAIN_SYSTEM staging bo (the only use of system memory bos
 * in a submission, READ flag) or a VRAM bo; the destination needs WRITE.
 * Offsets 16 byte aligned, size a non zero multiple of 16, both ranges
 * inside their bos.  Executed by the CPU or, with LYNX3D_PARAM_UPLOAD_DMA,
 * by a 2D host blit fed through the bus master.  Later packets of the
 * submission see the data; GEM_WAIT on the staging bo returns once the
 * copy is done.
 */
struct drm_lynx3d_kpkt_upload {
	__u32 src_bo;
	__u32 src_offset;
	__u32 dst_bo;
	__u32 dst_offset;
	__u32 size;
	__u32 pad;
};

/*
 * Motion compensation (docs/lynx3d/MC-NOTES.md), LYNX3D_PARAM_MC: four
 * picture slots, each a Y plane of pitch x height bytes at offset in bo
 * followed directly by the interleaved CbCr plane of pitch x height / 2;
 * bo LYNX3D_NO_BO leaves a slot unbound.  The packet's ndw dwords are this
 * struct, then nr_icmd dwords of the instruction stream (16 bit words, the
 * first in the low half), then nr_idct dwords of immediate data.
 *
 * Slot offsets 8 byte aligned and below 8 MB of video memory (20 bit
 * slot registers), pitch a multiple of 16 up to 8176, 2 <= width <= pitch,
 * height even, both at most 4096; Lynx3D: no picture across FB + 2.5 MB.
 *
 * Instructions: A word bit 15 set (MC instruction; bit 14 and ISL refused),
 * or the controller flush A = 0x0000, B = 0x2000.  B: hsize [13:9], HHP
 * 8, vsize [5:1], VHP 0, other bits 0; with MRD or MWR hsize 8 or 16 and
 * vsize 4 or 8, else hsize <= 16, vsize <= 8.  C / D (MRD) and E / F
 * (MWR): slot [15:14] bound in this packet (MRD: READ, MWR: WRITE bo),
 * plane [13:12] 0 (Y) or 3 (CbCr; 1 / 2 refused), x [11:0], D / F bit 12
 * RVS / WVS (every other line), [11:0] y, bits 15:13 zero.  The rectangle
 * (plus one pel / line for the HHP / VHP of a read, every other line with
 * RVS / WVS) lies inside the plane: Y width x height, CbCr x in pairs,
 * width bytes x height / 2 lines.  Every IMM instruction takes hsize x
 * vsize bytes (IM8) or twice that of immediate data; the instructions take
 * exactly nr_idct dwords.  The kernel appends the vendor's end store.
 */
#define LYNX3D_MC_SLOTS		4

struct drm_lynx3d_mc_slot {
	__u32 bo;		/* index into the bo list, LYNX3D_NO_BO: unbound */
	__u32 offset;		/* bytes, Y plane start */
};

struct drm_lynx3d_kpkt_mc {
	struct drm_lynx3d_mc_slot slot[LYNX3D_MC_SLOTS];
	__u32 pitch;		/* bytes, Y and CbCr */
	__u32 width;		/* luma pels */
	__u32 height;		/* luma lines */
	__u32 nr_icmd;		/* dwords */
	__u32 nr_idct;		/* dwords */
	__u32 flags;		/* must be zero */
};

#define LYNX3D_SUBMIT_BO_READ	0x1
#define LYNX3D_SUBMIT_BO_WRITE	0x2

struct drm_lynx3d_submit_bo {
	__u32 handle;
	__u32 flags;		/* LYNX3D_SUBMIT_BO_* */
};

struct drm_lynx3d_submit {
	__u64 bos;		/* struct drm_lynx3d_submit_bo array */
	__u64 relocs;		/* struct drm_lynx3d_reloc array */
	__u64 cmds;		/* command stream */
	__u32 nr_bos;
	__u32 nr_relocs;
	__u32 cmds_size;	/* bytes, multiple of 4, <= LYNX3D_PARAM_MAX_SUBMIT */
	__u32 flags;		/* must be zero */
	__u64 seqno;		/* out, fence sequence number of the submission */
};

/* Waits for a submission's seqno, 0 for all submitted work (idle) */
#define LYNX3D_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */

struct drm_lynx3d_wait {
	__u64 seqno;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
	__u32 flags;
	__u32 pad;
};

/*
 * DRM master only: pin the display driver's video memory, size bytes at
 * the start (front buffer, offscreen memory) and top bytes at the end
 * (hardware cursor, pop-up icon), replacing the console reservation made
 * at load.  The handle refers to the area at the start.  Released by a
 * request with both sizes 0 or when the file is closed.
 */
struct drm_lynx3d_fb_reserve {
	__u64 size;
	__u64 top;
	__u32 handle;		/* out */
	__u32 pad;
};

/*
 * DRM master only: the X server's 2D acceleration programs the drawing
 * engine itself while it holds the engine; submissions wait meanwhile.
 * ACQUIRE returns once the kernel's work is idle; RELEASE hands the engine
 * back.
 */
#define LYNX3D_ENGINE_ACQUIRE		1
#define LYNX3D_ENGINE_RELEASE		2

struct drm_lynx3d_engine {
	__u32 op;
	__u32 pad;
};

/*
 * DRM master only, not while holding the engine: RESTORE waits for the
 * queued flips, then the display driver's start address is shown again
 * (before mode sets, VT switches, server exit; also done when the
 * flipping file closes).
 */
#define LYNX3D_SCANOUT_RESTORE		1

struct drm_lynx3d_scanout {
	__u32 op;
	__u32 pad;
};

/*
 * DRM master only: pin a VRAM bo (flags 0) and return its offset from the
 * frame buffer start, for the display driver's video window, or unpin it
 * again (LYNX3D_GEM_PIN_UNPIN).  Pins are counted per file and dropped
 * when the file closes.
 */
#define LYNX3D_GEM_PIN_UNPIN	0x1

struct drm_lynx3d_gem_pin {
	__u32 handle;
	__u32 flags;
	__u64 offset;		/* out */
};

#if defined(__cplusplus)
}
#endif

#endif
