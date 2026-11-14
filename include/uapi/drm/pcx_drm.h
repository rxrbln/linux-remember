/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Public header of the PowerVR Series 1 (PCX1 / PCX2) render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Hardware facts from the powervr-series1 knowledge base
 * (Documentation/PCX-Hardware-Reference.md, PCX2-Baremetal-Guide.md),
 * design and rules in docs/pcx/DRIVER-NOTES.md of the remember project.
 *
 * The PCX has no display: it bus-masters finished tiles into a render
 * target in host or another card's memory.  A render (SUBMIT) needs
 *   - a parameter buffer object (PCX_GEM_DOMAIN_PARAM) whose plane area
 *     user space fills with ISP planes, and the region / object pointer
 *     stream passed in the SUBMIT, which the kernel validates and copies
 *     into the bo's kernel owned region area,
 *   - TSP parameters and textures in local memory bos
 *     (PCX_GEM_DOMAIN_LOCAL), written by user space through mmap,
 *   - a render target: a PCX_GEM_DOMAIN_CONTIG bo or a PRIME imported
 *     buffer of the display card (DRM_IOCTL_PRIME_FD_TO_HANDLE),
 *     physically contiguous below 4 GB.
 * All device visible memory holds little endian 32 bit words, user space
 * stores cpu_to_le32 values into the plane area and local memory bos.
 */

#ifndef __PCX_DRM_H__
#define __PCX_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_PCX_GETPARAM	0x00
#define DRM_PCX_GEM_CREATE	0x01
#define DRM_PCX_GEM_MMAP	0x02
#define DRM_PCX_GEM_WAIT	0x03
#define DRM_PCX_SUBMIT		0x04
#define DRM_PCX_WAIT		0x05
#define DRM_PCX_GEM_INFO	0x06

#define DRM_IOCTL_PCX_GETPARAM   DRM_IOWR(DRM_COMMAND_BASE + DRM_PCX_GETPARAM, struct drm_pcx_getparam)
#define DRM_IOCTL_PCX_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_PCX_GEM_CREATE, struct drm_pcx_gem_create)
#define DRM_IOCTL_PCX_GEM_MMAP   DRM_IOWR(DRM_COMMAND_BASE + DRM_PCX_GEM_MMAP, struct drm_pcx_gem_mmap)
#define DRM_IOCTL_PCX_GEM_WAIT   DRM_IOW(DRM_COMMAND_BASE + DRM_PCX_GEM_WAIT, struct drm_pcx_gem_wait)
#define DRM_IOCTL_PCX_SUBMIT     DRM_IOWR(DRM_COMMAND_BASE + DRM_PCX_SUBMIT, struct drm_pcx_submit)
#define DRM_IOCTL_PCX_WAIT       DRM_IOW(DRM_COMMAND_BASE + DRM_PCX_WAIT, struct drm_pcx_wait)
#define DRM_IOCTL_PCX_GEM_INFO   DRM_IOWR(DRM_COMMAND_BASE + DRM_PCX_GEM_INFO, struct drm_pcx_gem_info)

/* PCX_PARAM_CHIP */
#define PCX_CHIP_PCX1		1	/* MIDAS4, 1033:002a */
#define PCX_CHIP_PCX2		2	/* MIDAS5, 1033:0046 */

/* PCX_PARAM_REVISION */
#define PCX_REV_PCX1		0
#define PCX_REV_PCX2_002	2	/* MIDAS5 */
#define PCX_REV_PCX2_003	3	/* MIDAS5_003 */

#define PCX_PARAM_CHIP		1	/* PCX_CHIP_* */
#define PCX_PARAM_REVISION	2	/* PCX_REV_* */
#define PCX_PARAM_PCI_ID	3	/* PCI device id */
#define PCX_PARAM_PCI_REV	4	/* PCI revision */
#define PCX_PARAM_HW_ID		5	/* ID register */
#define PCX_PARAM_HW_REVISION	6	/* REVISION register */
#define PCX_PARAM_TESTED	7	/* 1: chip / revision verified on hardware with this driver */
#define PCX_PARAM_FEATURES	8	/* PCX_FEAT_* */
#define PCX_PARAM_LMEM_SIZE	9	/* bytes of local memory */
#define PCX_PARAM_LMEM_AVAIL	10	/* bytes not allocated */
#define PCX_PARAM_LMEM_BANK	11	/* bytes per bank: the MIP map bank toggle, BIG_BANK */
#define PCX_PARAM_WORDS_PER_PLANE 12	/* ISP plane dwords with ieee = PCX_IEEE_DEFAULT */
#define PCX_PARAM_MIN_PLANES	13	/* minimum planes of a tile (REGION_PLANE_MIN) */
#define PCX_PARAM_MAX_PLANES	14	/* maximum planes of a tile (REGION_PLANE_LIM) */
#define PCX_PARAM_MAX_PARAM	15	/* maximum size + region_size of a PARAM bo */
#define PCX_PARAM_MAX_WIDTH	16	/* render window */
#define PCX_PARAM_MAX_HEIGHT	17
#define PCX_PARAM_WHITE_TEXEL	18	/* 16 bit word address of two opaque white RGB555 texels */
#define PCX_PARAM_FOG_RAMP	19	/* texture control word of the 32x32 ARGB4444 vertex fog ramp */
#define PCX_PARAM_IRQ		20	/* 1: completion by the end of render interrupt, 0: polled */
#define PCX_PARAM_BANKS		21	/* parameter / TSP bo sets user space should rotate (vendor A/B) */
#define PCX_PARAM_TSP_LIMIT	22	/* local memory bytes TSP blocks must lie below (18 bit tags) */

/*
 * PCX_PARAM_FEATURES, gated per chip / revision.  The kernel only checks
 * the register fields; the TSP word bits are documented for user space.
 */
#define PCX_FEAT_IEEE		(1u << 0)	/* PCX2: IEEE float planes (IEEEFP) */
#define PCX_FEAT_FILTER_REG	(1u << 1)	/* PCX2: global BILINEAR register */
#define PCX_FEAT_FASTFOG	(1u << 2)	/* PCX2: FASTFOG register */
#define PCX_FEAT_C_ERRATUM	(1u << 3)	/* PCX2_002: plane C in -9.3e-10..0 must be written as 0 */
#define PCX_FEAT_SURF_BILINEAR	(1u << 4)	/* PCX2_003: TSP control word bit 17 */
#define PCX_FEAT_BLEND_FACTORS	(1u << 5)	/* PCX2_003: TSP control word bits 25 / 27 */
#define PCX_FEAT_TEX_1555_444	(1u << 6)	/* PCX2_003: 1555 / 444 by channel masks */
#define PCX_FEAT_TLB_REGIONS	(1u << 7)	/* PCX2: region stream through the TLB (else physical, PCX1) */

struct drm_pcx_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/*
 * Buffer objects.
 *
 * PCX_GEM_DOMAIN_PARAM: system memory below 4 GB in 16 KB chunks, one per
 *   slot of the ISP's address translation buffer (TLB space).  size bytes
 *   of plane area (a multiple of 16 KB, mmap covers it, ISP space offset
 *   0) followed by region_size bytes (a multiple of 4 KB, rounded up to
 *   16 KB, GEM_INFO) the kernel copies SUBMIT region streams into;
 *   size + region_size <= PCX_PARAM_MAX_PARAM.  Planes are read by
 *   the hardware while a render using the bo runs: GEM_WAIT before
 *   rewriting them.
 * PCX_GEM_DOMAIN_LOCAL: local memory (BAR 1) for TSP parameters and
 *   textures, placed at creation and never moved; offset returns the
 *   byte offset in local memory.  With PCX_GEM_LOCAL_TSP the bo lies
 *   below PCX_PARAM_TSP_LIMIT (TSP tags address 2 MB).  With
 *   PCX_GEM_LOCAL_MIRROR (MIP maps: odd levels in the other bank) size
 *   bytes, rounded up to the CPU page size, are allocated at offset in
 *   bank 0 and at offset + PCX_PARAM_LMEM_BANK in bank 1; the bo is twice
 *   the rounded size, its mmap shows the bank 0 range first, then the bank
 *   1 range at GEM_INFO size / 2 (not at the unrounded size).  Contents start
 *   zeroed.  CPU mappings are write combined; reading them is slow, the
 *   vendor never reads local memory on PCX2.  PCX_GEM_LOCAL_WAIT_FREE:
 *   without room, wait for the renders in flight and the release of the
 *   bos they held, then try once more (the client freed what it could).
 * PCX_GEM_DOMAIN_CONTIG: physically contiguous system memory below 4 GB,
 *   a render target the CPU can read (write combined mapping).
 */
#define PCX_GEM_DOMAIN_PARAM	1
#define PCX_GEM_DOMAIN_LOCAL	2
#define PCX_GEM_DOMAIN_CONTIG	3
#define PCX_GEM_DOMAIN_IMPORT	4	/* GEM_INFO only: PRIME imported target */

#define PCX_GEM_LOCAL_TSP	0x1
#define PCX_GEM_LOCAL_MIRROR	0x2
#define PCX_GEM_LOCAL_WAIT_FREE	0x4

#define PCX_PARAM_PAGE		16384	/* TLB page size used by the kernel */

struct drm_pcx_gem_create {
	__u64 size;		/* bytes, see above */
	__u32 domain;		/* PCX_GEM_DOMAIN_* */
	__u32 flags;		/* PCX_GEM_LOCAL_*, LOCAL only */
	__u32 region_size;	/* PARAM only, else 0 */
	__u32 handle;		/* out */
	__u64 offset;		/* out: LOCAL byte offset in local memory, else 0 */
};

struct drm_pcx_gem_info {
	__u32 handle;
	__u32 domain;		/* out, PCX_GEM_DOMAIN_* */
	__u64 size;		/* out, bytes of the bo (2 x size of a MIRROR create) */
	__u64 offset;		/* out, LOCAL byte offset */
	__u32 flags;		/* out, PCX_GEM_LOCAL_* */
	__u32 region_size;	/* out, PARAM */
};

struct drm_pcx_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define PCX_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */
#define PCX_GEM_WAIT_READ	0x2	/* CPU only reads, wait for writes of the hardware */

struct drm_pcx_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Region stream (host endian dwords, the hardware layout of
 * PCX-Hardware-Reference.md 5.3 / 5.4), rules checked by the kernel:
 *   - it starts with a tile header, every header is followed by at least
 *     one object pointer, the last dword is an object pointer with
 *     PCX_OBJ_LAST and no other dword has bit 31 set,
 *   - header: bit 30 set, bit 31 clear; the tile lies in the render
 *     window's grid: XPOS + XSIZE < ceil(w / 32) cells, YPOS + YSIZE < h
 *     lines (fields hold count - 1),
 *   - object pointer: bits 30 and 29 (linked list) clear, plane count
 *     >= 1, address + count * words per plane <= size / 4 of the PARAM
 *     bo (dword address in the plane area, 19 bits),
 *   - per tile (header to header) the plane counts add up to
 *     PCX_PARAM_MIN_PLANES ... PCX_PARAM_MAX_PLANES.
 * Everything else (background / flush objects, padding, pass structure,
 * plane contents, TSP tags) is user space's: it only decides what the
 * hardware draws inside the window.
 */
#define PCX_REG_HEADER		0x40000000u
#define PCX_REG_YPOS(v)		((__u32)(v) << 20)	/* scanline, 10 bits */
#define PCX_REG_XPOS(v)		((__u32)(v) << 15)	/* 32 pixel cell, 5 bits */
#define PCX_REG_YSIZE(v)	((__u32)(v) << 5)	/* lines - 1, 10 bits */
#define PCX_REG_XSIZE(v)	((__u32)(v))		/* cells - 1, 5 bits */
#define PCX_OBJ_LAST		0x80000000u
#define PCX_OBJ_LINK		0x20000000u		/* refused */
#define PCX_OBJ(planes, addr)	(((__u32)(planes) << 19) | (__u32)(addr))
#define PCX_OBJ_PLANES(v)	(((v) >> 19) & 0x3ff)
#define PCX_OBJ_ADDR(v)		((v) & 0x7ffff)

/*
 * Render target, programmed by the kernel: SOFADDR = bo address + offset
 * + y * pitch + x * bpp (must be 4 byte aligned: at 16 bpp x even, at
 * 24 bpp a multiple of 4 pixels), LSTRIDE = pitch.  The window (x, y,
 * w, h) lies inside the width x height surface, the surface inside the
 * bo (rows of pitch bytes, the last one ceil4(width * bpp)); pitch is a
 * multiple of 4 and >= width * bpp.  Region coordinates are window
 * relative.  XCLIP: the kernel clips columns outside [clip_x0, clip_x1)
 * of the window (0 <= clip_x0 < clip_x1 <= w); the right edge when
 * clip_x1 is below the grid width, the left one when clip_x0 > 0.
 * w, h <= PCX_PARAM_MAX_WIDTH / HEIGHT.
 */
#define PCX_FMT_8888		0x0	/* 32 bpp */
#define PCX_FMT_888		0x1	/* 24 bpp */
#define PCX_FMT_565		0x2	/* 16 bpp */
#define PCX_FMT_555		0x3	/* 15 bpp */
#define PCX_FMT_MASK		0x3
#define PCX_PACK_RB_SWAP	0x04	/* INFERRED, Mac 32 bpp value 0x0c */
#define PCX_PACK_ENDIAN_SWAP	0x08	/* INFERRED, Mac 32 bpp value 0x0c */
#define PCX_PACK_DITHER		0x10
#define PCX_PACK_BE_SWAP	0x80	/* SOURCE, Mac 15 / 16 / 24 bpp */

struct drm_pcx_target {
	__u32 handle;		/* CONTIG or PRIME imported bo */
	__u32 format;		/* PACKMODE: PCX_FMT_* | PCX_PACK_* */
	__u64 offset;		/* bytes to pixel (0, 0) of the surface */
	__u32 pitch;		/* bytes */
	__u32 width, height;	/* surface pixels */
	__u32 x, y;		/* window origin in the surface */
	__u32 w, h;		/* window size */
	__u32 clip_x0, clip_x1;	/* window columns drawn */
	__u32 pad;
};

/*
 * Per render state, programmed by the kernel before every render.
 *   fog_amount  FOGAMOUNT shift 0..31
 *   fog_color   FOGCOL bits 24:0, RGB888 in 23:0, bit 24 set by the vendor
 *   camera      CAMERA 0..1023 (vendor D3D path: 1023, c / f / r / 1023)
 *   filter      PCX2 BILINEAR bits 2:0: [1:0] 0 bilinear, 1 adaptive,
 *               3 point sampled MIP maps, bit 2 SDRAM caching off; PCX1: 0
 *   fast_fog    PCX2 FASTFOG bits 8:0 (0x100 | value enables); PCX1: 0
 *   ieee        PCX2 IEEEFP bits 2:0, PCX_IEEE_DEFAULT = 0x7 (float
 *               planes, perpendicular edge scaling, pointer
 *               concatenation); bit 0 clear selects the PCX1 3 dword
 *               fixed point planes; PCX1: 0
 *   fog_table   0 or a pointer to 128 dwords for the ISP fog table
 *               (bits 7:0 used); 0 restores the vendor table
 */
#define PCX_IEEE_FLOAT		0x1
#define PCX_IEEE_EDGE_SCALE	0x2
#define PCX_IEEE_CONCAT		0x4
#define PCX_IEEE_DEFAULT	0x7
#define PCX_FOG_TABLE_SIZE	128

struct drm_pcx_state {
	__u32 fog_amount;
	__u32 fog_color;
	__u32 camera;
	__u32 filter;
	__u32 fast_fog;
	__u32 ieee;
	__u64 fog_table;
};

/* Local memory bos the render reads (TSP blocks, textures) */
struct drm_pcx_submit_bo {
	__u32 handle;
	__u32 flags;		/* must be zero */
};

/*
 * One render: the hardware walks the region stream, renders every listed
 * tile and signals the end of render.  Submissions run in order; the
 * render waits for foreign fences on its bos (implicit sync), its fence
 * is added as a read to the PARAM and LOCAL bos and as a write to the
 * target.  Hardware state is set completely by every submission.  A
 * render not finished within the kernel's timeout is aborted (soft
 * reset), its fence signals with an error.
 */
#define PCX_SUBMIT_POLL		0x1	/* end of render interrupt masked, completion by polling INTSTATUS */

struct drm_pcx_submit {
	__u32 param;		/* PARAM bo handle */
	__u32 flags;		/* PCX_SUBMIT_* */
	__u64 regions;		/* region stream, host endian dwords */
	__u32 region_size;	/* bytes, multiple of 4, <= region_size of the bo */
	__u32 nr_bos;
	__u64 bos;		/* struct drm_pcx_submit_bo array */
	struct drm_pcx_target target;
	struct drm_pcx_state state;
	__u64 seqno;		/* out, fence sequence number */
};

/* Waits for a submission's seqno, 0 for all submitted work (idle) */
#define PCX_WAIT_NOWAIT		0x1	/* return -EBUSY instead of waiting */

struct drm_pcx_wait {
	__u64 seqno;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
	__u32 flags;
	__u32 pad;
};

#if defined(__cplusplus)
}
#endif

#endif
