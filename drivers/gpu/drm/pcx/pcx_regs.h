/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Registers, chip table entry and per render values of the PowerVR PCX1 /
 * PCX2 render driver; shared with the host tests (tools/pcx), so only
 * basic types here.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Register indices and values: Source/pcx/hwregs.h, hwregs.c of the
 * PowerVR Series 1 release, PCX-Hardware-Reference.md 2, the TLB and
 * kick sequence recovered from the vendor VxD (PCX2-Baremetal-Guide.md
 * 1.2 / 1.3) and verified by the owner's PoC on a PCX2.
 */

#ifndef __PCX_REGS_H__
#define __PCX_REGS_H__

#include <linux/types.h>

#include <drm/pcx_drm.h>

#define PCX_PCI_VENDOR		0x1033	/* NEC */
#define PCX_PCI_PCX1		0x002a
#define PCX_PCI_PCX2		0x0046

/* BAR 0 register file, dword indices */
#define PCX_ID			0x000
#define PCX_REVISION		0x001
#define PCX_SOFTRESET		0x002
#define PCX_INTSTATUS		0x003	/* reading acknowledges */
#define PCX_INTMASK		0x004
#	define PCX_INT_EOR		0x00000002	/* end of render */
#define PCX_STARTRENDER		0x005
#define PCX_FOGAMOUNT		0x006
#define PCX_OBJECT_OFFSET	0x007
#	define PCX_OBJECT_TLB		0x00000001	/* PCX2: pointers through the TLB */
#define PCX_PAGE_CTRL		0x008
#define PCX_ISP_BASE		0x00a
#define PCX_PREC_BASE		0x00b
#define PCX_TMEM_SETUP		0x00c
#define PCX_TMEM_REFRESH	0x00d
#define PCX_FOGCOL		0x00e
#define PCX_CAMERA		0x00f
#define PCX_PACKMODE		0x010
#define PCX_ARBMODE		0x011
#define PCX_LSTRIDE		0x012
#define PCX_SOFADDR		0x013
#define PCX_XCLIP		0x014
#	define PCX_XCLIP_LEFT_EN	(1u << 12)
#	define PCX_XCLIP_RIGHT_EN	(1u << 28)
#	define PCX_XCLIP_MAX		1023
/* PCX2 only */
#define PCX_IEEEFP		0x018
#define PCX_BILINEAR		0x019
#define PCX_PCI21COMP		0x01b
#define PCX_CLKSELECT		0x01c
#define PCX_FASTFOG		0x01d
#define PCX_POWERDOWN		0x01e
/* tables */
#define PCX_FOG_TABLE		0x080
#define PCX_TLB			0x100
#define PCX_DIVIDER_TABLE	0x200
#define PCX_REGS_SIZE		0x1000	/* bytes up to the end of the divider table */

#define PCX_FOG_ENTRIES		128
#define PCX_RECIPROCAL_ENTRIES	512
#define PCX_TLB_SLOTS		128

/* Initial values (hwregs.c HWSetupBunchOfISPRegs, PoC hw_init) */
#define PCX_ISP_BASE_INIT	0x00080000	/* out of cache planes, bottom of bank 1 */
#define PCX_TMEM_4M		0x22212275
#define PCX_TMEM_REFRESH_INIT	0x00000480
#define PCX_CAMERA_MAX		0x3ff
#define PCX_FOGCOL_MASK		0x01ffffff
#define PCX_FASTFOG_MASK	0x000001ff
#define PCX_BILINEAR_MASK	0x00000007
#define PCX_IEEEFP_MASK		0x00000007
#define PCX_FOGAMOUNT_MAX	31
#define PCX_PACKMODE_MASK	(PCX_FMT_MASK | PCX_PACK_RB_SWAP | PCX_PACK_ENDIAN_SWAP | \
				 PCX_PACK_DITHER | PCX_PACK_BE_SWAP)

/* TLB pages (PAGE_CTRL page size code 2: 16 KB, VERIFIED) */
#define PCX_TLB_PAGE_CODE	2
#define PCX_TLB_PAGE_SHIFT	14
#define PCX_TLB_SPACE		(PCX_TLB_SLOTS << PCX_TLB_PAGE_SHIFT)	/* 2 MB */
#define PCX_PAGE_CTRL_VALUE(dma) ((u32)((dma) >> 24) | \
				  (((1u << PCX_TLB_PAGE_CODE) - 1) << 8))

/* Local memory (BAR 1) */
#define PCX_LMEM_SIZE		(4u << 20)
#define PCX_LMEM_BANK		(2u << 20)	/* BIG_BANK 0x100000 16 bit words */
#define PCX_TSP_LIMIT		(2u << 20)	/* 18 bit tags of 8 bytes, PREC_BASE 0 */
#define PCX_LMEM_RSVD		4096		/* first page: kernel */
#define PCX_WHITE_TEXEL_OFF	1024		/* bytes, 0x7fff7fff */
#define PCX_FOG_RAMP_OFF	2048		/* bytes, 32 x 32 ARGB4444 */
#define PCX_TEX_16BIT		0x40000000u	/* MASK_8_16_MAPS */
#define PCX_TEX_4444		0x08000000u	/* MASK_4444_555 */

/* Region stream */
#define PCX_REG_X_CELLS		32
#define PCX_REG_CELL_SHIFT	5		/* 32 pixel cells */
#define PCX_REG_HDR_XSIZE(v)	((v) & 0x1f)
#define PCX_REG_HDR_YSIZE(v)	(((v) >> 5) & 0x3ff)
#define PCX_REG_HDR_XPOS(v)	(((v) >> 15) & 0x1f)
#define PCX_REG_HDR_YPOS(v)	(((v) >> 20) & 0x3ff)
#define PCX_OBJ_HEADER_BIT	0x40000000u
#define PCX_MAX_DIM		1024

/* One chip / revision, gated on everywhere */
struct pcx_chip {
	u16 pci_id;
	u32 chip;		/* PCX_CHIP_* */
	u32 rev;		/* PCX_REV_* */
	const char *name;
	u32 words_per_plane;	/* default plane format */
	u32 min_planes;		/* REGION_PLANE_MIN */
	u32 max_planes;		/* REGION_PLANE_LIM */
	u32 ooc_bytes;		/* out of cache plane area at ISP_BASE */
	u32 arbmode;
	bool pcx2_regs;		/* IEEEFP, BILINEAR, PCI21COMP, CLKSELECT, FASTFOG, POWERDOWN */
	bool tlb_regions;	/* OBJECT_OFFSET: TLB space offset | 1, else bus address */
	u32 features;		/* PCX_FEAT_* */
	bool tested;
};

/* Register values of one validated render */
struct pcx_render {
	u32 packmode, sofaddr, lstride, xclip;
	u32 fogamount, fogcol, camera, bilinear, fastfog, ieeefp;
	u32 object_offset, page_ctrl;
	const u32 *tlb;		/* PCX_TLB_SLOTS page numbers of the PARAM bo */
	u32 words_per_plane;
	u32 cells, lines;	/* window grid */
	u32 nr_region;		/* dwords */
	u32 tiles, planes;	/* statistics */
};

/*
 * Register state the kernel last wrote, so unchanged per render registers,
 * an unchanged TLB (same PARAM bo) and an identical fog table are not
 * written again.  Registers, TLB and tables keep their values over the
 * SOFTRESET pulse (VERIFIED: the PoC programs them once and renders many
 * times); invalid after the register init.
 */
#define PCX_SHADOW_REGS		(PCX_POWERDOWN + 1)	/* all of the 0x000..0x01e block */

struct pcx_hw_shadow {
	u32 reg[PCX_SHADOW_REGS];
	u32 written[PCX_SHADOW_REGS];	/* bool per register */
	u32 tlb[PCX_TLB_SLOTS];
	u32 page_ctrl;
	bool tlb_valid;
	u32 fog[PCX_FOG_ENTRIES];
	bool fog_valid;
	u32 writes, skipped;		/* statistics of the last program */
};

/* Facts the validator checks against */
struct pcx_parse_ctx {
	void *drm;		/* struct drm_device for messages, NULL on the host */
	const struct pcx_chip *chip;
	u64 target_dma;		/* bus address of the target bo */
	u64 target_size;
	u32 plane_size;		/* PARAM plane area bytes */
	u32 region_cap;		/* PARAM region area bytes */
};

				/* pcx_chip.c */
const struct pcx_chip *pcx_chip_lookup(u16 pci_id, u32 rev);

/* LOCAL bo sizes of a GEM_CREATE: bytes per bank part, bytes of the bo */
struct pcx_lmem_size {
	u64 bank;		/* size rounded up to the page size */
	u64 bytes;		/* 2 * bank with PCX_GEM_LOCAL_MIRROR, else bank */
	u64 limit;		/* end of the placement range */
};
int pcx_lmem_size(u64 size, u32 flags, u64 lmem_size, u64 page_size, struct pcx_lmem_size *ls);

/* What the kick worker does with the head of the queue (pcx_chip.c) */
enum pcx_next {
	PCX_NEXT_IDLE,		/* nothing queued, or stopping */
	PCX_NEXT_BUSY,		/* a render runs, its completion kicks again */
	PCX_NEXT_WAIT,		/* head waits for a foreign fence (callback armed) */
	PCX_NEXT_KICK,		/* start the head */
	PCX_NEXT_FAIL,		/* head's dependency timed out: fail it, go on */
};
enum pcx_next pcx_queue_next(bool running, bool stopping, bool head, bool deps_pending,
			     s64 dep_wait_ms, u32 dep_timeout_ms);

				/* pcx_parse.c */
int pcx_parse_target(const struct pcx_parse_ctx *c, const struct drm_pcx_target *t,
		     struct pcx_render *r);
int pcx_parse_state(const struct pcx_parse_ctx *c, const struct drm_pcx_state *s,
		    struct pcx_render *r);
int pcx_parse_regions(const struct pcx_parse_ctx *c, const u32 *in, u32 ndw,
		      __le32 *out, struct pcx_render *r);
u32 pcx_format_bpp(u32 format);

				/* pcx_hw.c */
void pcx_hw_init(void __iomem *regs, const struct pcx_chip *chip, struct pcx_hw_shadow *sh);
void pcx_hw_fog_table(void __iomem *regs, const u32 *table, struct pcx_hw_shadow *sh);
void pcx_hw_program(void __iomem *regs, const struct pcx_chip *chip,
		    const struct pcx_render *r, struct pcx_hw_shadow *sh);
void pcx_hw_tlb(void __iomem *regs, u32 page_ctrl, const u32 *tlb);
void pcx_hw_softreset(void __iomem *regs, unsigned int reads);
u32 pcx_hw_start(void __iomem *regs);

				/* pcx_tables.c */
extern const u32 pcx_fog_table[PCX_FOG_ENTRIES];
extern const u32 pcx_reciprocal_table[PCX_RECIPROCAL_ENTRIES];

#endif
