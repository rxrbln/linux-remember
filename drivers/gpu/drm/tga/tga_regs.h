/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * DEC TGA (21030) / TGA2 (21130) registers used by the render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Offsets from the core register block at card + 0x100000, names as in
 * include/video/tgafb.h and xf86-video-tga where public, the others from
 * the vendor driver (docs/tga/3D-NOTES.md).
 */
#ifndef __TGA_REGS_H__
#define __TGA_REGS_H__

#define TGA_PCI_VENDOR			0x1011
#define TGA_DEV_TGA			0x0004
#define TGA_DEV_TGA2			0x000d

/* Card address map */
#define TGA_ROM_OFFSET			0x000000
#define TGA_REGS_OFFSET			0x100000
#define TGA_REGS_SIZE			0x1000

#define TGA_FOREGROUND			0x020
#define TGA_PLANEMASK			0x028
#define TGA_PIXELMASK			0x02c
#define TGA_MODE			0x030
#define  TGA_MODE_SIMPLE		0x00
#define  TGA_MODE_COPY			0x07
#define  TGA_MODE_BLOCK_FILL		0x2d
#define  TGA_MODE_BPP24			0x300
#define TGA_RASTEROP			0x034
#define  TGA_ROP_COPY			0x03
#define  TGA_ROP_BPP24			0x300
#define  TGA_MODE_DMA_READ_COPY	0x17		/* host to video memory */
#define TGA_PIXELSHIFT			0x038
#define TGA_ADDRESS			0x03c
#define TGA_CONTINUE			0x04c
#define TGA_DEEP			0x050
#define  TGA_DEEP_HALF_BASE		0x00000200	/* video base unit 2048 pixels */
#define  TGA2_DEEP_INIT			0x00010400	/* tga2.sys HwInitialize */
#define TGA_REVISION			0x054		/* TGA2 */
#define TGA_STENCIL_MODE		0x058
#define TGA_HORIZ			0x064
#define  TGA_HORIZ_ACT_LSB		0x000001ff	/* pixels / 4 */
#define  TGA_HORIZ_ACT_MSB		0x30000000	/* pixels / 4 bits 10:9 */
#define TGA_VERT			0x068
#define  TGA_VERT_ACTIVE		0x000007ff
#define TGA_BASE_ADDR			0x06c		/* video base, VVBR */
#define TGA_INTR_STAT			0x07c		/* SISR, as NetBSD tga.c uses it */
#define  TGA_INTR_EOF			0x00000001	/* end of frame, write 1 clears */
#define  TGA_INTR_EOF_ENABLE		0x00010000
#define TGA_DATA			0x080
#define TGA_RED_INCR			0x084
#define TGA_GREEN_INCR			0x088
#define TGA_BLUE_INCR			0x08c
#define TGA_Z_INCR_LO			0x090
#define TGA_DMA_BASE			0x098		/* bus address of DMA transfers */
#define TGA_BRES_WIDTH			0x09c
#define TGA_Z_VALUE_LO			0x0a0
#define TGA_Z_ADDR			0x0a8
#define TGA_SPAN_ADDR			0x0ac		/* address alias of the span path */
#define TGA_RED_VALUE			0x0b0
#define TGA_GREEN_VALUE			0x0b4
#define TGA_BLUE_VALUE			0x0b8
#define TGA_SPAN_WIDTH			0x0bc
#define TGA_NOSLOPE(oct)		(0x100 + 4 * (oct))
#define TGA_SLOPE(oct)			(0x120 + 4 * (oct))
#define TGA_BLOCK_COLOR(i)		(0x140 + 4 * (i))
#define TGA_CMD_STAT			0x1f8

/* TGA2 trapezoid engine */
#define TGA2_TRAP_RING			0x200		/* 64 words, 0x200..0x2fc */
#define TGA2_TRAP_RING_WORDS		64
#define TGA2_TRAP_ZE_LO			0x320		/* 64-bit stores */
#define TGA2_TRAP_DZDX_LO		0x328
#define TGA2_TRAP_Z_LO			0x330
#define TGA2_TRAP_ZADDR			0x338
#define TGA2_TRAP_ZADDR_INC		0x33c
#define TGA2_TRAP_RED			0x340
#define TGA2_TRAP_GREEN			0x344
#define TGA2_TRAP_BLUE			0x348
#define TGA2_TRAP_ADDR			0x34c
#define TGA2_TRAP_DRDX			0x350
#define TGA2_TRAP_DGDX			0x354
#define TGA2_TRAP_DBDX			0x358
#define TGA2_TRAP_ADDR_INC		0x35c
#define TGA2_TRAP_RED_INC		0x360
#define TGA2_TRAP_GREEN_INC		0x364
#define TGA2_TRAP_BLUE_INC		0x368
#define  TGA2_TRAP_WORD_DRAW		0x40000000

/* Octants of the slope registers: x major << 2 | (dx >= 0) << 1 | (dy >= 0) */
#define TGA_OCT_RTL			5		/* x major, -x, +y */
#define TGA_OCT_LTR			7		/* x major, +x, +y */

#endif /* __TGA_REGS_H__ */
