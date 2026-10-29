/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Trident 3DImage 9750/9850 register definitions.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Derived from reverse engineering the Win9x v6.45 vendor driver and
 * cross-checking tridentfb / xf86-video-trident; see docs/trident-3d/.
 *
 * Memory layout (PCI 1023:9750 / 1023:9850):
 *   BAR1 = MMIO: one flat window holding the relocated VGA registers AND the
 *          graphics engine (GE) block at BAR1 + 0x2100..0x237x.
 *   BAR0 = linear framebuffer / VRAM.
 * The GE block is shared by 2D and 3D; most GE registers are write-only
 * (state is cached in a shadow struct); 0x2164/0x2368/0x2370 are readable.
 */
#ifndef __TRIDENT_REGS_H__
#define __TRIDENT_REGS_H__

#define TRIDENT_PCI_VENDOR		0x1023
#define TRIDENT_DEV_IMAGE975		0x9750
#define TRIDENT_DEV_IMAGE985		0x9850

/* --- graphics engine (GE), relative to the BAR1 MMIO base --- */
#define TGE_BASE			0x2100

/* Rectangle / span corners, packed (y << 16) | x; extents use (y+h-1)/(x+w-1) */
#define TGE_SRC1			0x2100	/* op dims / src corner	*/
#define TGE_SRC2			0x2104
#define TGE_DST1			0x2108
#define TGE_DST2			0x210C	/* clipped extents	*/
#define TGE_TEXFILTER			0x2110	/* 3D filter/LOD param	*/
#define TGE_CMD				0x2120	/* opcode / command FIFO */
#define TGE_MODE			0x2124	/* mode word; write FIRES the op */
#define TGE_TEXCTRL			0x2128	/* 3D texture control (palette|bpp) */
#define TGE_SPAN			0x2130	/* packed span (end<<16)|start */
/*
 * 0x2144 / 0x2148 are multi-purpose (meaning depends on the current op):
 *   0x2144: 2D = foreground / fill colour; 3D = render-target base address.
 *   0x2148: 2D = background colour (mono expand); 3D = clear / fog colour.
 */
#define TGE_COLOR_FG			0x2144	/* 2D fg/fill | 3D RT address	*/
#define TGE_COLOR_BG			0x2148	/* 2D bg | 3D clear/fog colour	*/
#define TGE_STATUS			0x2164	/* R: busy/FIFO status		*/
#define TGE_SRC_BASE			0x216C	/* source surface base		*/
#define TGE_DST_BASE			0x217C	/* dest surface / vertex-DMA base */
#define TGE_AGP_KICK			0x2178	/* AGP flag; bit31 = kick	*/
#define TGE_STRIDE			0x21FC	/* 0x6A1A0000 | (width-1)	*/
#define TGE_STATUS2			0x2370	/* R: wait-for-idle status	*/

/* 3D per-vertex record (CPU-push path, <=3-vertex triangles, 3x per triangle) */
#define TGE_V_MODE			0x21C0	/* setup mode; base 0x300	*/
#define TGE_V_Z				0x21C4	/* Z/depth [v+0x10], ZENABLE	*/
#define TGE_V_CSPEC			0x21C8	/* colour: diffuse (untextured)	*/
						/* or specular (tex && spec)	*/
#define TGE_V_UV			0x21CC	/* texcoord 16.16, textured only */
#define TGE_V_W				0x21D0	/* W/RHW [v+0x24], perspective	*/
#define TGE_V_XY			0x21D4	/* (Y<<16)|X screen 16.16	*/

/* 3D texture block program + start trigger */
#define TGE_TEX_SETUP			0x2340
#define TGE_TEX_STRIDE8			0x2344	/* stride*8			*/
#define TGE_TEX_ADDR			0x2348	/* addr | (texh<<19)		*/
#define TGE_TEX_DIMS			0x234C
#define TGE_TEX_DESC			0x2350
#define TGE_TEX_PITCH8			0x2354	/* pitch/8			*/
#define TGE_TEX_START			0x2368	/* start trigger (0xD0001 ...)	*/

/* TGE_STATUS (0x2164) bits */
#define TGE_STATUS_BUSY_MASK		0xF0000000	/* sub-engine busy nibble */
#define TGE_STATUS_FIFO_FULL		0x00800000	/* command FIFO full	*/
#define TGE_STATUS_TEX_BUSY		0x00200000	/* texture engine busy	*/

/* TGE_CMD (0x2120) opcode families (top bits) */
#define TGE_OP_DSTBPP(bpp)		(0x40000000u | (bpp))	/* 0=8 1=16 2=24/32 */
#define TGE_OP_FILL			0x60000000u	/* | (size<<16) | mode	*/
#define TGE_OP_RECT			0x60400040u	/* begin rectangle	*/
#define TGE_OP_END			0x70000000u	/* execute / flush	*/
#define TGE_OP_STATE			0x80000000u	/* plain state latch	*/
#define TGE_OP_STATE_PATMONO		0x84000000u	/* pattern/mono latch	*/
#define TGE_OP_FORMAT(fmt)		(0x90000000u | (fmt))	/* ROP3 / fmt load */
#define TGE_OP_BLIT			0xB0000000u	/* VRAM copy		*/
#define TGE_OP_INIT			0xF0000000u	/* engine init/reset	*/

/* TGE_MODE (0x2124) fire word */
#define TGE_FIRE_BASE			0x80400000u
#define TGE_FIRE_SOLID			0x00000200u	/* solid fill		*/
#define TGE_FIRE_BLIT			0x00000400u	/* blit / copy / expand	*/
#define TGE_FIRE_REVERSE		0x00000004u	/* reverse dir (overlap) */

/* common ROP3 values loaded via TGE_OP_FORMAT */
#define TGE_ROP_SRCCOPY			0xCC
#define TGE_ROP_PATCOPY			0xF0
#define TGE_ROP_XOR			0x66

/*
 * --- VGA extension registers (relocated into the BAR1 window) ---
 * Sequencer (SR) index via 0x3C4/0x3C5, CRTC (CR) via 0x3D4/0x3D5,
 * Graphics (GR) via 0x3CE/0x3CF.  See docs/trident-3d/KMS-NOTES.md.
 */
#define TVGA_SR_NEWMODE			0x0B	/* unlock "new mode" extensions	*/
#define TVGA_SR_MODECTL			0x0E	/* =0x80 in unlock sequence	*/
#define TVGA_SR_PROTECT			0x11	/* extension protection		*/
#define TVGA_SR_MCLK_LO			0x16	/* memory clock (BIOS-set)	*/
#define TVGA_SR_MCLK_HI			0x17
#define TVGA_SR_VCLK_LO			0x18	/* dotclock low  (ClockLow)	*/
#define TVGA_SR_VCLK_HI			0x19	/* dotclock high (ClockHigh)	*/
#define TVGA_SR_VCLK_LO2		0x1A	/* secondary VCLK latch (INFERRED) */
#define TVGA_SR_VCLK_HI2		0x1B
#define TVGA_SR_MEMSIZE			0x1F	/* VRAM size code (low nibble)	*/
#define TVGA_GR_MISCEXT			0x0F
#define TVGA_GR_CYBERCTRL		0x30	/* NB: tridentfb writes 8 here;
						 * vendor does not - suspect on
						 * non-Cyber 3DImage (KMS-NOTES) */

/* TVGA_SR_MEMSIZE (0x1F) low-nibble -> VRAM size */
#define TVGA_MEMSIZE_512K		0x01
#define TVGA_MEMSIZE_1M			0x03
#define TVGA_MEMSIZE_2M			0x07
#define TVGA_MEMSIZE_4M			0x0F
#define TVGA_MEMSIZE_8M			0x04

#endif /* __TRIDENT_REGS_H__ */
