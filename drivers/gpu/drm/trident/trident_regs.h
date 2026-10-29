/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * Trident 3DImage 9750/9850 register definitions.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * From the vendor TRID_D3D.dll (state flush fn 0xB00C4140, triangle setup
 * fns 0xB00CD130/0xB00DDxxx, context init 0xB00BFE5F) and tridentfb's image
 * accel, which is the verified 2D reference; see docs/trident-3d/.
 *
 * BAR1 = MMIO: the relocated VGA registers and the graphics engine (GE) at
 *        0x2100..0x237f, shared by 2D and 3D, mostly write-only.
 * BAR0 = linear frame buffer / VRAM.
 */
#ifndef __TRIDENT_REGS_H__
#define __TRIDENT_REGS_H__

#define TRIDENT_PCI_VENDOR		0x1023
#define TRIDENT_DEV_IMAGE975		0x9750
#define TRIDENT_DEV_IMAGE985		0x9850

/* --- graphics engine, relative to BAR1 --- */
#define TGE_SRC1			0x2100	/* (y << 16) | x corners */
#define TGE_SRC2			0x2104
#define TGE_DST1			0x2108
#define TGE_DST2			0x210C
#define TGE_CMD				0x2120	/* opcode FIFO */
#define TGE_FIRE			0x2124	/* starts 2D ops, 3D batch mode */
#define TGE_TEXCTRL			0x2128	/* palette control, 0 for RGB */
#define TGE_EXTENT			0x2130	/* clip ((w-1) << 16) | (h-1) */
#define TGE_COLOR_FG			0x2144	/* fill colour, replicated */
#define TGE_COLOR_BG			0x2148
#define TGE_PAT0			0x2150
#define TGE_PAT1			0x2154
#define TGE_STATUS			0x2164	/* read */
#define TGE_SRC_BASE			0x216C	/* 2D source base */
#define TGE_Z_BASE			0x2170	/* 3D depth buffer base */
#define TGE_PALETTE			0x2174
#define TGE_DST_BASE			0x217C	/* 2D destination / 3D render target */
#define TGE_TEX_BASE			0x2180	/* + 4 * mip level */

/* Triangle vertex registers, written per vertex as announced by V_MODE */
#define TGE_V_MODE			0x21C0
#define TGE_V_Z				0x21C4	/* sz * 2^20 */
#define TGE_V_COLOR			0x21C8	/* ARGB */
#define TGE_V_UV			0x21CC	/* (v << 16) | u, 12.4 texels */
#define TGE_V_W				0x21D0	/* rhw' * 2^15 */
#define TGE_V_XY			0x21D4	/* (y << 16) | x, 12.4 */

/* TGE_STATUS */
#define TGE_STATUS_BUSY_MASK		0xF0000000	/* sub-engines busy */
#define TGE_STATUS_FIFO_FULL		0x00800000

/* TGE_CMD opcodes */
#define TGE_OP_COMMIT			0x10000000u	/* closes a surface setup */
#define TGE_OP_DSTBPP(sel)		(0x40000000u | (sel))	/* 0 8, 1 16, 2 32 bpp */
#define TGE_OP_3D_SETUP			0x50000000u
#define TGE_OP_PITCH(dst, src)		(0x60000000u | ((dst) << 16) | (src))	/* pixels */
#define TGE_OP_STATE			0x80000000u
#define TGE_OP_ROP(rop)			(0x90000000u | (rop))
#define TGE_OP_ZSTATE			0xA0000000u	/* C4: zfunc 2:0, zwrite 5 */
#define TGE_OP_ZFUNC_MASK		0x7
#define TGE_OP_ZWRITE			0x20
#define TGE_OP_ALPHA			0xB0800001u	/* C8 with alpha test off */
#define TGE_OP_TEXFMT			0xD1400000u	/* | log2h << 4 | log2w */
#define TGE_OP_TEXWIDTH			0xE0000000u	/* | (w - 1) << 16 */
#define TGE_OP_TEXMODE			0x20000000u	/* E4 */
#define TGE_TEXMODE_PERSPECTIVE		0x08000000u
#define TGE_OP_INIT			0xF0000000u	/* opens a surface setup */

/* TGE_FIRE: 2D (tridentfb image accel) */
#define TGE_FIRE_FILL			0x80C00600u
#define TGE_FIRE_COPY			0x80400480u
#define TGE_FIRE_REVERSE		0x00000004u
/* TGE_FIRE: 3D triangle batch, written before the vertices */
#define TGE_FIRE_TRI			0xE0400001u
#define TGE_FIRE_TRI_TEX		0x01000000u
#define TGE_FIRE_TRI_MODULATE		0x00004000u
#define TGE_FIRE_TRI_Z			0x00000800u

/* TGE_V_MODE: attribute set and Y order of the next three vertices */
#define TGE_VM_3VERT			0x00008000u
#define TGE_VM_Z			0x00001000u
#define TGE_VM_W			0x00000800u
#define TGE_VM_UV			0x00000400u
#define TGE_VM_COLOR			0x00000300u
#define TGE_VM_TIE_TOP			0x00000080u	/* top and middle share a row */
#define TGE_VM_TIE_BOT			0x00000040u	/* middle and bottom share a row */
#define TGE_VM_ORDER(t, m, b)		(((t) << 4) | ((m) << 2) | (b))
#define TGE_VM_CLOSE			0x30000000u	/* ends a triangle batch */

#define TGE_ROP_SRCCOPY			0xCC

/* --- VGA extension registers (port numbers, also at BAR1 + port) --- */
#define TVGA_SEQ_INDEX			0x3C4
#define TVGA_CRTC_INDEX			0x3D4
#define TVGA_SR_OLDNEW			0x0B	/* read selects new mode */
#define TVGA_SR_NEWMODE1		0x0E
#define TVGA_SR_PROTECTION		0x11
#define TVGA_CR_SPR			0x1F	/* video memory size code */
#define TVGA_CR_PCIREG			0x39	/* bit 0: MMIO enable */

#endif /* __TRIDENT_REGS_H__ */
