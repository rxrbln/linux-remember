/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * Trident 3DImage 9750/9850 register definitions.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * From the vendor TRID_D3D.dll (state flush fn 0xB00C4140, edge setup
 * writer 0xB00E5550, context init 0xB00BFE5F; register traces of the HAL
 * run under emulation, docs/trident-3d/SETUP-NOTES.md) and tridentfb's
 * image accel, which is the verified 2D reference.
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
#define TGE_EXTENT			0x2130	/* clip bottom right (y << 16 | x) */
#define TGE_COLOR_FG			0x2144	/* fill colour, texture key, replicated */
#define TGE_COLOR_BG			0x2148
#define TGE_PAT0			0x2150
#define TGE_PAT1			0x2154
#define TGE_STATUS			0x2164	/* read */
#define TGE_SRC_BASE			0x216C	/* 2D source base */
#define TGE_Z_BASE			0x2170	/* 3D depth buffer base */
#define TGE_PALETTE			0x2174
#define TGE_DISPLAY_START		0x2178	/* (address >> 2) | GO, a page flip */
#define TGE_DISPLAY_START_GO		0x80000000u
#define TGE_DST_BASE			0x217C	/* 2D destination / 3D render target */
#define TGE_TEX_BASE			0x2180	/* + 4 * mip level */
#define TGE_SETUP			0x21FC	/* edge setup header, data from 0x2100 */
#define TGE_VTX_MODE			0x21C0	/* vertex setup: mode, close */
#define TGE_VTX_Z			0x21C4
#define TGE_VTX_COLOR			0x21C8
#define TGE_VTX_UV			0x21CC
#define TGE_VTX_W			0x21D0
#define TGE_VTX_XY			0x21D4	/* last word of a vertex */
#define TGE_VTX_CLOSE			0x30000000u
#define TGE_VTX_FULL			0x8000u
#define TGE_VTX_Z_ON			0x1000u
#define TGE_VTX_W_ON			0x0800u
#define TGE_VTX_TEX_ON			0x0400u
#define TGE_VTX_COLOR_ON		0x0300u
#define TGE_VTX_TIE_TOP			0x0080u
#define TGE_VTX_TIE_BOTTOM		0x0040u
#define TGE_VTX_LIMIT			32	/* pixels between vertices */
#define TGE_SETUP_DATA			0x2100
#define TGE_CONST_ALPHA			0x2110	/* alpha << 8, set before the setup */

/* TGE_STATUS */
#define TGE_STATUS_BUSY_MASK		0xF0000000	/* sub-engines busy */
/* command FIFO: room on the 9750, full on the 9850 (vendor fn 0xB00D3900) */
#define TGE_STATUS_FIFO			0x00800000
#define TGE_STATUS_FLIP			0x00200000	/* display start update pending */

/* TGE_CMD opcodes */
#define TGE_OP_COMMIT			0x10000000u	/* clip top left (y << 16 | x) */
#define TGE_OP_DSTBPP(sel)		(0x40000000u | (sel))	/* 0 8, 1 16, 2 32 bpp */
#define TGE_DSTBPP_DITHER		0x8
#define TGE_OP_3D_SETUP			0x50000000u
#define TGE_OP_PITCH(dst, src)		(0x60000000u | ((dst) << 16) | (src))	/* pixels */
#define TGE_OP_STATE			0x80000000u
#define TGE_OP_ROP(rop)			(0x90000000u | (rop))
#define TGE_OP_ZSTATE			0xA0000000u	/* C4: zfunc 2:0 */
#define TGE_OP_ZFUNC_MASK		0x7
#define TGE_OP_ZFUNC_ALWAYS		0x7
#define TGE_OP_ZWRITE_OFF		0x20
#define TGE_OP_PIXEL			0xB0800000u	/* C8: blend, alpha test */
#define TGE_PIXEL_BLEND			0x02000000u
#define TGE_PIXEL_ALPHA_TEST		0x01000000u
#define TGE_PIXEL_ALPHA_FUNC(f)		((f) << 16)
#define TGE_PIXEL_ALPHA_REF(r)		((r) << 8)
#define TGE_PIXEL_FACTORS(s, d)		(((d) << 4) | (s))
#define TGE_PIXEL_CONST_ALPHA		0x00400000u	/* blend alpha from TGE_CONST_ALPHA */
/* fog and specular words of the vendor HAL (docs/trident-3d/FOGSPEC-NOTES.md) */
#define TGE_OP_PIXEL_FOG		0xB6000054u	/* lerp with TGE_COLOR_BG by alpha */
#define TGE_OP_PIXEL_FOG_PASS		0xBA000045u	/* TGE_COLOR_FG over the target */
#define TGE_OP_PIXEL_ADD		0xB2000011u	/* blend ONE, ONE */
#define TGE_OP_ZFUNC_EQUAL		0x2
#define TGE_OP_PIXEL_MODULATE		0xB0800008u	/* replaces C8 for texture modulate */
#define TGE_OP_PIXEL_PLAIN		0xB0800001u	/* the vendor's decal word: no blend, test or fog */
#define TGE_OP_TEXFMT			0xD0000000u	/* E0 */
#define TGE_TEXFMT_WRAP			0x01400000u
#define TGE_TEXFMT_CLAMP		0x02800000u
#define TGE_TEXFMT_STRIP		0x01800000u	/* the strip read as 16 x 256 */
#define TGE_TEXFMT_SIZE(lv, lh, lw)	(((lv) << 8) | ((lh) << 4) | (lw))
#define TGE_OP_TEXWIDTH			0xE0000000u	/* | (w - 1) << 16 */
#define TGE_OP_TEXMODE			0x20000000u	/* E4 */
#define TGE_TEXMODE_MIPMAP		0x04000000u
#define TGE_TEXMODE_PERSPECTIVE		0x08000000u
#define TGE_OP_TEXKEY			0x70000000u	/* texture colour key, in TGE_COLOR_FG */
#define TGE_TEXKEY_ON			0x03000000u
#define TGE_OP_INIT			0xF0000000u	/* opens a surface setup */
#define TGE_OP_INIT_3D			0xF00000FFu	/* opens the 3D state */

/* TGE_FIRE: 2D (tridentfb image accel) */
#define TGE_FIRE_FILL			0x80C00600u
#define TGE_FIRE_COPY			0x80400480u
#define TGE_FIRE_REVERSE		0x00000004u
/* TGE_FIRE: 3D, written before each triangle */
#define TGE_FIRE_TRI			0xE0400001u
#define TGE_FIRE_TRI_TEX		0x01000000u
#define TGE_FIRE_TRI_MODULATE		0x00004000u
#define TGE_FIRE_TRI_BILINEAR		0x00002000u
#define TGE_FIRE_TRI_Z			0x00000800u
#define TGE_FIRE_TRI_ROP		0x00000400u	/* logic op of the ROP word */
#define TGE_FIRE_3D_INIT		0x20C00000u
#define TGE_FIRE_LINE_MASK		0x3FFFFFFFu	/* lines fire without bits 31:30 */

/* 3D state prelude: a one pixel line through the setup registers */
#define TGE_SETUP_PRELUDE		0x280A0064u
#define TGE_SETUP_PRELUDE_XY		0x00640064u

/* TGE_SETUP: edge setup block headers (uapi TRIDENT_SETUP_*) */
#define TGE_SETUP_KIND_MASK		0xF8000000u
#define TGE_SETUP_KIND_FIRST		0x68000000u
#define TGE_SETUP_KIND_NEXT		0x60000000u
#define TGE_SETUP_ATTRS			0x07E00000u
#define TGE_SETUP_Z			0x04000000u	/* 3 words */
#define TGE_SETUP_TEX			0x02000000u	/* 3 words */
#define TGE_SETUP_W			0x01800000u	/* 2 words */
#define TGE_SETUP_COLOR			0x00600000u	/* 5 words */
#define TGE_SETUP_COLOR_RGB		0x00400000u	/* 4 words, no alpha */
#define TGE_SETUP_END			0x00080000u	/* last block, no close word */
#define TGE_SETUP_ALWAYS		0x00100000u
#define TGE_SETUP_RIGHT			0x00040000u
#define TGE_SETUP_MINOR			0x00020000u
#define TGE_SETUP_LAST_ROW		0x00000FFFu
#define TGE_SETUP_CLOSE			0x000A0000u
#define TGE_SETUP_KIND_LINE		0x280A0000u
#define TGE_SETUP_KIND_POINT		0x28020000u
#define TGE_LINE_XMAJOR			0x40000000u
#define TGE_LINE_MAX			1023
#define TGE_EDGE_LEFT			0x40000000u	/* x decreases */
#define TGE_EDGE_BASE			0x08000000u

#define TGE_ROP_SRCCOPY			0xCC

/* offscreen strip of the two pass draws: 2^n x 4096 >> n pixels, 16 bpp */
#define TGE_STRIP_PIXELS		4096
#define TGE_STRIP_TEX_LOG2W		4
#define TGE_STRIP_TEX_LOG2H		8

/* --- VGA extension registers (port numbers, also at BAR1 + port) --- */
#define TVGA_SEQ_INDEX			0x3C4
#define TVGA_CRTC_INDEX			0x3D4
#define TVGA_SR_OLDNEW			0x0B	/* read selects new mode */
#define TVGA_SR_NEWMODE1		0x0E
#define TVGA_SR_PROTECTION		0x11
#define TVGA_CR_SPR			0x1F	/* video memory size code */
#define TVGA_CR_LINEAR			0x21	/* 0x20: linear aperture on */
#define TVGA_CR_PCIREG			0x39	/* bit 0: MMIO enable */
#define TVGA_CR_DRAMCTL			0x3A	/* 0x10: linear enable (9388 on) */

#endif /* __TRIDENT_REGS_H__ */
