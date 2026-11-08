/* SPDX-License-Identifier: GPL-2.0 */
/*
 * SGI IMPACT (MGRAS) registers and FIFO command encodings.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Offsets and values from include/video/impact.h (fbdev, proven on
 * hardware) and the IRIX 6.5.22 RE notes (docs/octane-mgras-*.md).
 */
#ifndef _IMPACT_REGS_H_
#define _IMPACT_REGS_H_

#include <linux/types.h>

#define IMPACT_MMIO_SIZE		0x200000

/* HQ4 (Octane) widget offsets; HQ3 in struct impact_chip */
#define IMP4_STATUS			0x020000
#define IMP4_FIFOSTATUS			0x020008
#define IMP4_FLAGS			0x020010	/* bit 16 host->board DMA done [T] */
#define IMP4_FLAGS_CLR			0x020018
#define IMP4_GIOSTATUS			0x020100
#define IMP4_DMABUSY			0x020200
#define IMP4_CFIFO			0x020400	/* fbdev user port */
#define IMP4_CFIFO_VENDOR		0x120400	/* IRIX user port [T] */
#define IMP4_CFIFOP			0x130400	/* kernel port */
#define IMP4_CTXSW_PORT			0x130500	/* MgrasCtxsw save request [T] */

#define IMP4_HQ_CTL0			0x011000
#define IMP4_HQ_CTL1			0x011008
#define IMP4_HQ_INTR_STATUS		0x011020
#define IMP4_HQ_INTR_ACK		0x011028
#define IMP4_HQ_INTR_MASK		0x011040
#define IMP4_HQ_INTR_DISABLE		0x011048
#define IMP4_HQ_IRQ_DEST		0x011060	/* MgrasSetHQ4IntrVectors [S] */
#define IMP4_HQ_IRQ_ADDR		0x011068
#define IMP4_HQ_IRQ_VECTORS		0x011070
#define IMP4_WID_INTDEST_UPPER		0x000030	/* 32-bit stores as IRIX does [S] */
#define IMP4_WID_INTDEST_LOWER		0x000038

#define IMP4_HQ_UCODE			0x050000	/* hq3.bin, 5120 words [T] */
#define IMP4_GE_UCODE_DATA		0x058040	/* ge11.bin words [T] */
#define IMP4_GE_UCODE_ADDR		0x058044

#define IMP4_PCD			0x070400
#define IMP4_MONITOR_ID			0x071308	/* (v >> 4) & 0xf [T] */
#define IMP4_GAMMA_ADDR			0x071810
#define IMP4_DAC_INDEX			0x071811
#define IMP4_GAMMA_DATA			0x071890
#define IMP4_DAC_DATA			0x071910
#define IMP4_CMAP_ADDR			0x070c30	/* 16-bit, byte-swapped bank << 8 | index [T X §9c.1] */
#define IMP4_CMAP_DATA			0x070d18	/* R 31:24, G 23:16, B 15:8 [T] */
#define IMP4_CMAP_STATUS		0x071208	/* bit 3 polled until set [S], meaning open */
#define IMP4_XMAP			0x071c00
#define IMP4_VC3			0x072000
#define IMP4_CLOCKCFG			0x072408	/* fbdev "BDVERS0", MS §3 */
#define IMP4_BDVERS1			0x072488
#define IMP4_DDC_S0			0x073c08
#define IMP4_DDC_S1			0x073c88

/* HQ3 (Indigo2 GIO) registers of the GE paths, 3D reference §10.1 */
#define IMP3_TOKEN			0x070084	/* 32-bit command words of the kernel [T] */
#define IMP3_FLAGS			0x070008	/* bit 16 DMA write done [S] */
#define IMP3_HQ_50010			0x050010	/* = IP30 0x11030 */
#define IMP3_HQ_50014			0x050014	/* = IP30 0x11038 */
#define IMP3_HQ_50108			0x050108
#define IMP3_HQ_5010C			0x05010c
#define IMP3_HQ_50110			0x050110
#define IMP3_CTXSW			0x050050	/* MgrasCtxsw save request [T] */
#define IMP3_TBL_END			0x050900	/* translation-table end word [T] */

/* HQ4 registers of GFX_INITIALIZE/GFX_START/MgrasCtxsw (3D §3.3.2 [T]) */
#define IMP4_HQ_FC_ENABLE		0x011050	/* flow-control interrupt enable set */
#define IMP4_HQ_FC_DISABLE		0x011058	/* its clear: mgras_hq4_lowater_intr, MgrasFlushHQ3 [S] */
#define IMP4_HQ_LOWATER		BIT(4)		/* 0x11050 enable and 0x20000 status of low water [S] */
#define IMP4_FIFO_LOWATER		0x040008	/* low-water level + 1; 0x14 outside MgrasFlushHQ3 [T, S] */
#define IMP4_FLOW_40068			0x040068
#define IMP4_FLOW_40070			0x040070	/* (v & ~0xf8) | HEART credit token << 3 */
#define IMP4_FLOW_40078			0x040078
#define IMP4_FLOW_40080			0x040080
#define IMP4_GE_DIAG0			0x028000	/* GE answer of the GatherInfo program */
#define IMP4_GE_DIAG1			0x028004	/* bits 7:0 GE revision */
#define IMP3_FLAGS_CLR			0x07000c
#define IMP3_GE_DIAG0			0x070010
#define IMP3_GE_DIAG1			0x070014

#define IMP4_FIFO_PARAMS		0x040000
#define IMP4_HEART_40918		0x040918
#define IMP4_HEART_40920		0x040920
#define IMP4_HEART_40928		0x040928

/* XMAP (relative to the XMAP block) */
#define IMP_XMAP_PP1SELECT		0x008
#define IMP_XMAP_INDEX			0x088
#define IMP_XMAP_CONFIG			0x100
#define IMP_XMAP_CONFIGB		0x108
#define IMP_XMAP_BUF_SELECT		0x180	/* 32-bit DID mask, index 0: DID 0..31, 4: 32..39 [S] */
#define IMP_XMAP_MAIN_MODE		0x200	/* DID 0..31 mode, index = did << 2 [T] */
#define IMP_XMAP_OVL_MODE		0x280	/* DID 32..39 [T] */
#define IMP_XMAP_DIB			0x300

/* VC3 (relative to the VC3 block) */
#define IMP_VC3_INDEXDATA		0x038	/* reg << 24 | data << 8 */
#define IMP_VC3_RAM			0x190

#define IMP_VC3_FRAMETAB		0x00
#define IMP_VC3_CURSOR_X		0x02	/* MgrasPositionCursor: position - hotspot + 31 [S] */
#define IMP_VC3_CURSOR_Y		0x03
#define IMP_VC3_DIDFRAME0		0x04
#define IMP_VC3_DIDFRAME1		0x05
#define IMP_VC3_SCANLEN			0x06
#define IMP_VC3_SRAMADDR		0x07
#define IMP_VC3_CURSOR_CTL		0x1d
#define IMP_VC3_DISPLAY_CTL		0x1e
#define IMP_VC3_CONFIG			0x1f

#define IMP_VC3_CURSOR_SRAM		0x400
#define IMP_VC3_FRAMETAB_SRAM		0x380
#define IMP_VC3_DCTL_NORMAL		0x1e
#define IMP_VC3_DCTL_RETRACE_IRQ	0x01

/* RSS registers (FIFO writes, IMP_HDR_RSS) */
#define RSS_GLINE_XSTARTF		0x00c
#define RSS_IR_ALIAS			0x045
#define RSS_BLOCKXYSTARTI		0x046
#define RSS_BLOCKXYENDI			0x047
#define RSS_PACKEDCOLOR			0x05b
#define RSS_RED				0x05c
#define RSS_ALPHA			0x05f
#define RSS_XFRCONTROL			0x102
#define RSS_FILLMODE			0x110
#define RSS_CONFIG			0x112
#define RSS_WINSIZEX			0x113	/* window width - 1 */
#define RSS_WINSIZEY			0x114	/* window height - 1 */
#define RSS_XYWIN			0x115
#define RSS_XFRSIZE			0x153
#define RSS_XFRMASKLO			0x156
#define RSS_XFRMASKHI			0x157
#define RSS_XFRCOUNTERS			0x158
#define RSS_XFRMODE			0x159
#define RSS_RE_TOGGLECNTX		0x15f
#define RSS_PIXCMD			0x160
#define RSS_PP1FILLMODE			0x161
#define RSS_COLORMASKMSBS		0x162
#define RSS_COLORMASKLSBSA		0x163
#define RSS_COLORMASKLSBSB		0x164
#define RSS_DRBPOINTERS			0x16d
#define RSS_DRBSIZE			0x16e

/* RSS status (memory mapped, relative to the RSS block) */
#define RSS_RESTATUS			0x578

#define IMP_LO_COPY			0x03

/* FIFO header: [31:24] prefix, [23:17] unit, [16:8] opcode/register, [7:0] bytes */
#define IMP_HDR_UNIT(h)			(((h) >> 17) & 0x7f)
#define IMP_HDR_OP(h)			(((h) >> 8) & 0x1ff)
#define IMP_HDR_BYTES(h)		((h) & 0xff)
#define IMP_HDR_PREFIX(h)		((h) >> 24)
#define IMP_RAW_BLOCK			0x80000000u
#define IMP_RAW_BYTES(h)		((h) & 0x3fffff)

#define IMP_UNIT_GE			0x00
#define IMP_UNIT_DMA			0x04	/* header 0x08 */
#define IMP_UNIT_PIX			0x05	/* header 0x0a */
#define IMP_UNIT_HQFMT			0x06	/* header 0x0c */
#define IMP_UNIT_DMACTL			0x07	/* header 0x0e */
#define IMP_UNIT_RSS			0x0c	/* header 0x18/0x19 */
#define IMP_UNIT_RSS_EXEC		0x0e	/* header 0x1c/0x1d */
#define IMP_UNIT_KTBL			0x24	/* header 0x48 */

#define IMP_HDR_RSS(reg)		(0x00180004u | ((reg) << 8))
#define IMP_HDR_RSS_EXEC(reg)		(0x001c0004u | ((reg) << 8))

/* HQ DMA unit words (header, one payload word) */
#define IMP_HQ_PIXELFORMAT		0x000c0004u
#define IMP_HQ_SCANWIDTH		0x000a0204u
#define IMP_HQ_DMATYPE			0x000a0604u
#define IMP_HQ_PG_LIST_0		0x00080004u
#define IMP_HQ_PG_WIDTH			0x00080404u
#define IMP_HQ_PG_OFFSET		0x00080504u
#define IMP_HQ_PG_STARTADDR		0x00080604u
#define IMP_HQ_PG_LINECNT		0x00080704u
#define IMP_HQ_PG_WIDTHA		0x00080804u
#define IMP_HQ_DMACTRL			0x00080b04u
#define IMP_HQ_DLIST_EXEC		0x00080c08u	/* offset, length words [T] */
#define IMP_HQ_DMA_READY		0x000e0100u
#define IMP_HQ_DMA_START		0x000e0400u

#define IMP_DMACTRL_TO_RSS(s)		(0xb1u | ((s) << 1))
#define IMP_DMACTRL_TO_GE(s)		(0xa1u | ((s) << 1))
#define IMP_DMACTRL_FROM_RSS(s)		(0xb9u | ((s) << 1))

/* Kernel port (+0x130400): DMA translation tables per selector s */
/* HQ second config (0x11008 / GIO 0x50114): write-only upper half, never read-modify-write [T] */
#define IMP_HQ_CFG1_RUN			0x765b900fu

#define IMP_KP_TXBASE(s)		(0x00482008u | ((s) << 9))
#define IMP_KP_TXMAX(s)			(0x00483004u + ((s) << 8))
#define IMP_KP_PGBITS(s)		(0x00482b04u + ((s) << 8))
#define IMP_KP_484A			0x00484a04u
#define IMP_KP_484B(s)			(0x00484b04u + ((s) << 8))
#define IMP_KP_PGSIZE			0x00482a04u
#define IMP_KP_STACKPTR			0x00483a04u

#define IMP_DMA_PAGE_SHIFT		12
#define IMP_DMA_PAGE_SIZE		(1u << IMP_DMA_PAGE_SHIFT)
#define IMP_MAX_POOLS			5

static inline u64 imp_cmd(u32 hdr, u32 val)
{
	return (u64)hdr << 32 | val;
}

#define IMP_WRITERSS(reg, v)		imp_cmd(IMP_HDR_RSS(reg), (v))
#define IMP_EXECRSS(reg, v)		imp_cmd(IMP_HDR_RSS_EXEC(reg), (v))
#define IMP_XY(x, y)			(((u32)(x) << 16) | ((u32)(y) & 0xffff))

#endif /* _IMPACT_REGS_H_ */
