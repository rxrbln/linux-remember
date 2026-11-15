/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * HP VISUALIZE-FX5/FX10 ("Lego") register map, offsets from BAR0.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Derived from the HP-UX 11.11 driver analysis in hp-visualize/docs
 * (registers.md, x-2d.md, x-server.md, sync.md, hw-init.md); roles marked
 * "inferred" there are inferred here too.
 */
#ifndef VISFX_REGS_H
#define VISFX_REGS_H

#define VISFX_STI_GRAPHICS_ID	0x35acda30

/* BAR0: lower 16 MB registers, upper 16 MB frame buffer (STI region 1) */
#define VISFX_REG_SIZE		0x1000000
#define VISFX_FB_OFFSET		0x1000000
#define VISFX_FB_SIZE		0x1000000

/* STI region 0: flash, monitor records at 0x40000 / 0x50000 / 0x60000 */
#define VISFX_REGION0_SIZE	0x80000

/* GL command FIFO window (32 KB, write only) and its commit register */
#define VISFX_FIFO_WINDOW	0x380000
#define VISFX_FIFO_WINDOW_SIZE	0x8000
#define VISFX_FIFO_FLUSH	0xe43038	/* bits 18..0 valid bytes, or: */
#define  VISFX_FIFO_FLUSH_WORD	0x04000000	/* consume all, restart at 0x380000 */

/* status */
#define VISFX_STATUS		0x641400
#define  VISFX_STATUS_BUSY	0x01000000
#define  VISFX_STATUS_FAULT	0x08000000
#define  VISFX_STATUS_READ_RDY	0x10000000
#define  VISFX_STATUS_ERR_MASK	0x0003fc00
#define VISFX_FIFO_FREE		0x641440	/* free FIFO words, ROM flow_ctrl */

/* cursor */
#define VISFX_CURSOR_POS	0x400000
#define  VISFX_CURSOR_ENABLE	0x80000000
#define  VISFX_CURSOR_XNEG	0x10000000
#define  VISFX_CURSOR_YNEG	0x00001000
#define VISFX_CURSOR_ADDR	0x400004
#define VISFX_CURSOR_DATA	0x400008
#define VISFX_CURSOR_FG		0x40000c	/* 0x00RRGGBB */
#define VISFX_CURSOR_BG		0x400010

/* video, colour map */
#define VISFX_PLANE_MASK	0x800018
#define VISFX_LUT_CTRL		0x800020
#define  VISFX_LUT_CTRL_WRITE	0x40000000
#define  VISFX_LUT_SEL(n)	(((n) & 3) << 12)
#define VISFX_LUT_DATA		0x800024
#define VISFX_VIDEO_CTRL	0x80004c
#define  VISFX_VIDEO_ON		0x0c
#define  VISFX_VIDEO_STANDBY	0x0d
#define  VISFX_VIDEO_SUSPEND	0x0e
#define  VISFX_VIDEO_OFF	0x0f
#define VISFX_HANDSHAKE		0x8000b8
#define VISFX_PIXEL_PLL		0x8000a0
#define VISFX_OUTPUT_CTRL	0x800044	/* timing block +0x20 */
#define VISFX_TIMING_48		0x800048
#define VISFX_TIMING_58		0x800058
#define VISFX_TIMING_SIZE	0x80005c	/* (h - 1) << 16 | (w - 1) */
#define VISFX_TIMING_H		0x800060
#define VISFX_TIMING_V		0x800068
#define VISFX_VIDEO_ATTR	0x800244	/* attribute buffer descriptor */
#define VISFX_VIDEO_SCREEN	0x800320	/* image / console buffer descriptor */
#define VISFX_SCREEN_BMAP	0xa008a0	/* 2D screen / aperture descriptor */
#define VISFX_VIDEO_STATE	0x800040
#define  VISFX_VIDEO_STATE_LATCH 0x02000000	/* also the 0x24b00c bit; role inferred */
#define VISFX_VIDEO_WRITE_EN	0x24b00c	/* sys region, sti_util op 3 bracket */
#define VISFX_ATTR_UPDATE	0xac1020
#define VISFX_SCAN_WINDOW	0xac1024	/* max(y1 - 2, 0) << 16 | y2 + 2 */
#define VISFX_STEREO_CTRL	0x800048
#define  VISFX_STEREO_ON	0x01000000
#define  VISFX_STEREO_STAGE2	0x02000000	/* role open */
#define  VISFX_STEREO_BIT26	0x04000000
#define VISFX_ATTR_ENTRIES	8
#define VISFX_ATTR_TABLE	0x800300	/* + 4 * index: attribute word */
#define  VISFX_ATTR_IMAGE24_LUT0 0x08000000
#define  VISFX_ATTR_BOOT	0x02000000	/* init_graph: LUT 0, every entry */
#define VISFX_ATTR_DBUF		0x800340	/* + 4 * index: bit 0 = buffer shown */
#define VISFX_ATTR_EXTRA	0x800360

/* 2D raster control */
#define VISFX_ROP		0x921110
#define  VISFX_ROP_ENABLE	0x02000000
#define VISFX_OP_MARK		0x921114
#define  VISFX_OP_BEGIN		0x80000001
#define  VISFX_OP_CLIPBOX	0x80000000
#define VISFX_CLIP_BMAP		0x92113c	/* fbm 2, the clip planes */
#define  VISFX_CLIP_BIT		0x80		/* bit 7 per pixel: 1 = writable */
#define VISFX_BUF_DIST1		0x921194
#define VISFX_FASTCLEAR_MODE	0x9211d8
#define  VISFX_READ_MODE	0x00010000	/* host read back (legoFbToVm) */
#define VISFX_REG_9211E8	0x9211e8

/* 2D command and state */
#define VISFX_CMD		0xa00808
#define  VISFX_CMD_FMT(f)	(((f) & 7) << 24)
#define  VISFX_CMD_SOLID	0x05000880
#define  VISFX_CMD_CLIP_PAINT	0x05020880	/* fill into the clip plane buffer */
#define  VISFX_FMT_IMAGE	0	/* source format codes (X priv 0xc70) */
#define  VISFX_FMT_OVERLAY	2
#define  VISFX_FMT_CONST	5
#define  VISFX_CMD_BUF2		0x00001000
#define VISFX_SRC_FMT		0xa0080c
#define VISFX_PIX_OFFSET	0xa00818	/* y << 16 | x */
#define VISFX_COPY_MASK		0xa0082c
#define VISFX_FG		0xa0083c
#define VISFX_BG		0xa00844
#define VISFX_PMASK		0xa0084c
#define VISFX_CLIP_REC		0xa0086c
#define VISFX_DST_BMAP		0xa008a4
#define VISFX_SRC_BMAP		0xa008a8

/* host transfer */
#define VISFX_BYTE_LANE_W	0xa4303c
#define VISFX_BYTE_LANE_R	0xaa0408
#define  VISFX_LANE_DEFAULT	0x1b1b1b1b
#define  VISFX_LANE_24		0xe4e4e4e4	/* 8 bit overlay uploads (docs/x-2d.md) */
#define VISFX_READBACK_SETUP	0xe00888
#define VISFX_READBACK_MODE	0xa43030	/* 3 on, 2 off (inferred) */
#define VISFX_READBACK_DATA	0xe41480	/* 3D alias of 0xa41480 */
#define VISFX_READBACK_MARKER	0x66666666
#define VISFX_HOST_DATA		0xa60000
#define VISFX_HOST_DATA_SIZE	0x8000	/* bitmap port at 0xa68000 */
#define VISFX_HOST_WRITE	0xac1000	/* row << 16, starts a row */
#define VISFX_HOST_READ		0xac1004	/* row << 16 */
#define VISFX_CLIP_MIN		0xac1050	/* x1 << 16 | y1 */
#define VISFX_CLIP_MAX		0xac1054	/* x2 << 16 | y2, exclusive (inferred) */

/* rectangle / copy engine */
#define VISFX_ENGINE_CTRL	0xb08000
#define VISFX_RECT_DST		0xb3c000	/* x << 16 | y */
#define VISFX_RECT_SIZE		0xb3c008	/* w << 16 | h */
#define VISFX_RECT_SRC		0xb3c010
#define VISFX_START_ALIAS	0xc00		/* slot + 0xc00: store and start */
#define VISFX_RECT_FILL		0xb24800	/* w << 16 | h, start (any height) */
#define VISFX_RECT_BOX		0xb2c800	/* x << 16 | y, then w << 16 | h: start */
#define  VISFX_RECT_BOX_ROWS	0x5f		/* taller boxes: HP's band callback */

/* DMA, byte lanes, misc of setupHardware */
#define VISFX_DMA_600		0xaa0600
#define VISFX_DMA_KICK		0xaa007c	/* (words + 3) << 18 | block offset | 1 */
#define VISFX_DMA_DATA		0xaa0080
#define  VISFX_CMD_DMA_READ	0x00300000

/* ROM inq_conf: crt_configuration[0] = (0x2491a0 & 0x1f) << 25, FX5 if 0x2491c0 bits 31..26 == 1 */
#define VISFX_MEM_CONFIG	0x2491a0
#define VISFX_HW_CONFIG		0x2491c0

/* interrupt block (sys-only region 4, docs/irq-dma.md), bit roles inferred */
#define VISFX_INT_CTRL		0x249000
#define  VISFX_INT_GLOBAL	0x40000000
#define  VISFX_INT_BE_ACTIVE	0x00002000	/* bus error active (FX2/4/6 name) */
#define  VISFX_INT_RESET	0x00000100
#define  VISFX_INT_ENABLES	0x77000c00	/* per source enables */
#define  VISFX_INT_VBLANK_EN	0x04000000
#define  VISFX_INT_PENDING	0x003fc000	/* per source pending, write 1 to clear */
#define  VISFX_INT_VBLANK_PEND	0x00040000
#define  VISFX_INT_EOI		0x00400000
#define VISFX_EIM_ADDR		0x249200
#define VISFX_EIM_DATA		0x249240	/* byte swapped */
#define VISFX_SYS_MIRROR	0x6415e0	/* the ROM mirrors sys region writes here */

#define VISFX_XY(x, y)		(((u32)(x) << 16) | ((u32)(y) & 0xffff))
#define VISFX_YX(x, y)		(((u32)(y) << 16) | ((u32)(x) & 0xffff))

#endif
