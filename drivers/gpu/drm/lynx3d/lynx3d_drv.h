/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Private header of the Silicon Motion Lynx3D / Lynx3DM / Lynx3DM+ render
 * driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Register facts from docs/lynx3d of the remember project (SM722
 * databook, the 2018-2020 test program lynx3d.cxx) and the open
 * xf86-video-siliconmotion driver.
 */

#ifndef __LYNX3D_DRV_H__
#define __LYNX3D_DRV_H__

#include <linux/dma-fence.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/pci.h>
#include <linux/spinlock.h>
#include <linux/timer.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_print.h>
#include <drm/lynx3d_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#define DRIVER_AUTHOR		"René Rebe"
#define DRIVER_NAME		"lynx3d"
#define DRIVER_DESC		"Silicon Motion Lynx3D family 3D"
#define DRIVER_MAJOR		1
#define DRIVER_MINOR		0
#define DRIVER_PATCHLEVEL	0

#define LYNX3D_PCI_VENDOR	0x126f	/* Silicon Motion */

#define LYNX3D_MAX_SUBMIT	(256 * 1024)	/* bytes: register writes under submit_lock */
#define LYNX3D_MAX_SUBMIT_BOS	65536
#define LYNX3D_LOCKUP_TIMEOUT	(2 * HZ)
#define LYNX3D_RECOVER_INTERVAL	(10 * HZ)	/* automatic resets at most this often */
#define LYNX3D_CONSOLE_RESERVE_DIV 2		/* console keeps half of video memory */

/* One PCI id / revision range, gated on everywhere */
struct lynx3d_chip {
	u16 pci_id;
	u8 rev_min, rev_max;
	const char *name;
	u32 chip;		/* LYNX3D_CHIP_* */
	u32 reg_offset;		/* BAR 0 offset of the DPR / VPR / DMA registers */
	u32 vga_offset;		/* MMIO VGA ports, from reg_offset */
	u32 fb_offset;		/* BAR 0 offset of video memory */
	u32 fb_max;		/* aperture bytes for video memory */
	u8 vram_mb[4];		/* SR71 [7:6] */
	u32 vram_extra;		/* bytes added to the table size */
	u8 tex_shift;		/* DPRCC unit, log2 bytes */
	bool cmd2;		/* CMD2, DPR9C, DPRC8 (0720 HAL only) */
	bool flush_0e;		/* 0820 state flush: SR15 bit 6 pulse, DPR0E = 0x000f */
	u8 idle_mask, idle_val, idle_reads;	/* vendor SR16 idle test */
	u8 idle2d_mask, idle2d_val, idle2d_reads;	/* SMDRV 2D wait, also after a flip */
	u32 mem_split;		/* 0820 internal / external memory boundary, 0: none */
	u8 mclk[4][2];		/* SR6A / SR6B of the 3D MCLK per SR83 [1:0] */
	u8 mclk_b0[2];		/* SR83 0 on revisions <= 0xb0 */
	bool burst_3d_off;	/* 0820: SR17 bit 5 off while 3D runs */
	bool dma_capable;	/* vendor bus master path (0720) */
	bool mc;		/* motion compensation by default (0820: OPEN, parameter mc) */
	u32 flip_pending;	/* VPR0C bit set by a flip, cleared at the latch */
	u32 flip_addr_mask;	/* VPR0C address field, 64 bit units */
	bool tex2;		/* texture 2 may be enabled (module parameter tex2), DOC: not on the SM722 */
	bool ogl_vertex;	/* LYNX3D_PARAM_OGL_VERTEX */
	bool tested;
};

/* 3D command state the draw checks need, kept across submissions */
#define LYNX3D_HW_CMD0		0x1
#define LYNX3D_HW_CMD1		0x2
#define LYNX3D_HW_CMD2		0x4

struct lynx3d_hw_state {
	u32 cmd0, cmd1, cmd2;
	u32 known;		/* LYNX3D_HW_*: written by a validated stream */
};

struct lynx3d_flip;
struct lynx3d_dma;
struct lynx3d_mc_dma;

struct lynx3d_device {
	struct drm_device drm;
	struct ttm_device bdev;

	void __iomem *regs;		/* DPR, VPR, bus master registers */
	void __iomem *vga;		/* MMIO VGA ports 0x3c0..0x3df */
	resource_size_t fb_base;
	resource_size_t vram_size;
	const struct lynx3d_chip *chip;
	u8 rev;

	spinlock_t vga_lock;		/* VGA index / data pairs */
	struct lynx3d_bo *scratch_bo;	/* LYNX3D_NO_BO relocations */
	struct lynx3d_hw_state hw;
	u32 caps3d;			/* LYNX3D_CAPS3D_* quirk word */
	bool tex2;			/* LYNX3D_PARAM_TEX2 */
	bool dma_active;		/* LYNX3D_PARAM_DMA: bus master executor */
	bool upload_dma;		/* uploads by host blit DMA (module parameter) */
	bool mc;			/* LYNX3D_PARAM_MC */
	bool mc_dma;			/* MC through the ICMD / IDCT bus masters */
	struct lynx3d_mc_dma *mcd;	/* their buffers, lynx3d_mc.c */
	struct list_head pins;		/* GEM_PIN, submit_lock */
	bool dma_setup;			/* 0x3014 / DPRFC programmed */
	u32 *dma_status;		/* completion dword, NULL without DMA */
	struct lynx3d_dma *dma;		/* buffers, lynx3d_dma.c */
	bool dma_vendor;		/* the vendor HAL would use bus master DMA */
	bool flip_2d_wait;		/* 2D idle before the next engine work */

	/* 3D engine bring up (vendor ContextCreate), submit_lock */
	bool engine3d_on;
	u8 sr66, sr6a, sr6b;		/* as found */
	bool sr17_burst;		/* 0820: SR17 bit 5 set at load */
	bool sr17_known;

	/* Submission sequence numbers, also the dma_fence seqno */
	spinlock_t fence_lock;
	u64 fence_context;
	u64 seq_emitted;
	u64 seq_retired;
	struct list_head fence_list;
	wait_queue_head_t fence_queue;
	struct timer_list fence_timer;	/* lockup detection */
	struct hrtimer poll_timer;	/* completion polling, no interrupt used */
	unsigned long last_progress;
	u8 last_status;
	bool hung;

	/* Engine reset of a hung engine (SR15 abort pulse) */
	struct work_struct recover_work;
	bool recover_auto;
	bool recover_deferred;		/* after the X server releases the engine */
	unsigned long recover_last;
	unsigned int recoveries, recover_failures;

	struct mutex submit_lock;

	/* X server programming the drawing engine itself (2D acceleration) */
	struct drm_file *engine_owner;
	struct pid *engine_owner_tgid;
	wait_queue_head_t engine_queue;

	/* Display areas pinned at the start and the end */
	struct lynx3d_bo *reserve_bo;
	struct lynx3d_bo *reserve_top_bo;
	struct drm_file *reserve_owner;
	u64 reserve_size;
	u64 reserve_top;
	u64 console_top;		/* X driver's area at the end, smi_driver.c */
	bool reserve_lost;

	struct lynx3d_flip *flip;

	struct list_head debugfs_node;	/* devices the debugfs files may name */
	struct dentry *debugfs_recover, *debugfs_dma;
};

struct lynx3d_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place place[2];	/* 0820: below / above the memory split */
	u32 domain;
	u32 submit_flags;	/* scratch of the submission holding the lock */
};

struct lynx3d_fence {
	struct dma_fence base;
	struct lynx3d_device *ldev;
	struct list_head node;
};

static inline struct lynx3d_device *to_lynx3d_device(struct drm_device *dev)
{
	return container_of(dev, struct lynx3d_device, drm);
}

static inline struct lynx3d_device *bdev_to_lynx3d(struct ttm_device *bdev)
{
	return container_of(bdev, struct lynx3d_device, bdev);
}

static inline struct lynx3d_bo *to_lynx3d_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct lynx3d_bo, tbo.base);
}

static inline struct lynx3d_bo *ttm_to_lynx3d_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct lynx3d_bo, tbo);
}

static inline u32 lynx3d_bo_vram_offset(struct lynx3d_bo *bo)
{
	return bo->tbo.resource->start << PAGE_SHIFT;
}

/* ================================================================
 * Registers
 */

/* Register window from chip->reg_offset (lynx3d.h, smi_driver.c SMI_MapMmio) */
#define LYNX3D_REGS_SIZE	0x5000	/* up to the IDCT data port */
#define LYNX3D_VPR		0x0800
#define LYNX3D_VGA_PORTS	0x3c0
#define LYNX3D_VGA_SIZE		0x20

/* MMIO VGA ports, offsets from 0x3c0 */
#define LYNX3D_VGA_SR_INDEX	0x04
#define LYNX3D_VGA_SR_DATA	0x05
#define LYNX3D_VGA_STATUS1	0x1a	/* 0x3da, colour mode */
#	define LYNX3D_STATUS1_VRETRACE	0x08

/* Sequencer (SCR / PDR / GPR) registers */
#define LYNX3D_SR_PCI		0x15
#	define LYNX3D_SR15_3D_ABORT	0x40	/* vendor engine reset / 0820 flush pulse */
#define LYNX3D_SR_STATUS	0x16
#	define LYNX3D_SR16_EMPTY	0x10	/* drawing engine FIFO empty */
#	define LYNX3D_SR16_2D_BUSY	0x08
#	define LYNX3D_SR16_3D_BUSY	0x04
#define LYNX3D_SR_CMD1		0x17
#define LYNX3D_SR_CMD2		0x18
#	define LYNX3D_SR18_LINEAR	0x01
#define LYNX3D_SR_DISABLE	0x21
#	define LYNX3D_SR21_DE_OFF	0x02	/* 2D/3D drawing engine disabled */
#define LYNX3D_SR_FIFO_CTL	0x30	/* bit 0: SR46/47/49 FIFO area (smi_driver.c) */
#define LYNX3D_SR_FIFO_LO	0x46
#define LYNX3D_SR_FIFO_MID	0x47
#define LYNX3D_SR_FIFO_HI	0x49
#define LYNX3D_SR17_BURST	0x20
#define LYNX3D_SR_3D_CTL	0x66	/* bit 0: 3D engine and 3D MCLK off */
#	define LYNX3D_SR66_3D_OFF	0x01
#define LYNX3D_SR_MCLK_NUM	0x6a
#define LYNX3D_SR_MCLK_DEN	0x6b
#define LYNX3D_SR_MCLK_SEL	0x83	/* BIOS: [1:0] 3D MCLK */
#	define LYNX3D_SR17_BUS_MASTER	0x40
#	define LYNX3D_SR17_DMA_KICK	0x60	/* bus master start, burst (vendor kick) */
#define LYNX3D_SR_INT_STATUS	0x1a
#define LYNX3D_SR_INT_MASK2	0x1b
#define LYNX3D_SR_PANEL	0x31	/* bit 2: second display address VPR44 */
#	define LYNX3D_SR31_VPR44	0x04
#define LYNX3D_SR_SCRATCH2	0x71	/* BIOS memory size, [7:6]; 0820 rev 0xa3: bit 7 Caps3D */

/* 2D command / data format half of DPR0C, 16 bit store of the 0820 flush */
#define LYNX3D_2D_CMD16		0x0e
#	define LYNX3D_2D_CMD16_3D	0x000f	/* command function 1111: 3D operation */

/* 2D drawing engine, DPR00-DPR44 (databook chapter 22, smi_xaa.c) */
#define LYNX3D_2D_SRC		0x00	/* x << 16 | y */
#define LYNX3D_2D_DST		0x04
#define LYNX3D_2D_DIM		0x08	/* w << 16 | h */
#define LYNX3D_2D_CTRL		0x0c	/* command << 16 | ROP */
#	define LYNX3D_2D_START		0x80000000
#	define LYNX3D_2D_QUICK_START	0x10000000
#	define LYNX3D_2D_R2L		0x08000000
#	define LYNX3D_2D_ROP_COPY	0x000000cc
#	define LYNX3D_2D_ROP_PAT	0x000000f0
#define LYNX3D_2D_PITCH		0x10	/* dst << 16 | src, pixels */
#define LYNX3D_2D_FG		0x14
#define LYNX3D_2D_FORMAT	0x1c	/* DPR1E << 16 */
#	define LYNX3D_2D_PAT_ORIGIN	0x40000000
#	define LYNX3D_2D_FMT(cpp)	((cpp) == 4 ? 0x00200000 : (cpp) == 2 ? 0x00100000 : 0)
#define LYNX3D_2D_CMP_MASK	0x24
#define LYNX3D_2D_MASK		0x28	/* byte mask << 16 | bit mask */
#define LYNX3D_2D_SCISSOR_L	0x2c
#define LYNX3D_2D_SCISSOR_R	0x30
#define LYNX3D_2D_PAT_LO	0x34
#define LYNX3D_2D_PAT_HI	0x38
#define LYNX3D_2D_WINDOW	0x3c	/* dst << 16 | src window width, pixels */
#define LYNX3D_2D_SRC_BASE	0x40	/* 64 bit units, 20 bits */
#define LYNX3D_2D_DST_BASE	0x44
#define LYNX3D_2D_MAX_X		4096	/* 12 bit X, widths and pitches */
#define LYNX3D_2D_MAX_DIM	4095
#define LYNX3D_2D_MAX_Y		16384	/* 14 bit Y */
#define LYNX3D_2D_MAX_BASE	(1u << 23)	/* 20 bits of 8 bytes */

/* 2D state the kernel packets change, restored for the X server */
#define LYNX3D_2D_SAVE_REGS	{ LYNX3D_2D_PITCH, LYNX3D_2D_FG, LYNX3D_2D_FORMAT, \
				  LYNX3D_2D_CMP_MASK, LYNX3D_2D_MASK, LYNX3D_2D_SCISSOR_L, \
				  LYNX3D_2D_PAT_LO, LYNX3D_2D_PAT_HI, LYNX3D_2D_WINDOW, \
				  LYNX3D_2D_SRC_BASE, LYNX3D_2D_DST_BASE, LYNX3D_2D_CTRL }
#define LYNX3D_2D_NR_SAVE	12

/* 3D (databook chapter 25, uAPI names in lynx3d_drm.h) */
#define LYNX3D_REG_ALPHA_REF	0x09c
#define LYNX3D_REG_DST_CK	0x0a0	/* 0820: colour key low */
#define LYNX3D_REG_CLIP_MAX	0x0b0	/* DPRAC / DPRB0 3D clip (INFERRED) */
#define LYNX3D_REG_TEX2_BLEND	0x0bc
#define LYNX3D_REG_CMP_COLOR	0x0e8
#define LYNX3D_REG_FOG_COLOR	0x0ec
#define LYNX3D_REG_FOG_LUT_LAST	0x4fc

#define LYNX3D_ADDR_LOCAL_MASK	0xc0000000	/* DPRD0 / DPRCC / DPRC0 AGP / PCI bits */
#define LYNX3D_FB_ADDR_MASK	0x003fffff	/* DPRD0 / DPRD4, 8 byte units */
#define LYNX3D_TEX_ADDR_MASK	0x0fffffff	/* DPRCC / DPRC0, chip units */
#define LYNX3D_STRIDES_RSVD	0xf000f000
#define LYNX3D_STRIDE_FB(v)	(((v) >> 16) & 0xfff)
#define LYNX3D_STRIDE_Z(v)	((v) & 0xfff)

#define LYNX3D_CMD0_Z_UPDATE	0x08000000
#define LYNX3D_CMD0_Z_ENABLE	0x04000000
#define LYNX3D_CMD0_MIPMAP	0x02000000
#define LYNX3D_CMD0_TEXTURE	0x01000000
#define LYNX3D_CMD0_TEX_FMT(v)	(((v) >> 8) & 0x7)
#define LYNX3D_CMD0_TEX_LOGW(v)	(((v) >> 4) & 0xf)
#define LYNX3D_CMD0_TEX_LOGH(v)	((v) & 0xf)

#define LYNX3D_CMD1_OGL		0x80000000
#define LYNX3D_CMD1_SETUP_OFF	0x20000000
#define LYNX3D_CMD1_DMA_CTL	0x01800000
#define LYNX3D_CMD1_FB_FMT(v)	(((v) >> 21) & 0x3)
#	define LYNX3D_FB_FMT_8888	2
#define LYNX3D_CMD1_DRAW(v)	((v) & 0x7)
#	define LYNX3D_DRAW_LINE_Y	1
#	define LYNX3D_DRAW_LINE_X	2	/* X / Y swapped by software */
#	define LYNX3D_DRAW_AA_LINE_Y	5
#	define LYNX3D_DRAW_AA_LINE_X	6
#	define LYNX3D_DRAW_RSVD		7

/* Vertex registers, D3D layout (CMD1 bit 31 = 0) */
#define LYNX3D_VTX_BASE		0x100
#define LYNX3D_VTX_STRIDE	0x24
#define LYNX3D_VTX_X		0x00
#define LYNX3D_VTX_Y		0x04
#define LYNX3D_VTX_Z		0x08
#define LYNX3D_VTX_RHW		0x0c
#define LYNX3D_VTX_DIFFUSE	0x10
#define LYNX3D_VTX_SPECULAR	0x14
#define LYNX3D_VTX_S		0x18
#define LYNX3D_VTX_T		0x1c
#define LYNX3D_VTX_GO		0x20
#	define LYNX3D_GO_HW_PERSP_OFF	0x80
#	define LYNX3D_GO_HW_TWO_TEX	0x40
#define LYNX3D_VTX_REG(vs, off)	(LYNX3D_VTX_BASE + LYNX3D_VTX_STRIDE * (vs) + (off))

/* Motion compensation (MC-NOTES.md section 2) */
#define LYNX3D_MC_ICMD_BM	0x1800	/* ICMD bus master: +0 table, +4 status, +8, +c count */
#define LYNX3D_MC_IDCT_BM	0x2000
#define LYNX3D_MC_BM_TABLE	0x00
#define LYNX3D_MC_BM_STATUS	0x04	/* & 0x3ffff == 0x3ffff when done (vendor) */
#define LYNX3D_MC_BM_BLOCK	0x08
#define LYNX3D_MC_BM_COUNT	0x0c	/* 0x80000000 | (bytes / 8 - 1) */
#define LYNX3D_MC_CORE		0x3800
#define LYNX3D_MCR_ENABLE	(LYNX3D_MC_CORE + 0x00)
#define LYNX3D_MCR_Y(s)		(LYNX3D_MC_CORE + 0x04 + 4 * (s))
#define LYNX3D_MCR_UV(s)	(LYNX3D_MC_CORE + 0x14 + 4 * (s))
#define LYNX3D_MCR_PITCH_Y	(LYNX3D_MC_CORE + 0x24)
#define LYNX3D_MCR_PITCH_UV	(LYNX3D_MC_CORE + 0x28)
#define LYNX3D_MC_ICMD_PORT	0x4000
#define LYNX3D_MC_IDCT_PORT	0x4800
#define LYNX3D_MC_PORT_DW	512	/* 2 KB windows */
#define LYNX3D_MC_END		0x20008000	/* vendor batch end store */
#define LYNX3D_SR_DRAM		0x60	/* bit 1 around 0720 rev >= 0xb1 16 MB MC DMA */
#	define LYNX3D_SR60_REFRESH	0x02

/* Video processor */
#define LYNX3D_VPR_START	(LYNX3D_VPR + 0x0c)	/* VPR0C, 64 bit units */
#define LYNX3D_VPR_OFFSET	(LYNX3D_VPR + 0x10)	/* VPR10 [15:0] start address offset */
#define LYNX3D_VPR_START2	(LYNX3D_VPR + 0x44)	/* VPR44 panel / TV address */
#define LYNX3D_IDLE_LIMIT_POLLS	0x100000	/* Caps3D bit 1 poll limit */

/* 2D/3D bus master (databook appendix G), LYNX3D_PARAM_DMA */
#define LYNX3D_DMA_TABLE	0x3000
#define LYNX3D_DMA_ADDR		0x3004
#define LYNX3D_DMA_BLOCK	0x3008
#define LYNX3D_DMA_TOTAL	0x300c
#	define LYNX3D_DMA_GO		0xc0000000	/* enable, physical address mode */
#define LYNX3D_DMA_STATUS	0x3014	/* completion dword bus address */
#define LYNX3D_DMA_BUF_SIZE	0x10000	/* vendor buffer of 16 blocks */
#define LYNX3D_DMA_BLOCK_DW	1024	/* 4 KB block */
#define LYNX3D_DMA_END_BLOCK	0x20000000
#define LYNX3D_DMA_END_BUFFER	0x30000000
#define LYNX3D_DMA_SENTINEL	0x5aa55aa5
#define LYNX3D_DMA_BUSY		0xa5	/* status low byte while running */
#define LYNX3D_REG_TEST		0x0fc	/* DPRFC, kernel only */
#	define LYNX3D_DPRFC_STATUS_HI	0x00002000	/* status address bit 31 */
#	define LYNX3D_DPRFC_FLIP	0x00080000	/* rev >= 0xb1 DMA flip toggle */

#define LYNX3D_READ(reg)	readl(ldev->regs + (reg))
#define LYNX3D_WRITE(reg, val)	writel(val, ldev->regs + (reg))

/*
 * Index / data pairs restore the index: the X server uses the same ports
 * (cursor, mode set) without knowing of the kernel's accesses.
 */
static inline u8 lynx3d_sr_read(struct lynx3d_device *ldev, u8 index)
{
	unsigned long flags;
	u8 old, v;

	spin_lock_irqsave(&ldev->vga_lock, flags);
	old = readb(ldev->vga + LYNX3D_VGA_SR_INDEX);
	writeb(index, ldev->vga + LYNX3D_VGA_SR_INDEX);
	v = readb(ldev->vga + LYNX3D_VGA_SR_DATA);
	writeb(old, ldev->vga + LYNX3D_VGA_SR_INDEX);
	spin_unlock_irqrestore(&ldev->vga_lock, flags);
	return v;
}

static inline void lynx3d_sr_write(struct lynx3d_device *ldev, u8 index, u8 val)
{
	unsigned long flags;
	u8 old;

	spin_lock_irqsave(&ldev->vga_lock, flags);
	old = readb(ldev->vga + LYNX3D_VGA_SR_INDEX);
	writeb(index, ldev->vga + LYNX3D_VGA_SR_INDEX);
	writeb(val, ldev->vga + LYNX3D_VGA_SR_DATA);
	writeb(old, ldev->vga + LYNX3D_VGA_SR_INDEX);
	spin_unlock_irqrestore(&ldev->vga_lock, flags);
}

static inline u8 lynx3d_status(struct lynx3d_device *ldev)
{
	return lynx3d_sr_read(ldev, LYNX3D_SR_STATUS);
}

/* The vendor's idle test: 0720 SR16 bits 3:2 clear on three reads in a
 * row, 0820 (SR16 & 0x1c) == 0x10
 */
/* A DMA buffer is running (status low byte 0xa5) */
static inline bool lynx3d_dma_busy(struct lynx3d_device *ldev)
{
	u32 *status = READ_ONCE(ldev->dma_status);

	return status && (READ_ONCE(*status) & 0xff) == LYNX3D_DMA_BUSY;
}

static inline bool lynx3d_hw_idle(struct lynx3d_device *ldev)
{
	const struct lynx3d_chip *chip = ldev->chip;
	unsigned int i;

	if (lynx3d_dma_busy(ldev))
		return false;
	for (i = 0; i < chip->idle_reads; i++)
		if ((lynx3d_status(ldev) & chip->idle_mask) != chip->idle_val)
			return false;
	return true;
}

				/* lynx3d_chip.c */
const struct lynx3d_chip *lynx3d_chip_lookup(u16 pci_id, u8 rev);
u64 lynx3d_chip_vram(const struct lynx3d_chip *chip, u8 sr71);
u32 lynx3d_chip_caps3d(const struct lynx3d_chip *chip, u8 rev, u8 sr71);
void lynx3d_chip_mclk(const struct lynx3d_chip *chip, u8 rev, u32 caps3d, u8 sr83,
		      u8 *num, u8 *den);
bool lynx3d_chip_dma(const struct lynx3d_chip *chip, u8 rev, u32 caps3d, bool agp);

				/* lynx3d_fence.c */
int lynx3d_fence_init(struct lynx3d_device *ldev);
void lynx3d_fence_fini(struct lynx3d_device *ldev);
int lynx3d_engine_ready(struct lynx3d_device *ldev);
bool lynx3d_mmio_alive(struct lynx3d_device *ldev);
int lynx3d_wait_hw_idle(struct lynx3d_device *ldev, const char *what);
void lynx3d_abort_pulse(struct lynx3d_device *ldev);
int lynx3d_wait_state_idle(struct lynx3d_device *ldev);
int lynx3d_wait_2d_idle(struct lynx3d_device *ldev);
int lynx3d_3d_enable(struct lynx3d_device *ldev);
void lynx3d_3d_disable(struct lynx3d_device *ldev);
void lynx3d_burst_probe(struct lynx3d_device *ldev);
int lynx3d_wait_idle_locked(struct lynx3d_device *ldev);
void lynx3d_fence_process(struct lynx3d_device *ldev);
struct lynx3d_fence *lynx3d_fence_alloc(void);
struct dma_fence *lynx3d_fence_publish(struct lynx3d_device *ldev,
				       struct lynx3d_fence *f, u64 seqno);
void lynx3d_mark_hung(struct lynx3d_device *ldev);
int lynx3d_seq_wait(struct lynx3d_device *ldev, u64 seqno, bool intr,
		    long timeout);
int lynx3d_wait_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv);
int lynx3d_engine_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
void lynx3d_engine_file_close(struct lynx3d_device *ldev,
			      struct drm_file *file_priv);
int lynx3d_engine_wait(struct lynx3d_device *ldev, struct drm_file *file_priv);
int lynx3d_recover_locked(struct lynx3d_device *ldev, const char *why);
void lynx3d_engine_dump(struct lynx3d_device *ldev, struct drm_printer *p);
void lynx3d_regs_dump(struct lynx3d_device *ldev, struct drm_printer *p);

				/* lynx3d_dma.c */
int lynx3d_dma_enable(struct lynx3d_device *ldev, bool on);
void lynx3d_dma_setup(struct lynx3d_device *ldev);
void lynx3d_dma_stop(struct lynx3d_device *ldev);
int lynx3d_dma_wait(struct lynx3d_device *ldev);
int lynx3d_dma_kick(struct lynx3d_device *ldev, u32 ndw);
u32 *lynx3d_dma_buffer(struct lynx3d_device *ldev);
void lynx3d_dma_flip(struct lynx3d_device *ldev);

				/* lynx3d_mc.c */
int lynx3d_mc_dma_enable(struct lynx3d_device *ldev, bool on);

				/* lynx3d_ttm.c */
int lynx3d_ttm_init(struct lynx3d_device *ldev);
void lynx3d_ttm_fini(struct lynx3d_device *ldev);
int lynx3d_bo_create(struct lynx3d_device *ldev, u64 size, u32 domain,
		     struct lynx3d_bo **pbo);
int lynx3d_bo_create_pinned(struct lynx3d_device *ldev, u64 start, u64 size,
			    struct lynx3d_bo **pbo);
void lynx3d_bo_put(struct lynx3d_bo *bo);
void lynx3d_bo_placement(struct lynx3d_bo *bo, u32 domain);
int lynx3d_gem_create_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv);
int lynx3d_gem_mmap_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int lynx3d_gem_wait_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int lynx3d_fb_reserve_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv);
int lynx3d_reserve_console(struct lynx3d_device *ldev, u64 top);
void lynx3d_reserve_release(struct lynx3d_device *ldev);
void lynx3d_reserve_file_close(struct lynx3d_device *ldev,
			       struct drm_file *file_priv);
u64 lynx3d_vram_avail(struct lynx3d_device *ldev);
int lynx3d_gem_pin_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
void lynx3d_pin_file_close(struct lynx3d_device *ldev, struct drm_file *file_priv);

				/* lynx3d_flip.c */
int lynx3d_flip_init(struct lynx3d_device *ldev);
void lynx3d_flip_fini(struct lynx3d_device *ldev);
int lynx3d_flip_restore_locked(struct lynx3d_device *ldev);
int lynx3d_flip_wait_write(struct lynx3d_device *ldev, struct lynx3d_bo *bo,
			   bool nowait);
int lynx3d_scanout_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
void lynx3d_flip_file_close(struct lynx3d_device *ldev, struct drm_file *file_priv);

				/* lynx3d_submit.c */
int lynx3d_submit_open(struct drm_file *file_priv);
void lynx3d_submit_close(struct drm_file *file_priv);
int lynx3d_submit_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);

#endif
