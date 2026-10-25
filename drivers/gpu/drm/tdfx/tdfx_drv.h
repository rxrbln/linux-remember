/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * Private header of the 3dfx Voodoo Banshee/Voodoo3/Voodoo4/5 render driver.
 *
 * Copyright 2000 VA Linux Systems, Inc., Sunnyvale, California.
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Register layout and command FIFO programming follow the Glide3 h3/h5
 * sources, the xf86-video-tdfx X driver and the tdfxfb frame buffer driver.
 */

#ifndef __TDFX_DRV_H__
#define __TDFX_DRV_H__

#include <linux/agp_backend.h>
#include <linux/dma-fence.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/pci.h>
#include <linux/timer.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_print.h>
#include <drm/tdfx_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#define DRIVER_AUTHOR		"René Rebe"
#define DRIVER_NAME		"tdfx"
#define DRIVER_DESC		"3dfx Banshee/Voodoo3/Voodoo4/5"

#define DRIVER_MAJOR		2
#define DRIVER_MINOR		1
#define DRIVER_PATCHLEVEL	0

/* PCI device ids, as used by the X driver */
#define TDFX_PCI_BANSHEE	0x0003
#define TDFX_PCI_VELOCITY	0x0004
#define TDFX_PCI_VOODOO3	0x0005
#define TDFX_PCI_VOODOO4	0x0007
#define TDFX_PCI_VOODOO5	0x0009

#define TDFX_MMIO_SIZE		SZ_4M	/* I/O, CMD/AGP, 2D and 3D registers */
#define TDFX_MAX_SUBMIT_BOS	65536
#define TDFX_MAX_SUBMIT_SIZE	(4 * 1024 * 1024)
#define TDFX_LOCKUP_TIMEOUT	(2 * HZ)
#define TDFX_MIN_RESERVE	SZ_1M	/* keeps texture base addresses positive */

/* Words of the jump at the end of the ring, AGP jumps take two */
#define TDFX_JMP_DW		2
#define TDFX_MARKER_DW		4	/* nopCMD and userIntrCMD ending a batch */

struct tdfx_batch {
	u32 start;		/* ring dword offset */
	u32 end;		/* ring dword offset after the batch */
	u32 ndw;		/* words to bump, including a wrap jump */
};

/* Cumulative counters, read from debugfs tdfx_stats */
struct tdfx_stats {
	atomic64_t submits;
	atomic64_t batches;
	atomic64_t cmd_bytes;
	atomic64_t ring_bytes;
	atomic64_t submit_ns;
	atomic64_t validate_ns;
	atomic64_t space_wait_ns;
	atomic64_t idle_wait_ns;
	atomic64_t engine_acquires;
	atomic64_t engine_held_ns;
	atomic64_t resets;
	atomic64_t move_ns;
	atomic64_t moves;
	atomic64_t move_bytes;
	atomic64_t evictions;
	atomic64_t irqs;
};

struct tdfx_device {
	struct drm_device drm;
	struct ttm_device bdev;

	void __iomem *mmio;
	resource_size_t fb_base;
	resource_size_t vram_size;
	u16 device_id;
	u8 chip;		/* TDFX_CHIP_* */
	u8 num_tmus;
	u8 num_chips;

	/* Command FIFO ring in pinned video memory or AGP memory */
	struct tdfx_bo *ring_bo;
	void __iomem *ring_io;	/* write-combined VRAM view */
	__le32 *ring_cpu;	/* AGP view */
	u32 ring_gpu;		/* address programmed into the FIFO */
	u32 ring_dw;		/* size in dwords */
	bool ring_agp;
	bool fifo_installed;	/* our ring is in cmdFifo0 */
	u32 wptr;		/* next dword to write */
	u32 batch_start;	/* first dword of the batch being built */
	u32 batch_ndw;
	u32 swizzle;		/* TDFX_SWIZZLE_* of the aperture */

	/* Queued batches, batch seq lives in batch[seq % nr_batches] */
	struct tdfx_batch *batch;
	u32 nr_batches;

	/* Batch sequence numbers, also the dma_fence seqno: queued batches are
	 * complete in the ring, emitted ones bumped to the FIFO.  Batches run
	 * one at a time, the next one starts once the engine idles.
	 */
	spinlock_t fence_lock;
	u64 fence_context;
	u64 seq_queued;
	u64 seq_emitted;
	u64 seq_retired;
	struct list_head fence_list;
	wait_queue_head_t fence_queue;
	struct timer_list fence_timer;	/* lockup detection */
	struct hrtimer poll_timer;	/* polls for batch completion */
	unsigned long last_progress;
	u32 last_rdptr;
	struct work_struct reset_work;

	/* Batches end with a USERINTERRUPT tagged with their seqno */
	int irq;		/* PCI interrupt, 0 when polling */
	bool irq_fence;
	u8 irq_tag;		/* tag of the last user interrupt */

	struct mutex submit_lock;
	struct tdfx_stats stats;

	/* DRM master owning the engine, with its own command FIFO */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;
	ktime_t engine_since;

	/* Scanout or console area pinned at the start of video memory */
	struct tdfx_bo *reserve_bo;
	atomic64_t pinned_size;		/* bytes of pinned video memory */
	struct drm_file *reserve_owner;

	/* AGP command FIFO */
	struct agp_bridge_data *agp_bridge;
	struct agp_memory *agp_mem;
};

struct tdfx_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place place;
	u32 domain;
	u32 submit_flags;	/* scratch of the submission holding the lock */
	bool scanout;		/* pinned, may be shown by TDFX_PKT_FLIP */
	bool topdown;		/* TDFX_GEM_TOPDOWN */
};

struct tdfx_fence {
	struct dma_fence base;
	struct list_head node;
};

static inline struct tdfx_device *to_tdfx_device(struct drm_device *dev)
{
	return container_of(dev, struct tdfx_device, drm);
}

static inline struct tdfx_device *bdev_to_tdfx(struct ttm_device *bdev)
{
	return container_of(bdev, struct tdfx_device, bdev);
}

static inline struct tdfx_bo *to_tdfx_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct tdfx_bo, tbo.base);
}

static inline struct tdfx_bo *ttm_to_tdfx_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct tdfx_bo, tbo);
}

/* Video memory address of a buffer validated into VRAM */
static inline u32 tdfx_bo_vram_offset(struct tdfx_bo *bo)
{
	return bo->tbo.resource->start << PAGE_SHIFT;
}

static inline bool tdfx_is_napalm(struct tdfx_device *tdev)
{
	return tdev->chip == TDFX_CHIP_VSA100;
}

				/* tdfx_fifo.c */
int tdfx_fifo_init(struct tdfx_device *tdev);
void tdfx_fifo_fini(struct tdfx_device *tdev);
void tdfx_irq_init(struct tdfx_device *tdev);
void tdfx_irq_fini(struct tdfx_device *tdev);
void tdfx_fence_init(struct tdfx_device *tdev);
void tdfx_fence_fini(struct tdfx_device *tdev);
int tdfx_ring_begin(struct tdfx_device *tdev, u32 ndw);
void tdfx_ring_write(struct tdfx_device *tdev, const u32 *data, u32 ndw);
int tdfx_ring_kick(struct tdfx_device *tdev);
int tdfx_wait_idle_locked(struct tdfx_device *tdev);
void tdfx_engine_reset(struct tdfx_device *tdev);
void tdfx_fifo_uninstall(struct tdfx_device *tdev);
struct dma_fence *tdfx_fence_create(struct tdfx_device *tdev, u64 seqno);
u32 tdfx_aperture_swizzle(struct tdfx_device *tdev);
void tdfx_check_lfb_tiling(struct tdfx_device *tdev);
void tdfx_stats_init(struct tdfx_device *tdev);

				/* tdfx_ttm.c */
int tdfx_ttm_init(struct tdfx_device *tdev);
void tdfx_ttm_fini(struct tdfx_device *tdev);
int tdfx_bo_create(struct tdfx_device *tdev, u64 size, u32 domain,
		   struct tdfx_bo **pbo);
int tdfx_bo_create_pinned(struct tdfx_device *tdev, u64 size, bool top,
			  struct tdfx_bo **pbo);
void tdfx_bo_put(struct tdfx_bo *bo);
void tdfx_bo_placement(struct tdfx_bo *bo, u32 domain);
int tdfx_gem_create_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int tdfx_gem_mmap_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
int tdfx_gem_wait_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
int tdfx_fb_reserve_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int tdfx_reserve_console(struct tdfx_device *tdev);
void tdfx_reserve_file_close(struct tdfx_device *tdev,
			     struct drm_file *file_priv);

				/* tdfx_submit.c */
int tdfx_submit_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv);
int tdfx_engine_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv);
void tdfx_engine_release(struct tdfx_device *tdev, struct drm_file *file_priv);

#define TDFX_READ(reg)		readl(tdev->mmio + (reg))
#define TDFX_WRITE(reg, val)	writel(val, tdev->mmio + (reg))

/* ================================================================
 * I/O registers (memBase0 + 0)
 */
#define TDFX_STATUS		0x000
#	define TDFX_STATUS_FIFOLEVEL	0x3f
#	define TDFX_STATUS_BUSY		(1 << 9)
#define TDFX_PCIINIT0		0x004
#define TDFX_LFBMEMORYCONFIG	0x00c
#	define TDFX_LFB_TILE_BEGIN_LO	0x1fff
#	define TDFX_LFB_TILE_BEGIN_HI_SHIFT 23	/* VSA-100 page bits 14:13 */
#define TDFX_MISCINIT0		0x010
#	define TDFX_MISC0_GRX_RESET	(1 << 0)
#	define TDFX_MISC0_FBI_FIFO_RESET (1 << 1)
#	define TDFX_MISC0_2D_RESET	(1 << 5)
#	define TDFX_MISC0_LFB_BYTE_SWIZZLE (1 << 30)
#	define TDFX_MISC0_LFB_WORD_SWIZZLE (1u << 31)
#define TDFX_MISCINIT1		0x014
#	define TDFX_MISC1_CMDSTREAM_RESET (1 << 19)
#define TDFX_DRAMINIT0		0x018
#	define TDFX_DRAMINIT0_SGRAM_NUM	(1 << 26)
#	define TDFX_DRAMINIT0_SGRAM_TYPE (1 << 27)
#	define TDFX_DRAMINIT0_SGRAM_TYPE_MASK (7 << 27)
#	define TDFX_DRAMINIT0_SGRAM_TYPE_SHIFT 27
#define TDFX_DRAMINIT1		0x01c
#	define TDFX_DRAMINIT1_MEM_SDRAM	(1 << 30)
#define TDFX_VIDPROCCFG		0x05c
#	define TDFX_VIDCFG_DESK_ENABLE	(1 << 7)
#	define TDFX_VIDCFG_DESK_TILED	(1 << 24)
#	define TDFX_VIDCFG_2X_MODE	(1 << 26)
#define TDFX_VIDSCREENSIZE	0x098
#define TDFX_VIDDESKSTART	0x0e4
#define TDFX_VIDDESKSTRIDE	0x0e8

/* 3D registers (memBase0 + 0x200000), dword indices */
#define TDFX_3D_REG(r)		(0x200000 + (r) * 4)
#define TDFX_INTRCTRL		TDFX_3D_REG(0x001)
#	define TDFX_INTR_USER_EN	(1 << 5)
#	define TDFX_INTR_USER		(1 << 11)
#	define TDFX_INTR_TAG_SHIFT	12
#	define TDFX_INTR_ENABLES	(0x3f | (3 << 20))
#	define TDFX_INTR_PCI_CLEAR	(1u << 31)

/* ================================================================
 * Command FIFO registers (memBase0 + 0x80000)
 */
#define TDFX_CMDFIFO0		0x080020
#define TDFX_FIFO_BASEADDR	0x00
#define TDFX_FIFO_BASESIZE	0x04
#	define TDFX_FIFO_ENABLE		(1 << 8)
#	define TDFX_FIFO_AGP		(1 << 9)
#	define TDFX_FIFO_DISABLE_HOLES	(1 << 10)
#define TDFX_FIFO_BUMP		0x08
#	define TDFX_FIFO_BUMP_MAX	0xffff
#define TDFX_FIFO_RDPTRL	0x0c
#define TDFX_FIFO_RDPTRH	0x10
#define TDFX_FIFO_AMIN		0x14
#define TDFX_FIFO_AMAX		0x1c
#define TDFX_FIFO_DEPTH		0x24
#define TDFX_FIFO_HOLECNT	0x28
#define TDFX_CMDFIFO_THRESH	0x080080

/* ================================================================
 * Command FIFO packets
 */
#define TDFX_PKT_TYPE_MASK	0x7
#define TDFX_CP_PKT0		0
#define TDFX_CP_PKT1		1
#define TDFX_CP_PKT2		2
#define TDFX_CP_PKT3		3
#define TDFX_CP_PKT4		4

#define TDFX_PKT0_JMP_LOCAL	((3 << 3) | TDFX_CP_PKT0)
#define TDFX_PKT0_JMP_AGP	((4 << 3) | TDFX_CP_PKT0)
#define TDFX_PKT0_ADDR_SHIFT	6

/* Type 1 and 4: register number in bits 10:3, chip field in bits 13:11 */
#define TDFX_PKT_REG(hdr)	(((hdr) >> 3) & 0xff)
#define TDFX_PKT_CHIP(hdr)	(((hdr) >> 11) & 0x7)
#define TDFX_PKT_2D		(1 << 14)
#define TDFX_PKT1_INC		(1 << 15)
#define TDFX_PKT1_NWORDS(hdr)	((hdr) >> 16)
#define TDFX_PKT4_MASK(hdr)	(((hdr) >> 15) & 0x3fff)
#define TDFX_PKT4_BOGUS		(7u << 29)

/* Type 3: triangle setup data */
#define TDFX_PKT3_CMD(hdr)	(((hdr) >> 3) & 0x7)
#	define TDFX_PKT3_BDDBDD		0
#	define TDFX_PKT3_BDDDDD		1
#	define TDFX_PKT3_DDDDDD		2
#define TDFX_PKT3_NVERTEX(hdr)	(((hdr) >> 6) & 0xf)
#define TDFX_PKT3_PMASK(hdr)	(((hdr) >> 10) & 0xfff)
#define TDFX_PKT3_RESERVED	((3u << 26) | (7u << 29))
#define TDFX_PKT3_PACKEDCOLOR	(1 << 28)

/* Packet 3 parameter mask, as sSetupMode */
#define TDFX_SETUP_RGB		(1 << 0)
#define TDFX_SETUP_A		(1 << 1)
#define TDFX_SETUP_Z		(1 << 2)
#define TDFX_SETUP_WFBI		(1 << 3)
#define TDFX_SETUP_W0		(1 << 4)
#define TDFX_SETUP_ST0		(1 << 5)
#define TDFX_SETUP_W1		(1 << 6)
#define TDFX_SETUP_ST1		(1 << 7)

/* Type 2: masked writes to the 2D registers starting at clip0min */
#define TDFX_PKT2_SHIFT		3
#define TDFX_2D_CLIP0MIN	(1 << 0)
#define TDFX_2D_CLIP0MAX	(1 << 1)
#define TDFX_2D_DSTBASEADDR	(1 << 2)
#define TDFX_2D_DSTFORMAT	(1 << 3)
#define TDFX_2D_SRCCOLORKEYMIN	(1 << 4)
#define TDFX_2D_SRCCOLORKEYMAX	(1 << 5)
#define TDFX_2D_DSTCOLORKEYMIN	(1 << 6)
#define TDFX_2D_DSTCOLORKEYMAX	(1 << 7)
#define TDFX_2D_ROP		(1 << 10)
#define TDFX_2D_SRCBASEADDR	(1 << 11)
#define TDFX_2D_COMMANDEXTRA	(1 << 12)
#define TDFX_2D_SRCFORMAT	(1 << 19)
#define TDFX_2D_SRCXY		(1 << 21)
#define TDFX_2D_DSTSIZE		(1 << 24)
#define TDFX_2D_DSTXY		(1 << 25)
#define TDFX_2D_COMMAND		(1 << 26)

/* 2D command register */
#define TDFX_2D_CMD_NOP		0x0
#define TDFX_2D_CMD_BLT		0x1
#define TDFX_2D_CMD_GO		(1 << 8)
#define TDFX_2D_CMD_XRL		(1 << 14)	/* right to left */
#define TDFX_2D_CMD_YBT		(1 << 15)	/* bottom to top */
#define TDFX_2D_CMD_ROP_SHIFT	24
#define TDFX_2D_ROP_SRC		0xcc
#define TDFX_2D_FMT_SHIFT	16
#define TDFX_2D_MAX_COORD	4096		/* 12 bit clip registers */
#define TDFX_2D_MAX_PITCH	0x3fff

/* ================================================================
 * 3D register bits validated by the submission checker
 */
#define TDFX_3D_NREGS		0x100

/* Buffer swaps through the video overlay, kernel written only (spec 8.19) */
#define TDFX_REG_SWAPBUFFERCMD	0x04a
#	define TDFX_SWAP_VSYNC		(1 << 0)
#	define TDFX_SWAP_INTERVAL_SHIFT	1
#define TDFX_REG_LEFTOVERLAYBUF	0x094
#define TDFX_REG_USERINTRCMD	0x04f	/* spec 8.32 */
#	define TDFX_USERINTR_TAG_SHIFT	2

#define TDFX_FBZCP_TEXTUREMAP	(1 << 27)

#define TDFX_FBZ_RECTCLIP	(1 << 0)
#define TDFX_FBZ_DEPTHBUFFER	(1 << 4)
#define TDFX_FBZ_RGBWRMASK	(1 << 9)
#define TDFX_FBZ_ZAWRMASK	(1 << 10)
#define TDFX_FBZ_ALPHAMASK	(1 << 13)
#define TDFX_FBZ_YORIGIN	(1 << 17)
#define TDFX_FBZ_ALPHABUFFER	(1 << 18)

#define TDFX_RM_3D_MODE		(3 << 0)
#	define TDFX_RM_32BPP		(2 << 0)
#define TDFX_RM_YORIGIN		((1 << 2) | (0xfff << 3))
#define TDFX_RM_GUARDBAND	(1 << 21)

#define TDFX_STENCIL_ENABLE	(1 << 24)

#define TDFX_CM_2PPC		(1 << 29)

#define TDFX_BUFFER_STRIDE	0x3fff
#define TDFX_BUFFER_ADDR_MASK	0x3ffffff

#define TDFX_TM_FORMAT_SHIFT	8
#define TDFX_TM_FORMAT		(0xf << 8)
#define TDFX_TM_COMPRESSED	(1u << 31)

#define TDFX_TLOD_LODMIN(v)	((v) & 0x3f)
#define TDFX_TLOD_LODMAX(v)	(((v) >> 6) & 0x3f)
#define TDFX_TLOD_ODD		(1 << 18)
#define TDFX_TLOD_TSPLIT	(1 << 19)
#define TDFX_TLOD_S_WIDER	(1 << 20)
#define TDFX_TLOD_ASPECT(v)	(((v) >> 21) & 3)
#define TDFX_TLOD_MULTIBASE	(1 << 24)
#define TDFX_TLOD_TBIG		(1 << 30)

#define TDFX_TEXBASE_ADDR	(0x1fffff << 4)	/* bits 24:4 */
#define TDFX_TEXBASE_HI		(1 << 1)	/* address bit 25 */

#define TDFX_FASTFILL_NODITHER	(1 << 0)

#endif
