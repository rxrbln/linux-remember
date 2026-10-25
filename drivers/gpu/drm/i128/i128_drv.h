/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * Private header of the Number Nine Imagine 128 Series 4 (Revolution IV,
 * T2R4) render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Register layout and programming follow the I-128 Series 4 (SilverHammer)
 * Technical Reference Manual, the GPLGPU Verilog re-implementation of the
 * same core, the xf86-video-i128 X driver and the register sequences
 * verified on a Revolution IV with the t2r4demo tools.
 */

#ifndef __I128_DRV_H__
#define __I128_DRV_H__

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
#include <drm/i128_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#define DRIVER_AUTHOR		"René Rebe"
#define DRIVER_NAME		"i128"
#define DRIVER_DESC		"Number Nine Revolution IV"

#define DRIVER_MAJOR		1
#define DRIVER_MINOR		0
#define DRIVER_PATCHLEVEL	0

#define I128_PCI_VENDOR		0x105d	/* Number Nine Visual Technology */
#define I128_PCI_T2R4		0x5348	/* Imagine 128 Series 4, Revolution IV */

#define I128_MAX_SUBMIT_BOS	65536
#define I128_MAX_SUBMIT_SIZE	(4 * 1024 * 1024)
#define I128_LOCKUP_TIMEOUT	(2 * HZ)
#define I128_MIN_RESERVE	SZ_1M
#define I128_DL_WORD		16	/* bytes of a display list word */
/* Flips not written yet: the X driver draws into none of the last two */
#define I128_FLIP_QUEUE		2

/* Display list staging in system memory */
struct i128_batch {
	u32 *words;		/* ring_size bytes */
	u32 size;		/* bytes */
};

/* Cumulative counters, read from debugfs i128_stats */
struct i128_stats {
	atomic64_t submits;
	atomic64_t batches;
	atomic64_t cmd_bytes;
	atomic64_t ring_bytes;
	atomic64_t triangles;
	atomic64_t submit_ns;
	atomic64_t validate_ns;
	atomic64_t space_wait_ns;
	atomic64_t idle_wait_ns;
	atomic64_t engine_acquires;
	atomic64_t engine_held_ns;
	atomic64_t lockups;
	atomic64_t move_ns;
	atomic64_t moves;
	atomic64_t move_bytes;
	atomic64_t evictions;
	atomic64_t polls;
	atomic64_t mmio_polls;
	atomic64_t flips;
	atomic64_t flip_waits;
	atomic64_t reg_writes;
	atomic64_t reg_skips;
	atomic64_t dma_moves;
	atomic64_t dma_bytes;
};

struct i128_device {
	struct drm_device drm;
	struct ttm_device bdev;

	void __iomem *regs;	/* BAR4: RBASE_G, W, D and I */
	void __iomem *io;	/* BAR5: configuration block */
	resource_size_t fb_base;	/* BAR0: memory window 0 */
	resource_size_t vram_size;
	u16 device_id;

	/*
	 * Host accesses through the memory window while the 3D engine draws
	 * can lock up the engine.  Batches are therefore built in system
	 * memory and copied into the list area in pinned video memory only
	 * while no batch runs; access_lock orders the copy and start against
	 * CPU mappings and the CPU copies of buffer moves.
	 */
	struct i128_bo *ring_bo;
	void __iomem *ring_io;	/* write-combined view */
	u32 ring_gpu;		/* local memory address */
	u32 ring_size;		/* bytes, also the batch size limit */
	u32 wptr;		/* bytes of the batch being built */
	u32 swap;		/* aperture byte swap unit, 0, 2 or 4 */
	struct mutex access_lock;
	struct work_struct start_work;
	bool cpu_mapped;	/* video memory pages mapped since the last start */

	/* Register writes waiting to be packed three per list word */
	u32 pend_reg[3];
	u32 pend_val[3];
	u32 pend_n;
	u32 last_cmd;		/* last CMD value of the batch being built */

	/* Register values the lists of the current submission left */
	u32 shadow[128];
	unsigned long shadow_valid[BITS_TO_LONGS(128)];
	bool trig_3d;		/* a 3D trigger since the last command trigger */

	/* Staging, batch seq lives in batch[seq % nr_batches] until started */
	struct i128_batch *batch;
	u32 nr_batches;

	/* Batch sequence numbers, also the dma_fence seqno: queued batches are
	 * complete in staging, emitted ones handed to the list processor.
	 * Batches run one at a time, the next one starts once the engine idles.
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
	u32 last_dl_adr;
	struct work_struct lockup_work;
	bool dead;		/* the engine did not recover from a lockup */

	/* Host DMA, unknown until tested once video memory is usable */
	enum { I128_DMA_UNTESTED, I128_DMA_OFF, I128_DMA_ON } dma;

	/* Vertical blank counter, drm.event_lock */
	int irq;
	u64 vbl_seq;
	ktime_t vbl_time;
	wait_queue_head_t vbl_queue;
	struct list_head vbl_events;

	/* Status dword the card writes on its idle edges, see i128_dlp.c */
	u32 *bm_status;
	dma_addr_t bm_bus;
	u32 bm_skips;

	struct mutex submit_lock;
	struct i128_stats stats;

	/* DRM master owning the engine for MMIO drawing */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;
	ktime_t engine_since;

	/* Page flips written once their batch retired, fence_lock */
	struct i128_flip {
		u32 addr;	/* scanout address */
		u32 offset;	/* image in the reservation */
		u64 seq;
	} flipq[I128_FLIP_QUEUE];
	u32 flipq_n;
	bool flip_latch;	/* written, maybe not taken at the retrace yet */
	u32 flip_written;	/* image whose address was written last */
	u32 flip_shown;		/* image the display took last */
	u32 flip_size;

	/* Scanout area pinned at the start of video memory */
	struct i128_bo *reserve_bo;
	struct drm_file *reserve_owner;
};

struct i128_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place place;
	u32 domain;
	u32 submit_flags;	/* scratch of the submission holding the lock */
};

struct i128_fence {
	struct dma_fence base;
	struct list_head node;
};

static inline struct i128_device *to_i128_device(struct drm_device *dev)
{
	return container_of(dev, struct i128_device, drm);
}

static inline struct i128_device *bdev_to_i128(struct ttm_device *bdev)
{
	return container_of(bdev, struct i128_device, bdev);
}

static inline struct i128_bo *to_i128_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct i128_bo, tbo.base);
}

static inline struct i128_bo *ttm_to_i128_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct i128_bo, tbo);
}

/* Local memory address of a buffer validated into VRAM */
static inline u32 i128_bo_vram_offset(struct i128_bo *bo)
{
	return bo->tbo.resource->start << PAGE_SHIFT;
}

				/* i128_dlp.c */
int i128_dlp_init(struct i128_device *idev);
void i128_dlp_fini(struct i128_device *idev);
void i128_fence_init(struct i128_device *idev);
void i128_fence_fini(struct i128_device *idev);
bool i128_hw_ready(struct i128_device *idev);
void i128_hw_init(struct i128_device *idev);
void i128_mw_flush(struct i128_device *idev);
u32 i128_aperture_swap(struct i128_device *idev);
int i128_ring_begin(struct i128_device *idev, u32 nwrites);
void i128_ring_reg(struct i128_device *idev, u32 reg, u32 val);
void i128_ring_trigger(struct i128_device *idev, u32 reg, u32 val);
void i128_ring_shadow_reset(struct i128_device *idev);
int i128_ring_kick(struct i128_device *idev);
int i128_wait_idle_locked(struct i128_device *idev);
int i128_wait_running(struct i128_device *idev);
void i128_flip_write(struct i128_device *idev);
bool i128_flip_busy(struct i128_device *idev);
int i128_ring_wait(struct i128_device *idev, u64 seqno);
void i128_start_locked(struct i128_device *idev);
struct dma_fence *i128_fence_create(struct i128_device *idev, u64 seqno);
void i128_stats_init(struct i128_device *idev);

				/* i128_dma.c */
int i128_dma_move(struct ttm_buffer_object *bo, struct ttm_resource *new_mem);

				/* i128_vblank.c */
int i128_irq_init(struct i128_device *idev);
void i128_irq_fini(struct i128_device *idev);
int i128_vblank_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv);

				/* i128_probe.c */
void i128_probe_init(struct i128_device *idev);

				/* i128_ttm.c */
int i128_ttm_init(struct i128_device *idev);
void i128_ttm_fini(struct i128_device *idev);
int i128_bo_create(struct i128_device *idev, u64 size, u32 domain,
		   struct i128_bo **pbo);
int i128_bo_create_pinned(struct i128_device *idev, u64 size, bool top,
			  struct i128_bo **pbo);
void i128_bo_put(struct i128_bo *bo);
void i128_bo_placement(struct i128_bo *bo, u32 domain);
int i128_gem_create_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int i128_gem_mmap_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
int i128_gem_wait_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
int i128_fb_reserve_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int i128_reserve_console(struct i128_device *idev);
void i128_reserve_file_close(struct i128_device *idev,
			     struct drm_file *file_priv);

				/* i128_submit.c */
int i128_submit_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv);
int i128_engine_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv);
void i128_engine_release(struct i128_device *idev, struct drm_file *file_priv);

/* ================================================================
 * Configuration block, I/O BAR5
 */
#define I128_IO_RBASE_G		0x00
#define I128_IO_ID		0x18
#define I128_IO_CONFIG1		0x1c
#	define I128_C1_SFT_RST		(1 << 1)	/* destroys the SGRAM setup */
#	define I128_C1_EG		(1 << 8)
#	define I128_C1_EW		(1 << 9)
#	define I128_C1_ED		(1 << 10)
#	define I128_C1_EI		(1 << 12)
#	define I128_C1_EW0		(1 << 16)
#define I128_IO_CONFIG2		0x20
#define I128_IO_SGRAM		0x24
#define I128_IO_VGA_CTL		0x30
#	define I128_VGA_MUX		(1 << 0)	/* the VGA core owns memory */

#define I128_READ_IO(reg)	ioread32(idev->io + (reg))
#define I128_WRITE_IO(reg, val)	iowrite32(val, idev->io + (reg))

/* ================================================================
 * Register blocks in BAR4
 */
#define I128_RBASE_G		0x0000
#define I128_RBASE_W		0x2000
#define I128_RBASE_D		0x4000
#define I128_RBASE_I		0x8000
#define I128_REGS_SIZE		SZ_64K

#define I128_READ(reg)		readl(idev->regs + (reg))
#define I128_WRITE(reg, val)	writel(val, idev->regs + (reg))

/* CRT controller (RBASE_G), the scanout shown at load */
#define I128_DB_ADR		(I128_RBASE_G + 0x28)
#	define I128_DB_AS		(1u << 31)	/* address not taken yet */
#define I128_DB_PTCH		(I128_RBASE_G + 0x2c)
#define I128_CRT_VAC		(I128_RBASE_G + 0x40)

/* Memory windows (RBASE_W), window 0 maps local memory from 0 for the CPU */
#define I128_MW0_CTRL		(I128_RBASE_W + 0x00)
#	define I128_MW_IDLE		(1 << 8)	/* BSY reads 1 when idle */
#	define I128_MW_HDF_SHIFT	16
#	define I128_MW_HDF_MASK		(7 << 16)
#define I128_MW0_AD		(I128_RBASE_W + 0x04)
#define I128_MW0_SZ		(I128_RBASE_W + 0x08)
#define I128_MW0_ORG		(I128_RBASE_W + 0x10)
#define I128_MW0_MASK		(I128_RBASE_W + 0x24)
#define I128_MWC_FLSH		(I128_RBASE_W + 0x54)

/* ================================================================
 * Drawing engine (RBASE_D), offsets as used by display lists
 */
#define I128_D(reg)		(I128_RBASE_D + (reg))
#define I128_GINTP		(I128_RBASE_I + 0x00)	/* write 0 clears VB, HB */
#	define I128_GINTP_VB		(1 << 0)
#	define I128_GINTP_DD		(1 << 8)
#define I128_GINTM		(I128_RBASE_I + 0x04)
#	define I128_GINTM_VB		(1 << 0)
#	define I128_GINTM_GM		(1 << 16)
#define I128_INT_VCNT		(I128_RBASE_G + 0x20)	/* vblank every n+1 fields */
#define I128_DMA_SRC		(I128_RBASE_I + 0xd0)	/* system address */
#define I128_DMA_DST		(I128_RBASE_I + 0xd4)	/* local address */
#define I128_DMA_CMD		(I128_RBASE_I + 0xd8)	/* qwords, starts */
#	define I128_DMA_PRL_16QW	(2 << 24)
#	define I128_DMA_PIPELINE	(1u << 28)
#	define I128_DMA_IDLE		(1u << 29)

#define I128_INTP		0x000	/* drawing done and clip pending */
#define I128_INTM		0x004	/* and their masks */
#define I128_FLOW		0x008
#	define I128_FLOW_DEB		(1 << 0)
#	define I128_FLOW_MCB		(1 << 1)
#	define I128_FLOW_PRV		(1 << 3)
#	define I128_FLOW_RPB		(1 << 4)
#	define I128_FLOW_BUSY		(I128_FLOW_DEB | I128_FLOW_MCB | \
					 I128_FLOW_PRV | I128_FLOW_RPB)
#define I128_BUSY		0x00c
#define I128_BUF_CTRL		0x020
#	define I128_BC_DSIZE_SHIFT	24
#define I128_DE_SORG		0x028
#define I128_DE_DORG		0x02c
#define I128_DE_TPTCH		0x038
#define I128_DE_ZPTCH		0x03c
#define I128_DE_SPTCH		0x040
#define I128_DE_DPTCH		0x044
#define I128_CMD		0x048
#	define I128_OPC_BITBLT		0x01
#	define I128_OPC_TRIAN_3D	0x09
#	define I128_OPC_TEX_INV		0x0a
#	define I128_CMD_ROP_SHIFT	8
#	define I128_ROP_COPY		0x0c
#	define I128_CMD_STYLE_SOLID	(1 << 16)
#	define I128_CMD_CLP_RECT_IN	(2 << 21)
#define I128_FORE		0x068
#define I128_MASK		0x070
#define I128_CLPTL		0x080
#define I128_CLPBR		0x084
#define I128_XY0		0x088
#define I128_XY1		0x08c	/* 2D trigger */
#define I128_XY2		0x090
#define I128_XY3		0x094
#	define I128_DIR_RL		(1 << 1)
#	define I128_DIR_BT		(1 << 0)
#define I128_LOD_ORG(n)		(0x0d0 + 4 * (n))
#define I128_DL_ADR		0x0f8
#	define I128_DL_PENDING		(1 << 30)
#	define I128_DL_ADDR_MASK	0x01fffff0
#define I128_DL_CNTRL		0x0fc
#	define I128_DL_STP		(1u << 31)
#define I128_DE_ZORG		0x100
#define I128_HITH		0x11c
#define I128_YON		0x120
#define I128_FOG_COL		0x124
#define I128_ALPHA		0x128
#define I128_TEX_BORDER		0x12c
#define I128_KEY_3D_LOW		0x160
#define I128_KEY_3D_HI		0x164
#define I128_ACNTRL		0x16c
#	define I128_AC_SRC_SHIFT	0
#	define I128_AC_DST_SHIFT	4
#	define I128_BLEND_ONE		1
#	define I128_AC_BE		(1 << 10)
#	define I128_AC_ASL		(1 << 24)
#	define I128_AC_AMD		(1 << 25)
#	define I128_AC_DAB		(1 << 26)
#define I128_3D_CTRL		0x170
#	define I128_TC_ZE		(1 << 0)
#	define I128_TC_ZRO		(1 << 1)
#	define I128_TC_ZOP_SHIFT	5
#	define I128_TC_ZOP_MASK		(7 << 5)
#	define I128_CMP_EQUAL		4
#	define I128_TC_CW		(1 << 22)	/* with BCE: cull counter-clockwise */
#	define I128_TC_BCE		(1 << 23)	/* back face culling, clockwise */
#	define I128_TC_SPE		(1 << 25)
#	define I128_TC_FEN		(1 << 27)
#	define I128_TC_ZS		(1 << 30)
#define I128_TEX_CNTRL		0x174
#	define I128_TX_TM		(1 << 0)
#	define I128_TX_MM		(1 << 1)
#	define I128_TX_MLM		(1 << 3)
#	define I128_TX_MLP2		(1 << 10)
#	define I128_TX_TCT		(1 << 30)	/* texture cache tile mode */
#	define I128_TX_MMN_SHIFT	12
#	define I128_TX_MMSIZEX_SHIFT	16
#	define I128_TX_MMSIZEY_SHIFT	20
#	define I128_TX_FMT_SHIFT	24
#define I128_CP(n)		(0x178 + 4 * (n))	/* CP0 .. CP24 */
#	define I128_CP_VERTEX(v)	(1 + 8 * (v))
#	define I128_VC_X		0
#	define I128_VC_Y		1
#	define I128_VC_Z		2
#	define I128_VC_W		3
#	define I128_VC_C		4
#	define I128_VC_S		5
#	define I128_VC_U		6
#	define I128_VC_V		7
#define I128_3D_TRIG		0x1dc

/* User bits of the context and texture registers */
#define I128_CTRL_3D_USER	0x7fffffff	/* all documented bits */
#define I128_TEX_CNTRL_USER	0x800003fc	/* filters, MLM, PM, clamp, UVS */
#define I128_ACNTRL_USER	0x070f07ff	/* blend, AOP, AEN, ASL, AMD, DAB */

#endif
