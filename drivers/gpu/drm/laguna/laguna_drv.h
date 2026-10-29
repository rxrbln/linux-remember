/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * Private header of the Cirrus Logic CL-GD5465 (Laguna3D) render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Register usage traced from the Cirrus Win95 driver v1.70c (CLGDD32.DLL,
 * CLVMD3D.DLL, 546X.VXD), see docs/cl-gd5465 of the remember project, and
 * the xf86-video-cirrus Laguna driver.
 */

#ifndef __LAGUNA_DRV_H__
#define __LAGUNA_DRV_H__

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
#include <drm/laguna_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#define DRIVER_AUTHOR		"René Rebe"
#define DRIVER_NAME		"laguna"
#define DRIVER_DESC		"Cirrus Logic CL-GD5465 3D"

#define DRIVER_MAJOR		1
#define DRIVER_MINOR		0
#define DRIVER_PATCHLEVEL	0

#define PCI_CHIP_GD5465		0x00d6

/*
 * Batches are built as display lists into slots of one coherent buffer, the
 * list processor branches inside it with 24 bit offsets.
 */
#define LG_SLOT_SIZE		SZ_64K
#define LG_SLOTS		4
#define LG_MAX_SUBMIT_BOS	65536
#define LG_MAX_SUBMIT_SIZE	(4 * 1024 * 1024)
#define LG_LOCKUP_TIMEOUT	(2 * HZ)
#define LG_BATCH_PIXELS		(1024 * 1024)	/* ~0.2 s at the slowest fill */

#define LG_MAX_COORD		2048
#define LG_MAX_PITCH		8192	/* texture base X field 0x1fe0 */
#define LG_MAX_TEX_LINE		8191	/* texture base Y field, 16 line units */

struct lg_slot {
	__le32 *cpu;
	u32 offset;		/* from the display list base */
	u32 len;		/* bytes of the batch queued in the slot */
};

struct lg_device {
	struct drm_device drm;
	struct ttm_device bdev;

	void __iomem *mmio;
	resource_size_t fb_base;
	resource_size_t vram_size;	/* installed */
	resource_size_t managed_size;	/* for buffer objects */
	u16 chip;
	u8 rev;
	bool use_dl;

	/* Linear textures in the AGP aperture or, without AGP, a contiguous
	 * PCI memory pool; gtt_size 0 without either
	 */
	struct agp_bridge_data *agp_bridge;
	u32 agp_base;
	void *pool_cpu;
	dma_addr_t pool_bus;
	u64 gtt_size;
	u32 gtt_type;		/* TTM_PL_TT (AGP) or TTM_PL_PRIV (pool) */

	/* Display list memory, LG_SLOTS slots, batch seq lives in seq % LG_SLOTS */
	__le32 *dl_cpu;
	dma_addr_t dl_bus;
	struct lg_slot slot[LG_SLOTS];
	u32 tail;		/* fill of the slot being built */
	u64 tag_base;		/* sequence number of fence tag 0 */
	u64 dl_started;		/* batch the list processor was last started at */
	bool dl_paused;
	u32 pio_render;		/* LG_3D_RENDER of the register path */
	u32 pio_sync;		/* LG_PIO_SYNC_* of the running slot */
	u32 pio_blend_src, pio_blend_dst;	/* 0x40c4 / 0x40c8 of the slot */
	/* Copy of the display list batch running at the last lockup */
	__le32 *hang_list;
	u32 hang_len, hang_word;
	u64 hang_seq;

	/* Batch sequence numbers, also the dma_fence seqno: queued batches are
	 * built, emitted ones handed to the engine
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
	struct work_struct reset_work;

	struct mutex submit_lock;
	bool locked_up;		/* engine did not stop, outstanding work held */

	/* DRM master owning the MMIO engine */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;

	/* Scanout or console area pinned at the start of video memory */
	struct lg_bo *reserve_bo;
	struct drm_file *reserve_owner;
	u32 last_pitch;		/* of the display driver's mode */
};

struct lg_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place place;
	u32 domain;
	u32 align;		/* placement alignment in pages */
	u32 submit_flags;	/* scratch of the submission holding the lock */
};

struct lg_fence {
	struct dma_fence base;
	struct list_head node;
};

static inline struct lg_device *to_lg_device(struct drm_device *dev)
{
	return container_of(dev, struct lg_device, drm);
}

static inline struct lg_device *bdev_to_lg(struct ttm_device *bdev)
{
	return container_of(bdev, struct lg_device, bdev);
}

static inline struct lg_bo *to_lg_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct lg_bo, tbo.base);
}

static inline struct lg_bo *ttm_to_lg_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct lg_bo, tbo);
}

/* Video memory byte offset of a buffer validated into VRAM */
static inline u32 lg_bo_vram_offset(struct lg_bo *bo)
{
	return bo->tbo.resource->start << PAGE_SHIFT;
}

/* Bus address of a buffer validated into the AGP aperture or the pool */
static inline u32 lg_bo_gtt_address(struct lg_device *ldev, struct lg_bo *bo)
{
	return (ldev->agp_bridge ? ldev->agp_base : ldev->pool_bus) +
	       (bo->tbo.resource->start << PAGE_SHIFT);
}

				/* laguna_dma.c */
int lg_dma_init(struct lg_device *ldev);
void lg_dma_fini(struct lg_device *ldev);
void lg_engine_setup(struct lg_device *ldev);
bool lg_engine_intact(struct lg_device *ldev);
void lg_engine_reset(struct lg_device *ldev);
u32 lg_pitch(struct lg_device *ldev);
int lg_emit(struct lg_device *ldev, const u32 *dw, u32 n);
int lg_kick(struct lg_device *ldev);
int lg_wait_idle_locked(struct lg_device *ldev);
void lg_fence_init(struct lg_device *ldev);
void lg_fence_fini(struct lg_device *ldev);
struct dma_fence *lg_fence_create(struct lg_device *ldev, u64 seqno);
void lg_fence_fail_all(struct lg_device *ldev);
void lg_debugfs_init(struct lg_device *ldev);

				/* laguna_ttm.c */
int lg_ttm_init(struct lg_device *ldev);
void lg_ttm_fini(struct lg_device *ldev);
int lg_bo_create(struct lg_device *ldev, u64 size, u32 domain, u32 align,
		 struct lg_bo **pbo);
void lg_bo_put(struct lg_bo *bo);
void lg_bo_placement(struct lg_bo *bo, u32 domain);
int lg_gem_create_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
int lg_gem_mmap_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv);
int lg_gem_wait_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv);
int lg_fb_reserve_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
int lg_reserve_console(struct lg_device *ldev);
void lg_reserve_file_close(struct lg_device *ldev, struct drm_file *file_priv);

				/* laguna_submit.c */
int lg_submit_ioctl(struct drm_device *dev, void *data,
		    struct drm_file *file_priv);
int lg_engine_ioctl(struct drm_device *dev, void *data,
		    struct drm_file *file_priv);
void lg_engine_release(struct lg_device *ldev, struct drm_file *file_priv);

#define LG_READ(reg)		readl(ldev->mmio + (reg))
#define LG_WRITE(reg, val)	writel(val, ldev->mmio + (reg))
#define LG_READ16(reg)		readw(ldev->mmio + (reg))
#define LG_WRITE16(reg, val)	writew(val, ldev->mmio + (reg))
#define LG_READ8(reg)		readb(ldev->mmio + (reg))

/* Display and memory (KMS-NOTES.md) */
#define LG_PAL_STATE		0x00b0
#	define LG_PAL_STATE_SELECT	0x08
#define LG_TEX_PALETTE		0x009c		/* index << 24 | RGB888 */
#define LG_MEM_CONFIG		0x0200		/* bits 2:0 = MB - 1 */

/* 2D engine (2D-NOTES.md) */
#define LG_STATUS		0x0400		/* 16 bit, 0 = idle */
#define LG_CONTROL		0x0402
#	define LG_CONTROL_TILE256	0x0800
#define LG_QFREE		0x0404		/* 8 bit, free queue slots */
#define LG_TILE			0x0407		/* 5:0 tiles per line */
#define LG_OP0_MRDRAM		0x0524		/* y << 16 | x bytes */
#define LG_OP1_MRDRAM		0x0544
#define LG_DRAWDEF		0x0584		/* BLTDEF << 16 | DRAWDEF */
#	define LG_DBD_FILL		0x107000cc
#	define LG_DBD_COPY		0x101000cc
#	define LG_DBD_BLITUP		0x80000000
#define LG_BGCOLOR		0x05e4
#define LG_BITMASK		0x05e8
#define LG_MBLTEXT_EX		0x0720		/* h << 16 | w bytes, starts */

/* 3D engine (3D-NOTES.md) */
#define LG_3D_PARAM		0x4000		/* triangle parameters, 0x40fc command */
#define LG_3D_LINE_STEPS	0x4018		/* 0 before a point */
#define LG_3D_RENDER		0x4104
#	define LG_RENDER_DEPTH_MASK	0x7
#define LG_3D_RT_X		0x4114
#	define LG_RT_X_TEX_LINEAR	0x8000
#define LG_3D_BASE_Y		0x4118		/* Z y << 16 | RT y */
#define LG_3D_TEX_CONTROL	0x4120
#	define LG_TEX_ENABLE		0x00800000
#define LG_3D_TEX_BASE		0x4124		/* (y >> 4) << 20 | x bytes */
#define LG_3D_CLIP_X		0x4160		/* bit 31 | max << 16 */
#define LG_3D_CLIP_Y		0x4164
#define LG_3D_CLIP_MIN		0x4168
#define LG_3D_TEX_LIN_BASE	0x4210		/* bus address & ~0xfff */
#define LG_3D_TEX_LIN_OFFSET	0x4214		/* bus address & 0xfff */
#define LG_3D_TEX_LINEAR	0x4240		/* 1: linear texture addressing */
#define LG_3D_PORT		0x4800

/* Display list processor */
#define LG_DL_BASE		0x4400
#define LG_DL_CONTROL		0x4404		/* 15:8 fence tag, bit 1 pause */
#	define LG_DL_CONTROL_INIT	0x49
#	define LG_DL_CONTROL_PAUSE	0x02
#define LG_DL_4408		0x4408
#define LG_DL_440C		0x440c
#define LG_ENGINE_STATUS	0x4424
#	define LG_ES_BUSY		0x0be0
#	define LG_ES_PORT_BUSY		0x0040
#	define LG_ES_TEX_BUSY		0x02e0
#	define LG_ES_DL_ACTIVE		0x0800
#	define LG_ES_DL_STOPPED	0x1000
#define LG_ENGINE_CLOCK		0x4440
#define LG_DL_START		0x4480
#define LG_DL_TAIL		0x4484

/* Display list words */
#define LG_DL_WRITE3D(reg, n)	(0x18000000 | (((reg) - 0x4000) << 4) | (n))
#define LG_DL_WRITE(base, reg, n) (base | ((((reg) - LG_DL_BASE_OF(base)) / 4) << 8) | (n))
#define LG_DL_WRITE_000		0x28000000
#define LG_DL_WRITE_400		0x28a10000
#define LG_DL_WRITE_4000	0x29400000
#define LG_DL_BASE_OF(base)	((base) == LG_DL_WRITE_4000 ? 0x4000 : \
				 (base) == LG_DL_WRITE_400 ? 0x400 : 0)
#define LG_DL_BRANCH		0x38000000
#define LG_DL_HALT		0x68000000
#define LG_DL_SKIP		0x68800000
#define LG_DL_SLOT		0x6c800000	/* texture slot start, list end; meaning OPEN */
#define LG_DL_WAIT		0x72000000	/* until status & mask == 0 */
#define LG_DL_FENCE		0x88000000
#define LG_DL_DRAW9		0x10800009	/* 9 setup words, the flush draw */
#define LG_PRIM_TEX_INVALIDATE	0x04000000	/* header bit 26, lists with AGP textures */
/* Register path only, never reaches the engine: AGP texture cache flush */
#define LG_PIO_TEX_FLUSH	0x7f000000
/* 0x40c4 / 0x40c8 of the HAL with blending off (CLVMD3D 0xb00b7b42) */
#define LG_BLEND_OFF_SRC	0xdeadbeaf
#define LG_BLEND_OFF_DST	0xbeafdead
/* Register path only: port wait mode of the bound texture (LG_PIO_SYNC_*) */
#define LG_PIO_SYNC		0x7e000000
#define LG_PIO_SYNC_BEFORE	0	/* port drained before each packet */
#define LG_PIO_SYNC_MIPMAP	1	/* after each packet: port, then engine */
#define LG_PIO_SYNC_LINEAR	2	/* after each packet: engine, twice */

#endif
