/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * DEC TGA (21030) / TGA2 (21130) render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#ifndef __TGA_DRV_H__
#define __TGA_DRV_H__

#include <linux/dma-fence.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_print.h>
#include <drm/tga_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#include "tga_regs.h"

#define DRIVER_AUTHOR		"René Rebe"
#define DRIVER_NAME		"tga"
#define DRIVER_DESC		"DEC TGA / TGA2 3D"

#define DRIVER_MAJOR		1
#define DRIVER_MINOR		1
#define DRIVER_PATCHLEVEL	0

#define TGA_MAX_SUBMIT_BOS		65536
#define TGA_MAX_SUBMIT_SIZE		(4 * 1024 * 1024)

struct tga_device {
	struct drm_device drm;
	struct ttm_device bdev;

	void __iomem *regs;		/* core registers, card + 0x100000 */
	void __iomem *fb;		/* video memory, for copy mode stores */
	resource_size_t vram_base;	/* bus address of video memory */
	resource_size_t vram_size;
	u16 chip;
	u8 revision;
	u8 board;			/* TGA_BOARD_* */
	u32 display_cpp;
	u32 display_bpp_bits;		/* MODE / RASTEROP depth bits */

	/* Serialises engine access, the reservation and the engine owner */
	struct mutex submit_lock;
	bool dead;			/* command status never cleared */

	/* DRM master owning the engine */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;

	u32 trap_ring;			/* next TGA2 scan line word slot */

	/* VRAM buffers, whose CPU mappings DMA zaps; faults wait meanwhile */
	struct mutex vram_lock;
	struct list_head vram_bos;
	struct rw_semaphore dma_sem;

	/* Page flips, see tga_flip.c */
	spinlock_t flip_lock;
	wait_queue_head_t flip_queue;
	struct tga_bo *scanout_bo;	/* shown, NULL: the screen at base 0 */
	struct tga_bo *flip_prev_bo;	/* shown before until the flip happens */
	u32 flip_base;
	unsigned int flip_tries;
	bool flip_pending;
	bool flip_irq;			/* end of frame interrupt works */

	/* Submission fences, see tga_fence.c */
	spinlock_t fence_lock;
	struct list_head fence_pending;
	struct delayed_work fence_work;
	u64 fence_context;
	atomic64_t fence_emitted;
	atomic64_t fence_done;

	/* Scanout or console area pinned at the start of video memory */
	struct tga_bo *reserve_bo;
	struct drm_file *reserve_owner;
};

struct tga_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place place;
	u32 domain;
	bool scanout;			/* TGA_GEM_SCANOUT, pinned */
	struct list_head vram_node;	/* tdev->vram_bos while in VRAM */
};

static inline struct tga_device *to_tga(struct drm_device *dev)
{
	return container_of(dev, struct tga_device, drm);
}

static inline struct tga_device *bdev_to_tga(struct ttm_device *bdev)
{
	return container_of(bdev, struct tga_device, bdev);
}

static inline struct tga_bo *to_tga_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct tga_bo, tbo.base);
}

static inline struct tga_bo *ttm_to_tga_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct tga_bo, tbo);
}

/* Video memory offset of a buffer validated into VRAM, as the chip takes it */
static inline u32 tga_bo_vram_offset(struct tga_bo *bo)
{
	return bo->tbo.resource->start << PAGE_SHIFT;
}

static inline bool tga_has_trap(struct tga_device *tdev)
{
	return tdev->chip == TGA_DEV_TGA2 && tdev->revision >= 0x20;
}

/*
 * The vendor orders engine stores with Alpha write barriers (its write
 * buffer merges and reorders); uncached MMIO stores stay in order on x86,
 * where a locked operation per barrier (CPUs without SSE) only costs time
 */
#ifdef CONFIG_X86
#define tga_wmb()	barrier()
#else
#define tga_wmb()	wmb()
#endif

/* Raw stores: the vendor orders them with explicit barriers only */
static inline void tga_write(struct tga_device *tdev, u32 reg, u32 val)
{
	__raw_writel(val, tdev->regs + reg);
}

static inline u32 tga_read(struct tga_device *tdev, u32 reg)
{
	return __raw_readl(tdev->regs + reg);
}

/* 64-bit register pairs (Z values), one quadword store as the vendor does */
static inline void tga_write64(struct tga_device *tdev, u32 reg, u32 lo, u32 hi)
{
#ifdef CONFIG_64BIT
	__raw_writeq(((u64)hi << 32) | lo, tdev->regs + reg);
#else
	__raw_writel(lo, tdev->regs + reg);
	__raw_writel(hi, tdev->regs + reg + 4);
#endif
}

				/* tga_ttm.c */
int tga_ttm_init(struct tga_device *tdev);
void tga_ttm_fini(struct tga_device *tdev);
int tga_bo_create(struct tga_device *tdev, u64 size, u32 domain,
		  struct tga_bo **pbo);
void tga_bo_put(struct tga_bo *bo);
void tga_bo_placement(struct tga_bo *bo, u32 domain);
int tga_gem_create_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
int tga_gem_mmap_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv);
int tga_gem_wait_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv);
int tga_fb_reserve_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
int tga_reserve_console(struct tga_device *tdev);
void tga_reserve_file_close(struct tga_device *tdev, struct drm_file *file_priv);

				/* tga_submit.c */
int tga_submit_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv);
int tga_engine_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv);
void tga_engine_release(struct tga_device *tdev, struct drm_file *file_priv);
int tga_wait_idle(struct tga_device *tdev);
int tga_engine_wait(struct tga_device *tdev, struct drm_file *file_priv);

				/* tga_dma.c */
int tga_dma_ioctl(struct drm_device *dev, void *data,
		  struct drm_file *file_priv);

				/* tga_flip.c */
int tga_flip_init(struct tga_device *tdev, struct pci_dev *pdev);
int tga_flip_base(struct tga_device *tdev, struct tga_bo *bo, u32 offset,
		  u32 *base);
void tga_flip_queue(struct tga_device *tdev, struct tga_bo *bo, u32 base);
void tga_flip_wait(struct tga_device *tdev);
void tga_flip_forget(struct tga_device *tdev, struct tga_bo *bo);

				/* tga_fence.c */
void tga_fence_init(struct tga_device *tdev);
void tga_fence_fini(struct tga_device *tdev);
void tga_fence_process(struct tga_device *tdev);
struct dma_fence *tga_fence_emit(struct tga_device *tdev);
int tga_fence_wait_idle(struct tga_device *tdev, bool intr);
int tga_cpu_access_wait(struct tga_device *tdev, bool intr);

#endif /* __TGA_DRV_H__ */
