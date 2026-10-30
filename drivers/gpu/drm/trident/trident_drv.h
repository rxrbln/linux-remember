/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * Trident 3DImage 9750/9850 render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#ifndef __TRIDENT_DRV_H__
#define __TRIDENT_DRV_H__

#include <linux/dma-fence.h>
#include <linux/workqueue.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/wait.h>

#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_print.h>
#include <drm/trident_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#include "trident_regs.h"

#define DRIVER_AUTHOR		"René Rebe"
#define DRIVER_NAME		"trident"
#define DRIVER_DESC		"Trident 3DImage 3D"

#define DRIVER_MAJOR		1
#define DRIVER_MINOR		0
#define DRIVER_PATCHLEVEL	0

#define TRIDENT_MAX_SUBMIT_BOS		65536
#define TRIDENT_MAX_SUBMIT_SIZE		(4 * 1024 * 1024)
#define TRIDENT_MAX_COORD		2048
#define TRIDENT_MAX_PITCH_PX		4096
/* 256 texels per side: larger ones address wrong (tools/gl-texsize-test.c),
 * the vendor scales them down to 256 */
#define TRIDENT_MAX_TEX_LOG2		8

/* Command list in bus memory, see trident_cmd.c */
struct trident_cmd {
	__le32 *cpu;			/* NULL: direct MMIO writes */
	dma_addr_t bus;
	u32 size;			/* dwords */
	u32 pos;			/* dwords written */
	u32 hdr;			/* open record, U32_MAX if none */
	u32 count;			/* data dwords of the open record */
	u32 next;			/* register index continuing it */
};

struct trident_device {
	struct drm_device drm;
	struct ttm_device bdev;

	void __iomem *mmio;		/* BAR1: VGA + graphics engine */
	resource_size_t fb_base;	/* BAR0 */
	resource_size_t vram_size;	/* installed */
	resource_size_t managed_size;	/* for buffer objects */
	u16 chip;
	int wc_cookie;

	/* Serialises engine access, the reservation and the engine owner */
	struct mutex submit_lock;
	struct mutex access_lock;	/* VGA port sequence of enable_mmio */
	bool dead;			/* the engine did not recover */

	/* DRM master owning the MMIO engine */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;

	struct trident_cmd cmd;

	/* Submission fences, see trident_fence.c */
	spinlock_t fence_lock;
	struct list_head fence_pending;
	struct delayed_work fence_work;
	u64 fence_context;
	atomic64_t fence_emitted;
	atomic64_t fence_done;

	/* Page flips: the buffer shown, the one shown before until the flip
	 * latches at the next retrace (compared only, no reference held) */
	struct trident_bo *scanout_bo;
	struct trident_bo *flip_prev_bo;
	bool flip_pending;

	/* Scanout or console area pinned at the start of video memory */
	struct trident_bo *reserve_bo;
	struct drm_file *reserve_owner;
	u32 display_cpp;		/* of the reserving display driver */
};

struct trident_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place place;
	u32 domain;
};

static inline struct trident_device *to_trident(struct drm_device *dev)
{
	return container_of(dev, struct trident_device, drm);
}

static inline struct trident_device *bdev_to_trident(struct ttm_device *bdev)
{
	return container_of(bdev, struct trident_device, bdev);
}

static inline struct trident_bo *to_trident_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct trident_bo, tbo.base);
}

static inline struct trident_bo *ttm_to_trident_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct trident_bo, tbo);
}

/* Video memory address of a buffer validated into VRAM */
static inline u32 trident_bo_vram_offset(struct trident_bo *bo)
{
	return bo->tbo.resource->start << PAGE_SHIFT;
}

#define TR_READ(reg)		readl(tdev->mmio + (reg))
#define TR_WRITE(reg, val)	writel(val, tdev->mmio + (reg))

				/* trident_drv.c */
void trident_enable_mmio(struct trident_device *tdev);
int trident_check_mmio(struct trident_device *tdev);

				/* trident_ttm.c */
int trident_ttm_init(struct trident_device *tdev);
void trident_ttm_fini(struct trident_device *tdev);
int trident_bo_create(struct trident_device *tdev, u64 size, u32 domain,
		      struct trident_bo **pbo);
void trident_bo_put(struct trident_bo *bo);
void trident_bo_placement(struct trident_bo *bo, u32 domain);
int trident_gem_create_ioctl(struct drm_device *dev, void *data,
			     struct drm_file *file_priv);
int trident_gem_mmap_ioctl(struct drm_device *dev, void *data,
			   struct drm_file *file_priv);
int trident_gem_wait_ioctl(struct drm_device *dev, void *data,
			   struct drm_file *file_priv);
int trident_fb_reserve_ioctl(struct drm_device *dev, void *data,
			     struct drm_file *file_priv);
int trident_reserve_console(struct trident_device *tdev);
void trident_reserve_file_close(struct trident_device *tdev,
				struct drm_file *file_priv);

				/* trident_submit.c */
int trident_submit_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
int trident_engine_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
void trident_engine_release(struct trident_device *tdev,
			    struct drm_file *file_priv);
int trident_wait_idle_locked(struct trident_device *tdev);
void trident_flip_wait_locked(struct trident_device *tdev);

void trident_fence_init(struct trident_device *tdev);
void trident_fence_fini(struct trident_device *tdev);
void trident_fence_process(struct trident_device *tdev);
struct dma_fence *trident_fence_emit(struct trident_device *tdev);
int trident_fence_wait_idle(struct trident_device *tdev, bool intr);
int trident_cpu_access_wait(struct trident_device *tdev, bool intr);
int trident_wait_status(struct trident_device *tdev, u32 reg, u32 mask,
			u32 want, u32 timeout_us, u32 *status);
int trident_cmd_init(struct trident_device *tdev);
int trident_cmd_out(struct trident_device *tdev, u32 reg, u32 val);
int trident_cmd_flush(struct trident_device *tdev);

#endif /* __TRIDENT_DRV_H__ */
