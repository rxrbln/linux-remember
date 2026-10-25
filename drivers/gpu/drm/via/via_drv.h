/* SPDX-License-Identifier: MIT */
/*
 * Copyright 1998-2003 VIA Technologies, Inc. All Rights Reserved.
 * Copyright 2001-2003 S3 Graphics, Inc. All Rights Reserved.
 * Copyright 2005 Thomas Hellstrom. All Rights Reserved.
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sub license,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the
 * next paragraph) shall be included in all copies or substantial portions
 * of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT. IN NO EVENT SHALL
 * VIA, S3 GRAPHICS, AND/OR ITS SUPPLIERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */

#ifndef __VIA_DRV_H__
#define __VIA_DRV_H__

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
#include <drm/via_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#include "via_3d_reg.h"

#define DRIVER_AUTHOR		"Various"

#define DRIVER_NAME		"via"
#define DRIVER_DESC		"VIA UniChrome / Pro / Pro II"

#define DRIVER_MAJOR		3
#define DRIVER_MINOR		0
#define DRIVER_PATCHLEVEL	0

#define VIA_RING_SIZE		(2 * 1024 * 1024)
#define VIA_RING_SEGMENT	(128 * 1024)
#define VIA_CMDBUF_ALIGN	0x100
/* Batch payload limit, leaves room for the trailer and wrap in a segment */
#define VIA_BATCH_MAX_DW	((VIA_RING_SEGMENT - 8 * VIA_CMDBUF_ALIGN) / 4)
#define VIA_HC_MAX_DW		(64 * 1024 / 4)
#define VIA_MAX_SUBMIT_BOS	65536
#define VIA_MAX_SUBMIT_SIZE	(4 * 1024 * 1024)
#define VIA_LOCKUP_TIMEOUT	(2 * HZ)
#define VIA_FENCE_PAGE		4096
#define VIA_FENCE_CRUMB_OFS	0
#define VIA_FENCE_TEX_OFS	256	/* dummy texture of unbound units */

enum via_family {
	VIA_FAMILY_UNICHROME,
	VIA_FAMILY_PRO_GROUP_A,
};

/* Cumulative counters, read from debugfs via_stats */
struct via_stats {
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
	atomic64_t move_ns;
	atomic64_t moves[3][3];		/* [from][to] TTM_PL_SYSTEM/TT/VRAM */
	atomic64_t move_bytes[3][3];
	atomic64_t evictions;
	atomic64_t lockups;
	atomic64_t pause_rekicks;
};

/* Command regulator ring in the AGP aperture, see via_ring.c */
struct via_ring {
	__le32 *cpu;		/* uncached kernel mapping */
	u32 bus;		/* AGP address of the ring start */
	u32 size;
	u32 dma_low;		/* write offset in bytes */
	u32 dma_wrap;		/* end of the previous lap */
	u32 dma_diff;		/* reported vs. programmed pause address */
	__le32 *last_pause_ptr;
	u64 *seg_seq;		/* last batch written into each segment */
	u32 nr_segs;
	bool running;
};

struct via_device {
	struct drm_device drm;
	struct ttm_device bdev;

	void __iomem *mmio;
	resource_size_t fb_base;
	resource_size_t vram_size;
	int wc_cookie;
	u16 chip_id;
	u8 chip_rev;
	enum via_family family;
	u32 pause_reg;		/* MMIO offset of the CR read address */
	bool vq_status;		/* engine status reports the virtual queue */

	/* AGP: command ring at the top of the aperture, texturing below */
	struct agp_bridge_data *agp_bridge;
	struct agp_memory *agp_mem;
	u32 agp_base;
	unsigned long agp_tt_pages;
	struct via_ring ring;

	/* Batch staged for the ring, host endian */
	u32 *batch;
	u32 batch_used;		/* dwords */
	u32 batch_paratype;	/* parameter type of the open HEADER2 section */
	bool batch_dirty;	/* commands emitted since the last kick */
	bool last_2d;		/* MMIO: last operation used the 2D engine */
	u32 burst;		/* MMIO transmission space burst offset */

	/* Kernel owned page in video memory: fence breadcrumb, dummy texture */
	struct via_bo *fence_bo;
	u32 fence_addr;		/* video memory address */
	void __iomem *fence_map;

	/* Batch sequence numbers, also the dma_fence seqno */
	spinlock_t fence_lock;
	u64 fence_context;
	u64 seq_emitted;
	u64 seq_retired;
	struct list_head fence_list;
	wait_queue_head_t fence_queue;
	struct timer_list fence_timer;
	struct hrtimer idle_timer;
	unsigned long last_progress;
	struct work_struct reset_work;

	struct mutex submit_lock;
	struct via_stats stats;

	/* DRM master owning the engine registers */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;
	ktime_t engine_since;

	/* Scanout or console area pinned at the start of video memory */
	struct via_bo *reserve_bo;
	struct drm_file *reserve_owner;
};

struct via_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place places[2];
	u32 domain;
	bool submit_vram_only;	/* scratch of the submission holding the lock */
	u32 submit_flags;	/* scratch of the submission holding the lock */
};

struct via_fence {
	struct dma_fence base;
	struct list_head node;
};

static inline struct via_device *to_via_device(struct drm_device *dev)
{
	return container_of(dev, struct via_device, drm);
}

static inline struct via_device *bdev_to_via(struct ttm_device *bdev)
{
	return container_of(bdev, struct via_device, bdev);
}

static inline struct via_bo *to_via_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct via_bo, tbo.base);
}

static inline struct via_bo *ttm_to_via_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct via_bo, tbo);
}

static inline u32 via_bo_vram_offset(struct via_bo *bo)
{
	return bo->tbo.resource->start << PAGE_SHIFT;
}

static inline bool via_bo_in_agp(struct via_bo *bo)
{
	return bo->tbo.resource->mem_type == TTM_PL_TT;
}

static inline bool via_agp_dma(struct via_device *vdev)
{
	return vdev->ring.cpu != NULL;
}

#define VIA_READ(reg)		readl(vdev->mmio + (reg))
#define VIA_WRITE(reg, val)	writel(val, vdev->mmio + (reg))
#define VIA_READ8(reg)		readb(vdev->mmio + (reg))
#define VIA_WRITE8(reg, val)	writeb(val, vdev->mmio + (reg))

/* 2D engine */
#define VIA_REG_GECMD		0x000
#define VIA_REG_GEMODE		0x004
#define VIA_REG_SRCPOS		0x008
#define VIA_REG_DSTPOS		0x00C
#define VIA_REG_DIMENSION	0x010
#define VIA_REG_FGCOLOR		0x018
#define VIA_REG_KEYCONTROL	0x02C
#define VIA_REG_SRCBASE		0x030
#define VIA_REG_DSTBASE		0x034
#define VIA_REG_PITCH		0x038

#define VIA_GEM_16bpp		0x00000100
#define VIA_GEM_32bpp		0x00000300
#define VIA_GEC_BLT		0x00000001
#define VIA_GEC_FIXCOLOR_PAT	0x00002000
#define VIA_GEC_DECY		0x00004000
#define VIA_GEC_DECX		0x00008000
#define VIA_PITCH_ENABLE	0x80000000
#define VIA_ROP_SRCCOPY		0xCC
#define VIA_ROP_PATCOPY		0xF0
#define VIA_KEY_BYTE_DISABLE_SHIFT 28

/* Command regulator and 3D engine */
#define VIA_REG_STATUS		0x400
#define VIA_REG_TRANSET		0x43C
#define VIA_REG_TRANSPACE	0x440
#define VIA_REG_CR_PAUSED	0x41C
#	define VIA_CR_IN_PAUSE		0x80000000

#define VIA_CMD_RGTR_BUSY	0x00000080
#define VIA_2D_ENG_BUSY		0x00000002
#define VIA_3D_ENG_BUSY		0x00000001
#define VIA_VR_QUEUE_EMPTY	0x00020000

/* VGA registers in the MMIO space */
#define VIA_MMIO_VGA		0x8000
#define VIA_SEQ_INDEX		(VIA_MMIO_VGA + 0x3c4)
#define VIA_SEQ_DATA		(VIA_MMIO_VGA + 0x3c5)
#define VIA_CRTC_INDEX		(VIA_MMIO_VGA + 0x3d4)
#define VIA_CRTC_DATA		(VIA_MMIO_VGA + 0x3d5)

#define HC_HTXSMD_DUALTEX	0x00000008

#define VIA_HEADER1(reg)	(HALCYON_HEADER1 | ((reg) >> 2))

				/* via_drv.c */
bool via_engine_idle(struct via_device *vdev);
void via_disable_vq(struct via_device *vdev);
int via_wait_engine_idle(struct via_device *vdev);

				/* via_agp.c */
int via_agp_init(struct via_device *vdev);
void via_agp_fini(struct via_device *vdev);
int via_agp_ttm_init(struct via_device *vdev);
void via_agp_ttm_fini(struct via_device *vdev);

				/* via_ring.c */
int via_ring_init(struct via_device *vdev);
void via_ring_fini(struct via_device *vdev);
void via_ring_stop(struct via_device *vdev);
int via_batch_reserve(struct via_device *vdev, u32 ndw);
void via_emit_h2(struct via_device *vdev, u32 paratype);
void via_emit_data(struct via_device *vdev, const u32 *data, u32 ndw);
void via_emit_reg(struct via_device *vdev, u32 subaddr, u32 val);
void via_emit_2d_begin(struct via_device *vdev);
void via_emit_h1(struct via_device *vdev, u32 reg, u32 val);
int via_batch_kick(struct via_device *vdev);
void via_batch_discard(struct via_device *vdev);
void via_stats_init(struct via_device *vdev);

				/* via_fence.c */
int via_fence_init(struct via_device *vdev);
void via_fence_fini(struct via_device *vdev);
void via_fence_process(struct via_device *vdev);
void via_fence_emitted(struct via_device *vdev, u64 seq);
struct dma_fence *via_fence_create(struct via_device *vdev, u64 seqno);
bool via_seq_retired(struct via_device *vdev, u64 seqno);
int via_seq_wait(struct via_device *vdev, u64 seqno);
int via_wait_idle_locked(struct via_device *vdev);
void via_engine_recover(struct via_device *vdev);

				/* via_ttm.c */
int via_ttm_init(struct via_device *vdev);
void via_ttm_fini(struct via_device *vdev);
int via_bo_create(struct via_device *vdev, u64 size, u32 domain,
		  struct via_bo **pbo);
int via_bo_create_pinned(struct via_device *vdev, u64 size, bool at_start,
			 struct via_bo **pbo);
void via_bo_put(struct via_bo *bo);
void via_bo_placement(struct via_bo *bo, u32 domain);
void via_bo_placement_texture(struct via_bo *bo);
int via_gem_create_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
int via_gem_mmap_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv);
int via_gem_wait_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv);
int via_fb_reserve_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
int via_reserve_console(struct via_device *vdev);
void via_reserve_file_close(struct via_device *vdev, struct drm_file *file_priv);
int via_fence_page_init(struct via_device *vdev);
void via_fence_page_fini(struct via_device *vdev);

				/* via_verify.c */
struct via_submit;
int via_verify_hc(struct via_submit *s, const u32 *data, u32 ndw);
void via_verify_init(void);

				/* via_submit.c */
int via_submit_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv);
int via_engine_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv);
void via_engine_release(struct via_device *vdev, struct drm_file *file_priv);

#endif
