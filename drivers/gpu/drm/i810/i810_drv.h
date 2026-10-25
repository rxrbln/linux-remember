/* i810_drv.h -- Private header for the Intel i810/i815 driver -*- linux-c -*-
 * Created: Mon Dec 13 01:50:01 1999 by jhartmann@precisioninsight.com
 *
 * Copyright 1999 Precision Insight, Inc., Cedar Park, Texas.
 * Copyright 2000 VA Linux Systems, Inc., Sunnyvale, California.
 * Copyright 2026 René Rebe <rene@exactco.de>
 * All rights reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the next
 * paragraph) shall be included in all copies or substantial portions of the
 * Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * PRECISION INSIGHT AND/OR ITS SUPPLIERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 *
 * Authors: Rickard E. (Rik) Faith <faith@valinux.com>
 *	    Jeff Hartmann <jhartmann@valinux.com>
 *
 */

#ifndef _I810_DRV_H_
#define _I810_DRV_H_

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
#include <drm/i810_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#define DRIVER_AUTHOR		"VA Linux Systems Inc."

#define DRIVER_NAME		"i810"
#define DRIVER_DESC		"Intel i810"

/* 2.0 - GEM/TTM render driver for DRI2 */
#define DRIVER_MAJOR		2
#define DRIVER_MINOR		0
#define DRIVER_PATCHLEVEL	0

/* Kernel area at the top of the aperture: scratch page, then the ring */
#define I810_SCRATCH_SIZE	PAGE_SIZE
#define I810_RING_SIZE		(128 * 1024)
#define I810_KAREA_SIZE		(I810_SCRATCH_SIZE + I810_RING_SIZE)

#define I810_VERTEX_MAX_DWORDS	1023	/* DRI1 limit: 4 KiB buffer with header */
#define I810_MAX_SUBMIT_BOS	65536
#define I810_MAX_SUBMIT_SIZE	(4 * 1024 * 1024)
#define I810_LOCKUP_TIMEOUT	(2 * HZ)

/* Status page dword written with the sequence number of each submission */
#define I810_HWS_SEQ		32

struct i810_stats {
	atomic64_t submits;
	atomic64_t cmd_bytes;
	atomic64_t ring_bytes;
	atomic64_t ring_waits;
	atomic64_t ring_wait_ns;
	atomic64_t engine_acquires;
	atomic64_t lockups;
};

struct i810_device {
	struct drm_device drm;
	struct ttm_device bdev;

	void __iomem *mmio;
	u16 chipset;		/* PCI device ID */

	/* GTT through the intel-agp bridge, not acquired after setup */
	struct agp_bridge_data *agp_bridge;
	resource_size_t aper_base;
	u64 aper_size;
	unsigned long display_pages;	/* [0, display) for the display driver */
	unsigned long tt_pages;		/* buffer objects in [display, tt) */
	struct agp_memory *karea;
	u32 karea_gtt;
	void __iomem *karea_cpu;

	/* Low priority ring and hardware status page */
	u32 ring_gtt;
	void __iomem *ring;
	u32 tail;
	u32 space;
	bool ring_active;	/* programmed by us since the last handover */
	u32 scratch_gtt;
	__le32 *hws;
	dma_addr_t hws_bus;
	u8 ddx_colexp;		/* BITBLT_CNTL color depth of the display driver */

	/* Submissions are numbered, the number is also the dma_fence seqno */
	spinlock_t fence_lock;
	u64 fence_context;
	u64 seq_emitted;
	u64 seq_retired;
	struct list_head fence_list;
	wait_queue_head_t fence_queue;
	struct timer_list fence_timer;	/* lockup detection, irq fallback */
	struct hrtimer poll_timer;	/* polls the status page without irq */
	unsigned long last_progress;
	u32 last_head;
	struct work_struct reset_work;
	bool irq_requested;

	struct mutex submit_lock;
	struct i810_stats stats;

	/* DRM master owning the engine for 2D */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;

	/* Front buffer of the display driver as a buffer object */
	struct i810_bo *reserve_bo;
	struct drm_file *reserve_owner;
};

struct i810_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place place;
	bool display;		/* describes display driver memory, pinned */
	u32 submit_flags;	/* scratch of the submission holding the lock */
};

struct i810_fence {
	struct dma_fence base;
	struct list_head node;
};

static inline struct i810_device *to_i810_device(struct drm_device *dev)
{
	return container_of(dev, struct i810_device, drm);
}

static inline struct i810_device *bdev_to_i810(struct ttm_device *bdev)
{
	return container_of(bdev, struct i810_device, bdev);
}

static inline struct i810_bo *to_i810_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct i810_bo, tbo.base);
}

static inline struct i810_bo *ttm_to_i810_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct i810_bo, tbo);
}

/* Aperture address of a buffer, both memory types start at offset 0 */
static inline u32 i810_bo_gtt_offset(struct i810_bo *bo)
{
	return bo->tbo.resource->start << PAGE_SHIFT;
}

				/* i810_drv.c */
extern int i810_irq;

				/* i810_dma.c */
int i810_dma_init(struct i810_device *idev);
void i810_dma_fini(struct i810_device *idev);
int i810_ring_begin(struct i810_device *idev, unsigned int ndw);
void i810_ring_advance(struct i810_device *idev);
int i810_ring_start(struct i810_device *idev);
int i810_ring_emit_seq(struct i810_device *idev, u64 *seq);
int i810_wait_idle_locked(struct i810_device *idev);
void i810_engine_handover(struct i810_device *idev);
struct dma_fence *i810_fence_create(struct i810_device *idev, u64 seqno);
void i810_fence_process(struct i810_device *idev);
int i810_irq_init(struct i810_device *idev);
void i810_irq_fini(struct i810_device *idev);
void i810_stats_init(struct i810_device *idev);

static inline void i810_out_ring(struct i810_device *idev, u32 val)
{
	writel_relaxed(val, idev->ring + idev->tail);
	idev->tail = (idev->tail + 4) & (I810_RING_SIZE - 1);
}

void i810_out_ring_data(struct i810_device *idev, const u32 *data,
			unsigned int ndw);

				/* i810_ttm.c */
int i810_ttm_init(struct i810_device *idev);
void i810_ttm_fini(struct i810_device *idev);
void i810_bo_placement_tt(struct i810_bo *bo);
int i810_gem_create_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int i810_gem_mmap_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
int i810_gem_wait_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
int i810_fb_reserve_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
void i810_reserve_file_close(struct i810_device *idev,
			     struct drm_file *file_priv);
void i810_reserve_release(struct i810_device *idev);

				/* i810_submit.c */
int i810_submit_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv);
int i810_engine_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv);
void i810_engine_release(struct i810_device *idev, struct drm_file *file_priv);

#define I810_READ(reg)		readl(idev->mmio + (reg))
#define I810_WRITE(reg, val)	writel(val, idev->mmio + (reg))
#define I810_READ16(reg)	readw(idev->mmio + (reg))
#define I810_WRITE16(reg, val)	writew(val, idev->mmio + (reg))
#define I810_READ8(reg)		readb(idev->mmio + (reg))
#define I810_WRITE8(reg, val)	writeb(val, idev->mmio + (reg))

/* Registers, from the DRI1 kernel driver and the X driver */
#define LP_RING			0x2030
#define RING_TAIL		0x00
#define TAIL_ADDR		0x000FFFF8
#define RING_HEAD		0x04
#define HEAD_ADDR		0x001FFFFC
#define RING_START		0x08
#define START_ADDR		0x03FFFFF8
#define RING_LEN		0x0C
#define RING_NR_PAGES		0x001FF000
#define RING_REPORT_MASK	0x00000006
#define RING_NO_REPORT		0x00000000
#define RING_VALID_MASK		0x00000001
#define RING_VALID		0x00000001

#define HWS_PGA			0x2080
#define IPEIR			0x2088
#define IPEHR			0x208C
#define INST_DONE		0x2090
#define HWSTAM			0x2098
#define IER			0x20a0
#define IIR			0x20a4
#define IMR			0x20a8
#	define USER_INTERRUPT		0x0002
#define EIR			0x20b0
#define EMR			0x20b4
#define ESR			0x20b8
#define INST_PM			0x20c0

#define BITBLT_CNTL		0x7000c
#	define COLEXP_MODE		0x30
#	define COLEXP_16BPP		0x10

/* Instructions */
#define MI_NOOP			0x00000000
#define INST_PARSER_CLIENT	0x00000000
#define INST_OP_FLUSH		0x02000000
#define INST_FLUSH_MAP_CACHE	0x00000001
#define MI_FLUSH		(INST_PARSER_CLIENT | INST_OP_FLUSH | \
				 INST_FLUSH_MAP_CACHE)
#define CMD_STORE_DWORD_IDX	((0x21 << 23) | 0x1)
#define GFX_OP_USER_INTERRUPT	((0 << 29) | (2 << 23))

#define CMD_OP_Z_BUFFER_INFO	((0x0 << 29) | (0x16 << 23))
#define CMD_OP_DESTBUFFER_INFO	((0x0 << 29) | (0x15 << 23))
#define GFX_OP_DESTBUFFER_VARS	((0x3 << 29) | (0x1d << 24) | (0x85 << 16) | 0x0)
#	define DV_PF_555		(0x1 << 8)
#	define DV_PF_565		(0x2 << 8)
#define GFX_OP_DRAWRECT_INFO	((0x3 << 29) | (0x1d << 24) | (0x80 << 16) | (0x3))
#	define DR1_RECT_CLIP_ENABLE	(0x0 << 31)
#	define DR1_DITHER_BIAS_MASK	(0xf << 24)
#define GFX_OP_MAP_INFO		((0x3 << 29) | (0x1d << 24) | 0x2)
#define GFX_OP_MAP_LOD_LIMITS	((0x3 << 29) | (0x1c << 24) | (0x3 << 19))
#	define MLL_UPDATE_MAX_MIP	(1 << 13)
#	define MLL_UPDATE_MIN_MIP	(1 << 4)
#define GFX_OP_PRIMITIVE	((0x3 << 29) | (0x1f << 24))
#	define PR_SHIFT			18

#define BR00_BITBLT_CLIENT	0x40000000
#define BR00_OP_COLOR_BLT	0x10000000
#define BR00_OP_SRC_COPY_BLT	0x10C00000
#define BR13_SOLID_PATTERN	0x80000000
#define BR13_RIGHT_TO_LEFT	0x40000000

#endif
