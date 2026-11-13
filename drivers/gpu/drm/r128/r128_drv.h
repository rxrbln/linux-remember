/* r128_drv.h -- Private header for r128 driver -*- linux-c -*-
 * Created: Mon Dec 13 09:51:11 1999 by faith@precisioninsight.com
 */
/*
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
 * Authors:
 *    Rickard E. (Rik) Faith <faith@valinux.com>
 *    Kevin E. Martin <martin@valinux.com>
 *    Gareth Hughes <gareth@valinux.com>
 *    Michel Dänzer <daenzerm@student.ethz.ch>
 */

#ifndef __R128_DRV_H__
#define __R128_DRV_H__

#include <linux/agp_backend.h>
#include <linux/dma-fence.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/iosys-map.h>
#include <linux/pci.h>
#include <linux/timer.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/drm_cache.h>
#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_gem_ttm_helper.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_print.h>
#include <drm/drm_ttm_vram_prime.h>
#include <drm/r128_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#define DRIVER_AUTHOR		"Gareth Hughes, VA Linux Systems Inc."

#define DRIVER_NAME		"r128"
#define DRIVER_DESC		"ATI Rage 128"

/* Interface history:
 *
 * 2.5 - the last DRI1 interface
 * 3.0 - GEM/TTM render-only driver with a validated packet submission
 * 3.1 - vertex buffer and index packets
 * 3.2 - vertex buffer objects in the GART
 */
#define DRIVER_MAJOR		3
#define DRIVER_MINOR		2
#define DRIVER_PATCHLEVEL	0

#define R128_RING_SIZE		SZ_1M		/* bytes, power of two */
#define R128_RING_SHADOW	32		/* dwords read past the end */
#define R128_VTX_CHUNK_SIZE	SZ_64K
#define R128_VTX_CHUNKS		32
#define R128_VTX_ALIGN		32
#define R128_DMA_AREA_SIZE	(R128_RING_SIZE + PAGE_SIZE + \
				 R128_VTX_CHUNKS * R128_VTX_CHUNK_SIZE)
#define R128_GART_MAX_SIZE	SZ_32M		/* window decoded by the chip */
#define R128_PCIGART_ENTRIES	(R128_GART_MAX_SIZE / R128_GART_PAGE_SIZE)
#define R128_GART_PAGE_SIZE	4096
#define R128_MAX_SUBMIT_BOS	65536
#define R128_MAX_SUBMIT_SIZE	(4 * 1024 * 1024)
#define R128_LOCKUP_TIMEOUT	(2 * HZ)
#define R128_USEC_TIMEOUT	100000

struct r128_vtx_chunk {
	u64 seqno;		/* batch that last used the chunk */
};

/* Cumulative counters, read from debugfs r128_stats */
struct r128_stats {
	atomic64_t submits;
	atomic64_t batches;
	atomic64_t cmd_bytes;
	atomic64_t vtx_bytes;
	atomic64_t indices;
	atomic64_t vtx_bo_bytes;
	atomic64_t submit_ns;
	atomic64_t validate_ns;
	atomic64_t ring_wait_ns;
	atomic64_t seq_wait_ns;
	atomic64_t cce_starts;
	atomic64_t engine_acquires;
	atomic64_t engine_held_ns;
	atomic64_t lockups;
	atomic64_t moves[3][3];		/* [from][to] TTM_PL_SYSTEM/TT/VRAM */
	atomic64_t move_bytes[3][3];
	atomic64_t evictions;
};

struct r128_device {
	struct drm_device drm;
	struct ttm_device bdev;

	/* Ring contents at the last lockup, debugfs r128_lockup */
	u32 *lockup_ring;
	u32 lockup_start;	/* ring dword of lockup_ring[0] */
	u32 lockup_count;
	u32 lockup_rptr;
	u32 lockup_wptr;

	void __iomem *mmio;
	resource_size_t fb_base;
	resource_size_t vram_size;
	u32 chip_id;
	u32 family;
	bool agp_card;		/* has the AGP capability */

	/* GART window of the bus master, TTM_PL_TT: AGP or PCI GART */
	bool agp;
	bool agp_gart_idle;	/* GART updates only with the engine idle */
	bool gart_textures;
	u32 gart_size;
	struct agp_bridge_data *agp_bridge;
	u32 agp_base;
	u32 agp_aper_size;	/* AGP_CNTL aperture size bits */
	__le32 *gart_table;
	dma_addr_t gart_table_bus;
	struct page *gart_dummy;
	dma_addr_t gart_dummy_bus;

	/* Ring and vertex chunks, a pinned buffer at the start of the GART */
	struct r128_bo *dma_bo;
	struct iosys_map dma_map;
	u8 *dma_cpu;		/* see drm_ttm_dma_vmap() */
	u32 dma_gart;		/* GART offset of the area */

	__le32 *ring;
	u32 ring_gart;
	u32 ring_dw;		/* ring size in dwords */
	u32 ring_mask;
	u32 ring_tail;		/* next dword written */
	u32 ring_committed;	/* tail handed to the CCE */
	u32 ring_size_l2qw;
	bool cce_running;
	bool need_reset;	/* GUI reset before the next CCE start */
	bool batch_open;	/* commands written since the last trailer */
	u32 cce_mode;
	u32 cce_fifo_size;
	u32 *ucode;		/* 256 pairs, host endian */

	struct r128_vtx_chunk vtx[R128_VTX_CHUNKS];
	unsigned int vtx_cur;
	u32 vtx_used;		/* bytes used of the current chunk */
	int vtx_hold;		/* chunk of the current vertex buffer, or -1 */

	/* Batch sequence numbers, also the dma_fence seqno: emitted batches
	 * were handed to the CCE, the last one may still be built
	 */
	spinlock_t fence_lock;
	u64 fence_context;
	u64 seq_emitted;
	u64 seq_retired;
	u64 reset_seq;		/* last batch lost to an engine reset */
	struct list_head fence_list;
	wait_queue_head_t fence_queue;
	struct hrtimer poll_timer;	/* polls the scratch tag while busy */
	struct timer_list fence_timer;	/* lockup detection */
	unsigned long last_progress;
	u32 last_rptr;
	u32 last_tag;
	bool pc_flushed;		/* pixel cache flush issued at idle */
	struct work_struct reset_work;

	struct mutex submit_lock;
	/* Serializes ring commits (CCE fetches) against AGP GART updates,
	 * taken after submit_lock
	 */
	struct mutex gart_lock;
	struct r128_stats stats;

	/* DRM master owning the MMIO 2D engine */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;
	ktime_t engine_since;

	/* Scanout or console area pinned at the start of video memory */
	struct r128_bo *reserve_bo;
	struct drm_file *reserve_owner;
	atomic64_t scanout_size;	/* of the R128_GEM_SCANOUT buffers */

	/* Buffer of the last R128_PKT_FLIP, referenced while shown */
	struct r128_bo *flip_bo;
	struct drm_file *flip_file;
	u32 flip_addr;
	u32 flip_saved_offset;		/* CRTC state before the first flip */
	u32 flip_saved_offset_cntl;
};

struct r128_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place places[2];
	u32 domain;
	bool scanout;		/* pinned in VRAM, may be shown by R128_PKT_FLIP */
	bool tiled;		/* R128_GEM_TILED depth buffer */
	bool submit_vram_only;	/* scratch of the submission holding the lock */
	u32 submit_flags;	/* merged R128_SUBMIT_BO_*, same */
};

struct r128_fence {
	struct dma_fence base;
	struct list_head node;
};

static inline struct r128_device *to_r128_device(struct drm_device *dev)
{
	return container_of(dev, struct r128_device, drm);
}

static inline struct r128_device *bdev_to_r128(struct ttm_device *bdev)
{
	return container_of(bdev, struct r128_device, bdev);
}

static inline struct r128_bo *to_r128_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct r128_bo, tbo.base);
}

static inline struct r128_bo *ttm_to_r128_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct r128_bo, tbo);
}

static inline u32 r128_bo_offset(struct r128_bo *bo)
{
	return bo->tbo.resource->start << PAGE_SHIFT;
}

static inline bool r128_bo_in_gart(struct r128_bo *bo)
{
	return bo->tbo.resource->mem_type == TTM_PL_TT;
}

				/* r128_cce.c */
int r128_cce_init(struct r128_device *rdev);
void r128_cce_fini(struct r128_device *rdev);
int r128_cce_resume(struct r128_device *rdev);
int r128_cce_stop(struct r128_device *rdev);
void r128_engine_reset(struct r128_device *rdev);
int r128_ring_begin(struct r128_device *rdev, u32 ndw);
void r128_ring_commit(struct r128_device *rdev);
int r128_batch_end(struct r128_device *rdev);
int r128_wait_idle_locked(struct r128_device *rdev);
int r128_vtx_alloc(struct r128_device *rdev, u32 bytes, u32 *gart,
		   void **cpu);
void r128_vtx_hold(struct r128_device *rdev, bool hold);
void r128_vtx_touch(struct r128_device *rdev);
void r128_stats_init(struct r128_device *rdev);

				/* r128_fence.c */
int r128_fence_init(struct r128_device *rdev);
void r128_fence_fini(struct r128_device *rdev);
void r128_fence_process(struct r128_device *rdev);
void r128_fence_kick(struct r128_device *rdev);
struct dma_fence *r128_fence_create(struct r128_device *rdev, u64 seqno);
bool r128_seq_retired(struct r128_device *rdev, u64 seqno);
int r128_seq_wait(struct r128_device *rdev, u64 seqno);
void r128_fence_fail_all(struct r128_device *rdev);
bool r128_engine_idle(struct r128_device *rdev);

				/* r128_gart.c */
int r128_gart_init(struct r128_device *rdev);
void r128_gart_fini(struct r128_device *rdev);
void r128_gart_hw_setup(struct r128_device *rdev);
struct ttm_tt *r128_gart_tt_create(struct ttm_buffer_object *bo,
				   u32 page_flags);
void r128_gart_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt);
int r128_gart_bind(struct r128_device *rdev, struct ttm_buffer_object *bo,
		   struct ttm_resource *mem, struct ttm_operation_ctx *ctx);
void r128_gart_unbind(struct r128_device *rdev, struct ttm_tt *tt);

				/* r128_ttm.c */
int r128_ttm_init(struct r128_device *rdev);
void r128_ttm_fini(struct r128_device *rdev);
int r128_bo_create(struct r128_device *rdev, u64 size, u32 domain,
		   struct r128_bo **pbo);
int r128_bo_create_pinned(struct r128_device *rdev, u64 size, u32 mem_type,
			  struct r128_bo **pbo);
void r128_bo_put(struct r128_bo *bo);
void r128_bo_placement(struct r128_bo *bo, u32 domain);
void r128_bo_placement_texture(struct r128_bo *bo);
u32 r128_aperture_swap(struct r128_device *rdev);
u64 r128_gart_texture_size(struct r128_device *rdev);
u64 r128_vertex_bo_size(struct r128_device *rdev);
int r128_gem_create_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int r128_gem_mmap_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
int r128_gem_wait_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
int r128_fb_reserve_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int r128_reserve_console(struct r128_device *rdev);
void r128_reserve_file_close(struct r128_device *rdev,
			     struct drm_file *file_priv);
u64 r128_scanout_extent(struct r128_device *rdev);

				/* r128_submit.c */
int r128_submit_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv);
int r128_engine_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv);
void r128_engine_release(struct r128_device *rdev, struct drm_file *file_priv);
void r128_flip_file_close(struct r128_device *rdev, struct drm_file *file_priv);
void r128_flip_fini(struct r128_device *rdev);

#define R128_READ(reg)		readl(rdev->mmio + (reg))
#define R128_WRITE(reg, val)	writel(val, rdev->mmio + (reg))
#define R128_READ8(reg)		readb(rdev->mmio + (reg))
#define R128_WRITE8(reg, val)	writeb(val, rdev->mmio + (reg))

/* ================================================================
 * Registers, from the DRI1 driver and the X driver r128_reg.h
 */

#define R128_CLOCK_CNTL_INDEX		0x0008
#define R128_CLOCK_CNTL_DATA		0x000c
#	define R128_PLL_WR_EN			(1 << 7)
#define R128_BUS_CNTL			0x0030
#	define R128_BUS_MASTER_DIS		(1 << 6)
#define R128_GEN_INT_CNTL		0x0040
#define R128_GEN_INT_STATUS		0x0044
#define R128_CONFIG_CNTL		0x00e0
#	define R128_APER_0_BIG_ENDIAN_16BPP_SWAP (1 << 0)
#	define R128_APER_0_BIG_ENDIAN_32BPP_SWAP (2 << 0)
#	define R128_APER_0_SWAP_MASK		(3 << 0)
#define R128_GEN_RESET_CNTL		0x00f0
#	define R128_SOFT_RESET_GUI		(1 << 0)
#define R128_CONFIG_MEMSIZE		0x00f8
#define R128_AGP_BASE			0x0170
#define R128_AGP_CNTL			0x0174
#	define R128_AGP_APER_SIZE_256MB		(0x00 << 0)
#	define R128_AGP_APER_SIZE_128MB		(0x20 << 0)
#	define R128_AGP_APER_SIZE_64MB		(0x30 << 0)
#	define R128_AGP_APER_SIZE_32MB		(0x38 << 0)
#	define R128_AGP_APER_SIZE_16MB		(0x3c << 0)
#	define R128_AGP_APER_SIZE_8MB		(0x3e << 0)
#	define R128_AGP_APER_SIZE_4MB		(0x3f << 0)
#	define R128_AGP_APER_SIZE_MASK		(0x3f << 0)
#define R128_PCI_GART_PAGE		0x017c
#define R128_PC_NGUI_CTLSTAT		0x0184
#	define R128_PC_FLUSH_GUI		(3 << 0)
#	define R128_PC_RI_GUI			(1 << 2)
#	define R128_PC_FLUSH_ALL		0x00ff
#	define R128_PC_BUSY			(1u << 31)
#define R128_BM_CHUNK_0_VAL		0x0a18
#	define R128_BM_PTR_FORCE_TO_PCI		(1 << 21)
#	define R128_BM_PM4_RD_FORCE_TO_PCI	(1 << 22)
#	define R128_BM_GLOBAL_FORCE_TO_PCI	(1 << 23)

/* Primary CRTC, from the X driver r128_reg.h */
#define R128_CRTC_GEN_CNTL		0x0050
#	define R128_CRTC_PIX_WIDTH_SHIFT	8
#	define R128_CRTC_EXT_DISP_EN		(1 << 24)
#	define R128_CRTC_EN			(1 << 25)
#define R128_CRTC_EXT_CNTL		0x0054
#	define R128_CRTC_VSYNC_DIS		(1 << 9)
#	define R128_CRTC_DISPLAY_DIS		(1 << 10)
#define R128_CRTC_V_TOTAL_DISP		0x0208
#	define R128_CRTC_V_DISP_SHIFT		16
#define R128_CRTC_OFFSET		0x0224
#define R128_CRTC_OFFSET_CNTL		0x0228
#	define R128_CRTC_OFFSET_FLIP_CNTL	(1 << 16)	/* DRI1 driver */
#define R128_CRTC_PITCH			0x022c

#define R128_MCLK_CNTL			0x000f	/* PLL */
#	define R128_FORCE_GCP			(1 << 16)
#	define R128_FORCE_PIPE3D_CP		(1 << 17)

/* 2D engine */
#define R128_SRC_PITCH_OFFSET		0x1428
#	define R128_SRC_TILE			(1u << 31)	/* DRI1 depth reads */
#define R128_DST_PITCH_OFFSET		0x142c
#	define R128_PITCH_SHIFT			21
#define R128_SRC_Y_X			0x1434
#define R128_DST_Y_X			0x1438
#define R128_DST_HEIGHT_WIDTH		0x143c
#define R128_DP_GUI_MASTER_CNTL		0x146c
#	define R128_GMC_SRC_PITCH_OFFSET_CNTL	(1 << 0)
#	define R128_GMC_DST_PITCH_OFFSET_CNTL	(1 << 1)
#	define R128_GMC_SRC_CLIPPING		(1 << 2)
#	define R128_GMC_DST_CLIPPING		(1 << 3)
#	define R128_GMC_BRUSH_SOLID_COLOR	(13 << 4)
#	define R128_GMC_BRUSH_NONE		(15 << 4)
#	define R128_GMC_DST_DATATYPE_MASK	(0x0f << 8)
#	define R128_GMC_DST_DATATYPE_SHIFT	8
#	define R128_GMC_SRC_DATATYPE_COLOR	(3 << 12)
#	define R128_DP_SRC_SOURCE_MASK		(7 << 24)
#	define R128_DP_SRC_SOURCE_MEMORY	(2 << 24)
#	define R128_GMC_CLR_CMP_CNTL_DIS	(1 << 28)
#	define R128_GMC_AUX_CLIP_DIS		(1 << 29)
#	define R128_GMC_WR_MSK_DIS		(1 << 30)
#	define R128_ROP3_S			0x00cc0000
#	define R128_ROP3_P			0x00f00000
#define R128_DP_BRUSH_BKGD_CLR		0x1478
#define R128_DP_BRUSH_FRGD_CLR		0x147c
#define R128_BRUSH_DATA0		0x1480
#define R128_FOG_TABLE_INDEX		0x1a14
#define R128_FOG_TABLE_DATA		0x1a18
#define R128_DST_WIDTH_HEIGHT		0x1598
#define R128_DP_SRC_FRGD_CLR		0x15d8
#define R128_DP_SRC_BKGD_CLR		0x15dc
#define R128_GUI_SCRATCH_REG0		0x15e0
#define R128_GUI_SCRATCH_REG1		0x15e4
#define R128_AUX_SC_CNTL		0x1660
#	define R128_AUX1_SC_EN			(1 << 0)
#define R128_AUX1_SC_LEFT		0x1664
#define R128_AUX1_SC_RIGHT		0x1668
#define R128_AUX1_SC_TOP		0x166c
#define R128_AUX1_SC_BOTTOM		0x1670
#define R128_DP_CNTL			0x16c0
#	define R128_DST_X_LEFT_TO_RIGHT		(1 << 0)
#	define R128_DST_Y_TOP_TO_BOTTOM		(1 << 1)
#define R128_DP_WRITE_MASK		0x16cc
#define R128_DEFAULT_SC_BOTTOM_RIGHT	0x16e8
#	define R128_DEFAULT_SC_RIGHT_MAX	(0x1fff << 0)
#	define R128_DEFAULT_SC_BOTTOM_MAX	(0x1fff << 16)
/* DRI1 driver: the CCE waits for a written CRTC_OFFSET to be latched */
#define R128_WAIT_UNTIL			0x1720
#	define R128_EVENT_CRTC_OFFSET		(1 << 0)
#define R128_GUI_STAT			0x1740
#	define R128_GUI_FIFOCNT_MASK		0x0fff
#	define R128_GUI_ACTIVE			(1u << 31)
#define R128_PC_GUI_CTLSTAT		0x1748

/* 3D engine */
#define R128_SCALE_3D_CNTL		0x1a00
#	define R128_FOG_TABLE			(1 << 14)	/* also MISC_3D_STATE */
#	define R128_SCALE_3D_FCN_MASK		(3 << 6)
#	define R128_SCALE_3D_TEXMAP_SHADE	(2 << 6)
#define R128_SETUP_CNTL			0x1bc4
#define R128_WINDOW_XY_OFFSET		0x1bcc
#define R128_DST_PITCH_OFFSET_C		0x1c80
#	define R128_DST_TILE			(1u << 31)
#define R128_DP_GUI_MASTER_CNTL_C	0x1c84
#define R128_SC_TOP_LEFT_C		0x1c88
#define R128_SC_BOTTOM_RIGHT_C		0x1c8c
#define R128_Z_OFFSET_C			0x1c90
#define R128_Z_PITCH_C			0x1c94
#	define R128_Z_TILE			(1 << 16)
#define R128_Z_STEN_CNTL_C		0x1c98
#	define R128_Z_PIX_WIDTH_16		(0 << 1)
#	define R128_Z_PIX_WIDTH_24		(1 << 1)
#	define R128_Z_PIX_WIDTH_32		(2 << 1)
#	define R128_Z_PIX_WIDTH_MASK		(3 << 1)
#define R128_TEX_CNTL_C			0x1c9c
#define R128_MISC_3D_STATE_CNTL_REG	0x1ca0
#	define R128_MISC_SCALE_3D_FCN_MASK	(3 << 8)
#	define R128_MISC_SCALE_3D_TEXMAP_SHADE	(2 << 8)
#	define R128_Z_ENABLE			(1 << 0)
#	define R128_Z_WRITE_ENABLE		(1 << 1)
#	define R128_STENCIL_ENABLE		(1 << 3)
#	define R128_TEXMAP_ENABLE		(1 << 4)
#	define R128_SEC_TEXMAP_ENABLE		(1 << 5)
#	define R128_TEX_CACHE_FLUSH		(1 << 23)
#define R128_PRIM_TEX_CNTL_C		0x1cb0
#	define R128_MIP_MAP_DISABLE		(1 << 7)
#	define R128_TEX_DATATYPE_SHIFT		16
#	define R128_TEX_DATATYPE_MASK		(0x0f << 16)
#define R128_TEX_SIZE_PITCH_C		0x1cb8
#	define R128_TEX_PITCH_SHIFT		0
#	define R128_TEX_SIZE_SHIFT		4
#	define R128_TEX_HEIGHT_SHIFT		8
#	define R128_TEX_MIN_SIZE_SHIFT		12
#	define R128_SEC_TEX_SIZE_PITCH_SHIFT	16
#define R128_PRIM_TEX_0_OFFSET_C	0x1cbc
#	define R128_TEX_OFFSET_ADDR_MASK	0x3fffffff
#define R128_SEC_TEX_CNTL_C		0x1d00
#define R128_SEC_TEX_0_OFFSET_C		0x1d08
#define R128_CONSTANT_COLOR_C		0x1d34
#define R128_SEC_TEXTURE_BORDER_COLOR_C	0x1d3c
#define R128_STEN_REF_MASK_C		0x1d40

/* CCE */
#define R128_PM4_BUFFER_OFFSET		0x0700
#define R128_PM4_IW_INDOFF		0x0738	/* indirect buffer, with INDSIZE */
#define R128_PM4_IW_INDSIZE		0x073c
#define R128_PM4_BUFFER_CNTL		0x0704
#	define R128_PM4_NONPM4			(0 << 28)
#	define R128_PM4_192BM			(2 << 28)
#	define R128_PM4_128BM_64INDBM		(4 << 28)
#	define R128_PM4_64BM_128INDBM		(6 << 28)
#	define R128_PM4_64BM_64VCBM_64INDBM	(8U << 28)
#	define R128_PM4_BUFFER_CNTL_NOUPDATE	(1 << 27)
#define R128_PM4_BUFFER_WM_CNTL		0x0708
#	define R128_WMA_SHIFT			0
#	define R128_WMB_SHIFT			8
#	define R128_WMC_SHIFT			16
#	define R128_WB_WM_SHIFT			24
#define R128_PM4_BUFFER_DL_RPTR		0x0710
#define R128_PM4_BUFFER_DL_WPTR		0x0714
#	define R128_PM4_BUFFER_DL_DONE		(1u << 31)
#define R128_PM4_VC_FPU_SETUP		0x071c
#define R128_PM4_STAT			0x07b8
#	define R128_PM4_FIFOCNT_MASK		0x0fff
#	define R128_PM4_BUSY			(1 << 16)
#	define R128_PM4_GUI_ACTIVE		(1u << 31)
#define R128_PM4_MICROCODE_ADDR		0x07d4
#define R128_PM4_MICROCODE_DATAH	0x07dc
#define R128_PM4_MICROCODE_DATAL	0x07e0
#define R128_PM4_BUFFER_ADDR		0x07f0
#define R128_PM4_MICRO_CNTL		0x07fc
#	define R128_PM4_MICRO_FREERUN		(1 << 30)

/* CCE packets */
#define R128_CCE_PACKET0		0x00000000
#define R128_CCE_PACKET1		0x40000000
#define R128_CCE_PACKET2		0x80000000
#define R128_CCE_PACKET3		0xC0000000
#	define R128_3D_RNDR_GEN_INDX_PRIM	0x00002300

#define R128_CCE_VC_CNTL_PRIM_WALK_IND	0x00000010
#define R128_CCE_VC_CNTL_PRIM_WALK_LIST	0x00000020
#define R128_CCE_VC_CNTL_NUM_SHIFT	16
#define R128_MAX_VB_VERTS		0xffff

#define CCE_PACKET0(reg, n)	(R128_CCE_PACKET0 | ((n) << 16) | ((reg) >> 2))
#define R128_CCE_PACKET0_ONE_REG_WR	0x00008000	/* n+1 writes to reg */
#define CCE_PACKET1(reg0, reg1)	(R128_CCE_PACKET1 | \
				 (((reg1) >> 2) << 11) | ((reg0) >> 2))
#define CCE_PACKET2()		(R128_CCE_PACKET2)
#define CCE_PACKET3(pkt, n)	(R128_CCE_PACKET3 | (pkt) | ((n) << 16))

/* Bus master addresses of the ring are flagged as AGP space */
#define R128_AGP_OFFSET			0x02000000

#define R128_WATERMARK_L		16
#define R128_WATERMARK_M		8
#define R128_WATERMARK_N		8
#define R128_WATERMARK_K		128

/* Batch sequence number written by the CCE at the end of each batch */
#define R128_FENCE_REG			R128_GUI_SCRATCH_REG1

/* Dwords of a batch trailer: pixel cache flush and fence tag */
#define R128_TRAILER_DW			4
#define R128_HEADER_DW			2	/* pixel cache invalidation */

/* Free ring dwords, one is kept unused to tell a full from an empty ring */
static inline u32 r128_ring_space(struct r128_device *rdev)
{
	u32 rptr = R128_READ(R128_PM4_BUFFER_DL_RPTR) & rdev->ring_mask;

	return (rptr - rdev->ring_tail - 1) & rdev->ring_mask;
}

/* Early chips read 32 dwords past the end of the ring before wrapping,
 * the start of the ring is mirrored behind its end
 */
static inline void r128_ring_out(struct r128_device *rdev, u32 val)
{
	u32 i = rdev->ring_tail;

	rdev->ring[i] = cpu_to_le32(val);
	if (i < R128_RING_SHADOW)
		rdev->ring[rdev->ring_dw + i] = cpu_to_le32(val);
	rdev->ring_tail = (i + 1) & rdev->ring_mask;
}

#endif
