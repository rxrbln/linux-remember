/* mach64_drv.h -- Private header for mach64 driver -*- linux-c -*-
 * Created: Fri Nov 24 22:07:58 2000 by gareth@valinux.com
 */
/*
 * Copyright 2000 Gareth Hughes
 * Copyright 2002 Frank C. Earl
 * Copyright 2002-2003 Leif Delgass
 * Copyright 2026 René Rebe <rene@exactco.de>
 * All Rights Reserved.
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
 * THE COPYRIGHT OWNER(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors:
 *    Gareth Hughes <gareth@valinux.com>
 *    Frank C. Earl <fearl@airmail.net>
 *    Leif Delgass <ldelgass@retinalburn.net>
 *    José Fonseca <j_r_fonseca@yahoo.co.uk>
 */

#ifndef __MACH64_DRV_H__
#define __MACH64_DRV_H__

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
#include <drm/drm_ttm_vram_prime.h>
#include <drm/mach64_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#define DRIVER_AUTHOR		"Gareth Hughes, Leif Delgass, José Fonseca"

#define DRIVER_NAME		"mach64"
#define DRIVER_DESC		"ATI Rage Pro / Rage XL / Rage Mobility"

#define DRIVER_MAJOR		3
#define DRIVER_MINOR		0
#define DRIVER_PATCHLEVEL	0

/* One 16 kB GUI master descriptor table, split into a fixed range per
 * batch slot; a batch is one buffer fetched in 4 kB descriptors.
 */
#define MACH64_RING_SIZE	16384
#define MACH64_RING_ENTRIES	(MACH64_RING_SIZE / 16)
#define MACH64_SLOTS		8	/* one running, the others queued */
#define MACH64_SLOT_DESCS	(MACH64_RING_ENTRIES / MACH64_SLOTS)
#define MACH64_SLOT_SIZE	(64 * 1024)
#define MACH64_VERTEX_MAX	(32 * 1024)
#define MACH64_STATE_DWORDS	96	/* worst case state ahead of a draw */
#define MACH64_MAX_SUBMIT_BOS	65536
#define MACH64_MAX_SUBMIT_SIZE	(4 * 1024 * 1024)
#define MACH64_LOCKUP_TIMEOUT	(2 * HZ)

/* The top 2 kB of the 8 MB frame buffer space hold the register window */
#define MACH64_APERTURE_OFFSET	0x7ff800
#define MACH64_VRAM_LIMIT	0x7ff000

struct mach64_slot {
	__le32 *cpu;
	dma_addr_t bus;
	u32 len;		/* bytes of the batch queued in the slot */
	u32 end;		/* BM_GUI_TABLE after the last descriptor */
};

/* Cumulative counters, read from debugfs mach64_stats */
struct mach64_stats {
	atomic64_t submits;
	atomic64_t batches;
	atomic64_t cmd_bytes;
	atomic64_t vtx_bytes;
	atomic64_t submit_ns;
	atomic64_t validate_ns;
	atomic64_t kick_wait_ns;
	atomic64_t eol_irqs;
	atomic64_t polls;
	atomic64_t engine_acquires;
	atomic64_t engine_held_ns;
	atomic64_t resets;
	atomic64_t move_ns;
	atomic64_t moves[3][3];		/* [from][to] TTM_PL_SYSTEM/TT/VRAM */
	atomic64_t move_bytes[3][3];
};

struct mach64_device {
	struct drm_device drm;
	struct ttm_device bdev;

	void __iomem *mmio;
	resource_size_t fb_base;
	resource_size_t vram_size;
	u32 chip_id;

	/* GUI master descriptor table and batch buffers, batch seq lives in
	 * slot seq % MACH64_SLOTS
	 */
	__le32 *ring_cpu;
	dma_addr_t ring_bus;
	struct mach64_slot slot[MACH64_SLOTS];
	u32 tail;		/* fill of the slot being built */
	bool hw_dirty;		/* bus master setup needs reprogramming */

	/* AGP texturing, the aperture is addressed relative to AGP_BASE */
	struct agp_bridge_data *agp_bridge;
	u32 agp_base;
	u32 agp_cntl;
	unsigned long agp_tt_pages;

	/* Batch sequence numbers, also the dma_fence seqno: queued batches
	 * are built, emitted ones started on the engine
	 */
	spinlock_t fence_lock;
	u64 fence_context;
	u64 seq_queued;
	u64 seq_emitted;
	u64 seq_retired;
	struct list_head fence_list;
	wait_queue_head_t fence_queue;
	struct timer_list fence_timer;
	struct hrtimer poll_timer;	/* polls for the end of the running batch */
	unsigned long last_progress;
	struct work_struct reset_work;
	spinlock_t hw_lock;	/* bus master and interrupt registers */
	bool irq_requested;
	bool eol_irq_seen;	/* end of list interrupts arrive */

	struct mutex submit_lock;
	struct mach64_stats stats;

	/* DRM master owning the MMIO 2D engine */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;
	ktime_t engine_since;

	/* Scanout or console area pinned at the start of video memory */
	struct mach64_bo *reserve_bo;
	struct drm_file *reserve_owner;
};

struct mach64_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place places[2];
	u32 domain;
	u32 submit_first;	/* scratch of the submission holding the lock */
	u32 submit_flags;	/* scratch of the submission holding the lock */
};

struct mach64_fence {
	struct dma_fence base;
	struct list_head node;
};

static inline struct mach64_device *to_mach64_device(struct drm_device *dev)
{
	return container_of(dev, struct mach64_device, drm);
}

static inline struct mach64_device *bdev_to_mach64(struct ttm_device *bdev)
{
	return container_of(bdev, struct mach64_device, bdev);
}

static inline struct mach64_bo *to_mach64_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct mach64_bo, tbo.base);
}

static inline struct mach64_bo *ttm_to_mach64_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct mach64_bo, tbo);
}

static inline bool mach64_bo_in_agp(struct mach64_bo *bo)
{
	return bo->tbo.resource->mem_type == TTM_PL_TT;
}

/* Video memory or AGP aperture offset of a validated buffer */
static inline u32 mach64_bo_offset(struct mach64_bo *bo)
{
	return bo->tbo.resource->start << PAGE_SHIFT;
}

				/* mach64_dma.c */
int mach64_dma_init(struct mach64_device *mdev);
void mach64_dma_fini(struct mach64_device *mdev);
int mach64_do_wait_for_idle(struct mach64_device *mdev);
void mach64_engine_reset(struct mach64_device *mdev);
int mach64_ring_begin(struct mach64_device *mdev, unsigned int ndw);
void mach64_out_reg(struct mach64_device *mdev, u32 reg, u32 val);
void mach64_out_regs(struct mach64_device *mdev, u32 reg, unsigned int n,
		     const u32 *vals);
void mach64_out_le(struct mach64_device *mdev, const void *data,
		   unsigned int ndw);
int mach64_ring_kick(struct mach64_device *mdev);
int mach64_wait_idle_locked(struct mach64_device *mdev);
bool mach64_batch_done(struct mach64_device *mdev);
void mach64_dma_start_pending(struct mach64_device *mdev);
void mach64_dma_stop(struct mach64_device *mdev);
void mach64_stats_init(struct mach64_device *mdev);

				/* mach64_agp.c */
int mach64_agp_init(struct mach64_device *mdev);
void mach64_agp_fini(struct mach64_device *mdev);
void mach64_agp_setup(struct mach64_device *mdev);
int mach64_agp_ttm_init(struct mach64_device *mdev);
void mach64_agp_ttm_fini(struct mach64_device *mdev);

				/* mach64_irq.c */
int mach64_irq_init(struct mach64_device *mdev);
void mach64_irq_fini(struct mach64_device *mdev);
void mach64_irq_enable(struct mach64_device *mdev);
void mach64_fence_process(struct mach64_device *mdev);
struct dma_fence *mach64_fence_create(struct mach64_device *mdev, u64 seqno);
bool mach64_seq_retired(struct mach64_device *mdev, u64 seqno);
int mach64_seq_wait(struct mach64_device *mdev, u64 seqno);
void mach64_fence_fail_all(struct mach64_device *mdev);
void mach64_poll_start(struct mach64_device *mdev);

				/* mach64_ttm.c */
int mach64_ttm_init(struct mach64_device *mdev);
void mach64_ttm_fini(struct mach64_device *mdev);
int mach64_bo_create(struct mach64_device *mdev, u64 size, u32 domain,
		     struct mach64_bo **pbo);
int mach64_bo_create_pinned(struct mach64_device *mdev, u64 size,
			    struct mach64_bo **pbo);
void mach64_bo_put(struct mach64_bo *bo);
void mach64_bo_placement(struct mach64_bo *bo, u32 domain);
void mach64_bo_placement_texture(struct mach64_bo *bo, bool agp_only);
u32 mach64_aperture_swap(struct mach64_device *mdev);
bool mach64_agp_textures(struct mach64_device *mdev);
int mach64_gem_create_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv);
int mach64_gem_mmap_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int mach64_gem_wait_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int mach64_fb_reserve_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv);
int mach64_reserve_console(struct mach64_device *mdev);
void mach64_reserve_file_close(struct mach64_device *mdev,
			       struct drm_file *file_priv);

				/* mach64_submit.c */
int mach64_submit_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
int mach64_engine_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
void mach64_engine_release(struct mach64_device *mdev,
			   struct drm_file *file_priv);

/* ================================================================
 * Registers
 *
 * Offsets in the auxiliary register aperture: block 1 at 0x000, block 0
 * at 0x400.  The GUI master addresses the same layout at
 * MACH64_APERTURE_OFFSET of the frame buffer space.
 */

#define MACH64_READ(reg)	readl(mdev->mmio + (reg))
#define MACH64_WRITE(reg, val)	writel(val, mdev->mmio + (reg))

#define MACH64_AGP_BASE				0x0148
#define MACH64_AGP_CNTL				0x014c
#	define MACH64_AGP_APER_SIZE_MASK		0x0000003f
#	define MACH64_AGP_HIGH_PRIORITY_READ_EN		(1 << 16)
#	define MACH64_AGP_TRDY_MODE			(1 << 17)
#define MACH64_GUI_CNTL				0x0178
#	define MACH64_CMDFIFO_SIZE_MASK			0x00000003
#	define MACH64_CMDFIFO_SIZE_128			0x00000001
#define MACH64_BM_GUI_TABLE			0x01b8
#define MACH64_SETUP_CNTL			0x0304
#	define MACH64_SETUP_CNTL_MASK			0x0000007d

#define MACH64_CRTC_V_TOTAL_DISP		0x0408
#	define MACH64_CRTC_V_DISP_SHIFT			16
#	define MACH64_CRTC_V_DISP_MASK			0x07ff0000
#define MACH64_CRTC_OFF_PITCH			0x0414
#	define MACH64_CRTC_OFFSET_MASK			0x000fffff
#	define MACH64_CRTC_PITCH_SHIFT			22
#define MACH64_CRTC_INT_CNTL			0x0418
#	define MACH64_CRTC_BUSMASTER_EOL_INT_EN		(1 << 24)
#	define MACH64_CRTC_BUSMASTER_EOL_INT		(1 << 25)
#	define MACH64_CRTC_INT_ACKS			0xcaaaa514
#define MACH64_CRTC_GEN_CNTL			0x041c
#	define MACH64_CRTC_PIX_WIDTH_SHIFT		8
#	define MACH64_CRTC_PIX_WIDTH_MASK		0x00000700
#	define MACH64_CRTC_EXT_DISP_EN			(1 << 24)
#define MACH64_MEM_BUF_CNTL			0x042c	/* VTB and later */
#	define MACH64_INVALIDATE_RB_CACHE		(1 << 23)

#define MACH64_BUS_CNTL				0x04a0
#	define MACH64_BUS_MASTER_DIS			(1 << 6)
#	define MACH64_BUS_FIFO_ERR_ACK			(1 << 21)
#	define MACH64_BUS_HOST_ERR_ACK			(1 << 23)
#	define MACH64_BUS_EXT_REG_EN			(1 << 27)
#define MACH64_MEM_CNTL				0x04b0
#	define MACH64_MEM_SIZE_MASK			0x0000000f
#	define MACH64_MEM_LOWER_APER_ENDIAN_SHIFT	24
#	define MACH64_MEM_LOWER_APER_ENDIAN_MASK	0x03000000
#define MACH64_GEN_TEST_CNTL			0x04d0
#	define MACH64_GUI_ENGINE_ENABLE			(1 << 8)

#define MACH64_DST_OFF_PITCH			0x0500
#define MACH64_DST_Y_X				0x050c
#define MACH64_DST_HEIGHT_WIDTH			0x0518
#define MACH64_DST_CNTL				0x0530
#	define MACH64_DST_X_LEFT_TO_RIGHT		(1 << 0)
#	define MACH64_DST_Y_TOP_TO_BOTTOM		(1 << 1)
#define MACH64_Z_OFF_PITCH			0x0548
#define MACH64_Z_CNTL				0x054c
#	define MACH64_Z_EN				(1 << 0)
#	define MACH64_Z_TEST_MASK			(7 << 4)
#	define MACH64_Z_MASK_EN				(1 << 8)
#define MACH64_ALPHA_TST_CNTL			0x0550

#define MACH64_SRC_OFF_PITCH			0x0580
#define MACH64_SRC_Y_X				0x058c
#define MACH64_SRC_WIDTH1			0x0590
#define MACH64_SRC_CNTL				0x05b4
#	define MACH64_SRC_BM_ENABLE			(1 << 8)
#	define MACH64_SRC_BM_SYNC			(1 << 9)
#	define MACH64_SRC_BM_OP_SYSTEM_TO_REG		(3 << 10)
#define MACH64_TEX_0_OFF			0x05c0
#define MACH64_TEX_LEVELS			11
#define MACH64_SCALE_3D_CNTL			0x05fc
#	define MACH64_SCALE_3D_FCN_MASK			(3 << 6)
#	define MACH64_SCALE_3D_FCN_TEXTURE		(2 << 6)
#	define MACH64_SCALE_3D_FCN_SHADE		(3 << 6)
#	define MACH64_MIP_MAP_DISABLE			(1 << 24)
#	define MACH64_SRC_3D_HOST_FIFO			(1u << 31)

#define MACH64_BM_ADDR				0x0648
#define MACH64_BM_GUI_TABLE_CMD			0x064c
#	define MACH64_CIRCULAR_BUF_SIZE_16KB		(0 << 0)

#define MACH64_SC_LEFT_RIGHT			0x06a8
#define MACH64_SC_TOP_BOTTOM			0x06b4
#define MACH64_DP_FOG_CLR			0x06c4
#define MACH64_DP_FRGD_CLR			0x06c4
#define MACH64_DP_WRITE_MASK			0x06c8
#define MACH64_DP_PIX_WIDTH			0x06d0
#	define MACH64_DP_DST_PIX_WIDTH_SHIFT		0
#	define MACH64_DP_COMP_PIX_WIDTH_SHIFT		4
#	define MACH64_DP_SRC_PIX_WIDTH_SHIFT		8
#	define MACH64_DP_HOST_PIX_WIDTH_SHIFT		16
#	define MACH64_DP_SCALE_PIX_WIDTH_SHIFT		28
#define MACH64_DP_MIX				0x06d4
#	define MACH64_DP_MIX_MASK			0x001f001f
#	define MACH64_BKGD_MIX_D			(3 << 0)
#	define MACH64_FRGD_MIX_S			(7 << 16)
#define MACH64_DP_SRC				0x06d8
#	define MACH64_BKGD_SRC_BKGD_CLR			(0 << 0)
#	define MACH64_BKGD_SRC_FRGD_CLR			(1 << 0)
#	define MACH64_BKGD_SRC_3D			(5 << 0)
#	define MACH64_FRGD_SRC_FRGD_CLR			(1 << 8)
#	define MACH64_FRGD_SRC_BLIT			(3 << 8)
#	define MACH64_FRGD_SRC_3D			(5 << 8)
#	define MACH64_MONO_SRC_ONE			(0 << 16)
#define MACH64_DST_X_Y				0x06e8
#define MACH64_DST_WIDTH_HEIGHT			0x06ec
#define MACH64_CLR_CMP_CNTL			0x0708
#define MACH64_FIFO_STAT			0x0710
#	define MACH64_FIFO_SLOT_MASK			0x0000ffff
#define MACH64_GUI_STAT				0x0738
#	define MACH64_GUI_ACTIVE			(1 << 0)
#define MACH64_TEX_SIZE_PITCH			0x0770
#define MACH64_TEX_CNTL				0x0774
#	define MACH64_TEXTURE_COMPOSITE			(1 << 8)
#	define MACH64_TEXTURE_TILING			(1 << 14)
#	define MACH64_COMPOSITE_TEX_TILING		(1 << 15)
#	define MACH64_TEX_SRC_AGP			(1 << 20)
#	define MACH64_TEX_VQ_COMPRESSED			(1 << 21)
#	define MACH64_COMP_TEX_VQ_COMPRESSED		(1 << 22)
#	define MACH64_TEX_CACHE_FLUSH			(1 << 23)
#define MACH64_SECONDARY_TEX_OFF		0x0778

/* Setup engine registers accepted in vertex packets, as block 1 indices:
 * VERTEX_1_S (0x240) up to ONE_OVER_AREA_UC (0x300), excluding SETUP_CNTL,
 * and the secondary texture coordinates (0x328 - 0x33c)
 */
#define MACH64_VTX_REG_FIRST			0x0190
#define MACH64_VTX_REG_LAST			0x01c0
#define MACH64_VTX_REG2_FIRST			0x01ca
#define MACH64_VTX_REG2_LAST			0x01cf

/* ================================================================
 * GUI master command stream
 *
 * Registers are written in blocks: a header with the register index and
 * the number of values minus one in the upper half, followed by the values.
 */

#define DWMREG0		0x0400
#define DWMREG0_END	0x07ff
#define DWMREG1		0x0000
#define DWMREG1_END	0x03ff

#define ISREG0(r)	(((r) >= DWMREG0) && ((r) <= DWMREG0_END))
#define DMAREG0(r)	(((r) - DWMREG0) >> 2)
#define DMAREG1(r)	((((r) - DWMREG1) >> 2) | 0x0100)
#define DMAREG(r)	(ISREG0(r) ? DMAREG0(r) : DMAREG1(r))

/* DMA descriptor fields, loaded into the BM_* registers */
#define MACH64_DMA_FRAME_BUF_OFFSET	0
#define MACH64_DMA_SYS_MEM_ADDR		1
#define MACH64_DMA_COMMAND		2
#define MACH64_DMA_RESERVED		3

#define MACH64_DMA_HOLD_OFFSET		(1 << 30)	/* keep BM_FRAME_BUF_OFFSET */
#define MACH64_DMA_EOL			(1u << 31)	/* end of descriptor list */

#define MACH64_DMA_CHUNKSIZE		0x1000		/* bytes per descriptor */

/* Bytes per pixel of a DP_PIX_WIDTH datatype, 0 if unsupported */
static inline unsigned int mach64_format_cpp(u32 format)
{
	switch (format) {
	case MACH64_DATATYPE_RGB332:
		return 1;
	case MACH64_DATATYPE_ARGB1555:
	case MACH64_DATATYPE_RGB565:
	case MACH64_DATATYPE_VYUY422:
	case MACH64_DATATYPE_YVYU422:
	case MACH64_DATATYPE_ARGB4444:
		return 2;
	case MACH64_DATATYPE_ARGB8888:
		return 4;
	default:
		return 0;
	}
}

#endif
