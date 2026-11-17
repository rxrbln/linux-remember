/* mga_drv.h -- Private header for the Matrox 1064SG/2164W/G200/G400 driver -*- linux-c -*-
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
 * VA LINUX SYSTEMS AND/OR ITS SUPPLIERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors:
 *    Gareth Hughes <gareth@valinux.com>
 */

#ifndef __MGA_DRV_H__
#define __MGA_DRV_H__

#include <linux/agp_backend.h>
#include <linux/dma-fence.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/irqreturn.h>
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
#include <drm/mga_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#define DRIVER_AUTHOR		"Gareth Hughes, VA Linux Systems Inc."

#define DRIVER_NAME		"mga"
#define DRIVER_DESC		"Matrox Mystique/Millennium II/G200/G400"

#define DRIVER_MAJOR		4
#define DRIVER_MINOR		1	/* 1: MGA_SCANOUT */
#define DRIVER_PATCHLEVEL	0

#define MGA_PRIM_SLOTS		8	/* one running, the others queued */
#define MGA_PRIM_SLOT_SIZE	(64 * 1024)
#define MGA_VTX_CHUNK_SIZE	(64 * 1024)
#define MGA_VTX_CHUNKS		32
#define MGA_WARP_UCODE_SIZE	32768
#define MGA_MAX_SUBMIT_BOS	65536
#define MGA_MAX_SUBMIT_SIZE	(4 * 1024 * 1024)
#define MGA_LOCKUP_TIMEOUT	(2 * HZ)
#define MGA_AGP_DMA_WARP_OFS	(MGA_PRIM_SLOTS * MGA_PRIM_SLOT_SIZE + \
				 MGA_VTX_CHUNKS * MGA_VTX_CHUNK_SIZE)

struct mga_prim_slot {
	u8 *cpu;
	u32 bus;		/* PCI or AGP bus address */
	u32 len;		/* bytes of the batch queued in the slot */
};

struct mga_vtx_chunk {
	void *cpu;
	u32 bus;		/* PCI or AGP bus address */
	u64 seqno;		/* batch that last used the chunk */
};

/* Cumulative counters, read from debugfs mga_stats */
struct mga_stats {
	atomic64_t submits;
	atomic64_t batches;
	atomic64_t cmd_bytes;
	atomic64_t vtx_bytes;
	atomic64_t submit_ns;
	atomic64_t validate_ns;
	atomic64_t kick_wait_ns;
	atomic64_t seq_wait_ns;
	atomic64_t idle_poll_ns;
	atomic64_t copy_ns;		/* user packets and vertex chunks */
	atomic64_t gpu_starved_ns;	/* engine done and nothing queued */
	atomic64_t engine_acquires;
	atomic64_t engine_held_ns;
	atomic64_t move_ns;
	atomic64_t moves[3][3];		/* [from][to] TTM_PL_SYSTEM/TT/VRAM */
	atomic64_t move_bytes[3][3];
	atomic64_t move_pair_ns[3][3];
	atomic64_t evictions;
	atomic64_t evict_nocopy;	/* evictions to a valid system copy */
};

struct mga_device {
	struct drm_device drm;
	struct ttm_device bdev;

	void __iomem *mmio;
	resource_size_t fb_base;
	resource_size_t vram_size;
	int chipset;
	bool sgram;
	u32 clear_cmd;

	/* WARP microcode, bus addresses of the pipes */
	void *warp_cpu;
	u32 warp_bus;
	u32 wagp_enable;	/* MGA_WAGP_ENABLE for microcode in AGP */
	u32 warp_pipe_phys[MGA_MAX_WARP_PIPES];
	unsigned int warp_pipe;	/* currently loaded pipe, ~0 if unknown */

	/* Primary DMA slots, batch seq lives in slot seq % MGA_PRIM_SLOTS */
	struct mga_prim_slot prim[MGA_PRIM_SLOTS];
	u32 prim_tail;		/* fill of the slot being built */
	bool dma_started;	/* primary DMA ran since init or reset */
	bool dma_ended;	/* soft trap of the running batch seen, fence_lock */
	bool pio;		/* batches written to DMAWIN by the CPU */
	bool storm_flush;	/* 051a/051b: 8 MACCESS writes before idle waits */
	u32 storm_fastblt;	/* 2164W WRAM fast bitblt below this, 0: none */
	bool storm_vga_mode;	/* display in VGA emulation: no drawing (MGA_ENGINE) */
	u32 storm_maccess;	/* last MACCESS of the stream */

	/* 1064SG/2164W batch completion without DWGSYNC: the last batch of a
	 * submission fills one pixel of this private VRAM page with its seq
	 */
	u32 marker_offset;
	u32 __iomem *marker;

	/* CPU written batches are fed to DMAWIN by this worker */
	struct workqueue_struct *pio_wq;
	struct work_struct pio_work;
	__le32 *storm_list;	/* 1064SG/2164W primary list, batches run as */
	u32 storm_list_bus;	/* secondary buffers like the Win9x HAL does */
	u32 storm_list_tail;

	struct mga_vtx_chunk vtx[MGA_VTX_CHUNKS];
	unsigned int vtx_next;
	/* setup DMA lists packed into list_chunk up to list_used bytes */
	struct mga_vtx_chunk *list_chunk;
	u32 list_used;
	/* vertex bytes fetched by reference in batch fetch_seq, see mga_vtx_fetch */
	u64 fetch_seq;
	u64 fetch_bytes;

	/* AGP: DMA buffers at the top of the aperture, texturing below */
	struct agp_bridge_data *agp_bridge;
	struct agp_memory *agp_mem;
	void *agp_dma_cpu;
	u32 agp_dma_bus;
	u32 agp_base;
	unsigned long agp_tt_pages;
	u32 dma_access;		/* MGA_PAGPXFER for AGP DMA */

	/* DMA byte swapping (and mode) of the display driver, restored on
	 * engine handover
	 */
	u32 ddx_dmadatasiz;
	bool ddx_dmadatasiz_saved;	/* by a release of the display driver */

	/* Batch sequence numbers, also the dma_fence seqno: queued batches are
	 * built, emitted ones started on the engine
	 */
	spinlock_t fence_lock;
	u64 fence_context;
	u64 seq_queued;
	u64 seq_emitted;
	u64 seq_retired;
	ktime_t starved_since;		/* 0 while a batch runs or waits */
	struct list_head fence_list;
	wait_queue_head_t fence_queue;
	struct timer_list fence_timer;
	struct hrtimer idle_timer;	/* polls the drawing engine after the tag */
	unsigned long last_progress;
	u32 progress_addr;		/* PRIMADDRESS at the last progress check */
	struct work_struct reset_work;
	spinlock_t hw_lock;	/* PRIMEND/ICLEAR access from irq */
	bool irq_requested;

	struct mutex submit_lock;
	struct mga_stats stats;

	/* DRM master owning the MMIO 2D engine */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;
	ktime_t engine_since;

	/* Submissions waiting for an importer's render (PRIME) */
	struct drm_ttm_vram_prime_queue *prime_queue;

	/* Scanout or console area pinned at the start of video memory */
	struct mga_bo *reserve_bo;
	struct drm_file *reserve_owner;
	struct list_head scanout_pins;	/* page flip buffers, pinned */
	unsigned int scanout_nr;
	u32 reserve_handle;
};

struct mga_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place places[2];
	u32 domain;
	bool submit_vram_only;	/* scratch of the submission holding the lock */
	bool sys_valid;		/* in VRAM: the system pages hold the same data */
	bool gpu_written;	/* the engine wrote it: no system copy is kept */
	u32 submit_flags;	/* same, combined MGA_SUBMIT_BO_* of duplicates */
};

struct mga_fence {
	struct dma_fence base;
	struct list_head node;
};

static inline struct mga_device *to_mga_device(struct drm_device *dev)
{
	return container_of(dev, struct mga_device, drm);
}

static inline struct mga_device *bdev_to_mga(struct ttm_device *bdev)
{
	return container_of(bdev, struct mga_device, bdev);
}

static inline struct mga_bo *to_mga_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct mga_bo, tbo.base);
}

/* MGA_GEM_DOMAIN_VERTEX: contiguous cached memory, not a TTM object */
struct mga_vtx_obj {
	struct drm_gem_object base;
	struct page *page;
	dma_addr_t bus;
};

static inline struct mga_vtx_obj *to_mga_vtx(struct drm_gem_object *gem)
{
	return container_of(gem, struct mga_vtx_obj, base);
}

bool mga_is_vtx(const struct drm_gem_object *gem);
bool mga_vtx_supported(struct mga_device *mdev);
int mga_vtx_create(struct mga_device *mdev, u64 size, struct drm_file *file, u32 *handle);
void mga_vtx_sync_for_device(struct mga_vtx_obj *vo, u32 offset, u32 size);
const void *mga_vtx_vaddr(struct mga_vtx_obj *vo);
u32 mga_vtx_indexed_stride(struct mga_device *mdev);
int mga_vtx_fetch(struct mga_device *mdev, u64 bytes);

/* Buffers with a valid system copy are evicted first, without a copy */
#define MGA_BO_PRIO_SYS_COPY	0
#define MGA_BO_PRIO		1

static inline struct mga_bo *ttm_to_mga_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct mga_bo, tbo);
}

/* Reserved: the LRU list follows the priority at the next touch */
static inline void mga_bo_set_sys_valid(struct mga_bo *bo, bool valid)
{
	bo->sys_valid = valid;
	bo->tbo.priority = valid ? MGA_BO_PRIO_SYS_COPY : MGA_BO_PRIO;
}

/* Video memory address of a buffer validated into VRAM */
static inline u32 mga_bo_vram_offset(struct mga_bo *bo)
{
	return bo->tbo.resource->start << PAGE_SHIFT;
}

/* MGA-1064SG (Mystique) and MGA-2164W (Millennium II): no WARP setup engine,
 * no AGP texturing, no DWGSYNC and no source/destination origin registers
 */
static inline bool mga_is_storm(struct mga_device *mdev)
{
	return mdev->chipset == MGA_CARD_TYPE_1064SG ||
	       mdev->chipset == MGA_CARD_TYPE_2164W;
}

static inline bool mga_bo_in_agp(struct mga_bo *bo)
{
	return bo->tbo.resource->mem_type == TTM_PL_TT;
}

				/* mga_dma.c */
int mga_dma_init(struct mga_device *mdev);
void mga_dma_fini(struct mga_device *mdev);
int mga_do_wait_for_idle(struct mga_device *mdev);
void mga_engine_reset(struct mga_device *mdev);
int mga_ring_begin(struct mga_device *mdev, unsigned int nblocks);
void mga_ring_block(struct mga_device *mdev, u32 reg0, u32 val0,
		    u32 reg1, u32 val1, u32 reg2, u32 val2, u32 reg3, u32 val3);
void mga_ring_raw(struct mga_device *mdev, const u32 *blocks, u32 nblocks);
int mga_ring_kick(struct mga_device *mdev);
int mga_ring_kick_final(struct mga_device *mdev);
int mga_wait_idle_locked(struct mga_device *mdev);
int mga_vtx_alloc(struct mga_device *mdev, struct mga_vtx_chunk **chunk);
void mga_dma_save_swap(struct mga_device *mdev);
void mga_dma_start_pending(struct mga_device *mdev);
void mga_dma_restore_swap(struct mga_device *mdev);

				/* mga_agp.c */
int mga_agp_init(struct mga_device *mdev);
void mga_agp_fini(struct mga_device *mdev);
int mga_agp_ttm_init(struct mga_device *mdev);
void mga_agp_ttm_fini(struct mga_device *mdev);

				/* mga_warp.c */
int mga_warp_install_microcode(struct mga_device *mdev);
int mga_warp_init(struct mga_device *mdev);

				/* mga_irq.c */
int mga_irq_init(struct mga_device *mdev);
void mga_irq_fini(struct mga_device *mdev);
void mga_fence_process(struct mga_device *mdev);
void mga_fence_poll_arm(struct mga_device *mdev);
struct dma_fence *mga_fence_create(struct mga_device *mdev, u64 seqno);
bool mga_seq_retired(struct mga_device *mdev, u64 seqno);
int mga_seq_wait(struct mga_device *mdev, u64 seqno);
void mga_fence_fail_all(struct mga_device *mdev);
bool mga_storm_marker_retire(struct mga_device *mdev, u64 *seq);
bool mga_softrap_ack(struct mga_device *mdev);

void mga_stats_init(struct mga_device *mdev);

				/* mga_ttm.c */
int mga_ttm_init(struct mga_device *mdev);
void mga_ttm_fini(struct mga_device *mdev);
int mga_bo_create(struct mga_device *mdev, u64 size, u32 domain,
		  struct mga_bo **pbo);
int mga_bo_create_pinned_anywhere(struct mga_device *mdev, u64 size,
				  struct mga_bo **pbo);
int mga_bo_create_pinned(struct mga_device *mdev, u64 size,
			 struct mga_bo **pbo);
void mga_bo_put(struct mga_bo *bo);
void mga_bo_placement(struct mga_bo *bo, u32 domain);
void mga_bo_placement_texture(struct mga_bo *bo);
u32 mga_aperture_swap(struct mga_device *mdev);
int mga_gem_create_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
int mga_gem_mmap_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv);
int mga_gem_wait_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv);
int mga_fb_reserve_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
int mga_reserve_console(struct mga_device *mdev);
void mga_reserve_file_close(struct mga_device *mdev, struct drm_file *file_priv);
int mga_scanout_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv);
void mga_scanout_file_close(struct mga_device *mdev, struct drm_file *file_priv);

				/* mga_prime.c */
struct dma_buf *mga_gem_prime_export(struct drm_gem_object *gem, int flags);

				/* mga_submit.c */
int mga_queue_init(struct mga_device *mdev);
void mga_queue_fini(struct mga_device *mdev);
int mga_submit_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv);
int mga_engine_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv);
void mga_engine_release(struct mga_device *mdev, struct drm_file *file_priv);

#define MGA_READ8(reg)		readb(mdev->mmio + (reg))
#define MGA_READ(reg)		readl(mdev->mmio + (reg))
#define MGA_WRITE8(reg, val)	writeb(val, mdev->mmio + (reg))
#define MGA_WRITE(reg, val)	writel(val, mdev->mmio + (reg))

#define MGA_DMAWIN_SIZE	0x1c00	/* pseudo-DMA window at the start of MMIO */

#define DWGREG0		0x1c00
#define DWGREG0_END	0x1dff
#define DWGREG1		0x2c00
#define DWGREG1_END	0x2dff

#define ISREG0(r)	(r >= DWGREG0 && r <= DWGREG0_END)
#define DMAREG0(r)	(u8)((r - DWGREG0) >> 2)
#define DMAREG1(r)	(u8)(((r - DWGREG1) >> 2) | 0x80)
#define DMAREG(r)	(ISREG0(r) ? DMAREG0(r) : DMAREG1(r))

#define DMA_BLOCK_SIZE	(5 * sizeof(u32))

#define DMA_BLOCK(r0, v0, r1, v1, r2, v2, r3, v3) \
	mga_ring_block(mdev, r0, v0, r1, v1, r2, v2, r3, v3)

#define MGA_ENGINE_IDLE_MASK		(MGA_SOFTRAPEN |		\
					 MGA_DWGENGSTS |		\
					 MGA_ENDPRDMASTS)

/* A reduced set of the mga registers.
 */
#define MGA_CRTC_INDEX			0x1fd4
#define MGA_CRTC_DATA			0x1fd5
#define MGA_CRTCEXT_INDEX		0x1fde
#define MGA_CRTCEXT_DATA		0x1fdf
#	define MGA_CRTCEXT3_MGAMODE		(1 << 7)

#define MGA_ALPHACTRL			0x2c7c
#define MGA_AR0				0x1c60
#define MGA_AR1				0x1c64
#define MGA_AR2				0x1c68
#define MGA_AR3				0x1c6c
#define MGA_AR4				0x1c70
#define MGA_AR5				0x1c74
#define MGA_AR6				0x1c78
#define MGA_BCOL			0x1c20

#define MGA_CXBNDRY			0x1c80
#define MGA_CXLEFT			0x1ca0
#define MGA_CXRIGHT			0x1ca4

#define MGA_DMAPAD			0x1c54
#define MGA_DR0				0x1cc0
#define MGA_DR15			0x1cfc
#define MGA_DSTORG			0x2cb8
#define MGA_DWGCTL			0x1c00
#	define MGA_OPCOD_MASK			(15 << 0)
#	define MGA_OPCOD_TRAP			(4 << 0)
#	define MGA_OPCOD_TEXTURE_TRAP		(6 << 0)
#	define MGA_OPCOD_BITBLT			(8 << 0)
#	define MGA_OPCOD_ILOAD			(9 << 0)
#	define MGA_ATYPE_MASK			(7 << 4)
#	define MGA_ATYPE_RPL			(0 << 4)
#	define MGA_ATYPE_RSTR			(1 << 4)
#	define MGA_ATYPE_ZI			(3 << 4)
#	define MGA_ATYPE_BLK			(4 << 4)
#	define MGA_ATYPE_I			(7 << 4)
#	define MGA_LINEAR			(1 << 7)
#	define MGA_ZMODE_MASK			(7 << 8)
#	define MGA_ZMODE_NOZCMP			(0 << 8)
#	define MGA_ZMODE_ZE			(2 << 8)
#	define MGA_ZMODE_ZNE			(3 << 8)
#	define MGA_ZMODE_ZLT			(4 << 8)
#	define MGA_ZMODE_ZLTE			(5 << 8)
#	define MGA_ZMODE_ZGT			(6 << 8)
#	define MGA_ZMODE_ZGTE			(7 << 8)
#	define MGA_SOLID			(1 << 11)
#	define MGA_ARZERO			(1 << 12)
#	define MGA_SGNZERO			(1 << 13)
#	define MGA_SHIFTZERO			(1 << 14)
#	define MGA_BOP_MASK			(15 << 16)
#	define MGA_BOP_ZERO			(0 << 16)
#	define MGA_BOP_DST			(10 << 16)
#	define MGA_BOP_SRC			(12 << 16)
#	define MGA_BOP_ONE			(15 << 16)
#	define MGA_TRANS_SHIFT			20
#	define MGA_TRANS_MASK			(15 << 20)
#	define MGA_BLTMOD_MASK			(15 << 25)
#	define MGA_BLTMOD_BMONOLEF		(0 << 25)
#	define MGA_BLTMOD_BMONOWF		(4 << 25)
#	define MGA_BLTMOD_PLAN			(1 << 25)
#	define MGA_BLTMOD_BFCOL			(2 << 25)
#	define MGA_BLTMOD_BU32BGR		(3 << 25)
#	define MGA_BLTMOD_BU32RGB		(7 << 25)
#	define MGA_BLTMOD_BU24BGR		(11 << 25)
#	define MGA_BLTMOD_BU24RGB		(15 << 25)
#	define MGA_PATTERN			(1 << 29)
#	define MGA_TRANSC			(1 << 30)
#	define MGA_CLIPDIS			(1 << 31)
#define MGA_DWGSYNC			0x2c4c

#define MGA_FCOL			0x1c24
#define MGA_FIFOSTATUS			0x1e10
#	define MGA_FIFOCOUNT_MASK		0x7f
#	define MGA_BEMPTY			(1 << 9)
#define MGA_FOGCOL			0x1cf4
#define MGA_FXBNDRY			0x1c84
#define MGA_FXLEFT			0x1ca8
#define MGA_FXRIGHT			0x1cac

#define MGA_ICLEAR			0x1e18
#	define MGA_SOFTRAPICLR			(1 << 0)
#	define MGA_VLINEICLR			(1 << 5)
#define MGA_IEN				0x1e1c
#	define MGA_SOFTRAPIEN			(1 << 0)
#	define MGA_VLINEIEN			(1 << 5)

#define MGA_LEN				0x1c5c

#define MGA_MACCESS			0x1c04
#	define MGA_MA_PWIDTH_MASK		(3 << 0)
#	define MGA_MA_PWIDTH_8			(0 << 0)
#	define MGA_MA_PWIDTH_16			(1 << 0)
#	define MGA_MA_PWIDTH_32			(2 << 0)
#	define MGA_MA_ZWIDTH_MASK		(3 << 3)
#	define MGA_MA_ZWIDTH_16			(0 << 3)
#	define MGA_MA_ZWIDTH_32			(1 << 3)
#	define MGA_MA_ZWIDTH_15			(2 << 3)
#	define MGA_MA_ZWIDTH_24			(3 << 3)
#	define MGA_MA_FOGEN			(1 << 26)
#	define MGA_MA_NODITHER			(1 << 30)
#	define MGA_MA_DIT555			(1u << 31)

#define MGA_OPMODE			0x1e54
#	define MGA_OPMODE_DMAMOD_MASK		(3 << 2)
#	define MGA_OPMODE_DMADATASIZ_MASK	(3 << 8)
#	define MGA_OPMODE_DIRDATASIZ_MASK	(3 << 16)
#	define MGA_OPMODE_DIRDATASIZ_SHIFT	16

#define MGA_PITCH			0x1c8c
#define MGA_PLNWT			0x1c1c
#define MGA_PRIMADDRESS			0x1e58
#	define MGA_DMA_GENERAL			(0 << 0)
#	define MGA_DMA_BLIT			(1 << 0)
#	define MGA_DMA_VECTOR			(2 << 0)
#	define MGA_DMA_VERTEX			(3 << 0)
#define MGA_PRIMEND			0x1e5c
#	define MGA_PRIMNOSTART			(1 << 0)
#	define MGA_PAGPXFER			(1 << 1)
#define MGA_PRIMPTR			0x1e50
#	define MGA_PRIMPTREN0			(1 << 0)
#	define MGA_PRIMPTREN1			(1 << 1)

#define MGA_RST				0x1e40
#	define MGA_SOFTRESET			(1 << 0)
#	define MGA_SOFTEXTRST			(1 << 1)

#define MGA_SECADDRESS			0x2c40
#define MGA_SECEND			0x2c44
#define MGA_SETUPADDRESS		0x2cd0
#define MGA_SETUPEND			0x2cd4
#define MGA_SGN				0x1c58
#define MGA_SOFTRAP			0x2c48
#define MGA_SRCORG			0x2cb4
#	define MGA_SRMMAP_MASK			(1 << 0)
#	define MGA_SRCMAP_FB			(0 << 0)
#	define MGA_SRCMAP_SYSMEM		(1 << 0)
#	define MGA_SRCACC_MASK			(1 << 1)
#	define MGA_SRCACC_PCI			(0 << 1)
#	define MGA_SRCACC_AGP			(1 << 1)
#define MGA_STATUS			0x1e14
#	define MGA_SOFTRAPEN			(1 << 0)
#	define MGA_VSYNCPEN			(1 << 4)
#	define MGA_VLINEPEN			(1 << 5)
#	define MGA_DWGENGSTS			(1 << 16)
#	define MGA_ENDPRDMASTS			(1 << 17)
#define MGA_STENCIL			0x2cc8
#define MGA_STENCILCTL			0x2ccc

#define MGA_TDUALSTAGE0			0x2cf8
#define MGA_TDUALSTAGE1			0x2cfc
#define MGA_TEXBORDERCOL		0x2c5c
#define MGA_TEXCTL			0x2c30
#	define MGA_TMC_TFORMAT_MASK		(15 << 0)
#	define MGA_TMC_TPITCHLIN		(1 << 8)
#	define MGA_TMC_TPITCHEXT_SHIFT		9
#	define MGA_TMC_TPITCHEXT_MASK		(0x7ff << 9)
#	define MGA_TMC_TPITCH_SHIFT		16	/* 1064SG/2164W: 8 << n texels */
#	define MGA_TMC_TPITCH_MASK		(7 << 16)
#define MGA_TEXCTL2			0x2c3c
#	define MGA_DUALTEX			(1 << 7)
#	define MGA_G400_TC2_MAGIC		(1 << 15)
#	define MGA_MAP1_ENABLE			(1u << 31)
#define MGA_TEXFILTER			0x2c58
#	define MGA_TF_MAPNBHIGH			(1 << 18)
#	define MGA_TF_MAPNB_SHIFT		29
#define MGA_TEXHEIGHT			0x2c2c
#	define MGA_TH_THMASK_SHIFT		18
#	define MGA_TH_THMASK_MASK		(0x7ff << 18)
#define MGA_TEXORG			0x2c24
#	define MGA_TEXORGMAP_MASK		(1 << 0)
#	define MGA_TEXORGMAP_FB			(0 << 0)
#	define MGA_TEXORGMAP_SYSMEM		(1 << 0)
#	define MGA_TEXORGACC_MASK		(1 << 1)
#	define MGA_TEXORGACC_PCI		(0 << 1)
#	define MGA_TEXORGACC_AGP		(1 << 1)
#	define MGA_TEXORGOFFSETSEL		(1 << 2)
#	define MGA_TEXORG_ADDR_MASK		(~0x1fu)
#define MGA_TMR0			0x2c00
#define MGA_TMR8			0x2c20
#define MGA_TEXORG1			0x2ca4
#define MGA_TEXORG2			0x2ca8
#define MGA_TEXORG3			0x2cac
#define MGA_TEXORG4			0x2cb0
#define MGA_TEXTRANS			0x2c34
#define MGA_TEXTRANSHIGH		0x2c38
#define MGA_TEXWIDTH			0x2c28
#	define MGA_TW_TWMASK_SHIFT		18
#	define MGA_TW_TWMASK_MASK		(0x7ff << 18)

#define MGA_WACCEPTSEQ			0x1dd4
#define MGA_WCODEADDR			0x1e6c
#define MGA_WFLAG			0x1dc4
#define MGA_WFLAG1			0x1de0
#define MGA_WFLAGNB			0x1e64
#define MGA_WFLAGNB1			0x1e08
#define MGA_WGETMSB			0x1dc8
#define MGA_WIADDR			0x1dc0
#define MGA_WIADDR2			0x1dd8
#	define MGA_WMODE_SUSPEND		(0 << 0)
#	define MGA_WMODE_RESUME			(1 << 0)
#	define MGA_WMODE_JUMP			(2 << 0)
#	define MGA_WMODE_START			(3 << 0)
#	define MGA_WAGP_ENABLE			(1 << 2)
#define MGA_WMISC			0x1e70
#	define MGA_WUCODECACHE_ENABLE		(1 << 0)
#	define MGA_WMASTER_ENABLE		(1 << 1)
#	define MGA_WCACHEFLUSH_ENABLE		(1 << 3)
#define MGA_WVRTXSZ			0x1dcc

#define MGA_XDST			0x1cb0
#define MGA_YBOT			0x1c9c
#define MGA_YDST			0x1c90
#define MGA_YDSTLEN			0x1c88
#define MGA_YDSTORG			0x1c94
#define MGA_YTOP			0x1c98

#define MGA_ZORG			0x1c0c

/* This finishes the current batch of commands
 */
#define MGA_EXEC			0x0100

/* Warp registers
 */
#define MGA_WR24			0x2d60
#define MGA_WR25			0x2d64
#define MGA_WR34			0x2d88
#define MGA_WR42			0x2da8
#define MGA_WR49			0x2dc4
#define MGA_WR52			0x2dd0
#define MGA_WR53			0x2dd4
#define MGA_WR54			0x2dd8
#define MGA_WR56			0x2de0
#define MGA_WR57			0x2de4
#define MGA_WR60			0x2df0
#define MGA_WR61			0x2df4
#define MGA_WR62			0x2df8
#	define MGA_G400_WR_MAGIC		(1 << 6)
#	define MGA_G400_WR56_MAGIC		0x46480000	/* 12800.0f */

#define MGA_DWGCTL_FLUSH	(MGA_OPCOD_TEXTURE_TRAP |		\
				 MGA_ATYPE_I |				\
				 MGA_ZMODE_NOZCMP |			\
				 MGA_ARZERO |				\
				 MGA_SGNZERO |				\
				 MGA_BOP_SRC |				\
				 (15 << MGA_TRANS_SHIFT))

#define MGA_DWGCTL_CLEAR	(MGA_OPCOD_TRAP |			\
				 MGA_ZMODE_NOZCMP |			\
				 MGA_SOLID |				\
				 MGA_ARZERO |				\
				 MGA_SGNZERO |				\
				 MGA_SHIFTZERO |			\
				 MGA_BOP_SRC |				\
				 (0 << MGA_TRANS_SHIFT) |		\
				 MGA_BLTMOD_BMONOLEF |			\
				 MGA_TRANSC |				\
				 MGA_CLIPDIS)

/* 2164W WRAM fast bitblt as the Win9x HAL writes it: left to right, down */
#define MGA_DWGCTL_FBITBLT	0x040a600c

#define MGA_DWGCTL_COPY		(MGA_OPCOD_BITBLT |			\
				 MGA_ATYPE_RPL |			\
				 MGA_SGNZERO |				\
				 MGA_SHIFTZERO |			\
				 MGA_BOP_SRC |				\
				 (0 << MGA_TRANS_SHIFT) |		\
				 MGA_BLTMOD_BFCOL |			\
				 MGA_CLIPDIS)

/* DWGSYNC tag of a batch, the low byte is kept clear like the X driver does */
#define MGA_SYNC_TAG(seq)	((u32)(seq) << 8)
#define MGA_SYNC_TAG_SEQ(tag)	((tag) >> 8)
#define MGA_SYNC_SEQ_MASK	0xffffff

/* The end of primary DMA status is only meaningful once DMA was started */
static inline bool mga_is_idle(struct mga_device *mdev)
{
	u32 status = MGA_READ(MGA_STATUS);

	if (!mdev->dma_started)
		return !(status & (MGA_SOFTRAPEN | MGA_DWGENGSTS)) &&
		       (!mdev->pio || (MGA_READ(MGA_FIFOSTATUS) & MGA_BEMPTY));
	return (status & MGA_ENGINE_IDLE_MASK) == MGA_ENDPRDMASTS;
}

/* Host reads hit a cache the drawing engine does not update, a CRTC index
 * write drops it (MGA-1064SG 5.1.6); rewriting the current index keeps the
 * display driver's index intact
 */
static inline void mga_flush_host_read_cache(struct mga_device *mdev)
{
	MGA_WRITE8(MGA_CRTC_INDEX, MGA_READ8(MGA_CRTC_INDEX));
}

#endif
