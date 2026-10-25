/* savage_drv.h -- Private header for the savage driver */
/*
 * Copyright 2004  Felix Kuehling
 * Copyright 2026 René Rebe <rene@exactco.de>
 * All Rights Reserved.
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
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 * NON-INFRINGEMENT. IN NO EVENT SHALL FELIX KUEHLING BE LIABLE FOR
 * ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF
 * CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION
 * WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */

#ifndef __SAVAGE_DRV_H__
#define __SAVAGE_DRV_H__

#include <linux/agp_backend.h>
#include <linux/bitmap.h>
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
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_print.h>
#include <drm/savage_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#define DRIVER_AUTHOR	"Felix Kuehling"

#define DRIVER_NAME	"savage"
#define DRIVER_DESC	"Savage3D/MX/IX, Savage4, SuperSavage, Twister, ProSavage[DDR]"

#define DRIVER_MAJOR		3
#define DRIVER_MINOR		0
#define DRIVER_PATCHLEVEL	0
/* Interface history:
 *
 * 1.x   The DRM driver from the VIA/S3 code drop, basically a dummy
 * 2.0   The first real DRM
 * 2.1   Scissors registers managed by the DRM, 3D operations clipped by
 *       cliprects of the cmdbuf ioctl
 * 2.2   Implemented SAVAGE_CMD_DMA_IDX and SAVAGE_CMD_VB_IDX
 * 2.3   Event counters used by BCI_EVENT_EMIT/WAIT ioctls are now 32 bits
 *       wide and thus very long lived (unlikely to ever wrap). The size
 *       in the struct was 32 bits before, but only 16 bits were used
 * 2.4   Implemented command DMA. Now drm_savage_init_t.cmd_dma_offset is
 *       actually used
 * 3.0   Render-only GEM/TTM driver for DRI2 with validated packet submission
 */

/* these chip tags should match the ones in the 2D driver in savage_regs.h. */
enum savage_family {
	S3_UNKNOWN = 0,
	S3_SAVAGE3D = SAVAGE_FAMILY_SAVAGE3D,
	S3_SAVAGE_MX = SAVAGE_FAMILY_SAVAGE_MX,
	S3_SAVAGE4 = SAVAGE_FAMILY_SAVAGE4,
	S3_PROSAVAGE = SAVAGE_FAMILY_PROSAVAGE,
	S3_TWISTER = SAVAGE_FAMILY_TWISTER,
	S3_PROSAVAGEDDR = SAVAGE_FAMILY_PROSAVAGEDDR,
	S3_SUPERSAVAGE = SAVAGE_FAMILY_SUPERSAVAGE,
	S3_LAST
};

#define S3_SAVAGE3D_SERIES(chip)	((chip) >= S3_SAVAGE3D && (chip) <= S3_SAVAGE_MX)

#define S3_SAVAGE_MOBILE_SERIES(chip)	((chip) == S3_SAVAGE_MX || (chip) == S3_SUPERSAVAGE)

/* One batch per slot: 64 KiB, the BCI DMA length field takes far more */
#define SAVAGE_SLOT_SIZE	SZ_64K
#define SAVAGE_SLOTS		8	/* queued command DMA batches */
#define SAVAGE_MAX_SUBMIT_BOS	65536
#define SAVAGE_MAX_SUBMIT_SIZE	(4 * 1024 * 1024)
/* A batch without its event tag after this is a lockup.  The status words
 * show no progress inside a batch, and one batch of large blended
 * textured primitives legitimately runs for seconds.
 */
#define SAVAGE_LOCKUP_TIMEOUT	(10 * HZ)

/* The 3D engine addresses 32 MiB (14 bit offsets of 2 KiB) */
#define SAVAGE_3D_ADDR_LIMIT	SZ_32M
/* Command overflow buffer and cursor of the X driver at the end of VRAM */
#define SAVAGE_TOP_RESERVE	(SZ_128K + SZ_4K)

#define SAVAGE_MAX_COORD	2048	/* 3D scissor and render target */
#define SAVAGE_2D_MAX_COORD	4096

struct savage_slot {
	__le32 *cpu;
	u32 bus;		/* PCI bus address, command DMA only */
	u32 len;		/* bytes of the batch queued in the slot */
};

/* Counters and wall time in ns, shown in debugfs savage_stats */
struct savage_stats {
	atomic64_t submits, batches, cmd_bytes, batch_bytes;
	atomic64_t submit_ns, validate_ns;
	atomic64_t engine_acquires, acquire_wait_ns;
	atomic64_t resyncs, resync_ns;
	atomic64_t slot_wait_ns;
	/* no batch queued between a retirement seen and the next kick */
	atomic64_t idle_ns, idles;
	atomic64_t moves, move_bytes, move_ns;
	/* WAIT_3D for global state, emissions and wait causes per register */
	atomic64_t global_waits;
	atomic64_t flips, blits, fills, vtx_draws;
	/* vertices drawn by inline packets, and from indices after expansion */
	atomic64_t prim_verts, prim_idx_verts;
	atomic64_t draw_cmds, draw_starts;	/* DRAW_PRIM commands, new primitives */
	atomic64_t reg_emits[SAVAGE_REG_LAST - SAVAGE_REG_FIRST + 1];
	atomic64_t wait_cause[SAVAGE_REG_LAST - SAVAGE_REG_FIRST + 1];
};

struct savage_device {
	struct drm_device drm;
	struct savage_stats stats;
	struct ttm_device bdev;

	void __iomem *mmio;
	void __iomem *bci;		/* BCI write window inside the MMIO */
	resource_size_t fb_base;
	resource_size_t vram_size;	/* installed */
	resource_size_t managed_size;	/* for buffer objects */
	u16 chip;			/* PCI device id */
	enum savage_family family;
	bool use_dma;			/* command DMA, Savage4 family */
	bool use_vtx_dma;		/* bus master vertex buffers */
	bool can_flip;			/* primary stream address via the BCI */

	/* 3D state registers as last emitted, kept across submissions */
	u32 hw_regs[SAVAGE_REG_LAST - SAVAGE_REG_FIRST + 1];
	DECLARE_BITMAP(hw_regs_valid, SAVAGE_REG_LAST - SAVAGE_REG_FIRST + 1);
	u32 bci_limit;			/* FIFO and COB entries */

	/* Batch being built and the slots of queued command DMA batches,
	 * batch seq lives in slot seq % SAVAGE_SLOTS (slot 0 only with BCI)
	 */
	struct savage_slot slot[SAVAGE_SLOTS];
	u32 tail;			/* fill of the slot being built */

	/* AGP: textures in the GART */
	struct agp_bridge_data *agp_bridge;
	u32 agp_base;
	unsigned long agp_tt_pages;
	bool agp_ready;

	/* Batch sequence numbers, also the dma_fence seqno.  The BCI event
	 * tag of a batch is SAVAGE_TAG(seq).
	 */
	spinlock_t fence_lock;
	u64 fence_context;
	u64 seq_queued;
	u64 seq_emitted;
	u64 seq_retired;
	bool tag_resync;		/* event tag clobbered by another user */
	struct list_head fence_list;
	wait_queue_head_t fence_queue;
	struct timer_list fence_timer;	/* lockup detection */
	struct hrtimer poll_timer;	/* polls for batch completion */
	u32 poll_ns;			/* current poll interval */
	unsigned long last_progress;
	ktime_t idle_since;		/* last batch seen retired, 0 while busy */
	struct work_struct reset_work;

	struct mutex submit_lock;

	/* DRM master owning the engine */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;

	/* Scanout or console area pinned at the start of video memory */
	struct savage_bo *reserve_bo;
	struct drm_file *reserve_owner;
	/* Flips latched at the next vertical retrace, offsets in reserve_bo */
	bool flip_pending;		/* the last flip may not be shown yet */
	u64 flip_seq;			/* batch behind its address write */
	u32 flip_cur;			/* image shown */
	u32 flip_prev, flip_size;	/* image it replaces */
};

struct savage_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place places[2];
	u32 domain;
	bool submit_vram_only;	/* scratch of the submission holding the lock */
	u32 submit_flags;	/* same, combined SAVAGE_SUBMIT_BO_* of duplicates */
};

/* Contiguous bus master vertex buffer, SAVAGE_GEM_DOMAIN_VERTEX */
struct savage_vbo {
	struct drm_gem_dma_object dma;
	u32 submit_flags;	/* scratch of the submission holding the lock */
};

struct savage_fence {
	struct dma_fence base;
	struct list_head node;
};

static inline struct savage_device *to_savage_device(struct drm_device *dev)
{
	return container_of(dev, struct savage_device, drm);
}

static inline struct savage_device *bdev_to_savage(struct ttm_device *bdev)
{
	return container_of(bdev, struct savage_device, bdev);
}

static inline struct savage_bo *to_savage_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct savage_bo, tbo.base);
}

static inline struct savage_bo *ttm_to_savage_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct savage_bo, tbo);
}

extern const struct drm_gem_object_funcs savage_vbo_funcs;

static inline bool savage_gem_is_vbo(struct drm_gem_object *gem)
{
	return gem->funcs == &savage_vbo_funcs;
}

static inline struct savage_vbo *to_savage_vbo(struct drm_gem_object *gem)
{
	return container_of(gem, struct savage_vbo, dma.base);
}

static inline bool savage_bo_in_agp(struct savage_bo *bo)
{
	return bo->tbo.resource->mem_type == TTM_PL_TT;
}

/* Engine address of a validated buffer, VRAM offset or AGP bus address */
static inline u32 savage_bo_addr(struct savage_device *sdev,
				 struct savage_bo *bo)
{
	u32 start = bo->tbo.resource->start << PAGE_SHIFT;

	return savage_bo_in_agp(bo) ? sdev->agp_base + start : start;
}

static inline bool savage_is_s3d(struct savage_device *sdev)
{
	return S3_SAVAGE3D_SERIES(sdev->family);
}

				/* savage_bci.c */
int savage_dma_init(struct savage_device *sdev);
void savage_dma_fini(struct savage_device *sdev);
void savage_engine_reset(struct savage_device *sdev);
void savage_stats_init(struct savage_device *sdev);
__le32 *savage_emit_begin(struct savage_device *sdev, u32 n, int *ret);
int savage_emit_direct(struct savage_device *sdev, const __le32 *val, u32 n);
void savage_flip_wait(struct savage_device *sdev);
void savage_emit_end(struct savage_device *sdev, __le32 *p);
int savage_kick(struct savage_device *sdev, bool drain);
int savage_wait_idle_locked(struct savage_device *sdev);
void savage_bci_setup(struct savage_device *sdev);
void savage_fence_init(struct savage_device *sdev);
void savage_fence_fini(struct savage_device *sdev);
struct dma_fence *savage_fence_create(struct savage_device *sdev, u64 seqno);
void savage_fence_fail_all(struct savage_device *sdev);
u8 savage_crtc_read(struct savage_device *sdev, u8 reg);
void savage_crtc_write(struct savage_device *sdev, u8 reg, u8 val);

				/* savage_agp.c */
int savage_agp_init(struct savage_device *sdev);
void savage_agp_fini(struct savage_device *sdev);
int savage_agp_ttm_init(struct savage_device *sdev);
void savage_agp_ttm_fini(struct savage_device *sdev);

				/* savage_ttm.c */
int savage_ttm_init(struct savage_device *sdev);
void savage_ttm_fini(struct savage_device *sdev);
int savage_bo_create(struct savage_device *sdev, u64 size, u32 domain,
		     struct savage_bo **pbo);
void savage_bo_put(struct savage_bo *bo);
void savage_bo_placement(struct savage_bo *bo, u32 domain);
void savage_bo_placement_texture(struct savage_bo *bo);
struct drm_gem_object *savage_gem_create_object(struct drm_device *dev,
						size_t size);
int savage_gem_create_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv);
int savage_gem_mmap_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int savage_gem_wait_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int savage_fb_reserve_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv);
int savage_reserve_console(struct savage_device *sdev);
void savage_reserve_file_close(struct savage_device *sdev,
			       struct drm_file *file_priv);

				/* savage_state.c */
int savage_submit_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
int savage_engine_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
void savage_engine_release(struct savage_device *sdev,
			   struct drm_file *file_priv);

/*
 * access to MMIO
 */
/* Plane masks and 2D setup registers programmed by the X driver */
#define SAVAGE_PLANE_WRITE_MASK		0x8128
#define SAVAGE_PLANE_READ_MASK		0x812c
#define SAVAGE_MM8134			0x8134
#define SAVAGE_MM8136			0x8136

#define SAVAGE_READ(reg)	readl(sdev->mmio + (reg))
#define SAVAGE_WRITE(reg, val)	writel(val, sdev->mmio + (reg))
#define SAVAGE_READ8(reg)	readb(sdev->mmio + (reg))
#define SAVAGE_WRITE8(reg, val)	writeb(val, sdev->mmio + (reg))

#define SAVAGE_MMIO_OFFSET_S3D	0x01000000	/* in BAR 0 after 16 MiB VRAM */
#define SAVAGE_MMIO_SIZE        0x00080000	/* 512kB */

#define SAVAGE_BCI_OFFSET	0x00010000	/* BCI region in the MMIO */
#define SAVAGE_BCI_WINDOW	0x00010000
#define SAVAGE_BCI_FIFO_SIZE	32	/* entries of the on-chip BCI FIFO */

/* VGA registers in the MMIO window at 0x8000 + port */
#define SAVAGE_VGA_ENABLE	0x83c3
#define SAVAGE_VGA_MISC_W	0x83c2
#define SAVAGE_VGA_MISC_R	0x83cc
#define SAVAGE_VGA_CRTC_INDEX	0x83d4
#define SAVAGE_VGA_CRTC_DATA	0x83d5

/* Memory port controller, saved around an engine reset on desktop chips */
#define SAVAGE_FIFO_CONTROL	0x8200
#define SAVAGE_MIU_CONTROL	0x8204
#define SAVAGE_STREAMS_TIMEOUT	0x8208
#define SAVAGE_MISC_TIMEOUT	0x820c

/* Bitmap descriptors and BCI enable, kept across a reset */
#define SAVAGE_BCI_GLB_BD_LOW	0x8168
#define SAVAGE_BCI_GLB_BD_HIGH	0x816C
#	define SAVAGE_GBD_BCI_ENABLE		8	/* not on Twister and later */

/*
 * MMIO registers
 */
#define SAVAGE_STATUS_WORD0		0x48C00
#define SAVAGE_STATUS_WORD1		0x48C04
#define SAVAGE_STATUS_WORD2		0x48C08
#	define SAVAGE_RETRACE_COUNT(sw2)	(((sw2) >> 11) & 0xff)
#define SAVAGE_SHADOW_STATUS_ADDR	0x48C0C
#define SAVAGE_BCI_THRESHOLDS		0x48C10
#define SAVAGE_COB_CONFIG		0x48C14
#define SAVAGE_BCI_CONTROL		0x48C18
#	define SAVAGE_BCI_CTL_COB		0x04
#	define SAVAGE_BCI_CTL_ENABLE		0x08
#define SAVAGE_ALT_STATUS_WORD0		0x48C60

#define SAVAGE_FIFO_USED_MASK_S3D	0x0001ffff
#define SAVAGE_FIFO_USED_MASK_S4	0x001fffff
#define SAVAGE_IDLE_MASK_S3D		0x0008ffff
#define SAVAGE_IDLE_S3D			0x00080000
#define SAVAGE_IDLE_MASK_S4		0x00e1ffff
#define SAVAGE_IDLE_S4			0x00e00000
#define SAVAGE_EVENT_TAG_MASK		0x0000ffff

/* COB size index of the X driver: 128 KiB */
#define SAVAGE_COB_INDEX_S3D		7
#define SAVAGE_COB_INDEX_S4		2
#define SAVAGE_COB_ENTRIES		(SZ_128K / 4)

/* Copied from savage_bci.h in the 2D driver with some renaming. */

/* Bitmap descriptors */
#define SAVAGE_BD_STRIDE_SHIFT 0
#define SAVAGE_BD_BPP_SHIFT   16
#define SAVAGE_BD_TILE_SHIFT  24
#define SAVAGE_BD_BW_DISABLE  (1<<28)
/* common: */
#define	SAVAGE_BD_TILE_LINEAR		0
/* savage4, MX, IX, 3D */
#define	SAVAGE_BD_TILE_16BPP		2
#define	SAVAGE_BD_TILE_32BPP		3
/* twister, prosavage, DDR, supersavage, 2000 */
#define	SAVAGE_BD_TILE_DEST		1
#define	SAVAGE_BD_TILE_TEXTURE		2

/*
 * BCI registers
 */
/* common stuff */
#define SAVAGE_VERTBUFADDR		0x3e
#define SAVAGE_BITPLANEWTMASK		0xd7
#define SAVAGE_PBD_1			0xe2
#define SAVAGE_SBD_1			0xe4
#define SAVAGE_DMABUFADDR		0x51
#define SAVAGE_PRI_STREAM_FBADDR0	0xb0	/* MM81C0 */
#	define SAVAGE_PSTREAM_VSYNC_OFF		(1 << 26)

/* address bits of TexAddr, DMABufAddr */
#define SAVAGE_TEXADDR_VRAM		0x2
#define SAVAGE_TEXADDR_AGP		0x3
#define SAVAGE_DMA_PCI			0x1
#define SAVAGE_DMA_AGP			0x3

/* texture enable bits (needed for tex addr checking) */
#define SAVAGE_TEXCTRL_TEXEN_MASK	0x00010000	/* S3D */
#define SAVAGE_TEXCTRL_MIPMAP_DISABLE_S3D 0x00000004
#define SAVAGE_TEXCTRL_MIPMAP_ENABLE_S4	0x00000004
#define SAVAGE_TEXDESCR_TEX0EN_MASK	0x02000000	/* S4 */
#define SAVAGE_TEXDESCR_TEX1EN_MASK	0x04000000	/* S4 */
#define SAVAGE_TEXDESCR_NEWPAL		0x80000000

/* Global fields in Savage3D/MX/IX 3D registers:
 *
 * All texture registers are local. DrawCtrl and ZBufCtrl are
 * partially local. All other registers are global.
 *
 * DrawCtrl global fields: cullMode, alphaTestCmpFunc, alphaTestEn, alphaRefVal
 * ZBufCtrl global fields: zCmpFunc, zBufEn
 */
#define SAVAGE_DRAWCTRL_S3D_GLOBAL	0x03ffc00c
#define SAVAGE_ZBUFCTRL_S3D_GLOBAL	0x00000027

/* Masks for scissor bits (drawCtrl[01] on s4, scissorStart/End on s3d)
 */
#define SAVAGE_SCISSOR_MASK_S4		0x00fff7ff
#define SAVAGE_SCISSOR_MASK_S3D		0x07ff07ff

/* Fields the kernel overrides */
#define SAVAGE_DRAWCTRL_XYOFFSET_S3D	0x00000002
#define SAVAGE_DRAWCTRL_ALPHATEST_S3D	0x00020000
#define SAVAGE_DRAWCTRL_ALPHAFUNC_S3D	0x03fdc000	/* func, ref */
#define SAVAGE_DRAWCTRL1_ALPHATEST_S4	0x80000000
#define SAVAGE_DRAWCTRL1_ALPHAFUNC_S4	0x70000000
#define SAVAGE_DRAWCTRL0_ALPHAREF_S4	0xff000000
#define SAVAGE_ZBUFCTRL_ZBUFEN		0x00000020	/* both families */
#define SAVAGE_ZBUFCTRL_ZCMP		0x00000007
#define SAVAGE_ZBUFCTRL_STENCILREF_S4	0x00ff0000
#define SAVAGE_FOGCTRL_FOGEN		0x10000000	/* both families */
#define SAVAGE_FOGCTRL_VERTEX		0x20000000
#define SAVAGE_DRAWCTRL1_XYOFFSET_S4	0x00000800
#define SAVAGE_ZBUFCTRL_ZUPDATE_S3D	0x00000010
#define SAVAGE_DRAWLOCAL_ZUPDATE_S4	0x08000000
#define SAVAGE_ZBUFCTRL_AUTOZ_S4	0x01000000
#define SAVAGE_STENCILCTRL_EN_S4	0x00000008
#define SAVAGE_DESTCTRL_RESERVED7	0x00000080
#define SAVAGE_DESTCTRL_8888		0x80000000
#define SAVAGE_ZBUFOFF_DEPTH24		0x80000000

/*
 * BCI commands
 */
#define BCI_CMD_NOP                  0x40000000
#define BCI_CMD_RECT                 0x48000000
#define BCI_CMD_RECT_XP              0x01000000
#define BCI_CMD_RECT_YP              0x02000000
#define BCI_CMD_SET_ROP(cmd, rop)    ((cmd) |= ((rop & 0xFF) << 16))
#define BCI_CMD_SEND_COLOR           0x00008000

#define BCI_CMD_DEST_PBD             0x00000800
#define BCI_CMD_DEST_PBD_NEW         0x00000C00

#define BCI_CMD_SRC_SOLID            0x00000000
#define BCI_CMD_SRC_SBD_COLOR        0x00000100

#define BCI_CMD_SET_REGISTER            0x96000000

#define BCI_CMD_WAIT                    0xC0000000
#define BCI_CMD_WAIT_3D                 0x00010000
#define BCI_CMD_WAIT_2D                 0x00020000

#define BCI_CMD_UPDATE_EVENT_TAG        0x98000000

#define BCI_CMD_DRAW_PRIM               0x80000000
#define BCI_CMD_DRAW_INDEXED_PRIM       0x88000000
#define BCI_CMD_DRAW_CONT               0x01000000
#define BCI_CMD_DRAW_PRIM_SHIFT		25
#define BCI_CMD_DRAW_SKIPFLAGS          0x000000ff
#define BCI_CMD_DRAW_MAX		255

#define BCI_CMD_DMA			0xa8000000
#define BCI_CMD_PAGE_FLIP		0xa0000000

#define BCI_W_H(w, h)                ((((h) << 16) | (w)) & 0x0FFF0FFF)
#define BCI_X_Y(x, y)                ((((y) << 16) | (x)) & 0x0FFF0FFF)

#define BCI_SET_REGISTERS(first, n)			\
	(BCI_CMD_SET_REGISTER | ((u32)(n) & 0xff) << 16 | ((u32)(first) & 0xffff))
#define BCI_DMA(n)	(BCI_CMD_DMA | (((n) >> 1) - 1))

/* BIOS mode sets reset the tag to 0, it is never used for a batch */
#define SAVAGE_TAG(seq)		((u16)((seq) % 0xffff) + 1)

#endif				/* __SAVAGE_DRV_H__ */
