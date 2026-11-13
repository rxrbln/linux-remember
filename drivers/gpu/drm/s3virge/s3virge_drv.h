/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * Private header of the S3 ViRGE 3D render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Register layout and command DMA model derived from the experimental s3v
 * DRI driver by Max Lingua <sunmax@libero.it> and the xf86-video-s3virge
 * X driver.
 */

#ifndef __S3VIRGE_DRV_H__
#define __S3VIRGE_DRV_H__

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
#include <drm/s3virge_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#define DRIVER_AUTHOR		"René Rebe"
#define DRIVER_NAME		"s3virge"
#define DRIVER_DESC		"S3 ViRGE 3D"

#define DRIVER_MAJOR		1
#define DRIVER_MINOR		1
#define DRIVER_PATCHLEVEL	0

/* PCI device ids, as used by the X driver */
#define S3_VIRGE		0x5631
#define S3_VIRGE_VX		0x883d
#define S3_VIRGE_DXGX		0x8a01
#define S3_VIRGE_GX2		0x8a10
#define S3_VIRGE_MX		0x8c01
#define S3_VIRGE_MXPLUS		0x8c02
#define S3_VIRGE_MXP		0x8c03
#define S3_TRIO3D		0x8904
#define S3_TRIO3D_2X		0x8a13

/* The command DMA buffer is either 4 KiB or 64 KiB */
#define S3V_SLOT_SIZE		SZ_64K
#define S3V_SLOTS		8	/* one running, the others queued */
#define S3V_MAX_SUBMIT_BOS	65536
#define S3V_MAX_SUBMIT_SIZE	(4 * 1024 * 1024)
#define S3V_LOCKUP_TIMEOUT	(2 * HZ)

/* Engine base registers hold 22 bit addresses (bits 21:3) */
#define S3V_ENGINE_ADDR_LIMIT	SZ_4M

#define S3V_MAX_COORD		2048
#define S3V_MAX_PITCH		4096

struct s3v_slot {
	__le32 *cpu;
	u32 bus;
	u32 len;		/* bytes of the batch queued in the slot */
};

struct s3v_device {
	struct drm_device drm;
	struct ttm_device bdev;

	void __iomem *mmio;
	resource_size_t fb_base;
	resource_size_t vram_size;	/* installed */
	resource_size_t managed_size;	/* engine addressable, for buffer objects */
	u16 chip;
	bool use_dma;
	u16 crtc_port;		/* MMIO offset of the CRTC index register */

	/* Batch being built and the slots of queued ones,
	 * batch seq lives in slot seq % S3V_SLOTS
	 */
	struct s3v_slot slot[S3V_SLOTS];
	u32 tail;		/* fill of the slot being built */

	/* Batch sequence numbers, also the dma_fence seqno: queued batches are
	 * built, emitted ones started on the engine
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

	/* DRM master owning the MMIO engine */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;

	/* Scanout or console area pinned at the start of video memory */
	struct s3v_bo *reserve_bo;
	struct drm_file *reserve_owner;

	/* 3D work ran since the last 2D command, see s3v_flush_3d() */
	struct s3v_bo *scratch_bo;
	bool dirty_3d;
};

struct s3v_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place place;
	u32 domain;
	u32 submit_flags;	/* scratch of the submission holding the lock */
};

struct s3v_fence {
	struct dma_fence base;
	struct list_head node;
};

static inline struct s3v_device *to_s3v_device(struct drm_device *dev)
{
	return container_of(dev, struct s3v_device, drm);
}

static inline struct s3v_device *bdev_to_s3v(struct ttm_device *bdev)
{
	return container_of(bdev, struct s3v_device, bdev);
}

static inline struct s3v_bo *to_s3v_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct s3v_bo, tbo.base);
}

static inline struct s3v_bo *ttm_to_s3v_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct s3v_bo, tbo);
}

/* Video memory address of a buffer validated into VRAM */
static inline u32 s3v_bo_vram_offset(struct s3v_bo *bo)
{
	return bo->tbo.resource->start << PAGE_SHIFT;
}

				/* s3virge_dma.c */
int s3v_dma_init(struct s3v_device *sdev);
void s3v_linear_setup(struct s3v_device *sdev);
void s3v_debugfs_init(struct s3v_device *sdev);
void s3v_dma_fini(struct s3v_device *sdev);
void s3v_engine_reset(struct s3v_device *sdev);
int s3v_emit(struct s3v_device *sdev, u32 reg, const u32 *val, u32 n);
int s3v_kick(struct s3v_device *sdev);
int s3v_wait_idle_locked(struct s3v_device *sdev);
void s3v_fence_init(struct s3v_device *sdev);
void s3v_fence_fini(struct s3v_device *sdev);
struct dma_fence *s3v_fence_create(struct s3v_device *sdev, u64 seqno);
void s3v_fence_fail_all(struct s3v_device *sdev);
u8 s3v_crtc_read(struct s3v_device *sdev, u8 reg);
void s3v_crtc_write(struct s3v_device *sdev, u8 reg, u8 val);

				/* s3virge_ttm.c */
int s3v_ttm_init(struct s3v_device *sdev);
void s3v_ttm_fini(struct s3v_device *sdev);
int s3v_bo_create(struct s3v_device *sdev, u64 size, u32 domain,
		  struct s3v_bo **pbo);
void s3v_bo_put(struct s3v_bo *bo);
void s3v_bo_placement(struct s3v_bo *bo, u32 domain);
int s3v_gem_create_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
int s3v_gem_mmap_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv);
int s3v_gem_wait_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv);
int s3v_fb_reserve_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
int s3v_reserve_console(struct s3v_device *sdev);
int s3v_scratch_init(struct s3v_device *sdev);
int s3v_flush_3d(struct s3v_device *sdev);
void s3v_reserve_file_close(struct s3v_device *sdev, struct drm_file *file_priv);

				/* s3virge_submit.c */
int s3v_submit_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv);
int s3v_engine_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv);
void s3v_engine_release(struct s3v_device *sdev, struct drm_file *file_priv);

#define S3V_READ(reg)		readl(sdev->mmio + (reg))
#define S3V_WRITE(reg, val)	writel(val, sdev->mmio + (reg))
#define S3V_READ8(reg)		readb(sdev->mmio + (reg))
#define S3V_WRITE8(reg, val)	writeb(val, sdev->mmio + (reg))

/* The new MMIO window at BAR 0 + 16 MiB, VGA registers at 0x8000 + port */
#define S3V_MMIO_OFFSET		0x1000000
#define S3V_MMIO_SIZE		0x10000
#define S3V_VGA_MISC_R		0x83cc
#define S3V_VGA_CRTC_COLOR	0x83d4
#define S3V_VGA_CRTC_MONO	0x83b4

/* Memory port controller, trashed by an engine reset on older chips */
#define S3V_FIFO_CONTROL	0x8200
#define S3V_MIU_CONTROL		0x8204
#define S3V_STREAMS_TIMEOUT	0x8208
#define S3V_MISC_TIMEOUT	0x820c

#define S3V_SUBSYS_STAT		0x8504
#	define S3V_STAT_IDLE_MASK	0x3f00
#	define S3V_STAT_IDLE		0x3000
#define S3V_ADV_FUNC_CNTR	0x850c
#	define S3V_ADV_ENHANCED		(1 << 0)	/* ORed with CR66 bit 0 */
#	define S3V_ADV_DMA_RESET	(1 << 1)

#define S3V_CMD_DMA_BASE	0x8590
#	define S3V_CMD_DMA_SIZE_64K	0x2
#define S3V_CMD_DMA_WRITEP	0x8594
#	define S3V_CMD_DMA_UPDATE	0x10000
#define S3V_CMD_DMA_READP	0x8598
#	define S3V_CMD_DMA_PTR_MASK	0xfffc
#define S3V_CMD_DMA_ENABLE	0x859c

/* Command DMA header: register dword index and count */
#define S3V_DMA_HEADER(reg, n)	((((reg) & 0xfffc) << 14) | ((n) & 0xffff))

/* 2D BitBLT register block */
#define S3V_BLT_SRC_BASE	0xa4d4
#define S3V_BLT_RDEST_XY	0xa50c
#define S3V_BLT_REGS		15
#	define S3V_CMD_AUTOEXEC		0x00000001
#	define S3V_CMD_HWCLIP		0x00000002
#	define S3V_CMD_DST_8BPP		0x00000000
#	define S3V_CMD_DST_16BPP	0x00000004
#	define S3V_CMD_DST_24BPP	0x00000008
#	define S3V_CMD_DRAW		0x00000020
#	define S3V_CMD_MIX_MONO_PATT	0x00000100
#	define S3V_CMD_ROP_SHIFT	17
#	define S3V_ROP_SRC		0xcc
#	define S3V_ROP_PAT		0xf0
#	define S3V_CMD_XP		0x02000000
#	define S3V_CMD_YP		0x04000000
#	define S3V_CMD_BITBLT		(0x0 << 27)
#	define S3V_CMD_3D		0x80000000

/* 3D state blocks of the line and triangle register sets, Z_BASE to CMD */
#define S3V_3DLINE_STATE	0xb0d4
#define S3V_3DTRI_STATE		0xb4d4
#define S3V_3D_STATE_REGS	12
#define S3V_3DLINE_VERTEX	0xb144
#define S3V_3DTRI_GOURAUD	0xb53c
#define S3V_3DTRI_TEX		0xb504
#	define S3V_DO_SHIFT		27
#	define S3V_DO_MASK		(0xf << 27)
#	define S3V_DO_3D_LINE		0x8

#endif
