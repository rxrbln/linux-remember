/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * Private header of the Rendition Verite render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Register layout and programming follow the V2200 technical
 * specification (incl. RISC programming), the xf86-video-rendition X
 * driver and the sequences verified on a Diamond Stealth II S220 (V2200)
 * with tools/verite-probe.c; the microcode protocol is documented in
 * tools/rendition/NOTES.md of the remember project.
 */

#ifndef __VERITE_DRV_H__
#define __VERITE_DRV_H__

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
#include <drm/verite_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#define DRIVER_AUTHOR		"René Rebe"
#define DRIVER_NAME		"verite"
#define DRIVER_DESC		"Rendition Verite"

#define DRIVER_MAJOR		1
#define DRIVER_MINOR		0
#define DRIVER_PATCHLEVEL	0

#define VERITE_PCI_VENDOR	0x1163	/* Rendition */
#define VERITE_PCI_V1000	0x0001
#define VERITE_PCI_V2X00	0x2000	/* V2000, V2100, V2200 */

#define VERITE_MAX_SUBMIT_BOS	65536
#define VERITE_MAX_SUBMIT_SIZE	(4 * 1024 * 1024)
#define VERITE_LOCKUP_TIMEOUT	(2 * HZ)
#define VERITE_MAX_DIM		2048	/* scissor and stride limits */

/*
 * Local memory kept by the kernel at address 0: the return trap of the
 * microcode module, its stack and context block, and the module itself
 * (v2000gl.uc links at 0x8000 and is not position independent).
 */
#define VERITE_UCODE_RESERVE	(SZ_128K + SZ_32K)	/* vgl's i-cache layout */
#define VERITE_UC_HALT		0x07f0	/* halt, the module's return address */
#define VERITE_UC_STACK		0x07e0
#define VERITE_UC_CTX		0x7800	/* 0x240 bytes, 8 byte aligned */
#define VERITE_MIN_CONSOLE	SZ_1M	/* scanout reserve without a display driver */
#define VERITE_FIRMWARE_GL	"rendition/v2000gl.uc"

/* Cumulative counters, read from debugfs verite_stats */
struct verite_stats {
	atomic64_t submits;
	atomic64_t cmd_bytes;
	atomic64_t fifo_words;
	atomic64_t triangles;
	atomic64_t submit_ns;
	atomic64_t fifo_wait_ns;
	atomic64_t idle_wait_ns;
	atomic64_t engine_acquires;
	atomic64_t ucode_loads;
	atomic64_t lockups;
	atomic64_t moves;
	atomic64_t move_bytes;
	atomic64_t move_ns;
	atomic64_t evictions;
	atomic64_t polls;
	atomic64_t dma_kicks;
};

struct verite_device {
	struct drm_device drm;
	struct ttm_device bdev;

	void __iomem *mmio;	/* BAR2 registers (uncached) */
	void __iomem *fifo;	/* input FIFO window, write combined for bursts */
	void __iomem *fifo_out;	/* output FIFO pops (uncached, swapped window) */

	/* bus master command stream (spec 6): a 16K aligned pair block and a
	 * staging buffer the words are copied into; PIO when not allocated
	 */
	__le32 *dma_cmd;
	dma_addr_t dma_cmd_bus;
	u32 *dma_buf;
	dma_addr_t dma_buf_bus;
	u32 dma_buf_size;	/* bytes */
	bool dma_running;	/* a kicked list may still be fetched */
	resource_size_t fb_base;	/* BAR0: local memory aperture */
	resource_size_t vram_size;
	void __iomem *vram;	/* write combined aperture, kernel accesses */
	u16 device_id;
	u8 revision;
	bool has_3d;		/* triangle engine (V2x00) */

	/* board state before the render-only native mode setup (native=1) */
	bool native_owned;
	u8 saved_mode, saved_memendian;
	u32 saved_sclkpll, saved_memctl, saved_crtcctl;

	/* Microcode module state, submit_lock */
	struct verite_bo *ucode_bo;	/* the reserve at address 0 */
	const struct firmware *fw;
	u32 uc_entry;
	bool uc_running;	/* loaded, entered and waiting for commands */
	bool dead;		/* did not recover from a lockup */
	bool crtc_blanked;	/* display fetch stopped for a lockup recovery */

	/*
	 * Host accesses to video memory wait for the engine: access_lock orders
	 * GEM faults and buffer moves against submissions.
	 */
	struct mutex access_lock;

	/* Submissions are complete once the chip idles with an empty FIFO */
	spinlock_t fence_lock;
	spinlock_t out_lock;		/* output FIFO reads, nests in fence_lock */
	u64 fence_context;
	u64 seq_emitted;
	u64 seq_retired;
	struct list_head fence_list;
	wait_queue_head_t fence_queue;
	struct hrtimer poll_timer;
	struct timer_list lockup_timer;
	struct work_struct lockup_work;
	unsigned long last_progress;
	u8 last_free;

	struct mutex submit_lock;
	struct verite_stats stats;

	/* Microcode words of the last submission, debugfs verite_last */
	u32 *last_words;
	u32 last_n;

	/* microcode validation through debugfs, submit_lock */
	struct verite_bo *raw_bo;
	unsigned int raw_users;	/* open debugfs files, scratch freed at 0 */
	u64 raw_ns;

	/* DRM master owning the engine */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;

	/* Scanout area pinned behind the microcode reserve */
	struct verite_bo *reserve_bo;
	struct drm_file *reserve_owner;
};

struct verite_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place place;
	u32 domain;
	u32 submit_flags;	/* scratch of the submission holding the lock */
};

struct verite_fence {
	struct dma_fence base;
	struct list_head node;
};

static inline struct verite_device *to_verite_device(struct drm_device *dev)
{
	return container_of(dev, struct verite_device, drm);
}

static inline struct verite_device *bdev_to_verite(struct ttm_device *bdev)
{
	return container_of(bdev, struct verite_device, bdev);
}

static inline struct verite_bo *to_verite_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct verite_bo, tbo.base);
}

static inline struct verite_bo *ttm_to_verite_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct verite_bo, tbo);
}

/* Local memory address of a buffer validated into VRAM */
static inline u32 verite_bo_vram_offset(struct verite_bo *bo)
{
	return bo->tbo.resource->start << PAGE_SHIFT;
}

				/* verite_risc.c */
bool verite_hw_ready(struct verite_device *vdev);
u32 verite_aperture_swap(struct verite_device *vdev);
u32 verite_ap_word(u32 mode, u32 v);
int verite_risc_hold(struct verite_device *vdev);
void verite_risc_continue(struct verite_device *vdev);
int verite_ucode_start(struct verite_device *vdev);
void verite_ucode_stop(struct verite_device *vdev);
void verite_ucode_fini(struct verite_device *vdev);

				/* verite_engine.c */
void verite_fence_init(struct verite_device *vdev);
void verite_fence_fini(struct verite_device *vdev);
bool verite_engine_idle(struct verite_device *vdev);
int verite_wait_idle_locked(struct verite_device *vdev);
int verite_fifo_write(struct verite_device *vdev, const u32 *words, u32 n);
void verite_keep_last(struct verite_device *vdev, const u32 *words, u32 n);
struct dma_fence *verite_fence_emit(struct verite_device *vdev);
void verite_lockup(struct verite_device *vdev);
void verite_stats_init(struct verite_device *vdev);
void verite_debug_init(struct verite_device *vdev);
void verite_debug_fini(struct verite_device *vdev);

				/* verite_ttm.c */
int verite_ttm_init(struct verite_device *vdev);
void verite_ttm_fini(struct verite_device *vdev);
int verite_bo_create(struct verite_device *vdev, u64 size, u32 domain,
		     struct verite_bo **pbo);
int verite_bo_create_pinned(struct verite_device *vdev, u64 size, u64 start,
			    struct verite_bo **pbo);
void verite_bo_put(struct verite_bo *bo);
void verite_bo_placement(struct verite_bo *bo, u32 domain);
int verite_gem_create_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv);
int verite_gem_mmap_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int verite_gem_wait_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int verite_fb_reserve_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv);
int verite_reserve_console(struct verite_device *vdev);
void verite_reserve_file_close(struct verite_device *vdev,
			       struct drm_file *file_priv);

				/* verite_submit.c */
int verite_submit_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
int verite_engine_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
void verite_engine_release(struct verite_device *vdev,
			   struct drm_file *file_priv);

/* ================================================================
 * Registers (spec table 5.2), at MMIO offset 0x20000
 */
#define VERITE_FIFO_NOSWAP	0x00000	/* 32K FIFO windows per byte swap */
#define VERITE_FIFO_SWAP_B3B0	0x08000
#define VERITE_REG_BASE		0x20000
#define VERITE_MMIO_SIZE	SZ_256K

#define VERITE_FIFOINFREE	0x40	/* free input FIFO entries, b4:0 */
#define VERITE_FIFOOUTVALID	0x41
#define VERITE_COMM		0x42
#define VERITE_MEMENDIAN	0x43
#	define VERITE_MEMENDIAN_MASK	0x03
#	define VERITE_MEMENDIAN_DMABUSY	0x80
#define VERITE_INTR		0x44	/* 16 bit, write 1 clears */
#	define VERITE_INTR_VERT		0x0001
#	define VERITE_INTR_RISC		0x0004
#	define VERITE_INTR_HALT		0x0008
#	define VERITE_INTR_FIFOERR	0x0010
#	define VERITE_INTR_DMAERR	0x0020
#	define VERITE_INTR_DMA		0x0040
#	define VERITE_INTR_IDLE		0x0400
#define VERITE_INTREN		0x46
#define VERITE_DEBUG		0x48
#	define VERITE_DEBUG_SOFTRESET	0x01
#	define VERITE_DEBUG_HOLDRISC	0x02
#	define VERITE_DEBUG_STEPRISC	0x04
#define VERITE_LOWWATERMARK	0x49
#define VERITE_STATUS		0x4a
#	define VERITE_STATUS_HALTED	0x01
#	define VERITE_STATUS_HELD	0x02
#	define VERITE_STATUS_PIXELIDLE	0x04
#	define VERITE_STATUS_FILLIDLE	0x08
#	define VERITE_STATUS_INSTALL	0x10	/* RISC waits for input */
#	define VERITE_STATUS_OUTSTALL	0x20
#	define VERITE_STATUS_IDLE	0x80
#define VERITE_DMACMDPTR	0x50
#define VERITE_STATEINDEX	0x60
#	define VERITE_SI_IR		0x80	/* decode instruction register */
#	define VERITE_SI_PC		0x81
#	define VERITE_SI_S1		0x82
#define VERITE_STATEDATA	0x64
#define VERITE_SCLKPLL		0x68
#	define VERITE_SCLKPLL_50MHZ	0x000a4846	/* mclk 100, sclk 50 (M/N/P/P 70/5/2/4) */
#define VERITE_MODE		0x72
#	define VERITE_MODE_VESA		0x01
#	define VERITE_MODE_VGA		0x02
#	define VERITE_MODE_DMA_EN	0x08
#define VERITE_CRTCCTL		0x84
#	define VERITE_CRTCCTL_VIDEOEN	0x1000	/* display fetch enable */
#define VERITE_CRTCSTATUS	0x9c		/* CRTC scan position */
#	define VERITE_CRTCSTATUS_VERT_MASK	0xc00000
#	define VERITE_CRTCSTATUS_VERT_ACTIVE	0x000000  /* 0 = active display */
#define VERITE_FRAMEBASEA	0x94
#define VERITE_MEMCTL		0xa0

#define VERITE_RD8(r)		ioread8(vdev->mmio + (r))
#define VERITE_WR8(r, v)	iowrite8(v, vdev->mmio + (r))
#define VERITE_RD16(r)		ioread16(vdev->mmio + (r))
#define VERITE_WR16(r, v)	iowrite16(v, vdev->mmio + (r))
#define VERITE_RD32(r)		ioread32(vdev->mmio + (r))
#define VERITE_WR32(r, v)	iowrite32(v, vdev->mmio + (r))

/* ================================================================
 * Microcode protocol of v2000gl.uc (tools/rendition/NOTES.md)
 */
#define VUC_CMD_EXIT		0
#define VUC_CMD_SYNC		8	/* echoes the word to the output FIFO */
#define VUC_CMD_CLEAR		13	/* addr, stride, width bytes, height, fill */
#define VUC_CMD_BLIT		30	/* dst x<<16|y, w<<16|h, src x<<16|y */
#define VUC_CMD_TRIANGLE	24
#define VUC_CMD_TRISTRIP	26
#define VUC_CMD_TRIFAN		27
#define VUC_CMD_FRAME		35	/* discards 2 words */
#define VUC_CMD_STRIP_NEXT	48
#define VUC_CMD_FAN_NEXT	49

/* State word: group bits 15:12, value shift bits 11:7, index bits 6:0 */
#define VUC_STATE(grp, shift, idx)	(((grp) << 12) | ((shift) << 7) | (idx))
#define VUC_GRP_SPR		1	/* spr[index] = value */
#define VUC_GRP_USCALE		5	/* index 0/1: U/V scale, 16.16 */
#define VUC_GRP_UOFFSET		6	/* index 0/1: U/V offset */

/* Pixel engine registers (spec table 4) */
#define VPE_SRCBASE		0
#define VPE_SRCMODE		1
#define VPE_SRCMASK		2
#define VPE_STRIDE		3
#define VPE_DSTBASE		4
#define VPE_DSTMODE		5
#define VPE_DSTFMT		6
#define VPE_PMASK		7
#define VPE_PATTERN		8
#define VPE_PATMODE		12
#define VPE_PATOFFSET		13
#define VPE_SCISSORX		14
#define VPE_SCISSORY		15
#define VPE_ZBASE		16
#define VPE_DITHEROFFSET	17
#define VPE_FGCOLOR		19
#define VPE_BGCOLOR		20
#define VPE_FOGCOLOR		21
#define VPE_CHROMACOLOR		23
#define VPE_CHROMAMASK		26
#define VPE_ALPHATHRES		29
#define VPE_SPECCOLOR		30
#define VPE_SYNC		31
#define VPE_TEX4PAL(n)		(32 + (n))

/* DstMode bits touching the depth buffer */
#define VPE_DSTMODE_ZBUFMODE	(7 << 12)
#define VPE_DSTMODE_ZBUFWR	(1 << 16)
#define VPE_DSTMODE_USER	0x03fd7fff
/* SrcMode bits a texture packet may set: all but SrcFmt */
#define VPE_SRCMODE_USER	0x0003fef0

#endif
