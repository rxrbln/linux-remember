/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Private header of the SiS 310 family (315/315PRO/330/650/660) render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Queue, packet and register facts from docs/sis315 of the remember
 * project (vendor 3.51a driver: sisgr.drv, sisgl.dll, sisdx32.dll) and the
 * open xf86-video-sis / sisfb sources.
 */

#ifndef __SIS315_DRV_H__
#define __SIS315_DRV_H__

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
#include <drm/sis315_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#define DRIVER_AUTHOR		"René Rebe"
#define DRIVER_NAME		"sis315"
#define DRIVER_DESC		"SiS 310 family 3D"
#define DRIVER_MAJOR		1
#define DRIVER_MINOR		0
#define DRIVER_PATCHLEVEL	0

#define SIS315_MAX_SUBMIT_BOS	65536
#define SIS315_LOCKUP_TIMEOUT	(2 * HZ)
#define SIS315_RECOVER_INTERVAL	(10 * HZ)	/* automatic resets at most this often */
#define SIS315_MAX_INFLIGHT	64	/* submissions before waiting */
#define SIS315_QUEUE_GAP	0x200	/* vendor MinCmdQueueLength default */
#define SIS315_CONSOLE_RESERVE_DIV 2	/* console keeps half of video memory */

/* Video memory size detection, sisfb_get_dram_size() */
enum sis315_vram_method {
	SIS315_VRAM_SR14_315,	/* 315H/315/315PRO */
	SIS315_VRAM_SR14_330,
	SIS315_VRAM_SR14_650,	/* 650/651/740 */
	SIS315_VRAM_CR79,	/* 661/741 */
	SIS315_VRAM_CR79_LFB,	/* 660/760/761, plus local frame buffer */
};

/* One PCI id / north bridge combination, gated on everywhere */
struct sis315_chip {
	u16 pci_id;
	u16 host_id;		/* SiS north bridge, 0 matches any */
	const char *name;
	u32 family;		/* SIS315_FAMILY_*, UNKNOWN without 3D table */
	u32 chip;		/* SIS315_CHIP_* */
	u8 vram;		/* enum sis315_vram_method */
	u8 z_extra_px;		/* Z rows wider than the clip (660/760) */
	bool has_3d;
	bool tested;
};

struct sis315_reg_write {
	u16 reg;
	u32 val;
};

/* Register classes of the 3D whitelist, 0x8a00..0x9bff */
enum sis315_reg_class {
	SIS315_R_DENY = 0,
	SIS315_R_FREE,		/* any value */
	SIS315_R_TRACK,		/* any value, shadowed for the draw checks */
	SIS315_R_COLOR_ADDR,
	SIS315_R_Z_ADDR,
	SIS315_R_TEX_ADDR,
	SIS315_R_ZERO,		/* 0 only */
	SIS315_R_ENDLIST,	/* 8d60: the family's end of list value */
	SIS315_R_PRIMEND,	/* 8d64: 2 */
	SIS315_R_8A84,		/* coarse Z mode bits: traced values only */
	SIS315_R_TEXFILTER,	/* stage +0x04: AGP level bits refused */
	SIS315_R_CZ_ADDR,	/* 8a90: coarse Z buffer */
	SIS315_R_CZ_PITCH,	/* 8a98: pitch << 14 | pitch */
	SIS315_R_CZ_CLEAR,	/* 8d5c: coarse Z clear with a checked grid */
	SIS315_R_SHADOW,	/* any value, shadowed, no target checks depend on it */
	SIS315_R_VB_ADDR,	/* 8ac0: vertex buffer of the indexed mode */
	SIS315_R_VB_CTL,	/* 8ac8: SIS315_VB_CTL_INDEXED only */
	SIS315_R_VB_MODE,	/* 8ad0: 0 or 1 (indexed) */
};

/* Classes kept in struct sis315_hw_state */
#define SIS315_REG_TRACKED(cls)	((cls) == SIS315_R_TRACK || \
				 (cls) == SIS315_R_8A84 || \
				 (cls) == SIS315_R_CZ_PITCH || \
				 (cls) == SIS315_R_SHADOW || \
				 (cls) == SIS315_R_VB_CTL || \
				 (cls) == SIS315_R_VB_MODE)

#define SIS315_REG_FIRST	0x8a00
#define SIS315_REG_LAST		0x9efc
#define SIS315_NR_REGS		((SIS315_REG_LAST - SIS315_REG_FIRST) / 4 + 1)

/* Register table entry: class, hw state slot of SIS315_R_TRACK registers */
#define SIS315_REG_CLASS(e)	((e) & 0xff)
#define SIS315_REG_SLOT(e)	((e) >> 8)

/* Per family 3D description: init list, end of list, register classes */
struct sis315_family {
	u32 family;
	u32 endlist_val;
	u32 endlist_n;
	const struct sis315_reg_write *init;
	u32 init_n;
	u32 cc_8b04_pulse;	/* ClearCache 8b04 pulse bits, 0: one plain write */
	u32 cc_8b00_pulse;
	u32 cc_8b00_n;
	bool coarse_z;		/* 8a84 mode 1 and 8a90-8a9c, 8d5c accepted */
	bool vbuf;		/* indexed buffer mode 8ac0 / 8ac8 / 8ad0 accepted */
	u16 regs[SIS315_NR_REGS];	/* class | slot << 8 */
	u16 free_run[SIS315_NR_REGS];	/* SIS315_R_FREE registers from here on */
};

/* 3D state the draw checks need, kept across submissions like the hardware */
struct sis315_hw_state {
	union {
		struct {
			u32 r8ae0, r8b00, r8b08, r8b20, r8b64, r8b68;
			u32 r8a84, r8a98, r8a9c;
			u32 r8ae8, r8ac8, r8ad0;
			u32 stage[SIS315_TEX_STAGES][24];
		};
		u32 dw[12 + SIS315_TEX_STAGES * 24];
	};
};

struct sis315_device {
	struct drm_device drm;
	struct ttm_device bdev;

	void __iomem *mmio;
	void __iomem *relio;		/* relocated VGA I/O ports */
	void __iomem *ring;		/* command queue, write combined */
	resource_size_t fb_base;
	resource_size_t vram_size;
	const struct sis315_chip *chip;
	struct sis315_family *fam;	/* NULL without 3D */
	u16 host_id;
	u8 rev;

	/* Command queue at the top of video memory */
	u32 qsize, qmask, qoffset;
	u32 wp;				/* software write pointer, bytes */
	u8 sr26;			/* queue mode and size as programmed */
	struct sis315_bo *queue_bo;
	struct sis315_bo *scratch_bo;	/* SIS315_NO_BO relocations */
	struct sis315_hw_state hw;

	/* Submission sequence numbers, also the dma_fence seqno */
	spinlock_t fence_lock;
	u64 fence_context;
	u64 seq_emitted;
	u64 seq_retired;
	struct list_head fence_list;
	wait_queue_head_t fence_queue;
	struct timer_list fence_timer;	/* lockup detection */
	struct hrtimer poll_timer;	/* completion polling, no interrupt known */
	unsigned long last_progress;
	u32 last_rp, last_fence, last_status;
	bool hung;
	bool init_pending;		/* 3D init list waits for an extended mode */

	/* Engine reset of a hung engine (vendor disable / enable) */
	struct work_struct recover_work;
	u8 recover_auto;		/* lockups reset the engine, 2: SR20 retry */
	bool recover_deferred;		/* after the X server releases the queue */
	unsigned long recover_last;	/* jiffies of the last reset */
	unsigned int recoveries, recover_failures;

	struct mutex submit_lock;

	/* X server writing the queue itself (2D acceleration) */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;

	/* Display areas pinned at the start and below the queue */
	struct sis315_bo *reserve_bo;
	struct sis315_bo *reserve_top_bo;
	struct drm_file *reserve_owner;
	u64 reserve_size;
	u64 reserve_top;
	bool reserve_lost;

	struct sis315_flip *flip;	/* display flips, NULL without 3D */

	struct list_head debugfs_node;	/* devices the debugfs files may name */
	struct dentry *debugfs_recover, *debugfs_stall;
};

struct sis315_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place place;
	u32 domain;
	u32 submit_flags;	/* scratch of the submission holding the lock */
};

struct sis315_fence {
	struct dma_fence base;
	struct sis315_device *sdev;
	struct list_head node;
	bool has_2d;		/* also needs the 2D engine drained */
};

static inline struct sis315_device *to_sis315_device(struct drm_device *dev)
{
	return container_of(dev, struct sis315_device, drm);
}

static inline struct sis315_device *bdev_to_sis315(struct ttm_device *bdev)
{
	return container_of(bdev, struct sis315_device, bdev);
}

static inline struct sis315_bo *to_sis315_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct sis315_bo, tbo.base);
}

static inline struct sis315_bo *ttm_to_sis315_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct sis315_bo, tbo);
}

static inline u32 sis315_bo_vram_offset(struct sis315_bo *bo)
{
	return bo->tbo.resource->start << PAGE_SHIFT;
}

static inline bool sis315_has_3d(struct sis315_device *sdev)
{
	return sdev->fam != NULL;
}

				/* sis315_chip.c */
const struct sis315_chip *sis315_chip_lookup(u16 pci_id, u16 host_id);
int sis315_family_init(struct sis315_device *sdev);

static __always_inline u32 sis315_reg_entry(const struct sis315_family *f,
					    u32 reg)
{
	u32 i = (reg - SIS315_REG_FIRST) / 4;

	if (reg & 3 || i >= SIS315_NR_REGS)
		return SIS315_R_DENY;
	return f->regs[i];
}

static inline u8 sis315_reg_class(struct sis315_device *sdev, u32 reg)
{
	return sdev->fam ? SIS315_REG_CLASS(sis315_reg_entry(sdev->fam, reg)) :
			   SIS315_R_DENY;
}

				/* sis315_queue.c */
int sis315_queue_init(struct sis315_device *sdev);
void sis315_queue_fini(struct sis315_device *sdev);
int sis315_queue_setup(struct sis315_device *sdev);
int sis315_engine_ready(struct sis315_device *sdev);
int sis315_emit(struct sis315_device *sdev, const u32 *dw, u32 ndw);
int sis315_wait_idle_locked(struct sis315_device *sdev);
void sis315_fence_process(struct sis315_device *sdev);
struct sis315_fence *sis315_fence_alloc(void);
struct dma_fence *sis315_fence_publish(struct sis315_device *sdev,
				       struct sis315_fence *f, u64 seqno);
int sis315_seq_wait(struct sis315_device *sdev, u64 seqno, bool intr,
		    long timeout);
int sis315_wait_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv);
int sis315_engine_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
void sis315_engine_file_close(struct sis315_device *sdev,
			      struct drm_file *file_priv);
int sis315_engine_wait(struct sis315_device *sdev, struct drm_file *file_priv);
int sis315_recover_locked(struct sis315_device *sdev, bool sr20, const char *why);
int sis315_stall_test_locked(struct sis315_device *sdev);
void sis315_engine_dump(struct sis315_device *sdev, struct drm_printer *p);

				/* sis315_ttm.c */
int sis315_ttm_init(struct sis315_device *sdev);
void sis315_ttm_fini(struct sis315_device *sdev);
int sis315_bo_create(struct sis315_device *sdev, u64 size, u32 domain,
		     struct sis315_bo **pbo);
int sis315_bo_create_pinned(struct sis315_device *sdev, u64 start, u64 size,
			    struct sis315_bo **pbo);
void sis315_bo_put(struct sis315_bo *bo);
void sis315_bo_placement(struct sis315_bo *bo, u32 domain);
int sis315_gem_create_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv);
int sis315_gem_mmap_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int sis315_gem_wait_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv);
int sis315_fb_reserve_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv);
int sis315_reserve_console(struct sis315_device *sdev);
void sis315_reserve_release(struct sis315_device *sdev);
void sis315_reserve_file_close(struct sis315_device *sdev,
			       struct drm_file *file_priv);

				/* sis315_flip.c */
int sis315_flip_init(struct sis315_device *sdev);
void sis315_flip_fini(struct sis315_device *sdev);
int sis315_flip_restore_locked(struct sis315_device *sdev);
int sis315_flip_wait_write(struct sis315_device *sdev, struct sis315_bo *bo,
			   bool nowait);
int sis315_scanout_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
void sis315_flip_file_close(struct sis315_device *sdev, struct drm_file *file_priv);

				/* sis315_submit.c, sis315_parse.c */
void sis315_hw_track(const struct sis315_family *f, struct sis315_hw_state *hw,
		     u32 reg, u32 val);
int sis315_submit_open(struct drm_file *file_priv);
void sis315_submit_close(struct drm_file *file_priv);
int sis315_submit_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);

#define SIS315_READ(reg)	readl(sdev->mmio + (reg))
#define SIS315_WRITE(reg, val)	writel(val, sdev->mmio + (reg))

/* Sequencer and CRTC registers behind the relocated I/O ports */
#define SIS315_RELIO_SR_INDEX	0x44
#define SIS315_RELIO_SR_DATA	0x45
#define SIS315_RELIO_CR_INDEX	0x54
#define SIS315_RELIO_CR_DATA	0x55

#define SIS315_SR_PASSWORD	0x05
#	define SIS315_SR_UNLOCK		0x86
#	define SIS315_SR_UNLOCKED	0xa1
#define SIS315_SR_DRAM_SIZE	0x14
#define SIS315_SR_21		0x21	/* bit 4 cleared by the vendor queue setup */
#define SIS315_SR_PCI		0x20
#	define SIS315_SR20_ENABLE	0xa1	/* linear, relocated I/O, MMIO */
#	define SIS315_SR20_VENDOR	0xaf	/* sisgr.drv engine enable */
#define SIS315_SR_ENGINE	0x1e
#	define SIS315_SR1E_ENABLE	0xda	/* T&L, 2D, vertex fetch, parser, 3D */
#	define SIS315_SR1E_2D		0x40
#	define SIS315_SR1E_3D_ON	0x9a	/* T&L, vertex fetch, parser, 3D */
#	define SIS315_SR1E_3D_OFF	0x82	/* T&L, 3D */
#define SIS315_SR_QUEUE		0x26
#	define SIS315_SR26_RESET	0x01
#	define SIS315_SR26_VRAM		0x40
#	define SIS315_SR26_MODE_MASK	0xf0	/* AGP, VRAM, MMIO, bypass */
#	define SIS315_SR26_SIZE_MASK	0x0c
#define SIS315_SR_MODE		0x06
#	define SIS315_SR06_EXTENDED	0x02	/* extended mode: linear BAR0 aperture */
#define SIS315_SR_QUEUE_THRESHOLD 0x27
#	define SIS315_SR27_THRESHOLD	0x1f
#	define SIS315_SR27_VENDOR	0x20	/* sisgr.drv engine enable */
#define SIS315_CR_QUEUE_FLIP	0x55
#	define SIS315_CR55_KEEP		0x33
#define SIS315_CR_48		0x48	/* bit 5 set by the vendor queue setup */
#define SIS315_CR_LFB		0x78
#define SIS315_CR_UMA		0x79

/* Queue registers (QUEUE-NOTES.md, xf86-video-sis sis310_accel.h) */
#define SIS315_Q_BASE		0x85c0
#define SIS315_Q_WRITE_PTR	0x85c4
#define SIS315_Q_READ_PTR	0x85c8
#define SIS315_Q_STATUS		0x85cc
#	define SIS315_QS_IDLE		0x80000000	/* all idle, all queues empty */
#	define SIS315_QS_2D_IDLE	0x20000000
#	define SIS315_QS_2D_EMPTY	0x04000000

/* Packet framing (QUEUE-NOTES.md) */
#define SIS315_HDR_VALID_MASK	0x1ff00000
#define SIS315_HDR_VALID	0x16800000
#define SIS315_HDR_REG2D	0x16800000
#define SIS315_HDR_REG3D	0x36800000
#define SIS315_HDR_REG_MASK	0xffff0000
#define SIS315_HDR_LEN_MASK	0xfff00000

/* Fence counters written through the queue, read over MMIO */
#define SIS315_FENCE_REG	0x8b70
#define SIS315_FENCE_FLIP	0x8b74
#define SIS315_FENCE_AUX	0x8b78

/* 3D registers of the draw checks (TRACE-NOTES.md) */
#define SIS315_3D_VTX_FORMAT	0x8ae0
#	define SIS315_VTX_DWORDS(v)	(((v) >> 20) & 0x3f)
#define SIS315_3D_PRIM		0x8ae8
#define SIS315_3D_VB_CTL	0x8ac8
#define SIS315_3D_VB_MODE	0x8ad0
#	define SIS315_VB_MODE_INDEXED	1
#define SIS315_3D_ENABLE	0x8b00
#	define SIS315_EN_Z_USED		0x00580000	/* depth test, Z write, stencil */
#	define SIS315_EN_Z_WRITES	0x00500000	/* Z write, stencil */
#	define SIS315_EN_TEXTURE	0x00007600	/* bits 9, 10, 14:12 */
#	define SIS315_EN_STAGES(v)	(((v) >> 12) & 0x7)
#define SIS315_3D_ZSET		0x8b08
#	define SIS315_ZSET_32		0x00800000
#define SIS315_3D_DSTSET	0x8b20
#	define SIS315_DST_FMT(v)	(((v) >> 16) & 0xff)
#	define SIS315_DST_FMT_RGB565	0x11
#	define SIS315_DST_FMT_ARGB8888	0x33
#define SIS315_PITCH_MASK	0x00000fff	/* dwords */
#define SIS315_3D_CLIP_Y	0x8b64
#define SIS315_3D_CLIP_X	0x8b68
#	define SIS315_CLIP_RSVD		0xfc000000
#	define SIS315_CLIP_MIN(v)	(((v) >> 13) & 0x1fff)
#	define SIS315_CLIP_MAX(v)	((v) & 0x1fff)
#define SIS315_3D_8A84		0x8a84
#	define SIS315_8A84_CZ_MASK	0x58000000	/* coarse Z modes */
#	define SIS315_8A84_CZ_MODE1	0x10000000	/* 8 byte entries */
#	define SIS315_8A84_CZ_ZWRITE	0x08000000	/* with Z writes and clears */
#define SIS315_3D_CZ_PITCH	0x8a98
#	define SIS315_CZ_PITCH(v)	((v) & 0x3fff)
#define SIS315_3D_CZ_GRID	0x8a9c	/* clear value << 16 | w / 4 << 8 | h / 4 */
#	define SIS315_CZ_BLOCKS_W(v)	((((v) >> 8) & 0xff) * 4)
#	define SIS315_CZ_BLOCKS_H(v)	(((v) & 0xff) * 4)
#	define SIS315_CZ_BLOCK_W	8
#	define SIS315_CZ_BLOCK_H	4
#	define SIS315_CZ_ENTRY		8
#define SIS315_CZ_CLEAR_VAL	0x40	/* 8d5c */
#define SIS315_3D_ENDLIST	0x8d60
#define SIS315_3D_PRIMEND	0x8d64
#	define SIS315_PRIMEND_VAL	2
#define SIS315_COLOR_ADDR_FLAGS	0x58000000
#define SIS315_Z_ADDR_FLAGS	0x2c000000
#define SIS315_TEX_STAGE_SIZE	0x60
#	define SIS315_TEX_FMT(v)	((v) >> 24)
#	define SIS315_TEX_TYPE_MASK	0x0000f000	/* 3D, cube: family 0x800 */
#	define SIS315_TEX_AGP_LEVELS	0xfff00000	/* +0x04 bit 20 + level */
#	define SIS315_TEX_FMT_DXT1	0x19
#	define SIS315_TEX_FMT_DXT5	0x1b

/* 2D engine (xf86-video-sis sis310_accel.h) */
#define SIS315_2D_SRC_ADDR	0x8200
#define SIS315_2D_SRC_PITCH	0x8204
#define SIS315_2D_SRC_Y		0x8208	/* x << 16 | y */
#define SIS315_2D_DST_Y		0x820c
#define SIS315_2D_DST_ADDR	0x8210
#define SIS315_2D_DST_PITCH	0x8214	/* height << 16 | pitch */
#define SIS315_2D_RECT		0x8218	/* h << 16 | w */
#define SIS315_2D_PAT_FG	0x821c
#define SIS315_2D_COMMAND	0x823c
#	define SIS315_2D_ROP_COPY	0xcc00
#	define SIS315_2D_ROP_PAT	0xf000
#	define SIS315_2D_DEPTH(cpp)	((cpp) == 4 ? 0x20000 : (cpp) == 2 ? 0x10000 : 0)
#define SIS315_2D_DEV_HEIGHT	0xfff
#define SIS315_2D_MAX_X		4096
#define SIS315_2D_MAX_ROWS	2048
#define SIS315_2D_MAX_PITCH	0xfffc

static inline u8 sis315_sr_read(struct sis315_device *sdev, u8 index)
{
	iowrite8(index, sdev->relio + SIS315_RELIO_SR_INDEX);
	return ioread8(sdev->relio + SIS315_RELIO_SR_DATA);
}

static inline void sis315_sr_write(struct sis315_device *sdev, u8 index, u8 val)
{
	iowrite8(index, sdev->relio + SIS315_RELIO_SR_INDEX);
	iowrite8(val, sdev->relio + SIS315_RELIO_SR_DATA);
}

static inline u8 sis315_cr_read(struct sis315_device *sdev, u8 index)
{
	iowrite8(index, sdev->relio + SIS315_RELIO_CR_INDEX);
	return ioread8(sdev->relio + SIS315_RELIO_CR_DATA);
}

static inline void sis315_cr_write(struct sis315_device *sdev, u8 index, u8 val)
{
	iowrite8(index, sdev->relio + SIS315_RELIO_CR_INDEX);
	iowrite8(val, sdev->relio + SIS315_RELIO_CR_DATA);
}

/* Unlocks the extended sequencer registers, returns the old lock state */
static inline u8 sis315_unlock(struct sis315_device *sdev)
{
	u8 lock = sis315_sr_read(sdev, SIS315_SR_PASSWORD);

	if (lock != SIS315_SR_UNLOCKED)
		sis315_sr_write(sdev, SIS315_SR_PASSWORD, SIS315_SR_UNLOCK);
	return lock;
}

static inline void sis315_relock(struct sis315_device *sdev, u8 lock)
{
	if (lock != SIS315_SR_UNLOCKED)
		sis315_sr_write(sdev, SIS315_SR_PASSWORD, 0x00);
}

#endif
