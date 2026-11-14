/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Private header of the PowerVR PCX1 / PCX2 render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#ifndef __PCX_DRV_H__
#define __PCX_DRV_H__

#include <linux/dma-fence.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/pci.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/xarray.h>

#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_print.h>
#include <drm/pcx_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#include "pcx_regs.h"

#define DRIVER_AUTHOR		"René Rebe"
#define DRIVER_NAME		"pcx"
#define DRIVER_DESC		"PowerVR PCX1 / PCX2"
#define DRIVER_MAJOR		1
#define DRIVER_MINOR		0
#define DRIVER_PATCHLEVEL	0

#define PCX_MAX_SUBMIT_BOS	4096
#define PCX_RECOMMENDED_BANKS	2

struct pcx_job;

struct pcx_device {
	struct drm_device drm;
	struct ttm_device bdev;
	const struct pcx_chip *chip;

	void __iomem *regs;		/* BAR 0 */
	void __iomem *lmem;		/* BAR 1, write combined */
	resource_size_t lmem_base;
	u32 lmem_size;
	u32 hw_id, hw_rev;		/* ID / REVISION registers */
	u8 pci_rev;
	bool irq;			/* end of render interrupt requested */

	struct pcx_bo *rsvd_bo;		/* first page: low tags, white texel, fog ramp */
	struct pcx_bo *ooc_bo;		/* out of cache planes at ISP_BASE */

	/* Execution: one render at a time, in submission order */
	struct mutex submit_lock;	/* seqno and queue order */
	struct mutex exec_lock;		/* kicks and resets */
	spinlock_t irq_lock;		/* running, queue, done, INTSTATUS reads */
	struct list_head queue;		/* jobs not started */
	struct list_head done;		/* finished jobs, references to drop */
	struct pcx_job *running;
	struct workqueue_struct *wq;
	struct work_struct exec_work;
	struct work_struct free_work;	/* drops finished jobs' references */
	struct delayed_work timeout_work;
	struct delayed_work dep_work;	/* foreign fence timeout of the head */
	struct hrtimer poll_timer;
	struct pcx_hw_shadow shadow;	/* register values in the chip, exec_lock */
	bool stopping;

	/* Fences (inline locks), seqno = submission order */
	u64 fence_context;
	u64 seq_emitted, seq_retired;
	u64 err_seq;			/* last render that failed */
	struct xarray failed;		/* seqnos of failed renders */
	wait_queue_head_t fence_queue;

	/* Statistics (debugfs) */
	u64 renders, irq_done, poll_done, timeouts, irq_missed, resets;
	u32 kick_status;		/* INTSTATUS read after the last pulse */
	u32 last_status;		/* INTSTATUS of the last completion */
	u64 last_us;			/* duration of the last render */
	u64 kick_ns, kick_ns_max;	/* CPU time of the kick sequence */
	u64 dep_timeouts;
	u32 sub_us[4][2];		/* SUBMIT phases, last / max: validate, lock, fence, total */
	u64 sub_deps;			/* foreign fences collected */
	u64 sub_dep_waits;		/* jobs that had to wait for one at the kick */
};

/* Local memory bo (TTM, placed at creation and pinned) */
struct pcx_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place place;
	u32 flags;			/* PCX_GEM_LOCAL_* */
	u32 bank_pages;			/* pages per bank part (MIRROR: half the bo) */
};

/* PARAM bo memory: 16 KB chunks, one TLB slot each (pcx_param.c) */
struct pcx_param {
	u32 nchunks, plane_chunks, owned;
	struct page **pages;		/* PCX_PARAM_PAGE / PAGE_SIZE per chunk */
	dma_addr_t *dma;		/* per chunk */
	u32 tlb[PCX_TLB_SLOTS];		/* page numbers of the slots */
	u32 page_ctrl;
	void *region;			/* PCX1: contiguous region area */
	dma_addr_t region_dma;
	u32 region_bytes;
};

/* DMA bo: PARAM (chunks), CONTIG (contiguous), PRIME import */
struct pcx_cbo {
	struct drm_gem_object base;
	u32 domain;			/* PCX_GEM_DOMAIN_* */
	struct pcx_param *param;	/* PARAM */
	void *vaddr;			/* CONTIG */
	dma_addr_t dma;
	size_t alloc;			/* CONTIG / import bytes */
	u32 user_size;			/* mmap: PARAM plane area, CONTIG size */
	u32 region_size;		/* PARAM: kernel region area after the plane area */
	struct sg_table *sgt;		/* import */
};

struct pcx_fence {
	struct dma_fence base;
};

struct pcx_job {
	struct list_head node;
	struct pcx_device *ldev;
	struct pcx_fence *fence;	/* reference */
	u64 seqno;
	struct pcx_cbo *param;		/* references */
	struct drm_gem_object *target;
	struct drm_gem_object **bos;
	u32 nr_bos;
	struct dma_fence **deps;	/* foreign fences waited for before the kick */
	u32 nr_deps, next_dep;
	struct dma_fence_cb dep_cb;
	bool dep_armed;			/* dep_cb added, not called yet */
	ktime_t dep_since;		/* first wait for a foreign fence */
	__le32 *region;			/* validated stream, little endian */
	u32 *fog_table;			/* NULL: vendor table */
	struct pcx_render r;
	bool poll;
	ktime_t start;
};

static inline struct pcx_device *to_pcx_device(struct drm_device *dev)
{
	return container_of(dev, struct pcx_device, drm);
}

static inline struct pcx_device *bdev_to_pcx(struct ttm_device *bdev)
{
	return container_of(bdev, struct pcx_device, bdev);
}

static inline struct pcx_bo *ttm_to_pcx_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct pcx_bo, tbo);
}

static inline struct pcx_cbo *to_pcx_cbo(struct drm_gem_object *gem)
{
	return container_of(gem, struct pcx_cbo, base);
}

static inline u64 pcx_bo_offset(struct pcx_bo *bo)
{
	return (u64)bo->tbo.resource->start << PAGE_SHIFT;
}

#define PCX_READ(ldev, idx)		readl((ldev)->regs + 4 * (idx))
#define PCX_WRITE(ldev, idx, v)		writel(v, (ldev)->regs + 4 * (idx))

				/* pcx_drv.c, module parameters */
extern unsigned int pcx_poll_us;
extern unsigned int pcx_irq_grace_ms;
extern unsigned int pcx_timeout_ms;
extern unsigned int pcx_reset_reads;
extern unsigned int pcx_dep_timeout_ms;

				/* pcx_lmem.c */
int pcx_lmem_init(struct pcx_device *ldev);
void pcx_lmem_fini(struct pcx_device *ldev);
int pcx_lmem_reserve(struct pcx_device *ldev);
void pcx_lmem_release(struct pcx_device *ldev);
bool pcx_gem_is_local(struct drm_gem_object *gem);
int pcx_bo_create(struct pcx_device *ldev, u64 size, u32 flags, u64 fixed,
		  struct pcx_bo **pbo);
void pcx_bo_put(struct pcx_bo *bo);
u64 pcx_lmem_avail(struct pcx_device *ldev);
u32 pcx_white_texel(void);
u32 pcx_fog_ramp(void);

				/* pcx_param.c */
extern int pcx_tlb_window;
struct pcx_param *pcx_param_alloc(struct pcx_device *ldev, u32 size, u32 region_bytes);
void pcx_param_free(struct device *dev, struct pcx_param *p);
void pcx_param_upload(struct device *dev, struct pcx_param *p, const __le32 *words, u32 ndw);
vm_fault_t pcx_param_fault(struct pcx_param *p, pgoff_t pgoff, struct vm_fault *vmf);

				/* pcx_cbo.c */
bool pcx_gem_is_cbo(struct drm_gem_object *gem);
int pcx_cbo_create(struct pcx_device *ldev, u32 domain, u64 size, u32 region_size,
		   struct pcx_cbo **pcbo);
struct drm_gem_object *pcx_gem_prime_import_sg_table(struct drm_device *dev,
						     struct dma_buf_attachment *attach,
						     struct sg_table *sgt);

				/* pcx_gem.c */
int pcx_gem_create_ioctl(struct drm_device *dev, void *data, struct drm_file *file_priv);
int pcx_gem_mmap_ioctl(struct drm_device *dev, void *data, struct drm_file *file_priv);
int pcx_gem_wait_ioctl(struct drm_device *dev, void *data, struct drm_file *file_priv);
int pcx_gem_info_ioctl(struct drm_device *dev, void *data, struct drm_file *file_priv);

				/* pcx_exec.c */
int pcx_exec_init(struct pcx_device *ldev);
void pcx_exec_fini(struct pcx_device *ldev);
void pcx_exec_hw_init(struct pcx_device *ldev);
irqreturn_t pcx_irq_handler(int irq, void *arg);
struct pcx_fence *pcx_fence_alloc(void);
u64 pcx_fence_publish(struct pcx_device *ldev, struct pcx_fence *f);
void pcx_exec_queue(struct pcx_device *ldev, struct pcx_job *job);
void pcx_job_free(struct pcx_job *job);
int pcx_wait_ioctl(struct drm_device *dev, void *data, struct drm_file *file_priv);
void pcx_exec_debugfs(struct pcx_device *ldev, struct drm_printer *p);

				/* pcx_submit.c */
int pcx_submit_ioctl(struct drm_device *dev, void *data, struct drm_file *file_priv);

#endif
