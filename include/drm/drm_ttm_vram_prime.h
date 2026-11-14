/* SPDX-License-Identifier: GPL-2.0 */
/*
 * PRIME export of TTM video memory buffer objects and the queue of
 * submissions waiting for an importer's fences (drm_ttm_vram_prime.c).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#ifndef DRM_TTM_VRAM_PRIME_H
#define DRM_TTM_VRAM_PRIME_H

#include <linux/dma-fence.h>
#include <linux/list.h>
#include <linux/types.h>

struct dma_buf;
struct drm_device;
struct drm_gem_object;
struct drm_ttm_vram_prime_queue;
struct drm_ttm_vram_prime_fence;

struct dma_buf *drm_ttm_vram_prime_export(struct drm_gem_object *obj, int flags);
struct drm_gem_object *drm_ttm_vram_prime_import(struct drm_device *dev,
						 struct dma_buf *dma_buf);
struct dma_fence *drm_ttm_vram_prime_foreign_fence(struct drm_gem_object *obj,
						   u64 context, bool write);

/*
 * A validated submission of the exporter that waits for foreign fences,
 * embedded in the driver's job.  The queue runs jobs in push order, each
 * once its dependencies signalled (or failed after the dependency timeout),
 * through &drm_ttm_vram_prime_queue_ops.run; the job fence, published at
 * push, signals after the driver's hardware fence and never before the
 * fence of an earlier job.
 */
struct drm_ttm_vram_prime_job {
	struct drm_ttm_vram_prime_queue *queue;
	struct list_head node;
	struct drm_ttm_vram_prime_fence *fence;
	struct dma_fence **deps;
	unsigned int nr_deps, max_deps, next_dep;
	struct dma_fence_cb cb;
	bool cb_armed;
	unsigned long deadline;
};

struct drm_ttm_vram_prime_queue_ops {
	/* executes the job, *hw: its hardware fence (referenced) or NULL when done */
	int (*run)(struct drm_ttm_vram_prime_job *job, struct dma_fence **hw);
	/* releases the driver's job, called once per pushed job after run or failure */
	void (*free)(struct drm_ttm_vram_prime_job *job);
};

struct drm_ttm_vram_prime_queue *
drm_ttm_vram_prime_queue_create(const char *name,
				const struct drm_ttm_vram_prime_queue_ops *ops);
void drm_ttm_vram_prime_queue_destroy(struct drm_ttm_vram_prime_queue *q);
bool drm_ttm_vram_prime_queue_busy(struct drm_ttm_vram_prime_queue *q);
int drm_ttm_vram_prime_queue_wait_idle(struct drm_ttm_vram_prime_queue *q);
bool drm_ttm_vram_prime_queue_waits(struct drm_ttm_vram_prime_queue *q,
				    struct drm_gem_object *obj, u64 context,
				    bool write);

int drm_ttm_vram_prime_job_init(struct drm_ttm_vram_prime_queue *q,
				struct drm_ttm_vram_prime_job *job);
int drm_ttm_vram_prime_job_add_deps(struct drm_ttm_vram_prime_job *job,
				    struct drm_gem_object *obj, u64 context,
				    bool write);
void drm_ttm_vram_prime_job_cleanup(struct drm_ttm_vram_prime_job *job);
struct dma_fence *drm_ttm_vram_prime_job_push(struct drm_ttm_vram_prime_job *job);

#endif
