// SPDX-License-Identifier: GPL-2.0
/*
 * Video memory management of the SiS 310 family render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "sis315_drv.h"

/* ================================================================
 * TTM device
 */

static struct ttm_tt *sis315_ttm_tt_create(struct ttm_buffer_object *bo,
					   u32 page_flags)
{
	struct ttm_tt *tt;

	tt = kzalloc_obj(*tt);
	if (!tt)
		return NULL;

	if (ttm_tt_init(tt, bo, page_flags, ttm_cached, 0)) {
		kfree(tt);
		return NULL;
	}
	return tt;
}

static void sis315_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
	ttm_tt_fini(tt);
	kfree(tt);
}

static void sis315_evict_flags(struct ttm_buffer_object *bo,
			       struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

static int sis315_bo_move(struct ttm_buffer_object *bo, bool evict,
			  struct ttm_operation_ctx *ctx,
			  struct ttm_resource *new_mem,
			  struct ttm_place *hop)
{
	struct ttm_resource *old_mem = bo->resource;
	int ret;

	if (!old_mem) {
		if (new_mem->mem_type != TTM_PL_SYSTEM) {
			hop->mem_type = TTM_PL_SYSTEM;
			hop->flags = TTM_PL_FLAG_TEMPORARY;
			return -EMULTIHOP;
		}
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}

	/* Copies are done by the CPU once the engine is done with the buffer */
	ret = ttm_bo_wait_ctx(bo, ctx);
	if (ret)
		return ret;

	/* Never populated: nothing to copy, but into VRAM the copy clears */
	if (old_mem->mem_type == TTM_PL_SYSTEM && !bo->ttm &&
	    new_mem->mem_type != TTM_PL_VRAM) {
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}
	return ttm_bo_move_memcpy(bo, ctx, new_mem);
}

static int sis315_io_mem_reserve(struct ttm_device *bdev,
				 struct ttm_resource *mem)
{
	struct sis315_device *sdev = bdev_to_sis315(bdev);

	switch (mem->mem_type) {
	case TTM_PL_SYSTEM:
		break;
	case TTM_PL_VRAM:
		mem->bus.offset = (mem->start << PAGE_SHIFT) + sdev->fb_base;
		mem->bus.is_iomem = true;
		mem->bus.caching = ttm_write_combined;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct ttm_device_funcs sis315_ttm_funcs = {
	.ttm_tt_create = sis315_ttm_tt_create,
	.ttm_tt_destroy = sis315_ttm_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = sis315_evict_flags,
	.move = sis315_bo_move,
	.io_mem_reserve = sis315_io_mem_reserve,
};

int sis315_ttm_init(struct sis315_device *sdev)
{
	struct drm_device *dev = &sdev->drm;
	int ret;

	ret = ttm_device_init(&sdev->bdev, &sis315_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager, 0);
	if (ret)
		return ret;

	ret = ttm_range_man_init(&sdev->bdev, TTM_PL_VRAM, false,
				 sdev->vram_size >> PAGE_SHIFT);
	if (ret)
		ttm_device_fini(&sdev->bdev);
	return ret;
}

void sis315_ttm_fini(struct sis315_device *sdev)
{
	ttm_range_man_fini(&sdev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&sdev->bdev);
}

/* ================================================================
 * Buffer objects
 */

static void sis315_gem_free(struct drm_gem_object *gem)
{
	ttm_bo_fini(&to_sis315_bo(gem)->tbo);
}

static const struct drm_gem_object_funcs sis315_gem_funcs = {
	.free = sis315_gem_free,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
};

static void sis315_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct sis315_bo *bo = ttm_to_sis315_bo(tbo);

	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

void sis315_bo_placement(struct sis315_bo *bo, u32 domain)
{
	memset(&bo->place, 0, sizeof(bo->place));
	bo->place.mem_type = domain == SIS315_GEM_DOMAIN_VRAM ?
		TTM_PL_VRAM : TTM_PL_SYSTEM;
	bo->placement.num_placement = 1;
	bo->placement.placement = &bo->place;
}

int sis315_bo_create(struct sis315_device *sdev, u64 size, u32 domain,
		     struct sis315_bo **pbo)
{
	struct drm_gem_object *gem;
	struct sis315_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size || size > sdev->vram_size)
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &sis315_gem_funcs;
	ret = drm_gem_object_init(&sdev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* Created in system memory, moved into VRAM on first GPU use */
	bo->domain = domain;
	bo->tbo.bdev = &sdev->bdev;
	sis315_bo_placement(bo, SIS315_GEM_DOMAIN_SYSTEM);

	/* On failure sis315_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&sdev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, true, NULL, NULL,
				   sis315_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

/* Pinned at a fixed place in video memory: display areas, the queue */
int sis315_bo_create_pinned(struct sis315_device *sdev, u64 start, u64 size,
			    struct sis315_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct sis315_bo *bo;
	int ret;

	ret = sis315_bo_create(sdev, size, SIS315_GEM_DOMAIN_VRAM, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	sis315_bo_placement(bo, SIS315_GEM_DOMAIN_VRAM);
	bo->place.fpfn = start >> PAGE_SHIFT;
	bo->place.lpfn = (start + bo->tbo.base.size) >> PAGE_SHIFT;
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	sis315_bo_placement(bo, SIS315_GEM_DOMAIN_VRAM);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

void sis315_bo_put(struct sis315_bo *bo)
{
	if (bo->tbo.pin_count) {
		ttm_bo_reserve(&bo->tbo, false, false, NULL);
		ttm_bo_unpin(&bo->tbo);
		ttm_bo_unreserve(&bo->tbo);
	}
	drm_gem_object_put(&bo->tbo.base);
}

/* ================================================================
 * Reserved display areas
 */

/* Pins size bytes at the start and top bytes at the end, the command
 * queue at the very end has its own pinned object
 */
static int sis315_reserve(struct sis315_device *sdev, u64 size, u64 top)
{
	u64 qtop = sdev->vram_size - sdev->qoffset;
	int ret;

	size = PAGE_ALIGN(size);
	top = PAGE_ALIGN(max(top, qtop));
	if (!size || size + top > sdev->vram_size)
		return -EINVAL;

	ret = sis315_bo_create_pinned(sdev, 0, size, &sdev->reserve_bo);
	if (ret)
		return ret;

	if (top > qtop) {
		ret = sis315_bo_create_pinned(sdev, sdev->vram_size - top,
					      top - qtop, &sdev->reserve_top_bo);
		if (ret) {
			sis315_bo_put(sdev->reserve_bo);
			sdev->reserve_bo = NULL;
			return ret;
		}
	}
	sdev->reserve_size = size;
	sdev->reserve_top = top;
	sdev->reserve_lost = false;
	return 0;
}

/* Called with submit_lock held or before registration */
void sis315_reserve_release(struct sis315_device *sdev)
{
	if (sdev->reserve_bo)
		sis315_bo_put(sdev->reserve_bo);
	if (sdev->reserve_top_bo)
		sis315_bo_put(sdev->reserve_top_bo);
	sdev->reserve_bo = NULL;
	sdev->reserve_top_bo = NULL;
	sdev->reserve_owner = NULL;
}

/* The console mode is not decoded: half of video memory stays reserved
 * until the display driver replaces the reservation
 */
static int sis315_reserve_console_sizes(struct sis315_device *sdev)
{
	return sis315_reserve(sdev, sdev->vram_size / SIS315_CONSOLE_RESERVE_DIV, 0);
}

int sis315_reserve_console(struct sis315_device *sdev)
{
	int ret;

	ret = sis315_reserve_console_sizes(sdev);
	if (ret)
		drm_err(&sdev->drm, "failed to reserve console memory: %d\n", ret);
	sdev->reserve_owner = NULL;
	return ret;
}

/*
 * Replaces the reservation.  The ranges may overlap the old ones, which
 * are released first; on failure the old or the console reservation is
 * restored, without any submissions are refused.
 */
static int sis315_reserve_replace(struct sis315_device *sdev, u64 size, u64 top)
{
	u64 old_size = sdev->reserve_size, old_top = sdev->reserve_top;
	int ret;

	sis315_reserve_release(sdev);
	ret = size ? sis315_reserve(sdev, size, top) :
		     sis315_reserve_console_sizes(sdev);
	if (!ret)
		return 0;

	if (sis315_reserve(sdev, old_size, old_top) &&
	    sis315_reserve_console_sizes(sdev)) {
		drm_err(&sdev->drm, "display memory unprotected, submissions refused\n");
		sdev->reserve_lost = true;
	}
	return ret;
}

int sis315_fb_reserve_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv)
{
	struct sis315_device *sdev = to_sis315_device(dev);
	struct drm_sis315_fb_reserve *args = data;
	u32 handle;
	int ret;

	if (args->pad || args->size > sdev->vram_size ||
	    args->top > sdev->vram_size ||
	    PAGE_ALIGN(args->size) + PAGE_ALIGN(args->top) > sdev->vram_size ||
	    (args->top && !args->size))
		return -EINVAL;

	mutex_lock(&sdev->submit_lock);

	if (sdev->reserve_owner && sdev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	args->handle = 0;
	ret = sis315_reserve_replace(sdev, args->size, args->top);
	if (ret || !args->size)
		goto out;

	ret = drm_gem_handle_create(file_priv, &sdev->reserve_bo->tbo.base,
				    &handle);
	if (ret) {
		sis315_reserve_replace(sdev, 0, 0);
		goto out;
	}

	sdev->reserve_owner = file_priv;
	args->handle = handle;
out:
	mutex_unlock(&sdev->submit_lock);
	return ret;
}

void sis315_reserve_file_close(struct sis315_device *sdev,
			       struct drm_file *file_priv)
{
	mutex_lock(&sdev->submit_lock);
	if (sdev->reserve_owner == file_priv)
		sis315_reserve_replace(sdev, 0, 0);
	mutex_unlock(&sdev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int sis315_gem_create_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv)
{
	struct sis315_device *sdev = to_sis315_device(dev);
	struct drm_sis315_gem_create *args = data;
	struct sis315_bo *bo;
	int ret;

	if (args->flags & ~SIS315_GEM_DOMAIN_SYSTEM)
		return -EINVAL;

	ret = sis315_bo_create(sdev, args->size, args->flags, &bo);
	if (ret)
		return ret;

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int sis315_gem_mmap_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct drm_sis315_gem_mmap *args = data;
	struct drm_gem_object *gem;

	if (args->pad)
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	args->offset = drm_vma_node_offset_addr(&gem->vma_node);
	drm_gem_object_put(gem);
	return 0;
}

int sis315_gem_wait_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct drm_sis315_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(SIS315_GEM_WAIT_NOWAIT | SIS315_GEM_WAIT_READ))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with GPU writes */
	usage = (args->flags & SIS315_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
						       DMA_RESV_USAGE_READ;

	/* Finished work returns without a sleep for the next poll */
	sis315_fence_process(to_sis315_device(dev));
	if (args->flags & SIS315_GEM_WAIT_NOWAIT) {
		ret = dma_resv_test_signaled(gem->resv, usage) ? 0 : -EBUSY;
	} else {
		timeout = args->timeout_ns > 0 ?
			nsecs_to_jiffies(args->timeout_ns) : MAX_SCHEDULE_TIMEOUT;
		ret = dma_resv_wait_timeout(gem->resv, usage, true, timeout);
		if (ret == 0)
			ret = -ETIME;
		else if (ret > 0)
			ret = 0;
	}
	/* CPU writes to an image a flip moves off the display */
	if (!ret && !(args->flags & SIS315_GEM_WAIT_READ))
		ret = sis315_flip_wait_write(to_sis315_device(dev), to_sis315_bo(gem),
					     args->flags & SIS315_GEM_WAIT_NOWAIT);

	drm_gem_object_put(gem);
	return ret;
}
