// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Video memory management for the SiS 300 series driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_allocation.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "sis_drv.h"

/* ================================================================
 * TTM device
 */

static struct ttm_tt *sis_ttm_tt_create(struct ttm_buffer_object *bo,
					u32 page_flags)
{
	struct ttm_tt *tt;

#if IS_ENABLED(CONFIG_AGP)
	struct sis_device *sdev = bdev_to_sis(bo->bdev);

	if (sdev->agp_tt_pages)
		return ttm_agp_tt_create(bo, sdev->agp_bridge, page_flags);
#endif

	tt = kzalloc_obj(*tt);
	if (!tt)
		return NULL;

	if (ttm_tt_init(tt, bo, page_flags, ttm_cached, 0)) {
		kfree(tt);
		return NULL;
	}
	return tt;
}

static void sis_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
#if IS_ENABLED(CONFIG_AGP)
	if (bdev_to_sis(bdev)->agp_tt_pages) {
		ttm_agp_destroy(tt);
		return;
	}
#endif
	ttm_tt_fini(tt);
	kfree(tt);
}

static void sis_evict_flags(struct ttm_buffer_object *bo,
			    struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

#if IS_ENABLED(CONFIG_AGP)
/* The first unbind keeps the agp_memory, only a released one binds anew */
static void sis_agp_tt_release(struct ttm_tt *tt)
{
	while (ttm_agp_is_bound(tt))
		ttm_agp_unbind(tt);
}
#endif

static int sis_bo_move(struct ttm_buffer_object *bo, bool evict,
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

#if IS_ENABLED(CONFIG_AGP)
	/* Bound only after the wait, a failed move must not keep the range */
	if (new_mem->mem_type == TTM_PL_TT) {
		ret = ttm_bo_populate(bo, ctx);
		if (ret)
			return ret;
		sis_agp_tt_release(bo->ttm);
		ret = ttm_agp_bind(bo->ttm, new_mem);
		if (ret)
			return ret;
	}
#endif

	/* Never populated: nothing to copy, but into VRAM the copy clears */
	if (old_mem->mem_type == TTM_PL_SYSTEM && !bo->ttm &&
	    new_mem->mem_type != TTM_PL_VRAM) {
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}

#if IS_ENABLED(CONFIG_AGP)
	/* AGP and system placements share the pages, only the GART binding changes */
	if ((old_mem->mem_type == TTM_PL_SYSTEM || old_mem->mem_type == TTM_PL_TT) &&
	    new_mem->mem_type == TTM_PL_TT) {
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}
	if (old_mem->mem_type == TTM_PL_TT && new_mem->mem_type == TTM_PL_SYSTEM) {
		sis_agp_tt_release(bo->ttm);
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}
	if (old_mem->mem_type == TTM_PL_TT) {
		ret = ttm_bo_move_memcpy(bo, ctx, new_mem);
		if (!ret)
			sis_agp_tt_release(bo->ttm);
		return ret;
	}
	ret = ttm_bo_move_memcpy(bo, ctx, new_mem);
	if (ret && new_mem->mem_type == TTM_PL_TT)
		sis_agp_tt_release(bo->ttm);
	return ret;
#else
	return ttm_bo_move_memcpy(bo, ctx, new_mem);
#endif
}

static int sis_io_mem_reserve(struct ttm_device *bdev, struct ttm_resource *mem)
{
	struct sis_device *sdev = bdev_to_sis(bdev);

	switch (mem->mem_type) {
	case TTM_PL_SYSTEM:
	case TTM_PL_TT:		/* CPU access through the pages */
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

static const struct ttm_device_funcs sis_ttm_funcs = {
	.ttm_tt_create = sis_ttm_tt_create,
	.ttm_tt_destroy = sis_ttm_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = sis_evict_flags,
	.move = sis_bo_move,
	.io_mem_reserve = sis_io_mem_reserve,
};

int sis_ttm_init(struct sis_device *sdev)
{
	struct drm_device *dev = &sdev->drm;
	int ret;

	/* GATT entries hold 32 bit page addresses */
	ret = ttm_device_init(&sdev->bdev, &sis_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager,
			      sdev->agp_tt_pages ? TTM_ALLOCATION_POOL_USE_DMA32 : 0);
	if (ret)
		return ret;

	ret = ttm_range_man_init(&sdev->bdev, TTM_PL_VRAM, false,
				 sdev->vram_size >> PAGE_SHIFT);
	if (ret)
		goto err_device;

	ret = sis_agp_ttm_init(sdev);
	if (ret)
		goto err_vram;
	return 0;

err_vram:
	ttm_range_man_fini(&sdev->bdev, TTM_PL_VRAM);
err_device:
	ttm_device_fini(&sdev->bdev);
	return ret;
}

void sis_ttm_fini(struct sis_device *sdev)
{
	sis_agp_ttm_fini(sdev);
	ttm_range_man_fini(&sdev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&sdev->bdev);
}

/* ================================================================
 * Buffer objects
 */

static void sis_gem_free(struct drm_gem_object *gem)
{
	ttm_bo_fini(&to_sis_bo(gem)->tbo);
}

static const struct drm_gem_object_funcs sis_gem_funcs = {
	.free = sis_gem_free,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
};

static void sis_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct sis_bo *bo = ttm_to_sis_bo(tbo);

	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

void sis_bo_placement(struct sis_bo *bo, u32 domain)
{
	memset(bo->places, 0, sizeof(bo->places));
	bo->places[0].mem_type = domain == SIS_GEM_DOMAIN_VRAM ?
		TTM_PL_VRAM : TTM_PL_SYSTEM;
	bo->placement.num_placement = 1;
	bo->placement.placement = bo->places;
}

/* Textures may also be fetched from AGP memory */
void sis_bo_placement_texture(struct sis_bo *bo)
{
	struct sis_device *sdev = bdev_to_sis(bo->tbo.bdev);

	sis_bo_placement(bo, SIS_GEM_DOMAIN_VRAM);
	if (sdev->agp_tt_pages) {
		bo->places[1].mem_type = TTM_PL_TT;
		bo->placement.num_placement = 2;
	}
}

int sis_bo_create(struct sis_device *sdev, u64 size, u32 domain,
		  struct sis_bo **pbo)
{
	struct drm_gem_object *gem;
	struct sis_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size || size > sdev->vram_size)
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &sis_gem_funcs;
	ret = drm_gem_object_init(&sdev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* Created in system memory, moved into VRAM on first GPU use */
	bo->domain = domain;
	bo->tbo.bdev = &sdev->bdev;
	sis_bo_placement(bo, SIS_GEM_DOMAIN_SYSTEM);

	/* On failure sis_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&sdev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, true, NULL, NULL,
				   sis_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

/* Pinned at a fixed place in video memory, used by the display */
static int sis_bo_create_pinned(struct sis_device *sdev, u64 start, u64 size,
				struct sis_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct sis_bo *bo;
	int ret;

	ret = sis_bo_create(sdev, size, SIS_GEM_DOMAIN_VRAM, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	sis_bo_placement(bo, SIS_GEM_DOMAIN_VRAM);
	bo->places[0].fpfn = start >> PAGE_SHIFT;
	bo->places[0].lpfn = (start + bo->tbo.base.size) >> PAGE_SHIFT;
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	sis_bo_placement(bo, SIS_GEM_DOMAIN_VRAM);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

void sis_bo_put(struct sis_bo *bo)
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

/* Pins size bytes at the start and top bytes at the end, the turbo queue
 * always stays reserved: its entries become register writes
 */
static int sis_reserve(struct sis_device *sdev, u64 size, u64 top)
{
	int ret;

	size = PAGE_ALIGN(size);
	if (size < sdev->vram_size)
		top = max(top, sis_tq_top(sdev));
	top = PAGE_ALIGN(top);
	if (!size || size + top > sdev->vram_size)
		return -EINVAL;

	ret = sis_bo_create_pinned(sdev, 0, size, &sdev->reserve_bo);
	if (ret)
		return ret;

	if (top) {
		ret = sis_bo_create_pinned(sdev, sdev->vram_size - top, top,
					   &sdev->reserve_top_bo);
		if (ret) {
			sis_bo_put(sdev->reserve_bo);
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
void sis_reserve_release(struct sis_device *sdev)
{
	if (sdev->reserve_bo)
		sis_bo_put(sdev->reserve_bo);
	if (sdev->reserve_top_bo)
		sis_bo_put(sdev->reserve_top_bo);
	sdev->reserve_bo = NULL;
	sdev->reserve_top_bo = NULL;
	sdev->reserve_owner = NULL;
}

/* The console mode is not decoded, half of video memory and the turbo
 * queue/cursor area of the X driver and sisfb stay reserved until the
 * display driver replaces the reservation
 */
static int sis_reserve_console_sizes(struct sis_device *sdev)
{
	return sis_reserve(sdev, sdev->vram_size / 2, sis_is_6326(sdev) ?
			   SIS_6326_TOP_RESERVE : SIS_TOP_RESERVE);
}

int sis_reserve_console(struct sis_device *sdev)
{
	int ret;

	ret = sis_reserve_console_sizes(sdev);
	if (ret)
		drm_err(&sdev->drm, "failed to reserve console memory: %d\n",
			ret);
	sdev->reserve_owner = NULL;
	return ret;
}

/*
 * Replaces the reservation.  The ranges may overlap the old ones, which
 * are released first; on failure the old or the console reservation is
 * restored, without any submissions are refused.
 */
static int sis_reserve_replace(struct sis_device *sdev, u64 size, u64 top)
{
	u64 old_size = sdev->reserve_size, old_top = sdev->reserve_top;
	int ret;

	sis_reserve_release(sdev);
	ret = size ? sis_reserve(sdev, size, top) :
		     sis_reserve_console_sizes(sdev);
	if (!ret)
		return 0;

	if (sis_reserve(sdev, old_size, old_top) &&
	    sis_reserve_console_sizes(sdev)) {
		drm_err(&sdev->drm, "display memory unprotected, submissions refused\n");
		sdev->reserve_lost = true;
	}
	return ret;
}

int sis_fb_reserve_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct sis_device *sdev = to_sis_device(dev);
	struct drm_sis_fb_reserve *args = data;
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
	ret = sis_reserve_replace(sdev, args->size, args->top);
	if (ret || !args->size)
		goto out;

	ret = drm_gem_handle_create(file_priv, &sdev->reserve_bo->tbo.base,
				    &handle);
	if (ret) {
		sis_reserve_replace(sdev, 0, 0);
		goto out;
	}

	sdev->reserve_owner = file_priv;
	args->handle = handle;
out:
	mutex_unlock(&sdev->submit_lock);
	return ret;
}

void sis_reserve_file_close(struct sis_device *sdev, struct drm_file *file_priv)
{
	mutex_lock(&sdev->submit_lock);
	if (sdev->reserve_owner == file_priv)
		sis_reserve_replace(sdev, 0, 0);
	mutex_unlock(&sdev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int sis_gem_create_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct sis_device *sdev = to_sis_device(dev);
	struct drm_sis_gem_create *args = data;
	struct sis_bo *bo;
	int ret;

	if (args->flags & ~SIS_GEM_DOMAIN_SYSTEM)
		return -EINVAL;

	ret = sis_bo_create(sdev, args->size, args->flags, &bo);
	if (ret)
		return ret;

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int sis_gem_mmap_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv)
{
	struct drm_sis_gem_mmap *args = data;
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

int sis_gem_wait_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv)
{
	struct drm_sis_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(SIS_GEM_WAIT_NOWAIT | SIS_GEM_WAIT_READ))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with GPU writes */
	usage = (args->flags & SIS_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
						    DMA_RESV_USAGE_READ;

	if (args->flags & SIS_GEM_WAIT_NOWAIT) {
		sis_fence_process(to_sis_device(dev));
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

	drm_gem_object_put(gem);
	return ret;
}
