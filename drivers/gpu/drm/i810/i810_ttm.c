// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Memory management for the Intel i810/i815 driver.
 *
 * Buffer objects are system memory bound into the GTT (TTM_PL_TT) while a
 * submission uses them.  TTM_PL_VRAM describes the aperture range left to
 * the display driver, only pinned objects for its memory live there.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_allocation.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "i810_drv.h"

/* ================================================================
 * TTM device
 */

static struct ttm_tt *i810_ttm_tt_create(struct ttm_buffer_object *bo,
					 u32 page_flags)
{
	return ttm_agp_tt_create(bo, bdev_to_i810(bo->bdev)->agp_bridge,
				 page_flags);
}

static void i810_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
	ttm_agp_destroy(tt);
}

static void i810_evict_flags(struct ttm_buffer_object *bo,
			     struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

/* The first unbind keeps the agp_memory, only a released one binds anew */
static void i810_agp_tt_release(struct ttm_tt *tt)
{
	while (ttm_agp_is_bound(tt))
		ttm_agp_unbind(tt);
}

/* Only the GTT binding changes, the pages stay */
static int i810_bo_move(struct ttm_buffer_object *bo, bool evict,
			struct ttm_operation_ctx *ctx,
			struct ttm_resource *new_mem,
			struct ttm_place *hop)
{
	struct ttm_resource *old_mem = bo->resource;
	int ret;

	if (!old_mem) {
		if (new_mem->mem_type == TTM_PL_TT) {
			hop->mem_type = TTM_PL_SYSTEM;
			hop->flags = TTM_PL_FLAG_TEMPORARY;
			return -EMULTIHOP;
		}
		/* System objects start empty, display ones describe memory */
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}

	if (old_mem->mem_type == TTM_PL_VRAM || new_mem->mem_type == TTM_PL_VRAM)
		return -EINVAL;

	ret = ttm_bo_wait_ctx(bo, ctx);
	if (ret)
		return ret;

	if (new_mem->mem_type == TTM_PL_TT) {
		ret = ttm_bo_populate(bo, ctx);
		if (ret)
			return ret;
		i810_agp_tt_release(bo->ttm);
		ret = ttm_agp_bind(bo->ttm, new_mem);
		if (ret)
			return ret;
	} else if (old_mem->mem_type == TTM_PL_TT) {
		i810_agp_tt_release(bo->ttm);
	}

	ttm_bo_move_null(bo, new_mem);
	return 0;
}

static int i810_io_mem_reserve(struct ttm_device *bdev, struct ttm_resource *mem)
{
	struct i810_device *idev = bdev_to_i810(bdev);

	switch (mem->mem_type) {
	case TTM_PL_SYSTEM:
	case TTM_PL_TT:		/* CPU access through the pages */
		break;
	case TTM_PL_VRAM:
		mem->bus.offset = (mem->start << PAGE_SHIFT) + idev->aper_base;
		mem->bus.is_iomem = true;
		mem->bus.caching = ttm_write_combined;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct ttm_device_funcs i810_ttm_funcs = {
	.ttm_tt_create = i810_ttm_tt_create,
	.ttm_tt_destroy = i810_ttm_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = i810_evict_flags,
	.move = i810_bo_move,
	.io_mem_reserve = i810_io_mem_reserve,
};

int i810_ttm_init(struct i810_device *idev)
{
	struct drm_device *dev = &idev->drm;
	int ret;

	/* GTT entries hold 32 bit physical addresses */
	ret = ttm_device_init(&idev->bdev, &i810_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager,
			      TTM_ALLOCATION_POOL_USE_DMA32);
	if (ret)
		return ret;

	/* Offsets are aperture page numbers, placements start at the TT range */
	ret = ttm_range_man_init(&idev->bdev, TTM_PL_TT, true, idev->tt_pages);
	if (ret)
		goto err_device;

	ret = ttm_range_man_init(&idev->bdev, TTM_PL_VRAM, false,
				 idev->display_pages);
	if (ret)
		goto err_tt;
	return 0;

err_tt:
	ttm_range_man_fini(&idev->bdev, TTM_PL_TT);
err_device:
	ttm_device_fini(&idev->bdev);
	return ret;
}

void i810_ttm_fini(struct i810_device *idev)
{
	ttm_range_man_fini(&idev->bdev, TTM_PL_VRAM);
	ttm_range_man_fini(&idev->bdev, TTM_PL_TT);
	ttm_device_fini(&idev->bdev);
}

/* ================================================================
 * Buffer objects
 */

static void i810_gem_free(struct drm_gem_object *gem)
{
	ttm_bo_fini(&to_i810_bo(gem)->tbo);
}

static const struct drm_gem_object_funcs i810_gem_funcs = {
	.free = i810_gem_free,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
};

static void i810_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct i810_bo *bo = ttm_to_i810_bo(tbo);

	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

static void i810_bo_placement(struct i810_bo *bo, u32 mem_type, u32 fpfn,
			      u32 lpfn)
{
	memset(&bo->place, 0, sizeof(bo->place));
	bo->place.mem_type = mem_type;
	bo->place.fpfn = fpfn;
	bo->place.lpfn = lpfn;
	bo->placement.num_placement = 1;
	bo->placement.placement = &bo->place;
}

void i810_bo_placement_tt(struct i810_bo *bo)
{
	struct i810_device *idev = bdev_to_i810(bo->tbo.bdev);

	i810_bo_placement(bo, TTM_PL_TT, idev->display_pages, idev->tt_pages);
}

static int i810_bo_create(struct i810_device *idev, u64 size, u32 mem_type,
			  u32 fpfn, struct i810_bo **pbo)
{
	struct drm_gem_object *gem;
	struct i810_bo *bo;
	int ret;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &i810_gem_funcs;
	ret = drm_gem_object_init(&idev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	bo->tbo.bdev = &idev->bdev;
	bo->display = mem_type == TTM_PL_VRAM;
	if (bo->display)
		i810_bo_placement(bo, TTM_PL_VRAM, fpfn,
				  fpfn + (size >> PAGE_SHIFT));
	else
		i810_bo_placement(bo, TTM_PL_SYSTEM, 0, 0);

	/* On failure i810_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&idev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, true, NULL, NULL,
				   i810_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

static void i810_bo_put(struct i810_bo *bo)
{
	if (bo->tbo.pin_count) {
		ttm_bo_reserve(&bo->tbo, false, false, NULL);
		ttm_bo_unpin(&bo->tbo);
		ttm_bo_unreserve(&bo->tbo);
	}
	drm_gem_object_put(&bo->tbo.base);
}

/* ================================================================
 * Display driver memory
 */

/* Called with submit_lock held */
void i810_reserve_release(struct i810_device *idev)
{
	if (!idev->reserve_bo)
		return;
	i810_bo_put(idev->reserve_bo);
	idev->reserve_bo = NULL;
	idev->reserve_owner = NULL;
}

int i810_fb_reserve_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct i810_device *idev = to_i810_device(dev);
	struct drm_i810_fb_reserve *args = data;
	u64 display = (u64)idev->display_pages << PAGE_SHIFT;
	u64 size = PAGE_ALIGN(args->size);
	struct i810_bo *bo;
	u32 handle;
	int ret;

	if (args->pad || (size && (!PAGE_ALIGNED(args->offset) ||
				   args->offset >= display ||
				   size > display - args->offset)))
		return -EINVAL;

	mutex_lock(&idev->submit_lock);

	if (idev->reserve_owner && idev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	i810_reserve_release(idev);
	args->handle = 0;
	if (!size) {
		ret = 0;
		goto out;
	}

	ret = i810_bo_create(idev, size, TTM_PL_VRAM,
			     args->offset >> PAGE_SHIFT, &bo);
	if (ret)
		goto out;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret) {
		drm_gem_object_put(&bo->tbo.base);
		goto out;
	}
	ttm_bo_pin(&bo->tbo);
	ttm_bo_unreserve(&bo->tbo);

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &handle);
	if (ret) {
		i810_bo_put(bo);
		goto out;
	}

	idev->reserve_bo = bo;
	idev->reserve_owner = file_priv;
	args->handle = handle;
out:
	mutex_unlock(&idev->submit_lock);
	return ret;
}

void i810_reserve_file_close(struct i810_device *idev,
			     struct drm_file *file_priv)
{
	mutex_lock(&idev->submit_lock);
	if (idev->reserve_owner == file_priv)
		i810_reserve_release(idev);
	mutex_unlock(&idev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int i810_gem_create_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct i810_device *idev = to_i810_device(dev);
	struct drm_i810_gem_create *args = data;
	u64 size = PAGE_ALIGN(args->size);
	struct i810_bo *bo;
	int ret;

	if (args->flags || !size ||
	    size > (u64)(idev->tt_pages - idev->display_pages) << PAGE_SHIFT)
		return -EINVAL;

	ret = i810_bo_create(idev, size, TTM_PL_SYSTEM, 0, &bo);
	if (ret)
		return ret;

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int i810_gem_mmap_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct drm_i810_gem_mmap *args = data;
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

int i810_gem_wait_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct drm_i810_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(I810_GEM_WAIT_NOWAIT | I810_GEM_WAIT_READ))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with GPU writes */
	usage = (args->flags & I810_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
						     DMA_RESV_USAGE_READ;

	if (args->flags & I810_GEM_WAIT_NOWAIT) {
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
