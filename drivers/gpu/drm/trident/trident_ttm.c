// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Video memory management of the Trident 3DImage render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Follows the s3virge driver.
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "trident_drv.h"

/* ================================================================
 * TTM device
 */

static struct ttm_tt *trident_ttm_tt_create(struct ttm_buffer_object *bo,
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

static void trident_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
	ttm_tt_fini(tt);
	kfree(tt);
}

static void trident_evict_flags(struct ttm_buffer_object *bo,
				struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

static int trident_bo_move(struct ttm_buffer_object *bo, bool evict,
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

	ret = ttm_bo_wait_ctx(bo, ctx);
	if (ret)
		return ret;

	/* the copies below go through the aperture, with the engine idle */
	if (old_mem->mem_type == TTM_PL_VRAM || new_mem->mem_type == TTM_PL_VRAM) {
		ret = trident_check_mmio(bdev_to_trident(bo->bdev));
		if (!ret)
			ret = trident_fence_wait_idle(bdev_to_trident(bo->bdev),
						      ctx->interruptible);
		if (ret)
			return ret;
	}

	/* Never populated: system to system is free, into VRAM the copy
	 * clears the range, so no previous owner's pixels show through
	 */
	if (old_mem->mem_type == TTM_PL_SYSTEM && !bo->ttm &&
	    new_mem->mem_type == TTM_PL_SYSTEM) {
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}
	return ttm_bo_move_memcpy(bo, ctx, new_mem);
}

static int trident_io_mem_reserve(struct ttm_device *bdev,
				  struct ttm_resource *mem)
{
	struct trident_device *tdev = bdev_to_trident(bdev);

	switch (mem->mem_type) {
	case TTM_PL_SYSTEM:
		break;
	case TTM_PL_VRAM:
		mem->bus.offset = (mem->start << PAGE_SHIFT) + tdev->fb_base;
		mem->bus.is_iomem = true;
		mem->bus.caching = ttm_write_combined;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct ttm_device_funcs trident_ttm_funcs = {
	.ttm_tt_create = trident_ttm_tt_create,
	.ttm_tt_destroy = trident_ttm_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = trident_evict_flags,
	.move = trident_bo_move,
	.io_mem_reserve = trident_io_mem_reserve,
};

int trident_ttm_init(struct trident_device *tdev)
{
	struct drm_device *dev = &tdev->drm;
	int ret;

	ret = ttm_device_init(&tdev->bdev, &trident_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager, 0);
	if (ret)
		return ret;

	ret = ttm_range_man_init(&tdev->bdev, TTM_PL_VRAM, false,
				 tdev->managed_size >> PAGE_SHIFT);
	if (ret)
		ttm_device_fini(&tdev->bdev);
	return ret;
}

void trident_ttm_fini(struct trident_device *tdev)
{
	ttm_range_man_fini(&tdev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&tdev->bdev);
}

/* ================================================================
 * Buffer objects
 */

static void trident_gem_free(struct drm_gem_object *gem)
{
	ttm_bo_fini(&to_trident_bo(gem)->tbo);
}

/* CPU mappings of VRAM need the aperture, see trident_check_mmio() */
static vm_fault_t trident_bo_vm_fault(struct vm_fault *vmf)
{
	struct ttm_buffer_object *tbo = vmf->vma->vm_private_data;

	if (tbo->resource && tbo->resource->mem_type == TTM_PL_VRAM &&
	    trident_check_mmio(bdev_to_trident(tbo->bdev)))
		return VM_FAULT_SIGBUS;
	return ttm_bo_vm_fault(vmf);
}

static const struct vm_operations_struct trident_bo_vm_ops = {
	.fault = trident_bo_vm_fault,
	.open = ttm_bo_vm_open,
	.close = ttm_bo_vm_close,
	.access = ttm_bo_vm_access,
};

static int trident_gem_mmap(struct drm_gem_object *gem,
			    struct vm_area_struct *vma)
{
	int ret = drm_gem_ttm_mmap(gem, vma);

	if (!ret)
		vma->vm_ops = &trident_bo_vm_ops;
	return ret;
}

static const struct drm_gem_object_funcs trident_gem_funcs = {
	.free = trident_gem_free,
	.mmap = trident_gem_mmap,
	.print_info = drm_gem_ttm_print_info,
};

static void trident_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct trident_bo *bo = ttm_to_trident_bo(tbo);
	struct trident_device *tdev = bdev_to_trident(tbo->bdev);

	/* the flip bookkeeping compares pointers: no stale match */
	cmpxchg(&tdev->scanout_bo, bo, NULL);
	cmpxchg(&tdev->flip_prev_bo, bo, NULL);
	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

void trident_bo_placement(struct trident_bo *bo, u32 domain)
{
	memset(&bo->place, 0, sizeof(bo->place));
	bo->place.mem_type = domain == TRIDENT_GEM_DOMAIN_VRAM ?
		TTM_PL_VRAM : TTM_PL_SYSTEM;
	bo->placement.num_placement = 1;
	bo->placement.placement = &bo->place;
}

int trident_bo_create(struct trident_device *tdev, u64 size, u32 domain,
		      struct trident_bo **pbo)
{
	struct drm_gem_object *gem;
	struct trident_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size || size > tdev->managed_size)
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &trident_gem_funcs;
	ret = drm_gem_object_init(&tdev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* Created in system memory, moved into VRAM on first GPU use */
	bo->domain = domain;
	bo->tbo.bdev = &tdev->bdev;
	trident_bo_placement(bo, TRIDENT_GEM_DOMAIN_SYSTEM);

	/* On failure trident_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&tdev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, true, NULL, NULL,
				   trident_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

/* Pinned at the start of video memory (scanout, console) */
static int trident_bo_create_pinned(struct trident_device *tdev, u64 size,
				    struct trident_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct trident_bo *bo;
	int ret;

	ret = trident_bo_create(tdev, size, TRIDENT_GEM_DOMAIN_VRAM, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	trident_bo_placement(bo, TRIDENT_GEM_DOMAIN_VRAM);
	bo->place.fpfn = 0;
	bo->place.lpfn = bo->tbo.base.size >> PAGE_SHIFT;
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	trident_bo_placement(bo, TRIDENT_GEM_DOMAIN_VRAM);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

void trident_bo_put(struct trident_bo *bo)
{
	if (bo->tbo.pin_count) {
		ttm_bo_reserve(&bo->tbo, false, false, NULL);
		ttm_bo_unpin(&bo->tbo);
		ttm_bo_unreserve(&bo->tbo);
	}
	drm_gem_object_put(&bo->tbo.base);
}

/* ================================================================
 * Reserved scanout / console area
 */

/*
 * The console (VGA text, vesafb, tridentfb) scans out from the start of
 * video memory.  Its extent is not decoded from the Trident CRTC extension
 * registers, so half of the managed memory stays reserved until the display
 * driver states its own size.
 */
int trident_reserve_console(struct trident_device *tdev)
{
	u64 size = PAGE_ALIGN(tdev->managed_size / 2);
	int ret;

	ret = trident_bo_create_pinned(tdev, size, &tdev->reserve_bo);
	if (ret) {
		drm_err(&tdev->drm, "failed to reserve console memory: %d\n",
			ret);
		return ret;
	}
	tdev->reserve_owner = NULL;
	return 0;
}

/* Called with submit_lock held */
static void trident_reserve_release(struct trident_device *tdev)
{
	if (!tdev->reserve_bo)
		return;
	trident_bo_put(tdev->reserve_bo);
	tdev->reserve_bo = NULL;
	tdev->reserve_owner = NULL;
	WRITE_ONCE(tdev->display_cpp, 0);
}

int trident_fb_reserve_ioctl(struct drm_device *dev, void *data,
			     struct drm_file *file_priv)
{
	struct trident_device *tdev = to_trident(dev);
	struct drm_trident_fb_reserve *args = data;
	struct trident_bo *bo;
	u32 handle;
	int ret;

	if (args->size > tdev->managed_size ||
	    (args->cpp && args->cpp != 2 && args->cpp != 4))
		return -EINVAL;

	mutex_lock(&tdev->submit_lock);

	if (tdev->reserve_owner && tdev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	trident_reserve_release(tdev);

	if (!args->size) {
		ret = trident_reserve_console(tdev);
		args->handle = 0;
		goto out;
	}

	ret = trident_bo_create_pinned(tdev, args->size, &bo);
	if (ret) {
		trident_reserve_console(tdev);
		goto out;
	}

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &handle);
	if (ret) {
		trident_bo_put(bo);
		trident_reserve_console(tdev);
		goto out;
	}

	tdev->reserve_bo = bo;
	tdev->reserve_owner = file_priv;
	WRITE_ONCE(tdev->display_cpp, args->cpp);
	args->handle = handle;
out:
	mutex_unlock(&tdev->submit_lock);
	return ret;
}

void trident_reserve_file_close(struct trident_device *tdev,
				struct drm_file *file_priv)
{
	mutex_lock(&tdev->submit_lock);
	if (tdev->reserve_owner == file_priv) {
		trident_reserve_release(tdev);
		trident_reserve_console(tdev);
	}
	mutex_unlock(&tdev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int trident_gem_create_ioctl(struct drm_device *dev, void *data,
			     struct drm_file *file_priv)
{
	struct trident_device *tdev = to_trident(dev);
	struct drm_trident_gem_create *args = data;
	struct trident_bo *bo;
	int ret;

	if (args->flags & ~TRIDENT_GEM_DOMAIN_SYSTEM)
		return -EINVAL;

	ret = trident_bo_create(tdev, args->size, args->flags, &bo);
	if (ret)
		return ret;

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int trident_gem_mmap_ioctl(struct drm_device *dev, void *data,
			   struct drm_file *file_priv)
{
	struct drm_trident_gem_mmap *args = data;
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

/* CPU access follows: the buffer's fences, then the whole engine idle as
 * the vendor HAL waits before touching video memory
 */
int trident_gem_wait_ioctl(struct drm_device *dev, void *data,
			   struct drm_file *file_priv)
{
	struct drm_trident_gem_wait *args = data;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~TRIDENT_GEM_WAIT_NOWAIT)
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	if (args->flags & TRIDENT_GEM_WAIT_NOWAIT) {
		ret = dma_resv_test_signaled(gem->resv, DMA_RESV_USAGE_READ) ?
		      0 : -EBUSY;
	} else {
		timeout = args->timeout_ns > 0 ?
			nsecs_to_jiffies(args->timeout_ns) : MAX_SCHEDULE_TIMEOUT;
		ret = dma_resv_wait_timeout(gem->resv, DMA_RESV_USAGE_READ,
					    true, timeout);
		if (ret == 0)
			ret = -ETIME;
		else if (ret > 0)
			ret = trident_fence_wait_idle(to_trident(dev), true);
	}

	drm_gem_object_put(gem);
	return ret;
}
