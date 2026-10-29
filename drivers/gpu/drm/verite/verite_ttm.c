// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Video memory management of the Rendition Verite driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Local memory starts with the microcode reserve, then the scanout area of
 * the display driver; the rest is managed by TTM.  The engine only reads
 * system memory through bus master DMA into its input FIFO, so buffers are
 * copied by the CPU when they move.
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_auth.h>
#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "verite_drv.h"

/* ================================================================
 * TTM device
 */

static struct ttm_tt *verite_ttm_tt_create(struct ttm_buffer_object *bo,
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

static void verite_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
	ttm_tt_fini(tt);
	kfree(tt);
}

static void verite_evict_flags(struct ttm_buffer_object *bo,
			       struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

static int verite_bo_move(struct ttm_buffer_object *bo, bool evict,
			  struct ttm_operation_ctx *ctx,
			  struct ttm_resource *new_mem,
			  struct ttm_place *hop)
{
	struct verite_device *vdev = bdev_to_verite(bo->bdev);
	struct ttm_resource *old_mem = bo->resource;
	ktime_t t0 = ktime_get();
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

	/* Never populated: nothing to copy, but into VRAM the copy clears */
	if (old_mem->mem_type == TTM_PL_SYSTEM && !bo->ttm &&
	    new_mem->mem_type != TTM_PL_VRAM) {
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}

	if (old_mem->mem_type == TTM_PL_VRAM || new_mem->mem_type == TTM_PL_VRAM) {
		/* coherency with the pixel engine: no drawing during the copy */
		mutex_lock(&vdev->access_lock);
		ret = ttm_bo_move_memcpy(bo, ctx, new_mem);
		mutex_unlock(&vdev->access_lock);
	} else {
		ret = ttm_bo_move_memcpy(bo, ctx, new_mem);
	}
	if (!ret) {
		atomic64_inc(&vdev->stats.moves);
		atomic64_add(new_mem->size, &vdev->stats.move_bytes);
		atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)), &vdev->stats.move_ns);
		if (evict)
			atomic64_inc(&vdev->stats.evictions);
	}
	return ret;
}

static int verite_io_mem_reserve(struct ttm_device *bdev, struct ttm_resource *mem)
{
	struct verite_device *vdev = bdev_to_verite(bdev);

	switch (mem->mem_type) {
	case TTM_PL_SYSTEM:
		break;
	case TTM_PL_VRAM:
		mem->bus.offset = (mem->start << PAGE_SHIFT) + vdev->fb_base;
		mem->bus.is_iomem = true;
		mem->bus.caching = ttm_write_combined;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct ttm_device_funcs verite_ttm_funcs = {
	.ttm_tt_create = verite_ttm_tt_create,
	.ttm_tt_destroy = verite_ttm_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = verite_evict_flags,
	.move = verite_bo_move,
	.io_mem_reserve = verite_io_mem_reserve,
};

int verite_ttm_init(struct verite_device *vdev)
{
	struct drm_device *dev = &vdev->drm;
	int ret;

	ret = ttm_device_init(&vdev->bdev, &verite_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager, 0);
	if (ret)
		return ret;

	ret = ttm_range_man_init(&vdev->bdev, TTM_PL_VRAM, false,
				 vdev->vram_size >> PAGE_SHIFT);
	if (ret)
		ttm_device_fini(&vdev->bdev);
	return ret;
}

void verite_ttm_fini(struct verite_device *vdev)
{
	ttm_range_man_fini(&vdev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&vdev->bdev);
}

/* ================================================================
 * Buffer objects
 */

static void verite_gem_free(struct drm_gem_object *gem)
{
	ttm_bo_fini(&to_verite_bo(gem)->tbo);
}

/* Coherency with the engine comes from GEM_WAIT: fences retire at idle */
static vm_fault_t verite_gem_fault(struct vm_fault *vmf)
{
	struct ttm_buffer_object *bo = vmf->vma->vm_private_data;
	vm_fault_t ret;

	ret = ttm_bo_vm_reserve(bo, vmf);
	if (ret)
		return ret;

	ret = ttm_bo_vm_fault_reserved(vmf, vmf->vma->vm_page_prot,
				       TTM_BO_VM_NUM_PREFAULT);
	if (ret == VM_FAULT_RETRY && !(vmf->flags & FAULT_FLAG_RETRY_NOWAIT))
		return ret;

	dma_resv_unlock(bo->base.resv);
	return ret;
}

static const struct vm_operations_struct verite_gem_vm_ops = {
	.fault = verite_gem_fault,
	.open = ttm_bo_vm_open,
	.close = ttm_bo_vm_close,
	.access = ttm_bo_vm_access,
};

static const struct drm_gem_object_funcs verite_gem_funcs = {
	.free = verite_gem_free,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
	.vm_ops = &verite_gem_vm_ops,
};

static void verite_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct verite_bo *bo = ttm_to_verite_bo(tbo);

	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

void verite_bo_placement(struct verite_bo *bo, u32 domain)
{
	memset(&bo->place, 0, sizeof(bo->place));
	bo->place.mem_type = domain == VERITE_GEM_DOMAIN_VRAM ?
		TTM_PL_VRAM : TTM_PL_SYSTEM;
	bo->placement.num_placement = 1;
	bo->placement.placement = &bo->place;
}

int verite_bo_create(struct verite_device *vdev, u64 size, u32 domain,
		     struct verite_bo **pbo)
{
	struct drm_gem_object *gem;
	struct verite_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size || size > vdev->vram_size)
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &verite_gem_funcs;
	ret = drm_gem_object_init(&vdev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* Created in system memory, moved into VRAM on first GPU use */
	bo->domain = domain;
	bo->tbo.bdev = &vdev->bdev;
	verite_bo_placement(bo, VERITE_GEM_DOMAIN_SYSTEM);

	/* On failure verite_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&vdev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, true, NULL, NULL,
				   verite_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

/* Pinned at a fixed local memory address */
int verite_bo_create_pinned(struct verite_device *vdev, u64 size, u64 start,
			    struct verite_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct verite_bo *bo;
	int ret;

	ret = verite_bo_create(vdev, size, VERITE_GEM_DOMAIN_VRAM, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	verite_bo_placement(bo, VERITE_GEM_DOMAIN_VRAM);
	/* Place at or after `start` (past the microcode); no upper bound so a
	 * larger reservation can float past any occupant instead of being
	 * forced into an exact range that may need an unevictable eviction and
	 * hang.  The caller reads the resulting offset back. */
	bo->place.fpfn = start >> PAGE_SHIFT;
	bo->place.lpfn = vdev->vram_size >> PAGE_SHIFT;
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	verite_bo_placement(bo, VERITE_GEM_DOMAIN_VRAM);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

void verite_bo_put(struct verite_bo *bo)
{
	if (!bo)
		return;
	if (bo->tbo.pin_count) {
		ttm_bo_reserve(&bo->tbo, false, false, NULL);
		ttm_bo_unpin(&bo->tbo);
		ttm_bo_unreserve(&bo->tbo);
	}
	drm_gem_object_put(&bo->tbo.base);
}

/* ================================================================
 * Reserved scanout area behind the microcode reserve
 */

int verite_reserve_console(struct verite_device *vdev)
{
	u64 size = min_t(u64, VERITE_MIN_CONSOLE, vdev->vram_size / 2);
	int ret;

	ret = verite_bo_create_pinned(vdev, size, VERITE_UCODE_RESERVE,
				      &vdev->reserve_bo);
	if (ret) {
		drm_err(&vdev->drm, "failed to reserve console memory: %d\n", ret);
		return ret;
	}
	vdev->reserve_owner = NULL;
	return 0;
}

/* Called with submit_lock held */
static void verite_reserve_release(struct verite_device *vdev)
{
	if (!vdev->reserve_bo)
		return;
	verite_bo_put(vdev->reserve_bo);
	vdev->reserve_bo = NULL;
	vdev->reserve_owner = NULL;
}

int verite_fb_reserve_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv)
{
	struct verite_device *vdev = to_verite_device(dev);
	struct drm_verite_fb_reserve *args = data;
	struct verite_bo *bo;
	u32 handle;
	int ret;

	if (args->size > vdev->vram_size - VERITE_UCODE_RESERVE)
		return -EINVAL;

	mutex_lock(&vdev->submit_lock);

	if (vdev->reserve_owner && vdev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	verite_reserve_release(vdev);

	if (!args->size) {
		ret = verite_reserve_console(vdev);
		args->handle = 0;
		args->offset = 0;
		goto out;
	}

	ret = verite_bo_create_pinned(vdev, args->size, VERITE_UCODE_RESERVE, &bo);
	if (ret) {
		verite_reserve_console(vdev);
		goto out;
	}

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &handle);
	if (ret) {
		verite_bo_put(bo);
		verite_reserve_console(vdev);
		goto out;
	}

	vdev->reserve_bo = bo;
	vdev->reserve_owner = file_priv;
	args->handle = handle;
	args->offset = verite_bo_vram_offset(bo);
out:
	mutex_unlock(&vdev->submit_lock);
	return ret;
}

void verite_reserve_file_close(struct verite_device *vdev,
			       struct drm_file *file_priv)
{
	mutex_lock(&vdev->submit_lock);
	if (vdev->reserve_owner == file_priv) {
		verite_reserve_release(vdev);
		verite_reserve_console(vdev);
	}
	mutex_unlock(&vdev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int verite_gem_create_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv)
{
	struct verite_device *vdev = to_verite_device(dev);
	struct drm_verite_gem_create *args = data;
	struct verite_bo *bo;
	int ret;

	if (args->flags & ~VERITE_GEM_DOMAIN_SYSTEM)
		return -EINVAL;

	ret = verite_bo_create(vdev, args->size, args->flags & VERITE_GEM_DOMAIN_SYSTEM,
			       &bo);
	if (ret)
		return ret;

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int verite_gem_mmap_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct drm_verite_gem_mmap *args = data;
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

int verite_gem_wait_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct drm_verite_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(VERITE_GEM_WAIT_NOWAIT | VERITE_GEM_WAIT_READ))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with GPU writes */
	usage = (args->flags & VERITE_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
						       DMA_RESV_USAGE_READ;

	if (args->flags & VERITE_GEM_WAIT_NOWAIT) {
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
