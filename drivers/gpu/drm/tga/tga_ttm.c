// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Video memory management of the DEC TGA / TGA2 render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Follows the trident driver.
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_auth.h>
#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "tga_drv.h"

/* ================================================================
 * TTM device
 */

static struct ttm_tt *tga_ttm_tt_create(struct ttm_buffer_object *bo,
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

static void tga_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
	ttm_tt_fini(tt);
	kfree(tt);
}

static void tga_evict_flags(struct ttm_buffer_object *bo,
			    struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

/* The VRAM list follows the placement; called with the bo reserved */
static void tga_bo_track(struct ttm_buffer_object *tbo, bool vram)
{
	struct tga_device *tdev = bdev_to_tga(tbo->bdev);
	struct tga_bo *bo = ttm_to_tga_bo(tbo);

	mutex_lock(&tdev->vram_lock);
	if (vram && list_empty(&bo->vram_node))
		list_add_tail(&bo->vram_node, &tdev->vram_bos);
	else if (!vram && !list_empty(&bo->vram_node))
		list_del_init(&bo->vram_node);
	mutex_unlock(&tdev->vram_lock);
}

static int tga_bo_move(struct ttm_buffer_object *bo, bool evict,
		       struct ttm_operation_ctx *ctx,
		       struct ttm_resource *new_mem, struct ttm_place *hop)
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
		ret = tga_cpu_access_wait(bdev_to_tga(bo->bdev),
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
	ret = ttm_bo_move_memcpy(bo, ctx, new_mem);
	if (!ret)
		tga_bo_track(bo, new_mem->mem_type == TTM_PL_VRAM);
	return ret;
}

static int tga_io_mem_reserve(struct ttm_device *bdev, struct ttm_resource *mem)
{
	struct tga_device *tdev = bdev_to_tga(bdev);

	switch (mem->mem_type) {
	case TTM_PL_SYSTEM:
		break;
	case TTM_PL_VRAM:
		mem->bus.offset = (mem->start << PAGE_SHIFT) + tdev->vram_base;
		mem->bus.is_iomem = true;
		mem->bus.caching = ttm_write_combined;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct ttm_device_funcs tga_ttm_funcs = {
	.ttm_tt_create = tga_ttm_tt_create,
	.ttm_tt_destroy = tga_ttm_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = tga_evict_flags,
	.move = tga_bo_move,
	.io_mem_reserve = tga_io_mem_reserve,
};

int tga_ttm_init(struct tga_device *tdev)
{
	struct drm_device *dev = &tdev->drm;
	int ret;

	ret = ttm_device_init(&tdev->bdev, &tga_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager, 0);
	if (ret)
		return ret;

	ret = ttm_range_man_init(&tdev->bdev, TTM_PL_VRAM, false,
				 tdev->vram_size >> PAGE_SHIFT);
	if (ret)
		ttm_device_fini(&tdev->bdev);
	return ret;
}

void tga_ttm_fini(struct tga_device *tdev)
{
	ttm_range_man_fini(&tdev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&tdev->bdev);
}

/* ================================================================
 * Buffer objects
 */

static void tga_gem_free(struct drm_gem_object *gem)
{
	ttm_bo_fini(&to_tga_bo(gem)->tbo);
}

/* A DMA in progress zapped the VRAM mappings: faults wait for its end, as
 * stores into video memory in DMA mode would be taken as DMA commands */
static vm_fault_t tga_bo_vm_fault(struct vm_fault *vmf)
{
	struct ttm_buffer_object *tbo = vmf->vma->vm_private_data;
	struct tga_device *tdev = bdev_to_tga(tbo->bdev);
	vm_fault_t ret;

	down_read(&tdev->dma_sem);
	ret = ttm_bo_vm_fault(vmf);
	up_read(&tdev->dma_sem);
	return ret;
}

static const struct vm_operations_struct tga_bo_vm_ops = {
	.fault = tga_bo_vm_fault,
	.open = ttm_bo_vm_open,
	.close = ttm_bo_vm_close,
	.access = ttm_bo_vm_access,
};

static int tga_gem_mmap(struct drm_gem_object *gem, struct vm_area_struct *vma)
{
	int ret = drm_gem_ttm_mmap(gem, vma);

	if (!ret)
		vma->vm_ops = &tga_bo_vm_ops;
	return ret;
}

static const struct drm_gem_object_funcs tga_gem_funcs = {
	.free = tga_gem_free,
	.mmap = tga_gem_mmap,
	.print_info = drm_gem_ttm_print_info,
};

static void tga_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct tga_bo *bo = ttm_to_tga_bo(tbo);
	struct tga_device *tdev = bdev_to_tga(tbo->bdev);

	tga_flip_forget(tdev, bo);
	mutex_lock(&tdev->vram_lock);
	list_del(&bo->vram_node);
	mutex_unlock(&tdev->vram_lock);
	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

void tga_bo_placement(struct tga_bo *bo, u32 domain)
{
	memset(&bo->place, 0, sizeof(bo->place));
	bo->place.mem_type = domain == TGA_GEM_DOMAIN_VRAM ?
		TTM_PL_VRAM : TTM_PL_SYSTEM;
	bo->placement.num_placement = 1;
	bo->placement.placement = &bo->place;
}

int tga_bo_create(struct tga_device *tdev, u64 size, u32 domain,
		  struct tga_bo **pbo)
{
	struct drm_gem_object *gem;
	struct tga_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size || (domain == TGA_GEM_DOMAIN_VRAM && size > tdev->vram_size))
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	INIT_LIST_HEAD(&bo->vram_node);
	gem = &bo->tbo.base;
	gem->funcs = &tga_gem_funcs;
	ret = drm_gem_object_init(&tdev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* Created in system memory, moved into VRAM on first GPU use */
	bo->domain = domain;
	bo->tbo.bdev = &tdev->bdev;
	tga_bo_placement(bo, TGA_GEM_DOMAIN_SYSTEM);

	/* On failure tga_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&tdev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, true, NULL, NULL,
				   tga_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

/*
 * Pinned in VRAM: at the start of video memory (the reservation) or, for
 * scanout buffers, anywhere at a 16 KiB display base boundary (the larger
 * video base unit, 4096 pixels at 32 bpp)
 */
#define TGA_SCANOUT_ALIGN		SZ_16K

static int tga_bo_pin_vram(struct tga_device *tdev, u64 size, bool at_start,
			   struct tga_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct tga_bo *bo;
	int ret;

	ret = tga_bo_create(tdev, size, TGA_GEM_DOMAIN_VRAM, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	tga_bo_placement(bo, TGA_GEM_DOMAIN_VRAM);
	if (at_start) {
		bo->place.fpfn = 0;
		bo->place.lpfn = bo->tbo.base.size >> PAGE_SHIFT;
	} else {
		bo->tbo.page_alignment = max_t(u32, 1, TGA_SCANOUT_ALIGN >> PAGE_SHIFT);
		bo->scanout = true;
	}
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	tga_bo_placement(bo, TGA_GEM_DOMAIN_VRAM);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

void tga_bo_put(struct tga_bo *bo)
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
 * The console (SRM, tgafb) scans out from the start of video memory with
 * the chip cursor image in the first 4 / 16 KiB (tga2.sys 0x110f0).  Its
 * extent comes from the active size in HORIZ / VERT (tgafb.h layout);
 * half of the memory when they read as unprogrammed.
 */
int tga_reserve_console(struct tga_device *tdev)
{
	u32 h = tga_read(tdev, TGA_HORIZ), v = tga_read(tdev, TGA_VERT);
	u64 w = ((h & TGA_HORIZ_ACT_LSB) | ((h & TGA_HORIZ_ACT_MSB) >> 19)) * 4;
	u64 size = SZ_16K + w * (v & TGA_VERT_ACTIVE) * tdev->display_cpp;
	int ret;

	if (size == SZ_16K || size > tdev->vram_size)
		size = tdev->vram_size / 2;

	ret = tga_bo_pin_vram(tdev, PAGE_ALIGN(size), true, &tdev->reserve_bo);
	if (ret) {
		drm_err(&tdev->drm, "failed to reserve console memory: %d\n", ret);
		return ret;
	}
	tdev->reserve_owner = NULL;
	return 0;
}

/* Called with submit_lock held */
static void tga_reserve_release(struct tga_device *tdev)
{
	if (!tdev->reserve_bo)
		return;
	tga_bo_put(tdev->reserve_bo);
	tdev->reserve_bo = NULL;
	tdev->reserve_owner = NULL;
}

int tga_fb_reserve_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct tga_device *tdev = to_tga(dev);
	struct drm_tga_fb_reserve *args = data;
	struct tga_bo *bo;
	u32 handle;
	int ret;

	if (args->pad || args->size > tdev->vram_size)
		return -EINVAL;

	mutex_lock(&tdev->submit_lock);

	if (tdev->reserve_owner && tdev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	tga_reserve_release(tdev);

	if (!args->size) {
		ret = tga_reserve_console(tdev);
		args->handle = 0;
		goto out;
	}

	ret = tga_bo_pin_vram(tdev, args->size, true, &bo);
	if (ret) {
		tga_reserve_console(tdev);
		goto out;
	}

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &handle);
	if (ret) {
		tga_bo_put(bo);
		tga_reserve_console(tdev);
		goto out;
	}

	tdev->reserve_bo = bo;
	tdev->reserve_owner = file_priv;
	args->handle = handle;
out:
	mutex_unlock(&tdev->submit_lock);
	return ret;
}

void tga_reserve_file_close(struct tga_device *tdev, struct drm_file *file_priv)
{
	mutex_lock(&tdev->submit_lock);
	if (tdev->reserve_owner == file_priv) {
		tga_reserve_release(tdev);
		tga_reserve_console(tdev);
	}
	mutex_unlock(&tdev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int tga_gem_create_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct tga_device *tdev = to_tga(dev);
	struct drm_tga_gem_create *args = data;
	struct tga_bo *bo;
	int ret;

	if (args->flags & ~(TGA_GEM_DOMAIN_SYSTEM | TGA_GEM_SCANOUT) ||
	    args->flags == (TGA_GEM_DOMAIN_SYSTEM | TGA_GEM_SCANOUT))
		return -EINVAL;
	if (args->flags & TGA_GEM_SCANOUT) {
		if (!drm_is_current_master(file_priv))
			return -EACCES;
		mutex_lock(&tdev->submit_lock);
		ret = tga_bo_pin_vram(tdev, args->size, false, &bo);
		mutex_unlock(&tdev->submit_lock);
	} else {
		ret = tga_bo_create(tdev, args->size, args->flags, &bo);
	}
	if (ret)
		return ret;

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int tga_gem_mmap_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv)
{
	struct drm_tga_gem_mmap *args = data;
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
 * the vendor waits for command status 0 before frame buffer reads
 */
int tga_gem_wait_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv)
{
	struct drm_tga_gem_wait *args = data;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~TGA_GEM_WAIT_NOWAIT)
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	if (args->flags & TGA_GEM_WAIT_NOWAIT) {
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
			ret = tga_cpu_access_wait(to_tga(dev), true);
	}

	drm_gem_object_put(gem);
	return ret;
}
