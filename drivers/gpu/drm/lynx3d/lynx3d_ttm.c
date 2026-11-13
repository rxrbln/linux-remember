// SPDX-License-Identifier: GPL-2.0
/*
 * Video memory management of the Lynx3D render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "lynx3d_drv.h"

/* ================================================================
 * TTM device
 */

static struct ttm_tt *lynx3d_ttm_tt_create(struct ttm_buffer_object *bo,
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

static void lynx3d_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
	ttm_tt_fini(tt);
	kfree(tt);
}

static void lynx3d_evict_flags(struct ttm_buffer_object *bo,
			       struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

static int lynx3d_bo_move(struct ttm_buffer_object *bo, bool evict,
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

static int lynx3d_io_mem_reserve(struct ttm_device *bdev,
				 struct ttm_resource *mem)
{
	struct lynx3d_device *ldev = bdev_to_lynx3d(bdev);

	switch (mem->mem_type) {
	case TTM_PL_SYSTEM:
		break;
	case TTM_PL_VRAM:
		mem->bus.offset = (mem->start << PAGE_SHIFT) + ldev->fb_base;
		mem->bus.is_iomem = true;
		mem->bus.caching = ttm_write_combined;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct ttm_device_funcs lynx3d_ttm_funcs = {
	.ttm_tt_create = lynx3d_ttm_tt_create,
	.ttm_tt_destroy = lynx3d_ttm_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = lynx3d_evict_flags,
	.move = lynx3d_bo_move,
	.io_mem_reserve = lynx3d_io_mem_reserve,
};

int lynx3d_ttm_init(struct lynx3d_device *ldev)
{
	struct drm_device *dev = &ldev->drm;
	int ret;

	ret = ttm_device_init(&ldev->bdev, &lynx3d_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager, 0);
	if (ret)
		return ret;

	ret = ttm_range_man_init(&ldev->bdev, TTM_PL_VRAM, false,
				 ldev->vram_size >> PAGE_SHIFT);
	if (ret)
		ttm_device_fini(&ldev->bdev);
	return ret;
}

void lynx3d_ttm_fini(struct lynx3d_device *ldev)
{
	ttm_range_man_fini(&ldev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&ldev->bdev);
}

/* ================================================================
 * Buffer objects
 */

static void lynx3d_gem_free(struct drm_gem_object *gem)
{
	ttm_bo_fini(&to_lynx3d_bo(gem)->tbo);
}

static const struct drm_gem_object_funcs lynx3d_gem_funcs = {
	.free = lynx3d_gem_free,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
};

static void lynx3d_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct lynx3d_bo *bo = ttm_to_lynx3d_bo(tbo);

	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

/*
 * On the Lynx3D no buffer straddles the internal / external memory split
 * at FB + 0x280000 (vendor heaps; README: ROP3 copies across it produce
 * garbage): VRAM placement in the range below, then the one above
 */
void lynx3d_bo_placement(struct lynx3d_bo *bo, u32 domain)
{
	struct lynx3d_device *ldev = bdev_to_lynx3d(bo->tbo.bdev);
	u32 split = ldev->chip->mem_split;

	memset(bo->place, 0, sizeof(bo->place));
	bo->placement.num_placement = 1;
	bo->placement.placement = bo->place;
	if (domain != LYNX3D_GEM_DOMAIN_VRAM) {
		bo->place[0].mem_type = TTM_PL_SYSTEM;
		return;
	}
	bo->place[0].mem_type = TTM_PL_VRAM;
	if (!split || split >= ldev->vram_size)
		return;
	bo->place[0].lpfn = split >> PAGE_SHIFT;
	bo->place[1].mem_type = TTM_PL_VRAM;
	bo->place[1].fpfn = split >> PAGE_SHIFT;
	bo->placement.num_placement = 2;
}

int lynx3d_bo_create(struct lynx3d_device *ldev, u64 size, u32 domain,
		     struct lynx3d_bo **pbo)
{
	struct drm_gem_object *gem;
	struct lynx3d_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size || size > ldev->vram_size)
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &lynx3d_gem_funcs;
	ret = drm_gem_object_init(&ldev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* Created in system memory, moved into VRAM on first GPU use */
	bo->domain = domain;
	bo->tbo.bdev = &ldev->bdev;
	lynx3d_bo_placement(bo, LYNX3D_GEM_DOMAIN_SYSTEM);

	/* On failure lynx3d_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&ldev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, true, NULL, NULL,
				   lynx3d_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

/* Pinned at a fixed place in video memory: display areas */
int lynx3d_bo_create_pinned(struct lynx3d_device *ldev, u64 start, u64 size,
			    struct lynx3d_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct lynx3d_bo *bo;
	int ret;

	ret = lynx3d_bo_create(ldev, size, LYNX3D_GEM_DOMAIN_VRAM, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	lynx3d_bo_placement(bo, LYNX3D_GEM_DOMAIN_VRAM);
	bo->placement.num_placement = 1;
	bo->place[0].fpfn = start >> PAGE_SHIFT;
	bo->place[0].lpfn = (start + bo->tbo.base.size) >> PAGE_SHIFT;
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	lynx3d_bo_placement(bo, LYNX3D_GEM_DOMAIN_VRAM);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

void lynx3d_bo_put(struct lynx3d_bo *bo)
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

/* Pins size bytes at the start and top bytes at the end, at least the
 * 2 KB cursor / pop-up icon area (vendor README)
 */
#define LYNX3D_TOP_MIN	2048

static int lynx3d_reserve(struct lynx3d_device *ldev, u64 size, u64 top)
{
	int ret;

	size = PAGE_ALIGN(size);
	top = PAGE_ALIGN(max_t(u64, top, LYNX3D_TOP_MIN));
	if (!size || size + top > ldev->vram_size)
		return -EINVAL;

	ret = lynx3d_bo_create_pinned(ldev, 0, size, &ldev->reserve_bo);
	if (ret)
		return ret;

	if (top) {
		ret = lynx3d_bo_create_pinned(ldev, ldev->vram_size - top, top,
					      &ldev->reserve_top_bo);
		if (ret) {
			lynx3d_bo_put(ldev->reserve_bo);
			ldev->reserve_bo = NULL;
			return ret;
		}
	}
	ldev->reserve_size = size;
	ldev->reserve_top = top;
	ldev->reserve_lost = false;
	return 0;
}

/* Called with submit_lock held or before registration */
void lynx3d_reserve_release(struct lynx3d_device *ldev)
{
	if (ldev->reserve_bo)
		lynx3d_bo_put(ldev->reserve_bo);
	if (ldev->reserve_top_bo)
		lynx3d_bo_put(ldev->reserve_top_bo);
	ldev->reserve_bo = NULL;
	ldev->reserve_top_bo = NULL;
	ldev->reserve_owner = NULL;
}

/*
 * The console mode is not decoded: half of video memory stays reserved,
 * and the X driver's cursor / FIFO area at the end (console_top), until
 * the display driver replaces the reservation
 */
static int lynx3d_reserve_console_sizes(struct lynx3d_device *ldev)
{
	return lynx3d_reserve(ldev, ldev->vram_size / LYNX3D_CONSOLE_RESERVE_DIV,
			      ldev->console_top);
}

int lynx3d_reserve_console(struct lynx3d_device *ldev, u64 top)
{
	int ret;

	ldev->console_top = PAGE_ALIGN(top);
	ret = lynx3d_reserve_console_sizes(ldev);
	if (ret)
		drm_err(&ldev->drm, "failed to reserve console memory: %d\n", ret);
	ldev->reserve_owner = NULL;
	return ret;
}

/* Video memory not pinned for the display */
u64 lynx3d_vram_avail(struct lynx3d_device *ldev)
{
	u64 avail = ldev->vram_size;

	mutex_lock(&ldev->submit_lock);
	if (ldev->reserve_bo)
		avail -= ldev->reserve_bo->tbo.base.size;
	if (ldev->reserve_top_bo)
		avail -= ldev->reserve_top_bo->tbo.base.size;
	mutex_unlock(&ldev->submit_lock);
	return avail;
}

/*
 * Replaces the reservation.  The ranges may overlap the old ones, which
 * are released first; on failure the old or the console reservation is
 * restored, without any submissions are refused.
 */
static int lynx3d_reserve_replace(struct lynx3d_device *ldev, u64 size, u64 top)
{
	u64 old_size = ldev->reserve_size, old_top = ldev->reserve_top;
	int ret;

	lynx3d_reserve_release(ldev);
	ret = size ? lynx3d_reserve(ldev, size, top) :
		     lynx3d_reserve_console_sizes(ldev);
	if (!ret)
		return 0;

	if (lynx3d_reserve(ldev, old_size, old_top) &&
	    lynx3d_reserve_console_sizes(ldev)) {
		drm_err(&ldev->drm, "display memory unprotected, submissions refused\n");
		ldev->reserve_lost = true;
	}
	return ret;
}

int lynx3d_fb_reserve_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv)
{
	struct lynx3d_device *ldev = to_lynx3d_device(dev);
	struct drm_lynx3d_fb_reserve *args = data;
	u32 handle;
	int ret;

	if (args->pad || args->size > ldev->vram_size ||
	    args->top > ldev->vram_size ||
	    PAGE_ALIGN(args->size) + PAGE_ALIGN(args->top) > ldev->vram_size ||
	    (args->top && !args->size))
		return -EINVAL;

	mutex_lock(&ldev->submit_lock);

	if (ldev->reserve_owner && ldev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	args->handle = 0;
	ret = lynx3d_reserve_replace(ldev, args->size, args->top);
	if (ret || !args->size)
		goto out;

	ret = drm_gem_handle_create(file_priv, &ldev->reserve_bo->tbo.base,
				    &handle);
	if (ret) {
		lynx3d_reserve_replace(ldev, 0, 0);
		goto out;
	}

	ldev->reserve_owner = file_priv;
	args->handle = handle;
out:
	mutex_unlock(&ldev->submit_lock);
	return ret;
}

void lynx3d_reserve_file_close(struct lynx3d_device *ldev,
			       struct drm_file *file_priv)
{
	mutex_lock(&ldev->submit_lock);
	if (ldev->reserve_owner == file_priv)
		lynx3d_reserve_replace(ldev, 0, 0);
	mutex_unlock(&ldev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int lynx3d_gem_create_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv)
{
	struct lynx3d_device *ldev = to_lynx3d_device(dev);
	struct drm_lynx3d_gem_create *args = data;
	struct lynx3d_bo *bo;
	int ret;

	if (args->flags & ~LYNX3D_GEM_DOMAIN_SYSTEM)
		return -EINVAL;

	ret = lynx3d_bo_create(ldev, args->size, args->flags, &bo);
	if (ret)
		return ret;

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int lynx3d_gem_mmap_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct drm_lynx3d_gem_mmap *args = data;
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

int lynx3d_gem_wait_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct drm_lynx3d_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(LYNX3D_GEM_WAIT_NOWAIT | LYNX3D_GEM_WAIT_READ))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with GPU writes */
	usage = (args->flags & LYNX3D_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
						       DMA_RESV_USAGE_READ;

	/* Finished work returns without a sleep for the next poll */
	lynx3d_fence_process(to_lynx3d_device(dev));
	if (args->flags & LYNX3D_GEM_WAIT_NOWAIT) {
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
	if (!ret && !(args->flags & LYNX3D_GEM_WAIT_READ))
		ret = lynx3d_flip_wait_write(to_lynx3d_device(dev), to_lynx3d_bo(gem),
					     args->flags & LYNX3D_GEM_WAIT_NOWAIT);

	drm_gem_object_put(gem);
	return ret;
}

/* ================================================================
 * GEM_PIN: VRAM bos for the display driver's video window
 */

struct lynx3d_pin {
	struct list_head node;
	struct drm_file *file;
	struct lynx3d_bo *bo;		/* reference */
};

static void lynx3d_pin_drop(struct lynx3d_pin *pin)
{
	lynx3d_bo_put(pin->bo);
	list_del(&pin->node);
	kfree(pin);
}

int lynx3d_gem_pin_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct lynx3d_device *ldev = to_lynx3d_device(dev);
	struct drm_lynx3d_gem_pin *args = data;
	struct drm_gem_object *gem;
	struct lynx3d_pin *pin;
	struct lynx3d_bo *bo;
	int ret = 0;

	if (args->flags & ~LYNX3D_GEM_PIN_UNPIN)
		return -EINVAL;
	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;
	bo = to_lynx3d_bo(gem);

	mutex_lock(&ldev->submit_lock);
	if (args->flags & LYNX3D_GEM_PIN_UNPIN) {
		ret = -EINVAL;
		list_for_each_entry(pin, &ldev->pins, node)
			if (pin->file == file_priv && pin->bo == bo) {
				lynx3d_pin_drop(pin);
				ret = 0;
				break;
			}
		goto out;
	}
	if (bo->domain != LYNX3D_GEM_DOMAIN_VRAM) {
		ret = -EINVAL;
		goto out;
	}
	pin = kzalloc_obj(*pin);
	if (!pin) {
		ret = -ENOMEM;
		goto out;
	}
	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret) {
		kfree(pin);
		goto out;
	}
	lynx3d_bo_placement(bo, LYNX3D_GEM_DOMAIN_VRAM);
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret) {
		ttm_bo_pin(&bo->tbo);
		args->offset = lynx3d_bo_vram_offset(bo);
	}
	ttm_bo_unreserve(&bo->tbo);
	if (ret) {
		kfree(pin);
		goto out;
	}
	drm_gem_object_get(gem);
	pin->bo = bo;
	pin->file = file_priv;
	list_add(&pin->node, &ldev->pins);
out:
	mutex_unlock(&ldev->submit_lock);
	drm_gem_object_put(gem);
	return ret;
}

void lynx3d_pin_file_close(struct lynx3d_device *ldev, struct drm_file *file_priv)
{
	struct lynx3d_pin *pin, *tmp;

	mutex_lock(&ldev->submit_lock);
	list_for_each_entry_safe(pin, tmp, &ldev->pins, node)
		if (pin->file == file_priv)
			lynx3d_pin_drop(pin);
	mutex_unlock(&ldev->submit_lock);
}
