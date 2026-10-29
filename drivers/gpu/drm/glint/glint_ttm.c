// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Memory management of the 3Dlabs GLINT driver.
 *
 * FB buffers live in the frame buffer aperture (TTM_PL_VRAM) and are
 * evicted to system memory by CPU copies.  LB buffers live in the local
 * buffer (TTM_PL_PRIV) of the GLINT MX, which the CPU cannot access, and
 * are never evicted.  The Permedia 2 has one unified video memory, all its
 * buffers are FB buffers.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/lcm.h>
#include <linux/slab.h>

#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "glint_drv.h"

/* ================================================================
 * TTM device
 */

static struct ttm_tt *glint_ttm_tt_create(struct ttm_buffer_object *bo,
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

static void glint_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
	ttm_tt_fini(tt);
	kfree(tt);
}

static void glint_evict_flags(struct ttm_buffer_object *bo,
			      struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

/* LB content cannot be copied out */
static bool glint_eviction_valuable(struct ttm_buffer_object *bo,
				    const struct ttm_place *place)
{
	return bo->resource->mem_type != TTM_PL_PRIV &&
	       ttm_bo_eviction_valuable(bo, place);
}

static int glint_bo_move(struct ttm_buffer_object *bo, bool evict,
			 struct ttm_operation_ctx *ctx,
			 struct ttm_resource *new_mem,
			 struct ttm_place *hop)
{
	struct ttm_resource *old_mem = bo->resource;
	int ret;

	/* LB buffers are placed once, their content is undefined */
	if (new_mem->mem_type == TTM_PL_PRIV) {
		if (old_mem && old_mem->mem_type != TTM_PL_SYSTEM)
			return -EINVAL;
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}
	if (old_mem && old_mem->mem_type == TTM_PL_PRIV)
		return -EINVAL;

	if (!old_mem) {
		if (new_mem->mem_type != TTM_PL_SYSTEM) {
			hop->mem_type = TTM_PL_SYSTEM;
			hop->flags = TTM_PL_FLAG_TEMPORARY;
			return -EMULTIHOP;
		}
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}

	/* The engine cannot copy to system memory, wait and copy by CPU */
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

static int glint_io_mem_reserve(struct ttm_device *bdev, struct ttm_resource *mem)
{
	struct glint_device *gdev = bdev_to_glint(bdev);

	switch (mem->mem_type) {
	case TTM_PL_SYSTEM:
		break;
	case TTM_PL_VRAM:
		mem->bus.offset = (mem->start << PAGE_SHIFT) + gdev->fb_base;
		mem->bus.is_iomem = true;
		/* Permedia 2: write combined bursts locked the machine up
		 * (VX900 PCIe-PCI bridge), uncached is as fast */
		mem->bus.caching = gdev->family == GLINT_FAMILY_GAMMA ?
				   ttm_write_combined : ttm_uncached;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct ttm_device_funcs glint_ttm_funcs = {
	.ttm_tt_create = glint_ttm_tt_create,
	.ttm_tt_destroy = glint_ttm_tt_destroy,
	.eviction_valuable = glint_eviction_valuable,
	.evict_flags = glint_evict_flags,
	.move = glint_bo_move,
	.io_mem_reserve = glint_io_mem_reserve,
};

int glint_ttm_init(struct glint_device *gdev)
{
	struct drm_device *dev = &gdev->drm;
	int ret;

	ret = ttm_device_init(&gdev->bdev, &glint_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager, 0);
	if (ret)
		return ret;

	ret = ttm_range_man_init(&gdev->bdev, TTM_PL_VRAM, false,
				 gdev->fb_size >> PAGE_SHIFT);
	if (ret)
		goto err_device;

	if (gdev->lb_size) {
		ret = ttm_range_man_init(&gdev->bdev, TTM_PL_PRIV, false,
					 gdev->lb_size >> PAGE_SHIFT);
		if (ret)
			goto err_vram;
	}
	return 0;

err_vram:
	ttm_range_man_fini(&gdev->bdev, TTM_PL_VRAM);
err_device:
	ttm_device_fini(&gdev->bdev);
	return ret;
}

void glint_ttm_fini(struct glint_device *gdev)
{
	if (gdev->lb_size)
		ttm_range_man_fini(&gdev->bdev, TTM_PL_PRIV);
	ttm_range_man_fini(&gdev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&gdev->bdev);
}

/* ================================================================
 * Buffer objects
 */

static void glint_gem_free(struct drm_gem_object *gem)
{
	ttm_bo_fini(&to_glint_bo(gem)->tbo);
}

static const struct drm_gem_object_funcs glint_gem_funcs = {
	.free = glint_gem_free,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
};

static void glint_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct glint_bo *bo = ttm_to_glint_bo(tbo);

	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

/* domain is a GLINT_GEM_DOMAIN_* or ~0 for system memory */
void glint_bo_placement(struct glint_bo *bo, u32 domain)
{
	memset(&bo->place, 0, sizeof(bo->place));
	switch (domain) {
	case GLINT_GEM_DOMAIN_FB:
		bo->place.mem_type = TTM_PL_VRAM;
		break;
	case GLINT_GEM_DOMAIN_LB:
		bo->place.mem_type = TTM_PL_PRIV;
		break;
	default:
		bo->place.mem_type = TTM_PL_SYSTEM;
		break;
	}
	bo->placement.num_placement = 1;
	bo->placement.placement = &bo->place;
}

/* With two rasterizers FB buffers start at an even aperture scanline */
static u32 glint_fb_page_alignment(struct glint_device *gdev)
{
	struct glint_fb_layout l;

	if (gdev->num_rast < 2 || !glint_fb_layout(gdev, &l))
		return 0;
	return lcm(2 * l.stride, PAGE_SIZE) >> PAGE_SHIFT;
}

int glint_bo_create(struct glint_device *gdev, u64 size, u32 domain,
		    struct glint_bo **pbo)
{
	struct drm_gem_object *gem;
	struct glint_bo *bo;
	u32 align = 0;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size ||
	    size > (domain == GLINT_GEM_DOMAIN_LB ? gdev->lb_size : gdev->fb_size))
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &glint_gem_funcs;
	ret = drm_gem_object_init(&gdev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* FB buffers start in system memory and move on first GPU use */
	bo->domain = domain;
	bo->tbo.bdev = &gdev->bdev;
	if (domain == GLINT_GEM_DOMAIN_FB) {
		align = glint_fb_page_alignment(gdev);
		glint_bo_placement(bo, ~0);
	} else {
		glint_bo_placement(bo, GLINT_GEM_DOMAIN_LB);
	}

	/* On failure glint_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&gdev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, align, true, NULL, NULL,
				   glint_bo_destroy);
	if (ret)
		return ret == -ENOMEM && domain == GLINT_GEM_DOMAIN_LB ? -ENOSPC : ret;

	*pbo = bo;
	return 0;
}

/* Pinned at the start of the FB, used for scanout */
int glint_bo_create_pinned(struct glint_device *gdev, u64 size,
			   struct glint_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct glint_bo *bo;
	int ret;

	ret = glint_bo_create(gdev, size, GLINT_GEM_DOMAIN_FB, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	glint_bo_placement(bo, GLINT_GEM_DOMAIN_FB);
	bo->place.fpfn = 0;
	bo->place.lpfn = bo->tbo.base.size >> PAGE_SHIFT;
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	glint_bo_placement(bo, GLINT_GEM_DOMAIN_FB);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

void glint_bo_put(struct glint_bo *bo)
{
	if (bo->tbo.pin_count) {
		ttm_bo_reserve(&bo->tbo, false, false, NULL);
		ttm_bo_unpin(&bo->tbo);
		ttm_bo_unreserve(&bo->tbo);
	}
	drm_gem_object_put(&bo->tbo.base);
}

/* ================================================================
 * Reserved scanout area
 */

/* The display mode is unknown before the display driver starts */
int glint_reserve_default(struct glint_device *gdev)
{
	u64 size = gdev->reserve_size;
	int ret;

	ret = glint_bo_create_pinned(gdev, size, &gdev->reserve_bo);
	if (ret) {
		drm_err(&gdev->drm, "failed to reserve display memory: %d\n", ret);
		return ret;
	}
	gdev->reserve_owner = NULL;
	return 0;
}

/* Called with submit_lock held */
static void glint_reserve_release(struct glint_device *gdev)
{
	/* The display returns to the console or a new display driver */
	if (gdev->scanout_bo)
		glint_bo_put(gdev->scanout_bo);
	gdev->scanout_bo = NULL;

	if (!gdev->reserve_bo)
		return;
	glint_bo_put(gdev->reserve_bo);
	gdev->reserve_bo = NULL;
	gdev->reserve_owner = NULL;
}

int glint_fb_reserve_ioctl(struct drm_device *dev, void *data,
			   struct drm_file *file_priv)
{
	struct glint_device *gdev = to_glint_device(dev);
	struct drm_glint_fb_reserve *args = data;
	struct glint_bo *bo;
	u32 handle;
	int ret;

	if (args->pad || args->size > gdev->fb_size)
		return -EINVAL;

	mutex_lock(&gdev->submit_lock);

	if (gdev->reserve_owner && gdev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	glint_reserve_release(gdev);

	if (!args->size) {
		ret = glint_reserve_default(gdev);
		args->handle = 0;
		goto out;
	}

	ret = glint_bo_create_pinned(gdev, args->size, &bo);
	if (ret) {
		glint_reserve_default(gdev);
		goto out;
	}

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &handle);
	if (ret) {
		glint_bo_put(bo);
		glint_reserve_default(gdev);
		goto out;
	}

	gdev->reserve_bo = bo;
	gdev->reserve_owner = file_priv;
	args->handle = handle;
out:
	mutex_unlock(&gdev->submit_lock);
	return ret;
}

void glint_reserve_file_close(struct glint_device *gdev,
			      struct drm_file *file_priv)
{
	mutex_lock(&gdev->submit_lock);
	if (gdev->reserve_owner == file_priv) {
		glint_reserve_release(gdev);
		glint_reserve_default(gdev);
	}
	mutex_unlock(&gdev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int glint_gem_create_ioctl(struct drm_device *dev, void *data,
			   struct drm_file *file_priv)
{
	struct glint_device *gdev = to_glint_device(dev);
	struct drm_glint_gem_create *args = data;
	struct glint_bo *bo;
	int ret;

	if (args->flags != GLINT_GEM_DOMAIN_FB &&
	    args->flags != GLINT_GEM_DOMAIN_LB)
		return -EINVAL;

	ret = glint_bo_create(gdev, args->size, args->flags, &bo);
	if (ret)
		return ret;

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int glint_gem_mmap_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct drm_glint_gem_mmap *args = data;
	struct drm_gem_object *gem;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	if (to_glint_bo(gem)->domain != GLINT_GEM_DOMAIN_FB)
		ret = -EINVAL;
	else
		args->offset = drm_vma_node_offset_addr(&gem->vma_node);
	drm_gem_object_put(gem);
	return ret;
}

int glint_gem_wait_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct drm_glint_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(GLINT_GEM_WAIT_NOWAIT | GLINT_GEM_WAIT_READ))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with GPU writes */
	usage = (args->flags & GLINT_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
						      DMA_RESV_USAGE_READ;

	if (args->flags & GLINT_GEM_WAIT_NOWAIT) {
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
