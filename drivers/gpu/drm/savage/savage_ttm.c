// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Video and AGP memory management of the savage driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "savage_drv.h"

/* ================================================================
 * TTM device
 */

static struct ttm_tt *savage_ttm_tt_create(struct ttm_buffer_object *bo,
					   u32 page_flags)
{
	struct ttm_tt *tt;

#if IS_ENABLED(CONFIG_AGP)
	struct savage_device *sdev = bdev_to_savage(bo->bdev);

	if (sdev->agp_ready)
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

static void savage_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
#if IS_ENABLED(CONFIG_AGP)
	if (bdev_to_savage(bdev)->agp_ready) {
		ttm_agp_destroy(tt);
		return;
	}
#endif
	ttm_tt_fini(tt);
	kfree(tt);
}

static void savage_evict_flags(struct ttm_buffer_object *bo,
			    struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

#if IS_ENABLED(CONFIG_AGP)
/* The first unbind keeps the agp_memory, only a released one binds anew */
static void savage_agp_tt_release(struct ttm_tt *tt)
{
	while (ttm_agp_is_bound(tt))
		ttm_agp_unbind(tt);
}
#endif

static int savage_bo_move_mem(struct ttm_buffer_object *bo, bool evict,
			      struct ttm_operation_ctx *ctx,
			      struct ttm_resource *new_mem,
			      struct ttm_place *hop)
{
	struct ttm_resource *old_mem = bo->resource;
	int ret;

#if IS_ENABLED(CONFIG_AGP)
	if (new_mem->mem_type == TTM_PL_TT) {
		ret = ttm_bo_populate(bo, ctx);
		if (ret)
			return ret;
		savage_agp_tt_release(bo->ttm);
		ret = ttm_agp_bind(bo->ttm, new_mem);
		if (ret)
			return ret;
	}
#endif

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

#if IS_ENABLED(CONFIG_AGP)
	/* AGP and system placements share the pages, only the GART binding changes */
	if ((old_mem->mem_type == TTM_PL_SYSTEM || old_mem->mem_type == TTM_PL_TT) &&
	    new_mem->mem_type == TTM_PL_TT) {
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}
	if (old_mem->mem_type == TTM_PL_TT && new_mem->mem_type == TTM_PL_SYSTEM) {
		savage_agp_tt_release(bo->ttm);
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}
	if (old_mem->mem_type == TTM_PL_TT) {
		ret = ttm_bo_move_memcpy(bo, ctx, new_mem);
		if (!ret)
			savage_agp_tt_release(bo->ttm);
		return ret;
	}
#endif
	return ttm_bo_move_memcpy(bo, ctx, new_mem);
}

static int savage_bo_move(struct ttm_buffer_object *bo, bool evict,
			  struct ttm_operation_ctx *ctx,
			  struct ttm_resource *new_mem,
			  struct ttm_place *hop)
{
	struct savage_stats *st = &bdev_to_savage(bo->bdev)->stats;
	ktime_t t0 = ktime_get();
	int ret = savage_bo_move_mem(bo, evict, ctx, new_mem, hop);

	if (!ret) {
		atomic64_inc(&st->moves);
		atomic64_add(new_mem->size, &st->move_bytes);
		atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)), &st->move_ns);
	}
	return ret;
}

static int savage_io_mem_reserve(struct ttm_device *bdev, struct ttm_resource *mem)
{
	struct savage_device *sdev = bdev_to_savage(bdev);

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

static const struct ttm_device_funcs savage_ttm_funcs = {
	.ttm_tt_create = savage_ttm_tt_create,
	.ttm_tt_destroy = savage_ttm_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = savage_evict_flags,
	.move = savage_bo_move,
	.io_mem_reserve = savage_io_mem_reserve,
};

int savage_ttm_init(struct savage_device *sdev)
{
	struct drm_device *dev = &sdev->drm;
	int ret;

	ret = ttm_device_init(&sdev->bdev, &savage_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager, 0);
	if (ret)
		return ret;

	ret = ttm_range_man_init(&sdev->bdev, TTM_PL_VRAM, false,
				 sdev->managed_size >> PAGE_SHIFT);
	if (ret)
		goto err_device;

	ret = savage_agp_ttm_init(sdev);
	if (ret)
		goto err_vram;
	return 0;

err_vram:
	ttm_range_man_fini(&sdev->bdev, TTM_PL_VRAM);
err_device:
	ttm_device_fini(&sdev->bdev);
	return ret;
}

void savage_ttm_fini(struct savage_device *sdev)
{
	savage_agp_ttm_fini(sdev);
	ttm_range_man_fini(&sdev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&sdev->bdev);
}

/* ================================================================
 * Buffer objects
 */

static void savage_gem_free(struct drm_gem_object *gem)
{
	ttm_bo_fini(&to_savage_bo(gem)->tbo);
}

static const struct drm_gem_object_funcs savage_gem_funcs = {
	.free = savage_gem_free,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
};

static void savage_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct savage_bo *bo = ttm_to_savage_bo(tbo);

	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

void savage_bo_placement(struct savage_bo *bo, u32 domain)
{
	memset(bo->places, 0, sizeof(bo->places));
	bo->places[0].mem_type = domain == SAVAGE_GEM_DOMAIN_VRAM ?
		TTM_PL_VRAM : TTM_PL_SYSTEM;
	bo->placement.num_placement = 1;
	bo->placement.placement = bo->places;
}

/* Textures may also be fetched from AGP memory */
void savage_bo_placement_texture(struct savage_bo *bo)
{
	struct savage_device *sdev = bdev_to_savage(bo->tbo.bdev);

	savage_bo_placement(bo, SAVAGE_GEM_DOMAIN_VRAM);
	if (sdev->agp_ready) {
		bo->places[1].mem_type = TTM_PL_TT;
		bo->placement.num_placement = 2;
	}
}

int savage_bo_create(struct savage_device *sdev, u64 size, u32 domain,
		  struct savage_bo **pbo)
{
	struct drm_gem_object *gem;
	struct savage_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size || size > sdev->managed_size)
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &savage_gem_funcs;
	ret = drm_gem_object_init(&sdev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* Created in system memory, moved into VRAM on first GPU use */
	bo->domain = domain;
	bo->tbo.bdev = &sdev->bdev;
	savage_bo_placement(bo, SAVAGE_GEM_DOMAIN_SYSTEM);

	/* On failure savage_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&sdev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, true, NULL, NULL,
				   savage_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

/* Pinned at the start of video memory, used for scanout or console */
static int savage_bo_create_pinned(struct savage_device *sdev, u64 size,
				   struct savage_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct savage_bo *bo;
	int ret;

	ret = savage_bo_create(sdev, size, SAVAGE_GEM_DOMAIN_VRAM, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	savage_bo_placement(bo, SAVAGE_GEM_DOMAIN_VRAM);
	bo->places[0].fpfn = 0;
	bo->places[0].lpfn = bo->tbo.base.size >> PAGE_SHIFT;
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	savage_bo_placement(bo, SAVAGE_GEM_DOMAIN_VRAM);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

void savage_bo_put(struct savage_bo *bo)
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

/* Video memory used by the current display mode, at least the VGA planes */
static u64 savage_console_size(struct savage_device *sdev)
{
	u32 start, offset, vdisplay;
	u8 crtc07;
	u64 size;

	/* Standard and S3 extended CRTC fields as programmed by savagefb */
	crtc07 = savage_crtc_read(sdev, 0x07);
	vdisplay = savage_crtc_read(sdev, 0x12) | ((crtc07 & 0x02) << 7) |
		   ((crtc07 & 0x40) << 3) |
		   ((savage_crtc_read(sdev, 0x5e) & 0x02) << 9);
	vdisplay += 1;
	offset = savage_crtc_read(sdev, 0x13) |
		 ((savage_crtc_read(sdev, 0x51) & 0x30) << 4);
	start = savage_crtc_read(sdev, 0x0d) | (savage_crtc_read(sdev, 0x0c) << 8) |
		((savage_crtc_read(sdev, 0x69) & 0x7f) << 16);

	size = max_t(u64, SZ_256K, (u64)start * 4 + (u64)offset * 8 * vdisplay);
	return min_t(u64, PAGE_ALIGN(size), sdev->managed_size / 2);
}

int savage_reserve_console(struct savage_device *sdev)
{
	u64 size = savage_console_size(sdev);
	int ret;

	ret = savage_bo_create_pinned(sdev, size, &sdev->reserve_bo);
	if (ret) {
		drm_err(&sdev->drm, "failed to reserve console memory: %d\n",
			ret);
		return ret;
	}
	sdev->reserve_owner = NULL;
	drm_info(&sdev->drm, "reserved %llu KiB video memory for the display\n",
		 size >> 10);
	return 0;
}

/* Called with submit_lock held */
static void savage_reserve_release(struct savage_device *sdev)
{
	if (!sdev->reserve_bo)
		return;
	savage_bo_put(sdev->reserve_bo);
	sdev->reserve_bo = NULL;
	sdev->reserve_owner = NULL;
}

int savage_fb_reserve_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct savage_device *sdev = to_savage_device(dev);
	struct drm_savage_fb_reserve *args = data;
	struct savage_bo *bo;
	u32 handle;
	int ret;

	if (args->pad || args->size > sdev->managed_size)
		return -EINVAL;

	mutex_lock(&sdev->submit_lock);

	if (sdev->reserve_owner && sdev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	savage_reserve_release(sdev);

	if (!args->size) {
		ret = savage_reserve_console(sdev);
		args->handle = 0;
		goto out;
	}

	ret = savage_bo_create_pinned(sdev, args->size, &bo);
	if (ret) {
		savage_reserve_console(sdev);
		goto out;
	}

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &handle);
	if (ret) {
		savage_bo_put(bo);
		savage_reserve_console(sdev);
		goto out;
	}

	sdev->reserve_bo = bo;
	sdev->reserve_owner = file_priv;
	sdev->flip_pending = false;
	sdev->flip_cur = 0;
	sdev->flip_size = 0;
	args->handle = handle;
out:
	mutex_unlock(&sdev->submit_lock);
	return ret;
}

void savage_reserve_file_close(struct savage_device *sdev, struct drm_file *file_priv)
{
	mutex_lock(&sdev->submit_lock);
	if (sdev->reserve_owner == file_priv) {
		savage_reserve_release(sdev);
		savage_reserve_console(sdev);
	}
	mutex_unlock(&sdev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

/* ================================================================
 * Bus master vertex buffers: contiguous DMA memory outside TTM
 */

static void savage_vbo_free(struct drm_gem_object *gem)
{
	drm_gem_dma_free(&to_savage_vbo(gem)->dma);
}

static int savage_vbo_mmap(struct drm_gem_object *gem,
			   struct vm_area_struct *vma)
{
	return drm_gem_dma_mmap(&to_savage_vbo(gem)->dma, vma);
}

static void savage_vbo_print_info(struct drm_printer *p, unsigned int indent,
				  const struct drm_gem_object *gem)
{
	drm_gem_dma_print_info(container_of(gem, struct drm_gem_dma_object,
					    base), p, indent);
}

const struct drm_gem_object_funcs savage_vbo_funcs = {
	.free = savage_vbo_free,
	.print_info = savage_vbo_print_info,
	.mmap = savage_vbo_mmap,
	.vm_ops = &drm_gem_dma_vm_ops,
};

/* Called by drm_gem_dma_create(), only used for vertex buffers */
struct drm_gem_object *savage_gem_create_object(struct drm_device *dev,
						size_t size)
{
	struct savage_vbo *vbo = kzalloc_obj(*vbo);

	if (!vbo)
		return ERR_PTR(-ENOMEM);
	vbo->dma.base.funcs = &savage_vbo_funcs;
	return &vbo->dma.base;
}

static int savage_vbo_create_handle(struct savage_device *sdev,
				    struct drm_file *file_priv,
				    struct drm_savage_gem_create *args)
{
	struct drm_gem_dma_object *dma;
	int ret;

	if (!sdev->use_vtx_dma || !args->size ||
	    args->size > SAVAGE_VERTEX_BO_MAX)
		return -EINVAL;

	dma = drm_gem_dma_create(&sdev->drm, PAGE_ALIGN(args->size));
	if (IS_ERR(dma))
		return PTR_ERR(dma);

	/* The engine takes 32 bit bus addresses */
	if (upper_32_bits(dma->dma_addr + dma->base.size - 1)) {
		drm_gem_object_put(&dma->base);
		return -ENOMEM;
	}

	ret = drm_gem_handle_create(file_priv, &dma->base, &args->handle);
	drm_gem_object_put(&dma->base);
	return ret;
}

int savage_gem_create_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct savage_device *sdev = to_savage_device(dev);
	struct drm_savage_gem_create *args = data;
	struct savage_bo *bo;
	int ret;

	if (args->flags == SAVAGE_GEM_DOMAIN_VERTEX)
		return savage_vbo_create_handle(sdev, file_priv, args);
	if (args->flags & ~SAVAGE_GEM_DOMAIN_SYSTEM)
		return -EINVAL;

	ret = savage_bo_create(sdev, args->size, args->flags, &bo);
	if (ret)
		return ret;

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int savage_gem_mmap_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv)
{
	struct drm_savage_gem_mmap *args = data;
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

int savage_gem_wait_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv)
{
	struct drm_savage_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(SAVAGE_GEM_WAIT_NOWAIT | SAVAGE_GEM_WAIT_READ))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with GPU writes */
	usage = (args->flags & SAVAGE_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
						    DMA_RESV_USAGE_READ;

	if (args->flags & SAVAGE_GEM_WAIT_NOWAIT) {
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
