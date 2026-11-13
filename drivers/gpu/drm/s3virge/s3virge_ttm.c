// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Video memory management of the S3 ViRGE 3D render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "s3virge_drv.h"

/* ================================================================
 * TTM device
 */

static struct ttm_tt *s3v_ttm_tt_create(struct ttm_buffer_object *bo,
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

static void s3v_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
	ttm_tt_fini(tt);
	kfree(tt);
}

static void s3v_evict_flags(struct ttm_buffer_object *bo,
			    struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

static int s3v_bo_move(struct ttm_buffer_object *bo, bool evict,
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

static int s3v_io_mem_reserve(struct ttm_device *bdev, struct ttm_resource *mem)
{
	struct s3v_device *sdev = bdev_to_s3v(bdev);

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

static const struct ttm_device_funcs s3v_ttm_funcs = {
	.ttm_tt_create = s3v_ttm_tt_create,
	.ttm_tt_destroy = s3v_ttm_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = s3v_evict_flags,
	.move = s3v_bo_move,
	.io_mem_reserve = s3v_io_mem_reserve,
};

int s3v_ttm_init(struct s3v_device *sdev)
{
	struct drm_device *dev = &sdev->drm;
	int ret;

	ret = ttm_device_init(&sdev->bdev, &s3v_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager, 0);
	if (ret)
		return ret;

	ret = ttm_range_man_init(&sdev->bdev, TTM_PL_VRAM, false,
				 sdev->managed_size >> PAGE_SHIFT);
	if (ret)
		ttm_device_fini(&sdev->bdev);
	return ret;
}

void s3v_ttm_fini(struct s3v_device *sdev)
{
	ttm_range_man_fini(&sdev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&sdev->bdev);
}

/* ================================================================
 * Buffer objects
 */

static void s3v_gem_free(struct drm_gem_object *gem)
{
	ttm_bo_fini(&to_s3v_bo(gem)->tbo);
}

/* Video memory buffers only, pinned there while an importer is attached */
static struct dma_buf *s3v_gem_prime_export(struct drm_gem_object *gem, int flags)
{
	if (to_s3v_bo(gem)->domain != S3VIRGE_GEM_DOMAIN_VRAM)
		return ERR_PTR(-EINVAL);
	return drm_ttm_vram_prime_export(gem, flags);
}

static const struct drm_gem_object_funcs s3v_gem_funcs = {
	.free = s3v_gem_free,
	.export = s3v_gem_prime_export,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
};

static void s3v_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct s3v_bo *bo = ttm_to_s3v_bo(tbo);

	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

void s3v_bo_placement(struct s3v_bo *bo, u32 domain)
{
	memset(&bo->place, 0, sizeof(bo->place));
	bo->place.mem_type = domain == S3VIRGE_GEM_DOMAIN_VRAM ?
		TTM_PL_VRAM : TTM_PL_SYSTEM;
	bo->placement.num_placement = 1;
	bo->placement.placement = &bo->place;
}

int s3v_bo_create(struct s3v_device *sdev, u64 size, u32 domain,
		  struct s3v_bo **pbo)
{
	struct drm_gem_object *gem;
	struct s3v_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size || size > sdev->managed_size)
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &s3v_gem_funcs;
	ret = drm_gem_object_init(&sdev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* Created in system memory, moved into VRAM on first GPU use */
	bo->domain = domain;
	bo->tbo.bdev = &sdev->bdev;
	s3v_bo_placement(bo, S3VIRGE_GEM_DOMAIN_SYSTEM);

	/* On failure s3v_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&sdev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, true, NULL, NULL,
				   s3v_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

/* Pinned at the start (scanout, console) or the top of video memory */
static int s3v_bo_create_pinned(struct s3v_device *sdev, u64 size, bool top,
				struct s3v_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct s3v_bo *bo;
	int ret;

	ret = s3v_bo_create(sdev, size, S3VIRGE_GEM_DOMAIN_VRAM, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	s3v_bo_placement(bo, S3VIRGE_GEM_DOMAIN_VRAM);
	if (top) {
		bo->place.flags = TTM_PL_FLAG_TOPDOWN;
	} else {
		bo->place.fpfn = 0;
		bo->place.lpfn = bo->tbo.base.size >> PAGE_SHIFT;
	}
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	s3v_bo_placement(bo, S3VIRGE_GEM_DOMAIN_VRAM);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

void s3v_bo_put(struct s3v_bo *bo)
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
static u64 s3v_console_size(struct s3v_device *sdev)
{
	u32 start, offset, vdisplay;
	u8 crtc07;
	u64 size;

	/* Register layout as programmed by s3fb */
	crtc07 = s3v_crtc_read(sdev, 0x07);
	vdisplay = s3v_crtc_read(sdev, 0x12) | ((crtc07 & 0x02) << 7) |
		   ((crtc07 & 0x40) << 3) |
		   ((s3v_crtc_read(sdev, 0x5e) & 0x02) << 9);
	vdisplay += 1;
	offset = s3v_crtc_read(sdev, 0x13) |
		 ((s3v_crtc_read(sdev, 0x51) & 0x30) << 4);
	start = s3v_crtc_read(sdev, 0x0d) | (s3v_crtc_read(sdev, 0x0c) << 8) |
		((s3v_crtc_read(sdev, 0x69) & 0x1f) << 16);

	size = max_t(u64, SZ_256K, (u64)start * 4 + (u64)offset * 8 * vdisplay);
	return min_t(u64, PAGE_ALIGN(size), sdev->managed_size / 2);
}

int s3v_reserve_console(struct s3v_device *sdev)
{
	u64 size = s3v_console_size(sdev);
	int ret;

	ret = s3v_bo_create_pinned(sdev, size, false, &sdev->reserve_bo);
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

/* Target of the fill that flushes the engine after 3D work */
int s3v_scratch_init(struct s3v_device *sdev)
{
	return s3v_bo_create_pinned(sdev, PAGE_SIZE, true, &sdev->scratch_bo);
}

/* Called with submit_lock held */
static void s3v_reserve_release(struct s3v_device *sdev)
{
	if (!sdev->reserve_bo)
		return;
	s3v_bo_put(sdev->reserve_bo);
	sdev->reserve_bo = NULL;
	sdev->reserve_owner = NULL;
}

int s3v_fb_reserve_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct s3v_device *sdev = to_s3v_device(dev);
	struct drm_s3virge_fb_reserve *args = data;
	struct s3v_bo *bo;
	u32 handle;
	int ret;

	if (args->pad || args->size > sdev->managed_size)
		return -EINVAL;

	mutex_lock(&sdev->submit_lock);

	if (sdev->reserve_owner && sdev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	s3v_reserve_release(sdev);

	if (!args->size) {
		ret = s3v_reserve_console(sdev);
		args->handle = 0;
		goto out;
	}

	ret = s3v_bo_create_pinned(sdev, args->size, false, &bo);
	if (ret) {
		s3v_reserve_console(sdev);
		goto out;
	}

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &handle);
	if (ret) {
		s3v_bo_put(bo);
		s3v_reserve_console(sdev);
		goto out;
	}

	sdev->reserve_bo = bo;
	sdev->reserve_owner = file_priv;
	args->handle = handle;
out:
	mutex_unlock(&sdev->submit_lock);
	return ret;
}

void s3v_reserve_file_close(struct s3v_device *sdev, struct drm_file *file_priv)
{
	mutex_lock(&sdev->submit_lock);
	if (sdev->reserve_owner == file_priv) {
		s3v_reserve_release(sdev);
		s3v_reserve_console(sdev);
	}
	mutex_unlock(&sdev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int s3v_gem_create_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct s3v_device *sdev = to_s3v_device(dev);
	struct drm_s3virge_gem_create *args = data;
	struct s3v_bo *bo;
	int ret;

	if (args->flags & ~S3VIRGE_GEM_DOMAIN_SYSTEM)
		return -EINVAL;

	ret = s3v_bo_create(sdev, args->size, args->flags, &bo);
	if (ret)
		return ret;

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int s3v_gem_mmap_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv)
{
	struct drm_s3virge_gem_mmap *args = data;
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

int s3v_gem_wait_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv)
{
	struct drm_s3virge_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(S3VIRGE_GEM_WAIT_NOWAIT | S3VIRGE_GEM_WAIT_READ))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with GPU writes */
	usage = (args->flags & S3VIRGE_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
							DMA_RESV_USAGE_READ;

	if (args->flags & S3VIRGE_GEM_WAIT_NOWAIT) {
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
