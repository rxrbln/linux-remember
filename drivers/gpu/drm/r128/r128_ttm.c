// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Video and bus master memory management for the ATI Rage 128 driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_auth.h>
#include <drm/drm_drv.h>
#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "r128_drv.h"

/* ================================================================
 * TTM device
 */

static void r128_evict_flags(struct ttm_buffer_object *bo,
			     struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

static int r128_bo_move_mem(struct ttm_buffer_object *bo, bool evict,
			    struct ttm_operation_ctx *ctx,
			    struct ttm_resource *new_mem,
			    struct ttm_place *hop)
{
	struct r128_device *rdev = bdev_to_r128(bo->bdev);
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

	/* The engine does not copy between placements, wait and copy by CPU */
	ret = ttm_bo_wait_ctx(bo, ctx);
	if (ret)
		return ret;

	/* Never populated: nothing to copy, but into VRAM the copy clears */
	if (old_mem->mem_type == TTM_PL_SYSTEM && !bo->ttm &&
	    new_mem->mem_type != TTM_PL_VRAM) {
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}

	/* System and GART placements share the pages, only the binding changes */
	if (new_mem->mem_type == TTM_PL_TT) {
		if (old_mem->mem_type == TTM_PL_VRAM) {
			hop->mem_type = TTM_PL_SYSTEM;
			hop->flags = TTM_PL_FLAG_TEMPORARY;
			return -EMULTIHOP;
		}
		ret = r128_gart_bind(rdev, bo, new_mem, ctx);
		if (ret)
			return ret;
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}
	if (old_mem->mem_type == TTM_PL_TT) {
		if (new_mem->mem_type == TTM_PL_VRAM) {
			hop->mem_type = TTM_PL_SYSTEM;
			hop->flags = TTM_PL_FLAG_TEMPORARY;
			return -EMULTIHOP;
		}
		r128_gart_unbind(rdev, bo->ttm);
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}

	return ttm_bo_move_memcpy(bo, ctx, new_mem);
}

static int r128_bo_move(struct ttm_buffer_object *bo, bool evict,
			struct ttm_operation_ctx *ctx,
			struct ttm_resource *new_mem,
			struct ttm_place *hop)
{
	struct r128_stats *st = &bdev_to_r128(bo->bdev)->stats;
	u32 from = bo->resource ? bo->resource->mem_type : TTM_PL_SYSTEM;
	u32 to = new_mem->mem_type;
	int ret;

	ret = r128_bo_move_mem(bo, evict, ctx, new_mem, hop);
	if (!ret && from <= TTM_PL_VRAM && to <= TTM_PL_VRAM) {
		atomic64_inc(&st->moves[from][to]);
		atomic64_add(new_mem->size, &st->move_bytes[from][to]);
		if (evict)
			atomic64_inc(&st->evictions);
	}
	return ret;
}

static void r128_bo_delete_mem_notify(struct ttm_buffer_object *bo)
{
	if (bo->resource && bo->resource->mem_type == TTM_PL_TT)
		r128_gart_unbind(bdev_to_r128(bo->bdev), bo->ttm);
}

static int r128_io_mem_reserve(struct ttm_device *bdev,
			       struct ttm_resource *mem)
{
	struct r128_device *rdev = bdev_to_r128(bdev);

	switch (mem->mem_type) {
	case TTM_PL_SYSTEM:
	case TTM_PL_TT:		/* CPU access through the pages */
		break;
	case TTM_PL_VRAM:
		mem->bus.offset = (mem->start << PAGE_SHIFT) + rdev->fb_base;
		mem->bus.is_iomem = true;
		mem->bus.caching = ttm_write_combined;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct ttm_device_funcs r128_ttm_funcs = {
	.ttm_tt_create = r128_gart_tt_create,
	.ttm_tt_destroy = r128_gart_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = r128_evict_flags,
	.move = r128_bo_move,
	.delete_mem_notify = r128_bo_delete_mem_notify,
	.io_mem_reserve = r128_io_mem_reserve,
};

int r128_ttm_init(struct r128_device *rdev)
{
	struct drm_device *dev = &rdev->drm;
	int ret;

	/* PCI GART entries hold 32-bit bus addresses */
	ret = ttm_device_init(&rdev->bdev, &r128_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager,
			      TTM_ALLOCATION_POOL_USE_DMA32);
	if (ret)
		return ret;

	ret = ttm_range_man_init(&rdev->bdev, TTM_PL_VRAM, false,
				 rdev->vram_size >> PAGE_SHIFT);
	if (ret)
		goto err_device;

	ret = ttm_range_man_init(&rdev->bdev, TTM_PL_TT, true,
				 rdev->gart_size >> PAGE_SHIFT);
	if (ret)
		goto err_vram;
	return 0;

err_vram:
	ttm_range_man_fini(&rdev->bdev, TTM_PL_VRAM);
err_device:
	ttm_device_fini(&rdev->bdev);
	return ret;
}

void r128_ttm_fini(struct r128_device *rdev)
{
	ttm_range_man_fini(&rdev->bdev, TTM_PL_TT);
	ttm_range_man_fini(&rdev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&rdev->bdev);
}

/* Byte swapping of CPU accesses through aperture 0, in bytes */
u32 r128_aperture_swap(struct r128_device *rdev)
{
	switch (R128_READ(R128_CONFIG_CNTL) & R128_APER_0_SWAP_MASK) {
	case R128_APER_0_BIG_ENDIAN_16BPP_SWAP:
		return 2;
	case R128_APER_0_BIG_ENDIAN_32BPP_SWAP:
		return 4;
	default:
		return 0;
	}
}

/* With aperture byte swapping the CPU view of VRAM and GART would differ */
static bool r128_gart_textures_usable(struct r128_device *rdev)
{
	return rdev->gart_textures && !r128_aperture_swap(rdev);
}

u64 r128_gart_texture_size(struct r128_device *rdev)
{
	if (!r128_gart_textures_usable(rdev))
		return 0;
	return rdev->gart_size - PAGE_ALIGN(R128_DMA_AREA_SIZE);
}

/* The GART beside the ring, shared with textures; the CPU view is unswapped */
u64 r128_vertex_bo_size(struct r128_device *rdev)
{
	return rdev->gart_size - PAGE_ALIGN(R128_DMA_AREA_SIZE);
}

/* ================================================================
 * Buffer objects
 */

/* Scanout buffers of the display driver are pinned until freed, kernel
 * owned pinned buffers are unpinned by r128_bo_put()
 */
static void r128_gem_free(struct drm_gem_object *gem)
{
	struct r128_bo *bo = to_r128_bo(gem);

	if (bo->tbo.pin_count) {
		ttm_bo_reserve(&bo->tbo, false, false, NULL);
		ttm_bo_unpin(&bo->tbo);
		ttm_bo_unreserve(&bo->tbo);
		atomic64_sub(gem->size, &bdev_to_r128(bo->tbo.bdev)->scanout_size);
	}
	ttm_bo_fini(&bo->tbo);
}

/* Linear video memory buffers only, pinned there while an importer is
 * attached; tiled depth buffers have no documented layout
 */
static struct dma_buf *r128_gem_prime_export(struct drm_gem_object *gem, int flags)
{
	struct r128_bo *bo = to_r128_bo(gem);

	if (bo->domain != R128_GEM_DOMAIN_VRAM || bo->tiled)
		return ERR_PTR(-EINVAL);
	return drm_ttm_vram_prime_export(gem, flags);
}

static const struct drm_gem_object_funcs r128_gem_funcs = {
	.free = r128_gem_free,
	.export = r128_gem_prime_export,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
};

static void r128_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct r128_bo *bo = ttm_to_r128_bo(tbo);

	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

void r128_bo_placement(struct r128_bo *bo, u32 domain)
{
	memset(bo->places, 0, sizeof(bo->places));
	switch (domain) {
	case R128_GEM_DOMAIN_VRAM:
		bo->places[0].mem_type = TTM_PL_VRAM;
		break;
	case R128_GEM_DOMAIN_GART:
		bo->places[0].mem_type = TTM_PL_TT;
		break;
	default:
		bo->places[0].mem_type = TTM_PL_SYSTEM;
		break;
	}
	bo->placement.num_placement = 1;
	bo->placement.placement = bo->places;
}

/* Textures may also be fetched from the GART */
void r128_bo_placement_texture(struct r128_bo *bo)
{
	struct r128_device *rdev = bdev_to_r128(bo->tbo.bdev);

	r128_bo_placement(bo, R128_GEM_DOMAIN_VRAM);
	if (r128_gart_textures_usable(rdev)) {
		bo->places[1].mem_type = TTM_PL_TT;
		bo->placement.num_placement = 2;
	}
}

int r128_bo_create(struct r128_device *rdev, u64 size, u32 domain,
		   struct r128_bo **pbo)
{
	struct drm_gem_object *gem;
	struct r128_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size || size > max_t(u64, rdev->vram_size, R128_DMA_AREA_SIZE) ||
	    (domain == R128_GEM_DOMAIN_GART && size > r128_vertex_bo_size(rdev)))
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &r128_gem_funcs;
	ret = drm_gem_object_init(&rdev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* Created in system memory, moved on first GPU use; vertex buffers
	 * are bound at once, a bind may wait for the engine (UniNorth)
	 */
	bo->domain = domain;
	bo->tbo.bdev = &rdev->bdev;
	r128_bo_placement(bo, domain == R128_GEM_DOMAIN_GART ?
			  R128_GEM_DOMAIN_GART : R128_GEM_DOMAIN_SYSTEM);

	/* On failure r128_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&rdev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, true, NULL, NULL,
				   r128_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

static int r128_bo_create_placed(struct r128_device *rdev, u64 size,
				 const struct ttm_place *place,
				 struct r128_bo **pbo)
{
	/* Also used from postclose with a fatal signal pending */
	struct ttm_operation_ctx ctx = { .interruptible = false };
	struct r128_bo *bo;
	int ret;

	ret = r128_bo_create(rdev, size, R128_GEM_DOMAIN_VRAM, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, false, false, NULL);
	if (ret)
		goto err_put;

	r128_bo_placement(bo, R128_GEM_DOMAIN_VRAM);
	bo->places[0] = *place;
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	r128_bo_placement(bo, R128_GEM_DOMAIN_VRAM);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

/* Pinned at the start of video memory (scanout, console) or of the GART
 * (ring and vertex buffers)
 */
int r128_bo_create_pinned(struct r128_device *rdev, u64 size, u32 mem_type,
			  struct r128_bo **pbo)
{
	struct ttm_place place = {
		.mem_type = mem_type,
		.lpfn = PAGE_ALIGN(size) >> PAGE_SHIFT,
	};

	return r128_bo_create_placed(rdev, size, &place, pbo);
}

void r128_bo_put(struct r128_bo *bo)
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

/* Bytes the CRTC displays from CRTC_OFFSET in the extended display mode */
u64 r128_scanout_extent(struct r128_device *rdev)
{
	static const u8 bits[8] = { 32, 4, 8, 16, 16, 24, 32, 32 };
	u32 gen = R128_READ(R128_CRTC_GEN_CNTL);
	u64 pitch, lines;

	if (!(gen & R128_CRTC_EXT_DISP_EN))
		return 0;
	pitch = (u64)(R128_READ(R128_CRTC_PITCH) & 0x3ff) * 8 *
		bits[(gen >> R128_CRTC_PIX_WIDTH_SHIFT) & 7] / 8;
	lines = ((R128_READ(R128_CRTC_V_TOTAL_DISP) >>
		  R128_CRTC_V_DISP_SHIFT) & 0x7ff) + 1;
	return pitch * lines;
}

/* Video memory used by the current display mode, at least the VGA planes */
static u64 r128_console_size(struct r128_device *rdev)
{
	u64 extent = r128_scanout_extent(rdev);
	u64 size = SZ_256K;

	if (extent)
		size = max_t(u64, size, R128_READ(R128_CRTC_OFFSET) + extent);
	return min_t(u64, PAGE_ALIGN(size), rdev->vram_size / 2);
}

int r128_reserve_console(struct r128_device *rdev)
{
	u64 size = r128_console_size(rdev);
	int ret;

	ret = r128_bo_create_pinned(rdev, size, TTM_PL_VRAM, &rdev->reserve_bo);
	if (ret) {
		drm_err(&rdev->drm, "failed to reserve console memory: %d\n",
			ret);
		return ret;
	}
	rdev->reserve_owner = NULL;
	drm_info(&rdev->drm, "reserved %llu KiB video memory for the display\n",
		 size >> 10);
	return 0;
}

/* Called with submit_lock held */
static void r128_reserve_release(struct r128_device *rdev)
{
	if (!rdev->reserve_bo)
		return;
	/* The display driver restores the console scanout itself */
	if (rdev->flip_bo == rdev->reserve_bo) {
		drm_gem_object_put(&rdev->flip_bo->tbo.base);
		rdev->flip_bo = NULL;
		rdev->flip_file = NULL;
	}
	r128_bo_put(rdev->reserve_bo);
	rdev->reserve_bo = NULL;
	rdev->reserve_owner = NULL;
}

int r128_fb_reserve_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct r128_device *rdev = to_r128_device(dev);
	struct drm_r128_fb_reserve *args = data;
	struct r128_bo *bo;
	u32 handle;
	int ret;

	if (args->pad || args->size > rdev->vram_size)
		return -EINVAL;

	mutex_lock(&rdev->submit_lock);

	if (rdev->reserve_owner && rdev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	r128_reserve_release(rdev);

	if (!args->size) {
		ret = r128_reserve_console(rdev);
		args->handle = 0;
		goto out;
	}

	ret = r128_bo_create_pinned(rdev, args->size, TTM_PL_VRAM, &bo);
	if (ret) {
		r128_reserve_console(rdev);
		goto out;
	}

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &handle);
	if (ret) {
		r128_bo_put(bo);
		r128_reserve_console(rdev);
		goto out;
	}

	bo->scanout = true;
	rdev->reserve_bo = bo;
	rdev->reserve_owner = file_priv;
	args->handle = handle;
out:
	mutex_unlock(&rdev->submit_lock);
	return ret;
}

void r128_reserve_file_close(struct r128_device *rdev,
			     struct drm_file *file_priv)
{
	int idx;

	mutex_lock(&rdev->submit_lock);
	if (rdev->reserve_owner == file_priv) {
		r128_reserve_release(rdev);
		/* An unplugged device has no registers and needs no console */
		if (drm_dev_enter(&rdev->drm, &idx)) {
			r128_reserve_console(rdev);
			drm_dev_exit(idx);
		}
	}
	mutex_unlock(&rdev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int r128_gem_create_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct r128_device *rdev = to_r128_device(dev);
	struct drm_r128_gem_create *args = data;
	struct r128_bo *bo;
	u32 domain;
	int ret;

	domain = args->flags & R128_GEM_DOMAIN_MASK;
	if ((args->flags & ~(R128_GEM_DOMAIN_MASK | R128_GEM_SCANOUT |
			     R128_GEM_TILED)) ||
	    domain > R128_GEM_DOMAIN_GART)
		return -EINVAL;
	if ((args->flags & R128_GEM_TILED) &&
	    (domain != R128_GEM_DOMAIN_VRAM || (args->flags & R128_GEM_SCANOUT)))
		return -EINVAL;

	/* Images the display driver shows stay in video memory, top down
	 * away from the reservation at the start
	 */
	if (args->flags & R128_GEM_SCANOUT) {
		struct ttm_place place = {
			.mem_type = TTM_PL_VRAM,
			.flags = TTM_PL_FLAG_TOPDOWN,
		};

		if (domain != R128_GEM_DOMAIN_VRAM)
			return -EINVAL;
		if (!drm_is_current_master(file_priv))
			return -EACCES;
		ret = r128_bo_create_placed(rdev, args->size, &place, &bo);
		if (ret)
			return ret;
		bo->scanout = true;
		atomic64_add(bo->tbo.base.size, &rdev->scanout_size);
	} else {
		ret = r128_bo_create(rdev, args->size, domain, &bo);
		if (ret)
			return ret;
		bo->tiled = !!(args->flags & R128_GEM_TILED);
	}

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int r128_gem_mmap_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct drm_r128_gem_mmap *args = data;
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

int r128_gem_wait_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct drm_r128_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(R128_GEM_WAIT_NOWAIT | R128_GEM_WAIT_READ))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with GPU writes */
	usage = (args->flags & R128_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
						     DMA_RESV_USAGE_READ;

	if (args->flags & R128_GEM_WAIT_NOWAIT) {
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

	/* Rendering lost to an engine reset is reported */
	if (!ret) {
		struct dma_resv_iter cursor;
		struct dma_fence *fence;

		dma_resv_iter_begin(&cursor, gem->resv, usage);
		dma_resv_for_each_fence_unlocked(&cursor, fence)
			if (fence->error)
				ret = -EIO;
		dma_resv_iter_end(&cursor);
	}

	drm_gem_object_put(gem);
	return ret;
}
