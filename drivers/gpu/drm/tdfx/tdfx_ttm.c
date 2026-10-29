// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Video memory management of the 3dfx Voodoo2/Banshee/Voodoo3/Voodoo4/5
 * driver; the Voodoo2 texture memory of each TMU is a separate domain.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_auth.h>
#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "tdfx_drv.h"

/* ================================================================
 * TTM device
 */

static struct ttm_tt *tdfx_ttm_tt_create(struct ttm_buffer_object *bo,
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

static void tdfx_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
	ttm_tt_fini(tt);
	kfree(tt);
}

static void tdfx_evict_flags(struct ttm_buffer_object *bo,
			     struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

static bool tdfx_is_tmu_mem(u32 mem_type)
{
	return mem_type == TDFX_PL_TMU0 || mem_type == TDFX_PL_TMU1;
}

/* Voodoo2 texture memory is write only, its buffers are never evicted */
static bool tdfx_eviction_valuable(struct ttm_buffer_object *bo,
				   const struct ttm_place *place)
{
	if (tdfx_is_tmu_mem(bo->resource->mem_type))
		return false;
	return ttm_bo_eviction_valuable(bo, place);
}

/* The engine cannot reach system memory, buffers are copied by the CPU */
static int tdfx_bo_move(struct ttm_buffer_object *bo, bool evict,
			struct ttm_operation_ctx *ctx,
			struct ttm_resource *new_mem,
			struct ttm_place *hop)
{
	struct tdfx_stats *st = &bdev_to_tdfx(bo->bdev)->stats;
	struct ttm_resource *old_mem = bo->resource;
	ktime_t t0 = ktime_get();
	int ret;

	/* Texture memory is filled by TDFX_PKT_TEXLOAD, nothing to copy; the
	 * Voodoo2 frame buffer has no linear CPU view, it only holds the ring
	 */
	if (tdfx_is_tmu_mem(new_mem->mem_type) ||
	    (old_mem && tdfx_is_tmu_mem(old_mem->mem_type)) ||
	    tdfx_is_cvg(bdev_to_tdfx(bo->bdev))) {
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}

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

	ret = ttm_bo_move_memcpy(bo, ctx, new_mem);
	if (!ret) {
		atomic64_inc(&st->moves);
		atomic64_add(new_mem->size, &st->move_bytes);
		atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)), &st->move_ns);
		if (evict)
			atomic64_inc(&st->evictions);
	}
	return ret;
}

static int tdfx_io_mem_reserve(struct ttm_device *bdev, struct ttm_resource *mem)
{
	struct tdfx_device *tdev = bdev_to_tdfx(bdev);

	switch (mem->mem_type) {
	case TTM_PL_SYSTEM:
		break;
	case TTM_PL_VRAM:
		if (tdfx_is_cvg(tdev))
			return -EINVAL;
		mem->bus.offset = (mem->start << PAGE_SHIFT) + tdev->fb_base;
		mem->bus.is_iomem = true;
		mem->bus.caching = ttm_write_combined;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct ttm_device_funcs tdfx_ttm_funcs = {
	.ttm_tt_create = tdfx_ttm_tt_create,
	.ttm_tt_destroy = tdfx_ttm_tt_destroy,
	.eviction_valuable = tdfx_eviction_valuable,
	.evict_flags = tdfx_evict_flags,
	.move = tdfx_bo_move,
	.io_mem_reserve = tdfx_io_mem_reserve,
};

int tdfx_ttm_init(struct tdfx_device *tdev)
{
	struct drm_device *dev = &tdev->drm;
	int ret;

	ret = ttm_device_init(&tdev->bdev, &tdfx_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager, 0);
	if (ret)
		return ret;

	ret = ttm_range_man_init(&tdev->bdev, TTM_PL_VRAM, false,
				 tdev->vram_size >> PAGE_SHIFT);
	if (ret)
		goto err_dev;
	if (tdev->tmu_size[0]) {
		ret = ttm_range_man_init(&tdev->bdev, TDFX_PL_TMU0, false,
					 tdev->tmu_size[0] >> PAGE_SHIFT);
		if (ret)
			goto err_vram;
	}
	if (tdev->tmu_size[1]) {
		ret = ttm_range_man_init(&tdev->bdev, TDFX_PL_TMU1, false,
					 tdev->tmu_size[1] >> PAGE_SHIFT);
		if (ret)
			goto err_tmu0;
	}
	return 0;

err_tmu0:
	if (tdev->tmu_size[0])
		ttm_range_man_fini(&tdev->bdev, TDFX_PL_TMU0);
err_vram:
	ttm_range_man_fini(&tdev->bdev, TTM_PL_VRAM);
err_dev:
	ttm_device_fini(&tdev->bdev);
	return ret;
}

void tdfx_ttm_fini(struct tdfx_device *tdev)
{
	if (tdev->tmu_size[1])
		ttm_range_man_fini(&tdev->bdev, TDFX_PL_TMU1);
	if (tdev->tmu_size[0])
		ttm_range_man_fini(&tdev->bdev, TDFX_PL_TMU0);
	ttm_range_man_fini(&tdev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&tdev->bdev);
}

/* ================================================================
 * Buffer objects
 */

static void tdfx_bo_unpin(struct tdfx_bo *bo)
{
	ttm_bo_reserve(&bo->tbo, false, false, NULL);
	ttm_bo_unpin(&bo->tbo);
	ttm_bo_unreserve(&bo->tbo);
	atomic64_sub(bo->tbo.base.size, &bdev_to_tdfx(bo->tbo.bdev)->pinned_size);
}

/* Scanout buffers of the display driver are pinned until freed */
static void tdfx_gem_free(struct drm_gem_object *gem)
{
	struct tdfx_bo *bo = to_tdfx_bo(gem);

	if (bo->tbo.pin_count)
		tdfx_bo_unpin(bo);
	ttm_bo_fini(&bo->tbo);
}

static const struct drm_gem_object_funcs tdfx_gem_funcs = {
	.free = tdfx_gem_free,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
};

static void tdfx_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct tdfx_bo *bo = ttm_to_tdfx_bo(tbo);

	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

void tdfx_bo_placement(struct tdfx_bo *bo, u32 domain)
{
	struct tdfx_device *tdev = bdev_to_tdfx(bo->tbo.bdev);

	memset(bo->place, 0, sizeof(bo->place));
	bo->placement.num_placement = 1;
	bo->placement.placement = bo->place;

	/* A Voodoo2 texture stays inside one 2 MB bank of its TMU */
	if (domain == TDFX_GEM_DOMAIN_TMU0 || domain == TDFX_GEM_DOMAIN_TMU1) {
		u32 t = domain == TDFX_GEM_DOMAIN_TMU1;
		u32 banks = DIV_ROUND_UP(tdev->tmu_size[t], CVG_BANK_SIZE), i;

		for (i = 0; i < banks; i++) {
			bo->place[i].mem_type = t ? TDFX_PL_TMU1 : TDFX_PL_TMU0;
			bo->place[i].fpfn = i * (CVG_BANK_SIZE >> PAGE_SHIFT);
			bo->place[i].lpfn = min(tdev->tmu_size[t], (i + 1) * CVG_BANK_SIZE) >>
					    PAGE_SHIFT;
		}
		bo->placement.num_placement = banks;
		return;
	}

	bo->place[0].mem_type = domain == TDFX_GEM_DOMAIN_VRAM ?
		TTM_PL_VRAM : TTM_PL_SYSTEM;
	if (domain == TDFX_GEM_DOMAIN_VRAM && bo->topdown)
		bo->place[0].flags = TTM_PL_FLAG_TOPDOWN;
}

int tdfx_bo_create(struct tdfx_device *tdev, u64 size, u32 domain,
		   struct tdfx_bo **pbo)
{
	struct drm_gem_object *gem;
	struct tdfx_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (domain == TDFX_GEM_DOMAIN_TMU0 || domain == TDFX_GEM_DOMAIN_TMU1) {
		u32 t = domain == TDFX_GEM_DOMAIN_TMU1;

		if (!size || size > min_t(u64, tdev->tmu_size[t], CVG_BANK_SIZE))
			return -EINVAL;
	} else if (!size || size > tdev->vram_size) {
		return -EINVAL;
	}

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &tdfx_gem_funcs;
	ret = drm_gem_object_init(&tdev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* Created in system memory, moved into VRAM on first GPU use; Voodoo2
	 * textures are placed in their TMU at once, a full one fails here
	 */
	bo->domain = domain;
	bo->tbo.bdev = &tdev->bdev;
	tdfx_bo_placement(bo, (domain == TDFX_GEM_DOMAIN_TMU0 ||
			       domain == TDFX_GEM_DOMAIN_TMU1) ? domain :
			  TDFX_GEM_DOMAIN_SYSTEM);

	/* On failure tdfx_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&tdev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, true, NULL, NULL,
				   tdfx_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

/* Pinned at the start (scanout, console) or the end (ring) of video memory */
int tdfx_bo_create_pinned(struct tdfx_device *tdev, u64 size, bool top,
			  struct tdfx_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct tdfx_bo *bo;
	int ret;

	ret = tdfx_bo_create(tdev, size, TDFX_GEM_DOMAIN_VRAM, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	tdfx_bo_placement(bo, TDFX_GEM_DOMAIN_VRAM);
	if (top) {
		bo->place[0].flags = TTM_PL_FLAG_TOPDOWN;
	} else {
		bo->place[0].fpfn = 0;
		bo->place[0].lpfn = bo->tbo.base.size >> PAGE_SHIFT;
	}
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret) {
		ttm_bo_pin(&bo->tbo);
		atomic64_add(bo->tbo.base.size, &tdev->pinned_size);
	}
	tdfx_bo_placement(bo, TDFX_GEM_DOMAIN_VRAM);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

void tdfx_bo_put(struct tdfx_bo *bo)
{
	if (!bo)
		return;
	if (bo->tbo.pin_count)
		tdfx_bo_unpin(bo);
	drm_gem_object_put(&bo->tbo.base);
}

/* ================================================================
 * Reserved scanout / console area
 */

/* Video memory used by the current desktop, at least TDFX_MIN_RESERVE */
static u64 tdfx_console_size(struct tdfx_device *tdev)
{
	u32 vidcfg = TDFX_READ(TDFX_VIDPROCCFG);
	u32 screen = TDFX_READ(TDFX_VIDSCREENSIZE);
	u32 start = TDFX_READ(TDFX_VIDDESKSTART) & 0xffffff;
	u32 stride = TDFX_READ(TDFX_VIDDESKSTRIDE) & 0x7fff;
	u32 height = (screen >> 12) & 0xfff;
	u64 size = TDFX_MIN_RESERVE;

	if (vidcfg & TDFX_VIDCFG_DESK_ENABLE) {
		/* Tiled desktops have the stride in 128 byte wide tiles */
		if (vidcfg & TDFX_VIDCFG_DESK_TILED)
			stride = (stride & 0x7f) * 128;
		size = max_t(u64, size, (u64)start + (u64)stride * (height + 32));
	}
	return min_t(u64, PAGE_ALIGN(size), tdev->vram_size / 2);
}

int tdfx_reserve_console(struct tdfx_device *tdev)
{
	u64 size = tdfx_console_size(tdev);
	int ret;

	ret = tdfx_bo_create_pinned(tdev, size, false, &tdev->reserve_bo);
	if (ret) {
		drm_err(&tdev->drm, "failed to reserve console memory: %d\n",
			ret);
		return ret;
	}
	tdev->reserve_owner = NULL;
	drm_info(&tdev->drm, "reserved %llu KiB video memory for the display\n",
		 size >> 10);
	return 0;
}

/* Called with submit_lock held */
static void tdfx_reserve_release(struct tdfx_device *tdev)
{
	if (!tdev->reserve_bo)
		return;
	tdfx_bo_put(tdev->reserve_bo);
	tdev->reserve_bo = NULL;
	tdev->reserve_owner = NULL;
}

int tdfx_fb_reserve_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct tdfx_device *tdev = to_tdfx_device(dev);
	struct drm_tdfx_fb_reserve *args = data;
	struct tdfx_bo *bo;
	u32 handle;
	int ret;

	if (args->pad || args->size > tdev->vram_size)
		return -EINVAL;

	mutex_lock(&tdev->submit_lock);

	if (tdev->reserve_owner && tdev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	tdfx_reserve_release(tdev);

	if (!args->size) {
		ret = tdfx_reserve_console(tdev);
		args->handle = 0;
		goto out;
	}

	/* Texture base addresses rely on a minimum reservation */
	ret = tdfx_bo_create_pinned(tdev, max_t(u64, args->size, TDFX_MIN_RESERVE),
				    false, &bo);
	if (ret) {
		tdfx_reserve_console(tdev);
		goto out;
	}

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &handle);
	if (ret) {
		tdfx_bo_put(bo);
		tdfx_reserve_console(tdev);
		goto out;
	}

	bo->scanout = true;
	tdev->reserve_bo = bo;
	tdev->reserve_owner = file_priv;
	args->handle = handle;
out:
	mutex_unlock(&tdev->submit_lock);
	return ret;
}

void tdfx_reserve_file_close(struct tdfx_device *tdev,
			     struct drm_file *file_priv)
{
	mutex_lock(&tdev->submit_lock);
	if (tdev->reserve_owner == file_priv) {
		tdfx_reserve_release(tdev);
		tdfx_reserve_console(tdev);
	}
	mutex_unlock(&tdev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int tdfx_gem_create_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct tdfx_device *tdev = to_tdfx_device(dev);
	struct drm_tdfx_gem_create *args = data;
	struct tdfx_bo *bo;
	int ret;

	if (args->flags & ~(TDFX_GEM_DOMAIN_SYSTEM | TDFX_GEM_SCANOUT |
			    TDFX_GEM_TOPDOWN | TDFX_GEM_DOMAIN_TMU0 |
			    TDFX_GEM_DOMAIN_TMU1))
		return -EINVAL;

	/* Voodoo2: system staging memory or the texture memory of one TMU */
	if (tdfx_is_cvg(tdev)) {
		u32 domain = args->flags;

		if ((domain != TDFX_GEM_DOMAIN_SYSTEM && domain != TDFX_GEM_DOMAIN_TMU0 &&
		     domain != TDFX_GEM_DOMAIN_TMU1) ||
		    (domain == TDFX_GEM_DOMAIN_TMU1 && !tdev->tmu_size[1]))
			return -EINVAL;
		ret = tdfx_bo_create(tdev, args->size, domain, &bo);
		if (ret)
			return ret;
		ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
		drm_gem_object_put(&bo->tbo.base);
		return ret;
	}
	if (args->flags & (TDFX_GEM_DOMAIN_TMU0 | TDFX_GEM_DOMAIN_TMU1))
		return -EINVAL;

	/* Images the display driver shows stay in video memory */
	if (args->flags & TDFX_GEM_SCANOUT) {
		if (args->flags & TDFX_GEM_DOMAIN_SYSTEM)
			return -EINVAL;
		if (!drm_is_current_master(file_priv))
			return -EACCES;
		ret = tdfx_bo_create_pinned(tdev, args->size, true, &bo);
		if (ret)
			return ret;
		bo->scanout = true;
	} else {
		ret = tdfx_bo_create(tdev, args->size,
				     args->flags & TDFX_GEM_DOMAIN_SYSTEM, &bo);
		if (ret)
			return ret;
		bo->topdown = !!(args->flags & TDFX_GEM_TOPDOWN);
	}

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int tdfx_gem_mmap_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct drm_tdfx_gem_mmap *args = data;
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

int tdfx_gem_wait_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct drm_tdfx_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(TDFX_GEM_WAIT_NOWAIT | TDFX_GEM_WAIT_READ))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with GPU writes */
	usage = (args->flags & TDFX_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
						     DMA_RESV_USAGE_READ;

	if (args->flags & TDFX_GEM_WAIT_NOWAIT) {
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
