// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Video memory management for the mach64 driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "mach64_drv.h"

/* ================================================================
 * TTM device
 */

static struct ttm_tt *mach64_ttm_tt_create(struct ttm_buffer_object *bo,
					   u32 page_flags)
{
	struct ttm_tt *tt;

#if IS_ENABLED(CONFIG_AGP)
	struct mach64_device *mdev = bdev_to_mach64(bo->bdev);

	if (mdev->agp_tt_pages)
		return ttm_agp_tt_create(bo, mdev->agp_bridge, page_flags);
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

static void mach64_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
#if IS_ENABLED(CONFIG_AGP)
	if (bdev_to_mach64(bdev)->agp_tt_pages) {
		ttm_agp_destroy(tt);
		return;
	}
#endif
	ttm_tt_fini(tt);
	kfree(tt);
}

static void mach64_evict_flags(struct ttm_buffer_object *bo,
			       struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

#if IS_ENABLED(CONFIG_AGP)
/* The first unbind keeps the agp_memory, only a released one binds anew */
static void mach64_agp_tt_release(struct ttm_tt *tt)
{
	while (ttm_agp_is_bound(tt))
		ttm_agp_unbind(tt);
}
#endif

static int mach64_bo_move_mem(struct ttm_buffer_object *bo, bool evict,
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
		mach64_agp_tt_release(bo->ttm);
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
		mach64_agp_tt_release(bo->ttm);
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}
	if (old_mem->mem_type == TTM_PL_TT) {
		ret = ttm_bo_move_memcpy(bo, ctx, new_mem);
		if (!ret)
			mach64_agp_tt_release(bo->ttm);
		return ret;
	}
#endif
	return ttm_bo_move_memcpy(bo, ctx, new_mem);
}

static int mach64_bo_move(struct ttm_buffer_object *bo, bool evict,
			  struct ttm_operation_ctx *ctx,
			  struct ttm_resource *new_mem,
			  struct ttm_place *hop)
{
	struct mach64_stats *st = &bdev_to_mach64(bo->bdev)->stats;
	u32 from = bo->resource ? bo->resource->mem_type : TTM_PL_SYSTEM;
	u32 to = new_mem->mem_type;
	ktime_t t0 = ktime_get();
	int ret;

	ret = mach64_bo_move_mem(bo, evict, ctx, new_mem, hop);
	if (!ret && from <= TTM_PL_VRAM && to <= TTM_PL_VRAM) {
		atomic64_inc(&st->moves[from][to]);
		atomic64_add(new_mem->size, &st->move_bytes[from][to]);
		atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)), &st->move_ns);
	}
	return ret;
}

static int mach64_io_mem_reserve(struct ttm_device *bdev, struct ttm_resource *mem)
{
	struct mach64_device *mdev = bdev_to_mach64(bdev);

	switch (mem->mem_type) {
	case TTM_PL_SYSTEM:
	case TTM_PL_TT:		/* CPU access through the pages */
		break;
	case TTM_PL_VRAM:
		mem->bus.offset = (mem->start << PAGE_SHIFT) + mdev->fb_base;
		mem->bus.is_iomem = true;
		mem->bus.caching = ttm_write_combined;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct ttm_device_funcs mach64_ttm_funcs = {
	.ttm_tt_create = mach64_ttm_tt_create,
	.ttm_tt_destroy = mach64_ttm_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = mach64_evict_flags,
	.move = mach64_bo_move,
	.io_mem_reserve = mach64_io_mem_reserve,
};

int mach64_ttm_init(struct mach64_device *mdev)
{
	struct drm_device *dev = &mdev->drm;
	int ret;

	ret = ttm_device_init(&mdev->bdev, &mach64_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager, 0);
	if (ret)
		return ret;

	ret = ttm_range_man_init(&mdev->bdev, TTM_PL_VRAM, false,
				 mdev->vram_size >> PAGE_SHIFT);
	if (ret)
		goto err_device;

	ret = mach64_agp_ttm_init(mdev);
	if (ret)
		goto err_vram;
	return 0;

err_vram:
	ttm_range_man_fini(&mdev->bdev, TTM_PL_VRAM);
err_device:
	ttm_device_fini(&mdev->bdev);
	return ret;
}

void mach64_ttm_fini(struct mach64_device *mdev)
{
	mach64_agp_ttm_fini(mdev);
	ttm_range_man_fini(&mdev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&mdev->bdev);
}

/* Byte swapping of CPU accesses through the little-endian aperture, in bytes */
u32 mach64_aperture_swap(struct mach64_device *mdev)
{
	u32 endian = (MACH64_READ(MACH64_MEM_CNTL) &
		      MACH64_MEM_LOWER_APER_ENDIAN_MASK) >>
		     MACH64_MEM_LOWER_APER_ENDIAN_SHIFT;

	/* Byte, word or long endian */
	return endian ? 2 << (endian - 1) : 0;
}

bool mach64_agp_textures(struct mach64_device *mdev)
{
	return mdev->agp_tt_pages && !mach64_aperture_swap(mdev);
}

/* ================================================================
 * Buffer objects
 */

static void mach64_gem_free(struct drm_gem_object *gem)
{
	ttm_bo_fini(&to_mach64_bo(gem)->tbo);
}

/* Video memory buffers only, pinned there while an importer is attached */
static struct dma_buf *mach64_gem_prime_export(struct drm_gem_object *gem, int flags)
{
	if (to_mach64_bo(gem)->domain != MACH64_GEM_DOMAIN_VRAM)
		return ERR_PTR(-EINVAL);
	return drm_ttm_vram_prime_export(gem, flags);
}

static const struct drm_gem_object_funcs mach64_gem_funcs = {
	.free = mach64_gem_free,
	.export = mach64_gem_prime_export,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
};

static void mach64_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct mach64_bo *bo = ttm_to_mach64_bo(tbo);

	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

void mach64_bo_placement(struct mach64_bo *bo, u32 domain)
{
	memset(bo->places, 0, sizeof(bo->places));
	bo->places[0].mem_type = domain == MACH64_GEM_DOMAIN_VRAM ?
		TTM_PL_VRAM : TTM_PL_SYSTEM;
	bo->placement.num_placement = 1;
	bo->placement.placement = bo->places;
}

/* Textures may also be fetched from AGP memory.  With aperture byte swapping
 * the CPU view of VRAM and AGP would differ, so AGP is skipped then.  Both
 * textures of a draw must share the memory, agp_only moves one to AGP.
 */
void mach64_bo_placement_texture(struct mach64_bo *bo, bool agp_only)
{
	struct mach64_device *mdev = bdev_to_mach64(bo->tbo.bdev);

	mach64_bo_placement(bo, MACH64_GEM_DOMAIN_VRAM);
	if (!mach64_agp_textures(mdev))
		return;
	if (agp_only) {
		bo->places[0].mem_type = TTM_PL_TT;
	} else {
		bo->places[1].mem_type = TTM_PL_TT;
		bo->placement.num_placement = 2;
	}
}

int mach64_bo_create(struct mach64_device *mdev, u64 size, u32 domain,
		     struct mach64_bo **pbo)
{
	struct drm_gem_object *gem;
	struct mach64_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size || size > mdev->vram_size)
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &mach64_gem_funcs;
	ret = drm_gem_object_init(&mdev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* Created in system memory, moved into VRAM on first GPU use */
	bo->domain = domain;
	bo->tbo.bdev = &mdev->bdev;
	mach64_bo_placement(bo, MACH64_GEM_DOMAIN_SYSTEM);

	/* On failure mach64_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&mdev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, true, NULL, NULL,
				   mach64_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

/* Pinned at the start of video memory, used for scanout or console */
int mach64_bo_create_pinned(struct mach64_device *mdev, u64 size,
			    struct mach64_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct mach64_bo *bo;
	int ret;

	ret = mach64_bo_create(mdev, size, MACH64_GEM_DOMAIN_VRAM, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	mach64_bo_placement(bo, MACH64_GEM_DOMAIN_VRAM);
	bo->places[0].fpfn = 0;
	bo->places[0].lpfn = bo->tbo.base.size >> PAGE_SHIFT;
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	mach64_bo_placement(bo, MACH64_GEM_DOMAIN_VRAM);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

void mach64_bo_put(struct mach64_bo *bo)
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
static u64 mach64_console_size(struct mach64_device *mdev)
{
	static const u8 bpp[8] = { 0, 4, 8, 16, 16, 24, 32, 0 };
	u64 size = SZ_256K;
	u32 gen, off_pitch, vdisplay, depth;

	gen = MACH64_READ(MACH64_CRTC_GEN_CNTL);
	if (!(gen & MACH64_CRTC_EXT_DISP_EN))
		return size;

	depth = bpp[(gen & MACH64_CRTC_PIX_WIDTH_MASK) >>
		    MACH64_CRTC_PIX_WIDTH_SHIFT];
	off_pitch = MACH64_READ(MACH64_CRTC_OFF_PITCH);
	vdisplay = ((MACH64_READ(MACH64_CRTC_V_TOTAL_DISP) &
		     MACH64_CRTC_V_DISP_MASK) >> MACH64_CRTC_V_DISP_SHIFT) + 1;

	/* Offset in 8 byte, pitch in 8 pixel units */
	size = max_t(u64, size, (u64)(off_pitch & MACH64_CRTC_OFFSET_MASK) * 8 +
		     (u64)(off_pitch >> MACH64_CRTC_PITCH_SHIFT) * depth *
		     vdisplay);
	return min_t(u64, PAGE_ALIGN(size), mdev->vram_size / 2);
}

int mach64_reserve_console(struct mach64_device *mdev)
{
	u64 size = mach64_console_size(mdev);
	int ret;

	ret = mach64_bo_create_pinned(mdev, size, &mdev->reserve_bo);
	if (ret) {
		drm_err(&mdev->drm, "failed to reserve console memory: %d\n",
			ret);
		return ret;
	}
	mdev->reserve_owner = NULL;
	drm_info(&mdev->drm, "reserved %llu KiB video memory for the display\n",
		 size >> 10);
	return 0;
}

/* Called with submit_lock held */
static void mach64_reserve_release(struct mach64_device *mdev)
{
	if (!mdev->reserve_bo)
		return;
	mach64_bo_put(mdev->reserve_bo);
	mdev->reserve_bo = NULL;
	mdev->reserve_owner = NULL;
}

int mach64_fb_reserve_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv)
{
	struct mach64_device *mdev = to_mach64_device(dev);
	struct drm_mach64_fb_reserve *args = data;
	struct mach64_bo *bo;
	u32 handle;
	int ret;

	if (args->pad || args->size > mdev->vram_size)
		return -EINVAL;

	mutex_lock(&mdev->submit_lock);

	if (mdev->reserve_owner && mdev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	mach64_reserve_release(mdev);

	if (!args->size) {
		ret = mach64_reserve_console(mdev);
		args->handle = 0;
		goto out;
	}

	ret = mach64_bo_create_pinned(mdev, args->size, &bo);
	if (ret) {
		mach64_reserve_console(mdev);
		goto out;
	}

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &handle);
	if (ret) {
		mach64_bo_put(bo);
		mach64_reserve_console(mdev);
		goto out;
	}

	mdev->reserve_bo = bo;
	mdev->reserve_owner = file_priv;
	args->handle = handle;
out:
	mutex_unlock(&mdev->submit_lock);
	return ret;
}

void mach64_reserve_file_close(struct mach64_device *mdev, struct drm_file *file_priv)
{
	mutex_lock(&mdev->submit_lock);
	if (mdev->reserve_owner == file_priv) {
		mach64_reserve_release(mdev);
		mach64_reserve_console(mdev);
	}
	mutex_unlock(&mdev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int mach64_gem_create_ioctl(struct drm_device *dev, void *data,
			    struct drm_file *file_priv)
{
	struct mach64_device *mdev = to_mach64_device(dev);
	struct drm_mach64_gem_create *args = data;
	struct mach64_bo *bo;
	int ret;

	if (args->flags & ~MACH64_GEM_DOMAIN_SYSTEM)
		return -EINVAL;

	ret = mach64_bo_create(mdev, args->size, args->flags, &bo);
	if (ret)
		return ret;

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int mach64_gem_mmap_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct drm_mach64_gem_mmap *args = data;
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

int mach64_gem_wait_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct drm_mach64_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(MACH64_GEM_WAIT_NOWAIT | MACH64_GEM_WAIT_READ))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with GPU writes */
	usage = (args->flags & MACH64_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
						    DMA_RESV_USAGE_READ;

	if (args->flags & MACH64_GEM_WAIT_NOWAIT) {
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

	/* CPU reads through the aperture may hit the engine's read-back cache
	 * holding data from before the last drawing
	 */
	if (!ret) {
		struct mach64_device *mdev = to_mach64_device(dev);
		unsigned long flags;

		spin_lock_irqsave(&mdev->hw_lock, flags);
		MACH64_WRITE(MACH64_MEM_BUF_CNTL, MACH64_READ(MACH64_MEM_BUF_CNTL) |
			     MACH64_INVALIDATE_RB_CACHE);
		spin_unlock_irqrestore(&mdev->hw_lock, flags);
	}

	drm_gem_object_put(gem);
	return ret;
}
