// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Video memory management for the VIA UniChrome driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "via_drv.h"

/* ================================================================
 * TTM device
 */

static struct ttm_tt *via_ttm_tt_create(struct ttm_buffer_object *bo,
					u32 page_flags)
{
	struct via_device *vdev = bdev_to_via(bo->bdev);
	struct ttm_tt *tt;

#if IS_ENABLED(CONFIG_AGP)
	if (vdev->agp_mem)
		return ttm_agp_tt_create(bo, vdev->agp_bridge, page_flags);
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

static void via_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
#if IS_ENABLED(CONFIG_AGP)
	if (bdev_to_via(bdev)->agp_mem) {
		ttm_agp_destroy(tt);
		return;
	}
#endif
	ttm_tt_fini(tt);
	kfree(tt);
}

static void via_evict_flags(struct ttm_buffer_object *bo,
			    struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

#if IS_ENABLED(CONFIG_AGP)
/* The first unbind keeps the agp_memory, only a released one binds anew */
static void via_agp_tt_release(struct ttm_tt *tt)
{
	while (ttm_agp_is_bound(tt))
		ttm_agp_unbind(tt);
}
#endif

static int via_bo_move_mem(struct ttm_buffer_object *bo, bool evict,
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
		via_agp_tt_release(bo->ttm);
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
		via_agp_tt_release(bo->ttm);
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}
	if (old_mem->mem_type == TTM_PL_TT) {
		ret = ttm_bo_move_memcpy(bo, ctx, new_mem);
		if (!ret)
			via_agp_tt_release(bo->ttm);
		return ret;
	}
#endif
	return ttm_bo_move_memcpy(bo, ctx, new_mem);
}

static int via_bo_move(struct ttm_buffer_object *bo, bool evict,
		       struct ttm_operation_ctx *ctx,
		       struct ttm_resource *new_mem,
		       struct ttm_place *hop)
{
	struct via_stats *st = &bdev_to_via(bo->bdev)->stats;
	u32 from = bo->resource ? bo->resource->mem_type : TTM_PL_SYSTEM;
	u32 to = new_mem->mem_type;
	ktime_t t0 = ktime_get();
	int ret;

	ret = via_bo_move_mem(bo, evict, ctx, new_mem, hop);
	if (!ret && from <= TTM_PL_VRAM && to <= TTM_PL_VRAM) {
		s64 ns = ktime_to_ns(ktime_sub(ktime_get(), t0));

		atomic64_inc(&st->moves[from][to]);
		atomic64_add(new_mem->size, &st->move_bytes[from][to]);
		atomic64_add(ns, &st->move_ns);
		if (evict)
			atomic64_inc(&st->evictions);
	}
	return ret;
}

static int via_io_mem_reserve(struct ttm_device *bdev, struct ttm_resource *mem)
{
	struct via_device *vdev = bdev_to_via(bdev);

	switch (mem->mem_type) {
	case TTM_PL_SYSTEM:
	case TTM_PL_TT:		/* CPU access through the pages */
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

static const struct ttm_device_funcs via_ttm_funcs = {
	.ttm_tt_create = via_ttm_tt_create,
	.ttm_tt_destroy = via_ttm_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = via_evict_flags,
	.move = via_bo_move,
	.io_mem_reserve = via_io_mem_reserve,
};

int via_ttm_init(struct via_device *vdev)
{
	struct drm_device *dev = &vdev->drm;
	int ret;

	ret = ttm_device_init(&vdev->bdev, &via_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager, 0);
	if (ret)
		return ret;

	ret = ttm_range_man_init(&vdev->bdev, TTM_PL_VRAM, false,
				 vdev->vram_size >> PAGE_SHIFT);
	if (ret)
		goto err_device;

	ret = via_agp_ttm_init(vdev);
	if (ret)
		goto err_vram;
	return 0;

err_vram:
	ttm_range_man_fini(&vdev->bdev, TTM_PL_VRAM);
err_device:
	ttm_device_fini(&vdev->bdev);
	return ret;
}

void via_ttm_fini(struct via_device *vdev)
{
	via_agp_ttm_fini(vdev);
	ttm_range_man_fini(&vdev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&vdev->bdev);
}

/* ================================================================
 * Buffer objects
 */

static void via_gem_free(struct drm_gem_object *gem)
{
	ttm_bo_fini(&to_via_bo(gem)->tbo);
}

static const struct drm_gem_object_funcs via_gem_funcs = {
	.free = via_gem_free,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
};

static void via_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct via_bo *bo = ttm_to_via_bo(tbo);

	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

void via_bo_placement(struct via_bo *bo, u32 domain)
{
	memset(bo->places, 0, sizeof(bo->places));
	bo->places[0].mem_type = domain == VIA_GEM_DOMAIN_VRAM ?
		TTM_PL_VRAM : TTM_PL_SYSTEM;
	bo->placement.num_placement = 1;
	bo->placement.placement = bo->places;
}

/* Textures may also be fetched from AGP memory */
void via_bo_placement_texture(struct via_bo *bo)
{
	struct via_device *vdev = bdev_to_via(bo->tbo.bdev);

	via_bo_placement(bo, VIA_GEM_DOMAIN_VRAM);
	if (vdev->agp_mem) {
		bo->places[1].mem_type = TTM_PL_TT;
		bo->placement.num_placement = 2;
	}
}

int via_bo_create(struct via_device *vdev, u64 size, u32 domain,
		  struct via_bo **pbo)
{
	struct drm_gem_object *gem;
	struct via_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size || size > vdev->vram_size)
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &via_gem_funcs;
	ret = drm_gem_object_init(&vdev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* Created in system memory, moved into VRAM on first GPU use */
	bo->domain = domain;
	bo->tbo.bdev = &vdev->bdev;
	via_bo_placement(bo, VIA_GEM_DOMAIN_SYSTEM);

	/* On failure via_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&vdev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, true, NULL, NULL,
				   via_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

/* Pinned at the start of video memory for scanout or console, else at the top */
int via_bo_create_pinned(struct via_device *vdev, u64 size, bool at_start,
			 struct via_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct via_bo *bo;
	int ret;

	ret = via_bo_create(vdev, size, VIA_GEM_DOMAIN_VRAM, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	via_bo_placement(bo, VIA_GEM_DOMAIN_VRAM);
	if (at_start)
		bo->places[0].lpfn = bo->tbo.base.size >> PAGE_SHIFT;
	else
		bo->places[0].flags = TTM_PL_FLAG_TOPDOWN;
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	via_bo_placement(bo, VIA_GEM_DOMAIN_VRAM);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

void via_bo_put(struct via_bo *bo)
{
	if (bo->tbo.pin_count) {
		ttm_bo_reserve(&bo->tbo, false, false, NULL);
		ttm_bo_unpin(&bo->tbo);
		ttm_bo_unreserve(&bo->tbo);
	}
	drm_gem_object_put(&bo->tbo.base);
}

/* ================================================================
 * Fence page: breadcrumb of the batches and dummy texture image
 */

int via_fence_page_init(struct via_device *vdev)
{
	int ret;

	ret = via_bo_create_pinned(vdev, VIA_FENCE_PAGE, false, &vdev->fence_bo);
	if (ret)
		return ret;

	vdev->fence_addr = via_bo_vram_offset(vdev->fence_bo);
	vdev->fence_map = ioremap(vdev->fb_base + vdev->fence_addr,
				  VIA_FENCE_PAGE);
	if (!vdev->fence_map) {
		via_bo_put(vdev->fence_bo);
		vdev->fence_bo = NULL;
		return -ENOMEM;
	}
	memset_io(vdev->fence_map, 0, VIA_FENCE_PAGE);
	return 0;
}

void via_fence_page_fini(struct via_device *vdev)
{
	if (vdev->fence_map)
		iounmap(vdev->fence_map);
	vdev->fence_map = NULL;
	if (vdev->fence_bo)
		via_bo_put(vdev->fence_bo);
	vdev->fence_bo = NULL;
}

/* ================================================================
 * Reserved scanout / console area
 */

static u8 via_vga_read(struct via_device *vdev, u32 index, u8 reg)
{
	VIA_WRITE8(index, reg);
	return VIA_READ8(index + 1);
}

/*
 * Video memory scanned out by the primary display, at least the VGA planes.
 * The IGA1 start address is in units of 2 bytes, the offset of 8 bytes; the
 * extended registers are read with the extended I/O space unlocked.
 */
static u64 via_console_size(struct via_device *vdev)
{
	u64 size = SZ_256K;
	u32 start, offset, vdisplay;
	u8 sr10, cr07, cr35;

	sr10 = via_vga_read(vdev, VIA_SEQ_INDEX, 0x10);
	VIA_WRITE8(VIA_SEQ_DATA, sr10 | 0x01);

	cr07 = via_vga_read(vdev, VIA_CRTC_INDEX, 0x07);
	cr35 = via_vga_read(vdev, VIA_CRTC_INDEX, 0x35);
	vdisplay = via_vga_read(vdev, VIA_CRTC_INDEX, 0x12) |
		   ((cr07 & 0x02) << 7) | ((cr07 & 0x40) << 3) |
		   ((cr35 & 0x04) << 8);
	vdisplay += 1;
	offset = via_vga_read(vdev, VIA_CRTC_INDEX, 0x13) |
		 (((cr35 >> 5) & 0x7) << 8);
	start = via_vga_read(vdev, VIA_CRTC_INDEX, 0x0d) |
		(via_vga_read(vdev, VIA_CRTC_INDEX, 0x0c) << 8) |
		(via_vga_read(vdev, VIA_CRTC_INDEX, 0x34) << 16);
	if (vdev->chip_id != 0x3122 && vdev->chip_id != 0x3022)
		start |= (via_vga_read(vdev, VIA_CRTC_INDEX, 0x48) & 0x1f) << 24;

	VIA_WRITE8(VIA_SEQ_INDEX, 0x10);
	VIA_WRITE8(VIA_SEQ_DATA, sr10);

	size = max_t(u64, size, (u64)start * 2 + (u64)offset * 8 * vdisplay);
	return min_t(u64, PAGE_ALIGN(size), vdev->vram_size / 2);
}

int via_reserve_console(struct via_device *vdev)
{
	u64 size = via_console_size(vdev);
	int ret;

	ret = via_bo_create_pinned(vdev, size, true, &vdev->reserve_bo);
	if (ret) {
		drm_err(&vdev->drm, "failed to reserve console memory: %d\n",
			ret);
		return ret;
	}
	vdev->reserve_owner = NULL;
	drm_info(&vdev->drm, "reserved %llu KiB video memory for the display\n",
		 size >> 10);
	return 0;
}

/* Called with submit_lock held */
static void via_reserve_release(struct via_device *vdev)
{
	if (!vdev->reserve_bo)
		return;
	via_bo_put(vdev->reserve_bo);
	vdev->reserve_bo = NULL;
	vdev->reserve_owner = NULL;
}

int via_fb_reserve_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct via_device *vdev = to_via_device(dev);
	struct drm_via_fb_reserve *args = data;
	struct via_bo *bo;
	u32 handle;
	int ret;

	if (args->pad || args->size > vdev->vram_size)
		return -EINVAL;

	mutex_lock(&vdev->submit_lock);

	if (vdev->reserve_owner && vdev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	via_reserve_release(vdev);

	if (!args->size) {
		ret = via_reserve_console(vdev);
		args->handle = 0;
		goto out;
	}

	ret = via_bo_create_pinned(vdev, args->size, true, &bo);
	if (ret) {
		via_reserve_console(vdev);
		goto out;
	}

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &handle);
	if (ret) {
		via_bo_put(bo);
		via_reserve_console(vdev);
		goto out;
	}

	vdev->reserve_bo = bo;
	vdev->reserve_owner = file_priv;
	args->handle = handle;
out:
	mutex_unlock(&vdev->submit_lock);
	return ret;
}

void via_reserve_file_close(struct via_device *vdev, struct drm_file *file_priv)
{
	mutex_lock(&vdev->submit_lock);
	if (vdev->reserve_owner == file_priv) {
		if (!via_wait_idle_locked(vdev))
			via_disable_vq(vdev);
		via_reserve_release(vdev);
		via_reserve_console(vdev);
	}
	mutex_unlock(&vdev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int via_gem_create_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct via_device *vdev = to_via_device(dev);
	struct drm_via_gem_create *args = data;
	struct via_bo *bo;
	int ret;

	if (args->flags & ~VIA_GEM_DOMAIN_SYSTEM)
		return -EINVAL;

	ret = via_bo_create(vdev, args->size, args->flags, &bo);
	if (ret)
		return ret;

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int via_gem_mmap_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv)
{
	struct drm_via_gem_mmap *args = data;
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

int via_gem_wait_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv)
{
	struct drm_via_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(VIA_GEM_WAIT_NOWAIT | VIA_GEM_WAIT_READ))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with GPU writes */
	usage = (args->flags & VIA_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
						    DMA_RESV_USAGE_READ;

	if (args->flags & VIA_GEM_WAIT_NOWAIT) {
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
