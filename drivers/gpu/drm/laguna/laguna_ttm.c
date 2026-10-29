// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Video, AGP and PCI pool memory management of the CL-GD5465 (Laguna3D)
 * render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-mapping.h>
#include <linux/dma-resv.h>
#include <linux/module.h>
#include <linux/slab.h>

#include <drm/drm_drv.h>
#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "laguna_drv.h"

static int lg_agpmode = 1;
module_param_named(agpmode, lg_agpmode, int, 0444);
MODULE_PARM_DESC(agpmode, "AGP mode for textures (0 = off, 1 = default, 2)");

static int lg_pool_kb = 4096;
module_param_named(pool_kb, lg_pool_kb, int, 0444);
MODULE_PARM_DESC(pool_kb, "PCI memory for textures without AGP in KiB (0 = none, default 4096)");

/* ================================================================
 * AGP aperture: the engine reads linear textures at a bus address
 */

#if IS_ENABLED(CONFIG_AGP)

static void lg_agp_init(struct lg_device *ldev)
{
	struct pci_dev *pdev = to_pci_dev(ldev->drm.dev);
	struct agp_kern_info info;
	u32 rates;
	int ret;

	u8 cap = pci_find_capability(pdev, PCI_CAP_ID_AGP);
	u32 status = 0;

	if (!lg_agpmode || !cap)
		return;

	/* A card without rates in its status would leave the bridge's rate */
	pci_read_config_dword(pdev, cap + PCI_AGP_STATUS, &status);
	if (!(status & (PCI_AGP_STATUS_RATE1 | PCI_AGP_STATUS_RATE2 |
			PCI_AGP_STATUS_RATE4))) {
		drm_info(&ldev->drm, "card reports no AGP rate (status 0x%08x), AGP off\n",
			 status);
		return;
	}

	ldev->agp_bridge = agp_backend_acquire(pdev);
	if (!ldev->agp_bridge) {
		drm_info(&ldev->drm, "AGP unavailable, textures in video memory\n");
		return;
	}

	ret = agp_copy_info(ldev->agp_bridge, &info);
	if (ret)
		goto err_release;

	/* One of the 1x/2x rates supported by both sides */
	rates = info.mode & 0x7;
	if (lg_agpmode > 0)
		rates &= (lg_agpmode << 1) - 1;
	if (!rates || !info.aper_size || info.aper_base > U32_MAX ||
	    info.aper_base + (u64)info.aper_size * SZ_1M > (u64)U32_MAX + 1) {
		ret = -EINVAL;
		goto err_release;
	}
	agp_enable(ldev->agp_bridge, (info.mode & ~0x7) | (1 << __fls(rates)));

	ldev->agp_base = info.aper_base;
	ldev->gtt_size = (u64)info.aper_size * SZ_1M;
	drm_info(&ldev->drm, "AGP %ux, %zu MiB aperture for textures\n",
		 1 << __fls(rates), info.aper_size);
	return;

err_release:
	agp_backend_release(ldev->agp_bridge);
	ldev->agp_bridge = NULL;
	drm_info(&ldev->drm, "AGP setup failed (%d), textures in video memory\n",
		 ret);
}

static void lg_agp_fini(struct lg_device *ldev)
{
	if (!ldev->agp_bridge)
		return;
	agp_backend_release(ldev->agp_bridge);
	ldev->agp_bridge = NULL;
	ldev->gtt_size = 0;
}

/* AGP backed pages are write combined, the others cached */
static bool lg_tt_is_agp(struct ttm_tt *tt)
{
	return tt->caching == ttm_write_combined;
}

/* ttm_agp_unbind() keeps an agp_memory it unbinds, a second call frees it
 * so that the next bind allocates one at the new aperture offset
 */
static void lg_agp_release(struct ttm_tt *tt)
{
	int i;

	for (i = 0; i < 2 && ttm_agp_is_bound(tt); i++)
		ttm_agp_unbind(tt);
}

static int lg_agp_bind(struct ttm_buffer_object *bo, struct ttm_resource *mem,
		       struct ttm_operation_ctx *ctx)
{
	int ret;

	ret = ttm_bo_populate(bo, ctx);
	if (ret)
		return ret;

	lg_agp_release(bo->ttm);
	ret = ttm_agp_bind(bo->ttm, mem);
	if (ret)
		lg_agp_release(bo->ttm);
	return ret;
}

#else

static void lg_agp_init(struct lg_device *ldev)
{
}

static void lg_agp_fini(struct lg_device *ldev)
{
}

static void lg_agp_release(struct ttm_tt *tt)
{
}

static int lg_agp_bind(struct ttm_buffer_object *bo, struct ttm_resource *mem,
		       struct ttm_operation_ctx *ctx)
{
	return -ENODEV;
}

#endif

/* ================================================================
 * PCI pool: contiguous system memory the engine reads linear textures from
 * by bus mastering (the vendor's driver pool textures), used without AGP
 */

static void lg_pool_init(struct lg_device *ldev)
{
	struct device *dev = ldev->drm.dev;
	u64 size = PAGE_ALIGN((u64)max(lg_pool_kb, 0) * SZ_1K);

	for (; size >= SZ_256K; size = PAGE_ALIGN(size / 2)) {
		ldev->pool_cpu = dma_alloc_coherent(dev, size, &ldev->pool_bus,
						    GFP_KERNEL | __GFP_NOWARN);
		if (ldev->pool_cpu)
			break;
	}
	if (!ldev->pool_cpu)
		return;
	ldev->gtt_size = size;
	drm_info(&ldev->drm, "%llu KiB PCI memory for textures\n", size >> 10);
}

static void lg_pool_fini(struct lg_device *ldev)
{
	if (!ldev->pool_cpu)
		return;
	dma_free_coherent(ldev->drm.dev, ldev->gtt_size, ldev->pool_cpu,
			  ldev->pool_bus);
	ldev->pool_cpu = NULL;
	ldev->gtt_size = 0;
}

/* ================================================================
 * TTM device
 */

static struct ttm_tt *lg_ttm_tt_create(struct ttm_buffer_object *bo,
				       u32 page_flags)
{
	struct ttm_tt *tt;

#if IS_ENABLED(CONFIG_AGP)
	struct lg_device *ldev = bdev_to_lg(bo->bdev);

	if (ttm_to_lg_bo(bo)->domain == LAGUNA_GEM_DOMAIN_GTT)
		return ttm_agp_tt_create(bo, ldev->agp_bridge, page_flags);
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

static void lg_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
#if IS_ENABLED(CONFIG_AGP)
	if (lg_tt_is_agp(tt)) {
		lg_agp_release(tt);
		ttm_agp_destroy(tt);
		return;
	}
#endif
	ttm_tt_fini(tt);
	kfree(tt);
}

static void lg_evict_flags(struct ttm_buffer_object *bo,
			   struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

static int lg_bo_move(struct ttm_buffer_object *bo, bool evict,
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

	/* The engine does not copy to system memory, wait and copy by CPU */
	ret = ttm_bo_wait_ctx(bo, ctx);
	if (ret)
		return ret;

	/* System and AGP placements share the pages, only the binding changes */
	if (new_mem->mem_type == TTM_PL_TT || old_mem->mem_type == TTM_PL_TT) {
		if (new_mem->mem_type != TTM_PL_SYSTEM &&
		    old_mem->mem_type != TTM_PL_SYSTEM) {
			hop->mem_type = TTM_PL_SYSTEM;
			hop->flags = TTM_PL_FLAG_TEMPORARY;
			return -EMULTIHOP;
		}
		if (new_mem->mem_type == TTM_PL_TT) {
			ret = lg_agp_bind(bo, new_mem, ctx);
			if (ret)
				return ret;
		} else {
			lg_agp_release(bo->ttm);
		}
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}

	/* Never populated: nothing to copy, but into VRAM the copy clears */
	if (old_mem->mem_type == TTM_PL_SYSTEM && !bo->ttm &&
	    new_mem->mem_type != TTM_PL_VRAM) {
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}
	return ttm_bo_move_memcpy(bo, ctx, new_mem);
}

static void lg_bo_delete_mem_notify(struct ttm_buffer_object *bo)
{
	if (bo->resource && bo->resource->mem_type == TTM_PL_TT && bo->ttm)
		lg_agp_release(bo->ttm);
}

static int lg_io_mem_reserve(struct ttm_device *bdev, struct ttm_resource *mem)
{
	struct lg_device *ldev = bdev_to_lg(bdev);

	switch (mem->mem_type) {
	case TTM_PL_SYSTEM:
	case TTM_PL_TT:		/* CPU access through the pages */
		break;
	case TTM_PL_PRIV: {	/* the pool: physically contiguous, PCI snooped */
		struct page *pg = is_vmalloc_addr(ldev->pool_cpu) ?
			vmalloc_to_page(ldev->pool_cpu) :
			virt_to_page(ldev->pool_cpu);

		mem->bus.offset = page_to_phys(pg) + (mem->start << PAGE_SHIFT);
		mem->bus.addr = ldev->pool_cpu + (mem->start << PAGE_SHIFT);
		mem->bus.is_iomem = true;
		mem->bus.caching = ttm_cached;
		break;
	}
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

static const struct ttm_device_funcs lg_ttm_funcs = {
	.ttm_tt_create = lg_ttm_tt_create,
	.ttm_tt_destroy = lg_ttm_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = lg_evict_flags,
	.move = lg_bo_move,
	.delete_mem_notify = lg_bo_delete_mem_notify,
	.io_mem_reserve = lg_io_mem_reserve,
};

int lg_ttm_init(struct lg_device *ldev)
{
	struct drm_device *dev = &ldev->drm;
	int ret;

	lg_agp_init(ldev);
	ldev->gtt_type = TTM_PL_TT;
	if (!ldev->agp_bridge) {
		lg_pool_init(ldev);
		ldev->gtt_type = TTM_PL_PRIV;
	}

	/* The GART takes 32 bit page addresses */
	ret = ttm_device_init(&ldev->bdev, &lg_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager,
			      ldev->agp_bridge ? TTM_ALLOCATION_POOL_USE_DMA32 : 0);
	if (ret)
		goto err_agp;

	ret = ttm_range_man_init(&ldev->bdev, TTM_PL_VRAM, false,
				 ldev->managed_size >> PAGE_SHIFT);
	if (ret)
		goto err_device;

	if (ldev->gtt_size) {
		ret = ttm_range_man_init(&ldev->bdev, ldev->gtt_type,
					 ldev->gtt_type == TTM_PL_TT,
					 ldev->gtt_size >> PAGE_SHIFT);
		if (ret)
			goto err_vram;
	}
	return 0;

err_vram:
	ttm_range_man_fini(&ldev->bdev, TTM_PL_VRAM);
err_device:
	ttm_device_fini(&ldev->bdev);
err_agp:
	lg_pool_fini(ldev);
	lg_agp_fini(ldev);
	return ret;
}

/* Buffer objects may outlive the device: the pool goes with TTM */
void lg_ttm_fini(struct lg_device *ldev)
{
	if (ldev->gtt_size)
		ttm_range_man_fini(&ldev->bdev, ldev->gtt_type);
	ttm_range_man_fini(&ldev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&ldev->bdev);
	lg_pool_fini(ldev);
	lg_agp_fini(ldev);
}

/* ================================================================
 * Buffer objects
 */

static void lg_gem_free(struct drm_gem_object *gem)
{
	ttm_bo_fini(&to_lg_bo(gem)->tbo);
}

static const struct drm_gem_object_funcs lg_gem_funcs = {
	.free = lg_gem_free,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
};

static void lg_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct lg_bo *bo = ttm_to_lg_bo(tbo);

	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

void lg_bo_placement(struct lg_bo *bo, u32 domain)
{
	struct lg_device *ldev = to_lg_device(bo->tbo.base.dev);
	u64 lines;

	memset(&bo->place, 0, sizeof(bo->place));
	bo->place.mem_type = domain == LAGUNA_GEM_DOMAIN_VRAM ? TTM_PL_VRAM :
			     domain == LAGUNA_GEM_DOMAIN_GTT ? ldev->gtt_type :
			     TTM_PL_SYSTEM;
	/* Texture bases address the first 8192 lines (small pitches) */
	lines = ((u64)(LG_MAX_TEX_LINE + 1) * lg_pitch(ldev)) >> PAGE_SHIFT;
	if (domain == LAGUNA_GEM_DOMAIN_VRAM && lines &&
	    lines < ldev->managed_size >> PAGE_SHIFT)
		bo->place.lpfn = lines;
	bo->placement.num_placement = 1;
	bo->placement.placement = &bo->place;
}

/* align: placement alignment in pages, 0 for none */
int lg_bo_create(struct lg_device *ldev, u64 size, u32 domain, u32 align,
		 struct lg_bo **pbo)
{
	struct drm_gem_object *gem;
	struct lg_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size || size > (domain == LAGUNA_GEM_DOMAIN_GTT ? ldev->gtt_size :
			     ldev->managed_size))
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &lg_gem_funcs;
	ret = drm_gem_object_init(&ldev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* Created in system memory, moved into VRAM on first GPU use */
	bo->domain = domain;
	bo->align = align;
	bo->tbo.bdev = &ldev->bdev;
	lg_bo_placement(bo, LAGUNA_GEM_DOMAIN_SYSTEM);

	/* On failure lg_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&ldev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, align, true, NULL, NULL,
				   lg_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

/* Pinned at the start of video memory (scanout, console) */
static int lg_bo_create_pinned(struct lg_device *ldev, u64 size,
			       struct lg_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct lg_bo *bo;
	int ret;

	ret = lg_bo_create(ldev, size, LAGUNA_GEM_DOMAIN_VRAM, 0, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	lg_bo_placement(bo, LAGUNA_GEM_DOMAIN_VRAM);
	bo->place.fpfn = 0;
	bo->place.lpfn = bo->tbo.base.size >> PAGE_SHIFT;
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	lg_bo_placement(bo, LAGUNA_GEM_DOMAIN_VRAM);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

void lg_bo_put(struct lg_bo *bo)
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

/* CRTC registers are mirrored at MMIO 4 * index */
static u8 lg_crtc_read(struct lg_device *ldev, u8 reg)
{
	return LG_READ8(reg * 4);
}

/* Video memory of the current display mode, at least the VGA planes */
static u64 lg_console_size(struct lg_device *ldev)
{
	u32 pitch = lg_pitch(ldev), vdisplay;
	u8 cr07 = lg_crtc_read(ldev, 0x07);
	u64 size = SZ_256K;

	if (pitch) {
		vdisplay = lg_crtc_read(ldev, 0x12) | ((cr07 & 0x02) << 7) |
			   ((cr07 & 0x40) << 3) |
			   ((lg_crtc_read(ldev, 0x1e) & 0x04) << 8);
		size = max_t(u64, size, (u64)(vdisplay + 1) * pitch);
	}
	return min_t(u64, PAGE_ALIGN(size), ldev->managed_size / 2);
}

int lg_reserve_console(struct lg_device *ldev)
{
	u64 size = lg_console_size(ldev);
	int ret;

	ret = lg_bo_create_pinned(ldev, size, &ldev->reserve_bo);
	if (ret) {
		drm_err(&ldev->drm, "failed to reserve console memory: %d\n",
			ret);
		return ret;
	}
	ldev->reserve_owner = NULL;
	drm_info(&ldev->drm, "reserved %llu KiB video memory for the display\n",
		 size >> 10);
	return 0;
}

/* Called with submit_lock held */
static void lg_reserve_release(struct lg_device *ldev)
{
	if (!ldev->reserve_bo)
		return;
	lg_bo_put(ldev->reserve_bo);
	ldev->reserve_bo = NULL;
	ldev->reserve_owner = NULL;
}

int lg_fb_reserve_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct lg_device *ldev = to_lg_device(dev);
	struct drm_laguna_fb_reserve *args = data;
	struct lg_bo *bo;
	u32 handle;
	int ret, idx;

	if (args->pad || args->size > ldev->managed_size)
		return -EINVAL;
	if (!drm_dev_enter(dev, &idx))
		return -ENODEV;

	mutex_lock(&ldev->submit_lock);

	if (ldev->reserve_owner && ldev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	lg_reserve_release(ldev);

	if (!args->size) {
		ret = lg_reserve_console(ldev);
		args->handle = 0;
		goto out;
	}

	ret = lg_bo_create_pinned(ldev, args->size, &bo);
	if (ret) {
		lg_reserve_console(ldev);
		goto out;
	}

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &handle);
	if (ret) {
		lg_bo_put(bo);
		lg_reserve_console(ldev);
		goto out;
	}

	ldev->reserve_bo = bo;
	ldev->reserve_owner = file_priv;
	args->handle = handle;
out:
	mutex_unlock(&ldev->submit_lock);
	drm_dev_exit(idx);
	return ret;
}

void lg_reserve_file_close(struct lg_device *ldev, struct drm_file *file_priv)
{
	int idx;

	mutex_lock(&ldev->submit_lock);
	if (ldev->reserve_owner == file_priv) {
		lg_reserve_release(ldev);
		/* The console size is read from the CRTC */
		if (drm_dev_enter(&ldev->drm, &idx)) {
			lg_reserve_console(ldev);
			drm_dev_exit(idx);
		}
	}
	mutex_unlock(&ldev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int lg_gem_create_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct lg_device *ldev = to_lg_device(dev);
	struct drm_laguna_gem_create *args = data;
	u32 domain = args->flags & (LAGUNA_GEM_DOMAIN_SYSTEM | LAGUNA_GEM_DOMAIN_GTT);
	u32 align = 0;
	struct lg_bo *bo;
	int ret;

	if (args->flags & ~(LAGUNA_GEM_DOMAIN_SYSTEM | LAGUNA_GEM_DOMAIN_GTT |
			    LAGUNA_GEM_CREATE_ALIGN32) ||
	    domain == (LAGUNA_GEM_DOMAIN_SYSTEM | LAGUNA_GEM_DOMAIN_GTT))
		return -EINVAL;
	if (domain == LAGUNA_GEM_DOMAIN_GTT && !ldev->gtt_size)
		return -ENODEV;

	if (args->flags & LAGUNA_GEM_CREATE_ALIGN32) {
		u32 pitch = lg_pitch(ldev);

		/* 32 lines of a 128 byte multiple pitch are whole pages */
		if (!pitch || domain != LAGUNA_GEM_DOMAIN_VRAM)
			return -EINVAL;
		align = 32 * pitch >> PAGE_SHIFT;
	}

	ret = lg_bo_create(ldev, args->size, domain, align, &bo);
	if (ret)
		return ret;

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int lg_gem_mmap_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv)
{
	struct drm_laguna_gem_mmap *args = data;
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

int lg_gem_wait_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv)
{
	struct drm_laguna_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(LAGUNA_GEM_WAIT_NOWAIT | LAGUNA_GEM_WAIT_READ))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with GPU writes */
	usage = (args->flags & LAGUNA_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
						       DMA_RESV_USAGE_READ;

	/* A submission adds its fences under the reservation lock, after
	 * its first batches may already run
	 */
	if (args->flags & LAGUNA_GEM_WAIT_NOWAIT) {
		if (!dma_resv_trylock(gem->resv)) {
			ret = -EBUSY;
			goto out;
		}
		dma_resv_unlock(gem->resv);
		ret = dma_resv_test_signaled(gem->resv, usage) ? 0 : -EBUSY;
	} else {
		ret = dma_resv_lock_interruptible(gem->resv, NULL);
		if (ret)
			goto out;
		dma_resv_unlock(gem->resv);
		timeout = args->timeout_ns > 0 ?
			nsecs_to_jiffies(args->timeout_ns) : MAX_SCHEDULE_TIMEOUT;
		ret = dma_resv_wait_timeout(gem->resv, usage, true, timeout);
		if (ret == 0)
			ret = -ETIME;
		else if (ret > 0)
			ret = 0;
	}
out:
	drm_gem_object_put(gem);
	return ret;
}
