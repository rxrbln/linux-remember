// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Video memory management for the Matrox G200/G400 driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/highmem.h>
#include <linux/io.h>
#include <linux/moduleparam.h>
#include <linux/slab.h>

#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>


#include "mga_drv.h"

/* ================================================================
 * TTM device
 */

static struct ttm_tt *mga_ttm_tt_create(struct ttm_buffer_object *bo,
					u32 page_flags)
{
	struct mga_device *mdev = bdev_to_mga(bo->bdev);
	struct ttm_tt *tt;

#if IS_ENABLED(CONFIG_AGP)
	if (mdev->agp_mem)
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

static void mga_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
#if IS_ENABLED(CONFIG_AGP)
	if (bdev_to_mga(bdev)->agp_mem) {
		ttm_agp_destroy(tt);
		return;
	}
#endif
	ttm_tt_fini(tt);
	kfree(tt);
}

static void mga_evict_flags(struct ttm_buffer_object *bo,
			    struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

#if IS_ENABLED(CONFIG_AGP)
/* The first unbind keeps the agp_memory, only a released one binds anew */
static void mga_agp_tt_release(struct ttm_tt *tt)
{
	while (ttm_agp_is_bound(tt))
		ttm_agp_unbind(tt);
}
#endif

/* Buffers the engine never wrote keep their system pages in video memory:
 * an eviction then drops the video memory copy instead of reading it back
 */
static bool mga_keep_sys_copy = true;
module_param_named(keep_sys_copy, mga_keep_sys_copy, bool, 0644);
MODULE_PARM_DESC(keep_sys_copy, "Keep the system copy of unwritten buffers moved into VRAM");

static int mga_bo_copy_to_vram(struct ttm_buffer_object *bo,
			       struct ttm_resource *new_mem)
{
	struct mga_device *mdev = bdev_to_mga(bo->bdev);
	struct ttm_tt *tt = bo->ttm;
	void __iomem *dst;
	pgoff_t i;

	dst = ioremap_wc(mdev->fb_base + (new_mem->start << PAGE_SHIFT),
			 (size_t)tt->num_pages << PAGE_SHIFT);
	if (!dst)
		return -ENOMEM;
	for (i = 0; i < tt->num_pages; i++) {
		void *src = kmap_local_page(tt->pages[i]);

		memcpy_toio(dst + (i << PAGE_SHIFT), src, PAGE_SIZE);
		kunmap_local(src);
	}
	iounmap(dst);
	return 0;
}

static int mga_bo_move_mem(struct ttm_buffer_object *bo, bool evict,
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
		mga_agp_tt_release(bo->ttm);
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

	if (old_mem->mem_type == TTM_PL_SYSTEM && new_mem->mem_type == TTM_PL_VRAM &&
	    mga_keep_sys_copy && !ttm_to_mga_bo(bo)->gpu_written &&
	    bo->ttm && ttm_tt_is_populated(bo->ttm)) {
		ret = mga_bo_copy_to_vram(bo, new_mem);
		if (ret)
			return ret;
		ttm_bo_move_null(bo, new_mem);
		ttm_to_mga_bo(bo)->sys_valid = true;
		return 0;
	}
	if (old_mem->mem_type == TTM_PL_VRAM && new_mem->mem_type != TTM_PL_VRAM &&
	    ttm_to_mga_bo(bo)->sys_valid && bo->ttm && ttm_tt_is_populated(bo->ttm)) {
		ttm_bo_move_null(bo, new_mem);
		ttm_to_mga_bo(bo)->sys_valid = false;
		atomic64_inc(&bdev_to_mga(bo->bdev)->stats.evict_nocopy);
		return 0;
	}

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
		mga_agp_tt_release(bo->ttm);
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}
	if (old_mem->mem_type == TTM_PL_TT) {
		ret = ttm_bo_move_memcpy(bo, ctx, new_mem);
		if (!ret)
			mga_agp_tt_release(bo->ttm);
		return ret;
	}
#endif
	return ttm_bo_move_memcpy(bo, ctx, new_mem);
}

static int mga_bo_move(struct ttm_buffer_object *bo, bool evict,
		       struct ttm_operation_ctx *ctx,
		       struct ttm_resource *new_mem,
		       struct ttm_place *hop)
{
	struct mga_stats *st = &bdev_to_mga(bo->bdev)->stats;
	u32 from = bo->resource ? bo->resource->mem_type : TTM_PL_SYSTEM;
	u32 to = new_mem->mem_type;
	ktime_t t0 = ktime_get();
	int ret;

	ret = mga_bo_move_mem(bo, evict, ctx, new_mem, hop);
	if (!ret && from <= TTM_PL_VRAM && to <= TTM_PL_VRAM) {
		s64 ns = ktime_to_ns(ktime_sub(ktime_get(), t0));

		atomic64_inc(&st->moves[from][to]);
		atomic64_add(new_mem->size, &st->move_bytes[from][to]);
		atomic64_add(ns, &st->move_pair_ns[from][to]);
		atomic64_add(ns, &st->move_ns);
		if (evict)
			atomic64_inc(&st->evictions);
	}
	return ret;
}

static int mga_io_mem_reserve(struct ttm_device *bdev, struct ttm_resource *mem)
{
	struct mga_device *mdev = bdev_to_mga(bdev);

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

static const struct ttm_device_funcs mga_ttm_funcs = {
	.ttm_tt_create = mga_ttm_tt_create,
	.ttm_tt_destroy = mga_ttm_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = mga_evict_flags,
	.move = mga_bo_move,
	.io_mem_reserve = mga_io_mem_reserve,
};

int mga_ttm_init(struct mga_device *mdev)
{
	struct drm_device *dev = &mdev->drm;
	int ret;

	ret = ttm_device_init(&mdev->bdev, &mga_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager, 0);
	if (ret)
		return ret;

	ret = ttm_range_man_init(&mdev->bdev, TTM_PL_VRAM, false,
				 mdev->vram_size >> PAGE_SHIFT);
	if (ret)
		goto err_device;

	ret = mga_agp_ttm_init(mdev);
	if (ret)
		goto err_vram;
	return 0;

err_vram:
	ttm_range_man_fini(&mdev->bdev, TTM_PL_VRAM);
err_device:
	ttm_device_fini(&mdev->bdev);
	return ret;
}

void mga_ttm_fini(struct mga_device *mdev)
{
	mga_agp_ttm_fini(mdev);
	ttm_range_man_fini(&mdev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&mdev->bdev);
}

/* Byte swapping of CPU accesses through the frame buffer aperture, in bytes */
u32 mga_aperture_swap(struct mga_device *mdev)
{
	u32 dirdatasiz = (MGA_READ(MGA_OPMODE) & MGA_OPMODE_DIRDATASIZ_MASK) >>
			 MGA_OPMODE_DIRDATASIZ_SHIFT;

	return dirdatasiz ? 1 << dirdatasiz : 0;
}

/* ================================================================
 * Buffer objects
 */

static void mga_gem_free(struct drm_gem_object *gem)
{
	ttm_bo_fini(&to_mga_bo(gem)->tbo);
}

/* CPU access to a buffer in video memory with valid system pages moves it
 * there without a copy, the access goes to cached memory; a pinned one
 * loses the system copy
 */
static void mga_bo_cpu_access(struct ttm_buffer_object *tbo)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };
	struct ttm_placement placement = { .num_placement = 1, .placement = &sys };
	struct ttm_operation_ctx ctx = { .interruptible = false };
	struct mga_bo *bo = ttm_to_mga_bo(tbo);

	if (!bo->sys_valid || tbo->resource->mem_type != TTM_PL_VRAM)
		return;
	if (tbo->pin_count || ttm_bo_validate(tbo, &placement, &ctx))
		bo->sys_valid = false;
}

static vm_fault_t mga_gem_fault(struct vm_fault *vmf)
{
	struct ttm_buffer_object *tbo = vmf->vma->vm_private_data;
	vm_fault_t ret;

	ret = ttm_bo_vm_reserve(tbo, vmf);
	if (ret)
		return ret;

	mga_bo_cpu_access(tbo);

	ret = ttm_bo_vm_fault_reserved(vmf, vmf->vma->vm_page_prot,
				       TTM_BO_VM_NUM_PREFAULT);
	if (ret == VM_FAULT_RETRY && !(vmf->flags & FAULT_FLAG_RETRY_NOWAIT))
		return ret;

	dma_resv_unlock(tbo->base.resv);
	return ret;
}

static int mga_gem_access(struct vm_area_struct *vma, unsigned long addr,
			  void *buf, int len, int write)
{
	struct ttm_buffer_object *tbo = vma->vm_private_data;

	if (write) {
		if (dma_resv_lock_interruptible(tbo->base.resv, NULL))
			return -EINTR;
		ttm_to_mga_bo(tbo)->sys_valid = false;
		dma_resv_unlock(tbo->base.resv);
	}
	return ttm_bo_vm_access(vma, addr, buf, len, write);
}

static const struct vm_operations_struct mga_gem_vm_ops = {
	.fault = mga_gem_fault,
	.open = ttm_bo_vm_open,
	.close = ttm_bo_vm_close,
	.access = mga_gem_access,
};

static const struct drm_gem_object_funcs mga_gem_funcs = {
	.free = mga_gem_free,
	.export = mga_gem_prime_export,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
	.vm_ops = &mga_gem_vm_ops,
};

static void mga_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct mga_bo *bo = ttm_to_mga_bo(tbo);

	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

void mga_bo_placement(struct mga_bo *bo, u32 domain)
{
	memset(bo->places, 0, sizeof(bo->places));
	bo->places[0].mem_type = domain == MGA_GEM_DOMAIN_VRAM ?
		TTM_PL_VRAM : TTM_PL_SYSTEM;
	bo->placement.num_placement = 1;
	bo->placement.placement = bo->places;
}

/* Textures may also be fetched from AGP memory.  With aperture byte swapping
 * the CPU view of VRAM and AGP would differ, so AGP is skipped then.
 */
void mga_bo_placement_texture(struct mga_bo *bo)
{
	struct mga_device *mdev = bdev_to_mga(bo->tbo.bdev);

	mga_bo_placement(bo, MGA_GEM_DOMAIN_VRAM);
	if (mdev->agp_mem && !mga_aperture_swap(mdev)) {
		bo->places[1].mem_type = TTM_PL_TT;
		bo->placement.num_placement = 2;
	}
}

int mga_bo_create(struct mga_device *mdev, u64 size, u32 domain,
		  struct mga_bo **pbo)
{
	struct drm_gem_object *gem;
	struct mga_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size || size > mdev->vram_size)
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &mga_gem_funcs;
	ret = drm_gem_object_init(&mdev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* Created in system memory, moved into VRAM on first GPU use */
	bo->domain = domain;
	bo->tbo.bdev = &mdev->bdev;
	mga_bo_placement(bo, MGA_GEM_DOMAIN_SYSTEM);

	/* On failure mga_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&mdev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, true, NULL, NULL,
				   mga_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

/* Pinned at the start of video memory, used for scanout or console */
int mga_bo_create_pinned(struct mga_device *mdev, u64 size, struct mga_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct mga_bo *bo;
	int ret;

	ret = mga_bo_create(mdev, size, MGA_GEM_DOMAIN_VRAM, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	mga_bo_placement(bo, MGA_GEM_DOMAIN_VRAM);
	bo->places[0].fpfn = 0;
	bo->places[0].lpfn = bo->tbo.base.size >> PAGE_SHIFT;
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	mga_bo_placement(bo, MGA_GEM_DOMAIN_VRAM);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

/* Pinned anywhere in video memory (e.g. the PCI-DMA WARP microcode), so it
 * does not take the scanout/console area at the start */
int mga_bo_create_pinned_anywhere(struct mga_device *mdev, u64 size,
				  struct mga_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct mga_bo *bo;
	int ret;

	ret = mga_bo_create(mdev, size, MGA_GEM_DOMAIN_VRAM, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	mga_bo_placement(bo, MGA_GEM_DOMAIN_VRAM);
	/* Top of VRAM, away from the scanout/console at the start */
	bo->places[0].flags |= TTM_PL_FLAG_TOPDOWN;
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

void mga_bo_put(struct mga_bo *bo)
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

static u8 mga_crtc_read(struct mga_device *mdev, u8 reg)
{
	MGA_WRITE8(MGA_CRTC_INDEX, reg);
	return MGA_READ8(MGA_CRTC_DATA);
}

static u8 mga_crtcext_read(struct mga_device *mdev, u8 reg)
{
	MGA_WRITE8(MGA_CRTCEXT_INDEX, reg);
	return MGA_READ8(MGA_CRTCEXT_DATA);
}

/* Video memory used by the current display mode, at least the VGA planes */
static u64 mga_console_size(struct mga_device *mdev)
{
	u64 size = SZ_256K;
	u32 start, offset, vdisplay;
	u8 crtc07, crtcext0;

	if (!(mga_crtcext_read(mdev, 3) & MGA_CRTCEXT3_MGAMODE))
		return size;

	crtc07 = mga_crtc_read(mdev, 0x07);
	crtcext0 = mga_crtcext_read(mdev, 0x00);

	vdisplay = mga_crtc_read(mdev, 0x12) | ((crtc07 & 0x02) << 7) |
		   ((crtc07 & 0x40) << 3) |
		   ((mga_crtcext_read(mdev, 0x02) & 0x04) << 8);
	vdisplay += 1;
	offset = mga_crtc_read(mdev, 0x13) | ((crtcext0 & 0x30) << 4);
	start = (mga_crtc_read(mdev, 0x0c) << 8) | mga_crtc_read(mdev, 0x0d) |
		((crtcext0 & 0x0f) << 16) | ((crtcext0 & 0x40) << 14);

	size = max_t(u64, size, (u64)start * 8 + (u64)offset * 16 * vdisplay);
	return min_t(u64, PAGE_ALIGN(size), mdev->vram_size / 2);
}

int mga_reserve_console(struct mga_device *mdev)
{
	u64 size = mga_console_size(mdev);
	int ret;

	ret = mga_bo_create_pinned(mdev, size, &mdev->reserve_bo);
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
static void mga_reserve_release(struct mga_device *mdev)
{
	if (!mdev->reserve_bo)
		return;
	mga_bo_put(mdev->reserve_bo);
	mdev->reserve_bo = NULL;
	mdev->reserve_owner = NULL;
}

int mga_fb_reserve_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct mga_device *mdev = to_mga_device(dev);
	struct drm_mga_fb_reserve *args = data;
	struct mga_bo *bo;
	u32 handle;
	int ret;

	if (args->pad || args->size > mdev->vram_size)
		return -EINVAL;

	mutex_lock(&mdev->submit_lock);

	if (mdev->reserve_owner && mdev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	mga_reserve_release(mdev);

	if (!args->size) {
		ret = mga_reserve_console(mdev);
		args->handle = 0;
		goto out;
	}

	ret = mga_bo_create_pinned(mdev, args->size, &bo);
	if (ret) {
		mga_reserve_console(mdev);
		goto out;
	}

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &handle);
	if (ret) {
		mga_bo_put(bo);
		mga_reserve_console(mdev);
		goto out;
	}

	mdev->reserve_bo = bo;
	mdev->reserve_owner = file_priv;
	args->handle = handle;
out:
	mutex_unlock(&mdev->submit_lock);
	return ret;
}

void mga_reserve_file_close(struct mga_device *mdev, struct drm_file *file_priv)
{
	mutex_lock(&mdev->submit_lock);
	if (mdev->reserve_owner == file_priv) {
		mga_reserve_release(mdev);
		mga_reserve_console(mdev);
	}
	mutex_unlock(&mdev->submit_lock);
}

/* Flip buffers are few: the display driver pins two per flipping window */
#define MGA_SCANOUT_MAX		4

struct mga_scanout_pin {
	struct list_head node;
	struct mga_bo *bo;
	struct drm_file *owner;
};

/* Called with submit_lock held */
static void mga_scanout_unpin(struct mga_device *mdev, struct mga_scanout_pin *pin)
{
	struct mga_bo *bo = pin->bo;

	ttm_bo_reserve(&bo->tbo, false, false, NULL);
	ttm_bo_unpin(&bo->tbo);
	ttm_bo_unreserve(&bo->tbo);
	drm_gem_object_put(&bo->tbo.base);
	list_del(&pin->node);
	kfree(pin);
	mdev->scanout_nr--;
}

/* Called with submit_lock held */
static void mga_scanout_unpin_all(struct mga_device *mdev, struct drm_file *owner)
{
	struct mga_scanout_pin *pin, *tmp;

	list_for_each_entry_safe(pin, tmp, &mdev->scanout_pins, node)
		if (pin->owner == owner)
			mga_scanout_unpin(mdev, pin);
}

int mga_scanout_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct mga_device *mdev = to_mga_device(dev);
	struct drm_mga_scanout *args = data;
	struct mga_scanout_pin *pin;
	struct drm_gem_object *gem;
	struct mga_bo *bo;
	int ret = 0;

	if (args->flags != MGA_SCANOUT_PIN && args->flags != MGA_SCANOUT_UNPIN)
		return -EINVAL;

	mutex_lock(&mdev->submit_lock);
	args->offset = 0;
	if (!args->handle) {
		if (args->flags == MGA_SCANOUT_UNPIN)
			mga_scanout_unpin_all(mdev, file_priv);
		else
			ret = -EINVAL;
		goto out;
	}

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem) {
		ret = -ENOENT;
		goto out;
	}
	if (mga_is_vtx(gem)) {
		drm_gem_object_put(gem);
		ret = -EINVAL;
		goto out;
	}
	bo = to_mga_bo(gem);

	list_for_each_entry(pin, &mdev->scanout_pins, node)
		if (pin->bo == bo)
			break;
	if (list_entry_is_head(pin, &mdev->scanout_pins, node))
		pin = NULL;

	if (args->flags == MGA_SCANOUT_UNPIN) {
		if (pin && pin->owner == file_priv)
			mga_scanout_unpin(mdev, pin);
		else
			ret = -ENOENT;
		goto put;
	}

	if (pin) {
		if (pin->owner != file_priv)
			ret = -EBUSY;
		else
			args->offset = (u64)bo->tbo.resource->start << PAGE_SHIFT;
		goto put;
	}

	if (mdev->scanout_nr >= MGA_SCANOUT_MAX) {
		ret = -ENOSPC;
		goto put;
	}
	pin = kzalloc_obj(*pin);
	if (!pin) {
		ret = -ENOMEM;
		goto put;
	}

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (!ret) {
		mga_bo_placement(bo, MGA_GEM_DOMAIN_VRAM);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (!ret) {
			ttm_bo_pin(&bo->tbo);
			args->offset = (u64)bo->tbo.resource->start << PAGE_SHIFT;
		}
		ttm_bo_unreserve(&bo->tbo);
	}
	if (ret) {
		kfree(pin);
		goto put;
	}

	/* The lookup reference stays with the pin */
	pin->bo = bo;
	pin->owner = file_priv;
	list_add(&pin->node, &mdev->scanout_pins);
	mdev->scanout_nr++;
	goto out;
put:
	drm_gem_object_put(gem);
out:
	mutex_unlock(&mdev->submit_lock);
	return ret;
}

void mga_scanout_file_close(struct mga_device *mdev, struct drm_file *file_priv)
{
	mutex_lock(&mdev->submit_lock);
	mga_scanout_unpin_all(mdev, file_priv);
	mutex_unlock(&mdev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int mga_gem_create_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct mga_device *mdev = to_mga_device(dev);
	struct drm_mga_gem_create *args = data;
	struct mga_bo *bo;
	int ret;

	if (args->flags == MGA_GEM_DOMAIN_VERTEX)
		return mga_vtx_create(mdev, args->size, file_priv, &args->handle);
	if (args->flags & ~MGA_GEM_DOMAIN_SYSTEM)
		return -EINVAL;

	ret = mga_bo_create(mdev, args->size, args->flags, &bo);
	if (ret)
		return ret;

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int mga_gem_mmap_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv)
{
	struct drm_mga_gem_mmap *args = data;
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

int mga_gem_wait_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv)
{
	struct drm_mga_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(MGA_GEM_WAIT_NOWAIT | MGA_GEM_WAIT_READ))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with GPU writes */
	usage = (args->flags & MGA_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
						    DMA_RESV_USAGE_READ;

	if (args->flags & MGA_GEM_WAIT_NOWAIT) {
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

	/* The caller accesses the buffer by CPU next */
	if (!ret)
		mga_flush_host_read_cache(to_mga_device(dev));

	drm_gem_object_put(gem);
	return ret;
}
