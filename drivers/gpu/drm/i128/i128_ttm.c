// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Video memory management of the Number Nine Revolution IV driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_auth.h>
#include <drm/drm_gem_ttm_helper.h>
#include <drm/ttm/ttm_range_manager.h>
#include <drm/ttm/ttm_tt.h>

#include "i128_drv.h"

/* ================================================================
 * TTM device
 */

static struct ttm_tt *i128_ttm_tt_create(struct ttm_buffer_object *bo,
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

static void i128_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
	ttm_tt_fini(tt);
	kfree(tt);
}

static void i128_evict_flags(struct ttm_buffer_object *bo,
			     struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

/* The engine cannot reach system memory, buffers are copied by the CPU */
static int i128_bo_move(struct ttm_buffer_object *bo, bool evict,
			struct ttm_operation_ctx *ctx,
			struct ttm_resource *new_mem,
			struct ttm_place *hop)
{
	struct i128_stats *st = &bdev_to_i128(bo->bdev)->stats;
	struct ttm_resource *old_mem = bo->resource;
	ktime_t t0 = ktime_get();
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

	ret = ttm_bo_wait_ctx(bo, ctx);
	if (ret)
		return ret;

	/* Never populated: nothing to copy, but into VRAM the copy clears */
	if (old_mem->mem_type == TTM_PL_SYSTEM && !bo->ttm &&
	    new_mem->mem_type != TTM_PL_VRAM) {
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}

	/* Host accesses to video memory wait for the running batch */
	if (old_mem->mem_type == TTM_PL_VRAM || new_mem->mem_type == TTM_PL_VRAM) {
		struct i128_device *idev = bdev_to_i128(bo->bdev);

		mutex_lock(&idev->access_lock);
		ret = i128_wait_running(idev);
		/* Uploads by host DMA where the board has it, else the CPU */
		if (!ret && (old_mem->mem_type != TTM_PL_SYSTEM ||
			     i128_dma_move(bo, new_mem)))
			ret = ttm_bo_move_memcpy(bo, ctx, new_mem);
		mutex_unlock(&idev->access_lock);
	} else {
		ret = ttm_bo_move_memcpy(bo, ctx, new_mem);
	}
	if (!ret) {
		atomic64_inc(&st->moves);
		atomic64_add(new_mem->size, &st->move_bytes);
		atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)), &st->move_ns);
		if (evict)
			atomic64_inc(&st->evictions);
	}
	return ret;
}

static int i128_io_mem_reserve(struct ttm_device *bdev, struct ttm_resource *mem)
{
	struct i128_device *idev = bdev_to_i128(bdev);

	switch (mem->mem_type) {
	case TTM_PL_SYSTEM:
		break;
	case TTM_PL_VRAM:
		mem->bus.offset = (mem->start << PAGE_SHIFT) + idev->fb_base;
		mem->bus.is_iomem = true;
		mem->bus.caching = ttm_write_combined;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct ttm_device_funcs i128_ttm_funcs = {
	.ttm_tt_create = i128_ttm_tt_create,
	.ttm_tt_destroy = i128_ttm_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = i128_evict_flags,
	.move = i128_bo_move,
	.io_mem_reserve = i128_io_mem_reserve,
};

int i128_ttm_init(struct i128_device *idev)
{
	struct drm_device *dev = &idev->drm;
	int ret;

	ret = ttm_device_init(&idev->bdev, &i128_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping,
			      dev->vma_offset_manager, 0);
	if (ret)
		return ret;

	ret = ttm_range_man_init(&idev->bdev, TTM_PL_VRAM, false,
				 idev->vram_size >> PAGE_SHIFT);
	if (ret)
		ttm_device_fini(&idev->bdev);
	return ret;
}

void i128_ttm_fini(struct i128_device *idev)
{
	ttm_range_man_fini(&idev->bdev, TTM_PL_VRAM);
	ttm_device_fini(&idev->bdev);
}

/* ================================================================
 * Buffer objects
 */

static void i128_gem_free(struct drm_gem_object *gem)
{
	ttm_bo_fini(&to_i128_bo(gem)->tbo);
}

/*
 * Video memory pages are only mapped while no batch runs, a batch start
 * unmaps them again.  Reservation before access_lock, as for buffer moves.
 */
static vm_fault_t i128_gem_fault(struct vm_fault *vmf)
{
	struct ttm_buffer_object *bo = vmf->vma->vm_private_data;
	struct i128_device *idev = bdev_to_i128(bo->bdev);
	bool vram;
	vm_fault_t ret;

	ret = ttm_bo_vm_reserve(bo, vmf);
	if (ret)
		return ret;

	vram = bo->resource && bo->resource->mem_type == TTM_PL_VRAM;
	if (vram) {
		mutex_lock(&idev->access_lock);
		i128_wait_running(idev);
	}
	ret = ttm_bo_vm_fault_reserved(vmf, vmf->vma->vm_page_prot,
				       TTM_BO_VM_NUM_PREFAULT);
	if (vram) {
		idev->cpu_mapped = true;
		mutex_unlock(&idev->access_lock);
	}
	if (ret == VM_FAULT_RETRY && !(vmf->flags & FAULT_FLAG_RETRY_NOWAIT))
		return ret;

	dma_resv_unlock(bo->base.resv);
	return ret;
}

/* Debugger access to video memory would bypass the batch exclusion */
static int i128_gem_access(struct vm_area_struct *vma, unsigned long addr,
			   void *buf, int len, int write)
{
	struct ttm_buffer_object *bo = vma->vm_private_data;

	if (bo->resource && bo->resource->mem_type == TTM_PL_VRAM)
		return -EIO;
	return ttm_bo_vm_access(vma, addr, buf, len, write);
}

static const struct vm_operations_struct i128_gem_vm_ops = {
	.fault = i128_gem_fault,
	.open = ttm_bo_vm_open,
	.close = ttm_bo_vm_close,
	.access = i128_gem_access,
};

static const struct drm_gem_object_funcs i128_gem_funcs = {
	.free = i128_gem_free,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
	.vm_ops = &i128_gem_vm_ops,
};

static void i128_bo_destroy(struct ttm_buffer_object *tbo)
{
	struct i128_bo *bo = ttm_to_i128_bo(tbo);

	drm_gem_object_release(&tbo->base);
	kfree(bo);
}

void i128_bo_placement(struct i128_bo *bo, u32 domain)
{
	memset(&bo->place, 0, sizeof(bo->place));
	bo->place.mem_type = domain == I128_GEM_DOMAIN_VRAM ?
		TTM_PL_VRAM : TTM_PL_SYSTEM;
	bo->placement.num_placement = 1;
	bo->placement.placement = &bo->place;
}

int i128_bo_create(struct i128_device *idev, u64 size, u32 domain,
		   struct i128_bo **pbo)
{
	struct drm_gem_object *gem;
	struct i128_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size || size > idev->vram_size)
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;

	gem = &bo->tbo.base;
	gem->funcs = &i128_gem_funcs;
	ret = drm_gem_object_init(&idev->drm, gem, size);
	if (ret) {
		kfree(bo);
		return ret;
	}

	/* Created in system memory, moved into VRAM on first GPU use */
	bo->domain = domain;
	bo->tbo.bdev = &idev->bdev;
	i128_bo_placement(bo, I128_GEM_DOMAIN_SYSTEM);

	/* On failure i128_bo_destroy() releases the object */
	ret = ttm_bo_init_validate(&idev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, true, NULL, NULL,
				   i128_bo_destroy);
	if (ret)
		return ret;

	*pbo = bo;
	return 0;
}

/* Pinned at the start (scanout, console) or the end (ring) of video memory */
int i128_bo_create_pinned(struct i128_device *idev, u64 size, bool top,
			  struct i128_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct i128_bo *bo;
	int ret;

	ret = i128_bo_create(idev, size, I128_GEM_DOMAIN_VRAM, &bo);
	if (ret)
		return ret;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto err_put;

	i128_bo_placement(bo, I128_GEM_DOMAIN_VRAM);
	if (top) {
		bo->place.flags = TTM_PL_FLAG_TOPDOWN;
	} else {
		bo->place.fpfn = 0;
		bo->place.lpfn = bo->tbo.base.size >> PAGE_SHIFT;
	}
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (!ret)
		ttm_bo_pin(&bo->tbo);
	i128_bo_placement(bo, I128_GEM_DOMAIN_VRAM);
	ttm_bo_unreserve(&bo->tbo);
	if (ret)
		goto err_put;

	*pbo = bo;
	return 0;

err_put:
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

void i128_bo_put(struct i128_bo *bo)
{
	if (!bo)
		return;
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

/* Video memory of the desktop shown by the CRT controller, at least
 * I128_MIN_RESERVE; the VGA core keeps its memory at the start too
 */
static u64 i128_console_size(struct i128_device *idev)
{
	u64 size = I128_MIN_RESERVE;

	if (!(I128_READ_IO(I128_IO_VGA_CTL) & I128_VGA_MUX)) {
		u32 start = I128_READ(I128_DB_ADR) & I128_DL_ADDR_MASK;
		u32 pitch = I128_READ(I128_DB_PTCH) & 0xfff0;
		u32 height = I128_READ(I128_CRT_VAC) & 0xfff;

		size = max_t(u64, size, (u64)start + (u64)pitch * height);
	}
	return min_t(u64, PAGE_ALIGN(size), idev->vram_size / 2);
}

int i128_reserve_console(struct i128_device *idev)
{
	u64 size = i128_console_size(idev);
	int ret;

	ret = i128_bo_create_pinned(idev, size, false, &idev->reserve_bo);
	if (ret) {
		drm_err(&idev->drm, "failed to reserve console memory: %d\n",
			ret);
		return ret;
	}
	idev->reserve_owner = NULL;
	drm_info(&idev->drm, "reserved %llu KiB video memory for the display\n",
		 size >> 10);
	return 0;
}

/* Called with submit_lock held */
static void i128_reserve_release(struct i128_device *idev)
{
	if (!idev->reserve_bo)
		return;
	i128_bo_put(idev->reserve_bo);
	idev->reserve_bo = NULL;
	idev->reserve_owner = NULL;
	idev->flipq_n = 0;
	idev->flip_latch = false;
	idev->flip_written = 0;
	idev->flip_shown = 0;
	idev->flip_size = 0;
}

int i128_fb_reserve_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct i128_device *idev = to_i128_device(dev);
	struct drm_i128_fb_reserve *args = data;
	struct i128_bo *bo;
	u32 handle;
	int ret;

	if (args->pad || args->size > idev->vram_size)
		return -EINVAL;

	mutex_lock(&idev->submit_lock);

	if (idev->reserve_owner && idev->reserve_owner != file_priv) {
		ret = -EBUSY;
		goto out;
	}

	i128_reserve_release(idev);

	if (!args->size) {
		ret = i128_reserve_console(idev);
		args->handle = 0;
		goto out;
	}

	ret = i128_bo_create_pinned(idev, args->size, false, &bo);
	if (ret) {
		i128_reserve_console(idev);
		goto out;
	}

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &handle);
	if (ret) {
		i128_bo_put(bo);
		i128_reserve_console(idev);
		goto out;
	}

	idev->reserve_bo = bo;
	idev->reserve_owner = file_priv;
	args->handle = handle;
out:
	mutex_unlock(&idev->submit_lock);
	return ret;
}

void i128_reserve_file_close(struct i128_device *idev,
			     struct drm_file *file_priv)
{
	mutex_lock(&idev->submit_lock);
	if (idev->reserve_owner == file_priv) {
		i128_reserve_release(idev);
		i128_reserve_console(idev);
	}
	mutex_unlock(&idev->submit_lock);
}

/* ================================================================
 * GEM ioctls
 */

int i128_gem_create_ioctl(struct drm_device *dev, void *data,
			  struct drm_file *file_priv)
{
	struct i128_device *idev = to_i128_device(dev);
	struct drm_i128_gem_create *args = data;
	struct i128_bo *bo;
	int ret;

	if (args->flags & ~I128_GEM_DOMAIN_SYSTEM)
		return -EINVAL;

	ret = i128_bo_create(idev, args->size, args->flags & I128_GEM_DOMAIN_SYSTEM,
			     &bo);
	if (ret)
		return ret;

	ret = drm_gem_handle_create(file_priv, &bo->tbo.base, &args->handle);
	drm_gem_object_put(&bo->tbo.base);
	return ret;
}

int i128_gem_mmap_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct drm_i128_gem_mmap *args = data;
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

int i128_gem_wait_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct i128_device *idev = to_i128_device(dev);
	struct drm_i128_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(I128_GEM_WAIT_NOWAIT | I128_GEM_WAIT_READ))
		return -EINVAL;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with GPU writes */
	usage = (args->flags & I128_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
						     DMA_RESV_USAGE_READ;

	if (args->flags & I128_GEM_WAIT_NOWAIT) {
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

	/* The window read cache may hold data from before the drawing */
	if (!ret && i128_hw_ready(idev))
		i128_mw_flush(idev);

	drm_gem_object_put(gem);
	return ret;
}
