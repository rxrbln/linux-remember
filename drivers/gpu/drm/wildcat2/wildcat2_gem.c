// SPDX-License-Identifier: GPL-2.0-only
/*
 * 3Dlabs Wildcat II buffer objects in the frame buffer aperture
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The display and the 3D engine address the board memory by bus address
 * (frame buffer layout registers 0x8078..0x8090), so buffers the engine
 * renders into or the display scans out live in the BAR0 aperture.  The
 * start of the aperture is kept for the frame buffer layout of the KMS
 * mode; buffer objects are allocated above it.  Objects of a layout region
 * alias the screens and the depth/stencil buffer of the mode at creation.
 */
#include <linux/io.h>
#include <linux/mm.h>
#include <linux/slab.h>

#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_mm.h>
#include <drm/drm_print.h>
#include <drm/wildcat2_drm.h>

#include "wildcat2_drv.h"

static void wc2_bo_free(struct drm_gem_object *obj)
{
	struct wc2_device *wdev = to_wc2(obj->dev);
	struct wc2_bo *bo = to_wc2_bo(obj);

	if (!bo->region) {
		mutex_lock(&wdev->vram_lock);
		drm_mm_remove_node(&bo->node);
		mutex_unlock(&wdev->vram_lock);
	}
	drm_gem_object_release(obj);
	kfree(bo);
}

static int wc2_bo_mmap(struct drm_gem_object *obj, struct vm_area_struct *vma)
{
	struct wc2_device *wdev = to_wc2(obj->dev);
	struct wc2_bo *bo = to_wc2_bo(obj);
	resource_size_t phys = pci_resource_start(wdev->pdev, wdev->bar_fb) + wc2_bo_offset(bo);

	if (vma->vm_end - vma->vm_start > obj->size)
		return -EINVAL;
	vm_flags_set(vma, VM_IO | VM_PFNMAP | VM_DONTEXPAND | VM_DONTDUMP);
	vma->vm_page_prot = pgprot_writecombine(vm_get_page_prot(vma->vm_flags));
	return io_remap_pfn_range(vma, vma->vm_start, phys >> PAGE_SHIFT,
				  vma->vm_end - vma->vm_start, vma->vm_page_prot);
}

static int wc2_bo_vmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	struct wc2_device *wdev = to_wc2(obj->dev);

	iosys_map_set_vaddr_iomem(map, wdev->vram + wc2_bo_offset(to_wc2_bo(obj)));
	return 0;
}

static const struct vm_operations_struct wc2_bo_vm_ops = {
	.open = drm_gem_vm_open,
	.close = drm_gem_vm_close,
};

static const struct drm_gem_object_funcs wc2_bo_funcs = {
	.free = wc2_bo_free,
	.mmap = wc2_bo_mmap,
	.vmap = wc2_bo_vmap,
	.vm_ops = &wc2_bo_vm_ops,
};

bool wc2_is_bo(struct drm_gem_object *obj)
{
	return obj->funcs == &wc2_bo_funcs;
}

struct wc2_bo *wc2_bo_create(struct wc2_device *wdev, size_t size)
{
	struct wc2_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (!size)
		return ERR_PTR(-EINVAL);
	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return ERR_PTR(-ENOMEM);
	mutex_lock(&wdev->vram_lock);
	ret = drm_mm_insert_node_in_range(&wdev->vram_mm, &bo->node, size, PAGE_SIZE, 0,
					  0, U64_MAX, DRM_MM_INSERT_BEST);
	mutex_unlock(&wdev->vram_lock);
	if (ret) {
		kfree(bo);
		return ERR_PTR(ret);
	}
	bo->base.funcs = &wc2_bo_funcs;
	drm_gem_private_object_init(&wdev->drm, &bo->base, size);
	ret = drm_gem_create_mmap_offset(&bo->base);
	if (ret) {
		drm_gem_object_put(&bo->base);
		return ERR_PTR(ret);
	}
	return bo;
}

u64 wc2_bo_offset(struct wc2_bo *bo)
{
	return bo->region ? bo->offset : bo->node.start;
}

u64 wc2_bo_bus(struct wc2_device *wdev, struct wc2_bo *bo)
{
	return wdev->vram_bus + wc2_bo_offset(bo);
}

static struct wc2_bo *wc2_bo_create_region(struct wc2_device *wdev, u32 region)
{
	struct wc2_layout *l = &wdev->layout;
	struct wc2_bo *bo;
	u64 offset, size;
	int ret;

	if (!l->pitch)
		return ERR_PTR(-ENODEV);
	switch (region) {
	case WILDCAT2_GEM_SCREEN_A:
		offset = 0;
		size = l->back - l->base;
		break;
	case WILDCAT2_GEM_SCREEN_B:
		offset = l->back - l->base;
		size = l->depth - l->back;
		break;
	case WILDCAT2_GEM_DEPTH:
		offset = l->depth - l->base;
		size = l->aux - l->depth;
		break;
	default:
		return ERR_PTR(-EINVAL);
	}
	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return ERR_PTR(-ENOMEM);
	bo->region = region;
	bo->offset = offset;
	bo->base.funcs = &wc2_bo_funcs;
	drm_gem_private_object_init(&wdev->drm, &bo->base, PAGE_ALIGN(size));
	ret = drm_gem_create_mmap_offset(&bo->base);
	if (ret) {
		drm_gem_object_put(&bo->base);
		return ERR_PTR(ret);
	}
	return bo;
}

/* the aperture above the layout reservation of the largest mode */
int wc2_vram_init(struct wc2_device *wdev, u64 reserved)
{
	if (reserved >= wdev->vram_size)
		return -ENOSPC;
	drm_mm_init(&wdev->vram_mm, reserved, wdev->vram_size - reserved);
	return 0;
}

void wc2_vram_fini(struct wc2_device *wdev)
{
	drm_mm_takedown(&wdev->vram_mm);
}

int wc2_ioctl_gem_create(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct wc2_device *wdev = to_wc2(drm);
	struct drm_wildcat2_gem_create *gc = data;
	struct wc2_bo *bo;
	int ret;

	if (gc->flags)
		bo = wc2_bo_create_region(wdev, gc->flags);
	else if (gc->size > wdev->vram_size)
		return -EINVAL;
	else
		bo = wc2_bo_create(wdev, gc->size);
	if (IS_ERR(bo))
		return PTR_ERR(bo);
	ret = drm_gem_handle_create(file, &bo->base, &gc->handle);
	gc->size = bo->base.size;
	gc->bus = wc2_bo_bus(wdev, bo);
	gc->mmap_offset = drm_vma_node_offset_addr(&bo->base.vma_node);
	drm_gem_object_put(&bo->base);
	return ret;
}

int wc2_ioctl_gem_info(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_wildcat2_gem_info *gi = data;
	struct drm_gem_object *obj;
	struct wc2_bo *bo;
	int ret;

	obj = drm_gem_object_lookup(file, gi->handle);
	if (!obj)
		return -ENOENT;
	if (!wc2_is_bo(obj)) {
		drm_gem_object_put(obj);
		return -EINVAL;
	}
	bo = to_wc2_bo(obj);
	ret = drm_gem_create_mmap_offset(obj);
	if (!ret) {
		gi->region = bo->region;
		gi->size = obj->size;
		gi->bus = wc2_bo_bus(to_wc2(drm), bo);
		gi->mmap_offset = drm_vma_node_offset_addr(&obj->vma_node);
	}
	drm_gem_object_put(obj);
	return ret;
}
