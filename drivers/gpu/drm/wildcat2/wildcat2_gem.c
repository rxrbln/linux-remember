// SPDX-License-Identifier: GPL-2.0-only
/*
 * 3Dlabs Wildcat II buffer objects
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The BAR0 aperture reaches the board memory only through the frame buffer
 * layout of the mode (registers 0x8078..0x8090); outside its regions CPU
 * writes are dropped and reads return a constant (XVR-500).  Objects of a
 * layout region alias the screens and the depth/stencil buffer of the mode
 * at creation, texture objects take texture memory pages, and plain objects
 * are system memory for the CPU only.
 */
#include <linux/io.h>
#include <linux/mm.h>
#include <linux/slab.h>

#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_mm.h>
#include <drm/drm_print.h>
#include <drm/wildcat2_drm.h>

#include "wildcat2_drv.h"

static void wc2_bo_free(struct drm_gem_object *obj)
{
	struct wc2_device *wdev = to_wc2(obj->dev);
	struct wc2_bo *bo = to_wc2_bo(obj);

	if (bo->region == WILDCAT2_GEM_TEXTURE) {
		mutex_lock(&wdev->tex_lock);
		wdev->tex_used[bo->bank] -= bo->node.size;
		drm_mm_remove_node(&bo->node);
		mutex_unlock(&wdev->tex_lock);
	}
	drm_gem_object_release(obj);
	kfree(bo);
}

static int wc2_bo_mmap(struct drm_gem_object *obj, struct vm_area_struct *vma)
{
	struct wc2_device *wdev = to_wc2(obj->dev);
	struct wc2_bo *bo = to_wc2_bo(obj);
	/* layout regions start on 4 KiB: the mapping begins at the page below */
	resource_size_t phys = (pci_resource_start(wdev->pdev, wdev->bar_fb) + bo->offset) &
			       PAGE_MASK;

	if (vma->vm_end - vma->vm_start > obj->size || bo->region == WILDCAT2_GEM_TEXTURE)
		return -EINVAL;
	vm_flags_set(vma, VM_IO | VM_PFNMAP | VM_DONTEXPAND | VM_DONTDUMP);
	vma->vm_page_prot = pgprot_writecombine(vm_get_page_prot(vma->vm_flags));
	return io_remap_pfn_range(vma, vma->vm_start, phys >> PAGE_SHIFT,
				  vma->vm_end - vma->vm_start, vma->vm_page_prot);
}

static int wc2_bo_vmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	struct wc2_device *wdev = to_wc2(obj->dev);

	if (to_wc2_bo(obj)->region == WILDCAT2_GEM_TEXTURE)
		return -EINVAL;
	iosys_map_set_vaddr_iomem(map, wdev->vram + to_wc2_bo(obj)->offset);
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

u64 wc2_bo_bus(struct wc2_device *wdev, struct wc2_bo *bo)
{
	if (bo->region == WILDCAT2_GEM_TEXTURE)
		return (u64)bo->bank << 31 | bo->node.start / 4;
	return wdev->vram_bus + bo->offset;
}

/*
 * Texture memory of unit 0 (the XVR-500 has one): pages from the top of a
 * bank as the vendor allocator does; bank 2 takes the one with more room.
 */
static struct wc2_bo *wc2_bo_create_texture(struct wc2_device *wdev, u64 size, u32 bank)
{
	struct wc2_bo *bo;
	int ret = -ENOSPC, i;

	if (!wdev->tex_mm_ready || !size || bank > 2)
		return ERR_PTR(-EINVAL);
	size = ALIGN(size, 2048);
	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return ERR_PTR(-ENOMEM);
	mutex_lock(&wdev->tex_lock);
	for (i = 0; i < (bank < 2 ? 1 : 2) && ret; i++) {
		/* either bank: the one with more free pages first */
		u32 b = bank < 2 ? bank : (wdev->tex_used[1] < wdev->tex_used[0]) ^ i;

		ret = drm_mm_insert_node_in_range(&wdev->tex_mm[b], &bo->node, size, 2048, 0, 0,
						  U64_MAX, DRM_MM_INSERT_HIGH);
		if (!ret) {
			bo->bank = b;
			wdev->tex_used[b] += size;
		}
	}
	mutex_unlock(&wdev->tex_lock);
	if (ret) {
		kfree(bo);
		return ERR_PTR(ret);
	}
	bo->region = WILDCAT2_GEM_TEXTURE;
	bo->base.funcs = &wc2_bo_funcs;
	drm_gem_private_object_init(&wdev->drm, &bo->base, PAGE_ALIGN(size));
	return bo;
}

void wc2_tex_init(struct wc2_device *wdev)
{
	u64 bank = wdev->hw.cfg.memsize / 2;

	if (!bank)
		return;
	drm_mm_init(&wdev->tex_mm[0], 0, bank);
	drm_mm_init(&wdev->tex_mm[1], 0, bank);
	wdev->tex_mm_ready = true;
}

void wc2_tex_fini(struct wc2_device *wdev)
{
	if (!wdev->tex_mm_ready)
		return;
	drm_mm_takedown(&wdev->tex_mm[0]);
	drm_mm_takedown(&wdev->tex_mm[1]);
	wdev->tex_mm_ready = false;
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
	drm_gem_private_object_init(&wdev->drm, &bo->base,
				    PAGE_ALIGN(offset_in_page(offset) + size));
	ret = drm_gem_create_mmap_offset(&bo->base);
	if (ret) {
		drm_gem_object_put(&bo->base);
		return ERR_PTR(ret);
	}
	return bo;
}

static int wc2_gem_create_shmem(struct drm_device *drm, struct drm_file *file,
				struct drm_wildcat2_gem_create *gc)
{
	struct drm_gem_shmem_object *shmem;
	int ret;

	if (!gc->size)
		return -EINVAL;
	shmem = drm_gem_shmem_create(drm, gc->size);
	if (IS_ERR(shmem))
		return PTR_ERR(shmem);
	ret = drm_gem_create_mmap_offset(&shmem->base);
	if (!ret)
		ret = drm_gem_handle_create(file, &shmem->base, &gc->handle);
	gc->size = shmem->base.size;
	gc->bus = 0;
	gc->mmap_offset = drm_vma_node_offset_addr(&shmem->base.vma_node);
	gc->map_delta = 0;
	drm_gem_object_put(&shmem->base);
	return ret;
}

int wc2_ioctl_gem_create(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct wc2_device *wdev = to_wc2(drm);
	struct drm_wildcat2_gem_create *gc = data;
	struct wc2_bo *bo;
	int ret;

	if (!gc->flags)
		return wc2_gem_create_shmem(drm, file, gc);
	if ((gc->flags & 0xff) == WILDCAT2_GEM_TEXTURE)
		bo = wc2_bo_create_texture(wdev, gc->size, gc->flags >> 8 & 3);
	else
		bo = wc2_bo_create_region(wdev, gc->flags);
	if (IS_ERR(bo))
		return PTR_ERR(bo);
	ret = drm_gem_handle_create(file, &bo->base, &gc->handle);
	gc->size = bo->base.size;
	gc->bus = wc2_bo_bus(wdev, bo);
	gc->mmap_offset = drm_vma_node_offset_addr(&bo->base.vma_node);
	gc->map_delta = bo->region != WILDCAT2_GEM_TEXTURE ? offset_in_page(bo->offset) : 0;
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
	ret = drm_gem_create_mmap_offset(obj);
	if (!ret) {
		/* system memory objects (plain and dumb) have no bus address */
		bo = wc2_is_bo(obj) ? to_wc2_bo(obj) : NULL;
		gi->region = bo ? bo->region : 0;
		gi->size = obj->size;
		gi->bus = bo ? wc2_bo_bus(to_wc2(drm), bo) : 0;
		gi->mmap_offset = drm_vma_node_offset_addr(&obj->vma_node);
		gi->map_delta = bo && bo->region != WILDCAT2_GEM_TEXTURE ?
				offset_in_page(bo->offset) : 0;
	}
	drm_gem_object_put(obj);
	return ret;
}
