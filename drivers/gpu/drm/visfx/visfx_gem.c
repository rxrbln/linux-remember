// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP VISUALIZE-FX5/FX10 GEM objects: SYSTEM (shmem) and CARD surfaces in
 * card memory, allocated in the frame buffer manager's 4 KB units.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/module.h>
#include <linux/slab.h>

#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_print.h>
#include <drm/visfx_drm.h>

#include "visfx_drv.h"

static uint visfx_card_mem_kb;
module_param_named(card_mem_kb, visfx_card_mem_kb, uint, 0444);
MODULE_PARM_DESC(card_mem_kb, "Card memory for CARD objects in KB (bring-up; 0: none until the size is read from the card)");

static void visfx_card_free(struct drm_gem_object *obj)
{
	struct visfx_card_bo *bo = to_visfx_card_bo(obj);
	struct visfx_device *vfx = to_visfx(obj->dev);

	mutex_lock(&vfx->mm_lock);
	drm_mm_remove_node(&bo->node);
	mutex_unlock(&vfx->mm_lock);
	drm_gem_object_release(obj);
	kfree(bo);
}

static const struct drm_gem_object_funcs visfx_card_funcs = {
	.free = visfx_card_free,
};

struct visfx_card_bo *visfx_card_bo(struct drm_gem_object *obj)
{
	return obj->funcs == &visfx_card_funcs ? to_visfx_card_bo(obj) : NULL;
}

/*
 * fbmComputeSurfaceSize: tilesAcross = ceil(width * cpp / 64), tilesDown =
 * ceil(height / 32), unit 4 KB (hp-visualize docs/x-bufmap.md).  The per
 * type size and the descriptor's tile field are still being decoded, so
 * no layout is produced yet.
 */
static int visfx_surface_layout(struct visfx_device *vfx, u32 kind, u32 width, u32 height,
				u32 *units, u32 *tiles, u32 *fmt)
{
	return -EOPNOTSUPP;
}

/* fbmComputeBmap: base / 4096 in bits 31..17, tiles 16..5, format 4..2, kind 1..0 */
static u32 visfx_bmap(u64 offset, u32 tiles, u32 fmt_bits, u32 kind_bits)
{
	return (u32)(offset >> 12) << 17 | (tiles & 0xfff) << 5 | (fmt_bits & 7) << 2 |
	       (kind_bits & 3);
}

void visfx_card_mm_init(struct visfx_device *vfx)
{
	vfx->card_mem = (u64)visfx_card_mem_kb << 10;
	drm_mm_init(&vfx->card_mm, 0, vfx->card_mem >> 12);
}

void visfx_card_mm_fini(struct visfx_device *vfx)
{
	drm_mm_takedown(&vfx->card_mm);
}

static int visfx_card_create(struct visfx_device *vfx, struct drm_file *file,
			     struct drm_visfx_gem_create *args)
{
	struct visfx_card_bo *bo;
	u32 units, tiles, fmt;
	int ret;

	if (!args->width || !args->height || args->width > 0x8000 || args->height > 0x8000)
		return -EINVAL;
	ret = visfx_surface_layout(vfx, args->kind, args->width, args->height,
				   &units, &tiles, &fmt);
	if (ret)
		return ret;

	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return -ENOMEM;
	bo->base.funcs = &visfx_card_funcs;
	drm_gem_private_object_init(&vfx->drm, &bo->base, (size_t)units << 12);

	mutex_lock(&vfx->mm_lock);
	ret = drm_mm_insert_node(&vfx->card_mm, &bo->node, units);
	mutex_unlock(&vfx->mm_lock);
	if (ret) {
		drm_gem_object_release(&bo->base);
		kfree(bo);
		return ret;
	}
	bo->kind = args->kind;
	bo->width = args->width;
	bo->height = args->height;
	bo->surf.fmt = fmt;
	bo->surf.bmap = visfx_bmap(bo->node.start << 12, tiles, fmt, args->kind);

	ret = drm_gem_handle_create(file, &bo->base, &args->handle);
	drm_gem_object_put(&bo->base);
	if (ret)
		return ret;
	args->size = bo->base.size;
	args->bmap = bo->surf.bmap;
	args->fmt = bo->surf.fmt;
	return 0;
}

int visfx_ioctl_gem_create(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_visfx_gem_create *args = data;
	struct drm_gem_shmem_object *shmem;
	int ret;

	if (args->pad)
		return -EINVAL;
	switch (args->domain) {
	case VISFX_GEM_SYSTEM:
		if (!args->size || args->width || args->height)
			return -EINVAL;
		shmem = drm_gem_shmem_create(drm, PAGE_ALIGN(args->size));
		if (IS_ERR(shmem))
			return PTR_ERR(shmem);
		ret = drm_gem_handle_create(file, &shmem->base, &args->handle);
		drm_gem_object_put(&shmem->base);
		if (ret)
			return ret;
		args->size = shmem->base.size;
		args->bmap = 0;
		args->fmt = 0;
		return 0;
	case VISFX_GEM_CARD:
		return visfx_card_create(to_visfx(drm), file, args);
	default:
		return -EINVAL;
	}
}

int visfx_ioctl_gem_info(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_visfx_gem_info *args = data;
	struct drm_gem_object *obj;
	struct visfx_card_bo *bo;

	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;
	bo = visfx_card_bo(obj);
	args->domain = bo ? VISFX_GEM_CARD : VISFX_GEM_SYSTEM;
	args->size = obj->size;
	args->bmap = bo ? bo->surf.bmap : 0;
	args->fmt = bo ? bo->surf.fmt : 0;
	drm_gem_object_put(obj);
	return 0;
}
