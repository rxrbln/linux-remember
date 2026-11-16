// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP VISUALIZE-FX5/FX10 GEM objects: SYSTEM (shmem) and CARD surfaces in
 * card memory, allocated in the frame buffer manager's 4 KB units.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/fs.h>
#include <linux/highmem.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/version.h>

#include <asm/cacheflush.h>

#include <drm/drm_dumb_buffers.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_print.h>
#include <drm/visfx_drm.h>

#include "visfx_drv.h"

static bool visfx_pageflip;
module_param_named(pageflip, visfx_pageflip, bool, 0444);
MODULE_PARM_DESC(pageflip, "Hardware double buffer: image A / B (fbm 1 / 4) flip by attribute entry 0 (xinit=1; scanout of B inferred, default off)");

static bool visfx_stereo_bufs;
module_param_named(stereo_buffers, visfx_stereo_bufs, bool, 0444);
MODULE_PARM_DESC(stereo_buffers, "Right eye image buffers fbm 5 / 6 in 0x800078 / 0x80007c (xinit=1; inferred, default off)");

static uint visfx_card_mem_kb;
module_param_named(card_mem_kb, visfx_card_mem_kb, uint, 0444);
MODULE_PARM_DESC(card_mem_kb, "Card memory in KB (default 0: (0x2491a0 & 0x1f) << 25 as the ROM's inq_conf reports it)");

/*
 * PA-RISC caches alias between the user mapping and the kernel's vmap of a
 * shmem page, and PA 2.0 has no uncached RAM (only PA-7x00LC, asm/dma-mapping.h):
 * SYSTEM objects are cached everywhere, pinned at creation with the kernel
 * linear map lines (page zeroing) flushed, user mappings go through the shmem
 * file so flush_dcache_folio() reaches them, and visfx_shmem_sync() runs
 * around every kernel access.
 */
static void visfx_shmem_free(struct drm_gem_object *obj)
{
	struct drm_gem_shmem_object *shmem = to_drm_gem_shmem_obj(obj);

	if (refcount_read(&shmem->pages_pin_count))
		drm_gem_shmem_unpin(shmem);
	drm_gem_shmem_object_free(obj);
}

/* the shmem file's own mapping, in its rmap tree (drm_gem_mmap_obj's reference dropped) */
static int visfx_shmem_mmap(struct drm_gem_object *obj, struct vm_area_struct *vma)
{
	int ret;

	if (drm_gem_is_imported(obj) || !obj->filp)
		return drm_gem_shmem_object_mmap(obj, vma);
#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 3, 0)
	if (vma_is_cow_mapping(vma))
#else
	if (is_cow_mapping(vma->vm_flags))
#endif
		return -EINVAL;
	vma->vm_pgoff -= drm_vma_node_start(&obj->vma_node);
	vma->vm_private_data = NULL;
	vma->vm_ops = NULL;
	ret = vfs_mmap(obj->filp, vma);
	if (ret)
		return ret;
	vma_set_file(vma, obj->filp);
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	drm_gem_object_put(obj);
	return 0;
}

static const struct drm_gem_object_funcs visfx_shmem_funcs = {
	.free = visfx_shmem_free,
	.print_info = drm_gem_shmem_object_print_info,
	.pin = drm_gem_shmem_object_pin,
	.unpin = drm_gem_shmem_object_unpin,
	.get_sg_table = drm_gem_shmem_object_get_sg_table,
	.vmap = drm_gem_shmem_object_vmap,
	.vunmap = drm_gem_shmem_object_vunmap,
	.mmap = visfx_shmem_mmap,
	.vm_ops = &drm_gem_shmem_vm_ops,
};

struct drm_gem_object *visfx_gem_create_object(struct drm_device *drm, size_t size)
{
	struct drm_gem_shmem_object *shmem = kzalloc(sizeof(*shmem), GFP_KERNEL);

	if (!shmem)
		return ERR_PTR(-ENOMEM);
	shmem->base.funcs = &visfx_shmem_funcs;
	return &shmem->base;
}

static int visfx_shmem_prepare(struct drm_gem_shmem_object *shmem)
{
	int ret = drm_gem_shmem_pin(shmem);

	if (!ret) {
		size_t i;

		for (i = 0; i < shmem->base.size >> PAGE_SHIFT; i++) {
			unsigned long a = (unsigned long)page_address(shmem->pages[i]);

			flush_kernel_dcache_range_asm(a, a + PAGE_SIZE);
		}
	}
	return ret;
}

/*
 * Kernel access to bytes [off, off + len) of a SYSTEM object through vaddr
 * (its vmap): write back and drop the user and kernel lines of those pages,
 * before the kernel reads them and again after it wrote them.
 */
void visfx_shmem_sync(struct drm_gem_object *obj, void *vaddr, size_t off, size_t len)
{
	struct drm_gem_shmem_object *shmem;
	size_t i;

	if (!len)
		return;
	shmem = obj->funcs == &visfx_shmem_funcs ? to_drm_gem_shmem_obj(obj) : NULL;
	if (shmem && shmem->pages) {
		for (i = off >> PAGE_SHIFT; i <= (off + len - 1) >> PAGE_SHIFT &&
		     i < obj->size >> PAGE_SHIFT; i++)
			flush_dcache_folio(page_folio(shmem->pages[i]));
	}
	flush_kernel_vmap_range(vaddr + off, len);
}

int visfx_dumb_create(struct drm_file *file, struct drm_device *drm,
		      struct drm_mode_create_dumb *args)
{
	struct drm_gem_shmem_object *shmem;
	int ret;

	ret = drm_mode_size_dumb(drm, args, SZ_64, 0);
	if (ret)
		return ret;
	shmem = drm_gem_shmem_create(drm, args->size);
	if (IS_ERR(shmem))
		return PTR_ERR(shmem);
	ret = visfx_shmem_prepare(shmem);
	if (!ret)
		ret = drm_gem_handle_create(file, &shmem->base, &args->handle);
	drm_gem_object_put(&shmem->base);
	return ret;
}

static void visfx_card_free(struct drm_gem_object *obj)
{
	struct visfx_card_bo *bo = to_visfx_card_bo(obj);
	struct visfx_device *vfx = to_visfx(obj->dev);

	/* queued packets may still draw into it: idle before the space is reused */
	if (drm_mm_node_allocated(&bo->node)) {
		mutex_lock(&vfx->hw_lock);
		if (!vfx->dead && vfx->screen.bmap && !visfx_direct_begin(vfx))
			visfx_wait_idle(vfx);
		mutex_unlock(&vfx->hw_lock);
	}
	mutex_lock(&vfx->mm_lock);
	if (drm_mm_node_allocated(&bo->node))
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

const struct visfx_surface *visfx_bo_surface(struct visfx_device *vfx,
					     const struct visfx_card_bo *bo, u32 *w, u32 *h)
{
	if (bo->screen) {
		*w = vfx->width;
		*h = vfx->height;
		return visfx_screen_by_id(vfx, bo->screen_id);
	}
	*w = bo->width;
	*h = bo->height;
	return &bo->surf;
}

/* the visible screen as a GEM object, for X drawing on the card */
static int visfx_screen_create(struct visfx_device *vfx, struct drm_file *file,
			       struct drm_visfx_gem_create *args)
{
	struct visfx_card_bo *bo;
	int ret;

	static const u8 kind_id[] = {
		[VISFX_SURF_SCREEN] = VISFX_SCREEN_A,
		[VISFX_SURF_SCREEN_B] = VISFX_SCREEN_B,
		[VISFX_SURF_SCREEN_RIGHT] = VISFX_SCREEN_RIGHT,
		[VISFX_SURF_SCREEN_RIGHT_B] = VISFX_SCREEN_RIGHT_B,
	};
	u8 id = kind_id[args->kind];

	if (!vfx->screen.bmap || args->cpp || !visfx_screen_by_id(vfx, id)->bmap)
		return -ENODEV;
	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return -ENOMEM;
	bo->base.funcs = &visfx_card_funcs;
	drm_gem_private_object_init(&vfx->drm, &bo->base,
				    PAGE_ALIGN((size_t)vfx->max_w * vfx->max_h * vfx->screen_cpp));
	bo->kind = args->kind;
	bo->screen = true;
	bo->screen_id = id;
	ret = drm_gem_handle_create(file, &bo->base, &args->handle);
	drm_gem_object_put(&bo->base);
	if (ret)
		return ret;
	args->size = bo->base.size;
	args->bmap = visfx_screen_by_id(vfx, id)->bmap;
	args->fmt = vfx->screen.fmt;
	return 0;
}

/*
 * fbmComputeSurfaceSize / fbmComputeBmap (hp-visualize docs/x-bufmap.md):
 * n = pitch in 64 byte x 32 row tiles (0x800 bytes); the static buffers'
 * types (0 image / overlay, 1, 2 depth) and 4 (2D texture level).
 */
int visfx_surface_layout3(u32 type, u32 cpp, u32 w, u32 h, u32 depth, struct visfx_layout *l)
{
	static const u8 type_fmt[8] = { 0, 0, 1, 4, 5, 6, 5, 0 };
	u32 down = DIV_ROUND_UP(h, 32);
	/* fbmInt_allocateTextureSurface: d = (depth + 1) >> 1 bands of two slices */
	u32 d3 = (depth + 1) / 2;

	if (!w || !h || w > 0x8000 || h > 0x8000 || (cpp != 1 && cpp != 2 && cpp != 4))
		return -EINVAL;
	l->align = 0x1000;
	switch (type) {
	case 0:
	case 2:
		l->n = 4 * DIV_ROUND_UP(w, 256) * cpp;
		l->align = 0x4000;
		break;
	case 1:
		l->n = round_up(DIV_ROUND_UP(DIV_ROUND_UP(w, 2), 64), 8);
		break;
	case 4:
		l->n = DIV_ROUND_UP(w * cpp, 64);
		break;
	case 5:
		/* as type 4 at 2w x d * roundup32(h): two slices per band, texels interleaved */
		down = d3 * DIV_ROUND_UP(round_up(h, 32), 32);
		l->n = DIV_ROUND_UP(2 * w * cpp, 64);
		break;
	default:
		return -EOPNOTSUPP;
	}
	if (l->n > 0xfff || (u64)0x800 * l->n * down > VISFX_CARD_MEM_MAX)
		return -EINVAL;
	l->size = round_up(0x800 * l->n * down, 0x1000);
	if (type == 2)
		l->size = round_up(l->size, 0x4000);
	/* types 3..6, non static requests */
	if (type == 4 || type == 5) {
		if (l->size > 0x800)
			l->size = round_up(l->size, 0x4000);
		l->align = l->size > 0x4000 ? 0x4000 : 0x1000;
	}
	l->fmt = type_fmt[type];
	l->kind = type == 1 ? 0 : cpp == 4 ? 2 : cpp - 1;
	return 0;
}

int visfx_surface_layout(u32 type, u32 cpp, u32 w, u32 h, struct visfx_layout *l)
{
	return visfx_surface_layout3(type, cpp, w, h, 1, l);
}

u32 visfx_bmap(u64 offset, const struct visfx_layout *l)
{
	return (u32)(offset >> 12) << 17 | (l->n & 0xfff) << 5 | (l->fmt & 7) << 2 | (l->kind & 3);
}

/* uAPI kinds as the X server's static buffers: type / bytes per pixel */
static const struct {
	u8 type, cpp;
} visfx_kinds[] = {
	[VISFX_SURF_IMAGE] = { 0, 4 },
	[VISFX_SURF_OVERLAY] = { 0, 1 },
	[VISFX_SURF_DEPTH] = { 2, 4 },
	[VISFX_SURF_TEXTURE] = { 4, 0 },	/* cpp from the request */
	[VISFX_SURF_SCREEN] = { 0, 0 },		/* not allocated here */
	[VISFX_SURF_TEXTURE3D] = { 5, 0 },
};

/*
 * fbmSetupStaticBuffers: buffers 0..4 stacked downwards from the end of
 * card memory, each at floor((top - size) / align) * align; sized for the
 * largest mode, so mode changes keep them.
 */
static const struct {
	u8 type, cpp;
} visfx_statics[VISFX_NUM_STATIC] = {
	{ 1, 1 }, { 0, 4 }, { 2, 4 }, { 0, 1 }, { 0, 4 },
};

static int visfx_static_buffers(struct visfx_device *vfx)
{
	u64 top = vfx->card_mem;
	unsigned int i;
	int ret;

	for (i = 0; i < VISFX_NUM_STATIC; i++) {
		struct visfx_layout l;
		u64 base;

		ret = visfx_surface_layout(visfx_statics[i].type, visfx_statics[i].cpp,
					   vfx->max_w, vfx->max_h, &l);
		if (ret)
			return ret;
		if (top < l.size)
			return -ENOSPC;
		base = ALIGN_DOWN(top - l.size, l.align);
		vfx->statics[i].start = base >> 12;
		vfx->statics[i].size = l.size >> 12;
		ret = drm_mm_reserve_node(&vfx->card_mm, &vfx->statics[i]);
		if (ret)
			return ret;
		vfx->static_surf[i].bmap = visfx_bmap(base, &l);
		top = base;
	}
	return 0;
}

bool visfx_stereo_buffers(struct visfx_device *vfx)
{
	return vfx->right[0].bmap && vfx->right[1].bmap;
}

const struct visfx_surface *visfx_screen_by_id(struct visfx_device *vfx, unsigned int id)
{
	switch (id) {
	case VISFX_SCREEN_B:
		return &vfx->screen_b;
	case VISFX_SCREEN_RIGHT:
		return &vfx->right[0];
	case VISFX_SCREEN_RIGHT_B:
		return &vfx->right[1];
	default:
		return &vfx->screen;
	}
}

/*
 * The X layout's image B is fbm 4 (0x800324); the right eye buffers are the
 * full screen 32 bpp type 0 surfaces legoRegisterWindow allocates as fbm 5 / 6
 * (0x800078 / 0x80007c).  That these registers feed scanout is inferred.
 */
static int visfx_flip_buffers(struct visfx_device *vfx)
{
	struct visfx_layout l;
	unsigned int i;
	int ret;

	if (!visfx_xinit_wanted() || !vfx->static_surf[VISFX_STATIC_IMAGE_B].bmap)
		return 0;
	if (visfx_pageflip)
		vfx->screen_b = vfx->static_surf[VISFX_STATIC_IMAGE_B];
	if (!visfx_stereo_bufs)
		return 0;
	ret = visfx_surface_layout(0, 4, vfx->max_w, vfx->max_h, &l);
	for (i = 0; !ret && i < 2; i++) {
		ret = drm_mm_insert_node_generic(&vfx->card_mm, &vfx->right_node[i], l.size >> 12,
						 l.align >> 12, 0, DRM_MM_INSERT_HIGH);
		if (!ret) {
			vfx->right[i].bmap = visfx_bmap((u64)vfx->right_node[i].start << 12, &l);
			vfx->right[i].fmt = VISFX_FMT_IMAGE;
		}
	}
	if (ret) {
		drm_warn(&vfx->drm, "no card memory for the right eye buffers: %d\n", ret);
		vfx->right[0].bmap = vfx->right[1].bmap = 0;
	}
	return 0;
}

int visfx_card_mm_init(struct visfx_device *vfx)
{
	unsigned int i;
	int ret;

	vfx->card_mem = (u64)visfx_card_mem_kb << 10;
	if (!vfx->card_mem) {
		u32 cfg = visfx_rd(vfx, VISFX_MEM_CONFIG);

		/* HP's frame buffer manager takes crt_configuration[0] as the size */
		/* ROM memory probe code 1/2/4 = 32/64/128 MB; no flag bits below bit 25 */
		vfx->card_mem = (u64)(cfg & 0x1f) << 25;
		/* descriptor bases are 15 bits of 4 KB */
		vfx->card_mem = min_t(u64, vfx->card_mem, VISFX_CARD_MEM_MAX);
		drm_info(&vfx->drm, "card memory %llu MB (0x2491a0 = 0x%08x, 0x2491c0 = 0x%08x)\n",
			 vfx->card_mem >> 20, cfg, visfx_rd(vfx, VISFX_HW_CONFIG));
	}
	drm_mm_init(&vfx->card_mm, 0, vfx->card_mem >> 12);
	if (!vfx->card_mem)
		return 0;
	/* the frame buffer manager's free block starts at 2 */
	vfx->mm_head.start = 0;
	vfx->mm_head.size = 1;
	ret = drm_mm_reserve_node(&vfx->card_mm, &vfx->mm_head);
	if (ret)
		return ret;
	ret = visfx_static_buffers(vfx);
	if (ret) {
		drm_warn(&vfx->drm, "static buffers for %ux%u do not fit %llu KB card memory\n",
			 vfx->max_w, vfx->max_h, vfx->card_mem >> 10);
		for (ret = 0; ret < VISFX_NUM_STATIC; ret++) {
			if (drm_mm_node_allocated(&vfx->statics[ret]))
				drm_mm_remove_node(&vfx->statics[ret]);
			vfx->static_surf[ret].bmap = 0;
		}
		return visfx_xinit_wanted() ? -ENOSPC : 0;
	}
	for (i = 0; i < VISFX_NUM_STATIC; i++)
		drm_dbg_driver(&vfx->drm, "static buffer %u: 0x%08x\n", i, vfx->static_surf[i].bmap);
	return visfx_flip_buffers(vfx);
}

void visfx_card_mm_fini(struct visfx_device *vfx)
{
	unsigned int i;

	for (i = 0; i < VISFX_NUM_STATIC; i++)
		if (drm_mm_node_allocated(&vfx->statics[i]))
			drm_mm_remove_node(&vfx->statics[i]);
	if (drm_mm_node_allocated(&vfx->mm_head))
		drm_mm_remove_node(&vfx->mm_head);
	for (i = 0; i < 2; i++)
		if (drm_mm_node_allocated(&vfx->right_node[i]))
			drm_mm_remove_node(&vfx->right_node[i]);
	drm_mm_takedown(&vfx->card_mm);
}

static int visfx_card_create(struct visfx_device *vfx, struct drm_file *file,
			     struct drm_visfx_gem_create *args)
{
	struct visfx_card_bo *bo;
	struct visfx_layout l;
	u32 cpp;
	int ret;

	if (args->kind == VISFX_SURF_SCREEN || args->kind == VISFX_SURF_SCREEN_B ||
	    args->kind == VISFX_SURF_SCREEN_RIGHT || args->kind == VISFX_SURF_SCREEN_RIGHT_B)
		return visfx_screen_create(vfx, file, args);
	if (args->kind >= ARRAY_SIZE(visfx_kinds) || args->pad)
		return -EINVAL;
	cpp = visfx_kinds[args->kind].cpp ?: args->cpp;
	if (visfx_kinds[args->kind].cpp && args->cpp)
		return -EINVAL;
	if ((args->kind == VISFX_SURF_TEXTURE3D) != !!args->depth || args->depth > 0x8000)
		return -EINVAL;
	ret = visfx_surface_layout3(visfx_kinds[args->kind].type, cpp, args->width,
				    args->height, args->depth ?: 1, &l);
	if (ret)
		return ret;

	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return -ENOMEM;
	bo->base.funcs = &visfx_card_funcs;
	drm_gem_private_object_init(&vfx->drm, &bo->base, l.size);

	mutex_lock(&vfx->mm_lock);
	ret = drm_mm_insert_node_generic(&vfx->card_mm, &bo->node, l.size >> 12,
					 l.align >> 12, 0, DRM_MM_INSERT_BEST);
	mutex_unlock(&vfx->mm_lock);
	if (ret) {
		drm_gem_object_release(&bo->base);
		kfree(bo);
		return ret;
	}
	bo->kind = args->kind;
	bo->width = args->width;
	bo->height = args->height;
	bo->surf.bmap = visfx_bmap((u64)bo->node.start << 12, &l);
	/* X command templates (priv 0xc70): image windows format 0, overlay 2 */
	bo->surf.fmt = args->kind == VISFX_SURF_OVERLAY ? VISFX_FMT_OVERLAY : VISFX_FMT_IMAGE;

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

	switch (args->domain) {
	case VISFX_GEM_SYSTEM:
		if (!args->size || args->width || args->height || args->cpp)
			return -EINVAL;
		shmem = drm_gem_shmem_create(drm, PAGE_ALIGN(args->size));
		if (IS_ERR(shmem))
			return PTR_ERR(shmem);
		ret = visfx_shmem_prepare(shmem);
		if (!ret)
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
	args->bmap = 0;
	args->fmt = 0;
	args->width = 0;
	args->height = 0;
	if (bo) {
		const struct visfx_surface *surf = visfx_bo_surface(to_visfx(drm), bo,
								  &args->width, &args->height);

		args->bmap = surf->bmap;
		args->fmt = surf->fmt;
	}
	drm_gem_object_put(obj);
	return 0;
}
