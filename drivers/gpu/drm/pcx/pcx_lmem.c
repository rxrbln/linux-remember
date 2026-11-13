// SPDX-License-Identifier: GPL-2.0
/*
 * Local memory (BAR 1) management of the PowerVR PCX1 / PCX2 render
 * driver: TTM device with a bank aware range manager.  TSP blocks and
 * textures are placed at creation and pinned, so their offsets are
 * stable and local memory is never read back (the vendor avoids TMEM
 * reads on PCX2, Source/texapi.c WriteTextureToMem).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/slab.h>

#include <drm/drm_gem_ttm_helper.h>
#include <drm/drm_mm.h>
#include <drm/ttm/ttm_resource.h>
#include <drm/ttm/ttm_tt.h>

#include "pcx_drv.h"

/* ================================================================
 * Range manager: a MIP mapped texture occupies the same range in both
 * 2 MB banks (odd levels toggle address bit 20 of the 16 bit word
 * address, HWREF 8.12), so a mirrored resource holds two nodes.
 */

struct pcx_lmem_mgr {
	struct ttm_resource_manager man;
	struct drm_mm mm;
	spinlock_t lock;
	u32 bank_pages;
};

struct pcx_lmem_node {
	struct ttm_resource base;
	struct drm_mm_node node[2];
	bool mirror;
};

static inline struct pcx_lmem_mgr *to_lmem_mgr(struct ttm_resource_manager *man)
{
	return container_of(man, struct pcx_lmem_mgr, man);
}

static inline struct pcx_lmem_node *to_lmem_node(struct ttm_resource *res)
{
	return container_of(res, struct pcx_lmem_node, base);
}

static bool pcx_bo_mirror(struct ttm_buffer_object *tbo)
{
	return ttm_to_pcx_bo(tbo)->flags & PCX_GEM_LOCAL_MIRROR;
}

/* TSP blocks from the bottom of bank 0, other textures from the top down */
static bool pcx_bo_tsp(struct ttm_buffer_object *tbo)
{
	return ttm_to_pcx_bo(tbo)->flags & PCX_GEM_LOCAL_TSP;
}

/*
 * Lowest bank 0 range in [fpfn, lpfn) whose bank 1 twin is free: insert
 * in bank 0, reserve the twin, on a collision retry above the colliding
 * bank 1 node
 */
static int pcx_lmem_insert_mirror(struct pcx_lmem_mgr *mgr, struct pcx_lmem_node *n,
				  u32 pages, u32 align, u64 fpfn, u64 lpfn)
{
	struct drm_mm_node *e;
	u64 start = fpfn;
	int ret;

	lpfn = min_t(u64, lpfn, mgr->bank_pages);
	while (start + pages <= lpfn) {
		u64 next = 0;

		memset(&n->node[0], 0, sizeof(n->node[0]));
		ret = drm_mm_insert_node_in_range(&mgr->mm, &n->node[0], pages, align, 0,
						  start, lpfn, DRM_MM_INSERT_LOW);
		if (ret)
			return ret;

		memset(&n->node[1], 0, sizeof(n->node[1]));
		n->node[1].start = n->node[0].start + mgr->bank_pages;
		n->node[1].size = pages;
		if (!drm_mm_reserve_node(&mgr->mm, &n->node[1]))
			return 0;

		drm_mm_for_each_node_in_range(e, &mgr->mm, n->node[1].start,
					      n->node[1].start + pages)
			next = max(next, e->start + e->size);
		start = next > n->node[1].start ? next - mgr->bank_pages :
						  n->node[0].start + 1;
		drm_mm_remove_node(&n->node[0]);
	}
	return -ENOSPC;
}

static int pcx_lmem_alloc(struct ttm_resource_manager *man, struct ttm_buffer_object *bo,
			  const struct ttm_place *place, struct ttm_resource **res)
{
	struct pcx_lmem_mgr *mgr = to_lmem_mgr(man);
	struct pcx_lmem_node *n;
	u64 lpfn = place->lpfn ? place->lpfn : man->size;
	u32 pages = PFN_UP(bo->base.size);
	int ret;

	n = kzalloc_obj(*n);
	if (!n)
		return -ENOMEM;
	n->mirror = pcx_bo_mirror(bo);
	ttm_resource_init(bo, place, &n->base);

	spin_lock(&mgr->lock);
	if (n->mirror)
		ret = pcx_lmem_insert_mirror(mgr, n, pages / 2, bo->page_alignment,
					     place->fpfn, lpfn);
	else
		ret = drm_mm_insert_node_in_range(&mgr->mm, &n->node[0], pages,
						  bo->page_alignment, 0, place->fpfn, lpfn,
						  pcx_bo_tsp(bo) ? DRM_MM_INSERT_LOW :
								   DRM_MM_INSERT_HIGH);
	spin_unlock(&mgr->lock);

	if (ret) {
		ttm_resource_fini(man, &n->base);
		kfree(n);
		return ret;
	}
	n->base.start = n->node[0].start;
	*res = &n->base;
	return 0;
}

static void pcx_lmem_free(struct ttm_resource_manager *man, struct ttm_resource *res)
{
	struct pcx_lmem_mgr *mgr = to_lmem_mgr(man);
	struct pcx_lmem_node *n = to_lmem_node(res);

	spin_lock(&mgr->lock);
	drm_mm_remove_node(&n->node[0]);
	if (n->mirror)
		drm_mm_remove_node(&n->node[1]);
	spin_unlock(&mgr->lock);
	ttm_resource_fini(man, res);
	kfree(n);
}

static bool pcx_node_in(const struct drm_mm_node *node, const struct ttm_place *place)
{
	return node->start >= place->fpfn &&
	       (!place->lpfn || node->start + node->size <= place->lpfn);
}

static bool pcx_node_hits(const struct drm_mm_node *node, const struct ttm_place *place)
{
	return place->fpfn < node->start + node->size &&
	       (!place->lpfn || place->lpfn > node->start);
}

static bool pcx_lmem_intersects(struct ttm_resource_manager *man, struct ttm_resource *res,
				const struct ttm_place *place, size_t size)
{
	struct pcx_lmem_node *n = to_lmem_node(res);

	return pcx_node_hits(&n->node[0], place) ||
	       (n->mirror && pcx_node_hits(&n->node[1], place));
}

static bool pcx_lmem_compatible(struct ttm_resource_manager *man, struct ttm_resource *res,
				const struct ttm_place *place, size_t size)
{
	return pcx_node_in(&to_lmem_node(res)->node[0], place);
}

static void pcx_lmem_debug(struct ttm_resource_manager *man, struct drm_printer *p)
{
	struct pcx_lmem_mgr *mgr = to_lmem_mgr(man);

	spin_lock(&mgr->lock);
	drm_mm_print(&mgr->mm, p);
	spin_unlock(&mgr->lock);
}

static const struct ttm_resource_manager_func pcx_lmem_mgr_func = {
	.alloc = pcx_lmem_alloc,
	.free = pcx_lmem_free,
	.intersects = pcx_lmem_intersects,
	.compatible = pcx_lmem_compatible,
	.debug = pcx_lmem_debug,
};

/* ================================================================
 * TTM device
 */

static struct ttm_tt *pcx_ttm_tt_create(struct ttm_buffer_object *bo, u32 page_flags)
{
	struct ttm_tt *tt = kzalloc_obj(*tt);

	if (!tt)
		return NULL;
	if (ttm_tt_init(tt, bo, page_flags, ttm_cached, 0)) {
		kfree(tt);
		return NULL;
	}
	return tt;
}

static void pcx_ttm_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
	ttm_tt_fini(tt);
	kfree(tt);
}

static void pcx_evict_flags(struct ttm_buffer_object *bo, struct ttm_placement *placement)
{
	static const struct ttm_place sys = { .mem_type = TTM_PL_SYSTEM };

	placement->num_placement = 1;
	placement->placement = &sys;
}

/* New local memory is cleared: it may hold another client's data */
static void pcx_lmem_clear(struct pcx_device *ldev, struct ttm_resource *res)
{
	struct pcx_lmem_node *n = to_lmem_node(res);
	int i;

	for (i = 0; i < (n->mirror ? 2 : 1); i++)
		memset_io(ldev->lmem + (n->node[i].start << PAGE_SHIFT), 0,
			  n->node[i].size << PAGE_SHIFT);
}

static int pcx_bo_move(struct ttm_buffer_object *bo, bool evict,
		       struct ttm_operation_ctx *ctx, struct ttm_resource *new_mem,
		       struct ttm_place *hop)
{
	struct pcx_device *ldev = bdev_to_pcx(bo->bdev);
	int ret;

	if (!bo->resource) {
		if (new_mem->mem_type == TTM_PL_VRAM)
			pcx_lmem_clear(ldev, new_mem);
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}
	/* Only at teardown: pinned bos never move */
	ret = ttm_bo_wait_ctx(bo, ctx);
	if (ret)
		return ret;
	if (bo->resource->mem_type == TTM_PL_SYSTEM && !bo->ttm) {
		ttm_bo_move_null(bo, new_mem);
		return 0;
	}
	return ttm_bo_move_memcpy(bo, ctx, new_mem);
}

static int pcx_io_mem_reserve(struct ttm_device *bdev, struct ttm_resource *mem)
{
	struct pcx_device *ldev = bdev_to_pcx(bdev);

	switch (mem->mem_type) {
	case TTM_PL_SYSTEM:
		break;
	case TTM_PL_VRAM:
		mem->bus.offset = (mem->start << PAGE_SHIFT) + ldev->lmem_base;
		mem->bus.is_iomem = true;
		mem->bus.caching = ttm_write_combined;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

/* Mirrored bos: the first half maps the bank 0 range, the second bank 1 */
static unsigned long pcx_io_mem_pfn(struct ttm_buffer_object *bo, unsigned long page_offset)
{
	struct pcx_lmem_node *n = to_lmem_node(bo->resource);
	struct pcx_device *ldev = bdev_to_pcx(bo->bdev);
	u64 page = n->node[0].start + page_offset;

	if (n->mirror && page_offset >= n->node[0].size)
		page = n->node[1].start + page_offset - n->node[0].size;
	return (ldev->lmem_base >> PAGE_SHIFT) + page;
}

static const struct ttm_device_funcs pcx_ttm_funcs = {
	.ttm_tt_create = pcx_ttm_tt_create,
	.ttm_tt_destroy = pcx_ttm_tt_destroy,
	.eviction_valuable = ttm_bo_eviction_valuable,
	.evict_flags = pcx_evict_flags,
	.move = pcx_bo_move,
	.io_mem_reserve = pcx_io_mem_reserve,
	.io_mem_pfn = pcx_io_mem_pfn,
};

int pcx_lmem_init(struct pcx_device *ldev)
{
	struct drm_device *dev = &ldev->drm;
	struct pcx_lmem_mgr *mgr;
	int ret;

	ret = ttm_device_init(&ldev->bdev, &pcx_ttm_funcs, dev->dev,
			      dev->anon_inode->i_mapping, dev->vma_offset_manager, 0);
	if (ret)
		return ret;

	mgr = kzalloc_obj(*mgr);
	if (!mgr) {
		ttm_device_fini(&ldev->bdev);
		return -ENOMEM;
	}
	mgr->bank_pages = PCX_LMEM_BANK >> PAGE_SHIFT;
	spin_lock_init(&mgr->lock);
	mgr->man.use_tt = false;
	mgr->man.func = &pcx_lmem_mgr_func;
	ttm_resource_manager_init(&mgr->man, &ldev->bdev, ldev->lmem_size >> PAGE_SHIFT);
	drm_mm_init(&mgr->mm, 0, ldev->lmem_size >> PAGE_SHIFT);
	ttm_set_driver_manager(&ldev->bdev, TTM_PL_VRAM, &mgr->man);
	ttm_resource_manager_set_used(&mgr->man, true);
	return 0;
}

void pcx_lmem_fini(struct pcx_device *ldev)
{
	struct ttm_resource_manager *man = ttm_manager_type(&ldev->bdev, TTM_PL_VRAM);
	struct pcx_lmem_mgr *mgr;

	if (man) {
		mgr = to_lmem_mgr(man);
		ttm_resource_manager_set_used(man, false);
		ttm_resource_manager_evict_all(&ldev->bdev, man);
		spin_lock(&mgr->lock);
		drm_mm_takedown(&mgr->mm);
		spin_unlock(&mgr->lock);
		ttm_resource_manager_cleanup(man);
		ttm_set_driver_manager(&ldev->bdev, TTM_PL_VRAM, NULL);
		kfree(mgr);
	}
	ttm_device_fini(&ldev->bdev);
}

u64 pcx_lmem_avail(struct pcx_device *ldev)
{
	struct ttm_resource_manager *man = ttm_manager_type(&ldev->bdev, TTM_PL_VRAM);

	return ldev->lmem_size - ttm_resource_manager_usage(man);
}

/* ================================================================
 * Buffer objects
 */

static void pcx_gem_free(struct drm_gem_object *gem)
{
	struct ttm_buffer_object *tbo = container_of(gem, struct ttm_buffer_object, base);

	if (tbo->pin_count) {
		ttm_bo_reserve(tbo, false, false, NULL);
		ttm_bo_unpin(tbo);
		ttm_bo_unreserve(tbo);
	}
	ttm_bo_fini(tbo);
}

static const struct drm_gem_object_funcs pcx_lmem_gem_funcs = {
	.free = pcx_gem_free,
	.mmap = drm_gem_ttm_mmap,
	.print_info = drm_gem_ttm_print_info,
};

bool pcx_gem_is_local(struct drm_gem_object *gem)
{
	return gem->funcs == &pcx_lmem_gem_funcs;
}

static void pcx_bo_destroy(struct ttm_buffer_object *tbo)
{
	drm_gem_object_release(&tbo->base);
	kfree(ttm_to_pcx_bo(tbo));
}

/*
 * size bytes (per bank with PCX_GEM_LOCAL_MIRROR), placed now and pinned;
 * fixed: byte offset for the kernel's areas, U64_MAX anywhere
 */
int pcx_bo_create(struct pcx_device *ldev, u64 size, u32 flags, u64 fixed,
		  struct pcx_bo **pbo)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	u64 bytes, limit = ldev->lmem_size;
	struct drm_gem_object *gem;
	struct pcx_bo *bo;
	int ret;

	size = PAGE_ALIGN(size);
	if (flags & PCX_GEM_LOCAL_MIRROR)
		limit = PCX_LMEM_BANK;
	if (flags & PCX_GEM_LOCAL_TSP)
		limit = min_t(u64, limit, PCX_TSP_LIMIT);
	if (!size || size > limit || (fixed != U64_MAX && (flags & PCX_GEM_LOCAL_MIRROR)))
		return -EINVAL;
	bytes = (flags & PCX_GEM_LOCAL_MIRROR) ? 2 * size : size;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;
	gem = &bo->tbo.base;
	gem->funcs = &pcx_lmem_gem_funcs;
	drm_gem_private_object_init(&ldev->drm, gem, bytes);

	bo->flags = flags;
	bo->place.mem_type = TTM_PL_VRAM;
	bo->place.lpfn = limit >> PAGE_SHIFT;
	if (fixed != U64_MAX) {
		bo->place.fpfn = fixed >> PAGE_SHIFT;
		bo->place.lpfn = (fixed + size) >> PAGE_SHIFT;
	}
	bo->placement.num_placement = 1;
	bo->placement.placement = &bo->place;
	bo->tbo.bdev = &ldev->bdev;

	/* Reserved until pinned, so no other allocation evicts it; on
	 * failure pcx_bo_destroy() releases the object
	 */
	ret = ttm_bo_init_reserved(&ldev->bdev, &bo->tbo, ttm_bo_type_device,
				   &bo->placement, 0, &ctx, NULL, NULL, pcx_bo_destroy);
	if (ret)
		return ret;
	ttm_bo_pin(&bo->tbo);
	ttm_bo_unreserve(&bo->tbo);
	*pbo = bo;
	return 0;
}

void pcx_bo_put(struct pcx_bo *bo)
{
	drm_gem_object_put(&bo->tbo.base);
}

/* ================================================================
 * Kernel areas
 */

/* Two opaque white RGB555 texels (vendor TranslucentControlWord) */
u32 pcx_white_texel(void)
{
	return PCX_WHITE_TEXEL_OFF / 2;
}

/* 32 x 32 ARGB4444, transparency 15 - x / 2 (vendor VertexFogControlWord) */
u32 pcx_fog_ramp(void)
{
	return (PCX_FOG_RAMP_OFF / 2) | PCX_TEX_16BIT | PCX_TEX_4444;
}

/*
 * Vendor loop (SetupOverflowArea): twiddled offsets stepped per x and y,
 * every word holds two texels of the same x
 */
static void pcx_lmem_write_rsvd(struct pcx_device *ldev)
{
	u32 x, y, ox, oy = 0;

	writel(0x7fff7fff, ldev->lmem + PCX_WHITE_TEXEL_OFF);
	for (y = 0; y < 32; y++) {
		ox = 0;
		for (x = 0; x < 32; x++) {
			u32 a = 15 - (x >> 1);

			writel(0x0fff0fff | a << 12 | a << 28,
			       ldev->lmem + PCX_FOG_RAMP_OFF + 4 * ((ox | oy) >> 1));
			ox = (ox + 0x5556) & 0xaaaa;
		}
		oy = (oy + 0x2aab) & 0x5555;
	}
}

/*
 * The first page (tags below 512, white texel, fog ramp) and the ISP out
 * of cache plane area at ISP_BASE 0x80000: 2 MB if counted in dwords
 * (INFERRED; the vendor allocates the area at the bottom of bank B,
 * Source/win32/texif.c SetupOverflowArea)
 */
int pcx_lmem_reserve(struct pcx_device *ldev)
{
	int ret;

	ret = pcx_bo_create(ldev, PCX_LMEM_RSVD, 0, 0, &ldev->rsvd_bo);
	if (ret)
		return ret;
	ret = pcx_bo_create(ldev, ldev->chip->ooc_bytes, 0, PCX_LMEM_BANK, &ldev->ooc_bo);
	if (ret) {
		pcx_bo_put(ldev->rsvd_bo);
		ldev->rsvd_bo = NULL;
		return ret;
	}
	pcx_lmem_write_rsvd(ldev);
	return 0;
}

void pcx_lmem_release(struct pcx_device *ldev)
{
	if (ldev->ooc_bo)
		pcx_bo_put(ldev->ooc_bo);
	if (ldev->rsvd_bo)
		pcx_bo_put(ldev->rsvd_bo);
	ldev->ooc_bo = NULL;
	ldev->rsvd_bo = NULL;
}
