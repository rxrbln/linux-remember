// SPDX-License-Identifier: GPL-2.0-only
/*
 * SGI VPro (Odyssey) GEM: SYSTEM objects in shmem, BOARD objects in the
 * board memory pool after the display set, and the display set's screen
 * buffers (MEM §1-2).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/sizes.h>
#include <linux/slab.h>

#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>
#include <drm/drm_vma_manager.h>
#include <drm/odyssey_drm.h>

#include "odyssey_drv.h"

#define TILE_PX		16
#define POOL_ALIGN	0x400	/* 16 KiB in units: safe for every traced placement (MEM §1.4) */

/* 16x16 pixel tiles, columns even and at least 2 (MEM §1.2, §1.3) */
static u32 tile_cols(u32 w)
{
	return max(2u, ALIGN(DIV_ROUND_UP(w, TILE_PX), 2));
}

static void odsy_board_free(struct drm_gem_object *obj)
{
	struct odsy_device *odsy = to_odsy(obj->dev);
	struct odsy_bo *bo = to_odsy_bo(obj);
	int p;

	/* never under submit_lock: DMA ops drop their references from retire_work */
	mutex_lock(&odsy->submit_lock);
	if (odsy->sel_draw == bo || odsy->sel_read == bo) {
		odsy->sel_valid = false;
		odsy->sel_draw = NULL;
		odsy->sel_read = NULL;
	}
	mutex_unlock(&odsy->submit_lock);
	if (bo->win)
		odsy_window_free(odsy, bo);
	/* the board may still read or write it (no board after removal) */
	for (p = 0; p < ODSY_NPORTS && !READ_ONCE(odsy->gone); p++)
		if (bo->last_use[p])
			odsy_fence_wait_kernel(odsy, p, bo->last_use[p], 2LL * NSEC_PER_SEC);
	if (drm_mm_node_allocated(&bo->node)) {
		mutex_lock(&odsy->mm_lock);
		drm_mm_remove_node(&bo->node);
		mutex_unlock(&odsy->mm_lock);
	}
	drm_gem_object_release(obj);
	kfree(bo);
}

const struct drm_gem_object_funcs odsy_board_funcs = {
	.free = odsy_board_free,
};

static struct odsy_bo *odsy_bo_alloc(struct odsy_device *odsy, u64 bytes)
{
	struct odsy_bo *bo = kzalloc(sizeof(*bo), GFP_KERNEL);

	if (!bo)
		return NULL;
	bo->base.funcs = &odsy_board_funcs;
	drm_gem_private_object_init(&odsy->drm, &bo->base, PAGE_ALIGN(bytes));
	return bo;
}

static u32 depth_bytes(u32 code)
{
	switch (code) {
	case 4: return 32;
	case 3: return 16;
	case 2: return 8;
	}
	return 0;
}

static bool odsy_configfb;
module_param_named(configfb, odsy_configfb, bool, 0444);
MODULE_PARM_DESC(configfb, "Configure the display set as IRIX's X server (16 bytes per pixel), else keep the PROM's (default off until tested)");

/*
 * BRDMGRconfigFb as Xsgi requests it without a timing table (variants
 * reference §3.1, §5; MEM §1.2): {1280, 1024, 16, 0}, {1280, 720, 16, 0} on
 * widget revision 2, extra code 1 (hardware accumulation table) on 128 MiB.
 * odsyConfigFb's stream (X start, x-scene, T): DFIFO level poll, then
 * 0x2800 overlay, 0x2801 main, 0x2802 0, 0x2803 0, 0x2807 pitch, 0x2809 depth.
 */
static int odsy_config_fb(struct odsy_device *odsy)
{
	u32 w = 1280, h = odsy_buzz_a2(odsy) ? 720 : 1024, cols = tile_cols(w), code = 3;
	u32 rows = DIV_ROUND_UP(h, TILE_PX), ovl, s[12];
	int ret;

	ovl = ALIGN(ODSY_FB_BASE_UNIT + cols * rows * TILE_PX * TILE_PX * depth_bytes(code) / ODSY_UNIT,
		    0x800);
	s[0] = DBE_HDR(3, DBE_OVL_BASE, 1);
	s[1] = ovl;
	s[2] = DBE_HDR(3, DBE_MAIN_BASE, 1);
	s[3] = ODSY_FB_BASE_UNIT;
	s[4] = DBE_HDR(3, DBE_WIDTH, 1);
	s[5] = 0;
	s[6] = DBE_HDR(3, DBE_HEIGHT, 1);
	s[7] = 0;
	s[8] = DBE_HDR(3, DBE_PITCH, 1);
	s[9] = cols;
	s[10] = DBE_HDR(3, DBE_DEPTH, 1);
	s[11] = code;
	mutex_lock(&odsy->hw_lock);
	ret = odsy_dbe_stream(odsy, s, ARRAY_SIZE(s));
	mutex_unlock(&odsy->hw_lock);
	if (ret)
		return ret;
	odsy->configured = true;
	odsy->scan_base = ODSY_FB_BASE_UNIT;
	odsy->scan_pitch16 = cols;
	odsy->scan_depth = code;
	odsy->ovl_base = ovl;
	odsy->prom_w = w;
	odsy->prom_h = h;
	drm_info(&odsy->drm, "display set configured as %ux%u/16/%u (X server's ConfigFb)\n",
		 w, h, odsy->mem_bytes == SZ_128M ? 1 : 0);
	return 0;
}

/*
 * The display set is the PROM's ConfigFb (DBE 0x2801 main base, 0x2807
 * pitch in tiles, 0x2809 depth code; not rewritten).  The extras have no
 * hardware state (MEM §1.2, §2b.4): the kernel reserves them by the ConfigFb
 * rule as IRIX's X server requests them: code 1 (the hardware accumulation
 * buffer) on 128 MiB boards only, none on 32 and 64 MiB (VAR §3.1, T) or
 * when the set would not fit.
 */
int odsy_mm_init(struct odsy_device *odsy)
{
	u32 bpp, rows, cols, ovl_rd;
	u64 units, main, ovl, ovl_end, ext0, ext_size, end;
	struct odsy_bo *bo;
	int i, code, ret;

	if (odsy_configfb) {
		ret = odsy_config_fb(odsy);
		if (ret)
			drm_warn(&odsy->drm, "ConfigFb stream failed (%d), PROM display set kept\n", ret);
	}
	if (odsy->configured) {
		ovl_rd = odsy->ovl_base;
	} else {
		odsy->scan_base = odsy_dbe_read(odsy, DBE_MAIN_BASE);
		odsy->scan_pitch16 = odsy_dbe_read(odsy, DBE_PITCH);
		odsy->scan_depth = odsy_dbe_read(odsy, DBE_DEPTH);
		ovl_rd = odsy_dbe_read(odsy, DBE_OVL_BASE);
		odsy->prom_w = odsy_dbe_read(odsy, DBE_WIDTH);
		odsy->prom_h = odsy_dbe_read(odsy, DBE_HEIGHT);
	}
	if (odsy->scan_base != ODSY_FB_BASE_UNIT || !odsy->scan_pitch16 || odsy->scan_pitch16 > 256) {
		drm_warn(&odsy->drm, "display set reads base %x pitch %x, ConfigFb layout assumed\n",
			 odsy->scan_base, odsy->scan_pitch16);
		odsy->scan_base = ODSY_FB_BASE_UNIT;
		odsy->scan_pitch16 = tile_cols(odsy->prom_w ? odsy->prom_w : 1280);
	}
	if (odsy->prom_w < 640 || odsy->prom_w > odsy->scan_pitch16 * TILE_PX ||
	    odsy->prom_h < 480 || odsy->prom_h > 2048) {
		drm_warn(&odsy->drm, "PROM size reads %ux%u, 1280x1024 assumed\n",
			 odsy->prom_w, odsy->prom_h);
		odsy->prom_w = min(1280u, odsy->scan_pitch16 * TILE_PX);
		odsy->prom_h = 1024;
	}
	odsy->cur_w = odsy->prom_w;
	odsy->cur_h = odsy->prom_h;

	/* the screen buffers: front and back of the main buffer (MEM §2.2) */
	for (i = 0; i < 2; i++) {
		bo = odsy_bo_alloc(odsy, (u64)odsy->scan_pitch16 * TILE_PX * 4 * odsy->prom_h);
		if (!bo) {
			odsy_mm_fini(odsy);
			return -ENOMEM;
		}
		bo->screen = i + 1;
		bo->type = ODYSSEY_GEM_TYPE_COLOR;
		bo->width = odsy->prom_w;
		bo->height = odsy->prom_h;
		bo->cpp = 4;
		bo->board_base = odsy->scan_base;
		bo->pitch16 = odsy->scan_pitch16;
		odsy->screen[i] = bo;
	}

	bpp = depth_bytes(odsy->scan_depth);
	cols = odsy->scan_pitch16;
	rows = DIV_ROUND_UP(odsy->prom_h, TILE_PX);
	/* overlay entry: DBE 0x2800 as ConfigFb wrote it, else the ConfigFb rule */
	if (bpp) {
		main = (u64)cols * rows * TILE_PX * TILE_PX * bpp / ODSY_UNIT;
		ovl = ALIGN(odsy->scan_base + main, 0x800);
		if (ovl_rd && ovl_rd != ovl)
			drm_info(&odsy->drm, "overlay base %x, ConfigFb rule gives %llx\n", ovl_rd, ovl);
		odsy->ovl_base = ovl_rd ? ovl_rd : ovl;
	} else {
		odsy->ovl_base = ovl_rd;
	}
	if (!bpp) {
		drm_warn(&odsy->drm, "depth code %u unknown: no board memory objects\n",
			 odsy->scan_depth);
		return 0;
	}
	units = odsy->mem_bytes / ODSY_UNIT;
	ovl_end = odsy->ovl_base + (u64)cols * rows * TILE_PX * TILE_PX * 2 / ODSY_UNIT;
	/* extras: packed after the overlay end rounded to 0x800 units, 8 bytes per pixel */
	ext0 = ALIGN(ovl_end, 0x800);
	ext_size = (u64)cols * rows * TILE_PX * TILE_PX * 8 / ODSY_UNIT;
	for (code = odsy->mem_bytes == SZ_128M ? 1 : 0; code >= 0; code--) {
		end = code ? ext0 + 2 * code * ext_size : ovl_end;
		end = ALIGN(end, 4 * 512);
		if (end < units)
			break;
	}
	if (code < 0) {
		drm_warn(&odsy->drm, "display set ends beyond %llu MiB: no board memory objects\n",
			 odsy->mem_bytes >> 20);
		return 0;
	}
	odsy->fb_end_units = end;
	odsy->extra_code = code;
	for (i = 0; i < 2 * code; i++)
		odsy->extra_base[i] = ext0 + i * ext_size;
	drm_mm_init(&odsy->mm, end, units - end);
	odsy->mm_ready = true;
	drm_info(&odsy->drm, "%llu MiB board memory, display set %ux%u depth code %u extras %d, pool from unit %llx\n",
		 odsy->mem_bytes >> 20, odsy->prom_w, odsy->prom_h, odsy->scan_depth, code, end);
	return 0;
}

/* the pool lives as long as the DRM device: client objects can outlast an unbind */
static void odsy_mm_release(struct drm_device *drm, void *arg)
{
	struct odsy_device *odsy = to_odsy(drm);

	if (odsy->mm_ready)
		drm_mm_takedown(&odsy->mm);
	odsy->mm_ready = false;
}

int odsy_mm_register(struct odsy_device *odsy)
{
	return drmm_add_action(&odsy->drm, odsy_mm_release, NULL);
}

void odsy_mm_fini(struct odsy_device *odsy)
{
	int i;

	for (i = 0; i < 2; i++) {
		if (odsy->screen[i])
			drm_gem_object_put(&odsy->screen[i]->base);
		odsy->screen[i] = NULL;
	}
}

int odsy_ioctl_gem_create(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct odsy_device *odsy = to_odsy(drm);
	struct drm_odyssey_gem_create *a = data;
	struct drm_gem_shmem_object *shmem;
	struct odsy_bo *bo;
	u64 bytes;
	u32 cols;
	int ret;

	if (a->domain == ODYSSEY_GEM_DOMAIN_WINDOW)
		return odsy_window_create(odsy, file, a);
	if (a->flags || a->pad)
		return -EINVAL;
	if (a->domain == ODYSSEY_GEM_DOMAIN_SYSTEM) {
		if (!a->size || a->size > (1ull << 31))
			return -EINVAL;
		shmem = drm_gem_shmem_create(drm, PAGE_ALIGN(a->size));
		if (IS_ERR(shmem))
			return PTR_ERR(shmem);
		ret = drm_gem_handle_create(file, &shmem->base, &a->handle);
		drm_gem_object_put(&shmem->base);
		return ret;
	}
	if (a->domain != ODYSSEY_GEM_DOMAIN_BOARD ||
	    (a->size && a->type != ODYSSEY_GEM_TYPE_TEXTURE) ||
	    a->type > ODYSSEY_GEM_TYPE_TEXTURE || !a->width || !a->height ||
	    a->width > 4096 || a->height > 4096)
		return -EINVAL;
	/* 2, 4, 8 bytes per element; 1 is refused by MMalloc too (MEM §1.3) */
	if (a->cpp != 2 && a->cpp != 4 && a->cpp != 8)
		return -EINVAL;
	if (!odsy->mm_ready)
		return -ENODEV;
	cols = tile_cols(a->width);
	bytes = (u64)cols * DIV_ROUND_UP(a->height, TILE_PX) * TILE_PX * TILE_PX * a->cpp;
	/* a texture group holds its levels (and 3-D slices) back to back (texture reference §1.1) */
	if (a->size) {
		if (a->size < bytes || a->size > odsy->mem_bytes)
			return -EINVAL;
		bytes = ALIGN(a->size, ODSY_UNIT);
	}
	bo = odsy_bo_alloc(odsy, bytes);
	if (!bo)
		return -ENOMEM;
	mutex_lock(&odsy->mm_lock);
	ret = drm_mm_insert_node_generic(&odsy->mm, &bo->node, bytes / ODSY_UNIT, POOL_ALIGN, 0,
					 DRM_MM_INSERT_BEST);
	mutex_unlock(&odsy->mm_lock);
	if (ret) {
		drm_gem_object_put(&bo->base);
		return ret == -ENOSPC ? -ENOMEM : ret;
	}
	bo->type = a->type;
	bo->width = a->width;
	bo->height = a->height;
	bo->cpp = a->cpp;
	bo->board_base = bo->node.start;
	bo->pitch16 = cols;
	/* no client sees board memory another one left */
	ret = odsy_dma_zero(odsy, bo);
	if (!ret)
		ret = drm_gem_handle_create(file, &bo->base, &a->handle);
	drm_gem_object_put(&bo->base);
	return ret;
}

int odsy_ioctl_gem_info(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_odyssey_gem_info *a = data;
	struct drm_gem_object *obj = drm_gem_object_lookup(file, a->handle);
	struct odsy_bo *bo;

	if (!obj)
		return -ENOENT;
	a->size = obj->size;
	if (odsy_is_board(obj)) {
		bo = to_odsy_bo(obj);
		a->domain = bo->win ? ODYSSEY_GEM_DOMAIN_WINDOW : ODYSSEY_GEM_DOMAIN_BOARD;
		a->board_base = bo->board_base;
		a->pitch16 = bo->pitch16;
		a->width = bo->width;
		a->height = bo->height;
	} else {
		a->domain = ODYSSEY_GEM_DOMAIN_SYSTEM;
		a->board_base = a->pitch16 = a->width = a->height = 0;
	}
	drm_gem_object_put(obj);
	return 0;
}

int odsy_ioctl_gem_mmap_offset(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_odyssey_gem_mmap_offset *a = data;
	struct drm_gem_object *obj = drm_gem_object_lookup(file, a->handle);
	int ret;

	if (!obj)
		return -ENOENT;
	ret = odsy_is_board(obj) ? -EINVAL : drm_gem_create_mmap_offset(obj);
	if (!ret)
		a->offset = drm_vma_node_offset_addr(&obj->vma_node);
	drm_gem_object_put(obj);
	return ret;
}

int odsy_ioctl_screen(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct odsy_device *odsy = to_odsy(drm);
	struct drm_odyssey_screen *a = data;
	int ret, i;

	if (!odsy->screen[0])
		return -ENODEV;
	ret = drm_gem_handle_create(file, &odsy->screen[0]->base, &a->front_handle);
	if (ret)
		return ret;
	ret = drm_gem_handle_create(file, &odsy->screen[1]->base, &a->back_handle);
	if (ret) {
		drm_gem_handle_delete(file, a->front_handle);
		return ret;
	}
	a->width = odsy->screen[0]->width;
	a->height = odsy->screen[0]->height;
	a->cpp = odsy->screen[0]->cpp;
	switch (odsy->scan_depth) {
	case 4: a->depth = 32; break;
	case 3: a->depth = 16; break;
	case 2: a->depth = 8; break;
	default: a->depth = 0; break;
	}
	a->extra_code = odsy->extra_code;
	for (i = 0; i < ODYSSEY_SCREEN_EXTRAS; i++) {
		a->extra_base[i] = odsy->extra_base[i];
		a->extra_pitch16[i] = odsy->extra_base[i] ? odsy->scan_pitch16 : 0;
	}
	a->flags = READ_ONCE(odsy->stereo) ? ODYSSEY_SCREEN_STEREO : 0;
	return 0;
}
