/* r128_gart.c -- AGP and PCI GART for r128 -*- linux-c -*-
 *
 * AGP and PCI GART bus master window of the ATI Rage 128 driver, based on
 * the DRI1 X driver AGP setup and the DRI1 ati_pcigart code.
 *
 * Created: Wed Dec 13 21:52:19 2000 by gareth@valinux.com
 *
 * Copyright 2000 VA Linux Systems, Inc., Sunnyvale, California.
 * Copyright 2026 René Rebe <rene@exactco.de>
 * All Rights Reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the next
 * paragraph) shall be included in all copies or substantial portions of the
 * Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * PRECISION INSIGHT AND/OR ITS SUPPLIERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/slab.h>

#include <drm/ttm/ttm_tt.h>

#include "r128_drv.h"

static int r128_agpmode = 1;
module_param_named(agpmode, r128_agpmode, int, 0444);
MODULE_PARM_DESC(agpmode, "AGP mode (0 = PCI GART only, 1 = default like the X driver, 2, 4)");

static int r128_gart_textures = -1;
module_param_named(gart_textures, r128_gart_textures, int, 0444);
MODULE_PARM_DESC(gart_textures, "Textures in bus master memory (-1 = AGP only, 0 = never, 1 = AGP and PCI GART)");

/* ================================================================
 * AGP
 */

#if IS_ENABLED(CONFIG_AGP)

static u32 r128_agp_aper_bits(u32 size)
{
	switch (size) {
	case SZ_4M:
		return R128_AGP_APER_SIZE_4MB;
	case SZ_8M:
		return R128_AGP_APER_SIZE_8MB;
	case SZ_16M:
		return R128_AGP_APER_SIZE_16MB;
	default:
		return R128_AGP_APER_SIZE_32MB;
	}
}

static int r128_agp_init(struct r128_device *rdev)
{
	struct pci_dev *pdev = to_pci_dev(rdev->drm.dev);
	struct agp_kern_info info;
	u32 rates, mode;
	u64 size;
	int ret;

	if (!r128_agpmode || !rdev->agp_card)
		return 0;

	rdev->agp_bridge = agp_backend_acquire(pdev);
	if (!rdev->agp_bridge) {
		drm_info(&rdev->drm, "AGP unavailable, using PCI GART\n");
		return 0;
	}

	ret = agp_copy_info(rdev->agp_bridge, &info);
	if (ret)
		goto err_release;

	/* Select one of the 1x/2x/4x rates supported by both sides */
	rates = info.mode & 0x7;
	if (r128_agpmode > 0)
		rates &= (r128_agpmode << 1) - 1;
	if (!rates) {
		ret = -EINVAL;
		goto err_release;
	}
	mode = (info.mode & ~0x7) | (1 << __fls(rates));
	agp_enable(rdev->agp_bridge, mode);

	/* The chip decodes a power of two window at the aperture base */
	size = (u64)info.aper_size * SZ_1M;
	if (size < SZ_4M || !is_power_of_2(size)) {
		ret = -ENOSPC;
		goto err_release;
	}

	rdev->agp = true;
	rdev->agp_gart_idle = info.device && info.device->vendor == PCI_VENDOR_ID_APPLE;
	rdev->agp_base = info.aper_base;
	rdev->gart_size = min_t(u64, size, R128_GART_MAX_SIZE);
	rdev->agp_aper_size = r128_agp_aper_bits(rdev->gart_size);

	drm_info(&rdev->drm, "AGP %ux, %zu MiB aperture%s\n", 1 << __fls(rates),
		 info.aper_size,
		 rdev->agp_gart_idle ? ", GART updates with the engine idle" : "");
	return 0;

err_release:
	agp_backend_release(rdev->agp_bridge);
	rdev->agp_bridge = NULL;
	drm_info(&rdev->drm, "AGP setup failed (%d), using PCI GART\n", ret);
	return 0;
}

static void r128_agp_fini(struct r128_device *rdev)
{
	if (!rdev->agp_bridge)
		return;
	agp_backend_release(rdev->agp_bridge);
	rdev->agp_bridge = NULL;
	rdev->agp = false;
}

/*
 * The Apple UniNorth AGP bridge locks up when its GART TLB is invalidated
 * while the device fetches through the aperture; bus mastering stays dead
 * until a reboot.  There the GART is updated only with everything committed
 * consumed and the engine idle, ring commits wait meanwhile.
 */
static void r128_agp_update_begin(struct r128_device *rdev)
{
	unsigned long timeout = jiffies + R128_LOCKUP_TIMEOUT;

	mutex_lock(&rdev->gart_lock);
	while (rdev->agp_gart_idle && !r128_engine_idle(rdev)) {
		if (time_after(jiffies, timeout)) {
			drm_warn(&rdev->drm, "engine busy during an AGP GART update\n");
			break;
		}
		usleep_range(20, 100);
	}
}

static void r128_agp_update_end(struct r128_device *rdev)
{
	mutex_unlock(&rdev->gart_lock);
}

/* The first unbind keeps the agp_memory, only a released one binds anew */
static void r128_agp_tt_release(struct ttm_tt *tt)
{
	int i;

	for (i = 0; i < 2 && ttm_agp_is_bound(tt); i++)
		ttm_agp_unbind(tt);
}

#else

static int r128_agp_init(struct r128_device *rdev)
{
	return 0;
}

static void r128_agp_fini(struct r128_device *rdev)
{
}

#endif

/* ================================================================
 * PCI GART: a table of little-endian 4 KiB page bus addresses
 */

struct r128_gart_tt {
	struct ttm_tt ttm;
	u32 first;		/* first table entry */
	u32 count;		/* bound entries */
};

static void r128_pcigart_fill(struct r128_device *rdev, u32 first, u32 count,
			      const dma_addr_t *addr)
{
	const u32 per_page = PAGE_SIZE / R128_GART_PAGE_SIZE;
	u32 i, j;

	for (i = 0; i < count / per_page; i++)
		for (j = 0; j < per_page; j++) {
			dma_addr_t a = addr ? addr[i] + j * R128_GART_PAGE_SIZE :
					      rdev->gart_dummy_bus;

			rdev->gart_table[first + i * per_page + j] =
				cpu_to_le32(lower_32_bits(a));
		}

	/* The table is read by the chip, order it before following commands */
	wmb();
}

static void r128_pcigart_fini(struct r128_device *rdev)
{
	struct device *dev = rdev->drm.dev;

	if (rdev->gart_dummy) {
		dma_unmap_page(dev, rdev->gart_dummy_bus, PAGE_SIZE,
			       DMA_BIDIRECTIONAL);
		__free_page(rdev->gart_dummy);
		rdev->gart_dummy = NULL;
	}
	if (rdev->gart_table) {
		dma_free_coherent(dev, R128_PCIGART_ENTRIES * 4,
				  rdev->gart_table, rdev->gart_table_bus);
		rdev->gart_table = NULL;
	}
}

static int r128_pcigart_init(struct r128_device *rdev)
{
	struct device *dev = rdev->drm.dev;

	rdev->gart_size = R128_GART_MAX_SIZE;
	/* Freed with TTM in r128_gart_fini, buffers may outlive the device */
	rdev->gart_table = dma_alloc_coherent(dev, R128_PCIGART_ENTRIES * 4,
					      &rdev->gart_table_bus,
					      GFP_KERNEL);
	if (!rdev->gart_table)
		return -ENOMEM;

	rdev->gart_dummy = alloc_page(GFP_KERNEL | GFP_DMA32 | __GFP_ZERO);
	if (!rdev->gart_dummy) {
		r128_pcigart_fini(rdev);
		return -ENOMEM;
	}
	rdev->gart_dummy_bus = dma_map_page(dev, rdev->gart_dummy, 0,
					    PAGE_SIZE, DMA_BIDIRECTIONAL);
	if (dma_mapping_error(dev, rdev->gart_dummy_bus)) {
		__free_page(rdev->gart_dummy);
		rdev->gart_dummy = NULL;
		r128_pcigart_fini(rdev);
		return -ENOMEM;
	}

	r128_pcigart_fill(rdev, 0, R128_PCIGART_ENTRIES, NULL);
	return 0;
}

/* ================================================================
 * TTM backend
 */

struct ttm_tt *r128_gart_tt_create(struct ttm_buffer_object *bo,
				   u32 page_flags)
{
	struct r128_gart_tt *gtt;

#if IS_ENABLED(CONFIG_AGP)
	struct r128_device *rdev = bdev_to_r128(bo->bdev);

	if (rdev->agp)
		return ttm_agp_tt_create(bo, rdev->agp_bridge, page_flags);
#endif

	/* PCI bus mastering snoops the CPU caches */
	gtt = kzalloc_obj(*gtt);
	if (!gtt)
		return NULL;
	if (ttm_sg_tt_init(&gtt->ttm, bo, page_flags, ttm_cached)) {
		kfree(gtt);
		return NULL;
	}
	return &gtt->ttm;
}

void r128_gart_tt_destroy(struct ttm_device *bdev, struct ttm_tt *tt)
{
	struct r128_device *rdev = bdev_to_r128(bdev);
	struct r128_gart_tt *gtt;

#if IS_ENABLED(CONFIG_AGP)
	if (rdev->agp) {
		r128_gart_unbind(rdev, tt);
		ttm_agp_destroy(tt);
		return;
	}
#endif
	gtt = container_of(tt, struct r128_gart_tt, ttm);
	r128_gart_unbind(rdev, tt);
	ttm_tt_fini(tt);
	kfree(gtt);
}

int r128_gart_bind(struct r128_device *rdev, struct ttm_buffer_object *bo,
		   struct ttm_resource *mem, struct ttm_operation_ctx *ctx)
{
	struct r128_gart_tt *gtt;
	int ret;

	ret = ttm_bo_populate(bo, ctx);
	if (ret)
		return ret;

#if IS_ENABLED(CONFIG_AGP)
	if (rdev->agp) {
		r128_agp_update_begin(rdev);
		r128_agp_tt_release(bo->ttm);
		ret = ttm_agp_bind(bo->ttm, mem);
		r128_agp_update_end(rdev);
		return ret;
	}
#endif

	gtt = container_of(bo->ttm, struct r128_gart_tt, ttm);
	r128_gart_unbind(rdev, bo->ttm);
	if (!gtt->ttm.dma_address)
		return -EINVAL;
	gtt->first = mem->start * (PAGE_SIZE / R128_GART_PAGE_SIZE);
	gtt->count = gtt->ttm.num_pages * (PAGE_SIZE / R128_GART_PAGE_SIZE);
	if (gtt->first + gtt->count > R128_PCIGART_ENTRIES) {
		gtt->count = 0;
		return -ENOSPC;
	}
	r128_pcigart_fill(rdev, gtt->first, gtt->count, gtt->ttm.dma_address);
	return 0;
}

void r128_gart_unbind(struct r128_device *rdev, struct ttm_tt *tt)
{
	struct r128_gart_tt *gtt;

	if (!tt)
		return;

#if IS_ENABLED(CONFIG_AGP)
	if (rdev->agp) {
		if (!ttm_agp_is_bound(tt))
			return;
		r128_agp_update_begin(rdev);
		r128_agp_tt_release(tt);
		r128_agp_update_end(rdev);
		return;
	}
#endif

	gtt = container_of(tt, struct r128_gart_tt, ttm);
	if (!gtt->count)
		return;
	r128_pcigart_fill(rdev, gtt->first, gtt->count, NULL);
	gtt->count = 0;
}

/* ================================================================
 * Chip setup, the X driver did this for DRI1
 */

void r128_gart_hw_setup(struct r128_device *rdev)
{
	u32 chunk = R128_READ(R128_BM_CHUNK_0_VAL);
	const u32 force = R128_BM_PTR_FORCE_TO_PCI |
			  R128_BM_PM4_RD_FORCE_TO_PCI |
			  R128_BM_GLOBAL_FORCE_TO_PCI;

	if (rdev->agp) {
		u32 cntl = R128_READ(R128_AGP_CNTL) & ~R128_AGP_APER_SIZE_MASK;

		R128_WRITE(R128_AGP_BASE, rdev->agp_base);
		R128_WRITE(R128_AGP_CNTL, cntl | rdev->agp_aper_size);
		R128_WRITE(R128_BM_CHUNK_0_VAL, chunk & ~force);
		/* Bit 0 keeps the PCI GART disabled */
		R128_WRITE(R128_PCI_GART_PAGE, 1);
		return;
	}

	/* AGP cards bus master through the PCI GART only when forced */
	if (rdev->agp_card)
		R128_WRITE(R128_BM_CHUNK_0_VAL, chunk | force);
	R128_WRITE(R128_PCI_GART_PAGE, lower_32_bits(rdev->gart_table_bus));
}

int r128_gart_init(struct r128_device *rdev)
{
	int ret;

	ret = r128_agp_init(rdev);
	if (ret)
		return ret;

	if (!rdev->agp) {
		ret = r128_pcigart_init(rdev);
		if (ret)
			return ret;
	}

	rdev->gart_textures = r128_gart_textures > 0 ||
			      (r128_gart_textures < 0 && rdev->agp);
	return 0;
}

void r128_gart_fini(struct r128_device *rdev)
{
	r128_pcigart_fini(rdev);
	r128_agp_fini(rdev);
}
