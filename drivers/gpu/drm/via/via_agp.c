// SPDX-License-Identifier: MIT
/*
 * AGP support of the VIA UniChrome driver: the command regulator ring at
 * the top of the aperture, texturing through TTM below it.  The AGP mode
 * selection follows the DRI1 X driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/module.h>
#include <linux/vmalloc.h>

#include <drm/ttm/ttm_range_manager.h>

#include "via_drv.h"

static int via_agpmode = -1;
module_param_named(agpmode, via_agpmode, int, 0444);
MODULE_PARM_DESC(agpmode, "AGP mode (-1 = highest supported, 0 = MMIO commands only, 1, 2, 4, 8)");

#if IS_ENABLED(CONFIG_AGP)

#define VIA_AGPSTAT_MODE_3_0	(1 << 3)
#define VIA_AGPSTAT_FW		(1 << 4)
#define VIA_AGPSTAT3_4X		(1 << 0)
#define VIA_AGPSTAT3_8X		(1 << 1)

/* Rate bits of the status register, AGP 3.0 encodes 4x and 8x */
static u32 via_agp_rates(u32 status, unsigned int *mult)
{
	u32 rates;

	if (status & VIA_AGPSTAT_MODE_3_0) {
		rates = status & (VIA_AGPSTAT3_4X | VIA_AGPSTAT3_8X);
		if (via_agpmode == 4)
			rates &= VIA_AGPSTAT3_4X;
		else if (via_agpmode == 8)
			rates &= VIA_AGPSTAT3_8X;
		else if (via_agpmode > 0)
			rates = 0;
		*mult = rates ? 4 << __fls(rates) : 0;
	} else {
		rates = status & 0x7;
		if (via_agpmode > 0)
			rates &= via_agpmode;
		*mult = rates ? 1 << __fls(rates) : 0;
	}
	return rates ? 1 << __fls(rates) : 0;
}

int via_agp_init(struct via_device *vdev)
{
	struct pci_dev *pdev = to_pci_dev(vdev->drm.dev);
	unsigned long pages = VIA_RING_SIZE >> PAGE_SHIFT;
	unsigned long aper_pages, pg_start;
	struct agp_kern_info info;
	struct agp_memory *mem;
	unsigned int mult;
	u32 rate;
	int ret;

	if (!via_agpmode || !pci_find_capability(pdev, PCI_CAP_ID_AGP))
		return 0;

	vdev->agp_bridge = agp_backend_acquire(pdev);
	if (!vdev->agp_bridge) {
		drm_info(&vdev->drm, "AGP unavailable, using MMIO commands\n");
		return 0;
	}

	ret = agp_copy_info(vdev->agp_bridge, &info);
	if (ret)
		goto err_release;

	rate = via_agp_rates(info.mode, &mult);
	if (!rate) {
		ret = -EINVAL;
		goto err_release;
	}
	/* Fast writes are left off */
	agp_enable(vdev->agp_bridge,
		   (info.mode & ~(0x7 | VIA_AGPSTAT_FW)) | rate);

	aper_pages = (info.aper_size * SZ_1M) >> PAGE_SHIFT;
	if (aper_pages < 2 * pages) {
		ret = -ENOSPC;
		goto err_release;
	}

	mem = agp_allocate_memory(vdev->agp_bridge, pages, AGP_NORMAL_MEMORY);
	if (!mem) {
		ret = -ENOMEM;
		goto err_release;
	}

	pg_start = aper_pages - pages;
	ret = agp_bind_memory(mem, pg_start);
	if (ret)
		goto err_free;

	/* Uncached CPU view, AGP memory is not snooped on all chipsets */
	vdev->ring.cpu = vmap(mem->pages, mem->page_count, VM_MAP,
			      pgprot_noncached(PAGE_KERNEL));
	if (!vdev->ring.cpu) {
		ret = -ENOMEM;
		goto err_unbind;
	}

	vdev->agp_mem = mem;
	vdev->agp_base = info.aper_base;
	vdev->agp_tt_pages = pg_start;
	vdev->ring.bus = info.aper_base + (pg_start << PAGE_SHIFT);
	vdev->ring.size = VIA_RING_SIZE;

	drm_info(&vdev->drm, "AGP %ux, %zu MiB aperture\n", mult,
		 info.aper_size);
	return 0;

err_unbind:
	agp_unbind_memory(mem);
err_free:
	agp_free_memory(mem);
err_release:
	agp_backend_release(vdev->agp_bridge);
	vdev->agp_bridge = NULL;
	drm_info(&vdev->drm, "AGP setup failed (%d), using MMIO commands\n", ret);
	return 0;
}

void via_agp_fini(struct via_device *vdev)
{
	if (!vdev->agp_bridge)
		return;

	if (vdev->agp_mem) {
		vunmap(vdev->ring.cpu);
		vdev->ring.cpu = NULL;
		agp_unbind_memory(vdev->agp_mem);
		agp_free_memory(vdev->agp_mem);
		vdev->agp_mem = NULL;
	}
	agp_backend_release(vdev->agp_bridge);
	vdev->agp_bridge = NULL;
}

int via_agp_ttm_init(struct via_device *vdev)
{
	if (!vdev->agp_mem)
		return 0;
	return ttm_range_man_init(&vdev->bdev, TTM_PL_TT, true,
				  vdev->agp_tt_pages);
}

void via_agp_ttm_fini(struct via_device *vdev)
{
	if (vdev->agp_mem)
		ttm_range_man_fini(&vdev->bdev, TTM_PL_TT);
}

#else

int via_agp_init(struct via_device *vdev)
{
	return 0;
}

void via_agp_fini(struct via_device *vdev)
{
}

int via_agp_ttm_init(struct via_device *vdev)
{
	return 0;
}

void via_agp_ttm_fini(struct via_device *vdev)
{
}

#endif
