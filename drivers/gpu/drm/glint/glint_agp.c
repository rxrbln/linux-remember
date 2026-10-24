// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * AGP command DMA of the 3Dlabs GLINT Gamma, after the DRI1 X driver: AGP
 * 1x only, the DMA slots are bound at the top of the aperture and the Gamma
 * page table points into the aperture.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/module.h>
#include <linux/vmalloc.h>

#include "glint_drv.h"

static int glint_agpmode = -1;
module_param_named(agpmode, glint_agpmode, int, 0444);
MODULE_PARM_DESC(agpmode, "AGP command DMA (-1 = when available, 0 = PCI DMA only, 1 = AGP 1x)");

#if IS_ENABLED(CONFIG_AGP)

int glint_agp_init(struct glint_device *gdev)
{
	struct pci_dev *pdev = to_pci_dev(gdev->drm.dev);
	unsigned long pages = GLINT_DMA_SIZE >> PAGE_SHIFT;
	unsigned long aper_pages, pg_start;
	struct agp_kern_info info;
	struct agp_memory *mem;
	int ret;

	if (!glint_agpmode || !pci_find_capability(pdev, PCI_CAP_ID_AGP) ||
	    !(GLINT_READ(GAMMA_GCHIPCONFIG) & GAMMA_CHIP_AGP_CAPABLE))
		return 0;

	gdev->agp_bridge = agp_backend_acquire(pdev);
	if (!gdev->agp_bridge) {
		drm_info(&gdev->drm, "AGP unavailable, using PCI DMA\n");
		return 0;
	}

	ret = agp_copy_info(gdev->agp_bridge, &info);
	if (ret)
		goto err_release;

	/* The Gamma only supports AGP 1x */
	if (!(info.mode & 0x1)) {
		ret = -EINVAL;
		goto err_release;
	}
	agp_enable(gdev->agp_bridge, (info.mode & ~0x7) | 0x1);

	aper_pages = (info.aper_size * SZ_1M) >> PAGE_SHIFT;
	if (aper_pages < pages) {
		ret = -ENOSPC;
		goto err_release;
	}

	mem = agp_allocate_memory(gdev->agp_bridge, pages, AGP_NORMAL_MEMORY);
	if (!mem) {
		ret = -ENOMEM;
		goto err_release;
	}

	pg_start = aper_pages - pages;
	ret = agp_bind_memory(mem, pg_start);
	if (ret)
		goto err_free;

	/* Uncached CPU view, AGP memory is not snooped on all chipsets */
	gdev->agp_cpu = vmap(mem->pages, mem->page_count, VM_MAP,
			     pgprot_noncached(PAGE_KERNEL));
	if (!gdev->agp_cpu) {
		ret = -ENOMEM;
		goto err_unbind;
	}

	gdev->agp_mem = mem;
	gdev->agp_bus = info.aper_base + (pg_start << PAGE_SHIFT);
	drm_info(&gdev->drm, "AGP 1x, %zu MiB aperture\n", info.aper_size);
	return 0;

err_unbind:
	agp_unbind_memory(mem);
err_free:
	agp_free_memory(mem);
err_release:
	agp_backend_release(gdev->agp_bridge);
	gdev->agp_bridge = NULL;
	drm_info(&gdev->drm, "AGP setup failed (%d), using PCI DMA\n", ret);
	return 0;
}

void glint_agp_fini(struct glint_device *gdev)
{
	if (!gdev->agp_bridge)
		return;

	if (gdev->agp_mem) {
		vunmap(gdev->agp_cpu);
		agp_unbind_memory(gdev->agp_mem);
		agp_free_memory(gdev->agp_mem);
		gdev->agp_mem = NULL;
	}
	agp_backend_release(gdev->agp_bridge);
	gdev->agp_bridge = NULL;
}

#else

int glint_agp_init(struct glint_device *gdev)
{
	return 0;
}

void glint_agp_fini(struct glint_device *gdev)
{
}

#endif
