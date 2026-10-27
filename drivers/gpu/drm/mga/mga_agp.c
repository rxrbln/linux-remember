// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * AGP support for the Matrox G200/G400 driver, based on the DRI1 DMA
 * bootstrap code by Ian Romanick.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/module.h>
#include <linux/vmalloc.h>

#include <drm/ttm/ttm_range_manager.h>

#include "mga_drv.h"

static int mga_agpmode = -1;
module_param_named(agpmode, mga_agpmode, int, 0444);
MODULE_PARM_DESC(agpmode, "AGP mode (-1 = highest supported, 0 = PCI DMA only, 1, 2, 4)");

#if IS_ENABLED(CONFIG_AGP)

#define MGA_AGP_PLL			0x1e4c
#	define MGA_AGP2XPLL_DISABLE		(0 << 0)
#	define MGA_AGP2XPLL_ENABLE		(1 << 0)

/* Primary and secondary DMA live at the top of the aperture */
#define MGA_AGP_DMA_SIZE	(MGA_AGP_DMA_WARP_OFS + MGA_WARP_UCODE_SIZE)

static bool mga_agp_blocked(struct pci_dev *pdev)
{
	/* PCI G450 boards have the AGP G450 ID behind a HB6 PCI-PCI bridge */
	return pdev->device == 0x0525 && pdev->bus->self &&
	       pdev->bus->self->vendor == 0x3388 &&
	       pdev->bus->self->device == 0x0021;
}

int mga_agp_init(struct mga_device *mdev)
{
	struct pci_dev *pdev = to_pci_dev(mdev->drm.dev);
	unsigned long pages = MGA_AGP_DMA_SIZE >> PAGE_SHIFT;
	unsigned long aper_pages, pg_start;
	struct agp_kern_info info;
	struct agp_memory *mem;
	u32 rates, mode, devstat;
	u8 agp;
	int ret;

	/* The 1064SG/2164W AGP boards only texture from video memory */
	agp = pci_find_capability(pdev, PCI_CAP_ID_AGP);
	if (!mga_agpmode || !agp || mga_agp_blocked(pdev) || mga_is_storm(mdev))
		return 0;

	mdev->agp_bridge = agp_backend_acquire(pdev);
	if (!mdev->agp_bridge) {
		drm_info(&mdev->drm, "AGP unavailable, using PCI DMA\n");
		return 0;
	}

	ret = agp_copy_info(mdev->agp_bridge, &info);
	if (ret)
		goto err_release;

	/* Select one of the 1x/2x/4x rates supported by both sides */
	rates = info.mode & 0x7;
	if (mga_agpmode > 0)
		rates &= mga_agpmode;
	if (mdev->chipset == MGA_CARD_TYPE_G200)
		rates &= 0x3;
	if (!rates) {
		ret = -EINVAL;
		goto err_release;
	}
	mode = (info.mode & ~0x7) | (1 << __fls(rates));
	/* Some G550 boards hardwire the device AGP status rate to 0.  agp_enable
	 * then negotiates no rate and the chipset cannot do AGP DMA (the standard
	 * command register cannot force it either); fall back to PCI DMA. */
	pci_read_config_dword(pdev, agp + PCI_AGP_STATUS, &devstat);
	if (!(devstat & 0x7)) {
		drm_info(&mdev->drm,
			 "AGP device advertises no rate (status 0x%08x), using PCI DMA\n",
			 devstat);
		ret = -EINVAL;
		goto err_release;
	}
	agp_enable(mdev->agp_bridge, mode);

	/* The G200 needs the AGP mode set "manually", too */
	if (mdev->chipset == MGA_CARD_TYPE_G200)
		MGA_WRITE(MGA_AGP_PLL, (mode & 0x2) ? MGA_AGP2XPLL_ENABLE :
						      MGA_AGP2XPLL_DISABLE);

	aper_pages = (info.aper_size * SZ_1M) >> PAGE_SHIFT;
	if (aper_pages < 2 * pages) {
		ret = -ENOSPC;
		goto err_release;
	}

	mem = agp_allocate_memory(mdev->agp_bridge, pages, AGP_NORMAL_MEMORY);
	if (!mem) {
		ret = -ENOMEM;
		goto err_release;
	}

	pg_start = aper_pages - pages;
	ret = agp_bind_memory(mem, pg_start);
	if (ret)
		goto err_free;

	/* Uncached CPU view, AGP memory is not snooped on all chipsets */
	mdev->agp_dma_cpu = vmap(mem->pages, mem->page_count, VM_MAP,
				 pgprot_noncached(PAGE_KERNEL));
	if (!mdev->agp_dma_cpu) {
		ret = -ENOMEM;
		goto err_unbind;
	}

	mdev->agp_mem = mem;
	mdev->agp_base = info.aper_base;
	mdev->agp_dma_bus = info.aper_base + (pg_start << PAGE_SHIFT);
	mdev->agp_tt_pages = pg_start;
	mdev->dma_access = MGA_PAGPXFER;
	mdev->wagp_enable = MGA_WAGP_ENABLE;

	drm_info(&mdev->drm, "AGP %ux, %zu MiB aperture\n", 1 << __fls(rates),
		 info.aper_size);
	return 0;

err_unbind:
	agp_unbind_memory(mem);
err_free:
	agp_free_memory(mem);
err_release:
	agp_backend_release(mdev->agp_bridge);
	mdev->agp_bridge = NULL;
	drm_info(&mdev->drm, "AGP setup failed (%d), using PCI DMA\n", ret);
	return 0;
}

void mga_agp_fini(struct mga_device *mdev)
{
	if (!mdev->agp_bridge)
		return;

	if (mdev->agp_mem) {
		vunmap(mdev->agp_dma_cpu);
		agp_unbind_memory(mdev->agp_mem);
		agp_free_memory(mdev->agp_mem);
		mdev->agp_mem = NULL;
	}
	agp_backend_release(mdev->agp_bridge);
	mdev->agp_bridge = NULL;
	mdev->dma_access = 0;
	mdev->wagp_enable = 0;
}

int mga_agp_ttm_init(struct mga_device *mdev)
{
	if (!mdev->agp_mem)
		return 0;
	return ttm_range_man_init(&mdev->bdev, TTM_PL_TT, true,
				  mdev->agp_tt_pages);
}

void mga_agp_ttm_fini(struct mga_device *mdev)
{
	if (mdev->agp_mem)
		ttm_range_man_fini(&mdev->bdev, TTM_PL_TT);
}

#else

int mga_agp_init(struct mga_device *mdev)
{
	return 0;
}

void mga_agp_fini(struct mga_device *mdev)
{
}

int mga_agp_ttm_init(struct mga_device *mdev)
{
	return 0;
}

void mga_agp_ttm_fini(struct mga_device *mdev)
{
}

#endif
