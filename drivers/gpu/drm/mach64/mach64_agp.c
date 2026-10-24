// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * AGP texturing for the mach64 driver, based on the AGP setup of the
 * DRI1 X driver.  Command DMA always uses PCI bus mastering, which the
 * AGP boards support as well.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/module.h>

#include <drm/ttm/ttm_range_manager.h>

#include "mach64_drv.h"

static int mach64_agpmode = -1;
module_param_named(agpmode, mach64_agpmode, int, 0444);
MODULE_PARM_DESC(agpmode, "AGP mode (-1 = highest supported, 0 = no AGP texturing, 1, 2)");

#if IS_ENABLED(CONFIG_AGP)

/* AGP_CNTL aperture size codes for 4 MB up to 256 MB */
static u32 mach64_agp_size_code(unsigned long size)
{
	switch (size) {
	case SZ_256M:
		return 0x00;
	case SZ_128M:
		return 0x20;
	case SZ_64M:
		return 0x30;
	case SZ_32M:
		return 0x38;
	case SZ_16M:
		return 0x3c;
	case SZ_8M:
		return 0x3e;
	default:
		return 0x3f;	/* 4 MB */
	}
}

int mach64_agp_init(struct mach64_device *mdev)
{
	struct pci_dev *pdev = to_pci_dev(mdev->drm.dev);
	struct agp_kern_info info;
	unsigned long size;
	u32 rates, mode;
	int ret;

	if (!mach64_agpmode || !pci_find_capability(pdev, PCI_CAP_ID_AGP))
		return 0;

	mdev->agp_bridge = agp_backend_acquire(pdev);
	if (!mdev->agp_bridge) {
		drm_info(&mdev->drm, "AGP unavailable, texturing from video memory\n");
		return 0;
	}

	ret = agp_copy_info(mdev->agp_bridge, &info);
	if (ret)
		goto err_release;

	/* Select one of the 1x/2x rates supported by both sides */
	rates = info.mode & 0x3;
	if (mach64_agpmode > 0)
		rates &= mach64_agpmode;
	if (!rates) {
		ret = -EINVAL;
		goto err_release;
	}
	mode = (info.mode & ~0x7) | (1 << __fls(rates));
	agp_enable(mdev->agp_bridge, mode);

	/* The engine decodes a power of two window of 4 MB up to 256 MB */
	size = (unsigned long)info.aper_size * SZ_1M;
	if (size < SZ_4M) {
		ret = -ENOSPC;
		goto err_release;
	}
	size = min_t(unsigned long, rounddown_pow_of_two(size), SZ_256M);

	mdev->agp_base = info.aper_base;
	mdev->agp_tt_pages = size >> PAGE_SHIFT;
	mdev->agp_cntl = mach64_agp_size_code(size) | MACH64_AGP_TRDY_MODE;
	/* High priority reads only work in 1x mode according to the X driver */
	if (mode & 0x1)
		mdev->agp_cntl |= MACH64_AGP_HIGH_PRIORITY_READ_EN;

	drm_info(&mdev->drm, "AGP %ux, %lu MiB texture aperture\n",
		 1 << __fls(rates), size >> 20);
	return 0;

err_release:
	agp_backend_release(mdev->agp_bridge);
	mdev->agp_bridge = NULL;
	drm_info(&mdev->drm, "AGP setup failed (%d), texturing from video memory\n",
		 ret);
	return 0;
}

void mach64_agp_fini(struct mach64_device *mdev)
{
	if (!mdev->agp_bridge)
		return;

	agp_backend_release(mdev->agp_bridge);
	mdev->agp_bridge = NULL;
	mdev->agp_tt_pages = 0;
}

/* Part of the bus master setup, the display driver may change these */
void mach64_agp_setup(struct mach64_device *mdev)
{
	u32 cntl;

	if (!mdev->agp_tt_pages)
		return;

	cntl = MACH64_READ(MACH64_AGP_CNTL) & ~(MACH64_AGP_APER_SIZE_MASK |
						MACH64_AGP_TRDY_MODE |
						MACH64_AGP_HIGH_PRIORITY_READ_EN);
	MACH64_WRITE(MACH64_AGP_BASE, mdev->agp_base);
	MACH64_WRITE(MACH64_AGP_CNTL, cntl | mdev->agp_cntl);
}

int mach64_agp_ttm_init(struct mach64_device *mdev)
{
	if (!mdev->agp_tt_pages)
		return 0;
	return ttm_range_man_init(&mdev->bdev, TTM_PL_TT, true,
				  mdev->agp_tt_pages);
}

void mach64_agp_ttm_fini(struct mach64_device *mdev)
{
	if (mdev->agp_tt_pages)
		ttm_range_man_fini(&mdev->bdev, TTM_PL_TT);
}

#else

int mach64_agp_init(struct mach64_device *mdev)
{
	return 0;
}

void mach64_agp_fini(struct mach64_device *mdev)
{
}

void mach64_agp_setup(struct mach64_device *mdev)
{
}

int mach64_agp_ttm_init(struct mach64_device *mdev)
{
	return 0;
}

void mach64_agp_ttm_fini(struct mach64_device *mdev)
{
}

#endif
