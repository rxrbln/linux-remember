// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * AGP texturing for the savage driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/module.h>

#include <drm/ttm/ttm_range_manager.h>

#include "savage_drv.h"

/* The X driver defaults to 1x as well, Savage3D/MX/IX take at most 2x */
static int savage_agpmode = 1;
module_param_named(agpmode, savage_agpmode, int, 0444);
MODULE_PARM_DESC(agpmode, "AGP mode for textures (-1 = highest supported, 0 = none, 1, 2, 4; default 1)");

#if IS_ENABLED(CONFIG_AGP)

int savage_agp_init(struct savage_device *sdev)
{
	struct pci_dev *pdev = to_pci_dev(sdev->drm.dev);
	struct agp_kern_info info;
	u32 rates, mode;
	int ret;

	if (!savage_agpmode || !pci_find_capability(pdev, PCI_CAP_ID_AGP))
		return 0;

	sdev->agp_bridge = agp_backend_acquire(pdev);
	if (!sdev->agp_bridge) {
		drm_info(&sdev->drm, "AGP unavailable, textures in video memory\n");
		return 0;
	}

	ret = agp_copy_info(sdev->agp_bridge, &info);
	if (ret)
		goto err_release;

	/* Select one of the 1x/2x/4x rates supported by both sides */
	rates = info.mode & 0x7;
	if (savage_agpmode > 0)
		rates &= (savage_agpmode << 1) - 1;
	if (savage_is_s3d(sdev))
		rates &= 0x3;
	if (!rates) {
		ret = -EINVAL;
		goto err_release;
	}
	mode = (info.mode & ~0x7) | (1 << __fls(rates));
	agp_enable(sdev->agp_bridge, mode);

	sdev->agp_base = info.aper_base;
	sdev->agp_tt_pages = (info.aper_size * SZ_1M) >> PAGE_SHIFT;
	sdev->agp_ready = true;

	drm_info(&sdev->drm, "AGP %ux, %zu MiB aperture for textures\n",
		 1 << __fls(rates), info.aper_size);
	return 0;

err_release:
	agp_backend_release(sdev->agp_bridge);
	sdev->agp_bridge = NULL;
	drm_info(&sdev->drm, "AGP setup failed (%d), textures in video memory\n",
		 ret);
	return 0;
}

void savage_agp_fini(struct savage_device *sdev)
{
	if (!sdev->agp_bridge)
		return;

	agp_backend_release(sdev->agp_bridge);
	sdev->agp_bridge = NULL;
	sdev->agp_ready = false;
}

int savage_agp_ttm_init(struct savage_device *sdev)
{
	if (!sdev->agp_ready)
		return 0;
	return ttm_range_man_init(&sdev->bdev, TTM_PL_TT, true,
				  sdev->agp_tt_pages);
}

void savage_agp_ttm_fini(struct savage_device *sdev)
{
	if (sdev->agp_ready)
		ttm_range_man_fini(&sdev->bdev, TTM_PL_TT);
}

#else

int savage_agp_init(struct savage_device *sdev)
{
	return 0;
}

void savage_agp_fini(struct savage_device *sdev)
{
}

int savage_agp_ttm_init(struct savage_device *sdev)
{
	return 0;
}

void savage_agp_ttm_fini(struct savage_device *sdev)
{
}

#endif
