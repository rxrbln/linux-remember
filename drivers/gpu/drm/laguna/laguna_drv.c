// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Cirrus Logic CL-GD5465 (Laguna3D) render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Render-only GEM/TTM driver for the 3D engine of the CL-GD5465, used by
 * the Mesa laguna DRI2 driver.  Display stays with the X driver.  The
 * programming model was traced from the Cirrus Win95 driver v1.70c.
 */

#include <linux/module.h>

#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "laguna_drv.h"

static int lg_getparam_ioctl(struct drm_device *dev, void *data,
			     struct drm_file *file_priv)
{
	struct lg_device *ldev = to_lg_device(dev);
	struct drm_laguna_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case LAGUNA_PARAM_CHIP_ID:
		args->value = ldev->chip;
		break;
	case LAGUNA_PARAM_CHIP_REV:
		args->value = ldev->rev;
		break;
	case LAGUNA_PARAM_VRAM_SIZE:
		args->value = ldev->managed_size;
		break;
	case LAGUNA_PARAM_VRAM_AVAIL:
		mutex_lock(&ldev->submit_lock);
		args->value = ldev->managed_size -
			(ldev->reserve_bo ? ldev->reserve_bo->tbo.base.size : 0);
		mutex_unlock(&ldev->submit_lock);
		break;
	case LAGUNA_PARAM_PITCH:
		args->value = lg_pitch(ldev);
		break;
	case LAGUNA_PARAM_DISPLAY_LIST:
		args->value = ldev->use_dl;
		break;
	case LAGUNA_PARAM_GTT_SIZE:
		args->value = ldev->gtt_size;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc lg_ioctls[] = {
	DRM_IOCTL_DEF_DRV(LAGUNA_GETPARAM, lg_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(LAGUNA_GEM_CREATE, lg_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(LAGUNA_GEM_MMAP, lg_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(LAGUNA_GEM_WAIT, lg_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(LAGUNA_SUBMIT, lg_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(LAGUNA_FB_RESERVE, lg_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(LAGUNA_ENGINE, lg_engine_ioctl, DRM_MASTER),
};

static void lg_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct lg_device *ldev = to_lg_device(dev);

	lg_engine_release(ldev, file_priv);
	lg_reserve_file_close(ldev, file_priv);
}

DEFINE_DRM_GEM_FOPS(lg_driver_fops);

static const struct drm_driver lg_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.postclose = lg_postclose,
	.ioctls = lg_ioctls,
	.num_ioctls = ARRAY_SIZE(lg_ioctls),
	.fops = &lg_driver_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

static void lg_ttm_release(struct drm_device *dev, void *data)
{
	lg_ttm_fini(data);
}

static int lg_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct lg_device *ldev;
	struct drm_device *dev;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	/* 5465: BAR 0 frame buffer, BAR 1 registers (3D and list at 0x4000) */
	if (pci_resource_len(pdev, 1) < LG_3D_PORT + SZ_4K)
		return -ENODEV;

	ldev = devm_drm_dev_alloc(&pdev->dev, &lg_driver, struct lg_device, drm);
	if (IS_ERR(ldev))
		return PTR_ERR(ldev);
	dev = &ldev->drm;
	pci_set_drvdata(pdev, dev);

	ldev->chip = pdev->device;
	ldev->rev = pdev->revision;
	mutex_init(&ldev->submit_lock);
	init_waitqueue_head(&ldev->engine_queue);

	pci_set_master(pdev);

	ldev->mmio = devm_ioremap(&pdev->dev, pci_resource_start(pdev, 1),
				  pci_resource_len(pdev, 1));
	if (!ldev->mmio)
		return -ENOMEM;
	ldev->fb_base = pci_resource_start(pdev, 0);

	ldev->vram_size = ((LG_READ8(LG_MEM_CONFIG) & 7) + 1) * SZ_1M;
	ldev->vram_size = min_t(resource_size_t, ldev->vram_size,
				pci_resource_len(pdev, 0));
	ldev->managed_size = ldev->vram_size;

	lg_fence_init(ldev);

	ret = lg_dma_init(ldev);
	if (ret)
		goto err_fence;

	ret = lg_ttm_init(ldev);
	if (ret)
		goto err_dma;

	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, lg_ttm_release, ldev);
	if (ret)
		goto err_dma;

	ret = lg_reserve_console(ldev);
	if (ret)
		goto err_dma;

	lg_debugfs_init(ldev);

	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_reserve;

	drm_info(dev, "CL-GD5465 rev %u, %llu KiB, %s%s\n", ldev->rev,
		 (u64)ldev->vram_size >> 10,
		 ldev->use_dl ? "display lists" : "register writes",
		 !ldev->gtt_size ? "" : ldev->agp_bridge ? ", AGP textures" :
		 ", PCI pool textures");
	return 0;

err_reserve:
	lg_bo_put(ldev->reserve_bo);
	ldev->reserve_bo = NULL;
err_dma:
	lg_dma_fini(ldev);
err_fence:
	lg_fence_fini(ldev);
	return ret;
}

static void lg_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct lg_device *ldev = to_lg_device(dev);

	drm_dev_unplug(dev);
	lg_dma_fini(ldev);
	mutex_lock(&ldev->submit_lock);
	if (ldev->reserve_bo) {
		lg_bo_put(ldev->reserve_bo);
		ldev->reserve_bo = NULL;
	}
	/* Files closed later must not touch the registers */
	ldev->reserve_owner = NULL;
	ldev->engine_owner = NULL;
	mutex_unlock(&ldev->submit_lock);
	wake_up_all(&ldev->engine_queue);
	lg_fence_fini(ldev);
}

static const struct pci_device_id lg_pciidlist[] = {
	{ PCI_VDEVICE(CIRRUS, PCI_CHIP_GD5465) },
	{ }
};
MODULE_DEVICE_TABLE(pci, lg_pciidlist);

static struct pci_driver lg_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = lg_pciidlist,
	.probe = lg_pci_probe,
	.remove = lg_pci_remove,
};

module_pci_driver(lg_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("Dual MIT/GPL");
