// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Number Nine Imagine 128 Series 4 (Revolution IV, T2R4) render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * GEM/TTM managed video memory and validated display list submission for
 * the 3D engine, used by the Mesa i128 DRI2 driver.  Display, mode setting
 * and the SGRAM setup stay with the xf86-video-i128 X driver; video memory
 * is only usable while it drives the card (the VGA core does not decode
 * the memory windows).
 */

#include <linux/module.h>

#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "i128_drv.h"

static int i128_getparam_ioctl(struct drm_device *dev, void *data,
			       struct drm_file *file_priv)
{
	struct i128_device *idev = to_i128_device(dev);
	struct drm_i128_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case I128_PARAM_CHIP_ID:
		args->value = idev->device_id;
		break;
	case I128_PARAM_VRAM_SIZE:
		args->value = idev->vram_size;
		break;
	case I128_PARAM_MAX_SUBMIT:
		args->value = I128_MAX_SUBMIT_SIZE;
		break;
	case I128_PARAM_APERTURE_SWAP:
		args->value = i128_aperture_swap(idev);
		break;
	case I128_PARAM_PAGE_FLIP:
		args->value = 1;
		break;
	case I128_PARAM_VBLANK:
		args->value = idev->irq != 0;
		break;
	case I128_PARAM_VRAM_AVAIL:
		mutex_lock(&idev->submit_lock);
		args->value = idev->vram_size - idev->ring_size -
			(idev->reserve_bo ? idev->reserve_bo->tbo.base.size : 0);
		mutex_unlock(&idev->submit_lock);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc i128_ioctls[] = {
	DRM_IOCTL_DEF_DRV(I128_GETPARAM, i128_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(I128_GEM_CREATE, i128_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(I128_GEM_MMAP, i128_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(I128_GEM_WAIT, i128_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(I128_SUBMIT, i128_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(I128_FB_RESERVE, i128_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(I128_ENGINE, i128_engine_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(I128_VBLANK, i128_vblank_ioctl, DRM_RENDER_ALLOW),
};

static void i128_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct i128_device *idev = to_i128_device(dev);

	i128_engine_release(idev, file_priv);
	i128_reserve_file_close(idev, file_priv);
}

DEFINE_DRM_GEM_FOPS(i128_driver_fops);

static const struct drm_driver i128_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.postclose = i128_postclose,
	.ioctls = i128_ioctls,
	.num_ioctls = ARRAY_SIZE(i128_ioctls),
	.fops = &i128_driver_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

static void i128_ttm_release(struct drm_device *dev, void *data)
{
	i128_ttm_fini(data);
}

/* Memory size from the subsystem id like the X driver: 4 MB per step */
static resource_size_t i128_probe_vram(struct pci_dev *pdev)
{
	return (resource_size_t)((pdev->subsystem_device & 7) + 1) * SZ_4M;
}

static int i128_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct i128_device *idev;
	struct drm_device *dev;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	idev = devm_drm_dev_alloc(&pdev->dev, &i128_driver, struct i128_device,
				  drm);
	if (IS_ERR(idev))
		return PTR_ERR(idev);
	dev = &idev->drm;
	pci_set_drvdata(pdev, dev);

	idev->device_id = pdev->device;
	mutex_init(&idev->submit_lock);
	init_waitqueue_head(&idev->engine_queue);

	/* BAR0 memory window 0, BAR4 registers, BAR5 configuration I/O */
	ret = pcim_request_region(pdev, 4, "i128-regs");
	if (ret)
		return ret;
	idev->regs = devm_ioremap(&pdev->dev, pci_resource_start(pdev, 4),
				  I128_REGS_SIZE);
	if (!idev->regs)
		return -ENOMEM;
	ret = pcim_request_region(pdev, 5, "i128-io");
	if (ret)
		return ret;
	idev->io = pcim_iomap(pdev, 5, 0);
	if (!idev->io)
		return -ENOMEM;

	idev->fb_base = pci_resource_start(pdev, 0);
	idev->vram_size = min(i128_probe_vram(pdev), pci_resource_len(pdev, 0));
	if (idev->vram_size < SZ_4M) {
		drm_err(dev, "unusable video memory size %pa\n", &idev->vram_size);
		return -ENODEV;
	}

	i128_hw_init(idev);
	i128_fence_init(idev);

	ret = i128_ttm_init(idev);
	if (ret)
		goto err_fence;

	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, i128_ttm_release, idev);
	if (ret)
		goto err_fence;

	ret = i128_reserve_console(idev);
	if (ret)
		goto err_fence;

	ret = i128_dlp_init(idev);
	if (ret)
		goto err_reserve;
	i128_irq_init(idev);

	i128_stats_init(idev);
	i128_probe_init(idev);

	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_dlp;

	drm_info(dev, "Revolution IV, %llu KiB, display list ring of %u KiB%s\n",
		 (u64)idev->vram_size >> 10, idev->ring_size >> 10,
		 i128_hw_ready(idev) ? "" : ", waiting for the X driver");
	return 0;

err_dlp:
	i128_irq_fini(idev);
	i128_dlp_fini(idev);
err_reserve:
	i128_bo_put(idev->reserve_bo);
	idev->reserve_bo = NULL;
err_fence:
	i128_fence_fini(idev);
	return ret;
}

static void i128_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct i128_device *idev = to_i128_device(dev);

	drm_dev_unplug(dev);
	i128_irq_fini(idev);
	i128_dlp_fini(idev);
	if (idev->reserve_bo) {
		i128_bo_put(idev->reserve_bo);
		idev->reserve_bo = NULL;
	}
	i128_fence_fini(idev);
}

/* Earlier Imagine 128 chips have a different 3D engine or none */
static const struct pci_device_id i128_pciidlist[] = {
	{ PCI_DEVICE(I128_PCI_VENDOR, I128_PCI_T2R4) },
	{ }
};
MODULE_DEVICE_TABLE(pci, i128_pciidlist);

static struct pci_driver i128_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = i128_pciidlist,
	.probe = i128_pci_probe,
	.remove = i128_pci_remove,
};

module_pci_driver(i128_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL and additional rights");
