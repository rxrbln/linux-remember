/* mach64_drv.c -- mach64 (Rage Pro) driver -*- linux-c -*-
 * Created: Fri Nov 24 18:34:32 2000 by gareth@valinux.com
 *
 * Copyright 2000 Gareth Hughes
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
 * GARETH HUGHES BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors:
 *    Gareth Hughes <gareth@valinux.com>
 *    Leif Delgass <ldelgass@retinalburn.net>
 *    José Fonseca <j_r_fonseca@yahoo.co.uk>
 */

#include <linux/module.h>

#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "mach64_drv.h"

/* Linear aperture with the register window at its 8 MB tail end */
#define MACH64_MMIO_IN_LINEAR	(MACH64_APERTURE_OFFSET)
#define MACH64_MMIO_SIZE	0x800

static int mach64_getparam_ioctl(struct drm_device *dev, void *data,
				 struct drm_file *file_priv)
{
	struct mach64_device *mdev = to_mach64_device(dev);
	struct drm_mach64_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case MACH64_PARAM_CHIP_ID:
		args->value = mdev->chip_id;
		break;
	case MACH64_PARAM_VRAM_SIZE:
		args->value = mdev->vram_size;
		break;
	case MACH64_PARAM_VERTEX_MAX:
		args->value = MACH64_VERTEX_MAX;
		break;
	case MACH64_PARAM_AGP_SIZE:
		args->value = mach64_agp_textures(mdev) ?
			(u64)mdev->agp_tt_pages << PAGE_SHIFT : 0;
		break;
	case MACH64_PARAM_APERTURE_SWAP:
		args->value = mach64_aperture_swap(mdev);
		break;
	case MACH64_PARAM_TEX_LEVELS:
		args->value = MACH64_TEX_MAX_LEVELS;
		break;
	case MACH64_PARAM_VRAM_AVAIL:
		mutex_lock(&mdev->submit_lock);
		args->value = mdev->vram_size -
			(mdev->reserve_bo ? mdev->reserve_bo->tbo.base.size : 0);
		mutex_unlock(&mdev->submit_lock);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc mach64_ioctls[] = {
	DRM_IOCTL_DEF_DRV(MACH64_GETPARAM, mach64_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(MACH64_GEM_CREATE, mach64_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(MACH64_GEM_MMAP, mach64_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(MACH64_GEM_WAIT, mach64_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(MACH64_SUBMIT, mach64_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(MACH64_FB_RESERVE, mach64_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(MACH64_ENGINE, mach64_engine_ioctl, DRM_MASTER),
};

static void mach64_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct mach64_device *mdev = to_mach64_device(dev);

	mach64_engine_release(mdev, file_priv);
	mach64_reserve_file_close(mdev, file_priv);
}

DEFINE_DRM_GEM_FOPS(mach64_driver_fops);

static const struct drm_driver mach64_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.postclose = mach64_postclose,
	.ioctls = mach64_ioctls,
	.num_ioctls = ARRAY_SIZE(mach64_ioctls),
	.fops = &mach64_driver_fops,
	.gem_prime_import = drm_ttm_vram_prime_import,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

static void mach64_ttm_release(struct drm_device *dev, void *data)
{
	mach64_ttm_fini(data);
	mach64_agp_fini(data);
}

/* Memory size as decoded by the X driver for VTB/GTB/LT and later chips */
static resource_size_t mach64_probe_vram(struct mach64_device *mdev)
{
	u32 size = MACH64_READ(MACH64_MEM_CNTL) & MACH64_MEM_SIZE_MASK;

	if (size < 8)
		return (resource_size_t)(size + 1) * SZ_512K;
	if (size < 12)
		return (resource_size_t)(size - 3) * SZ_1M;
	return (resource_size_t)(size - 7) * SZ_2M;
}

static int mach64_map_mmio(struct mach64_device *mdev, struct pci_dev *pdev)
{
	/* Prefer the auxiliary register aperture of the GT-Pro family */
	if (pci_resource_len(pdev, 2) >= SZ_4K &&
	    (pci_resource_flags(pdev, 2) & IORESOURCE_MEM)) {
		mdev->mmio = pcim_iomap_region(pdev, 2, "mach64-mmio");
		return PTR_ERR_OR_ZERO(mdev->mmio);
	}

	if (pci_resource_len(pdev, 0) < SZ_8M)
		return -ENODEV;
	mdev->mmio = devm_ioremap(&pdev->dev, pci_resource_start(pdev, 0) +
				  MACH64_MMIO_IN_LINEAR, MACH64_MMIO_SIZE);
	return mdev->mmio ? 0 : -ENOMEM;
}

static int mach64_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct mach64_device *mdev;
	struct drm_device *dev;
	resource_size_t vram;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	mdev = devm_drm_dev_alloc(&pdev->dev, &mach64_driver,
				  struct mach64_device, drm);
	if (IS_ERR(mdev))
		return PTR_ERR(mdev);
	dev = &mdev->drm;
	pci_set_drvdata(pdev, dev);

	mdev->chip_id = pdev->device;
	mutex_init(&mdev->submit_lock);
	init_waitqueue_head(&mdev->engine_queue);

	pci_set_master(pdev);

	ret = mach64_map_mmio(mdev, pdev);
	if (ret)
		return ret;

	/* The bus master and AGP registers live in block 1 */
	MACH64_WRITE(MACH64_BUS_CNTL, MACH64_READ(MACH64_BUS_CNTL) |
		     MACH64_BUS_EXT_REG_EN);

	/* BAR 0 is the little-endian frame buffer aperture */
	mdev->fb_base = pci_resource_start(pdev, 0);
	vram = min_t(resource_size_t, mach64_probe_vram(mdev),
		     pci_resource_len(pdev, 0));
	mdev->vram_size = min_t(resource_size_t, vram, MACH64_VRAM_LIMIT);
	if (mdev->vram_size < SZ_2M) {
		drm_err(dev, "unusable video memory size %pa\n", &vram);
		return -ENODEV;
	}

	ret = mach64_irq_init(mdev);
	if (ret)
		return ret;

	ret = mach64_agp_init(mdev);
	if (ret)
		goto err_irq;

	ret = mach64_dma_init(mdev);
	if (ret)
		goto err_agp;

	ret = mach64_ttm_init(mdev);
	if (ret)
		goto err_agp;

	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, mach64_ttm_release, mdev);
	if (ret)
		goto err_irq;

	ret = mach64_reserve_console(mdev);
	if (ret)
		goto err_irq;

	mach64_stats_init(mdev);

	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_reserve;

	drm_info(dev, "%04x, %llu KiB video memory, %s texturing\n",
		 mdev->chip_id, (u64)vram >> 10,
		 mach64_agp_textures(mdev) ? "AGP" : "local");
	return 0;

err_reserve:
	mach64_bo_put(mdev->reserve_bo);
	mdev->reserve_bo = NULL;
	goto err_irq;
err_agp:
	mach64_agp_fini(mdev);
err_irq:
	mach64_irq_fini(mdev);
	return ret;
}

static void mach64_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct mach64_device *mdev = to_mach64_device(dev);

	drm_dev_unplug(dev);
	mach64_dma_fini(mdev);
	if (mdev->reserve_bo) {
		mach64_bo_put(mdev->reserve_bo);
		mdev->reserve_bo = NULL;
	}
	mach64_irq_fini(mdev);
}

/* The 3D capable GT-Pro family: Rage Pro, Rage LT Pro, Rage XL/XC and
 * Rage Mobility
 */
static const struct pci_device_id mach64_pciidlist[] = {
	{ PCI_VDEVICE(ATI, 0x4742) },	/* 3D Rage Pro AGP 1X/2X */
	{ PCI_VDEVICE(ATI, 0x4744) },	/* 3D Rage Pro AGP 1X */
	{ PCI_VDEVICE(ATI, 0x4749) },	/* 3D Rage Pro */
	{ PCI_VDEVICE(ATI, 0x474c) },	/* Rage XC */
	{ PCI_VDEVICE(ATI, 0x474d) },	/* Rage XL AGP 2X */
	{ PCI_VDEVICE(ATI, 0x474e) },	/* Rage XC AGP */
	{ PCI_VDEVICE(ATI, 0x474f) },	/* Rage XL */
	{ PCI_VDEVICE(ATI, 0x4750) },	/* 3D Rage Pro 215GP */
	{ PCI_VDEVICE(ATI, 0x4751) },	/* 3D Rage Pro 215GQ */
	{ PCI_VDEVICE(ATI, 0x4752) },	/* Rage XL */
	{ PCI_VDEVICE(ATI, 0x4753) },	/* Rage XC */
	{ PCI_VDEVICE(ATI, 0x4c42) },	/* 3D Rage LT Pro AGP-133 */
	{ PCI_VDEVICE(ATI, 0x4c44) },	/* 3D Rage LT Pro AGP-66 */
	{ PCI_VDEVICE(ATI, 0x4c49) },	/* 3D Rage LT Pro */
	{ PCI_VDEVICE(ATI, 0x4c4d) },	/* Rage Mobility P/M AGP 2X */
	{ PCI_VDEVICE(ATI, 0x4c4e) },	/* Rage Mobility L AGP 2X */
	{ PCI_VDEVICE(ATI, 0x4c50) },	/* 3D Rage LT Pro */
	{ PCI_VDEVICE(ATI, 0x4c51) },	/* 3D Rage LT Pro */
	{ PCI_VDEVICE(ATI, 0x4c52) },	/* Rage Mobility P/M */
	{ PCI_VDEVICE(ATI, 0x4c53) },	/* Rage Mobility L */
	{ }
};
MODULE_DEVICE_TABLE(pci, mach64_pciidlist);

static struct pci_driver mach64_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = mach64_pciidlist,
	.probe = mach64_pci_probe,
	.remove = mach64_pci_remove,
};

module_pci_driver(mach64_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL and additional rights");
