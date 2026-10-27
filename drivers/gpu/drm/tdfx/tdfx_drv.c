/* tdfx_drv.c -- tdfx driver -*- linux-c -*-
 * Created: Thu Oct  7 10:38:32 1999 by faith@precisioninsight.com
 *
 * Copyright 1999 Precision Insight, Inc., Cedar Park, Texas.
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
 *
 * Authors:
 *    Rickard E. (Rik) Faith <faith@valinux.com>
 *    Daryll Strauss <daryll@valinux.com>
 *    Gareth Hughes <gareth@valinux.com>
 *
 * GEM/TTM render driver with command FIFO submission:
 *    René Rebe <rene@exactco.de>
 */

#include <linux/module.h>

#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "tdfx_drv.h"

static int tdfx_getparam_ioctl(struct drm_device *dev, void *data,
			       struct drm_file *file_priv)
{
	struct tdfx_device *tdev = to_tdfx_device(dev);
	struct drm_tdfx_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case TDFX_PARAM_CHIP:
		args->value = tdev->chip;
		break;
	case TDFX_PARAM_DEVICE_ID:
		args->value = tdev->device_id;
		break;
	case TDFX_PARAM_VRAM_SIZE:
		args->value = tdev->vram_size;
		break;
	case TDFX_PARAM_NUM_TMUS:
		args->value = tdev->num_tmus;
		break;
	case TDFX_PARAM_APERTURE_SWIZZLE:
		args->value = tdfx_aperture_swizzle(tdev);
		break;
	case TDFX_PARAM_NUM_CHIPS:
		args->value = tdev->num_chips;
		break;
	case TDFX_PARAM_FIFO_AGP:
		args->value = tdev->ring_agp;
		break;
	case TDFX_PARAM_FLIP:
		args->value = !tdfx_is_cvg(tdev);
		break;
	case TDFX_PARAM_MAX_SUBMIT:
		args->value = TDFX_MAX_SUBMIT_SIZE;
		break;
	case TDFX_PARAM_VRAM_AVAIL:
		args->value = tdev->vram_size - atomic64_read(&tdev->pinned_size);
		break;
	case TDFX_PARAM_TMU0_SIZE:
		args->value = tdev->tmu_size[0];
		break;
	case TDFX_PARAM_TMU1_SIZE:
		args->value = tdev->tmu_size[1];
		break;
	case TDFX_PARAM_CVG_SCREEN:
		args->value = tdev->cvg.width | tdev->cvg.height << 16;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc tdfx_ioctls[] = {
	DRM_IOCTL_DEF_DRV(TDFX_GETPARAM, tdfx_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TDFX_GEM_CREATE, tdfx_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TDFX_GEM_MMAP, tdfx_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TDFX_GEM_WAIT, tdfx_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TDFX_SUBMIT, tdfx_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TDFX_FB_RESERVE, tdfx_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(TDFX_ENGINE, tdfx_engine_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(TDFX_CVG_MODE, tdfx_cvg_mode_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(TDFX_CVG_READ, tdfx_cvg_read_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TDFX_CVG_GAMMA, tdfx_cvg_gamma_ioctl, DRM_MASTER),
};

static void tdfx_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct tdfx_device *tdev = to_tdfx_device(dev);

	tdfx_engine_release(tdev, file_priv);
	tdfx_reserve_file_close(tdev, file_priv);
}

DEFINE_DRM_GEM_FOPS(tdfx_driver_fops);

static const struct drm_driver tdfx_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.postclose = tdfx_postclose,
	.ioctls = tdfx_ioctls,
	.num_ioctls = ARRAY_SIZE(tdfx_ioctls),
	.fops = &tdfx_driver_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

static void tdfx_ttm_release(struct drm_device *dev, void *data)
{
	tdfx_ttm_fini(data);
}

/* Memory size from the strapping (spec 16.7, 16.8), like the X driver */
static resource_size_t tdfx_probe_vram(struct tdfx_device *tdev)
{
	u32 draminit0 = TDFX_READ(TDFX_DRAMINIT0);
	u32 draminit1 = TDFX_READ(TDFX_DRAMINIT1);
	int num_chips = (draminit0 & TDFX_DRAMINIT0_SGRAM_NUM) ? 8 : 4;
	int chip_size;		/* MiB */

	if (tdev->chip != TDFX_CHIP_VSA100) {
		/* SDRAM boards use 16 Mbit parts only, the SGRAM straps are ignored */
		if (draminit1 & TDFX_DRAMINIT1_MEM_SDRAM)
			return SZ_16M;
		chip_size = (draminit0 & TDFX_DRAMINIT0_SGRAM_TYPE) ? 2 : 1;
	} else {
		chip_size = 1 << ((draminit0 & TDFX_DRAMINIT0_SGRAM_TYPE_MASK) >>
				  TDFX_DRAMINIT0_SGRAM_TYPE_SHIFT);
	}
	return (resource_size_t)num_chips * chip_size * SZ_1M;
}

/* The second VSA-100 of a Voodoo5 5500 is the next function of the slot */
static u8 tdfx_count_chips(struct pci_dev *pdev)
{
	u8 n = 1;
	int fn;

	for (fn = 1; fn < 8; fn++) {
		struct pci_dev *p = pci_get_slot(pdev->bus,
						 PCI_DEVFN(PCI_SLOT(pdev->devfn), fn));

		if (!p)
			continue;
		if (p->vendor == pdev->vendor && p->device == pdev->device)
			n++;
		pci_dev_put(p);
	}
	return n;
}

static int tdfx_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct tdfx_device *tdev;
	struct drm_device *dev;
	resource_size_t fb_len;
	int ret;

	/* Only the master chip of multi chip boards has the display */
	if (PCI_FUNC(pdev->devfn) != 0)
		return -ENODEV;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	tdev = devm_drm_dev_alloc(&pdev->dev, &tdfx_driver, struct tdfx_device,
				  drm);
	if (IS_ERR(tdev))
		return PTR_ERR(tdev);
	dev = &tdev->drm;
	pci_set_drvdata(pdev, dev);

	tdev->device_id = pdev->device;
	tdev->chip = ent->driver_data;
	tdev->num_chips = tdfx_count_chips(pdev);
	mutex_init(&tdev->submit_lock);
	init_waitqueue_head(&tdev->engine_queue);

	pci_set_master(pdev);

	/* BAR 0 holds the registers, BAR 1 the linear frame buffer; the
	 * Voodoo2 has registers, FIFO window, LFB and texture port in BAR 0
	 */
	ret = pcim_request_region(pdev, 0, "tdfx-mmio");
	if (ret)
		return ret;
	tdev->mmio = devm_ioremap(&pdev->dev, pci_resource_start(pdev, 0),
				  tdfx_is_cvg(tdev) ? CVG_REGS_SIZE : TDFX_MMIO_SIZE);
	if (!tdev->mmio)
		return -ENOMEM;

	if (tdfx_is_cvg(tdev)) {
		ret = tdfx_cvg_init(tdev);
		if (ret)
			return ret;
		goto memory;
	}

	tdev->fb_base = pci_resource_start(pdev, 1);
	fb_len = pci_resource_len(pdev, 1);

	tdev->vram_size = min(tdfx_probe_vram(tdev), fb_len);
	if (tdev->vram_size < SZ_4M) {
		drm_err(dev, "unusable video memory size %pa\n",
			&tdev->vram_size);
		return -ENODEV;
	}

	/* Glide restricts 4 and 8 MiB Avenger boards (Velocity) to one TMU */
	if (tdev->chip == TDFX_CHIP_BANSHEE ||
	    (tdev->chip == TDFX_CHIP_VOODOO3 && tdev->vram_size <= SZ_8M))
		tdev->num_tmus = 1;
	else
		tdev->num_tmus = 2;

memory:
	tdfx_fence_init(tdev);

	ret = tdfx_ttm_init(tdev);
	if (ret) {
		drm_err(dev, "memory manager setup failed: %d\n", ret);
		goto err_fence;
	}

	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, tdfx_ttm_release, tdev);
	if (ret)
		goto err_fence;

	/* The Voodoo2 display buffers are laid out by the mode */
	if (!tdfx_is_cvg(tdev)) {
		ret = tdfx_reserve_console(tdev);
		if (ret)
			goto err_fence;
	}

	ret = tdfx_fifo_init(tdev);
	if (ret) {
		drm_err(dev, "command FIFO setup failed: %d\n", ret);
		goto err_reserve;
	}

	tdfx_check_lfb_tiling(tdev);
	tdfx_stats_init(tdev);
	tdfx_irq_init(tdev);

	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_fifo;
	tdfx_debugfs_register(tdev);

	drm_info(dev, "%s, %llu KiB, %u TMU%s, %u chip%s, %s command FIFO\n",
		 tdev->chip == TDFX_CHIP_VOODOO2 ? "Voodoo2" :
		 tdev->chip == TDFX_CHIP_BANSHEE ? "Voodoo Banshee" :
		 tdev->chip == TDFX_CHIP_VOODOO3 ? "Voodoo3" : "VSA-100",
		 (u64)tdev->vram_size >> 10, tdev->num_tmus,
		 tdev->num_tmus > 1 ? "s" : "", tdev->num_chips,
		 tdev->num_chips > 1 ? "s, only the first one used" : "",
		 tdev->ring_agp ? "AGP" : "video memory");
	return 0;

err_fifo:
	tdfx_irq_fini(tdev);
	tdfx_fifo_fini(tdev);
err_reserve:
	tdfx_bo_put(tdev->reserve_bo);
	tdev->reserve_bo = NULL;
err_fence:
	tdfx_fence_fini(tdev);
	if (tdfx_is_cvg(tdev))
		tdfx_cvg_fini(tdev);
	return ret;
}

static void tdfx_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct tdfx_device *tdev = to_tdfx_device(dev);

	drm_dev_unplug(dev);
	tdfx_irq_fini(tdev);
	tdfx_fifo_fini(tdev);
	if (tdev->reserve_bo) {
		tdfx_bo_put(tdev->reserve_bo);
		tdev->reserve_bo = NULL;
	}
	tdfx_fence_fini(tdev);
	if (tdfx_is_cvg(tdev))
		tdfx_cvg_fini(tdev);
}

static const struct pci_device_id tdfx_pciidlist[] = {
	{ PCI_VDEVICE(3DFX, TDFX_PCI_VOODOO2), TDFX_CHIP_VOODOO2 },
	{ PCI_VDEVICE(3DFX, TDFX_PCI_BANSHEE), TDFX_CHIP_BANSHEE },
	{ PCI_VDEVICE(3DFX, TDFX_PCI_VELOCITY), TDFX_CHIP_VOODOO3 },
	{ PCI_VDEVICE(3DFX, TDFX_PCI_VOODOO3), TDFX_CHIP_VOODOO3 },
	{ PCI_VDEVICE(3DFX, TDFX_PCI_VOODOO4), TDFX_CHIP_VSA100 },
	{ PCI_VDEVICE(3DFX, TDFX_PCI_VOODOO5), TDFX_CHIP_VSA100 },
	{ }
};
MODULE_DEVICE_TABLE(pci, tdfx_pciidlist);

static struct pci_driver tdfx_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = tdfx_pciidlist,
	.probe = tdfx_pci_probe,
	.remove = tdfx_pci_remove,
};

module_pci_driver(tdfx_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL and additional rights");
