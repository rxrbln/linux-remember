/* i810_drv.c -- I810 driver -*- linux-c -*-
 * Created: Mon Dec 13 01:56:22 1999 by jhartmann@precisioninsight.com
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
 * VA LINUX SYSTEMS AND/OR ITS SUPPLIERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors:
 *    Rickard E. (Rik) Faith <faith@valinux.com>
 *    Jeff Hartmann <jhartmann@valinux.com>
 *    Gareth Hughes <gareth@valinux.com>
 */

#include <linux/module.h>

#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "i810_drv.h"

static unsigned int i810_display_mb;
module_param_named(display_mb, i810_display_mb, uint, 0444);
MODULE_PARM_DESC(display_mb, "MiB of aperture left to the display driver (0 = half)");

int i810_irq;
module_param_named(irq, i810_irq, int, 0444);
MODULE_PARM_DESC(irq, "Use the user interrupt for fences (0 = poll the status page)");

static int i810_getparam_ioctl(struct drm_device *dev, void *data,
			       struct drm_file *file_priv)
{
	struct i810_device *idev = to_i810_device(dev);
	struct drm_i810_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case I810_PARAM_CHIPSET:
		args->value = idev->chipset;
		break;
	case I810_PARAM_APERTURE_SIZE:
		args->value = idev->aper_size;
		break;
	case I810_PARAM_DISPLAY_SIZE:
		args->value = (u64)idev->display_pages << PAGE_SHIFT;
		break;
	case I810_PARAM_TT_SIZE:
		args->value = (u64)(idev->tt_pages - idev->display_pages) <<
			      PAGE_SHIFT;
		break;
	case I810_PARAM_VERTEX_MAX:
		args->value = I810_VERTEX_MAX_DWORDS * 4;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc i810_ioctls[] = {
	DRM_IOCTL_DEF_DRV(I810_GETPARAM, i810_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(I810_GEM_CREATE, i810_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(I810_GEM_MMAP, i810_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(I810_GEM_WAIT, i810_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(I810_SUBMIT, i810_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(I810_FB_RESERVE, i810_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(I810_ENGINE, i810_engine_ioctl, DRM_MASTER),
};

static void i810_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct i810_device *idev = to_i810_device(dev);

	i810_engine_release(idev, file_priv);
	i810_reserve_file_close(idev, file_priv);
}

DEFINE_DRM_GEM_FOPS(i810_driver_fops);

static const struct drm_driver i810_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.postclose = i810_postclose,
	.ioctls = i810_ioctls,
	.num_ioctls = ARRAY_SIZE(i810_ioctls),
	.fops = &i810_driver_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

/* ================================================================
 * GTT
 *
 * The aperture is shared with the X server, which acquires the backend
 * through agpgart to bind its memory: the bridge is used without acquiring
 * it.  The kernel area at the top holds the ring, buffer objects are bound
 * between the display range and the kernel area.
 */

static int i810_agp_init(struct i810_device *idev)
{
	struct pci_dev *pdev = to_pci_dev(idev->drm.dev);
	unsigned long aper_pages, kpages, pg_start, display;
	struct agp_bridge_data *bridge;
	struct agp_kern_info info;
	struct agp_memory *mem;
	int ret;

	/* intel-agp registers the bridge when it binds the host bridge */
	bridge = agp_find_bridge(pdev);
	if (!bridge)
		return dev_err_probe(&pdev->dev, -EPROBE_DEFER,
				     "waiting for the intel-agp GTT\n");

	ret = agp_copy_info(bridge, &info);
	if (ret)
		return ret;

	aper_pages = (info.aper_size * SZ_1M) >> PAGE_SHIFT;
	kpages = I810_KAREA_SIZE >> PAGE_SHIFT;
	display = i810_display_mb ? ((unsigned long)i810_display_mb * SZ_1M) >> PAGE_SHIFT :
				    aper_pages / 2;
	if (!info.aper_size || display < (SZ_4M >> PAGE_SHIFT) ||
	    display + kpages + (SZ_4M >> PAGE_SHIFT) > aper_pages) {
		drm_err(&idev->drm, "unusable split of the %zu MiB aperture\n",
			info.aper_size);
		return -EINVAL;
	}

	mem = agp_allocate_memory(bridge, kpages, AGP_NORMAL_MEMORY);
	if (!mem)
		return -ENOMEM;

	pg_start = aper_pages - kpages;
	ret = agp_bind_memory(mem, pg_start);
	if (ret)
		goto out_free;

	idev->karea_cpu = ioremap_wc(info.aper_base + (pg_start << PAGE_SHIFT),
				     I810_KAREA_SIZE);
	if (!idev->karea_cpu) {
		ret = -ENOMEM;
		goto out_unbind;
	}

	idev->agp_bridge = bridge;
	idev->karea = mem;
	idev->karea_gtt = pg_start << PAGE_SHIFT;
	idev->aper_base = info.aper_base;
	idev->aper_size = (u64)info.aper_size * SZ_1M;
	idev->display_pages = display;
	idev->tt_pages = pg_start;
	return 0;

out_unbind:
	agp_unbind_memory(mem);
out_free:
	agp_free_memory(mem);
	return ret;
}

static void i810_agp_fini(struct i810_device *idev)
{
	if (!idev->karea)
		return;

	iounmap(idev->karea_cpu);
	agp_unbind_memory(idev->karea);
	agp_free_memory(idev->karea);
	idev->karea = NULL;
}

/* Buffer objects may outlive the device until the last file closes */
static void i810_ttm_release(struct drm_device *dev, void *data)
{
	i810_ttm_fini(data);
	i810_agp_fini(data);
}

static int i810_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct i810_device *idev;
	struct drm_device *dev;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	idev = devm_drm_dev_alloc(&pdev->dev, &i810_driver, struct i810_device,
				  drm);
	if (IS_ERR(idev))
		return PTR_ERR(idev);
	dev = &idev->drm;
	pci_set_drvdata(pdev, dev);

	idev->chipset = pdev->device;
	mutex_init(&idev->submit_lock);
	init_waitqueue_head(&idev->engine_queue);

	pci_set_master(pdev);

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* BAR 1 contains registers, BAR 0 is the graphics aperture */
	idev->mmio = pcim_iomap_region(pdev, 1, "i810-mmio");
	if (IS_ERR(idev->mmio))
		return PTR_ERR(idev->mmio);

	ret = i810_agp_init(idev);
	if (ret)
		return ret;

	ret = i810_ttm_init(idev);
	if (ret) {
		i810_agp_fini(idev);
		return ret;
	}

	ret = drmm_add_action_or_reset(dev, i810_ttm_release, idev);
	if (ret)
		return ret;

	ret = i810_dma_init(idev);
	if (ret)
		return ret;

	ret = i810_irq_init(idev);
	if (ret)
		goto err_dma;

	i810_stats_init(idev);

	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_irq;

	drm_info(dev, "%s, %llu MiB aperture: %lu MiB display, %lu MiB buffers, %s fences\n",
		 idev->chipset == 0x1132 ? "i815" : "i810",
		 idev->aper_size >> 20, idev->display_pages >> (20 - PAGE_SHIFT),
		 (idev->tt_pages - idev->display_pages) >> (20 - PAGE_SHIFT),
		 idev->irq_requested ? "interrupt" : "polled");
	return 0;

err_irq:
	i810_irq_fini(idev);
err_dma:
	i810_dma_fini(idev);
	return ret;
}

static void i810_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct i810_device *idev = to_i810_device(dev);

	drm_dev_unplug(dev);
	i810_irq_fini(idev);
	i810_dma_fini(idev);
	mutex_lock(&idev->submit_lock);
	i810_reserve_release(idev);
	mutex_unlock(&idev->submit_lock);
}

/* i810, i810-DC100, i810E and i815, later chips are driven by i915 */
static const struct pci_device_id i810_pciidlist[] = {
	{ PCI_VDEVICE(INTEL, 0x7121) },
	{ PCI_VDEVICE(INTEL, 0x7123) },
	{ PCI_VDEVICE(INTEL, 0x7125) },
	{ PCI_VDEVICE(INTEL, 0x1132) },
	{ }
};
MODULE_DEVICE_TABLE(pci, i810_pciidlist);
MODULE_SOFTDEP("pre: intel-agp");

static struct pci_driver i810_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = i810_pciidlist,
	.probe = i810_pci_probe,
	.remove = i810_pci_remove,
};

module_pci_driver(i810_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL and additional rights");
