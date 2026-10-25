/* sis.c -- sis driver -*- linux-c -*-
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
 */

#include <linux/module.h>
#include <linux/pci.h>

#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "sis_drv.h"

static int sis_getparam_ioctl(struct drm_device *dev, void *data,
			      struct drm_file *file_priv)
{
	struct sis_device *sdev = to_sis_device(dev);
	struct drm_sis_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case SIS_PARAM_CHIPSET:
		args->value = sdev->chipset;
		break;
	case SIS_PARAM_VRAM_SIZE:
		args->value = sdev->vram_size;
		break;
	case SIS_PARAM_AGP_SIZE:
		args->value = (u64)sdev->agp_tt_pages << PAGE_SHIFT;
		break;
	case SIS_PARAM_VERTEX_MAX:
		args->value = SIS_VTX_CHUNK_SIZE;
		break;
	case SIS_PARAM_AGP_VERTEX:
		args->value = sdev->agp_vertex;
		break;
	case SIS_PARAM_VRAM_AVAIL:
		mutex_lock(&sdev->submit_lock);
		args->value = sdev->vram_size -
			(sdev->reserve_bo ? sdev->reserve_bo->tbo.base.size : 0) -
			(sdev->reserve_top_bo ?
			 sdev->reserve_top_bo->tbo.base.size : 0);
		mutex_unlock(&sdev->submit_lock);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc sis_ioctls[] = {
	DRM_IOCTL_DEF_DRV(SIS_GETPARAM, sis_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SIS_GEM_CREATE, sis_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SIS_GEM_MMAP, sis_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SIS_GEM_WAIT, sis_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SIS_SUBMIT, sis_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SIS_FB_RESERVE, sis_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(SIS_ENGINE, sis_engine_ioctl, DRM_AUTH),
};

static void sis_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct sis_device *sdev = to_sis_device(dev);

	sis_engine_release(sdev, file_priv);
	sis_reserve_file_close(sdev, file_priv);
}

DEFINE_DRM_GEM_FOPS(sis_driver_fops);

static const struct drm_driver sis_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.postclose = sis_postclose,
	.ioctls = sis_ioctls,
	.num_ioctls = ARRAY_SIZE(sis_ioctls),
	.fops = &sis_driver_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

static void sis_ttm_release(struct drm_device *dev, void *data)
{
	sis_ttm_fini(data);
	sis_agp_fini(data);
}

/* Video memory size like the X driver: SR14 on the 300, the shared memory
 * setup of the host bridge on the integrated 540/630/730
 */
static resource_size_t sis_probe_vram(struct sis_device *sdev,
				      struct pci_dev *pdev)
{
	struct pci_dev *host;
	resource_size_t size;
	u8 cfg;

	if (sdev->chipset == SIS_CHIP_300)
		return ((sis_sr_read(sdev, SIS_SR_DRAM_SIZE) & 0x3f) + 1) * SZ_1M;

	host = pci_get_domain_bus_and_slot(pci_domain_nr(pdev->bus), 0,
					   PCI_DEVFN(0, 0));
	if (!host)
		return 0;

	pci_read_config_byte(host, 0x63, &cfg);
	if (cfg & 0x80) {
		size = (resource_size_t)1 << (((cfg & 0x70) >> 4) + 21);
		pci_read_config_byte(host, 0x64, &cfg);
		if ((cfg & 0x30) == 0x30)
			size <<= 1;
	} else {
		/* Shared memory disabled, the X driver trusts SR14 then */
		size = ((sis_sr_read(sdev, SIS_SR_DRAM_SIZE) & 0x3f) + 1) * SZ_1M;
	}
	pci_dev_put(host);
	return size;
}

#define SIS_SR_UNLOCKED		0xa1

/* Unlocks the extended sequencer registers, enables the linear frame buffer,
 * MMIO and both engines as set up by the X driver and sizes video memory
 */
static int sis_hw_init(struct sis_device *sdev, struct pci_dev *pdev)
{
	u8 lock, sr20, sr1e;

	lock = sis_sr_read(sdev, SIS_SR_PASSWORD);
	if (lock != SIS_SR_UNLOCKED) {
		sis_sr_write(sdev, SIS_SR_PASSWORD, SIS_SR_UNLOCK);
		if (sis_sr_read(sdev, SIS_SR_PASSWORD) != SIS_SR_UNLOCKED) {
			drm_err(&sdev->drm, "relocated I/O ports not usable\n");
			return -ENODEV;
		}
	}

	sr20 = sis_sr_read(sdev, SIS_SR_PCI);
	if ((sr20 & (SIS_SR20_LINEAR | SIS_SR20_MMIO)) !=
	    (SIS_SR20_LINEAR | SIS_SR20_MMIO))
		sis_sr_write(sdev, SIS_SR_PCI, sr20 | SIS_SR20_LINEAR |
			     SIS_SR20_PCI_IO | SIS_SR20_MMIO);

	sr1e = sis_sr_read(sdev, SIS_SR_ENGINE);
	if ((sr1e & (SIS_SR1E_2D | SIS_SR1E_3D)) != (SIS_SR1E_2D | SIS_SR1E_3D)) {
		drm_info(&sdev->drm, "enabling the 2D and 3D engines\n");
		sis_sr_write(sdev, SIS_SR_ENGINE, sr1e | SIS_SR1E_2D | SIS_SR1E_3D);
	}

	sdev->vram_size = min_t(resource_size_t, sis_probe_vram(sdev, pdev),
				pci_resource_len(pdev, 0));

	/* Restore the lock like the X driver does */
	sis_sr_write(sdev, SIS_SR_PASSWORD,
		     lock == SIS_SR_UNLOCKED ? SIS_SR_UNLOCK : 0x00);
	return 0;
}

/* Bytes from the turbo queue set up by the X driver or sisfb to the end of
 * video memory, 0 while it is off
 */
u64 sis_tq_top(struct sis_device *sdev)
{
	u8 lock, addr, set;
	u64 start;

	if (sis_is_6326(sdev))
		return sis6326_tq_top(sdev);

	lock = sis_sr_read(sdev, SIS_SR_PASSWORD);
	if (lock != SIS_SR_UNLOCKED)
		sis_sr_write(sdev, SIS_SR_PASSWORD, SIS_SR_UNLOCK);
	addr = sis_sr_read(sdev, SIS_SR_TQ_ADDR);
	set = sis_sr_read(sdev, SIS_SR_TQ_SET);
	if (lock != SIS_SR_UNLOCKED)
		sis_sr_write(sdev, SIS_SR_PASSWORD, 0x00);

	if ((set & SIS_SR27_TQ_ENABLE) != SIS_SR27_TQ_ENABLE)
		return 0;
	start = (u64)(((set & 0x03) << 8) | addr) * SZ_64K;
	return start < sdev->vram_size ? sdev->vram_size - start : 0;
}

static int sis_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct sis_device *sdev;
	struct drm_device *dev;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	sdev = devm_drm_dev_alloc(&pdev->dev, &sis_driver, struct sis_device,
				  drm);
	if (IS_ERR(sdev))
		return PTR_ERR(sdev);
	dev = &sdev->drm;
	pci_set_drvdata(pdev, dev);

	sdev->chipset = ent->driver_data;
	mutex_init(&sdev->submit_lock);
	init_waitqueue_head(&sdev->engine_queue);

	pci_set_master(pdev);

	/* BAR 0 frame buffer, BAR 1 registers, BAR 2 relocated VGA I/O */
	/* The 6326 takes register bursts, single writes are slow on its bus */
	if (sdev->chipset == SIS_CHIP_6326) {
		ret = pcim_request_region(pdev, 1, "sis-mmio");
		if (ret)
			return ret;
		sdev->mmio = devm_ioremap_wc(&pdev->dev,
					     pci_resource_start(pdev, 1),
					     pci_resource_len(pdev, 1));
		if (!sdev->mmio)
			return -ENOMEM;
		sdev->mmio_wc = true;
	} else {
		sdev->mmio = pcim_iomap_region(pdev, 1, "sis-mmio");
		if (IS_ERR(sdev->mmio))
			return PTR_ERR(sdev->mmio);
	}
	sdev->relio = pcim_iomap(pdev, 2, 0);
	if (!sdev->relio)
		return -ENODEV;
	sdev->fb_base = pci_resource_start(pdev, 0);

	ret = sis_is_6326(sdev) ? sis6326_hw_init(sdev) : sis_hw_init(sdev, pdev);
	if (ret)
		return ret;
	if (sdev->vram_size < SZ_4M) {
		drm_err(dev, "unusable video memory size %pa\n",
			&sdev->vram_size);
		return -ENODEV;
	}

	ret = sis_engine_init(sdev);
	if (ret)
		return ret;

	ret = sis_agp_init(sdev);
	if (ret)
		goto err_engine;

	ret = sis_ttm_init(sdev);
	if (ret)
		goto err_agp;

	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, sis_ttm_release, sdev);
	if (ret)
		goto err_engine;

	ret = sis_reserve_console(sdev);
	if (ret)
		goto err_engine;

	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_reserve;

	drm_info(dev, "SiS %s, %llu KiB video memory, %s textures, %s vertices\n",
		 sdev->chipset == SIS_CHIP_300 ? "300" :
		 sdev->chipset == SIS_CHIP_540 ? "540" :
		 sdev->chipset == SIS_CHIP_6326 ? "6326" : "630/730",
		 (u64)sdev->vram_size >> 10,
		 sdev->agp_tt_pages ? "AGP" : "VRAM",
		 sdev->agp_vertex ? "AGP" : "MMIO");
	return 0;

err_reserve:
	sis_reserve_release(sdev);
	goto err_engine;
err_agp:
	sis_agp_fini(sdev);
err_engine:
	sis_engine_fini(sdev);
	return ret;
}

static void sis_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct sis_device *sdev = to_sis_device(dev);

	drm_dev_unplug(dev);
	mutex_lock(&sdev->submit_lock);
	sis_wait_idle_locked(sdev);
	sis_reserve_release(sdev);
	mutex_unlock(&sdev->submit_lock);
	sis_engine_fini(sdev);
}

/* Only the 300 series 3D engine is supported, the 315 and later differ */
#define PCI_DEVICE_ID_SI_6326	0x6326

static const struct pci_device_id sis_pciidlist[] = {
	{ PCI_VDEVICE(SI, PCI_DEVICE_ID_SI_300), SIS_CHIP_300 },
	{ PCI_VDEVICE(SI, PCI_DEVICE_ID_SI_540_VGA), SIS_CHIP_540 },
	{ PCI_VDEVICE(SI, PCI_DEVICE_ID_SI_630_VGA), SIS_CHIP_630 },
	{ PCI_VDEVICE(SI, PCI_DEVICE_ID_SI_6326), SIS_CHIP_6326 },
	{ }
};
MODULE_DEVICE_TABLE(pci, sis_pciidlist);

static struct pci_driver sis_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = sis_pciidlist,
	.probe = sis_pci_probe,
	.remove = sis_pci_remove,
};

module_pci_driver(sis_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL and additional rights");
