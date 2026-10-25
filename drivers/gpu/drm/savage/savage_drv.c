/* savage_drv.c -- Savage driver for Linux
 *
 * Copyright 2004  Felix Kuehling
 * Copyright 2026 René Rebe <rene@exactco.de>
 * All Rights Reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sub license,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the
 * next paragraph) shall be included in all copies or substantial portions
 * of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 * NON-INFRINGEMENT. IN NO EVENT SHALL FELIX KUEHLING BE LIABLE FOR
 * ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF
 * CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION
 * WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */

#include <linux/module.h>
#include <linux/pci.h>

#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "savage_drv.h"

static int savage_getparam_ioctl(struct drm_device *dev, void *data,
				 struct drm_file *file_priv)
{
	struct savage_device *sdev = to_savage_device(dev);
	struct drm_savage_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case SAVAGE_PARAM_CHIP_ID:
		args->value = sdev->chip;
		break;
	case SAVAGE_PARAM_FAMILY:
		args->value = sdev->family;
		break;
	case SAVAGE_PARAM_VRAM_SIZE:
		args->value = sdev->managed_size;
		break;
	case SAVAGE_PARAM_AGP_SIZE:
		args->value = sdev->agp_ready ?
			(u64)sdev->agp_tt_pages << PAGE_SHIFT : 0;
		break;
	case SAVAGE_PARAM_APERTURE_SWAP:
		args->value = 0;
		break;
	case SAVAGE_PARAM_CMD_DMA:
		args->value = sdev->use_dma;
		break;
	case SAVAGE_PARAM_PRIM_MAX:
		args->value = 0xffff;
		break;
	case SAVAGE_PARAM_VERTEX_DMA:
		args->value = sdev->use_vtx_dma;
		break;
	case SAVAGE_PARAM_PAGE_FLIP:
		args->value = sdev->can_flip;
		break;
	case SAVAGE_PARAM_PRIM_RUNS:
		args->value = 1;
		break;
	case SAVAGE_PARAM_VRAM_AVAIL:
		mutex_lock(&sdev->submit_lock);
		args->value = sdev->managed_size -
			(sdev->reserve_bo ? sdev->reserve_bo->tbo.base.size : 0);
		mutex_unlock(&sdev->submit_lock);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc savage_ioctls[] = {
	DRM_IOCTL_DEF_DRV(SAVAGE_GETPARAM, savage_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SAVAGE_GEM_CREATE, savage_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SAVAGE_GEM_MMAP, savage_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SAVAGE_GEM_WAIT, savage_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SAVAGE_SUBMIT, savage_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SAVAGE_FB_RESERVE, savage_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(SAVAGE_ENGINE, savage_engine_ioctl, DRM_MASTER),
};

static void savage_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct savage_device *sdev = to_savage_device(dev);

	savage_engine_release(sdev, file_priv);
	savage_reserve_file_close(sdev, file_priv);
}

DEFINE_DRM_GEM_FOPS(savage_driver_fops);

static const struct drm_driver savage_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.postclose = savage_postclose,
	.gem_create_object = savage_gem_create_object,
	.ioctls = savage_ioctls,
	.num_ioctls = ARRAY_SIZE(savage_ioctls),
	.fops = &savage_driver_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

static void savage_ttm_release(struct drm_device *dev, void *data)
{
	savage_ttm_fini(data);
}

/* Color I/O addresses and the enhanced mode registers, like savagefb */
static void savage_enable_mmio(struct savage_device *sdev)
{
	u8 val;

	val = SAVAGE_READ8(SAVAGE_VGA_ENABLE);
	if (!(val & 0x01))
		SAVAGE_WRITE8(SAVAGE_VGA_ENABLE, val | 0x01);
	val = SAVAGE_READ8(SAVAGE_VGA_MISC_R);
	if (!(val & 0x01))
		SAVAGE_WRITE8(SAVAGE_VGA_MISC_W, val | 0x01);

	if (sdev->family >= S3_SAVAGE4) {
		val = savage_crtc_read(sdev, 0x40);
		if (!(val & 0x01))
			savage_crtc_write(sdev, 0x40, val | 0x01);
	}
}

/* Installed video memory from CR36, decoded per family like the X driver */
static resource_size_t savage_probe_vram(struct savage_device *sdev)
{
	static const u8 ram_s3d[] = { 8, 4, 4, 2 };
	static const u8 ram_mx[] = { 2, 8, 4, 16, 8, 16, 4, 16 };
	static const u8 ram_nb[] = { 0, 2, 4, 8, 16, 32, 16, 2 };
	u8 ram_s4[] = { 2, 4, 8, 12, 16, 32, 64, 32 };
	u8 cr36 = savage_crtc_read(sdev, 0x36);
	unsigned int mb = 0;

	switch (sdev->family) {
	case S3_SAVAGE3D:
		mb = ram_s3d[(cr36 & 0xc0) >> 6];
		break;
	case S3_SAVAGE4:
		/* 4 banks of 2Mx32 SDRAM report 4 MiB for 8 MiB */
		if ((savage_crtc_read(sdev, 0x68) & 0xc0) == (0x01 << 6))
			ram_s4[1] = 8;
		mb = ram_s4[(cr36 & 0xe0) >> 5];
		break;
	case S3_SAVAGE_MX:
	case S3_SUPERSAVAGE:
		mb = ram_mx[(cr36 & 0x0e) >> 1];
		break;
	case S3_PROSAVAGE:
	case S3_PROSAVAGEDDR:
	case S3_TWISTER:
		mb = ram_nb[(cr36 & 0xe0) >> 5];
		break;
	default:
		break;
	}

	if (!mb)
		drm_err(&sdev->drm, "unknown memory configuration CR36 0x%02x\n",
			cr36);
	return (resource_size_t)mb * SZ_1M;
}

static int savage_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct savage_device *sdev;
	resource_size_t mmio_base, fb_len;
	struct drm_device *dev;
	int fb_bar;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	sdev = devm_drm_dev_alloc(&pdev->dev, &savage_driver,
				  struct savage_device, drm);
	if (IS_ERR(sdev))
		return PTR_ERR(sdev);
	dev = &sdev->drm;
	pci_set_drvdata(pdev, dev);

	sdev->chip = pdev->device;
	sdev->family = ent->driver_data;
	mutex_init(&sdev->submit_lock);
	init_waitqueue_head(&sdev->engine_queue);

	pci_set_master(pdev);

	/* Savage3D/MX/IX: VRAM and MMIO in BAR 0, the others MMIO in BAR 0 */
	if (savage_is_s3d(sdev)) {
		fb_bar = 0;
		mmio_base = pci_resource_start(pdev, 0) + SAVAGE_MMIO_OFFSET_S3D;
		fb_len = SAVAGE_MMIO_OFFSET_S3D;
		if (pci_resource_len(pdev, 0) < SAVAGE_MMIO_OFFSET_S3D +
						SAVAGE_MMIO_SIZE)
			return -ENODEV;
	} else {
		fb_bar = 1;
		mmio_base = pci_resource_start(pdev, 0);
		fb_len = pci_resource_len(pdev, 1);
		if (pci_resource_len(pdev, 0) < SAVAGE_MMIO_SIZE)
			return -ENODEV;
	}

	if (!devm_request_mem_region(&pdev->dev, mmio_base, SAVAGE_MMIO_SIZE,
				     "savage-mmio"))
		return -EBUSY;
	sdev->mmio = devm_ioremap(&pdev->dev, mmio_base, SAVAGE_MMIO_SIZE);
	if (!sdev->mmio)
		return -ENOMEM;
	sdev->bci = sdev->mmio + SAVAGE_BCI_OFFSET;
	sdev->fb_base = pci_resource_start(pdev, fb_bar);

	savage_enable_mmio(sdev);

	sdev->vram_size = min(savage_probe_vram(sdev), fb_len);
	if (sdev->vram_size <= SAVAGE_TOP_RESERVE + SZ_1M)
		return -ENODEV;

	/* The 3D engine addresses 32 MiB, the X driver keeps the top */
	if (sdev->vram_size <= SAVAGE_3D_ADDR_LIMIT)
		sdev->managed_size = (sdev->vram_size - SAVAGE_TOP_RESERVE) &
				     PAGE_MASK;
	else
		sdev->managed_size = SAVAGE_3D_ADDR_LIMIT;

	/* The DRI1 driver flipped the Savage4 primary stream from the BCI,
	 * the mobile chips have a second display controller
	 */
	sdev->can_flip = sdev->family >= S3_SAVAGE4 &&
			 sdev->family <= S3_PROSAVAGEDDR;

	savage_fence_init(sdev);

	ret = savage_dma_init(sdev);
	if (ret)
		goto err_fence;

	ret = savage_agp_init(sdev);
	if (ret)
		goto err_fence;

	ret = savage_ttm_init(sdev);
	if (ret)
		goto err_agp;

	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, savage_ttm_release, sdev);
	if (ret)
		goto err_agp;

	ret = savage_reserve_console(sdev);
	if (ret)
		goto err_agp;

	savage_stats_init(sdev);

	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_reserve;

	drm_info(dev, "chip 0x%04x, %llu MiB, %llu KiB managed, %s\n",
		 sdev->chip, (u64)sdev->vram_size >> 20,
		 (u64)sdev->managed_size >> 10,
		 sdev->use_dma ? "command DMA" : "BCI writes");
	return 0;

err_reserve:
	savage_bo_put(sdev->reserve_bo);
	sdev->reserve_bo = NULL;
err_agp:
	savage_agp_fini(sdev);
err_fence:
	savage_fence_fini(sdev);
	return ret;
}

static void savage_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct savage_device *sdev = to_savage_device(dev);

	drm_dev_unplug(dev);
	savage_dma_fini(sdev);
	if (sdev->reserve_bo) {
		savage_bo_put(sdev->reserve_bo);
		sdev->reserve_bo = NULL;
	}
	savage_fence_fini(sdev);
	savage_agp_fini(sdev);
}

#define SAVAGE_ID(id, family) \
	{ PCI_DEVICE(PCI_VENDOR_ID_S3, id), .driver_data = (family) }

/* The Savage2000 is not claimed, DRI never supported its 3D engine */
static const struct pci_device_id savage_pciidlist[] = {
	SAVAGE_ID(0x8a20, S3_SAVAGE3D),
	SAVAGE_ID(0x8a21, S3_SAVAGE3D),
	SAVAGE_ID(0x8a22, S3_SAVAGE4),
	SAVAGE_ID(0x8a23, S3_SAVAGE4),
	SAVAGE_ID(0x8c10, S3_SAVAGE_MX),
	SAVAGE_ID(0x8c11, S3_SAVAGE_MX),
	SAVAGE_ID(0x8c12, S3_SAVAGE_MX),
	SAVAGE_ID(0x8c13, S3_SAVAGE_MX),
	SAVAGE_ID(0x8c22, S3_SUPERSAVAGE),
	SAVAGE_ID(0x8c24, S3_SUPERSAVAGE),
	SAVAGE_ID(0x8c26, S3_SUPERSAVAGE),
	SAVAGE_ID(0x8c2a, S3_SUPERSAVAGE),
	SAVAGE_ID(0x8c2b, S3_SUPERSAVAGE),
	SAVAGE_ID(0x8c2c, S3_SUPERSAVAGE),
	SAVAGE_ID(0x8c2d, S3_SUPERSAVAGE),
	SAVAGE_ID(0x8c2e, S3_SUPERSAVAGE),
	SAVAGE_ID(0x8c2f, S3_SUPERSAVAGE),
	SAVAGE_ID(0x8a25, S3_PROSAVAGE),
	SAVAGE_ID(0x8a26, S3_PROSAVAGE),
	SAVAGE_ID(0x8d01, S3_TWISTER),
	SAVAGE_ID(0x8d02, S3_TWISTER),
	SAVAGE_ID(0x8d03, S3_PROSAVAGEDDR),
	SAVAGE_ID(0x8d04, S3_PROSAVAGEDDR),
	{ }
};
MODULE_DEVICE_TABLE(pci, savage_pciidlist);

static struct pci_driver savage_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = savage_pciidlist,
	.probe = savage_pci_probe,
	.remove = savage_pci_remove,
};

module_pci_driver(savage_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("Dual MIT/GPL");
