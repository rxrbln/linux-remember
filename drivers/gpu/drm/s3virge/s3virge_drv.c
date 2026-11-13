// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * S3 ViRGE 3D render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Render-only GEM/TTM driver for the S3d engine of the S3 ViRGE family,
 * used by the Mesa s3virge DRI2 driver.  Based on the experimental s3v
 * DRI driver by Max Lingua <sunmax@libero.it>; chip handling follows the
 * xf86-video-s3virge X driver.
 */

#include <linux/module.h>
#include <linux/vgaarb.h>

#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "s3virge_drv.h"

static int s3v_getparam_ioctl(struct drm_device *dev, void *data,
			      struct drm_file *file_priv)
{
	struct s3v_device *sdev = to_s3v_device(dev);
	struct drm_s3virge_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case S3VIRGE_PARAM_CHIP_ID:
		args->value = sdev->chip;
		break;
	case S3VIRGE_PARAM_VRAM_SIZE:
		args->value = sdev->managed_size;
		break;
	case S3VIRGE_PARAM_APERTURE_SWAP:
		args->value = 0;
		break;
	case S3VIRGE_PARAM_CMD_DMA:
		args->value = sdev->use_dma;
		break;
	case S3VIRGE_PARAM_TRI_AFFINE:
		args->value = 1;
		break;
	case S3VIRGE_PARAM_VRAM_AVAIL:
		mutex_lock(&sdev->submit_lock);
		args->value = sdev->managed_size -
			(sdev->reserve_bo ? sdev->reserve_bo->tbo.base.size : 0) -
			(sdev->scratch_bo ? sdev->scratch_bo->tbo.base.size : 0);
		mutex_unlock(&sdev->submit_lock);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc s3v_ioctls[] = {
	DRM_IOCTL_DEF_DRV(S3VIRGE_GETPARAM, s3v_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(S3VIRGE_GEM_CREATE, s3v_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(S3VIRGE_GEM_MMAP, s3v_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(S3VIRGE_GEM_WAIT, s3v_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(S3VIRGE_SUBMIT, s3v_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(S3VIRGE_FB_RESERVE, s3v_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(S3VIRGE_ENGINE, s3v_engine_ioctl, DRM_MASTER),
};

static void s3v_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct s3v_device *sdev = to_s3v_device(dev);

	s3v_engine_release(sdev, file_priv);
	s3v_reserve_file_close(sdev, file_priv);
}

DEFINE_DRM_GEM_FOPS(s3v_driver_fops);

static const struct drm_driver s3v_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.postclose = s3v_postclose,
	.ioctls = s3v_ioctls,
	.num_ioctls = ARRAY_SIZE(s3v_ioctls),
	.fops = &s3v_driver_fops,
	.gem_prime_import = drm_ttm_vram_prime_import,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

static void s3v_ttm_release(struct drm_device *dev, void *data)
{
	s3v_ttm_fini(data);
}

/* Enable the new MMIO window through the legacy VGA ports, like the X
 * driver does; without legacy I/O the display driver must have done so.
 */
static void s3v_enable_mmio(struct pci_dev *pdev)
{
#ifdef CONFIG_HAS_IOPORT_MAP
	void __iomem *vga;
	u16 crtc;
	u8 misc;

	vga = ioport_map(0x3c0, 0x20);
	if (!vga)
		return;

	vga_get_uninterruptible(pdev, VGA_RSRC_LEGACY_IO);
	misc = ioread8(vga + 0x0c);
	crtc = (misc & 0x01) ? 0x14 : 0x34;
	iowrite8(0x38, vga + crtc);
	iowrite8(0x48, vga + crtc + 1);
	iowrite8(0x39, vga + crtc);
	iowrite8(0xa5, vga + crtc + 1);
	iowrite8(0x53, vga + crtc);
	iowrite8(ioread8(vga + crtc + 1) | 0x08, vga + crtc + 1);
	vga_put(pdev, VGA_RSRC_LEGACY_IO);

	ioport_unmap(vga);
#endif
}

/* Installed video memory from CR36, decoded per chip like the X driver */
static resource_size_t s3v_probe_vram(struct s3v_device *sdev)
{
	u8 cr36 = s3v_crtc_read(sdev, 0x36);
	u8 cr37 = s3v_crtc_read(sdev, 0x37);
	resource_size_t size = 0;

	switch (sdev->chip) {
	case S3_VIRGE_VX:
		size = (((cr36 & 0x60) >> 5) + 1) * SZ_2M;
		/* minus the off-screen memory */
		switch ((cr37 & 0x60) >> 5) {
		case 1:
			size -= SZ_4M;
			break;
		case 2:
			size -= SZ_2M;
			break;
		}
		break;
	case S3_TRIO3D_2X:
		switch ((cr36 & 0xe0) >> 5) {
		case 0:		/* 8 MiB, 4 MiB usable for display */
		case 1:
		case 2:
			size = SZ_4M;
			break;
		case 6:
			size = SZ_2M;
			break;
		}
		break;
	case S3_TRIO3D:
		switch ((cr36 & 0xe0) >> 5) {
		case 0:
		case 2:
			size = SZ_4M;
			break;
		case 4:
			size = SZ_2M;
			break;
		}
		break;
	case S3_VIRGE_GX2:
	case S3_VIRGE_MX:
	case S3_VIRGE_MXPLUS:
	case S3_VIRGE_MXP:
		switch ((cr36 & 0xc0) >> 6) {
		case 1:
			size = SZ_4M;
			break;
		case 3:
			size = SZ_2M;
			break;
		}
		break;
	default:
		switch ((cr36 & 0xe0) >> 5) {
		case 0:
			size = SZ_4M;
			break;
		case 4:
			size = SZ_2M;
			break;
		case 6:
			size = SZ_1M;
			break;
		}
		break;
	}

	if (!size)
		drm_err(&sdev->drm, "unknown memory configuration CR36 0x%02x\n",
			cr36);
	return size;
}

static int s3v_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct s3v_device *sdev;
	struct drm_device *dev;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	if (pci_resource_len(pdev, 0) < S3V_MMIO_OFFSET + S3V_MMIO_SIZE)
		return -ENODEV;

	sdev = devm_drm_dev_alloc(&pdev->dev, &s3v_driver, struct s3v_device,
				  drm);
	if (IS_ERR(sdev))
		return PTR_ERR(sdev);
	dev = &sdev->drm;
	pci_set_drvdata(pdev, dev);

	sdev->chip = pdev->device;
	mutex_init(&sdev->submit_lock);
	init_waitqueue_head(&sdev->engine_queue);

	pci_set_master(pdev);
	s3v_enable_mmio(pdev);

	/* BAR 0: linear frame buffer, the new MMIO window at 16 MiB */
	if (!devm_request_mem_region(&pdev->dev, pci_resource_start(pdev, 0) +
				     S3V_MMIO_OFFSET, S3V_MMIO_SIZE,
				     "s3virge-mmio"))
		return -EBUSY;
	sdev->mmio = devm_ioremap(&pdev->dev, pci_resource_start(pdev, 0) +
				  S3V_MMIO_OFFSET, S3V_MMIO_SIZE);
	if (!sdev->mmio)
		return -ENOMEM;
	sdev->fb_base = pci_resource_start(pdev, 0);

	sdev->crtc_port = (S3V_READ8(S3V_VGA_MISC_R) & 0x01) ?
			  S3V_VGA_CRTC_COLOR : S3V_VGA_CRTC_MONO;

	sdev->vram_size = s3v_probe_vram(sdev);
	if (!sdev->vram_size)
		return -ENODEV;

	/* The X driver keeps its hardware cursor in the last KiB */
	sdev->managed_size = min_t(resource_size_t, S3V_ENGINE_ADDR_LIMIT,
				   sdev->vram_size - PAGE_SIZE);

	s3v_fence_init(sdev);

	ret = s3v_dma_init(sdev);
	if (ret)
		goto err_fence;

	ret = s3v_ttm_init(sdev);
	if (ret)
		goto err_fence;

	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, s3v_ttm_release, sdev);
	if (ret)
		goto err_fence;

	ret = s3v_reserve_console(sdev);
	if (ret)
		goto err_fence;

	ret = s3v_scratch_init(sdev);
	if (ret)
		goto err_reserve;

	s3v_debugfs_init(sdev);

	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_reserve;

	drm_info(dev, "chip 0x%04x, %llu KiB, %llu KiB managed, %s\n",
		 sdev->chip, (u64)sdev->vram_size >> 10,
		 (u64)sdev->managed_size >> 10,
		 sdev->use_dma ? "command DMA" : "register writes");
	return 0;

err_reserve:
	if (sdev->scratch_bo)
		s3v_bo_put(sdev->scratch_bo);
	sdev->scratch_bo = NULL;
	s3v_bo_put(sdev->reserve_bo);
	sdev->reserve_bo = NULL;
err_fence:
	s3v_fence_fini(sdev);
	return ret;
}

static void s3v_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct s3v_device *sdev = to_s3v_device(dev);

	drm_dev_unplug(dev);
	s3v_dma_fini(sdev);
	if (sdev->reserve_bo) {
		s3v_bo_put(sdev->reserve_bo);
		sdev->reserve_bo = NULL;
	}
	if (sdev->scratch_bo) {
		s3v_bo_put(sdev->scratch_bo);
		sdev->scratch_bo = NULL;
	}
	s3v_fence_fini(sdev);
}

static const struct pci_device_id s3v_pciidlist[] = {
	{ PCI_VDEVICE(S3, S3_VIRGE) },
	{ PCI_VDEVICE(S3, S3_VIRGE_VX) },
	{ PCI_VDEVICE(S3, S3_VIRGE_DXGX) },
	{ PCI_VDEVICE(S3, S3_VIRGE_GX2) },
	{ PCI_VDEVICE(S3, S3_VIRGE_MX) },
	{ PCI_VDEVICE(S3, S3_VIRGE_MXPLUS) },
	{ PCI_VDEVICE(S3, S3_VIRGE_MXP) },
	{ PCI_VDEVICE(S3, S3_TRIO3D) },
	{ PCI_VDEVICE(S3, S3_TRIO3D_2X) },
	{ }
};
MODULE_DEVICE_TABLE(pci, s3v_pciidlist);

static struct pci_driver s3v_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = s3v_pciidlist,
	.probe = s3v_pci_probe,
	.remove = s3v_pci_remove,
};

module_pci_driver(s3v_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("Dual MIT/GPL");
