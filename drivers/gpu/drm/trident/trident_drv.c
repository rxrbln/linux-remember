// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Trident 3DImage 9750/9850 render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Render-only GEM/TTM driver for the graphics engine of the Trident 3DImage
 * 9750/9850, used by the Mesa trident DRI2 driver next to the UMS
 * xf86-video-trident X driver.  Structured like the s3virge driver; chip
 * handling follows tridentfb, the engine programming the vendor driver (see
 * docs/trident-3d/).
 */

#include <linux/module.h>
#include <linux/pci.h>
#include <linux/vgaarb.h>

#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "trident_drv.h"

static int trident_memsize;
module_param_named(memsize, trident_memsize, int, 0444);
MODULE_PARM_DESC(memsize, "Video memory size in KiB (default: detected)");

static int trident_getparam_ioctl(struct drm_device *dev, void *data,
				  struct drm_file *file_priv)
{
	struct trident_device *tdev = to_trident(dev);
	struct drm_trident_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case TRIDENT_PARAM_CHIP_ID:
		args->value = tdev->chip;
		break;
	case TRIDENT_PARAM_VRAM_SIZE:
		args->value = tdev->managed_size;
		break;
	case TRIDENT_PARAM_VRAM_AVAIL:
		mutex_lock(&tdev->submit_lock);
		args->value = tdev->managed_size -
			(tdev->reserve_bo ? tdev->reserve_bo->tbo.base.size : 0);
		mutex_unlock(&tdev->submit_lock);
		break;
	case TRIDENT_PARAM_DISPLAY_CPP:
		/* the client APIs offer only formats the display can show */
		args->value = READ_ONCE(tdev->display_cpp);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc trident_ioctls[] = {
	DRM_IOCTL_DEF_DRV(TRIDENT_GETPARAM, trident_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TRIDENT_GEM_CREATE, trident_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TRIDENT_GEM_MMAP, trident_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TRIDENT_GEM_WAIT, trident_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TRIDENT_SUBMIT, trident_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TRIDENT_FB_RESERVE, trident_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(TRIDENT_ENGINE, trident_engine_ioctl, DRM_MASTER),
};

static void trident_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct trident_device *tdev = to_trident(dev);

	trident_engine_release(tdev, file_priv);
	trident_reserve_file_close(tdev, file_priv);
}

DEFINE_DRM_GEM_FOPS(trident_driver_fops);

static const struct drm_driver trident_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.postclose = trident_postclose,
	.ioctls = trident_ioctls,
	.num_ioctls = ARRAY_SIZE(trident_ioctls),
	.fops = &trident_driver_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

static void trident_ttm_release(struct drm_device *dev, void *data)
{
	trident_ttm_fini(data);
}

/*
 * Enable the MMIO window through the legacy VGA ports like tridentfb's
 * enable_mmio(): select new mode by reading SR0B, unprotect, set CR39 bit 0.
 * The linear aperture is set as both display drivers' mode setting does
 * (CR21 = 0x20, CR3A |= 0x10): VGA text mode has it off, and CPU accesses
 * to BAR0 then take the machine down.  The X driver restores both at
 * LeaveVT and exit, so every VRAM access re-runs this (trident_check_mmio).
 */
void trident_enable_mmio(struct trident_device *tdev)
{
#ifdef CONFIG_HAS_IOPORT_MAP
	struct pci_dev *pdev = to_pci_dev(tdev->drm.dev);
	void __iomem *vga;

	vga = ioport_map(0x3c0, 0x20);
	if (!vga)
		return;

	vga_get_uninterruptible(pdev, VGA_RSRC_LEGACY_IO);
	iowrite8(TVGA_SR_OLDNEW, vga + 0x04);
	ioread8(vga + 0x05);
	iowrite8(TVGA_SR_NEWMODE1, vga + 0x04);
	iowrite8(0x80, vga + 0x05);
	iowrite8(TVGA_SR_PROTECTION, vga + 0x04);
	iowrite8(0x92, vga + 0x05);
	iowrite8(TVGA_CR_PCIREG, vga + 0x14);
	iowrite8(ioread8(vga + 0x15) | 0x01, vga + 0x15);
	iowrite8(TVGA_CR_LINEAR, vga + 0x14);
	iowrite8(0x20, vga + 0x15);
	iowrite8(TVGA_CR_DRAMCTL, vga + 0x14);
	iowrite8(ioread8(vga + 0x15) | 0x10, vga + 0x15);
	vga_put(pdev, VGA_RSRC_LEGACY_IO);

	ioport_unmap(vga);
#endif
}

/*
 * The display driver switched the register window and the aperture off when
 * the register window reads all ones.  Called before CPU or engine accesses.
 */
int trident_check_mmio(struct trident_device *tdev)
{
	if (TR_READ(TGE_STATUS) != 0xffffffff)
		return 0;
	mutex_lock(&tdev->access_lock);
	if (TR_READ(TGE_STATUS) == 0xffffffff)
		trident_enable_mmio(tdev);
	mutex_unlock(&tdev->access_lock);
	return TR_READ(TGE_STATUS) == 0xffffffff ? -EIO : 0;
}

static u8 trident_crtc_read(struct trident_device *tdev, u8 reg)
{
	writeb(reg, tdev->mmio + TVGA_CRTC_INDEX);
	return readb(tdev->mmio + TVGA_CRTC_INDEX + 1);
}

/* Installed video memory from CR1F (SPR), decoded like tridentfb */
static resource_size_t trident_probe_vram(struct trident_device *tdev)
{
	if (trident_memsize > 0)
		return (resource_size_t)trident_memsize * SZ_1K;

	switch (trident_crtc_read(tdev, TVGA_CR_SPR) & 0x0f) {
	case 0x01:
		return SZ_512K;
	case 0x03:
		return SZ_1M;
	case 0x04:
		return SZ_8M;
	case 0x07:
		return SZ_2M;
	case 0x0f:
		return SZ_4M;
	default:
		return SZ_1M;
	}
}

static int trident_pci_probe(struct pci_dev *pdev,
			     const struct pci_device_id *ent)
{
	struct trident_device *tdev;
	struct drm_device *dev;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	tdev = devm_drm_dev_alloc(&pdev->dev, &trident_driver,
				  struct trident_device, drm);
	if (IS_ERR(tdev))
		return PTR_ERR(tdev);
	dev = &tdev->drm;
	pci_set_drvdata(pdev, dev);

	tdev->chip = pdev->device;
	mutex_init(&tdev->submit_lock);
	mutex_init(&tdev->access_lock);
	init_waitqueue_head(&tdev->engine_queue);
	trident_fence_init(tdev);

	/* Bus mastering only for the optional command list */
	pci_clear_master(pdev);

	tdev->mmio = pcim_iomap(pdev, 1, 0);
	if (!tdev->mmio)
		return -ENOMEM;
	trident_enable_mmio(tdev);

	tdev->fb_base = pci_resource_start(pdev, 0);
	tdev->vram_size = min_t(resource_size_t, trident_probe_vram(tdev),
				pci_resource_len(pdev, 0));
	tdev->managed_size = tdev->vram_size;

	/* Pentium class CPUs have no PAT, write-combine through an MTRR */
	tdev->wc_cookie = arch_phys_wc_add(tdev->fb_base, tdev->vram_size);

	ret = trident_cmd_init(tdev);
	if (ret)
		goto err_wc;

	ret = trident_ttm_init(tdev);
	if (ret)
		goto err_wc;

	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, trident_ttm_release, tdev);
	if (ret)
		goto err_wc;

	ret = trident_reserve_console(tdev);
	if (ret)
		goto err_wc;

	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_reserve;

	drm_info(dev, "chip 0x%04x, %llu KiB video memory, %llu KiB for the console\n",
		 tdev->chip, (u64)tdev->vram_size >> 10,
		 (u64)tdev->reserve_bo->tbo.base.size >> 10);
	return 0;

err_reserve:
	trident_bo_put(tdev->reserve_bo);
	tdev->reserve_bo = NULL;
err_wc:
	arch_phys_wc_del(tdev->wc_cookie);
	return ret;
}

static void trident_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct trident_device *tdev = to_trident(dev);

	drm_dev_unplug(dev);
	trident_fence_fini(tdev);
	mutex_lock(&tdev->submit_lock);
	if (tdev->reserve_bo) {
		trident_bo_put(tdev->reserve_bo);
		tdev->reserve_bo = NULL;
	}
	mutex_unlock(&tdev->submit_lock);
	arch_phys_wc_del(tdev->wc_cookie);
}

static const struct pci_device_id trident_pciidlist[] = {
	{ PCI_DEVICE(TRIDENT_PCI_VENDOR, TRIDENT_DEV_IMAGE975) },
	{ PCI_DEVICE(TRIDENT_PCI_VENDOR, TRIDENT_DEV_IMAGE985) },
	{ }
};
MODULE_DEVICE_TABLE(pci, trident_pciidlist);

static struct pci_driver trident_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = trident_pciidlist,
	.probe = trident_pci_probe,
	.remove = trident_pci_remove,
};

module_pci_driver(trident_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("Dual MIT/GPL");
