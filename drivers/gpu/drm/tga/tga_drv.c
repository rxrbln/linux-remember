// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * DEC TGA (21030) / TGA2 (21130) render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Render-only GEM/TTM driver for the span / line engine of the DEC TGA
 * (ZLXp-E) and TGA2 (PowerStorm 3D30 / 4D20), used by the Mesa tga DRI2
 * driver next to the UMS xf86-video-tga X driver, which owns mode setting
 * and 2D.  Structured like the trident driver; the engine programming
 * follows the vendor NT driver (docs/tga/).
 */

#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/pci.h>

#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "tga_drv.h"

static int tga_getparam_ioctl(struct drm_device *dev, void *data,
			      struct drm_file *file_priv)
{
	struct tga_device *tdev = to_tga(dev);
	struct drm_tga_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case TGA_PARAM_CHIP_ID:
		args->value = tdev->chip;
		break;
	case TGA_PARAM_REVISION:
		args->value = tdev->revision;
		break;
	case TGA_PARAM_BOARD:
		args->value = tdev->board;
		break;
	case TGA_PARAM_VRAM_SIZE:
		args->value = tdev->vram_size;
		break;
	case TGA_PARAM_VRAM_AVAIL:
		mutex_lock(&tdev->submit_lock);
		args->value = tdev->vram_size -
			(tdev->reserve_bo ? tdev->reserve_bo->tbo.base.size : 0);
		mutex_unlock(&tdev->submit_lock);
		break;
	case TGA_PARAM_DISPLAY_CPP:
		args->value = tdev->display_cpp;
		break;
	case TGA_PARAM_TRAP:
		args->value = tga_has_trap(tdev);
		break;
	case TGA_PARAM_DMA:
		args->value = tdev->fb != NULL;
		break;
	case TGA_PARAM_FLIP:
		args->value = READ_ONCE(tdev->flip_irq);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc tga_ioctls[] = {
	DRM_IOCTL_DEF_DRV(TGA_GETPARAM, tga_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TGA_GEM_CREATE, tga_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TGA_GEM_MMAP, tga_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TGA_GEM_WAIT, tga_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TGA_SUBMIT, tga_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TGA_FB_RESERVE, tga_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(TGA_ENGINE, tga_engine_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(TGA_DMA, tga_dma_ioctl, DRM_MASTER),
};

static void tga_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct tga_device *tdev = to_tga(dev);

	tga_engine_release(tdev, file_priv);
	tga_reserve_file_close(tdev, file_priv);
}

DEFINE_DRM_GEM_FOPS(tga_driver_fops);

static const struct drm_driver tga_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.postclose = tga_postclose,
	.ioctls = tga_ioctls,
	.num_ioctls = ARRAY_SIZE(tga_ioctls),
	.fops = &tga_driver_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

static void tga_ttm_release(struct drm_device *dev, void *data)
{
	tga_ttm_fini(data);
}

/*
 * Board type and video memory.  TGA: board type in bits 15:12 of the first
 * ROM word, 2 / 8 / 16 MiB (tgafb, the vendor miniport 0x12d90).  TGA2:
 * REVISION bits 22:21 select 16 / 8 / 4 / 2 MiB, DEEP bit 0 the 32 bpp
 * board (tga2.sys 0x109c0, 0x10b10).  Video memory starts at the card
 * offset equal to its size (tga2.sys 0x10a0c, tgafb's offsets less the
 * display start).
 */
static int tga_probe_board(struct tga_device *tdev, struct pci_dev *pdev)
{
	static const u32 tga2_mib[4] = { 16, 8, 4, 2 };
	void __iomem *rom;
	u32 val;

	if (tdev->chip == TGA_DEV_TGA) {
		rom = pci_iomap_range(pdev, 0, TGA_ROM_OFFSET, 4);
		if (!rom)
			return -ENOMEM;
		val = (ioread32(rom) >> 12) & 0xf;
		pci_iounmap(pdev, rom);

		switch (val) {
		case TGA_BOARD_8PLANE:
			tdev->vram_size = SZ_2M;
			break;
		case TGA_BOARD_24PLANE:
			tdev->vram_size = SZ_8M;
			break;
		case TGA_BOARD_24PLUSZ:
			tdev->vram_size = SZ_16M;
			break;
		default:
			drm_err(&tdev->drm, "unknown TGA board type %u\n", val);
			return -ENODEV;
		}
		tdev->board = val;
	} else {
		/* no SRM console (PCs): the core is unconfigured and video memory
		 * holds nothing until the miniport's HwInitialize (0x10e80) */
		if (!tga_read(tdev, TGA_DEEP)) {
			tga_write(tdev, TGA_DEEP, TGA2_DEEP_INIT);
			tga_write(tdev, TGA_PLANEMASK, 0xffffffff);
			tga_write(tdev, TGA_MODE, TGA_MODE_SIMPLE);
			wmb();
			drm_info(&tdev->drm, "TGA2 core initialised (DEEP 0x%x)\n",
				 TGA2_DEEP_INIT);
		}
		val = tga_read(tdev, TGA_REVISION);
		tdev->vram_size = (resource_size_t)tga2_mib[(val >> 21) & 3] * SZ_1M;
		if (!(tga_read(tdev, TGA_DEEP) & 1))
			tdev->board = TGA_BOARD_8PLANE;
		else if (tdev->vram_size >= SZ_16M)
			tdev->board = TGA_BOARD_24PLUSZ;
		else
			tdev->board = TGA_BOARD_24PLANE;
	}

	tdev->display_cpp = tdev->board == TGA_BOARD_8PLANE ? 1 : 4;
	tdev->display_bpp_bits = tdev->display_cpp == 4 ? TGA_MODE_BPP24 : 0;
	tdev->vram_base = pci_resource_start(pdev, 0) + tdev->vram_size;

	if (2 * tdev->vram_size > pci_resource_len(pdev, 0)) {
		drm_err(&tdev->drm, "BAR0 of %llu bytes too small\n",
			(u64)pci_resource_len(pdev, 0));
		return -ENODEV;
	}
	return 0;
}

static int tga_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct tga_device *tdev;
	struct drm_device *dev;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	tdev = devm_drm_dev_alloc(&pdev->dev, &tga_driver, struct tga_device, drm);
	if (IS_ERR(tdev))
		return PTR_ERR(tdev);
	dev = &tdev->drm;
	pci_set_drvdata(pdev, dev);

	tdev->chip = pdev->device;
	tdev->revision = pdev->revision;
	mutex_init(&tdev->submit_lock);
	mutex_init(&tdev->vram_lock);
	INIT_LIST_HEAD(&tdev->vram_bos);
	init_rwsem(&tdev->dma_sem);
	init_waitqueue_head(&tdev->engine_queue);
	tga_fence_init(tdev);

	tdev->regs = pcim_iomap_range(pdev, 0, TGA_REGS_OFFSET, TGA_REGS_SIZE);
	if (IS_ERR(tdev->regs))
		return PTR_ERR(tdev->regs);

	ret = tga_probe_board(tdev, pdev);
	if (ret)
		return ret;

	if (tdev->chip == TGA_DEV_TGA2) {
		tdev->fb = pcim_iomap_range(pdev, 0, tdev->vram_size,
					    tdev->vram_size);
		if (IS_ERR(tdev->fb))
			return PTR_ERR(tdev->fb);

		/* DMA: the bus address register holds 32 bits */
		ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
		if (ret)
			return ret;
		pci_set_master(pdev);
	}

	ret = tga_flip_init(tdev, pdev);
	if (ret)
		return ret;

	ret = tga_ttm_init(tdev);
	if (ret)
		return ret;

	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, tga_ttm_release, tdev);
	if (ret)
		return ret;

	ret = tga_reserve_console(tdev);
	if (ret)
		return ret;

	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_reserve;

	drm_info(dev, "%s rev 0x%02x, board type %u, %llu KiB video memory, %llu KiB for the console\n",
		 tdev->chip == TGA_DEV_TGA ? "TGA" : "TGA2", tdev->revision,
		 tdev->board, (u64)tdev->vram_size >> 10,
		 (u64)tdev->reserve_bo->tbo.base.size >> 10);
	return 0;

err_reserve:
	tga_bo_put(tdev->reserve_bo);
	tdev->reserve_bo = NULL;
	return ret;
}

static void tga_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct tga_device *tdev = to_tga(dev);

	drm_dev_unplug(dev);
	tga_fence_fini(tdev);
	mutex_lock(&tdev->submit_lock);
	if (tdev->reserve_bo) {
		tga_bo_put(tdev->reserve_bo);
		tdev->reserve_bo = NULL;
	}
	mutex_unlock(&tdev->submit_lock);
}

static const struct pci_device_id tga_pciidlist[] = {
	{ PCI_DEVICE(TGA_PCI_VENDOR, TGA_DEV_TGA) },
	{ PCI_DEVICE(TGA_PCI_VENDOR, TGA_DEV_TGA2) },
	{ }
};
MODULE_DEVICE_TABLE(pci, tga_pciidlist);

static struct pci_driver tga_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = tga_pciidlist,
	.probe = tga_pci_probe,
	.remove = tga_pci_remove,
};

module_pci_driver(tga_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("Dual MIT/GPL");
