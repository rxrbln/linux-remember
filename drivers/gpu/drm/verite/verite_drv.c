// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Rendition Verite (V1000, V2000/V2100/V2200) render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * GEM/TTM managed local memory and validated command submission to the
 * GL microcode running on the chip's RISC, used by the Mesa verite DRI2
 * driver.  Display, mode setting and 2D stay with the xf86-video-rendition
 * X driver; the RISC and local memory are only used in native mode.
 */

#include <linux/delay.h>
#include <linux/module.h>

#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "verite_drv.h"

static bool verite_native;
module_param_named(native, verite_native, bool, 0444);
MODULE_PARM_DESC(native, "Set up the native mode for rendering without a display driver (video off)");

static int verite_getparam_ioctl(struct drm_device *dev, void *data,
				 struct drm_file *file_priv)
{
	struct verite_device *vdev = to_verite_device(dev);
	struct drm_verite_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case VERITE_PARAM_CHIP_ID:
		args->value = vdev->device_id;
		break;
	case VERITE_PARAM_CHIP_REV:
		args->value = vdev->revision;
		break;
	case VERITE_PARAM_VRAM_SIZE:
		args->value = vdev->vram_size;
		break;
	case VERITE_PARAM_MAX_SUBMIT:
		args->value = VERITE_MAX_SUBMIT_SIZE;
		break;
	case VERITE_PARAM_APERTURE_SWAP:
		args->value = verite_aperture_swap(vdev);
		break;
	case VERITE_PARAM_3D:
		args->value = vdev->has_3d;
		break;
	case VERITE_PARAM_VRAM_AVAIL:
		mutex_lock(&vdev->submit_lock);
		args->value = vdev->vram_size - VERITE_UCODE_RESERVE -
			(vdev->reserve_bo ? vdev->reserve_bo->tbo.base.size : 0);
		mutex_unlock(&vdev->submit_lock);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc verite_ioctls[] = {
	DRM_IOCTL_DEF_DRV(VERITE_GETPARAM, verite_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VERITE_GEM_CREATE, verite_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VERITE_GEM_MMAP, verite_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VERITE_GEM_WAIT, verite_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VERITE_SUBMIT, verite_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VERITE_FB_RESERVE, verite_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(VERITE_ENGINE, verite_engine_ioctl, DRM_MASTER),
};

static void verite_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct verite_device *vdev = to_verite_device(dev);

	verite_engine_release(vdev, file_priv);
	verite_reserve_file_close(vdev, file_priv);
}

DEFINE_DRM_GEM_FOPS(verite_driver_fops);

static const struct drm_driver verite_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.postclose = verite_postclose,
	.ioctls = verite_ioctls,
	.num_ioctls = ARRAY_SIZE(verite_ioctls),
	.fops = &verite_driver_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

static void verite_ttm_release(struct drm_device *dev, void *data)
{
	verite_ttm_fini(data);
}

/*
 * Memory size like the X driver: the first megabyte that aliases address 0
 * or does not keep a written pattern.  The probed words are restored and
 * compared raw, so the MemEndian mode of a running display driver does not
 * matter and is left alone.
 */
static resource_size_t verite_probe_vram(struct verite_device *vdev, resource_size_t max)
{
	const u32 start = 0x12345678, pattern = 0xf5faaf5f;
	resource_size_t off;
	u32 w0, v;

	w0 = ioread32(vdev->vram);
	iowrite32(start, vdev->vram);
	for (off = SZ_1M; off < max; off += SZ_1M) {
		v = ioread32(vdev->vram + off);
		if (v == start)
			break;
		iowrite32(v ^ pattern, vdev->vram + off);
		if (ioread32(vdev->vram + off) != (v ^ pattern) ||
		    ioread32(vdev->vram) != start) {
			iowrite32(v, vdev->vram + off);
			break;
		}
		iowrite32(v, vdev->vram + off);
	}
	iowrite32(w0, vdev->vram);
	return off;
}

/*
 * Render-only native mode as the X driver sets it up, without the CRTC:
 * clocks and DRAM timing first with the RISC held, video off, then the
 * native mode.  The saved state comes back on remove.
 */
static void verite_native_init(struct verite_device *vdev)
{
	u32 memctl;

	vdev->saved_mode = VERITE_RD8(VERITE_MODE);
	vdev->saved_memendian = VERITE_RD8(VERITE_MEMENDIAN) & VERITE_MEMENDIAN_MASK;
	vdev->saved_sclkpll = VERITE_RD32(VERITE_SCLKPLL);
	vdev->saved_memctl = VERITE_RD32(VERITE_MEMCTL);
	vdev->saved_crtcctl = VERITE_RD32(VERITE_CRTCCTL);

	VERITE_WR8(VERITE_DEBUG, VERITE_RD8(VERITE_DEBUG) | VERITE_DEBUG_HOLDRISC);
	VERITE_WR32(VERITE_CRTCCTL, 0);
	VERITE_WR8(VERITE_MODE, VERITE_MODE_VESA);
	VERITE_WR8(VERITE_MEMENDIAN, 3);
	if (vdev->has_3d) {
		VERITE_WR32(VERITE_SCLKPLL, VERITE_SCLKPLL_50MHZ);
		/* the PLL needs 200 us after an M/N change */
		usleep_range(500, 1000);
	}
	/* DRAM timing bits of the X driver's mode setup */
	memctl = (VERITE_RD32(VERITE_MEMCTL) & 0xdfff) | 0x330000;
	VERITE_WR32(VERITE_MEMCTL, memctl);
	if (vdev->has_3d)
		VERITE_WR32(VERITE_MEMCTL, VERITE_RD32(VERITE_MEMCTL) & ~0x1800);
	vdev->native_owned = true;
	drm_info(&vdev->drm, "render-only native mode (memctl 0x%08x -> 0x%08x)\n",
		 vdev->saved_memctl, VERITE_RD32(VERITE_MEMCTL));
}

static void verite_native_restore(struct verite_device *vdev)
{
	if (!vdev->native_owned)
		return;
	VERITE_WR8(VERITE_DEBUG, VERITE_RD8(VERITE_DEBUG) | VERITE_DEBUG_HOLDRISC);
	VERITE_WR32(VERITE_MEMCTL, vdev->saved_memctl);
	VERITE_WR32(VERITE_SCLKPLL, vdev->saved_sclkpll);
	usleep_range(500, 1000);
	VERITE_WR8(VERITE_MEMENDIAN, vdev->saved_memendian);
	VERITE_WR32(VERITE_CRTCCTL, vdev->saved_crtcctl);
	VERITE_WR8(VERITE_MODE, vdev->saved_mode);
	vdev->native_owned = false;
}

static int verite_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct verite_device *vdev;
	struct drm_device *dev;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;
	pci_set_master(pdev);

	vdev = devm_drm_dev_alloc(&pdev->dev, &verite_driver, struct verite_device, drm);
	if (IS_ERR(vdev))
		return PTR_ERR(vdev);
	dev = &vdev->drm;
	pci_set_drvdata(pdev, dev);

	vdev->device_id = pdev->device;
	vdev->revision = pdev->revision;
	vdev->has_3d = pdev->device == VERITE_PCI_V2X00;
	mutex_init(&vdev->submit_lock);
	mutex_init(&vdev->access_lock);
	init_waitqueue_head(&vdev->engine_queue);

	/* BAR0 local memory, BAR2 FIFO windows and registers */
	ret = pcim_request_region(pdev, 2, "verite-mmio");
	if (ret)
		return ret;
	vdev->mmio = devm_ioremap(&pdev->dev, pci_resource_start(pdev, 2) + VERITE_REG_BASE,
				  VERITE_MMIO_SIZE - VERITE_REG_BASE);
	/* the input FIFO window repeats over 32K for in order burst writes
	 * (spec 5.1); pops use an uncached window so reads are never
	 * speculated, the swap of the values does not matter
	 */
	vdev->fifo = devm_ioremap_wc(&pdev->dev, pci_resource_start(pdev, 2) +
				     VERITE_FIFO_NOSWAP, SZ_32K);
	vdev->fifo_out = devm_ioremap(&pdev->dev, pci_resource_start(pdev, 2) +
				      VERITE_FIFO_SWAP_B3B0, SZ_32K);
	if (!vdev->mmio || !vdev->fifo || !vdev->fifo_out)
		return -ENOMEM;

	/* bus master command stream: a page holds the pair list inside its 16K
	 * block, the staging buffer takes the submission words; without them
	 * every write falls back to the CPU FIFO path
	 */
	if (!dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32))) {
		vdev->dma_cmd = dmam_alloc_coherent(&pdev->dev, PAGE_SIZE,
						    &vdev->dma_cmd_bus, GFP_KERNEL);
		for (vdev->dma_buf_size = SZ_256K; vdev->dma_cmd && vdev->dma_buf_size >= SZ_64K;
		     vdev->dma_buf_size /= 2) {
			vdev->dma_buf = dmam_alloc_coherent(&pdev->dev, vdev->dma_buf_size,
							    &vdev->dma_buf_bus, GFP_KERNEL);
			if (vdev->dma_buf)
				break;
		}
	}
	if (!vdev->dma_buf)
		drm_info(dev, "no DMA buffers, CPU FIFO writes only\n");

	vdev->fb_base = pci_resource_start(pdev, 0);
	vdev->vram = devm_ioremap(&pdev->dev, vdev->fb_base, pci_resource_len(pdev, 0));
	if (!vdev->vram)
		return -ENOMEM;
	vdev->vram_size = verite_probe_vram(vdev, pci_resource_len(pdev, 0));
	if (vdev->vram_size < SZ_2M) {
		drm_err(dev, "unusable local memory size %pa\n", &vdev->vram_size);
		return -ENODEV;
	}
	if (verite_native && !verite_hw_ready(vdev))
		verite_native_init(vdev);

	verite_fence_init(vdev);

	ret = verite_ttm_init(vdev);
	if (ret)
		goto err_fence;

	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, verite_ttm_release, vdev);
	if (ret)
		goto err_fence;

	ret = verite_bo_create_pinned(vdev, VERITE_UCODE_RESERVE, 0, &vdev->ucode_bo);
	if (ret)
		goto err_fence;
	ret = verite_reserve_console(vdev);
	if (ret)
		goto err_ucode;

	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_reserve;
	verite_stats_init(vdev);
	verite_debug_init(vdev);

	drm_info(dev, "Verite %s rev %u, %llu KiB local memory%s\n",
		 vdev->has_3d ? "V2x00" : "V1000", vdev->revision,
		 (u64)vdev->vram_size >> 10,
		 verite_hw_ready(vdev) ? "" : ", waiting for the X driver");
	return 0;

err_reserve:
	verite_bo_put(vdev->reserve_bo);
	vdev->reserve_bo = NULL;
err_ucode:
	verite_bo_put(vdev->ucode_bo);
	vdev->ucode_bo = NULL;
err_fence:
	verite_fence_fini(vdev);
	verite_native_restore(vdev);
	return ret;
}

static void verite_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct verite_device *vdev = to_verite_device(dev);

	drm_dev_unplug(dev);
	mutex_lock(&vdev->submit_lock);
	verite_wait_idle_locked(vdev);
	verite_ucode_fini(vdev);
	verite_debug_fini(vdev);
	verite_native_restore(vdev);
	mutex_unlock(&vdev->submit_lock);
	verite_fence_fini(vdev);
	verite_bo_put(vdev->reserve_bo);
	vdev->reserve_bo = NULL;
	verite_bo_put(vdev->ucode_bo);
	vdev->ucode_bo = NULL;
}

/* The V1000 has the RISC and pixel engine but no triangle engine: memory
 * management and clears work, 3D needs its own microcode (v1000gl.uc)
 */
static const struct pci_device_id verite_pciidlist[] = {
	{ PCI_DEVICE(VERITE_PCI_VENDOR, VERITE_PCI_V1000) },
	{ PCI_DEVICE(VERITE_PCI_VENDOR, VERITE_PCI_V2X00) },
	{ }
};
MODULE_DEVICE_TABLE(pci, verite_pciidlist);

static struct pci_driver verite_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = verite_pciidlist,
	.probe = verite_pci_probe,
	.remove = verite_pci_remove,
};

module_pci_driver(verite_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL and additional rights");
MODULE_FIRMWARE(VERITE_FIRMWARE_GL);
