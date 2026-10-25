// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * VIA UniChrome / UniChrome Pro / Pro II render-only DRM driver.
 *
 * GEM/TTM managed video memory and validated command submission for the
 * 3D engine, used by the Mesa unichrome DRI2 driver.  Display is left to
 * the X driver or another display driver.  Hardware knowledge from the
 * DRI1 via driver and the openchrome X driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/module.h>

#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "via_drv.h"

/* PCI driver data */
#define VIA_CHIP_PRO_GROUP_A	(1 << 0)
#define VIA_CHIP_PAUSE_40C	(1 << 1)	/* CR read address at 0x40c */
#define VIA_CHIP_NO_VQ_STATUS	(1 << 2)
#define VIA_CHIP_VRAM_4M	(1 << 3)	/* frame buffer size in 4 MiB units */

#define VIA_IDLE_TIMEOUT_US	200000

bool via_engine_idle(struct via_device *vdev)
{
	u32 status = VIA_READ(VIA_REG_STATUS);

	if (status & (VIA_CMD_RGTR_BUSY | VIA_2D_ENG_BUSY | VIA_3D_ENG_BUSY))
		return false;
	return !vdev->vq_status || (status & VIA_VR_QUEUE_EMPTY);
}

int via_wait_engine_idle(struct via_device *vdev)
{
	ktime_t timeout = ktime_add_us(ktime_get(), VIA_IDLE_TIMEOUT_US);

	while (!via_engine_idle(vdev)) {
		if (ktime_after(ktime_get(), timeout)) {
			drm_dbg_driver(&vdev->drm, "wait for idle failed, status 0x%08x\n",
				       VIA_READ(VIA_REG_STATUS));
			return -EBUSY;
		}
		udelay(1);
	}
	return 0;
}

static int via_getparam_ioctl(struct drm_device *dev, void *data,
			      struct drm_file *file_priv)
{
	struct via_device *vdev = to_via_device(dev);
	struct drm_via_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case VIA_PARAM_CHIP_ID:
		args->value = vdev->chip_id;
		break;
	case VIA_PARAM_CHIP_REV:
		args->value = vdev->chip_rev;
		break;
	case VIA_PARAM_VRAM_SIZE:
		args->value = vdev->vram_size;
		break;
	case VIA_PARAM_AGP_SIZE:
		args->value = vdev->agp_mem ?
			(u64)vdev->agp_tt_pages << PAGE_SHIFT : 0;
		break;
	case VIA_PARAM_AGP_DMA:
		args->value = via_agp_dma(vdev);
		break;
	case VIA_PARAM_HC_MAX:
		args->value = VIA_HC_MAX_DW * 4;
		break;
	case VIA_PARAM_VRAM_AVAIL:
		mutex_lock(&vdev->submit_lock);
		args->value = vdev->vram_size -
			(vdev->reserve_bo ? vdev->reserve_bo->tbo.base.size : 0) -
			(vdev->fence_bo ? vdev->fence_bo->tbo.base.size : 0);
		mutex_unlock(&vdev->submit_lock);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc via_ioctls[] = {
	DRM_IOCTL_DEF_DRV(VIA_GETPARAM, via_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VIA_GEM_CREATE, via_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VIA_GEM_MMAP, via_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VIA_GEM_WAIT, via_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VIA_SUBMIT, via_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VIA_FB_RESERVE, via_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(VIA_ENGINE, via_engine_ioctl, DRM_MASTER),
};

static void via_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct via_device *vdev = to_via_device(dev);

	via_engine_release(vdev, file_priv);
	via_reserve_file_close(vdev, file_priv);
}

DEFINE_DRM_GEM_FOPS(via_driver_fops);

static const struct drm_driver via_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.postclose = via_postclose,
	.ioctls = via_ioctls,
	.num_ioctls = ARRAY_SIZE(via_ioctls),
	.fops = &via_driver_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

static void via_ttm_release(struct drm_device *dev, void *data)
{
	struct via_device *vdev = data;

	via_ttm_fini(vdev);
	via_agp_fini(vdev);
	via_ring_fini(vdev);
}

/*
 * The BIOS sets the size of the frame buffer carved from system memory in
 * the DRAM controller (function 3) of the north bridge, like viafb reads it.
 */
static const struct {
	u16 device;
	u8 reg;
} via_function3[] = {
	{ 0x3123, 0xe1 },	/* CLE266 */
	{ 0x3205, 0xe1 },	/* KM400 */
	{ 0x3259, 0xa1 },	/* CN400 / PM800 */
	{ 0x3208, 0xa1 },	/* CN700 / P4M800 Pro */
	{ 0x3324, 0xa1 },	/* CX700 */
	{ 0x3204, 0xa1 },	/* K8M800 */
	{ 0x3327, 0xa1 },	/* P4M890 */
};

static resource_size_t via_probe_vram(struct via_device *vdev, bool units_4m)
{
	struct pci_dev *f3;
	unsigned int i;
	u8 val;

	for (i = 0; i < ARRAY_SIZE(via_function3); i++) {
		f3 = pci_get_device(PCI_VENDOR_ID_VIA, via_function3[i].device,
				    NULL);
		if (!f3)
			continue;
		pci_read_config_byte(f3, via_function3[i].reg, &val);
		pci_dev_put(f3);
		val = (val >> 4) & 0x7;
		if (!val)
			return 0;
		return (resource_size_t)(units_4m ? SZ_4M : SZ_1M) << val;
	}
	return 0;
}

/* Revision as read by the X driver, from the bridge above the IGP */
static u8 via_chip_rev(struct pci_dev *pdev)
{
	struct pci_dev *bridge = pdev->bus->self;
	u8 rev = pdev->revision;

	if (bridge)
		pci_read_config_byte(bridge, 0xf6, &rev);
	return rev;
}

/*
 * Disable the virtual command queue, it lives in video memory of the X
 * driver, which may not outlive it (sequence of the X driver)
 */
void via_disable_vq(struct via_device *vdev)
{
	VIA_WRITE(VIA_REG_TRANSET, 0x00fe0000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x00000004);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x40008c0f);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x44000000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x45080c04);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x46800408);
}

/* Reset the 3D engine attributes and arbitration like the X driver */
static void via_engine_init(struct via_device *vdev)
{
	u32 i;

	VIA_WRITE(VIA_REG_TRANSET, 0x00010000);
	for (i = 0; i <= 0x7d; i++)
		VIA_WRITE(VIA_REG_TRANSPACE, i << 24);

	VIA_WRITE(VIA_REG_TRANSET, 0x00020000);
	for (i = 0; i <= 0x94; i++)
		VIA_WRITE(VIA_REG_TRANSPACE, i << 24);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x82400000);

	VIA_WRITE(VIA_REG_TRANSET, 0x01020000);
	for (i = 0; i <= 0x94; i++)
		VIA_WRITE(VIA_REG_TRANSPACE, i << 24);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x82400000);

	VIA_WRITE(VIA_REG_TRANSET, 0xfe020000);
	for (i = 0; i <= 0x03; i++)
		VIA_WRITE(VIA_REG_TRANSPACE, i << 24);

	VIA_WRITE(VIA_REG_TRANSET, 0x00030000);
	for (i = 0; i <= 0xff; i++)
		VIA_WRITE(VIA_REG_TRANSPACE, 0);

	VIA_WRITE(VIA_REG_TRANSET, 0x00100000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x00333004);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x10000002);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x60000000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x61000000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x62000000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x63000000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x64000000);

	VIA_WRITE(VIA_REG_TRANSET, 0x00fe0000);
	if ((vdev->chip_id == 0x3122 || vdev->chip_id == 0x3022) &&
	    vdev->chip_rev >= 3)
		VIA_WRITE(VIA_REG_TRANSPACE, 0x40008c0f);
	else
		VIA_WRITE(VIA_REG_TRANSPACE, 0x4000800f);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x44000000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x45080C04);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x46800408);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x50000000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x51000000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x52000000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x53000000);

	VIA_WRITE(VIA_REG_TRANSET, 0x00fe0000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x08000001);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x0A000183);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x0B00019F);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x0C00018B);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x0D00019B);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x0E000000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x0F000000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x10000000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x11000000);
	VIA_WRITE(VIA_REG_TRANSPACE, 0x20000000);
}

static void via_wc_release(struct drm_device *dev, void *data)
{
	struct via_device *vdev = data;

	arch_phys_wc_del(vdev->wc_cookie);
	arch_io_free_memtype_wc(vdev->fb_base, vdev->vram_size);
}

static int via_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct via_device *vdev;
	struct drm_device *dev;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	vdev = devm_drm_dev_alloc(&pdev->dev, &via_driver, struct via_device,
				  drm);
	if (IS_ERR(vdev))
		return PTR_ERR(vdev);
	dev = &vdev->drm;
	pci_set_drvdata(pdev, dev);

	vdev->chip_id = pdev->device;
	vdev->chip_rev = via_chip_rev(pdev);
	vdev->family = (ent->driver_data & VIA_CHIP_PRO_GROUP_A) ?
		VIA_FAMILY_PRO_GROUP_A : VIA_FAMILY_UNICHROME;
	vdev->pause_reg = (ent->driver_data & VIA_CHIP_PAUSE_40C) ? 0x40c : 0x418;
	vdev->vq_status = !(ent->driver_data & VIA_CHIP_NO_VQ_STATUS);
	mutex_init(&vdev->submit_lock);
	init_waitqueue_head(&vdev->engine_queue);

	pci_set_master(pdev);

	/* BAR 0 is the frame buffer aperture, BAR 1 the registers */
	vdev->mmio = pcim_iomap_region(pdev, 1, "via-mmio");
	if (IS_ERR(vdev->mmio))
		return PTR_ERR(vdev->mmio);

	vdev->fb_base = pci_resource_start(pdev, 0);
	vdev->vram_size = via_probe_vram(vdev, ent->driver_data & VIA_CHIP_VRAM_4M);
	vdev->vram_size = min_t(resource_size_t, vdev->vram_size,
				pci_resource_len(pdev, 0));
	if (vdev->vram_size < SZ_8M) {
		drm_err(dev, "unusable video memory size %pa\n", &vdev->vram_size);
		return -ENODEV;
	}

	/* Without PAT the aperture needs an MTRR for write combining */
	arch_io_reserve_memtype_wc(vdev->fb_base, vdev->vram_size);
	vdev->wc_cookie = arch_phys_wc_add(vdev->fb_base, vdev->vram_size);
	ret = drmm_add_action_or_reset(dev, via_wc_release, vdev);
	if (ret)
		return ret;

	ret = via_fence_init(vdev);
	if (ret)
		return ret;

	ret = via_agp_init(vdev);
	if (ret)
		goto err_fence;

	ret = via_ring_init(vdev);
	if (ret)
		goto err_agp;

	ret = via_ttm_init(vdev);
	if (ret)
		goto err_ring;

	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, via_ttm_release, vdev);
	if (ret)
		goto err_fence;

	ret = via_reserve_console(vdev);
	if (ret)
		goto err_fence;

	ret = via_fence_page_init(vdev);
	if (ret)
		goto err_reserve;

	via_wait_engine_idle(vdev);
	via_disable_vq(vdev);
	via_engine_init(vdev);
	via_stats_init(vdev);

	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_fence_page;

	drm_info(dev, "chip %04x rev %u, %llu KiB video memory, %s commands\n",
		 vdev->chip_id, vdev->chip_rev, (u64)vdev->vram_size >> 10,
		 via_agp_dma(vdev) ? "AGP" : "MMIO");
	return 0;

err_fence_page:
	via_fence_page_fini(vdev);
err_reserve:
	via_bo_put(vdev->reserve_bo);
	vdev->reserve_bo = NULL;
	goto err_fence;
err_ring:
	via_ring_fini(vdev);
err_agp:
	via_agp_fini(vdev);
err_fence:
	via_fence_fini(vdev);
	return ret;
}

static void via_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct via_device *vdev = to_via_device(dev);

	drm_dev_unplug(dev);

	mutex_lock(&vdev->submit_lock);
	if (via_wait_idle_locked(vdev) == 0)
		via_ring_stop(vdev);
	mutex_unlock(&vdev->submit_lock);

	via_fence_page_fini(vdev);
	if (vdev->reserve_bo) {
		via_bo_put(vdev->reserve_bo);
		vdev->reserve_bo = NULL;
	}
	via_fence_fini(vdev);
}

/* Chrome9 graphics (K8M890, P4M900, VX800 and later) has a different engine */
static const struct pci_device_id via_pciidlist[] = {
	{ PCI_VDEVICE(VIA, 0x3022), 0 },				/* CLE266 */
	{ PCI_VDEVICE(VIA, 0x3122), 0 },				/* CLE266 */
	{ PCI_VDEVICE(VIA, 0x7205), 0 },				/* KM400, P4M800 */
	{ PCI_VDEVICE(VIA, 0x3108), 0 },				/* K8M800 */
	{ PCI_VDEVICE(VIA, 0x3118), VIA_CHIP_PRO_GROUP_A | VIA_CHIP_PAUSE_40C }, /* PM800 */
	{ PCI_VDEVICE(VIA, 0x3344), VIA_CHIP_PAUSE_40C },		/* P4M800 Pro, CN700 */
	{ PCI_VDEVICE(VIA, 0x3157), VIA_CHIP_PRO_GROUP_A | VIA_CHIP_VRAM_4M }, /* CX700 */
	{ PCI_VDEVICE(VIA, 0x3343), VIA_CHIP_NO_VQ_STATUS | VIA_CHIP_VRAM_4M }, /* P4M890 */
	{ }
};
MODULE_DEVICE_TABLE(pci, via_pciidlist);

static struct pci_driver via_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = via_pciidlist,
	.probe = via_pci_probe,
	.remove = via_pci_remove,
};

static int __init via_init(void)
{
	via_verify_init();
	return pci_register_driver(&via_pci_driver);
}

static void __exit via_exit(void)
{
	pci_unregister_driver(&via_pci_driver);
}

module_init(via_init);
module_exit(via_exit);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL and additional rights");
