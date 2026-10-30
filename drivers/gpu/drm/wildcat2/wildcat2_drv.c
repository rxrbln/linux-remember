// SPDX-License-Identifier: GPL-2.0-only
/*
 * 3Dlabs Wildcat II DRM driver: PCI, bring-up, KMS display
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Supports the Intergraph/3Dlabs "Wildcat Pro" architecture boards of the
 * Wildcat II family: 3d3d:07a1 (Wildcat II 5110/5000), 3d3d:07a2 (the
 * "Bobcat" board of the Sun XVR-500) and the 1091:07a0 Wildcat II PCI Lite.
 * The board is brought up by the driver itself (clocks, memory controller,
 * units) unless firmware such as OBP already did, so it works with and
 * without Open Firmware and on both byte orders.
 */
#include <linux/aperture.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/slab.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fbdev_shmem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>
#include <drm/drm_module.h>
#include <drm/drm_print.h>

#include "wildcat2_drv.h"

static int wc2_init = -1;
module_param_named(init, wc2_init, int, 0444);
MODULE_PARM_DESC(init, "Board bring-up: -1 unless firmware left the display running (default), 0 never, 1 always");

#define PCI_VENDOR_ID_INTERGRAPH	0x1091
#define PCI_SUBDEV_WC2_5110		0x1021
#define PCI_SUBDEV_WC2_PCI_LITE		0x0140

static u32 hw_rd(struct wc2_hw *hw, u32 off)
{
	return wc2_rd(hw->priv, off);
}

static void hw_wr(struct wc2_hw *hw, u32 off, u32 val)
{
	wc2_wr(hw->priv, off, val);
}

static u8 hw_rd8(struct wc2_hw *hw, u32 off)
{
	struct wc2_device *wdev = hw->priv;

	return readb(wdev->regs + off);
}

static void hw_udelay(struct wc2_hw *hw, unsigned int us)
{
	if (us < 20)
		udelay(us);
	else
		usleep_range(us, us + us / 4);
}

static void hw_cfg_wr(struct wc2_hw *hw, int where, u32 val)
{
	struct wc2_device *wdev = hw->priv;

	pci_write_config_dword(wdev->pdev, where, val);
}

static void hw_log(struct wc2_hw *hw, const char *msg, u32 a, u32 b)
{
	struct wc2_device *wdev = hw->priv;

	drm_err(&wdev->drm, "%s (%x %x)\n", msg, a, b);
}

static const struct wc2_hw_ops wc2_hw_ops = {
	.rd = hw_rd,
	.wr = hw_wr,
	.rd8 = hw_rd8,
	.udelay = hw_udelay,
	.cfg_wr = hw_cfg_wr,
	.log = hw_log,
};

/*
 * Miniport 0x11c42: PCI config dword 0x5c bits 7:5 name the first BAR of the
 * board; the frame buffer, register and direct burst BARs follow in order.
 */
static int wc2_find_bars(struct wc2_device *wdev)
{
	struct pci_dev *pdev = wdev->pdev;
	int bars[3], n = 0, i;
	u32 v;

	pci_read_config_dword(pdev, 0x5c, &v);
	for (i = (v >> 5) & 7; i < PCI_STD_NUM_BARS && n < 3; i++)
		if (pci_resource_flags(pdev, i) & IORESOURCE_MEM && pci_resource_len(pdev, i))
			bars[n++] = i;
	if (n < 2) {
		drm_err(&wdev->drm, "no frame buffer and register BAR (config 0x5c %08x)\n", v);
		return -ENODEV;
	}
	wdev->bar_fb = bars[0];
	wdev->bar_regs = bars[1];
	wdev->bar_burst = n > 2 ? bars[2] : -1;
	return 0;
}

static int wc2_hw_setup(struct wc2_device *wdev)
{
	struct pci_dev *pdev = wdev->pdev;
	struct wc2_hw *hw = &wdev->hw;
	int ret;

	ret = wc2_find_bars(wdev);
	if (ret)
		return ret;
	ret = pcim_request_all_regions(pdev, DRIVER_NAME);
	if (ret)
		return ret;
	wdev->regs = devm_ioremap(&pdev->dev, pci_resource_start(pdev, wdev->bar_regs),
				  pci_resource_len(pdev, wdev->bar_regs));
	wdev->vram_size = pci_resource_len(pdev, wdev->bar_fb);
	wdev->vram = devm_ioremap_wc(&pdev->dev, pci_resource_start(pdev, wdev->bar_fb),
				     wdev->vram_size);
	if (!wdev->regs || !wdev->vram)
		return -ENOMEM;
	wdev->vram_bus = pci_bus_address(pdev, wdev->bar_fb);

	hw->ops = &wc2_hw_ops;
	hw->priv = wdev;
	switch (pdev->device) {
	case 0x07a2:
		hw->cls = WC2_CLASS_BOBCAT;
		break;
	case 0x07a1:
		hw->cls = WC2_CLASS_II;
		hw->is_5110 = pdev->subsystem_device == PCI_SUBDEV_WC2_5110;
		break;
	default:
		hw->cls = WC2_CLASS_PRO;
		hw->pci_lite = true;
		break;
	}

	/*
	 * Display registers answer reads with a bus error until the board is
	 * initialized (after a bus reset): init=1 does not look at them.
	 */
	wdev->fw_running = wc2_init != 1 && wc2_hw_running(hw);
	if (wc2_init == 1 || (wc2_init == -1 && !wdev->fw_running)) {
		drm_info(&wdev->drm, "bringing up the board\n");
		if (wc2_hw_init(hw))
			return -EIO;
		wdev->fw_running = false;
	} else if (wc2_cfg_decode(hw)) {
		drm_err(&wdev->drm, "unsupported configuration block (family %u)\n",
			hw->cfg.blk[0x21] >> 3);
		return -ENODEV;
	}
	drm_info(&wdev->drm, "%u unit(s), %u head(s), %u MiB memory, aperture %llu MiB at bus %llx%s\n",
		 hw->cfg.units, hw->cfg.heads, hw->cfg.memsize >> 20,
		 (unsigned long long)wdev->vram_size >> 20, (unsigned long long)wdev->vram_bus,
		 wdev->fw_running ? ", firmware mode kept until the first mode set" : "");
	return 0;
}

DEFINE_DRM_GEM_FOPS(wc2_fops);

static int wc2_open(struct drm_device *drm, struct drm_file *file)
{
	file->driver_priv = kzalloc(sizeof(struct wc2_file), GFP_KERNEL);
	return file->driver_priv ? 0 : -ENOMEM;
}

static void wc2_postclose(struct drm_device *drm, struct drm_file *file)
{
	kfree(file->driver_priv);
}

static const struct drm_driver wc2_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &wc2_fops,
	.open = wc2_open,
	.postclose = wc2_postclose,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = 1,
	.minor = 0,
	.ioctls = wc2_ioctls,
	.num_ioctls = WC2_NUM_IOCTLS,
	DRM_GEM_SHMEM_DRIVER_OPS,
	DRM_FBDEV_SHMEM_DRIVER_OPS,
};

static int wc2_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct wc2_device *wdev;
	int ret;

	ret = aperture_remove_conflicting_pci_devices(pdev, wc2_driver.name);
	if (ret)
		return ret;
	wdev = devm_drm_dev_alloc(&pdev->dev, &wc2_driver, struct wc2_device, drm);
	if (IS_ERR(wdev))
		return PTR_ERR(wdev);
	wdev->pdev = pdev;
	ret = drmm_mutex_init(&wdev->drm, &wdev->hw_lock);
	if (!ret)
		ret = drmm_mutex_init(&wdev->drm, &wdev->tex_lock);
	if (ret)
		return ret;
	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;
	pci_set_master(pdev);
	pci_set_drvdata(pdev, &wdev->drm);

	ret = wc2_hw_setup(wdev);
	if (ret)
		return ret;
	ret = wc2_kms_init(wdev);
	if (ret)
		return ret;
	/* without microcode the display still works */
	wc2_engine_init(wdev);
	if (wdev->ucode && wc2_dma_init(wdev))
		drm_warn(&wdev->drm, "no command DMA buffers, PIO\n");
	wc2_tex_init(wdev);
	ret = drm_dev_register(&wdev->drm, 0);
	if (ret)
		return ret;
	drm_client_setup(&wdev->drm, NULL);
	return 0;
}

static void wc2_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *drm = pci_get_drvdata(pdev);

	drm_dev_unplug(drm);
	drm_atomic_helper_shutdown(drm);
	wc2_dma_fini(to_wc2(drm));
	wc2_tex_fini(to_wc2(drm));
}

static void wc2_pci_shutdown(struct pci_dev *pdev)
{
	drm_atomic_helper_shutdown(pci_get_drvdata(pdev));
}

static const struct pci_device_id wc2_pci_ids[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_3DLABS, 0x07a1) },
	{ PCI_DEVICE(PCI_VENDOR_ID_3DLABS, 0x07a2) },
	{ PCI_DEVICE_SUB(PCI_VENDOR_ID_INTERGRAPH, 0x07a0, PCI_VENDOR_ID_INTERGRAPH,
			 PCI_SUBDEV_WC2_PCI_LITE) },
	{ }
};
MODULE_DEVICE_TABLE(pci, wc2_pci_ids);

static struct pci_driver wc2_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = wc2_pci_ids,
	.probe = wc2_pci_probe,
	.remove = wc2_pci_remove,
	.shutdown = wc2_pci_shutdown,
};

drm_module_pci_driver(wc2_pci_driver);

MODULE_AUTHOR("René Rebe <rene@exactco.de>");
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
