// SPDX-License-Identifier: GPL-2.0
/*
 * Render-only DRM driver for the PowerVR Series 1 PCI rasterisers PCX1
 * (MIDAS4) and PCX2 (MIDAS5, PCX2_002 / PCX2_003).  The chip has no
 * display: it bus-masters finished tiles into a render target in another
 * card's frame buffer or in system memory.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/seq_file.h>

#include <drm/drm_debugfs.h>
#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>
#include <drm/drm_prime.h>

#include "pcx_drv.h"

static bool irq = true;
module_param(irq, bool, 0444);
MODULE_PARM_DESC(irq, "Complete renders by the end of render interrupt, else by polling INTSTATUS (default on)");

unsigned int pcx_poll_us = 500;
module_param_named(poll_us, pcx_poll_us, uint, 0644);
MODULE_PARM_DESC(poll_us, "INTSTATUS poll interval in microseconds (default 500)");

unsigned int pcx_irq_grace_ms = 50;
module_param_named(irq_grace_ms, pcx_irq_grace_ms, uint, 0644);
MODULE_PARM_DESC(irq_grace_ms, "Polling fallback after this many ms without the interrupt (default 50)");

unsigned int pcx_timeout_ms = 2000;
module_param_named(timeout_ms, pcx_timeout_ms, uint, 0644);
MODULE_PARM_DESC(timeout_ms, "Render timeout before the engine reset (default 2000)");

unsigned int pcx_reset_reads = 1000;
module_param_named(reset_reads, pcx_reset_reads, uint, 0644);
MODULE_PARM_DESC(reset_reads, "Register reads after the SOFTRESET pulse (default 1000, the verified PoC value)");

static int pcx2_rev = PCX_REV_PCX2_002;
module_param(pcx2_rev, int, 0444);
MODULE_PARM_DESC(pcx2_rev, "PCX2 stepping, 2: PCX2_002 (default), 3: PCX2_003 (how the vendor tells them apart is not known)");

/* ================================================================
 * Chips
 */

static const struct pcx_chip pcx_chips[] = {
	{
		.pci_id = PCX_PCI_PCX1, .chip = PCX_CHIP_PCX1, .rev = PCX_REV_PCX1,
		.name = "PCX1", .words_per_plane = 3, .min_planes = 35,
		.max_planes = 3730, .ooc_bytes = (3730 - 1024) * 16, .arbmode = 0x1,
		.pcx2_regs = false, .tlb_regions = false, .features = 0,
		.tested = false,
	}, {
		.pci_id = PCX_PCI_PCX2, .chip = PCX_CHIP_PCX2, .rev = PCX_REV_PCX2_002,
		.name = "PCX2_002", .words_per_plane = 4, .min_planes = 3,
		.max_planes = 11000, .ooc_bytes = (11000 - 1024) * 16, .arbmode = 0xd,
		.pcx2_regs = true, .tlb_regions = true,
		.features = PCX_FEAT_IEEE | PCX_FEAT_FILTER_REG | PCX_FEAT_FASTFOG |
			    PCX_FEAT_C_ERRATUM | PCX_FEAT_TLB_REGIONS,
		.tested = false,
	}, {
		.pci_id = PCX_PCI_PCX2, .chip = PCX_CHIP_PCX2, .rev = PCX_REV_PCX2_003,
		.name = "PCX2_003", .words_per_plane = 4, .min_planes = 3,
		.max_planes = 11000, .ooc_bytes = (11000 - 1024) * 16, .arbmode = 0xd,
		.pcx2_regs = true, .tlb_regions = true,
		.features = PCX_FEAT_IEEE | PCX_FEAT_FILTER_REG | PCX_FEAT_FASTFOG |
			    PCX_FEAT_SURF_BILINEAR | PCX_FEAT_BLEND_FACTORS |
			    PCX_FEAT_TEX_1555_444 | PCX_FEAT_TLB_REGIONS,
		.tested = false,
	},
};

static const struct pcx_chip *pcx_chip_lookup(u16 pci_id)
{
	u32 rev = pci_id == PCX_PCI_PCX2 ? pcx2_rev : PCX_REV_PCX1;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pcx_chips); i++)
		if (pcx_chips[i].pci_id == pci_id && pcx_chips[i].rev == rev)
			return &pcx_chips[i];
	return NULL;
}

/* ================================================================
 * ioctls
 */

static int pcx_getparam_ioctl(struct drm_device *dev, void *data, struct drm_file *file_priv)
{
	struct pcx_device *ldev = to_pcx_device(dev);
	const struct pcx_chip *chip = ldev->chip;
	struct drm_pcx_getparam *args = data;

	if (args->pad)
		return -EINVAL;
	switch (args->param) {
	case PCX_PARAM_CHIP:
		args->value = chip->chip;
		break;
	case PCX_PARAM_REVISION:
		args->value = chip->rev;
		break;
	case PCX_PARAM_PCI_ID:
		args->value = chip->pci_id;
		break;
	case PCX_PARAM_PCI_REV:
		args->value = ldev->pci_rev;
		break;
	case PCX_PARAM_HW_ID:
		args->value = ldev->hw_id;
		break;
	case PCX_PARAM_HW_REVISION:
		args->value = ldev->hw_rev;
		break;
	case PCX_PARAM_TESTED:
		args->value = chip->tested;
		break;
	case PCX_PARAM_FEATURES:
		args->value = chip->features;
		break;
	case PCX_PARAM_LMEM_SIZE:
		args->value = ldev->lmem_size;
		break;
	case PCX_PARAM_LMEM_AVAIL:
		args->value = pcx_lmem_avail(ldev);
		break;
	case PCX_PARAM_LMEM_BANK:
		args->value = PCX_LMEM_BANK;
		break;
	case PCX_PARAM_WORDS_PER_PLANE:
		args->value = chip->words_per_plane;
		break;
	case PCX_PARAM_MIN_PLANES:
		args->value = chip->min_planes;
		break;
	case PCX_PARAM_MAX_PLANES:
		args->value = chip->max_planes;
		break;
	case PCX_PARAM_MAX_PARAM:
		args->value = PCX_TLB_SPACE;
		break;
	case PCX_PARAM_MAX_WIDTH:
	case PCX_PARAM_MAX_HEIGHT:
		args->value = PCX_MAX_DIM;
		break;
	case PCX_PARAM_WHITE_TEXEL:
		args->value = pcx_white_texel();
		break;
	case PCX_PARAM_FOG_RAMP:
		args->value = pcx_fog_ramp();
		break;
	case PCX_PARAM_IRQ:
		args->value = ldev->irq;
		break;
	case PCX_PARAM_BANKS:
		args->value = PCX_RECOMMENDED_BANKS;
		break;
	case PCX_PARAM_TSP_LIMIT:
		args->value = PCX_TSP_LIMIT;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc pcx_ioctls[] = {
	DRM_IOCTL_DEF_DRV(PCX_GETPARAM, pcx_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PCX_GEM_CREATE, pcx_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PCX_GEM_MMAP, pcx_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PCX_GEM_WAIT, pcx_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PCX_SUBMIT, pcx_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PCX_WAIT, pcx_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PCX_GEM_INFO, pcx_gem_info_ioctl, DRM_RENDER_ALLOW),
};

DEFINE_DRM_GEM_FOPS(pcx_driver_fops);

static const struct drm_driver pcx_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.ioctls = pcx_ioctls,
	.num_ioctls = ARRAY_SIZE(pcx_ioctls),
	.fops = &pcx_driver_fops,
	.gem_prime_import_sg_table = pcx_gem_prime_import_sg_table,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

/* ================================================================
 * debugfs
 */

static int pcx_debugfs_status(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct pcx_device *ldev = to_pcx_device(entry->dev);
	struct drm_printer p = drm_seq_file_printer(m);

	drm_printf(&p, "%s, PCI rev 0x%02x, ID 0x%08x REVISION 0x%08x, %s\n",
		   ldev->chip->name, ldev->pci_rev, ldev->hw_id, ldev->hw_rev,
		   ldev->irq ? "interrupt" : "polled");
	drm_printf(&p, "local memory %u KiB, %llu KiB free\n", ldev->lmem_size >> 10,
		   pcx_lmem_avail(ldev) >> 10);
	pcx_exec_debugfs(ldev, &p);
	return 0;
}

static int pcx_debugfs_lmem(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct pcx_device *ldev = to_pcx_device(entry->dev);
	struct drm_printer p = drm_seq_file_printer(m);

	ttm_resource_manager_debug(ttm_manager_type(&ldev->bdev, TTM_PL_VRAM), &p);
	return 0;
}

/* ================================================================
 * Probe
 */

static void pcx_lmem_release_action(struct drm_device *dev, void *arg)
{
	pcx_lmem_fini(arg);
}

static int pcx_map_bars(struct pcx_device *ldev, struct pci_dev *pdev)
{
	struct drm_device *dev = &ldev->drm;
	resource_size_t bar0 = pci_resource_start(pdev, 0);
	resource_size_t bar1 = pci_resource_start(pdev, 1);

	if (!(pci_resource_flags(pdev, 0) & IORESOURCE_MEM) ||
	    !(pci_resource_flags(pdev, 1) & IORESOURCE_MEM) ||
	    pci_resource_len(pdev, 0) < PCX_REGS_SIZE ||
	    pci_resource_len(pdev, 1) < PCX_LMEM_SIZE) {
		drm_err(dev, "BARs %pR %pR do not hold registers and 4 MB local memory\n",
			&pdev->resource[0], &pdev->resource[1]);
		return -ENODEV;
	}
	if (!devm_request_mem_region(&pdev->dev, bar0, PCX_REGS_SIZE, "pcx-regs") ||
	    !devm_request_mem_region(&pdev->dev, bar1, PCX_LMEM_SIZE, "pcx-lmem"))
		return -EBUSY;
	ldev->regs = devm_ioremap(&pdev->dev, bar0, PCX_REGS_SIZE);
	ldev->lmem = devm_ioremap_wc(&pdev->dev, bar1, PCX_LMEM_SIZE);
	if (!ldev->regs || !ldev->lmem)
		return -ENOMEM;
	ldev->lmem_base = bar1;
	ldev->lmem_size = PCX_LMEM_SIZE;
	if (devm_arch_io_reserve_memtype_wc(&pdev->dev, bar1, PCX_LMEM_SIZE) ||
	    devm_arch_phys_wc_add(&pdev->dev, bar1, PCX_LMEM_SIZE) < 0)
		drm_info(dev, "no write combining for local memory\n");
	return 0;
}

static int pcx_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	const struct pcx_chip *chip;
	struct pcx_device *ldev;
	struct drm_device *dev;
	u8 latency;
	int ret;

	chip = pcx_chip_lookup(pdev->device);
	if (!chip) {
		dev_err(&pdev->dev, "pcx2_rev=%d is not 2 or 3\n", pcx2_rev);
		return -EINVAL;
	}

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;
	ldev = devm_drm_dev_alloc(&pdev->dev, &pcx_driver, struct pcx_device, drm);
	if (IS_ERR(ldev))
		return PTR_ERR(ldev);
	dev = &ldev->drm;
	pci_set_drvdata(pdev, dev);
	ldev->chip = chip;
	ldev->pci_rev = pdev->revision;

	ret = pcx_map_bars(ldev, pdev);
	if (ret)
		return ret;
	/* 32 bit bus master: parameter buffers, targets, SOFADDR */
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	pci_set_master(pdev);
	/* The vendor's latency timer when the BIOS left 0 (brdsetup.c) */
	pci_read_config_byte(pdev, PCI_LATENCY_TIMER, &latency);
	if (!latency)
		pci_write_config_byte(pdev, PCI_LATENCY_TIMER, 0x40);

	ldev->hw_id = PCX_READ(ldev, PCX_ID);
	ldev->hw_rev = PCX_READ(ldev, PCX_REVISION);
	if (ldev->hw_id == 0xffffffff) {
		drm_err(dev, "registers not decoded\n");
		return -ENODEV;
	}

	ret = pcx_exec_init(ldev);
	if (ret)
		return ret;
	/* Before any local memory access (TMEM_SETUP rule) */
	pcx_exec_hw_init(ldev);

	ret = pcx_lmem_init(ldev);
	if (ret)
		goto err_exec;
	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, pcx_lmem_release_action, ldev);
	if (ret)
		goto err_exec;
	ret = pcx_lmem_reserve(ldev);
	if (ret)
		goto err_exec;

	if (irq && pdev->irq) {
		ret = devm_request_irq(&pdev->dev, pdev->irq, pcx_irq_handler, IRQF_SHARED,
				       DRIVER_NAME, ldev);
		if (ret)
			drm_warn(dev, "interrupt %d not available (%d), polling\n", pdev->irq, ret);
		ldev->irq = !ret;
	}

	drm_debugfs_add_file(dev, "pcx_status", pcx_debugfs_status, NULL);
	drm_debugfs_add_file(dev, "pcx_lmem", pcx_debugfs_lmem, NULL);
	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_lmem;

	drm_info(dev, "PowerVR %s (%04x rev 0x%02x, ID 0x%08x REVISION 0x%08x)%s, %u KiB local memory at %pa, %s\n",
		 chip->name, chip->pci_id, ldev->pci_rev, ldev->hw_id, ldev->hw_rev,
		 chip->tested ? "" : ", untested", ldev->lmem_size >> 10, &ldev->lmem_base,
		 ldev->irq ? "end of render interrupt" : "polled");
	return 0;

err_lmem:
	pcx_lmem_release(ldev);
err_exec:
	pcx_exec_fini(ldev);
	return ret;
}

static void pcx_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct pcx_device *ldev = to_pcx_device(dev);

	drm_dev_unplug(dev);
	pcx_exec_fini(ldev);
	PCX_WRITE(ldev, PCX_INTMASK, 0);
	pcx_lmem_release(ldev);
}

static const struct pci_device_id pcx_pciidlist[] = {
	{ PCI_DEVICE(PCX_PCI_VENDOR, PCX_PCI_PCX1) },
	{ PCI_DEVICE(PCX_PCI_VENDOR, PCX_PCI_PCX2) },
	{ }
};
MODULE_DEVICE_TABLE(pci, pcx_pciidlist);

static struct pci_driver pcx_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = pcx_pciidlist,
	.probe = pcx_pci_probe,
	.remove = pcx_pci_remove,
};

module_pci_driver(pcx_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
