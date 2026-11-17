/* mga_drv.c -- Matrox 1064SG/2164W/G200/G400 driver -*- linux-c -*-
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
 *    Gareth Hughes <gareth@valinux.com>
 */

#include <linux/module.h>

#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "mga_drv.h"

#define MGA_PCI_OPTION		0x40
#	define MGA_OPTION_SGRAM		(1 << 14)

static unsigned int mga_vram_kb;
module_param_named(vram_kb, mga_vram_kb, uint, 0444);
MODULE_PARM_DESC(vram_kb, "Video memory size in KiB, 0 probes it (default)");

static bool mga_storm_fastblt_param = true;
module_param_named(storm_fastblt, mga_storm_fastblt_param, bool, 0444);
MODULE_PARM_DESC(storm_fastblt, "WRAM fast bitblt for copies on the 2164W (default on)");

static int mga_getparam_ioctl(struct drm_device *dev, void *data,
			      struct drm_file *file_priv)
{
	struct mga_device *mdev = to_mga_device(dev);
	struct drm_mga_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case MGA_PARAM_CARD_TYPE:
		args->value = mdev->chipset;
		break;
	case MGA_PARAM_VRAM_SIZE:
		args->value = mdev->vram_size;
		break;
	case MGA_PARAM_VERTEX_MAX:
		args->value = mga_is_storm(mdev) ? 0 : MGA_VTX_CHUNK_SIZE;
		break;
	case MGA_PARAM_SGRAM:
		args->value = mdev->sgram;
		break;
	case MGA_PARAM_AGP_SIZE:
		args->value = mdev->agp_mem && !mga_aperture_swap(mdev) ?
			(u64)mdev->agp_tt_pages << PAGE_SHIFT : 0;
		break;
	case MGA_PARAM_APERTURE_SWAP:
		args->value = mga_aperture_swap(mdev);
		break;
	case MGA_PARAM_VRAM_AVAIL:
		mutex_lock(&mdev->submit_lock);
		args->value = mdev->vram_size -
			(mdev->reserve_bo ? mdev->reserve_bo->tbo.base.size : 0);
		mutex_unlock(&mdev->submit_lock);
		break;
	case MGA_PARAM_VERTEX_BO:
		args->value = mga_vtx_supported(mdev);
		break;
	case MGA_PARAM_VERTEX_INDEXED:
		args->value = mga_vtx_indexed_stride(mdev);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc mga_ioctls[] = {
	DRM_IOCTL_DEF_DRV(MGA_GETPARAM, mga_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(MGA_GEM_CREATE, mga_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(MGA_GEM_MMAP, mga_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(MGA_GEM_WAIT, mga_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(MGA_SUBMIT, mga_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(MGA_FB_RESERVE, mga_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(MGA_ENGINE, mga_engine_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(MGA_SCANOUT, mga_scanout_ioctl, DRM_MASTER),
};

static void mga_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct mga_device *mdev = to_mga_device(dev);

	mga_engine_release(mdev, file_priv);
	mga_scanout_file_close(mdev, file_priv);
	mga_reserve_file_close(mdev, file_priv);
}

DEFINE_DRM_GEM_FOPS(mga_driver_fops);

static const struct drm_driver mga_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.postclose = mga_postclose,
	.ioctls = mga_ioctls,
	.num_ioctls = ARRAY_SIZE(mga_ioctls),
	.fops = &mga_driver_fops,
	.gem_prime_import = drm_ttm_vram_prime_import,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

static void mga_ttm_release(struct drm_device *dev, void *data)
{
	mga_ttm_fini(data);
	mga_agp_fini(data);
}

/* Size the video memory by aliasing, like the X driver does */
static resource_size_t mga_probe_vram(struct mga_device *mdev,
				      void __iomem *mem, resource_size_t size)
{
	resource_size_t offset, ram = 0;
	u8 crtcext3;

	/* The linear aperture needs MGA mode */
	MGA_WRITE8(MGA_CRTCEXT_INDEX, 3);
	crtcext3 = MGA_READ8(MGA_CRTCEXT_DATA);
	MGA_WRITE8(MGA_CRTCEXT_DATA, crtcext3 | MGA_CRTCEXT3_MGAMODE);

	/* Write a unique marker every 64 KiB across the aperture, then read
	 * them back after a single cache flush.  On the 2164W the read cache
	 * makes a readback right after each write unreliable, which ended an
	 * earlier per-write walk at 8 MiB on a 4+8 MiB (12 MiB) board.  Absent
	 * memory reads 0xffffffff, so the result is the contiguous RAM from 0.
	 */
	for (offset = 0; offset < size; offset += SZ_64K)
		iowrite32((u32)offset ^ 0xa5a5a5a5u, mem + offset);
	mga_flush_host_read_cache(mdev);
	for (offset = 0; offset < size; offset += SZ_64K) {
		if (ioread32(mem + offset) != ((u32)offset ^ 0xa5a5a5a5u))
			break;
		ram = offset + SZ_64K;
	}

	MGA_WRITE8(MGA_CRTCEXT_INDEX, 3);
	MGA_WRITE8(MGA_CRTCEXT_DATA, crtcext3);

	return ram;
}

static const char *mga_chip_name(struct mga_device *mdev)
{
	switch (mdev->chipset) {
	case MGA_CARD_TYPE_1064SG:
		return "1064SG";
	case MGA_CARD_TYPE_2164W:
		return "2164W";
	case MGA_CARD_TYPE_G200:
		return "G200";
	default:
		return "G400";
	}
}

static int mga_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct mga_device *mdev;
	struct drm_device *dev;
	resource_size_t fb_len;
	void __iomem *fb;
	int mmio_bar = 1, fb_bar = 0;
	u32 option;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	mdev = devm_drm_dev_alloc(&pdev->dev, &mga_driver, struct mga_device,
				  drm);
	if (IS_ERR(mdev))
		return PTR_ERR(mdev);
	dev = &mdev->drm;
	pci_set_drvdata(pdev, dev);

	mdev->chipset = ent->driver_data;
	/* The Win9x HAL pushes 8 MACCESS writes into the FIFO before every
	 * engine idle wait on the PCI 1064SG/2164W, not on the AGP parts
	 */
	mdev->storm_flush = pdev->device == 0x051a || pdev->device == 0x051b;
	mutex_init(&mdev->submit_lock);
	INIT_LIST_HEAD(&mdev->scanout_pins);
	init_waitqueue_head(&mdev->engine_queue);

	pci_set_master(pdev);

	/* BAR 1 contains registers, BAR 0 the frame buffer aperture, swapped on
	 * 1064SG before revision 3 like the X driver does
	 */
	if (mdev->chipset == MGA_CARD_TYPE_1064SG && pdev->revision < 3) {
		mmio_bar = 0;
		fb_bar = 1;
	}
	mdev->mmio = pcim_iomap_region(pdev, mmio_bar, "mga-mmio");
	if (IS_ERR(mdev->mmio))
		return PTR_ERR(mdev->mmio);

	mdev->fb_base = pci_resource_start(pdev, fb_bar);
	fb_len = min_t(resource_size_t, pci_resource_len(pdev, fb_bar), SZ_32M);

	fb = ioremap(mdev->fb_base, fb_len);
	if (!fb)
		return -ENOMEM;
	mdev->vram_size = mga_vram_kb ? min_t(resource_size_t, (resource_size_t)mga_vram_kb << 10,
					      fb_len) :
				      mga_probe_vram(mdev, fb, fb_len);
	iounmap(fb);
	/* The storm drawing engine is only right in MGA mode, which the display
	 * driver sets (CRTCEXT3 mgamode) and reports through MGA_ENGINE
	 */
	if (mga_is_storm(mdev)) {
		MGA_WRITE8(MGA_CRTCEXT_INDEX, 3);
		mdev->storm_vga_mode = !(MGA_READ8(MGA_CRTCEXT_DATA) & MGA_CRTCEXT3_MGAMODE);
	}
	/* The storm family's batch completion marker, outside of TTM */
	if (mga_is_storm(mdev) && mdev->vram_size >= SZ_2M) {
		mdev->vram_size -= PAGE_SIZE;
		mdev->marker_offset = mdev->vram_size;
		mdev->marker = devm_ioremap(&pdev->dev, mdev->fb_base + mdev->marker_offset,
					    PAGE_SIZE);
		if (!mdev->marker)
			return -ENOMEM;
		iowrite32(0, mdev->marker);
	}

	if (mdev->vram_size < SZ_2M) {
		drm_err(dev, "unusable video memory size %pa\n",
			&mdev->vram_size);
		return -ENODEV;
	}

	pci_read_config_dword(pdev, MGA_PCI_OPTION, &option);
	/* OPTION bit 14 is reserved on the 1064SG/2164W */
	mdev->sgram = mdev->chipset != MGA_CARD_TYPE_G550 && !mga_is_storm(mdev) &&
		      (option & MGA_OPTION_SGRAM);

	/* WRAM fast bitblts stay inside one memory chip, 4 MB interleaved
	 * (the X driver interleaves above 2 MB), not with memconfig 10
	 */
	if (mdev->chipset == MGA_CARD_TYPE_2164W && mga_storm_fastblt_param &&
	    ((option >> 12) & 3) != 2)
		mdev->storm_fastblt = mdev->vram_size > SZ_2M ? SZ_4M : SZ_2M;

	ret = mga_irq_init(mdev);
	if (ret)
		return ret;

	ret = mga_agp_init(mdev);
	if (ret)
		goto err_irq;

	/* TTM before DMA: the PCI-DMA WARP microcode lives in a VRAM buffer */
	ret = mga_ttm_init(mdev);
	if (ret)
		goto err_agp;

	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, mga_ttm_release, mdev);
	if (ret)
		goto err_irq;

	ret = mga_dma_init(mdev);
	if (ret)
		goto err_agp;

	ret = mga_reserve_console(mdev);
	if (ret)
		goto err_irq;

	mga_stats_init(mdev);

	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_reserve;

	drm_info(dev, "%s, %llu KiB %s, %s DMA\n", mga_chip_name(mdev),
		 (u64)mdev->vram_size >> 10,
		 mdev->chipset == MGA_CARD_TYPE_2164W ? "WRAM" :
		 mdev->chipset == MGA_CARD_TYPE_1064SG || mdev->sgram ? "SGRAM" : "SDRAM",
		 mdev->agp_mem ? "AGP" : "PCI");
	return 0;

err_reserve:
	mga_bo_put(mdev->reserve_bo);
	mdev->reserve_bo = NULL;
	goto err_irq;
err_agp:
	mga_agp_fini(mdev);
err_irq:
	mga_irq_fini(mdev);
	return ret;
}

static void mga_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct mga_device *mdev = to_mga_device(dev);

	drm_dev_unplug(dev);
	mga_dma_fini(mdev);
	if (mdev->reserve_bo) {
		mga_bo_put(mdev->reserve_bo);
		mdev->reserve_bo = NULL;
	}
	mga_irq_fini(mdev);
}

static const struct pci_device_id mga_pciidlist[] = {
	{ PCI_VDEVICE(MATROX, 0x051a), MGA_CARD_TYPE_1064SG },
	{ PCI_VDEVICE(MATROX, 0x051e), MGA_CARD_TYPE_1064SG },
	{ PCI_VDEVICE(MATROX, 0x051b), MGA_CARD_TYPE_2164W },
	{ PCI_VDEVICE(MATROX, 0x051f), MGA_CARD_TYPE_2164W },
	{ PCI_VDEVICE(MATROX, 0x0520), MGA_CARD_TYPE_G200 },
	{ PCI_VDEVICE(MATROX, 0x0521), MGA_CARD_TYPE_G200 },
	{ PCI_VDEVICE(MATROX, 0x0525), MGA_CARD_TYPE_G400 },
	{ PCI_VDEVICE(MATROX, 0x2527), MGA_CARD_TYPE_G550 },
	{ }
};
MODULE_DEVICE_TABLE(pci, mga_pciidlist);

static struct pci_driver mga_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = mga_pciidlist,
	.probe = mga_pci_probe,
	.remove = mga_pci_remove,
};

module_pci_driver(mga_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL and additional rights");
