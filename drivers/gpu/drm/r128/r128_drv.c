/* r128_drv.c -- ATI Rage 128 driver -*- linux-c -*-
 * Created: Mon Dec 13 09:47:27 1999 by faith@precisioninsight.com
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

#include "r128_drv.h"

static int r128_getparam_ioctl(struct drm_device *dev, void *data,
			       struct drm_file *file_priv)
{
	struct r128_device *rdev = to_r128_device(dev);
	struct drm_r128_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case R128_PARAM_CHIP_ID:
		args->value = rdev->chip_id;
		break;
	case R128_PARAM_FAMILY:
		args->value = rdev->family;
		break;
	case R128_PARAM_VRAM_SIZE:
		args->value = rdev->vram_size;
		break;
	case R128_PARAM_VERTEX_MAX:
		args->value = R128_VTX_CHUNK_SIZE;
		break;
	case R128_PARAM_GART_SIZE:
		args->value = r128_gart_texture_size(rdev);
		break;
	case R128_PARAM_APERTURE_SWAP:
		args->value = r128_aperture_swap(rdev);
		break;
	case R128_PARAM_IS_AGP:
		args->value = rdev->agp;
		break;
	case R128_PARAM_FOG_TABLE:
		args->value = 1;
		break;
	case R128_PARAM_VRAM_AVAIL:
		mutex_lock(&rdev->submit_lock);
		args->value = rdev->vram_size -
			(rdev->reserve_bo ? rdev->reserve_bo->tbo.base.size : 0) -
			atomic64_read(&rdev->scanout_size);
		mutex_unlock(&rdev->submit_lock);
		break;
	case R128_PARAM_INDEXED:
		args->value = 1;
		break;
	case R128_PARAM_VERTEX_BO:
		args->value = r128_vertex_bo_size(rdev);
		break;
	case R128_PARAM_PAGE_FLIP:
	case R128_PARAM_DEPTH_TILE:
		args->value = 1;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc r128_ioctls[] = {
	DRM_IOCTL_DEF_DRV(R128_GETPARAM, r128_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(R128_GEM_CREATE, r128_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(R128_GEM_MMAP, r128_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(R128_GEM_WAIT, r128_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(R128_SUBMIT, r128_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(R128_FB_RESERVE, r128_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(R128_ENGINE, r128_engine_ioctl, DRM_MASTER),
};

static void r128_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct r128_device *rdev = to_r128_device(dev);

	r128_engine_release(rdev, file_priv);
	/* Before the reservation, which may be the shown buffer, goes away */
	r128_flip_file_close(rdev, file_priv);
	r128_reserve_file_close(rdev, file_priv);
}

DEFINE_DRM_GEM_FOPS(r128_driver_fops);

static const struct drm_driver r128_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.postclose = r128_postclose,
	.ioctls = r128_ioctls,
	.num_ioctls = ARRAY_SIZE(r128_ioctls),
	.fops = &r128_driver_fops,
	.gem_prime_import = drm_ttm_vram_prime_import,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

/* Buffer objects may outlive the device until the last file closes */
static void r128_ttm_release(struct drm_device *dev, void *data)
{
	struct r128_device *rdev = data;

	r128_ttm_fini(rdev);
	r128_gart_fini(rdev);
}

static const char *r128_family_name(u32 family)
{
	switch (family) {
	case R128_FAMILY_R128_PRO:
		return "Rage 128 Pro";
	case R128_FAMILY_R128_MOBILITY:
		return "Rage 128 Mobility";
	default:
		return "Rage 128";
	}
}

static int r128_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct r128_device *rdev;
	struct drm_device *dev;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	rdev = devm_drm_dev_alloc(&pdev->dev, &r128_driver, struct r128_device,
				  drm);
	if (IS_ERR(rdev))
		return PTR_ERR(rdev);
	dev = &rdev->drm;
	pci_set_drvdata(pdev, dev);

	rdev->chip_id = pdev->device;
	rdev->family = ent->driver_data;
	rdev->agp_card = pci_find_capability(pdev, PCI_CAP_ID_AGP);
	mutex_init(&rdev->submit_lock);
	mutex_init(&rdev->gart_lock);
	init_waitqueue_head(&rdev->engine_queue);

	pci_set_master(pdev);

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* BAR 0 is the frame buffer aperture, BAR 2 the registers */
	rdev->mmio = pcim_iomap_region(pdev, 2, "r128-mmio");
	if (IS_ERR(rdev->mmio))
		return PTR_ERR(rdev->mmio);

	rdev->fb_base = pci_resource_start(pdev, 0);

	/* The engine addresses video memory below the AGP space flag */
	rdev->vram_size = R128_READ(R128_CONFIG_MEMSIZE);
	rdev->vram_size = min3(rdev->vram_size, pci_resource_len(pdev, 0),
			       (resource_size_t)R128_AGP_OFFSET);
	rdev->vram_size &= PAGE_MASK;
	if (rdev->vram_size < SZ_2M) {
		drm_err(dev, "unusable video memory size %pa\n",
			&rdev->vram_size);
		return -ENODEV;
	}

	ret = r128_fence_init(rdev);
	if (ret)
		return ret;

	ret = r128_gart_init(rdev);
	if (ret)
		goto err_fence;

	ret = r128_ttm_init(rdev);
	if (ret)
		goto err_gart;

	ret = drmm_add_action_or_reset(dev, r128_ttm_release, rdev);
	if (ret)
		goto err_fence;

	ret = r128_cce_init(rdev);
	if (ret)
		goto err_fence;

	ret = r128_reserve_console(rdev);
	if (ret)
		goto err_cce;

	r128_stats_init(rdev);

	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_reserve;

	drm_info(dev, "%s (0x%04x), %llu KiB video memory, %s %u MiB\n",
		 r128_family_name(rdev->family), rdev->chip_id,
		 (u64)rdev->vram_size >> 10, rdev->agp ? "AGP" : "PCI GART",
		 rdev->gart_size >> 20);
	return 0;

err_reserve:
	r128_bo_put(rdev->reserve_bo);
	rdev->reserve_bo = NULL;
err_cce:
	r128_cce_fini(rdev);
	goto err_fence;
err_gart:
	r128_gart_fini(rdev);
err_fence:
	r128_fence_fini(rdev);
	return ret;
}

/* Stop bus mastering into the GART pages across reboot and kexec */
static void r128_pci_shutdown(struct pci_dev *pdev)
{
	struct r128_device *rdev = to_r128_device(pci_get_drvdata(pdev));

	mutex_lock(&rdev->submit_lock);
	if (rdev->cce_running)
		r128_cce_stop(rdev);
	mutex_unlock(&rdev->submit_lock);
}

static void r128_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct r128_device *rdev = to_r128_device(dev);

	drm_dev_unplug(dev);
	r128_cce_fini(rdev);
	r128_flip_fini(rdev);
	if (rdev->reserve_bo) {
		r128_bo_put(rdev->reserve_bo);
		rdev->reserve_bo = NULL;
	}
	r128_fence_fini(rdev);
}

#define R128_ID(id, family)	{ PCI_VDEVICE(ATI, id), R128_FAMILY_##family }

static const struct pci_device_id r128_pciidlist[] = {
	R128_ID(0x4c45, R128_MOBILITY),	/* LE, M3 */
	R128_ID(0x4c46, R128_MOBILITY),	/* LF, M3 */
	R128_ID(0x4d46, R128_MOBILITY),	/* MF, M4 */
	R128_ID(0x4d4c, R128_MOBILITY),	/* ML, M4 */
	R128_ID(0x5041, R128_PRO),	/* PA */
	R128_ID(0x5042, R128_PRO),	/* PB */
	R128_ID(0x5043, R128_PRO),	/* PC */
	R128_ID(0x5044, R128_PRO),	/* PD */
	R128_ID(0x5045, R128_PRO),	/* PE */
	R128_ID(0x5046, R128_PRO),	/* PF */
	R128_ID(0x5047, R128_PRO),	/* PG */
	R128_ID(0x5048, R128_PRO),	/* PH */
	R128_ID(0x5049, R128_PRO),	/* PI */
	R128_ID(0x504a, R128_PRO),	/* PJ */
	R128_ID(0x504b, R128_PRO),	/* PK */
	R128_ID(0x504c, R128_PRO),	/* PL */
	R128_ID(0x504d, R128_PRO),	/* PM */
	R128_ID(0x504e, R128_PRO),	/* PN */
	R128_ID(0x504f, R128_PRO),	/* PO */
	R128_ID(0x5050, R128_PRO),	/* PP */
	R128_ID(0x5051, R128_PRO),	/* PQ */
	R128_ID(0x5052, R128_PRO),	/* PR */
	R128_ID(0x5053, R128_PRO),	/* PS */
	R128_ID(0x5054, R128_PRO),	/* PT */
	R128_ID(0x5055, R128_PRO),	/* PU */
	R128_ID(0x5056, R128_PRO),	/* PV */
	R128_ID(0x5057, R128_PRO),	/* PW */
	R128_ID(0x5058, R128_PRO),	/* PX */
	R128_ID(0x5245, R128),		/* RE */
	R128_ID(0x5246, R128),		/* RF */
	R128_ID(0x5247, R128),		/* RG */
	R128_ID(0x524b, R128),		/* RK */
	R128_ID(0x524c, R128),		/* RL */
	R128_ID(0x5345, R128),		/* SE, 4X */
	R128_ID(0x5346, R128),		/* SF, 4X */
	R128_ID(0x5347, R128),		/* SG, 4X */
	R128_ID(0x5348, R128),		/* SH, 4X */
	R128_ID(0x534b, R128),		/* SK, 4X */
	R128_ID(0x534c, R128),		/* SL, 4X */
	R128_ID(0x534d, R128),		/* SM, 4X */
	R128_ID(0x534e, R128),		/* SN, 4X */
	R128_ID(0x5446, R128_PRO),	/* TF, Pro Ultra */
	R128_ID(0x544c, R128_PRO),	/* TL, Pro Ultra */
	R128_ID(0x5452, R128_PRO),	/* TR, Pro Ultra */
	R128_ID(0x5453, R128_PRO),	/* TS, Pro Ultra */
	R128_ID(0x5454, R128_PRO),	/* TT, Pro Ultra */
	R128_ID(0x5455, R128_PRO),	/* TU, Pro Ultra */
	{ }
};
MODULE_DEVICE_TABLE(pci, r128_pciidlist);

static struct pci_driver r128_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = r128_pciidlist,
	.probe = r128_pci_probe,
	.remove = r128_pci_remove,
	.shutdown = r128_pci_shutdown,
};

module_pci_driver(r128_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL and additional rights");
