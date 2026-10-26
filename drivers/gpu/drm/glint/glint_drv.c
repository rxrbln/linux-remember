// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * 3Dlabs GLINT DRM driver: render-only GEM/TTM driver for the Gamma
 * geometry processor with one or two GLINT MX rasterizers, the boards the
 * DRI1 gamma driver supported, and for the TI TVP4020 / 3Dlabs Permedia 2.
 * Display is left to the X driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/module.h>

#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "glint_drv.h"

#define PCI_DEVICE_ID_3DLABS_MX		0x0006
#define PCI_DEVICE_ID_3DLABS_PERMEDIA2	0x0007
#define PCI_DEVICE_ID_3DLABS_GAMMA	0x0008
#define PCI_DEVICE_ID_3DLABS_PERMEDIA2V	0x0009
#define PCI_DEVICE_ID_3DLABS_PERMEDIA3	0x000a
#define PCI_DEVICE_ID_TI_TVP4020	0x3d07

static unsigned int glint_lbsize;
module_param_named(lbsize, glint_lbsize, uint, 0444);
MODULE_PARM_DESC(lbsize, "Local buffer MiB per rasterizer (0 = from the memory configuration)");

/* Decode the interleaved aperture setup of the X driver */
bool glint_fb_layout(struct glint_device *gdev, struct glint_fb_layout *l)
{
	u32 reg, prod, pitch;

	l->stride = 0;
	l->pitch = 0;
	if (gdev->num_rast < 2)
		return true;

	reg = GLINT_READ(GAMMA_GMULTGLINTAPERTURE);
	if (!reg)
		return false;

	prod = (reg & GAMMA_MULTIAP_PRODUCT_MASK) >> GAMMA_MULTIAP_PRODUCT_SHIFT;
	if (reg & GAMMA_MULTIAP_16X)
		prod = (prod & ~0x2) | 0x10;
	pitch = (prod << ((reg & GAMMA_MULTIAP_POSTMUL_MASK) >>
			  GAMMA_MULTIAP_POSTMUL_SHIFT)) << 3;

	l->stride = 1024 << (reg & GAMMA_MULTIAP_XSPAN_MASK);
	l->pitch = pitch;
	return pitch && pitch <= l->stride;
}

static int glint_getparam_ioctl(struct drm_device *dev, void *data,
				struct drm_file *file_priv)
{
	struct glint_device *gdev = to_glint_device(dev);
	struct drm_glint_getparam *args = data;
	struct glint_fb_layout l;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case GLINT_PARAM_CHIP:
		args->value = gdev->family == GLINT_FAMILY_GAMMA ? GLINT_CHIP_GAMMA_MX :
			      gdev->family == GLINT_FAMILY_PERMEDIA3 ? GLINT_CHIP_PERMEDIA3 :
			      GLINT_CHIP_PERMEDIA2;
		break;
	case GLINT_PARAM_RASTERIZERS:
		args->value = gdev->num_rast;
		break;
	case GLINT_PARAM_FB_SIZE:
		args->value = gdev->fb_size;
		break;
	case GLINT_PARAM_LB_SIZE:
		args->value = gdev->lb_size;
		break;
	case GLINT_PARAM_FB_STRIDE:
		args->value = glint_fb_layout(gdev, &l) ? l.stride : 0;
		break;
	case GLINT_PARAM_FB_PITCH:
		args->value = glint_fb_layout(gdev, &l) ? l.pitch : 0;
		break;
	case GLINT_PARAM_MAX_CMD:
		args->value = GLINT_MAX_CMD;
		break;
	case GLINT_PARAM_AGP:
		args->value = gdev->agp_mem != NULL;
		break;
	case GLINT_PARAM_VRAM_SIZE:
		args->value = gdev->fb_size;
		break;
	case GLINT_PARAM_DEVICE_ID:
		args->value = gdev->device_id;
		break;
	case GLINT_PARAM_PM2_SUBPATCH:
		args->value = gdev->family == GLINT_FAMILY_PERMEDIA2 ||
			      gdev->family == GLINT_FAMILY_PERMEDIA2V;
		break;
	case GLINT_PARAM_FLIP:
		args->value = gdev->flip_wq != NULL;
		break;
	case GLINT_PARAM_FB_AVAIL:
		mutex_lock(&gdev->submit_lock);
		args->value = gdev->fb_size -
			(gdev->reserve_bo ? gdev->reserve_bo->tbo.base.size : 0);
		mutex_unlock(&gdev->submit_lock);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc glint_ioctls[] = {
	DRM_IOCTL_DEF_DRV(GLINT_GETPARAM, glint_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(GLINT_GEM_CREATE, glint_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(GLINT_GEM_MMAP, glint_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(GLINT_GEM_WAIT, glint_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(GLINT_SUBMIT, glint_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(GLINT_FB_RESERVE, glint_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(GLINT_ENGINE, glint_engine_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(GLINT_FLIP, glint_flip_ioctl, DRM_MASTER),
};

static void glint_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct glint_device *gdev = to_glint_device(dev);

	glint_engine_release(gdev, file_priv);
	glint_reserve_file_close(gdev, file_priv);
}

DEFINE_DRM_GEM_FOPS(glint_driver_fops);

static const struct drm_driver glint_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.postclose = glint_postclose,
	.ioctls = glint_ioctls,
	.num_ioctls = ARRAY_SIZE(glint_ioctls),
	.fops = &glint_driver_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

static void glint_ttm_release(struct drm_device *dev, void *data)
{
	glint_ttm_fini(data);
	glint_agp_fini(data);
}

/* The MX rasterizers are further functions of the Gamma's slot */
static void glint_find_rasterizers(struct glint_device *gdev,
				   struct pci_dev *pdev)
{
	unsigned int fn;

	for (fn = 0; fn < 8 && gdev->num_rast < GLINT_MAX_RASTERIZERS; fn++) {
		struct pci_dev *mx;

		if (fn == PCI_FUNC(pdev->devfn))
			continue;
		mx = pci_get_slot(pdev->bus, PCI_DEVFN(PCI_SLOT(pdev->devfn), fn));
		if (!mx)
			continue;
		if (mx->vendor == PCI_VENDOR_ID_3DLABS &&
		    mx->device == PCI_DEVICE_ID_3DLABS_MX)
			gdev->mx[gdev->num_rast++] = mx;
		else
			pci_dev_put(mx);
	}
}

static void glint_put_rasterizers(struct glint_device *gdev)
{
	unsigned int i;

	if (gdev->fb_pdev)
		pci_disable_device(gdev->fb_pdev);
	gdev->fb_pdev = NULL;
	for (i = 0; i < gdev->num_rast; i++)
		pci_dev_put(gdev->mx[i]);
	gdev->num_rast = 0;
}

/* Bytes of LB memory of one rasterizer from its EDO bank configuration */
static u64 glint_probe_lb(struct glint_device *gdev, unsigned int n)
{
	u32 ctl = GLINT_READ(GLINT_MX_OFFSET(n) + GLINT_LBMEMORYCTL);
	u32 edo = GLINT_READ(GLINT_MX_OFFSET(n) + GLINT_LBMEMORYEDO);
	u32 bank = (edo & GLINT_LBEDO_BANKSIZE_MASK) >> GLINT_LBEDO_BANKSIZE_SHIFT;

	if (!(edo & GLINT_LBEDO_ENABLED) || !bank)
		return 0;
	return ((u64)SZ_256K << (bank - 1)) * ((ctl & GLINT_LBNUMBANKS2) ? 2 : 1);
}

static int glint_probe_memory(struct glint_device *gdev, struct pci_dev *pdev)
{
	struct drm_device *dev = &gdev->drm;
	resource_size_t bar_len, per_mx, ap_size;
	unsigned int i;
	u32 multiap;
	u64 lb;
	int ret;

	/* The FB aperture of the Gamma, else the one of the first MX */
	gdev->fb_base = pci_resource_start(pdev, 2);
	bar_len = pci_resource_len(pdev, 2);
	if (!gdev->fb_base || !bar_len) {
		ret = pci_enable_device_mem(gdev->mx[0]);
		if (ret)
			return ret;
		gdev->fb_pdev = gdev->mx[0];
		gdev->fb_base = pci_resource_start(gdev->mx[0], 2);
		bar_len = pci_resource_len(gdev->mx[0], 2);
	}
	if (!gdev->fb_base || !bar_len) {
		drm_err(dev, "no frame buffer aperture\n");
		return -ENODEV;
	}

	per_mx = (resource_size_t)SZ_1M <<
		 ((GLINT_READ(GLINT_FBMEMORYCTL) >> 29) & 0x7);
	gdev->fb_size = min(per_mx, bar_len);

	if (gdev->num_rast == 2) {
		multiap = (GLINT_READ(GAMMA_GCHIPCONFIG) & GAMMA_CHIP_MULTIAP_MASK) >>
			  GAMMA_CHIP_MULTIAP_SHIFT;
		if (!multiap || gdev->fb_pdev) {
			drm_err(dev, "two rasterizers without interleaved aperture\n");
			return -ENODEV;
		}
		ap_size = (resource_size_t)SZ_8M << multiap;
		gdev->fb_size = min3(2 * per_mx, ap_size, bar_len);
	}

	if (glint_lbsize) {
		gdev->lb_size = (u64)glint_lbsize * SZ_1M;
	} else {
		gdev->lb_size = glint_probe_lb(gdev, 0);
		for (i = 1; i < gdev->num_rast; i++) {
			lb = glint_probe_lb(gdev, i);
			gdev->lb_size = min(gdev->lb_size, lb);
		}
	}
	gdev->lb_size = round_down(gdev->lb_size, PAGE_SIZE);
	gdev->reserve_size = round_down(gdev->fb_size / 2, PAGE_SIZE);
	return 0;
}

static int glint_gamma_probe(struct glint_device *gdev, struct pci_dev *pdev)
{
	struct drm_device *dev = &gdev->drm;
	int ret;

	glint_find_rasterizers(gdev, pdev);
	if (!gdev->num_rast) {
		drm_err(dev, "no GLINT MX rasterizer found\n");
		return -ENODEV;
	}
	gdev->num_sync = gdev->num_rast;

	gdev->mmio = pcim_iomap_region(pdev, 0, "glint-mmio");
	if (IS_ERR(gdev->mmio)) {
		ret = PTR_ERR(gdev->mmio);
		goto err_rast;
	}
	if (pci_resource_len(pdev, 0) < GLINT_MX_OFFSET(gdev->num_rast)) {
		drm_err(dev, "register aperture too small\n");
		ret = -ENODEV;
		goto err_rast;
	}

	/* Map the second MX register file, as the X driver does */
	if (gdev->num_rast == 2)
		GLINT_WRITE(GAMMA_GCSRAPERTURE,
			    GLINT_READ(GAMMA_GCSRAPERTURE) | GAMMA_CSR_SECONDARY_MAP);

	ret = glint_probe_memory(gdev, pdev);
	if (ret)
		goto err_rast;
	return 0;

err_rast:
	glint_put_rasterizers(gdev);
	return ret;
}

const struct glint_chip_ops glint_gamma_ops = {
	.name = "Gamma",
	.probe = glint_gamma_probe,
	.remove = glint_put_rasterizers,
	.dma_init = glint_gamma_dma_init,
	.dma_hw_init = glint_gamma_dma_hw_init,
	.dma_start = glint_gamma_dma_start,
	.emit_trailer = glint_gamma_emit_trailer,
	.irq_init = glint_gamma_irq_init,
	.irq_fini = glint_gamma_irq_fini,
	.read_output = glint_gamma_read_output,
	.drain_output = glint_gamma_drain_output,
	.reset_hw = glint_gamma_reset_hw,
	.emit_reset = glint_gamma_emit_reset,
	.submit_parse = glint_gamma_submit_parse,
	.poll_min_ns = 20 * NSEC_PER_USEC,
	.poll_max_ns = 20 * NSEC_PER_USEC,
};

static int glint_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct glint_device *gdev;
	struct drm_device *dev;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	gdev = devm_drm_dev_alloc(&pdev->dev, &glint_driver,
				  struct glint_device, drm);
	if (IS_ERR(gdev))
		return PTR_ERR(gdev);
	dev = &gdev->drm;
	pci_set_drvdata(pdev, dev);

	gdev->family = ent->driver_data;
	switch (gdev->family) {
	case GLINT_FAMILY_GAMMA:
		gdev->ops = &glint_gamma_ops;
		break;
	case GLINT_FAMILY_PERMEDIA3:
		gdev->ops = &glint_pm3_ops;
		break;
	default:
		gdev->ops = &glint_pm2_ops;
	}
	gdev->device_id = (pdev->vendor << 16) | pdev->device;

	mutex_init(&gdev->submit_lock);
	init_waitqueue_head(&gdev->engine_queue);

	pci_set_master(pdev);

	ret = gdev->ops->probe(gdev, pdev);
	if (ret)
		return ret;

	glint_fence_init(gdev);
	ret = gdev->ops->irq_init(gdev);
	if (ret)
		goto err_remove;

	ret = gdev->ops->dma_init(gdev);
	if (ret)
		goto err_agp;

	ret = glint_ttm_init(gdev);
	if (ret)
		goto err_agp;

	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, glint_ttm_release, gdev);
	if (ret)
		goto err_irq;

	ret = glint_reserve_default(gdev);
	if (ret)
		goto err_irq;

	if (gdev->lb_size) {
		ret = glint_bo_create(gdev, PAGE_SIZE, GLINT_GEM_DOMAIN_LB,
				      &gdev->lb_dummy);
		if (ret)
			goto err_reserve;
	}

	if (gdev->ops->late_init)
		gdev->ops->late_init(gdev);

	/* Without the queue flips are refused, the Permedia 3 has no frame blank wait */
	if (gdev->family == GLINT_FAMILY_PERMEDIA2 ||
	    gdev->family == GLINT_FAMILY_PERMEDIA2V)
		gdev->flip_wq = alloc_ordered_workqueue("glint-flip", 0);

	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_dummy;

	if (gdev->family == GLINT_FAMILY_GAMMA)
		drm_info(dev, "Gamma with %u MX, %llu KiB frame buffer, %llu KiB local buffer, %s DMA\n",
			 gdev->num_rast, (u64)gdev->fb_size >> 10,
			 gdev->lb_size >> 10, gdev->agp_mem ? "AGP" : "PCI");
	else
		drm_info(dev, "%s, %llu KiB video memory, %llu KiB reserved for the display, PCI DMA\n",
			 gdev->ops->name, (u64)gdev->fb_size >> 10,
			 gdev->reserve_size >> 10);
	return 0;

err_dummy:
	glint_flip_fini(gdev);
	if (gdev->lb_dummy)
		glint_bo_put(gdev->lb_dummy);
	gdev->lb_dummy = NULL;
err_reserve:
	glint_bo_put(gdev->reserve_bo);
	gdev->reserve_bo = NULL;
	goto err_irq;
err_agp:
	glint_agp_fini(gdev);
err_irq:
	gdev->ops->irq_fini(gdev);
	glint_fence_fini(gdev);
err_remove:
	gdev->ops->remove(gdev);
	return ret;
}

static void glint_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct glint_device *gdev = to_glint_device(dev);

	drm_dev_unplug(dev);
	glint_flip_fini(gdev);
	glint_dma_fini(gdev);
	if (gdev->lb_dummy)
		glint_bo_put(gdev->lb_dummy);
	gdev->lb_dummy = NULL;
	if (gdev->reserve_bo)
		glint_bo_put(gdev->reserve_bo);
	gdev->reserve_bo = NULL;
	gdev->ops->irq_fini(gdev);
	glint_fence_fini(gdev);
	gdev->ops->remove(gdev);
}

static const struct pci_device_id glint_pciidlist[] = {
	{ PCI_VDEVICE(3DLABS, PCI_DEVICE_ID_3DLABS_GAMMA), GLINT_FAMILY_GAMMA },
	{ PCI_VDEVICE(TI, PCI_DEVICE_ID_TI_TVP4020), GLINT_FAMILY_PERMEDIA2 },
	{ PCI_VDEVICE(3DLABS, PCI_DEVICE_ID_3DLABS_PERMEDIA2), GLINT_FAMILY_PERMEDIA2 },
	/* needs hw test: the X driver drives the 2v graphics core as a Permedia 2 */
	{ PCI_VDEVICE(3DLABS, PCI_DEVICE_ID_3DLABS_PERMEDIA2V), GLINT_FAMILY_PERMEDIA2V },
	{ PCI_VDEVICE(3DLABS, PCI_DEVICE_ID_3DLABS_PERMEDIA3), GLINT_FAMILY_PERMEDIA3 },
	{ }
};
MODULE_DEVICE_TABLE(pci, glint_pciidlist);

static struct pci_driver glint_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = glint_pciidlist,
	.probe = glint_pci_probe,
	.remove = glint_pci_remove,
};

module_pci_driver(glint_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("Dual MIT/GPL");
