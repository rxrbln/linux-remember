// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP VISUALIZE-FX5/FX10 ("Lego") DRM driver for PA-RISC.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * sticore binds the PCI function (103c:1008, listed there as FX4) and runs
 * the card ROM's init_graph at boot; this module finds the STI ROM with
 * graphics ID 0x35acda30, registers a "visfx" platform device below the
 * PCI device and drives BAR0 directly: lower 16 MB registers, upper 16 MB
 * frame buffer.  fbcon takes the VTs over from sticon at fbdev setup.
 */
#include <linux/module.h>
#include <linux/platform_device.h>

#include <linux/console.h>
#include <linux/vt.h>

#include <video/sticore.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fbdev_shmem.h>
#include <drm/drm_file.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>
#include <drm/visfx_drm.h>

#include "visfx_drv.h"

#define VISFX_MAX_CARDS	4

static int visfx_ioctl_getparam(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct visfx_device *vfx = to_visfx(drm);
	struct drm_visfx_getparam *args = data;

	if (args->pad)
		return -EINVAL;
	switch (args->param) {
	case VISFX_PARAM_STI_ID:
		args->value = vfx->sti->graphics_id[0];
		break;
	case VISFX_PARAM_WIDTH:
		args->value = vfx->width;
		break;
	case VISFX_PARAM_HEIGHT:
		args->value = vfx->height;
		break;
	case VISFX_PARAM_CARD_MEM:
		args->value = vfx->card_mem;
		break;
	case VISFX_PARAM_MAX_SUBMIT_DW:
		args->value = 64 * 1024;
		break;
	case VISFX_PARAM_SCREEN_BMAP:
		args->value = vfx->screen.bmap;
		break;
	case VISFX_PARAM_SCREEN_FMT:
		args->value = vfx->screen.fmt;
		break;
	case VISFX_PARAM_XINIT:
		args->value = !visfx_console_layout(vfx);
		break;
	case VISFX_PARAM_PAGEFLIP:
		args->value = !!vfx->screen_b.bmap;
		break;
	case VISFX_PARAM_STEREO_BUFFERS:
		args->value = visfx_stereo_buffers(vfx);
		break;
	case VISFX_PARAM_STATIC_BMAP(0) ... VISFX_PARAM_STATIC_BMAP(VISFX_NUM_STATIC - 1):
		args->value = vfx->static_surf[args->param - VISFX_PARAM_STATIC_BMAP(0)].bmap;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

/* no render nodes: clients reach the whole card memory through the 2D/3D state */
static const struct drm_ioctl_desc visfx_ioctls[] = {
	DRM_IOCTL_DEF_DRV(VISFX_GETPARAM, visfx_ioctl_getparam, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(VISFX_GEM_CREATE, visfx_ioctl_gem_create, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(VISFX_GEM_INFO, visfx_ioctl_gem_info, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(VISFX_SUBMIT, visfx_ioctl_submit, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(VISFX_WAIT_IDLE, visfx_ioctl_wait_idle, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(VISFX_XFER, visfx_ioctl_xfer, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(VISFX_READ_REGS, visfx_ioctl_read_regs, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(VISFX_ATTR, visfx_ioctl_attr, DRM_MASTER),
};

static void visfx_postclose(struct drm_device *drm, struct drm_file *file)
{
	visfx_ctx_forget(to_visfx(drm), file);
}

DEFINE_DRM_GEM_FOPS(visfx_fops);

static const struct drm_driver visfx_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &visfx_fops,
	.postclose = visfx_postclose,
	.ioctls = visfx_ioctls,
	.num_ioctls = ARRAY_SIZE(visfx_ioctls),
	.gem_create_object = visfx_gem_create_object,
	.gem_prime_import = drm_gem_shmem_prime_import_no_map,
	.dumb_create = visfx_dumb_create,
	DRM_FBDEV_SHMEM_DRIVER_OPS,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = 0,
	.minor = 1,
	.patchlevel = 0,
};

static void visfx_card_mm_release(struct drm_device *drm, void *vfx)
{
	visfx_card_mm_fini(vfx);
}

/*
 * sticon draws through the ROM's block_move on the same 2D engine, also from
 * printk: hand its VTs to dummycon first; fbcon takes them over at fbdev setup.
 */
static void visfx_console_takeover(struct visfx_device *vfx)
{
	int ret;

	if (sti_get_rom(0) != vfx->sti)
		return;
	console_lock();
	ret = do_take_over_console(&dummy_con, 0, MAX_NR_CONSOLES - 1, 1);
	console_unlock();
	if (ret)
		drm_warn(&vfx->drm, "console takeover from sticon: %d\n", ret);
}

static void visfx_modes_release(struct drm_device *drm, void *vfx)
{
	visfx_modes_fini(vfx);
}

static void visfx_dma_release(void *vfx)
{
	visfx_dma_fini(vfx);
}

static void visfx_irq_release(void *vfx)
{
	visfx_irq_fini(vfx);
}

static bool visfx_fbdev = true;
module_param_named(fbdev, visfx_fbdev, bool, 0444);
MODULE_PARM_DESC(fbdev, "fbdev console on the card (default on; off: the DRM device only, for card tests)");

static int visfx_probe(struct platform_device *pdev)
{
	struct sti_struct *sti = *(struct sti_struct **)dev_get_platdata(&pdev->dev);
	struct pci_dev *pd = sti->pd;
	struct visfx_device *vfx;
	struct drm_device *drm;
	resource_size_t bar;
	int ret;

	if (pci_resource_len(pd, 0) < VISFX_FB_OFFSET + VISFX_FB_SIZE) {
		dev_err(&pdev->dev, "BAR0 of %pR too small\n", &pd->resource[0]);
		return -ENODEV;
	}

	vfx = devm_drm_dev_alloc(&pdev->dev, &visfx_driver, struct visfx_device, drm);
	if (IS_ERR(vfx))
		return PTR_ERR(vfx);
	drm = &vfx->drm;
	vfx->pdev = pd;
	vfx->sti = sti;
	vfx->width = sti_onscreen_x(sti);
	vfx->height = sti_onscreen_y(sti);
	ret = drmm_mutex_init(drm, &vfx->hw_lock);
	if (ret)
		return ret;
	ret = drmm_mutex_init(drm, &vfx->mm_lock);
	if (ret)
		return ret;

	bar = pci_resource_start(pd, 0);
	vfx->fb_phys = bar + VISFX_FB_OFFSET;
	vfx->regs = devm_ioremap(&pdev->dev, bar, VISFX_REG_SIZE);
	if (!vfx->regs)
		return -ENOMEM;

	drm_info(drm, "%s at %pR, STI %08x/%08x, %ux%u\n", DRIVER_DESC, &pd->resource[0],
		 sti->graphics_id[0], sti->graphics_id[1], vfx->width, vfx->height);

	visfx_find_mon_record(vfx);
	ret = visfx_modes_init(vfx);
	if (ret)
		return ret;
	ret = drmm_add_action_or_reset(drm, visfx_modes_release, vfx);
	if (ret)
		return ret;
	ret = visfx_card_mm_init(vfx);
	if (ret) {
		visfx_card_mm_fini(vfx);
		return ret;
	}
	ret = drmm_add_action_or_reset(drm, visfx_card_mm_release, vfx);
	if (ret)
		return ret;
	visfx_screen_surface(vfx);
	if (vfx->screen.bmap) {
		visfx_console_takeover(vfx);
		ret = visfx_hw_init(vfx);
		if (ret)
			return ret;
	} else {
		/* sticon keeps the card: the engine is left to the ROM */
		drm_warn(drm, "no screen buffer: engine unused, debugfs read-outs only\n");
	}
	/* devm: the interrupt goes before the register unmap */
	ret = visfx_irq_init(vfx);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(&pdev->dev, visfx_irq_release, vfx);
	if (ret)
		return ret;
	ret = visfx_kms_init(vfx);
	if (ret)
		return ret;
	visfx_irq_enable(vfx);
	/* devm: the DMA window goes before the register unmap */
	ret = visfx_dma_init(vfx) ?: devm_add_action_or_reset(&pdev->dev, visfx_dma_release, vfx);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, drm);
	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;
	visfx_debugfs_init(vfx);
	/* without the screen's buffer map sticon keeps the console */
	if (vfx->screen.bmap && visfx_fbdev)
		drm_client_setup(drm, NULL);
	return 0;
}

static void visfx_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);

	drm_dev_unplug(drm);
	drm_atomic_helper_shutdown(drm);
}

static void visfx_shutdown(struct platform_device *pdev)
{
	drm_atomic_helper_shutdown(platform_get_drvdata(pdev));
}

static struct platform_driver visfx_platform_driver = {
	.driver.name = DRIVER_NAME,
	.probe = visfx_probe,
	.remove = visfx_remove,
	.shutdown = visfx_shutdown,
};

static struct platform_device *visfx_devs[VISFX_MAX_CARDS];

static void visfx_unregister_devs(void)
{
	unsigned int i;

	for (i = 0; i < VISFX_MAX_CARDS; i++) {
		platform_device_unregister(visfx_devs[i]);
		visfx_devs[i] = NULL;
	}
}

static int __init visfx_init(void)
{
	struct sti_struct *sti;
	unsigned int i, n = 0;
	int ret;

	if (drm_firmware_drivers_only())
		return -ENODEV;
	ret = platform_driver_register(&visfx_platform_driver);
	if (ret)
		return ret;

	/* sti_get_rom(0) is the default console ROM, 1.. all ROMs found */
	for (i = 1; n < VISFX_MAX_CARDS && (sti = sti_get_rom(i)); i++) {
		struct platform_device *pdev;

		if (sti->graphics_id[0] != VISFX_STI_GRAPHICS_ID || !sti->pd)
			continue;
		pdev = platform_device_register_data(&sti->pd->dev, DRIVER_NAME, n,
						     &sti, sizeof(sti));
		if (IS_ERR(pdev)) {
			pr_err(DRIVER_NAME ": %s: %ld\n", pci_name(sti->pd), PTR_ERR(pdev));
			continue;
		}
		visfx_devs[n++] = pdev;
	}
	if (!n) {
		platform_driver_unregister(&visfx_platform_driver);
		return -ENODEV;
	}
	return 0;
}

static void __exit visfx_exit(void)
{
	visfx_unregister_devs();
	platform_driver_unregister(&visfx_platform_driver);
}

module_init(visfx_init);
module_exit(visfx_exit);

MODULE_AUTHOR("René Rebe <rene@exactco.de>");
MODULE_DESCRIPTION("HP VISUALIZE-FX5/FX10 DRM driver");
MODULE_LICENSE("GPL");
