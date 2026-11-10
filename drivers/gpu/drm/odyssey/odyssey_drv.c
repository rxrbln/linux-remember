// SPDX-License-Identifier: GPL-2.0-only
/*
 * SGI VPro (Odyssey) DRM driver for the Octane (IP30): Crosstalk widget
 * probe, board identification, ioctls.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The IP30 platform code registers the widget as platform device
 * "odyssey" (id = widget number, no resources).  The built-in odysseyfb
 * binds it first: at load this module unregisters that frame buffer and
 * releases the device from it (takeover=1), then binds as odyssey-drm.
 */
#include <linux/delay.h>
#include <linux/fb.h>
#include <linux/module.h>

#include <asm/addrspace.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fbdev_shmem.h>
#include <drm/drm_file.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/odyssey_drm.h>

#include "odyssey_drv.h"

static bool odsy_takeover = true;
module_param_named(takeover, odsy_takeover, bool, 0444);
MODULE_PARM_DESC(takeover, "Take the widget over from odysseyfb at load (default on)");

static bool odsy_fc = true;
module_param_named(fc, odsy_fc, bool, 0444);
MODULE_PARM_DESC(fc, "Client streams through the user port with HEART flow control (default on); off: kernel port");

static bool odsy_uca = true;
module_param_named(uca, odsy_uca, bool, 0444);
MODULE_PARM_DESC(uca, "User command port uncached accelerated, as IRIX maps it (cache 0x38; default on)");

static bool odsy_irq = true;
module_param_named(irq, odsy_irq, bool, 0444);
MODULE_PARM_DESC(irq, "Widget interrupts through HEART (default on); off: retrace and fences polled");

static bool odsy_ucode_load;
module_param_named(ucode, odsy_ucode_load, bool, 0444);
MODULE_PARM_DESC(ucode, "Run GFX_INITIALIZE with sgi/odyssey_buzz.bin (default off: keep the PROM's engine)");

#define ODSY_XTALK_PART		0xc013

static int odsy_ioctl_getparam(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct odsy_device *odsy = to_odsy(drm);
	struct drm_odyssey_getparam *a = data;

	switch (a->param) {
	case ODYSSEY_PARAM_BOARD:
		a->value = odsy->widget_id;
		break;
	case ODYSSEY_PARAM_BOARD_MEM:
		a->value = odsy->mem_bytes;
		break;
	case ODYSSEY_PARAM_TEX_MEM:
		a->value = odsy->mm_ready ? (odsy->mem_bytes - odsy->fb_end_units * ODSY_UNIT) : 0;
		break;
	case ODYSSEY_PARAM_UCODE:
		a->value = odsy->ucode;
		break;
	case ODYSSEY_PARAM_MAX_SUBMIT_DW:
		a->value = ODSY_MAX_SUBMIT_DW;
		break;
	case ODYSSEY_PARAM_BUZZ:
		a->value = odsy->buzz_major << 8 | odsy->buzz_minor;
		break;
	case ODYSSEY_PARAM_FC_CPU:
		a->value = odsy->fc ? odsy->fc_cpu : ~0ull;
		break;
	case ODYSSEY_PARAM_SUBMIT_FLAGS:
		a->value = ODYSSEY_SUBMIT_FLAG_RESTORE | ODYSSEY_SUBMIT_FLAG_MARK | ODYSSEY_SUBMIT_FLAG_HOLD |
			   ODYSSEY_SUBMIT_FLAG_FRAME_END;
		break;
	case ODYSSEY_PARAM_DUAL_CHANNEL:
		/* the DCD option board is not supported */
		a->value = 0;
		break;
	default:
		return -EINVAL;
	}
	a->pad = 0;
	return 0;
}

/*
 * Trust model: the board has no packet filter and clients may load
 * microcode stubs and address any board memory, so every authenticated
 * client is trusted with the whole board (as DRI1-era drivers): no render
 * nodes, all ioctls DRM_AUTH (DRI2 authenticates through X), windows and
 * their geometry master only.
 */
static const struct drm_ioctl_desc odsy_ioctls[] = {
	DRM_IOCTL_DEF_DRV(ODYSSEY_GETPARAM, odsy_ioctl_getparam, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(ODYSSEY_GEM_CREATE, odsy_ioctl_gem_create, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(ODYSSEY_GEM_INFO, odsy_ioctl_gem_info, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(ODYSSEY_GEM_MMAP_OFFSET, odsy_ioctl_gem_mmap_offset, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(ODYSSEY_CTX_CREATE, odsy_ioctl_ctx_create, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(ODYSSEY_CTX_DESTROY, odsy_ioctl_ctx_destroy, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(ODYSSEY_SUBMIT, odsy_ioctl_submit, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(ODYSSEY_WAIT, odsy_ioctl_wait, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(ODYSSEY_XFER, odsy_ioctl_xfer, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(ODYSSEY_SCREEN, odsy_ioctl_screen, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(ODYSSEY_WINDOW_UPDATE, odsy_ioctl_window_update, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(ODYSSEY_SWAP, odsy_ioctl_swap, DRM_AUTH),
};

static int odsy_open(struct drm_device *drm, struct drm_file *file)
{
	struct odsy_file *of = kzalloc(sizeof(*of), GFP_KERNEL);

	if (!of)
		return -ENOMEM;
	idr_init(&of->ctx_idr);
	mutex_init(&of->lock);
	file->driver_priv = of;
	return 0;
}

static void odsy_postclose(struct drm_device *drm, struct drm_file *file)
{
	struct odsy_file *of = file->driver_priv;
	struct odsy_device *odsy = to_odsy(drm);

	odsy_swaps_cancel(odsy, file);
	/* a transfer it left open ends with its end words */
	mutex_lock(&odsy->submit_lock);
	if (odsy->pix_hold == file)
		odsy_hold_break(odsy, "file closed");
	mutex_unlock(&odsy->submit_lock);
	odsy_dma_kick(odsy);
	odsy_file_ctx_fini(odsy, of);
	mutex_destroy(&of->lock);
	kfree(of);
}

DEFINE_DRM_GEM_FOPS(odsy_fops);

static const struct drm_driver odsy_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &odsy_fops,
	.open = odsy_open,
	.postclose = odsy_postclose,
	.ioctls = odsy_ioctls,
	.num_ioctls = ARRAY_SIZE(odsy_ioctls),
	.name = "odyssey",
	.desc = DRIVER_DESC,
	.major = 1,
	.minor = 0,
	DRM_GEM_SHMEM_DRIVER_OPS,
	DRM_FBDEV_SHMEM_DRIVER_OPS,
};

/* hinv's board name (variants reference §7): Buzz A/B and 32/128 MiB */
static const char *odsy_model(struct odsy_device *odsy)
{
	bool b = odsy->buzz_major == 1;

	if (odsy->mem_bytes == SZ_32M)
		return b ? "V10" : "V6";
	if (odsy->mem_bytes == SZ_128M)
		return b ? "V12" : "V8";
	return b ? "VPRO+" : "VPRO";
}

/*
 * odsyGatherInfo: widget ID revision 31..28, strap word +0x106c (VAR §1,
 * DDC §2, MEM §1.1).  Memory code 3 is programmed as the 128 MiB
 * organisation and stored back as 32 MiB by odsyReset (T).
 */
static int odsy_identify(struct odsy_device *odsy)
{
	static const u32 mib[] = { 32, 64, 128, 32 };
	u32 id = odsy_rd(odsy, ODSY_WID_ID), n;

	odsy->widget_id = id;
	if (((id >> 12) & 0xffff) != ODSY_XTALK_PART) {
		drm_err(&odsy->drm, "widget %x: ID %08x is not an Odyssey\n", odsy->widget, id);
		return -ENODEV;
	}
	odsy->strap = odsy_rd(odsy, ODSY_STRAP);
	odsy->rev = ODSY_STRAP_REV(odsy->strap);
	odsy->mem_bytes = (u64)mib[ODSY_STRAP_MEM(odsy->strap)] << 20;
	n = id >> 28;
	if (n >= 1 && n <= 3) {
		odsy->buzz_major = 0;
		odsy->buzz_minor = n;
	} else if (n >= 9) {
		odsy->buzz_major = 1;
		odsy->buzz_minor = n - 8;
	} else {
		/* "Invalid buzz rev type": IRIX keeps major 0 */
		drm_warn(&odsy->drm, "widget ID revision %u is not a Buzz A/B revision\n", n);
		odsy->buzz_major = 0;
		odsy->buzz_minor = n;
	}
	drm_info(&odsy->drm, "widget %x: %s, Buzz %c minor %u, %llu MiB (memory code %u, %u banks, CAS latency %u), board revision %u (%s PLL), strap %08x\n",
		 odsy->widget, odsy_model(odsy), 'A' + odsy->buzz_major, odsy->buzz_minor,
		 odsy->mem_bytes >> 20, ODSY_STRAP_MEM(odsy->strap),
		 odsy->strap & ODSY_STRAP_BANKS4 ? 4 : 2, odsy->strap & ODSY_STRAP_CAS2 ? 2 : 3,
		 odsy->rev, odsy->rev > 0 ? "AMI" : "ICS", odsy->strap);
	return 0;
}

/*
 * Interrupts off, DMA finished, swaps dropped, the screen objects and the
 * pending window work done while the board is still mapped; then no more
 * board or DMA memory access (odsy->gone) for objects that outlive this.
 */
static void odsy_teardown(struct odsy_device *odsy)
{
	if (odsy->irq)
		odsy_irq_fini(odsy);
	odsy->irq = false;
	odsy_dma_fini(odsy);
	odsy_swaps_cancel(odsy, NULL);
	flush_work(&odsy->swap_work);
	odsy_mm_fini(odsy);
	odsy_window_fini(odsy);
	odsy_i2c_fini(odsy);
	odsy_hw_fini(odsy);
	WRITE_ONCE(odsy->gone, true);
	odsy_trace_fini(odsy);
}

static int odsy_probe(struct platform_device *pdev)
{
	struct odsy_device *odsy;
	struct drm_device *drm;
	int ret;

	odsy = devm_drm_dev_alloc(&pdev->dev, &odsy_driver, struct odsy_device, drm);
	if (IS_ERR(odsy))
		return PTR_ERR(odsy);
	drm = &odsy->drm;
	odsy->pdev = pdev;
	odsy->widget = pdev->id;
	odsy->fc = odsy_fc;
	odsy_dma_init(odsy);
	spin_lock_init(&odsy->flip_lock);
	spin_lock_init(&odsy->port_lock);
	init_waitqueue_head(&odsy->fence_wq);
	ret = drmm_mutex_init(drm, &odsy->hw_lock);
	if (!ret)
		ret = drmm_mutex_init(drm, &odsy->submit_lock);
	if (!ret)
		ret = drmm_mutex_init(drm, &odsy->mm_lock);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, drm);

	odsy->mmio = devm_ioremap(&pdev->dev, IP30_SWIN_BASE(odsy->widget), ODSY_MAP_SIZE);
	if (!odsy->mmio)
		return -ENOMEM;
	/* gf_OdsyAttach maps the user port page with cache attribute 0x38 (T) */
	odsy->uport = odsy_uca ? (void __iomem *)PHYS_TO_XKPHYS(K_CALG_UNCACHED_ACCEL,
				 IP30_SWIN_BASE(odsy->widget) + ODSY_USER_PORT) :
		      odsy->mmio + ODSY_USER_PORT;
	/* also without flow control: odsyInitCfifo reads HEART_STATUS */
	odsy->heart = devm_ioremap(&pdev->dev, IP30_HEART_BASE, IP30_HEART_SIZE);
	if (!odsy->heart)
		return -ENOMEM;
	ret = odsy_identify(odsy);
	if (!ret)
		ret = odsy_trace_init(odsy);
	if (ret)
		return ret;
	ret = odsy_hw_init(odsy);
	if (ret) {
		odsy_trace_fini(odsy);
		return ret;
	}
	if (odsy_ucode_load) {
		ret = odsy_ucode_init(odsy);
		if (ret)
			drm_warn(drm, "GFX_INITIALIZE failed (%d), PROM engine state kept\n", ret);
	}
	if (odsy_irq) {
		/* the enable bits are not hardware-verified: retraces must arrive */
		ret = odsy_irq_init(odsy);
		if (!ret) {
			msleep(100);
			if (!atomic_read(&odsy->retraces)) {
				drm_warn(drm, "no retrace interrupt in 100 ms, polling\n");
				odsy_irq_fini(odsy);
				ret = -EIO;
			}
		}
		odsy->irq = !ret;
		if (ret)
			drm_info(drm, "interrupts not used (%d)\n", ret);
	}
	ret = odsy_i2c_init(odsy);
	if (ret)
		goto err_irq;
	ret = odsy_mm_register(odsy);
	if (!ret)
		ret = odsy_window_init(odsy);
	if (ret)
		goto err_i2c;
	ret = odsy_mm_init(odsy);
	if (ret)
		goto err_i2c;
	/*
	 * The PROM set keeps the boot DID modes (0x4b5e00): X start's mode table
	 * for the root DID, then X init's odsyClearPlanes; our ConfigFb set gets
	 * X's whole start sequence at the first mode set.
	 */
	if (!odsy->configured) {
		odsy_dpy_mode_table(odsy);
		odsy_did_clear_screen(odsy);
	}
	ret = odsy_kms_init(odsy);
	if (ret)
		goto err_mm;
	if (odsy->rev > 0)
		drm_kms_helper_poll_init(drm);
	ret = drm_dev_register(drm, 0);
	if (ret)
		goto err_poll;
	drm_info(drm, "%s, DMA host write region at %pad%s\n", odsy->compositor ? "compositor" : "no compositor",
		 &odsy->hwr_bus, odsy->fc ? ", user port flow control" : "");
	odsy_trace_debugfs(odsy);
	drm_client_setup(drm, NULL);
	return 0;

err_poll:
	if (odsy->rev > 0)
		drm_kms_helper_poll_fini(drm);
err_mm:
	odsy_teardown(odsy);
	return ret;
err_i2c:
	odsy_i2c_fini(odsy);
err_irq:
	if (odsy->irq)
		odsy_irq_fini(odsy);
	odsy_dma_fini(odsy);
	odsy_hw_fini(odsy);
	WRITE_ONCE(odsy->gone, true);
	odsy_trace_fini(odsy);
	return ret;
}

static void odsy_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);
	struct odsy_device *odsy = to_odsy(drm);

	drm_dev_unplug(drm);
	if (odsy->rev > 0)
		drm_kms_helper_poll_fini(drm);
	drm_atomic_helper_shutdown(drm);
	odsy_teardown(odsy);
}

static void odsy_shutdown(struct platform_device *pdev)
{
	drm_atomic_helper_shutdown(platform_get_drvdata(pdev));
}

static const struct platform_device_id odsy_ids[] = {
	{ .name = "odyssey" },
	{ }
};
MODULE_DEVICE_TABLE(platform, odsy_ids);

static struct platform_driver odsy_platform_driver = {
	.driver.name = DRIVER_NAME,
	.id_table = odsy_ids,
	.probe = odsy_probe,
	.remove = odsy_remove,
	.shutdown = odsy_shutdown,
};

/*
 * odysseyfb (T2 drivers/video/fbdev/odyssey.c) has no remove callback:
 * releasing the device would leave its frame buffer, and fbcon drawing
 * through the kernel port, registered.  Its drvdata is the fb_info
 * (platform_set_drvdata(dev, info) in odyssey_probe), unregistered here
 * before the release.  An open /dev/fbN (open or mapped: each holds a
 * reference beyond the registration's) keeps the widget with odysseyfb:
 * odyssey-drm then does not bind; close it and load the module again.
 */
static int odsy_takeover_one(struct device *dev, void *unused)
{
	struct platform_device *pdev = to_platform_device(dev);

	if (strcmp(pdev->name, "odyssey") || !dev->driver || strcmp(dev->driver->name, "odyssey"))
		return 0;
#if IS_REACHABLE(CONFIG_FB)
	{
		struct fb_info *info = dev_get_drvdata(dev);

		if (info && info->device == dev) {
			if (refcount_read(&info->count) > 1) {
				dev_warn(dev, "fb%d is open, staying with odysseyfb\n", info->node);
				return 0;
			}
			dev_info(dev, "taking over from odysseyfb (fb%d)\n", info->node);
			unregister_framebuffer(info);
		}
	}
#endif
	device_release_driver(dev);
	return 0;
}

static int __init odsy_init(void)
{
	if (drm_firmware_drivers_only())
		return -ENODEV;
	if (odsy_takeover)
		bus_for_each_dev(&platform_bus_type, NULL, NULL, odsy_takeover_one);
	return platform_driver_register(&odsy_platform_driver);
}

static void __exit odsy_exit(void)
{
	platform_driver_unregister(&odsy_platform_driver);
}

module_init(odsy_init);
module_exit(odsy_exit);

MODULE_AUTHOR("René Rebe <rene@exactco.de>");
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
