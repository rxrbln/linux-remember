// SPDX-License-Identifier: GPL-2.0 OR MIT
/* ffb_drv.c: Creator/Creator3D/Elite3D direct rendering driver.
 *
 * Copyright (C) 2000 David S. Miller (davem@redhat.com)
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Render-only DRM driver for the 3D raster pipeline of the Sun UPA frame
 * buffers.  The display stays with the ffb fbdev driver and the X server,
 * which owns the RAMDAC and the window ID tables.
 */

#include <linux/io.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_print.h>

#include "ffb_drv.h"

/*
 * Buffer objects: views of the frame buffer planes
 */

static void ffb_view_free(struct drm_gem_object *obj)
{
	struct ffb_view *view = to_ffb_view(obj);

	drm_gem_object_release(obj);
	kfree(view);
}

static const struct drm_gem_object_funcs ffb_view_funcs = {
	.free = ffb_view_free,
};

struct ffb_view *ffb_view_lookup(struct drm_file *file_priv, u32 handle)
{
	struct drm_gem_object *obj = drm_gem_object_lookup(file_priv, handle);

	return obj ? to_ffb_view(obj) : NULL;
}

/* Called with hw_lock held */
bool ffb_view_valid(const struct ffb_view *view)
{
	return view->width && view->height;
}

static int ffb_view_check(u32 wid, s32 x, s32 y, u32 width, u32 height)
{
	if (wid > 0xff || abs(x) > FFB_MAX_COORD || abs(y) > FFB_MAX_COORD ||
	    width > FFB_MAX_COORD || height > FFB_MAX_COORD)
		return -EINVAL;
	return 0;
}

static int ffb_view_create_ioctl(struct drm_device *dev, void *data,
				 struct drm_file *file_priv)
{
	struct ffb_device *fdev = to_ffb_device(dev);
	struct drm_ffb_view_create *args = data;
	struct ffb_view *view;
	int ret;

	if (args->pad)
		return -EINVAL;
	switch (args->plane) {
	case FFB_PLANE_A:
		break;
	case FFB_PLANE_B:
		if (!(fdev->caps & FFB_CAP_DOUBLE_BUFFER))
			return -ENODEV;
		break;
	case FFB_PLANE_C:
		if (!(fdev->caps & FFB_CAP_Z_BUFFER))
			return -ENODEV;
		break;
	default:
		return -EINVAL;
	}
	ret = ffb_view_check(args->wid, args->x, args->y, args->width,
			     args->height);
	if (ret)
		return ret;

	view = kzalloc(sizeof(*view), GFP_KERNEL);
	if (!view)
		return -ENOMEM;

	/* Views have no backing storage */
	view->base.funcs = &ffb_view_funcs;
	drm_gem_private_object_init(dev, &view->base, PAGE_SIZE);
	view->plane = args->plane;
	view->wid = args->wid;
	view->x = args->x;
	view->y = args->y;
	view->width = args->width;
	view->height = args->height;

	mutex_lock(&fdev->hw_lock);
	view->seq = ++fdev->view_seq;
	mutex_unlock(&fdev->hw_lock);

	ret = drm_gem_handle_create(file_priv, &view->base, &args->handle);
	drm_gem_object_put(&view->base);
	return ret;
}

static int ffb_view_update_ioctl(struct drm_device *dev, void *data,
				 struct drm_file *file_priv)
{
	struct ffb_device *fdev = to_ffb_device(dev);
	struct drm_ffb_view_update *args = data;
	struct ffb_view *view;
	int ret;

	if ((args->flags & ~FFB_VIEW_UNOBSCURED) || args->pad)
		return -EINVAL;
	ret = ffb_view_check(args->wid, args->x, args->y, args->width,
			     args->height);
	if (ret)
		return ret;

	view = ffb_view_lookup(file_priv, args->handle);
	if (!view)
		return -ENOENT;

	mutex_lock(&fdev->hw_lock);
	view->wid = args->wid;
	view->x = args->x;
	view->y = args->y;
	view->width = args->width;
	view->height = args->height;
	view->flags = args->flags;
	view->seq = ++fdev->view_seq;
	mutex_unlock(&fdev->hw_lock);

	drm_gem_object_put(&view->base);
	return 0;
}

static int ffb_view_exchange_ioctl(struct drm_device *dev, void *data,
				   struct drm_file *file_priv)
{
	struct ffb_device *fdev = to_ffb_device(dev);
	struct drm_ffb_view_exchange *args = data;
	struct ffb_view *a, *b;
	u32 plane;
	int ret;

	a = ffb_view_lookup(file_priv, args->handle[0]);
	if (!a)
		return -ENOENT;
	b = ffb_view_lookup(file_priv, args->handle[1]);
	if (!b) {
		drm_gem_object_put(&a->base);
		return -ENOENT;
	}

	ret = ffb_hw_begin(fdev, file_priv);
	if (ret)
		goto out;

	if (a == b || a->plane == FFB_PLANE_C || b->plane == FFB_PLANE_C) {
		ret = -EINVAL;
	} else {
		/* Rendering to the old back buffer has to finish first */
		ret = ffb_wait_idle(fdev);
		if (!ret) {
			plane = a->plane;
			a->plane = b->plane;
			b->plane = plane;
			a->seq = ++fdev->view_seq;
			b->seq = ++fdev->view_seq;
		}
	}
	mutex_unlock(&fdev->hw_lock);
out:
	drm_gem_object_put(&b->base);
	drm_gem_object_put(&a->base);
	return ret;
}

static int ffb_view_info_ioctl(struct drm_device *dev, void *data,
			       struct drm_file *file_priv)
{
	struct ffb_device *fdev = to_ffb_device(dev);
	struct drm_ffb_view_info *args = data;
	struct ffb_view *view;

	view = ffb_view_lookup(file_priv, args->handle);
	if (!view)
		return -ENOENT;

	mutex_lock(&fdev->hw_lock);
	args->plane = view->plane;
	args->x = view->x;
	args->y = view->y;
	args->width = view->width;
	args->height = view->height;
	args->wid = view->wid;
	args->seq = view->seq;
	mutex_unlock(&fdev->hw_lock);

	drm_gem_object_put(&view->base);
	return 0;
}

/*
 * Rendering contexts, the DRI1 driver switched their state on lock changes
 */

static int ffb_ctx_create_ioctl(struct drm_device *dev, void *data,
				struct drm_file *file_priv)
{
	struct ffb_device *fdev = to_ffb_device(dev);
	struct ffb_file *ffile = file_priv->driver_priv;
	struct drm_ffb_ctx *args = data;
	struct ffb_ctx *ctx;
	int ret;

	if (args->pad)
		return -EINVAL;

	ctx = kmalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ffb_ctx_init_regs(fdev, ctx);

	ret = xa_alloc(&ffile->ctxs, &args->ctx_id, ctx, xa_limit_32b,
		       GFP_KERNEL);
	if (ret)
		kfree(ctx);
	return ret;
}

static void ffb_ctx_destroy(struct ffb_device *fdev, struct ffb_file *ffile,
			    u32 id)
{
	struct ffb_ctx *ctx;

	mutex_lock(&fdev->hw_lock);
	ctx = xa_erase(&ffile->ctxs, id);
	if (ctx && fdev->hw_ctx == ctx)
		fdev->hw_ctx = NULL;
	if (ctx && fdev->float_ctx == ctx)
		fdev->float_ctx = NULL;
	if (ctx && fdev->pick_ctx == ctx)
		ffb_pick_suspend(fdev);
	mutex_unlock(&fdev->hw_lock);
	if (ctx)
		ffb_afb_ctx_fini(ctx);
	kfree(ctx);
}

static int ffb_ctx_destroy_ioctl(struct drm_device *dev, void *data,
				 struct drm_file *file_priv)
{
	struct ffb_device *fdev = to_ffb_device(dev);
	struct ffb_file *ffile = file_priv->driver_priv;
	struct drm_ffb_ctx *args = data;

	if (args->pad || !xa_load(&ffile->ctxs, args->ctx_id))
		return -EINVAL;
	ffb_ctx_destroy(fdev, ffile, args->ctx_id);
	return 0;
}

static int ffb_getparam_ioctl(struct drm_device *dev, void *data,
			      struct drm_file *file_priv)
{
	struct ffb_device *fdev = to_ffb_device(dev);
	struct drm_ffb_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case FFB_PARAM_BOARD:
		args->value = fdev->board;
		break;
	case FFB_PARAM_CAPS:
		args->value = fdev->caps;
		/* afbinit may load the microcode after the probe */
		if (fdev->board == FFB_BOARD_AFB) {
			mutex_lock(&fdev->hw_lock);
			if (fdev->afb_no_ucode)
				fdev->afb_no_ucode = ffb_afb_ucode_missing(fdev);
			mutex_unlock(&fdev->hw_lock);
			if (ffb_afb_floats(fdev))
				args->value |= FFB_CAP_FLOATS;
		}
		break;
	case FFB_PARAM_WIDTH:
		args->value = fdev->width;
		break;
	case FFB_PARAM_HEIGHT:
		args->value = fdev->height;
		break;
	case FFB_PARAM_OF_NODE:
		args->value = fdev->of_node;
		break;
	case FFB_PARAM_CMDS_MAX:
		args->value = FFB_CMDS_MAX;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc ffb_ioctls[] = {
	DRM_IOCTL_DEF_DRV(FFB_GETPARAM, ffb_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(FFB_CTX_CREATE, ffb_ctx_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(FFB_CTX_DESTROY, ffb_ctx_destroy_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(FFB_SUBMIT, ffb_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(FFB_WAIT, ffb_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(FFB_PIXELS, ffb_pixels_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(FFB_VIEW_INFO, ffb_view_info_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(FFB_VIEW_CREATE, ffb_view_create_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(FFB_VIEW_UPDATE, ffb_view_update_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(FFB_VIEW_EXCHANGE, ffb_view_exchange_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(FFB_PAINT_WID, ffb_paint_wid_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(FFB_ENGINE, ffb_engine_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(FFB_PICK, ffb_pick_ioctl, DRM_RENDER_ALLOW),
};

static int ffb_open(struct drm_device *dev, struct drm_file *file_priv)
{
	struct ffb_file *ffile = kzalloc(sizeof(*ffile), GFP_KERNEL);

	if (!ffile)
		return -ENOMEM;
	xa_init_flags(&ffile->ctxs, XA_FLAGS_ALLOC1);
	file_priv->driver_priv = ffile;
	return 0;
}

static void ffb_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct ffb_device *fdev = to_ffb_device(dev);
	struct ffb_file *ffile = file_priv->driver_priv;
	struct ffb_ctx *ctx;
	unsigned long id;

	ffb_engine_release(fdev, file_priv);

	xa_for_each(&ffile->ctxs, id, ctx)
		ffb_ctx_destroy(fdev, ffile, id);
	xa_destroy(&ffile->ctxs);
	kfree(ffile);
}

/* Only render while the X server owns the VT, the console uses the FBC */
static void ffb_master_set(struct drm_device *dev, struct drm_file *file_priv,
			   bool from_open)
{
	struct ffb_device *fdev = to_ffb_device(dev);

	mutex_lock(&fdev->hw_lock);
	fdev->have_master = true;
	fdev->hw_ctx = NULL;
	fdev->fifo_cache = 0;
	mutex_unlock(&fdev->hw_lock);
	wake_up_all(&fdev->engine_queue);
}

static void ffb_master_drop(struct drm_device *dev, struct drm_file *file_priv)
{
	struct ffb_device *fdev = to_ffb_device(dev);

	mutex_lock(&fdev->hw_lock);
	ffb_wait_idle(fdev);
	fdev->have_master = false;
	fdev->hw_ctx = NULL;
	mutex_unlock(&fdev->hw_lock);
}

DEFINE_DRM_GEM_FOPS(ffb_driver_fops);

static const struct drm_driver ffb_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.open = ffb_open,
	.postclose = ffb_postclose,
	.master_set = ffb_master_set,
	.master_drop = ffb_master_drop,
	.ioctls = ffb_ioctls,
	.num_ioctls = ARRAY_SIZE(ffb_ioctls),
	.fops = &ffb_driver_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

/*
 * Board detection, from the DRI1 driver and the X driver
 */

static const char *const ffb_board_names[] = {
	[FFB_BOARD_FFB1] = "FFB1",
	[FFB_BOARD_FFB2] = "FFB2",
	[FFB_BOARD_FFB2PLUS] = "FFB2+",
	[FFB_BOARD_AFB] = "Elite3D",
};

static int ffb_probe_board(struct ffb_device *fdev, struct platform_device *op)
{
	struct device_node *np = op->dev.of_node;
	void __iomem *strap;
	u8 sbits;

	if (of_node_name_eq(np, "SUNW,afb")) {
		fdev->board = FFB_BOARD_AFB;
		fdev->caps = FFB_CAP_DOUBLE_BUFFER | FFB_CAP_Z_BUFFER |
			     FFB_CAP_STENCIL | FFB_CAP_PICK;
		if ((ffb_rreg(fdev, FFB_REG_FBCFG0) & FFB_FBCFG0_RES_MASK) ==
		    FFB_FBCFG0_RES_STD)
			fdev->caps |= FFB_CAP_FAST_FILL;
		return 0;
	}

	strap = ioremap(op->resource[0].start + FFB_EXP_POFF, PAGE_SIZE);
	if (!strap)
		return -ENOMEM;
	/* The strapping bits have to be read twice to be correct */
	sbits = ioread8(strap);
	sbits = ioread8(strap);
	iounmap(strap);

	switch (sbits & 0x78) {
	case (0x0 << 5) | (0x0 << 3):
	case (0x0 << 5) | (0x1 << 3):
	case (0x0 << 5) | (0x3 << 3):
		fdev->board = FFB_BOARD_FFB1;
		break;
	case (0x1 << 5) | (0x2 << 3):
		fdev->board = FFB_BOARD_FFB2PLUS;
		break;
	default:
		/* FFB2+/horizontal is handled as FFB2 like the old drivers */
		fdev->board = FFB_BOARD_FFB2;
		break;
	}

	if (sbits & (1 << 1))
		fdev->caps |= FFB_CAP_Z_BUFFER;
	/* 3D-RAM fast fills with the standard resolution parameters, as the
	 * X driver uses them on every FFB (verified on the Elite3D M3)
	 */
	if ((ffb_rreg(fdev, FFB_REG_FBCFG0) & FFB_FBCFG0_RES_MASK) ==
	    FFB_FBCFG0_RES_STD)
		fdev->caps |= FFB_CAP_FAST_FILL;
	/* In high resolution the two buffers form one large frame buffer */
	if ((sbits & (1 << 0)) &&
	    (ffb_rreg(fdev, FFB_REG_FBCFG0) & FFB_FBCFG0_RES_MASK) !=
	    FFB_FBCFG0_RES_HIGH)
		fdev->caps |= FFB_CAP_DOUBLE_BUFFER;
	return 0;
}

static int ffb_drm_probe(struct platform_device *pdev)
{
	struct platform_device *op = to_platform_device(pdev->dev.parent);
	struct device_node *np = op->dev.of_node;
	struct ffb_device *fdev;
	u32 width, height;
	int ret;

	if (op->num_resources < 3)
		return -ENODEV;
	if (of_property_read_u32(np, "width", &width) ||
	    of_property_read_u32(np, "height", &height) ||
	    !width || !height || width > FFB_MAX_DIM || height > FFB_MAX_DIM)
		return -ENODEV;

	fdev = devm_drm_dev_alloc(&pdev->dev, &ffb_driver, struct ffb_device,
				  drm);
	if (IS_ERR(fdev))
		return PTR_ERR(fdev);
	platform_set_drvdata(pdev, fdev);

	mutex_init(&fdev->hw_lock);
	init_waitqueue_head(&fdev->engine_queue);
	fdev->width = width;
	fdev->height = height;
	fdev->of_node = np->phandle;

	fdev->fbc = devm_ioremap(&pdev->dev, op->resource[2].start,
				 FFB_FBC_SIZE);
	fdev->sfb32 = devm_ioremap(&pdev->dev,
				   op->resource[0].start + FFB_SFB32_POFF,
				   FFB_SFB32_SIZE);
	if (!fdev->fbc || !fdev->sfb32)
		return -ENOMEM;

	ret = ffb_probe_board(fdev, op);
	if (!ret && fdev->board == FFB_BOARD_AFB) {
		fdev->afb_tex = devm_ioremap(&pdev->dev, op->resource[2].start +
					     FFB_AFB_TEX_OFF, FFB_AFB_TEX_SIZE);
		if (!fdev->afb_tex)
			ret = -ENOMEM;
		else
			ffb_afb_map_stream(fdev, op->resource[2].start);
	}
	if (ret)
		return ret;

	ffb_hw_init(fdev);

	/* Elite3D raster acceleration locks up without the float microcode */
	ret = ffb_afb_load_ucode(fdev, op->resource[0].start);
	fdev->afb_no_ucode = ffb_afb_ucode_missing(fdev);
	if (fdev->afb_no_ucode)
		drm_warn(&fdev->drm, "Elite3D float microcode not loaded (%d), "
			 "no float acceleration (ucode=1 loads afb.ucode)\n", ret);

	ret = drm_dev_register(&fdev->drm, 0);
	if (ret)
		return ret;

	drm_info(&fdev->drm, "%pOF: %s %ux%u%s%s\n", np,
		 ffb_board_names[fdev->board], width, height,
		 fdev->caps & FFB_CAP_DOUBLE_BUFFER ? ", double buffered" : "",
		 fdev->caps & FFB_CAP_Z_BUFFER ? ", Z buffer" : "");
	return 0;
}

static void ffb_drm_remove(struct platform_device *pdev)
{
	struct ffb_device *fdev = platform_get_drvdata(pdev);

	drm_dev_unplug(&fdev->drm);
}

static struct platform_driver ffb_platform_driver = {
	.driver = {
		.name = "ffb-drm",
	},
	.probe = ffb_drm_probe,
	.remove = ffb_drm_remove,
};

/*
 * The OF device itself is bound by the ffb fbdev driver, which the X server
 * uses to map the board.  The render device is a child of it.
 */
struct ffb_child {
	struct list_head node;
	struct platform_device *pdev;
};

static LIST_HEAD(ffb_children);

static void ffb_add_child(struct device_node *np)
{
	struct platform_device *op = of_find_device_by_node(np);
	struct ffb_child *child;

	if (!op)
		return;

	child = kzalloc(sizeof(*child), GFP_KERNEL);
	if (child) {
		child->pdev = platform_device_register_data(&op->dev, "ffb-drm",
							    PLATFORM_DEVID_AUTO,
							    NULL, 0);
		if (IS_ERR(child->pdev))
			kfree(child);
		else
			list_add_tail(&child->node, &ffb_children);
	}
	put_device(&op->dev);
}

static void ffb_remove_children(void)
{
	struct ffb_child *child, *tmp;

	list_for_each_entry_safe(child, tmp, &ffb_children, node) {
		platform_device_unregister(child->pdev);
		list_del(&child->node);
		kfree(child);
	}
}

static int __init ffb_init(void)
{
	struct device_node *np;
	int ret;

	ret = platform_driver_register(&ffb_platform_driver);
	if (ret)
		return ret;

	for_each_node_by_name(np, "SUNW,ffb")
		ffb_add_child(np);
	for_each_node_by_name(np, "SUNW,afb")
		ffb_add_child(np);
	return 0;
}

static void __exit ffb_exit(void)
{
	ffb_remove_children();
	platform_driver_unregister(&ffb_platform_driver);
}

module_init(ffb_init);
module_exit(ffb_exit);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL and additional rights");
