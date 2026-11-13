// SPDX-License-Identifier: GPL-2.0
/*
 * Render-only DRM driver for the 3D engine of the Silicon Motion Lynx3D
 * (SM820), Lynx3DM (SM720) and Lynx3DM+ (SM722).  Display and 2D
 * acceleration stay with xf86-video-siliconmotion, which hands the
 * drawing engine over with LYNX3D_ENGINE; the console is left alone.
 * sm712fb claims the 0720 as well, only one of the two can bind.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/debugfs.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/seq_file.h>
#include <linux/vgaarb.h>

#include <drm/drm_debugfs.h>
#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "lynx3d_drv.h"

static bool recover = true;
module_param(recover, bool, 0444);
MODULE_PARM_DESC(recover, "Reset a hung engine with the SR15 bit 6 pulse (default on)");

static int caps3d = -1;
module_param(caps3d, int, 0444);
MODULE_PARM_DESC(caps3d, "Quirk word LYNX3D_CAPS3D_* replacing the vendor default of the chip / revision, like the vendor's Caps3D registry value (default -1: vendor default)");

static bool tex2;
module_param(tex2, bool, 0444);
MODULE_PARM_DESC(tex2, "Accept the second texture (DPRC0, DPRBC, two texture Go, CMD2 [23:16]) on the Lynx3D and Lynx3DM, never on the Lynx3DM+ (default off, untested)");

static int dma = -1;
module_param(dma, int, 0444);
MODULE_PARM_DESC(dma, "0720 bus master DMA executor: -1 the vendor rule (default; off on PCI boards from rev 0xb1), 0 off, 1 on");

static bool upload_dma;
module_param(upload_dma, bool, 0444);
MODULE_PARM_DESC(upload_dma, "Uploads by 2D host blit through the bus master, with the DMA executor (default off, untested)");

static int mc = -1;
module_param(mc, int, 0444);
MODULE_PARM_DESC(mc, "Motion compensation: -1 the chip default (0720 on, 0820 off, OPEN there), 0 off, 1 on");

static bool mc_dma;
module_param(mc_dma, bool, 0444);
MODULE_PARM_DESC(mc_dma, "Motion compensation through the ICMD / IDCT bus masters, with the DMA executor (default off, untested)");

static unsigned int vram_kb;
module_param(vram_kb, uint, 0444);
MODULE_PARM_DESC(vram_kb, "Video memory size in KiB, 0: from the BIOS scratch register SR71 (default)");

static int lynx3d_getparam_ioctl(struct drm_device *dev, void *data,
				 struct drm_file *file_priv)
{
	struct lynx3d_device *ldev = to_lynx3d_device(dev);
	struct drm_lynx3d_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case LYNX3D_PARAM_PCI_ID:
		args->value = ldev->chip->pci_id;
		break;
	case LYNX3D_PARAM_PCI_REV:
		args->value = ldev->rev;
		break;
	case LYNX3D_PARAM_CHIP:
		args->value = ldev->chip->chip;
		break;
	case LYNX3D_PARAM_TESTED:
		args->value = ldev->chip->tested;
		break;
	case LYNX3D_PARAM_VRAM_SIZE:
		args->value = ldev->vram_size;
		break;
	case LYNX3D_PARAM_VRAM_AVAIL:
		args->value = lynx3d_vram_avail(ldev);
		break;
	case LYNX3D_PARAM_MAX_SUBMIT:
		args->value = LYNX3D_MAX_SUBMIT;
		break;
	case LYNX3D_PARAM_DMA:
		args->value = READ_ONCE(ldev->dma_active);
		break;
	case LYNX3D_PARAM_FLIP:
		args->value = ldev->flip != NULL;
		break;
	case LYNX3D_PARAM_TEX2:
		args->value = ldev->tex2;
		break;
	case LYNX3D_PARAM_OGL_VERTEX:
		args->value = ldev->chip->ogl_vertex;
		break;
	case LYNX3D_PARAM_CAPS3D:
		args->value = ldev->caps3d;
		break;
	case LYNX3D_PARAM_UPLOAD_DMA:
		args->value = READ_ONCE(ldev->dma_active) && ldev->upload_dma;
		break;
	case LYNX3D_PARAM_MC:
		args->value = ldev->mc;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc lynx3d_ioctls[] = {
	DRM_IOCTL_DEF_DRV(LYNX3D_GETPARAM, lynx3d_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(LYNX3D_GEM_CREATE, lynx3d_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(LYNX3D_GEM_MMAP, lynx3d_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(LYNX3D_GEM_WAIT, lynx3d_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(LYNX3D_SUBMIT, lynx3d_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(LYNX3D_WAIT, lynx3d_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(LYNX3D_FB_RESERVE, lynx3d_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(LYNX3D_ENGINE, lynx3d_engine_ioctl, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(LYNX3D_SCANOUT, lynx3d_scanout_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(LYNX3D_GEM_PIN, lynx3d_gem_pin_ioctl, DRM_MASTER),
};

static int lynx3d_open(struct drm_device *dev, struct drm_file *file_priv)
{
	return lynx3d_submit_open(file_priv);
}

static void lynx3d_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct lynx3d_device *ldev = to_lynx3d_device(dev);

	lynx3d_engine_file_close(ldev, file_priv);
	lynx3d_pin_file_close(ldev, file_priv);
	lynx3d_flip_file_close(ldev, file_priv);
	lynx3d_reserve_file_close(ldev, file_priv);
	lynx3d_submit_close(file_priv);
}

DEFINE_DRM_GEM_FOPS(lynx3d_driver_fops);

static const struct drm_driver lynx3d_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.open = lynx3d_open,
	.postclose = lynx3d_postclose,
	.ioctls = lynx3d_ioctls,
	.num_ioctls = ARRAY_SIZE(lynx3d_ioctls),
	.fops = &lynx3d_driver_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

/* ================================================================
 * Hardware probe
 */

/* Sequencer read through the legacy VGA ports, for a card in text mode
 * whose register window is not decoded yet
 */
static int lynx3d_sr_read_legacy(struct lynx3d_device *ldev, u8 index, u8 *val)
{
#ifdef CONFIG_HAS_IOPORT
	struct pci_dev *pdev = to_pci_dev(ldev->drm.dev);
	int ret;

	if ((pdev->class >> 8) != PCI_CLASS_DISPLAY_VGA)
		return -ENODEV;
	ret = vga_get_interruptible(pdev, VGA_RSRC_LEGACY_IO);
	if (ret)
		return ret;
	outb(index, 0x3c4);
	*val = inb(0x3c5);
	vga_put(pdev, VGA_RSRC_LEGACY_IO);
	return 0;
#else
	return -ENODEV;
#endif
}

/*
 * Video memory size like SMI_DetectMem, the X driver's area at the end
 * like SMI_MapMem (cursor and pop-up icon 2 KB, or the SR46/47/49 FIFO
 * area with SR30 bit 0).
 */
static int lynx3d_hw_init(struct lynx3d_device *ldev, struct pci_dev *pdev,
			  u64 *top)
{
	const struct lynx3d_chip *chip = ldev->chip;
	resource_size_t room = pci_resource_len(pdev, 0) - chip->fb_offset;
	bool alive = lynx3d_mmio_alive(ldev);
	u64 size, fifo;
	u8 sr71 = 0;
	int ret = 0;

	if (alive)
		sr71 = lynx3d_sr_read(ldev, LYNX3D_SR_SCRATCH2);
	else
		ret = lynx3d_sr_read_legacy(ldev, LYNX3D_SR_SCRATCH2, &sr71);
	if (ret && !vram_kb) {
		drm_err(&ldev->drm, "registers not decoded and no VGA port access: set vram_kb\n");
		return -ENODEV;
	}
	if (ret)
		drm_warn(&ldev->drm, "SR71 not readable, Caps3D without its bit 7 test\n");
	size = vram_kb ? (u64)vram_kb * SZ_1K : lynx3d_chip_vram(chip, sr71);

	/* Per chip / revision quirks, the module parameter like the registry */
	ldev->caps3d = caps3d >= 0 ? (u32)caps3d :
		       lynx3d_chip_caps3d(chip, ldev->rev, sr71);
	ldev->dma_vendor = lynx3d_chip_dma(chip, ldev->rev, ldev->caps3d,
					   pci_find_capability(pdev, PCI_CAP_ID_AGP));
	size = min3(size, (u64)chip->fb_max, (u64)room);
	if (size < SZ_2M) {
		drm_err(&ldev->drm, "unusable video memory size %llu KiB (SR71 0x%02x)\n",
			size >> 10, sr71);
		return -ENODEV;
	}
	ldev->vram_size = size;

	*top = 2048;
	if (alive && lynx3d_sr_read(ldev, LYNX3D_SR_FIFO_CTL) & 0x01) {
		fifo = lynx3d_sr_read(ldev, LYNX3D_SR_FIFO_LO) << 3 |
		       lynx3d_sr_read(ldev, LYNX3D_SR_FIFO_MID) << 11 |
		       (lynx3d_sr_read(ldev, LYNX3D_SR_FIFO_HI) & 0x1c) << 17;
		if (fifo && fifo < size)
			*top = size - fifo;
	}
	return 0;
}

static void lynx3d_ttm_release(struct drm_device *dev, void *data)
{
	lynx3d_ttm_fini(data);
}

/* ================================================================
 * debugfs
 */

#ifdef CONFIG_DEBUG_FS
/*
 * The show files are DRM managed (drm_debugfs_add_file), the write file
 * carries the device as debugfs aux and is removed before the unplug.
 * Its handler only uses a device found in this list, with a reference.
 */
static LIST_HEAD(lynx3d_debugfs_devices);
static DEFINE_MUTEX(lynx3d_debugfs_mutex);

static struct lynx3d_device *lynx3d_debugfs_get(void *priv)
{
	struct lynx3d_device *ldev;

	mutex_lock(&lynx3d_debugfs_mutex);
	list_for_each_entry(ldev, &lynx3d_debugfs_devices, debugfs_node) {
		if (ldev == priv) {
			drm_dev_get(&ldev->drm);
			mutex_unlock(&lynx3d_debugfs_mutex);
			return ldev;
		}
	}
	mutex_unlock(&lynx3d_debugfs_mutex);
	pr_warn_ratelimited("lynx3d: debugfs file names %p, not a probed device\n", priv);
	return NULL;
}

static int lynx3d_debugfs_show(struct seq_file *m,
			       void (*dump)(struct lynx3d_device *, struct drm_printer *))
{
	struct drm_debugfs_entry *entry = m->private;
	struct lynx3d_device *ldev = lynx3d_debugfs_get(to_lynx3d_device(entry->dev));
	struct drm_printer p = drm_seq_file_printer(m);
	int idx, ret = -ENODEV;

	if (!ldev)
		return -ENODEV;
	if (drm_dev_enter(&ldev->drm, &idx)) {
		mutex_lock(&ldev->submit_lock);
		dump(ldev, &p);
		mutex_unlock(&ldev->submit_lock);
		drm_dev_exit(idx);
		ret = 0;
	}
	drm_dev_put(&ldev->drm);
	return ret;
}

static int lynx3d_engine_show(struct seq_file *m, void *unused)
{
	return lynx3d_debugfs_show(m, lynx3d_engine_dump);
}

static int lynx3d_regs_show(struct seq_file *m, void *unused)
{
	return lynx3d_debugfs_show(m, lynx3d_regs_dump);
}

/* submit_lock held on success, the X server does not hold the engine */
static int lynx3d_debugfs_lock(struct lynx3d_device *ldev)
{
	int ret;

	for (;;) {
		ret = wait_event_interruptible(ldev->engine_queue,
					       !READ_ONCE(ldev->engine_owner));
		if (ret)
			return ret;
		mutex_lock(&ldev->submit_lock);
		if (!ldev->engine_owner)
			return 0;
		mutex_unlock(&ldev->submit_lock);
	}
}

/* "1": engine reset, queued work drains first */
static ssize_t lynx3d_recover_write(struct file *file, const char __user *ubuf,
				    size_t len, loff_t *offp)
{
	struct lynx3d_device *ldev;
	unsigned int mode;
	int ret, idx;

	ret = kstrtouint_from_user(ubuf, len, 0, &mode);
	if (ret)
		return ret;
	if (mode != 1)
		return -EINVAL;
	ldev = lynx3d_debugfs_get(debugfs_get_aux(file));
	if (!ldev)
		return -ENODEV;
	ret = -ENODEV;
	if (drm_dev_enter(&ldev->drm, &idx)) {
		ret = lynx3d_debugfs_lock(ldev);
		if (!ret) {
			if (!READ_ONCE(ldev->hung))
				lynx3d_wait_idle_locked(ldev);
			ret = lynx3d_engine_ready(ldev) ?:
			      lynx3d_recover_locked(ldev, "debugfs");
			mutex_unlock(&ldev->submit_lock);
		}
		drm_dev_exit(idx);
	}
	drm_dev_put(&ldev->drm);
	return ret ?: len;
}

static const struct file_operations lynx3d_recover_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = lynx3d_recover_write,
	.llseek = noop_llseek,
};

/* "0" / "1": PIO / bus master executor (board probes), queued work drains first */
static ssize_t lynx3d_dma_write(struct file *file, const char __user *ubuf,
				size_t len, loff_t *offp)
{
	struct lynx3d_device *ldev;
	bool on;
	int ret, idx;

	ret = kstrtobool_from_user(ubuf, len, &on);
	if (ret)
		return ret;
	ldev = lynx3d_debugfs_get(debugfs_get_aux(file));
	if (!ldev)
		return -ENODEV;
	ret = -ENODEV;
	if (drm_dev_enter(&ldev->drm, &idx)) {
		ret = lynx3d_debugfs_lock(ldev);
		if (!ret) {
			ret = READ_ONCE(ldev->hung) ? -EIO : lynx3d_wait_idle_locked(ldev);
			if (!ret)
				ret = lynx3d_dma_enable(ldev, on);
			mutex_unlock(&ldev->submit_lock);
		}
		drm_dev_exit(idx);
	}
	drm_dev_put(&ldev->drm);
	return ret ?: len;
}

static const struct file_operations lynx3d_dma_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = lynx3d_dma_write,
	.llseek = noop_llseek,
};

/* Before drm_dev_register, which creates the DRM managed files */
static void lynx3d_debugfs_add(struct lynx3d_device *ldev)
{
	drm_debugfs_add_file(&ldev->drm, "lynx3d_engine", lynx3d_engine_show, NULL);
	drm_debugfs_add_file(&ldev->drm, "lynx3d_regs", lynx3d_regs_show, NULL);
}

/* After drm_dev_register: the directory exists */
static void lynx3d_debugfs_init(struct lynx3d_device *ldev)
{
	struct dentry *root = ldev->drm.debugfs_root, *d;

	mutex_lock(&lynx3d_debugfs_mutex);
	list_add(&ldev->debugfs_node, &lynx3d_debugfs_devices);
	mutex_unlock(&lynx3d_debugfs_mutex);
	if (IS_ERR_OR_NULL(root)) {
		drm_warn(&ldev->drm, "no debugfs directory: %ld\n", PTR_ERR(root));
		return;
	}
	d = debugfs_create_file_aux("lynx3d_recover", 0200, root, NULL, ldev,
				    &lynx3d_recover_fops);
	if (IS_ERR(d))
		drm_warn(&ldev->drm, "debugfs lynx3d_recover not created: %ld\n",
			 PTR_ERR(d));
	else
		ldev->debugfs_recover = d;
	if (!ldev->chip->dma_capable)
		return;
	d = debugfs_create_file_aux("lynx3d_dma", 0200, root, NULL, ldev,
				    &lynx3d_dma_fops);
	if (IS_ERR(d))
		drm_warn(&ldev->drm, "debugfs lynx3d_dma not created: %ld\n", PTR_ERR(d));
	else
		ldev->debugfs_dma = d;
}

/* Before drm_dev_unplug: no handler finds the device afterwards */
static void lynx3d_debugfs_fini(struct lynx3d_device *ldev)
{
	mutex_lock(&lynx3d_debugfs_mutex);
	if (!list_empty(&ldev->debugfs_node))
		list_del_init(&ldev->debugfs_node);
	mutex_unlock(&lynx3d_debugfs_mutex);
	debugfs_remove(ldev->debugfs_recover);
	debugfs_remove(ldev->debugfs_dma);
	ldev->debugfs_recover = NULL;
	ldev->debugfs_dma = NULL;
}
#else
static void lynx3d_debugfs_add(struct lynx3d_device *ldev)
{
}

static void lynx3d_debugfs_init(struct lynx3d_device *ldev)
{
}

static void lynx3d_debugfs_fini(struct lynx3d_device *ldev)
{
}
#endif

/* ================================================================
 * PCI
 */

static int lynx3d_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	const struct lynx3d_chip *chip;
	struct lynx3d_device *ldev;
	resource_size_t bar, len;
	struct drm_device *dev;
	u64 top;
	int ret;

	chip = lynx3d_chip_lookup(pdev->device, pdev->revision);
	if (!chip)
		return -ENODEV;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	ldev = devm_drm_dev_alloc(&pdev->dev, &lynx3d_driver,
				  struct lynx3d_device, drm);
	if (IS_ERR(ldev))
		return PTR_ERR(ldev);
	dev = &ldev->drm;
	pci_set_drvdata(pdev, dev);

	ldev->chip = chip;
	ldev->rev = pdev->revision;
	mutex_init(&ldev->submit_lock);
	spin_lock_init(&ldev->vga_lock);
	init_waitqueue_head(&ldev->engine_queue);
	INIT_LIST_HEAD(&ldev->debugfs_node);
	INIT_LIST_HEAD(&ldev->pins);
	ldev->recover_auto = recover;

	/* One BAR: video memory and the register window (chip table) */
	bar = pci_resource_start(pdev, 0);
	len = pci_resource_len(pdev, 0);
	if (!(pci_resource_flags(pdev, 0) & IORESOURCE_MEM) ||
	    chip->reg_offset + chip->vga_offset + LYNX3D_VGA_PORTS + LYNX3D_VGA_SIZE > len ||
	    chip->reg_offset + LYNX3D_REGS_SIZE > len || chip->fb_offset >= len) {
		drm_err(dev, "BAR 0 of %pa bytes does not hold the %s layout\n",
			&len, chip->name);
		return -ENODEV;
	}
	if (!devm_request_mem_region(&pdev->dev, bar + chip->reg_offset,
				     LYNX3D_REGS_SIZE, "lynx3d-regs"))
		return -EBUSY;
	ldev->regs = devm_ioremap(&pdev->dev, bar + chip->reg_offset, LYNX3D_REGS_SIZE);
	ldev->vga = devm_ioremap(&pdev->dev, bar + chip->reg_offset + chip->vga_offset +
				 LYNX3D_VGA_PORTS, LYNX3D_VGA_SIZE);
	if (!ldev->regs || !ldev->vga)
		return -ENOMEM;
	ldev->fb_base = bar + chip->fb_offset;

	ret = lynx3d_hw_init(ldev, pdev, &top);
	if (ret)
		return ret;
	ldev->tex2 = tex2 && chip->tex2;
	ldev->mc = mc < 0 ? chip->mc : mc > 0;
	if (dma > 0 || (dma < 0 && ldev->dma_vendor)) {
		ret = lynx3d_dma_enable(ldev, true);
		if (ret)
			drm_warn(dev, "no bus master DMA (%d), PIO executor\n", ret);
	}
	ldev->upload_dma = upload_dma;
	if (mc_dma && lynx3d_mmio_alive(ldev))
		lynx3d_mc_dma_enable(ldev, true);
	/* Write combining for buffer mappings, an MTRR without PAT */
	if (devm_arch_io_reserve_memtype_wc(&pdev->dev, ldev->fb_base, ldev->vram_size) ||
	    devm_arch_phys_wc_add(&pdev->dev, ldev->fb_base, ldev->vram_size) < 0)
		drm_info(dev, "no write combining for video memory\n");

	lynx3d_burst_probe(ldev);
	ret = lynx3d_fence_init(ldev);
	if (ret)
		return ret;
	ret = lynx3d_flip_init(ldev);
	if (ret)
		goto err_fence;

	ret = lynx3d_ttm_init(ldev);
	if (ret)
		goto err_fence;
	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, lynx3d_ttm_release, ldev);
	if (ret)
		goto err_fence;

	ret = lynx3d_bo_create(ldev, PAGE_SIZE, LYNX3D_GEM_DOMAIN_VRAM, &ldev->scratch_bo);
	if (ret)
		goto err_fence;
	ret = lynx3d_reserve_console(ldev, top);
	if (ret)
		goto err_scratch;

	lynx3d_debugfs_add(ldev);
	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_reserve;
	lynx3d_debugfs_init(ldev);

	drm_info(dev, "Silicon Motion %s (%04x rev 0x%02x%s), Caps3D 0x%08x%s, %llu KiB video memory at %pa, %s\n",
		 chip->name, chip->pci_id, ldev->rev, chip->tested ? "" : ", untested",
		 ldev->caps3d, caps3d >= 0 ? " (parameter)" : "",
		 (u64)ldev->vram_size >> 10, &ldev->fb_base,
		 lynx3d_mmio_alive(ldev) ? "registers decoded" :
					   "registers not decoded until the X driver sets a mode");
	drm_info(dev, "%s executor (vendor: %s)%s%s%s%s\n",
		 ldev->dma_active ? "bus master DMA" : "PIO",
		 ldev->dma_vendor ? "DMA" : "PIO", ldev->tex2 ? ", texture 2 accepted" : "",
		 ldev->upload_dma && ldev->dma_active ? ", uploads by DMA" : "",
		 ldev->mc ? ", motion compensation" : "", ldev->mc_dma ? " by DMA" : "");
	return 0;

err_reserve:
	lynx3d_reserve_release(ldev);
err_scratch:
	drm_gem_object_put(&ldev->scratch_bo->tbo.base);
err_fence:
	lynx3d_fence_fini(ldev);
	return ret;
}

static void lynx3d_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct lynx3d_device *ldev = to_lynx3d_device(dev);

	lynx3d_debugfs_fini(ldev);
	drm_dev_unplug(dev);
	mutex_lock(&ldev->submit_lock);
	if (!READ_ONCE(ldev->hung) && lynx3d_mmio_alive(ldev))
		lynx3d_wait_idle_locked(ldev);
	lynx3d_flip_restore_locked(ldev);
	lynx3d_dma_enable(ldev, false);
	lynx3d_3d_disable(ldev);
	lynx3d_reserve_release(ldev);
	mutex_unlock(&ldev->submit_lock);
	lynx3d_flip_fini(ldev);
	lynx3d_fence_fini(ldev);
	drm_gem_object_put(&ldev->scratch_bo->tbo.base);
}

static const struct pci_device_id lynx3d_pciidlist[] = {
	{ PCI_DEVICE(LYNX3D_PCI_VENDOR, 0x0820) },	/* Lynx3D */
	{ PCI_DEVICE(LYNX3D_PCI_VENDOR, 0x0720) },	/* Lynx3DM, Lynx3DM+ (rev 0xca) */
	{ }
};
MODULE_DEVICE_TABLE(pci, lynx3d_pciidlist);

static struct pci_driver lynx3d_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = lynx3d_pciidlist,
	.probe = lynx3d_pci_probe,
	.remove = lynx3d_pci_remove,
};

module_pci_driver(lynx3d_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
