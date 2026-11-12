// SPDX-License-Identifier: GPL-2.0
/*
 * Render-only DRM driver for the SiS 310 family 3D engine: SiS 315,
 * 315H, 315PRO/315E, 330 (Xabre), 650/651/M650/740 and 660/661/760.
 * Display is left to the X driver; sisfb claims the same PCI ids, only
 * one of the two can bind.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/debugfs.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/seq_file.h>

#include <drm/drm_debugfs.h>
#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>

#include "sis315_drv.h"

static unsigned int queue_kb = 1024;
module_param(queue_kb, uint, 0444);
MODULE_PARM_DESC(queue_kb, "Command queue size in KiB: 512, 1024 (default), 2048 or 4096");

static unsigned int recover = 1;
module_param(recover, uint, 0444);
MODULE_PARM_DESC(recover, "Reset a hung engine with the vendor engine disable / enable: 0 off, 1 on (default), 2 also with the vendor SR20 steps when the first reset fails");

static bool debug_stall;
module_param(debug_stall, bool, 0444);
MODULE_PARM_DESC(debug_stall, "debugfs sis315_stall queues a stream that stops the engine (default off)");

static int sis315_getparam_ioctl(struct drm_device *dev, void *data,
				 struct drm_file *file_priv)
{
	struct sis315_device *sdev = to_sis315_device(dev);
	struct drm_sis315_getparam *args = data;

	if (args->pad)
		return -EINVAL;

	switch (args->param) {
	case SIS315_PARAM_PCI_ID:
		args->value = sdev->chip->pci_id;
		break;
	case SIS315_PARAM_PCI_REV:
		args->value = sdev->rev;
		break;
	case SIS315_PARAM_HOST_ID:
		args->value = sdev->host_id;
		break;
	case SIS315_PARAM_FAMILY:
		args->value = sdev->chip->family;
		break;
	case SIS315_PARAM_CHIP:
		args->value = sdev->chip->chip;
		break;
	case SIS315_PARAM_3D:
		args->value = sis315_has_3d(sdev);
		break;
	case SIS315_PARAM_TESTED:
		args->value = sdev->chip->tested;
		break;
	case SIS315_PARAM_VRAM_SIZE:
		args->value = sdev->vram_size;
		break;
	case SIS315_PARAM_VRAM_AVAIL:
		mutex_lock(&sdev->submit_lock);
		args->value = sdev->qoffset -
			(sdev->reserve_bo ? sdev->reserve_bo->tbo.base.size : 0) -
			(sdev->reserve_top_bo ?
			 sdev->reserve_top_bo->tbo.base.size : 0);
		mutex_unlock(&sdev->submit_lock);
		break;
	case SIS315_PARAM_QUEUE_OFFSET:
		args->value = sdev->qoffset;
		break;
	case SIS315_PARAM_QUEUE_SIZE:
		args->value = sdev->qsize;
		break;
	case SIS315_PARAM_MAX_SUBMIT:
		args->value = sdev->qsize / 4;
		break;
	case SIS315_PARAM_FLIP:
		args->value = sdev->flip != NULL;
		break;
	case SIS315_PARAM_COARSE_Z:
		args->value = sdev->fam && sdev->fam->coarse_z;
		break;
	case SIS315_PARAM_VBUF:
		args->value = sdev->fam && sdev->fam->vbuf;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct drm_ioctl_desc sis315_ioctls[] = {
	DRM_IOCTL_DEF_DRV(SIS315_GETPARAM, sis315_getparam_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SIS315_GEM_CREATE, sis315_gem_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SIS315_GEM_MMAP, sis315_gem_mmap_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SIS315_GEM_WAIT, sis315_gem_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SIS315_SUBMIT, sis315_submit_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SIS315_WAIT, sis315_wait_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(SIS315_FB_RESERVE, sis315_fb_reserve_ioctl, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(SIS315_ENGINE, sis315_engine_ioctl, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(SIS315_SCANOUT, sis315_scanout_ioctl, DRM_MASTER),
};

static int sis315_open(struct drm_device *dev, struct drm_file *file_priv)
{
	return sis315_submit_open(file_priv);
}

static void sis315_postclose(struct drm_device *dev, struct drm_file *file_priv)
{
	struct sis315_device *sdev = to_sis315_device(dev);

	sis315_engine_file_close(sdev, file_priv);
	sis315_flip_file_close(sdev, file_priv);
	sis315_reserve_file_close(sdev, file_priv);
	sis315_submit_close(file_priv);
}

DEFINE_DRM_GEM_FOPS(sis315_driver_fops);

static const struct drm_driver sis315_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.open = sis315_open,
	.postclose = sis315_postclose,
	.ioctls = sis315_ioctls,
	.num_ioctls = ARRAY_SIZE(sis315_ioctls),
	.fops = &sis315_driver_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

/* The SiS north bridge of the IGPs, like sisfb_get_northbridge() */
static u16 sis315_host_id(struct pci_dev *pdev)
{
	static const u16 ids[] = { 0x0650, 0x0651, 0x0740, 0x0661, 0x0741,
				   0x0660, 0x0760, 0x0761 };
	struct pci_dev *host;
	unsigned int i;

	if (pdev->device != 0x6325 && pdev->device != 0x6330)
		return 0;
	for (i = 0; i < ARRAY_SIZE(ids); i++) {
		host = pci_get_device(PCI_VENDOR_ID_SI, ids[i], NULL);
		if (host) {
			pci_dev_put(host);
			return ids[i];
		}
	}
	return 0;
}

/* Video memory size, sisfb_get_dram_size() */
static resource_size_t sis315_probe_vram(struct sis315_device *sdev)
{
	resource_size_t size = 0;
	u8 reg;

	switch (sdev->chip->vram) {
	case SIS315_VRAM_SR14_315:
		reg = sis315_sr_read(sdev, SIS315_SR_DRAM_SIZE);
		size = (resource_size_t)SZ_1M << ((reg & 0xf0) >> 4);
		switch ((reg >> 2) & 0x03) {
		case 0x01:
		case 0x03:
			size <<= 1;
			break;
		case 0x02:
			size += size / 2;
			break;
		}
		break;
	case SIS315_VRAM_SR14_330:
		reg = sis315_sr_read(sdev, SIS315_SR_DRAM_SIZE);
		size = (resource_size_t)SZ_1M << ((reg & 0xf0) >> 4);
		if (reg & 0x0c)
			size <<= 1;
		break;
	case SIS315_VRAM_SR14_650:
		reg = sis315_sr_read(sdev, SIS315_SR_DRAM_SIZE);
		size = (resource_size_t)(((reg & 0x3f) + 1) << 2) * SZ_1M;
		break;
	case SIS315_VRAM_CR79:
		reg = sis315_cr_read(sdev, SIS315_CR_UMA);
		size = (resource_size_t)SZ_1M << ((reg & 0xf0) >> 4);
		break;
	case SIS315_VRAM_CR79_LFB:
		reg = (sis315_cr_read(sdev, SIS315_CR_UMA) & 0xf0) >> 4;
		if (reg)
			size = (resource_size_t)SZ_1M << reg;
		reg = sis315_cr_read(sdev, SIS315_CR_LFB) & 0x30;
		if (reg)
			size += reg == 0x10 ? SZ_32M : SZ_64M;
		break;
	}
	return size;
}

static int sis315_hw_init(struct sis315_device *sdev, struct pci_dev *pdev)
{
	u8 lock;

	lock = sis315_unlock(sdev);
	if (sis315_sr_read(sdev, SIS315_SR_PASSWORD) != SIS315_SR_UNLOCKED) {
		drm_err(&sdev->drm, "relocated I/O ports not usable\n");
		return -ENODEV;
	}
	sdev->vram_size = min_t(resource_size_t, sis315_probe_vram(sdev),
				pci_resource_len(pdev, 0));
	sis315_relock(sdev, lock);
	return 0;
}

static void sis315_ttm_release(struct drm_device *dev, void *data)
{
	sis315_ttm_fini(data);
}

#ifdef CONFIG_DEBUG_FS
/*
 * sis315_engine is a DRM managed file (drm_debugfs_add_file), the write
 * files carry the device as debugfs aux and are removed before the
 * unplug.  Handlers only use a device found in this list, with a device
 * reference held.
 */
static LIST_HEAD(sis315_debugfs_devices);
static DEFINE_MUTEX(sis315_debugfs_mutex);

static struct sis315_device *sis315_debugfs_get(void *priv)
{
	struct sis315_device *sdev;

	mutex_lock(&sis315_debugfs_mutex);
	list_for_each_entry(sdev, &sis315_debugfs_devices, debugfs_node) {
		if (sdev == priv) {
			drm_dev_get(&sdev->drm);
			mutex_unlock(&sis315_debugfs_mutex);
			return sdev;
		}
	}
	mutex_unlock(&sis315_debugfs_mutex);
	pr_warn_ratelimited("sis315: debugfs file names %px, not a probed device\n", priv);
	return NULL;
}

/* DRM managed show file: the entry names the device */
static int sis315_engine_show(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;
	struct sis315_device *sdev = sis315_debugfs_get(to_sis315_device(entry->dev));
	struct drm_printer p = drm_seq_file_printer(m);
	int idx, ret = -ENODEV;

	if (!sdev)
		return -ENODEV;
	if (drm_dev_enter(&sdev->drm, &idx)) {
		sis315_engine_dump(sdev, &p);
		drm_dev_exit(idx);
		ret = 0;
	}
	drm_dev_put(&sdev->drm);
	return ret;
}

/* submit_lock held on success, the X server does not own the queue */
static int sis315_debugfs_lock(struct sis315_device *sdev)
{
	int ret;

	for (;;) {
		ret = wait_event_interruptible(sdev->engine_queue,
					       !READ_ONCE(sdev->engine_owner));
		if (ret)
			return ret;
		mutex_lock(&sdev->submit_lock);
		if (!sdev->engine_owner)
			return 0;
		mutex_unlock(&sdev->submit_lock);
	}
}

/* "1": engine reset, "2": with the vendor SR20 steps; queued work drains first */
static ssize_t sis315_recover_write(struct file *file, const char __user *ubuf,
				    size_t len, loff_t *offp)
{
	struct sis315_device *sdev;
	unsigned int mode;
	int ret, idx;

	ret = kstrtouint_from_user(ubuf, len, 0, &mode);
	if (ret)
		return ret;
	if (mode != 1 && mode != 2)
		return -EINVAL;
	sdev = sis315_debugfs_get(debugfs_get_aux(file));
	if (!sdev)
		return -ENODEV;
	ret = -ENODEV;
	if (drm_dev_enter(&sdev->drm, &idx)) {
		ret = sis315_debugfs_lock(sdev);
		if (!ret) {
			if (!READ_ONCE(sdev->hung))
				sis315_wait_idle_locked(sdev);
			ret = sis315_recover_locked(sdev, mode == 2, "debugfs");
			mutex_unlock(&sdev->submit_lock);
		}
		drm_dev_exit(idx);
	}
	drm_dev_put(&sdev->drm);
	return ret ?: len;
}

static const struct file_operations sis315_recover_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = sis315_recover_write,
	.llseek = noop_llseek,
};

static ssize_t sis315_stall_write(struct file *file, const char __user *ubuf,
				  size_t len, loff_t *offp)
{
	struct sis315_device *sdev;
	bool on;
	int ret, idx;

	ret = kstrtobool_from_user(ubuf, len, &on);
	if (ret || !on)
		return ret ?: len;
	sdev = sis315_debugfs_get(debugfs_get_aux(file));
	if (!sdev)
		return -ENODEV;
	ret = -ENODEV;
	if (drm_dev_enter(&sdev->drm, &idx)) {
		ret = sis315_debugfs_lock(sdev);
		if (!ret) {
			ret = sis315_stall_test_locked(sdev);
			mutex_unlock(&sdev->submit_lock);
		}
		drm_dev_exit(idx);
	}
	drm_dev_put(&sdev->drm);
	return ret ?: len;
}

static const struct file_operations sis315_stall_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = sis315_stall_write,
	.llseek = noop_llseek,
};

/* Write files carry the device as aux, read back with debugfs_get_aux() */
static struct dentry *sis315_debugfs_file(struct sis315_device *sdev,
					  const char *name,
					  const struct file_operations *fops)
{
	struct dentry *d = debugfs_create_file_aux(name, 0200, sdev->drm.debugfs_root,
						   NULL, sdev, fops);

	if (IS_ERR(d)) {
		drm_warn(&sdev->drm, "debugfs %s not created: %ld\n", name,
			 PTR_ERR(d));
		return NULL;
	}
	return d;
}

/* Before drm_dev_register, which creates the DRM managed files */
static void sis315_debugfs_add(struct sis315_device *sdev)
{
	drm_debugfs_add_file(&sdev->drm, "sis315_engine", sis315_engine_show, NULL);
}

/* After drm_dev_register: the directory exists */
static void sis315_debugfs_init(struct sis315_device *sdev)
{
	struct dentry *root = sdev->drm.debugfs_root;

	mutex_lock(&sis315_debugfs_mutex);
	list_add(&sdev->debugfs_node, &sis315_debugfs_devices);
	mutex_unlock(&sis315_debugfs_mutex);
	if (IS_ERR_OR_NULL(root)) {
		drm_warn(&sdev->drm, "no debugfs directory: %ld\n", PTR_ERR(root));
		return;
	}
	drm_info(&sdev->drm, "debugfs %pd, device %px\n", root, sdev);

	sdev->debugfs_recover = sis315_debugfs_file(sdev, "sis315_recover",
						    &sis315_recover_fops);
	if (debug_stall && sis315_has_3d(sdev))
		sdev->debugfs_stall = sis315_debugfs_file(sdev, "sis315_stall",
							  &sis315_stall_fops);
}

/* Before drm_dev_unplug: no handler finds the device afterwards */
static void sis315_debugfs_fini(struct sis315_device *sdev)
{
	mutex_lock(&sis315_debugfs_mutex);
	if (!list_empty(&sdev->debugfs_node))
		list_del_init(&sdev->debugfs_node);
	mutex_unlock(&sis315_debugfs_mutex);
	debugfs_remove(sdev->debugfs_stall);
	debugfs_remove(sdev->debugfs_recover);
	sdev->debugfs_stall = NULL;
	sdev->debugfs_recover = NULL;
}
#else
static void sis315_debugfs_add(struct sis315_device *sdev)
{
}

static void sis315_debugfs_init(struct sis315_device *sdev)
{
}

static void sis315_debugfs_fini(struct sis315_device *sdev)
{
}
#endif

static int sis315_pci_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct sis315_device *sdev;
	struct drm_device *dev;
	u16 host_id;
	int ret;

	if (queue_kb != 512 && queue_kb != 1024 && queue_kb != 2048 &&
	    queue_kb != 4096)
		return -EINVAL;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	sdev = devm_drm_dev_alloc(&pdev->dev, &sis315_driver,
				  struct sis315_device, drm);
	if (IS_ERR(sdev))
		return PTR_ERR(sdev);
	dev = &sdev->drm;
	pci_set_drvdata(pdev, dev);

	host_id = sis315_host_id(pdev);
	sdev->chip = sis315_chip_lookup(pdev->device, host_id);
	if (!sdev->chip)
		return -ENODEV;
	sdev->host_id = host_id;
	sdev->rev = pdev->revision;
	mutex_init(&sdev->submit_lock);
	init_waitqueue_head(&sdev->engine_queue);
	INIT_LIST_HEAD(&sdev->debugfs_node);
	sdev->recover_auto = min(recover, 2u);

	pci_set_master(pdev);

	/* BAR 0 frame buffer, BAR 1 registers, BAR 2 relocated VGA I/O */
	sdev->mmio = pcim_iomap_region(pdev, 1, "sis315-mmio");
	if (IS_ERR(sdev->mmio))
		return PTR_ERR(sdev->mmio);
	sdev->relio = pcim_iomap(pdev, 2, 0);
	if (!sdev->relio)
		return -ENODEV;
	sdev->fb_base = pci_resource_start(pdev, 0);
	/* Write combining for queue and buffer mappings, an MTRR without PAT */
	if (devm_arch_io_reserve_memtype_wc(&pdev->dev, sdev->fb_base,
					    pci_resource_len(pdev, 0)) ||
	    devm_arch_phys_wc_add(&pdev->dev, sdev->fb_base,
				  pci_resource_len(pdev, 0)) < 0)
		drm_info(dev, "no write combining for video memory\n");

	ret = sis315_hw_init(sdev, pdev);
	if (ret)
		return ret;
	sdev->qsize = queue_kb * SZ_1K;
	if (sdev->vram_size < 4 * (resource_size_t)sdev->qsize) {
		drm_err(dev, "unusable video memory size %pa\n", &sdev->vram_size);
		return -ENODEV;
	}

	ret = sis315_family_init(sdev);
	if (ret)
		return ret;
	ret = sis315_flip_init(sdev);
	if (ret)
		return ret;

	ret = sis315_ttm_init(sdev);
	if (ret)
		return ret;
	/* Buffer objects may outlive the device until the last file closes */
	ret = drmm_add_action_or_reset(dev, sis315_ttm_release, sdev);
	if (ret)
		return ret;

	ret = sis315_queue_init(sdev);
	if (ret)
		goto err_queue;

	ret = sis315_bo_create_pinned(sdev, sdev->qoffset, sdev->qsize,
				      &sdev->queue_bo);
	if (ret)
		goto err_queue;
	ret = sis315_bo_create(sdev, PAGE_SIZE, SIS315_GEM_DOMAIN_VRAM,
			       &sdev->scratch_bo);
	if (ret)
		goto err_queue_bo;

	ret = sis315_reserve_console(sdev);
	if (ret)
		goto err_scratch;

	sis315_debugfs_add(sdev);
	ret = drm_dev_register(dev, 0);
	if (ret)
		goto err_reserve;
	sis315_debugfs_init(sdev);

	drm_info(dev, "SiS %s (family 0x%x, chip 0x%x%s), %llu KiB video memory, %u KiB queue, %s\n",
		 sdev->chip->name, sdev->chip->family, sdev->chip->chip,
		 sdev->chip->tested ? "" : ", untested",
		 (u64)sdev->vram_size >> 10, sdev->qsize >> 10,
		 sis315_has_3d(sdev) ? "3D" : "2D only, no vendor 3D path");
	return 0;

err_reserve:
	sis315_reserve_release(sdev);
err_scratch:
	drm_gem_object_put(&sdev->scratch_bo->tbo.base);
err_queue_bo:
	sis315_bo_put(sdev->queue_bo);
err_queue:
	sis315_queue_fini(sdev);
	return ret;
}

static void sis315_pci_remove(struct pci_dev *pdev)
{
	struct drm_device *dev = pci_get_drvdata(pdev);
	struct sis315_device *sdev = to_sis315_device(dev);

	sis315_debugfs_fini(sdev);
	drm_dev_unplug(dev);
	mutex_lock(&sdev->submit_lock);
	sis315_wait_idle_locked(sdev);
	sis315_flip_restore_locked(sdev);
	sis315_reserve_release(sdev);
	mutex_unlock(&sdev->submit_lock);
	sis315_flip_fini(sdev);
	sis315_queue_fini(sdev);
	drm_gem_object_put(&sdev->scratch_bo->tbo.base);
	sis315_bo_put(sdev->queue_bo);
}

static const struct pci_device_id sis315_pciidlist[] = {
	{ PCI_VDEVICE(SI, 0x0310) },	/* 315H */
	{ PCI_VDEVICE(SI, 0x0315) },	/* 315 */
	{ PCI_VDEVICE(SI, 0x0325) },	/* 315PRO, 315E */
	{ PCI_VDEVICE(SI, 0x0330) },	/* 330 (Xabre) */
	{ PCI_VDEVICE(SI, 0x6325) },	/* 650/651/M650/740 */
	{ PCI_VDEVICE(SI, 0x6330) },	/* 660/661/741/760/761 */
	{ }
};
MODULE_DEVICE_TABLE(pci, sis315_pciidlist);

static struct pci_driver sis315_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = sis315_pciidlist,
	.probe = sis315_pci_probe,
	.remove = sis315_pci_remove,
};

module_pci_driver(sis315_pci_driver);

MODULE_AUTHOR(DRIVER_AUTHOR);
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
