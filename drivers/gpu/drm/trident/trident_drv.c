// SPDX-License-Identifier: GPL-2.0-only
/*
 * Trident 3DImage 9750/9850 render-only DRM driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * No KMS: modesetting is left to the UMS DDX (xf86-video-trident).  This
 * driver owns VRAM (BAR0), exposes a render node, and submits graphics-engine
 * command streams through the MMIO command FIFO (the non-AGP direct path).
 * The graphics engine and the relocated VGA registers share BAR1; see
 * docs/trident-3d/ for the reverse-engineering behind the register use.
 */
#include <linux/delay.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/pci.h>

#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>

#include <uapi/drm/trident_drm.h>

#include "trident_drv.h"

/* ---- VGA extension register access (relocated into the BAR1 window) ---- */

u8 trident_vga_rd(struct trident_device *tdev, u16 port)
{
	return ioread8(tdev->mmio + port);
}

void trident_vga_wr(struct trident_device *tdev, u16 port, u8 val)
{
	iowrite8(val, tdev->mmio + port);
}

u8 trident_sr_rd(struct trident_device *tdev, u8 idx)
{
	trident_vga_wr(tdev, 0x3C4, idx);
	return trident_vga_rd(tdev, 0x3C5);
}

void trident_sr_wr(struct trident_device *tdev, u8 idx, u8 val)
{
	trident_vga_wr(tdev, 0x3C4, idx);
	trident_vga_wr(tdev, 0x3C5, val);
}

/* ---- engine ---- */

int trident_engine_idle(struct trident_device *tdev, long timeout_us)
{
	long t = timeout_us;

	while (tr_rd(tdev, TGE_STATUS) & TGE_STATUS_BUSY_MASK) {
		if (t-- <= 0)
			return -ETIMEDOUT;
		udelay(1);
	}
	return 0;
}

static int trident_fifo_wait(struct trident_device *tdev, long timeout_us)
{
	long t = timeout_us;

	while (tr_rd(tdev, TGE_STATUS) & TGE_STATUS_FIFO_FULL) {
		if (t-- <= 0)
			return -ETIMEDOUT;
		udelay(1);
	}
	return 0;
}

/*
 * Recover a wedged engine.  RE 2D-NOTES §3 (inferred from tridentfb + the 3D
 * notes, verify on hw): the 0xF0000000 init opcode re-initialises the GE.
 * Issued on a submit timeout so a bad command stream recovers rather than
 * leaving the engine stuck for every later submit.
 */
static void trident_engine_reset(struct trident_device *tdev)
{
	tr_wr(tdev, TGE_CMD, TGE_OP_INIT);
	trident_engine_idle(tdev, 100000);
}

/* ---- VRAM detection (CRTC SPR index 0x1F low nibble) ---- */

static resource_size_t trident_detect_vram(struct trident_device *tdev)
{
	u8 code;

	/* unlock the Trident extension registers before reading SPR */
	trident_sr_wr(tdev, TVGA_SR_NEWMODE, 0xC0 | trident_sr_rd(tdev, TVGA_SR_NEWMODE));
	code = trident_sr_rd(tdev, TVGA_SR_MEMSIZE) & 0x0F;

	switch (code) {
	case TVGA_MEMSIZE_512K: return 512 * 1024;
	case TVGA_MEMSIZE_1M:   return 1 << 20;
	case TVGA_MEMSIZE_2M:   return 2 << 20;
	case TVGA_MEMSIZE_4M:   return 4 << 20;
	case TVGA_MEMSIZE_8M:   return 8 << 20;
	default:                return 4 << 20;	/* conservative default */
	}
}

/* ---- GEM (VRAM-backed) ---- */

static void trident_bo_free(struct drm_gem_object *obj)
{
	struct trident_bo *bo = to_trident_bo(obj);
	struct trident_device *tdev = to_trident(obj->dev);

	mutex_lock(&tdev->vram_lock);
	if (drm_mm_node_allocated(&bo->vram))
		drm_mm_remove_node(&bo->vram);
	mutex_unlock(&tdev->vram_lock);

	drm_gem_object_release(obj);
	kfree(bo);
}

static const struct vm_operations_struct trident_gem_vm_ops;

static int trident_gem_mmap(struct drm_gem_object *obj, struct vm_area_struct *vma)
{
	/* VRAM is device memory: write-combined PFN mapping, no struct page */
	vm_flags_set(vma, VM_IO | VM_PFNMAP | VM_DONTEXPAND | VM_DONTDUMP);
	vma->vm_page_prot = pgprot_writecombine(vm_get_page_prot(vma->vm_flags));
	vma->vm_ops = &trident_gem_vm_ops;
	return 0;
}

static const struct drm_gem_object_funcs trident_gem_funcs = {
	.free = trident_bo_free,
	.mmap = trident_gem_mmap,
	.vm_ops = &trident_gem_vm_ops,
};

struct trident_bo *trident_bo_create(struct trident_device *tdev, u64 size,
				     u32 align, u32 domain)
{
	struct trident_bo *bo;
	int ret;

	/* VRAM only for now; GART/AGP is a later optimisation */
	if (domain != TRIDENT_GEM_DOMAIN_VRAM)
		return ERR_PTR(-EINVAL);

	size = PAGE_ALIGN(size);
	if (!size)
		return ERR_PTR(-EINVAL);

	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return ERR_PTR(-ENOMEM);

	bo->base.funcs = &trident_gem_funcs;
	drm_gem_private_object_init(&tdev->drm, &bo->base, size);

	mutex_lock(&tdev->vram_lock);
	ret = drm_mm_insert_node_generic(&tdev->vram_mm, &bo->vram, size,
					 align ? align : PAGE_SIZE, 0, 0);
	mutex_unlock(&tdev->vram_lock);
	if (ret) {
		drm_gem_object_release(&bo->base);
		kfree(bo);
		return ERR_PTR(ret);
	}
	return bo;
}

static vm_fault_t trident_gem_fault(struct vm_fault *vmf)
{
	struct vm_area_struct *vma = vmf->vma;
	struct drm_gem_object *obj = vma->vm_private_data;
	struct trident_bo *bo = to_trident_bo(obj);
	struct trident_device *tdev = to_trident(obj->dev);
	unsigned long pfn_base = (tdev->vram_base + bo->vram.start) >> PAGE_SHIFT;
	unsigned long off = (vmf->address - vma->vm_start) >> PAGE_SHIFT;

	return vmf_insert_pfn(vma, vmf->address, pfn_base + off);
}

static const struct vm_operations_struct trident_gem_vm_ops = {
	.fault = trident_gem_fault,
	.open = drm_gem_vm_open,
	.close = drm_gem_vm_close,
};

/* ---- dumb buffers (so the DDX can allocate scanout/DRI2 buffers) ---- */

int trident_gem_dumb_create(struct drm_file *file, struct drm_device *dev,
			    struct drm_mode_create_dumb *args)
{
	struct trident_device *tdev = to_trident(dev);
	struct trident_bo *bo;
	u32 handle;
	int ret;

	args->pitch = ALIGN(args->width * DIV_ROUND_UP(args->bpp, 8), 8);
	args->size = PAGE_ALIGN(args->pitch * args->height);

	bo = trident_bo_create(tdev, args->size, PAGE_SIZE, TRIDENT_GEM_DOMAIN_VRAM);
	if (IS_ERR(bo))
		return PTR_ERR(bo);

	ret = drm_gem_handle_create(file, &bo->base, &handle);
	drm_gem_object_put(&bo->base);
	if (ret)
		return ret;

	args->handle = handle;
	return 0;
}

/* ---- ioctls ---- */

static int trident_ioctl_gem_new(struct drm_device *dev, void *data,
				 struct drm_file *file)
{
	struct trident_device *tdev = to_trident(dev);
	struct drm_trident_gem_new *args = data;
	struct trident_bo *bo;
	u32 handle;
	int ret;

	bo = trident_bo_create(tdev, args->size, args->align, args->domain);
	if (IS_ERR(bo))
		return PTR_ERR(bo);

	ret = drm_gem_handle_create(file, &bo->base, &handle);
	if (ret) {
		drm_gem_object_put(&bo->base);
		return ret;
	}
	args->handle = handle;
	args->gpu_addr = bo->vram.start;
	drm_gem_object_put(&bo->base);
	return 0;
}

static int trident_ioctl_gem_mmap(struct drm_device *dev, void *data,
				  struct drm_file *file)
{
	struct drm_trident_gem_mmap *args = data;
	struct drm_gem_object *obj;
	int ret;

	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;

	ret = drm_gem_create_mmap_offset(obj);
	if (!ret)
		args->offset = drm_vma_node_offset_addr(&obj->vma_node);

	drm_gem_object_put(obj);
	return ret;
}

static int trident_ioctl_gem_info(struct drm_device *dev, void *data,
				  struct drm_file *file)
{
	struct drm_trident_gem_info *args = data;
	struct drm_gem_object *obj;
	struct trident_bo *bo;

	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;
	bo = to_trident_bo(obj);
	args->size = obj->size;
	args->gpu_addr = bo->vram.start;
	drm_gem_object_put(obj);
	return 0;
}

/*
 * Synchronous bring-up submit: replay the {reg,val} record stream from the
 * command BO to the MMIO FIFO, then wait for engine idle and bump the fence.
 * No interrupts/async yet (the chip has no usable engine IRQ; RE says idle is
 * polled via TGE_STATUS).  A later AGP pushbuffer path can supersede this.
 */
static int trident_ioctl_submit(struct drm_device *dev, void *data,
				struct drm_file *file)
{
	struct trident_device *tdev = to_trident(dev);
	struct drm_trident_submit *args = data;
	struct drm_gem_object *obj;
	struct trident_bo *bo;
	void __iomem *cmd;
	u32 i;
	int ret = 0;

	if (!args->nr_records)
		return -EINVAL;

	obj = drm_gem_object_lookup(file, args->cmd_handle);
	if (!obj)
		return -ENOENT;
	bo = to_trident_bo(obj);

	if ((u64)args->nr_records * 8 > obj->size) {
		drm_gem_object_put(obj);
		return -EINVAL;
	}

	/* CPU view of the command BO in VRAM (BAR0 WC mapping) */
	cmd = tdev->mmio_vram + bo->vram.start;

	mutex_lock(&tdev->fifo_lock);
	for (i = 0; i < args->nr_records; i++) {
		u32 reg = ioread32(cmd + i * 8 + 0) & 0xFFFF;
		u32 val = ioread32(cmd + i * 8 + 4);

		if (reg < TGE_BASE || reg > TGE_STATUS2) { /* clamp to GE block */
			ret = -EINVAL;
			break;
		}
		ret = trident_fifo_wait(tdev, 100000);
		if (ret)
			break;
		tr_wr(tdev, reg, val);
	}
	if (!ret)
		ret = trident_engine_idle(tdev, 1000000);
	if (ret == -ETIMEDOUT)
		trident_engine_reset(tdev);	/* recover the wedged engine */
	if (!ret)
		args->fence = ++tdev->fence_seqno;
	mutex_unlock(&tdev->fifo_lock);

	drm_gem_object_put(obj);
	return ret;
}

static int trident_ioctl_wait(struct drm_device *dev, void *data,
			      struct drm_file *file)
{
	/* submit is synchronous, so the fence is already signalled */
	return 0;
}

const struct drm_ioctl_desc trident_ioctls[] = {
	DRM_IOCTL_DEF_DRV(TRIDENT_GEM_NEW, trident_ioctl_gem_new, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TRIDENT_GEM_MMAP, trident_ioctl_gem_mmap, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TRIDENT_GEM_INFO, trident_ioctl_gem_info, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TRIDENT_SUBMIT, trident_ioctl_submit, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TRIDENT_WAIT, trident_ioctl_wait, DRM_RENDER_ALLOW),
};
const int trident_num_ioctls = ARRAY_SIZE(trident_ioctls);

/* ---- driver ---- */

DEFINE_DRM_GEM_FOPS(trident_fops);

static const struct drm_driver trident_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER,
	.fops = &trident_fops,
	.ioctls = trident_ioctls,
	.num_ioctls = ARRAY_SIZE(trident_ioctls),
	.dumb_create = trident_gem_dumb_create,
	.name = "trident",
	.desc = "Trident 3DImage 9750/9850 (render-only)",
	.major = 0,
	.minor = 1,
};

static int trident_pci_probe(struct pci_dev *pdev,
			     const struct pci_device_id *ent)
{
	struct trident_device *tdev;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;
	pci_set_master(pdev);

	tdev = devm_drm_dev_alloc(&pdev->dev, &trident_drm_driver,
				  struct trident_device, drm);
	if (IS_ERR(tdev))
		return PTR_ERR(tdev);

	tdev->pdev = pdev;
	pci_set_drvdata(pdev, tdev);
	mutex_init(&tdev->vram_lock);
	mutex_init(&tdev->fifo_lock);

	/* BAR1 = MMIO (VGA + graphics engine) */
	tdev->mmio = pcim_iomap(pdev, 1, 0);
	if (!tdev->mmio)
		return -ENOMEM;

	/* BAR0 = linear framebuffer / VRAM */
	tdev->vram_base = pci_resource_start(pdev, 0);
	tdev->vram_size = trident_detect_vram(tdev);
	if (tdev->vram_size > pci_resource_len(pdev, 0))
		tdev->vram_size = pci_resource_len(pdev, 0);

	tdev->mmio_vram = devm_ioremap_wc(&pdev->dev, tdev->vram_base,
					  tdev->vram_size);
	if (!tdev->mmio_vram)
		return -ENOMEM;

	/*
	 * Reserve nothing by default: on a UMS/DDX setup the DDX owns scanout
	 * and coordinates placement; render-only bring-up allocates from all of
	 * VRAM.  A scanout carve-out can be added once the DDX reports it.
	 */
	drm_mm_init(&tdev->vram_mm, 0, tdev->vram_size);

	ret = drm_dev_register(&tdev->drm, 0);
	if (ret) {
		drm_mm_takedown(&tdev->vram_mm);
		return ret;
	}

	drm_info(&tdev->drm, "Trident 3DImage: %lluMiB VRAM @ %pa, regs BAR1\n",
		 (u64)tdev->vram_size >> 20, &tdev->vram_base);
	return 0;
}

static void trident_pci_remove(struct pci_dev *pdev)
{
	struct trident_device *tdev = pci_get_drvdata(pdev);

	drm_dev_unregister(&tdev->drm);
	drm_mm_takedown(&tdev->vram_mm);
}

static const struct pci_device_id trident_pci_ids[] = {
	{ PCI_DEVICE(TRIDENT_PCI_VENDOR, TRIDENT_DEV_IMAGE975) },
	{ PCI_DEVICE(TRIDENT_PCI_VENDOR, TRIDENT_DEV_IMAGE985) },
	{}
};
MODULE_DEVICE_TABLE(pci, trident_pci_ids);

static struct pci_driver trident_pci_driver = {
	.name = "trident",
	.id_table = trident_pci_ids,
	.probe = trident_pci_probe,
	.remove = trident_pci_remove,
};
module_pci_driver(trident_pci_driver);

MODULE_AUTHOR("René Rebe <rene@exactco.de>");
MODULE_DESCRIPTION("Trident 3DImage 9750/9850 render-only DRM driver");
MODULE_LICENSE("GPL");
