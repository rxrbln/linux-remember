// SPDX-License-Identifier: GPL-2.0
/*
 * Physically contiguous buffer objects of the PowerVR PCX1 / PCX2 render
 * driver: parameter buffers (TLB space), render targets in system memory,
 * and PRIME imported render targets (the display card's VRAM).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/log2.h>
#include <linux/slab.h>

#include <drm/drm_prime.h>

#include "pcx_drv.h"

#define PCX_CONTIG_MAX		(64u << 20)

static void pcx_cbo_free(struct drm_gem_object *gem)
{
	struct pcx_cbo *cbo = to_pcx_cbo(gem);

	if (drm_gem_is_imported(gem))
		drm_prime_gem_destroy(gem, cbo->sgt);
	else if (cbo->param)
		pcx_param_free(gem->dev->dev, cbo->param);
	else if (cbo->vaddr)
		dma_free_wc(gem->dev->dev, cbo->alloc, cbo->vaddr, cbo->dma);
	drm_gem_object_release(gem);
	kfree(cbo);
}

static vm_fault_t pcx_cbo_fault(struct vm_fault *vmf)
{
	struct drm_gem_object *gem = vmf->vma->vm_private_data;

	return pcx_param_fault(to_pcx_cbo(gem)->param, vmf->pgoff, vmf);
}

static const struct vm_operations_struct pcx_param_vm_ops = {
	.fault = pcx_cbo_fault,
	.open = drm_gem_vm_open,
	.close = drm_gem_vm_close,
};

/*
 * PARAM: the plane area page by page (cached; the kick syncs the chunks
 * for the device), the region area stays the kernel's.  CONTIG: the
 * buffer, write combined.
 */
static int pcx_cbo_mmap(struct drm_gem_object *gem, struct vm_area_struct *vma)
{
	struct pcx_cbo *cbo = to_pcx_cbo(gem);

	vma->vm_pgoff -= drm_vma_node_start(&gem->vma_node);
	if (cbo->param) {
		vma->vm_ops = &pcx_param_vm_ops;
		vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
		return 0;
	}
	if (!cbo->vaddr)
		return -EINVAL;
	vm_flags_mod(vma, VM_DONTDUMP | VM_DONTEXPAND, VM_PFNMAP);
	return dma_mmap_wc(gem->dev->dev, vma, cbo->vaddr, cbo->dma, cbo->user_size);
}

static const struct vm_operations_struct pcx_cbo_vm_ops = {
	.open = drm_gem_vm_open,
	.close = drm_gem_vm_close,
};

static const struct drm_gem_object_funcs pcx_cbo_funcs = {
	.free = pcx_cbo_free,
	.mmap = pcx_cbo_mmap,
	.vm_ops = &pcx_cbo_vm_ops,
};

bool pcx_gem_is_cbo(struct drm_gem_object *gem)
{
	return gem->funcs == &pcx_cbo_funcs;
}

static struct pcx_cbo *pcx_cbo_alloc(struct drm_device *dev, size_t size)
{
	struct pcx_cbo *cbo = kzalloc_obj(*cbo);

	if (!cbo)
		return ERR_PTR(-ENOMEM);
	cbo->base.funcs = &pcx_cbo_funcs;
	drm_gem_private_object_init(dev, &cbo->base, size);
	return cbo;
}

/*
 * PARAM: size bytes of planes + region_size bytes of region area in 16 KB
 * chunks (pcx_param.c); CONTIG: one contiguous allocation (SOFADDR is a
 * linear address)
 */
int pcx_cbo_create(struct pcx_device *ldev, u32 domain, u64 size, u32 region_size,
		   struct pcx_cbo **pcbo)
{
	struct drm_device *dev = &ldev->drm;
	struct pcx_cbo *cbo;
	int ret;

	/* The region area must not share a CPU page with the plane area */
	BUILD_BUG_ON(PAGE_SIZE > PCX_PARAM_PAGE);
	if (domain == PCX_GEM_DOMAIN_PARAM) {
		if (!size || size % PCX_PARAM_PAGE || !region_size || region_size % SZ_4K ||
		    size > PCX_TLB_SPACE || region_size > PCX_TLB_SPACE - size)
			return -EINVAL;
	} else {
		if (!size || size > PCX_CONTIG_MAX || region_size)
			return -EINVAL;
		size = PAGE_ALIGN(size);
	}

	cbo = pcx_cbo_alloc(dev, size);
	if (IS_ERR(cbo))
		return PTR_ERR(cbo);
	cbo->domain = domain;
	cbo->user_size = size;
	if (domain == PCX_GEM_DOMAIN_PARAM) {
		struct pcx_param *p = pcx_param_alloc(ldev, size, region_size);

		if (IS_ERR(p)) {
			ret = PTR_ERR(p);
			goto err;
		}
		cbo->param = p;
		cbo->region_size = p->region_bytes;
	} else {
		cbo->alloc = size;
		cbo->vaddr = dma_alloc_wc(dev->dev, size, &cbo->dma, GFP_KERNEL | __GFP_NOWARN);
		ret = -ENOMEM;
		if (!cbo->vaddr || (u64)cbo->dma + size > (1ull << 32))
			goto err;
	}
	ret = drm_gem_create_mmap_offset(&cbo->base);
	if (ret)
		goto err;
	*pcbo = cbo;
	return 0;
err:
	drm_gem_object_put(&cbo->base);
	return ret;
}

/*
 * The display card's buffer: one contiguous bus range of this device
 * (the exporter maps its VRAM BAR range for us, dma_map_resource) below
 * 4 GB, SOFADDR is 32 bit
 */
struct drm_gem_object *pcx_gem_prime_import_sg_table(struct drm_device *dev,
						     struct dma_buf_attachment *attach,
						     struct sg_table *sgt)
{
	size_t size = attach->dmabuf->size;
	struct pcx_cbo *cbo;
	dma_addr_t dma;

	if (drm_prime_get_contiguous_size(sgt) < size)
		return ERR_PTR(-EINVAL);
	dma = sg_dma_address(sgt->sgl);
	if ((u64)dma + size > (1ull << 32)) {
		drm_dbg_driver(dev, "imported buffer at %pad above 4 GB\n", &dma);
		return ERR_PTR(-EINVAL);
	}

	cbo = pcx_cbo_alloc(dev, size);
	if (IS_ERR(cbo))
		return ERR_CAST(cbo);
	cbo->domain = PCX_GEM_DOMAIN_IMPORT;
	cbo->dma = dma;
	cbo->alloc = size;
	cbo->sgt = sgt;
	return &cbo->base;
}
