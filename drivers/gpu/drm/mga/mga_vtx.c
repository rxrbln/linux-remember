// SPDX-License-Identifier: GPL-2.0-only
/*
 * Vertex buffer objects (MGA_GEM_DOMAIN_VERTEX): physically contiguous,
 * cached system memory that the client maps and fills with vertices in the
 * engine's byte order; MGA_PKT_VERTEX_BO hands a range of it to the WARP by
 * PCI secondary DMA, without the copies of the inline MGA_PKT_VERTEX path.
 * On hosts without coherent DMA the range is written back from the CPU
 * caches at submission.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-mapping.h>
#include <linux/mm.h>

#include <drm/drm_gem.h>
#include <drm/drm_vma_manager.h>

#include "mga_drv.h"

static void mga_vtx_free(struct drm_gem_object *gem)
{
	struct mga_vtx_obj *vo = to_mga_vtx(gem);

	dma_free_pages(gem->dev->dev, gem->size, vo->page, vo->bus, DMA_TO_DEVICE);
	drm_gem_object_release(gem);
	kfree(vo);
}

static int mga_vtx_mmap(struct drm_gem_object *gem, struct vm_area_struct *vma)
{
	struct mga_vtx_obj *vo = to_mga_vtx(gem);

	/* the fake offset selected the object, map it from its start */
	vma->vm_pgoff -= drm_vma_node_start(&gem->vma_node);
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	return dma_mmap_pages(gem->dev->dev, vma, gem->size, vo->page);
}

/* Vertex data stays with the client */
static struct dma_buf *mga_vtx_export(struct drm_gem_object *gem, int flags)
{
	return ERR_PTR(-EINVAL);
}

static const struct vm_operations_struct mga_vtx_vm_ops = {
	.open = drm_gem_vm_open,
	.close = drm_gem_vm_close,
};

static const struct drm_gem_object_funcs mga_vtx_funcs = {
	.free = mga_vtx_free,
	.export = mga_vtx_export,
	.mmap = mga_vtx_mmap,
	.vm_ops = &mga_vtx_vm_ops,
};

bool mga_is_vtx(const struct drm_gem_object *gem)
{
	return gem->funcs == &mga_vtx_funcs;
}

/* Only in PCI DMA mode: AGP secondary DMA keeps the inline path */
bool mga_vtx_supported(struct mga_device *mdev)
{
	return !mdev->agp_mem && !mga_is_storm(mdev);
}

int mga_vtx_create(struct mga_device *mdev, u64 size, struct drm_file *file, u32 *handle)
{
	struct drm_device *dev = &mdev->drm;
	struct mga_vtx_obj *vo;
	int ret;

	if (!mga_vtx_supported(mdev))
		return -EOPNOTSUPP;
	size = PAGE_ALIGN(size);
	if (!size || size > MGA_VTX_BO_MAX)
		return -EINVAL;

	vo = kzalloc(sizeof(*vo), GFP_KERNEL);
	if (!vo)
		return -ENOMEM;
	vo->base.funcs = &mga_vtx_funcs;
	drm_gem_private_object_init(dev, &vo->base, size);

	/* no compaction stalls: the client falls back to a smaller buffer */
	vo->page = dma_alloc_pages(dev->dev, size, &vo->bus, DMA_TO_DEVICE,
				   GFP_KERNEL | __GFP_NORETRY | __GFP_NOWARN);
	if (!vo->page) {
		drm_gem_object_release(&vo->base);
		kfree(vo);
		return -ENOMEM;
	}

	ret = drm_gem_create_mmap_offset(&vo->base);
	if (!ret)
		ret = drm_gem_handle_create(file, &vo->base, handle);
	drm_gem_object_put(&vo->base);
	return ret;
}

/* Kernel view of the object, for reading indices (lowmem pages, GFP_KERNEL) */
const void *mga_vtx_vaddr(struct mga_vtx_obj *vo)
{
	return page_address(vo->page);
}

/* Bytes per vertex of MGA_PKT_VERTEX_INDEXED: WVRTXSZ 7 of the G200 pipes */
u32 mga_vtx_indexed_stride(struct mga_device *mdev)
{
	return mga_vtx_supported(mdev) && mdev->chipset == MGA_CARD_TYPE_G200 ? 32 : 0;
}

/* A batch fetches at most the vertex bytes of the inline chunk ring, as
 * inline vertex packets do: batches by reference end earlier, so a busy
 * engine always retires one within the lockup timeout.
 */
int mga_vtx_fetch(struct mga_device *mdev, u64 bytes)
{
	const u64 budget = (u64)MGA_VTX_CHUNKS * MGA_VTX_CHUNK_SIZE;
	int ret;

	if (mdev->fetch_seq != mdev->seq_queued + 1) {
		mdev->fetch_seq = mdev->seq_queued + 1;
		mdev->fetch_bytes = 0;
	}
	if (mdev->fetch_bytes && mdev->fetch_bytes + bytes > budget) {
		ret = mga_ring_kick(mdev);
		if (ret)
			return ret;
		mdev->fetch_seq = mdev->seq_queued + 1;
		mdev->fetch_bytes = 0;
	}
	mdev->fetch_bytes += bytes;
	return 0;
}

/* The CPU's writes of [offset, offset + size) reach memory before the engine reads them */
void mga_vtx_sync_for_device(struct mga_vtx_obj *vo, u32 offset, u32 size)
{
	dma_sync_single_for_device(vo->base.dev->dev, vo->bus + offset, size, DMA_TO_DEVICE);
}
