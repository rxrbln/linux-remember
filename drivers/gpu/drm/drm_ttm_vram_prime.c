// SPDX-License-Identifier: GPL-2.0
/*
 * PRIME export of TTM video memory buffer objects, for render-only devices
 * drawing into another card's frame buffer (PowerVR PCX): the importer gets
 * the buffer's range of the PCI BAR mapped for its own device with
 * dma_map_resource(), the buffer stays pinned in video memory while
 * attached.  The exporter's TTM_PL_VRAM manager must be a range manager
 * (one contiguous node per resource) whose io_mem_reserve returns the BAR
 * address in bus.offset; the reservation object is shared for implicit
 * sync, the exporter's submissions wait for foreign fences with
 * drm_ttm_vram_prime_foreign_fence().
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-buf.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/dma-resv.h>
#include <linux/module.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>

#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_ttm_helper.h>
#include <drm/drm_prime.h>
#include <drm/drm_ttm_vram_prime.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>
#include <drm/ttm/ttm_resource.h>

static const struct dma_buf_ops drm_ttm_vram_prime_ops;

static struct ttm_buffer_object *vram_prime_bo(struct dma_buf *dma_buf)
{
	return drm_gem_ttm_of_gem((struct drm_gem_object *)dma_buf->priv);
}

/* Pinned in video memory while attached: the importer holds bus addresses */
static int vram_prime_attach(struct dma_buf *dma_buf,
			     struct dma_buf_attachment *attach)
{
	static const struct ttm_place vram = { .mem_type = TTM_PL_VRAM };
	struct ttm_placement placement = { .num_placement = 1, .placement = &vram };
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct ttm_buffer_object *tbo = vram_prime_bo(dma_buf);
	int ret;

	ret = ttm_bo_reserve(tbo, true, false, NULL);
	if (ret)
		return ret;
	ret = ttm_bo_validate(tbo, &placement, &ctx);
	if (!ret)
		ttm_bo_pin(tbo);
	ttm_bo_unreserve(tbo);
	return ret;
}

static void vram_prime_detach(struct dma_buf *dma_buf,
			      struct dma_buf_attachment *attach)
{
	struct ttm_buffer_object *tbo = vram_prime_bo(dma_buf);

	ttm_bo_reserve(tbo, false, false, NULL);
	ttm_bo_unpin(tbo);
	ttm_bo_unreserve(tbo);
}

/* CPU physical address of the buffer in the frame buffer BAR */
static int vram_prime_bus(struct ttm_buffer_object *tbo, phys_addr_t *bus)
{
	struct ttm_resource *res = tbo->resource;
	int ret;

	if (!res || res->mem_type != TTM_PL_VRAM || !tbo->pin_count)
		return -EINVAL;
	if (!res->bus.offset && !res->bus.addr && tbo->bdev->funcs->io_mem_reserve) {
		ret = tbo->bdev->funcs->io_mem_reserve(tbo->bdev, res);
		if (ret)
			return ret;
	}
	if (!res->bus.is_iomem || !res->bus.offset)
		return -EINVAL;
	*bus = res->bus.offset;
	return 0;
}

/* One dma_map_resource() range, split at the importer's segment size */
static struct sg_table *vram_prime_map(struct dma_buf_attachment *attach,
				       enum dma_data_direction dir)
{
	struct ttm_buffer_object *tbo = vram_prime_bo(attach->dmabuf);
	struct device *dev = attach->dev;
	size_t size = tbo->base.size;
	size_t seg, off = 0;
	struct scatterlist *sg;
	struct sg_table *sgt;
	phys_addr_t bus;
	dma_addr_t dma;
	unsigned int i;
	int ret;

	dma_resv_assert_held(tbo->base.resv);
	ret = vram_prime_bus(tbo, &bus);
	if (ret)
		return ERR_PTR(ret);

	dma = dma_map_resource(dev, bus, size, dir, DMA_ATTR_SKIP_CPU_SYNC);
	if (dma_mapping_error(dev, dma))
		return ERR_PTR(-EIO);
	if ((u64)dma + size - 1 > dma_get_mask(dev)) {
		ret = -EINVAL;
		goto err_unmap;
	}

	seg = max_t(size_t, dma_get_max_seg_size(dev) & PAGE_MASK, PAGE_SIZE);
	sgt = kmalloc_obj(*sgt);
	if (!sgt) {
		ret = -ENOMEM;
		goto err_unmap;
	}
	ret = sg_alloc_table(sgt, DIV_ROUND_UP(size, seg), GFP_KERNEL);
	if (ret)
		goto err_free;

	for_each_sgtable_sg(sgt, sg, i) {
		size_t len = min(size - off, seg);

		sg_set_page(sg, NULL, len, 0);
		sg_dma_address(sg) = dma + off;
		sg_dma_len(sg) = len;
		off += len;
	}
	return sgt;

err_free:
	kfree(sgt);
err_unmap:
	dma_unmap_resource(dev, dma, size, dir, DMA_ATTR_SKIP_CPU_SYNC);
	return ERR_PTR(ret);
}

static void vram_prime_unmap(struct dma_buf_attachment *attach,
			     struct sg_table *sgt, enum dma_data_direction dir)
{
	dma_unmap_resource(attach->dev, sg_dma_address(sgt->sgl),
			   attach->dmabuf->size, dir, DMA_ATTR_SKIP_CPU_SYNC);
	sg_free_table(sgt);
	kfree(sgt);
}

/* mmap goes through the TTM fault handler: the BAR with the bo's caching */
static const struct dma_buf_ops drm_ttm_vram_prime_ops = {
	.attach = vram_prime_attach,
	.detach = vram_prime_detach,
	.map_dma_buf = vram_prime_map,
	.unmap_dma_buf = vram_prime_unmap,
	.release = drm_gem_dmabuf_release,
	.mmap = drm_gem_dmabuf_mmap,
};

/* &drm_gem_object_funcs.export of buffers that may live in video memory */
struct dma_buf *drm_ttm_vram_prime_export(struct drm_gem_object *obj, int flags)
{
	struct drm_device *dev = obj->dev;
	struct dma_buf_export_info exp_info = {
		.exp_name = dev->driver->name,
		.owner = dev->driver->fops->owner,
		.ops = &drm_ttm_vram_prime_ops,
		.size = obj->size,
		.flags = flags,
		.priv = obj,
		.resv = obj->resv,
	};

	return drm_gem_dmabuf_export(dev, &exp_info);
}
EXPORT_SYMBOL(drm_ttm_vram_prime_export);

/* &drm_driver.gem_prime_import: own buffers only */
struct drm_gem_object *drm_ttm_vram_prime_import(struct drm_device *dev,
						 struct dma_buf *dma_buf)
{
	struct drm_gem_object *obj = dma_buf->priv;

	if (dma_buf->ops != &drm_ttm_vram_prime_ops || obj->dev != dev)
		return ERR_PTR(-EOPNOTSUPP);
	drm_gem_object_get(obj);
	return obj;
}
EXPORT_SYMBOL(drm_ttm_vram_prime_import);

/*
 * First unsignaled fence of another context (an importer's render) the
 * access has to wait for, referenced, or NULL.  Called with the reservation
 * held; the caller drops its locks before it waits, so the exporter's own
 * fence signalling and lockup recovery never wait for the importer.
 */
struct dma_fence *drm_ttm_vram_prime_foreign_fence(struct drm_gem_object *obj,
						   u64 context, bool write)
{
	struct dma_resv_iter cursor;
	struct dma_fence *fence;

	dma_resv_assert_held(obj->resv);
	dma_resv_for_each_fence(&cursor, obj->resv, dma_resv_usage_rw(write), fence) {
		if (fence->context != context && !dma_fence_is_signaled(fence))
			return dma_fence_get(fence);
	}
	return NULL;
}
EXPORT_SYMBOL(drm_ttm_vram_prime_foreign_fence);

MODULE_DESCRIPTION("DRM PRIME export of TTM video memory");
MODULE_AUTHOR("René Rebe <rene@exactco.de>");
MODULE_LICENSE("GPL");
