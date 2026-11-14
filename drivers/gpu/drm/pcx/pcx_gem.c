// SPDX-License-Identifier: GPL-2.0
/*
 * GEM ioctls of the PowerVR PCX1 / PCX2 render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>

#include <drm/drm_drv.h>

#include "pcx_drv.h"

static int pcx_gem_create(struct drm_device *dev, struct drm_pcx_gem_create *args,
			  struct drm_file *file_priv)
{
	struct pcx_device *ldev = to_pcx_device(dev);
	struct drm_gem_object *gem;
	struct pcx_cbo *cbo;
	struct pcx_bo *bo;
	int ret;

	args->offset = 0;
	switch (args->domain) {
	case PCX_GEM_DOMAIN_PARAM:
	case PCX_GEM_DOMAIN_CONTIG:
		if (args->flags)
			return -EINVAL;
		ret = pcx_cbo_create(ldev, args->domain, args->size, args->region_size, &cbo);
		if (ret)
			return ret;
		gem = &cbo->base;
		break;
	case PCX_GEM_DOMAIN_LOCAL:
		if ((args->flags & ~(PCX_GEM_LOCAL_TSP | PCX_GEM_LOCAL_MIRROR |
				     PCX_GEM_LOCAL_WAIT_FREE)) ||
		    args->region_size || args->size > ldev->lmem_size)
			return -EINVAL;
		ret = pcx_bo_create(ldev, args->size, args->flags & ~PCX_GEM_LOCAL_WAIT_FREE,
				    U64_MAX, &bo);
		/*
		 * Bos the client freed are held by the renders in flight until
		 * their jobs and TTM's delayed delete release them
		 */
		if ((ret == -ENOSPC || ret == -ENOMEM) &&
		    (args->flags & PCX_GEM_LOCAL_WAIT_FREE)) {
			const u64 seqno = READ_ONCE(ldev->seq_emitted);

			if (wait_event_interruptible(ldev->fence_queue,
						     READ_ONCE(ldev->seq_retired) >= seqno))
				return -ERESTARTSYS;
			flush_work(&ldev->free_work);
			flush_workqueue(ldev->bdev.wq);
			ret = pcx_bo_create(ldev, args->size,
					    args->flags & ~PCX_GEM_LOCAL_WAIT_FREE, U64_MAX, &bo);
		}
		if (ret)
			return ret;
		gem = &bo->tbo.base;
		args->offset = pcx_bo_offset(bo);
		break;
	default:
		return -EINVAL;
	}

	ret = drm_gem_handle_create(file_priv, gem, &args->handle);
	drm_gem_object_put(gem);
	return ret;
}

/* Local memory is cleared through the BAR mapping: not after removal */
int pcx_gem_create_ioctl(struct drm_device *dev, void *data, struct drm_file *file_priv)
{
	int idx, ret;

	if (!drm_dev_enter(dev, &idx))
		return -ENODEV;
	ret = pcx_gem_create(dev, data, file_priv);
	drm_dev_exit(idx);
	return ret;
}

int pcx_gem_info_ioctl(struct drm_device *dev, void *data, struct drm_file *file_priv)
{
	struct drm_pcx_gem_info *args = data;
	struct drm_gem_object *gem;

	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;
	args->size = gem->size;
	args->offset = 0;
	args->flags = 0;
	args->region_size = 0;
	if (pcx_gem_is_local(gem)) {
		struct pcx_bo *bo = ttm_to_pcx_bo(container_of(gem, struct ttm_buffer_object,
							       base));

		args->domain = PCX_GEM_DOMAIN_LOCAL;
		args->offset = pcx_bo_offset(bo);
		args->flags = bo->flags;
	} else {
		struct pcx_cbo *cbo = to_pcx_cbo(gem);

		args->domain = cbo->domain;
		args->region_size = cbo->region_size;
	}
	drm_gem_object_put(gem);
	return 0;
}

int pcx_gem_mmap_ioctl(struct drm_device *dev, void *data, struct drm_file *file_priv)
{
	struct drm_pcx_gem_mmap *args = data;
	struct drm_gem_object *gem;
	int ret = 0;

	if (args->pad)
		return -EINVAL;
	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;
	if (pcx_gem_is_cbo(gem) && !to_pcx_cbo(gem)->vaddr && !to_pcx_cbo(gem)->param)
		ret = -EINVAL;
	else
		args->offset = drm_vma_node_offset_addr(&gem->vma_node);
	drm_gem_object_put(gem);
	return ret;
}

int pcx_gem_wait_ioctl(struct drm_device *dev, void *data, struct drm_file *file_priv)
{
	struct drm_pcx_gem_wait *args = data;
	enum dma_resv_usage usage;
	struct drm_gem_object *gem;
	long timeout, ret;

	if (args->flags & ~(PCX_GEM_WAIT_NOWAIT | PCX_GEM_WAIT_READ))
		return -EINVAL;
	gem = drm_gem_object_lookup(file_priv, args->handle);
	if (!gem)
		return -ENOENT;

	/* CPU reads only conflict with hardware writes */
	usage = (args->flags & PCX_GEM_WAIT_READ) ? DMA_RESV_USAGE_WRITE :
						    DMA_RESV_USAGE_READ;
	if (args->flags & PCX_GEM_WAIT_NOWAIT) {
		ret = dma_resv_test_signaled(gem->resv, usage) ? 0 : -EBUSY;
	} else {
		timeout = args->timeout_ns > 0 ? nsecs_to_jiffies(args->timeout_ns) :
						 MAX_SCHEDULE_TIMEOUT;
		ret = dma_resv_wait_timeout(gem->resv, usage, true, timeout);
		if (ret == 0)
			ret = -ETIME;
		else if (ret > 0)
			ret = 0;
	}
	drm_gem_object_put(gem);
	return ret;
}
