// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Host DMA of the Number Nine Revolution IV driver.  The DMA controller
 * reads system memory into local memory with AGP bus transactions; on a
 * PCI board it starts no transfer (measured), so a copy test enables it
 * once video memory is usable.  Buffer uploads go page by page.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>

#include <drm/ttm/ttm_tt.h>

#include "i128_drv.h"

#define I128_DMA_USEC		10000

static int i128_dma_copy(struct i128_device *idev, dma_addr_t src, u32 dst,
			 u32 bytes)
{
	int i;

	I128_WRITE(I128_DMA_SRC, lower_32_bits(src));
	I128_WRITE(I128_DMA_DST, dst);
	I128_WRITE(I128_DMA_CMD, (bytes / 8) | I128_DMA_PRL_16QW);
	for (i = 0; i < I128_DMA_USEC; i++) {
		if (I128_READ(I128_DMA_CMD) & I128_DMA_IDLE)
			return 0;
		udelay(1);
	}
	return -ETIMEDOUT;
}

/* A page of a pattern into the end of the idle list area, access_lock held */
static void i128_dma_test(struct i128_device *idev)
{
	struct device *dev = idev->drm.dev;
	const u32 off = idev->ring_size - PAGE_SIZE;
	dma_addr_t bus;
	u32 *buf, i, ok = 0;

	idev->dma = I128_DMA_OFF;
	buf = dma_alloc_coherent(dev, PAGE_SIZE, &bus, GFP_KERNEL);
	if (!buf)
		return;
	for (i = 0; i < PAGE_SIZE / 4; i++)
		buf[i] = 0x5a000000 | i;
	memset_io(idev->ring_io + off, 0, PAGE_SIZE);
	i128_mw_flush(idev);

	if (!i128_dma_copy(idev, bus, idev->ring_gpu + off, PAGE_SIZE)) {
		i128_mw_flush(idev);
		for (i = 0; i < PAGE_SIZE / 4; i++)
			ok += ioread32(idev->ring_io + off + 4 * i) == buf[i];
	}
	dma_free_coherent(dev, PAGE_SIZE, buf, bus);

	if (ok == PAGE_SIZE / 4)
		idev->dma = I128_DMA_ON;
	drm_info(&idev->drm, "host DMA %s\n", idev->dma == I128_DMA_ON ?
		 "enabled for buffer uploads" : "not available (PCI board)");
}

/*
 * Upload a buffer in system memory into its video memory placement by
 * DMA; access_lock held and no batch running.  Non-zero leaves the move
 * to the CPU.
 */
int i128_dma_move(struct ttm_buffer_object *bo, struct ttm_resource *new_mem)
{
	struct i128_device *idev = bdev_to_i128(bo->bdev);
	struct device *dev = idev->drm.dev;
	struct ttm_tt *tt = bo->ttm;
	u32 dst = new_mem->start << PAGE_SHIFT;
	u32 i;
	int ret = 0;

	lockdep_assert_held(&idev->access_lock);

	if (idev->dma == I128_DMA_UNTESTED && i128_hw_ready(idev))
		i128_dma_test(idev);
	if (idev->dma != I128_DMA_ON || !tt || !ttm_tt_is_populated(tt))
		return -ENODEV;

	/* Host writes still in the window cache land first */
	i128_mw_flush(idev);
	for (i = 0; i < tt->num_pages && !ret; i++) {
		dma_addr_t bus = dma_map_page(dev, tt->pages[i], 0, PAGE_SIZE,
					      DMA_TO_DEVICE);

		if (dma_mapping_error(dev, bus))
			return -EIO;
		ret = i128_dma_copy(idev, bus, dst + i * PAGE_SIZE, PAGE_SIZE);
		dma_unmap_page(dev, bus, PAGE_SIZE, DMA_TO_DEVICE);
	}
	if (ret)
		return ret;

	atomic64_inc(&idev->stats.dma_moves);
	atomic64_add((u64)tt->num_pages << PAGE_SHIFT, &idev->stats.dma_bytes);
	ttm_bo_move_sync_cleanup(bo, new_mem);
	return 0;
}
