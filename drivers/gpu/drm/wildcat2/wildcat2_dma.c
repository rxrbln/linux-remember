// SPDX-License-Identifier: GPL-2.0-only
/*
 * 3Dlabs Wildcat II bus-master command DMA (docs/wildcat2/MINIPORT-NOTES.md
 * "DMA", "DMA descriptors"): command buffers in coherent memory, one
 * descriptor each to the FIFO destination, started by writing the
 * descriptor's bus address to 0x3048; a buffer is done when 0x3048 reads 0
 * and 0x3044 holds its descriptor address.  One buffer is in flight while
 * the next one is filled.  PIO FIFO writes wait for the engine first.
 * Off unless the module parameter dma is set.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/uaccess.h>

#include <drm/drm_print.h>

#include "wildcat2_drv.h"

static bool wc2_dma_param;
module_param_named(dma, wc2_dma_param, bool, 0444);
MODULE_PARM_DESC(dma, "Command buffers by bus-master DMA (default: PIO FIFO writes)");

#define WC2_DMA_TIMEOUT_US	1000000

/* descriptor fields fetched by the engine (the first 0x20 bytes of a request) */
#define WC2_DESC_DATA		(0x04 / 4)
#define WC2_DESC_COUNT		(0x08 / 4)
#define WC2_DESC_DEST		(0x18 / 4)
#define WC2_DESC_NEXT		(0x1c / 4)
#define WC2_DESC_STRIDE		0x100		/* request blocks are 0x90 bytes */

/* the engine fetches little-endian words, as the PIO FIFO window takes them */
static inline void wc2_dma_put(__le32 *dst, const u32 *src, u32 n)
{
	u32 i;

	for (i = 0; i < n; i++)
		dst[i] = cpu_to_le32(src[i]);
}

static int wc2_dma_done(struct wc2_device *wdev, dma_addr_t desc)
{
	u32 v;

	if (readl_poll_timeout(wdev->regs + WC2_DMA_START, v, !v, 1, WC2_DMA_TIMEOUT_US) ||
	    readl_poll_timeout(wdev->regs + WC2_DMA_CURRENT, v, v == (u32)desc, 1, WC2_DMA_TIMEOUT_US) ||
	    readl_poll_timeout(wdev->regs + WC2_DMA_CTL, v, !(v & WC2_DMA_CTL_BUSY), 1,
			       WC2_DMA_TIMEOUT_US)) {
		drm_err(&wdev->drm, "DMA stalled (0x3040 %08x 0x3044 %08x 0x3048 %08x), PIO from now\n",
			wc2_rd(wdev, WC2_DMA_CTL), wc2_rd(wdev, WC2_DMA_CURRENT),
			wc2_rd(wdev, WC2_DMA_START));
		wdev->dma.on = false;
		return -ETIMEDOUT;
	}
	return 0;
}

/* the buffer in flight finished: PIO and the next kick may follow */
int wc2_dma_idle(struct wc2_device *wdev)
{
	struct wc2_dma *d = &wdev->dma;
	int ret;

	if (d->busy < 0)
		return 0;
	ret = wc2_dma_done(wdev, d->buf[d->busy].desc_bus);
	d->busy = -1;
	return ret;
}

static int wc2_dma_kick(struct wc2_device *wdev, unsigned int i, u32 words)
{
	struct wc2_dma *d = &wdev->dma;
	struct wc2_dma_buf *b = &d->buf[i];
	int ret;

	b->desc[0] = 0;
	b->desc[WC2_DESC_DATA] = cpu_to_le32(b->bus);
	b->desc[WC2_DESC_COUNT] = cpu_to_le32(words * 4 | WC2_DMA_COUNT_FLAGS);
	b->desc[WC2_DESC_DEST] = cpu_to_le32(WC2_DMA_DEST_FIFO);
	b->desc[WC2_DESC_NEXT] = 0;
	/* the engine takes one buffer at a time: the previous one must be done */
	ret = wc2_dma_idle(wdev);
	if (ret)
		return ret;
	dma_wmb();
	wc2_wr(wdev, WC2_DMA_START, b->desc_bus);
	d->busy = i;
	return 0;
}

/*
 * Words from user memory to the engine through the DMA buffers; the PIO
 * FIFO view of the device (fifo_free) is unknown afterwards.
 */
int wc2_dma_submit_user(struct wc2_device *wdev, u64 uptr, u32 n)
{
	struct wc2_dma *d = &wdev->dma;
	u32 max = WC2_DMA_BYTES / 4, k, i;
	int ret;

	while (n) {
		struct wc2_dma_buf *b;

		k = min(n, max);
		d->next = (d->next + 1) % WC2_DMA_BUFS;
		b = &d->buf[d->next];
		if (d->busy == d->next) {
			ret = wc2_dma_idle(wdev);
			if (ret)
				return ret;
		}
		if (copy_from_user(b->cpu, u64_to_user_ptr(uptr), k * 4))
			return -EFAULT;
		if (IS_ENABLED(CONFIG_CPU_BIG_ENDIAN))
			for (i = 0; i < k; i++)
				b->cpu[i] = cpu_to_le32(((u32 *)b->cpu)[i]);
		ret = wc2_dma_kick(wdev, d->next, k);
		if (ret)
			return ret;
		uptr += k * 4;
		n -= k;
	}
	wdev->fifo_free = 0;
	return 0;
}

/* kernel words (the PIO path's tables) by DMA, for the first test of the engine */
int wc2_dma_submit(struct wc2_device *wdev, const u32 *w, u32 n)
{
	struct wc2_dma *d = &wdev->dma;
	int ret;

	if (n > WC2_DMA_BYTES / 4)
		return -EINVAL;
	d->next = (d->next + 1) % WC2_DMA_BUFS;
	if (d->busy == d->next) {
		ret = wc2_dma_idle(wdev);
		if (ret)
			return ret;
	}
	wc2_dma_put(d->buf[d->next].cpu, w, n);
	ret = wc2_dma_kick(wdev, d->next, n);
	wdev->fifo_free = 0;
	return ret;
}

void wc2_dma_fini(struct wc2_device *wdev)
{
	struct wc2_dma *d = &wdev->dma;
	struct device *dev = &wdev->pdev->dev;
	unsigned int i;

	if (d->on)
		wc2_dma_idle(wdev);
	d->on = false;
	for (i = 0; i < WC2_DMA_BUFS; i++)
		if (d->buf[i].cpu)
			dma_free_coherent(dev, WC2_DMA_BYTES, d->buf[i].cpu, d->buf[i].bus);
	if (d->desc)
		dma_free_coherent(dev, WC2_DMA_BUFS * WC2_DESC_STRIDE, d->desc, d->desc_bus);
	memset(d, 0, sizeof(*d));
	d->busy = -1;
}

/* buffers and descriptors, engine enable (miniport 0x10a9a); false keeps PIO */
int wc2_dma_init(struct wc2_device *wdev)
{
	struct wc2_dma *d = &wdev->dma;
	struct device *dev = &wdev->pdev->dev;
	unsigned int i;
	int ret;

	d->busy = -1;
	if (!wc2_dma_param)
		return 0;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	d->desc = dma_alloc_coherent(dev, WC2_DMA_BUFS * WC2_DESC_STRIDE, &d->desc_bus, GFP_KERNEL);
	if (!d->desc)
		return -ENOMEM;
	for (i = 0; i < WC2_DMA_BUFS; i++) {
		struct wc2_dma_buf *b = &d->buf[i];

		b->cpu = dma_alloc_coherent(dev, WC2_DMA_BYTES, &b->bus, GFP_KERNEL);
		if (!b->cpu) {
			wc2_dma_fini(wdev);
			return -ENOMEM;
		}
		b->desc = (__le32 *)((u8 *)d->desc + i * WC2_DESC_STRIDE);
		b->desc_bus = d->desc_bus + i * WC2_DESC_STRIDE;
	}
	/* engine on (0x10a9a); the full bring-up sequence is pending RE */
	wc2_wr(wdev, WC2_DMA_CTL, 3);
	d->on = true;
	drm_info(&wdev->drm, "command DMA: %u x %u KiB\n", WC2_DMA_BUFS, WC2_DMA_BYTES >> 10);
	return 0;
}
