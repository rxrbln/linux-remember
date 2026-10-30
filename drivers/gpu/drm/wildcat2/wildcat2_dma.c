// SPDX-License-Identifier: GPL-2.0-only
/*
 * 3Dlabs Wildcat II bus-master command DMA, polled like the vendor's
 * polled mode (docs/wildcat2/MINIPORT-NOTES.md "DMA engine", "Linux DMA
 * submit"): command buffers in coherent memory, chained 0x20 byte
 * descriptors to the FIFO destination 0x6000, kicked by 0x3048 then
 * 0x3040 = 3; a chain ending in L is done when 0x3048 reads 0, 0x3044
 * holds L and 0x3040 bit 2 is clear.  A flush descriptor precedes PIO
 * after DMA, a resync descriptor leads DMA after PIO.  After a stall the
 * engine and PIO stay off until a bus reset.  Off unless the module
 * parameter dma is set; the vendor's first tests run at init.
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

#define WC2_DESC_BYTES		0x20
#define WC2_DESC_DATA_MAX	0x4000		/* bytes per descriptor: the vendor's ring size */
#define WC2_DESC_PER_BUF	(WC2_DMA_BYTES / WC2_DESC_DATA_MAX)
#define WC2_DESC_RESYNC		(WC2_DMA_BUFS * WC2_DESC_PER_BUF)
#define WC2_DESC_FLUSH		(WC2_DESC_RESYNC + 1)
#define WC2_DESC_COUNT		(WC2_DESC_FLUSH + 1)
#define WC2_DMA_TIMEOUT_US	2000000

/* length word flags: bit 26 on every vendor contiguous descriptor, bit 25 card to host */
#define WC2_LEN_HOST		0x04000000
#define WC2_LEN_RESYNC		0x02000004
#define WC2_LEN_FLUSH		0x06000004
#define WC2_DEST_STATUS		0x4010

static __le32 *wc2_desc(struct wc2_dma *d, unsigned int i)
{
	return (__le32 *)((u8 *)d->desc + i * WC2_DESC_BYTES);
}

static u32 wc2_desc_bus(struct wc2_dma *d, unsigned int i)
{
	return d->desc_bus + i * WC2_DESC_BYTES;
}

static void wc2_desc_set(struct wc2_dma *d, unsigned int i, u32 data, u32 len, u32 dest, u32 next)
{
	__le32 *p = wc2_desc(d, i);

	p[0] = 0;
	p[1] = cpu_to_le32(data);
	p[2] = cpu_to_le32(len);
	p[3] = p[4] = p[5] = 0;
	p[6] = cpu_to_le32(dest);
	p[7] = cpu_to_le32(next);
}

/* only the registers the recipe allows after a stall: no 0x40xx, no PIO */
static void wc2_dma_failed(struct wc2_device *wdev, const char *what)
{
	struct wc2_dma *d = &wdev->dma;

	drm_err(&wdev->drm, "DMA %s stalled (0x3000 %08x 0x3014 %08x 0x3040 %08x 0x3044 %08x 0x3048 %08x): engine off until a bus reset\n",
		what, wc2_rd(wdev, 0x3000), wc2_rd(wdev, WC2_FIFO_STATUS), wc2_rd(wdev, WC2_DMA_CTL),
		wc2_rd(wdev, WC2_DMA_CURRENT), wc2_rd(wdev, WC2_DMA_START));
	d->on = false;
	d->ready = false;
	d->dead = true;
	d->busy = -1;
}

static int wc2_dma_wait_chain(struct wc2_device *wdev, u32 last, const char *what)
{
	u32 v;

	if (readl_poll_timeout(wdev->regs + WC2_DMA_START, v, !v, 1, WC2_DMA_TIMEOUT_US) ||
	    readl_poll_timeout(wdev->regs + WC2_DMA_CURRENT, v, v == last, 1, WC2_DMA_TIMEOUT_US) ||
	    readl_poll_timeout(wdev->regs + WC2_DMA_CTL, v, !(v & WC2_DMA_CTL_BUSY), 1,
			       WC2_DMA_TIMEOUT_US)) {
		wc2_dma_failed(wdev, what);
		return -EIO;
	}
	return 0;
}

static void wc2_dma_kick(struct wc2_device *wdev, u32 first)
{
	dma_wmb();
	wc2_wr(wdev, WC2_DMA_START, first);
	wc2_wr(wdev, WC2_DMA_CTL, 3);
}

/*
 * Before PIO: the chain in flight done, then the flush descriptor after any
 * DMA (the vendor's IOCTL 0x232014); the next DMA starts with the resync.
 * -EIO after a stall: the stream state is unknown, no engine access.
 */
int wc2_dma_idle(struct wc2_device *wdev)
{
	struct wc2_dma *d = &wdev->dma;
	int ret;

	if (d->dead)
		return -EIO;
	if (!d->ready)
		return 0;
	if (d->busy >= 0) {
		ret = wc2_dma_wait_chain(wdev, d->busy_last, "buffer");
		if (ret)
			return ret;
		d->busy = -1;
	}
	if (!d->since_pio)
		return 0;
	wc2_dma_kick(wdev, wc2_desc_bus(d, WC2_DESC_FLUSH));
	ret = wc2_dma_wait_chain(wdev, wc2_desc_bus(d, WC2_DESC_FLUSH), "flush");
	if (ret)
		return ret;
	d->since_pio = false;
	d->resync = true;
	return 0;
}

/* buffer i with words little-endian in it: its descriptor chain, the resync first after PIO */
static int wc2_dma_start(struct wc2_device *wdev, unsigned int i, u32 words)
{
	struct wc2_dma *d = &wdev->dma;
	struct wc2_dma_buf *b = &d->buf[i];
	u32 bytes = words * 4, n = DIV_ROUND_UP(bytes, WC2_DESC_DATA_MAX), k, first;
	unsigned int base = i * WC2_DESC_PER_BUF;
	int ret;

	/* one chain in flight; the previous one must be done before the engine gets more */
	if (d->busy >= 0) {
		ret = wc2_dma_wait_chain(wdev, d->busy_last, "buffer");
		if (ret)
			return ret;
		d->busy = -1;
	}
	for (k = 0; k < n; k++) {
		u32 len = min_t(u32, bytes - k * WC2_DESC_DATA_MAX, WC2_DESC_DATA_MAX);

		wc2_desc_set(d, base + k, b->bus + k * WC2_DESC_DATA_MAX, len | WC2_LEN_HOST,
			     WC2_DMA_DEST_FIFO, k + 1 < n ? wc2_desc_bus(d, base + k + 1) : 0);
	}
	first = wc2_desc_bus(d, base);
	if (d->resync) {
		wc2_desc_set(d, WC2_DESC_RESYNC, d->scratch_bus, WC2_LEN_RESYNC, WC2_DEST_STATUS, first);
		first = wc2_desc_bus(d, WC2_DESC_RESYNC);
		d->resync = false;
	}
	wc2_dma_kick(wdev, first);
	d->busy = i;
	d->busy_last = wc2_desc_bus(d, base + n - 1);
	d->since_pio = true;
	return 0;
}

/* the next free buffer: not the one in flight */
static unsigned int wc2_dma_next(struct wc2_dma *d)
{
	d->next = (d->next + 1) % WC2_DMA_BUFS;
	return d->next;
}

/* words from user memory to the engine through the DMA buffers */
int wc2_dma_submit_user(struct wc2_device *wdev, u64 uptr, u32 n)
{
	struct wc2_dma *d = &wdev->dma;
	u32 k, i;
	int ret;

	while (n) {
		unsigned int b = wc2_dma_next(d);

		k = min_t(u32, n, WC2_DMA_BYTES / 4);
		if (copy_from_user(d->buf[b].cpu, u64_to_user_ptr(uptr), k * 4))
			return -EFAULT;
		if (IS_ENABLED(CONFIG_CPU_BIG_ENDIAN))
			for (i = 0; i < k; i++)
				d->buf[b].cpu[i] = cpu_to_le32((__force u32)d->buf[b].cpu[i]);
		ret = wc2_dma_start(wdev, b, k);
		if (ret)
			return ret;
		uptr += k * 4;
		n -= k;
	}
	wdev->fifo_free = 0;
	return 0;
}

/* kernel words by DMA */
int wc2_dma_submit(struct wc2_device *wdev, const u32 *w, u32 n)
{
	struct wc2_dma *d = &wdev->dma;
	unsigned int b;
	u32 i;

	if (!n || n > WC2_DMA_BYTES / 4)
		return -EINVAL;
	b = wc2_dma_next(d);
	for (i = 0; i < n; i++)
		d->buf[b].cpu[i] = cpu_to_le32(w[i]);
	wdev->fifo_free = 0;
	return wc2_dma_start(wdev, b, n);
}

/*
 * The vendor recipe's first tests: T0 idle registers, T1 the resync alone
 * (card to host into the zero scratch page: bit 2 of 0x4010 expected),
 * T2 bracket groups by DMA, the flush and a PIO sync read.
 */
static int wc2_dma_selftest(struct wc2_device *wdev)
{
	static const u32 t2[] = {
		0x00400002, 0x5b000002, 0x5a000000, 0x00400002, 0x5a000001, 0x5b000001,
	};
	struct wc2_dma *d = &wdev->dma;
	u32 r40 = wc2_rd(wdev, WC2_DMA_CTL), r44 = wc2_rd(wdev, WC2_DMA_CURRENT);
	u32 r48 = wc2_rd(wdev, WC2_DMA_START), s;
	int ret;

	drm_info(&wdev->drm, "DMA T0: 0x3040 %08x 0x3044 %08x 0x3048 %08x\n", r40, r44, r48);
	if (r48 || r40 & WC2_DMA_CTL_BUSY)
		return -EBUSY;
	memset(d->scratch, 0, PAGE_SIZE);
	wc2_desc_set(d, WC2_DESC_RESYNC, d->scratch_bus, WC2_LEN_RESYNC, WC2_DEST_STATUS, 0);
	wc2_dma_kick(wdev, wc2_desc_bus(d, WC2_DESC_RESYNC));
	ret = wc2_dma_wait_chain(wdev, wc2_desc_bus(d, WC2_DESC_RESYNC), "T1 resync");
	if (ret)
		return ret;
	s = le32_to_cpu(d->scratch[0]);
	drm_info(&wdev->drm, "DMA T1: scratch %08x\n", s);
	if (!(s & 4))
		return -EIO;
	d->resync = false;
	ret = wc2_dma_submit(wdev, t2, ARRAY_SIZE(t2));
	if (!ret)
		ret = wc2_dma_idle(wdev);
	if (!ret)
		ret = wc2_sync_read(wdev);
	drm_info(&wdev->drm, "DMA T2: %d\n", ret);
	return ret;
}

void wc2_dma_fini(struct wc2_device *wdev)
{
	struct wc2_dma *d = &wdev->dma;
	struct device *dev = &wdev->pdev->dev;
	unsigned int i;

	/* nothing the engine may still fetch is freed */
	if (d->ready)
		wc2_dma_idle(wdev);
	d->ready = false;
	if (d->busy >= 0 || d->dead) {
		drm_warn(&wdev->drm, "DMA memory kept: the engine may still fetch it\n");
		return;
	}
	d->on = false;
	for (i = 0; i < WC2_DMA_BUFS; i++)
		if (d->buf[i].cpu)
			dma_free_coherent(dev, WC2_DMA_BYTES, d->buf[i].cpu, d->buf[i].bus);
	if (d->desc)
		dma_free_coherent(dev, WC2_DESC_COUNT * WC2_DESC_BYTES, d->desc, d->desc_bus);
	if (d->scratch)
		dma_free_coherent(dev, PAGE_SIZE, d->scratch, d->scratch_bus);
	memset(d, 0, sizeof(*d));
	d->busy = -1;
}

/* memory, PCI bus mastering as the vendor, the first tests; false keeps PIO */
int wc2_dma_init(struct wc2_device *wdev)
{
	struct wc2_dma *d = &wdev->dma;
	struct pci_dev *pdev = wdev->pdev;
	struct device *dev = &pdev->dev;
	unsigned int i;
	int ret;

	d->busy = -1;
	if (!wc2_dma_param)
		return 0;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	d->desc = dma_alloc_coherent(dev, WC2_DESC_COUNT * WC2_DESC_BYTES, &d->desc_bus, GFP_KERNEL);
	d->scratch = dma_alloc_coherent(dev, PAGE_SIZE, &d->scratch_bus, GFP_KERNEL);
	if (!d->desc || !d->scratch)
		goto nomem;
	for (i = 0; i < WC2_DMA_BUFS; i++) {
		struct wc2_dma_buf *b = &d->buf[i];

		b->cpu = dma_alloc_coherent(dev, WC2_DMA_BYTES, &b->bus, GFP_KERNEL);
		if (!b->cpu)
			goto nomem;
	}
	pci_set_master(pdev);
	pci_try_set_mwi(pdev);
	pci_write_config_byte(pdev, PCI_LATENCY_TIMER, 0xff);
	wc2_desc_set(d, WC2_DESC_FLUSH, d->scratch_bus, WC2_LEN_FLUSH, WC2_DEST_STATUS, 0);

	d->ready = true;
	mutex_lock(&wdev->hw_lock);
	ret = wc2_dma_selftest(wdev);
	mutex_unlock(&wdev->hw_lock);
	if (ret) {
		drm_err(&wdev->drm, "DMA self test failed (%d), PIO\n", ret);
		if (!d->dead) {
			d->ready = false;
			wc2_dma_fini(wdev);
		}
		return ret;
	}
	/* the init and microcode load went by PIO */
	d->resync = true;
	d->on = true;
	drm_info(&wdev->drm, "command DMA: %u x %u KiB, %u KiB per descriptor\n", WC2_DMA_BUFS,
		 WC2_DMA_BYTES >> 10, WC2_DESC_DATA_MAX >> 10);
	return 0;
nomem:
	wc2_dma_fini(wdev);
	return -ENOMEM;
}
