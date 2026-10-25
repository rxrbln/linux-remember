// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Hardware probes of the Number Nine Revolution IV driver: host DMA from
 * system memory (DMAC) and display lists fetched from system memory
 * (DL_CNTRL SVD), both documented for AGP boards only, the bus master
 * status write and the drawing done interrupt.  Reading the debugfs file
 * i128_hwprobe runs them with the engine idle.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/pci.h>
#include <linux/seq_file.h>

#include <drm/drm_debugfs.h>

#include "i128_drv.h"

#define I128_DMA_SRC		(I128_RBASE_I + 0xd0)
#define I128_DMA_DST		(I128_RBASE_I + 0xd4)
#define I128_DMA_CMD		(I128_RBASE_I + 0xd8)
#	define I128_DMA_PRL_16QW	(2 << 24)
#	define I128_DMA_PIPELINE	(1u << 28)
#	define I128_DMA_IDLE		(1u << 29)

#define I128_INTP		0x000
#define I128_INTM		0x004
#define I128_GINTP		(I128_RBASE_I + 0x00)
#define I128_GINTM		(I128_RBASE_I + 0x04)
#	define I128_GINTM_GM		(1 << 16)
#define I128_PCI_BMWA		(I128_RBASE_I + 0xe0)
#define I128_PCI_BMTM		(I128_RBASE_I + 0xe4)
#	define I128_BMTM_ALL		0x001fffff

#define I128_PROBE_FILL_WORDS	4

/* A 4x1 solid fill of value at dst as format 0 list words */
static void i128_probe_fill(u32 *w, u32 dst, u32 value)
{
	static const u32 regs[I128_PROBE_FILL_WORDS][3] = {
		{ I128_BUF_CTRL, I128_DE_DORG, I128_DE_DPTCH },
		{ I128_MASK, I128_CLPTL, I128_CLPBR },
		{ I128_CMD, I128_FORE, I128_XY3 },
		{ I128_XY2, I128_XY0, I128_XY1 },
	};
	const u32 vals[I128_PROBE_FILL_WORDS][3] = {
		{ 2 << I128_BC_DSIZE_SHIFT, dst, 16 },
		{ 0xffffffff, 0, 3 << 16 },
		{ I128_OPC_BITBLT | (I128_ROP_COPY << I128_CMD_ROP_SHIFT) |
		  I128_CMD_STYLE_SOLID | I128_CMD_CLP_RECT_IN, value, 0 },
		{ (4 << 16) | 1, 0, 0 },
	};
	u32 i, j;

	for (i = 0; i < I128_PROBE_FILL_WORDS; i++) {
		u32 ctl = 0;	/* WCNT 0: all three */

		for (j = 0; j < 3; j++)
			ctl |= (regs[i][j] & 0xfc) << (8 * j);
		w[4 * i] = cpu_to_le32(ctl);
		for (j = 0; j < 3; j++)
			w[4 * i + 1 + j] = cpu_to_le32(vals[i][j]);
	}
}

static u32 i128_probe_wait(struct i128_device *idev, u32 reg, u32 mask,
			   u32 want, unsigned int usec)
{
	u32 v = 0;

	while (usec--) {
		v = I128_READ(reg);
		if ((v & mask) == want)
			break;
		udelay(1);
	}
	return v;
}

static void i128_probe_dma(struct i128_device *idev, struct seq_file *m,
			   void __iomem *scratch, u32 scratch_gpu)
{
	struct device *dev = idev->drm.dev;
	const u32 n = SZ_4K / 4;
	dma_addr_t bus;
	u32 *sys, st0, st1, ok = 0, i;

	sys = dma_alloc_coherent(dev, SZ_4K, &bus, GFP_KERNEL);
	if (!sys) {
		seq_puts(m, "dma: no coherent buffer\n");
		return;
	}
	for (i = 0; i < n; i++)
		sys[i] = 0xa5000000 | i;
	memset_io(scratch, 0, SZ_4K);
	i128_mw_flush(idev);

	st0 = I128_READ(I128_DMA_CMD);
	I128_WRITE(I128_DMA_SRC, lower_32_bits(bus));
	I128_WRITE(I128_DMA_DST, scratch_gpu);
	I128_WRITE(I128_DMA_CMD, (SZ_4K / 8) | I128_DMA_PRL_16QW);
	st1 = i128_probe_wait(idev, I128_DMA_CMD, I128_DMA_IDLE, I128_DMA_IDLE,
			      50000);
	i128_mw_flush(idev);
	for (i = 0; i < n; i++)
		ok += ioread32(scratch + 4 * i) == (0xa5000000 | i);

	seq_printf(m, "dma: bus 0x%llx, DMA_CMD before 0x%08x after 0x%08x, %u of %u dwords copied, first 0x%08x\n",
		   (u64)bus, st0, st1, ok, n, ioread32(scratch));
	dma_free_coherent(dev, SZ_4K, sys, bus);
}

/* A list in system memory below 16 MB, an address the 25 bit DL_ADR can
 * hold; the local memory at the same offset holds a list filling another
 * value, so the scratch tells where the processor fetched from.
 */
static void i128_probe_svd(struct i128_device *idev, struct seq_file *m,
			   void __iomem *scratch, u32 scratch_gpu, u32 svd)
{
	struct device *dev = idev->drm.dev;
	const u32 bytes = I128_PROBE_FILL_WORDS * I128_DL_WORD;
	u32 vlist[I128_PROBE_FILL_WORDS * 4], save[I128_PROBE_FILL_WORDS * 4];
	void __iomem *local;
	dma_addr_t bus;
	u32 *sys, cntl, adr, got;

	if (dma_set_coherent_mask(dev, DMA_BIT_MASK(24))) {
		seq_puts(m, "svd: no 24 bit coherent mask\n");
		return;
	}
	sys = dma_alloc_coherent(dev, SZ_4K, &bus, GFP_KERNEL);
	dma_set_coherent_mask(dev, DMA_BIT_MASK(32));
	if (!sys) {
		seq_puts(m, "svd: no buffer below 16 MB\n");
		return;
	}
	if (bus + SZ_4K > idev->vram_size || (bus & 15)) {
		seq_printf(m, "svd: bus 0x%llx unusable\n", (u64)bus);
		goto out;
	}
	local = ioremap_wc(idev->fb_base + bus, bytes);
	if (!local)
		goto out;

	i128_probe_fill(sys, scratch_gpu, 0x5555aaaa);
	i128_probe_fill(vlist, scratch_gpu, 0x3333cccc);
	memcpy_fromio(save, local, bytes);
	memcpy_toio(local, vlist, bytes);
	memset_io(scratch, 0, 16);
	wmb();
	i128_mw_flush(idev);

	I128_WRITE(I128_D(I128_DL_ADR), lower_32_bits(bus));
	I128_WRITE(I128_D(I128_DL_CNTRL), (lower_32_bits(bus) + bytes) | svd);
	cntl = i128_probe_wait(idev, I128_D(I128_DL_CNTRL), I128_DL_STP,
			       I128_DL_STP, 50000);
	adr = I128_READ(I128_D(I128_DL_ADR));
	if (!(cntl & I128_DL_STP))
		I128_WRITE(I128_D(I128_DL_CNTRL), I128_DL_STP);
	udelay(100);
	i128_mw_flush(idev);
	got = ioread32(scratch);

	seq_printf(m, "svd 0x%08x: bus 0x%llx, DL_ADR 0x%08x DL_CNTRL 0x%08x FLOW 0x%02x, scratch 0x%08x (%s)\n",
		   svd, (u64)bus, adr, cntl, I128_READ(I128_D(I128_FLOW)), got,
		   got == 0x5555aaaa ? "system memory list" :
		   got == 0x3333cccc ? "local memory list" : "nothing drawn");

	memcpy_toio(local, save, bytes);
	iounmap(local);
out:
	dma_free_coherent(dev, SZ_4K, sys, bus);
}

/* Bus master status write on an event edge, mask bit 0 = trigger */
static void i128_probe_bmw(struct i128_device *idev, struct seq_file *m,
			   u32 scratch_gpu, u32 bit)
{
	struct device *dev = idev->drm.dev;
	const u32 bytes = I128_PROBE_FILL_WORDS * I128_DL_WORD;
	u32 list[I128_PROBE_FILL_WORDS * 4];
	volatile u32 *st;
	dma_addr_t bus;
	u32 before, i;

	st = dma_alloc_coherent(dev, SZ_4K, &bus, GFP_KERNEL);
	if (!st)
		return;
	st[0] = 0;
	I128_WRITE(I128_PCI_BMWA, lower_32_bits(bus));
	I128_WRITE(I128_PCI_BMTM, I128_BMTM_ALL & ~(1u << bit));
	before = st[0];

	i128_probe_fill(list, scratch_gpu, 0x12345678);
	memcpy_toio(idev->ring_io, list, bytes);
	wmb();
	i128_mw_flush(idev);
	I128_WRITE(I128_D(I128_DL_ADR), idev->ring_gpu);
	I128_WRITE(I128_D(I128_DL_CNTRL), idev->ring_gpu + bytes);
	i128_probe_wait(idev, I128_D(I128_DL_CNTRL), I128_DL_STP, I128_DL_STP,
			50000);
	for (i = 0; i < 10000 && !(st[0] & BIT(31)); i++)
		udelay(1);
	I128_WRITE(I128_PCI_BMTM, I128_BMTM_ALL);

	seq_printf(m, "bmw bit %u: BMTM 0x%08x, status before 0x%08x after 0x%08x (%u us)\n",
		   bit, I128_BMTM_ALL & ~(1u << bit), before, st[0], i);
	dma_free_coherent(dev, SZ_4K, (void *)st, bus);
}

static atomic_t i128_probe_irqs;

static irqreturn_t i128_probe_irq_handler(int irq, void *arg)
{
	struct i128_device *idev = arg;

	if (!(I128_READ(I128_GINTP) & (1 << 8)))
		return IRQ_NONE;
	I128_WRITE(I128_D(I128_INTM), 0);
	I128_WRITE(I128_D(I128_INTP), 0);
	atomic_inc(&i128_probe_irqs);
	return IRQ_HANDLED;
}

/* Drawing done interrupt after a list fill, INTM armed by MMIO or, with
 * list_intm, by a first list word
 */
static void i128_probe_irq(struct i128_device *idev, struct seq_file *m,
			   u32 scratch_gpu, u32 intm, u32 gintm, u32 list_intm)
{
	const u32 bytes = (I128_PROBE_FILL_WORDS + 1) * I128_DL_WORD;
	u32 list[(I128_PROBE_FILL_WORDS + 1) * 4], p0, g0, p1, g1;
	int irqs = atomic_read(&i128_probe_irqs);

	I128_WRITE(I128_D(I128_INTM), 0);
	I128_WRITE(I128_D(I128_INTP), 0);
	I128_WRITE(I128_GINTP, 0);
	I128_WRITE(I128_D(I128_INTM), intm);
	I128_WRITE(I128_GINTM, gintm);
	p0 = I128_READ(I128_D(I128_INTP));
	g0 = I128_READ(I128_GINTP);

	/* WCNT 1: only register A, INTM at 0x004 */
	list[0] = cpu_to_le32((I128_INTM & 0xfc) | (1 << 26));
	list[1] = cpu_to_le32(list_intm);
	list[2] = 0;
	list[3] = 0;
	i128_probe_fill(list + 4, scratch_gpu, 0x87654321);
	memcpy_toio(idev->ring_io, list, bytes);
	wmb();
	i128_mw_flush(idev);
	I128_WRITE(I128_D(I128_DL_ADR), idev->ring_gpu);
	I128_WRITE(I128_D(I128_DL_CNTRL), idev->ring_gpu + bytes);
	i128_probe_wait(idev, I128_D(I128_DL_CNTRL), I128_DL_STP, I128_DL_STP,
			50000);
	udelay(1000);
	p1 = I128_READ(I128_D(I128_INTP));
	g1 = I128_READ(I128_GINTP);
	I128_WRITE(I128_GINTM, 0);
	I128_WRITE(I128_D(I128_INTM), 0);
	I128_WRITE(I128_D(I128_INTP), 0);

	seq_printf(m, "irq INTM 0x%x list INTM 0x%x GINTM 0x%05x: INTP 0x%x -> 0x%x, GINTP 0x%x -> 0x%x, %d interrupts\n",
		   intm, list_intm, gintm, p0, p1, g0, g1,
		   atomic_read(&i128_probe_irqs) - irqs);
}

static int i128_hwprobe_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct i128_device *idev = to_i128_device(entry->dev);
	struct pci_dev *pdev = to_pci_dev(idev->drm.dev);
	struct i128_bo *bo = NULL;
	void __iomem *scratch = NULL;
	u32 scratch_gpu, c28, c30;
	int ret;

	mutex_lock(&idev->submit_lock);
	ret = i128_wait_idle_locked(idev);
	/* Placing the buffer takes access_lock itself */
	if (!ret)
		ret = i128_bo_create_pinned(idev, SZ_4K, true, &bo);
	mutex_lock(&idev->access_lock);
	if (ret || idev->dead || idev->engine_owner || !i128_hw_ready(idev)) {
		seq_puts(m, "engine not available\n");
		goto out;
	}
	scratch_gpu = i128_bo_vram_offset(bo);
	scratch = ioremap_wc(idev->fb_base + scratch_gpu, SZ_4K);
	if (!scratch)
		goto out;

	pci_set_master(pdev);
	seq_printf(m, "ID 0x%08x, scratch 0x%08x\n", I128_READ_IO(I128_IO_ID),
		   scratch_gpu);

	/* Empty lists: which of the SVD bit candidates read back */
	I128_WRITE(I128_D(I128_DL_ADR), idev->ring_gpu);
	I128_WRITE(I128_D(I128_DL_CNTRL), idev->ring_gpu | BIT(28));
	c28 = I128_READ(I128_D(I128_DL_CNTRL));
	I128_WRITE(I128_D(I128_DL_CNTRL), idev->ring_gpu | BIT(30));
	c30 = I128_READ(I128_D(I128_DL_CNTRL));
	I128_WRITE(I128_D(I128_DL_CNTRL), I128_DL_STP);
	seq_printf(m, "DL_CNTRL readback: bit 28 -> 0x%08x, bit 30 -> 0x%08x\n",
		   c28, c30);

	i128_probe_dma(idev, m, scratch, scratch_gpu);
	i128_probe_svd(idev, m, scratch, scratch_gpu, 0);
	i128_probe_svd(idev, m, scratch, scratch_gpu, BIT(28));
	i128_probe_svd(idev, m, scratch, scratch_gpu, BIT(30));
	i128_probe_bmw(idev, m, scratch_gpu, 19);
	i128_probe_bmw(idev, m, scratch_gpu, 4);
	if (pdev->irq && !request_irq(pdev->irq, i128_probe_irq_handler,
				      IRQF_SHARED, "i128-probe", idev)) {
		i128_probe_irq(idev, m, scratch_gpu, 3, I128_GINTM_GM, 0);
		i128_probe_irq(idev, m, scratch_gpu, 0, I128_GINTM_GM, 3);
		free_irq(pdev->irq, idev);
	}
	seq_printf(m, "FLOW 0x%02x\n", i128_probe_wait(idev, I128_D(I128_FLOW),
						    0x1b, 0, 100000));
out:
	if (scratch)
		iounmap(scratch);
	if (bo)
		i128_bo_put(bo);
	mutex_unlock(&idev->access_lock);
	mutex_unlock(&idev->submit_lock);
	return 0;
}

void i128_probe_init(struct i128_device *idev)
{
	drm_debugfs_add_file(&idev->drm, "i128_hwprobe", i128_hwprobe_show, NULL);
}
