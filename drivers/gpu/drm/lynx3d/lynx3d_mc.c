// SPDX-License-Identifier: GPL-2.0
/*
 * Motion compensation through the ICMD / IDCT bus masters of the 0720
 * (MC-NOTES.md section 5, vendor sub_baa30520): physically contiguous
 * coherent buffers described by entry tables (8 bytes per 4 KB page, bit
 * 0 links to the next entry), the vendor kick and its completion poll
 * (+4 & 0x3ffff == 0x3ffff).  The register layout (+4 / +0x10, 64 or 32
 * bit units) is OPEN against the databook; debugfs lynx3d_regs shows the
 * blocks after a transfer.  A timeout drops MC DMA and resets the engine.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>

#include <drm/drm_managed.h>

#include "lynx3d_submit.h"

#define LYNX3D_MC_BUF		(256 * 1024 + 4096)	/* a whole submission plus padding */
#define LYNX3D_MC_TABLE		4096
#define LYNX3D_MC_END_PAD	96	/* vendor end of buffer padding, dwords */
#define LYNX3D_MC_DONE		0x3ffff

struct lynx3d_mc_buf {
	u32 *cpu;
	dma_addr_t bus;
	u32 *table;
	dma_addr_t table_bus;
};

struct lynx3d_mc_dma {
	struct lynx3d_mc_buf icmd, idct;
};

static int lynx3d_mc_buf_alloc(struct device *dev, struct lynx3d_mc_buf *b)
{
	b->cpu = dmam_alloc_coherent(dev, LYNX3D_MC_BUF, &b->bus, GFP_KERNEL);
	b->table = dmam_alloc_coherent(dev, LYNX3D_MC_TABLE, &b->table_bus, GFP_KERNEL);
	return b->cpu && b->table ? 0 : -ENOMEM;
}

/* Entries for bytes of the buffer, the last one without the link bit */
static void lynx3d_mc_table(struct lynx3d_mc_buf *b, u32 bytes)
{
	u32 pages = DIV_ROUND_UP(bytes, PAGE_SIZE), i;

	for (i = 0; i < pages; i++) {
		b->table[2 * i] = lower_32_bits(b->bus + i * PAGE_SIZE) |
				  (i + 1 < pages ? 1 : 0);
		b->table[2 * i + 1] = 0;
	}
}

static bool lynx3d_mc_done(struct lynx3d_device *ldev, u32 block)
{
	return (LYNX3D_READ(block + LYNX3D_MC_BM_STATUS) & LYNX3D_MC_DONE) == LYNX3D_MC_DONE;
}

static int lynx3d_mc_wait(struct lynx3d_device *ldev, u32 block)
{
	unsigned long timeout = jiffies + LYNX3D_LOCKUP_TIMEOUT;

	while (!lynx3d_mc_done(ldev, block)) {
		if (time_after(jiffies, timeout)) {
			drm_err(&ldev->drm, "MC DMA 0x%x: status 0x%08x, MC back to PIO\n",
				block, LYNX3D_READ(block + LYNX3D_MC_BM_STATUS));
			ldev->mc_dma = false;
			lynx3d_mark_hung(ldev);
			return -EIO;
		}
		usleep_range(20, 50);
	}
	return 0;
}

/* Rev >= 0xb1 with 16 MB: SR60 bit 1 cleared around the transfer (vendor
 * code; the README and the databook disagree on the polarity, OPEN)
 */
static bool lynx3d_mc_sr60(struct lynx3d_device *ldev)
{
	return ldev->rev >= 0xb1 && ldev->vram_size >= SZ_16M;
}

static void lynx3d_mc_start(struct lynx3d_device *ldev, u32 block,
			    struct lynx3d_mc_buf *b, u32 bytes)
{
	lynx3d_mc_table(b, bytes);
	/* buffers and table before the engine fetches */
	wmb();
	LYNX3D_WRITE(block + LYNX3D_MC_BM_TABLE, lower_32_bits(b->table_bus));
	LYNX3D_WRITE(block + LYNX3D_MC_BM_BLOCK, 0x1ff);
	LYNX3D_WRITE(block + LYNX3D_MC_BM_COUNT, 0x80000000 | (bytes / 8 - 1));
}

/*
 * One batch, the MC already set up: wait for the previous one, MCR00 byte
 * 0 then 1, SR1A read, SR1B = 0, SR17 = 0x60, then ICMD and IDCT; waited
 * for here (the fences can not see the MC engine)
 */
int lynx3d_mc_dma(struct lynx3d_device *ldev, const u32 *icmd, u32 nr_icmd,
		  const u32 *idct, u32 nr_idct)
{
	struct lynx3d_mc_dma *m = ldev->mcd;
	u32 ibytes, i, n = nr_icmd;
	u8 sr60 = 0;
	int ret;

	/* every batch is waited for, the previous one completed */
	memcpy(m->icmd.cpu, icmd, nr_icmd * 4);
	for (i = 0; i < LYNX3D_MC_END_PAD + (nr_icmd & 1); i++)
		m->icmd.cpu[n++] = LYNX3D_MC_END;
	ibytes = n * 4;
	if (nr_idct)
		memcpy(m->idct.cpu, idct, nr_idct * 4);

	if (lynx3d_mc_sr60(ldev)) {
		sr60 = lynx3d_sr_read(ldev, LYNX3D_SR_DRAM);
		lynx3d_sr_write(ldev, LYNX3D_SR_DRAM, sr60 & ~LYNX3D_SR60_REFRESH);
	}
	writeb(0, ldev->regs + LYNX3D_MCR_ENABLE);
	writeb(1, ldev->regs + LYNX3D_MCR_ENABLE);
	lynx3d_sr_read(ldev, LYNX3D_SR_INT_STATUS);
	lynx3d_sr_write(ldev, LYNX3D_SR_INT_MASK2, 0);
	lynx3d_sr_write(ldev, LYNX3D_SR_CMD1, LYNX3D_SR17_DMA_KICK);
	lynx3d_mc_start(ldev, LYNX3D_MC_ICMD_BM, &m->icmd, ibytes);
	if (nr_idct)
		lynx3d_mc_start(ldev, LYNX3D_MC_IDCT_BM, &m->idct, nr_idct * 4);
	ret = nr_idct ? lynx3d_mc_wait(ldev, LYNX3D_MC_IDCT_BM) : 0;
	ret = ret ?: lynx3d_mc_wait(ldev, LYNX3D_MC_ICMD_BM);
	if (lynx3d_mc_sr60(ldev))
		lynx3d_sr_write(ldev, LYNX3D_SR_DRAM, sr60 | LYNX3D_SR60_REFRESH);
	return ret;
}

/*
 * MC through the bus masters with the DMA executor on the 0720, not in 24 /
 * 32 bpp modes (vendor: no MC DMA at >= 24 bpp from 1024 wide, README "DMA
 * will hang the system"; the width is not checked, every such mode is
 * refused).  submit_lock held or before registration.
 */
int lynx3d_mc_dma_enable(struct lynx3d_device *ldev, bool on)
{
	struct pci_dev *pdev = to_pci_dev(ldev->drm.dev);
	struct lynx3d_mc_dma *m = ldev->mcd;
	u32 gdf;
	int ret;

	if (!on) {
		ldev->mc_dma = false;
		return 0;
	}
	if (!ldev->mc || !ldev->dma_active || !ldev->chip->dma_capable)
		return -ENODEV;
	gdf = (LYNX3D_READ(LYNX3D_VPR) >> 16) & 7;
	if (gdf == 3 || gdf == 4) {
		drm_info(&ldev->drm, "MC DMA not in 24 / 32 bpp modes (vendor), PIO\n");
		return -EINVAL;
	}
	if (!m) {
		m = drmm_kzalloc(&ldev->drm, sizeof(*m), GFP_KERNEL);
		if (!m)
			return -ENOMEM;
		ret = lynx3d_mc_buf_alloc(&pdev->dev, &m->icmd) ?:
		      lynx3d_mc_buf_alloc(&pdev->dev, &m->idct);
		if (ret)
			return ret;
		ldev->mcd = m;
	}
	ldev->mc_dma = true;
	drm_info(&ldev->drm, "MC through the ICMD / IDCT bus masters\n");
	return 0;
}
