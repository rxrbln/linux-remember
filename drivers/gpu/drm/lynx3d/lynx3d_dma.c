// SPDX-License-Identifier: GPL-2.0
/*
 * 2D/3D bus master DMA of the Lynx3DM / Lynx3DM+ (0720), the vendor D3D
 * HAL's DMA path (D3D-NOTES.md section 2): two 64 KB buffers of 4 KB
 * blocks, physically contiguous (0x3004 bus address, 0x300c =
 * 0xc0000000), a status dword behind buffer 1 whose bus address is in
 * 0x3014, set to the sentinel 0x5aa55aa5 before each kick and busy while
 * its low byte reads 0xa5.  One buffer runs at a time, the other one is
 * filled meanwhile.  A timeout stops DMA and falls back to PIO.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>

#include <drm/drm_managed.h>

#include "lynx3d_submit.h"

#define LYNX3D_DMA_ALLOC	(2 * LYNX3D_DMA_BUF_SIZE + PAGE_SIZE)

struct lynx3d_dma {
	void *cpu;
	dma_addr_t bus;
	u32 *buf[2];
	dma_addr_t buf_bus[2];
	dma_addr_t status_bus;
	int fill;			/* buffer filled next */
	u32 dprfc;			/* kernel's DPRFC value */
	unsigned long kicks;
};

/* Completion of the running buffer: status low byte other than 0xa5 */
int lynx3d_dma_wait(struct lynx3d_device *ldev)
{
	unsigned long timeout = jiffies + LYNX3D_LOCKUP_TIMEOUT;
	unsigned int spins = 0;

	while (lynx3d_dma_busy(ldev)) {
		if (READ_ONCE(ldev->hung))
			return -EIO;
		if (time_after(jiffies, timeout)) {
			drm_err(&ldev->drm, "DMA: buffer not completed, status 0x%08x, SR16 0x%02x, back to PIO\n",
				READ_ONCE(*ldev->dma_status), lynx3d_status(ldev));
			lynx3d_dma_stop(ldev);
			lynx3d_mark_hung(ldev);
			return -EIO;
		}
		if (++spins < 64)
			udelay(1);
		else
			usleep_range(20, 50);
	}
	return 0;
}

u32 *lynx3d_dma_buffer(struct lynx3d_device *ldev)
{
	return ldev->dma->buf[ldev->dma->fill];
}

/*
 * sub_baa06410: wait for the previous buffer, after a flip the 2D idle,
 * SR1B = 0, SR1A read, SR17 = 0x60 (bus master start, burst), the status
 * sentinel, then the bus address and the physical address mode start
 */
int lynx3d_dma_kick(struct lynx3d_device *ldev, u32 ndw)
{
	struct lynx3d_dma *d = ldev->dma;
	int ret;

	ret = lynx3d_dma_wait(ldev);
	if (ret)
		return ret;
	if (ldev->flip_2d_wait) {
		ret = lynx3d_wait_2d_idle(ldev);
		if (ret)
			return ret;
		ldev->flip_2d_wait = false;
	}
	lynx3d_sr_write(ldev, LYNX3D_SR_INT_MASK2, 0);
	lynx3d_sr_read(ldev, LYNX3D_SR_INT_STATUS);
	lynx3d_sr_write(ldev, LYNX3D_SR_CMD1, LYNX3D_SR17_DMA_KICK);
	WRITE_ONCE(*ldev->dma_status, LYNX3D_DMA_SENTINEL);
	/* the buffer and the sentinel before the engine fetches */
	wmb();
	LYNX3D_WRITE(LYNX3D_DMA_ADDR, d->buf_bus[d->fill]);
	LYNX3D_WRITE(LYNX3D_DMA_TOTAL, LYNX3D_DMA_GO);
	d->fill ^= 1;
	d->kicks++;
	drm_dbg_driver(&ldev->drm, "DMA kick %lu: %u dwords\n", d->kicks, ndw);
	return 0;
}

/* Rev >= 0xb1 with DMA: DPRFC bit 19 toggled per flip (Flip, D3D-NOTES.md
 * section 4), written once the DMA drained
 */
void lynx3d_dma_flip(struct lynx3d_device *ldev)
{
	struct lynx3d_dma *d = ldev->dma;

	if (!ldev->dma_active || ldev->rev < 0xb1)
		return;
	d->dprfc ^= LYNX3D_DPRFC_FLIP;
	LYNX3D_WRITE(LYNX3D_REG_TEST, d->dprfc);
}

/*
 * Context create part (0xbaa10259 / 0xbaa1023d): 0x3014 = status bus
 * address, DPRFC bit 13 when its bit 31 is set, bit 19 on rev >= 0xb1;
 * at the first submission with the registers decoded
 */
void lynx3d_dma_setup(struct lynx3d_device *ldev)
{
	struct lynx3d_dma *d = ldev->dma;

	if (!ldev->dma_active)
		return;
	d->dprfc = (d->status_bus & 0x80000000 ? LYNX3D_DPRFC_STATUS_HI : 0) |
		   (ldev->rev >= 0xb1 ? LYNX3D_DPRFC_FLIP : 0);
	LYNX3D_WRITE(LYNX3D_DMA_STATUS, lower_32_bits(d->status_bus));
	LYNX3D_WRITE(LYNX3D_REG_TEST, d->dprfc);
	WRITE_ONCE(*ldev->dma_status, 0);
	drm_info(&ldev->drm, "DMA: buffers at 0x%llx, status at 0x%llx, DPRFC 0x%08x\n",
		 (u64)d->bus, (u64)d->status_bus, d->dprfc);
}

/* Fallback to PIO: transfer off, bus master stop (INFERRED, the vendor
 * has no stop sequence)
 */
void lynx3d_dma_stop(struct lynx3d_device *ldev)
{
	if (!ldev->dma_active)
		return;
	LYNX3D_WRITE(LYNX3D_DMA_TOTAL, 0);
	lynx3d_sr_write(ldev, LYNX3D_SR_CMD1,
			lynx3d_sr_read(ldev, LYNX3D_SR_CMD1) & ~LYNX3D_SR17_BUS_MASTER);
	WRITE_ONCE(ldev->dma_status, NULL);
	WRITE_ONCE(ldev->dma_active, false);
	ldev->dma_setup = false;
	ldev->mc_dma = false;
	drm_warn(&ldev->drm, "DMA off, PIO executor\n");
}

/*
 * Buffers allocated once (DRM managed); enable sets the executor, the
 * engine setup follows at the next submission.  submit_lock held or
 * before registration.
 */
int lynx3d_dma_enable(struct lynx3d_device *ldev, bool on)
{
	struct pci_dev *pdev = to_pci_dev(ldev->drm.dev);
	struct lynx3d_dma *d = ldev->dma;
	int ret;

	if (!on) {
		if (ldev->dma_active) {
			lynx3d_dma_wait(ldev);
			lynx3d_dma_stop(ldev);
		}
		return 0;
	}
	if (!ldev->chip->dma_capable)
		return -ENODEV;
	if (ldev->dma_active)
		return 0;
	if (!d) {
		ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
		if (ret)
			return ret;
		d = drmm_kzalloc(&ldev->drm, sizeof(*d), GFP_KERNEL);
		if (!d)
			return -ENOMEM;
		d->cpu = dmam_alloc_coherent(&pdev->dev, LYNX3D_DMA_ALLOC, &d->bus,
					     GFP_KERNEL);
		if (!d->cpu)
			return -ENOMEM;
		d->buf[0] = d->cpu;
		d->buf[1] = d->cpu + LYNX3D_DMA_BUF_SIZE;
		d->buf_bus[0] = d->bus;
		d->buf_bus[1] = d->bus + LYNX3D_DMA_BUF_SIZE;
		/* the status dword right behind buffer 1, as the vendor's */
		d->status_bus = d->bus + 2 * LYNX3D_DMA_BUF_SIZE;
		ldev->dma = d;
		pci_set_master(pdev);
	}
	ldev->dma_status = d->cpu + 2 * LYNX3D_DMA_BUF_SIZE;
	*ldev->dma_status = 0;
	ldev->dma_active = true;
	ldev->dma_setup = false;
	drm_info(&ldev->drm, "bus master DMA executor\n");
	return 0;
}
