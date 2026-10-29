// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Command list DMA of the Trident 3DImage render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The engine fetches register writes from a list in bus memory, as the
 * vendor HAL feeds it (docs/trident-3d/CMD-DMA-NOTES.md): records of
 * {count - 1, register index (reg - 0x2100), data...}, padded to 8 bytes,
 * consecutive registers in one record, kicked through 0x2348..0x2368 and
 * polled through 0x2370 bit 8.  The vendor uses AGP memory; this driver
 * uses a coherent PCI buffer, read with plain PCI cycles (0x2368 bit 0
 * clear), which is not verified on a card yet: opt in with cmd_dma=1.  A
 * 9750 rev f3 (PCI, no AGP capability) reads the whole block as all ones.
 */

#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/pci.h>

#include <drm/drm_print.h>

#include "trident_drv.h"

static bool trident_cmd_dma;
MODULE_PARM_DESC(cmd_dma, "Feed the engine through its command list DMA (untested)");
module_param_named(cmd_dma, trident_cmd_dma, bool, 0444);

#define TRIDENT_CMD_SIZE	(64 * 1024)
#define TRIDENT_CMD_TIMEOUT_US	1000000
/* room for the padding to a whole 1 KB block and one more record */
#define TRIDENT_CMD_MARGIN	(256 + 8)
#define TRIDENT_CMD_RUN		256	/* data dwords per record, count byte */

#define TGE_DMA_CTRL		0x2348
#define TGE_DMA_BLOCKS		0x234C	/* (qwords per block - 1) << 23 | blocks - 1 */
#define TGE_DMA_ADDR		0x2350
#define TGE_DMA_BLEN		0x2354	/* qwords per block */
#define TGE_DMA_START		0x2368
#define TGE_DMA_STATUS		0x2370
#define TGE_DMA_BUSY		0x00000100
#define TGE_DMA_GO		0x000B0000	/* without completion interrupt */
#define TGE_STATUS_FLIP		0x00200000	/* display start update pending */
#define TGE_DMA_BLOCK_QW	0x80		/* 1 KB blocks of long lists */
#define TGE_DMA_ONE_BLOCK_QW	0x200

static u32 trident_cmd_status(struct trident_device *tdev)
{
	/* the vendor ORs four reads (fn 0xB00C1590) */
	return TR_READ(TGE_DMA_STATUS) | TR_READ(TGE_DMA_STATUS) |
	       TR_READ(TGE_DMA_STATUS) | TR_READ(TGE_DMA_STATUS);
}

/* The list finished: spin first, as the engine waits (trident_wait_status) */
static int trident_cmd_wait(struct trident_device *tdev)
{
	u32 status;

	if (!read_poll_timeout_atomic(trident_cmd_status, status,
				      !(status & TGE_DMA_BUSY), 1, 5000, false,
				      tdev))
		return 0;
	return read_poll_timeout(trident_cmd_status, status,
				 !(status & TGE_DMA_BUSY), 100,
				 TRIDENT_CMD_TIMEOUT_US, false, tdev);
}

int trident_cmd_init(struct trident_device *tdev)
{
	struct pci_dev *pdev = to_pci_dev(tdev->drm.dev);
	int ret;

	if (!trident_cmd_dma)
		return 0;
	/* a 9750 rev f3 without AGP capability does not decode the block */
	if (trident_cmd_status(tdev) == 0xffffffff) {
		drm_info(&tdev->drm, "no command list DMA, using MMIO\n");
		return 0;
	}
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	tdev->cmd.cpu = dmam_alloc_coherent(&pdev->dev, TRIDENT_CMD_SIZE,
					    &tdev->cmd.bus, GFP_KERNEL);
	if (!tdev->cmd.cpu)
		return -ENOMEM;
	tdev->cmd.size = TRIDENT_CMD_SIZE / 4;
	tdev->cmd.hdr = U32_MAX;
	pci_set_master(pdev);

	/* the HAL's init (0xB00B4600) */
	TR_WRITE(TGE_DMA_CTRL, 0xffffffff);
	TR_WRITE(TGE_DMA_ADDR, 1);
	TR_WRITE(TGE_DMA_START, 1);
	drm_info(&tdev->drm, "command list DMA, %u KiB at %pad\n",
		 TRIDENT_CMD_SIZE / 1024, &tdev->cmd.bus);
	return 0;
}

static void trident_cmd_close(struct trident_cmd *c)
{
	if (c->hdr == U32_MAX)
		return;
	c->cpu[c->hdr] = cpu_to_le32(c->count - 1);
	if (c->pos & 1)
		c->cpu[c->pos++] = 0;
	c->hdr = U32_MAX;
}

/* NOP records {0, 0x44, 0, 0} (0x2144 = 0) up to whole 1 KB blocks */
static void trident_cmd_pad(struct trident_cmd *c)
{
	u32 missing = (TGE_DMA_BLOCK_QW - (c->pos / 2) % TGE_DMA_BLOCK_QW) %
		      TGE_DMA_BLOCK_QW;

	if (missing & 1) {
		static const u32 nop3[] = { 2, 0x44, 0, 0, 0, 0 };

		memcpy(&c->cpu[c->pos], nop3, sizeof(nop3));
		c->pos += 6;
		missing -= 3;
	}
	for (; missing; missing -= 2) {
		c->cpu[c->pos++] = 0;
		c->cpu[c->pos++] = cpu_to_le32(0x44);
		c->cpu[c->pos++] = 0;
		c->cpu[c->pos++] = 0;
	}
}

/*
 * Kick the list and wait for it, with the vendor's waits before (fn
 * 0xB00BE460).  A list that does not finish stops the engine as the
 * vendor's recovery does and marks the device dead.
 */
int trident_cmd_flush(struct trident_device *tdev)
{
	struct trident_cmd *c = &tdev->cmd;
	u32 qw, blen, nblk, status;

	if (!c->cpu)
		return 0;
	trident_cmd_close(c);
	qw = c->pos / 2;
	if (!qw)
		return 0;
	if (qw > TGE_DMA_ONE_BLOCK_QW) {
		trident_cmd_pad(c);
		qw = c->pos / 2;
		blen = TGE_DMA_BLOCK_QW;
		nblk = qw / TGE_DMA_BLOCK_QW;
	} else {
		blen = qw;
		nblk = 1;
	}
	c->pos = 0;

	/* the list is written before the engine fetches it */
	wmb();
	if (trident_cmd_wait(tdev) ||
	    trident_wait_status(tdev, TGE_STATUS,
				TGE_STATUS_BUSY_MASK | TGE_STATUS_FLIP, 0,
				TRIDENT_CMD_TIMEOUT_US, &status))
		goto stuck;

	TR_WRITE(TGE_DMA_CTRL, 0xffffffff);
	TR_WRITE(TGE_DMA_BLOCKS, ((blen - 1) << 23) | (nblk - 1));
	TR_WRITE(TGE_DMA_ADDR, lower_32_bits(c->bus));
	TR_WRITE(TGE_DMA_BLEN, blen);
	TR_WRITE(TGE_DMA_START, TGE_DMA_GO);

	if (trident_cmd_wait(tdev))
		goto stuck;
	return 0;

stuck:
	TR_WRITE(TGE_DMA_START, 0);
	drm_err(&tdev->drm, "command list stuck (status 0x%08x)\n",
		TR_READ(TGE_DMA_STATUS));
	tdev->dead = true;
	return -EIO;
}

/* One register write into the list, merged into the open record when
 * it continues it (the index wraps from 0x21FC to 0x2100)
 */
int trident_cmd_out(struct trident_device *tdev, u32 reg, u32 val)
{
	struct trident_cmd *c = &tdev->cmd;
	const u32 idx = reg - TGE_SETUP_DATA;
	int ret;

	/* records address the engine block 0x2100..0x21FC only */
	if (WARN_ON_ONCE(reg < TGE_SETUP_DATA || idx > 0xfc || (idx & 3)))
		return -EINVAL;

	if (c->hdr != U32_MAX && idx == c->next && c->count < TRIDENT_CMD_RUN &&
	    c->pos + 1 + TRIDENT_CMD_MARGIN <= c->size) {
		c->cpu[c->pos++] = cpu_to_le32(val);
		c->count++;
		c->next = (idx + 4) & 0xfc;
		return 0;
	}
	trident_cmd_close(c);
	if (c->pos + 4 + TRIDENT_CMD_MARGIN > c->size) {
		ret = trident_cmd_flush(tdev);
		if (ret)
			return ret;
	}
	c->hdr = c->pos;
	c->cpu[c->pos++] = 0;
	c->cpu[c->pos++] = cpu_to_le32(idx);
	c->cpu[c->pos++] = cpu_to_le32(val);
	c->count = 1;
	c->next = (idx + 4) & 0xfc;
	return 0;
}
