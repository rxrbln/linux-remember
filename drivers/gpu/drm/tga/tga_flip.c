// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Page flips of the DEC TGA / TGA2 render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The display start is the video base register (VVBR, 0x6c) in units of
 * 4096 pixels, 2048 with DEEP bit 9 (the vendor writes 1 or 2 for the same
 * 16 / 4 KiB start, NetBSD's units per board agree).  The vendor never
 * flips with it; the end of frame interrupt is used as NetBSD tga.c does:
 * enable with bit 16, bit 0 pending, write 1 to clear (which also clears
 * the enable).  A queued flip is written at the first end of frame with
 * the engine idle, so the frame it shows is complete and the start does
 * not change during the active display.
 */

#include <linux/interrupt.h>
#include <linux/pci.h>

#include <drm/drm_drv.h>

#include "tga_drv.h"

/* frames a flip waits for an idle engine before it is written anyway */
#define TGA_FLIP_MAX_TRIES		6
#define TGA_FLIP_TIMEOUT_MS		200

static irqreturn_t tga_flip_irq(int irq, void *arg)
{
	struct tga_device *tdev = arg;
	u32 stat = tga_read(tdev, TGA_INTR_STAT);

	if ((stat & (TGA_INTR_EOF | TGA_INTR_EOF_ENABLE)) !=
	    (TGA_INTR_EOF | TGA_INTR_EOF_ENABLE)) {
		/* NetBSD clears pending sources it never enabled, 4:0 */
		if (!(stat & 0x1f))
			return IRQ_NONE;
		tga_write(tdev, TGA_INTR_STAT, stat & 0x1f);
		wmb();
		return IRQ_HANDLED;
	}

	spin_lock(&tdev->flip_lock);
	if (tdev->flip_pending && tga_read(tdev, TGA_CMD_STAT) &&
	    ++tdev->flip_tries < TGA_FLIP_MAX_TRIES) {
		/* the frame is not drawn yet: the next end of frame */
		tga_write(tdev, TGA_INTR_STAT, TGA_INTR_EOF | TGA_INTR_EOF_ENABLE);
	} else {
		if (tdev->flip_pending) {
			tga_write(tdev, TGA_BASE_ADDR, tdev->flip_base);
			tdev->flip_pending = false;
		}
		tga_write(tdev, TGA_INTR_STAT, TGA_INTR_EOF);
	}
	wmb();
	spin_unlock(&tdev->flip_lock);
	wake_up_all(&tdev->flip_queue);
	return IRQ_HANDLED;
}

int tga_flip_init(struct tga_device *tdev, struct pci_dev *pdev)
{
	int ret;

	spin_lock_init(&tdev->flip_lock);
	init_waitqueue_head(&tdev->flip_queue);

	/* nothing enabled, a stale end of frame cleared (NetBSD tgaattach) */
	tga_write(tdev, TGA_INTR_STAT, TGA_INTR_EOF);
	wmb();
	if (!pdev->irq)
		return 0;
	ret = devm_request_irq(&pdev->dev, pdev->irq, tga_flip_irq, IRQF_SHARED,
			       DRIVER_NAME, tdev);
	if (ret) {
		drm_warn(&tdev->drm, "no interrupt %d (%d), flips not synchronised\n",
			 pdev->irq, ret);
		return 0;
	}
	tdev->flip_irq = true;
	return 0;
}

/* The base register value of offset in bo, the display's pitch assumed */
int tga_flip_base(struct tga_device *tdev, struct tga_bo *bo, u32 offset,
		  u32 *base)
{
	const u32 unit = ((tga_read(tdev, TGA_DEEP) & TGA_DEEP_HALF_BASE) ?
			  2048 : 4096) * tdev->display_cpp;
	u32 addr;

	if (bo != tdev->reserve_bo && !bo->scanout)
		return -EINVAL;
	if (offset >= bo->tbo.base.size)
		return -EINVAL;
	/* VRAM offsets are below 16 MiB: no 64-bit division on 32-bit hosts */
	addr = tga_bo_vram_offset(bo) + offset;
	if (addr % unit)
		return -EINVAL;
	*base = addr / unit;
	return 0;
}

/* Called with submit_lock held, after the fence of the flip's submission */
void tga_flip_queue(struct tga_device *tdev, struct tga_bo *bo, u32 base)
{
	struct tga_bo *shown = bo == tdev->reserve_bo ? NULL : bo;
	unsigned long flags;

	tga_flip_wait(tdev);
	if (shown == tdev->scanout_bo)
		return;

	spin_lock_irqsave(&tdev->flip_lock, flags);
	tdev->flip_prev_bo = tdev->scanout_bo ? tdev->scanout_bo : tdev->reserve_bo;
	tdev->scanout_bo = shown;
	tdev->flip_base = base;
	if (tdev->flip_irq) {
		tdev->flip_pending = true;
		tdev->flip_tries = 0;
		tga_write(tdev, TGA_INTR_STAT, TGA_INTR_EOF | TGA_INTR_EOF_ENABLE);
	} else {
		tga_write(tdev, TGA_BASE_ADDR, base);
	}
	wmb();
	spin_unlock_irqrestore(&tdev->flip_lock, flags);
}

/* The queued flip done; without an end of frame interrupt it is written
 * now and later flips are not synchronised.  Called with submit_lock held. */
void tga_flip_wait(struct tga_device *tdev)
{
	unsigned long flags;

	if (!READ_ONCE(tdev->flip_pending))
		return;
	if (wait_event_timeout(tdev->flip_queue, !READ_ONCE(tdev->flip_pending),
			       msecs_to_jiffies(TGA_FLIP_TIMEOUT_MS)))
		return;

	spin_lock_irqsave(&tdev->flip_lock, flags);
	if (tdev->flip_pending) {
		drm_warn_once(&tdev->drm, "no end of frame interrupt, flips not synchronised\n");
		tga_write(tdev, TGA_BASE_ADDR, tdev->flip_base);
		tga_write(tdev, TGA_INTR_STAT, TGA_INTR_EOF);
		wmb();
		tdev->flip_pending = false;
		tdev->flip_irq = false;
	}
	spin_unlock_irqrestore(&tdev->flip_lock, flags);
}

/* A shown buffer going away puts the screen back on display */
void tga_flip_forget(struct tga_device *tdev, struct tga_bo *bo)
{
	unsigned long flags;
	int idx;

	spin_lock_irqsave(&tdev->flip_lock, flags);
	if (tdev->flip_prev_bo == bo)
		tdev->flip_prev_bo = NULL;
	if (tdev->scanout_bo == bo) {
		tdev->scanout_bo = NULL;
		tdev->flip_pending = false;
		if (drm_dev_enter(&tdev->drm, &idx)) {
			tga_write(tdev, TGA_BASE_ADDR, 0);
			wmb();
			drm_dev_exit(idx);
		}
	}
	spin_unlock_irqrestore(&tdev->flip_lock, flags);
	wake_up_all(&tdev->flip_queue);
}
