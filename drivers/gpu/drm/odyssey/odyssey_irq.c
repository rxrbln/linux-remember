// SPDX-License-Identifier: GPL-2.0-only
/*
 * SGI VPro (Odyssey): widget interrupts through HEART (cursor/colour
 * map/interrupt reference §3).  The five sources of odsyInitIntr get
 * vectors of the IP30 HEART irq domain (the bridge does the same); the
 * routing words are those of odsyInitInterrupts with HEART as target
 * widget 8 and Xtalk address 0x80 (values T, the per-source enable bits I).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>

#include <drm/drm_print.h>
#include <drm/drm_vblank.h>

#include "odyssey_drv.h"

#ifdef CONFIG_SGI_IP30
#include <asm/sn/types.h>
#include <asm/sn/irq_alloc.h>

#define HEART_WIDGET		8	/* IP30_WIDGET_HEART */
#define HEART_INTR_ADDR		0x80	/* ip30-xtalk.c, bridge intr_addr */

/* odsyDisableInterrupts: +0x34 bit 21, +0x1044 bits 18..16 off, all flags disabled (S) */
static void odsy_irq_disable(struct odsy_device *odsy)
{
	odsy_wr(odsy, ODSY_INTDEST_UPPER, odsy->int34 & ~0x00200000);
	odsy_wr(odsy, ODSY_INT1_DEST, odsy->int1044 & ~0x00070000);
	odsy_wr(odsy, ODSY_FLAGS_DIS, 0xffffffff);
}

void odsy_board_stop(struct odsy_device *odsy, const char *why, u32 a, u32 b)
{
	if (!READ_ONCE(odsy->dead))
		drm_err(&odsy->drm, "%s (%08x %08x): board stopped\n", why, a, b);
	WRITE_ONCE(odsy->dead, true);
	odsy_irq_disable(odsy);
}

/* odsyXtErrorInterrupt: status +0xc, command word +0x44, clear +0x44 */
static irqreturn_t odsy_irq_error(int irq, void *arg)
{
	struct odsy_device *odsy = arg;
	u32 st = odsy_rd(odsy, ODSY_WID_STATUS), cmd = odsy_rd(odsy, ODSY_WID_ERR_CMD);

	if (st & 0x100)
		drm_err_ratelimited(&odsy->drm, "Xtalk response time-out (status %08x cmd %08x)\n", st, cmd);
	else if (st & 0x80)
		odsy_board_stop(odsy, "Xtalk address error", st, cmd);
	else if (st & 0x40)
		drm_err_ratelimited(&odsy->drm, "Xtalk packet format error (status %08x cmd %08x)\n", st, cmd);
	else
		drm_err_ratelimited(&odsy->drm, "unknown Xtalk interrupt (status %08x)\n", st);
	odsy_wr(odsy, ODSY_WID_ERR_CMD, 0);
	return IRQ_HANDLED;
}

/* odsyFlagInterrupt: raw fatal bits stop the board without an acknowledge */
static irqreturn_t odsy_irq_flag(int irq, void *arg)
{
	struct odsy_device *odsy = arg;
	u32 st = odsy_rd(odsy, ODSY_FLAGS), en = odsy_rd(odsy, ODSY_FLAGS_MASK);

	if (st & ODSY_FLAGS_FATAL) {
		odsy_board_stop(odsy, "fatal board flag", st, en);
		disable_irq_nosync(irq);
		return IRQ_HANDLED;
	}
	if (st & en & ~0x10)
		drm_err_ratelimited(&odsy->drm, "board flags %08x\n", st & en);
	odsy_wr(odsy, ODSY_FLAGS_CLR, st & en);
	return IRQ_HANDLED;
}

static irqreturn_t odsy_irq_dma(int irq, void *arg)
{
	struct odsy_device *odsy = arg;

	drm_warn_once(&odsy->drm, "DMA interrupt (not expected, completion comes by Ssync)\n");
	return IRQ_HANDLED;
}

static irqreturn_t odsy_irq_retrace(int irq, void *arg)
{
	struct odsy_device *odsy = arg;

	atomic_inc(&odsy->retraces);
	if (odsy->drm.num_crtcs) {
		drm_crtc_handle_vblank(&odsy->crtc);
		odsy_retrace(odsy);
	}
	return IRQ_HANDLED;
}

/* host write region token with bit 15: fences and DMA completion */
static irqreturn_t odsy_irq_ssync(int irq, void *arg)
{
	struct odsy_device *odsy = arg;

	wake_up_all(&odsy->fence_wq);
	odsy_dma_kick(odsy);
	return IRQ_HANDLED;
}

static const struct {
	irq_handler_t fn;
	const char *name;
} odsy_irqs[ODSY_NIRQ] = {
	[ODSY_IRQ_ERROR] = { odsy_irq_error, "odyssey-xterror" },
	[ODSY_IRQ_FLAG] = { odsy_irq_flag, "odyssey-flag" },
	[ODSY_IRQ_DMA] = { odsy_irq_dma, "odyssey-dma" },
	[ODSY_IRQ_RETRACE] = { odsy_irq_retrace, "odyssey-retrace" },
	[ODSY_IRQ_SSYNC] = { odsy_irq_ssync, "odyssey-ssync" },
};

void odsy_irq_fini(struct odsy_device *odsy)
{
	int i;

	if (odsy->virq[0] > 0 || odsy->virq[ODSY_NIRQ - 1] > 0)
		odsy_irq_disable(odsy);
	for (i = 0; i < ODSY_NIRQ; i++) {
		if (odsy->virq[i] <= 0)
			continue;
		free_irq(odsy->virq[i], odsy);
		irq_domain_free_irqs(odsy->virq[i], 1);
		odsy->virq[i] = 0;
	}
}

int odsy_irq_init(struct odsy_device *odsy)
{
	struct irq_domain *dom = irq_get_default_domain();
	u32 vec[ODSY_NIRQ];
	int i, ret;

	if (!dom)
		return -ENODEV;
	for (i = 0; i < ODSY_NIRQ; i++) {
		struct irq_alloc_info info = { .ctrl = odsy, .nasid = 0, .pin = i };
		int virq = irq_domain_alloc_irqs(dom, 1, NUMA_NO_NODE, &info);

		if (virq <= 0) {
			ret = virq ? virq : -ENOSPC;
			goto err;
		}
		odsy->virq[i] = virq;
		vec[i] = irqd_to_hwirq(irq_get_irq_data(virq));
		ret = request_irq(virq, odsy_irqs[i].fn, 0, odsy_irqs[i].name, odsy);
		if (ret) {
			irq_domain_free_irqs(virq, 1);
			odsy->virq[i] = 0;
			goto err;
		}
	}
	/* stale flags of the PROM state go first (odsyReset writes +0x101c = ~0) */
	odsy_wr(odsy, ODSY_FLAGS_CLR, 0xffffffff);
	/* odsyInitInterrupts order: 3c, 34, 5c, 1054, 104c, 105c, 1044, 1034 */
	odsy->int34 = vec[ODSY_IRQ_ERROR] << 24 | 0x00e00000 | HEART_WIDGET << 16;
	odsy->int1044 = 0x20000000 | HEART_WIDGET << 25 | 0x01c00000 | 0x000f0000;
	odsy_wr(odsy, ODSY_INTDEST_LOWER, HEART_INTR_ADDR);
	odsy_wr(odsy, ODSY_INTDEST_UPPER, odsy->int34);
	odsy_wr(odsy, ODSY_INT_5C, 0x00003cff);
	odsy_wr(odsy, ODSY_INT1_VECTORS, (vec[ODSY_IRQ_SSYNC] & 0xff) << 24 |
		    (vec[ODSY_IRQ_RETRACE] & 0xff) << 16 | (vec[ODSY_IRQ_DMA] & 0xff) << 8 |
		    (vec[ODSY_IRQ_FLAG] & 0xff));
	odsy_wr(odsy, ODSY_INT1_ADDR, HEART_INTR_ADDR);
	/* target fields 9..6, 19..16, 29..26 = HEART (trace value with widget 8) */
	odsy_wr(odsy, ODSY_INT_105C, 0x2398e639);
	odsy_wr(odsy, ODSY_INT1_DEST, odsy->int1044);
	odsy_wr(odsy, ODSY_FLAGS_MASK, ODSY_FLAGS_ENABLE);
	drm_info(&odsy->drm, "HEART vectors: error %u flag %u dma %u retrace %u ssync %u\n",
		 vec[0], vec[1], vec[2], vec[3], vec[4]);
	return 0;
err:
	odsy_irq_fini(odsy);
	return ret;
}
#else
void odsy_board_stop(struct odsy_device *odsy, const char *why, u32 a, u32 b)
{
	if (!READ_ONCE(odsy->dead))
		drm_err(&odsy->drm, "%s (%08x %08x): board stopped\n", why, a, b);
	WRITE_ONCE(odsy->dead, true);
}

int odsy_irq_init(struct odsy_device *odsy)
{
	return -ENODEV;
}

void odsy_irq_fini(struct odsy_device *odsy)
{
}
#endif
