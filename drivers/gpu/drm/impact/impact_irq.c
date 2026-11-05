// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT interrupts on the Octane (RE-PHASE2 §4): four HEART vectors
 * as mgras_attach connects them (MgrasGeneralInterrupt, low water,
 * MgrasRetraceHandler, MgrasHQ4ErrInterrupt) and the HQ4 destination
 * registers of MgrasSetHQ4IntrVectors [S].  Opt-in (irq=1); without it the
 * vblank timer and polling stand in.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/module.h>

#include <drm/drm_print.h>

#include "impact_drv.h"

static bool irq;
module_param(irq, bool, 0444);
MODULE_PARM_DESC(irq, "HEART interrupts for retrace and HQ status [S MgrasSetHQ4IntrVectors] (default off: vblank timer)");

#define IMPACT_IRQ_GENERAL	0
#define IMPACT_IRQ_LOWATER	1
#define IMPACT_IRQ_RETRACE	2
#define IMPACT_IRQ_ERROR	3

#define HQ_ERR_BITS		0x2000a200u	/* MgrasGeneralInterrupt error group [S] */
#define HEART_WIDGET		8	/* xtalk_intr_target_get: HEART [I] */
#define HEART_INTR_ADDR		0x80	/* ip30-xtalk.c HEART_INTR_ADDR */

#if IS_ENABLED(CONFIG_SGI_IP30)
#include <asm/sn/types.h>
#include <asm/sn/irq_alloc.h>

/* MgrasGeneralInterrupt [S]: status & mask, acknowledge per bit at 0x11028 */
static irqreturn_t impact_irq_general(int irqn, void *data)
{
	struct impact_device *p = data;
	u32 st = imp_rd32(p, IMP4_HQ_INTR_STATUS) & imp_rd32(p, IMP4_HQ_INTR_MASK);

	if (!st)
		return IRQ_NONE;
	if (st & HQ_ERR_BITS) {
		/* error causes are disabled after the report, as IRIX does */
		imp_wr32(p, IMP4_HQ_INTR_DISABLE, st & HQ_ERR_BITS);
		drm_err_ratelimited(&p->drm, "HQ4 error status 0x%08x\n", st & HQ_ERR_BITS);
	}
	imp_wr32(p, IMP4_HQ_INTR_ACK, st);
	wake_up_all(&p->fence_wq);
	return IRQ_HANDLED;
}

static irqreturn_t impact_irq_retrace(int irqn, void *data)
{
	impact_retrace(data);
	return IRQ_HANDLED;
}

static irqreturn_t impact_irq_lowater(int irqn, void *data)
{
	return IRQ_HANDLED;
}

static irqreturn_t impact_irq_error(int irqn, void *data)
{
	struct impact_device *p = data;

	drm_err_ratelimited(&p->drm, "HQ4 widget error interrupt\n");
	return IRQ_HANDLED;
}

static const irq_handler_t impact_irq_handlers[4] = {
	impact_irq_general, impact_irq_lowater, impact_irq_retrace, impact_irq_error,
};

static int impact_irq_alloc(struct impact_device *p)
{
	struct irq_alloc_info info = { };
	struct irq_domain *dom = irq_get_default_domain();

	if (!dom)
		return -ENODEV;
	return irq_domain_alloc_irqs(dom, 1, NUMA_NO_NODE, &info);
}

/* MgrasSetHQ4IntrVectors [S 0x83c..0x920] with the HEART vector numbers */
static void impact_irq_route(struct impact_device *p, const u32 vec[4])
{
	u32 hi = 0, lo = HEART_INTR_ADDR;

	imp_wr32(p, IMP4_HQ_IRQ_VECTORS, (vec[IMPACT_IRQ_GENERAL] & 0xff) |
		 (vec[IMPACT_IRQ_LOWATER] & 0xff) << 8 | (vec[IMPACT_IRQ_RETRACE] & 0xff) << 16);
	imp_wr32(p, IMP4_HQ_IRQ_DEST, 0x20000000 | (HEART_WIDGET & 0xf) << 24 | (hi & 0xffff));
	imp_wr32(p, IMP4_HQ_IRQ_ADDR, lo);
	imp_wr32(p, IMP4_WID_INTDEST_UPPER, (hi & 0xffff) | (HEART_WIDGET & 0xf) << 16 |
		 0x100000 | (vec[IMPACT_IRQ_ERROR] & 0xff) << 24);
	imp_wr32(p, IMP4_WID_INTDEST_LOWER, lo);
}

int impact_irq_init(struct impact_device *p)
{
	u32 vec[4];
	int i, ret;

	for (i = 0; i < 4; i++)
		p->irq[i] = -1;
	if (!irq || !p->chip->hq4)
		return 0;
	for (i = 0; i < 4; i++) {
		ret = impact_irq_alloc(p);
		if (ret < 0)
			goto err;
		p->irq[i] = ret;
		vec[i] = irq_get_irq_data(ret)->hwirq;
		ret = request_irq(p->irq[i], impact_irq_handlers[i], 0, "impact", p);
		if (ret) {
			irq_domain_free_irqs(p->irq[i], 1);
			p->irq[i] = -1;
			goto err;
		}
	}
	impact_irq_route(p, vec);
	imp_wr32(p, IMP4_HQ_INTR_ACK, HQ_ERR_BITS);
	imp_wr32(p, IMP4_HQ_INTR_MASK, HQ_ERR_BITS);
	p->irq_ok = true;
	drm_info(&p->drm, "HEART vectors %u/%u/%u/%u (general, low water, retrace, error)\n",
		 vec[0], vec[1], vec[2], vec[3]);
	return 0;
err:
	drm_warn(&p->drm, "no HEART interrupts (%d), using the vblank timer\n", ret);
	impact_irq_fini(p);
	return 0;
}

void impact_irq_fini(struct impact_device *p)
{
	int i;

	if (p->irq_ok) {
		impact_irq_retrace_enable(p, false);
		imp_wr32(p, IMP4_HQ_INTR_DISABLE, 0xffffffff);
	}
	for (i = 0; i < 4; i++) {
		if (p->irq[i] < 0)
			continue;
		free_irq(p->irq[i], p);
		irq_domain_free_irqs(p->irq[i], 1);
		p->irq[i] = -1;
	}
	p->irq_ok = false;
}
#else
int impact_irq_init(struct impact_device *p)
{
	int i;

	for (i = 0; i < 4; i++)
		p->irq[i] = -1;
	if (irq)
		drm_info(&p->drm, "irq=1 needs the Octane (HEART), using the vblank timer\n");
	return 0;
}

void impact_irq_fini(struct impact_device *p)
{
	p->irq_ok = false;
}
#endif

/* MgrasEnableRetraceInterrupts: VC3 display control bit 0 (MS §3 step 14) [T] */
void impact_irq_retrace_enable(struct impact_device *p, bool on)
{
	if (on)
		p->vc3_ctl |= IMP_VC3_DCTL_RETRACE_IRQ;
	else
		p->vc3_ctl &= ~IMP_VC3_DCTL_RETRACE_IRQ;
	if (!p->blanked || !p->edid_dpms)
		impact_vc3_write(p, IMP_VC3_DISPLAY_CTL, p->vc3_ctl);
}
