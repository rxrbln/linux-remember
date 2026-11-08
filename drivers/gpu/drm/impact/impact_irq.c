// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT interrupts on the Octane (RE-PHASE2 §4): four HEART vectors
 * as mgras_attach connects them (MgrasGeneralInterrupt, low water,
 * MgrasRetraceHandler, MgrasHQ4ErrInterrupt) and the HQ4 destination
 * registers of MgrasSetHQ4IntrVectors [S].  On by default on the Octane
 * (the GE bring-up needs real vectors); irq=0: the vblank timer and polling.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/module.h>

#include <drm/drm_print.h>

#include "impact_drv.h"

static int irq = -1;
module_param(irq, int, 0444);
MODULE_PARM_DESC(irq, "Interrupts for retrace and HQ status: Octane HEART vectors [S MgrasSetHQ4IntrVectors], Indigo2 GIO levels 1/2 [S MgrasSetGioVectors, T handlers]; the Octane GE bring-up needs them (vector 0 locks the XIO fabric [T hw]) (default -1: on for the Octane, off on GIO: vblank timer)");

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

/*
 * MgrasGeneralInterrupt [S mgras.o 0x7fa4]: pending = status & mask, one
 * cause per call in this order: bit 16 (DMA flag), bit 28, bit 10 (swap
 * token: disable 0x400, ack 0x401), the error group (ack, report and
 * disable per bit; IRIX then calls mgras_error unless bit 14 was set, not
 * ported), bit 19; anything else is not acknowledged.
 */
/*
 * Storm guard: an interrupt that keeps firing holds a CPU in its handler
 * (retrace and low water touch no register) and locks the box without
 * a trace; past 5000 per second the line is disabled and reported.
 */
static bool impact_irq_storm(struct impact_device *p, int i)
{
	static const char *const name[4] = { "general", "low water", "retrace", "error" };
	struct impact_irq_rate *r = &p->irq_rate[i];

	if (time_after(jiffies, r->window + HZ)) {
		r->window = jiffies;
		r->count = 0;
	}
	r->total++;
	if (++r->count < 5000)
		return false;
	disable_irq_nosync(p->irq[i]);
	pr_emerg("impact-drm: %s interrupt storm (%u in 1 s, %llu total), line disabled\n",
		 name[i], r->count, r->total);
	return true;
}

static irqreturn_t impact_irq_general_body(int irqn, void *data)
{
	static const struct { u32 bit; const char *what; } err[] = {
		{ BIT(29), "0xaa5" }, { BIT(9), "0xaa6" }, { BIT(13), "0xaa7" },
		{ BIT(14), "0xaa8" }, { BIT(15), "0xaa9" },
	};
	struct impact_device *p = data;
	u32 st, i;

	if (impact_irq_storm(p, IMPACT_IRQ_GENERAL))
		return IRQ_HANDLED;
	st = imp_rd32(p, IMP4_HQ_INTR_STATUS) & imp_rd32(p, IMP4_HQ_INTR_MASK);
	if (!st)
		return IRQ_NONE;
	atomic_or(st, &p->hq_seen);
	if (st & BIT(16)) {
		imp_wr32(p, IMP4_HQ_INTR_ACK, BIT(16));
	} else if (st & BIT(28)) {
		imp_wr32(p, IMP4_HQ_INTR_ACK, BIT(28));
	} else if (st & BIT(10)) {
		/* swap token 0x3700 done: MgrasGeneralInterrupt 0x11048 = 0x400, 0x11028 = 0x401, SchedSwapBufFinish [S] */
		imp_wr32(p, IMP4_HQ_INTR_DISABLE, BIT(10));
		imp_wr32(p, IMP4_HQ_INTR_ACK, BIT(10) | BIT(0));
		impact_swap_token_done(p);
	} else if (st & HQ_ERR_BITS) {
		imp_wr32(p, IMP4_HQ_INTR_ACK, st & HQ_ERR_BITS);
		/* bit 29: IRIX dumps HEART's flow control (+0x40..+0x80) and ISR / IMSR (0x81a4 [S]) */
		if (st & BIT(29))
			drm_err_once(&p->drm,
				     "HQ4 bit 29: HEART FC mode %llx timer %llx addr %llx/%llx credit %llx/%llx status %llx isr %llx imsr %llx\n",
				     impact_heart_rd(0x40), impact_heart_rd(0x48), impact_heart_rd(0x50),
				     impact_heart_rd(0x58), impact_heart_rd(0x60), impact_heart_rd(0x68),
				     impact_heart_rd(0x80), impact_heart_rd(0x10030), impact_heart_rd(0x10038));
		for (i = 0; i < ARRAY_SIZE(err); i++) {
			if (!(st & err[i].bit))
				continue;
			drm_err_ratelimited(&p->drm, "HQ4 error status 0x%08x (IRIX %s), disabled\n",
					    err[i].bit, err[i].what);
			imp_wr32(p, IMP4_HQ_INTR_DISABLE, err[i].bit);
			if (err[i].bit == BIT(14))
				break;
		}
	} else if (st & BIT(19)) {
		imp_wr32(p, IMP4_HQ_INTR_ACK, BIT(19));
	} else {
		drm_dbg_driver(&p->drm, "unexpected HQ4 interrupt, status & mask 0x%08x\n", st);
		return IRQ_NONE;
	}
	wake_up_all(&p->fence_wq);
	return IRQ_HANDLED;
}

static irqreturn_t impact_irq_general(int irqn, void *data)
{
	const char *bc = impact_bc_enter("irq general");
	irqreturn_t r;

	r = impact_irq_general_body(irqn, data);
	impact_bc_leave(bc);
	return r;
}

/* MgrasRetraceHandler writes no acknowledge [S]; the periodic mgras_update_pp1ccv is not ported */
static irqreturn_t impact_irq_retrace(int irqn, void *data)
{
	if (!impact_irq_storm(data, IMPACT_IRQ_RETRACE))
		impact_retrace(data);
	return IRQ_HANDLED;
}

static irqreturn_t impact_irq_lowater_body(int irqn, void *data)
{
	if (!impact_irq_storm(data, IMPACT_IRQ_LOWATER))
		impact_fifo_lowater_irq(data);
	return IRQ_HANDLED;
}

static irqreturn_t impact_irq_lowater(int irqn, void *data)
{
	const char *bc = impact_bc_enter("irq low water");
	irqreturn_t r;

	r = impact_irq_lowater_body(irqn, data);
	impact_bc_leave(bc);
	return r;
}

static irqreturn_t impact_irq_error(int irqn, void *data)
{
	struct impact_device *p = data;

	if (impact_irq_storm(p, IMPACT_IRQ_ERROR))
		return IRQ_HANDLED;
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

/*
 * MgrasSetHQ4IntrVectors [S mgras_init.o 0x86c..0x8c0]: 0x11070 = low water
 * 7:0 | general 15:8 | retrace 23:16 (board +0x7da/+0x7d8/+0x7dc as
 * mgras_attach stores them, 0x6e4..0x710), with the HEART vector numbers;
 * the words for 0x11070, 0x11060, 0x11068, widget 0x30, 0x38.
 */
static void impact_irq_words(const u32 vec[4], u32 w[5])
{
	u32 hi = 0, lo = HEART_INTR_ADDR;

	w[0] = (vec[IMPACT_IRQ_LOWATER] & 0xff) | (vec[IMPACT_IRQ_GENERAL] & 0xff) << 8 |
	       (vec[IMPACT_IRQ_RETRACE] & 0xff) << 16;
	w[1] = 0x20000000 | (HEART_WIDGET & 0xf) << 24 | (hi & 0xffff);
	w[2] = lo;
	w[3] = (hi & 0xffff) | (HEART_WIDGET & 0xf) << 16 | 0x100000 | (vec[IMPACT_IRQ_ERROR] & 0xff) << 24;
	w[4] = lo;
}

static void impact_irq_route(struct impact_device *p, const u32 vec[4])
{
	u32 w[5];

	impact_irq_words(vec, w);
	imp_wr32(p, IMP4_HQ_IRQ_VECTORS, w[0]);
	imp_wr32(p, IMP4_HQ_IRQ_DEST, w[1]);
	imp_wr32(p, IMP4_HQ_IRQ_ADDR, w[2]);
	imp_wr32(p, IMP4_WID_INTDEST_UPPER, w[3]);
	imp_wr32(p, IMP4_WID_INTDEST_LOWER, w[4]);
}

/*
 * GFX_INITIALIZE's MgrasSetHQ4IntrVectors words [T sequence]: the HEART
 * vectors; without interrupts vector 0 to HEART, only for a bring-up
 * without the GE: with it MgrasStart's save request locks the XIO fabric
 * [T hw] (impact_ge_init_hw refuses ge=1 without irq_ok).
 */
void impact_irq_vector_words(struct impact_device *p, u32 w[5])
{
	static const u32 none[4];

	impact_irq_words(p->irq_ok ? p->irq_vec : none, w);
}

int impact_irq_init(struct impact_device *p)
{
	u32 *vec = p->irq_vec;
	int i, ret;

	for (i = 0; i < 4; i++)
		p->irq[i] = -1;
	if (!irq || p->chip->irq != IMPACT_IRQ_XIO)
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
	/* keeps the enables GFX_INITIALIZE set (0x3008a200 incl. the ctxsw bits 19/28) */
	imp_wr32(p, IMP4_HQ_INTR_MASK, imp_rd32(p, IMP4_HQ_INTR_MASK) | HQ_ERR_BITS);
	p->irq_ok = true;
	drm_info(&p->drm, "HEART vectors %u/%u/%u/%u (general, low water, retrace, error)\n",
		 vec[0], vec[1], vec[2], vec[3]);
	return 0;
err:
	drm_warn(&p->drm, "no HEART interrupts (%d), using the vblank timer\n", ret);
	impact_irq_fini(p);
	return 0;
}

/*
 * Hold the board's interrupts (all: an Xbow link reset; general only: a
 * context switch, which IRIX runs at splhi and which polls the status
 * bits itself) and release them again.  Process context.
 */
void impact_irq_hold(struct impact_device *p, bool all, bool hold)
{
	int i;

	if (!p->irq_ok)
		return;
	for (i = 0; i < 4; i++) {
		if (p->irq[i] < 0 || (!all && i != IMPACT_IRQ_GENERAL))
			continue;
		if (hold)
			disable_irq(p->irq[i]);
		else
			enable_irq(p->irq[i]);
	}
}

void impact_irq_fini(struct impact_device *p)
{
	int i;

	/* a board that hangs the bus takes no further access */
	if (p->irq_ok && !p->board_dead) {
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
void impact_irq_vector_words(struct impact_device *p, u32 w[5])
{
	memset(w, 0, 5 * sizeof(*w));
}

int impact_irq_init(struct impact_device *p)
{
	int i;

	for (i = 0; i < 4; i++)
		p->irq[i] = -1;
	if (irq <= 0)
		return 0;
	if (p->chip->irq == IMPACT_IRQ_GIO)
		return impact_gio_irq_init(p);
	drm_info(&p->drm, "irq=1: no interrupt connection for this board, using the vblank timer\n");
	return 0;
}

void impact_irq_fini(struct impact_device *p)
{
	impact_gio_irq_fini(p);
	p->irq_ok = false;
}

void impact_irq_hold(struct impact_device *p, bool all, bool hold)
{
}
#endif

/* MgrasEnableRetraceInterrupts: VC3 display control bit 0 (MS §3 step 14) [T] */
void impact_irq_retrace_enable(struct impact_device *p, bool on)
{
	WRITE_ONCE(p->retrace_irq, on);
	if (!p->blanked || !p->edid_dpms)
		impact_vc3_dctl_write(p);
}

/*
 * VC3 display control: the driver's word with the retrace interrupt bit of
 * the vblank state, computed and written under swap_lock, so a vblank
 * enable from the vblank path and a mode set under hw_lock lose no bit.
 */
void impact_vc3_dctl_write(struct impact_device *p)
{
	unsigned long flags;
	u32 v;

	spin_lock_irqsave(&p->swap_lock, flags);
	v = (p->vc3_ctl & ~IMP_VC3_DCTL_RETRACE_IRQ) | (READ_ONCE(p->retrace_irq) ? IMP_VC3_DCTL_RETRACE_IRQ : 0);
	__impact_vc3_write(p, IMP_VC3_DISPLAY_CTL, v);
	spin_unlock_irqrestore(&p->swap_lock, flags);
}
