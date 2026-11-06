// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT on Indigo2 (IP22/IP28): HPC3 accesses of the GIO kernel and
 * the GIO interrupts (display/IRQ reference §7.3, §7.4) through the Linux
 * IP22 HPC3 mapping and GIO interrupt numbers.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/interrupt.h>

#include <drm/drm_print.h>

#include <asm/sgi/hpc3.h>
#include <asm/sgi/ioc.h>
#include <asm/sgi/ip22.h>

#include "impact_drv.h"

#define HQ3_ERR_BITS		0xe200u	/* MgrasGeneralInterrupt error group [T] */

/* IOC (EXT_IO) in PBUS PIO channel 6, as ip22-hpc.c maps it */
static struct sgioc_regs *impact_ioc(void)
{
	return (struct sgioc_regs *)hpc3c0->pbus_extregs[6];
}

/*
 * MgrasRetraceHandler on GIO, before the buffer select: EXT_IO 0x1fbd9900
 * polled until the slot's status bit is set (graphics slot bit 0, slot 0
 * bit 2), at most 10 x 1 us [S code, T read]; IP30 polls status bit 19.
 */
void impact_gio_vstate_wait(struct impact_device *p)
{
	u32 bit = p->gio_slot ? EXTIO_S0_STAT_0 : EXTIO_SG_STAT_0;
	int i;

	for (i = 0; i < 10 && !(impact_ioc()->extio & bit); i++)
		udelay(1);
}

/* Fullhouse INT2 in PBUS PIO channel 4; its byte 0x1f (Linux cmepol) is IRIX PORT_CONFIG */
static struct sgint_regs *impact_int2(void)
{
	return (struct sgint_regs *)hpc3c0->pbus_extregs[4];
}

/*
 * MgrasGeneralInterrupt on HQ3 [T accesses per bit, S order]: pending =
 * status & enable & 0x7fffff, one cause per call: bit 16 disabled only,
 * bits 19 and 6 acknowledged and disabled, the error group reported and
 * disabled (with the FIFO overflow message of 0x70004), bit 10 (swap
 * token) disabled, acknowledged with 0x401.  IRIX's wait on 0x70100 bit 6
 * and 0x70104 bit 0 for board +0x654 set is not ported (flag unknown).
 */
static irqreturn_t impact_gio_general(int irqn, void *data)
{
	static const struct { u32 bit; const char *what; } err[] = {
		{ BIT(9), "0xaad HQ ucode error" }, { BIT(13), "0xaae" },
		{ BIT(14), "0xaaf" }, { BIT(15), "0xab0" },
	};
	struct impact_device *p = data;
	const struct impact_chip *c = p->chip;
	u32 st = imp_rd32(p, c->intr_status) & imp_rd32(p, c->intr_mask) & 0x7fffff, f, i;

	if (!st)
		return IRQ_NONE;
	if (st & BIT(16)) {
		imp_wr32(p, c->intr_disable, BIT(16));
	} else if (st & BIT(19)) {
		imp_wr32(p, c->intr_ack, BIT(19));
		imp_wr32(p, c->intr_disable, BIT(19));
	} else if (st & BIT(6)) {
		imp_wr32(p, c->intr_ack, BIT(6));
		imp_wr32(p, c->intr_disable, BIT(6));
	} else if (st & HQ3_ERR_BITS) {
		f = imp_rd32(p, c->fifostatus);
		if ((f & 0x7f) == 0x7f)
			drm_err_ratelimited(&p->drm, "HQ3 CFIFO overflow, threshold 0x%x\n",
					    (f >> 22) & 0x7f);
		for (i = 0; i < ARRAY_SIZE(err); i++) {
			if (!(st & err[i].bit))
				continue;
			drm_err_ratelimited(&p->drm, "HQ3 error status 0x%04x (IRIX %s), disabled\n",
					    err[i].bit, err[i].what);
			imp_wr32(p, c->intr_disable, err[i].bit);
		}
	} else if (st & BIT(10)) {
		/* swap token 0x3700 done; the driver swaps by buffer select, not the token */
		imp_wr32(p, c->intr_disable, BIT(10));
		imp_wr32(p, c->intr_ack, BIT(10) | BIT(0));
	} else {
		drm_dbg_driver(&p->drm, "unexpected HQ3 interrupt, status & mask 0x%08x\n", st);
		return IRQ_NONE;
	}
	wake_up_all(&p->fence_wq);
	return IRQ_HANDLED;
}

/*
 * MgrasRetraceInterrupt [T]: the retrace work, then the slot's retrace
 * clear bit in PORT_CONFIG (graphics slot 0x08, slot 0 0x10) cleared and
 * set again: R8, W8 & ~bit, R8, W8 | bit.
 */
static irqreturn_t impact_gio_retrace(int irqn, void *data)
{
	struct impact_device *p = data;
	struct sgint_regs *int2 = impact_int2();
	u8 bit = p->gio_slot ? 0x10 : 0x08, v;

	impact_retrace(p);
	v = int2->cmepol;
	int2->cmepol = v & ~bit;
	v = int2->cmepol;
	int2->cmepol = v | bit;
	return IRQ_HANDLED;
}

/*
 * MgrasSetGioVectors: GIO level 1 (the slot's gio_device line, LIO0 bit 6)
 * general, level 2 (LIO1 bit 7) retrace [S code, T calls].  Level 0
 * (MgrasFIFOInterrupt, FIFO flow control by enable bits 26/27/30/31) is not
 * requested: the driver keeps those enables clear and polls the FIFO level.
 * Enabled causes: the error group, as IRIX's 0x4400e200 without the flow
 * control bits.
 */
int impact_gio_irq_init(struct impact_device *p)
{
	const struct impact_chip *c = p->chip;
	int ret;

	ret = request_irq(p->gio_irq, impact_gio_general, IRQF_SHARED, "impact", p);
	if (ret)
		goto err;
	p->irq[0] = p->gio_irq;
	ret = request_irq(SGI_GIO_2_IRQ, impact_gio_retrace, 0, "impact retrace", p);
	if (ret)
		goto err;
	p->irq[2] = SGI_GIO_2_IRQ;
	imp_wr32(p, c->intr_ack, HQ3_ERR_BITS);
	imp_wr32(p, c->intr_mask, HQ3_ERR_BITS);
	p->irq_ok = true;
	drm_info(&p->drm, "GIO interrupts %d (general), %d (retrace)\n", p->irq[0], p->irq[2]);
	return 0;
err:
	drm_warn(&p->drm, "no GIO interrupts (%d), using the vblank timer\n", ret);
	impact_gio_irq_fini(p);
	return 0;
}

void impact_gio_irq_fini(struct impact_device *p)
{
	int i;

	if (p->irq_ok) {
		impact_irq_retrace_enable(p, false);
		imp_wr32(p, p->chip->intr_disable, 0xffffffff);
	}
	for (i = 0; i < 4; i++) {
		if (p->irq[i] < 0)
			continue;
		free_irq(p->irq[i], p);
		p->irq[i] = -1;
	}
	p->irq_ok = false;
}
