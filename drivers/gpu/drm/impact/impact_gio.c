// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT on Indigo2 (IP22/IP28): HPC3 accesses of the GIO kernel
 * (display/IRQ reference §7) through the Linux IP22 HPC3 mapping.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>

#include <asm/sgi/hpc3.h>
#include <asm/sgi/ioc.h>

#include "impact_drv.h"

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
