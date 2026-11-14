// SPDX-License-Identifier: GPL-2.0
/*
 * Register programming of the PowerVR PCX1 / PCX2 render driver: the
 * initialisation of HWSetupBunchOfISPRegs() and the vendor VxD's per
 * render sequence, as verified by the owner's PoC on a PCX2
 * (Examples/pcx2-triangle.c hw_init(), tlb_program(), render()).  Built
 * into the host tests too (tools/pcx).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/io.h>
#include <linux/string.h>

#include "pcx_regs.h"

#define PCX_W(regs, idx, v)	writel(v, (regs) + 4 * (idx))
#define PCX_R(regs, idx)	readl((regs) + 4 * (idx))

/*
 * GUIDE 2.2 order: tables, interrupt mask, local memory bases, then the
 * PCX2 registers, TMEM_SETUP after those ("otherwise the system locks up
 * when attempting to do a read from TMEM", hwregs.c), filter, arbiter
 */
void pcx_hw_init(void __iomem *regs, const struct pcx_chip *chip, struct pcx_hw_shadow *sh)
{
	unsigned int i;

	memset(sh, 0, sizeof(*sh));

	for (i = 0; i < PCX_FOG_ENTRIES; i++)
		PCX_W(regs, PCX_FOG_TABLE + i, pcx_fog_table[i]);
	for (i = 0; i < PCX_RECIPROCAL_ENTRIES; i++)
		PCX_W(regs, PCX_DIVIDER_TABLE + i, pcx_reciprocal_table[i]);

	PCX_W(regs, PCX_INTMASK, PCX_INT_EOR);
	PCX_W(regs, PCX_ISP_BASE, PCX_ISP_BASE_INIT);
	PCX_W(regs, PCX_PREC_BASE, 0);
	PCX_W(regs, PCX_TMEM_REFRESH, PCX_TMEM_REFRESH_INIT);
	PCX_W(regs, PCX_XCLIP, 0);
	if (chip->pcx2_regs) {
		PCX_W(regs, PCX_CLKSELECT, 0);
		PCX_W(regs, PCX_IEEEFP, PCX_IEEE_DEFAULT);
		PCX_W(regs, PCX_PCI21COMP, 0);
		PCX_W(regs, PCX_POWERDOWN, 1);
	}
	PCX_W(regs, PCX_TMEM_SETUP, PCX_TMEM_4M);
	if (chip->pcx2_regs) {
		PCX_W(regs, PCX_BILINEAR, 3);
		PCX_W(regs, PCX_FASTFOG, 0);
	}
	PCX_W(regs, PCX_ARBMODE, chip->arbmode);
	PCX_W(regs, PCX_FOGAMOUNT, 0);
	PCX_W(regs, PCX_FOGCOL, 0);
	PCX_W(regs, PCX_CAMERA, PCX_CAMERA_MAX);
	memcpy(sh->fog, pcx_fog_table, sizeof(sh->fog));
	sh->fog_valid = true;
}

/* An identical table (memcmp of 128 words) is not uploaded again */
void pcx_hw_fog_table(void __iomem *regs, const u32 *table, struct pcx_hw_shadow *sh)
{
	unsigned int i;

	if (sh->fog_valid && !memcmp(sh->fog, table, sizeof(sh->fog)))
		return;
	for (i = 0; i < PCX_FOG_ENTRIES; i++)
		PCX_W(regs, PCX_FOG_TABLE + i, table[i]);
	memcpy(sh->fog, table, sizeof(sh->fog));
	sh->fog_valid = true;
}

/*
 * Every slot is written: slots past the allocation repeat its first TLB
 * page, so any ISP space offset reads the client's own buffer.  Page
 * numbers only, PAGE_CTRL = top address byte | page size (VxD, VERIFIED).
 */
void pcx_hw_tlb(void __iomem *regs, u64 dma, u32 alloc)
{
	unsigned int i;

	PCX_W(regs, PCX_PAGE_CTRL, PCX_PAGE_CTRL_VALUE(dma));
	for (i = 0; i < PCX_TLB_SLOTS; i++) {
		u64 off = (u64)i << PCX_TLB_PAGE_SHIFT;

		if (off >= alloc)
			off = 0;
		PCX_W(regs, PCX_TLB + i, (u32)((dma + off) >> 12));
	}
}

static void pcx_hw_reg(void __iomem *regs, struct pcx_hw_shadow *sh, u32 idx, u32 v)
{
	if (idx >= PCX_SHADOW_REGS) {
		PCX_W(regs, idx, v);
		return;
	}
	if (sh->written[idx] && sh->reg[idx] == v) {
		sh->skipped++;
		return;
	}
	PCX_W(regs, idx, v);
	sh->reg[idx] = v;
	sh->written[idx] = 1;
	sh->writes++;
}

/*
 * Per render registers, then PAGE_CTRL and the TLB (VxD order); values
 * the shadow says are in the chip already are skipped, the TLB is only
 * rewritten for another PARAM allocation
 */
void pcx_hw_program(void __iomem *regs, const struct pcx_chip *chip,
		    const struct pcx_render *r, struct pcx_hw_shadow *sh)
{
	sh->writes = 0;
	sh->skipped = 0;
	pcx_hw_reg(regs, sh, PCX_PACKMODE, r->packmode);
	pcx_hw_reg(regs, sh, PCX_SOFADDR, r->sofaddr);
	pcx_hw_reg(regs, sh, PCX_LSTRIDE, r->lstride);
	pcx_hw_reg(regs, sh, PCX_XCLIP, r->xclip);
	pcx_hw_reg(regs, sh, PCX_FOGAMOUNT, r->fogamount);
	pcx_hw_reg(regs, sh, PCX_FOGCOL, r->fogcol);
	pcx_hw_reg(regs, sh, PCX_CAMERA, r->camera);
	if (chip->pcx2_regs) {
		pcx_hw_reg(regs, sh, PCX_BILINEAR, r->bilinear);
		pcx_hw_reg(regs, sh, PCX_FASTFOG, r->fastfog);
		pcx_hw_reg(regs, sh, PCX_IEEEFP, r->ieeefp);
	}
	pcx_hw_reg(regs, sh, PCX_OBJECT_OFFSET, r->object_offset);
	if (sh->tlb_valid && sh->tlb_dma == r->param_dma && sh->tlb_alloc == r->param_alloc) {
		sh->skipped += PCX_TLB_SLOTS + 1;
		return;
	}
	pcx_hw_tlb(regs, r->param_dma, r->param_alloc);
	sh->tlb_dma = r->param_dma;
	sh->tlb_alloc = r->param_alloc;
	sh->tlb_valid = true;
	sh->writes += PCX_TLB_SLOTS + 1;
}

/* 1, 0, then >= 64 bus clocks: the PoC's 1000 ID reads (VERIFIED) */
void pcx_hw_softreset(void __iomem *regs, unsigned int reads)
{
	unsigned int i;

	PCX_W(regs, PCX_SOFTRESET, 1);
	PCX_W(regs, PCX_SOFTRESET, 0);
	for (i = 0; i < reads; i++)
		(void)PCX_R(regs, PCX_ID);
}

/*
 * After the pulse: the pulse leaves INTSTATUS bit 0 set, reading INTSTATUS
 * after it (not before) makes the next end of render bit mean this render
 * (VERIFIED).  Then the kick, STARTRENDER = 0 (the write triggers).
 * Returns the INTSTATUS value read.
 */
u32 pcx_hw_start(void __iomem *regs)
{
	u32 status = PCX_R(regs, PCX_INTSTATUS);

	PCX_W(regs, PCX_STARTRENDER, 0);
	return status;
}
