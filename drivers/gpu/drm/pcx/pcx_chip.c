// SPDX-License-Identifier: GPL-2.0
/*
 * Chip table of the PowerVR PCX1 / PCX2 render driver: every per chip /
 * revision difference is an entry field.  Built into the host tests too.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Limits: Source/pvrlims.h (REGION_PLANE_MIN / LIM), out of cache area
 * Source/win32/texif.c SetupOverflowArea(), ARBMODE Source/pcx/hwregs.c,
 * PCX2_003 features Source/texapi.c, Source/pcx/hwtexas.h.
 */

#include <linux/errno.h>
#include <linux/kernel.h>

#include "pcx_regs.h"

static const struct pcx_chip pcx_chips[] = {
	{
		.pci_id = PCX_PCI_PCX1, .chip = PCX_CHIP_PCX1, .rev = PCX_REV_PCX1,
		.name = "PCX1", .words_per_plane = 3, .min_planes = 35,
		.max_planes = 3730, .ooc_bytes = (3730 - 1024) * 16, .arbmode = 0x1,
		.pcx2_regs = false, .tlb_regions = false, .features = 0,
		.tested = false,
	}, {
		.pci_id = PCX_PCI_PCX2, .chip = PCX_CHIP_PCX2, .rev = PCX_REV_PCX2_002,
		.name = "PCX2_002", .words_per_plane = 4, .min_planes = 3,
		.max_planes = 11000, .ooc_bytes = (11000 - 1024) * 16, .arbmode = 0xd,
		.pcx2_regs = true, .tlb_regions = true,
		.features = PCX_FEAT_IEEE | PCX_FEAT_FILTER_REG | PCX_FEAT_FASTFOG |
			    PCX_FEAT_C_ERRATUM | PCX_FEAT_TLB_REGIONS,
		.tested = false,
	}, {
		.pci_id = PCX_PCI_PCX2, .chip = PCX_CHIP_PCX2, .rev = PCX_REV_PCX2_003,
		.name = "PCX2_003", .words_per_plane = 4, .min_planes = 3,
		.max_planes = 11000, .ooc_bytes = (11000 - 1024) * 16, .arbmode = 0xd,
		.pcx2_regs = true, .tlb_regions = true,
		.features = PCX_FEAT_IEEE | PCX_FEAT_FILTER_REG | PCX_FEAT_FASTFOG |
			    PCX_FEAT_SURF_BILINEAR | PCX_FEAT_BLEND_FACTORS |
			    PCX_FEAT_TEX_1555_444 | PCX_FEAT_TLB_REGIONS,
		.tested = false,
	},
};

const struct pcx_chip *pcx_chip_lookup(u16 pci_id, u32 rev)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pcx_chips); i++)
		if (pcx_chips[i].pci_id == pci_id && pcx_chips[i].rev == rev)
			return &pcx_chips[i];
	return NULL;
}


/*
 * A MIRROR bo is two parts of the same page rounded size, bank 0 then bank
 * 1 in its mapping, so neither part can reach into the other however the
 * size was given; TSP bos stay below the 2 MB the tags address
 */
int pcx_lmem_size(u64 size, u32 flags, u64 lmem_size, u64 page_size, struct pcx_lmem_size *ls)
{
	if (!size || size > lmem_size)
		return -EINVAL;
	ls->bank = ALIGN(size, page_size);
	ls->limit = lmem_size;
	if (flags & PCX_GEM_LOCAL_MIRROR)
		ls->limit = PCX_LMEM_BANK;
	if (flags & PCX_GEM_LOCAL_TSP)
		ls->limit = ls->limit < PCX_TSP_LIMIT ? ls->limit : PCX_TSP_LIMIT;
	if (ls->bank > ls->limit)
		return -EINVAL;
	ls->bytes = (flags & PCX_GEM_LOCAL_MIRROR) ? 2 * ls->bank : ls->bank;
	return 0;
}

/*
 * One render at a time in submission order; a head waiting for a foreign
 * fence holds the later jobs back until the fence signals or its wait
 * exceeds dep_timeout_ms (0: no limit)
 */
enum pcx_next pcx_queue_next(bool running, bool stopping, bool head, bool deps_pending,
			     s64 dep_wait_ms, u32 dep_timeout_ms)
{
	if (stopping || !head)
		return PCX_NEXT_IDLE;
	if (running)
		return PCX_NEXT_BUSY;
	if (!deps_pending)
		return PCX_NEXT_KICK;
	if (dep_timeout_ms && dep_wait_ms >= dep_timeout_ms)
		return PCX_NEXT_FAIL;
	return PCX_NEXT_WAIT;
}
