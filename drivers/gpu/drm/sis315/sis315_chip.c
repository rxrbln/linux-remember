// SPDX-License-Identifier: GPL-2.0
/*
 * Per chip and per family tables of the SiS 310 family render driver.
 *
 * Family codes, init lists, end of list / cache clear sequences and the
 * 3D register map from docs/sis315 3D-NOTES.md (STATIC) and
 * TRACE-NOTES.md (TRACED); video memory sizing from sisfb.  Every entry
 * not run on hardware is marked untested.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/slab.h>

#include <drm/drm_managed.h>

#include "sis315_drv.h"

#define PCI_HOST_SI_650		0x0650
#define PCI_HOST_SI_651		0x0651
#define PCI_HOST_SI_660		0x0660
#define PCI_HOST_SI_661		0x0661
#define PCI_HOST_SI_740		0x0740
#define PCI_HOST_SI_741		0x0741
#define PCI_HOST_SI_760		0x0760
#define PCI_HOST_SI_761		0x0761

/*
 * GetChipVer of sisgl.dll maps the display driver's chip word to a family
 * and sub id; on Linux the 650 and 660 parts are told apart by their
 * north bridge like sisfb does.  Variants missing in the vendor table
 * (741, 761, unknown bridges) get no 3D.  Entries with a host id come
 * before the catch-all entry of the same PCI id.
 */
static const struct sis315_chip sis315_chips[] = {
	{ 0x0310, 0, "315H", SIS315_FAMILY_310, SIS315_CHIP_NONE,
	  SIS315_VRAM_SR14_315, 0, false, false },
	{ 0x0315, 0, "315", SIS315_FAMILY_315, SIS315_CHIP_NONE,
	  SIS315_VRAM_SR14_315, 0, false, false },
	{ 0x0325, 0, "315PRO", SIS315_FAMILY_325, SIS315_CHIP_NONE,
	  SIS315_VRAM_SR14_315, 0, true, false },
	{ 0x0330, 0, "330", SIS315_FAMILY_330, SIS315_CHIP_330,
	  SIS315_VRAM_SR14_330, 0, true, false },
	{ 0x6325, PCI_HOST_SI_740, "740", SIS315_FAMILY_325, SIS315_CHIP_740,
	  SIS315_VRAM_SR14_650, 0, true, false },
	{ 0x6325, PCI_HOST_SI_650, "650", SIS315_FAMILY_325, SIS315_CHIP_650,
	  SIS315_VRAM_SR14_650, 0, true, false },
	{ 0x6325, PCI_HOST_SI_651, "651/M650", SIS315_FAMILY_325, SIS315_CHIP_650,
	  SIS315_VRAM_SR14_650, 0, true, false },
	{ 0x6325, 0, "650 family", SIS315_FAMILY_UNKNOWN, SIS315_CHIP_NONE,
	  SIS315_VRAM_SR14_650, 0, false, false },
	{ 0x6330, PCI_HOST_SI_661, "661", SIS315_FAMILY_325, SIS315_CHIP_661,
	  SIS315_VRAM_CR79, 0, true, false },
	{ 0x6330, PCI_HOST_SI_660, "660", SIS315_FAMILY_330, SIS315_CHIP_660,
	  SIS315_VRAM_CR79_LFB, 8, true, false },
	{ 0x6330, PCI_HOST_SI_760, "760", SIS315_FAMILY_330, SIS315_CHIP_760,
	  SIS315_VRAM_CR79_LFB, 8, true, false },
	{ 0x6330, PCI_HOST_SI_741, "741", SIS315_FAMILY_UNKNOWN, SIS315_CHIP_NONE,
	  SIS315_VRAM_CR79, 0, false, false },
	{ 0x6330, PCI_HOST_SI_761, "761", SIS315_FAMILY_UNKNOWN, SIS315_CHIP_NONE,
	  SIS315_VRAM_CR79_LFB, 0, false, false },
	{ 0x6330, 0, "660 family", SIS315_FAMILY_UNKNOWN, SIS315_CHIP_NONE,
	  SIS315_VRAM_CR79_LFB, 0, false, false },
};

const struct sis315_chip *sis315_chip_lookup(u16 pci_id, u16 host_id)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sis315_chips); i++) {
		const struct sis315_chip *c = &sis315_chips[i];

		if (c->pci_id == pci_id && (!c->host_id || c->host_id == host_id))
			return c;
	}
	return NULL;
}

/* ================================================================
 * Init lists (TRACE-NOTES.md "Command stream structure", Init310HW3D)
 */

#define FLT_1		0x3f800000
#define STAGE(s)	(0x8ba0 + SIS315_TEX_STAGE_SIZE * (s))

static const struct sis315_reg_write sis315_init_325[] = {
	{ 0x8a84, 0x04000000 }, { 0x8b00, 0x001000a0 }, { 0x8b04, 0x00592140 },
	{ 0x8b64, 0x60000000 }, { 0x8b08, 0xf0030000 }, { 0x8b0c, 0xffffffff },
	{ 0x8b24, 0xffffffff }, { 0x8b18, 0x07000000 }, { 0x8b20, 0x0c000000 },
	{ 0x8b38, 0x00008000 }, { 0x8b3c, 0x04000000 }, { 0x8b5c, 0x00010001 },
	{ 0x8b60, 0x00000000 }, { 0x8d30, 0x00000000 },
	{ STAGE(0), 0x00030004 }, { STAGE(0) + 4, 0 }, { STAGE(0) + 8, 0 },
	{ 0x8d34, 0x60510500 }, { 0x8d44, 0x18c6a000 },
	{ STAGE(1), 0x00030000 }, { STAGE(1) + 4, 0 }, { STAGE(1) + 8, 0 },
	{ 0x8d38, 0x14515400 }, { 0x8d48, 0x18c6a000 },
	{ STAGE(2), 0x00030000 }, { STAGE(2) + 4, 0 }, { STAGE(2) + 8, 0 },
	{ 0x8d3c, 0x14515400 }, { 0x8d4c, 0x18c6a000 },
	{ STAGE(3), 0x00030000 }, { STAGE(3) + 4, 0 }, { STAGE(3) + 8, 0 },
	{ 0x8d40, 0x14515400 }, { 0x8d50, 0x18c6a000 },
	{ 0x9400, 0x00000000 }, { 0x9404, 0x0002a808 }, { 0x9a00, 0x00004000 },
	{ 0x9a04, 0xfffff000 },
	{ 0x8b90, 0x00f0f0f0 }, { 0x8b94, 0x0000f0f0 }, { 0x8b98, 0xf1111f1f },
};

/* Untested: the 325 list with the TRACED 330 values and additions, without
 * the 0x400 combiner registers (the 330 uses 8d90..)
 */
static const struct sis315_reg_write sis315_init_330[] = {
	{ 0x8a84, 0x84060000 }, { 0x8b00, 0x203180a4 }, { 0x8b04, 0x06802040 },
	{ 0x8b64, 0x60000000 }, { 0x8b08, 0xf0030000 }, { 0x8b0c, 0xffffffff },
	{ 0x8b24, 0xffffffff }, { 0x8b18, 0x07000000 }, { 0x8b20, 0x0c000000 },
	{ 0x8b38, 0x00008000 }, { 0x8b3c, 0x04000000 }, { 0x8b5c, 0x00010001 },
	{ 0x8b60, 0x00000000 },
	{ STAGE(0), 0x00030004 }, { STAGE(0) + 4, 0 }, { STAGE(0) + 8, 0 },
	{ STAGE(1), 0x00030000 }, { STAGE(1) + 4, 0 }, { STAGE(1) + 8, 0 },
	{ STAGE(2), 0x00030000 }, { STAGE(2) + 4, 0 }, { STAGE(2) + 8, 0 },
	{ STAGE(3), 0x00030000 }, { STAGE(3) + 4, 0 }, { STAGE(3) + 8, 0 },
	{ 0x9400, 0x00000000 }, { 0x9404, 0x00135008 }, { 0x9a00, 0x00004000 },
	{ 0x9a04, 0xfffff000 },
	{ 0x8b90, 0xfe000000 }, { 0x8b94, 0x0000f0f0 }, { 0x8b98, 0xf1111f1f },
	{ 0x8b9c, 0xfe000031 }, { 0x8a8c, 0x40000000 }, { 0x9900, 0x00000000 },
	{ 0x8e90, 0xf8000018 }, { 0x8aa4, 0x0000ffff },
	{ 0x8d78, FLT_1 }, { 0x8d7c, 0x42800000 }, { 0x8d80, FLT_1 },
	{ 0x9940, FLT_1 }, { 0x9944, 0 }, { 0x9948, 0 }, { 0x994c, FLT_1 },
};

/* ================================================================
 * 3D register map
 */

#define FAM_325		0x1
#define FAM_330		0x2
#define FAM_BOTH	(FAM_325 | FAM_330)

struct sis315_reg_range {
	u16 first, last;
	u8 cls;
	u8 fams;
};

/*
 * Registers written by the vendor ICD / D3D HAL with a known role.
 * Everything else, the AGP vertex buffer 0x8ac0-0x8ad0, the surface
 * registers 0x8aec-0x8af4 and 0x8a90-0x8a9c (roles OPEN) stays refused.
 */
static const struct sis315_reg_range sis315_reg_ranges[] = {
	{ 0x8a84, 0x8a84, SIS315_R_8A84, FAM_BOTH },
	{ 0x8a88, 0x8a8c, SIS315_R_FREE, FAM_BOTH },
	{ 0x8aa4, 0x8aa4, SIS315_R_FREE, FAM_330 },
	{ 0x8aa8, 0x8ab4, SIS315_R_FREE, FAM_BOTH },	/* vertex format */
	{ 0x8ab8, 0x8abc, SIS315_R_FREE, FAM_330 },	/* 660 slots */
	{ 0x8ad4, 0x8ad8, SIS315_R_ZERO, FAM_330 },
	{ 0x8adc, 0x8adc, SIS315_R_FREE, FAM_BOTH },
	{ 0x8ae0, 0x8ae0, SIS315_R_TRACK, FAM_BOTH },	/* vertex size */
	{ 0x8ae4, 0x8ae8, SIS315_R_FREE, FAM_BOTH },	/* primitive */
	{ 0x8b00, 0x8b00, SIS315_R_TRACK, FAM_BOTH },	/* enables */
	{ 0x8b04, 0x8b04, SIS315_R_FREE, FAM_BOTH },
	{ 0x8b08, 0x8b08, SIS315_R_TRACK, FAM_BOTH },	/* Z pitch, func, width */
	{ 0x8b0c, 0x8b10, SIS315_R_FREE, FAM_BOTH },	/* Z/stencil masks */
	{ 0x8b14, 0x8b14, SIS315_R_Z_ADDR, FAM_BOTH },
	{ 0x8b18, 0x8b1c, SIS315_R_FREE, FAM_BOTH },	/* alpha test */
	{ 0x8b20, 0x8b20, SIS315_R_TRACK, FAM_BOTH },	/* colour pitch, format, ROP */
	{ 0x8b24, 0x8b24, SIS315_R_FREE, FAM_BOTH },	/* colour mask */
	{ 0x8b28, 0x8b28, SIS315_R_COLOR_ADDR, FAM_BOTH },
	{ 0x8b2c, 0x8b34, SIS315_R_FREE, FAM_BOTH },
	{ 0x8b38, 0x8b48, SIS315_R_FREE, FAM_BOTH },	/* fog */
	{ 0x8b50, 0x8b54, SIS315_R_FREE, FAM_BOTH },	/* stencil */
	{ 0x8b5c, 0x8b60, SIS315_R_FREE, FAM_BOTH },	/* blend */
	{ 0x8b64, 0x8b68, SIS315_R_TRACK, FAM_BOTH },	/* clip */
	{ 0x8b90, 0x8b98, SIS315_R_FREE, FAM_BOTH },
	{ 0x8b9c, 0x8b9c, SIS315_R_FREE, FAM_330 },
	{ 0x8d30, 0x8d50, SIS315_R_FREE, FAM_325 },	/* combiners */
	{ 0x8d60, 0x8d60, SIS315_R_ENDLIST, FAM_BOTH },
	{ 0x8d64, 0x8d64, SIS315_R_PRIMEND, FAM_BOTH },
	{ 0x8d68, 0x8d80, SIS315_R_FREE, FAM_330 },	/* 3D clip floats */
	{ 0x8d90, 0x8dfc, SIS315_R_FREE, FAM_330 },	/* 330 combiners */
	{ 0x8e90, 0x8ef0, SIS315_R_FREE, FAM_330 },
	{ 0x9400, 0x941c, SIS315_R_FREE, FAM_BOTH },	/* T&L viewport */
	{ 0x95a0, 0x9630, SIS315_R_FREE, FAM_BOTH },	/* T&L matrices */
	{ 0x9900, 0x9930, SIS315_R_FREE, FAM_BOTH },	/* lights */
	{ 0x9940, 0x994c, SIS315_R_FREE, FAM_330 },
	{ 0x9a00, 0x9aac, SIS315_R_FREE, FAM_BOTH },	/* materials */
};

/* Texture stage block: control, filter, size, 3 x unknown use, levels, pitches */
static const u8 sis315_stage_class[24] = {
	SIS315_R_TRACK, SIS315_R_FREE, SIS315_R_TRACK,
	SIS315_R_FREE, SIS315_R_FREE, SIS315_R_FREE,
	[6 ... 17] = SIS315_R_TEX_ADDR,
	[18 ... 23] = SIS315_R_TRACK,
};

static void sis315_set_class(struct sis315_family *f, u32 reg, u8 cls)
{
	f->regs[(reg - SIS315_REG_FIRST) / 4] = cls;
}

int sis315_family_init(struct sis315_device *sdev)
{
	const struct sis315_chip *chip = sdev->chip;
	struct sis315_family *f;
	unsigned int i, s;
	u8 fam;
	u32 r;

	if (!chip->has_3d)
		return 0;

	f = drmm_kzalloc(&sdev->drm, sizeof(*f), GFP_KERNEL);
	if (!f)
		return -ENOMEM;

	f->family = chip->family;
	if (chip->family == SIS315_FAMILY_325) {
		fam = FAM_325;
		f->endlist_val = 2;
		f->endlist_n = 4;
		f->init = sis315_init_325;
		f->init_n = ARRAY_SIZE(sis315_init_325);
		f->cc_8b04_pulse = 0x00208000;
		f->cc_8b00_pulse = 0x40200040;
		f->cc_8b00_n = 8;
	} else {
		fam = FAM_330;
		f->endlist_val = 3;
		f->endlist_n = 1;
		f->init = sis315_init_330;
		f->init_n = ARRAY_SIZE(sis315_init_330);
		f->cc_8b04_pulse = 0;
		f->cc_8b00_pulse = 0x00000040;
		f->cc_8b00_n = 4;
	}

	for (i = 0; i < ARRAY_SIZE(sis315_reg_ranges); i++) {
		const struct sis315_reg_range *rr = &sis315_reg_ranges[i];

		if (!(rr->fams & fam))
			continue;
		for (r = rr->first; r <= rr->last; r += 4)
			sis315_set_class(f, r, rr->cls);
	}
	for (s = 0; s < SIS315_TEX_STAGES; s++)
		for (i = 0; i < ARRAY_SIZE(sis315_stage_class); i++)
			sis315_set_class(f, STAGE(s) + 4 * i, sis315_stage_class[i]);

	sdev->fam = f;
	return 0;
}

u8 sis315_reg_class(struct sis315_device *sdev, u32 reg)
{
	if (!sdev->fam || reg & 3 || reg < SIS315_REG_FIRST ||
	    reg > SIS315_REG_LAST)
		return SIS315_R_DENY;
	return sdev->fam->regs[(reg - SIS315_REG_FIRST) / 4];
}
