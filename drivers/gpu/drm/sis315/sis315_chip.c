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
 * Init lists, Init310HW3D as traced for 0x0325 / 0x0330 (identical for the
 * other chips of each family), up to the end of list
 */

#define STAGE(s)	(0x8ba0 + SIS315_TEX_STAGE_SIZE * (s))

static const struct sis315_reg_write sis315_init_325[] = {
	{ 0x8a84, 0x04000000 }, { 0x8b00, 0x001000a0 }, { 0x8b04, 0x00592140 },
	{ 0x8b64, 0x60000000 }, { 0x8b08, 0xf0030000 }, { 0x8b0c, 0xffffffff },
	{ 0x8b24, 0xffffffff }, { 0x8b18, 0x07000000 }, { 0x8b20, 0x0c000000 },
	{ 0x8b38, 0x00008000 }, { 0x8b3c, 0x04000000 }, { 0x8b5c, 0x00010001 },
	{ 0x8b60, 0x00000000 }, { 0x8d30, 0x00000000 }, { 0x8ba0, 0x00030004 },
	{ 0x8ba4, 0x00000000 }, { 0x8ba8, 0x00000000 }, { 0x8d34, 0x60510500 },
	{ 0x8d44, 0x18c6a000 }, { 0x8c00, 0x00030000 }, { 0x8c04, 0x00000000 },
	{ 0x8c08, 0x00000000 }, { 0x8d38, 0x14515400 }, { 0x8d48, 0x18c6a000 },
	{ 0x8c60, 0x00030000 }, { 0x8c64, 0x00000000 }, { 0x8c68, 0x00000000 },
	{ 0x8d3c, 0x14515400 }, { 0x8d4c, 0x18c6a000 }, { 0x8cc0, 0x00030000 },
	{ 0x8cc4, 0x00000000 }, { 0x8cc8, 0x00000000 }, { 0x8d40, 0x14515400 },
	{ 0x8d50, 0x18c6a000 }, { 0x9400, 0x00000000 }, { 0x9404, 0x0002a808 },
	{ 0x9a00, 0x00004000 }, { 0x9a04, 0xfffff000 }, { 0x8b90, 0x00f0f0f0 },
	{ 0x8b94, 0x0000f0f0 }, { 0x8b98, 0xf1111f1f },
};

static const struct sis315_reg_write sis315_init_330[] = {
	{ 0x8a84, 0x84060000 }, { 0x8b00, 0x203180a4 }, { 0x8b04, 0x06802040 },
	{ 0x8b64, 0x60000000 }, { 0x8b08, 0xf0030000 }, { 0x8b0c, 0xffffffff },
	{ 0x8b24, 0xffffffff }, { 0x8b18, 0x07000000 }, { 0x8b20, 0x0c000000 },
	{ 0x8b38, 0x00008000 }, { 0x8b3c, 0x04000000 }, { 0x8b5c, 0x00010001 },
	{ 0x8b60, 0x00000000 }, { 0x8d30, 0x00000000 }, { 0x8ba0, 0x00030004 },
	{ 0x8ba4, 0x00000000 }, { 0x8ba8, 0x00000000 }, { 0x8d34, 0x60510500 },
	{ 0x8d44, 0x18c6a000 }, { 0x8c00, 0x00030000 }, { 0x8c04, 0x00000000 },
	{ 0x8c08, 0x00000000 }, { 0x8d38, 0x14515400 }, { 0x8d48, 0x18c6a000 },
	{ 0x8c60, 0x00030000 }, { 0x8c64, 0x00000000 }, { 0x8c68, 0x00000000 },
	{ 0x8d3c, 0x14515400 }, { 0x8d4c, 0x18c6a000 }, { 0x8cc0, 0x00030000 },
	{ 0x8cc4, 0x00000000 }, { 0x8cc8, 0x00000000 }, { 0x8d40, 0x14515400 },
	{ 0x8d50, 0x18c6a000 }, { 0x9400, 0x00000000 }, { 0x9404, 0x00135008 },
	{ 0x9a00, 0x00004000 }, { 0x9a04, 0xfffff000 }, { 0x8b90, 0xfe000000 },
	{ 0x8b94, 0x0000f0f0 }, { 0x8b98, 0xf1111f1f }, { 0x8b9c, 0xfe000031 },
	{ 0x8a8c, 0x40000000 }, { 0x9900, 0x00000000 }, { 0x8e90, 0xf8000018 },
	{ 0x8aa4, 0x0000ffff }, { 0x8d78, 0x3f800000 }, { 0x8d7c, 0x42800000 },
	{ 0x8d80, 0x3f800000 }, { 0x994c, 0x3f800000 }, { 0x9940, 0x3f800000 },
	{ 0x9944, 0x00000000 }, { 0x9948, 0x00000000 },
};

/* ================================================================
 * 3D register map
 */

#define FAM_325		0x1
#define FAM_330		0x2
#define FAM_BOTH	(FAM_325 | FAM_330)
#define FAM_CZ		0x4	/* 315 class coarse Z, ICD family 0x400 */
#define FAM_VB		0x8	/* indexed buffer mode, ICD family 0x400 */

struct sis315_reg_range {
	u16 first, last;
	u8 cls;
	u8 fams;
};

/*
 * Registers the vendor ICD writes (TRACED), with a known role, and the
 * indexed buffer mode 0x8ac0 / 0x8ac8 / 0x8ad0 of the vendor drivers
 * (STATIC, 3D-NOTES.md "Vertex buffer and indexed buffer mode").  Refused:
 * everything else, among them the non-indexed buffer mode 0x8acc, the coarse
 * Z images 0x8a90-0x8a9c and 8d5c outside the 315 class mode 1 coarse Z
 * (3D-NOTES.md "Coarse Z"), the stereo targets 8b10/8b1c/8b2c-8b34 and
 * parameters 8aec-8af4 (address carrying) and the D3D 2D-through-3D-header
 * writes.  8b60 takes any value: the ICD writes blend colours there.
 */
static const struct sis315_reg_range sis315_reg_ranges[] = {
	{ 0x8a84, 0x8a84, SIS315_R_8A84, FAM_BOTH },
	{ 0x8a88, 0x8a8c, SIS315_R_FREE, FAM_BOTH },
	{ 0x8a90, 0x8a90, SIS315_R_CZ_ADDR, FAM_CZ },
	{ 0x8a94, 0x8a94, SIS315_R_ZERO, FAM_CZ },	/* stereo coarse Z */
	{ 0x8a98, 0x8a98, SIS315_R_CZ_PITCH, FAM_CZ },
	{ 0x8a9c, 0x8a9c, SIS315_R_TRACK, FAM_CZ },
	{ 0x8aa4, 0x8aa4, SIS315_R_FREE, FAM_BOTH },	/* coarse Z clear word */
	{ 0x8aa8, 0x8ab4, SIS315_R_FREE, FAM_BOTH },	/* vertex format */
	{ 0x8ab8, 0x8abc, SIS315_R_FREE, FAM_330 },	/* 660 slots */
	{ 0x8ac0, 0x8ac0, SIS315_R_VB_ADDR, FAM_VB },
	{ 0x8ac8, 0x8ac8, SIS315_R_VB_CTL, FAM_VB },
	{ 0x8ad0, 0x8ad0, SIS315_R_VB_MODE, FAM_VB },
	{ 0x8ad4, 0x8ad8, SIS315_R_ZERO, FAM_330 },
	{ 0x8adc, 0x8adc, SIS315_R_FREE, FAM_BOTH },
	{ 0x8ae0, 0x8ae0, SIS315_R_SHADOW, FAM_BOTH },	/* vertex size, count */
	{ 0x8ae4, 0x8ae4, SIS315_R_FREE, FAM_BOTH },
	{ 0x8ae8, 0x8ae8, SIS315_R_SHADOW, FAM_BOTH },	/* primitive */
	{ 0x8b00, 0x8b00, SIS315_R_TRACK, FAM_BOTH },	/* enables */
	{ 0x8b04, 0x8b04, SIS315_R_FREE, FAM_BOTH },
	{ 0x8b08, 0x8b08, SIS315_R_TRACK, FAM_BOTH },	/* Z pitch, func, width */
	{ 0x8b0c, 0x8b0c, SIS315_R_FREE, FAM_BOTH },	/* Z/stencil mask */
	{ 0x8b14, 0x8b14, SIS315_R_Z_ADDR, FAM_BOTH },
	{ 0x8b18, 0x8b18, SIS315_R_FREE, FAM_BOTH },	/* alpha test */
	{ 0x8b20, 0x8b20, SIS315_R_TRACK, FAM_BOTH },	/* colour pitch, format, ROP */
	{ 0x8b24, 0x8b24, SIS315_R_FREE, FAM_BOTH },	/* colour mask */
	{ 0x8b28, 0x8b28, SIS315_R_COLOR_ADDR, FAM_BOTH },
	{ 0x8b38, 0x8b48, SIS315_R_FREE, FAM_BOTH },	/* fog */
	{ 0x8b50, 0x8b54, SIS315_R_FREE, FAM_BOTH },	/* stencil */
	{ 0x8b5c, 0x8b5c, SIS315_R_FREE, FAM_BOTH },	/* blend */
	{ 0x8b60, 0x8b60, SIS315_R_FREE, FAM_BOTH },	/* ICD blend colour, D3D progress mark */
	{ 0x8b64, 0x8b68, SIS315_R_TRACK, FAM_BOTH },	/* clip */
	{ 0x8b90, 0x8b98, SIS315_R_FREE, FAM_BOTH },
	{ 0x8b9c, 0x8b9c, SIS315_R_FREE, FAM_330 },
	{ 0x8d30, 0x8d50, SIS315_R_FREE, FAM_BOTH },	/* combiners */
	{ 0x8d5c, 0x8d5c, SIS315_R_CZ_CLEAR, FAM_CZ },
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
	{ 0x9b00, 0x9ef0, SIS315_R_FREE, FAM_325 },	/* 8 lights, 0x80 apart */
	{ 0x9b00, 0x9dfc, SIS315_R_FREE, FAM_330 },	/* 8 lights, 0x60 apart */
};

/* Texture stage block: control, filter (AGP level bits refused), size,
 * colours, 12 level addresses, 6 level pitch pairs (TRACED layout)
 */
static const u8 sis315_stage_class[24] = {
	SIS315_R_TRACK, SIS315_R_TEXFILTER, SIS315_R_TRACK,
	SIS315_R_FREE, SIS315_R_FREE, SIS315_R_FREE,
	[6 ... 17] = SIS315_R_TEX_ADDR,
	[18 ... 23] = SIS315_R_TRACK,
};

/* dword index of a tracked register in struct sis315_hw_state */
static u32 sis315_track_slot(u32 reg)
{
	u32 off = reg - SIS315_REG_TEX_STAGE(0);

	switch (reg) {
	case SIS315_3D_VTX_FORMAT:
		return offsetof(struct sis315_hw_state, r8ae0) / 4;
	case SIS315_3D_ENABLE:
		return offsetof(struct sis315_hw_state, r8b00) / 4;
	case SIS315_3D_ZSET:
		return offsetof(struct sis315_hw_state, r8b08) / 4;
	case SIS315_3D_DSTSET:
		return offsetof(struct sis315_hw_state, r8b20) / 4;
	case SIS315_3D_CLIP_Y:
		return offsetof(struct sis315_hw_state, r8b64) / 4;
	case SIS315_3D_CLIP_X:
		return offsetof(struct sis315_hw_state, r8b68) / 4;
	case SIS315_3D_8A84:
		return offsetof(struct sis315_hw_state, r8a84) / 4;
	case SIS315_3D_CZ_PITCH:
		return offsetof(struct sis315_hw_state, r8a98) / 4;
	case SIS315_3D_CZ_GRID:
		return offsetof(struct sis315_hw_state, r8a9c) / 4;
	case SIS315_3D_PRIM:
		return offsetof(struct sis315_hw_state, r8ae8) / 4;
	case SIS315_3D_VB_CTL:
		return offsetof(struct sis315_hw_state, r8ac8) / 4;
	case SIS315_3D_VB_MODE:
		return offsetof(struct sis315_hw_state, r8ad0) / 4;
	}
	return offsetof(struct sis315_hw_state, stage) / 4 + off / 4;
}

static void sis315_set_class(struct sis315_family *f, u32 reg, u8 cls)
{
	u32 slot = SIS315_REG_TRACKED(cls) ? sis315_track_slot(reg) : 0;

	f->regs[(reg - SIS315_REG_FIRST) / 4] = cls | slot << 8;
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
		/* The ICD maps the 661 to family 0x800 (D3D-NOTES.md chip codes) */
		f->coarse_z = chip->chip != SIS315_CHIP_661;
		if (f->coarse_z)
			fam |= FAM_CZ;
		f->vbuf = chip->chip != SIS315_CHIP_661;
		if (f->vbuf)
			fam |= FAM_VB;
	} else {
		fam = FAM_330;
		f->endlist_val = 3;
		f->endlist_n = 1;
		f->init = sis315_init_330;
		f->init_n = ARRAY_SIZE(sis315_init_330);
		f->cc_8b04_pulse = 0;
		f->cc_8b00_pulse = 0x00200040;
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

	/* Bursts over free registers only are checked once */
	for (i = SIS315_NR_REGS; i--; )
		f->free_run[i] = SIS315_REG_CLASS(f->regs[i]) != SIS315_R_FREE ? 0 :
				 i + 1 < SIS315_NR_REGS ? f->free_run[i + 1] + 1 : 1;

	sdev->fam = f;
	return 0;
}
