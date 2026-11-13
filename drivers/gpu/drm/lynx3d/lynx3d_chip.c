// SPDX-License-Identifier: GPL-2.0
/*
 * Per chip table of the Lynx3D render driver.
 *
 * Aperture layout and video memory sizes of xf86-video-siliconmotion
 * (smi_driver.c SMI_MapMmio, SMI_MapMem, SMI_DetectMem): the Lynx3D 0820
 * has video memory at BAR 0 and its registers at 0x680000, the Lynx3DM /
 * Lynx3DM+ 0720 its registers at BAR 0 and video memory at 0x200000 (also
 * the SM722 databook memory map).  Per chip 3D paths of the vendor D3D
 * HAL (docs/lynx3d/D3D-NOTES.md): texture base units, the 0820's missing
 * CMD2 / DPRC8 / DPR9C and its state flush, the SR16 idle tests and the
 * VPR0C flip layout; display driver quirks (section 7): 3D MCLK, burst,
 * the Lynx3D memory split.  No chip is verified on hardware yet.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include "lynx3d_drv.h"

static const struct lynx3d_chip lynx3d_chips[] = {
	{
		.pci_id = 0x0820, .rev_min = 0x00, .rev_max = 0xff,
		.name = "Lynx3D", .chip = LYNX3D_CHIP_LYNX3D,
		.reg_offset = 0x680000, .vga_offset = 0x40000,
		.fb_offset = 0, .fb_max = 0x680000,
		.vram_mb = { 16, 2, 4, 6 }, .vram_extra = 512 * 1024,
		.tex_shift = 3, .flush_0e = true, .tex2 = true,
		.idle_mask = 0x1c, .idle_val = 0x10, .idle_reads = 1,
		.idle2d_mask = 0x18, .idle2d_val = 0x10, .idle2d_reads = 1,
		.mem_split = 0x280000, .burst_3d_off = true,
		.mclk = { { 0x3b, 0x0d }, { 0x58, 0x15 }, { 0x60, 0x19 }, { 0x38, 0x10 } },
		.mclk_b0 = { 0x3b, 0x0d },
		.flip_pending = 0x00100000, .flip_addr_mask = 0x000fffff,
	}, {
		.pci_id = 0x0720, .rev_min = 0xca, .rev_max = 0xca,
		.name = "Lynx3DM+", .chip = LYNX3D_CHIP_LYNX3DMP,
		.reg_offset = 0, .vga_offset = 0xc0000,
		.fb_offset = 0x200000, .fb_max = 0x1e00000,
		.vram_mb = { 16, 2, 4, 8 },
		.tex_shift = 4, .cmd2 = true, .mc = true,
		.idle_mask = 0x0c, .idle_val = 0, .idle_reads = 3,
		.idle2d_mask = 0x08, .idle2d_val = 0, .idle2d_reads = 2,
		.dma_capable = true,
		.mclk = { { 0x0c, 0x02 }, { 0x0c, 0x02 }, { 0x0e, 0x02 }, { 0x0f, 0x02 } },
		.mclk_b0 = { 0x09, 0x02 },
		.flip_pending = 0x80000000, .flip_addr_mask = 0x003fffff,
	}, {
		.pci_id = 0x0720, .rev_min = 0x00, .rev_max = 0xff,
		.name = "Lynx3DM", .chip = LYNX3D_CHIP_LYNX3DM,
		.reg_offset = 0, .vga_offset = 0xc0000,
		.fb_offset = 0x200000, .fb_max = 0x1e00000,
		.vram_mb = { 16, 2, 4, 8 },
		.tex_shift = 4, .cmd2 = true, .mc = true, .tex2 = true,
		.idle_mask = 0x0c, .idle_val = 0, .idle_reads = 3,
		.idle2d_mask = 0x08, .idle2d_val = 0, .idle2d_reads = 2,
		.dma_capable = true,
		.mclk = { { 0x0c, 0x02 }, { 0x0c, 0x02 }, { 0x0e, 0x02 }, { 0x0f, 0x02 } },
		.mclk_b0 = { 0x09, 0x02 },
		.flip_pending = 0x80000000, .flip_addr_mask = 0x003fffff,
	},
};

/* First match: specific revisions come before the catch-all entry */
const struct lynx3d_chip *lynx3d_chip_lookup(u16 pci_id, u8 rev)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(lynx3d_chips); i++) {
		const struct lynx3d_chip *c = &lynx3d_chips[i];

		if (c->pci_id == pci_id && rev >= c->rev_min && rev <= c->rev_max)
			return c;
	}
	return NULL;
}

/* BIOS memory size in the scratch register SR71 [7:6] (SMI_DetectMem,
 * SMDRV 0x35a08: 16 / 2 / 4 / 6 MB, 6 reads 8 MB on the 0720, + 512 KB on
 * the 0820 whose aperture holds 6.5 MB)
 */
u64 lynx3d_chip_vram(const struct lynx3d_chip *chip, u8 sr71)
{
	return (u64)chip->vram_mb[sr71 >> 6] * SZ_1M + chip->vram_extra;
}

/*
 * The vendor's default Caps3D word (SMDD32_Init 0xbaa114d8, D3D-NOTES.md
 * "Default Caps3D word"); other revisions get the chip's base value
 */
u32 lynx3d_chip_caps3d(const struct lynx3d_chip *chip, u8 rev, u8 sr71)
{
	if (chip->chip == LYNX3D_CHIP_LYNX3D) {
		if (rev == 0xa2)
			return 0x00088003;
		return sr71 & 0x80 && rev == 0xa3 ? 0x00080003 : 0x00000003;
	}
	return rev == 0xb0 ? 0x01800001 : 0x00000001;
}

/* ContextCreate 0xbaa10041: 0720 only; rev < 0xb1 with Caps3D bit 21,
 * rev >= 0xb1 without it on an AGP board
 */
bool lynx3d_chip_dma(const struct lynx3d_chip *chip, u8 rev, u32 caps3d, bool agp)
{
	bool bit21 = caps3d & LYNX3D_CAPS3D_DMA;

	if (!chip->dma_capable)
		return false;
	return rev < 0xb1 ? bit21 : !bit21 && agp;
}

/*
 * 3D MCLK (ContextCreate sub_baa0fc70): Caps3D override bits first (0820
 * bits 4..7, 0720 bits 4..7, 10, 11, all 0720 values over SR6B 0x02),
 * else the BIOS selection SR83 [1:0]
 */
void lynx3d_chip_mclk(const struct lynx3d_chip *chip, u8 rev, u32 caps3d, u8 sr83,
		      u8 *num, u8 *den)
{
	static const u8 caps_0820[4][2] = {
		{ 0x42, 0x15 }, { 0x60, 0x19 }, { 0x3b, 0x0d }, { 0x58, 0x12 } };
	static const u8 bits_0720[6] = { 4, 5, 6, 7, 10, 11 };
	static const u8 num_0720[6] = { 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f };
	unsigned int i, sel = sr83 & 3;

	if (chip->chip == LYNX3D_CHIP_LYNX3D) {
		for (i = 0; i < 4; i++)
			if (caps3d & 1u << (4 + i)) {
				*num = caps_0820[i][0];
				*den = caps_0820[i][1];
				return;
			}
	} else {
		for (i = 0; i < 6; i++)
			if (caps3d & 1u << bits_0720[i]) {
				*num = num_0720[i];
				*den = 0x02;
				return;
			}
	}
	if (!sel && rev <= 0xb0) {
		*num = chip->mclk_b0[0];
		*den = chip->mclk_b0[1];
	} else {
		*num = chip->mclk[sel][0];
		*den = chip->mclk[sel][1];
	}
}
