/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * SGI VPro (Odyssey): VTG1 frame/line tables, pixel clock PLLs and the
 * scalar records of a video format, from the VPro_Board.def rules
 * (octane-odyssey-modesetting-reference.md sections 3-7, 9).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#ifndef ODYSSEY_VTG_H
#define ODYSSEY_VTG_H

#ifdef ODSY_VTG_HOST
#include <stdbool.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;
#else
#include <linux/types.h>
#endif

#define ODSY_VTG_FRAME_HW	256	/* frame table halfwords (kernel clear size) */
#define ODSY_VTG_LINE_HW	2048	/* line table halfwords */

#define ODSY_VTG_MAX_FIELDS	16	/* VPro_Chip.def */

/* vertical sync shapes (MS section 7) */
enum odsy_vsync_style {
	ODSY_VSYNC_BLOCK,	/* CSYNC low through the vertical sync */
	ODSY_VSYNC_BLOCK_SER,	/* last vsync line rises at 1H - HSync */
	ODSY_VSYNC_SERRATED,	/* every vsync line rises at 1H - HSync (stereo presets) */
};

/* FieldEye record: 1 left (STEREO low), 2 right (high), 3 both */
#define ODSY_EYE_LEFT		1
#define ODSY_EYE_RIGHT		2
#define ODSY_EYE_BOTH		3

/* one field of a multi-field format: FieldColor 7, no line offset/skip */
struct odsy_field {
	u32 vs, vbp, vact, vfp;		/* lines */
	enum odsy_vsync_style style;
	u32 eye;			/* ODSY_EYE_* */
};

struct odsy_timing {
	u32 hact, hfp, hs, hbp;		/* pixel clocks */
	u32 vact, vfp, vs, vbp;		/* lines; single field formats */
	u32 clock_hz;			/* desired pixel clock */
	u32 ttl_sync;			/* TTL_Sync record: 1, or 3 for negative syncs (I) */
	enum odsy_vsync_style style;
	u32 gen_scan;			/* GENScanFormat: 1, or 5 (stereo presets) */
	bool stereo;			/* Enable_Stereo: DP_Cntrl 0x40 */
	bool builtin;			/* kernel built-in record: DAC_Cntrl 6, no genlock words */
	const struct odsy_field *field;	/* nfield > 1: the fields, else the members above */
	u32 nfield;
};

struct odsy_vtg {
	u16 *frame;			/* FrameTab */
	u32 nframe;
	u16 *line;			/* LineSeqTab */
	u32 nline;
	u8 ics[8];			/* load argument 0x60..0x7c */
	u8 ami[8];			/* 0x80..0x9c */
	u32 gen[12];			/* 0x28..0x54: genlock PFD/PSD/HMASK/BP_CLAMP/GENLOCK */
	u32 dcb, ddc, i2c;		/* 0xd0, 0xd4, 0xd8 clock dividers */
	u32 dac, dp, sm;		/* 0xa0, 0xa4, 0xa8 */
	u32 vtg_control, vtg_init, vtg_chanen;	/* 0x1c, 0x20, 0x24 */
	u32 width, height;		/* 0xb0, 0xb4 */
	bool stereo;			/* a stereo format (DP_Cntrl 0x40) */
	u32 ami_khz;			/* AchievedFrequency (AMI result) */
	u32 ics_khz;			/* ICS result */
};

int odsy_vtg_check(const struct odsy_timing *t);
int odsy_vtg_build(const struct odsy_timing *t, struct odsy_vtg *v);
void odsy_vtg_free(struct odsy_vtg *v);

#endif
