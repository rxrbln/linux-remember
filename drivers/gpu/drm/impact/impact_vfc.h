/* SPDX-License-Identifier: GPL-2.0 */
/*
 * SGI IMPACT video format generator (mgras.def rules, progressive formats).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#ifndef _IMPACT_VFC_H_
#define _IMPACT_VFC_H_

/* VC3 SRAM regions: line sequences 0..0x37f, frame table 0x380..0x3ff (MS §4.2) */
#define IMPACT_VFC_LINESEQ_MAX	0x380
#define IMPACT_VFC_FRAMETAB_MAX	0x80

struct impact_vfc_mode {
	u32 pixclk;			/* Hz */
	u32 hactive, hfp, hsync, hbp;	/* pixels */
	u32 vactive, vfp, vsync, vbp;	/* lines */
	u32 rss;
	bool db32, zbuf;		/* two visible buffers, Z bank */
	bool hsync_pos, vsync_pos;	/* format-defined sync polarity [I] */
};

struct impact_vfc_out {
	u32 htotal, vtotal;
	u32 achieved_hz;
	u8 pll[3];			/* DAC 0x0c r, 0x0f v, 0x09 cntl */
	u32 flag;			/* MgrasFlag */
	u32 dib_pointer, dib_skip, dib_topscan, dib_ctl[4], ref_ctl;
	u32 drb_size, drb_main, drb_overlay, banks[6], total_banks, visible_banks;
	u32 ntrq, trq[14];
	u32 nline, nframe;
	u16 lineseq[IMPACT_VFC_LINESEQ_MAX];
	u16 frametab[IMPACT_VFC_FRAMETAB_MAX];
};

int impact_vfc_compile(const struct impact_vfc_mode *m, struct impact_vfc_out *o, bool tables);

#endif /* _IMPACT_VFC_H_ */
