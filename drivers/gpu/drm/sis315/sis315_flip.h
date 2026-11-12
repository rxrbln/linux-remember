/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Display flip registers and the vendor flip record of the SiS 310 family
 * render driver (docs/sis315/D3D-NOTES.md "Display flip", sisdx32 Flip
 * sub_baa6f600 / slot setup sub_baa6fff0, CRT1, one display, no stereo).
 * Pure bookkeeping, shared with the host tests.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#ifndef __SIS315_FLIP_H__
#define __SIS315_FLIP_H__

#define SIS315_FLIP_SLOTS	8
#define SIS315_FLIP_SLOT_REG(s)	(0x8540 + 4 * (s))	/* VRAM offset >> 2 */
#define SIS315_2D_FLIP		0x825c
#	define SIS315_FLIP_CRT1		0x8
#	define SIS315_FLIP_SLOT_SHIFT	9

#define SIS315_CR_FLIP_MODE	0x54		/* [2:0] CRT1 */
#	define SIS315_CR54_CRT1		0x07
#define SIS315_CR55_CRT1_MASK	0x1f
#	define SIS315_CR55_CRT1_FLIP	0x08
#	define SIS315_CR55_CRT1_NOVSYNC	0x02
#	define SIS315_CR55_CRT1_OFF	0x0f		/* cleared before a setup */
#define SIS315_CR_FLIP_DUAL	0x56
#	define SIS315_CR56_DUAL		0x80
#define SIS315_RELIO_INPSTAT	0x5a
#	define SIS315_INPSTAT_VRETRACE	0x08
#define SIS315_CRT1_COUNTER	0x8514	/* sisdx32 GetScanLine sub_baa0f160 */
#	define SIS315_CRT1_LINE(v)	(((v) >> 16) & 0x7ff)
#define SIS315_FLIP_SLACK_LINES	2

/* Flip record +0 bit 1, +0xc and the slot list +0x18..+0x38 */
struct sis315_flip_slots {
	u32 addr[SIS315_FLIP_SLOTS];
	u8 valid;		/* bit per slot */
	u8 next;
	bool novsync;		/* slots set up for immediate flips */
	bool not_pingpong;	/* target is not the image shown before the last flip */
	u32 left;		/* image shown before the last flip */
};

/* CRT1 vertical timing in scan lines, register layout of sisfb
 * SiS_CalcCRRegisters (CR06 / CR07 / CR10 / CR12, SR0A bits 10)
 */
struct sis315_vtiming {
	u32 total, display, sync_start;
};

static inline void sis315_vtiming_decode(struct sis315_vtiming *t, u8 cr06,
					 u8 cr07, u8 cr10, u8 cr12, u8 sr0a)
{
	t->total = (cr06 | (cr07 & 0x01) << 8 | (cr07 & 0x20) << 4 |
		    (sr0a & 0x01) << 10) + 2;
	t->display = (cr12 | (cr07 & 0x02) << 7 | (cr07 & 0x40) << 3 |
		      (sr0a & 0x02) << 9) + 1;
	t->sync_start = (cr10 | (cr07 & 0x04) << 6 | (cr07 & 0x80) << 2 |
			 (sr0a & 0x08) << 7) + 1;
}

/* The scan line read at a retrace start matches the programmed timing */
static inline bool sis315_vtiming_check(const struct sis315_vtiming *t, u32 line)
{
	return t->display < t->sync_start && t->sync_start < t->total &&
	       t->total <= 2048 && line + 2 >= t->sync_start &&
	       line <= t->sync_start + 2;
}

/*
 * Time from a scan line read after a vsync flip executed until the end of
 * the first vertical blank starting later: the latch point inside the
 * blank is OPEN.  ~0 for an impossible line.
 */
static inline u64 sis315_flip_vblank_ns(const struct sis315_vtiming *t,
					u32 frame_ns, u32 line)
{
	u32 lines;

	if (line >= t->total)
		return ~0ull;
	lines = (line < t->display ? t->total : 2 * t->total) - line;
	return div_u64((u64)frame_ns * (lines + SIS315_FLIP_SLACK_LINES), t->total);
}

static inline void sis315_flip_slots_init(struct sis315_flip_slots *sl)
{
	memset(sl, 0, sizeof(*sl));
	sl->left = ~0u;
}

static inline void sis315_flip_slots_flush(struct sis315_flip_slots *sl)
{
	sl->valid = 0;
	sl->next = 0;
}

/* Flip steps 1 and 4: slot of addr, -1 when it needs a setup */
static inline int sis315_flip_slots_lookup(struct sis315_flip_slots *sl,
					   u32 addr, bool novsync)
{
	int i;

	if (novsync != sl->novsync) {
		sis315_flip_slots_flush(sl);
		sl->novsync = novsync;
	}
	if (addr == sl->left) {
		if (sl->not_pingpong)
			sis315_flip_slots_flush(sl);
		sl->not_pingpong = false;
	} else {
		sl->not_pingpong = true;
	}
	for (i = 0; i < SIS315_FLIP_SLOTS; i++)
		if ((sl->valid & (1u << i)) && sl->addr[i] == addr)
			return i;
	return -1;
}

static inline int sis315_flip_slots_add(struct sis315_flip_slots *sl, u32 addr)
{
	int s = sl->next;

	sl->next = (s + 1) % SIS315_FLIP_SLOTS;
	sl->addr[s] = addr;
	sl->valid |= 1u << s;
	return s;
}

static inline u8 sis315_flip_cr54(const struct sis315_flip_slots *sl)
{
	return sl->not_pingpong ? 2 : 1;
}

static inline u8 sis315_flip_cr55(const struct sis315_flip_slots *sl)
{
	return SIS315_CR55_CRT1_FLIP | (sl->novsync ? SIS315_CR55_CRT1_NOVSYNC : 0);
}

static inline u32 sis315_flip_value(int slot)
{
	return SIS315_FLIP_CRT1 | (u32)slot << SIS315_FLIP_SLOT_SHIFT;
}

#endif
