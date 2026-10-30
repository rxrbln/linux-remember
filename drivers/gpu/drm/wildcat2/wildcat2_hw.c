// SPDX-License-Identifier: GPL-2.0-only
/*
 * 3Dlabs Wildcat II hardware layer: board configuration decode, PLLs, the
 * external clock synthesizers, clock/unit and memory controller bring-up.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The sequences follow the vendor miniport wcgmpd.sys 06.04.02.20 (VAs in
 * the comments) with the board class checks of the W2K 05.05.02.09 build,
 * which also knows the 07a2 "Bobcat" board of the Sun XVR-500.
 */
#ifdef __KERNEL__
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/string.h>
#endif
#include "wildcat2_hw.h"

#ifndef __KERNEL__
#include <string.h>
static inline s64 div64_s64(s64 a, s64 b) { return a / b; }
#endif

#define RD(off)		hw->ops->rd(hw, off)
#define WR(off, v)	hw->ops->wr(hw, off, v)
#define RD8(off)	hw->ops->rd8(hw, off)
#define UDELAY(us)	hw->ops->udelay(hw, us)
#define POLL_US		1000000

static void wc2_mdelay(struct wc2_hw *hw, unsigned int ms)
{
	/* 0x154a8: n times 1000 single microsecond stalls */
	while (ms--)
		UDELAY(1000);
}

static void wc2_log(struct wc2_hw *hw, const char *msg, u32 a, u32 b)
{
	if (hw->ops->log)
		hw->ops->log(hw, msg, a, b);
}

/* 16.16 helpers 0x1206e, 0x120a2 */
static s32 fixmul(s32 a, s32 b)
{
	return (s32)(((s64)a * b + (1 << 15)) >> 16);
}

static s32 fixdiv(s32 a, s32 b)
{
	return (s32)div64_s64((s64)a << 16, b);
}

static bool poll_set(struct wc2_hw *hw, u32 off, u32 mask)
{
	u32 n;

	for (n = POLL_US; n; n--) {
		UDELAY(1);
		if (RD(off) & mask)
			return true;
	}
	return false;
}

/* 0x16754: unit select with ten settle writes when the unit byte changes */
void wc2_unit_select(struct wc2_hw *hw, u32 sel)
{
	u32 old = RD(WC2_UNIT_SEL);
	u32 settle = RD(WC2_SETTLE);
	int i;

	WR(WC2_UNIT_SEL, sel);
	if ((old ^ sel) & 0xff00)
		for (i = 0; i < 10; i++)
			WR(WC2_SETTLE, settle);
}

/* 0x15a00: FIFO empty (0x100 free), then idle bit 15 */
bool wc2_fifo_wait_empty(struct wc2_hw *hw)
{
	u32 n;

	for (n = POLL_US; n; n--) {
		UDELAY(1);
		if ((RD(WC2_FIFO_STATUS) & 0x3ff) == 0x100)
			break;
	}
	if (!n)
		return false;
	return poll_set(hw, WC2_FIFO_STATUS, 0x8000);
}

static void fifo(struct wc2_hw *hw, u32 v)
{
	WR(WC2_FIFO, v);
}

/* 0x18198: configuration block decode, Wildcat II layout */
int wc2_cfg_decode(struct wc2_hw *hw)
{
	struct wc2_cfg *c = &hw->cfg;
	const u8 *b = c->blk;
	u32 code, i;

	for (i = 0; i < WC2_CFGBLK_SIZE; i++)
		c->blk[i] = RD8(WC2_CFGBLK + i);

	c->heads = b[0x05];
	c->units_x = b[0x04] & 0xf;
	c->units_y = b[0x04] >> 4;
	c->units = c->units_x * c->units_y;
	c->memfill = (u32)b[0x30] << 24;
	c->family = b[0x21] >> 3;
	if (c->family > 2)
		return -1;

	c->features = b[0x19] & 0x0f;
	if (b[0x19] & 0x80)
		c->features |= 0x20;
	if (b[0x19] & 0x40)
		c->features |= 0x40;
	c->i2c_synth = b[0x1a] >> 7;
	c->tex_clock = (b[0x19] >> 4) & 1;
	c->ser_synth_off = (b[0x1a] >> 6) & 1;
	c->ctl3198 = !((b[0x19] >> 5) & 1);
	c->core1_alt = b[0x1b] & 1;
	c->cfg_28a = (b[0x1b] >> 1) & 1;
	if (c->cfg_28a && !(RD(WC2_CTL31D8) & 1))
		c->features |= 0x80;
	if (!c->ser_synth_off && hw->is_5110)
		c->features &= ~0x20;

	c->tclk_tune = b[0x22] & 0x3f;
	c->tclk_range = (b[0x20] >> 4) & 7;
	c->tclk_mult = b[0x20] & 0xf;
	c->busctl = b[0x2d] & 0x3f;
	c->tbus_pll = (((((b[0x26] & 0x30) << 4 | b[0x23]) << 4 | (b[0x20] & 0xf)) << 4 |
			(b[0x21] & 7)) << 4) | (b[0x21] & 7);
	c->tbus_delay = ((b[0x42] & 0x7f) << 8 | (b[0x41] & 0x7f)) << 8 | (b[0x40] & 0x7f);
	c->cbus_delay = 0;
	c->xclk_pll = (((((b[0x24] & 0xc0) << 2 | b[0x26]) << 4 | (b[0x24] & 0xf)) << 7 |
			(b[0x25] & 0x38)) << 1) | (b[0x25] & 7);
	c->xclk_delay = 0;
	c->cbus_pll = (((((b[0x43] & 0x30) << 4 | b[0x2b]) << 4 | (b[0x20] & 0xf)) << 4 |
			(b[0x2c] & 7)) << 4) | (b[0x2c] & 7);
	c->cbus_tdelay = ((b[0x4c] & 0x7f) << 8 | (b[0x4b] & 0x7f)) << 8 | (b[0x4a] & 0x7f);
	c->tex_pll = (((((b[0x43] & 3) << 8 | b[0x28]) << 7 | (b[0x27] & 0x78)) << 1 |
		       (b[0x27] & 7)) << 4) | (b[0x27] & 7);
	c->tex_delay = ((b[0x46] & 0x7f) << 8 | (b[0x45] & 0x7f)) << 8 | (b[0x44] & 0x7f);
	c->fb_pll = (((((b[0x43] & 0xc) << 6 | b[0x2a]) << 7 | (b[0x29] & 0x78)) << 1 |
		      (b[0x29] & 7)) << 4) | (b[0x29] & 7);
	c->fb_delay = ((b[0x49] & 0x7f) << 8 | (b[0x48] & 0x7f)) << 8 | (b[0x47] & 0x7f);

	c->f_ser = 0x320000;
	c->f_bus = (u32)b[0x06] << 16;
	c->f_core = (u32)b[0x13] << 16;
	c->f_fb = (u32)b[0x12] << 16;
	c->f_tex = c->tex_clock ? (u32)b[0x07] << 16 : c->f_fb;
	c->f_cougar = ((u32)b[0x18] + 0x32) << 16;
	c->f_cougar1 = ((u32)(c->core1_alt ? b[0x4f] : b[0x18]) + 0x32) << 16;

	c->pll_fb = wc2_pll_word(c->f_fb);
	if (!c->pll_fb)
		return -1;
	if (c->tex_clock) {
		c->pll_tex = wc2_pll_word(c->f_tex);
		if (!c->pll_tex)
			return -1;
	}
	c->pll_bus = wc2_pll_word(0x42aac1);
	c->pll_core = wc2_pll_word(c->f_cougar);
	c->pll_core1 = wc2_pll_word(c->f_cougar1);
	if (!c->pll_bus || !c->pll_core || !c->pll_core1)
		return -1;

	code = b[0x37] >> 3;
	switch (code) {
	case 4: c->memsize = 0x800000; break;
	case 5: case 0x14: c->memsize = 0x1000000; break;
	case 0x18: c->memsize = 0x2000000; break;
	case 0x19: case 0x1c: c->memsize = 0x4000000; break;
	case 0x1a: case 0x1d: c->memsize = 0x8000000; break;
	case 0x1e: c->memsize = 0x10000000; break;
	default:
		c->memsize = 0;
		return -1;
	}
	c->r8098 = (u32)b[0x37] << 24 | b[0x36] << 16 | b[0x35] << 8 | b[0x34];
	c->r80e8 = (b[0x39] & 0xf) << 8 | b[0x38];
	c->r80d8 = ((u32)(b[0x33] << 8 | b[0x32]) << 17) | (b[0x31] & 0x7f) | 0x10000;

	switch (c->heads) {
	case 1: case 2: case 4: case 8: break;
	default: return -1;
	}
	return 0;
}

/* PLL tables of the miniport (0x19720, 0x19738, 0x19744, 0x19750, 0x19758) */
static const u8 pll_mbits[0x18] = {
	0x00, 0xbc, 0x70, 0xfa, 0x3b, 0x6e, 0xf1, 0xb3, 0x4d, 0xec, 0x2b, 0x29,
	0xcb, 0x83, 0x84, 0xa2, 0x7b, 0x72, 0x18, 0x73, 0x69, 0x00, 0x00, 0x00,
};
static const u8 pll_nbits[0xc] = {
	0x00, 0x14, 0x19, 0x22, 0x34, 0x06, 0x17, 0x18, 0x1d, 0x1e, 0x1f, 0x00,
};
static const u8 pll_post[0xc] = {
	0x00, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x00, 0x00, 0x00, 0x00,
};
static const u8 pll_range[6] = { 0x21, 0x29, 0x2a, 0x32, 0x73, 0x7b };
static const u8 pll_div[30] = {
	0x88, 0x87, 0x77, 0x86, 0x76, 0x85, 0x66, 0x75, 0x84, 0x65,
	0x74, 0x55, 0x83, 0x73, 0x54, 0x63, 0x82, 0x53, 0x72, 0x62,
	0x52, 0x33, 0x81, 0x71, 0x61, 0x51, 0x41, 0x31, 0x21, 0x11,
};

/* 0x17306 */
static u32 pll_encode(u32 m, u32 n, u32 b, u32 a)
{
	u32 k = m >> 3, r = m & 7, q, s, range;
	u8 mc, nc;

	mc = (u8)(pll_mbits[k + 1] << (8 - r)) | (u8)(pll_mbits[k] >> r);
	if (n == 1) {
		nc = 0x3f;
	} else {
		q = n / 6;
		s = n - 6 * q;
		nc = ((u8)(pll_nbits[q + 1] << (6 - s)) | (u8)(pll_nbits[q] >> s)) & 0x3f;
	}
	if (m < 5)
		range = pll_range[0];
	else if (m < 0x11)
		range = pll_range[1];
	else if (m < 0x23)
		range = pll_range[2];
	else if (m < 0x47)
		range = pll_range[3];
	else if (m < 0x79)
		range = pll_range[4];
	else
		range = pll_range[5];
	return ((((((range | 0x80) << 4 | pll_post[a]) << 4 | pll_post[b]) << 8) | nc) << 8) | mc;
}

/* 0x17d20: frequency in MHz 16.16 to a PLL word, 0 if there is none */
u32 wc2_pll_word(u32 freq)
{
	u32 target, tol, lo, hi, idx, n, t, ref, m, acc, fm, a, b, f, scaled;

	target = (u32)((s32)((freq & 0xffff) * 0x3d09) / 0x400 + (s32)(freq >> 16) * 1000000) >> 4;
	scaled = target * 4;
	for (idx = 4; idx < 0x13; idx++, scaled += target) {
		tol = scaled / 1000;
		lo = target - tol;
		hi = target + tol;
		for (n = 1; n < 0x41; n++) {
			ref = 4375000 / n;
			if (ref < 125000)
				break;
			if (ref > 12500000)
				continue;
			for (t = 0; t < 30; t++) {
				b = pll_div[t] & 0xf;
				a = pll_div[t] >> 4;
				acc = 437500000;
				fm = ref * 100;
				m = 100;
				for (;;) {
					if (fm <= 37500000) {
						if (fm < 21875000)
							break;
						f = acc / (a * b * n);
						if (f <= hi) {
							if (f >= lo)
								return pll_encode(m, n, b, a);
							break;
						}
					}
					fm -= ref;
					acc -= 4375000;
					m--;
					if (acc <= 8750000)
						break;
				}
			}
		}
	}
	return 0;
}

/*
 * Configuration byte 0x19 bit 7: the pixel clock comes from the serial clock
 * chip at 0x3194 instead of the PLL at 0x80f0 (W2K wcgdd 0x97fe1, the XVR-500)
 */
static bool wc2_pclk_external(struct wc2_hw *hw)
{
	return hw->cfg.features & 0x20;
}

/* VCO limit of the display driver's search: 396 MHz when modes above 260 MHz exist */
static s32 wc2_pclk_vco_max(struct wc2_hw *hw)
{
	return hw->cfg.blk[0x2f] + 100 > 260 ? 396 << 16 : 260 << 16;
}

/*
 * wcgdd 0x6158c: pixel clock search of the display driver.  Same tables and
 * encoder as above, but M starts at 34 and the VCO may reach 43.75 MHz x 16
 * on Wildcat II.
 */
u32 wc2_pclk_word(u32 freq)
{
	u32 target, scaled, tol, lo, hi, idx, n, t, ref, m, acc, vco, a, b, f;

	target = (u32)((s32)((freq & 0xffff) * 0x3d09) / 0x400 + (s32)(freq >> 16) * 1000000) >> 4;
	scaled = target * 4;
	for (idx = 4; idx < 0x13; idx++, scaled += target) {
		tol = scaled / 1000;
		lo = target - tol;
		hi = target + tol;
		for (n = 1; n < 0x41; n++) {
			ref = 4375000 / n;
			if (ref < 125000)
				break;
			if (ref > 12500000)
				continue;
			for (t = 0; t < 30; t++) {
				b = pll_div[t] & 0xf;
				a = pll_div[t] >> 4;
				for (m = 0x22; m > 2; m--) {
					acc = m * 4375000;
					vco = m * ref;
					if (vco > 43750000)
						continue;
					if (vco < 21875000)
						break;
					f = acc / (n * a * b);
					if (f > hi)
						continue;
					if (f >= lo)
						return pll_encode(m, n, b, a);
					break;
				}
			}
		}
	}
	return 0;
}

/* 0x15612 (and the inline copy in 0x15744): I2C clock synthesizer dividers */
struct wc2_synth {
	s32 n, m, q, p, vco;
};

static bool synth_search(s32 freq, s32 pmax, struct wc2_synth *out)
{
	s32 p, q, n, m, vco, f, err, best = 0;
	int found = 0;

	for (p = 2; p <= pmax; p += p) {
		for (q = 1; q <= 0x80; q += q) {
			for (n = 1; n + 3 <= 0x82; n++) {
				for (m = 1; m + 2 <= 0x81; m++) {
					vco = fixmul(p << 16, fixmul(0xe5174, fixdiv((n + 3) << 16, (m + 2) << 16)));
					if (vco < 0x280000 || vco > 0x5a0000)
						continue;
					f = fixdiv(vco, q << 16);
					err = fixdiv(f >= freq ? f - freq : freq - f, freq);
					if (err > 0x106)
						continue;
					if (++found == 1 || vco > best) {
						out->n = n;
						out->m = m;
						out->q = q;
						out->p = p;
						out->vco = vco;
						best = vco;
					}
				}
			}
		}
	}
	return found;
}

static bool ser_triple(struct wc2_hw *hw, u32 word)
{
	static const u32 reg[3] = { WC2_SER_B0, WC2_SER_B1, WC2_SER_B2 };
	int i;

	for (i = 0; i < 3; i++) {
		u32 v = (word >> (8 * i)) & 0xff;

		WR(reg[i], v);
		if ((RD(reg[i]) & 0xff) != v)
			return false;
	}
	WR(WC2_SER_GO, 1);
	while (RD(WC2_SER_GO) & 1)
		;
	return !(RD(WC2_SER_GO) & 2);
}

static const s32 synth_vco_lo[13] = {
	0x320000, 0x33199a, 0x354ccd, 0x3a999a, 0x3ccccd, 0x408000, 0x42e667,
	0x498000, 0x4bb333, 0x510000, 0x534ccd, 0x5b999a, 0x64199a,
};
static const s32 synth_vco_hi[13] = {
	0x330000, 0x353333, 0x3a8000, 0x3cb333, 0x406667, 0x42cccd, 0x498000,
	0x4b999a, 0x50e667, 0x533333, 0x5b8000, 0x640000, 0x780000,
};

/* 0x15744: program one output of the I2C synthesizer; *p gets the post divider */
static bool synth_program(struct wc2_hw *hw, s32 freq, int sel, s32 *p)
{
	struct wc2_synth s = { 0 };
	u32 word, i;
	bool ok;

	ok = synth_search(freq, sel == 2 ? 2 : 4, &s);
	*p = s.p;
	if (!ok)
		return false;
	word = s.m;
	switch (s.q) {
	case 1: break;
	case 2: word |= 0x80; break;
	case 4: word |= 0x100; break;
	case 8: word |= 0x180; break;
	case 0x10: word |= 0x200; break;
	case 0x20: word |= 0x280; break;
	case 0x40: word |= 0x300; break;
	case 0x80: word |= 0x380; break;
	default: return false;
	}
	word |= s.n << 10;
	if (sel == 2) {
		word |= 0x600000;
	} else {
		for (i = 0; i < 13; i++)
			if (s.vco >= synth_vco_lo[i] && s.vco <= synth_vco_hi[i])
				break;
		word |= i << 17;
	}
	if (!ser_triple(hw, word))
		return false;
	wc2_mdelay(hw, 10);
	return true;
}

/*
 * 0x17cca: one register of the serial clock chip through 0x3194; hold keeps
 * the strobe of the other head high (wcgdd 0x997b8: 0x20 for head 0)
 */
static void serclk_write(struct wc2_hw *hw, u32 idx, u32 val, u32 hold)
{
	WR(WC2_SER_CLK, (idx * 2) | 0x21);
	UDELAY(1);
	WR(WC2_SER_CLK, (idx * 2) | hold);
	UDELAY(1);
	WR(WC2_SER_CLK, (val * 2) | hold);
	UDELAY(1);
	WR(WC2_SER_CLK, (val * 2) | 0x21);
	UDELAY(1);
}

struct wc2_serclk {
	s32 b, a, prod, m, post, c, vco, f;
};

/*
 * 0x17a40 with a fresh search (both callers pass init = 1); the display
 * driver's copy (W2K 0x959dc) allows a VCO up to vco_max
 */
static bool serclk_search(struct wc2_hw *hw, s32 freq, struct wc2_serclk *o, s32 vco_max)
{
	s32 ref = hw->cfg.features & 0x40 ? 0x118000 : 0xe5174;
	s32 k, post, c, b, a, m, prod, vco, f, tol, lo, hi;

	if (freq > vco_max)
		return false;
	for (k = 4; k < 0x13; k++) {
		tol = fixmul(freq, fixdiv(k << 16, 1000 << 16));
		lo = freq - tol;
		hi = freq + tol;
		for (post = 4; post > 0; post--) {
			if (post == 3)
				continue;
			for (c = 1; c >= 0; c--) {
				for (b = 7; b >= 0; b--) {
					for (a = 0x3f; a >= 0; a--) {
						if (a < b)
							continue;
						if (!b)
							prod = (a + 1) * (c + 1) * 7;
						else
							prod = (b + 6 * a + 6) * (c + 1);
						if (prod < (c ? 0x1c0 : 0x25) || prod >= (c ? 0x380 : 0x1c0))
							continue;
						for (m = 1; m <= 0x80; m++) {
							vco = fixmul(ref, fixdiv(prod << 16, m << 16));
							if (vco > vco_max)
								continue;
							if (vco < 0x280000)
								break;
							f = fixdiv(vco, post << 16);
							if (f > hi)
								continue;
							if (f < lo)
								break;
							o->b = b;
							o->a = a;
							o->prod = prod;
							o->m = m;
							o->post = post;
							o->c = c;
							o->vco = vco;
							o->f = f;
							return true;
						}
					}
				}
			}
		}
	}
	return false;
}

/* 0x1896c */
static void serclk_program(struct wc2_hw *hw, const struct wc2_serclk *o, u32 hold)
{
	u32 r8, i;

	serclk_write(hw, 0, (o->m - 1) & 0xf, hold);
	serclk_write(hw, 1, ((o->m - 1) >> 4) & 7, hold);
	serclk_write(hw, 2, o->b, hold);
	serclk_write(hw, 3, o->a & 0xf, hold);
	serclk_write(hw, 4, ((o->a >> 4) & 3) | (o->c << 3), hold);
	serclk_write(hw, 5, 0, hold);
	serclk_write(hw, 6, 0, hold);
	serclk_write(hw, 7, 0, hold);
	if (o->vco <= 0x780000)
		r8 = 4;
	else
		r8 = o->vco > 0xc80000 ? 6 : 5;
	serclk_write(hw, 8, r8, hold);
	serclk_write(hw, 9, 0xa, hold);
	serclk_write(hw, 10, 0, hold);
	serclk_write(hw, 11, o->post == 4 ? 2 : o->post == 2, hold);
	for (i = 12; i < 16; i++)
		serclk_write(hw, i, 0, hold);
	for (i = 0; i < 16; i++)
		serclk_write(hw, 0xe, 0, hold);
}

/* a pixel clock the board can generate */
bool wc2_pclk_ok(struct wc2_hw *hw, u32 freq)
{
	struct wc2_serclk o;

	if (wc2_pclk_external(hw))
		return serclk_search(hw, freq, &o, wc2_pclk_vco_max(hw));
	return wc2_pclk_word(freq) != 0;
}

/* 0x18a7a: clocks, reset sequencing and unit setup */
static bool clocks_init(struct wc2_hw *hw)
{
	static const u32 unit_code[9] = { 0, 0, 1, 0, 2, 0, 0, 0, 3 };	/* 0x19690 */
	struct wc2_cfg *c = &hw->cfg;
	struct wc2_serclk o;
	u32 v, i, x;
	s32 p, p2;

	WR(WC2_RESET, RD(WC2_RESET) | 0xc);
	WR(WC2_RESET, RD(WC2_RESET) & ~3);
	hw->ops->cfg_wr(hw, 0x4c, 1);
	WR(WC2_BUSCTL, RD(WC2_BUSCTL) | 0x8000);
	WR(WC2_CLKCTL, RD(WC2_CLKCTL) | 0xc00000);
	/* W2K 0x1ab87: the Bobcat (XVR-500) keeps bit 4 of 0x3184 set */
	if (hw->cls == WC2_CLASS_BOBCAT)
		WR(WC2_RESET, RD(WC2_RESET) | 0x10);
	if (c->ser_synth_off)
		WR(WC2_CTL31D0, RD(WC2_CTL31D0) & ~1);
	if (hw->pci_lite)
		WR(WC2_CLKCTL, (RD(WC2_CLKCTL) & 0x8c0ffff) | 0x21230000);
	WR(WC2_BUSCTL, (RD(WC2_BUSCTL) & 0xffffc0ff) | c->busctl << 8);
	if (c->ctl3198) {
		WR(WC2_CTL3198, 2);
		wc2_mdelay(hw, 1);
		WR(WC2_CTL3198, 3);
	}
	WR(WC2_BUSCTL, RD(WC2_BUSCTL) & ~0x8000);
	wc2_mdelay(hw, 1);
	hw->ops->cfg_wr(hw, 0x4c, 0);
	if (hw->cls != WC2_CLASS_PRO)
		WR(WC2_BUSCTL, RD(WC2_BUSCTL) | 0x80000);

	if (c->i2c_synth) {
		if (!synth_program(hw, c->f_ser, 1, &p))
			return false;
		if (!synth_program(hw, c->f_core, 2, &p2))
			return false;
		if (!ser_triple(hw, p == 4 ? 0xc91000 : 0xc90000))
			return false;
		wc2_mdelay(hw, 1);
		if (!c->ser_synth_off && hw->is_5110) {
			if (!serclk_search(hw, c->f_ser, &o, 0x1040000))
				return false;
			serclk_program(hw, &o, 0);
			wc2_mdelay(hw, 1);
		}
	}

	WR(WC2_CLKCTL, RD(WC2_CLKCTL) & ~0x800000);
	wc2_mdelay(hw, 1);
	WR(WC2_CLKCTL, RD(WC2_CLKCTL) & ~0x400000);
	WR(WC2_RESET, RD(WC2_RESET) & ~4);
	wc2_mdelay(hw, 2);
	WR(WC2_PLL_BUS, c->pll_bus);
	WR(WC2_PLL_CORE, c->pll_core);
	WR(WC2_PLL_CORE1, c->pll_core1);
	WR(WC2_CTL6080, c->xclk_pll);
	WR(WC2_CTL6090, c->xclk_delay);
	WR(WC2_CTL60C0, 0x1110);
	UDELAY(10);
	WR(WC2_CTL60C0, 0);
	v = RD(WC2_RESET) | 1;
	WR(WC2_RESET, v);
	UDELAY(10);
	WR(WC2_RESET, v & ~1);
	wc2_mdelay(hw, 11);
	WR(WC2_RESET, RD(WC2_RESET) & ~8);
	wc2_mdelay(hw, 1000);

	WR(WC2_UNIT_SEL, WC2_UNIT_ALL);
	for (i = 0; i < c->heads; i++) {
		wc2_unit_select(hw, WC2_UNIT(i));
		x = i ? i - 1 : c->heads - 1;
		WR(WC2_UNIT_CFG, ((i << 4 | x) << 12) | unit_code[c->heads]);
	}
	wc2_unit_select(hw, WC2_UNIT_ALL);
	WR(WC2_CTL80D8, c->r80d8 & ~0x10000);
	wc2_mdelay(hw, 1);
	WR(WC2_CTL80D8, c->r80d8);
	wc2_mdelay(hw, 1);
	WR(WC2_CTL8098, c->r8098);
	WR(WC2_CTL8140, c->cbus_pll);
	WR(WC2_CTL8140 + 0xc, c->cbus_tdelay);
	WR(WC2_CTL8140 + 4, c->tex_pll);
	WR(WC2_CTL8140 + 0x10, c->tex_delay);
	WR(WC2_CTL8140 + 8, c->fb_pll);
	WR(WC2_CTL8140 + 0x14, c->fb_delay);
	wc2_mdelay(hw, 1);
	WR(WC2_CTL6050, c->tbus_pll);
	WR(WC2_CTL6060, c->tbus_delay);
	WR(WC2_CTL6070, c->cbus_delay);
	WR(WC2_PLL_FB, c->pll_fb);
	if (c->tex_clock) {
		WR(WC2_PLL_TEX, c->pll_tex);
		WR(WC2_CTL60C0, 0x100);
		UDELAY(10);
		WR(WC2_CTL60C0, 0);
	} else {
		WR(WC2_CTL40C0, 0x100);
		UDELAY(10);
		WR(WC2_CTL40C0, 0);
	}
	if (!hw->pci_lite) {
		v = RD(WC2_RESET) | 1;
		WR(WC2_RESET, v);
		UDELAY(10);
		WR(WC2_RESET, v & ~1);
	}
	wc2_mdelay(hw, 100);
	for (i = 0; i < c->heads; i++) {
		wc2_unit_select(hw, WC2_UNIT(i));
		if (!poll_set(hw, WC2_UNIT_STATUS, 4)) {
			wc2_log(hw, "unit not ready", i, RD(WC2_UNIT_STATUS));
			return false;
		}
	}
	WR(WC2_CTL60C0, 1);
	UDELAY(10);
	WR(WC2_CTL60C0, 0);
	WR(WC2_CLKCTL, RD(WC2_CLKCTL) | 0xc00000);
	WR(WC2_RESET, RD(WC2_RESET) | 3);
	v = RD(WC2_CLKCTL) & 0x8c0ffff;
	WR(WC2_CLKCTL, v | ((c->tclk_mult << 4 | c->tclk_range) << 8 | c->tclk_tune) << 16);

	if (c->i2c_synth) {
		if (!synth_program(hw, c->f_bus, 1, &p))
			return false;
		if (!ser_triple(hw, p == 4 ? 0xc91000 : 0xc90000))
			return false;
		wc2_mdelay(hw, 1);
		if (!c->ser_synth_off && hw->is_5110) {
			if (!serclk_search(hw, c->f_fb, &o, 0x1040000))
				return false;
			serclk_program(hw, &o, 0);
			wc2_mdelay(hw, 1);
		}
	}
	if (c->ser_synth_off)
		WR(WC2_CTL31D0, RD(WC2_CTL31D0) | 1);
	WR(WC2_CLKCTL, RD(WC2_CLKCTL) & ~0x800000);
	wc2_mdelay(hw, 1);
	WR(WC2_CLKCTL, RD(WC2_CLKCTL) & ~0x400000);
	WR(WC2_RESET, RD(WC2_RESET) & ~1);
	WR(WC2_RESET, RD(WC2_RESET) & ~2);
	wc2_mdelay(hw, 1000);
	return true;
}

/* 0x17474 head: memory mode words through 0x3008, 8 completions each */
static bool sdram_mode(struct wc2_hw *hw, u32 word, bool wait)
{
	int i;

	WR(WC2_SDRAM_MODE, word);
	if (!wait)
		return true;
	for (i = 0; i < 8; i++) {
		wc2_mdelay(hw, 1);
		if (!(RD(WC2_SDRAM_MODE) & 0x2000000))
			return false;
		WR(WC2_SDRAM_MODE, 0x2000000);
	}
	return true;
}

/* 0x15a66: address-as-data test of every unit and both banks */
static bool memtest(struct wc2_hw *hw)
{
	struct wc2_cfg *c = &hw->cfg;
	u32 u, bank, addr, end = (c->memsize >> 3) - 4, v, n;
	bool ok = false;

	if (!wc2_fifo_wait_empty(hw))
		return false;
	WR(WC2_CTL302C, 0xa000);
	fifo(hw, WC2_OP_MEMSEQ);
	for (u = 0; u < c->heads; u++) {
		fifo(hw, WC2_OP_UNITS | 0x101 << u);
		for (bank = 0; bank < 2; bank++) {
			for (addr = 0; addr < end; addr += 0x1000) {
				if (!wc2_fifo_wait_empty(hw))
					return false;
				v = bank << 31 | addr;
				fifo(hw, WC2_OP_MEMWR);
				fifo(hw, v);
				fifo(hw, 1);
				fifo(hw, v);
			}
			if (!wc2_fifo_wait_empty(hw))
				return false;
			for (addr = 0; addr < end; addr += 0x1000) {
				if (!wc2_fifo_wait_empty(hw))
					return false;
				v = bank << 31 | addr;
				fifo(hw, WC2_OP_MEMRD);
				fifo(hw, v);
				fifo(hw, 1);
				WR(WC2_FIFO_READBACK, 4);
				for (n = POLL_US; n; n--) {
					UDELAY(1);
					if (RD(WC2_FIFO_STATUS) & 0xffff0000)
						break;
				}
				if (!n || RD(WC2_FIFO) != v)
					return false;
			}
		}
	}
	fifo(hw, WC2_OP_MEMSEQ | 1);
	if (wc2_fifo_wait_empty(hw)) {
		WR(WC2_CTL302C, 0x6000);
		ok = true;
	}
	return ok;
}

/* 0x173f4: memory controller words and the memory test, three tries */
static bool memtest_retry(struct wc2_hw *hw)
{
	int tries = 3;

	while (tries--) {
		wc2_unit_select(hw, WC2_UNIT_ALL);
		WR(WC2_CTL8098, hw->cfg.r8098);
		WR(WC2_CTL80E8, hw->cfg.r80e8);
		if (memtest(hw))
			return tries != 0;
	}
	return false;
}

/* 0x15c5e: memory interface pattern write (0x58) and lane checks (0x59) */
static bool memiface_test(struct wc2_hw *hw, bool check)
{
	struct wc2_cfg *c = &hw->cfg;
	u32 n = c->memfill / (c->heads << 13), u, b, lane, j, k, base, v, left, cnt, n2;
	bool ok;

	if (!wc2_fifo_wait_empty(hw))
		return false;
	WR(WC2_CTL302C, 0xa000);
	fifo(hw, WC2_OP_MEMSEQ);
	fifo(hw, WC2_OP_UNITS | 0x1ff);
	if (!wc2_fifo_wait_empty(hw))
		return false;
	fifo(hw, WC2_OP_MEMFILL);
	for (b = 0; b < 2; b++) {
		for (j = 0; j < n; j++) {
			base = (((j | 0xfff80000) << 1) | b) << 8;
			for (k = 0; k < 0x100; k++) {
				if (!(k & 0x3f) && !wc2_fifo_wait_empty(hw))
					return false;
				fifo(hw, base + k);
				fifo(hw, base + k);
			}
		}
	}
	fifo(hw, 0xffffffff);
	ok = check;
	for (u = 0; u < c->heads; u++) {
		fifo(hw, WC2_OP_UNITS | 0x101 << u);
		for (b = 0; b < 2; b++) {
			for (lane = 0; lane < 4; lane++) {
				for (j = 0; ok && j < n; j++) {
					if (!wc2_fifo_wait_empty(hw))
						return false;
					v = (1u << (lane + 0x1c)) | (j * 2 | b) << 8;
					fifo(hw, WC2_OP_MEMCHK);
					fifo(hw, v);
					fifo(hw, 0xa);
					WR(WC2_FIFO_READBACK, 0x28);
					for (left = 10; left;) {
						for (n2 = POLL_US; n2; n2--) {
							UDELAY(1);
							cnt = (RD(WC2_FIFO_STATUS) >> 15) & 0x1fffe;
							if (cnt)
								break;
						}
						if (!n2)
							return false;
						left -= cnt;
						while (cnt--) {
							if (RD(WC2_FIFO) != (v | 0xf0000000))
								ok = false;
							v++;
						}
					}
				}
			}
		}
		fifo(hw, WC2_OP_UNITS | 0x1ff);
		fifo(hw, 0x61080000);
		fifo(hw, 0);
	}
	fifo(hw, WC2_OP_MEMSEQ | 1);
	if (!wc2_fifo_wait_empty(hw))
		return false;
	WR(WC2_CTL302C, 0x6000);
	return ok;
}

/* 0x17474: memory controller */
static bool mem_init(struct wc2_hw *hw)
{
	static const u32 unit_code[9] = { 0, 0, 1, 0, 2, 0, 0, 0, 3 };
	struct wc2_cfg *c = &hw->cfg;
	bool ii = hw->cls != WC2_CLASS_PRO;
	u32 b3a = RD8(WC2_CFGBLK + 0x3a), b3b = RD8(WC2_CFGBLK + 0x3b);
	u32 b3c = RD8(WC2_CFGBLK + 0x3c), b3d = RD8(WC2_CFGBLK + 0x3d);
	u32 b3e = RD8(WC2_CFGBLK + 0x3e), b4d = RD8(WC2_CFGBLK + 0x4d);
	u32 b4e = RD8(WC2_CFGBLK + 0x4e);
	u32 per = c->heads, i, x, y, tries;

	if (!sdram_mode(hw, (((b3e & 0x1f) | 0x20000) << 7 | (b3d & 0x7f)) |
			(ii ? (b3e & 0x20) << 21 : 0), true))
		return false;
	if (ii) {
		sdram_mode(hw, (((b4e & 0x20) << 14 | (b4e & 0x1f) | 0x120) << 7) | (b4d & 0x7f), false);
		sdram_mode(hw, (((b3b & 0x20) << 5 | (b3c & 0x7f)) << 16) | 0x808100, false);
		if (!sdram_mode(hw, (((b3e & 0x20) | 8) << 14 | (b3e & 0x1f)) << 7 | (b3d & 0x7f), true))
			return false;
		if (!sdram_mode(hw, ((((((b3b & 0x20) << 5) | (b3c & 0x7f)) << 9) | (b3b & 0x1f) |
				      0x10100) << 7) | (b3a & 0x7f), true))
			return false;
	} else {
		if (!sdram_mode(hw, ((((b3c & 0x7f) << 9) | (b3b & 0x1f) | 0x10100) << 7) |
				(b3a & 0x7f), true))
			return false;
	}

	WR(WC2_INTR, 0x88000000);
	WR(WC2_CTL3068, 0x200020);
	WR(WC2_CTL306C, 0x200020);
	WR(WC2_CTL3010, ii ? 0x40 : 4);
	WR(WC2_BUSCTL, (RD(WC2_BUSCTL) & 0xdfffffff) | 0x10000000);
	WR(WC2_CTL302C, 0x6000);
	WR(WC2_CTL301C, 0x8000);
	WR(WC2_CTL31BC, 0x40);
	if (c->units == 1)
		WR(WC2_CTL4040, 0x5020802);
	else
		WR(WC2_CTL6040, (((c->units_y - 1) | 0x502080) << 4) | (c->units_x - 1));
	for (y = 0; y < c->units_y; y++)
		for (x = 0; x < c->units_x; x++)
			RD((((y << 2 | x) & 0xffffbf) << 6 | 0x1004) << 2);
	WR(WC2_CTL6010, 1);
	for (y = 0; y < c->units_y; y++)
		for (x = 0; x < c->units_x; x++)
			if (!poll_set(hw, (((y << 2 | x) & 0xffffbf) << 6 | 0x1004) << 2, 4))
				return false;
	for (i = 0; i < c->heads; i++) {
		wc2_unit_select(hw, WC2_UNIT(i));
		x = i ? i - 1 : c->heads - 1;
		WR(WC2_UNIT_CFG, ((((i << 4 | x) << 4 | (i % per)) << 4 | unit_code[per]) << 4) |
		   unit_code[c->heads]);
	}
	wc2_unit_select(hw, WC2_UNIT_ALL);
	WR(WC2_UNIT_STATUS, 0x100001);
	for (i = 0; i < c->heads; i++) {
		wc2_unit_select(hw, WC2_UNIT(i));
		if (!poll_set(hw, WC2_UNIT_STATUS, 4))
			return false;
	}
	wc2_unit_select(hw, WC2_UNIT_ALL);
	if (!memtest_retry(hw)) {
		wc2_log(hw, "memory test failed", c->memsize, 0);
		return false;
	}
	WR(WC2_CTL80D8, c->r80d8);
	if (hw->is_5110)
		WR(WC2_CTL31C8, per > 1);
	WR(WC2_CTL80F4, 0x1000002);
	for (tries = 10; tries; ) {
		if (memiface_test(hw, true))
			break;
		tries--;
		if (!wc2_fifo_wait_empty(hw))
			return false;
		wc2_mdelay(hw, 1);
		WR(WC2_CTL80D8, c->r80d8 & ~0x10000);
		wc2_mdelay(hw, 1);
		WR(WC2_CTL80D8, c->r80d8);
	}
	if (!tries)
		wc2_log(hw, "memory interface test failed", 0, 0);
	return tries != 0;
}

/* HwInitialize 0x13b7a, the hardware part: clocks (up to 100 tries), memory */
int wc2_hw_init(struct wc2_hw *hw)
{
	int i;

	if (wc2_cfg_decode(hw)) {
		wc2_log(hw, "bad configuration block", hw->cfg.blk[0x21], hw->cfg.blk[0x37]);
		return -1;
	}
	for (i = 0; i < 100; i++)
		if (clocks_init(hw))
			break;
	if (i == 100) {
		wc2_log(hw, "clocks would not initialize", 0, 0);
		return -1;
	}
	if (!mem_init(hw))
		return -1;
	return 0;
}

/* units driven by one head (wcgdd [0x6efd0]) */
u32 wc2_units_per_head(struct wc2_hw *hw)
{
	u32 n = hw->cfg.units / (hw->cfg.heads ? hw->cfg.heads : 1);

	return n ? n : 1;
}

/* the display engine runs: firmware (OBP, BIOS) or a previous load set a mode */
bool wc2_hw_running(struct wc2_hw *hw)
{
	return (RD(WC2_DISP_SYNC) & 1) && RD(WC2_DISP_CFG) && (RD(WC2_UNIT_STATUS) & 4);
}

/*
 * wcgdd 0x6311e (EnableSurface, AssertMode): timing, pixel clock and memory
 * request thresholds of head 0, then 0x5feee (frame line trigger) and
 * 0x46d34.  Horizontal values are in 2 pixel units, vertical in half lines;
 * a progressive mode uses only the last of the six field register pairs.
 */
int wc2_display_mode(struct wc2_hw *hw, const struct wc2_mode *m)
{
	static const u32 unit80c4[8] = { 0, 0x1000, 0x2000, 0x3000, 0x4000, 0x5000, 0x6000, 0x7000 };
	static const u32 unit80f4[8] = { 0, 0, 1, 0, 2, 0, 0, 0 };
	u32 units = wc2_units_per_head(hw), head = WC2_UNIT(0);
	u32 hvis = m->hdisplay / 2, hss = m->hsync_start / 2, hse = m->hsync_end / 2;
	u32 htot = m->htotal / 2, vvis = m->vdisplay * 2, vss = m->vsync_start * 2;
	u32 vse = m->vsync_end * 2, vtot = m->vtotal * 2;
	u32 pclk, pll, sync, ctl, t, r, rc, ra, c16, n32, rem, hround, or80c4, old, i;
	struct wc2_serclk ext;
	s32 ratio;

	pclk = wc2_khz_to_mhz16(m->clock);
	if (wc2_pclk_external(hw)) {
		if (!serclk_search(hw, pclk, &ext, wc2_pclk_vco_max(hw)))
			return -1;
		pll = 0;
	} else {
		pll = wc2_pclk_word(pclk);
		if (!pll)
			return -1;
	}

	/* request thresholds: pclk / (4 units) / frame buffer clock (0x633f1) */
	ratio = fixdiv(fixdiv(pclk, units << 18), hw->cfg.f_fb);
	rc = (u32)((ratio * 0x41 + 0xffff) >> 16) + 6;
	c16 = (u32)((ratio * 0x10 + 0xffff) >> 16);
	ra = (u32)((ratio * (hw->fb96 ? 0x37 : 0x3c) + 0xffff) >> 16) + 6;

	sync = 2 | ((units * 4 + 1 + (units != 1 ? 0xc : 0)) << 8);
	if (m->hsync_pos)
		sync |= 0x1000000;
	if (m->vsync_pos)
		sync |= 0x2000000;
	t = unit80f4[units];
	ctl = ((t << 4 | t) << 4 | t) << 12;
	/* bit 1 only for one unit on the internal PLL (W2K 0x97fe1) */
	if (units == 1 && pll)
		ctl |= 2;

	n32 = DIV_ROUND_UP((m->hdisplay + units - 1) / units, wc2_tile_px(hw));
	rem = m->hdisplay - (n32 - 1) * units * wc2_tile_px(hw);
	hround = (m->hdisplay + 4 * units - 1) / (4 * units) * units * 2;

	if (hw->cls != WC2_CLASS_PRO)
		WR(WC2_CTL300C, RD(WC2_CTL300C) & ~0x8000);
	old = RD(WC2_SENSE);
	WR(WC2_SENSE, (old & 8 ? 5 : 4) | (old & 0x20 ? 0x10 : 0));
	or80c4 = (old & 8) ? 0x300000 : 0;
	or80c4 |= units == 1 ? 0x70000 : units == 2 ? 0x30000 : 0x10000;

	wc2_unit_select(hw, head);
	WR(WC2_DISP_SYNC, sync);
	wc2_mdelay(hw, 1);
	WR(WC2_CTL80F4, ctl);
	if (pll)
		WR(0x80f0, pll);
	else
		serclk_program(hw, &ext, 0x20);
	wc2_mdelay(hw, 1);
	ctl |= 0x1000000;
	WR(WC2_CTL80F4, ctl);
	wc2_mdelay(hw, 1);
	ctl |= 1;
	WR(WC2_CTL80F4, ctl);
	wc2_mdelay(hw, 1);
	WR(WC2_DISP_SYNC, sync);
	wc2_mdelay(hw, 1);
	WR(0x80e4, 3);
	WR(WC2_CTL80F4, ctl | 0x2000000);
	WR(0x805c, ((((rem + 4 * units - 1) / (4 * units)) << 12 | (m->vdisplay - 1)) << 8 | n32) << 8 |
		   hw->fb96);
	WR(0x80d0, (0x80 | (c16 + ra)) << 24 | ra << 16 | (c16 + rc) << 8 | rc);
	t = hw->fb96 ? 0x3a : 0x3b;
	WR(0x80d4, t << 24 | (c16 + ra) << 16 | t << 8 | (c16 + rc));
	WR(0x80ac, RD(0x80ac) & ~0x80000);
	WR(0x80fc, hse << 16 | hss);
	WR(0x80f8, htot << 16 | hvis);
	WR(0x8100, hround << 16 | htot);
	for (r = 0x811c; r < 0x8130; r += 4)
		WR(r, 0);
	WR(0x8130, vse << 16 | vss);
	for (r = 0x8104; r < 0x8118; r += 4)
		WR(r, 0);
	WR(0x8118, vtot << 16 | vvis);
	WR(0x80dc, 1);
	for (i = 0; i < units; i++) {
		wc2_unit_select(hw, WC2_UNIT(i));
		WR(0x80c4, unit80c4[i] | or80c4);
	}
	wc2_unit_select(hw, head);
	WR(WC2_DISP_SYNC, ((sync | 1) & ~2) | 0xf0000);
	wc2_mdelay(hw, 1);
	wc2_unit_select(hw, WC2_UNIT_ALL);
	WR(WC2_CTL31A0, 0);

	/* 0x5feee: frame line trigger at the vertical sync start */
	WR(0x813c, 0);
	WR(0x8138, m->vsync_start << 7 | 0x11);
	old = RD(WC2_CTL3188) & ~0xe;
	for (i = 0; i < 10; i++) {
		WR(WC2_CTL3188, old | 0xc);
		WR(WC2_CTL3188, old | 0xe);
		wc2_mdelay(hw, 1);
	}
	WR(0x8138, 0);

	/* 0x46d34 */
	wc2_unit_select(hw, head);
	/* 128 planes add 0x400 (W2K 0x7ad0b) */
	t = hw->fb96 ? 0 : 0x400;
	WR(0x809c, 0x10001 | t);
	WR(0x80a0, 0x10001 | t);
	WR(0x80a4, 0x80001 | t);
	WR(0x80a8, 0x10001 | t);
	wc2_unit_select(hw, WC2_UNIT_ALL);
	return 0;
}

/*
 * Screen sized accumulation buffer, the first allocation of the offscreen
 * tile heap (FEATURES-NOTES 6, wcgdd 0x140b4/0x3f3ee): 8 KiB
 * tiles, the screen in [0, start), top-down from end; 0 when it does not fit.
 */
u32 wc2_heap_accum(const struct wc2_hw *hw, u32 w, u32 h)
{
	const struct wc2_cfg *c = &hw->cfg;
	u32 units = max(c->heads, 1u);
	u32 end = (c->memfill / units) >> 13;
	u32 start = (h / 16 + 1) * DIV_ROUND_UP(DIV_ROUND_UP(w, units), wc2_tile_px(hw));
	u32 rt = DIV_ROUND_UP(w, units * 64);
	u32 size = ALIGN(rt * DIV_ROUND_UP(h, 16), 2);

	if (start >= end || size > ((end - start) & ~1u))
		return 0;
	return rt << 16 | (end - size);
}

/*
 * wcgdd 0x38fa2: the four buffers of the "96 planes" follow each other with
 * a 4 KiB gap: front, back, the 32 bit depth/stencil buffer (inferred from
 * the line budget, GL3D-NOTES) and one of unknown role; the pitch is a power
 * of two.  Bus addresses are taken modulo 512 MiB by the hardware.
 */
void wc2_display_layout(struct wc2_hw *hw, struct wc2_layout *l)
{
	u32 log2 = 0, b, c;

	if (!l->pitch) {
		for (l->pitch = 1024; l->pitch < l->width; l->pitch <<= 1)
			;
	}
	while ((1u << log2) < l->pitch)
		log2++;
	b = l->height * l->pitch * l->cpp + 0x1000;
	c = l->height * l->pitch * 4 + 0x1000;
	l->back = l->base + b;
	l->depth = l->base + 2 * b;
	l->aux = l->base + 2 * b + c;
	l->size = 2 * b + 2 * c;

	wc2_unit_select(hw, WC2_UNIT(0));
	WR(WC2_DISP_WH, (l->height - 1) << 16 | (l->width - 1));
	WR(WC2_DISP_CFG, 0x1a000000 | log2 << 16 | (l->cpp == 4 ? 0x88 : 0x44) | 0x11);
	WR(WC2_DISP_FRONT, l->base & 0x1fffffff);
	WR(0x807c, l->back & 0x1fffffff);
	WR(0x8080, l->depth & 0x1fffffff);
	WR(0x8084, l->depth & 0x1fffffff);
	WR(0x8088, l->depth & 0x1fffffff);
	WR(0x808c, l->aux & 0x1fffffff);
	WR(0x8090, l->aux & 0x1fffffff);
	wc2_unit_select(hw, WC2_UNIT_ALL);
	WR(0x8068, 0);
	WR(0x806c, l->height << 16 | (l->width - 1));
	wc2_unit_select(hw, WC2_UNIT(0));
	WR(WC2_DISP_WH, (l->height - 1) << 16 | (l->width - 1));
	wc2_unit_select(hw, WC2_UNIT_ALL);
}

/* wcgdd 0x46e10: LUT 0 holds 10 bit ramps, c2 << 20 | c1 << 10 | c0 */
void wc2_display_lut(struct wc2_hw *hw, const u16 *r, const u16 *g, const u16 *b)
{
	u32 i;

	WR(WC2_LUT_INDEX, 0);
	for (i = 0; i < 256; i++)
		WR(WC2_LUT_DATA, (u32)(b[i] >> 6) << 20 | (u32)(g[i] >> 6) << 10 | (r[i] >> 6));
}
