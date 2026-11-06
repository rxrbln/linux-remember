// SPDX-License-Identifier: GPL-2.0-only
/*
 * SGI VPro (Odyssey) video format generator: the VPro_Board.def waveform
 * rules for a single field progressive format, the VTG1 table codec, the
 * ICS/AMI pixel clock searches and the genlock words, as the vendor video
 * format compiler and odyssey.so produce them (modesetting reference
 * sections 3, 5-7, 9; port of tools/irixemu/odsy_vfc.py).  Integer and
 * rational arithmetic only, no floating point in the kernel.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#ifdef ODSY_VTG_HOST
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include "odyssey_vtg.h"
#define kvcalloc(n, s, f)	calloc(n, s)
#define kvfree(p)		free(p)
#define GFP_KERNEL		0
static inline u64 div64_u64(u64 a, u64 b) { return a / b; }
static inline s64 div64_s64(s64 a, s64 b) { return a / b; }
static inline u64 mul_u64_u64_div_u64(u64 a, u64 b, u64 c)
{
	return (unsigned __int128)a * b / c;
}
static void sort(void *base, size_t num, size_t size,
		 int (*cmp)(const void *, const void *), void *swap)
{
	qsort(base, num, size, cmp);
}
#else
#include <linux/errno.h>
#include <linux/math64.h>
#include <linux/slab.h>
#include <linux/sort.h>
#include <linux/string.h>
#include "odyssey_vtg.h"
#endif

/* VPro_Board.def channels: C0..C6, B7..B13, A14..A20 */
enum {
	MON_HCSYNC, MON_VSYNC, XTK_KSYNC, STEREO, DAC_CSYNC_N, DAC_CBLANK_N,
	OPT_HDRIVE, OPT_VDRIVE, GEN_PDEN, LOC_HSYNC, CURS_HPOS, CURS_VPOS,
	DMA_RESET_N, HIF_H_UPDATE_EN, VINT, SWP_RDY_LCK, END_OF_LINE,
	HIF_V_UPDATE_EN, XMP_CBLANK_N, END_OF_FIELD, REQUEST_SRC, NCH
};

#define INIT_HIGH	(1u << STEREO | 1u << DAC_CSYNC_N | 1u << LOC_HSYNC | \
			 1u << HIF_H_UPDATE_EN | 1u << HIF_V_UPDATE_EN | 1u << END_OF_FIELD)
#define MAX_DUR		127

struct gfield {
	u32 l0, vs, vbp, vact, vfp;	/* first line of the field, its sections */
	enum odsy_vsync_style style;
	u32 eye;
};

struct gen {
	const struct odsy_timing *t;
	struct gfield *f;
	u32 nf, vs0;		/* fields, VSyncLines (field 0) */
	u32 tp, tl, F;
	u64 *ev;		/* time << 33 | channel << 28 | seq << 1 | level */
	u32 n, max, seq;
};

static s64 floor_div(s64 a, s64 b)
{
	s64 q = div64_s64(a, b);

	if (q * b != a && a < 0)
		q--;
	return q;
}

static u32 frame_mod(const struct gen *g, s64 t)
{
	t -= floor_div(t, g->F) * g->F;
	return t;
}

/* event at t4 quarter pixel clocks; resolve() rounds half up (floor(t + 0.5)) */
static int ev_add(struct gen *g, int ch, s64 t4, int level)
{
	u32 t = frame_mod(g, floor_div(t4 + 2, 4));

	if (g->n >= g->max)
		return -EOVERFLOW;
	g->ev[g->n++] = (u64)t << 33 | (u64)ch << 28 | (u64)g->seq++ << 1 | level;
	return 0;
}

static int cmp_u64(const void *a, const void *b)
{
	u64 x = *(const u64 *)a, y = *(const u64 *)b;

	return x < y ? -1 : x > y;
}

struct pulse {
	u32 p0, p1;
};

/* odsy_vfc.pulses() of the resolved GEN_PDEN events (init level 0, insertion order kept) */
static int pden_pulses(struct gen *g, u64 *pe, u32 ne, struct pulse *out)
{
	u32 i, n = 0, rise = 0;
	int lvl = 0, have = 0;

	sort(pe, ne, sizeof(*pe), cmp_u64, NULL);
	for (i = 0; i < ne; i++) {
		u32 t = pe[i] >> 33, v = pe[i] & 1;

		if (v && !lvl) {
			rise = t;
			have = 1;
		}
		if (!v && lvl && have)
			out[n++] = (struct pulse){ rise, t };
		lvl = v;
	}
	if (lvl && have)
		out[n++] = (struct pulse){ rise, g->F };
	return n;
}

static int loc_hsync(struct gen *g, const struct pulse *p)
{
	u32 tp = g->tp, tl = g->tl, l, n = 0, i, end;
	u64 *keys;
	int ret = 0;

	keys = kvcalloc(tl, sizeof(*keys), GFP_KERNEL);
	if (!keys)
		return -ENOMEM;
	for (l = 0; l < tl; l++) {
		u32 a = l * tp, b = a + tp;
		int ov = p->p1 > p->p0 ? (a < p->p1 && b > p->p0) : (b > p->p0 || a < p->p1);

		if (ov)
			keys[n++] = (u64)frame_mod(g, (s64)b - p->p0) << 24 | l;
	}
	sort(keys, n, sizeof(*keys), cmp_u64, NULL);
	end = tl > g->vs0 ? tl - g->vs0 : 0;
	for (i = 1; i < n && i < end && !ret; i++) {
		s64 t0 = (s64)(keys[i] & 0xffffff) * tp;

		ret = ev_add(g, LOC_HSYNC, 4 * (t0 + 10), 0);
		if (!ret)
			ret = ev_add(g, LOC_HSYNC, 4 * (t0 + g->t->hs + 10), 1);
	}
	kvfree(keys);
	return ret;
}

/* resolved time of an event, as ev_add stores it */
static u64 ev_key(struct gen *g, s64 t4, int level)
{
	return (u64)frame_mod(g, floor_div(t4 + 2, 4)) << 33 | (u64)g->seq++ << 1 | level;
}

/*
 * VPro_Board.def board_hardware rules for option None (odsy_vfc.waveforms):
 * single field formats, and multi-field formats with FieldColor 7 and no
 * line offset/skip (the stereo presets); times in quarter pixel clocks.
 */
static int waveforms(struct gen *g)
{
	const struct odsy_timing *t = g->t;
	u32 tp = g->tp, tl = g->tl, act = t->hact, nf = g->nf;
	u32 a = t->hs + t->hbp, l, i, fi, ne = 0;
	u32 non64 = (64 - act % 64) % 64, npk = (act + 127) / 128;
	u32 dmaoff = tp > 800 ? tp / 2 : 400;
	struct pulse *p;
	u64 *pe;
	int np, ret = 0;

	pe = kvcalloc(2 * nf, sizeof(*pe), GFP_KERNEL);
	p = kvcalloc(2 * nf + 1, sizeof(*p), GFP_KERNEL);
	if (!pe || !p) {
		ret = -ENOMEM;
		goto out;
	}
#define E(ch, t4, v) do { ret = ev_add(g, ch, t4, v); if (ret) goto out; } while (0)
/* field fi: lines [l0, l0 + n), active lines [act0, act1) */
#define FL0(f)		((s64)(f)->l0)
#define FACT0(f)	((f)->l0 + (f)->vs + (f)->vbp)
#define FACT1(f)	(FACT0(f) + (f)->vact)
#define FEND(f)		(FACT1(f) + (f)->vfp)
	for (l = 0; l < tl; l++) {
		s64 t0 = (s64)l * tp;

		E(MON_HCSYNC, 4 * t0, 1);
		E(MON_HCSYNC, 4 * (t0 + t->hs), 0);
	}
	for (fi = 0; fi < nf; fi++) {
		E(MON_VSYNC, 4 * FL0(&g->f[fi]) * tp, 1);
		E(MON_VSYNC, 4 * (FL0(&g->f[fi]) + g->f[fi].vs) * tp, 0);
	}
	if (nf == 2) {
		/* per field, 0.25 line before the end of its last line (FieldLineOffset 0) */
		for (fi = 0; fi < nf; fi++)
			for (l = g->f[fi].l0; l < FEND(&g->f[fi]); l++) {
				s64 t0 = (s64)l * tp;

				E(XTK_KSYNC, 4 * t0, 1);
				E(XTK_KSYNC, 4 * (t0 + tp) - (l + 1 == FEND(&g->f[fi]) ? tp : 2 * tp), 0);
			}
	} else {
		for (l = 0; l < tl; l++) {
			s64 t0 = (s64)l * tp;

			E(XTK_KSYNC, 4 * t0, 1);
			/* 0.25 line before the end on the second to last line, else 0.5 */
			E(XTK_KSYNC, 4 * (t0 + tp) - (l + 1 == tl - 1 ? tp : 2 * tp), 0);
		}
	}
	for (fi = 0; fi < nf; fi++) {
		if (g->f[fi].eye == ODSY_EYE_LEFT)
			E(STEREO, 4 * FL0(&g->f[fi]) * tp, 0);
		if (g->f[fi].eye == ODSY_EYE_RIGHT)
			E(STEREO, 4 * FL0(&g->f[fi]) * tp, 1);
	}
	for (fi = 0; fi < nf; fi++) {
		const struct gfield *f = &g->f[fi];

		for (l = f->l0; l < FEND(f); l++) {
			s64 t0 = (s64)l * tp;
			u32 j = l - f->l0;

			if (j >= f->vs) {
				E(DAC_CSYNC_N, 4 * t0, 0);
				E(DAC_CSYNC_N, 4 * (t0 + t->hs), 1);
			} else if (f->style == ODSY_VSYNC_SERRATED) {
				E(DAC_CSYNC_N, 4 * t0, 0);
				E(DAC_CSYNC_N, 4 * (t0 + tp - t->hs), 1);
			} else {
				if (j == 0)
					E(DAC_CSYNC_N, 4 * t0, 0);
				if (f->style == ODSY_VSYNC_BLOCK_SER && j == f->vs - 1)
					E(DAC_CSYNC_N, 4 * (t0 + tp - t->hs), 1);
			}
		}
	}
	for (fi = 0; fi < nf; fi++)
		for (l = FACT0(&g->f[fi]); l < FACT1(&g->f[fi]); l++) {
			s64 b = (s64)l * tp + a;

			E(DAC_CBLANK_N, 4 * b, 1);
			E(DAC_CBLANK_N, 4 * (b + act), 0);
		}
	for (l = 0; l < tl; l++) {
		s64 t0 = (s64)l * tp;

		E(OPT_HDRIVE, 4 * t0, 1);
		E(OPT_HDRIVE, 4 * (t0 + t->hs), 0);
	}
	for (fi = 0; fi < nf; fi++) {
		E(OPT_VDRIVE, 4 * FL0(&g->f[fi]) * tp, 1);
		E(OPT_VDRIVE, 4 * (FL0(&g->f[fi]) + g->f[fi].vs) * tp, 0);
	}
	/* end of user blank: dropped past the end of the field's active section */
	for (fi = 0; fi < nf; fi++) {
		s64 fa1 = (s64)FACT1(&g->f[fi]) * tp;

		for (l = FACT0(&g->f[fi]); l < FACT1(&g->f[fi]); l++) {
			s64 e = (s64)l * tp + a + act;

			if (e + 4 + non64 < fa1)
				E(END_OF_LINE, 4 * (e + 4 + non64), 1);
			if (e + 8 + non64 < fa1)
				E(END_OF_LINE, 4 * (e + 8 + non64), 0);
		}
	}
	for (fi = 0; fi < nf; fi++) {
		s64 t1 = (FL0(&g->f[fi]) + 1) * tp;

		E(END_OF_LINE, 4 * (t1 + 4) + 2 * tp, 1);
		E(END_OF_LINE, 4 * (t1 + 8) + 2 * tp, 0);
	}
	/* GEN_PDEN low from vsync start - 1.5 lines to vsync end + 1.5 lines, per field */
	for (fi = 0; fi < nf; fi++) {
		s64 b = 4 * FL0(&g->f[fi]) * tp - 6 * (s64)tp;
		s64 e = 4 * (FL0(&g->f[fi]) + g->f[fi].vs) * tp + 6 * (s64)tp;

		pe[ne++] = ev_key(g, b, 0);
		E(GEN_PDEN, b, 0);
		pe[ne++] = ev_key(g, e, 1);
		E(GEN_PDEN, e, 1);
	}
	np = pden_pulses(g, pe, ne, p);
	for (i = 0; i < np; i++) {
		ret = loc_hsync(g, &p[i]);
		if (ret)
			goto out;
	}
	for (fi = 0; fi < nf; fi++)
		for (l = FACT0(&g->f[fi]); l < FACT1(&g->f[fi]); l++) {
			s64 b = (s64)l * tp + a;

			E(CURS_HPOS, 4 * (b - 3), 1);
			E(CURS_HPOS, 4 * (b + act - 3), 0);
		}
	/* every line starting within [first active, end of active], the next one included */
	for (fi = 0; fi < nf; fi++)
		for (l = FACT0(&g->f[fi]); l <= FACT1(&g->f[fi]) && l < tl; l++) {
			s64 b = (s64)l * tp + a;

			E(CURS_VPOS, 4 * (b - 8), 1);
			E(CURS_VPOS, 4 * (b - 4), 0);
		}
	/* multi-field formats reset per field, from the field start */
	for (fi = 0; fi < nf; fi++) {
		if (nf > 1)
			E(DMA_RESET_N, 4 * FL0(&g->f[fi]) * tp, 0);
		E(DMA_RESET_N, 4 * ((s64)FACT0(&g->f[fi]) * tp - dmaoff), 1);
		if (nf == 1)
			break;
	}
	for (fi = 0; fi < nf; fi++)
		for (l = FACT0(&g->f[fi]); l < FACT1(&g->f[fi]); l++) {
			s64 b = (s64)l * tp + a;

			E(HIF_H_UPDATE_EN, 4 * (b - 46), 0);
			E(HIF_H_UPDATE_EN, 4 * (b + act - 16), 1);
		}
	E(VINT, 4 * (s64)tp, 1);
	E(VINT, 8 * (s64)tp, 0);
	E(SWP_RDY_LCK, 0, 1);
	E(SWP_RDY_LCK, 12 * (s64)tp, 0);
	for (fi = 0; fi < nf; fi++) {
		E(HIF_V_UPDATE_EN, 4 * (s64)FACT0(&g->f[fi]) * tp, 0);
		E(HIF_V_UPDATE_EN, 4 * (s64)FACT1(&g->f[fi]) * tp, 1);
	}
	for (fi = 0; fi < nf; fi++)
		for (l = FACT0(&g->f[fi]); l < FACT1(&g->f[fi]); l++) {
			s64 b = (s64)l * tp + a;

			E(XMP_CBLANK_N, 4 * (b - 26), 1);
			E(XMP_CBLANK_N, 4 * (b + act - 26 + non64), 0);
		}
	for (fi = 0; fi < nf; fi++) {
		E(END_OF_FIELD, 4 * FL0(&g->f[fi]) * tp, 0);
		E(END_OF_FIELD, 4 * FL0(&g->f[fi]) * tp + 7 * (s64)tp, 1);
	}
	for (fi = 0; fi < nf; fi++)
		for (l = FACT0(&g->f[fi]); l < FACT1(&g->f[fi]); l++) {
			s64 b = (s64)l * tp + a;

			for (i = 0; i < npk; i++) {
				E(REQUEST_SRC, 4 * (b + 128 * i - 98), 1);
				E(REQUEST_SRC, 4 * (b + 128 * i + 64 - 98), 0);
			}
		}
#undef FEND
#undef FACT1
#undef FACT0
#undef FL0
#undef E
out:
	kvfree(p);
	kvfree(pe);
	return ret;
}

struct chg {
	u32 t, s;
};

struct lines {
	struct chg *c;		/* per line changes, offsets within the line */
	u32 *start;		/* tl + 1 indices into c */
};

static u32 apply_ev(u32 state, u64 ev)
{
	u32 ch = (ev >> 28) & 0x1f;

	return (state & ~(1u << ch)) | (u32)(ev & 1) << ch;
}

static int line_eq(const struct lines *L, u32 a, u32 b)
{
	u32 na = L->start[a + 1] - L->start[a], nb = L->start[b + 1] - L->start[b];

	return na == nb && !memcmp(&L->c[L->start[a]], &L->c[L->start[b]], na * sizeof(*L->c));
}

/* odsy_vfc.encode_line(): one line block without pad and address */
static int encode_line(struct odsy_vtg *v, const struct chg *c, u32 n, u32 length)
{
	u32 k, prev_bc = ~0u;

	for (k = 0; k < n; k++) {
		u32 end = k + 1 < n ? c[k + 1].t : length, d, bc, nch, j;

		if (end <= c[k].t)
			return -EINVAL;
		d = end - c[k].t;
		bc = c[k].s & 0x3fff;
		nch = d / MAX_DUR + (d % MAX_DUR ? 1 : 0);
		for (j = 0; j < nch; j++) {
			u32 dur = j < d / MAX_DUR ? MAX_DUR : d % MAX_DUR;
			u32 last = k + 1 == n && j + 1 == nch;
			u32 cw = j == 0 && bc != prev_bc;

			if (v->nline + 1 + cw > ODSY_VTG_LINE_HW)
				return -E2BIG;
			v->line[v->nline++] = last << 15 | dur << 8 | !cw << 7 | ((c[k].s >> 14) & 0x7f);
			if (cw)
				v->line[v->nline++] = last << 15 | ((bc >> 7) & 0x7f) << 8 | 0x80 | (bc & 0x7f);
		}
		prev_bc = bc;
	}
	return 0;
}

static int tables(struct gen *g, struct odsy_vtg *v)
{
	u32 tp = g->tp, tl = g->tl, i, j, l, nchg = 0, nl = 0, cur, nruns = 0, nblk = 0;
	struct chg *chg = NULL;
	struct lines L = { };
	u32 *run_line = NULL, *run_cnt = NULL, *blk_line = NULL, *blk_addr = NULL;
	u32 state = INIT_HIGH;
	int ret = -ENOMEM;

	sort(g->ev, g->n, sizeof(*g->ev), cmp_u64, NULL);
	chg = kvcalloc(g->n + 1, sizeof(*chg), GFP_KERNEL);
	L.c = kvcalloc(g->n + 1 + tl, sizeof(*L.c), GFP_KERNEL);
	L.start = kvcalloc(tl + 1, sizeof(*L.start), GFP_KERNEL);
	run_line = kvcalloc(tl, sizeof(u32), GFP_KERNEL);
	run_cnt = kvcalloc(tl, sizeof(u32), GFP_KERNEL);
	blk_line = kvcalloc(tl, sizeof(u32), GFP_KERNEL);
	blk_addr = kvcalloc(tl, sizeof(u32), GFP_KERNEL);
	v->frame = kvcalloc(ODSY_VTG_FRAME_HW, sizeof(u16), GFP_KERNEL);
	v->line = kvcalloc(ODSY_VTG_LINE_HW, sizeof(u16), GFP_KERNEL);
	if (!chg || !L.c || !L.start || !run_line || !run_cnt || !blk_line || !blk_addr ||
	    !v->frame || !v->line)
		goto out;

	/* state changes on the frame timeline, time 0 always present */
	i = 0;
	while (i < g->n && !(g->ev[i] >> 33))
		state = apply_ev(state, g->ev[i++]);
	chg[nchg++] = (struct chg){ 0, state };
	while (i < g->n) {
		u32 t = g->ev[i] >> 33;

		while (i < g->n && (u32)(g->ev[i] >> 33) == t)
			state = apply_ev(state, g->ev[i++]);
		if (chg[nchg - 1].s != state)
			chg[nchg++] = (struct chg){ t, state };
	}
	/* per line change lists */
	cur = chg[0].s;
	for (l = 0, j = 0; l < tl; l++) {
		u32 a = l * tp, first = nl, keep;

		L.start[l] = nl;
		L.c[nl++] = (struct chg){ 0, cur };
		while (j < nchg && chg[j].t < a + tp) {
			if (chg[j].t == a)
				L.c[first] = (struct chg){ 0, chg[j].s };
			else if (chg[j].t > a)
				L.c[nl++] = (struct chg){ chg[j].t - a, chg[j].s };
			cur = chg[j++].s;
		}
		/* drop entries that repeat the previous state */
		for (i = first + 1, keep = first + 1; i < nl; i++)
			if (L.c[i].s != L.c[keep - 1].s)
				L.c[keep++] = L.c[i];
		nl = keep;
	}
	L.start[tl] = nl;
	/* runs of identical lines */
	for (l = 0; l < tl; l++) {
		if (nruns && line_eq(&L, run_line[nruns - 1], l)) {
			run_cnt[nruns - 1]++;
			continue;
		}
		run_line[nruns] = l;
		run_cnt[nruns++] = 1;
	}
	/* identical lines share one block, also across runs */
	for (i = 0; i < nruns; i++) {
		u32 addr = ~0u;

		for (j = 0; j < nblk; j++)
			if (line_eq(&L, blk_line[j], run_line[i]))
				addr = blk_addr[j];
		if (addr == ~0u) {
			l = run_line[i];
			addr = v->nline;
			ret = encode_line(v, &L.c[L.start[l]], L.start[l + 1] - L.start[l], tp);
			if (ret)
				goto out;
			ret = -E2BIG;
			if (v->nline + 2 > ODSY_VTG_LINE_HW)
				goto out;
			if (v->nline % 2 == 0)
				v->line[v->nline++] = 0;
			v->line[v->nline++] = addr;
			blk_line[nblk] = l;
			blk_addr[nblk++] = addr;
		}
		ret = -E2BIG;
		if (v->nframe + 4 > ODSY_VTG_FRAME_HW || run_cnt[i] > 0xffff)
			goto out;
		v->frame[v->nframe++] = addr / 2;
		v->frame[v->nframe++] = run_cnt[i];
	}
	v->frame[v->nframe++] = 0;
	v->frame[v->nframe++] = 0;
	ret = 0;
out:
	kvfree(blk_addr);
	kvfree(blk_line);
	kvfree(run_cnt);
	kvfree(run_line);
	kvfree(L.start);
	kvfree(L.c);
	kvfree(chg);
	return ret;
}

/*
 * Pixel clock searches (VPro_Board.def:1-291).  The vendor rule compares
 * ppm errors |12 fd / rd - df| / df; here as exact rationals
 * |12e6 fd - hz rd| / rd, cross multiplied.
 */
struct pll_best {
	u64 num, den;		/* error = num / den */
	int err;		/* bit count score, -1 none */
	u32 fd, rd, ps, code;
};

static u64 absdiff(u64 a, u64 b)
{
	return a > b ? a - b : b - a;
}

static int bits_over(u32 v, int top)
{
	int k, n = 0;

	for (k = 1; k <= top; k++)
		n += v > (1u << k);
	return n;
}

static void pll_consider(struct pll_best *b, u32 hz, u32 fd, u32 rd, int err, u32 ps, u32 code)
{
	u64 num = absdiff(12000000ull * fd, (u64)hz * rd), den = rd;

	/* fe <= gfe: first candidate or not worse */
	if (b->err != -1 && num * b->den > b->num * den)
		return;
	if (b->err != -1 && num * b->den < b->num * den)
		b->err = -1;
	if (b->err == -1 || err < b->err) {
		b->num = num;
		b->den = den;
		b->err = err;
		b->fd = fd;
		b->rd = rd;
		b->ps = ps;
		b->code = code;
	}
}

/* fd window [lo, up] of the reference: VCO limits vlo..vhi MHz for post divider ps */
static void fd_window(u32 hz, u32 rd, u32 ps, u32 vlo, u32 vhi, u32 *lo, u32 *up)
{
	u64 l = div64_u64((u64)hz * rd, 12000000), u = l + 1;
	u64 m = 12ull * ps;

	/* v = vhi rd / (12 ps): above it both clamp to int(v) */
	if (u * m > (u64)vhi * rd)
		u = div64_u64((u64)vhi * rd, m);
	if (l * m > (u64)vhi * rd)
		l = div64_u64((u64)vhi * rd, m);
	/* v = vlo rd / (12 ps) + 1: below it both clamp to int(v) */
	if ((u - 1) * m < (u64)vlo * rd || u == 0)
		u = div64_u64((u64)vlo * rd, m) + 1;
	if (l == 0 || (l - 1) * m < (u64)vlo * rd)
		l = div64_u64((u64)vlo * rd, m) + 1;
	*lo = l > 0xffffffffull ? 0xffffffff : l;
	*up = u > 0xffffffffull ? 0xffffffff : u;
}

static int ics_pll(u32 hz, struct odsy_vtg *v)
{
	static const u32 post[] = { 16, 8, 4, 2 };
	struct pll_best b = { .err = -1 };
	u32 i, rd, fd, lo, up;
	int k;

	for (i = 0; i < 4; i++) {
		u32 ps = post[i];

		/* rd 129..24; f_ref / rd < 0.5 MHz drops 24 */
		for (rd = 129; rd >= 24; rd--) {
			fd_window(hz, rd, ps, 125, 500, &lo, &up);
			up = up < 12 ? 12 : up > 4103 ? 4103 : up;
			lo = lo < 12 ? 12 : lo > 4103 ? 4103 : lo;
			for (fd = up; fd >= lo; fd--) {
				u64 vco = 12ull * fd * ps;

				if (vco > 125ull * rd && vco < 500ull * rd && rd > 24)
					pll_consider(&b, hz, fd, rd, bits_over(fd, 12) + bits_over(rd, 7),
						     ps, i);
				if (!fd)
					break;
			}
		}
	}
	if (b.err == -1)
		return -ERANGE;
	k = b.fd - 8;
	v->ics[0] = 0;				/* DPAControl */
	v->ics[1] = 0;				/* DPAOffset */
	v->ics[2] = k & 0xff;			/* FdBkDiv0 */
	v->ics[3] = (k & 0xf00) >> 8;		/* FdBkDiv1 */
	v->ics[4] = 1;				/* InputControl */
	v->ics[5] = 2 | (3 - b.code) << 4;	/* LoopControl: post 2/4/8/16 -> 0..3 */
	v->ics[6] = 128 + b.rd - 2;		/* Osc_Div */
	v->ics[7] = 1;				/* OutputEnables */
	v->ics_khz = div64_u64(div64_u64(12000000ull * b.fd, b.rd) + 500, 1000);
	return 0;
}

static int ami_pll(u32 hz, struct odsy_vtg *v, struct pll_best *res)
{
	static const u32 t2[] = { 1, 3, 5, 4 }, t3[] = { 1, 3 };
	struct pll_best b = { .err = -1 };
	u32 rd, fd, lo, up;
	int p1, p2, p3;

	for (rd = 4096; rd >= 1; rd--)
		for (p1 = 3; p1 >= 0; p1--)
			for (p2 = 3; p2 >= 0; p2--)
				for (p3 = 1; p3 >= 0; p3--) {
					u32 ps = (1u << p1) * t2[p2] * t3[p3];

					fd_window(hz, rd, ps, 40, 230, &lo, &up);
					up = up > 16384 ? 16384 : up;
					lo = lo > 16384 ? 16384 : lo;
					if (up < 56)
						up = (up & ~7u) + 7;
					if (lo < 56)
						lo &= ~7u;
					for (fd = up; fd >= lo && fd; fd--) {
						u64 vco = 12ull * fd * ps;

						if ((fd >> 3) >= (fd & 7) && vco > 40ull * rd &&
						    vco < 230ull * rd)
							pll_consider(&b, hz, fd, rd,
								     bits_over(fd, 13) + bits_over(rd, 11) + (ps == 1),
								     ps, p3 << 4 | p2 << 2 | p1);
					}
				}
	if (b.err == -1)
		return -ERANGE;
	v->ami[0] = b.rd & 0xff;
	v->ami[1] = (b.rd >> 8) & 0xf;
	v->ami[2] = b.code;
	v->ami[3] = b.fd & 0xff;
	v->ami[4] = (b.fd & 0x3f00) >> 8;
	v->ami[5] = 12ull * b.fd * b.ps > 140ull * b.rd ? 0 : 0x10;
	v->ami[6] = 0;
	v->ami[7] = 0;
	v->ami_khz = div64_u64(div64_u64(12000000ull * b.fd, b.rd) + 500, 1000);
	*res = b;
	return 0;
}

/*
 * The genlock words truncate products the VFC/odyssey.so code computes in
 * IEEE double precision; exact quotients that are integers can land one
 * below.  A minimal correctly rounded (nearest even) double for positive
 * values reproduces those operations in the vendor's order.
 */
struct sd {
	u64 m;			/* 0, or 2^52 <= m < 2^53 */
	int e;			/* value m * 2^e */
};

static u64 mask_bits(int n)
{
	return n >= 64 ? ~0ull : (1ull << n) - 1;
}

/* round hi:lo * 2^e (+ sticky below) to 53 bits */
static struct sd sd_round(u64 hi, u64 lo, int e, int sticky)
{
	int len = hi ? 128 - __builtin_clzll(hi) : lo ? 64 - __builtin_clzll(lo) : 0;
	struct sd r = { 0, 0 };
	int s, g, rest;
	u64 m;

	if (!len)
		return r;
	if (len <= 53) {
		r.m = lo << (53 - len);
		r.e = e - (53 - len);
		return r;
	}
	s = len - 53;
	m = s >= 64 ? hi >> (s - 64) : (lo >> s) | hi << (64 - s);
	g = s - 1 >= 64 ? (hi >> (s - 65)) & 1 : (lo >> (s - 1)) & 1;
	rest = s - 1 > 64 ? (lo || (hi & mask_bits(s - 65))) : !!(lo & mask_bits(s - 1));
	if (g && (rest || sticky || (m & 1)))
		m++;
	r.e = e + s;
	if (m >> 53) {
		m >>= 1;
		r.e++;
	}
	r.m = m;
	return r;
}

static struct sd sd_int(u64 n)
{
	return sd_round(0, n, 0, 0);
}

static struct sd sd_mul(struct sd a, struct sd b)
{
	u64 a0 = a.m & 0xffffffff, a1 = a.m >> 32, b0 = b.m & 0xffffffff, b1 = b.m >> 32;
	u64 p00 = a0 * b0, p01 = a0 * b1, p10 = a1 * b0, p11 = a1 * b1;
	u64 mid = (p00 >> 32) + (p01 & 0xffffffff) + (p10 & 0xffffffff);
	u64 lo = (p00 & 0xffffffff) | mid << 32;
	u64 hi = p11 + (p01 >> 32) + (p10 >> 32) + (mid >> 32);

	return sd_round(hi, lo, a.e + b.e, 0);
}

static struct sd sd_div(struct sd a, struct sd b)
{
	u64 r = a.m, q = 0;
	int i;

	if (!a.m)
		return a;
	/* 56 quotient bits by restoring division, remainder as sticky */
	for (i = 0; i < 56; i++) {
		q <<= 1;
		if (r >= b.m) {
			q |= 1;
			r -= b.m;
		}
		r <<= 1;
	}
	return sd_round(0, q, a.e - b.e - 55, r != 0);
}

/* a + b, both positive */
static struct sd sd_add(struct sd a, struct sd b)
{
	struct sd t;
	u64 hi, lo;
	int d;

	if (!b.m)
		return a;
	if (!a.m)
		return b;
	if (a.e < b.e) {
		t = a;
		a = b;
		b = t;
	}
	d = a.e - b.e;
	if (d > 63)
		return sd_round(0, a.m, a.e, 1);
	hi = d ? a.m >> (64 - d) : 0;
	lo = a.m << d;
	lo += b.m;
	hi += lo < b.m;
	return sd_round(hi, lo, b.e, 0);
}

/* int(): truncation toward zero */
static u64 sd_trunc(struct sd a)
{
	if (!a.m)
		return 0;
	return a.e >= 0 ? a.m << a.e : (-a.e >= 64 ? 0 : a.m >> -a.e);
}

#define SD_0_2	((struct sd){ 0x1999999999999aull, -55 })	/* 0.20 */
#define SD_0_4	((struct sd){ 0x1999999999999aull, -54 })	/* 40 / 100.0 */
#define SD_0_5	((struct sd){ 1ull << 52, -53 })

int odsy_vtg_check(const struct odsy_timing *t)
{
	u32 hblank = t->hfp + t->hs + t->hbp;
	u32 min_hblank = t->hact % 64 ? 128 - t->hact % 64 : 64;

	/* the achieved clock is within 1% of the desired one: exact check in build */
	if (t->clock_hz < 12000000 || t->clock_hz > 202600000)
		return -ERANGE;
	if (t->hact < 640 || t->hact > 4096 || t->vact < 480 || t->vact > 2048)
		return -EINVAL;
	if (hblank < min_hblank || t->vs < 2 || !t->hs)
		return -EINVAL;
	if (t->gen_scan != 1 && t->gen_scan != 5)
		return -EINVAL;
	if (t->nfield > 1) {
		u32 i;

		if (t->nfield > ODSY_VTG_MAX_FIELDS || !t->field)
			return -EINVAL;
		/* field 0 is the format's ActiveLinesPerFrame and VSyncLines */
		if (t->field[0].vact != t->vact || t->field[0].vs != t->vs)
			return -EINVAL;
		for (i = 0; i < t->nfield; i++)
			if (t->field[i].vs < 2 || !t->field[i].vact ||
			    t->field[i].eye < ODSY_EYE_LEFT || t->field[i].eye > ODSY_EYE_BOTH)
				return -EINVAL;
	}
	return 0;
}

/* GENScanFormat rows used here (VPro_Board.def genlock postprocess) */
struct gen_scan {
	u32 el, lhi, llo;	/* EnableLow (EnableHigh, FirstPulseLevel 0), PFD_HI/LO */
	struct sd gain;		/* LinesToGain / 100.0 */
};

static int gen_fields(const struct odsy_timing *t, struct gen *g)
{
	u32 i, l0 = 0;

	g->nf = t->nfield > 1 ? t->nfield : 1;
	g->f = kvcalloc(g->nf, sizeof(*g->f), GFP_KERNEL);
	if (!g->f)
		return -ENOMEM;
	if (t->nfield > 1) {
		for (i = 0; i < g->nf; i++) {
			const struct odsy_field *f = &t->field[i];

			g->f[i] = (struct gfield){ l0, f->vs, f->vbp, f->vact, f->vfp, f->style, f->eye };
			l0 += f->vs + f->vbp + f->vact + f->vfp;
		}
	} else {
		g->f[0] = (struct gfield){ 0, t->vs, t->vbp, t->vact, t->vfp, t->style, ODSY_EYE_BOTH };
		l0 = t->vs + t->vbp + t->vact + t->vfp;
	}
	g->tl = l0;
	g->vs0 = g->f[0].vs;
	return 0;
}

static int build(const struct odsy_timing *t, struct gen *gp, struct odsy_vtg *v)
{
	static const struct gen_scan gs1 = { 1, 0x355558, 0x355552, { 0x1999999999999aull, -54 } };
	static const struct gen_scan gs5 = { 1, 0xd56554, 0xd54556, { 0x1999999999999aull, -55 } };
	const struct gen_scan *gs = t->gen_scan == 5 ? &gs5 : &gs1;
	struct gen g = *gp;
	struct pll_best a;
	struct sd af, df, fps, pmhz, my_dcb, cr;
	u64 af_num, af_den, tt, hsp;
	u32 hz = t->clock_hz, i, dcb, npk, vact_all;
	u32 hblank = t->hfp + t->hs + t->hbp, min_hblank;
	u32 lines, dur, eps, hl, hst, hw, skip;
	bool case_a;
	int ret;

	ret = ics_pll(hz, v);
	if (!ret)
		ret = ami_pll(hz, v, &a);
	if (ret)
		return ret;
	/* AchievedFrequency 12 fd / rd MHz (AMI, also with the ICS PLL programmed) */
	af_num = 12000000ull * a.fd;
	af_den = a.rd;
	if (af_num > 202600000ull * af_den || af_num < 12000000ull * af_den)
		return -ERANGE;
	/* FramesPerSecond: the achieved rate within 1 %, else the desired one */
	case_a = 100 * absdiff(af_num, (u64)hz * af_den) < (u64)hz * af_den;
	tt = (u64)g.tl * g.tp;
	/* the vendor's double precision values: af, fps, pmhz = tl tp fps / 1e6 */
	af = sd_div(sd_mul(sd_int(12), sd_int(a.fd)), sd_int(a.rd));
	if (hz % 1000)
		df = sd_div(sd_int(hz), sd_int(1000000));
	else
		df = sd_div(sd_int(hz / 1000), sd_int(1000));
	if (case_a)
		fps = sd_div(sd_mul(af, sd_int(1000000)), sd_int(tt));
	else
		fps = sd_div(sd_mul(df, sd_int(1000000)), sd_int(tt));
	pmhz = sd_div(sd_mul(sd_int(tt), fps), sd_int(1000000));
	/* HBlank = int(blank / pmhz * af + 0.5) */
	min_hblank = t->hact % 64 ? 128 - t->hact % 64 : 64;
	if (sd_trunc(sd_add(sd_mul(sd_div(sd_int(hblank), pmhz), af), SD_0_5)) < min_hblank)
		return -EINVAL;

	/* clock dividers (DCB 266 MHz / 8 << dcb, I2C < 0.4, DDC < 0.1 MHz) */
	for (dcb = 0; dcb < 4; dcb++)
		if (af_num * (8u << dcb) > 266000000ull * af_den)
			break;
	if (dcb == 4)
		return -ERANGE;
	{
		static const u32 i2cdv[] = { 20, 24, 48, 96, 192, 384 };
		static const u32 ddcdv[] = { 20, 24, 28, 96, 192, 384, 768 };

		for (i = 0; i < 6 && !(2660 < 4 * (8u << dcb) * i2cdv[i]); i++)
			;
		v->i2c = i;
		for (i = 0; i < 7 && !(2660 < (8u << dcb) * ddcdv[i]); i++)
			;
		if (i == 7)
			return -ERANGE;
		v->ddc = i;
	}
	v->dcb = dcb;

	/* genlock postprocess (VPro_Board.def), the vendor's operation order */
	my_dcb = sd_div(sd_int(250), sd_int(8u << dcb));
	cr = sd_div(my_dcb, af);
	hsp = sd_trunc(sd_add(sd_mul(sd_div(sd_int(t->hs), pmhz), df), SD_0_5));
	eps = sd_trunc(sd_mul(sd_mul(sd_int(hsp), SD_0_2), cr));
	skip = t->vact / 2 > 0xff ? 0xff : t->vact / 2;
	v->gen[0] = skip << 24 | gs->el << 21 | 1 << 19 | (eps & 0x3ffff) << 1;	/* lPFD */
	v->gen[1] = 1;						/* hPFD */
	v->gen[2] = gs->lhi;					/* lPFD_HI */
	v->gen[3] = 0;
	v->gen[4] = gs->llo;					/* lPFD_LO */
	v->gen[5] = 0;
	dur = sd_trunc(sd_mul(sd_mul(sd_div(sd_int(1), fps), my_dcb), sd_int(1000000)));
	lines = sd_trunc(sd_mul(sd_int(g.tl), gs->gain));
	v->gen[6] = (lines & 0xff) << 24 | (dur & 0xffffff);			/* lPSD */
	v->gen[7] = 1 << 10 | 6 << 7 | 3 << 4 | (lines & 0xf00) >> 8;	/* hPSD */
	hl = sd_trunc(sd_mul(sd_int(g.tp), cr));
	hst = sd_trunc(sd_mul(sd_int(hsp), cr));
	hw = sd_trunc(sd_mul(sd_int(3 * hsp), cr));
	v->gen[8] = (hst & 0xff) << 24 | (hl & 0x7fff) << 1;		/* lHMASK */
	v->gen[9] = (hw & 0x7fff) << 7 | (hst & 0x7f00) >> 8;		/* hHMASK */
	v->gen[10] = (hst & 0x7fff) << 1 | 1;				/* BP_CLAMP */
	v->gen[11] = 0;							/* GENLOCK */
	/* odsy_timings.o records carry no genlock words (MS §11.3, T) */
	if (t->builtin) {
		memset(v->gen, 0, sizeof(v->gen));
		v->gen[1] = 1;
	}

	v->vtg_control = 0x1f0;
	v->vtg_init = 0;
	v->vtg_chanen = 0x3fffff;
	v->dac = t->builtin ? 0x6 : 0x4;	/* bit 1: RS343A_Levels term (MS §11.3) */
	v->dp = 0x2 | 0x300;
	if (t->ttl_sync & 4)
		v->dp |= 0x8;
	if (t->ttl_sync & 2)
		v->dp |= 0x30;
	if (t->ttl_sync)
		v->dp |= 0x4;
	if (t->stereo)
		v->dp |= 0x40;
	v->sm = 0x10120000;
	v->width = t->hact;
	v->height = t->vact;

	/* waveform events: per line 12, per active line 12 + 2 per fetch request, per field 32 */
	npk = (t->hact + 127) / 128;
	for (i = 0, vact_all = 0; i < g.nf; i++)
		vact_all += g.f[i].vact;
	g.max = g.tl * 12 + vact_all * (12 + 2 * npk) + 32 * g.nf + 32;
	g.ev = kvcalloc(g.max, sizeof(*g.ev), GFP_KERNEL);
	if (!g.ev)
		return -ENOMEM;
	ret = waveforms(&g);
	if (!ret)
		ret = tables(&g, v);
	kvfree(g.ev);
	return ret;
}

int odsy_vtg_build(const struct odsy_timing *t, struct odsy_vtg *v)
{
	struct gen g = { .t = t };
	int ret;

	memset(v, 0, sizeof(*v));
	ret = odsy_vtg_check(t);
	if (ret)
		return ret;
	g.tp = t->hact + t->hfp + t->hs + t->hbp;
	if (g.tp > 32768)
		return -EINVAL;
	ret = gen_fields(t, &g);
	if (ret)
		return ret;
	g.F = g.tp * g.tl;
	ret = build(t, &g, v);
	kvfree(g.f);
	if (ret)
		odsy_vtg_free(v);
	return ret;
}

void odsy_vtg_free(struct odsy_vtg *v)
{
	kvfree(v->frame);
	kvfree(v->line);
	v->frame = NULL;
	v->line = NULL;
	v->nframe = v->nline = 0;
}
