// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT video format generator: the mgras.def board rules (IRIX 6.5.22
 * VFC) for progressive single-field formats, ported from mgras_vfc.py
 * (MS §4-§9; 25/65 presets byte-exact there, the rest +-1 clock in strobes).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#ifdef IMPACT_VFC_USERSPACE
#include "impact_vfc_test.h"
#else
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/slab.h>
#include <linux/sort.h>
#include <linux/string.h>
#endif

#include "impact_vfc.h"

/* event times in 1e-7 pixel units: integral for pixels, 0.1 us and quarter lines */
#define TS		10000000LL
#define P(px)		((s64)(px) * TS)
#define NSIG		21
#define MAXRUN		0x7f
#define MAX_TRQ		14

enum {
	VINT_N, VSTAT_N, LEFT_LKOUT_N, VID_HDRIVE_N, VID_VDRIVE_N, FRAME_LOCK_N,
	MCO_VSYNC_N, LDTOPSCAN_N, DAC_TRISYNC_N, MON_HSYNC_N, MON_VSYNC_N,
	ODDFIELD_VC_N, EOF_VC_N, VPOS_VC_N, VIS_LN_VC_N, HPOS_VC_N, DAC_CSYNC,
	UPDATE_EN_N, TRQ_N, VBLANK_PP_N, HBLANK_PP_N,
};

/* mgras.def initial signal states, bit = signal index */
#define INIT_STATE	(BIT(VINT_N) | BIT(FRAME_LOCK_N) | BIT(LDTOPSCAN_N) |		\
			 BIT(DAC_TRISYNC_N) | BIT(MON_HSYNC_N) | BIT(MON_VSYNC_N) |	\
			 BIT(ODDFIELD_VC_N) | BIT(EOF_VC_N) | BIT(VPOS_VC_N) |		\
			 BIT(VIS_LN_VC_N) | BIT(HPOS_VC_N) | BIT(DAC_CSYNC) | BIT(TRQ_N))

struct vfc_ev {
	s64 t;
	u32 seq;
	u32 clk;
	u8 sig, lv;
};

struct vfc {
	const struct impact_vfc_mode *m;
	struct impact_vfc_out *o;
	u32 H, V, H2;
	u64 f;			/* pixel clock Hz */
	struct vfc_ev *ev;
	u32 nev, maxev;
	bool overflow;
};

static s64 us10(struct vfc *g, s64 tenths)
{
	return tenths * (s64)g->f;
}

static void ev(struct vfc *g, int sig, int lv, s64 t)
{
	struct vfc_ev *e;

	if (g->nev >= g->maxev) {
		g->overflow = true;
		return;
	}
	e = &g->ev[g->nev];
	e->t = t;
	e->seq = g->nev++;
	e->sig = sig;
	e->lv = lv;
}

/* mgras.def:516-713 DIB control words and TRQ schedule */
static int vfc_dib(struct vfc *g, bool db32)
{
	struct impact_vfc_out *o = g->o;
	int apl = g->m->hactive, tpl = g->H;
	int mod, olay_oct, main_oct, main_loads, olay_loads, total, i, j, k;
	int main_depth = 192 * (db32 ? 2 : 4), olay_depth = 768 * 2;
	int main_low = 192, olay_low = db32 ? 300 : 192;
	u32 c1 = db32 ? 0x3bdd : 0x37bd, c2 = 0, c3 = 0, ntrq = 0, sr1, sr2;
	int t = 0, main_level = 0, olay_level = 0, nextallowed, min_xfr;

	mod = apl % 768;
	olay_oct = mod / 48 + (mod % 48 ? 1 : 0);
	mod = apl % 192;
	main_oct = mod / 12 + (mod % 12 ? 1 : 0);
	o->dib_ctl[0] = olay_oct | main_oct << 4 | 1 << 8 | db32 << 9;

	main_loads = DIV_ROUND_UP(apl, 192);
	olay_loads = DIV_ROUND_UP(apl, 768);
	total = main_loads + olay_loads;
	if (total > 31)
		return -EINVAL;
	for (i = total - 1; i >= 0; i--)
		if (c1 >> i & 1) {
			c3 |= 1u << i;
			break;
		}
	for (i = total - 1; i >= 0; i--)
		if (!(c1 >> i & 1)) {
			c3 |= 1u << i;
			break;
		}
	if (!db32) {
		for (i = 0, j = 1; i < total - 1; i++, j++) {
			if (j == 3 || j == total - 1) {
				c2 |= 1u << i;
				j = 0;
				ntrq++;
			}
		}
	} else {
		for (i = 0; i < total - 1; i++) {
			if (!(c1 >> i & 1) || (c1 >> (i + 1) & 1)) {
				c2 |= 1u << i;
				ntrq++;
			}
		}
	}
	c2 |= 1u << (total - 1);
	ntrq++;

	memset(o->trq, 0, sizeof(o->trq));
	sr1 = c1;
	sr2 = c2;
	if (apl <= 800) {
		nextallowed = 26;
		min_xfr = 100;
	} else {
		nextallowed = 102;
		min_xfr = 175;
	}
	for (k = 0; k < ntrq; k++) {
		int main_add = 0, olay_add = 0;
		bool done;

		do {
			if (sr1 & 1)
				main_add += 192;
			else
				olay_add += 768;
			done = sr2 & 1;
			sr1 >>= 1;
			sr2 >>= 1;
		} while (!done);

		while (t < tpl) {
			if ((main_level < main_low || olay_level < olay_low) && k)
				return -ERANGE;	/* "Cannot find TRQ solution" */
			if (t >= tpl - apl) {
				main_level--;
				olay_level--;
			}
			if (main_depth - main_level >= main_add &&
			    olay_depth - olay_level >= olay_add && t >= nextallowed) {
				main_level += main_add;
				olay_level += olay_add;
				nextallowed = t + min_xfr;
				if (k >= MAX_TRQ)
					return -ERANGE;
				o->trq[k] = t;
				t++;
				break;
			}
			t++;
		}
	}
	o->dib_ctl[1] = c1;
	o->dib_ctl[2] = c2;
	o->dib_ctl[3] = c3;
	o->ntrq = ntrq;
	return 0;
}

/* mgras.def:757-850 PLL search, exact rational form of the float search */
static int vfc_pll(struct vfc *g)
{
	const u64 osc = 16500000, target = g->f;
	u64 best_e = 200000000, best_d = 1, best_num = 0, best_den = 1;
	int rs, r, v, ps, vs, s, found = 0;

	if (target > 160000000 || target < 12000000)
		return -ERANGE;
	for (rs = 0; rs < 2; rs++)
	for (r = 2; r < 16; r++)
	for (v = 2; v < 16; v++)
	for (ps = 0; ps < 4; ps++)
	for (vs = 0; vs < 2; vs++)
	for (s = 0; s < 4; s++) {
		u64 num = osc * (vs + 1) * (4 * (v + 2) + s);
		u64 dvco = (rs + 1) * (r + 2), den = dvco << ps;
		u64 tn = target * den, e = num > tn ? num - tn : tn - num;

		if (e * best_d < best_e * den && num > 120000000ull * dvco &&
		    num < 260000000ull * dvco) {
			best_e = e;
			best_d = den;
			best_num = num;
			best_den = den;
			g->o->pll[0] = r;
			g->o->pll[1] = v;
			g->o->pll[2] = s * 64 + ps * 16 + (1 - vs) * 4 + rs * 2 + 1;
			found = 1;
		}
	}
	if (!found)
		return -ERANGE;
	g->o->achieved_hz = div64_u64(best_num, best_den);
	/* (hactive - 102) / f must exceed 1 us between first TRQ and line start */
	if ((u64)(g->m->hactive - 102) * best_den * 1000000ull <= best_num)
		return -ERANGE;
	return 0;
}

static int vfc_take(int down, int x36, int x9, int yt)
{
	down -= x36 * yt;
	return down < x36 * yt + x9 * yt ? 0 : down;
}

/* mgras.def:959-1088 RDRAM banks (no stereo) */
static int vfc_drb(struct vfc *g, bool db32, bool zbuf)
{
	struct impact_vfc_out *o = g->o;
	int apl = g->m->hactive, rss = g->m->rss;
	int x9 = DIV_ROUND_UP(apl, 768), x36 = DIV_ROUND_UP(apl, 192);
	int yt = (DIV_ROUND_UP(g->m->vactive, 16) + rss - 1) / rss;
	int down = 0x400, up = 0, ab, cd = 0, pab, pcd, olay, idx = 0, i, j;
	int len = x36 * yt;

	o->drb_size = x9 | x36 << 2 | (rss == 1 ? 0 : 1) << 6 | (rss == 1 ? 3 : 2) << 8;
	memset(o->banks, 0, sizeof(o->banks));

	if (db32) {
		down = vfc_take(down, x36, x9, yt);
		cd = down;
	}
	down = vfc_take(down, x36, x9, yt);
	ab = down;
	if (!db32)
		cd = ab;
	if (!ab) {
		ab = cd;
		cd = 0;
	}
	if (db32)
		o->banks[idx++] = cd;
	o->banks[idx++] = ab;
	pab = ab;
	pcd = cd;
	o->drb_main = ab | cd << 10;
	if (!down)
		up = len;
	if (!zbuf && ab && cd) {
		o->banks[idx++] = up;
		up += len;
	}
	if (zbuf) {
		o->banks[idx++] = up;
		up += len;
	}
	ab = up;
	up += x9 * yt;
	cd = ab;
	olay = ab;
	if (cd > 0x200 - len)
		cd = 0x200 - len;
	o->drb_overlay = (u32)(ab | cd << 10);
	o->dib_pointer = pab | pcd << 10 | olay << 20;
	while (idx < 6 && up + len <= down) {
		o->banks[idx++] = up;
		up += len;
	}
	o->total_banks = idx;
	o->visible_banks = db32 ? 2 : 1;

	/* ours: the rules do not check that the buffers fit the 0x400 tiles */
	if (olay + x9 * yt > 0x400)
		return -ENOSPC;
	for (i = 0; i < idx; i++) {
		if (o->banks[i] + len > 0x400 ||
		    (o->banks[i] < olay + x9 * yt && olay < o->banks[i] + len))
			return -ENOSPC;
		for (j = 0; j < i; j++)
			if (o->banks[i] < o->banks[j] + len && o->banks[j] < o->banks[i] + len)
				return -ENOSPC;
	}
	return 0;
}

static void vfc_rules(struct vfc *g)
{
	const struct impact_vfc_mode *m = g->m;
	s64 H = g->H, V = g->V, VH = V * H, k;
	s64 hs = m->hsync, hbp = m->hbp, hfp = m->hfp, ha = m->hactive;
	s64 vs_b = 0, vs_e = m->vsync * H, vbp_b = vs_e, vbp_e = vs_e + m->vbp * H;
	s64 fa_b = vbp_e, fa_e = fa_b + m->vactive * H, vfp_b = fa_e;
	s64 d = m->rss == 2 ? 54 : 48, start, first, b, e;
	int hl = m->hsync_pos ? 1 : 0, vl = m->vsync_pos ? 1 : 0, level, i;

	/* VINT_N, VSTAT_N */
	ev(g, VINT_N, 0, P(fa_e) - us10(g, 3));
	ev(g, VINT_N, 1, P(fa_e));
	if (vfp_b < VH)
		ev(g, VSTAT_N, 0, P(vfp_b));
	if (vbp_b < VH)
		ev(g, VSTAT_N, 1, P(vbp_e));
	/* HBLANK_PP_N */
	for (k = 0; k < V; k++) {
		ev(g, HBLANK_PP_N, 0, P((k + 1) * H - hfp));
		ev(g, HBLANK_PP_N, 1, P(k * H + hs + hbp));
	}
	/* VBLANK_PP_N, LDTOPSCAN_N, LEFT_LKOUT_N */
	ev(g, VBLANK_PP_N, 1, P(fa_b));
	ev(g, VBLANK_PP_N, 0, P(fa_e));
	ev(g, LDTOPSCAN_N, 0, P(fa_b) - us10(g, 20));
	ev(g, LDTOPSCAN_N, 1, P(fa_b) - us10(g, 10));
	ev(g, LEFT_LKOUT_N, 1, P(fa_b + H));
	ev(g, LEFT_LKOUT_N, 0, P(fa_e - H));
	/* UPDATE_EN_N: front porches, then back porches starting in [fa_b, fa_e] */
	first = max_t(s64, div64_s64(fa_b, H) - 1, 0);
	for (k = first; k < V; k++) {
		b = k * H + hs + hbp + ha;
		if (b > fa_e)
			break;
		if (b >= fa_b)
			ev(g, UPDATE_EN_N, 0, P(b + 50));
	}
	for (k = first; k < V; k++) {
		b = k * H + hs;
		if (b > fa_e)
			break;
		if (b >= fa_b)
			ev(g, UPDATE_EN_N, 1, P(b + hbp - 50));
	}
	/* DAC_CSYNC: format sync edges, vertical sync lines, back porch */
	for (k = 0, level = 1; k < V; k++) {
		bool invs = vs_b <= k * H && k * H < vs_e;

		if (level) {
			ev(g, DAC_CSYNC, 0, P(k * H + 12));
			level = 0;
		}
		if (!invs) {
			ev(g, DAC_CSYNC, 1, P(k * H + hs + 12));
			level = 1;
		}
	}
	for (k = 0; k <= min_t(s64, m->vsync, V - 1); k++)
		ev(g, DAC_CSYNC, 0, P(k * H + 12));
	if (vbp_b < VH) {
		ev(g, DAC_CSYNC, 1, P(vbp_b - hfp + 12));
		ev(g, DAC_CSYNC, 0, P(vbp_b + 12));
	}
	/* VID_HDRIVE_N, VID_VDRIVE_N (no video option) */
	for (k = 0; k < V; k++) {
		ev(g, VID_HDRIVE_N, 0, P((k + 1) * H - hfp + 28));
		ev(g, VID_HDRIVE_N, 1, P(k * H + hs + hbp - 72));
	}
	ev(g, VID_VDRIVE_N, 0, P(vs_b + 28 - hfp));
	ev(g, VID_VDRIVE_N, 1, P(vs_e - 72 - hfp));
	/* MON_HSYNC_N / MON_VSYNC_N with the sync pipeline delay */
	for (k = 0; k < V; k++) {
		ev(g, MON_HSYNC_N, hl, P(k * H + d));
		ev(g, MON_HSYNC_N, !hl, P(k * H + hs + d));
	}
	ev(g, MON_VSYNC_N, vl, P(vs_b + d));
	ev(g, MON_VSYNC_N, !vl, P(vs_e + d));
	/* MCO_VSYNC_N */
	for (k = 0; k < V; k++) {
		s64 frac = k == V - 2 ? P(H) / 4 : P(H) / 2;

		ev(g, MCO_VSYNC_N, 1, P(k * H));
		ev(g, MCO_VSYNC_N, 0, P((k + 1) * H) - frac);
	}
	/* VPOS_VC_N, EOF_VC_N */
	ev(g, VPOS_VC_N, 0, P(fa_b - 32 * H));
	ev(g, VPOS_VC_N, 1, P(fa_b - 31 * H));
	ev(g, EOF_VC_N, 0, P(0));
	ev(g, EOF_VC_N, 1, P(H));
	/* HPOS_VC_N */
	start = fa_b - 31 * H;
	for (k = 0; k < V; k++) {
		b = k * H;
		if (start <= b && b <= fa_e) {
			ev(g, HPOS_VC_N, 0, P(b + hs + hbp - 40));
			ev(g, HPOS_VC_N, 1, P(b + ha + hs + hbp));
		}
	}
	/* VIS_LN_VC_N over the lines overlapping Field Active */
	for (k = div64_s64(fa_b, H); k <= min_t(s64, div64_s64(fa_e, H), V - 1); k++) {
		ev(g, VIS_LN_VC_N, 0, P(k * H + hs + hbp - 2));
		ev(g, VIS_LN_VC_N, 1, P((k + 1) * H - hfp - 2));
	}
	/* FRAME_LOCK_N */
	ev(g, FRAME_LOCK_N, 0, P(vs_b) - P(3 * H) / 4);
	ev(g, FRAME_LOCK_N, 1, P(vs_b) - P(3 * H) / 4 + us10(g, 20));
	/* TRQ_N per active line */
	for (k = first; k < V; k++) {
		b = k * H + hs + hbp;
		if (b > fa_e)
			break;
		if (b < fa_b)
			continue;
		for (i = 0; i < g->o->ntrq; i++) {
			e = b + g->o->trq[i] - hfp - hbp - hs;
			ev(g, TRQ_N, 0, P(e));
			ev(g, TRQ_N, 1, P(e) + us10(g, 2));
		}
	}
}

static int vfc_ev_cmp(const void *a, const void *b)
{
	const struct vfc_ev *x = a, *y = b;

	if (x->clk != y->clk)
		return x->clk < y->clk ? -1 : 1;
	if (x->t != y->t)
		return x->t < y->t ? -1 : 1;
	return x->seq < y->seq ? -1 : (x->seq > y->seq);
}

struct vfc_line {
	u16 *w;
	u32 n;
};

/* Signal events -> deduplicated VC3 line sequences + frame table (MS §4.3) */
static int vfc_tables(struct vfc *g)
{
	struct impact_vfc_out *o = g->o;
	u32 H2 = g->H2, nclk = g->V * H2, k, i, ntypes = 0, nf = 0, prev = U32_MAX;
	s64 frame = P((s64)g->V * g->H);
	u32 state = INIT_STATE, *pc, *pst;
	bool *pbc;
	struct vfc_line *types;
	u16 *cur;
	u32 ncur, j, ei = 0, last = 0;
	bool lastbc = false;
	int ret = 0;

	for (i = 0; i < g->nev; i++) {
		s64 t = g->ev[i].t - div64_s64(g->ev[i].t, frame) * frame;

		if (t < 0)
			t += frame;
		g->ev[i].t = t;
		g->ev[i].clk = (u32)div64_s64(t + TS, 2 * TS) % nclk;
	}
	sort(g->ev, g->nev, sizeof(*g->ev), vfc_ev_cmp, NULL);

	/* per line at most one point per clock plus the start point */
	pc = kvmalloc_array(H2 + 1, sizeof(u32), GFP_KERNEL);
	pst = kvmalloc_array(H2 + 1, sizeof(u32), GFP_KERNEL);
	pbc = kvmalloc_array(H2 + 1, sizeof(bool), GFP_KERNEL);
	cur = kvmalloc_array(2 * (H2 + 1), sizeof(u16), GFP_KERNEL);
	types = kvmalloc_array(g->V, sizeof(*types), GFP_KERNEL);
	if (!pc || !pst || !pbc || !cur || !types) {
		ret = -ENOMEM;
		goto out;
	}

	o->nline = 0;
	for (k = 0; k < g->V; k++) {
		u32 c0 = k * H2, start = state, np = 0;

		while (ei < g->nev && g->ev[ei].clk < c0 + H2) {
			u32 c = g->ev[ei].clk;
			bool bc = false;

			for (; ei < g->nev && g->ev[ei].clk == c; ei++) {
				state = (state & ~BIT(g->ev[ei].sig)) | (u32)g->ev[ei].lv << g->ev[ei].sig;
				bc |= g->ev[ei].sig < 14;
			}
			pc[np] = c - c0;
			pst[np] = state;
			pbc[np] = bc;
			np++;
		}
		if (!np || pc[0]) {
			memmove(pc + 1, pc, np * sizeof(*pc));
			memmove(pst + 1, pst, np * sizeof(*pst));
			memmove(pbc + 1, pbc, np * sizeof(*pbc));
			pc[0] = 0;
			pst[0] = start;
			np++;
		}
		pbc[0] = true;

		ncur = 0;
		for (i = 0; i < np; i++) {
			u32 end = i + 1 < np ? pc[i + 1] : H2, n = end - pc[i];
			u16 a = (pst[i] >> 14) & 0x7f;
			u16 bcw = ((pst[i] >> 7) & 0x7f) << 8 | 0x80 | (pst[i] & 0x7f);
			bool firstrun = true;

			while (n > 0) {
				u32 dlen = min_t(u32, n, MAXRUN);
				bool withbc = pbc[i] && firstrun;

				last = ncur;
				lastbc = withbc;
				cur[ncur++] = dlen << 8 | (withbc ? 0 : 0x80) | a;
				if (withbc)
					cur[ncur++] = 0x80 | (bcw & 0x7fff);
				firstrun = false;
				n -= dlen;
			}
		}
		/* end-of-line flag on the last entry's words */
		cur[last] |= 0x8000;
		if (lastbc)
			cur[last + 1] |= 0x8000;

		for (j = 0; j < ntypes; j++)
			if (types[j].n == ncur && !memcmp(types[j].w, cur, ncur * 2))
				break;
		if (j == ntypes) {
			if (o->nline + ncur + 1 > IMPACT_VFC_LINESEQ_MAX) {
				ret = -E2BIG;
				goto out;
			}
			types[j].w = &o->lineseq[o->nline];
			types[j].n = ncur;
			memcpy(types[j].w, cur, ncur * 2);
			o->lineseq[o->nline + ncur] = o->nline;
			o->nline += ncur + 1;
			ntypes++;
		}
		if (j == prev) {
			o->frametab[nf - 1]++;
		} else {
			if (nf + 4 > IMPACT_VFC_FRAMETAB_MAX) {
				ret = -E2BIG;
				goto out;
			}
			o->frametab[nf++] = types[j].w - o->lineseq;
			o->frametab[nf++] = 1;
			prev = j;
		}
	}
	o->frametab[nf++] = 0;
	o->frametab[nf++] = 0;
	o->nframe = nf;
out:
	kvfree(types);
	kvfree(cur);
	kvfree(pbc);
	kvfree(pst);
	kvfree(pc);
	return ret;
}

int impact_vfc_compile(const struct impact_vfc_mode *m, struct impact_vfc_out *o, bool tables)
{
	struct vfc g = { .m = m, .o = o };
	u32 lps, q;
	int ret;

	g.H = m->hactive + m->hfp + m->hsync + m->hbp;
	g.V = m->vactive + m->vfp + m->vsync + m->vbp;
	g.H2 = g.H / 2;
	g.f = m->pixclk;
	if ((g.H & 1) || ((g.H - m->hactive) % 8) || (m->hactive % 8) ||
	    m->hactive < 128 || m->vactive < 64 || !m->vsync || m->rss < 1 || m->rss > 2)
		return -EINVAL;

	ret = vfc_pll(&g);
	if (ret)
		return ret;
	ret = vfc_dib(&g, m->db32) ?: vfc_drb(&g, m->db32, m->zbuf);
	if (ret)
		return ret;

	o->htotal = g.H;
	o->vtotal = g.V;
	if (!tables)
		return 0;

	g.maxev = g.V * (20 + 2 * MAX_TRQ) + 64;
	g.ev = kvmalloc_array(g.maxev, sizeof(*g.ev), GFP_KERNEL);
	if (!g.ev)
		return -ENOMEM;
	vfc_rules(&g);
	ret = g.overflow ? -E2BIG : vfc_tables(&g);
	kvfree(g.ev);
	if (ret)
		return ret;

	o->flag = m->zbuf << 16 | m->db32 << 17;
	o->dib_topscan = m->vactive - 1;
	o->dib_skip = 0x7ff | 0x7ff << 11;
	lps = div_u64(m->pixclk, g.H);
	if (lps > 62060) {
		o->ref_ctl = 1 | 0x3ff << 11 | (lps / 62060) << 21 | 1 << 24;
	} else {
		q = 62060 / lps;
		o->ref_ctl = 1 | 0x3ff << 11 | 1 << 21 | (q * lps == 62060 ? q : q + 1) << 24;
	}
	return 0;
}
