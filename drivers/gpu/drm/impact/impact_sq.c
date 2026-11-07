// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT (Octane): replay of IRIX's traced board and GE bring-up,
 * mgrasInitBoard's MgrasReset .. MgrasInitDMA and GFX_INITIALIZE to the end
 * of MgrasStart's idle MgrasCtxsw, from the table that
 * tools/impact-gen-irixseq.py generates out of the IRIX reference: every
 * access in IRIX's order and width, writes IRIX derives from reads computed
 * from the reads made here, polls bounded on IRIX's register and mask.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/errno.h>
#include <linux/types.h>

#define IMPACT_IRIXSEQ_TABLE
#include "impact_sq.h"

/* the table of a run */
#define SQ_T(r)		((r)->tab->e)
#define SQ_N(r)		((r)->tab->n)
/* MgrasDownloadGE11Ucode polls busy bit 0 after every image store [S] */
#define SQ_GE_BUSY	0x20200

/* the table of the references for a board with num_ge GEs, or NULL */
const struct impact_sq_table *impact_sq_table(u32 num_ge)
{
	u32 i;

	for (i = 0; i < IMPACT_IRIXSEQ_NTABLES; i++)
		if (impact_irixseq_tables[i].num_ge == num_ge)
			return &impact_irixseq_tables[i];
	return NULL;
}

u32 impact_sq_len(const struct impact_sq_table *t)
{
	return t->n;
}

/* index of the MARK entry named mark, or -1 */
int impact_sq_find(const struct impact_sq_table *t, const char *mark)
{
	u32 i, k;

	for (i = 0; i < t->n; i++) {
		const char *w = t->e[i].what;

		if (t->e[i].op != SQ_MARK || !w)
			continue;
		for (k = 0; mark[k] && w[k] == mark[k]; k++)
			;
		if (!mark[k] && !w[k])
			return i;
	}
	return -1;
}

static u32 sq_end(const struct impact_sq_run *r)
{
	return r->end ? r->end : SQ_N(r);
}

/* the value the last plain read of off in the replayed range returned */
int impact_sq_read_of(const struct impact_sq_run *r, u32 off, u64 *v)
{
	u32 i;

	for (i = sq_end(r); i-- > r->first;)
		if (SQ_T(r)[i].op == SQ_R && SQ_T(r)[i].off == off) {
			*v = r->val[i];
			return 0;
		}
	return -ENOENT;
}

static u32 sq_be32(const u8 *b)
{
	return (u32)b[0] << 24 | (u32)b[1] << 16 | (u32)b[2] << 8 | b[3];
}

static u32 sq_ge_word(const struct impact_sq_run *r, u32 inst, u32 w)
{
	return sq_be32(r->ge + 12 * inst + 4 * w);
}

/* readback pairs of verify pass p: 2p unchecked, then 3 per instruction pair, the last of pass 1 short */
static u32 sq_rb_pairs(const struct impact_sq_run *r, u32 pass)
{
	return 2 * pass + 3 * (r->ge_words / 3 / 2) - pass;
}

int impact_sq_check(const struct impact_sq_run *r)
{
	u32 i;

	/* source indices are s16 */
	if (!r->tab || r->first >= sq_end(r) || sq_end(r) > SQ_N(r) || SQ_N(r) > 0x7fff)
		return -EINVAL;
	for (i = r->first; i < sq_end(r); i++) {
		const struct impact_sq *e = &SQ_T(r)[i];

		if (e->src >= (s16)i || (e->src >= 0 && e->src < (s16)r->first))
			return -EINVAL;
		/* derived values come from a plain board or HEART read of the range */
		if (e->src >= 0 && SQ_T(r)[e->src].op != SQ_R && SQ_T(r)[e->src].op != SQ_HR &&
		    SQ_T(r)[e->src].op != SQ_HRMW)
			return -EINVAL;
		if (e->sub == SQS_CREDIT && e->src < 0)
			return -EINVAL;
		if ((e->op == SQ_R || e->op == SQ_POLL_ZERO || e->op == SQ_POLL_CREDIT || e->op == SQ_POLL_BELOW) &&
		    e->size > 4)
			return -EINVAL;
		if ((e->op == SQ_HQ_IMAGE_W || e->op == SQ_HQ_IMAGE_R) && e->val != r->hq_words)
			return -EINVAL;
		if (e->op == SQ_GE_IMAGE && e->val != (e->flags & SQF_PROBE ? r->probe_words : r->ge_words))
			return -EINVAL;
		if (e->op == SQ_GE_READBACK && e->val != sq_rb_pairs(r, e->arg))
			return -EINVAL;
	}
	return r->ge_words % 3 ? -EINVAL : 0;
}

static bool sq_skip(const struct impact_sq_run *r, const struct impact_sq *e)
{
	if ((e->flags & SQF_VERIFY) && r->verify == 3)
		return true;
	/* MgrasDownloadGE11Ucode does not start a GE whose readback differs */
	return (e->flags & SQF_START) &&
	       (!r->start || (r->verify == 1 && r->ge_bad[e->flags & SQF_GE1 ? 1 : 0]));
}

static bool sq_polled(const struct impact_sq *e, u64 v)
{
	if (e->op == SQ_POLL_CREDIT)
		return ((((u32)v & 0x1f) + 1) >> 1) < e->val;
	if (e->op == SQ_POLL_BELOW)
		return (v & e->andm) < e->val;
	return !(v & e->val);
}

static int sq_poll(struct impact_sq_run *r, const struct impact_sq *e, u64 *v)
{
	u64 t0 = 0;
	bool timed = false;

	for (;;) {
		*v = r->ops->rd(r->ctx, e->off, e->size);
		if (sq_polled(e, *v))
			return 0;
		if (!timed) {
			t0 = r->ops->now_us(r->ctx);
			timed = true;
		} else if (r->ops->now_us(r->ctx) - t0 > r->poll_us) {
			return -ETIMEDOUT;
		}
	}
}

static int sq_ge_image(struct impact_sq_run *r, const struct impact_sq *e, u64 *v)
{
	static const struct impact_sq busy = { .op = SQ_POLL_ZERO, .size = 4, .off = SQ_GE_BUSY, .val = 1 };
	const u8 *img = e->flags & SQF_PROBE ? r->probe : r->ge;
	u32 i;
	int ret = 0;

	r->ops->quiet(r->ctx, true);
	for (i = 0; i < e->val && !ret; i++) {
		r->ops->wr(r->ctx, e->off, 4, sq_be32(img + 4 * i));
		ret = sq_poll(r, &busy, v);
	}
	r->ops->quiet(r->ctx, false);
	r->ops->summary(r->ctx, "GEIMG", 4, e->off, i);
	return ret;
}

static u32 sq_pair(struct impact_sq_run *r, u32 off)
{
	r->ops->rd(r->ctx, off, 4);
	return r->ops->rd(r->ctx, off - 4, 4);
}

/*
 * Verify pass p readback (3D §3.3 [S]): 2p pairs unchecked, then per k <
 * N/2 word 0 and word 2 & 0xff of instruction 2k + p, word 1 of instruction
 * 2k + p + 1 (not for the last k of pass 1); the second read of a pair counts.
 */
static void sq_ge_readback(struct impact_sq_run *r, const struct impact_sq *e)
{
	u32 n = r->ge_words / 3, p = e->arg, g = e->flags & SQF_GE1 ? 1 : 0, k, i, v;
	bool cmp = r->verify == 1 || r->verify == 2;

	if (r->verify == 4)
		return;
	r->ops->quiet(r->ctx, true);
	for (k = 0; k < 2 * p; k++)
		sq_pair(r, e->off);
	for (k = 0; k < n / 2; k++) {
		i = 2 * k + p;
		v = sq_pair(r, e->off);
		r->ge_bad[g] += cmp && v != sq_ge_word(r, i, 0);
		v = sq_pair(r, e->off);
		r->ge_bad[g] += cmp && (v & 0xff) != (sq_ge_word(r, i, 2) & 0xff);
		if (p && k == n / 2 - 1)
			continue;
		v = sq_pair(r, e->off);
		r->ge_bad[g] += cmp && v != sq_ge_word(r, i + 1, 1);
	}
	r->ops->quiet(r->ctx, false);
	r->ops->summary(r->ctx, "GERB", 4, e->off, e->val);
}

static void sq_hq_image(struct impact_sq_run *r, const struct impact_sq *e)
{
	u32 i, v;

	r->ops->quiet(r->ctx, true);
	for (i = 0; i < e->val; i++) {
		if (e->op == SQ_HQ_IMAGE_W) {
			r->ops->wr(r->ctx, e->off + 4 * i, 4, sq_be32(r->hq + 4 * i));
			continue;
		}
		v = r->ops->rd(r->ctx, e->off + 4 * i, 4);
		r->hq_bad += ((v ^ sq_be32(r->hq + 4 * i)) & 0xffffff) != 0;
	}
	r->ops->quiet(r->ctx, false);
	r->ops->summary(r->ctx, e->op == SQ_HQ_IMAGE_W ? "HQW" : "HQR", 4, e->off, e->val);
}

static u64 sq_value(const struct impact_sq_run *r, const struct impact_sq *e)
{
	u64 s;

	/* gfx_flow_credit_count_set: 0x80 - CFIFO level, unclamped as IRIX's [S] */
	if (e->sub == SQS_CREDIT)
		return (u32)((0x80 - ((u32)r->val[e->src] & 0xff)) << 3) >> 3;
	s = e->sub == SQS_TOKEN ? r->sub[SQS_TOKEN] : e->val;
	if (e->src >= 0)
		return (r->val[e->src] & e->andm) | s;
	switch (e->sub) {
	case SQS_NONE:
		return e->val;
	case SQS_GE_N:
		return e->val | r->sub[SQS_GE_N];
	default:
		return r->sub[e->sub];
	}
}

int impact_sq_replay(struct impact_sq_run *r)
{
	const struct impact_sq_ops *o = r->ops;
	bool ge_seen = false;
	u64 v = 0;
	u32 i;
	int ret = 0;

	for (i = r->first; i < sq_end(r) && !ret; i++) {
		const struct impact_sq *e = &SQ_T(r)[i];

		r->at = i;
		if (sq_skip(r, e))
			continue;
		switch (e->op) {
		case SQ_MARK:
			/* GFX_START only with every GE started */
			if (ge_seen && !r->start)
				return 0;
			if (ge_seen && r->verify == 1 && (r->ge_bad[0] || r->ge_bad[1]))
				ret = -EIO;
			else
				o->mark(r->ctx, e->what);
			break;
		case SQ_W:
			o->wr(r->ctx, e->off, e->size, sq_value(r, e));
			break;
		case SQ_R:
			r->val[i] = o->rd(r->ctx, e->off, e->size);
			break;
		case SQ_POLL_ZERO:
		case SQ_POLL_CREDIT:
		case SQ_POLL_BELOW:
			ret = sq_poll(r, e, &v);
			break;
		case SQ_HW:
			o->hwr(r->ctx, e->off, sq_value(r, e));
			break;
		case SQ_HR:
			r->val[i] = o->hrd(r->ctx, e->off);
			break;
		case SQ_HRMW:
			r->val[i] = o->hrd(r->ctx, e->off);
			o->hwr(r->ctx, e->off, (r->val[i] & e->andm) | e->val);
			break;
		case SQ_DELAY:
			o->summary(r->ctx, "us_delay", 0, 0, e->val);
			o->delay(r->ctx, e->val);
			break;
		case SQ_XBOW_RESET:
			o->summary(r->ctx, "xwidget_reset", 0, 0, 0);
			ret = o->xbow_reset(r->ctx);
			break;
		case SQ_XBOW_RESET_FB:
			ret = o->xbow_reset_fb(r->ctx);
			break;
		case SQ_HQ_IMAGE_W:
			sq_hq_image(r, e);
			break;
		case SQ_HQ_IMAGE_R:
			sq_hq_image(r, e);
			if (r->hq_bad)
				ret = -EIO;
			v = r->hq_bad;
			break;
		case SQ_GE_IMAGE:
			ge_seen |= !(e->flags & SQF_PROBE);
			ret = sq_ge_image(r, e, &v);
			break;
		case SQ_GE_READBACK:
			sq_ge_readback(r, e);
			break;
		case SQ_WAIT_HQ:
			o->summary(r->ctx, "psema", 0, 0, e->arg);
			o->wait_hq(r->ctx, e->val, e->what);
			break;
		case SQ_SKIP:
			break;
		case SQ_EVENT:
			o->summary(r->ctx, e->arg ? "itimeout" : "psema", 0, 0, e->val);
			break;
		default:
			ret = -EINVAL;
		}
	}
	if (ret)
		o->fail(r->ctx, r->at, SQ_T(r)[r->at].what, ret, v);
	return ret;
}
