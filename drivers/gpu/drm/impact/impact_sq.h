/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Replayer of the generated IRIX access table (impact_irixseq.h); plain C so
 * tools/impact-irixseq-dryrun builds the same code on the host.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#ifndef _IMPACT_SQ_H_
#define _IMPACT_SQ_H_

#include "impact_irixseq.h"

struct impact_sq_ops {
	u64 (*rd)(void *ctx, u32 off, u8 size);
	void (*wr)(void *ctx, u32 off, u8 size, u64 v);
	u64 (*hrd)(void *ctx, u32 off);
	void (*hwr)(void *ctx, u32 off, u64 v);
	void (*delay)(void *ctx, u32 us);
	u64 (*now_us)(void *ctx);
	int (*xbow_reset)(void *ctx);
	int (*xbow_reset_fb)(void *ctx);
	void (*wait_hq)(void *ctx, u32 bit, const char *what);
	void (*mark)(void *ctx, const char *s);
	void (*quiet)(void *ctx, bool on);
	void (*summary)(void *ctx, const char *kind, u8 size, u32 off, u64 n);
	void (*fail)(void *ctx, u32 idx, const char *what, int err, u64 v);
};

struct impact_sq_run {
	const struct impact_sq_table *tab;	/* impact_sq_table() of the board */
	const struct impact_sq_ops *ops;
	void *ctx;
	u64 sub[SQS_NR];
	const u8 *hq, *ge, *probe;	/* big-endian microcode images, probe: ge11_probe.bin */
	u32 hq_words, ge_words, probe_words;
	u32 first, end;			/* entries replayed: [first, end), end 0: to the last */
	unsigned int verify;		/* ge_verify: 0 read only, 1 IRIX, 2 log, 3 noverify, 4 no readback */
	bool start;			/* start the GEs and run GFX_START */
	u32 poll_us;			/* bound of every poll */
	u64 *val;			/* impact_sq_len() read values */
	u32 hq_bad, ge_bad[2];
	u32 at;				/* entry of the error */
};

const struct impact_sq_table *impact_sq_table(u32 num_ge);
u32 impact_sq_len(const struct impact_sq_table *t);
int impact_sq_find(const struct impact_sq_table *t, const char *mark);
int impact_sq_read_of(const struct impact_sq_run *r, u32 off, u64 *v);
int impact_sq_check(const struct impact_sq_run *r);
int impact_sq_replay(struct impact_sq_run *r);

#endif /* _IMPACT_SQ_H_ */
