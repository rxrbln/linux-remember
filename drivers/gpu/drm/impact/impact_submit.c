// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT command submission: streaming validation, per-submission DMA
 * tables, kernel DMA waits, display IDs and swaps.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_auth.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_print.h>
#include <drm/drm_vblank.h>

#include "impact_drv.h"

#define IMPACT_MAX_BOS		64
#define IMPACT_MAX_RECTS	1024
#define IMPACT_DATA_SELECTORS	3
#define IMPACT_CHUNK		4096	/* words copied and validated per step */
#define IMPACT_MAX_LIST		1024	/* GE register list entries held until checked */
#define IMPACT_HOLD		(3 * IMPACT_MAX_LIST + 16)
#define IMPACT_NSYNC		1024
#define IMPACT_NPOOL		192	/* cmd_dma segments per chunk: 4096 / 32 + carry */

/* diagnostic: one netconsole line per X server submission (lock-up hunting at GL window set-up) */
static bool submit_log;
module_param(submit_log, bool, 0644);
MODULE_PARM_DESC(submit_log, "Diagnostic: log each X server submission (words, objects, DMA direction, wait kinds) (default off)");

/*
 * mgrasReadPixels' polls before each readback set-up [T-dis, irixemu].  Off
 * since its one lock on 2026-11-08, which ran before the 0x40070 credit
 * return fix of that day (PIO reads stalled the XIO fabric under load);
 * without the polls a readback set up while the RSS still drains the last
 * one returns wrong pixels and the next read stalls (0x20200 = 0xa08):
 * H17 on the MXI after a few hundred copies, at once on the 1-RSS SI
 */
static bool read_prologue = true;
module_param(read_prologue, bool, 0644);
MODULE_PARM_DESC(read_prologue, "mgrasReadPixels' DMA, RSS and RE idle polls before the X server's readback CONFIG (default on)");

enum impact_sync_kind {
	SYNC_FLAG_CLEAR,	/* host->board start follows: clear the bit-16 flag */
	SYNC_WAIT_WRITE,	/* after a host->board start: flag, then DMA done */
	SYNC_WAIT_WRITE_GE,	/* after a host->GE start: the flag only (__glMgrWaitForDMAWrite) */
	SYNC_WAIT_READ,		/* after a board->host trigger: FIFO empty, DMA done */
	SYNC_WAIT_STATUS0,	/* after 0xf200: status bit 0 (3D §5.4) */
	SYNC_WAIT_READ_IDLE,	/* after 0x000e0100: read DMA idle */
	SYNC_BEFORE_READ,	/* board->host trigger follows: outstanding host->board DMA done */
	SYNC_DMA_SELECT,	/* the word at pos is the 0x00080b04 selector header: alone at +0 */
	SYNC_GE_WINDOW,		/* after the client's MakeCurrent token 0x0600: its window state */
	SYNC_GE_FENCE_CLEAR,	/* before a client's GE fence token 0xa20c: flag bit 17 cleared */
	SYNC_GE_FENCE_WAIT,	/* after its {3, 0, 0}: bit 17 set by the GE, 0x28004 read */
	SYNC_READ_PROLOGUE,	/* before the X server's readback CONFIG: DMA, RSS and RE idle */
	SYNC_READ_ACK,		/* a client's board->host start: 0x20018 = 0x10000 after its header */
	SYNC_GE_FINISH,		/* after a client's 0xa20c {enables A}: RSS idle, __glMgrim_Finish */
	SYNC_LIST_EXEC,		/* a client's 0x00080c08 {handle, 0} at pos: its command list instead */
};

enum impact_parse_state {
	ST_HDR,
	ST_DATA,		/* payload without checks */
	ST_CHECK,		/* payload the validator needs */
	ST_RAW,			/* raw block */
};

struct impact_sync {
	u32 pos;		/* before stream word pos */
	u32 kind;
};

/* stream words [start, end): whole GE token packets for one command pool segment */
struct impact_prange {
	u32 start, end;
};

struct impact_sel {
	struct drm_gem_object *obj;
	u32 flags;
};

/* page list, pitch, offset, start, rows, bytes per row */
#define IMPACT_DMA_SET_ALL	(BIT(0) | BIT(4) | BIT(5) | BIT(6) | BIT(7) | BIT(8))

struct impact_parse {
	bool master, ge;
	struct impact_sel sel[IMPACT_DATA_SELECTORS + 1];
	u32 pitch, off, start, rows, bpr, pix_bpr, pix_rows;
	u32 dma_set;		/* unit 0x08 registers set in this submission (BIT(op)) */
	u32 *answers, nr_answers, nanswers;	/* the client's GE query answers */
	struct impact_ctx *ctx;	/* the GE context of the submission, NULL: none */
	struct impact_file *file;	/* its command lists, NULL: no exec packets */
	u32 *x_rss;		/* the X shadow when the master draws in an X-role context, else NULL */
	u32 rss_reg;		/* register + 1 of the RSS write whose payload follows, 0: none */
	bool dma_armed;		/* a checked transfer selector word: one DMA start allowed */
	int pending;		/* SYNC_WAIT_* to place, -1 none */
	enum impact_parse_state state;
	u32 left, hdr, hdr_pos, npl, pl[4];
	u32 fast_bytes;		/* GE bytes of a pending 0x9d10 fast send, 0: none */
	u32 list_op, list_n, list_words, list_pos;
	bool in_list;
	u32 hold;		/* first word not yet released to the FIFO */
	u32 ndw;
	u32 finish_sel;		/* the .u's enables A selector, the query of __glMgrim_Finish */
	u32 finish_pos;		/* position of a client query's selector word, 0: none */
	struct impact_sync *sync;
	u32 nsync;
	struct impact_prange *pool;	/* cmd_dma segments, NULL: PIO only */
	u32 npool, pool_cur;
	u32 sync_kinds;		/* BIT(kind) of every wait placed, for submit_log */
	u32 ack_pos;		/* a client's board->host selector: SYNC_READ_ACK here unless a GE read follows */
	u32 ge_read;		/* 1: the GE read command may come at ack_pos, 2: it did */
};

static void impact_parse_sync(struct impact_parse *ps, u32 pos, u32 kind)
{
	ps->sync[ps->nsync].pos = pos;
	ps->sync[ps->nsync].kind = kind;
	ps->nsync++;
	ps->sync_kinds |= BIT(kind);
}

/* GE memory readback to the host after a board->host selector: 0x8a0c {var, 0, words} ERAM, 0xf308 {addr, words} CRAM */
#define IMP_GE_ERAM_READ	0x00008a0cu
#define IMP_GE_CRAM_READ	0x0000f308u

/* Words that belong to a DMA start and come before the kernel's wait */
static bool impact_dma_trailer(struct impact_parse *ps, u32 hdr)
{
	if (hdr == IMP_HQ_DMA_START)
		return true;
	if (ps->pending != SYNC_WAIT_READ)
		return false;
	/* the GE read, 0x00000100, 0x000e0100 and the client's 0x000c0004 0xe00 before the wait [T: hist-32, mm] */
	if (ps->ge_read == 2 && (hdr == IMP_GE_ERAM_READ || hdr == IMP_GE_CRAM_READ || hdr == 0x00000100u))
		return true;
	/* a client's 0x000a0704 0, 0x000c0004 0xe00 come before GetPixelsDMA's RSS idle poll [T] */
	return hdr == IMP_HDR_RSS(RSS_XFRCONTROL) || hdr == 0x000a0504u ||
	       hdr == IMP_HQ_DMA_READY || (!ps->master && (hdr == 0x000a0704u || hdr == 0x000c0004u));
}

static int impact_check_dma(struct impact_parse *ps, u32 pos, u32 v)
{
	u32 base = v & ~0x06u, s = (v >> 1) & 3;
	bool rd = base == 0xb9;
	struct impact_sel *sel;
	u64 end;

	/* (s << 1) | 0xb1 host->RSS, | 0xa1 host->GE, | 0xb9 board->host [T values] */
	if (v > 0xff || (base != 0xa1 && base != 0xb1 && base != 0xb9) || !s)
		return -EINVAL;
	sel = &ps->sel[s];
	if (!sel->obj || !(sel->flags & (rd ? IMPACT_SUBMIT_BO_WRITE : IMPACT_SUBMIT_BO_READ)))
		return -EINVAL;
	/* every page register of the transfer in this submission: the HQ keeps them across submissions */
	if ((ps->dma_set & IMPACT_DMA_SET_ALL) != IMPACT_DMA_SET_ALL)
		return -EINVAL;
	if (!ps->rows || !ps->bpr || (ps->bpr > ps->pitch && ps->rows > 1))
		return -EINVAL;
	/*
	 * host->RSS: an unaligned start or pitch left the DMA busy for good
	 * (0x20200 = 0x800, X copies from a pixmap at odd x); IRIX bounces
	 * such uploads [S pitch, I start]: refused, the client bounces them
	 */
	if (base == 0xb1 && ((ps->start | ps->off) & 7 || (ps->rows > 1 && ps->pitch & 7))) {
		pr_warn_ratelimited("impact-drm: host->RSS DMA start 0x%x+%u pitch %u: not 8-byte aligned, refused\n",
				    ps->start, ps->off, ps->pitch);
		return -EINVAL;
	}
	/*
	 * a fast send's GE count is the DMA's rows padded to doublewords, as the
	 * HQ delivers them [T: stencil 123x123 {7, 0x160}]; any other count
	 * leaves bytes in the GE input and hung the board (HQ4 error 0xaa6)
	 */
	if (base == 0xa1 && ps->fast_bytes) {
		u64 want = (u64)ps->rows * ALIGN(ps->bpr, 8);

		if (want != ps->fast_bytes) {
			pr_warn_ratelimited("impact-drm: fast send of %u GE bytes, DMA %u rows of %u: refused\n",
					    ps->fast_bytes, ps->rows, ps->bpr);
			return -EINVAL;
		}
		ps->fast_bytes = 0;
	}
	/* 0x00080504: byte offset 0..7 inside the first doubleword (X GetImage chunks [T]) */
	end = ps->start + ps->off + (u64)(ps->rows - 1) * ps->pitch + ps->bpr;
	if (end > sel->obj->size)
		return -EINVAL;
	/*
	 * the pixels the board writes stay inside the mapped rows: rows x bpr
	 * covers pix_rows x pix_bpr (a contiguous read is coalesced into fewer,
	 * longer DMA rows, so the DMA pitch is not the pixel row pitch)
	 */
	if (rd && ps->pix_rows && ps->pix_bpr &&
	    (u64)ps->pix_rows * ps->pix_bpr > (u64)ps->rows * ps->bpr)
		return -EINVAL;
	ps->dma_set = 0;
	ps->dma_armed = true;

	impact_parse_sync(ps, pos, rd ? SYNC_BEFORE_READ : SYNC_FLAG_CLEAR);
	/* IRIX X: sw 0x00080b04, then sd {selector, 0x000e0400 / next} (mgrasReadPixels +0x644 [S]) */
	impact_parse_sync(ps, pos, SYNC_DMA_SELECT);
	/*
	 * __glMgr_ReadDMAHQSetup +0x1e0: W 0x20018 = 0x10000 between the header and the selector [T]; IRIX X does not.
	 * Decided at the next word: __glMgr_ReadEramDMAHQSetup (GetHistogram 0x8a0c, GetMinmax 0xf308 right after
	 * the selector) has no such write [T: imgscene hist-32, mm]
	 */
	if (rd && !ps->master) {
		ps->ack_pos = pos + 1;
		ps->ge_read = 1;
	}
	/* host->GE: the GE may need the words after the start before the RSS goes idle */
	ps->pending = rd ? SYNC_WAIT_READ : base == 0xa1 ? SYNC_WAIT_WRITE_GE : SYNC_WAIT_WRITE;
	return 0;
}

/* Header checks; 1: the payload must be checked too */
static int impact_check_header(struct impact_parse *ps, u32 hdr)
{
	u32 unit = IMP_HDR_UNIT(hdr), op = IMP_HDR_OP(hdr), bytes = IMP_HDR_BYTES(hdr);

	if (IMP_HDR_PREFIX(hdr)) {
		/* typed GE vertex/attribute tokens (3D §4.1), e.g. Color4ub 0x14800204 */
		u32 u = (hdr >> 16) & 0xff;

		return ps->ge && (u == 0x00 || u == 0x80) ? 0 : -EINVAL;
	}

	switch (unit) {
	case IMP_UNIT_GE:
		/* each op with a case here is in impact_ge_special */
		if (!ps->ge)
			return -EINVAL;
		/*
		 * window 0xe4, banks 0x98, GE memory writes 0xfa/0xfb/0xfd: kernel
		 * only, no vendor client emits them (RE-PHASE2 §1, §5)
		 */
		if (!ps->master && (op == 0xe4 || op == 0x98 || op == 0xfa || op == 0xfb || op == 0xfd))
			return -EINVAL;
		if (op == 0x06 && !ps->master && ps->ctx)
			impact_parse_sync(ps, ps->hdr_pos + 1, SYNC_GE_WINDOW);
		/* libGLcore's GE fence at each glTexImage2D start: the CPU waits for the GE there [T] */
		if (op == 0xa2 && bytes == 12 && !ps->master && ps->ctx) {
			impact_parse_sync(ps, ps->hdr_pos, SYNC_GE_FENCE_CLEAR);
			impact_parse_sync(ps, ps->hdr_pos + 4, SYNC_GE_FENCE_WAIT);
			ps->finish_pos = ps->hdr_pos + 1;
		}
		/* HQ / GE control of MgrasStart and the switch (0xff04, 0xf400): never a client's;
		 * 0x8c04 {numRSS >> 1} opens libGLcore's MakeCurrent list (Mesa's too) */
		if (!ps->master && (op == 0xff || op == 0xf4))
			return -EINVAL;
		/* register lists 0x7c08 / 0x7f08 {n, words} (3D §4.6) */
		if (!ps->master && (op == 0x7c || op == 0x7f))
			return bytes == 8 ? 1 : -EINVAL;
		/* __glMgrFastSendPixels 0x9d10 {0, bytes / 2048, bytes % 2048 / 4, entry} [T] */
		if (op == 0x9d)
			return bytes == 16 ? 1 : -EINVAL;
		/* GE readback: only as the first word after a client's board->host selector [T] */
		if (op == 0x8a || op == 0xf3) {
			if (ps->master || ps->ge_read != 2 || (hdr != IMP_GE_ERAM_READ && hdr != IMP_GE_CRAM_READ))
				return -EINVAL;
			return 1;
		}
		/*
		 * libGLcore's 14+ pair chain 0x8000 + bytes (0x8110 [T: imgscene combo-noconv]) hung the MXI
		 * (HQ4 0xaa6): how the HQ counts it is unknown, so its words cannot be checked
		 */
		if (op == 0x81)
			return -EINVAL;
		return 0;
	case IMP_UNIT_DMA:
		/* 0x0c display-list execute: selector 4 is the kernel's; a client's {handle, 0} names a command list */
		if (op == 0x0c && bytes == 8 && ps->file && ps->ctx && !ps->master)
			return 1;
		if (bytes != 4 || (op != 0x00 && (op < 0x04 || op > 0x08) && op != 0x0b))
			return -EINVAL;
		return 1;
	case IMP_UNIT_PIX:
		return bytes == 4 && op >= 0x02 && op <= 0x07 ? 1 : -EINVAL;
	case IMP_UNIT_HQFMT:
		return op == 0x00 && bytes == 4 ? 0 : -EINVAL;
	case IMP_UNIT_DMACTL:
		if (bytes || (op != 0x01 && op != 0x04))
			return -EINVAL;
		/* a DMA start only right after a checked transfer: no restart of an earlier one */
		if (op == 0x04) {
			if (!ps->dma_armed)
				return -EINVAL;
			ps->dma_armed = false;
		}
		return 0;
	case IMP_UNIT_RSS:
	case IMP_UNIT_RSS_EXEC:
		if (bytes != 4)
			return -EINVAL;
		/* CONFIG: a readback's value needs the prologue polls before it */
		if (ps->master && unit == IMP_UNIT_RSS && op == RSS_CONFIG)
			return 1;
		if (ps->master)
			return 0;
		/* render clients: window state is kernel state of the display ID */
		return unit == IMP_UNIT_RSS && op == RSS_XFRCONTROL ? 0 : -EINVAL;
	}
	return -EINVAL;
}

static int impact_check_payload(struct impact_parse *ps)
{
	u32 unit = IMP_HDR_UNIT(ps->hdr), op = IMP_HDR_OP(ps->hdr), v = ps->pl[0];

	if (unit == IMP_UNIT_GE && op == 0x9d) {
		ps->fast_bytes = ps->pl[1] * 2048 + ps->pl[2] * 4;
		return ps->fast_bytes ? 0 : -EINVAL;
	}
	/* the words the GE sends must fit the transfer the selector armed */
	if (unit == IMP_UNIT_GE && (op == 0x8a || op == 0xf3)) {
		u32 n = op == 0x8a ? ps->pl[2] : ps->pl[1];

		return n && (u64)n * 4 <= (u64)ps->rows * ps->bpr ? 0 : -EINVAL;
	}
	if (unit == IMP_UNIT_GE) {
		/* 0x7c08: 3n words rounded up to even, 0x7f08: 2n (T n = 1, 2, 3, 5, 33 / 1..4) */
		u32 want = op == 0x7c ? (3 * v + 1) & ~1u : 2 * v;

		if (!v || v > IMPACT_MAX_LIST || ps->pl[1] != want)
			return -EINVAL;
		ps->list_op = op;
		ps->list_n = v;
		ps->list_words = want;
		return 0;
	}
	if (unit == IMP_UNIT_RSS && op == RSS_CONFIG) {
		if (ps->x_rss)
			ps->x_rss[RSS_CONFIG] = v;
		/*
		 * mgrasReadPixels polls 0x20200 & 0x1f, status bit 1 and RE status
		 * bit 8 right before the readback's CONFIG 0xca4 | parity [T-dis,
		 * irixemu xcopy order]; a wait between its set-up and trigger
		 * stalled the read DMA (0xa08)
		 */
		if (read_prologue && (v & ~3u) == 0xca4)
			impact_parse_sync(ps, ps->hdr_pos, SYNC_READ_PROLOGUE);
		return 0;
	}
	if (unit == IMP_UNIT_PIX) {
		if (op == 0x02)
			ps->pix_bpr = v;
		else if (op == 0x03)
			ps->pix_rows = v >> 16;
		return 0;
	}
	if (op == 0x0c) {
		if (ps->pl[1])
			return -EINVAL;
		impact_parse_sync(ps, ps->hdr_pos, SYNC_LIST_EXEC);
		return 0;
	}
	if (op <= 0x08)
		ps->dma_set |= BIT(op);
	switch (op) {
	case 0x00:
		return v == 0x80000000 ? 0 : -EINVAL;
	case 0x04:
		ps->pitch = v;
		return 0;
	case 0x05:
		if (v > 7)
			return -EINVAL;
		ps->off = v;
		return 0;
	case 0x06:
		ps->start = v;
		return 0;
	case 0x07:
		ps->rows = v;
		return 0;
	case 0x08:
		ps->bpr = v;
		return 0;
	default:
		return impact_check_dma(ps, ps->hdr_pos, v);
	}
}

/*
 * RSS indices of the window state a render client's GE list may not name:
 * window size and origin, the clip rectangles 0..3 (0 keeps writes on the
 * screen), WINMODE, DRB pointers, the clip-ID word 0x17b
 */
static bool impact_list_index_ok(u32 idx)
{
	switch (idx & 0xfff) {
	case 0x112: case 0x113: case 0x114: case 0x115:
	case 0x147 ... 0x14f: case 0x161: case 0x16d: case 0x17b:
		return false;
	}
	return true;
}

/* One stream word at position g; advances ps->hold past released words */
static int impact_parse_word(struct impact_parse *ps, u32 g, u32 w)
{
	u32 n;
	int ret;

	switch (ps->state) {
	case ST_HDR:
		if (ps->ack_pos) {
			/* ack_pos is the selector word: the GE read is the word after it */
			if (g == ps->ack_pos + 1 && (w == IMP_GE_ERAM_READ || w == IMP_GE_CRAM_READ)) {
				ps->ge_read = 2;
			} else {
				impact_parse_sync(ps, ps->ack_pos, SYNC_READ_ACK);
				ps->ge_read = 0;
			}
			ps->ack_pos = 0;
		}
		if (ps->pending >= 0 && !impact_dma_trailer(ps, w)) {
			impact_parse_sync(ps, g, ps->pending);
			ps->pending = -1;
			ps->ge_read = 0;
		}
		if (w & IMP_RAW_BLOCK) {
			n = DIV_ROUND_UP(IMP_RAW_BYTES(w), 4);
			if (ps->list_words) {
				if (n != ps->list_words)
					return -EINVAL;
				ps->in_list = true;
				ps->list_pos = 0;
			} else if (!ps->ge) {
				return -EINVAL;
			}
			/* odd word counts carry a zero pad */
			ps->left = n + (n & 1);
			if (ps->left > ps->ndw - g - 1)
				return -EINVAL;
			ps->state = ps->left ? ST_RAW : ST_HDR;
			if (!ps->in_list)
				ps->hold = g + 1;
			return 0;
		}
		if (ps->list_words)
			return -EINVAL;	/* a register list header without its block */
		ps->hdr_pos = g;
		ret = impact_check_header(ps, w);
		if (ret < 0)
			return ret;
		ps->hdr = w;
		ps->hdr_pos = g;
		ps->left = DIV_ROUND_UP(IMP_HDR_BYTES(w), 4);
		if (ps->left > ps->ndw - g - 1)
			return -EINVAL;
		if (ret) {
			ps->npl = 0;
			ps->state = ST_CHECK;
			return 0;
		}
		ps->state = ps->left ? ST_DATA : ST_HDR;
		ps->hold = g + 1;
		/* the X server's RSS writes: its shadow region in IRIX (MgrasThrowManagerRssShadow) */
		ps->rss_reg = 0;
		if (ps->x_rss && ps->left == 1 && !IMP_HDR_PREFIX(w) &&
		    (IMP_HDR_UNIT(w) == IMP_UNIT_RSS || IMP_HDR_UNIT(w) == IMP_UNIT_RSS_EXEC) &&
		    IMP_HDR_OP(w) < IMPACT_RSS_REGS)
			ps->rss_reg = IMP_HDR_OP(w) + 1;
		if (w == 0x0000f200)
			impact_parse_sync(ps, g + 1, SYNC_WAIT_STATUS0);
		else if (w == IMP_HQ_DMA_READY)
			impact_parse_sync(ps, g + 1, SYNC_WAIT_READ_IDLE);
		return 0;
	case ST_DATA:
		/* glFinish (DoReadPixels before its RSS save and each chunk): query enables A, then 0x20000 bit 1 [T] */
		if (ps->finish_pos == g) {
			if (w == ps->finish_sel)
				impact_parse_sync(ps, g + 3, SYNC_GE_FINISH);
			ps->finish_pos = 0;
		}
		if (ps->rss_reg) {
			ps->x_rss[ps->rss_reg - 1] = w;
			ps->rss_reg = 0;
		}
		if (!--ps->left)
			ps->state = ST_HDR;
		ps->hold = g + 1;
		return 0;
	case ST_CHECK:
		ps->pl[ps->npl++] = w;
		if (--ps->left)
			return 0;
		ps->state = ST_HDR;
		ret = impact_check_payload(ps);
		if (ret)
			return ret;
		if (!ps->list_words)
			ps->hold = g + 1;
		return 0;
	case ST_RAW:
		if (ps->in_list) {
			u32 i = ps->list_pos++;

			if (i < ps->list_words &&
			    ((ps->list_op == 0x7c && i % 3 == 0 && i < 3 * ps->list_n) ||
			     (ps->list_op == 0x7f && !(i & 1))) &&
			    !impact_list_index_ok(w))
				return -EINVAL;
		} else {
			ps->hold = g + 1;
		}
		if (--ps->left)
			return 0;
		ps->state = ST_HDR;
		ps->in_list = false;
		ps->list_words = 0;
		ps->hold = g + 1;
		return 0;
	}
	return -EINVAL;
}

/*
 * GE ops impact_check_header has a case for (either role), 0xf2: the status
 * wait of 0xf200; every other GE op and typed token of a GE submission it
 * passes without payload checks.  Keep both lists in step.
 */
#define IMPACT_GE_BIT(op)	(1ull << ((op) & 63))
static const u64 impact_ge_special[8] = {
	[0] = IMPACT_GE_BIT(0x06),
	[1] = IMPACT_GE_BIT(0x7c) | IMPACT_GE_BIT(0x7f),
	[2] = IMPACT_GE_BIT(0x81) | IMPACT_GE_BIT(0x8a) | IMPACT_GE_BIT(0x98) | IMPACT_GE_BIT(0x9d) |
	      IMPACT_GE_BIT(0xa2),
	[3] = IMPACT_GE_BIT(0xe4) | IMPACT_GE_BIT(0xf2) | IMPACT_GE_BIT(0xf3) | IMPACT_GE_BIT(0xf4) | IMPACT_GE_BIT(0xfa) |
	      IMPACT_GE_BIT(0xfb) | IMPACT_GE_BIT(0xfd) | IMPACT_GE_BIT(0xff),
};

static inline bool impact_ge_plain(u32 h)
{
	u32 op = IMP_HDR_OP(h);

	if (IMP_HDR_PREFIX(h))
		return !((h >> 16) & 0x7f);
	return IMP_HDR_UNIT(h) == IMP_UNIT_GE && !(impact_ge_special[op >> 6] >> (op & 63) & 1);
}

/* k (<= left) words of a GE register list block from list_pos: impact_parse_word's checks, -(bad word + 1) */
static int impact_parse_list(struct impact_parse *ps, const u32 *w, u32 k)
{
	u32 i0 = ps->list_pos, step = ps->list_op == 0x7c ? 3 : 2, i;
	u32 lim = min(i0 + k, ps->list_op == 0x7c ? 3 * ps->list_n : ps->list_words);

	for (i = roundup(i0, step); i < lim; i += step) {
		if (unlikely(!impact_list_index_ok(w[i - i0]))) {
			ps->list_pos = i + 1;
			ps->left -= i - i0;
			return -(int)(i - i0 + 1);
		}
	}
	ps->list_pos = i0 + k;
	return 0;
}

/*
 * GE ops of the families libGLcore pools (irixemu dlpool capture [T]: Normal4,
 * Material, LightDiffuse, Begin/End, matrix ops, BlendFunc, DepthFunc,
 * LineWidth, ShadeModel): attributes 0x00/0x02/0x07/0x08, Material/Light
 * 0x11-0x14, Begin/End 0x16-0x29, matrices 0x2a-0x32.  Clears, pixel path,
 * queries, enables and memory writes stay PIO.
 */
static const u64 impact_ge_pool[8] = {
	[0] = BIT_ULL(0x00) | BIT_ULL(0x02) | BIT_ULL(0x07) | BIT_ULL(0x08) |
	      GENMASK_ULL(0x14, 0x11) | GENMASK_ULL(0x32, 0x16) | BIT_ULL(0x3f),
	[1] = BIT_ULL(0x43 - 64) | BIT_ULL(0x45 - 64) | BIT_ULL(0x47 - 64),
};

/* diagnostic: the pool families without the untyped attribute ops */
static bool cmd_dma_attr = true;
module_param(cmd_dma_attr, bool, 0644);
MODULE_PARM_DESC(cmd_dma_attr, "cmd_dma: the untyped attribute ops 0x00/0x02/0x07/0x08 (Color4f, Vertex4f, ...) in segments too (default on)");

/* diagnostic: the HQ runs a segment before the FIFO words after it (validate 3-9 clean without, board 2026-11-10) */
static unsigned int cmd_dma_pio_sync;
module_param(cmd_dma_pio_sync, uint, 0644);
MODULE_PARM_DESC(cmd_dma_pio_sync, "Diagnostic, cmd_dma: before PIO words that follow a segment 0: nothing, 1: the pool barrier (0x000e0100, 0x20200 & 0xf == 0), 2: the 0x000e0100 word only (default 0)");

/* texture binds (0x0b, 0x5f, 0xec, ERAM/CRAM 0xcd/0x80) in segments too: libGLcore pools them only as PULLABLE_BINDTEX records */
static bool cmd_dma_tex = true;
module_param(cmd_dma_tex, bool, 0644);
MODULE_PARM_DESC(cmd_dma_tex, "cmd_dma: texture bind tokens (0x0b, 0x5f, 0xec, 0xcd, 0x80) in segments too (default on)");

static inline bool impact_ge_poolable(u32 h)
{
	u32 op = IMP_HDR_OP(h);

	if (IMP_HDR_PREFIX(h))
		return true;
	if (op <= 0x08 && !READ_ONCE(cmd_dma_attr))
		return false;
	if (READ_ONCE(cmd_dma_tex) &&
	    (op == 0x0b || op == 0x5f || op == 0xec || op == 0xcd || op == 0x80))
		return true;
	return impact_ge_pool[op >> 6] >> (op & 63) & 1;
}

static int impact_pio_out(struct impact_device *p, const u32 *w, u32 n)
{
	u32 mode = READ_ONCE(cmd_dma_pio_sync);
	int ret = 0;

	if (mode == 1) {
		ret = impact_ring_sync(p);
	} else if (mode == 2 && p->ring_order) {
		ret = impact_wait_fifo(p, 2);
		if (!ret)
			impact_fifo_w32(p, 0, IMP_HQ_DMA_READY);
		p->ring_order = false;
	}
	return ret ?: impact_fifo_batch(p, w, n);
}

/* one whole packet a command list or pool segment may hold */
bool impact_packet_poolable(u32 h)
{
	return !(h & IMP_RAW_BLOCK) && impact_ge_plain(h) && impact_ge_poolable(h);
}

static void impact_pool_close(struct impact_parse *ps, u32 g, u32 rs, u32 re)
{
	if (rs == ~0u || re - rs < READ_ONCE(impact_cmd_dma_min) || ps->npool >= IMPACT_NPOOL)
		return;
	ps->pool[ps->npool].start = g + rs;
	ps->pool[ps->npool].end = g + re;
	ps->npool++;
}

/*
 * GE packets from w[0] at stream position g that impact_parse_word takes
 * without a sync point or a payload check: typed tokens and plain GE ops with
 * their payload, and a render client's register list header 0x7c08 / 0x7f08
 * with its {n, words} and raw block header.  Returns the words taken.
 */
static u32 impact_parse_fast(struct impact_parse *ps, u32 g, const u32 *w, u32 n)
{
	u32 i = 0, last = ~0u, lim = ps->ndw - g - 1, k, rs = ~0u, re = 0;

	if (ps->pending >= 0 || ps->list_words || !ps->ge || ps->finish_pos)
		return 0;
	while (i < n) {
		u32 h = w[i];

		if (likely(!(h & IMP_RAW_BLOCK)) && impact_ge_plain(h)) {
			k = DIV_ROUND_UP(IMP_HDR_BYTES(h), 4);
			if (unlikely(k > lim - i))
				break;
			last = i;
			/* a payload past this chunk: the run goes on in the next */
			if (k >= n - i) {
				ps->left = k - (n - i - 1);
				ps->state = ST_DATA;
				i = n;
				break;
			}
			/* segments end at packet boundaries, at most IMPACT_SEG_MAX words */
			if (ps->pool) {
				if (!impact_ge_poolable(h) || 1 + k > IMPACT_SEG_MAX) {
					impact_pool_close(ps, g, rs, re);
					rs = ~0u;
				} else {
					if (rs == ~0u || i + 1 + k - rs > IMPACT_SEG_MAX) {
						impact_pool_close(ps, g, rs, re);
						rs = i;
					}
					re = i + 1 + k;
				}
			}
			i += 1 + k;
			continue;
		}
		if ((h == 0x00007c08 || h == 0x00007f08) && !ps->master && n - i > 3) {
			u32 v = w[i + 1], want, nw;

			if (!v || v > IMPACT_MAX_LIST)
				break;
			want = h == 0x00007c08 ? (3 * v + 1) & ~1u : 2 * v;
			nw = DIV_ROUND_UP(IMP_RAW_BYTES(w[i + 3]), 4);
			k = nw + (nw & 1);
			if (w[i + 2] != want || !(w[i + 3] & IMP_RAW_BLOCK) || nw != want || k > lim - i - 3)
				break;
			if (last != ~0u) {
				ps->rss_reg = 0;
				ps->hold = g + i;
			}
			ps->hdr = h;
			ps->hdr_pos = g + i;
			ps->npl = 2;
			ps->pl[0] = v;
			ps->pl[1] = want;
			ps->list_op = IMP_HDR_OP(h);
			ps->list_n = v;
			ps->list_words = want;
			ps->in_list = true;
			ps->list_pos = 0;
			ps->left = k;
			ps->state = ST_RAW;
			if (ps->pool)
				impact_pool_close(ps, g, rs, re);
			return i + 4;
		}
		break;
	}
	if (ps->pool)
		impact_pool_close(ps, g, rs, re);
	if (last != ~0u) {
		ps->hdr = w[last];
		ps->hdr_pos = g + last;
		ps->rss_reg = 0;
		ps->hold = g + i;
		if (ps->state == ST_HDR)
			ps->left = 0;
	}
	return i;
}

/*
 * Words w[0..n) at stream positions g..: impact_parse_word for each, payload
 * runs (ST_DATA, raw blocks, register lists) and the packets of
 * impact_parse_fast in one step.  Stops after a word that leaves the sync
 * list near full, *done: words parsed (on an error, the position of the
 * refused word).
 */
static int impact_parse_words(struct impact_parse *ps, u32 g, const u32 *w, u32 n, u32 *done)
{
	u32 i = 0, k;
	int ret;

	/* the caller flushes after each word while the list stays near full */
	if (unlikely(ps->nsync >= IMPACT_NSYNC - 4)) {
		ret = impact_parse_word(ps, g, w[0]);
		*done = !ret;
		return ret;
	}
	while (i < n) {
		if (ps->state == ST_HDR) {
			k = impact_parse_fast(ps, g + i, w + i, n - i);
			i += k;
			if (k)
				continue;
		} else if (ps->state == ST_CHECK) {
			/* payload words before the last, which impact_check_payload takes */
			if (ps->left > 1) {
				ps->pl[ps->npl++] = w[i++];
				ps->left--;
				continue;
			}
		} else {
			/* a run adds no sync point, nsync stays below the caller's flush */
			k = min(n - i, ps->left);
			if (ps->state == ST_DATA) {
				/* the query word of a client's glFinish and the X shadow word go one by one */
				if (ps->finish_pos >= g + i && ps->finish_pos < g + i + k)
					k = ps->finish_pos - (g + i);
				if (ps->rss_reg)
					k = 0;
			} else if (ps->in_list) {
				ret = impact_parse_list(ps, w + i, k);
				if (unlikely(ret)) {
					*done = i - ret - 1;
					return -EINVAL;
				}
			}
			if (k) {
				i += k;
				ps->left -= k;
				if (!ps->in_list)
					ps->hold = g + i;
				if (!ps->left) {
					if (ps->state == ST_RAW) {
						ps->in_list = false;
						ps->list_words = 0;
						ps->hold = g + i;
					}
					ps->state = ST_HDR;
				}
				continue;
			}
		}
		ret = impact_parse_word(ps, g + i, w[i]);
		if (unlikely(ret)) {
			*done = i;
			return ret;
		}
		i++;
		if (unlikely(ps->nsync >= IMPACT_NSYNC - 4))
			break;
	}
	*done = i;
	return 0;
}

/* 64-bit stores for word pairs (the DMA selector header comes alone through SYNC_DMA_SELECT) */
static int impact_fifo_stream(struct impact_device *p, const u32 *w, u32 n)
{
	return impact_fifo_batch(p, w, n);
}

/* stream words [from, to) of buf (from bufg): the recorded segments by command DMA, the rest by PIO */
static int impact_stream_out(struct impact_device *p, struct impact_parse *ps, const u32 *buf,
			     u32 bufg, u32 from, u32 to)
{
	int ret = 0;

	while (from < to && !ret) {
		const struct impact_prange *r;
		u32 e;

		while (ps->pool_cur < ps->npool && ps->pool[ps->pool_cur].end <= from)
			ps->pool_cur++;
		if (ps->pool_cur >= ps->npool || ps->pool[ps->pool_cur].start >= to)
			return impact_pio_out(p, buf + (from - bufg), to - from);
		r = &ps->pool[ps->pool_cur];
		if (r->start > from) {
			ret = impact_pio_out(p, buf + (from - bufg), r->start - from);
			from = r->start;
			continue;
		}
		e = min(r->end, to);
		/* a segment cut by a flush boundary goes by PIO */
		if (from == r->start && e == r->end)
			ret = impact_ring_exec(p, buf + (from - bufg), e - from);
		else
			ret = impact_pio_out(p, buf + (from - bufg), e - from);
		from = e;
	}
	return ret;
}

static int impact_ge_window(struct impact_device *p, struct impact_ctx *ctx, bool switched);

static int impact_run_sync_kind(struct impact_device *p, struct impact_parse *ps, u32 kind)
{
	const struct impact_chip *c = p->chip;

	int ret = 0;

	switch (kind) {
	case SYNC_FLAG_CLEAR:
		impact_dma_flag_clear(p);
		p->dma_wr_pending = true;
		return 0;
	case SYNC_WAIT_WRITE:
		p->dma_wr_pending = false;
		return impact_dma_flag_wait(p) ?: impact_wait_dma_done(p);
	case SYNC_WAIT_WRITE_GE:
		/* libGLcore __glMgrWaitForDMAWrite: 0x20010 bit 16 only [S] */
		p->dma_wr_pending = false;
		return impact_dma_flag_wait(p);
	case SYNC_BEFORE_READ:
		/*
		 * HQ4: IRIX sends the trigger right after the set-up's IR_ALIAS! (the RSS is reading
		 * already); its prologue waits come before the set-up (X fences there, uploads wait
		 * for their flag): no wait here, a gap stalled the read DMA at 0x20200 = 0xa08
		 */
		if (p->chip->xio)
			return 0;
		if (p->dma_wr_pending) {
			p->dma_wr_pending = false;
			ret = impact_dma_flag_wait(p);
		}
		/* RSS / RE idle belong before the read set-up (its IR_ALIAS! starts the RSS): X fences there */
		return ret ?: impact_wait_read_dma(p);
	case SYNC_WAIT_READ:
		/* mgrasReadPixels +0x264: the next host->board transfer primes ALPHA again [S] */
		p->alpha_primed = false;
		return impact_wait_fifo_empty(p) ?: impact_wait_read_done(p);
	case SYNC_WAIT_STATUS0:
		return impact_wait_reg(p, c->status, 1, 1, "status bit 0");
	case SYNC_READ_PROLOGUE:
		if (!p->chip->xio)
			return 0;
		return impact_wait_reg(p, c->dmabusy, 0x1f, 0, "read prologue DMA") ?:
		       impact_wait_reg(p, c->status, 2, 2, "read prologue RSS idle") ?:
		       impact_wait_reg(p, c->rss + RSS_RESTATUS, 0x100, 0x100, "read prologue RE");
	case SYNC_READ_ACK:
		impact_dma_flag_clear(p);
		return 0;
	case SYNC_GE_FINISH:
		return impact_wait_reg(p, c->status, 2, 2, "glFinish RSS idle");
	case SYNC_GE_FENCE_CLEAR:
		if (p->chip->xio)
			impact_ge_fence_clear(p);
		return 0;
	case SYNC_GE_FENCE_WAIT:
		if (!p->chip->xio)
			return 0;
		if (ps->answers && ps->nanswers < ps->nr_answers)
			return impact_ge_answer(p, &ps->answers[ps->nanswers++]);
		return impact_ge_fence_wait(p);
	case SYNC_GE_WINDOW:
		/* IRIX's window entries followed 0x0600 in the client's own list (3D §2.6) */
		return impact_ge_window(p, ps->ctx, true);
	default:
		return impact_wait_read_dma(p);
	}
}

/* fifo_stats: the count and time of each wait kind */
static int impact_run_sync(struct impact_device *p, struct impact_parse *ps, u32 kind)
{
	ktime_t t0;
	int ret;

	if (!impact_fifo_stats_on || kind >= IMPACT_FS_SYNC_KINDS)
		return impact_run_sync_kind(p, ps, kind);
	t0 = ktime_get();
	ret = impact_run_sync_kind(p, ps, kind);
	impact_fs.sync_n[kind]++;
	impact_fs.sync_ns[kind] += ktime_to_ns(ktime_sub(ktime_get(), t0));
	return ret;
}

/* Write buf (stream words from bufg) up to the parser's hold, running the waits in order */
/* A wait that timed out: the words before it, for reading against the traces */
static void impact_stall_dump(struct impact_device *p, int kind, u32 pos, const u32 *buf,
			      u32 bufg, int ret)
{
	static unsigned int dumps;
	u32 from = max(pos >= 48 ? pos - 48 : 0, bufg), i;

	/* a hung board fails every later submission: dump the first few only */
	if (ret == -EIO || dumps >= 4) {
		drm_err_ratelimited(&p->drm, "stream stalled at word %u (sync kind %d, %d)\n",
				    pos, kind, ret);
		return;
	}
	dumps++;
	drm_err(&p->drm, "stream stalled at word %u (sync kind %d, %d), words %u..%u:\n",
		pos, kind, ret, from, pos);
	for (i = from; i < pos; i += 8)
		drm_err(&p->drm, "  %5u: %*ph\n", i, (int)min(8u, pos - i) * 4, buf + (i - bufg));
}

static int impact_stream_flush(struct impact_device *p, struct impact_parse *ps,
			       const u32 *buf, u32 bufg, u32 *written)
{
	u32 i, k = 0;
	int ret;

	for (i = 0; i < ps->nsync && ps->sync[i].pos <= ps->hold; i++) {
		ret = impact_stream_out(p, ps, buf, bufg, *written, ps->sync[i].pos);
		*written = ps->sync[i].pos;
		if (!ret && ps->sync[i].kind == SYNC_LIST_EXEC) {
			ret = impact_list_exec(p, ps->file, buf[*written + 1 - bufg]);
			*written += 3;
			if (ret) {
				impact_stall_dump(p, ps->sync[i].kind, ps->sync[i].pos, buf, bufg, ret);
				return ret;
			}
			continue;
		}
		if (!ret && ps->sync[i].kind == SYNC_DMA_SELECT) {
			ret = impact_wait_fifo(p, 2);
			if (!ret)
				impact_fifo_w32(p, 0, buf[*written - bufg]);
			*written += 1;
			if (ret)
				return ret;
			continue;
		}
		if (!ret)
			ret = impact_run_sync(p, ps, ps->sync[i].kind);
		if (ret) {
			impact_stall_dump(p, ps->sync[i].kind, ps->sync[i].pos, buf, bufg, ret);
			return ret;
		}
	}
	for (; i < ps->nsync; i++)
		ps->sync[k++] = ps->sync[i];
	ps->nsync = k;
	ret = impact_stream_out(p, ps, buf, bufg, *written, ps->hold);
	*written = ps->hold;
	/* keep the segments not yet written */
	for (i = ps->pool_cur, k = 0; i < ps->npool; i++)
		if (ps->pool[i].end > *written)
			ps->pool[k++] = ps->pool[i];
	ps->npool = k;
	ps->pool_cur = 0;
	return ret;
}

static int impact_submit_stream(struct impact_device *p, struct impact_parse *ps,
				const u32 __user *ucmds, u32 ndw, u32 *buf)
{
	u32 bufg = 0, nbuf = 0, written = 0, g = 0, k;
	int ret = 0;

	ps->pending = -1;
	ps->ndw = ndw;
	while (g < ndw) {
		u32 carry = nbuf - (written - bufg), n = min(ndw - g, (u32)IMPACT_CHUNK), i;

		/* keep the held words (a packet still being checked) at the start */
		memmove(buf, buf + (written - bufg), carry * sizeof(u32));
		bufg = written;
		if (copy_from_user(buf + carry, ucmds + g, n * sizeof(u32)))
			return -EFAULT;
		nbuf = carry + n;

		for (i = 0; i < n; i += k, g += k) {
			ret = impact_parse_words(ps, g, buf + carry + i, n - i, &k);
			if (ret)
				break;
			if (ps->nsync >= IMPACT_NSYNC - 4) {
				ret = impact_stream_flush(p, ps, buf, bufg, &written);
				if (ret)
					break;
			}
		}
		/* also on a rejected word: release the validated packets before it */
		if (!ret)
			ret = impact_stream_flush(p, ps, buf, bufg, &written);
		else if (ret == -EINVAL)
			impact_stream_flush(p, ps, buf, bufg, &written);
		if (ret)
			return ret;
	}
	if (ps->state != ST_HDR || ps->list_words)
		return -EINVAL;	/* truncated packet: held words are dropped */
	if (ps->ack_pos)
		impact_parse_sync(ps, ps->ack_pos, SYNC_READ_ACK);
	if (ps->pending >= 0)
		impact_parse_sync(ps, ndw, ps->pending);
	ps->hold = ndw;
	return impact_stream_flush(p, ps, buf, bufg, &written);
}

/* Window state of a render context: full-screen DID 0 (fbdev init values, X §3 clip) */
static int impact_restore_window(struct impact_device *p)
{
	u64 w[7] = {
		IMP_WRITERSS(RSS_CONFIG, 0xcac),
		IMP_WRITERSS(RSS_XYWIN, (u32)(p->height - 1) << 16),
		IMP_WRITERSS(RSS_DRBPOINTERS, p->drb_draw),
		IMP_WRITERSS(RSS_WINSIZEX, p->width - 1),
		IMP_WRITERSS(RSS_WINSIZEY, p->height - 1),
		IMP_WRITERSS(0x147, p->width - 1),
		IMP_WRITERSS(0x148, p->height - 1),
	};

	return impact_fifo_write(p, w, ARRAY_SIZE(w));
}

static bool win_log;
module_param(win_log, bool, 0644);
MODULE_PARM_DESC(win_log, "Diagnostic: log DID_SET, CTX_BIND and every window state a GL context gets (default off)");

/* win_log: the window words of a context, rectangle 0 first */
static void impact_win_log(const char *how, const struct impact_ctx *ctx, u32 did, const u32 *w)
{
	pr_info("impact-drm: %s ctx %p%s DID %u: XYWIN 0x%x WINMODE 0x%x 0x17b 0x%x rects 0x%x/0x%x 0x%x/0x%x 0x%x/0x%x 0x%x/0x%x DRB 0x%x\n",
		how, ctx, ctx->ge.x ? " (master)" : "", did, w[0], w[1], w[2], w[9], w[10], w[7], w[8], w[5], w[6],
		w[3], w[4], w[11]);
}

static bool ctx_window_always;
module_param(ctx_window_always, bool, 0644);
MODULE_PARM_DESC(ctx_window_always, "Send a GL context's window record and window state at every switch-in, also between unchanged windows (IRIX: only after a change) (default off)");

/*
 * A render client's GL context bound to no board object (no drawable, or a
 * window whose buffers never arrived) gets IRIX's clip of a node without a
 * window: nothing drawn.  Off: the screen of DID 0 (drawn over every window).
 */
static bool unbound_null_clip = true;
module_param(unbound_null_clip, bool, 0644);
MODULE_PARM_DESC(unbound_null_clip, "A GL context without a bound board object draws no pixel (MgrasSetNullClip), else over the whole screen (default on)");

/* the 0xe43c words of a context's draw pane */
static void impact_draw_window_words(struct impact_device *p, const struct impact_bo *bo, u32 did, u32 w[15])
{
	if (bo && bo->bank >= 2)
		impact_pbuf_window_words(p, bo, w);
	else if (!bo && unbound_null_clip)
		impact_null_window_words(p, w);
	else
		impact_did_window_words(p, did, w);
}

/* Key and bank not shown of a pane: a window bank pair of a DID or a pbuffer pair */
static u32 impact_pane(struct impact_device *p, const struct impact_bo *bo, struct impact_pane_key *k)
{
	bool pbuf = bo && bo->bank >= 2;
	unsigned long flags;
	u32 back;

	k->did = bo ? bo->did : 0;
	k->gen = atomic64_read(&p->did[k->did].gen);
	k->bo = pbuf ? bo->id : 0;
	/* the bound object is the drawing bank of its pair [I] */
	if (pbuf)
		return bo->bank & 1;
	spin_lock_irqsave(&p->swap_lock, flags);
	back = p->did[k->did].bank ^ 1;
	spin_unlock_irqrestore(&p->swap_lock, flags);
	return back;
}

static bool impact_pane_same(const struct impact_pane_key *a, const struct impact_pane_key *b)
{
	return a->did == b->did && a->gen == b->gen && a->bo == b->bo;
}

/*
 * Window state of a GE context (RE-PHASE2 §1): the MakeCurrent register
 * list words the kernel owns [T values, visual 0x200013], the
 * MgrasValidateClip window token 0xe43c (read pane in words 13/14) and
 * MgrasValidateBanks 0x9808 {draw, read} = bank not shown of each pane [S],
 * each followed by the 0x20010 flush.  A swap of either pane's DID bumps
 * its generation, so the next submission sends the new bank state.
 */
/* the 0xe43c window words and the 0x9808 banks of a context's bound panes */
static void impact_ge_window_words(struct impact_device *p, struct impact_ctx *ctx, u32 win[15],
				   u32 back[2], struct impact_pane_key k[2])
{
	struct impact_bo *bo = ctx->bound ? to_impact_bo(ctx->bound) : NULL;
	struct impact_bo *rbo = ctx->bound_read ? to_impact_bo(ctx->bound_read) : bo;

	back[0] = impact_pane(p, bo, &k[0]);
	back[1] = impact_pane(p, rbo, &k[1]);
	impact_draw_window_words(p, bo, k[0].did, win);
	if (rbo != bo)
		impact_pane_read_words(p, rbo, &win[13], &win[14]);
}

/*
 * The context's panes are those of its last window load (no DID change or
 * swap since): IRIX validates clip and banks only after a change, so a
 * switch-in between unchanged windows carries flag 0 and no window words
 * (GL <-> GL, scene-ext context*-again) or only the X registers after the X
 * server (0x08000000, xgl-1ge) [T]
 */
static bool impact_ge_panes_loaded(struct impact_device *p, struct impact_ctx *ctx)
{
	struct impact_bo *bo = ctx->bound ? to_impact_bo(ctx->bound) : NULL;
	struct impact_bo *rbo = ctx->bound_read ? to_impact_bo(ctx->bound_read) : bo;
	struct impact_pane_key k[2];

	impact_pane(p, bo, &k[0]);
	impact_pane(p, rbo, &k[1]);
	return impact_pane_same(&ctx->win[0], &k[0]) && impact_pane_same(&ctx->win[1], &k[1]);
}

/*
 * IRIX sends MakeCurrent's register list (RSS 0x112 = 4 among it) and the
 * clip token only when the window changed; a swap of an unchanged window
 * only revalidates the banks (MgrasValidateBanks 0x9808 [S]).  Resending the
 * list per swap reset the GE's blend state (texfmt on the board: blending
 * only in frame 0).  win_full_always=1 keeps the full window stream.
 */
static bool win_full_always;
module_param(win_full_always, bool, 0644);
MODULE_PARM_DESC(win_full_always, "Send the whole window state after every swap, not only the banks of an unchanged window (default off)");

static int impact_ge_window(struct impact_device *p, struct impact_ctx *ctx, bool switched)
{
	struct impact_bo *bo = ctx->bound ? to_impact_bo(ctx->bound) : NULL;
	struct impact_bo *rbo = ctx->bound_read ? to_impact_bo(ctx->bound_read) : bo;
	bool pbuf = bo && bo->bank >= 2;
	struct impact_pane_key k[2];
	u32 back[2], s[44], n = 0, i, w, h;
	const u32 *sym;
	int ret;

	back[0] = impact_pane(p, bo, &k[0]);
	back[1] = impact_pane(p, rbo, &k[1]);
	if (!switched && impact_pane_same(&ctx->win[0], &k[0]) &&
	    impact_pane_same(&ctx->win[1], &k[1]))
		return 0;
	if (pbuf) {
		w = bo->width;
		h = bo->height;
	} else if (!bo && unbound_null_clip) {
		w = h = 0;
	} else {
		w = k[0].did ? p->did[k[0].did].width : p->width;
		h = k[0].did ? p->did[k[0].did].height : p->height;
	}

	/*
	 * 0x7c08 {4, 12}: (index, value, tag) triples, 3n rounded up to even words.
	 * The tags are the vendor MakeCurrent list's (HQ4 client 0x318/0x28c/0x28e/
	 * 0x288, hq3.u client 0x28c/0x200/0x202/0x1fc [T]): the .u words at 0x30,
	 * 0x34, 0x38, 0x184 of either set [T values; that libGLcore reads them there I].
	 */
	sym = p->ge.symbols;
	s[n++] = 0x00007c08;
	s[n++] = 4;
	s[n++] = 12;
	s[n++] = IMP_RAW_BLOCK | 12 * 4;
	s[n++] = 0x112; s[n++] = 4; s[n++] = sym[IMPACT_SYM(0x30)];
	s[n++] = 0x113; s[n++] = max(w, 1u) - 1; s[n++] = sym[IMPACT_SYM(0x34)];
	s[n++] = 0x114; s[n++] = max(h, 1u) - 1; s[n++] = sym[IMPACT_SYM(0x38)];
	s[n++] = 0xc000161; s[n++] = 0xc002203; s[n++] = sym[IMPACT_SYM(0x184)];
	s[n++] = 0x0000e43c;
	impact_draw_window_words(p, bo, k[0].did, s + n);
	if (rbo != bo)
		impact_pane_read_words(p, rbo, &s[n + 13], &s[n + 14]);
	n += 15;
	/* the window words: register list values (w, h) and the 0xe43c block */
	{
		u32 cur[18] = { max(w, 1u) - 1, max(h, 1u) - 1, s[13] };
		bool same;

		memcpy(&cur[3], &s[n - 15], 15 * sizeof(u32));
		same = !switched && !win_full_always && ctx->win_sent_ok &&
		       !memcmp(cur, ctx->win_sent, sizeof(cur));
		memcpy(ctx->win_sent, cur, sizeof(cur));
		ctx->win_sent_ok = true;
		if (!same) {
			if (win_log)
				impact_win_log("0xe43c", ctx, k[0].did, &s[n - 15]);
			ret = impact_fifo_stream(p, s, n);
			if (ret)
				return ret;
			/* glFlush (3D §4.7): the HQ4 flags register; the HQ3 table has none */
			if (p->chip->flags)
				imp_wr32(p, p->chip->flags, 0x00100000);
		}
	}

	i = 0;
	s[i++] = 0x00009808;
	s[i++] = back[0];
	s[i++] = back[1];
	if (win_log)
		pr_info("impact-drm: 0x9808 ctx %p DID %u: banks %u/%u, the DID shows bank %u\n", ctx, k[0].did,
			back[0], back[1], p->did[k[0].did].bank);
	ret = impact_fifo_stream(p, s, i);
	if (ret)
		return ret;
	if (p->chip->flags)
		imp_wr32(p, p->chip->flags, 0x00100000);
	ctx->win[0] = k[0];
	ctx->win[1] = k[1];
	return 0;
}

static bool impact_swap_pending(struct impact_device *p, u32 did)
{
	unsigned long flags;
	bool r;

	spin_lock_irqsave(&p->swap_lock, flags);
	r = p->did[did].swap_pending;
	spin_unlock_irqrestore(&p->swap_lock, flags);
	return r;
}

int impact_ioctl_submit(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_device *p = to_impact(drm);
	struct impact_file *f = file->driver_priv;
	struct drm_impact_submit *args = data;
	struct drm_impact_submit_bo *ubos = NULL;
	struct impact_parse ps = { };
	struct impact_ctx *ctx = NULL;
	struct impact_job *job = NULL;
	struct impact_prange *pool = NULL;
	u32 *buf = NULL, i;
	bool switched, fresh = false;
	int ret;

	if (!args->ndw || args->ndw > IMPACT_SUBMIT_MAX_DW || args->nr_bos > IMPACT_MAX_BOS ||
	    args->flags & ~(IMPACT_SUBMIT_FLUSH | IMPACT_SUBMIT_HOLD) ||
	    args->nr_answers > IMPACT_SUBMIT_MAX_DW / 4 || args->nanswers)
		return -EINVAL;
	if (args->ctx) {
		ctx = xa_load(&f->ctxs, args->ctx);
		if (!ctx)
			return -ENOENT;
	}
	ps.master = drm_is_current_master(file);
	ps.ge = ctx && p->ge.ge_loaded;
	if (ps.master && p->chip->xio && (!ps.ge || ctx->ge.x))
		ps.x_rss = p->ge.x_rss;

	buf = kvmalloc_array(IMPACT_CHUNK + IMPACT_HOLD, sizeof(u32), GFP_KERNEL);
	ps.sync = kvmalloc_array(IMPACT_NSYNC, sizeof(*ps.sync), GFP_KERNEL);
	if (p->ring && READ_ONCE(impact_cmd_dma) && ctx && !ctx->ge.x && !ps.master)
		pool = kmalloc_array(IMPACT_NPOOL, sizeof(*pool), GFP_KERNEL);
	job = kzalloc_flex(*job, objs, args->nr_bos);
	if (args->nr_answers) {
		ps.answers = kvcalloc(args->nr_answers, sizeof(u32), GFP_KERNEL);
		ps.nr_answers = args->nr_answers;
	}
	if (!buf || !ps.sync || !job || (args->nr_answers && !ps.answers)) {
		ret = -ENOMEM;
		goto out;
	}
	if (args->nr_bos) {
		ubos = vmemdup_array_user(u64_to_user_ptr(args->bos), args->nr_bos, sizeof(*ubos));
		if (IS_ERR(ubos)) {
			ret = PTR_ERR(ubos);
			ubos = NULL;
			goto out;
		}
	}

	for (i = 0; i < args->nr_bos; i++) {
		struct drm_gem_object *obj;
		bool board;

		if (ubos[i].pad || !ubos[i].flags ||
		    ubos[i].flags & ~(IMPACT_SUBMIT_BO_READ | IMPACT_SUBMIT_BO_WRITE)) {
			ret = -EINVAL;
			goto out;
		}
		obj = drm_gem_object_lookup(file, ubos[i].handle);
		if (!obj) {
			ret = -ENOENT;
			goto out;
		}
		/* kzalloc_flex set nr_objs = nr_bos (__counted_by): fill by index */
		job->objs[i].obj = obj;
		job->objs[i].flags = ubos[i].flags;
		board = impact_bo_is_board(obj);
		/* selector 2 is the kernel's texture backing in IRIX: users get 1 and 3 [S] */
		if (board != !ubos[i].selector || ubos[i].selector > IMPACT_DATA_SELECTORS ||
		    ubos[i].selector == 2 ||
		    (!board && ps.sel[ubos[i].selector].obj)) {
			ret = -EINVAL;
			goto out;
		}
		if (!board) {
			ps.sel[ubos[i].selector].obj = obj;
			ps.sel[ubos[i].selector].flags = ubos[i].flags;
		}
	}

	/* pin and map host objects, rendering to a DID waits for its pending swap */
	for (i = 0; i < job->nr_objs; i++) {
		struct drm_gem_object *obj = job->objs[i].obj;
		struct sg_table *sgt;

		if (impact_bo_is_board(obj)) {
			u32 did = to_impact_bo(obj)->did;

			ret = wait_event_interruptible(p->swap_wq, !impact_swap_pending(p, did));
			if (ret)
				goto out;
			continue;
		}
		sgt = drm_gem_shmem_get_pages_sgt(&to_impact_bo(obj)->base);
		if (IS_ERR(sgt)) {
			ret = PTR_ERR(sgt);
			goto out;
		}
		if (p->noncoherent)
			dma_sync_sgtable_for_device(p->dev, sgt, DMA_BIDIRECTIONAL);
	}

	impact_board_lock(p, file);
	impact_hw_recover(p);
	/* a hung board gets no further word: its FIFO would fill and stall the bus */
	ret = p->hung || p->board_dead ? -EIO : 0;
	for (i = 0; i < job->nr_objs; i++)
		if (job->objs[i].flags & IMPACT_SUBMIT_BO_WRITE)
			impact_bo_spec_unmap(p, job->objs[i].obj);
	/*
	 * IRIX order: the submitting context is switched in first (MgrasPcxSwap,
	 * the manager list on X's first switch-in), then its DMA tables
	 * (mgrasDmaUtil under RRM_CheckValidFault [S]), then the window.
	 */
	switched = false;
	if (ret) {
		/* nothing to switch on a hung board */
	} else if (ctx && ps.ge) {
		switched = !impact_ge_is_current(p, &ctx->ge);
		/* panes unchanged since the context's last window load: its GE context holds them */
		fresh = switched && (ctx_window_always || !ctx->ge.started ||
				     !impact_ge_panes_loaded(p, ctx));
		/* MgrasValidateClip / MgrasValidateBanks: a GL context's record words before its switch-in */
		if (fresh && p->chip->xio && !ctx->ge.x) {
			struct impact_pane_key k[2];
			u32 win[15], back[2];

			impact_ge_window_words(p, ctx, win, back, k);
			impact_ge_record_window(p, &ctx->ge, win, back);
			if (win_log)
				impact_win_log("record", ctx, k[0].did, win);
		}
		if (switched)
			ret = impact_ge_switch(p, &ctx->ge);
	} else {
		ret = impact_ge_x_ctx(p);
	}
	/* GIO has no 2D context: MgrasPcxSwap's manager list on the master's first submission */
	if (!ret && ps.master && !p->chip->xio)
		ret = impact_ge_manager_texmode(p);
	for (i = 1; i <= IMPACT_DATA_SELECTORS && !ret; i++) {
		struct impact_bo *bo;

		if (!ps.sel[i].obj)
			continue;
		bo = to_impact_bo(ps.sel[i].obj);
		ret = impact_dma_install(p, i, bo->base.sgt, ps.sel[i].obj->size, bo->id,
					 ps.sel[i].flags & IMPACT_SUBMIT_BO_WRITE);
	}
	if (!ret && !ps.master)
		ret = ctx && ps.ge ? impact_ge_window(p, ctx, fresh) : impact_restore_window(p);
	ps.ctx = ctx && ps.ge ? ctx : NULL;
	ps.file = p->list_size ? f : NULL;
	ps.finish_sel = ps.ctx ? p->ge.symbols[IMPACT_SYM(0x184)] : ~0u;
	/* cmd_dma: render clients' token runs; without the pool they go by PIO */
	if (!ret && pool && ps.ctx && !ps.master && !ctx->ge.x && !impact_ring_attach(p))
		ps.pool = pool;
	if (!ret)
		ret = impact_submit_stream(p, &ps, u64_to_user_ptr(args->cmds), args->ndw, buf);

	if (submit_log && ps.master) {
		u32 objw = 0, objb = 0;

		for (i = 0; i < job->nr_objs; i++) {
			objb += job->objs[i].obj->size;
			if (job->objs[i].flags & IMPACT_SUBMIT_BO_WRITE)
				objw++;
		}
		pr_info("impact-drm: X submit seq %llu: %u words, %u objects (%u written by the board, %u bytes), waits %#x, ret %d\n",
			p->seq_emitted + 1, args->ndw, job->nr_objs, objw, objb, ps.sync_kinds, ret);
	}
	if (!ret && (args->flags & IMPACT_SUBMIT_FLUSH) && p->chip->flags)
		imp_wr32(p, p->chip->flags, 0x00100000);	/* glFlush (3D §4.7) */

	/* the job may retire and be freed once emitted: its objects first (seq_emitted under hw_lock) */
	args->seq = p->seq_emitted + 1;
	for (i = 0; i < job->nr_objs; i++) {
		atomic64_set(&to_impact_bo(job->objs[i].obj)->last_seq, args->seq);
		if (p->spec_unmap && (job->objs[i].flags & IMPACT_SUBMIT_BO_WRITE))
			atomic64_set(&to_impact_bo(job->objs[i].obj)->write_seq, args->seq);
	}
	impact_fence_emit(p, job);
	atomic64_set(&f->last_seq, args->seq);
	/* a failed submission opens no hold */
	if (!ret && args->flags & IMPACT_SUBMIT_HOLD)
		p->pix_hold = file;
	else
		impact_hold_release(p, file);
	if (p->spec_unmap)
		wake_up_all(&p->fence_wq);
	job = NULL;
	impact_hw_unlock(p);
	if (ret)
		drm_dbg_driver(drm, "submission %llu stopped: %d\n", args->seq, ret);
	/* the queries ran inside the stream: their answers are complete */
	args->nanswers = ps.nanswers;
	if (ps.nanswers && copy_to_user(u64_to_user_ptr(args->answers), ps.answers,
					ps.nanswers * sizeof(u32)) && !ret)
		ret = -EFAULT;

out:
	if (job) {
		for (i = 0; i < job->nr_objs; i++)
			if (job->objs[i].obj)
				drm_gem_object_put(job->objs[i].obj);
		kfree(job);
	}
	kvfree(ubos);
	kvfree(ps.sync);
	kvfree(ps.answers);
	kfree(pool);
	kvfree(buf);
	return ret;
}

/*
 * DID_SET: window geometry and visible rectangles of a client display ID;
 * the VC3 DID line tables show the DID's buffer in those rectangles and
 * the screen (DID 0) everywhere else (RE-PHASE2 §1).
 */
/* diagnostic: DID_SET keeps the window record but leaves the board alone (no mode word, no VC3 tables) */
static bool did_board_skip;
module_param(did_board_skip, bool, 0644);
MODULE_PARM_DESC(did_board_skip, "Diagnostic: DID_SET writes neither XMAP mode words nor VC3 DID tables (GL windows are not shown right) (default off)");

/* diagnostic: VC3 DID table rebuilds only on an idle board (no GE work in flight) */
static bool did_wait_idle = true;
module_param(did_wait_idle, bool, 0644);
MODULE_PARM_DESC(did_wait_idle, "DID_SET waits for an idle board before it rewrites the VC3 DID tables, as IRIX's X owns the board then (default on)");

int impact_ioctl_did_set(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_device *p = to_impact(drm);
	struct drm_impact_did_set *args = data;
	struct drm_impact_rect *rects = NULL;
	struct impact_did *d;
	u32 i;
	int ret;

	if (!args->did || args->did > p->num_dids ||
	    args->flags & ~(IMPACT_DID_SET_MODE | IMPACT_DID_SET_CID | IMPACT_DID_SET_BANK0) ||
	    args->nr_rects > IMPACT_MAX_RECTS || args->pad)
		return -EINVAL;
	if (args->flags & IMPACT_DID_SET_CID ? !args->cid || args->cid > IMPACT_NUM_CIDS : args->cid)
		return -EINVAL;
	if (args->flags & IMPACT_DID_SET_MODE ? !impact_did_mode_valid(args->mode) : args->mode)
		return -EINVAL;
	if (args->nr_rects) {
		rects = memdup_array_user(u64_to_user_ptr(args->rects), args->nr_rects,
					  sizeof(*rects));
		if (IS_ERR(rects))
			return PTR_ERR(rects);
		for (i = 0; i < args->nr_rects; i++) {
			if (rects[i].x1 >= rects[i].x2 || rects[i].y1 >= rects[i].y2) {
				kfree(rects);
				return -EINVAL;
			}
		}
	}

	d = &p->did[args->did];
	impact_hw_lock(p);
	/* single-buffered GL draws buffer A only (DrawBuffer {1, 1, 0} [T]): a new window starts there */
	if (args->flags & IMPACT_DID_SET_BANK0) {
		unsigned long flags;

		ret = 0;
		spin_lock_irqsave(&p->swap_lock, flags);
		if (d->swap_pending)
			ret = -EBUSY;
		else if (d->bank & 1) {
			d->bank = 0;
			__impact_did_show(p, 7);
		}
		spin_unlock_irqrestore(&p->swap_lock, flags);
		if (ret) {
			impact_hw_unlock(p);
			kfree(rects);
			return ret;
		}
	}
	swap(d->rects, rects);
	d->nr_rects = args->nr_rects;
	d->x = args->x;
	d->y = args->y;
	d->width = args->width;
	d->height = args->height;
	d->stack = ++p->did_stack;
	d->cid = args->cid;
	/* a new mode word goes to the XMAP with the next visible table build */
	if (d->mode != args->mode) {
		d->mode = args->mode;
		p->did_moded &= ~BIT(args->did);
	}
	atomic64_inc(&d->gen);
	/* IRIX's X writes DID tables owning the board: the outgoing context drained first [S order, I site] */
	ret = did_wait_idle && !p->hung ? impact_wait_idle(p) : 0;
	if (!ret && !did_board_skip)
		ret = impact_did_update(p);
	impact_hw_unlock(p);
	if (win_log)
		pr_info("impact-drm: DID_SET %u: %d,%d %ux%u, %u rects, flags 0x%x cid %u, ret %d\n", args->did,
			args->x, args->y, args->width, args->height, args->nr_rects, args->flags, args->cid, ret);
	impact_mtrace_mark("did_set done");
	kfree(rects);
	return ret;
}

int impact_ioctl_ctx_bind(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_file *f = file->driver_priv;
	struct drm_impact_ctx_bind *args = data;
	struct drm_gem_object *obj = NULL, *robj = NULL;
	struct impact_ctx *ctx;
	int ret;

	if (args->pad || (!args->handle && args->read_handle))
		return -EINVAL;
	ctx = xa_load(&f->ctxs, args->ctx);
	if (!ctx)
		return -ENOENT;
	if (args->handle) {
		obj = drm_gem_object_lookup(file, args->handle);
		if (!obj)
			return -ENOENT;
		if (args->read_handle && args->read_handle != args->handle) {
			robj = drm_gem_object_lookup(file, args->read_handle);
			if (!robj) {
				ret = -ENOENT;
				goto err;
			}
		}
		if (!impact_bo_is_board(obj) || (robj && !impact_bo_is_board(robj))) {
			ret = -EINVAL;
			goto err;
		}
	}
	swap(ctx->bound, obj);
	swap(ctx->bound_read, robj);
	if (win_log && ctx->bound) {
		struct impact_bo *b = to_impact_bo(ctx->bound);

		pr_info("impact-drm: CTX_BIND ctx %p%s: DID %u bank %u %ux%u%s, the DID shows bank %u\n", ctx,
			ctx->ge.x ? " (master)" : "", b->did, b->bank, b->width, b->height,
			ctx->bound_read ? ", own read object" : "", to_impact(drm)->did[b->did].bank);
	}
	ret = 0;
err:
	if (obj)
		drm_gem_object_put(obj);
	if (robj)
		drm_gem_object_put(robj);
	return ret;
}

/* 1: a context of the file renders to a window bank of the DID, -1: only pbuffers */
static int impact_file_owns_did(struct impact_file *f, u32 did)
{
	struct impact_ctx *ctx;
	unsigned long id;
	int r = 0;

	xa_for_each(&f->ctxs, id, ctx) {
		struct impact_bo *bo = ctx->bound ? to_impact_bo(ctx->bound) : NULL;

		if (!bo || bo->did != did)
			continue;
		if (bo->bank < 2)
			return 1;
		r = -1;
	}
	return r;
}

bool impact_swap_token;
module_param_named(swap_token, impact_swap_token, bool, 0444);
MODULE_PARM_DESC(swap_token, "Window swaps ordered by the board as IRIX's MgrasSchedSwapBuf: token 0x3700 into the FIFO behind the frame, the buffer select at the retrace after HQ status bit 10 instead of the CPU fence; vblank stays on (Octane HQ4 with irq) (default off)");

static bool impact_swap_token_usable(struct impact_device *p)
{
	return impact_swap_token && p->chip->xio && p->irq_ok && p->ge.ge_loaded && !p->hung && !p->board_dead;
}

/*
 * MgrasSchedSwapBufFinish from MgrasGeneralInterrupt's bit 10 [S]: the swap
 * task of the token's DID is due at the next retrace (MgrasSchedSwapTask
 * count interval + last - now, at least 1); interval 1 here [I: >= 2 not
 * mapped onto DRI2's target MSC beyond it].
 */
static void impact_swap_token_finish(struct impact_device *p, bool timeout)
{
	struct impact_did *d;
	unsigned long flags;
	u64 next;

	spin_lock_irqsave(&p->swap_lock, flags);
	if (!p->swap_tok_busy) {
		spin_unlock_irqrestore(&p->swap_lock, flags);
		return;
	}
	d = &p->did[p->swap_tok_did];
	next = drm_crtc_vblank_count(&p->crtc) + 1;
	if (d->swap_pending && d->swap_tok) {
		d->swap_tok = false;
		/* timeout: the CPU fence decides, as without the token */
		if (timeout)
			d->swap_seq = READ_ONCE(p->seq_emitted);
		else
			d->swap_seq = 0;
		if (d->swap_msc < next)
			d->swap_msc = next;
	}
	p->swap_tok_busy = false;
	spin_unlock_irqrestore(&p->swap_lock, flags);
	wake_up_all(&p->swap_wq);
}

void impact_swap_token_done(struct impact_device *p)
{
	cancel_delayed_work(&p->swap_tok_work);
	impact_swap_token_finish(p, false);
}

/* mgras_finishtimeout (15 x 100 ticks, then mgras_error [S]): here 1.5 s, then the fence */
static void impact_swap_token_timeout(struct work_struct *work)
{
	struct impact_device *p = container_of(to_delayed_work(work), struct impact_device, swap_tok_work);

	if (READ_ONCE(p->swap_tok_busy))
		drm_warn_once(&p->drm, "swap token 0x3700: no HQ status bit 10 in 1.5 s, swaps by the fence\n");
	impact_swap_token_finish(p, true);
}

void impact_swap_token_init(struct impact_device *p)
{
	INIT_DELAYED_WORK(&p->swap_tok_work, impact_swap_token_timeout);
}

/*
 * MgrasSchedSwapBuf's board side [T: rrm-swap-1ge, xgl-rrm]: stale bits 0/10
 * of 0x20010 acknowledged at 0x11028 = 0x401, HQ interrupt enable 0x11040 =
 * 0x400, the 32-bit token 0x3700 at the user port.  The 0x9808 banks of
 * MgrasValidateBanks go with the context's next submission (impact_ge_window).
 */
static int impact_swap_token_emit(struct impact_device *p)
{
	const struct impact_chip *c = p->chip;
	int ret;

	impact_hw_lock(p);
	if (imp_rd32(p, c->flags) & 0x401)
		imp_wr32(p, c->intr_ack, 0x401);
	imp_wr32(p, c->intr_mask, 0x400);
	ret = impact_wait_fifo(p, 1);
	if (!ret)
		impact_fifo_tok(p, 0x3700);
	impact_hw_unlock(p);
	return ret;
}

int impact_ioctl_swap(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_device *p = to_impact(drm);
	struct drm_impact_swap *args = data;
	struct impact_swap_event *e;
	struct impact_did *d;
	unsigned long flags;
	bool tok, ref, imm;
	u64 cur;
	int ret;

	if (args->did > p->num_dids || args->flags & ~(IMPACT_SWAP_ASYNC | IMPACT_SWAP_IMMEDIATE))
		return -EINVAL;
	if (!drm_is_current_master(file)) {
		int own = impact_file_owns_did(file->driver_priv, args->did);

		/* pbuffer swaps are a name exchange in the X server */
		if (own < 0)
			return -EINVAL;
		if (!own)
			return -EACCES;
	}

	e = kzalloc_obj(*e);
	if (!e)
		return -ENOMEM;
	e->event.base.type = DRM_IMPACT_EVENT_SWAP;
	e->event.base.length = sizeof(e->event);
	e->event.user_data = args->user_data;
	e->event.did = args->did;
	ret = drm_event_reserve_init(drm, file, &e->base, &e->event.base);
	if (ret) {
		kfree(e);
		return ret;
	}
	imm = args->flags & IMPACT_SWAP_IMMEDIATE;
	tok = !imm && impact_swap_token_usable(p);
	/* one token in flight, as MgrasSchedSwapBuf's psema(board+0x770) */
	if (tok && wait_event_interruptible_timeout(p->swap_wq, !READ_ONCE(p->swap_tok_busy),
						    msecs_to_jiffies(1000)) <= 0)
		tok = false;
	/* the token path keeps vblank on: no disable/enable per swap; an immediate swap needs no retrace */
	ref = !imm && (!tok || !test_bit(0, &p->swap_vref));
	if (ref) {
		ret = drm_crtc_vblank_get(&p->crtc);
		if (ret) {
			drm_event_cancel_free(drm, &e->base);
			return ret;
		}
		if (tok && test_and_set_bit(0, &p->swap_vref))
			drm_crtc_vblank_put(&p->crtc);
		ref = !tok;
	}

	d = &p->did[args->did];
	spin_lock_irqsave(&p->swap_lock, flags);
	if (d->swap_pending || (tok && p->swap_tok_busy)) {
		spin_unlock_irqrestore(&p->swap_lock, flags);
		if (ref)
			drm_crtc_vblank_put(&p->crtc);
		drm_event_cancel_free(drm, &e->base);
		return -EBUSY;
	}
	cur = drm_crtc_vblank_count(&p->crtc);
	d->swap_msc = (args->flags & IMPACT_SWAP_ASYNC) || args->target_msc <= cur ?
		      cur + 1 : args->target_msc;
	d->swap_seq = READ_ONCE(p->seq_emitted);
	d->swap_tok = tok;
	d->swap_ref = ref;
	d->swap_imm = imm;
	d->swap_event = e;
	d->swap_pending = true;
	if (tok) {
		p->swap_tok_busy = true;
		p->swap_tok_did = args->did;
	}
	args->msc = d->swap_msc;
	spin_unlock_irqrestore(&p->swap_lock, flags);

	if (tok) {
		schedule_delayed_work(&p->swap_tok_work, msecs_to_jiffies(1500));
		if (impact_swap_token_emit(p)) {
			cancel_delayed_work(&p->swap_tok_work);
			impact_swap_token_finish(p, true);
		}
	}
	/* rendering retired already: flip now; else when the idle poll retires its fence */
	if (imm)
		impact_swap_immediate(p);
	return 0;
}

static void impact_swap_send(struct impact_device *p, struct impact_did *d, u64 msc, ktime_t now)
{
	struct impact_swap_event *e = d->swap_event;

	d->bank ^= 1;
	atomic64_inc(&d->gen);
	e->event.msc = msc;
	e->event.ust = ktime_to_ns(now);
	e->event.bank = d->bank;
	spin_lock(&p->drm.event_lock);
	drm_send_event_timestamp_locked(&p->drm, &e->base, now);
	spin_unlock(&p->drm.event_lock);
	d->swap_event = NULL;
	d->swap_pending = false;
	d->swap_imm = false;
}

/*
 * IMPACT_SWAP_IMMEDIATE: DIDs whose rendering retired flip at once, the
 * buffer mask outside the retrace as MgrasRetraceHandler's immediate change
 * (7 FIFO slots [S]); the scanout tears.
 */
void impact_swap_immediate(struct impact_device *p)
{
	unsigned long flags;
	ktime_t now = ktime_get();
	u64 msc = drm_crtc_vblank_count(&p->crtc);
	u32 i, flips = 0;

	spin_lock_irqsave(&p->swap_lock, flags);
	for (i = 0; i <= p->num_dids; i++) {
		struct impact_did *d = &p->did[i];

		if (!d->swap_pending || !d->swap_imm ||
		    (d->swap_seq && !impact_seq_retired(p, d->swap_seq)))
			continue;
		impact_swap_send(p, d, msc, now);
		flips++;
	}
	if (flips)
		__impact_did_show(p, 7);
	spin_unlock_irqrestore(&p->swap_lock, flags);
	if (flips)
		wake_up_all(&p->swap_wq);
}

/* Retrace (vblank timer): flip DIDs whose rendering retired (MgrasRetraceHandler) */
void impact_swap_retrace(struct impact_device *p, u64 msc, ktime_t now)
{
	unsigned long flags;
	u32 i, flips = 0, puts = 0;

	spin_lock_irqsave(&p->swap_lock, flags);
	for (i = 0; i <= p->num_dids; i++) {
		struct impact_did *d = &p->did[i];

		/* swap_token: the board's bit 10 orders the swap, the fence only after a timeout */
		if (!d->swap_pending || d->swap_tok || msc < d->swap_msc ||
		    (d->swap_seq && !impact_seq_retired(p, d->swap_seq)))
			continue;
		impact_swap_send(p, d, msc, now);
		flips++;
		puts += d->swap_ref;
		d->swap_ref = false;
	}
	/* one mask write for all DIDs flipped at this retrace */
	if (flips)
		__impact_did_show(p, 5);
	spin_unlock_irqrestore(&p->swap_lock, flags);
	/* outside swap_lock: a put may disable vblank, whose VC3 write takes swap_lock */
	for (i = 0; i < puts; i++)
		drm_crtc_vblank_put(&p->crtc);
	if (flips)
		wake_up_all(&p->swap_wq);
}
