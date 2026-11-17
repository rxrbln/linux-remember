// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT DMA translation tables, kernel bounce pool and uploads.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-mapping.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/scatterlist.h>

#include <drm/drm_print.h>

#include <drm/drm_fourcc.h>

#include "impact_drv.h"

static unsigned int kpool_kb = 256;
module_param(kpool_kb, uint, 0444);
MODULE_PARM_DESC(kpool_kb, "Kernel DMA bounce pool (selector 0) in KiB (default 256)");

static bool fbdev_dma;
module_param(fbdev_dma, bool, 0444);
MODULE_PARM_DESC(fbdev_dma, "Indigo2: DMA table words of the fbdev driver (0x000e0100 words, 4 tables, no 0x50900) instead of the IRIX GIO ones [T IP28] (default off)");

static bool dma_flag = true;
module_param(dma_flag, bool, 0444);
MODULE_PARM_DESC(dma_flag, "Wait for the host->board DMA done flag 0x20010 bit 16 [T emu] (default on)");

bool impact_cmd_dma = true;
module_param_named(cmd_dma, impact_cmd_dma, bool, 0644);
MODULE_PARM_DESC(cmd_dma, "Render clients' GE token runs as command DMA segments from a kernel selector-4 pool, executed with 0x00080c08 as libGLcore's display lists (3D §5.11), instead of PIO stores; the pool is allocated when set at load, later changes switch between both (Octane; default on)");

static unsigned int cmd_dma_kb = 2048;
module_param(cmd_dma_kb, uint, 0444);
MODULE_PARM_DESC(cmd_dma_kb, "cmd_dma pool size in KiB (default 2048, libGLcore's 512 blocks of 4 KiB)");

static unsigned int cmd_dma_list_kb = 1024;
module_param(cmd_dma_list_kb, uint, 0444);
MODULE_PARM_DESC(cmd_dma_list_kb, "Command list zone after the cmd_dma pool in KiB, 0: no LIST_CREATE (default 1024)");

unsigned int impact_cmd_dma_min = 64;
module_param_named(cmd_dma_min, impact_cmd_dma_min, uint, 0644);
MODULE_PARM_DESC(cmd_dma_min, "Shortest GE token run in words sent as a cmd_dma segment, 32..1022 (default 64)");

#define IMP_RING_SEL		4
#define IMP_RING_OWNER		U64_MAX
#define IMP_HQ_DL_EXEC		0x00080c08u
#define IMP_HQ_DL_LAST		0x00083904u

static void *impact_dma_alloc(struct impact_device *p, size_t size, dma_addr_t *dma)
{
	if (p->noncoherent)
		return dma_alloc_noncoherent(p->dev, size, dma, DMA_TO_DEVICE, GFP_KERNEL);
	return dma_alloc_coherent(p->dev, size, dma, GFP_KERNEL);
}

static void impact_dma_free(struct impact_device *p, size_t size, void *vaddr, dma_addr_t dma)
{
	if (p->noncoherent)
		dma_free_noncoherent(p->dev, size, vaddr, dma, DMA_TO_DEVICE);
	else
		dma_free_coherent(p->dev, size, vaddr, dma);
}

/* CPU writes to a kernel DMA buffer before the board reads it */
static void impact_dma_flush(struct impact_device *p, dma_addr_t dma, size_t size)
{
	if (p->noncoherent)
		dma_sync_single_for_device(p->dev, dma, size, DMA_TO_DEVICE);
	else
		dma_wmb();
}

/* IRIX GIO kernel table sequences: install/reset/InitDMA end with W32 0x50900 = 0 (3D §10.2, §10.5 [T]) */
static bool impact_dma_gio(struct impact_device *p)
{
	return p->chip->tbl_end && !fbdev_dma;
}

/* fbdev impact_detachtxtbl: reset of one table at init */
static int impact_detach_init(struct impact_device *p, u32 s)
{
	int ret = impact_wait_fifo_empty(p) ?: impact_wait_dma_done(p);

	if (ret)
		return ret;
	impact_kport_w32(p, 4, IMP_KP_TXBASE(s));
	impact_kport_cmd(p, 9);
	impact_kport_cmd(p, imp_cmd(IMP_KP_TXMAX(s), 0));
	impact_kport_cmd(p, imp_cmd(IMP_KP_PGBITS(s), 0));
	if (p->chip->kp_484)
		impact_kport_cmd(p, imp_cmd(IMP_KP_484B(s), 0x00080000));
	return impact_wait_fifo_empty(p) ?: impact_wait_dma_ready(p);
}

/*
 * Teardown before a selector is re-registered (3D §5.1, NOTES); GIO:
 * MgrasResetTxTbl_Kern, TXBASE, 9, TXMAX 0, PGBITS 0, 0x50900 [T].
 */
void impact_dma_teardown(struct impact_device *p, u32 s)
{
	int i;

	if (impact_dma_gio(p)) {
		impact_kport_w32(p, 4, IMP_KP_TXBASE(s));
		impact_kport_cmd(p, 9);
		impact_kport_cmd(p, imp_cmd(IMP_KP_TXMAX(s), 0));
		impact_kport_cmd(p, imp_cmd(IMP_KP_PGBITS(s), 0));
		imp_wr32(p, p->chip->tbl_end, 0);
		p->tbl[s].entries = 0;
		p->tbl[s].owner_id = 0;
		return;
	}

	/*
	 * mgrasTeardown [S, T]: the IRIX microcode takes the selector word at the
	 * port's +0; the third word is 5 after a 1, else 1 (traced 1, 5, 1, 5)
	 */
	p->tbl[s].pool8 = p->tbl[s].pool8 == 1 ? 5 : 1;
	impact_kport_cmd(p, imp_cmd(IMP_KP_TXMAX(s), 0));
	impact_kport_w32(p, p->flow_active ? 0 : 4, IMP_KP_TXBASE(s));
	impact_kport_cmd(p, p->flow_active ? p->tbl[s].pool8 : 1);
	if (p->chip->kp_484)
		impact_kport_cmd(p, imp_cmd(IMP_KP_484B(s), 0x00180000));
	for (i = 0; i < 5; i++)
		impact_kport_w32(p, 0, IMP_HQ_DMA_READY);
	p->tbl[s].entries = 0;
	p->tbl[s].owner_id = 0;
}

/* a table naming the object (its id): the object's pages must outlive it */
bool impact_dma_owner_installed(struct impact_device *p, u64 id)
{
	u32 s;

	for (s = 0; s < IMP_MAX_POOLS; s++)
		if (READ_ONCE(p->tbl[s].owner_id) == id && READ_ONCE(p->tbl[s].entries))
			return true;
	return false;
}

/*
 * The tables of a freed object off the board before its pages are reused:
 * IRIX's mgrasTeardown after each transfer [S]; here when the object goes.
 * hw_lock held.
 */
void impact_dma_release_owner(struct impact_device *p, u64 id)
{
	u32 s;

	for (s = 0; s < IMP_MAX_POOLS; s++) {
		if (p->tbl[s].owner_id != id || !p->tbl[s].entries)
			continue;
		if (!p->hung && !p->board_dead &&
		    !(p->flow_active && !impact_ge_in_x(p) ? impact_ge_fence(p) : impact_wait_idle(p))) {
			impact_dma_teardown(p, s);
			continue;
		}
		/* a hung board runs no further transfer */
		p->tbl[s].entries = 0;
		p->tbl[s].owner_id = 0;
	}
}

static int impact_table_reserve(struct impact_device *p, u32 s, u32 n)
{
	struct impact_dma_table *t = &p->tbl[s];
	u32 cap = roundup_pow_of_two(max(n, 1u));
	dma_addr_t dma;
	u32 *v;

	if (cap <= t->capacity)
		return 0;
	v = impact_dma_alloc(p, (size_t)cap * sizeof(u32), &dma);
	if (!v)
		return -ENOMEM;
	if (t->vaddr)
		impact_dma_free(p, (size_t)t->capacity * sizeof(u32), t->vaddr, t->dma);
	t->vaddr = v;
	t->dma = dma;
	t->capacity = cap;
	return 0;
}

/*
 * Install n valid entries of table s: TXBASE, table base, TXMAX, PGBITS =
 * log2 capacity.  Base bit 0 set: the board reads host memory; clear: the
 * board writes it (mgrasDmaUtil direction field, 3D §10.3 [T IP28, S IP30]).
 * PROM microcode: the fbdev form (TXBASE at the port's +4, ready word and
 * waits); IRIX microcode (after GFX_START): mgrasDmaUtil's form.
 */
static int impact_table_load(struct impact_device *p, u32 s, u32 n, bool board_writes)
{
	struct impact_dma_table *t = &p->tbl[s];
	int ret;

	impact_dma_flush(p, t->dma, (size_t)t->capacity * sizeof(u32));
	impact_kport_w32(p, p->flow_active ? 0 : 4, IMP_KP_TXBASE(s));
	/*
	 * IRIX microcode: bit 0 clear, the board both reads and writes the pool
	 * (mgrasCopyPixels' one selector-3 install serves 0xbf and 0xb7 [T]);
	 * IRIX sets it only for read-only pools (PutImage) and never flips it
	 */
	/* libGLcore's command pool (displaylist-call): base | 1 [T] */
	impact_kport_cmd(p, (u64)t->dma | (p->flow_active ? s == IMP_RING_SEL : !board_writes));
	t->board_writes = board_writes;
	/* TXMAX: 1 << PGBITS for selectors 0..2, the page count for 3 and 4 (mgras_dma.o 0x1028 / 0x1094 [S]) */
	impact_kport_cmd(p, imp_cmd(IMP_KP_TXMAX(s), p->flow_active && s <= 2 ? t->capacity : n));
	impact_kport_cmd(p, imp_cmd(IMP_KP_PGBITS(s), ilog2(t->capacity)));
	t->entries = n;
	/* IRIX microcode: mgrasDmaUtil's install ends there, no ready word, no waits [S 0x12b0..0x1320, T] */
	if (p->flow_active)
		return 0;
	/* GIO MgrasInstallTxTbl_Kern: the end word, no ready words or waits [T] */
	if (impact_dma_gio(p)) {
		imp_wr32(p, p->chip->tbl_end, 0);
		return 0;
	}
	impact_trace(p, "table load: wait ready", true);
	ret = impact_wait_fifo_empty(p) ?: impact_wait_dma_ready(p);
	return ret;
}

/*
 * Map the pages of an object into selector sel; one entry per 4 KiB.
 * Called under hw_lock; waits for the board to be idle first.
 */
int impact_dma_install(struct impact_device *p, u32 sel, struct sg_table *sgt,
		       size_t size, u64 owner, bool board_writes)
{
	struct impact_dma_table *t = &p->tbl[sel];
	u32 n = DIV_ROUND_UP(size, IMP_DMA_PAGE_SIZE), k = 0;
	struct scatterlist *sg;
	unsigned int i;
	int ret;

	/* the same object stays installed for both directions under the IRIX microcode */
	if (owner && t->owner_id == owner && t->entries == n &&
	    (p->flow_active || t->board_writes == board_writes))
		return 0;

	/* a GE context: libGLcore's GE fence before the next transfer, X: board idle */
	ret = p->flow_active && !impact_ge_in_x(p) ? impact_ge_fence(p) : impact_wait_idle(p);
	if (ret)
		return ret;
	/* the installed table off the board (flush words) before its entries change, as IRIX's edits */
	if (t->entries)
		impact_dma_teardown(p, sel);
	ret = impact_table_reserve(p, sel, n);
	if (ret)
		return ret;

	for_each_sgtable_dma_sg(sgt, sg, i) {
		dma_addr_t a = sg_dma_address(sg);
		u32 len = sg_dma_len(sg), off;

		for (off = 0; off < len && k < n; off += IMP_DMA_PAGE_SIZE)
			t->vaddr[k++] = (a + off) >> IMP_DMA_PAGE_SHIFT;
	}
	if (k != n)
		return -EINVAL;

	/* TXMAX covers the whole table on selectors 0..2: no stale page in its tail */
	for (; k < t->capacity; k++)
		t->vaddr[k] = t->vaddr[0];
	ret = impact_table_load(p, sel, n, board_writes);
	if (!ret)
		t->owner_id = owner;
	return ret;
}

int impact_kpool_install(struct impact_device *p)
{
	u32 n = p->kpool_size >> IMP_DMA_PAGE_SHIFT, i;
	int ret;

	ret = impact_table_reserve(p, 0, n);
	if (ret)
		return ret;
	for (i = 0; i < p->tbl[0].capacity; i++)
		p->tbl[0].vaddr[i] = (p->kpool_dma >> IMP_DMA_PAGE_SHIFT) + (i < n ? i : 0);
	return impact_table_load(p, 0, n, false);
}

/*
 * Kernel RSS register set-up: a FIFO word, on IP22 a PIO store to the RSS
 * window at 4 * (header bits 18:8) as the IRIX IP22 kernel does it (§7.2.5,
 * 3D §10.4 [S]: 0x112 at 0x7c448, exec 0x445 at 0x7d114).  The caller waits
 * for FIFO space or, for PIO, the level IRIX waits for.
 */
void impact_rss_set(struct impact_device *p, u32 hdr, u32 v)
{
	if (p->rss_pio)
		imp_wr32(p, p->chip->rss + 4 * ((hdr >> 8) & 0x7ff), v);
	else
		impact_fifo_cmd(p, imp_cmd(hdr, v));
}

/* fbdev impact_initvc3: VC3 reg 0x1d = 1, at probe and unload only (a mode set keeps the cursor) */
void impact_vc3_cursor_reset(struct impact_device *p)
{
	p->cursor_ctl = 1;
	imp_wr32(p, p->chip->vc3 + IMP_VC3_INDEXDATA, 0x1d000100);
}

/*
 * fbdev impact_inithq/initrss/initxmap: the PROM state the 2D paths rely on;
 * DID 0's mode is the one in use (fbdev 0x7a4 = screen_mode by default, C8
 * and 12/15-bit scanout keep theirs through a mode set, 0 keeps the PROM's).
 */
void impact_rss_init(struct impact_device *p)
{
	const struct impact_chip *c = p->chip;
	int i;

	/* the FIFO parameters are MgrasInitHQ's: not rewritten under the IRIX microcode */
	for (i = 0; i < 6 && !p->flow_active; i++)
		imp_wr32(p, c->fifo_reg[i], i ? c->fifo_val[i] : p->cfifo_hw);

	impact_wait_fifo(p, 16);
	impact_fifo_cmd(p, IMP_WRITERSS(RSS_COLORMASKLSBSA, 0xffffff));
	impact_fifo_cmd(p, IMP_WRITERSS(RSS_COLORMASKLSBSB, 0xffffff));
	impact_fifo_cmd(p, IMP_WRITERSS(RSS_COLORMASKMSBS, 0));
	impact_fifo_cmd(p, IMP_WRITERSS(RSS_XFRMASKLO, 0xffffff));
	impact_fifo_cmd(p, IMP_WRITERSS(RSS_XFRMASKHI, 0xffffff));
	impact_fifo_cmd(p, IMP_WRITERSS(RSS_DRBPOINTERS, p->drb_draw));
	impact_fifo_cmd(p, IMP_WRITERSS(RSS_CONFIG, 0xcac));
	impact_fifo_cmd(p, IMP_WRITERSS(RSS_XYWIN, (u32)(p->height - 1) << 16));

	imp_wr8(p, c->xmap + IMP_XMAP_PP1SELECT, 0x01);
	if (p->did0_mode)
		impact_xmap_write(p, 0x00, IMP_XMAP_MAIN_MODE, p->did0_mode);
}

/*
 * GIO MgrasInitDMA [T IP28, S IP22]: tables 4..0 each after CFIFO level 0:
 * TXBASE, 9, TXMAX 0, PGBITS 0; then level 0, PGSIZE 0, STACKPTR 0, 0x50900.
 */
static int impact_dma_reset_gio(struct impact_device *p)
{
	int s, ret;

	for (s = IMP_MAX_POOLS - 1; s >= 0; s--) {
		ret = impact_wait_fifo_empty(p);
		if (ret)
			return ret;
		impact_kport_w32(p, 4, IMP_KP_TXBASE(s));
		impact_kport_cmd(p, 9);
		impact_kport_cmd(p, imp_cmd(IMP_KP_TXMAX(s), 0));
		impact_kport_cmd(p, imp_cmd(IMP_KP_PGBITS(s), 0));
		p->tbl[s].entries = 0;
		p->tbl[s].owner_id = 0;
	}
	ret = impact_wait_fifo_empty(p);
	if (ret)
		return ret;
	impact_kport_cmd(p, imp_cmd(IMP_KP_PGSIZE, 0));
	impact_kport_cmd(p, imp_cmd(IMP_KP_STACKPTR, 0));
	imp_wr32(p, p->chip->tbl_end, 0);
	return 0;
}

/* fbdev impact_initdma (its table count: 5 on Octane, 4 on Indigo2) */
static int impact_dma_reset(struct impact_device *p)
{
	u32 s;
	int i, ret;

	if (impact_dma_gio(p))
		return impact_dma_reset_gio(p);
	for (s = 0; s < p->chip->pools; s++) {
		impact_trace(p, "dma reset: detach", true);
		ret = impact_detach_init(p, s);
		if (ret)
			return ret;
		p->tbl[s].entries = 0;
		p->tbl[s].owner_id = 0;
	}

	ret = impact_wait_fifo_empty(p);
	if (ret)
		return ret;
	impact_kport_cmd(p, imp_cmd(IMP_KP_PGSIZE, 0));
	impact_kport_cmd(p, imp_cmd(IMP_KP_STACKPTR, 0));
	if (p->chip->kp_484)
		impact_kport_cmd(p, imp_cmd(IMP_KP_484A, 0x00180000));
	impact_trace(p, "dma reset: ready words", true);
	for (i = 0; i < 5; i++)
		impact_kport_w32(p, 0, IMP_HQ_DMA_READY);
	impact_trace(p, "dma reset: 0x409xx words", true);
	if (p->chip->xio) {
		imp_wr32(p, IMP4_HEART_40918, 0x00680000);
		imp_wr32(p, IMP4_HEART_40920, 0x80280000);
		imp_wr32(p, IMP4_HEART_40928, 0x00000000);
	}
	return 0;
}

/* MgrasInitDMA emptied every translation table */
void impact_dma_forget(struct impact_device *p)
{
	u32 s;

	p->ring_pending = false;

	for (s = 0; s < IMP_MAX_POOLS; s++) {
		p->tbl[s].entries = 0;
		p->tbl[s].owner_id = 0;
	}
}

/*
 * MgrasInitDMA on IP30 as traced after a reset (mgrasInitBoard [T]): tables
 * 4..0 each after CFIFO level 0: TXBASE (32-bit at the port's +0), 9, TXMAX
 * 0, PGBITS 0, 0x84b + s 0x80000; then PGSIZE, STACKPTR, 0x484a 0x180000,
 * five 0x000e0100, 0x40918/0x40920/0x40928.  No ready or idle waits.
 */
void impact_dma_reset_irix(struct impact_device *p)
{
	ktime_t end;
	int s;

	for (s = IMP_MAX_POOLS - 1; s >= -1; s--) {
		end = ktime_add_ms(ktime_get(), 100);
		while ((imp_rd32(p, p->chip->fifostatus) & p->chip->cnt_mask) &&
		       !ktime_after(ktime_get(), end))
			cpu_relax();
		if (s < 0)
			break;
		impact_kport_w32(p, 0, IMP_KP_TXBASE(s));
		impact_kport_cmd(p, 9);
		impact_kport_cmd(p, imp_cmd(IMP_KP_TXMAX(s), 0));
		impact_kport_cmd(p, imp_cmd(IMP_KP_PGBITS(s), 0));
		impact_kport_cmd(p, imp_cmd(IMP_KP_484B(s), 0x00080000));
	}
	impact_dma_forget(p);
	impact_kport_cmd(p, imp_cmd(IMP_KP_PGSIZE, 0));
	impact_kport_cmd(p, imp_cmd(IMP_KP_STACKPTR, 0));
	impact_kport_cmd(p, imp_cmd(IMP_KP_484A, 0x00180000));
	for (s = 0; s < 5; s++)
		impact_kport_w32(p, 0, IMP_HQ_DMA_READY);
	imp_wr32(p, IMP4_HEART_40918, 0x00680000);
	imp_wr32(p, IMP4_HEART_40920, 0x80280000);
	imp_wr32(p, IMP4_HEART_40928, 0x00000000);
}

/* probe: MgrasInitDMA unless the IRIX table ran it, then the kernel pool table; hw_lock held */
int impact_dma_restart(struct impact_device *p)
{
	/* after a board reset IRIX's words, without the fbdev waits (they read RE status); none again after the table's */
	if (p->was_reset && p->chip->xio) {
		if (!p->board_irix)
			impact_dma_reset_irix(p);
		return impact_kpool_install(p);
	}
	return impact_dma_reset(p) ?: impact_kpool_install(p);
}

/* the pool on selector 4 while a render client submits (tables need its context in, mgrasDmaUtil [S]) */
int impact_ring_attach(struct impact_device *p)
{
	struct impact_dma_table *t = &p->tbl[IMP_RING_SEL];
	u32 n = (p->ring_size + p->list_size) >> IMP_DMA_PAGE_SHIFT, i;
	int ret;

	if (!p->ring)
		return -ENODEV;
	if (t->owner_id == IMP_RING_OWNER && t->entries == n)
		return 0;
	ret = !impact_ge_in_x(p) ? impact_ge_fence(p) : impact_wait_idle(p);
	if (ret)
		return ret;
	p->ring_pending = false;
	if (t->entries)
		impact_dma_teardown(p, IMP_RING_SEL);
	ret = impact_table_reserve(p, IMP_RING_SEL, n);
	if (ret)
		return ret;
	for (i = 0; i < t->capacity; i++)
		t->vaddr[i] = (p->ring_dma >> IMP_DMA_PAGE_SHIFT) + (i < n ? i : 0);
	ret = impact_table_load(p, IMP_RING_SEL, n, false);
	if (ret)
		return ret;
	t->owner_id = IMP_RING_OWNER;
	p->ring_head = 0;
	return 0;
}

/* CPU writes of pool bytes [off, off + bytes) before the board reads them */
void impact_ring_flush(struct impact_device *p, u32 off, u32 bytes)
{
	impact_dma_flush(p, p->ring_dma + off, bytes);
	wmb();
}

/* a segment executed from the FIFO: the pool is read until the next barrier */
void impact_ring_mark(struct impact_device *p, u32 words)
{
	p->ring_pending = p->ring_order = true;
	if (impact_fifo_stats_on) {
		impact_fs.segs++;
		impact_fs.seg_words += words;
	}
}

/* __glMgrDLDMASync (0x0d96f2d8 [S, T]): 0x000e0100, then 0x20200 & 0xf == 0; hw_lock held */
int impact_ring_sync(struct impact_device *p)
{
	int ret;

	if (!p->ring_pending)
		return 0;
	ret = impact_wait_fifo(p, 2);
	if (ret)
		return ret;
	impact_fifo_w32(p, 0, IMP_HQ_DMA_READY);
	ret = impact_wait_reg(p, p->chip->dmabusy, 0xf, 0, "command DMA");
	if (!ret)
		p->ring_pending = p->ring_order = false;
	return ret;
}

/*
 * One final segment as __glMgrSegToPool mode 0 (3D §5.11 [S, T]): 0x00083904 0,
 * the n token words, 0x000e0100 filler up to 32 words; in a power-of-two block
 * of its own size (inside one 4 KiB page), executed by 0x00080c08 {byte offset,
 * words}.  The pool is reused only after the barrier.
 */
int impact_ring_exec(struct impact_device *p, const u32 *w, u32 n)
{
	u32 len = 2 + n + (n < 30 ? 30 - n : 0), blk, off, i;
	u32 *d;
	int ret;

	if (WARN_ON_ONCE(!n || n > IMPACT_SEG_MAX))
		return -EINVAL;
	blk = roundup_pow_of_two(len) * 4;
	off = ALIGN(p->ring_head, blk);
	if (off + blk > p->ring_size) {
		ret = impact_ring_sync(p);
		if (ret)
			return ret;
		off = 0;
		if (impact_fifo_stats_on)
			impact_fs.wraps++;
	}
	d = p->ring + off / 4;
	d[0] = IMP_HQ_DL_LAST;
	d[1] = 0;
	memcpy(d + 2, w, n * sizeof(u32));
	for (i = 2 + n; i < len; i++)
		d[i] = IMP_HQ_DMA_READY;
	impact_dma_flush(p, p->ring_dma + off, len * sizeof(u32));
	p->ring_head = off + blk;
	/* the pool words reach memory before the HQ reads them */
	wmb();
	ret = impact_wait_fifo(p, 4);
	if (ret)
		return ret;
	impact_fifo_w32(p, 0, IMP_HQ_DL_EXEC);
	impact_fifo_w32(p, 0, off);
	impact_fifo_w32(p, 0, len);
	p->ring_pending = p->ring_order = true;
	if (impact_fifo_stats_on) {
		impact_fs.segs++;
		impact_fs.seg_words += n;
	}
	return 0;
}

int impact_dma_init(struct impact_device *p)
{
	int ret;

	p->dma_flag_ok = dma_flag && p->chip->flags;
	p->kpool_size = clamp(kpool_kb, 16u, 4096u) * 1024;
	impact_trace(p, "dma: kpool alloc", false);
	p->kpool = impact_dma_alloc(p, p->kpool_size, &p->kpool_dma);
	if (!p->kpool)
		return -ENOMEM;
	impact_cmd_dma_min = clamp(impact_cmd_dma_min, 32u, (u32)IMPACT_SEG_MAX);
	if (impact_cmd_dma && p->chip->xio && p->chip->pools > IMP_RING_SEL) {
		p->ring_size = clamp(cmd_dma_kb, 16u, 8192u) * 1024 & ~(IMP_DMA_PAGE_SIZE - 1);
		p->list_size = min(cmd_dma_list_kb, 8192u) * 1024 & ~(IMP_DMA_PAGE_SIZE - 1);
		p->ring = impact_dma_alloc(p, p->ring_size + p->list_size, &p->ring_dma);
		if (!p->ring) {
			drm_warn(&p->drm, "cmd_dma: no %u KiB command pool, PIO only\n",
				 (p->ring_size + p->list_size) >> 10);
			p->list_size = 0;
		} else if (p->list_size) {
			drm_mm_init(&p->list_mm, p->ring_size, p->list_size);
		}
	}

	impact_hw_lock(p);
	impact_trace(p, "dma: reset", true);
	ret = impact_dma_restart(p);
	impact_trace(p, "dma: kpool installed", true);
	impact_hw_unlock(p);
	return ret;
}

void impact_dma_fini(struct impact_device *p)
{
	u32 s;

	flush_work(&p->zombie_work);
	impact_hw_lock(p);
	if (!p->board_dead && !impact_wait_idle(p))
		for (s = 0; s < IMP_MAX_POOLS; s++)
			if (p->tbl[s].entries)
				impact_dma_teardown(p, s);
	impact_wait_fifo_empty(p);
	impact_hw_unlock(p);

	for (s = 0; s < IMP_MAX_POOLS; s++)
		if (p->tbl[s].vaddr)
			impact_dma_free(p, (size_t)p->tbl[s].capacity * sizeof(u32),
					p->tbl[s].vaddr, p->tbl[s].dma);
	if (p->kpool)
		impact_dma_free(p, p->kpool_size, p->kpool, p->kpool_dma);
	if (p->ring && p->list_size)
		drm_mm_takedown(&p->list_mm);
	if (p->ring)
		impact_dma_free(p, p->ring_size + p->list_size, p->ring, p->ring_dma);
}

/* Host->board DMA completion: clear the bit-16 flag before the start, poll after (NOTES) */
void impact_dma_flag_clear(struct impact_device *p)
{
	if (p->dma_flag_ok)
		imp_wr32(p, p->chip->flags_clr, 0x10000);
}

/*
 * libGLcore's GE fence at the start of glTexImage2D (HQ4 [T]): flag bit 17
 * cleared, GE token 0xa20c {3, 0, 0}, 0x20010 bit 17 set by the GE, then
 * 0x28004 read; the GE has finished its earlier work, the board need not be
 * idle (a texture load leaves status bit 1 clear).
 */
void impact_ge_fence_clear(struct impact_device *p)
{
	imp_wr32(p, p->chip->flags_clr, 0x20000);
}

int impact_ge_fence_wait(struct impact_device *p)
{
	return impact_ge_answer(p, NULL);
}

/* flag bit 17 set by the GE, then its answer at 0x28004 (__Mgr_ReturnMode [T]) */
int impact_ge_answer(struct impact_device *p, u32 *v)
{
	int ret = impact_wait_reg(p, p->chip->flags, 0x20000, 0x20000, "GE fence");
	u32 a;

	if (!ret) {
		a = imp_rd32(p, IMP4_GE_DIAG1);
		if (v)
			*v = a;
	}
	return ret;
}

int impact_ge_fence(struct impact_device *p)
{
	const u64 w[2] = { (u64)0x0000a20c << 32 | 3, 0 };
	int ret;

	impact_ge_fence_clear(p);
	ret = impact_fifo_write(p, w, 2);
	return ret ?: impact_ge_fence_wait(p);
}

int impact_dma_flag_wait(struct impact_device *p)
{
	ktime_t end;

	if (!p->dma_flag_ok)
		return 0;
	end = ktime_add_ms(ktime_get(), 100);
	while (!(imp_rd32(p, p->chip->flags) & 0x10000)) {
		if (ktime_after(ktime_get(), end)) {
			drm_warn(&p->drm, "DMA done flag 0x%x bit 16 not set, using idle waits only\n",
				 p->chip->flags);
			p->dma_flag_ok = false;
			break;
		}
		cpu_relax();
	}
	return 0;
}

static void impact_conv_row(u32 *dst, const void *src, u32 w, u32 format)
{
	const __le32 *sl = src;
	const __be32 *sb = src;
	__be32 *d = (__be32 *)dst;
	u32 i, v;

	if (format == DRM_FORMAT_RGBX8888) {
		memcpy(dst, src, w * 4);
		return;
	}
	/* 0x00RRGGBB -> board word 0x00BBGGRR (red in the low byte, fbdev/X 0.3 layout) */
	for (i = 0; i < w; i++) {
		v = format == DRM_FORMAT_BGRX8888 ? be32_to_cpu(sb[i]) : le32_to_cpu(sl[i]);
		d[i] = cpu_to_be32(((v & 0xff) << 16) | (v & 0xff00) | ((v >> 16) & 0xff));
	}
}

/*
 * IRIX microcode (after GFX_START): IRIX X's TrueColor-24 host->RSS DMA
 * write, mgrasDrawPixels (xscene-v200013-tc24 putimage-z-128x64 [T]): RSS
 * set-up, PIXELFORMAT 0x600, PIXCMD 3, FILLMODE 0x11400000, SCANWIDTH and
 * DMATYPE 0xc, XFRMODE / XFRSIZE / XFRCOUNTERS, GLINE 1, IR_ALIAS! 0x18,
 * XFRCONTROL 1, the unit 0x08 page set-up, 0x20018 = 0x10000, 0x00080b04
 * {selector word, 0x000e0400}, 0x20010 bit 16, then the restores.  The
 * kernel pool is selector 0 (IRIX's X scratch selector, 0xb1); its
 * CONFIG / XYWIN, written by X's window validation, come first.  Rows at a
 * pitch of 8 bytes (mgrasDrawImage24 bounces others +0x184..0x1a4), XFRMODE
 * 16:14 = row end pad to 8 (mgrasDrawPixels +0x31c..0x3f8 [S]).
 */
static int impact_upload_chunk_irix(struct impact_device *p, int x, int y, int w, int h, u32 pitch)
{
	u32 bpr = w * 4, i;
	u64 cmd[40];
	int n = 0, ret;

	cmd[n++] = IMP_WRITERSS(RSS_CONFIG, 0xcac);
	cmd[n++] = IMP_WRITERSS(RSS_XYWIN, (u32)(p->height - 1) << 16);
	/* window size as mgrasInitHW: X's context switch-in leaves it 0, block transfers clip to it */
	cmd[n++] = IMP_WRITERSS(RSS_WINSIZEX, p->width - 1);
	cmd[n++] = IMP_WRITERSS(RSS_WINSIZEY, p->height - 1);
	cmd[n++] = IMP_WRITERSS(RSS_PP1FILLMODE, 0x0c006204);
	cmd[n++] = IMP_WRITERSS(RSS_COLORMASKLSBSA, 0x00ffffff);
	cmd[n++] = IMP_WRITERSS(RSS_COLORMASKLSBSB, 0x00ffffff);
	cmd[n++] = IMP_WRITERSS(RSS_COLORMASKMSBS, 0);
	cmd[n++] = IMP_WRITERSS(RSS_PACKEDCOLOR, 0);
	cmd[n++] = IMP_WRITERSS(RSS_DRBPOINTERS, p->drb_draw);
	cmd[n++] = IMP_WRITERSS(RSS_BLOCKXYSTARTI, IMP_XY(x, y));
	cmd[n++] = IMP_WRITERSS(RSS_BLOCKXYENDI, IMP_XY(x + w - 1, y + h - 1));
	cmd[n++] = imp_cmd(IMP_HQ_PIXELFORMAT, 0x600);
	cmd[n++] = IMP_WRITERSS(RSS_PIXCMD, 3);
	cmd[n++] = IMP_WRITERSS(RSS_FILLMODE, 0x11400000);
	cmd[n++] = imp_cmd(IMP_HQ_SCANWIDTH, bpr);
	cmd[n++] = imp_cmd(IMP_HQ_DMATYPE, 0x0c);
	cmd[n++] = IMP_WRITERSS(RSS_XFRMODE, 0x00080 | ((8 - bpr % 8) % 8) << 14);
	cmd[n++] = IMP_WRITERSS(RSS_XFRSIZE, IMP_XY(h, w));
	cmd[n++] = IMP_WRITERSS(RSS_XFRCOUNTERS, IMP_XY(h, w));
	cmd[n++] = IMP_WRITERSS(RSS_GLINE_XSTARTF, 1);
	cmd[n++] = IMP_EXECRSS(RSS_IR_ALIAS, 0x18);
	ret = impact_fifo_write(p, cmd, n);
	if (ret)
		return ret;
	n = 0;
	/* mgrasDrawPixels +0x438 [S]: 33 ALPHA writes after a readback */
	if (!p->alpha_primed) {
		for (i = 0; i < 33; i++)
			cmd[n++] = IMP_WRITERSS(RSS_ALPHA, 0);
		ret = impact_fifo_write(p, cmd, n);
		if (ret)
			return ret;
		n = 0;
		p->alpha_primed = true;
	}
	cmd[n++] = IMP_WRITERSS(RSS_XFRCONTROL, 1);
	cmd[n++] = imp_cmd(IMP_HQ_PG_LIST_0, 0x80000000);
	cmd[n++] = imp_cmd(IMP_HQ_PG_WIDTH, pitch);
	cmd[n++] = imp_cmd(IMP_HQ_PG_OFFSET, 0);
	cmd[n++] = imp_cmd(IMP_HQ_PG_STARTADDR, 0);
	cmd[n++] = imp_cmd(IMP_HQ_PG_LINECNT, h);
	cmd[n++] = imp_cmd(IMP_HQ_PG_WIDTHA, bpr);
	ret = impact_fifo_write(p, cmd, n);
	if (ret)
		return ret;

	impact_dma_flag_clear(p);
	ret = impact_wait_fifo(p, 4);
	if (ret)
		return ret;
	impact_fifo_w32(p, 0, IMP_HQ_DMACTRL);
	impact_fifo_cmd(p, (u64)IMP_DMACTRL_TO_RSS(0) << 32 | IMP_HQ_DMA_START);
	ret = impact_dma_flag_wait(p);
	if (!ret && !p->dma_flag_ok)
		ret = impact_wait_dma_done(p);
	if (ret)
		return ret;

	n = 0;
	cmd[n++] = IMP_WRITERSS(RSS_GLINE_XSTARTF, 0);
	cmd[n++] = IMP_WRITERSS(RSS_RE_TOGGLECNTX, 0);
	cmd[n++] = IMP_WRITERSS(RSS_XFRCOUNTERS, 0);
	cmd[n++] = IMP_WRITERSS(RSS_PIXCMD, 0);
	cmd[n++] = imp_cmd(IMP_HQ_PIXELFORMAT, 0xe00);
	cmd[n++] = IMP_WRITERSS(0x14f, 0);
	return impact_fifo_write(p, cmd, n);
}

/* xf86-video-impact 0.3.0 ImpactRefreshBoxDMA (hardware proven) for one chunk */
static int impact_upload_chunk(struct impact_device *p, int x, int y, int w, int h)
{
	u32 bpr = w * 4;
	u64 cmd[48];
	int n = 0, i, ret;

	cmd[n++] = IMP_WRITERSS(RSS_CONFIG, 0xcac);
	cmd[n++] = IMP_WRITERSS(RSS_XYWIN, (u32)(p->height - 1) << 16);
	cmd[n++] = IMP_WRITERSS(RSS_PP1FILLMODE, p->chip->pp1_upload |
				IMP_LO_COPY << 26);
	cmd[n++] = IMP_WRITERSS(RSS_COLORMASKLSBSA, 0xffffffff);
	cmd[n++] = IMP_WRITERSS(RSS_COLORMASKLSBSB, 0xffffffff);
	cmd[n++] = IMP_WRITERSS(RSS_COLORMASKMSBS, 0xffff);
	cmd[n++] = IMP_WRITERSS(RSS_XFRMASKLO, 0xffffffff);
	cmd[n++] = IMP_WRITERSS(RSS_XFRMASKHI, 0xffffffff);
	cmd[n++] = IMP_WRITERSS(RSS_PACKEDCOLOR, 0);
	cmd[n++] = IMP_WRITERSS(RSS_RED, 0);
	cmd[n++] = IMP_WRITERSS(RSS_DRBPOINTERS, p->drb_draw);
	cmd[n++] = IMP_WRITERSS(RSS_BLOCKXYSTARTI, IMP_XY(x, y));
	cmd[n++] = IMP_WRITERSS(RSS_BLOCKXYENDI, IMP_XY(x + w - 1, y + h - 1));
	cmd[n++] = IMP_WRITERSS(RSS_FILLMODE, 0x01400000);
	cmd[n++] = IMP_WRITERSS(RSS_XFRMODE, 0x00080);
	cmd[n++] = imp_cmd(IMP_HQ_PIXELFORMAT, 0x600);
	cmd[n++] = imp_cmd(IMP_HQ_SCANWIDTH, bpr);
	cmd[n++] = imp_cmd(IMP_HQ_DMATYPE, 0x0c);
	cmd[n++] = IMP_WRITERSS(RSS_PIXCMD, 3);
	cmd[n++] = IMP_WRITERSS(RSS_XFRSIZE, IMP_XY(h, w));
	cmd[n++] = IMP_WRITERSS(RSS_XFRCOUNTERS, IMP_XY(h, w));
	cmd[n++] = IMP_WRITERSS(RSS_GLINE_XSTARTF, 1);
	cmd[n++] = IMP_EXECRSS(RSS_IR_ALIAS, 0x18);
	ret = impact_fifo_write(p, cmd, n);
	if (ret)
		return ret;

	/* 33 ALPHA writes before the first host->RSS transfer (X §5 [T]) */
	if (p->chip->alpha_preload) {
		ret = impact_wait_fifo(p, 2 * 33);
		if (ret)
			return ret;
		for (i = 0; i < 33; i++)
			impact_fifo_cmd(p, IMP_WRITERSS(RSS_ALPHA, 0));
	}

	n = 0;
	cmd[n++] = IMP_WRITERSS(RSS_XFRCONTROL, 1);
	cmd[n++] = imp_cmd(IMP_HQ_PG_LIST_0, 0x80000000);
	cmd[n++] = imp_cmd(IMP_HQ_PG_WIDTH, bpr);
	cmd[n++] = imp_cmd(IMP_HQ_PG_OFFSET, 0);
	cmd[n++] = imp_cmd(IMP_HQ_PG_STARTADDR, 0);
	cmd[n++] = imp_cmd(IMP_HQ_PG_LINECNT, h);
	cmd[n++] = imp_cmd(IMP_HQ_PG_WIDTHA, bpr);
	ret = impact_fifo_write(p, cmd, n);
	if (ret)
		return ret;

	impact_dma_flag_clear(p);
	impact_fifo_cmd(p, imp_cmd(IMP_HQ_DMACTRL, IMP_DMACTRL_TO_RSS(0)));
	impact_fifo_w32(p, 4, IMP_HQ_DMA_START);
	ret = impact_dma_flag_wait(p) ?: impact_wait_dma_done(p);
	if (ret)
		return ret;

	n = 0;
	cmd[n++] = IMP_WRITERSS(RSS_GLINE_XSTARTF, 0);
	cmd[n++] = IMP_WRITERSS(RSS_RE_TOGGLECNTX, 0);
	cmd[n++] = IMP_WRITERSS(RSS_XFRCOUNTERS, 0);
	cmd[n++] = IMP_WRITERSS(RSS_PIXCMD, 0);
	cmd[n++] = imp_cmd(IMP_HQ_PIXELFORMAT, 0xe00);
	return impact_fifo_write(p, cmd, n);
}

/*
 * Copy a rectangle of 32-bit pixels from kernel memory to the displayed
 * frame buffer through the selector-0 bounce pool.  Called under hw_lock.
 */
int impact_upload_rect(struct impact_device *p, const void *src, u32 pitch,
		       u32 cpp, u32 format, int x, int y, int w, int h)
{
	u32 rows, r, pitch8;
	int ret;

	if (cpp != 4 || w <= 0 || h <= 0)
		return 0;
	impact_hw_recover(p);
	/* the IRIX microcode's DMA takes 8-byte aligned row starts only */
	pitch8 = p->flow_active ? ALIGN(w * 4, 8) : w * 4;
	rows = p->kpool_size / pitch8;
	if (!rows)
		return -EINVAL;
	ret = impact_ge_x_ctx(p);
	if (ret)
		return ret;

	while (h > 0) {
		u32 n = min_t(u32, rows, h);

		ret = impact_wait_dma_done(p);
		if (ret)
			return ret;
		for (r = 0; r < n; r++)
			impact_conv_row(p->kpool + r * pitch8, src + (size_t)r * pitch, w, format);
		impact_dma_flush(p, p->kpool_dma, (size_t)n * pitch8);

		ret = p->flow_active ? impact_upload_chunk_irix(p, x, y, w, n, pitch8) :
				       impact_upload_chunk(p, x, y, w, n);
		if (ret)
			return ret;
		src += (size_t)n * pitch;
		y += n;
		h -= n;
	}
	return 0;
}
