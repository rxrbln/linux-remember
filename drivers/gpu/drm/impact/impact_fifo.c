// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT command FIFO, flow control, idle waits and fences.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/preempt.h>
#include <linux/ktime.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/sysfs.h>

#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_print.h>

#include "impact_drv.h"

struct impact_bc impact_bc[IMPACT_BC_CPUS];

static bool idle_poll_locked = true;
module_param(idle_poll_locked, bool, 0444);
MODULE_PARM_DESC(idle_poll_locked, "Fence idle poll from a work item under hw_lock, never between the FIFO, DMA or DCB accesses of a submission or mode change on another CPU (default on)");

#define IMPACT_POLL_TIMEOUT_US		200000
#define IMPACT_IDLE_POLL_NS		(100 * NSEC_PER_USEC)
/* IRIX's RSS idle bound (display ref §6.3 [S]) */
#define IMPACT_IDLE_LIMIT_NS		(3 * NSEC_PER_SEC)
#define IMPACT_FIFO_BATCH		16

void impact_hw_fault(struct impact_device *p, const char *what)
{
	if (!p->hung)
		drm_err(&p->drm, "board does not respond: %s (status %08x fifo %08x dma %08x)\n",
			what, imp_rd32(p, p->chip->status), imp_rd32(p, p->chip->fifostatus),
			imp_rd32(p, p->chip->dmabusy));
	p->hung = true;
}

static int imp_poll_us(struct impact_device *p, u32 off, u32 mask, u32 want, u32 us,
		       const char *what)
{
	ktime_t end = ktime_add_us(ktime_get(), us);
	unsigned int n = 0;

	if (p->hung)
		return -EIO;
	for (;;) {
		if ((imp_rd32(p, off) & mask) == want)
			return 0;
		if (!(++n & 0xff) && ktime_after(ktime_get(), end))
			break;
		cpu_relax();
	}
	impact_hw_fault(p, what);
	return -ETIMEDOUT;
}

static int imp_poll(struct impact_device *p, u32 off, u32 mask, u32 want, const char *what)
{
	return imp_poll_us(p, off, mask, want, IMPACT_POLL_TIMEOUT_US, what);
}

/* IRIX WAIT_FOR_READDMA: 0x20200 & 0x1eff == 0, here bounded at 3 s (X §0, 3D §10.5) */
int impact_wait_read_dma(struct impact_device *p)
{
	return imp_poll_us(p, p->chip->dmabusy, 0x1eff, 0, 3 * USEC_PER_SEC, "read DMA idle");
}

int impact_wait_reg(struct impact_device *p, u32 off, u32 mask, u32 want, const char *what)
{
	return imp_poll(p, off, mask, want, what);
}

/*
 * hw_lock for a writer: another file's open hold (IMPACT_SUBMIT_HOLD up to
 * its next submission) runs as one unit, without other contexts' streams
 * between (on VPro an X fill inside a pixel transfer hung the board,
 * odyssey f7a448766b33).  file NULL: kernel work.  A hold open for 2 s is
 * broken.
 */
void impact_board_lock(struct impact_device *p, struct drm_file *file)
{
	long t;

	mutex_lock(&p->hw_lock);
	while (p->pix_hold && p->pix_hold != file && !p->board_dead) {
		mutex_unlock(&p->hw_lock);
		t = wait_event_timeout(p->fence_wq, !READ_ONCE(p->pix_hold), 2 * HZ);
		mutex_lock(&p->hw_lock);
		if (!t && p->pix_hold && p->pix_hold != file) {
			drm_err_ratelimited(&p->drm, "board hold of a client open for 2 s: released\n");
			p->pix_hold = NULL;
		}
	}
}

/* the holder's unit is closed (or its file gone): the others continue; hw_lock held */
void impact_hold_release(struct impact_device *p, struct drm_file *file)
{
	if (p->pix_hold == file) {
		p->pix_hold = NULL;
		wake_up_all(&p->fence_wq);
	}
}

/*
 * A board that stopped answering stays hung by default: every later
 * submission went on writing into its FIFO until a store stalled the
 * XIO bus and the machine locked (2026-11-08 read DMA stalls).
 */
static bool hw_recover;
module_param(hw_recover, bool, 0644);
MODULE_PARM_DESC(hw_recover, "Use a hung board again once it reads idle (default off: hung until reload)");

/* a transient timeout marked the board hung: with hw_recover usable again once idle; hw_lock held */
void impact_hw_recover(struct impact_device *p)
{
	if (hw_recover && p->hung && !p->board_dead && impact_is_idle(p))
		p->hung = false;
}

/* diagnostic: a polling ceiling below the FIFO depth (0x47: the HQ4 table's 0x40000) */
static unsigned int fifo_ceiling;
module_param(fifo_ceiling, uint, 0644);
MODULE_PARM_DESC(fifo_ceiling, "Diagnostic: CFIFO level the submission polling fills to at most, below the FIFO depth (0: the depth) (default 0)");

static u32 impact_fifo_max(const struct impact_chip *c)
{
	u32 m = READ_ONCE(fifo_ceiling);

	return m && m < c->cfifo_max ? m : c->cfifo_max;
}

int impact_wait_fifo(struct impact_device *p, u32 slots)
{
	const struct impact_chip *c = p->chip;
	ktime_t end = ktime_add_us(ktime_get(), IMPACT_POLL_TIMEOUT_US);
	u32 max = impact_fifo_max(c);
	unsigned int n = 0;

	if (p->hung)
		return -EIO;
	/* more than the FIFO holds: wait for it to drain completely */
	slots = min(slots, max);
	while ((imp_rd32(p, c->fifostatus) & c->cnt_mask) > max - slots) {
		if (!(++n & 0xff) && ktime_after(ktime_get(), end)) {
			impact_hw_fault(p, "FIFO space");
			return -ETIMEDOUT;
		}
		cpu_relax();
	}
	return 0;
}

static bool fifo_lowater;
module_param(fifo_lowater, bool, 0644);
MODULE_PARM_DESC(fifo_lowater, "Submissions wait for FIFO space as IRIX's MgrasFlushHQ3: 1 ms of polling, then asleep until the HQ4 low-water interrupt (Octane with irq=1) (default off: polling)");

/* MgrasFlushHQ3Poll, level mode [S]: CFIFO level <= level, 1000 x 1 us */
static bool impact_fifo_poll_level(struct impact_device *p, u32 level)
{
	const struct impact_chip *c = p->chip;
	int i;

	for (i = 0; i < 1000; i++) {
		if ((imp_rd32(p, c->fifostatus) & c->cnt_mask) <= level)
			return true;
		udelay(1);
	}
	return (imp_rd32(p, c->fifostatus) & c->cnt_mask) <= level;
}

/*
 * MgrasFlushHQ3 (mgras.o 0xbc [S]): after the short poll the low-water level
 * B+0x40008 = level + 1, the enable 0x11050 bit 4 on and bit 3 off (0x11058 =
 * changed bits, then 0x11050), asleep until mgras_hq4_lowater_intr; 0x40008 =
 * 0x14 again and up to five short polls.  Process context, hw_lock held.
 */
int impact_wait_fifo_sleep(struct impact_device *p, u32 slots)
{
	const struct impact_chip *c = p->chip;
	u32 level, v, at;
	unsigned long flags;
	long left;
	int i;

	if (p->hung)
		return -EIO;
	level = impact_fifo_max(c) - min(slots, impact_fifo_max(c));
	if (!fifo_lowater || !c->xio || !p->irq_ok)
		return impact_wait_fifo(p, slots);
	if (impact_fifo_poll_level(p, level))
		return 0;
	spin_lock_irqsave(&p->lowater_lock, flags);
	p->lowater_hit = false;
	imp_wr32(p, IMP4_FIFO_LOWATER, level + 1);
	v = imp_rd32(p, IMP4_HQ_FC_ENABLE);
	at = (v & ~0x8u) | IMP4_HQ_LOWATER;
	imp_wr32(p, IMP4_HQ_FC_DISABLE, at ^ v);
	imp_wr32(p, IMP4_HQ_FC_ENABLE, at);
	spin_unlock_irqrestore(&p->lowater_lock, flags);
	/* mgras_fifotimer: itimeout of 100 ticks */
	left = wait_event_timeout(p->lowater_wq, READ_ONCE(p->lowater_hit) || p->hung, HZ);
	if (!left) {
		imp_wr32(p, IMP4_HQ_FC_DISABLE, IMP4_HQ_LOWATER);
		imp_wr32(p, IMP4_FIFO_LOWATER, 0x14);
		impact_hw_fault(p, "FIFO low water");
		return -ETIMEDOUT;
	}
	imp_wr32(p, IMP4_FIFO_LOWATER, 0x14);
	for (i = 0; i < 5; i++)
		if (impact_fifo_poll_level(p, level))
			return 0;
	return impact_wait_fifo(p, slots);
}

/* mgras_hq4_lowater_intr (mgras.o 0x7948 [S]): status and enable bit 4, then disable, wake the writer */
bool impact_fifo_lowater_irq(struct impact_device *p)
{
	bool hit;

	if (!fifo_lowater)
		return false;
	spin_lock(&p->lowater_lock);
	hit = (imp_rd32(p, p->chip->status) & IMP4_HQ_LOWATER) &&
	      (imp_rd32(p, IMP4_HQ_FC_ENABLE) & IMP4_HQ_LOWATER);
	if (hit) {
		imp_wr32(p, IMP4_HQ_FC_DISABLE, IMP4_HQ_LOWATER);
		WRITE_ONCE(p->lowater_hit, true);
	}
	spin_unlock(&p->lowater_lock);
	if (hit)
		wake_up_all(&p->lowater_wq);
	return hit;
}

/*
 * After a board->host trigger.  HQ4: mgrasReadPixels +0x65c / +0x6ac [S], 0x20200 & 0x162f clear, then RSS
 * idle: bits 9 and 12 outlast the low five.  HQ3: the fbdev DMA done wait.
 */
int impact_wait_read_done(struct impact_device *p)
{
	if (!p->chip->xio)
		return impact_wait_dma_done(p);
	return imp_poll_us(p, p->chip->dmabusy, IMPACT_READ_DMA_BUSY, 0, 3 * USEC_PER_SEC, "read DMA done") ?:
	       imp_poll_us(p, p->chip->status, 2, 2, 3 * USEC_PER_SEC, "RSS idle");
}

int impact_wait_fifo_empty(struct impact_device *p)
{
	return imp_poll(p, p->chip->fifostatus, p->chip->cnt_mask, 0, "FIFO empty");
}

/* fbdev impact_wait_dma_done */
int impact_wait_dma_done(struct impact_device *p)
{
	const struct impact_chip *c = p->chip;

	/*
	 * IRIX's bounds: RE sync 2 s, RSS idle 3 s (display ref §6.3 [S]).  The RE sync
	 * (bit 0) poll is the fbdev one; IRIX has it only in its GL read-DMA set-up and
	 * nothing sets it after a board reset: skipped then (3D §3.3.2.1 [S]).
	 * No RE status (RSS 0x578) read: MgrasWaitForRSSIdle uses status 0x20000 only [S];
	 * an RSS read beside running GE work stalled the CPU's PIO (board 2026-11-08).
	 */
	return imp_poll(p, c->dmabusy, IMPACT_DMA_IDLE_MASK(p), 0, "DMA busy") ?:
	       (p->was_reset ? 0 : imp_poll_us(p, c->status, 1, 1, 2000000, "status bit 0")) ?:
	       imp_poll_us(p, c->status, 2, 2, 3000000, "RSS idle");
}

/* fbdev impact_wait_dma_ready */
int impact_wait_dma_ready(struct impact_device *p)
{
	const struct impact_chip *c = p->chip;

	impact_fifo_w32(p, 0, IMP_HQ_DMA_READY);
	return imp_poll(p, c->dmabusy, 0x1eff, 0, "DMA ready") ?:
	       imp_poll(p, c->status, 2, 2, "RSS idle");
}

int impact_wait_idle(struct impact_device *p)
{
	return impact_wait_fifo_empty(p) ?: impact_wait_dma_done(p);
}

static bool __impact_is_idle(struct impact_device *p, u32 (*rd)(struct impact_device *, u32))
{
	const struct impact_chip *c = p->chip;

	/* status bit 0 (RE sync) as impact_wait_dma_done: not set after a board reset */
	u32 sync = p->was_reset ? 2 : 3;

	return !(rd(p, c->fifostatus) & c->cnt_mask) &&
	       !(rd(p, c->dmabusy) & IMPACT_DMA_IDLE_MASK(p)) &&
	       (rd(p, c->status) & sync) == sync;
}

bool impact_is_idle(struct impact_device *p)
{
	return __impact_is_idle(p, imp_rd32);
}

/*
 * DCB/VC3/DDC accesses: ((giostatus & 0x1f) + 1) >> 1 below the IP30 call
 * site's limit (MS §3, DDC §2).  HQ3: giostatus & 0x1f below the GIO call
 * site's limit, which is the IP30 one - 2 at every site the driver uses (IP28
 * MgrasSetTiming 3/6/5 for 5/8/7, VC3 6, cursor 5, gamma 6/4, DID 4/3/5 [S]);
 * limit 1 is FIFO level 0 on both.
 */
int impact_dcb_wait(struct impact_device *p, u32 limit)
{
	ktime_t end = ktime_add_us(ktime_get(), IMPACT_POLL_TIMEOUT_US);
	u32 gio = limit > 2 ? limit - 2 : limit;
	unsigned int n = 0;

	if (p->hung)
		return -EIO;
	while (p->chip->dcb_halved ? (((imp_rd32(p, p->chip->giostatus) & 0x1f) + 1) >> 1) >= limit :
	       (imp_rd32(p, p->chip->giostatus) & 0x1f) >= gio) {
		if (!(++n & 0xff) && ktime_after(ktime_get(), end)) {
			impact_hw_fault(p, "DCB FIFO");
			return -ETIMEDOUT;
		}
		cpu_relax();
	}
	return 0;
}

/*
 * User port stores come from the CPU the HEART flow control is attached
 * for, as IRIX keeps its graphics process attached (impact_flow_own): the
 * attachment is checked with preemption off around each store.
 */
void impact_fifo_w32(struct impact_device *p, u32 lo, u32 v)
{
	preempt_disable();
	impact_flow_own(p);
	imp_wr32(p, p->cfifo + lo, v);
	p->fc_st32++;
	preempt_enable();
}

/* 32-bit command word of the kernel: HQ3 0x70084, HQ4 the port itself (3D §10.5 [T]) */
void impact_fifo_tok(struct impact_device *p, u32 v)
{
	impact_fifo_w32(p, p->chip->cfifo_tok, v);
}

/* a pair of a parsed stream: its RSS writes went into the X shadow at parse time */
void impact_fifo_pair(struct impact_device *p, u64 w)
{
	preempt_disable();
	impact_flow_own(p);
	imp_wr64(p, p->cfifo, w);
	p->fc_st64++;
	preempt_enable();
}

/* diagnostic: CFIFO level at the batch reads, in quarters of the depth */
struct impact_fifo_stats impact_fs;
bool impact_fifo_stats_on;

static int fifo_stats_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_bool(val, kp);

	if (!ret)
		memset(&impact_fs, 0, sizeof(impact_fs));
	return ret;
}

static int fifo_stats_get(char *buf, const struct kernel_param *kp)
{
	int n = sysfs_emit(buf, "%d batches %llu words %llu full %llu level %llu %llu %llu %llu segments %llu words %llu wraps %llu",
			   impact_fifo_stats_on, impact_fs.batches, impact_fs.words, impact_fs.full,
			   impact_fs.level[0], impact_fs.level[1], impact_fs.level[2], impact_fs.level[3],
			   impact_fs.segs, impact_fs.seg_words, impact_fs.wraps);
	int k;

	/* stream waits: kind:count/microseconds */
	for (k = 0; k < IMPACT_FS_SYNC_KINDS; k++)
		if (impact_fs.sync_n[k])
			n += sysfs_emit_at(buf, n, " sync%d %llu/%llu", k, impact_fs.sync_n[k],
					   div_u64(impact_fs.sync_ns[k], 1000));
	return n + sysfs_emit_at(buf, n, "\n");
}

static const struct kernel_param_ops fifo_stats_ops = {
	.set = fifo_stats_set,
	.get = fifo_stats_get,
};
module_param_cb(fifo_stats, &fifo_stats_ops, &impact_fifo_stats_on, 0644);
MODULE_PARM_DESC(fifo_stats, "Diagnostic: count submission batches, their words, full-FIFO waits, the CFIFO level at each batch read in quarters of the depth and the cmd_dma segments (write resets) (default off)");

/*
 * Stream words as pairs, as many per FIFO level read as fit: one flow attach,
 * preemption and breadcrumb per batch instead of per store (the MMIO trace
 * keeps the traced store per pair).
 */
int impact_fifo_batch(struct impact_device *p, const u32 *w, u32 n)
{
	const struct impact_chip *c = p->chip;
	u32 max = impact_fifo_max(c), need = min(32u, max), i = 0;
	bool st = READ_ONCE(impact_fifo_stats_on);
	int ret;

	while (i + 1 < n) {
		u32 lvl, room, end;

		if (p->hung)
			return -EIO;
		/* one level read per batch while it has room */
		lvl = imp_rd32(p, c->fifostatus) & c->cnt_mask;
		if (lvl > max - need) {
			if (st)
				impact_fs.full++;
			ret = impact_wait_fifo_sleep(p, need);
			if (ret)
				return ret;
			lvl = imp_rd32(p, c->fifostatus) & c->cnt_mask;
		}
		room = lvl < max ? (max - lvl) & ~1u : 0;
		end = min(n & ~1u, i + max(room, need & ~1u));
		if (st) {
			impact_fs.batches++;
			impact_fs.words += end - i;
			impact_fs.level[min(4 * lvl / max, 3u)]++;
		}
		preempt_disable();
		impact_flow_own(p);
		if (unlikely(READ_ONCE(impact_mt_on))) {
			for (; i < end; i += 2)
				imp_wr64(p, p->cfifo, (u64)w[i] << 32 | w[i + 1]);
		} else {
			IMP_BC('W', 8, p->cfifo);
			p->fc_st64 += (end - i) / 2;
			for (; i < end; i += 2)
				__raw_writeq((u64)w[i] << 32 | w[i + 1], p->mmio + p->cfifo);
		}
		preempt_enable();
	}
	if (i < n) {
		ret = impact_wait_fifo_sleep(p, 2);
		if (ret)
			return ret;
		impact_fifo_w32(p, 0, w[i]);
	}
	return 0;
}

/* a kernel command: an RSS write of the X role also goes into the X shadow */
void impact_fifo_cmd(struct impact_device *p, u64 w)
{
	impact_ge_xshadow(p, w);
	impact_fifo_pair(p, w);
}

/*
 * Kernel port stores match HEART's FC address too (mask bits 20, 16 [S]):
 * IRIX attaches the flow before every kernel-port stream [S], so they come
 * from the attached CPU and their credit returns land on its channel.
 */
void impact_kport_cmd(struct impact_device *p, u64 w)
{
	preempt_disable();
	impact_flow_own(p);
	p->fc_kp++;
	imp_wr64(p, p->chip->cfifop, w);
	preempt_enable();
}

void impact_kport_w32(struct impact_device *p, u32 lo, u32 v)
{
	preempt_disable();
	impact_flow_own(p);
	p->fc_kp++;
	imp_wr32(p, p->chip->cfifop + lo, v);
	preempt_enable();
}

/* Kernel command words (header << 32 | payload) with flow control */
int impact_fifo_write(struct impact_device *p, const u64 *w, u32 n)
{
	u32 i;
	int ret;

	for (i = 0; i < n; i++) {
		if (!(i % IMPACT_FIFO_BATCH)) {
			ret = impact_wait_fifo(p, 2 * IMPACT_FIFO_BATCH);
			if (ret)
				return ret;
		}
		impact_fifo_cmd(p, w[i]);
	}
	return 0;
}

static int impact_fence_kick(struct impact_device *p)
{
	if (!hrtimer_is_queued(&p->idle_timer))
		hrtimer_start(&p->idle_timer, ns_to_ktime(IMPACT_IDLE_POLL_NS),
			      HRTIMER_MODE_REL_SOFT);
	return 0;
}

/* one idle poll; true while fences are outstanding */
static bool impact_idle_poll(struct impact_device *p)
{
	struct impact_job *job, *tmp;
	unsigned long flags;
	bool again = false, done = false, stuck = false;

	spin_lock_irqsave(&p->fence_lock, flags);
	if (p->seq_retired < p->seq_written) {
		/* traced while the lock-up echo runs, else 10000 reads a second fill the trace */
		bool idle = __impact_is_idle(p, READ_ONCE(impact_mt_live) ? imp_rd32 : imp_rd32_untraced);

		if (idle)
			p->busy_since = 0;
		else if (!p->busy_since)
			p->busy_since = ktime_get();
		else if (ktime_after(ktime_get(), ktime_add_ns(p->busy_since, IMPACT_IDLE_LIMIT_NS)))
			stuck = true;
		/* a board busy past the limit: hung, its fences retire so waiters return */
		if (idle || stuck) {
			p->busy_since = 0;
			p->seq_retired = p->seq_written;
			list_for_each_entry_safe(job, tmp, &p->jobs, node) {
				if (job->seq > p->seq_retired)
					break;
				list_move_tail(&job->node, &p->retired_jobs);
			}
			done = true;
		} else {
			again = true;
		}
	}
	spin_unlock_irqrestore(&p->fence_lock, flags);

	if (done && !stuck)
		impact_fc_check(p);
	if (stuck) {
		drm_err(&p->drm, "fence %llu: board busy for 3 s (status %08x fifo %08x dma %08x)\n",
			p->seq_retired, imp_rd32_untraced(p, p->chip->status),
			imp_rd32_untraced(p, p->chip->fifostatus), imp_rd32_untraced(p, p->chip->dmabusy));
		p->hung = true;
	}
	if (done) {
		impact_swap_immediate(p);
		wake_up_all(&p->fence_wq);
		schedule_work(&p->retire_work);
	}
	return again;
}

static void impact_idle_work_body(struct work_struct *work)
{
	struct impact_device *p = container_of(work, struct impact_device, idle_work);

	/* hw_lock busy: its holder polls the board itself, retry on the next tick */
	if (!mutex_trylock(&p->hw_lock)) {
		impact_fence_kick(p);
		return;
	}
	if (impact_idle_poll(p))
		impact_fence_kick(p);
	else
		impact_fc_resync(p);
	mutex_unlock(&p->hw_lock);
}

static void impact_idle_work(struct work_struct *work)
{
	const char *bc = impact_bc_enter("idle work");

	impact_idle_work_body(work);
	impact_bc_leave(bc);
}

static enum hrtimer_restart impact_idle_timer(struct hrtimer *t)
{
	struct impact_device *p = container_of(t, struct impact_device, idle_timer);

	if (idle_poll_locked) {
		queue_work(system_highpri_wq, &p->idle_work);
		return HRTIMER_NORESTART;
	}
	if (!impact_idle_poll(p))
		return HRTIMER_NORESTART;
	hrtimer_forward_now(t, ns_to_ktime(IMPACT_IDLE_POLL_NS));
	return HRTIMER_RESTART;
}

static void impact_free_job(struct impact_device *p, struct impact_job *job)
{
	unsigned int i;

	for (i = 0; i < job->nr_objs; i++) {
		struct drm_gem_object *obj = job->objs[i].obj;

		if ((job->objs[i].flags & IMPACT_SUBMIT_BO_WRITE) && !impact_bo_is_board(obj) &&
		    to_impact_bo(obj)->base.sgt)
			dma_sync_sgtable_for_cpu(p->dev, to_impact_bo(obj)->base.sgt,
						 DMA_BIDIRECTIONAL);
		if ((job->objs[i].flags & IMPACT_SUBMIT_BO_WRITE) && !impact_bo_is_board(obj))
			atomic64_set(&to_impact_bo(obj)->synced_seq, job->seq);
		drm_gem_object_put(obj);
	}
	kfree(job);
}

static void impact_retire_work(struct work_struct *work)
{
	struct impact_device *p = container_of(work, struct impact_device, retire_work);
	struct impact_job *job, *tmp;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&p->fence_lock, flags);
	list_splice_init(&p->retired_jobs, &done);
	spin_unlock_irqrestore(&p->fence_lock, flags);

	list_for_each_entry_safe(job, tmp, &done, node)
		impact_free_job(p, job);
	if (p->spec_unmap)
		wake_up_all(&p->fence_wq);
}

/* Called under hw_lock after the job's words are completely in the FIFO */
u64 impact_fence_emit(struct impact_device *p, struct impact_job *job)
{
	unsigned long flags;
	u64 seq;

	spin_lock_irqsave(&p->fence_lock, flags);
	seq = ++p->seq_emitted;
	if (job) {
		job->seq = seq;
		list_add_tail(&job->node, &p->jobs);
	}
	p->seq_written = seq;
	impact_fence_kick(p);
	spin_unlock_irqrestore(&p->fence_lock, flags);
	return seq;
}

bool impact_seq_retired(struct impact_device *p, u64 seq)
{
	unsigned long flags;
	bool r;

	spin_lock_irqsave(&p->fence_lock, flags);
	r = seq <= p->seq_retired;
	spin_unlock_irqrestore(&p->fence_lock, flags);
	return r;
}

int impact_fence_wait(struct impact_device *p, u64 seq, s64 timeout_ns, bool nowait)
{
	long ret;

	if (impact_seq_retired(p, seq))
		return 0;
	if (nowait)
		return -EBUSY;

	if (!timeout_ns) {
		ret = wait_event_interruptible(p->fence_wq, impact_seq_retired(p, seq));
		return ret;
	}
	for (;;) {
		s64 left = timeout_ns - ktime_get_ns();

		if (left <= 0)
			return -ETIME;
		ret = wait_event_interruptible_timeout(p->fence_wq, impact_seq_retired(p, seq),
						       nsecs_to_jiffies(left) + 1);
		if (ret < 0)
			return ret;
		if (ret > 0)
			return 0;
	}
}

int impact_ioctl_wait(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_device *p = to_impact(drm);
	struct drm_impact_wait *args = data;
	u64 seq = args->seq;
	int ret;

	impact_mtrace_mark("ioctl wait");
	if (args->flags & ~IMPACT_WAIT_NOWAIT)
		return -EINVAL;
	if (args->handle) {
		struct drm_gem_object *obj = drm_gem_object_lookup(file, args->handle);

		if (!obj)
			return -ENOENT;
		seq = atomic64_read(&to_impact_bo(obj)->last_seq);
		drm_gem_object_put(obj);
	} else if (seq > READ_ONCE(p->seq_emitted)) {
		return -EINVAL;
	}
	ret = impact_fence_wait(p, seq, args->timeout_ns, args->flags & IMPACT_WAIT_NOWAIT);
	/* a fence retired by the hang report is no completion (VPro's hang_timeout -EIO) */
	return !ret && (READ_ONCE(p->hung) || READ_ONCE(p->board_dead)) ? -EIO : ret;
}

int impact_fence_init(struct impact_device *p)
{
	spin_lock_init(&p->fence_lock);
	INIT_LIST_HEAD(&p->jobs);
	INIT_LIST_HEAD(&p->retired_jobs);
	init_waitqueue_head(&p->fence_wq);
	init_waitqueue_head(&p->lowater_wq);
	spin_lock_init(&p->lowater_lock);
	INIT_WORK(&p->retire_work, impact_retire_work);
	spin_lock_init(&p->zombie_lock);
	INIT_LIST_HEAD(&p->zombies);
	INIT_WORK(&p->zombie_work, impact_gem_zombie_work);
	INIT_WORK(&p->idle_work, impact_idle_work);
	hrtimer_setup(&p->idle_timer, impact_idle_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_SOFT);
	return 0;
}

void impact_fence_fini(struct impact_device *p)
{
	struct impact_job *job, *tmp;
	unsigned long flags;

	hrtimer_cancel(&p->idle_timer);
	cancel_work_sync(&p->idle_work);
	if (p->retrace_work.func)
		cancel_work_sync(&p->retrace_work);
	hrtimer_cancel(&p->idle_timer);
	impact_hw_lock(p);
	if (!p->board_dead)
		impact_wait_idle(p);
	impact_hw_unlock(p);

	spin_lock_irqsave(&p->fence_lock, flags);
	p->seq_retired = p->seq_written;
	list_splice_tail_init(&p->jobs, &p->retired_jobs);
	spin_unlock_irqrestore(&p->fence_lock, flags);
	flush_work(&p->retire_work);
	impact_retire_work(&p->retire_work);
	wake_up_all(&p->fence_wq);

	list_for_each_entry_safe(job, tmp, &p->retired_jobs, node)
		impact_free_job(p, job);
}
