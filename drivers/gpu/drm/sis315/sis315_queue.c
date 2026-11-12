// SPDX-License-Identifier: GPL-2.0
/*
 * Command queue, fences and the X server queue handover of the SiS 310
 * family render driver.
 *
 * The 2D and 3D engines read one software command queue at the top of
 * video memory (QUEUE-NOTES.md): the writer copies 16 byte units at its
 * software write pointer and publishes it through Q_WRITE_PTR.  No
 * completion interrupt is known, completion is polled: the 3D register
 * 0x8b70 written through the queue at the end of each submission (the D3D
 * HAL's counter), Q_STATUS idle as the fallback.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>

#include <drm/drm_auth.h>

#include "sis315_submit.h"

/* ================================================================
 * Queue pointers and space
 */

/* Q_READ_PTR is read three times until the values move forward (vendor
 * FILLCMDLIST and D3D HAL), never past the write pointer
 */
static int sis315_read_rp(struct sis315_device *sdev, u32 *rp)
{
	u32 wp = READ_ONCE(sdev->wp), r1, r2, r3, d12, d13;
	int i;

	for (i = 0; i < 8; i++) {
		r1 = SIS315_READ(SIS315_Q_READ_PTR) & sdev->qmask;
		r2 = SIS315_READ(SIS315_Q_READ_PTR) & sdev->qmask;
		r3 = SIS315_READ(SIS315_Q_READ_PTR) & sdev->qmask;
		d12 = (r2 - r1) & sdev->qmask;
		d13 = (r3 - r1) & sdev->qmask;
		if (d12 <= d13 && (READ_ONCE(sdev->engine_owner) ||
				   d13 <= ((wp - r1) & sdev->qmask))) {
			*rp = r1;
			return 0;
		}
	}
	return -EAGAIN;
}

/* Bytes that can be written at wp keeping the vendor's guard gap to rp */
static u32 sis315_queue_space(struct sis315_device *sdev, u32 rp)
{
	u32 avail = (rp - sdev->wp) & sdev->qmask;

	if (!avail)
		avail = sdev->qsize;
	return avail > SIS315_QUEUE_GAP ? avail - SIS315_QUEUE_GAP : 0;
}

static u32 sis315_status(struct sis315_device *sdev)
{
	return SIS315_READ(SIS315_Q_STATUS);
}

/* All engines idle and queues empty, read like the X driver several times */
static bool sis315_hw_idle(struct sis315_device *sdev, bool check_wp)
{
	u32 rp;
	int i;

	for (i = 0; i < 3; i++)
		if (!(sis315_status(sdev) & SIS315_QS_IDLE))
			return false;
	if (!check_wp)
		return true;
	return !sis315_read_rp(sdev, &rp) && rp == READ_ONCE(sdev->wp);
}

static void sis315_mark_hung(struct sis315_device *sdev);

/*
 * Polls until done() holds.  The timeout restarts as long as the read
 * pointer moves; a stalled queue marks the engine hung.  Short spins
 * first, then sleeps.
 */
static int sis315_poll(struct sis315_device *sdev,
		       bool (*done)(struct sis315_device *, void *), void *arg,
		       const char *what)
{
	unsigned long timeout = jiffies + SIS315_LOCKUP_TIMEOUT;
	unsigned int spins = 0;
	u32 last, rp;

	if (done(sdev, arg))
		return 0;
	last = SIS315_READ(SIS315_Q_READ_PTR);
	for (;;) {
		if (READ_ONCE(sdev->hung))
			return -EIO;

		rp = SIS315_READ(SIS315_Q_READ_PTR);
		if (rp != last) {
			last = rp;
			timeout = jiffies + SIS315_LOCKUP_TIMEOUT;
		} else if (time_after(jiffies, timeout)) {
			drm_err(&sdev->drm, "%s: queue stalled, rp 0x%x wp 0x%x status 0x%08x\n",
				what, rp, sdev->wp, sis315_status(sdev));
			sis315_mark_hung(sdev);
			return -EIO;
		}
		if (++spins < 64)
			udelay(1);
		else
			usleep_range(20, 50);
		if (done(sdev, arg))
			return 0;
	}
}

struct sis315_space {
	u32 need, avail;
};

static bool sis315_space_done(struct sis315_device *sdev, void *arg)
{
	struct sis315_space *sp = arg;
	u32 rp;

	if (sis315_read_rp(sdev, &rp))
		return false;
	sp->avail = sis315_queue_space(sdev, rp);
	return sp->avail >= sp->need;
}

/* Output starts at the software write pointer, called with submit_lock held */
void sis315_queue_begin(struct sis315_device *sdev, struct sis315_qout *q)
{
	q->ring = sdev->ring;
	q->mask = sdev->qmask;
	q->pos = sdev->wp;
	q->len = 0;
	q->avail = 0;
}

/* Waits until bytes more fit behind the output, at most half the queue */
int sis315_queue_reserve(struct sis315_device *sdev, struct sis315_qout *q,
			 u32 bytes)
{
	struct sis315_space sp = { .need = q->len + bytes };
	int ret;

	if (sp.need > sdev->qsize / 2) {
		drm_dbg_driver(&sdev->drm, "submit rejected: %u queue bytes\n", sp.need);
		return -EINVAL;
	}
	if (READ_ONCE(sdev->hung))
		return -EIO;
	ret = sis315_poll(sdev, sis315_space_done, &sp, "emit");
	if (!ret)
		q->avail = sp.avail;
	return ret;
}

/*
 * Publishes the output (a multiple of 16 bytes).  The vendor reads the last
 * dword back before the pointer update to flush posted writes.
 */
void sis315_queue_publish(struct sis315_device *sdev, struct sis315_qout *q)
{
	WARN_ON(q->len % 16);
	WRITE_ONCE(sdev->wp, q->pos);
	/* Drain the write combining buffers before the engine sees the pointer */
	wmb();
	readl(sdev->ring + ((q->pos - 4) & sdev->qmask));
	SIS315_WRITE(SIS315_Q_WRITE_PTR, q->pos);
}

/* Kernel built packets, ndw a multiple of four; submit_lock held */
int sis315_emit(struct sis315_device *sdev, const u32 *dw, u32 ndw)
{
	struct sis315_qout q;
	int ret;

	if (WARN_ON(ndw % 4))
		return -EINVAL;
	sis315_queue_begin(sdev, &q);
	ret = sis315_queue_reserve(sdev, &q, ndw * 4);
	if (ret)
		return ret;
	sis315_q_copy(&q, dw, ndw);
	sis315_queue_publish(sdev, &q);
	return 0;
}

/* ================================================================
 * Queue setup
 */

static u8 sis315_sr26_size(u32 qsize)
{
	return (ilog2(qsize >> 19) << 2) & SIS315_SR26_SIZE_MASK;
}

/* Family init list, the fence counters at 0, end of list and cache clear;
 * like the vendor the cache clear starts from 0 as its shadow does
 */
static int sis315_emit_init(struct sis315_device *sdev)
{
	const struct sis315_family *f = sdev->fam;
	u32 n = 0, i, *dw;
	int ret;

	dw = kmalloc_array(2 * (f->init_n + 3 + f->endlist_n + f->cc_8b00_n + 4) + 4,
			   sizeof(u32), GFP_KERNEL);
	if (!dw)
		return -ENOMEM;

#define OUT(reg, val) do {						\
	dw[n++] = SIS315_REG(reg);					\
	dw[n++] = (val);						\
	sis315_hw_track(f, &sdev->hw, reg, val);			\
} while (0)

	memset(&sdev->hw, 0, sizeof(sdev->hw));
	for (i = 0; i < f->init_n; i++)
		OUT(f->init[i].reg, f->init[i].val);
	for (i = 0; i < 3; i++)
		OUT(SIS315_FENCE_REG + 4 * i, 0);
	for (i = 0; i < f->endlist_n; i++)
		OUT(SIS315_3D_ENDLIST, f->endlist_val);
	if (f->cc_8b04_pulse)
		OUT(0x8b04, f->cc_8b04_pulse);
	OUT(0x8b04, 0);
	for (i = 0; i < f->cc_8b00_n; i++)
		OUT(SIS315_3D_ENABLE, f->cc_8b00_pulse);
	OUT(SIS315_3D_ENABLE, 0);
#undef OUT
	while (n % 4)
		dw[n++] = SIS315_NIL_3D;

	ret = sis315_emit(sdev, dw, n);
	kfree(dw);
	return ret;
}

/*
 * Engine enable (init.c SiS_..., sisgr.drv 0xba500) and the VRAM queue
 * sequence of xf86-video-sis SiSEnableTurboQueue (vendor 0xba6ff order).
 * The engine must be idle; called with submit_lock held or before the
 * device is registered.
 */
int sis315_queue_setup(struct sis315_device *sdev)
{
	u8 lock, cr55, sr26;
	u32 rp;
	int ret;

	lock = sis315_unlock(sdev);
	sis315_sr_write(sdev, SIS315_SR_PCI,
			sis315_sr_read(sdev, SIS315_SR_PCI) | SIS315_SR20_ENABLE);
	sis315_sr_write(sdev, SIS315_SR_ENGINE,
			sis315_sr_read(sdev, SIS315_SR_ENGINE) | SIS315_SR1E_ENABLE);
	sis315_sr_write(sdev, SIS315_SR_QUEUE_THRESHOLD, SIS315_SR27_THRESHOLD);

	cr55 = sis315_cr_read(sdev, SIS315_CR_QUEUE_FLIP);
	sis315_cr_write(sdev, SIS315_CR_QUEUE_FLIP, cr55 & SIS315_CR55_KEEP);
	sis315_sr_write(sdev, SIS315_SR_QUEUE, SIS315_SR26_RESET);
	SIS315_WRITE(SIS315_Q_WRITE_PTR, 0);
	sr26 = SIS315_SR26_VRAM | sis315_sr26_size(sdev->qsize);
	sis315_sr_write(sdev, SIS315_SR_QUEUE, sr26 | SIS315_SR26_RESET);
	sis315_sr_write(sdev, SIS315_SR_QUEUE, sr26);
	rp = SIS315_READ(SIS315_Q_READ_PTR) & sdev->qmask & ~15u;
	SIS315_WRITE(SIS315_Q_WRITE_PTR, rp);
	SIS315_WRITE(SIS315_Q_BASE, sdev->qoffset);
	sis315_cr_write(sdev, SIS315_CR_QUEUE_FLIP, cr55);
	sis315_relock(sdev, lock);

	sdev->sr26 = sr26;
	WRITE_ONCE(sdev->wp, rp);
	WRITE_ONCE(sdev->hung, false);

	drm_dbg_driver(&sdev->drm, "queue %u KiB at 0x%x, SR26 0x%02x, wp 0x%x\n",
		       sdev->qsize >> 10, sdev->qoffset, sr26, rp);

	sdev->init_pending = sis315_has_3d(sdev);
	ret = sis315_engine_ready(sdev);
	return ret == -EAGAIN ? 0 : ret;
}

/* CPU access through the BAR0 aperture is linear only in an extended mode:
 * in VGA text mode queue and buffer writes come out scrambled
 */
static bool sis315_linear(struct sis315_device *sdev)
{
	u8 lock = sis315_unlock(sdev), sr06 = sis315_sr_read(sdev, SIS315_SR_MODE);

	sis315_relock(sdev, lock);
	return sr06 & SIS315_SR06_EXTENDED;
}

/* Queue writes allowed: extended mode set, pending 3D init emitted */
int sis315_engine_ready(struct sis315_device *sdev)
{
	int ret;

	if (!sis315_linear(sdev)) {
		drm_dbg_driver(&sdev->drm, "no extended mode, video memory not linear\n");
		return -EAGAIN;
	}
	if (!sdev->init_pending)
		return 0;
	ret = sis315_emit_init(sdev);
	if (!ret)
		sdev->init_pending = false;
	return ret;
}

/* Queue still enabled in VRAM mode with our size and base */
static bool sis315_queue_intact(struct sis315_device *sdev)
{
	u8 lock, sr26;

	lock = sis315_unlock(sdev);
	sr26 = sis315_sr_read(sdev, SIS315_SR_QUEUE);
	sis315_relock(sdev, lock);

	return (sr26 & ~0x02) == sdev->sr26 &&
	       SIS315_READ(SIS315_Q_BASE) == sdev->qoffset;
}

/* ================================================================
 * Fences
 */

static const char *sis315_fence_get_driver_name(struct dma_fence *fence)
{
	return "sis315";
}

static const char *sis315_fence_get_timeline_name(struct dma_fence *fence)
{
	return "sis315-queue";
}

#define SIS315_POLL_NS	(100 * NSEC_PER_USEC)

static void sis315_poll_start(struct sis315_device *sdev)
{
	if (!hrtimer_is_queued(&sdev->poll_timer))
		hrtimer_start(&sdev->poll_timer, ns_to_ktime(SIS315_POLL_NS),
			      HRTIMER_MODE_REL_SOFT);
}

/* A dma_fence waiter (TTM, GEM_WAIT) appeared, fence_lock held */
static bool sis315_fence_enable_signaling(struct dma_fence *fence)
{
	struct sis315_fence *f = container_of(fence, struct sis315_fence, base);

	if (!READ_ONCE(f->sdev->hung))
		sis315_poll_start(f->sdev);
	return true;
}

static const struct dma_fence_ops sis315_fence_ops = {
	.get_driver_name = sis315_fence_get_driver_name,
	.get_timeline_name = sis315_fence_get_timeline_name,
	.enable_signaling = sis315_fence_enable_signaling,
};

static bool sis315_seq_retired(struct sis315_device *sdev, u64 seqno)
{
	return seqno <= READ_ONCE(sdev->seq_retired);
}

static void sis315_fence_put_list(struct list_head *done)
{
	struct sis315_fence *f, *tmp;

	list_for_each_entry_safe(f, tmp, done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}
}

/* Someone waits for a pending fence: a seq_wait sleeper or a dma_fence
 * waiter; polling stops otherwise, the lockup timer retires the rest
 */
static bool sis315_fence_waited(struct sis315_device *sdev)
{
	struct sis315_fence *f;

	if (wq_has_sleeper(&sdev->fence_queue))
		return true;
	list_for_each_entry_reverse(f, &sdev->fence_list, node)
		if (test_bit(DMA_FENCE_FLAG_ENABLE_SIGNAL_BIT, &f->base.flags))
			return true;
	return false;
}

/* 2D engine idle and its queue empty, confirmed like the vendor's idle reads */
static bool sis315_2d_drained(struct sis315_device *sdev, u32 status)
{
	const u32 idle_2d = SIS315_QS_2D_IDLE | SIS315_QS_2D_EMPTY;
	int i;

	for (i = 0; i < 3; i++) {
		if ((status & idle_2d) != idle_2d)
			return false;
		if (i < 2)
			status = sis315_status(sdev);
	}
	return true;
}

/*
 * Retires in order: 0x8b70 passed the seqno (wrap safe), for submissions
 * with 2D operations also the 2D engine drained.  Like the vendor fence
 * test (sisdx32 0xbaa4aa30) all retire once the engine is idle and RP == WP,
 * tested whenever a pending 2D fence read Q_STATUS, with idle_check (lockup
 * timer), for 2D only families and a hung engine.  True while waited for
 * work is pending.
 */
static bool __sis315_fence_process(struct sis315_device *sdev, bool idle_check)
{
	bool has_3d = sis315_has_3d(sdev), have_status = false, drained = false;
	struct sis315_fence *f, *tmp;
	u32 hw = 0, status = 0;
	unsigned long flags;
	u64 old, retired;
	bool poll;
	LIST_HEAD(done);

	spin_lock_irqsave(&sdev->fence_lock, flags);
	old = sdev->seq_retired;
	if (old == sdev->seq_emitted && !READ_ONCE(sdev->hung)) {
		spin_unlock_irqrestore(&sdev->fence_lock, flags);
		return false;
	}

	if (has_3d) {
		hw = SIS315_READ(SIS315_FENCE_REG);
		list_for_each_entry(f, &sdev->fence_list, node) {
			if (f->base.seqno <= sdev->seq_retired)
				continue;
			if (f->has_2d && !have_status) {
				status = sis315_status(sdev);
				have_status = true;
			}
			if ((s32)(hw - lower_32_bits(f->base.seqno)) < 0)
				break;
			if (f->has_2d && !drained) {
				if (!sis315_2d_drained(sdev, status))
					break;
				drained = true;
			}
			WRITE_ONCE(sdev->seq_retired, f->base.seqno);
		}
	}

	if ((have_status || idle_check || !has_3d || READ_ONCE(sdev->hung)) &&
	    (sdev->seq_retired != sdev->seq_emitted || READ_ONCE(sdev->hung))) {
		if (!have_status)
			status = sis315_status(sdev);
		/* While the X server writes the queue its write pointer is unknown */
		if (status & SIS315_QS_IDLE && !READ_ONCE(sdev->engine_owner) &&
		    sis315_hw_idle(sdev, true)) {
			WRITE_ONCE(sdev->seq_retired, sdev->seq_emitted);
			WRITE_ONCE(sdev->hung, false);
		}
	}

	list_for_each_entry_safe(f, tmp, &sdev->fence_list, node) {
		if (f->base.seqno > sdev->seq_retired)
			break;
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}
	retired = sdev->seq_retired;
	poll = retired != sdev->seq_emitted && !READ_ONCE(sdev->hung) &&
	       sis315_fence_waited(sdev);
	spin_unlock_irqrestore(&sdev->fence_lock, flags);

	sis315_fence_put_list(&done);
	if (retired != old)
		__wake_up(&sdev->fence_queue, TASK_NORMAL, 0, &retired);
	return poll;
}

void sis315_fence_process(struct sis315_device *sdev)
{
	if (__sis315_fence_process(sdev, false))
		sis315_poll_start(sdev);
}

static enum hrtimer_restart sis315_poll_timer(struct hrtimer *t)
{
	struct sis315_device *sdev = container_of(t, struct sis315_device,
						  poll_timer);

	if (!__sis315_fence_process(sdev, false))
		return HRTIMER_NORESTART;
	hrtimer_forward_now(t, ns_to_ktime(SIS315_POLL_NS));
	return HRTIMER_RESTART;
}

/* Lockup detection: no read pointer, fence or status change for 2 s.  A
 * hung engine refuses submissions and keeps its fences until it is found
 * idle again or the engine reset ran
 */
static void sis315_fence_timer(struct timer_list *t)
{
	struct sis315_device *sdev = timer_container_of(sdev, t, fence_timer);
	u32 rp, fence = 0, status;

	if (__sis315_fence_process(sdev, true))
		sis315_poll_start(sdev);
	if (READ_ONCE(sdev->seq_retired) == READ_ONCE(sdev->seq_emitted))
		return;

	rp = SIS315_READ(SIS315_Q_READ_PTR);
	status = sis315_status(sdev);
	if (sis315_has_3d(sdev))
		fence = SIS315_READ(SIS315_FENCE_REG);
	if (rp != sdev->last_rp || fence != sdev->last_fence ||
	    status != sdev->last_status) {
		sdev->last_rp = rp;
		sdev->last_fence = fence;
		sdev->last_status = status;
		sdev->last_progress = jiffies;
	}

	if (!READ_ONCE(sdev->hung) &&
	    time_after(jiffies, sdev->last_progress + SIS315_LOCKUP_TIMEOUT)) {
		drm_err(&sdev->drm, "engine lockup: rp 0x%x wp 0x%x status 0x%08x fence 0x%x, seq %llu\n",
			rp, READ_ONCE(sdev->wp), status, fence,
			READ_ONCE(sdev->seq_retired) + 1);
		sis315_mark_hung(sdev);
	}
	mod_timer(&sdev->fence_timer, jiffies +
		  msecs_to_jiffies(READ_ONCE(sdev->hung) ? 100 : 10));
}

static void sis315_fence_fail_all(struct sis315_device *sdev)
{
	struct sis315_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&sdev->fence_lock, flags);
	WRITE_ONCE(sdev->seq_retired, sdev->seq_emitted);
	list_for_each_entry_safe(f, tmp, &sdev->fence_list, node) {
		dma_fence_set_error(&f->base, -EIO);
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	sis315_fence_put_list(&done);
	wake_up_all(&sdev->fence_queue);
}

/* Allocated before the queue write, which can not be undone */
struct sis315_fence *sis315_fence_alloc(void)
{
	return kzalloc_obj(struct sis315_fence);
}

/* Called with submit_lock held right after the emission of seqno */
struct dma_fence *sis315_fence_publish(struct sis315_device *sdev,
				       struct sis315_fence *f, u64 seqno)
{
	unsigned long flags;

	f->sdev = sdev;
	dma_fence_init(&f->base, &sis315_fence_ops, &sdev->fence_lock,
		       sdev->fence_context, seqno);

	spin_lock_irqsave(&sdev->fence_lock, flags);
	if (sdev->seq_retired == sdev->seq_emitted)
		sdev->last_progress = jiffies;
	sdev->seq_emitted = seqno;
	/* The pending list holds its own reference */
	dma_fence_get(&f->base);
	list_add_tail(&f->node, &sdev->fence_list);
	spin_unlock_irqrestore(&sdev->fence_lock, flags);

	if (!timer_pending(&sdev->fence_timer))
		mod_timer(&sdev->fence_timer, jiffies + msecs_to_jiffies(10));
	return &f->base;
}

struct sis315_waiter {
	struct wait_queue_entry wq;
	u64 seqno;
};

/* Retirement wakes a waiter once its seqno passed, lockups wake all */
static int sis315_waiter_wake(struct wait_queue_entry *wq, unsigned int mode,
			      int sync, void *key)
{
	struct sis315_waiter *w = container_of(wq, struct sis315_waiter, wq);

	if (key && *(const u64 *)key < w->seqno)
		return 0;
	return autoremove_wake_function(wq, mode, sync, key);
}

/* 0 when retired, -ETIME, -EIO for a hung engine or -ERESTARTSYS */
int sis315_seq_wait(struct sis315_device *sdev, u64 seqno, bool intr,
		    long timeout)
{
	struct sis315_waiter w = { .seqno = seqno };
	int ret = 0;

	sis315_fence_process(sdev);
	if (sis315_seq_retired(sdev, seqno))
		return 0;

	init_wait_func(&w.wq, sis315_waiter_wake);
	for (;;) {
		prepare_to_wait(&sdev->fence_queue, &w.wq,
				intr ? TASK_INTERRUPTIBLE : TASK_UNINTERRUPTIBLE);
		if (sis315_seq_retired(sdev, seqno))
			break;
		if (READ_ONCE(sdev->hung)) {
			ret = -EIO;
			break;
		}
		if (intr && signal_pending(current)) {
			ret = -ERESTARTSYS;
			break;
		}
		if (!timeout) {
			ret = -ETIME;
			break;
		}
		/* Polled while this waiter is queued */
		sis315_poll_start(sdev);
		timeout = schedule_timeout(timeout);
	}
	finish_wait(&sdev->fence_queue, &w.wq);
	return ret;
}

static bool sis315_idle_done(struct sis315_device *sdev, void *arg)
{
	return sis315_hw_idle(sdev, true);
}

static bool sis315_idle_done_hw(struct sis315_device *sdev, void *arg)
{
	return sis315_hw_idle(sdev, false);
}

/* Waits for all submissions and the engine to drain, submit_lock held */
int sis315_wait_idle_locked(struct sis315_device *sdev)
{
	int ret;

	ret = sis315_seq_wait(sdev, sdev->seq_emitted, false,
			      MAX_SCHEDULE_TIMEOUT);
	if (ret)
		return ret;
	return sis315_poll(sdev, sis315_idle_done, NULL, "idle");
}

int sis315_wait_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv)
{
	struct sis315_device *sdev = to_sis315_device(dev);
	struct drm_sis315_wait *args = data;
	u64 seqno = args->seqno ? args->seqno : READ_ONCE(sdev->seq_emitted);
	long timeout;

	if (args->pad || args->flags & ~SIS315_WAIT_NOWAIT ||
	    seqno > READ_ONCE(sdev->seq_emitted))
		return -EINVAL;

	if (args->flags & SIS315_WAIT_NOWAIT) {
		sis315_fence_process(sdev);
		return sis315_seq_retired(sdev, seqno) ? 0 : -EBUSY;
	}
	timeout = args->timeout_ns > 0 ? nsecs_to_jiffies(args->timeout_ns) :
					 MAX_SCHEDULE_TIMEOUT;
	return sis315_seq_wait(sdev, seqno, true, timeout);
}

/* ================================================================
 * Queue handover to the X server's 2D acceleration
 */

/* The DDX writes up to the next quarter boundary unchecked (SiSUpdateQueue) */
static bool sis315_quarter_free(struct sis315_device *sdev, void *arg)
{
	u32 q = sdev->qsize / 4, dist = q - sdev->wp % q, rp, avail;

	if (sis315_read_rp(sdev, &rp))
		return false;
	avail = (rp - sdev->wp) & sdev->qmask;
	return !avail || avail > dist;
}

/* Lets the 2D driver's file write the queue, submit_lock held */
static int sis315_engine_acquire(struct sis315_device *sdev,
				 struct drm_file *file_priv, bool idle)
{
	int ret = 0;

	if (!READ_ONCE(sdev->hung)) {
		ret = idle ? sis315_wait_idle_locked(sdev) :
			     sis315_poll(sdev, sis315_quarter_free, NULL, "acquire");
		/* A hung engine does not stop the display driver */
		if (ret == -EIO)
			ret = 0;
	}
	if (!ret)
		sdev->engine_owner = file_priv;
	return ret;
}

/* Takes the queue back at wp, re-initialised if it was reprogrammed */
static void sis315_engine_return(struct sis315_device *sdev, u32 wp)
{
	int ret;

	if (sis315_queue_intact(sdev)) {
		WRITE_ONCE(sdev->wp, wp);
		sdev->engine_owner = NULL;
		return;
	}

	drm_info(&sdev->drm, "command queue reprogrammed, setting it up again\n");
	ret = sis315_poll(sdev, sis315_idle_done_hw, NULL, "queue reset");
	sdev->engine_owner = NULL;
	if (!ret)
		sis315_queue_setup(sdev);
}

/* A lockup found while the X server owned the queue resets it now */
static void sis315_engine_returned(struct sis315_device *sdev)
{
	if (sdev->recover_deferred && !sdev->engine_owner && READ_ONCE(sdev->hung) &&
	    sis315_recover_locked(sdev, false, "lockup") == -EIO &&
	    READ_ONCE(sdev->recover_auto) == 2)
		sis315_recover_locked(sdev, true, "lockup");
	sdev->recover_deferred = false;
}

int sis315_engine_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct sis315_device *sdev = to_sis315_device(dev);
	struct drm_sis315_engine *args = data;
	int ret = 0;

	switch (args->op) {
	case SIS315_ENGINE_ACQUIRE:
	case SIS315_ENGINE_ACQUIRE_IDLE:
		if (!drm_is_current_master(file_priv))
			return -EACCES;
		mutex_lock(&sdev->submit_lock);
		if (sdev->engine_owner && sdev->engine_owner != file_priv)
			ret = -EBUSY;
		else
			ret = sis315_engine_acquire(sdev, file_priv,
					args->op == SIS315_ENGINE_ACQUIRE_IDLE);
		args->wp = sdev->wp;
		mutex_unlock(&sdev->submit_lock);
		return ret;
	case SIS315_ENGINE_RELEASE:
		if (args->wp >= sdev->qsize || args->wp % 16)
			return -EINVAL;
		mutex_lock(&sdev->submit_lock);
		if (sdev->engine_owner != file_priv)
			ret = -EINVAL;
		else
			sis315_engine_return(sdev, args->wp);
		sis315_engine_returned(sdev);
		mutex_unlock(&sdev->submit_lock);
		wake_up_all(&sdev->engine_queue);
		return ret;
	default:
		return -EINVAL;
	}
}

/* The owner went away without telling its write pointer: once the engine
 * drained the read pointer is it
 */
void sis315_engine_file_close(struct sis315_device *sdev,
			      struct drm_file *file_priv)
{
	u32 rp;

	mutex_lock(&sdev->submit_lock);
	if (sdev->engine_owner == file_priv) {
		if (!sis315_poll(sdev, sis315_idle_done_hw, NULL, "release") &&
		    !sis315_read_rp(sdev, &rp))
			WRITE_ONCE(sdev->wp, rp & ~15u);
		sis315_engine_return(sdev, READ_ONCE(sdev->wp));
		sis315_engine_returned(sdev);
	}
	mutex_unlock(&sdev->submit_lock);
	wake_up_all(&sdev->engine_queue);
}

/* Returns with submit_lock held once no other file owns the queue */
int sis315_engine_wait(struct sis315_device *sdev, struct drm_file *file_priv)
{
	int ret;

	for (;;) {
		/* The owner submits only after releasing, its write pointer is unknown */
		if (READ_ONCE(sdev->engine_owner) == file_priv)
			return -EBUSY;
		ret = wait_event_interruptible(sdev->engine_queue,
					       !READ_ONCE(sdev->engine_owner));
		if (ret)
			return ret;

		mutex_lock(&sdev->submit_lock);
		if (!sdev->engine_owner)
			return 0;
		mutex_unlock(&sdev->submit_lock);
	}
}

/* ================================================================
 * Engine recovery
 *
 * The vendor has no stall recovery.  The only engine reset in its code is
 * the display driver's engine disable in DISABLE (sisgr.drv 0xb0a5c, on
 * the way to text mode) and the engine enable of its mode set (0xb9203 ->
 * 0xba500, queue 0xba6ff), both behind unbounded Q_STATUS idle waits.  A
 * hung engine gets these register steps once; its pending work fails.
 */

static void sis315_sr_and_or(struct sis315_device *sdev, u8 index, u8 and, u8 or)
{
	sis315_sr_write(sdev, index, (sis315_sr_read(sdev, index) & and) | or);
}

static void sis315_cr_and_or(struct sis315_device *sdev, u8 index, u8 and, u8 or)
{
	sis315_cr_write(sdev, index, (sis315_cr_read(sdev, index) & and) | or);
}

struct sis315_engine_regs {
	u32 status, rp, wp, fence;
	u8 sr1e, sr20, sr21, sr26, sr27, cr48, cr55;
};

static void sis315_engine_regs(struct sis315_device *sdev,
			       struct sis315_engine_regs *r)
{
	u8 lock = sis315_unlock(sdev);

	r->sr1e = sis315_sr_read(sdev, SIS315_SR_ENGINE);
	r->sr20 = sis315_sr_read(sdev, SIS315_SR_PCI);
	r->sr21 = sis315_sr_read(sdev, SIS315_SR_21);
	r->sr26 = sis315_sr_read(sdev, SIS315_SR_QUEUE);
	r->sr27 = sis315_sr_read(sdev, SIS315_SR_QUEUE_THRESHOLD);
	r->cr48 = sis315_cr_read(sdev, SIS315_CR_48);
	r->cr55 = sis315_cr_read(sdev, SIS315_CR_QUEUE_FLIP);
	sis315_relock(sdev, lock);
	r->status = sis315_status(sdev);
	r->rp = SIS315_READ(SIS315_Q_READ_PTR);
	r->wp = SIS315_READ(SIS315_Q_WRITE_PTR);
	r->fence = sis315_has_3d(sdev) ? SIS315_READ(SIS315_FENCE_REG) : 0;
}

/* Q_STATUS idle within ms, without the hung state; 0 or -ETIMEDOUT */
static int sis315_poll_idle_hw(struct sis315_device *sdev, unsigned int ms)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(ms);

	do {
		if (sis315_hw_idle(sdev, false))
			return 0;
		usleep_range(100, 200);
	} while (time_before(jiffies, timeout));
	return sis315_hw_idle(sdev, false) ? 0 : -ETIMEDOUT;
}

static void sis315_engine_regs_print(struct drm_printer *p, const char *what,
				     const struct sis315_engine_regs *r)
{
	drm_printf(p, "%s: status 0x%08x rp 0x%x wp 0x%x fence 0x%x, SR1E 0x%02x SR20 0x%02x SR21 0x%02x SR26 0x%02x SR27 0x%02x CR48 0x%02x CR55 0x%02x\n",
		   what, r->status, r->rp, r->wp, r->fence, r->sr1e, r->sr20,
		   r->sr21, r->sr26, r->sr27, r->cr48, r->cr55);
}

/*
 * The vendor register steps in their order: DISABLE 0xb0a5c (queue modes
 * off with the size kept, 2D off, then T&L / 3D off), the engine enable
 * 0xba500 (SR1E 2D, then T&L / fetch / parser / 3D, SR27 bit 5) and the
 * queue setup 0xba6ff.  SR20 (host interface decode) only with sr20: the
 * vendor writes its undocumented bits 1 and 3.  The ALi host bridge CR48
 * pulse of 0xba5ea is not done, like in sis315_queue_setup.
 */
static void sis315_engine_reset(struct sis315_device *sdev, bool sr20)
{
	bool cr66 = sdev->chip->pci_id == 0x0330 || sdev->chip->pci_id == 0x6330;
	u8 lock = sis315_unlock(sdev), cr55, sr26, cr66v = 0, cr67v = 0;
	u32 rp;

	sis315_sr_and_or(sdev, SIS315_SR_QUEUE, 0x0f, 0);
	sis315_sr_and_or(sdev, SIS315_SR_ENGINE, (u8)~SIS315_SR1E_2D, 0);
	sis315_sr_and_or(sdev, SIS315_SR_ENGINE, (u8)~SIS315_SR1E_3D_OFF, 0);
	if (sr20)
		sis315_sr_and_or(sdev, SIS315_SR_PCI, 0xfb, 0);
	sis315_relock(sdev, lock);

	/* The vendor sets a mode in between; the engines stay off a moment */
	usleep_range(1000, 2000);

	lock = sis315_unlock(sdev);
	if (sr20)
		sis315_sr_write(sdev, SIS315_SR_PCI, SIS315_SR20_VENDOR);
	if (cr66) {
		cr66v = sis315_cr_read(sdev, 0x66);
		sis315_cr_write(sdev, 0x66, 0);
		cr67v = sis315_cr_read(sdev, 0x67);
		sis315_cr_write(sdev, 0x67, 0);
	}
	sis315_sr_and_or(sdev, SIS315_SR_ENGINE, 0xff, SIS315_SR1E_2D);
	sis315_sr_and_or(sdev, SIS315_SR_ENGINE, 0xff, SIS315_SR1E_3D_ON);
	sis315_sr_and_or(sdev, SIS315_SR_QUEUE_THRESHOLD, 0xff, SIS315_SR27_VENDOR);
	if (sr20)
		sis315_sr_and_or(sdev, SIS315_SR_PCI, 0xfb, 0);

	cr55 = sis315_cr_read(sdev, SIS315_CR_QUEUE_FLIP);
	sis315_cr_write(sdev, SIS315_CR_QUEUE_FLIP, cr55 & SIS315_CR55_KEEP);
	sis315_sr_and_or(sdev, SIS315_SR_QUEUE, 0xff, SIS315_SR26_RESET);
	sis315_sr_and_or(sdev, SIS315_SR_QUEUE, 0x3f, 0);
	sis315_sr_and_or(sdev, SIS315_SR_QUEUE, 0xff, SIS315_SR26_VRAM);
	sis315_sr_and_or(sdev, SIS315_SR_QUEUE, (u8)~SIS315_SR26_SIZE_MASK,
			 sis315_sr26_size(sdev->qsize));
	sis315_sr_and_or(sdev, SIS315_SR_QUEUE, (u8)~SIS315_SR26_RESET, 0);
	rp = SIS315_READ(SIS315_Q_READ_PTR) & sdev->qmask & ~15u;
	SIS315_WRITE(SIS315_Q_WRITE_PTR, rp);
	SIS315_WRITE(SIS315_Q_BASE, sdev->qoffset);
	sis315_sr_and_or(sdev, SIS315_SR_21, (u8)~0x10, 0);
	sis315_cr_and_or(sdev, SIS315_CR_48, 0xff, 0x20);
	sis315_cr_write(sdev, SIS315_CR_QUEUE_FLIP, cr55);
	if (cr66) {
		sis315_cr_write(sdev, 0x66, cr66v);
		sis315_cr_write(sdev, 0x67, cr67v);
	}
	sr26 = sis315_sr_read(sdev, SIS315_SR_QUEUE);
	sis315_relock(sdev, lock);

	sdev->sr26 = SIS315_SR26_VRAM | sis315_sr26_size(sdev->qsize);
	WRITE_ONCE(sdev->wp, rp);
	if ((sr26 & ~0x02) != sdev->sr26)
		drm_warn(&sdev->drm, "engine reset: SR26 reads 0x%02x\n", sr26);
}

/*
 * Resets the engine (the vendor steps above), fails all pending fences,
 * then sets the queue and the 3D state up again when the engine is idle.
 * submit_lock held, the X server does not own the queue.
 */
int sis315_recover_locked(struct sis315_device *sdev, bool sr20, const char *why)
{
	struct drm_printer p = drm_info_printer(sdev->drm.dev);
	struct sis315_engine_regs r;
	bool idle;
	int ret;

	if (WARN_ON(sdev->engine_owner))
		return -EBUSY;
	sdev->recover_deferred = false;
	sdev->recover_last = jiffies;
	sis315_engine_regs(sdev, &r);
	drm_warn(&sdev->drm, "engine reset (%s%s), seq %llu..%llu lost\n", why,
		 sr20 ? ", SR20" : "", READ_ONCE(sdev->seq_retired) + 1,
		 READ_ONCE(sdev->seq_emitted));
	sis315_engine_regs_print(&p, "before", &r);

	WRITE_ONCE(sdev->hung, true);
	wake_up_all(&sdev->fence_queue);
	sis315_engine_reset(sdev, sr20);
	sis315_fence_fail_all(sdev);

	idle = !sis315_poll_idle_hw(sdev, 100) && sis315_hw_idle(sdev, true);
	sis315_engine_regs(sdev, &r);
	sis315_engine_regs_print(&p, "after", &r);
	if (!idle) {
		sdev->recover_failures++;
		drm_err(&sdev->drm, "engine reset failed, the engine stays hung\n");
		return -EIO;
	}

	sdev->last_progress = jiffies;
	WRITE_ONCE(sdev->hung, false);
	sdev->init_pending = sis315_has_3d(sdev);
	ret = sis315_engine_ready(sdev);
	if (ret && ret != -EAGAIN) {
		sdev->recover_failures++;
		drm_err(&sdev->drm, "engine reset: 3D init failed: %d\n", ret);
		return ret;
	}
	sis315_flip_restore_locked(sdev);
	sdev->recoveries++;
	drm_info(&sdev->drm, "engine reset done (%u so far)\n", sdev->recoveries);
	return 0;
}

static void sis315_recover_work(struct work_struct *work)
{
	struct sis315_device *sdev = container_of(work, struct sis315_device,
						  recover_work);

	mutex_lock(&sdev->submit_lock);
	if (READ_ONCE(sdev->hung)) {
		if (sdev->engine_owner)
			sdev->recover_deferred = true;
		else if (sis315_recover_locked(sdev, false, "lockup") == -EIO &&
			 READ_ONCE(sdev->recover_auto) == 2)
			sis315_recover_locked(sdev, true, "lockup");
	}
	mutex_unlock(&sdev->submit_lock);
}

/* Stops waiters and submissions; a new hang resets the engine once, at
 * most every SIS315_RECOVER_INTERVAL
 */
static void sis315_mark_hung(struct sis315_device *sdev)
{
	WRITE_ONCE(sdev->hung, true);
	wake_up_all(&sdev->fence_queue);
	if (READ_ONCE(sdev->recover_auto) &&
	    (!sdev->recoveries ||
	     time_after(jiffies, sdev->recover_last + SIS315_RECOVER_INTERVAL)))
		schedule_work(&sdev->recover_work);
}

/*
 * Debug only: a 3D register write header at an odd dword, the stream that
 * stopped the 2D engine on the board (DRIVER-NOTES.md), with a fence for
 * the lockup detection.  submit_lock held.
 */
int sis315_stall_test_locked(struct sis315_device *sdev)
{
	struct sis315_fence *f;
	u64 seqno = sdev->seq_emitted + 1;
	u32 dw[8] = {
		SIS315_NIL, SIS315_REG(SIS315_3D_ENDLIST), sdev->fam->endlist_val,
		SIS315_NIL,
		SIS315_REG(SIS315_FENCE_REG), lower_32_bits(seqno),
		SIS315_NIL_3D, SIS315_NIL_3D,
	};
	int ret;

	if (!sis315_has_3d(sdev) || sdev->engine_owner)
		return -EBUSY;
	if (READ_ONCE(sdev->hung))
		return -EIO;
	ret = sis315_engine_ready(sdev);
	if (ret)
		return ret;
	f = sis315_fence_alloc();
	if (!f)
		return -ENOMEM;
	ret = sis315_emit(sdev, dw, ARRAY_SIZE(dw));
	if (ret) {
		kfree(f);
		return ret;
	}
	drm_warn(&sdev->drm, "stall test stream queued, seq %llu\n", seqno);
	dma_fence_put(sis315_fence_publish(sdev, f, seqno));
	return 0;
}

/* Engine state for debugfs */
void sis315_engine_dump(struct sis315_device *sdev, struct drm_printer *p)
{
	struct sis315_engine_regs r;

	if (!sdev->mmio || !sdev->relio || !sdev->chip) {
		drm_err(&sdev->drm, "device %px: mmio %px relio %px chip %px\n",
			sdev, sdev->mmio, sdev->relio, sdev->chip);
		return;
	}
	sis315_engine_regs(sdev, &r);
	sis315_engine_regs_print(p, "engine", &r);
	drm_printf(p, "sw wp 0x%x, seq emitted %llu retired %llu, hung %d, owner %s\n",
		   READ_ONCE(sdev->wp), READ_ONCE(sdev->seq_emitted),
		   READ_ONCE(sdev->seq_retired), READ_ONCE(sdev->hung),
		   READ_ONCE(sdev->engine_owner) ? "X server" : "kernel");
	drm_printf(p, "resets %u, failed %u, automatic %d, deferred %d\n",
		   sdev->recoveries, sdev->recover_failures,
		   READ_ONCE(sdev->recover_auto), sdev->recover_deferred);
}

/* ================================================================
 * Init
 */

int sis315_queue_init(struct sis315_device *sdev)
{
	struct pci_dev *pdev = to_pci_dev(sdev->drm.dev);

	spin_lock_init(&sdev->fence_lock);
	INIT_LIST_HEAD(&sdev->fence_list);
	init_waitqueue_head(&sdev->fence_queue);
	timer_setup(&sdev->fence_timer, sis315_fence_timer, 0);
	INIT_WORK(&sdev->recover_work, sis315_recover_work);
	hrtimer_setup(&sdev->poll_timer, sis315_poll_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_SOFT);
	sdev->fence_context = dma_fence_context_alloc(1);

	sdev->qmask = sdev->qsize - 1;
	sdev->qoffset = sdev->vram_size - sdev->qsize;
	sdev->ring = devm_ioremap_wc(&pdev->dev, sdev->fb_base + sdev->qoffset,
				     sdev->qsize);
	if (!sdev->ring)
		return -ENOMEM;

	/* An engine left stopped by an earlier session is reset first */
	if (sdev->recover_auto && sis315_poll_idle_hw(sdev, 200)) {
		struct drm_printer p = drm_info_printer(sdev->drm.dev);
		struct sis315_engine_regs r;

		sis315_engine_regs(sdev, &r);
		drm_warn(&sdev->drm, "engine not idle at load, resetting it\n");
		sis315_engine_regs_print(&p, "before", &r);
		sis315_engine_reset(sdev, false);
		sdev->recover_last = jiffies;
		if (sis315_poll_idle_hw(sdev, 100)) {
			sdev->recover_failures++;
			drm_err(&sdev->drm, "engine reset failed\n");
		} else {
			sdev->recoveries++;
		}
		sis315_engine_regs(sdev, &r);
		sis315_engine_regs_print(&p, "after", &r);
	}
	return sis315_queue_setup(sdev);
}

void sis315_queue_fini(struct sis315_device *sdev)
{
	WRITE_ONCE(sdev->recover_auto, 0);
	timer_delete_sync(&sdev->fence_timer);
	cancel_work_sync(&sdev->recover_work);
	hrtimer_cancel(&sdev->poll_timer);
	sis315_fence_fail_all(sdev);
}
