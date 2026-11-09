// SPDX-License-Identifier: GPL-2.0-only
/*
 * SGI VPro (Odyssey): command ports, DBE display port, HEART flow control,
 * host write region fences and the GFX_INITIALIZE microcode load.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/irqdomain.h>
#include <linux/module.h>
#include <linux/sched.h>
#include <linux/workqueue.h>

#include <drm/drm_print.h>

#include "odyssey_drv.h"

static bool odsy_cfifo_poll = true;
module_param_named(cfifo_poll, odsy_cfifo_poll, bool, 0644);
MODULE_PARM_DESC(cfifo_poll, "Wait for the command FIFO low water bit (+0x1064 bit 17, odysseyfb) every 32 words (default on)");

static bool odsy_uport_poll;
module_param_named(uport_poll, odsy_uport_poll, bool, 0644);
MODULE_PARM_DESC(uport_poll, "Low water poll on the user port also with the HEART high-water interrupt (default off; without the interrupt the user port is always polled)");

static bool odsy_qstore = true;
module_param_named(qstore, odsy_qstore, bool, 0444);
MODULE_PARM_DESC(qstore, "Command words as 64-bit stores, two per store (default on)");

static bool odsy_fc_sample;
module_param_named(fc_sample, odsy_fc_sample, bool, 0644);
MODULE_PARM_DESC(fc_sample, "Sample HEART FC0 credits before every user port chunk into odyssey_stats (default off)");

#define CHUNK	32

/* HEART FC0 credit counter (doublewords, 3D §12j) and status bit 12 */
static void odsy_fc_sample_credits(struct odsy_device *odsy)
{
	u64 cr = __raw_readq(odsy->heart + HEART_FC0_CR_CNT);
	u64 st = __raw_readq(odsy->heart + HEART_STATUS);

	odsy_stat(odsy, ODSY_ST_FC_SAMPLES, 1);
	odsy_stat(odsy, ODSY_ST_FC_CR_SUM, cr);
	odsy_stat(odsy, cr < 0x45 ? ODSY_ST_FC_CR_LT69 : cr < 0x80 ? ODSY_ST_FC_CR_LT128 :
			cr < 0x100 ? ODSY_ST_FC_CR_LT256 : cr == 0x100 ? ODSY_ST_FC_CR_FULL :
			ODSY_ST_FC_CR_OVER, 1);
	if (st & BIT(12))
		odsy_stat(odsy, ODSY_ST_FC_CR_OUT, 1);
}

static unsigned int odsy_hang_timeout = 15;
module_param_named(hang_timeout, odsy_hang_timeout, uint, 0644);
MODULE_PARM_DESC(hang_timeout, "Seconds a fence may stay unreached before the board counts as hung and every waiter fails (default 15, 0: wait forever)");

/*
 * odsy_poll_dfifo_level: while level > n, 5 us, 10000 tries (S + T); past
 * those the wait sleeps on until hang_timeout, a failure would cut the
 * caller's burst on a board that still drains
 */
int odsy_poll_level(struct odsy_device *odsy, u32 n)
{
	u64 start = 0;
	int i;

	for (i = 0; ; i++) {
		if (ODSY_STRAP_LEVEL(odsy_rd(odsy, ODSY_STRAP)) <= n)
			return 0;
		if (READ_ONCE(odsy->gone) || READ_ONCE(odsy->dead))
			return -EIO;
		if (i < 10000) {
			udelay(5);
			continue;
		}
		if (!start)
			start = ktime_get_ns();
		else if (odsy_hang_timeout &&
			 ktime_get_ns() - start > odsy_hang_timeout * (u64)NSEC_PER_SEC)
			break;
		usleep_range(50, 100);
	}
	drm_err_once(&odsy->drm, "FIFO level stays above %u (+0x106c %08x)\n", n,
		     odsy_rd(odsy, ODSY_STRAP));
	return -ETIMEDOUT;
}


/*
 * Above low water the board still works through queued batches (500x500
 * fills take 1 ms each): giving up after 50 ms cut the writer's batch in the
 * middle and stopped the board.  Only a board stopped or above low water
 * for hang_timeout fails the write.
 */
static int odsy_wait_lowater(struct odsy_device *odsy)
{
	u64 start = ktime_get_ns();
	int i;

	for (i = 0; ; i++) {
		if (odsy_rd(odsy, ODSY_STATUS0) & ODSY_STATUS0_CFIFO_LW)
			return 0;
		if (READ_ONCE(odsy->gone) || READ_ONCE(odsy->dead))
			return -EIO;
		if (odsy_hang_timeout &&
		    ktime_get_ns() - start > odsy_hang_timeout * (u64)NSEC_PER_SEC)
			break;
		if (i < 200)
			udelay(5);
		else
			usleep_range(50, 100);
	}
	drm_err_once(&odsy->drm, "command FIFO stays above low water (+0x1064 %08x)\n",
		     odsy_rd(odsy, ODSY_STATUS0));
	return -ETIMEDOUT;
}

static int odsy_wait_cfifo(struct odsy_device *odsy)
{
	return READ_ONCE(odsy_cfifo_poll) ? odsy_wait_lowater(odsy) : 0;
}

/* HEART flow control instead of the poll: a high water stall waits for low water once */
static int odsy_fc_throttle(struct odsy_device *odsy)
{
	int ret;

	if (!READ_ONCE(odsy->fc_stalled))
		return 0;
	ret = odsy_wait_lowater(odsy);
	WRITE_ONCE(odsy->fc_stalled, false);
	enable_irq(odsy->fc_virq);
	return ret;
}

static int odsy_port_burst(struct odsy_device *odsy, u32 port, const u32 *w, u32 n, bool level)
{
	void __iomem *p = port == ODSY_USER_PORT ? odsy->uport : odsy->mmio + port;
	u32 i, j;
	int ret;

	for (i = 0; i < n; i += CHUNK) {
		if (port == ODSY_USER_PORT && READ_ONCE(odsy_fc_sample))
			odsy_fc_sample_credits(odsy);
		ret = level ? odsy_poll_level(odsy, 0) : 0;
		/* with the interrupt HEART throttles the user port, uport_poll=1 polls (the interrupt counts) */
		if (!ret && port == ODSY_USER_PORT && odsy->fc_virq && !READ_ONCE(odsy_uport_poll)) {
			ret = odsy_fc_throttle(odsy);
		} else if (!ret) {
			ret = odsy_wait_cfifo(odsy);
			if (port == ODSY_USER_PORT && odsy->fc_virq && READ_ONCE(odsy->fc_stalled)) {
				WRITE_ONCE(odsy->fc_stalled, false);
				enable_irq(odsy->fc_virq);
			}
		}
		if (ret)
			return ret;
		u32 end = min(n, i + CHUNK), kind = port == ODSY_USER_PORT ? ODSY_TR_USER : ODSY_TR_KERNEL;
		unsigned long flags;

		spin_lock_irqsave(&odsy->port_lock, flags);

		/* 64-bit stores deliver the high word first (3D §2, T): half the XIO writes */
		for (j = i; odsy_qstore && j + 1 < end; j += 2) {
			odsy_trace_store(odsy, kind, port, 4, w[j]);
			odsy_trace_store(odsy, kind, port, 4, w[j + 1]);
			__raw_writeq((u64)w[j] << 32 | w[j + 1], p);
		}
		for (; j < end; j++) {
			odsy_trace_store(odsy, kind, port, 4, w[j]);
			__raw_writel(w[j], p);
		}
		wmb();
		spin_unlock_irqrestore(&odsy->port_lock, flags);
	}
	return 0;
}

void odsy_sublog_add(struct odsy_device *odsy, u32 port, u64 seq, const u32 *w, u32 n)
{
	struct odsy_sublog *l = &odsy->sublog[(u32)atomic_inc_return(&odsy->sublog_pos) %
					       ARRAY_SIZE(odsy->sublog)];
	u32 i;

	l->ts = ktime_get_ns();
	l->port = port;
	l->ctx = odsy->trace_ctx;
	l->seq = seq;
	l->n = n;
	for (i = 0; i < 4; i++) {
		l->head[i] = i < n ? w[i] : 0;
		l->tail[i] = n >= 4 ? w[n - 4 + i] : 0;
	}
}

static void odsy_sublog_dump(struct odsy_device *odsy)
{
	u32 pos = atomic_read(&odsy->sublog_pos), i;

	for (i = 23; i != ~0u; i--) {
		const struct odsy_sublog *l = &odsy->sublog[(pos - i) % ARRAY_SIZE(odsy->sublog)];

		if (!l->n)
			continue;
		drm_err(&odsy->drm, "submit -%u: %s ctx %u seq %llu n %u %08x %08x %08x %08x .. %08x %08x %08x %08x +%llu us\n",
			i, l->port ? "user" : "kernel", l->ctx, l->seq, l->n,
			l->head[0], l->head[1], l->head[2], l->head[3],
			l->tail[0], l->tail[1], l->tail[2], l->tail[3],
			(ktime_get_ns() - l->ts) / 1000);
	}
}

/* kernel port bursts with the level poll IRIX does (odsyInitCfifo, odsyDMAOp) */
int odsy_kport_write(struct odsy_device *odsy, const u32 *w, u32 n)
{
	int ret;

	odsy_sublog_add(odsy, 0, odsy->emitted[ODSY_PORT_KERNEL], w, n);

	mutex_lock(&odsy->hw_lock);
	ret = odsy_port_burst(odsy, ODSY_KERNEL_PORT, w, n, true);
	mutex_unlock(&odsy->hw_lock);
	return ret;
}

struct uport_work {
	struct odsy_device *odsy;
	const u32 *w;
	u32 n;
};

static long uport_fn(void *arg)
{
	struct uport_work *uw = arg;

	return odsy_port_burst(uw->odsy, ODSY_USER_PORT, uw->w, uw->n, false);
}

/*
 * Client streams: the user port +0x100000 is the address HEART flow control
 * throttles (3D §4: FC0_ADDR); the CPU attached to it is fc_cpu, the writer
 * runs there.  Without flow control the kernel port takes them.
 */
int odsy_uport_write(struct odsy_device *odsy, const u32 *w, u32 n)
{
	struct uport_work uw = { odsy, w, n };

	odsy_sublog_add(odsy, 1, odsy->emitted[ODSY_PORT_USER], w, n);
	if (!odsy->fc)
		return odsy_kport_write(odsy, w, n);
	/* a writer on the flow control CPU stays there for the burst (no sleep in it) */
	migrate_disable();
	if (raw_smp_processor_id() == odsy->fc_cpu) {
		long ret = uport_fn(&uw);

		migrate_enable();
		return ret;
	}
	migrate_enable();
	odsy_stat(odsy, ODSY_ST_UPORT_XCPU, 1);
	return work_on_cpu(odsy->fc_cpu, uport_fn, &uw);
}

static void odsy_dbe_store(struct odsy_device *odsy, u32 hi, u32 lo)
{
	odsy_trace_store(odsy, ODSY_TR_DBE, ODSY_DBE_PORT, 8, (u64)hi << 32 | lo);
	__raw_writeq((u64)hi << 32 | lo, odsy->mmio + ODSY_DBE_PORT);
}

/* one register: (3 << 28) | (reg << 14) | 1, value; one 64-bit store (MS §2) */
int odsy_dbe_write(struct odsy_device *odsy, u32 reg, u32 val)
{
	int ret;

	lockdep_assert_held(&odsy->hw_lock);
	ret = odsy_poll_level(odsy, 0);
	odsy_dbe_store(odsy, DBE_HDR(3, reg, 1), val);
	wmb();
	return ret;
}

/* opcode 7 single word (cursor enable, LUT: X ref, T; meaning not decoded) */
int odsy_dbe_op7(struct odsy_device *odsy, u32 reg, u32 val)
{
	int ret;

	lockdep_assert_held(&odsy->hw_lock);
	ret = odsy_poll_level(odsy, 0);
	odsy_dbe_store(odsy, DBE_HDR(7, reg, 1), val);
	wmb();
	return ret;
}

/* a word stream (headers and data) as 64-bit stores, n even; level 0 every 16 stores */
int odsy_dbe_stream(struct odsy_device *odsy, const u32 *w, u32 n)
{
	u32 i;
	int ret;

	lockdep_assert_held(&odsy->hw_lock);
	if (n & 1)
		return -EINVAL;
	for (i = 0; i < n; i += 2) {
		if (!(i % 32)) {
			ret = odsy_poll_level(odsy, 0);
			if (ret)
				return ret;
		}
		odsy_dbe_store(odsy, w[i], w[i + 1]);
	}
	wmb();
	return 0;
}

u32 odsy_dbe_read(struct odsy_device *odsy, u32 reg)
{
	return odsy_rd(odsy, ODSY_DBE_RD(reg));
}

/*
 * Fences: token packet 0x10a5a, slot, value; the board writes the 16-bit
 * value at host write region + 2 * slot (3D §5, T path, I device side).
 * Slot without bit 15: no Ssync interrupt is requested, the CPU polls (as
 * libGLcore's __glOdyGetFromHardware does).
 */
static const u32 odsy_slot[ODSY_NPORTS] = {
	[ODSY_PORT_KERNEL] = ODSY_SLOT_KERNEL,
	[ODSY_PORT_USER] = ODSY_SLOT_USER,
};

static void odsy_fence_update(struct odsy_device *odsy, enum odsy_port port)
{
	u16 h = READ_ONCE(((u16 *)odsy->hwr)[odsy_slot[port]]);
	u64 e = READ_ONCE(odsy->emitted[port]);
	u64 c = e - (u16)((u16)e - h);

	if (c <= e && c > READ_ONCE(odsy->retired[port])) {
		WRITE_ONCE(odsy->retired[port], c);
		WRITE_ONCE(odsy->progress_ns[port], ktime_get_ns());
	}
}

bool odsy_fence_passed(struct odsy_device *odsy, enum odsy_port port, u64 seq)
{
	if (READ_ONCE(odsy->gone))
		return true;
	rmb();
	odsy_fence_update(odsy, port);
	return READ_ONCE(odsy->retired[port]) >= seq;
}


static void odsy_fc_detach(struct odsy_device *odsy);

/*
 * A hung pipe as IRIX's FIFO watchdog sees it (odsyFifoTimeout, 0x5dc
 * ticks): the board is stopped (odsy_teardown: no further work, interrupts
 * and flow control off) and every waiter fails, so no client stays blocked;
 * a new X server and module load re-initialize it (3D reference 12l).
 */
static void odsy_board_hung(struct odsy_device *odsy, enum odsy_port port, u64 seq)
{
	if (!READ_ONCE(odsy->dead)) {
		drm_err(&odsy->drm, "%s port fence %llu not reached for %u s (board wrote %04x): flags %08x status0 %08x +0x106c %08x\n",
			port == ODSY_PORT_KERNEL ? "kernel" : "user", seq, odsy_hang_timeout,
			((u16 *)odsy->hwr)[odsy_slot[port]],
			odsy_rd(odsy, ODSY_FLAGS), odsy_rd(odsy, ODSY_STATUS0), odsy_rd(odsy, ODSY_STRAP));
		odsy_sublog_dump(odsy);
		if (odsy->fc)
			odsy_fc_detach(odsy);
	}
	odsy_board_stop(odsy, "board hung", seq, odsy_hang_timeout);
	wake_up_all(&odsy->fence_wq);
	wake_up_all(&odsy->swap_wq);
}

/*
 * timeout_ns < 0 waits without a limit (a warning every 5 s, the board
 * counts as hung after hang_timeout), interruptible unless intr is false;
 * the KMS upload waits uninterruptibly with a limit.
 */
static int __odsy_fence_wait(struct odsy_device *odsy, enum odsy_port port, u64 seq,
			     s64 timeout_ns, bool intr)
{
	s64 limit = min_t(s64, timeout_ns, 3600LL * NSEC_PER_SEC);
	ktime_t start = ktime_get(), warn = ktime_add_ns(start, NSEC_PER_SEC);
	ktime_t end = ktime_add_ns(start, limit < 0 ? 0 : limit);

	if (seq > READ_ONCE(odsy->emitted[port]))
		return -EINVAL;
	while (!odsy_fence_passed(odsy, port, seq)) {
		if (READ_ONCE(odsy->gone) || READ_ONCE(odsy->dead))
			return -EIO;
		if (timeout_ns >= 0 && ktime_after(ktime_get(), end))
			return -ETIMEDOUT;
		/* since the port last made progress: interrupted waiters retry */
		if (timeout_ns < 0 && odsy_hang_timeout &&
		    ktime_get_ns() - READ_ONCE(odsy->progress_ns[port]) >=
		    odsy_hang_timeout * (u64)NSEC_PER_SEC) {
			odsy_board_hung(odsy, port, seq);
			return -EIO;
		}
		if (timeout_ns < 0 && ktime_after(ktime_get(), warn)) {
			drm_warn(&odsy->drm, "%s port fence %llu not reached for %lld s (slot %04x)\n",
				 port == ODSY_PORT_KERNEL ? "kernel" : "user", seq,
				 ktime_ms_delta(ktime_get(), start) / 1000,
				 ((u16 *)odsy->hwr)[odsy_slot[port]]);
			warn = ktime_add_ns(warn, 5LL * NSEC_PER_SEC);
		}
		if (intr && signal_pending(current))
			return -ERESTARTSYS;
		/*
		 * a read from the board pushes its posted fence write to host
		 * memory, as libGLcore reads +0x120004 after a token (3D 12i, T):
		 * the last token before an idle pipe stayed unseen for 15 s
		 */
		odsy_rd(odsy, ODSY_STATUS0);
		if (odsy_fence_passed(odsy, port, seq))
			break;
		/* Ssync wakes the waiters; the poll stays as the fallback */
		if (odsy->irq && intr)
			wait_event_interruptible_timeout(odsy->fence_wq,
							 odsy_fence_passed(odsy, port, seq),
							 msecs_to_jiffies(10));
		else if (odsy->irq)
			wait_event_timeout(odsy->fence_wq, odsy_fence_passed(odsy, port, seq),
					   msecs_to_jiffies(10));
		else
			usleep_range(20, 100);
	}
	return 0;
}

int odsy_fence_wait(struct odsy_device *odsy, enum odsy_port port, u64 seq, s64 timeout_ns)
{
	ktime_t t0;
	int ret;

	if (odsy_fence_passed(odsy, port, seq))
		return 0;
	t0 = ktime_get();
	ret = __odsy_fence_wait(odsy, port, seq, timeout_ns, true);
	odsy_stat(odsy, ODSY_ST_FENCE_WAIT, 1);
	odsy_stat(odsy, ODSY_ST_FENCE_WAIT_NS, ktime_to_ns(ktime_sub(ktime_get(), t0)));
	return ret;
}

int odsy_fence_wait_kernel(struct odsy_device *odsy, enum odsy_port port, u64 seq, s64 timeout_ns)
{
	return __odsy_fence_wait(odsy, port, seq, timeout_ns, false);
}

/* token slot word: bit 15 requests the Ssync interrupt (3D §5, I device side) */
u32 odsy_slot_word(struct odsy_device *odsy, enum odsy_port port)
{
	return odsy_slot[port] | (odsy->irq ? 0x8000 : 0);
}

/* the 16-bit value tells completions apart while fewer than 0x8000 are in flight */
int odsy_fence_room(struct odsy_device *odsy, enum odsy_port port)
{
	u64 seq = odsy->emitted[port] + 1;

	if (seq - READ_ONCE(odsy->retired[port]) < 0x4000)
		return 0;
	return odsy_fence_wait(odsy, port, seq - 0x3000, -1);
}

/* caller holds submit_lock; the token goes out on its own port, nothing without room */
/*
 * Every fence emitted: an idle port's first one starts the hang clock (else
 * a client computing for longer than hang_timeout, e.g. piglit tex3d-maxsize
 * in software, found the clock run out at its next fence and the watchdog
 * stopped a working board)
 */
void odsy_fence_advance(struct odsy_device *odsy, enum odsy_port port, u64 seq)
{
	odsy_fence_update(odsy, port);
	if (READ_ONCE(odsy->retired[port]) >= odsy->emitted[port])
		WRITE_ONCE(odsy->progress_ns[port], ktime_get_ns());
	WRITE_ONCE(odsy->emitted[port], seq);
}

int odsy_fence_emit(struct odsy_device *odsy, enum odsy_port port, u64 *out)
{
	u64 seq = odsy->emitted[port] + 1;
	u32 w[3] = { CMD_TOKEN, odsy_slot_word(odsy, port), seq & 0xffff };
	int ret = odsy_fence_room(odsy, port);

	if (ret)
		return ret;
	odsy_fence_advance(odsy, port, seq);
	if (port == ODSY_PORT_KERNEL)
		ret = odsy_kport_write(odsy, w, 3);
	else
		ret = odsy_uport_write(odsy, w, 3);
	if (out)
		*out = seq;
	return ret;
}

static bool odsy_fc_irq_on = true;
module_param_named(fc_irq, odsy_fc_irq_on, bool, 0444);
MODULE_PARM_DESC(fc_irq, "HEART flow control high-water interrupt (needs the IP30 ip30_heart_flow_ctrl_irq kernel, default on); without it client streams take the kernel port");

int ip30_heart_flow_ctrl_irq(unsigned int n);

/* odsyHiwaterInterrupt's test: 0x228 bytes of credits back within 10 x 1 us (3D §12j, S) */
#define ODSY_FC_CREDITS_MIN	(0x228 / 8)

static irqreturn_t odsy_fc_hiwater(int irq, void *arg)
{
	struct odsy_device *odsy = arg;
	int i;

	odsy_stat(odsy, ODSY_ST_FC_HIWATER, 1);
	for (i = 0; i < 10; i++) {
		if (__raw_readq(odsy->heart + HEART_FC0_CR_CNT + 8 * odsy->fc_cpu) >=
		    ODSY_FC_CREDITS_MIN)
			return IRQ_HANDLED;
		udelay(1);
	}
	/* masked until the writer saw low water (no storm while the credits are out) */
	disable_irq_nosync(irq);
	WRITE_ONCE(odsy->fc_stalled, true);
	odsy_stat(odsy, ODSY_ST_FC_STALL, 1);
	return IRQ_HANDLED;
}

/* HEART vector fc_cpu + 1 (gfx_flow_alloc, 3D §12j), from the IP30 kernel if it hands it out */
static void odsy_fc_irq_init(struct odsy_device *odsy)
{
	int (*get)(unsigned int) = symbol_get(ip30_heart_flow_ctrl_irq);
	int virq, ret;

	if (!get) {
		drm_warn(&odsy->drm, "kernel without ip30_heart_flow_ctrl_irq: client streams through the kernel port\n");
		return;
	}
	virq = get(odsy->fc_cpu);
	symbol_put(ip30_heart_flow_ctrl_irq);
	if (virq <= 0) {
		drm_warn(&odsy->drm, "no HEART flow control interrupt (%d): kernel port\n", virq);
		return;
	}
	irq_set_affinity(virq, cpumask_of(odsy->fc_cpu));
	ret = request_irq(virq, odsy_fc_hiwater, 0, "odyssey-fc", odsy);
	if (ret) {
		irq_domain_free_irqs(virq, 1);
		drm_warn(&odsy->drm, "HEART flow control interrupt %d: %d, kernel port\n", virq, ret);
		return;
	}
	odsy->fc_virq = virq;
	drm_info(&odsy->drm, "HEART flow control high-water interrupt %d on CPU %d\n", virq,
		 odsy->fc_cpu);
}

static void odsy_fc_irq_fini(struct odsy_device *odsy)
{
	if (!odsy->fc_virq)
		return;
	if (odsy->fc_stalled)
		enable_irq(odsy->fc_virq);
	free_irq(odsy->fc_virq, odsy);
	irq_domain_free_irqs(odsy->fc_virq, 1);
	odsy->fc_virq = 0;
}

/* HEART flow control for the user port, as gfx_flow_init/alloc/attach_me (3D §4, T) */
static void odsy_fc_attach(struct odsy_device *odsy)
{
	u64 addr = 0x000fff0000000000ull | (u32)(IP30_SWIN_BASE(odsy->widget) + ODSY_USER_PORT);
	u64 mode;

	__raw_writeq(0x45, odsy->heart + HEART_FC_MODE);
	__raw_writeq(2, odsy->heart + HEART_CLR_ISR);
	__raw_writeq(4, odsy->heart + HEART_CLR_ISR);
	__raw_writeq(0x3e8, odsy->heart + HEART_FC_TIMER_LIMIT);
	__raw_writeq(0x100, odsy->heart + HEART_FC0_CR_CNT);
	__raw_writeq(addr, odsy->heart + HEART_FC0_ADDR);
	/* the attached CPU's bit: 0x100 for the traced CPU 0 */
	mode = __raw_readq(odsy->heart + HEART_FC_MODE);
	__raw_writeq(mode | 0x100, odsy->heart + HEART_FC_MODE);
	wmb();
	/*
	 * bit 23, HEART (widget 8) as the target of the credit returns in
	 * bits 20..17, TNUM 24 + CPU in 16..12, 0xc8 (gf_OdsyInitialize, 3D
	 * §12j, S); the traced 0x8180c8 lost the target to an emulator stub
	 */
	odsy_wr(odsy, ODSY_FC_ATTACH, (8u << 17) | 0x800000 | ((24u + odsy->fc_cpu) << 12) | 0xc8);
	odsy_wr(odsy, ODSY_FC_DETACH, 0);
}

static void odsy_fc_detach(struct odsy_device *odsy)
{
	odsy_wr(odsy, ODSY_FC_DETACH, 1);
	odsy_rd(odsy, ODSY_STRAP);
	__raw_writeq(0xc00, odsy->heart + HEART_FC_MODE);
	wmb();
}

static int odsy_hwr_init(struct odsy_device *odsy)
{
	struct device *dev = odsy->drm.dev;
	dma_addr_t bus;
	void *cpu;

	/* 64 KiB aligned part of twice the size, as odsyInitHwWrRgn */
	cpu = dmam_alloc_coherent(dev, 2 * ODSY_HWR_SIZE, &bus, GFP_KERNEL);
	if (!cpu)
		return -ENOMEM;
	odsy->hwr_bus = ALIGN(bus, ODSY_HWR_SIZE);
	odsy->hwr = cpu + (odsy->hwr_bus - bus);
	memset(odsy->hwr, 0, ODSY_HWR_SIZE);
	wmb();
	odsy_wr(odsy, ODSY_HWR_HI, upper_32_bits(odsy->hwr_bus));
	odsy_wr(odsy, ODSY_HWR_LO, lower_32_bits(odsy->hwr_bus));
	return 0;
}

int odsy_hw_init(struct odsy_device *odsy)
{
	struct device *dev = odsy->drm.dev;
	int ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(40));
	if (ret)
		return ret;
	ret = odsy_hwr_init(odsy);
	if (ret)
		return ret;
	odsy->stage_size = 256 * 1024;
	odsy->stage = dmam_alloc_coherent(dev, odsy->stage_size, &odsy->stage_bus, GFP_KERNEL);
	if (!odsy->stage)
		return -ENOMEM;
	if (odsy->fc) {
		odsy->fc_cpu = 0;
		odsy_fc_attach(odsy);
		if (odsy_fc_irq_on)
			odsy_fc_irq_init(odsy);
		/*
		 * attached without the high-water interrupt HEART lost user port
		 * words (X glyph rows, then a stopped board): the kernel port
		 */
		if (!odsy->fc_virq) {
			odsy_fc_detach(odsy);
			odsy->fc = false;
		}
	}
	return 0;
}

void odsy_hw_fini(struct odsy_device *odsy)
{
	odsy_fc_irq_fini(odsy);
	if (odsy->fc)
		odsy_fc_detach(odsy);
	odsy_wr(odsy, ODSY_HWR_LO, 0);
	odsy_wr(odsy, ODSY_HWR_HI, 0);
}

/*
 * GFX_INITIALIZE without the Crossbow link reset and the display reset
 * (odsyLowLevelReset, odsyInitDBE): the widget registers of odsyReset, the
 * +0x1084 pulse, then the odsyInitCfifo kernel FIFO stream with the Buzz
 * microcode (3D §3-4, kernel-boot report, T).
 *
 * sgi/odyssey_buzz.bin: the 2048 instruction table buzz_ucode from the
 * .data of odsy_init.o in IRIX 6.5.22 IP30boot/odyssey.a, 12 bytes per
 * 96-bit instruction, big-endian, instruction 0 first (its first 2047
 * instructions equal /usr/gfx/ucode/ODSY/buzz_xform.bin).  Files of up to
 * 2048 whole instructions are accepted.
 */
static const u32 odsy_reset_regs[][2] = {
	{ 0x103c, 0xffffffff }, { 0x101c, 0xffffffff }, { 0x1044, 0 }, { 0x104c, 0 },
	{ 0x1054, 0 }, { 0x105c, 0 }, { 0x1074, 0 }, { 0x107c, 0 }, { 0x108c, 0 },
	{ 0x109c, 0 }, { 0x10a4, 0 }, { 0x10ac, 0 }, { 0x401c, 0 }, { 0x4024, 0 },
	{ 0x402c, 0 }, { 0x4034, 0 }, { 0x403c, 0 }, { 0x4044, 0x1c08c },
	{ 0x4014, 0x1840012 }, { 0x404c, 0 }, { 0x4054, 0 }, { 0x405c, 0 },
	{ 0x10bc, 0 }, { 0x10cc, 0xffffffff },
};

static const u32 odsy_reset_regs2[][2] = {
	{ 0x1044, 0 }, { 0x103c, 0xffffffff }, { 0x1074, 0 }, { 0x1084, 0 }, { 0x1084, 1 },
	{ 0x1084, 0 }, { 0x101c, 0xffffffff },
};

/*
 * odsyReset's SDRAM configuration +0x1004 (variants reference §1, S; T for
 * 32/64/128 MiB, code 3 and 4 banks/CAS 2): bits 22..19 = board+0x314 (8 in
 * every trace, source not decoded), bit 2 four banks, bit 1 CAS latency 2,
 * bits 4..3 size (code 3 as 128 MiB), then the bit 5 and bit 8 pulses with
 * odsy_usdelay(400) after all but the repeated write (odsyReset 0x2048..0x20d4, S).
 */
static void odsy_sdram_config(struct odsy_device *odsy)
{
	static const u32 size_code[] = { 0, 1, 2, 2 };
	u32 c = 0x400000 | size_code[ODSY_STRAP_MEM(odsy->strap)] << 3;

	if (odsy->strap & ODSY_STRAP_BANKS4)
		c |= BIT(2);
	if (odsy->strap & ODSY_STRAP_CAS2)
		c |= BIT(1);
	odsy_wr(odsy, 0x1004, 0x400000);
	odsy_wr(odsy, 0x1004, c);
	udelay(400);
	odsy_wr(odsy, 0x1004, c | BIT(5));
	udelay(400);
	odsy_wr(odsy, 0x1004, c | BIT(5));
	odsy_wr(odsy, 0x1004, c);
	udelay(400);
	odsy_wr(odsy, 0x1004, c | BIT(8));
	udelay(400);
}

static int odsy_wait_strap_idle(struct odsy_device *odsy)
{
	int i;

	for (i = 0; i < 200000; i++) {
		if (!ODSY_STRAP_BUSY(odsy_rd(odsy, ODSY_STRAP)))
			return 0;
		udelay(5);
	}
	return -ETIMEDOUT;
}

#define CFIFO_HEAD1	14	/* head words up to and including 0x10046 */

static u32 ucode_word(u32 base, u32 v)
{
	return base | (v & 0x3ff) | (v >> 10) << 23;
}

int odsy_ucode_init(struct odsy_device *odsy)
{
	static const u32 head[] = {
		0x00010854, 0, 0x0fffffff,
		0x000006b0, 0, 0x000006b1, 0x100, 0x000006b3, 0x5e50, 0x000006b2, 0x7dc0,
		0x000007b5, 1, 0x00010046, 0x2e008380, 0x2600807f,
	};
	static const u32 tail[] = { 0x000007f0, 0x3b9aca00, 0x00000740, 0x1c0 };
	const struct firmware *fw;
	u32 *w, n = 0, ninst, i, k, id;
	int ret;

	ret = request_firmware(&fw, "sgi/odyssey_buzz.bin", odsy->drm.dev);
	if (ret)
		return ret;
	ninst = fw->size / 12;
	ret = -EINVAL;
	if (!ninst || fw->size % 12 || ninst > 2048)
		goto out_fw;
	ret = -ENOMEM;
	w = kvmalloc_array(ARRAY_SIZE(head) + 1 + ninst * 6 + ARRAY_SIZE(tail) + 40 * 17 + 5,
			   sizeof(u32), GFP_KERNEL);
	if (!w)
		goto out_fw;

	mutex_lock(&odsy->hw_lock);
	odsy_wr(odsy, ODSY_WID_CONTROL, 0x4200 | odsy->widget);
	odsy_wr(odsy, ODSY_FLAGS_EN, 0x400000);
	for (i = 0; i < ARRAY_SIZE(odsy_reset_regs); i++)
		odsy_wr(odsy, odsy_reset_regs[i][0], odsy_reset_regs[i][1]);
	odsy_sdram_config(odsy);
	for (i = 0; i < ARRAY_SIZE(odsy_reset_regs2); i++)
		odsy_wr(odsy, odsy_reset_regs2[i][0], odsy_reset_regs2[i][1]);
	ret = odsy_wait_strap_idle(odsy);
	if (!ret) {
		odsy_wr(odsy, ODSY_PULSE, 0);
		odsy_wr(odsy, ODSY_PULSE, 1);
		odsy_wr(odsy, ODSY_PULSE, 0);
	}
	mutex_unlock(&odsy->hw_lock);
	if (ret) {
		drm_err(&odsy->drm, "+0x106c bits 15..7 stay set (%08x)\n", odsy_rd(odsy, ODSY_STRAP));
		goto out;
	}
	if (odsy->fc)
		odsy_fc_attach(odsy);

	/*
	 * odsyInitCfifo order (kernel boot, T): the stream up to 0x10046, a
	 * HEART_STATUS read, then the +0x201594 check (0x003d0046 is the
	 * emulator's value, M), then 0x2e008380 0x2600807f and the microcode.
	 */
	ret = odsy_kport_write(odsy, head, CFIFO_HEAD1);
	if (ret)
		goto out;
	__raw_readq(odsy->heart + HEART_STATUS);
	id = odsy_rd(odsy, ODSY_CFIFO_ID);
	if (id != 0x003d0046)
		drm_warn(&odsy->drm, "+0x201594 reads %08x, IRIX expects 003d0046\n", id);
	memcpy(w, head + CFIFO_HEAD1, sizeof(head) - CFIFO_HEAD1 * sizeof(u32));
	n = ARRAY_SIZE(head) - CFIFO_HEAD1;
	w[n++] = ucode_word(0x27008000, 0);
	for (i = 0; i < ninst; i++) {
		const u8 *r = fw->data + 12 * i;

		/* six halfwords, the last of the big-endian record first */
		for (k = 6; k-- > 0; )
			w[n++] = ucode_word(0x40008000, r[2 * k] << 8 | r[2 * k + 1]);
	}
	memcpy(w + n, tail, sizeof(tail));
	n += ARRAY_SIZE(tail);
	for (i = 0; i < 40; i++) {
		w[n++] = 0x00003f41;
		for (k = 0; k < 16; k++)
			w[n++] = 0;
	}
	w[n++] = 0xcf809014;
	for (k = 0; k < 4; k++)
		w[n++] = 0;
	ret = odsy_kport_write(odsy, w, n);
	if (!ret) {
		/* odsyReset cleared the host write region (GFX_START programs it again) */
		memset(odsy->hwr, 0, ODSY_HWR_SIZE);
		wmb();
		odsy_wr(odsy, ODSY_HWR_HI, upper_32_bits(odsy->hwr_bus));
		odsy_wr(odsy, ODSY_HWR_LO, lower_32_bits(odsy->hwr_bus));
		odsy->emitted[0] = odsy->retired[0] = 0;
		odsy->emitted[1] = odsy->retired[1] = 0;
		odsy->ucode = true;
		drm_info(&odsy->drm, "Buzz microcode loaded (%u instructions)\n", ninst);
	}
out:
	kvfree(w);
out_fw:
	release_firmware(fw);
	return ret;
}

MODULE_FIRMWARE("sgi/odyssey_buzz.bin");
