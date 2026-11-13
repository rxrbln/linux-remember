// SPDX-License-Identifier: GPL-2.0
/*
 * Engine status, fences, the X server engine handover and engine reset
 * of the Lynx3D render driver.
 *
 * The kernel writes every register of a submission itself, so a
 * submission is complete once the drawing engine is idle after its writes,
 * by the vendor D3D HAL's SR16 test per chip (D3D-NOTES.md section 2).
 * No interrupt is used (neither does the HAL): completion is polled by an
 * hrtimer while someone waits, a lockup timer finds an engine that stays
 * busy and resets it with the HAL's SR15 bit 6 (3D abort) pulse.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/pid.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>

#include <drm/drm_auth.h>

#include "lynx3d_drv.h"

/* ================================================================
 * Engine status
 */

/* The sequencer index reads back and linear mode is on: the register
 * window is decoded (the X driver enables it, SMI_EnableMmio)
 */
bool lynx3d_mmio_alive(struct lynx3d_device *ldev)
{
	unsigned long flags;
	u8 old, idx, sr18;

	spin_lock_irqsave(&ldev->vga_lock, flags);
	old = readb(ldev->vga + LYNX3D_VGA_SR_INDEX);
	writeb(LYNX3D_SR_CMD2, ldev->vga + LYNX3D_VGA_SR_INDEX);
	idx = readb(ldev->vga + LYNX3D_VGA_SR_INDEX);
	sr18 = readb(ldev->vga + LYNX3D_VGA_SR_DATA);
	writeb(old, ldev->vga + LYNX3D_VGA_SR_INDEX);
	spin_unlock_irqrestore(&ldev->vga_lock, flags);
	return idx == LYNX3D_SR_CMD2 && sr18 & LYNX3D_SR18_LINEAR;
}

/* Registers decoded and the drawing engine powered (PDR21 bit 1) */
int lynx3d_engine_ready(struct lynx3d_device *ldev)
{
	if (!lynx3d_mmio_alive(ldev)) {
		drm_dbg_driver(&ldev->drm, "registers not decoded, no linear mode set\n");
		return -EAGAIN;
	}
	if (lynx3d_sr_read(ldev, LYNX3D_SR_DISABLE) & LYNX3D_SR21_DE_OFF) {
		drm_dbg_driver(&ldev->drm, "drawing engine powered down (PDR21)\n");
		return -EAGAIN;
	}
	return 0;
}

/*
 * Polls until done() holds: short spins, then sleeps.  The timeout
 * restarts while SR16 changes; a stuck engine is marked hung.
 */
static int lynx3d_poll(struct lynx3d_device *ldev,
		       bool (*done)(struct lynx3d_device *), const char *what)
{
	unsigned long timeout = jiffies + LYNX3D_LOCKUP_TIMEOUT;
	unsigned int spins = 0;
	u8 last, status;

	if (done(ldev))
		return 0;
	last = lynx3d_status(ldev);
	for (;;) {
		if (READ_ONCE(ldev->hung))
			return -EIO;
		status = lynx3d_status(ldev);
		if (status != last) {
			last = status;
			timeout = jiffies + LYNX3D_LOCKUP_TIMEOUT;
		} else if (time_after(jiffies, timeout)) {
			drm_err(&ldev->drm, "%s: engine stalled, SR16 0x%02x\n", what, status);
			lynx3d_mark_hung(ldev);
			return -EIO;
		}
		if (++spins < 64)
			udelay(1);
		else
			usleep_range(20, 50);
		if (done(ldev))
			return 0;
	}
}

int lynx3d_wait_hw_idle(struct lynx3d_device *ldev, const char *what)
{
	return lynx3d_poll(ldev, lynx3d_hw_idle, what);
}

/*
 * Idle wait before a state block: with Caps3D bit 1 the vendor's bounded
 * loop of 0x100000 polls and the SR15 bit 6 pulse on its timeout
 * (0xbaa06764), otherwise until idle (stalls mark the engine hung)
 */
int lynx3d_wait_state_idle(struct lynx3d_device *ldev)
{
	u32 i;

	if (!(ldev->caps3d & LYNX3D_CAPS3D_IDLE_LIMIT))
		return lynx3d_wait_hw_idle(ldev, "state");
	for (i = 0; i < LYNX3D_IDLE_LIMIT_POLLS; i++) {
		if (lynx3d_hw_idle(ldev))
			return 0;
		if (i % 1024 == 1023)
			cond_resched();
	}
	drm_dbg_driver(&ldev->drm, "state idle wait: limit reached, SR16 0x%02x, abort pulse\n",
		       lynx3d_status(ldev));
	lynx3d_abort_pulse(ldev);
	return 0;
}

static bool lynx3d_2d_idle(struct lynx3d_device *ldev)
{
	const struct lynx3d_chip *chip = ldev->chip;
	unsigned int i;

	for (i = 0; i < chip->idle2d_reads; i++)
		if ((lynx3d_status(ldev) & chip->idle2d_mask) != chip->idle2d_val)
			return false;
	return true;
}

/* The 2D wait of the display driver (SMDRV BITBLT 0x103e1): 0720 SR16
 * bit 3 clear on two reads in a row, 0820 (SR16 & 0x18) == 0x10; also
 * after a flip (SMDD32 kick step 2)
 */
int lynx3d_wait_2d_idle(struct lynx3d_device *ldev)
{
	return lynx3d_poll(ldev, lynx3d_2d_idle, "2D idle");
}

/* ================================================================
 * 3D engine bring up (SMDD32 ContextCreate sub_baa0fc70 / ContextDestroy
 * sub_baa104c0, D3D-NOTES.md section 7)
 */

/* sub_baa10800: input status 1 bit 3 set, clear, twice; bounded for a
 * display that is off
 */
static void lynx3d_retrace_wait2(struct lynx3d_device *ldev)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(200);
	int edge;

	for (edge = 0; edge < 4; edge++) {
		bool want = !(edge & 1);

		while (!!(readb(ldev->vga + LYNX3D_VGA_STATUS1) & LYNX3D_STATUS1_VRETRACE) != want) {
			if (time_after(jiffies, timeout)) {
				drm_dbg_driver(&ldev->drm, "no vertical retrace, display off?\n");
				return;
			}
			cpu_relax();
		}
	}
}

/* 0820: SR17 bit 5 (burst) as found at load, restored at teardown */
void lynx3d_burst_probe(struct lynx3d_device *ldev)
{
	if (ldev->sr17_known || !ldev->chip->burst_3d_off || !lynx3d_mmio_alive(ldev))
		return;
	ldev->sr17_burst = lynx3d_sr_read(ldev, LYNX3D_SR_CMD1) & LYNX3D_SR17_BURST;
	ldev->sr17_known = true;
}

/*
 * First 3D use: engine idle (NT miniport), SR66 bit 0 cleared (3D engine
 * and its clock on), SR6A / SR6B saved and the 3D MCLK written, SR6A
 * first, two retraces; on the 0820 burst off.  The 0720 SR17 |= 0x60
 * belongs to the bus master path only.  submit_lock held, engine ready.
 */
int lynx3d_3d_enable(struct lynx3d_device *ldev)
{
	const struct lynx3d_chip *chip = ldev->chip;
	u8 num, den, sr17;
	int ret;

	if (ldev->engine3d_on) {
		/* DMA switched on later (debugfs lynx3d_dma) */
		if (ldev->dma_active && !ldev->dma_setup) {
			lynx3d_dma_setup(ldev);
			ldev->dma_setup = true;
		}
		return 0;
	}
	ret = lynx3d_wait_hw_idle(ldev, "3D enable");
	if (ret)
		return ret;
	lynx3d_burst_probe(ldev);
	ldev->sr66 = lynx3d_sr_read(ldev, LYNX3D_SR_3D_CTL);
	ldev->sr6a = lynx3d_sr_read(ldev, LYNX3D_SR_MCLK_NUM);
	ldev->sr6b = lynx3d_sr_read(ldev, LYNX3D_SR_MCLK_DEN);
	lynx3d_chip_mclk(chip, ldev->rev, ldev->caps3d,
			 lynx3d_sr_read(ldev, LYNX3D_SR_MCLK_SEL), &num, &den);

	lynx3d_sr_write(ldev, LYNX3D_SR_3D_CTL, ldev->sr66 & ~LYNX3D_SR66_3D_OFF);
	lynx3d_sr_write(ldev, LYNX3D_SR_MCLK_NUM, num);
	lynx3d_sr_write(ldev, LYNX3D_SR_MCLK_DEN, den);
	lynx3d_retrace_wait2(ldev);
	sr17 = lynx3d_sr_read(ldev, LYNX3D_SR_CMD1);
	if (chip->burst_3d_off && ldev->sr17_burst)
		lynx3d_sr_write(ldev, LYNX3D_SR_CMD1, sr17 & ~LYNX3D_SR17_BURST);

	if (ldev->dma_active && !ldev->dma_setup) {
		lynx3d_dma_setup(ldev);
		ldev->dma_setup = true;
	}
	drm_info(&ldev->drm, "3D engine on: SR66 0x%02x -> 0x%02x, 3D MCLK SR6A / SR6B 0x%02x / 0x%02x -> 0x%02x / 0x%02x (SR83 0x%02x), SR17 0x%02x%s\n",
		 ldev->sr66, ldev->sr66 & ~LYNX3D_SR66_3D_OFF, ldev->sr6a, ldev->sr6b,
		 num, den, lynx3d_sr_read(ldev, LYNX3D_SR_MCLK_SEL), sr17,
		 chip->burst_3d_off && ldev->sr17_burst ? ", burst off" : "");
	ldev->engine3d_on = true;
	return 0;
}

/* Last use (unload): 3D idle, SR6B then SR6A restored, retrace, SR66 bit 0
 * set (3D off), retrace, the 0820 burst bit back
 */
void lynx3d_3d_disable(struct lynx3d_device *ldev)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(200);

	if (!ldev->engine3d_on || !lynx3d_mmio_alive(ldev))
		return;
	while (lynx3d_status(ldev) & (LYNX3D_SR16_2D_BUSY | LYNX3D_SR16_3D_BUSY) &&
	       time_before(jiffies, timeout))
		usleep_range(100, 200);
	lynx3d_sr_write(ldev, LYNX3D_SR_MCLK_DEN, ldev->sr6b);
	lynx3d_sr_write(ldev, LYNX3D_SR_MCLK_NUM, ldev->sr6a);
	lynx3d_retrace_wait2(ldev);
	lynx3d_sr_write(ldev, LYNX3D_SR_3D_CTL,
			lynx3d_sr_read(ldev, LYNX3D_SR_3D_CTL) | LYNX3D_SR66_3D_OFF);
	lynx3d_retrace_wait2(ldev);
	if (ldev->chip->burst_3d_off && ldev->sr17_burst)
		lynx3d_sr_write(ldev, LYNX3D_SR_CMD1,
				lynx3d_sr_read(ldev, LYNX3D_SR_CMD1) | LYNX3D_SR17_BURST);
	drm_info(&ldev->drm, "3D engine off: SR6A / SR6B 0x%02x / 0x%02x restored\n",
		 ldev->sr6a, ldev->sr6b);
	ldev->engine3d_on = false;
}

/* Idle within ms without the hung state; 0 or -ETIMEDOUT */
static int lynx3d_poll_idle_hw(struct lynx3d_device *ldev, unsigned int ms)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(ms);

	do {
		if (lynx3d_hw_idle(ldev))
			return 0;
		usleep_range(100, 200);
	} while (time_before(jiffies, timeout));
	return lynx3d_hw_idle(ldev) ? 0 : -ETIMEDOUT;
}

/* ================================================================
 * Fences
 */

static const char *lynx3d_fence_get_driver_name(struct dma_fence *fence)
{
	return "lynx3d";
}

static const char *lynx3d_fence_get_timeline_name(struct dma_fence *fence)
{
	return "lynx3d-engine";
}

#define LYNX3D_POLL_NS	(100 * NSEC_PER_USEC)

static void lynx3d_poll_start(struct lynx3d_device *ldev)
{
	if (!hrtimer_is_queued(&ldev->poll_timer))
		hrtimer_start(&ldev->poll_timer, ns_to_ktime(LYNX3D_POLL_NS),
			      HRTIMER_MODE_REL_SOFT);
}

/* A dma_fence waiter (TTM, GEM_WAIT) appeared, fence_lock held */
static bool lynx3d_fence_enable_signaling(struct dma_fence *fence)
{
	struct lynx3d_fence *f = container_of(fence, struct lynx3d_fence, base);

	if (!READ_ONCE(f->ldev->hung))
		lynx3d_poll_start(f->ldev);
	return true;
}

static const struct dma_fence_ops lynx3d_fence_ops = {
	.get_driver_name = lynx3d_fence_get_driver_name,
	.get_timeline_name = lynx3d_fence_get_timeline_name,
	.enable_signaling = lynx3d_fence_enable_signaling,
};

static bool lynx3d_seq_retired(struct lynx3d_device *ldev, u64 seqno)
{
	return seqno <= READ_ONCE(ldev->seq_retired);
}

static void lynx3d_fence_put_list(struct list_head *done)
{
	struct lynx3d_fence *f, *tmp;

	list_for_each_entry_safe(f, tmp, done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}
}

/* A seq_wait sleeper or a dma_fence waiter; polling stops otherwise */
static bool lynx3d_fence_waited(struct lynx3d_device *ldev)
{
	struct lynx3d_fence *f;

	if (wq_has_sleeper(&ldev->fence_queue))
		return true;
	list_for_each_entry_reverse(f, &ldev->fence_list, node)
		if (test_bit(DMA_FENCE_FLAG_ENABLE_SIGNAL_BIT, &f->base.flags))
			return true;
	return false;
}

/*
 * Fences are published after their submission's last register write, so
 * an idle engine retires all of them (a hung one found idle again too).
 * While the X server holds the engine a hung engine's fences wait for the
 * reset.  True while waited for work is pending.
 */
static bool __lynx3d_fence_process(struct lynx3d_device *ldev)
{
	struct lynx3d_fence *f, *tmp;
	unsigned long flags;
	u64 old, retired;
	bool poll;
	LIST_HEAD(done);

	spin_lock_irqsave(&ldev->fence_lock, flags);
	old = ldev->seq_retired;
	if (old == ldev->seq_emitted ||
	    (READ_ONCE(ldev->hung) && READ_ONCE(ldev->engine_owner))) {
		spin_unlock_irqrestore(&ldev->fence_lock, flags);
		return false;
	}
	if (lynx3d_hw_idle(ldev)) {
		WRITE_ONCE(ldev->seq_retired, ldev->seq_emitted);
		WRITE_ONCE(ldev->hung, false);
	}
	list_for_each_entry_safe(f, tmp, &ldev->fence_list, node) {
		if (f->base.seqno > ldev->seq_retired)
			break;
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}
	retired = ldev->seq_retired;
	poll = retired != ldev->seq_emitted && !READ_ONCE(ldev->hung) &&
	       lynx3d_fence_waited(ldev);
	spin_unlock_irqrestore(&ldev->fence_lock, flags);

	lynx3d_fence_put_list(&done);
	if (retired != old)
		__wake_up(&ldev->fence_queue, TASK_NORMAL, 0, &retired);
	return poll;
}

void lynx3d_fence_process(struct lynx3d_device *ldev)
{
	if (__lynx3d_fence_process(ldev))
		lynx3d_poll_start(ldev);
}

static enum hrtimer_restart lynx3d_poll_timer(struct hrtimer *t)
{
	struct lynx3d_device *ldev = container_of(t, struct lynx3d_device,
						  poll_timer);

	if (!__lynx3d_fence_process(ldev))
		return HRTIMER_NORESTART;
	hrtimer_forward_now(t, ns_to_ktime(LYNX3D_POLL_NS));
	return HRTIMER_RESTART;
}

/* Lockup detection: pending work and no idle or SR16 change for 2 s */
static void lynx3d_fence_timer(struct timer_list *t)
{
	struct lynx3d_device *ldev = timer_container_of(ldev, t, fence_timer);
	u8 status;

	lynx3d_fence_process(ldev);
	if (READ_ONCE(ldev->seq_retired) == READ_ONCE(ldev->seq_emitted))
		return;

	status = lynx3d_status(ldev);
	if (status != ldev->last_status) {
		ldev->last_status = status;
		ldev->last_progress = jiffies;
	}
	if (!READ_ONCE(ldev->hung) &&
	    time_after(jiffies, ldev->last_progress + LYNX3D_LOCKUP_TIMEOUT)) {
		drm_err(&ldev->drm, "engine lockup: SR16 0x%02x, seq %llu\n", status,
			READ_ONCE(ldev->seq_retired) + 1);
		lynx3d_mark_hung(ldev);
	}
	mod_timer(&ldev->fence_timer, jiffies +
		  msecs_to_jiffies(READ_ONCE(ldev->hung) ? 100 : 10));
}

static void lynx3d_fence_fail_all(struct lynx3d_device *ldev)
{
	struct lynx3d_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&ldev->fence_lock, flags);
	WRITE_ONCE(ldev->seq_retired, ldev->seq_emitted);
	list_for_each_entry_safe(f, tmp, &ldev->fence_list, node) {
		dma_fence_set_error(&f->base, -EIO);
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}
	spin_unlock_irqrestore(&ldev->fence_lock, flags);
	lynx3d_fence_put_list(&done);
	wake_up_all(&ldev->fence_queue);
}

/* Allocated before the register writes, which can not be undone */
struct lynx3d_fence *lynx3d_fence_alloc(void)
{
	return kzalloc_obj(struct lynx3d_fence);
}

/* Called with submit_lock held after the last register write of seqno */
struct dma_fence *lynx3d_fence_publish(struct lynx3d_device *ldev,
				       struct lynx3d_fence *f, u64 seqno)
{
	unsigned long flags;

	f->ldev = ldev;
	dma_fence_init(&f->base, &lynx3d_fence_ops, &ldev->fence_lock,
		       ldev->fence_context, seqno);

	spin_lock_irqsave(&ldev->fence_lock, flags);
	if (ldev->seq_retired == ldev->seq_emitted)
		ldev->last_progress = jiffies;
	ldev->seq_emitted = seqno;
	/* The pending list holds its own reference */
	dma_fence_get(&f->base);
	list_add_tail(&f->node, &ldev->fence_list);
	spin_unlock_irqrestore(&ldev->fence_lock, flags);

	if (!timer_pending(&ldev->fence_timer))
		mod_timer(&ldev->fence_timer, jiffies + msecs_to_jiffies(10));
	return &f->base;
}

struct lynx3d_waiter {
	struct wait_queue_entry wq;
	u64 seqno;
};

/* Retirement wakes a waiter once its seqno passed, lockups wake all */
static int lynx3d_waiter_wake(struct wait_queue_entry *wq, unsigned int mode,
			      int sync, void *key)
{
	struct lynx3d_waiter *w = container_of(wq, struct lynx3d_waiter, wq);

	if (key && *(const u64 *)key < w->seqno)
		return 0;
	return autoremove_wake_function(wq, mode, sync, key);
}

/* 0 when retired, -ETIME, -EIO for a hung engine or -ERESTARTSYS */
int lynx3d_seq_wait(struct lynx3d_device *ldev, u64 seqno, bool intr,
		    long timeout)
{
	struct lynx3d_waiter w = { .seqno = seqno };
	int ret = 0;

	lynx3d_fence_process(ldev);
	if (lynx3d_seq_retired(ldev, seqno))
		return 0;

	init_wait_func(&w.wq, lynx3d_waiter_wake);
	for (;;) {
		prepare_to_wait(&ldev->fence_queue, &w.wq,
				intr ? TASK_INTERRUPTIBLE : TASK_UNINTERRUPTIBLE);
		if (lynx3d_seq_retired(ldev, seqno))
			break;
		if (READ_ONCE(ldev->hung)) {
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
		lynx3d_poll_start(ldev);
		timeout = schedule_timeout(timeout);
	}
	finish_wait(&ldev->fence_queue, &w.wq);
	return ret;
}

/* All submissions retired and the engine idle, submit_lock held */
int lynx3d_wait_idle_locked(struct lynx3d_device *ldev)
{
	int ret;

	ret = lynx3d_seq_wait(ldev, ldev->seq_emitted, false, MAX_SCHEDULE_TIMEOUT);
	if (ret)
		return ret;
	return lynx3d_wait_hw_idle(ldev, "idle");
}

int lynx3d_wait_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv)
{
	struct lynx3d_device *ldev = to_lynx3d_device(dev);
	struct drm_lynx3d_wait *args = data;
	u64 seqno = args->seqno ? args->seqno : READ_ONCE(ldev->seq_emitted);
	long timeout;

	if (args->pad || args->flags & ~LYNX3D_WAIT_NOWAIT ||
	    seqno > READ_ONCE(ldev->seq_emitted))
		return -EINVAL;

	if (args->flags & LYNX3D_WAIT_NOWAIT) {
		lynx3d_fence_process(ldev);
		return lynx3d_seq_retired(ldev, seqno) ? 0 : -EBUSY;
	}
	timeout = args->timeout_ns > 0 ? nsecs_to_jiffies(args->timeout_ns) :
					 MAX_SCHEDULE_TIMEOUT;
	return lynx3d_seq_wait(ldev, seqno, true, timeout);
}

/* ================================================================
 * Engine handover to the X server's 2D acceleration
 */

static void lynx3d_engine_clear_owner(struct lynx3d_device *ldev)
{
	ldev->engine_owner = NULL;
	put_pid(ldev->engine_owner_tgid);
	ldev->engine_owner_tgid = NULL;
}

/* A lockup found while the X server held the engine resets it now */
static void lynx3d_engine_returned(struct lynx3d_device *ldev)
{
	if (ldev->recover_deferred && !ldev->engine_owner && READ_ONCE(ldev->hung))
		lynx3d_recover_locked(ldev, "lockup");
	ldev->recover_deferred = false;
}

int lynx3d_engine_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct lynx3d_device *ldev = to_lynx3d_device(dev);
	struct drm_lynx3d_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;
	switch (args->op) {
	case LYNX3D_ENGINE_ACQUIRE:
		if (!drm_is_current_master(file_priv))
			return -EACCES;
		mutex_lock(&ldev->submit_lock);
		if (ldev->engine_owner && ldev->engine_owner != file_priv) {
			ret = -EBUSY;
		} else if (!ldev->engine_owner) {
			/* A hung engine does not stop the display driver */
			if (!READ_ONCE(ldev->hung))
				ret = lynx3d_wait_idle_locked(ldev);
			if (ret == -EIO)
				ret = 0;
			if (!ret) {
				ldev->engine_owner = file_priv;
				ldev->engine_owner_tgid = get_pid(task_tgid(current));
			}
		}
		mutex_unlock(&ldev->submit_lock);
		return ret;
	case LYNX3D_ENGINE_RELEASE:
		mutex_lock(&ldev->submit_lock);
		if (ldev->engine_owner != file_priv)
			ret = -EINVAL;
		else
			lynx3d_engine_clear_owner(ldev);
		lynx3d_engine_returned(ldev);
		mutex_unlock(&ldev->submit_lock);
		wake_up_all(&ldev->engine_queue);
		return ret;
	default:
		return -EINVAL;
	}
}

void lynx3d_engine_file_close(struct lynx3d_device *ldev,
			      struct drm_file *file_priv)
{
	mutex_lock(&ldev->submit_lock);
	if (ldev->engine_owner == file_priv) {
		lynx3d_engine_clear_owner(ldev);
		lynx3d_engine_returned(ldev);
	}
	mutex_unlock(&ldev->submit_lock);
	wake_up_all(&ldev->engine_queue);
}

/*
 * Returns with submit_lock held once no file holds the engine, or at once
 * for other files of the holding process (AIGLX contexts in the X server
 * submit between its 2D operations) after its 2D work drained.
 */
int lynx3d_engine_wait(struct lynx3d_device *ldev, struct drm_file *file_priv)
{
	int ret;

	for (;;) {
		/* The holder submits only after releasing */
		if (READ_ONCE(ldev->engine_owner) == file_priv)
			return -EBUSY;

		mutex_lock(&ldev->submit_lock);
		if (!ldev->engine_owner)
			return 0;
		if (ldev->engine_owner_tgid == task_tgid(current)) {
			ret = lynx3d_wait_2d_idle(ldev);
			if (ret)
				mutex_unlock(&ldev->submit_lock);
			return ret;
		}
		mutex_unlock(&ldev->submit_lock);

		ret = wait_event_interruptible(ldev->engine_queue,
					       !READ_ONCE(ldev->engine_owner));
		if (ret)
			return ret;
	}
}

/* ================================================================
 * Engine reset
 */

/* SR15 |= 0x40, SR15 &= ~0x40: the HAL's engine reset and 0820 flush pulse */
void lynx3d_abort_pulse(struct lynx3d_device *ldev)
{
	u8 sr15 = lynx3d_sr_read(ldev, LYNX3D_SR_PCI);

	lynx3d_sr_write(ldev, LYNX3D_SR_PCI, sr15 | LYNX3D_SR15_3D_ABORT);
	lynx3d_sr_write(ldev, LYNX3D_SR_PCI, sr15 & ~LYNX3D_SR15_3D_ABORT);
}

/*
 * Resets the engine, fails all pending fences; the 3D state counts as
 * unknown afterwards.  submit_lock held, the X server does not hold the
 * engine.
 */
int lynx3d_recover_locked(struct lynx3d_device *ldev, const char *why)
{
	u8 sr15 = lynx3d_sr_read(ldev, LYNX3D_SR_PCI);
	u8 sr16 = lynx3d_status(ldev);

	if (WARN_ON(ldev->engine_owner))
		return -EBUSY;
	ldev->recover_deferred = false;
	ldev->recover_last = jiffies;
	drm_warn(&ldev->drm, "engine reset (%s), SR15 0x%02x SR16 0x%02x, seq %llu..%llu lost\n",
		 why, sr15, sr16, READ_ONCE(ldev->seq_retired) + 1,
		 READ_ONCE(ldev->seq_emitted));

	WRITE_ONCE(ldev->hung, true);
	wake_up_all(&ldev->fence_queue);
	/* a DMA lockup falls back to PIO */
	lynx3d_dma_stop(ldev);
	lynx3d_abort_pulse(ldev);
	lynx3d_fence_fail_all(ldev);
	ldev->hw.known = 0;

	if (lynx3d_poll_idle_hw(ldev, 100)) {
		ldev->recover_failures++;
		drm_err(&ldev->drm, "engine reset failed, SR16 0x%02x, the engine stays hung\n",
			lynx3d_status(ldev));
		return -EIO;
	}
	ldev->last_progress = jiffies;
	WRITE_ONCE(ldev->hung, false);
	ldev->recoveries++;
	drm_info(&ldev->drm, "engine reset done (%u so far)\n", ldev->recoveries);
	return 0;
}

static void lynx3d_recover_work(struct work_struct *work)
{
	struct lynx3d_device *ldev = container_of(work, struct lynx3d_device,
						  recover_work);

	mutex_lock(&ldev->submit_lock);
	if (READ_ONCE(ldev->hung)) {
		if (ldev->engine_owner)
			ldev->recover_deferred = true;
		else
			lynx3d_recover_locked(ldev, "lockup");
	}
	mutex_unlock(&ldev->submit_lock);
}

/* Stops waiters and submissions; a new hang resets the engine once, at
 * most every LYNX3D_RECOVER_INTERVAL
 */
void lynx3d_mark_hung(struct lynx3d_device *ldev)
{
	WRITE_ONCE(ldev->hung, true);
	wake_up_all(&ldev->fence_queue);
	if (READ_ONCE(ldev->recover_auto) &&
	    (!ldev->recoveries ||
	     time_after(jiffies, ldev->recover_last + LYNX3D_RECOVER_INTERVAL)))
		schedule_work(&ldev->recover_work);
}

/* ================================================================
 * debugfs
 */

void lynx3d_engine_dump(struct lynx3d_device *ldev, struct drm_printer *p)
{
	bool alive = lynx3d_mmio_alive(ldev);

	drm_printf(p, "%s rev 0x%02x, registers %s\n", ldev->chip->name, ldev->rev,
		   alive ? "decoded" : "not decoded");
	if (alive)
		drm_printf(p, "SR15 0x%02x SR16 0x%02x SR17 0x%02x SR18 0x%02x SR21 0x%02x SR71 0x%02x, VPR0C 0x%08x\n",
			   lynx3d_sr_read(ldev, LYNX3D_SR_PCI), lynx3d_status(ldev),
			   lynx3d_sr_read(ldev, LYNX3D_SR_CMD1),
			   lynx3d_sr_read(ldev, LYNX3D_SR_CMD2),
			   lynx3d_sr_read(ldev, LYNX3D_SR_DISABLE),
			   lynx3d_sr_read(ldev, LYNX3D_SR_SCRATCH2),
			   LYNX3D_READ(LYNX3D_VPR_START));
	drm_printf(p, "seq emitted %llu retired %llu, hung %d, engine %s\n",
		   READ_ONCE(ldev->seq_emitted), READ_ONCE(ldev->seq_retired),
		   READ_ONCE(ldev->hung),
		   READ_ONCE(ldev->engine_owner) ? "X server" : "kernel");
	drm_printf(p, "Caps3D 0x%08x, vendor DMA path %d, 3D engine %s (saved SR66 0x%02x SR6A 0x%02x SR6B 0x%02x)\n",
		   ldev->caps3d, ldev->dma_vendor, ldev->engine3d_on ? "on" : "off",
		   ldev->sr66, ldev->sr6a, ldev->sr6b);
	if (alive)
		drm_printf(p, "SR66 0x%02x SR6A 0x%02x SR6B 0x%02x SR83 0x%02x SR31 0x%02x\n",
			   lynx3d_sr_read(ldev, LYNX3D_SR_3D_CTL),
			   lynx3d_sr_read(ldev, LYNX3D_SR_MCLK_NUM),
			   lynx3d_sr_read(ldev, LYNX3D_SR_MCLK_DEN),
			   lynx3d_sr_read(ldev, LYNX3D_SR_MCLK_SEL),
			   lynx3d_sr_read(ldev, LYNX3D_SR_PANEL));
	drm_printf(p, "shadow CMD0 0x%08x CMD1 0x%08x CMD2 0x%08x known 0x%x\n",
		   ldev->hw.cmd0, ldev->hw.cmd1, ldev->hw.cmd2, ldev->hw.known);
	drm_printf(p, "resets %u, failed %u, automatic %d, deferred %d\n",
		   ldev->recoveries, ldev->recover_failures,
		   READ_ONCE(ldev->recover_auto), ldev->recover_deferred);
}

/* 2D, 3D state, display start and bus master registers (DPR / VPR reads
 * as in the test program's register dump)
 */
void lynx3d_regs_dump(struct lynx3d_device *ldev, struct drm_printer *p)
{
	static const struct {
		u16 first, last;
	} ranges[] = {
		{ 0x000, 0x044 }, { 0x094, 0x0fc }, { LYNX3D_VPR, LYNX3D_VPR + 0x10 },
		{ LYNX3D_DMA_TABLE, LYNX3D_DMA_STATUS },
		{ LYNX3D_MC_ICMD_BM, LYNX3D_MC_ICMD_BM + 0x10 },
		{ LYNX3D_MC_IDCT_BM, LYNX3D_MC_IDCT_BM + 0x10 },
		{ LYNX3D_MC_CORE, LYNX3D_MCR_PITCH_UV },
	};
	unsigned int i;
	u32 r;

	if (!lynx3d_mmio_alive(ldev)) {
		drm_printf(p, "registers not decoded\n");
		return;
	}
	drm_printf(p, "SR16 0x%02x\n", lynx3d_status(ldev));
	for (i = 0; i < ARRAY_SIZE(ranges); i++)
		for (r = ranges[i].first; r <= ranges[i].last; r += 4)
			drm_printf(p, "0x%04x: 0x%08x\n", r, LYNX3D_READ(r));
}

/* ================================================================
 * Init
 */

int lynx3d_fence_init(struct lynx3d_device *ldev)
{
	spin_lock_init(&ldev->fence_lock);
	INIT_LIST_HEAD(&ldev->fence_list);
	init_waitqueue_head(&ldev->fence_queue);
	timer_setup(&ldev->fence_timer, lynx3d_fence_timer, 0);
	INIT_WORK(&ldev->recover_work, lynx3d_recover_work);
	hrtimer_setup(&ldev->poll_timer, lynx3d_poll_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_SOFT);
	ldev->fence_context = dma_fence_context_alloc(1);

	/* An engine left busy by an earlier session is reset first */
	if (ldev->recover_auto && !lynx3d_engine_ready(ldev) &&
	    lynx3d_poll_idle_hw(ldev, 200)) {
		drm_warn(&ldev->drm, "engine not idle at load (SR16 0x%02x), resetting it\n",
			 lynx3d_status(ldev));
		lynx3d_abort_pulse(ldev);
		ldev->recover_last = jiffies;
		if (lynx3d_poll_idle_hw(ldev, 100)) {
			ldev->recover_failures++;
			drm_err(&ldev->drm, "engine reset failed, SR16 0x%02x\n",
				lynx3d_status(ldev));
		} else {
			ldev->recoveries++;
		}
	}
	return 0;
}

void lynx3d_fence_fini(struct lynx3d_device *ldev)
{
	WRITE_ONCE(ldev->recover_auto, false);
	timer_delete_sync(&ldev->fence_timer);
	cancel_work_sync(&ldev->recover_work);
	hrtimer_cancel(&ldev->poll_timer);
	lynx3d_fence_fail_all(ldev);
}
