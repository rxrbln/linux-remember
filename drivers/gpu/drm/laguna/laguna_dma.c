// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Display lists, batch queue and fences of the CL-GD5465 render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Display list processor programming and the 3D data port protocol follow
 * the Cirrus Win95 driver v1.70c (CLGDD32 qmInit / qmExecuteDisplayList,
 * CLVMD3D port copy loop and texture cache flush, 546X.VXD pause).
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/slab.h>

#include <drm/drm_debugfs.h>

#include "laguna_drv.h"

/* Display lists are not hardware tested yet, the register path is */
static bool lg_use_dl;
module_param_named(dlist, lg_use_dl, bool, 0444);
MODULE_PARM_DESC(dlist, "Use bus master display lists, otherwise program the engine by CPU (default: false)");

/* One wait: a 2048 x 2048 textured triangle takes far below a second */
#define LG_USEC_TIMEOUT		1000000
#define LG_POLL_NS		(50 * NSEC_PER_USEC)
/* After a lockup: time for queued work to finish before memory is released */
#define LG_RESET_IDLE_MS	5000

/* Room for the list end: wait idle, fence, 0x6c800000, halt */
#define LG_DL_TAIL_DWORDS	4
#define LG_DL_HEAD_DWORDS	1
#define LG_SLOT_USABLE		(LG_SLOT_SIZE - LG_DL_TAIL_DWORDS * sizeof(u32))
#define LG_DL_POOL_HEAD		8

/* ================================================================
 * Engine access
 */

/*
 * Global tiled pitch, 0 outside the native (tiled) display modes; the
 * display driver's mode stays valid while it is switched to the console
 */
u32 lg_pitch(struct lg_device *ldev)
{
	u32 tw = (LG_READ16(LG_CONTROL) & LG_CONTROL_TILE256) ? 256 : 128;
	u32 pitch = 0;

	if (LG_READ16(0x2c4) & 0x80)		/* TILECTRL native mode */
		pitch = (LG_READ8(LG_TILE) & 0x3f) * tw;
	if (pitch)
		ldev->last_pitch = pitch;
	else if (READ_ONCE(ldev->reserve_owner))
		pitch = ldev->last_pitch;
	return pitch;
}

static u32 lg_es(struct lg_device *ldev)
{
	return LG_READ(LG_ENGINE_STATUS);
}

static int lg_wait_es(struct lg_device *ldev, u32 mask)
{
	int i;

	for (i = 0; i < LG_USEC_TIMEOUT; i++) {
		if (!(lg_es(ldev) & mask))
			return 0;
		udelay(1);
	}
	return -EBUSY;
}

static int lg_wait_qfree(struct lg_device *ldev, u32 slots)
{
	int i;

	for (i = 0; i < LG_USEC_TIMEOUT; i++) {
		if (LG_READ8(LG_QFREE) >= slots)
			return 0;
		udelay(1);
	}
	return -EBUSY;
}

/* Whole chip idle as the GDI driver tests it (DR seg01:1842) */
static bool lg_engine_idle(struct lg_device *ldev)
{
	u32 mask = (lg_es(ldev) & LG_ES_DL_STOPPED) ? 0x3e0 : LG_ES_BUSY;

	return !(lg_es(ldev) & mask) && !(lg_es(ldev) & mask) &&
	       !LG_READ16(LG_STATUS);
}

static bool lg_dl_stopped(struct lg_device *ldev)
{
	return lg_es(ldev) & LG_ES_DL_STOPPED;
}

/* D3D HAL HardwareInit (CLVMD3D 0xb00b3080, 0xb00b35f0) */
static void lg_clock_setup(struct lg_device *ldev)
{
	LG_WRITE(LG_ENGINE_CLOCK, 0xc0);
	if (ldev->rev >= 2)
		LG_WRITE(LG_ENGINE_CLOCK, LG_READ(LG_ENGINE_CLOCK) | 0x03000000);
}

/* qmInit (CLGDD32 0xb00b720c..72cf), fence tags restart from 0 */
static void lg_dl_setup(struct lg_device *ldev)
{
	LG_WRITE(LG_DL_BASE, 0);
	LG_WRITE(LG_DL_START, LG_DL_HALT);
	LG_WRITE(LG_DL_4408, 0);
	LG_WRITE(LG_DL_440C, 0);
	LG_WRITE(LG_ENGINE_STATUS, 0);
	LG_WRITE(LG_DL_CONTROL, LG_DL_CONTROL_INIT);
	LG_WRITE(LG_DL_BASE, ldev->dl_bus);
	ldev->tag_base = ldev->seq_retired;
	ldev->dl_started = ldev->seq_retired;
	ldev->dl_paused = false;
}

/* The engine clock and list base as programmed (CLGDD32 qmInit once) */
bool lg_engine_intact(struct lg_device *ldev)
{
	u32 clk = LG_READ(LG_ENGINE_CLOCK);

	return (clk & 0xff) == 0xc0 &&
	       (ldev->rev < 2 || (clk & 0x03000000) == 0x03000000) &&
	       (!ldev->use_dl || LG_READ(LG_DL_BASE) == ldev->dl_bus);
}

/* Called with the engine idle, after the X driver had it */
void lg_engine_setup(struct lg_device *ldev)
{
	lg_clock_setup(ldev);
	if (ldev->use_dl)
		lg_dl_setup(ldev);
}

/*
 * Pause the list processor like the VxD (546X.VX 0x44d0); it stays paused
 * until lg_dl_setup() or lg_dl_start() program it again
 */
static void lg_dl_pause(struct lg_device *ldev)
{
	int i;

	if (!(lg_es(ldev) & LG_ES_DL_ACTIVE) ||
	    (LG_READ(LG_DL_CONTROL) & LG_DL_CONTROL_PAUSE))
		return;
	LG_WRITE(LG_DL_CONTROL, LG_READ(LG_DL_CONTROL) | LG_DL_CONTROL_PAUSE);
	ldev->dl_paused = true;
	for (i = 0; i < LG_USEC_TIMEOUT; i++) {
		if ((lg_es(ldev) & LG_ES_DL_STOPPED) || !(lg_es(ldev) & LG_ES_BUSY))
			break;
		udelay(1);
	}
}

/*
 * No engine reset is known: stop the list processor and fail the
 * outstanding work once the engine is idle.  An engine that keeps running
 * may still write the buffers of that work, it stays held until the engine
 * stops (lg_fence_timer retries).
 */
void lg_engine_reset(struct lg_device *ldev)
{
	unsigned long flags;
	int ms;

	if (!ldev->locked_up && ldev->use_dl &&
	    ldev->seq_retired != ldev->seq_emitted) {
		const struct lg_slot *slot =
			&ldev->slot[(ldev->seq_retired + 1) % LG_SLOTS];

		kfree(ldev->hang_list);
		ldev->hang_list = kmemdup(slot->cpu, slot->len, GFP_ATOMIC);
		ldev->hang_len = ldev->hang_list ? slot->len : 0;
		ldev->hang_word = LG_READ(LG_DL_START);
		ldev->hang_seq = ldev->seq_retired + 1;
	}
	if (!ldev->locked_up)
		drm_err(&ldev->drm, "engine lockup (status 0x%08x, 2D 0x%04x, list 0x%08x, batch %llu)\n",
			lg_es(ldev), LG_READ16(LG_STATUS), LG_READ(LG_DL_START),
			ldev->seq_retired + 1);

	timer_delete_sync(&ldev->fence_timer);
	hrtimer_cancel(&ldev->poll_timer);
	if (ldev->use_dl) {
		lg_dl_pause(ldev);
		LG_WRITE(LG_DL_START, LG_DL_HALT);
	}
	ldev->tail = 0;

	for (ms = 0; ms < LG_RESET_IDLE_MS && !lg_engine_idle(ldev); ms++)
		usleep_range(1000, 2000);
	if (!lg_engine_idle(ldev)) {
		if (!ldev->locked_up)
			drm_err(&ldev->drm, "engine does not stop, submissions refused\n");
		ldev->locked_up = true;
		mod_timer(&ldev->fence_timer, jiffies + LG_LOCKUP_TIMEOUT);
		return;
	}
	ldev->locked_up = false;

	spin_lock_irqsave(&ldev->fence_lock, flags);
	ldev->seq_emitted = ldev->seq_queued;
	spin_unlock_irqrestore(&ldev->fence_lock, flags);

	lg_fence_fail_all(ldev);
	lg_engine_setup(ldev);
}

/* ================================================================
 * Register path: the CPU runs the display list words
 */

static int lg_port_write(struct lg_device *ldev, const __le32 *p, u32 n,
			 u32 hdr)
{
	u32 i;

	if (lg_wait_es(ldev, LG_ES_PORT_BUSY))
		return -EBUSY;
	LG_WRITE(LG_3D_PORT, hdr);
	for (i = 0; i < n; i++)
		LG_WRITE(LG_3D_PORT, le32_to_cpu(p[i]));

	/* CLVMD3D 0xb00b8c4e / 0xb00b8d0c: wait for the packet to finish */
	switch (ldev->pio_sync) {
	case LG_PIO_SYNC_MIPMAP:
		if (lg_wait_es(ldev, LG_ES_PORT_BUSY))
			return -EBUSY;
		return lg_wait_es(ldev, LG_ES_TEX_BUSY);
	case LG_PIO_SYNC_LINEAR:
		if (lg_wait_es(ldev, LG_ES_TEX_BUSY))
			return -EBUSY;
		return lg_wait_es(ldev, LG_ES_TEX_BUSY);
	}
	return 0;
}

/*
 * Texture cache flush of the port path (CLVMD3D 0xb00b2387): an invisible
 * dummy triangle, then the cache tags reset.
 */
static int lg_pio_tex_flush(struct lg_device *ldev, u32 render)
{
	if (lg_wait_es(ldev, 0x1e0))
		return -EBUSY;
	LG_WRITE(0x4100, 0);
	LG_WRITE(LG_3D_RENDER, (render & LG_RENDER_DEPTH_MASK) | 0x2008000);
	LG_WRITE(0x4000, 0x60000000);
	LG_WRITE(0x4004, 0x60000000);
	LG_WRITE(0x4008, 0xff0000);
	LG_WRITE(0x400c, 0);
	LG_WRITE(0x4010, 0);
	LG_WRITE(0x4014, 0);
	LG_WRITE(0x4018, 0xa);
	LG_WRITE(0x401c, 0x10000);
	LG_WRITE(0x4024, 0x10000);
	LG_WRITE(0x40c4, 0);
	LG_WRITE(0x40c8, 0x1000000);
	LG_WRITE(0x40fc, 0x10800000);
	if (lg_wait_es(ldev, 0x60))
		return -EBUSY;
	LG_WRITE(LG_3D_RENDER, render);
	LG_WRITE(LAGUNA_REG_BLEND_SRC, ldev->pio_blend_src);
	LG_WRITE(LAGUNA_REG_BLEND_DST, ldev->pio_blend_dst);
	LG_WRITE(0x4018, 0);
	return 0;
}

static u32 lg_dl_write_base(u32 hdr)
{
	switch (hdr & 0xffff0000) {
	case LG_DL_WRITE_400:
		return 0x400;
	case LG_DL_WRITE_4000:
		return 0x4000;
	default:
		return 0;
	}
}

static int lg_pio_run(struct lg_device *ldev, struct lg_slot *slot)
{
	u32 pos = 0, ndw = slot->len / sizeof(u32);
	const __le32 *p = slot->cpu;
	int ret;

	ldev->pio_sync = LG_PIO_SYNC_BEFORE;
	ldev->pio_blend_src = LG_BLEND_OFF_SRC;
	ldev->pio_blend_dst = LG_BLEND_OFF_DST;
	while (pos < ndw) {
		u32 hdr = le32_to_cpu(p[pos++]);
		u32 op = hdr >> 24, n, i;

		if ((hdr >> 27) == 3) {			/* 0x18: 3D registers */
			u32 reg = 0x4000 + ((hdr >> 4) & 0xfff);

			n = hdr & 0xf;
			if (reg <= LG_3D_RENDER && reg + 4 * n > LG_3D_RENDER)
				ldev->pio_render = le32_to_cpu(p[pos + (LG_3D_RENDER - reg) / 4]);
			if (reg <= LAGUNA_REG_BLEND_SRC &&
			    reg + 4 * n > LAGUNA_REG_BLEND_SRC)
				ldev->pio_blend_src = le32_to_cpu(p[pos + (LAGUNA_REG_BLEND_SRC - reg) / 4]);
			if (reg <= LAGUNA_REG_BLEND_DST &&
			    reg + 4 * n > LAGUNA_REG_BLEND_DST)
				ldev->pio_blend_dst = le32_to_cpu(p[pos + (LAGUNA_REG_BLEND_DST - reg) / 4]);
			ret = lg_port_write(ldev, &p[pos], n, hdr);
		} else if (op == 0x00 || op == 0x04 || op == 0x08 || op == 0x0c ||
			   op == 0x11 || op == 0x15) {
			n = hdr & LAGUNA_PRIM_COUNT_MASK;
			ret = lg_port_write(ldev, &p[pos], n,
					    hdr & ~LG_PRIM_TEX_INVALIDATE);
		} else if ((hdr & 0xffffff00) == (LG_DL_WRITE_400 | 0x2000)) {
			n = hdr & 0xff;			/* 16 bit 2D pairs */
			ret = lg_wait_qfree(ldev, n + 1);
			for (i = 0; !ret && i < n; i++) {
				u32 v = le32_to_cpu(p[pos + i]);

				LG_WRITE16(0x400 + (v >> 16) * 2, v & 0xffff);
			}
		} else if ((hdr & 0xf8000000) == 0x28000000) {
			u32 base = lg_dl_write_base(hdr);
			u32 reg = base + ((hdr >> 8) & 0xff) * 4;

			n = hdr & 0xff;
			ret = 0;
			if (base == 0x400)
				ret = lg_wait_qfree(ldev, 2 * n + 1);
			else if (base == 0x4000)	/* port drained, engine idle */
				ret = lg_wait_es(ldev, LG_ES_PORT_BUSY | LG_ES_TEX_BUSY);
			for (i = 0; !ret && i < n; i++)
				LG_WRITE(reg + 4 * i, le32_to_cpu(p[pos + i]));
			if (!ret && base == 0x4000)
				ret = lg_wait_es(ldev, LG_ES_TEX_BUSY);
		} else if ((hdr & 0xff000000) == LG_DL_WAIT) {
			n = 0;
			ret = lg_wait_es(ldev, hdr & 0xffff);
		} else if (hdr == LG_DL_SLOT) {
			n = 0;		/* the vendor's port path skips it */
			ret = 0;
		} else if ((hdr & 0xff000000) == LG_PIO_SYNC) {
			n = 0;
			ret = 0;
			ldev->pio_sync = hdr & 0xff;
		} else if (hdr == LG_PIO_TEX_FLUSH) {
			n = 0;
			ret = lg_pio_tex_flush(ldev, ldev->pio_render);
		} else if ((hdr & 0xff800000) == LG_DL_SKIP) {
			n = hdr & 0xff;
			ret = 0;
		} else if (hdr == LG_DL_HALT) {
			break;
		} else {
			WARN_ONCE(1, "laguna: unknown list word 0x%08x\n", hdr);
			return -EINVAL;
		}
		if (ret)
			return ret;
		pos += n;
	}
	return 0;
}

/* ================================================================
 * Display lists
 */

static u32 lg_tag(struct lg_device *ldev, u64 seq)
{
	return (seq - ldev->tag_base) & 0xff;
}

/* Last batch whose fence the list processor wrote to 0x4404 */
static u64 lg_dl_seq_done(struct lg_device *ldev)
{
	u32 tag = (LG_READ(LG_DL_CONTROL) >> 8) & 0xff;

	return ldev->seq_emitted -
		((lg_tag(ldev, ldev->seq_emitted) - tag) & 0xff);
}

/* Start at batch done + 1, fence_lock held: short bounded waits only */
static void lg_dl_start(struct lg_device *ldev, u64 done)
{
	struct lg_slot *slot = &ldev->slot[(done + 1) % LG_SLOTS];
	int i;

	/* qmExecuteDisplayList restart path (CLGDD32 0xb00b791c..79ba) */
	LG_WRITE(LG_DL_CONTROL, LG_DL_CONTROL_INIT | (lg_tag(ldev, done) << 8));
	for (i = 0; i < 1000 && (lg_es(ldev) & LG_ES_BUSY); i++)
		udelay(1);
	LG_WRITE(LG_DL_START, LG_DL_BRANCH | slot->offset);
	LG_WRITE(LG_DL_TAIL, LG_DL_BRANCH | slot->offset);
	ldev->dl_started = done + 1;
	ldev->dl_paused = false;
}

/* Hand batch seq to the list processor, fence_lock held */
static void lg_dl_emit(struct lg_device *ldev, u64 seq)
{
	struct lg_slot *slot = &ldev->slot[seq % LG_SLOTS];
	__le32 *end = slot->cpu + slot->len / 4;

	lockdep_assert_held(&ldev->fence_lock);

	/* The vendor waits 0x3e0 in lists, 0xbe0 only before palette loads */
	end[0] = cpu_to_le32(LG_DL_WAIT | 0x3e0);
	end[1] = cpu_to_le32(LG_DL_FENCE | (lg_tag(ldev, seq) << 8) |
			     LG_DL_CONTROL_INIT);
	end[2] = cpu_to_le32(LG_DL_SLOT);
	end[3] = cpu_to_le32(LG_DL_HALT);
	slot->len += LG_DL_TAIL_DWORDS * sizeof(u32);
	/* The list is complete before the processor can reach it */
	wmb();

	if (ldev->seq_emitted == ldev->seq_retired) {
		int i;

		/* The last list may still run its tail after the fence; the
		 * vendor restarts a stopped processor only, else the poll does
		 */
		for (i = 0; i < 1000 && !ldev->dl_paused && !lg_dl_stopped(ldev); i++)
			udelay(1);
		if (ldev->dl_paused || lg_dl_stopped(ldev))
			lg_dl_start(ldev, seq - 1);
	} else {
		struct lg_slot *prev = &ldev->slot[(seq - 1) % LG_SLOTS];

		/* Chain: the halt of the previous list becomes a branch */
		prev->cpu[prev->len / 4 - 1] = cpu_to_le32(LG_DL_BRANCH |
							   slot->offset);
		wmb();
		LG_WRITE(LG_DL_TAIL, LG_DL_BRANCH | slot->offset);
	}
	ldev->seq_emitted = seq;
	ldev->last_progress = jiffies;
	mod_timer(&ldev->fence_timer, jiffies + msecs_to_jiffies(10));
}

/* ================================================================
 * Fences
 */

static const char *lg_fence_get_driver_name(struct dma_fence *fence)
{
	return DRIVER_NAME;
}

static const char *lg_fence_get_timeline_name(struct dma_fence *fence)
{
	return "laguna-cmd";
}

static const struct dma_fence_ops lg_fence_ops = {
	.get_driver_name = lg_fence_get_driver_name,
	.get_timeline_name = lg_fence_get_timeline_name,
};

static bool lg_seq_retired(struct lg_device *ldev, u64 seqno)
{
	return seqno <= READ_ONCE(ldev->seq_retired);
}

/* Retire finished batches, true while one is still running */
static bool lg_fence_process(struct lg_device *ldev)
{
	struct lg_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done);
	bool busy;

	spin_lock_irqsave(&ldev->fence_lock, flags);

	if (ldev->seq_retired != ldev->seq_emitted) {
		u64 seq = ldev->seq_emitted;

		if (ldev->use_dl) {
			seq = lg_dl_seq_done(ldev);
			/* The last list also needs the engine done */
			if (seq == ldev->seq_emitted && !lg_engine_idle(ldev))
				seq--;
			/* Stopped at a halt before the chain branch was set,
			 * restarted once per batch
			 */
			if (seq < ldev->seq_emitted && seq >= ldev->seq_retired &&
			    seq + 1 != ldev->dl_started && lg_dl_stopped(ldev) &&
			    lg_engine_idle(ldev) && lg_dl_seq_done(ldev) == seq)
				lg_dl_start(ldev, seq);
		} else if (!lg_engine_idle(ldev)) {
			seq = ldev->seq_retired;
		}
		if (seq > ldev->seq_retired) {
			WRITE_ONCE(ldev->seq_retired, seq);
			ldev->last_progress = jiffies;
		}
	}
	busy = ldev->seq_retired != ldev->seq_emitted;

	list_for_each_entry_safe(f, tmp, &ldev->fence_list, node) {
		if (f->base.seqno > ldev->seq_retired)
			break;
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}

	spin_unlock_irqrestore(&ldev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&ldev->fence_queue);
	return busy;
}

static void lg_poll_start(struct lg_device *ldev)
{
	if (!hrtimer_is_queued(&ldev->poll_timer))
		hrtimer_start(&ldev->poll_timer, ns_to_ktime(LG_POLL_NS),
			      HRTIMER_MODE_REL_SOFT);
}

/* No completion interrupt is known, batches are polled for */
static enum hrtimer_restart lg_poll_timer(struct hrtimer *t)
{
	struct lg_device *ldev = container_of(t, struct lg_device, poll_timer);

	if (lg_fence_process(ldev))
		hrtimer_start(t, ns_to_ktime(LG_POLL_NS), HRTIMER_MODE_REL_SOFT);
	return HRTIMER_NORESTART;
}

void lg_fence_fail_all(struct lg_device *ldev)
{
	struct lg_fence *f, *tmp;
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

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&ldev->fence_queue);
}

struct dma_fence *lg_fence_create(struct lg_device *ldev, u64 seqno)
{
	struct lg_fence *f;
	unsigned long flags;

	f = kzalloc_obj(*f);
	if (!f)
		return NULL;

	dma_fence_init(&f->base, &lg_fence_ops, &ldev->fence_lock,
		       ldev->fence_context, seqno);

	spin_lock_irqsave(&ldev->fence_lock, flags);
	if (seqno <= ldev->seq_retired) {
		dma_fence_signal_locked(&f->base);
	} else {
		/* The pending list holds its own reference */
		dma_fence_get(&f->base);
		list_add_tail(&f->node, &ldev->fence_list);
	}
	spin_unlock_irqrestore(&ldev->fence_lock, flags);

	return &f->base;
}

/* Uninterruptible: a submission is not restartable once batches are queued */
static int lg_seq_wait(struct lg_device *ldev, u64 seqno)
{
	long ret;

	if (lg_fence_process(ldev))
		lg_poll_start(ldev);
	if (lg_seq_retired(ldev, seqno))
		return 0;

	ret = wait_event_timeout(ldev->fence_queue, lg_seq_retired(ldev, seqno),
				 LG_LOCKUP_TIMEOUT);
	return ret ? 0 : -ETIMEDOUT;
}

/* Detects lockups, the poll timer does the regular work */
static void lg_fence_timer(struct timer_list *t)
{
	struct lg_device *ldev = timer_container_of(ldev, t, fence_timer);

	if (lg_fence_process(ldev))
		lg_poll_start(ldev);

	if (READ_ONCE(ldev->seq_retired) == READ_ONCE(ldev->seq_emitted))
		return;

	if (READ_ONCE(ldev->locked_up)) {
		schedule_work(&ldev->reset_work);
		return;
	}

	if (time_after(jiffies, ldev->last_progress + LG_LOCKUP_TIMEOUT))
		schedule_work(&ldev->reset_work);
	else
		mod_timer(&ldev->fence_timer, jiffies + msecs_to_jiffies(10));
}

static void lg_reset_work(struct work_struct *work)
{
	struct lg_device *ldev = container_of(work, struct lg_device,
					      reset_work);

	mutex_lock(&ldev->submit_lock);
	lg_fence_process(ldev);
	if (ldev->seq_retired != ldev->seq_emitted &&
	    (ldev->locked_up ||
	     time_after(jiffies, ldev->last_progress + LG_LOCKUP_TIMEOUT)))
		lg_engine_reset(ldev);
	mutex_unlock(&ldev->submit_lock);
}

void lg_fence_init(struct lg_device *ldev)
{
	spin_lock_init(&ldev->fence_lock);
	INIT_LIST_HEAD(&ldev->fence_list);
	init_waitqueue_head(&ldev->fence_queue);
	timer_setup(&ldev->fence_timer, lg_fence_timer, 0);
	hrtimer_setup(&ldev->poll_timer, lg_poll_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_SOFT);
	INIT_WORK(&ldev->reset_work, lg_reset_work);
	ldev->fence_context = dma_fence_context_alloc(1);
	ldev->seq_queued = 0;
	ldev->seq_emitted = 0;
	ldev->seq_retired = 0;
}

void lg_fence_fini(struct lg_device *ldev)
{
	timer_delete_sync(&ldev->fence_timer);
	hrtimer_cancel(&ldev->poll_timer);
	cancel_work_sync(&ldev->reset_work);
}

/* ================================================================
 * Batches
 *
 * Commands are collected as display list words into a slot.  With display
 * lists a finished batch is chained behind the running one; on the register
 * path the CPU runs the words at kick time.
 */

static int lg_wait_batch(struct lg_device *ldev, u64 seq)
{
	if (lg_seq_wait(ldev, seq)) {
		lg_engine_reset(ldev);
		return -EIO;
	}
	return 0;
}

int lg_kick(struct lg_device *ldev)
{
	struct lg_slot *slot;
	unsigned long flags;
	int ret = 0;
	u64 seq;

	if (!ldev->tail)
		return 0;

	seq = ldev->seq_queued + 1;
	slot = &ldev->slot[seq % LG_SLOTS];
	slot->len = ldev->tail;
	ldev->tail = 0;

	if (!ldev->use_dl) {
		ret = lg_pio_run(ldev, slot);
		spin_lock_irqsave(&ldev->fence_lock, flags);
		ldev->seq_queued = seq;
		ldev->seq_emitted = seq;
		ldev->last_progress = jiffies;
		spin_unlock_irqrestore(&ldev->fence_lock, flags);
		if (ret) {
			lg_engine_reset(ldev);
			return -EIO;
		}
		mod_timer(&ldev->fence_timer, jiffies + msecs_to_jiffies(10));
		lg_poll_start(ldev);
		return 0;
	}

	spin_lock_irqsave(&ldev->fence_lock, flags);
	ldev->seq_queued = seq;
	lg_dl_emit(ldev, seq);
	spin_unlock_irqrestore(&ldev->fence_lock, flags);
	lg_poll_start(ldev);

	/* The slot filled next may still hold an older batch */
	seq++;
	return seq > LG_SLOTS ? lg_wait_batch(ldev, seq - LG_SLOTS) : 0;
}

/* Append display list words to the batch being built */
int lg_emit(struct lg_device *ldev, const u32 *dw, u32 n)
{
	u32 need = n * sizeof(u32), i;
	__le32 *p;
	int ret;

	if (WARN_ON(!n || need > LG_SLOT_USABLE -
				   LG_DL_HEAD_DWORDS * sizeof(u32)))
		return -EINVAL;

	if (ldev->tail + need > LG_SLOT_USABLE) {
		ret = lg_kick(ldev);
		if (ret)
			return ret;
	}

	p = ldev->slot[(ldev->seq_queued + 1) % LG_SLOTS].cpu + ldev->tail / 4;
	/* Every vendor list starts with its fence, never with a primitive
	 * after the previous list's 0x6c800000 and branch: the tag of the
	 * previous batch, written already
	 */
	if (!ldev->tail && ldev->use_dl) {
		*p++ = cpu_to_le32(LG_DL_FENCE | LG_DL_CONTROL_INIT |
				   (lg_tag(ldev, ldev->seq_queued) << 8));
		ldev->tail = LG_DL_HEAD_DWORDS * sizeof(u32);
	}
	/* The list processor fetches little-endian, independent of the host */
	for (i = 0; i < n; i++)
		p[i] = cpu_to_le32(dw[i]);
	ldev->tail += need;
	return 0;
}

/* Wait for all batches and the engine to finish */
int lg_wait_idle_locked(struct lg_device *ldev)
{
	int ret, i;

	ret = lg_seq_wait(ldev, ldev->seq_queued);
	for (i = 0; !ret && !lg_engine_idle(ldev); i++) {
		if (i == LG_USEC_TIMEOUT)
			ret = -EBUSY;
		udelay(1);
	}
	if (!ret && ldev->use_dl && !lg_dl_stopped(ldev))
		lg_dl_pause(ldev);
	if (ret) {
		lg_engine_reset(ldev);
		return -EIO;
	}
	return 0;
}

/* ================================================================
 * Initialization
 */

int lg_dma_init(struct lg_device *ldev)
{
	struct device *dev = ldev->drm.dev;
	int ret, i;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* One buffer: list branches are 24 bit offsets from its base; lists
	 * start behind the 8 byte pool preamble like the vendor's
	 */
	ldev->dl_cpu = dmam_alloc_coherent(dev, LG_DL_POOL_HEAD +
					   LG_SLOTS * LG_SLOT_SIZE,
					   &ldev->dl_bus, GFP_KERNEL);
	if (!ldev->dl_cpu)
		return -ENOMEM;
	for (i = 0; i < LG_SLOTS; i++) {
		ldev->slot[i].offset = LG_DL_POOL_HEAD + i * LG_SLOT_SIZE;
		ldev->slot[i].cpu = ldev->dl_cpu + ldev->slot[i].offset / 4;
	}
	ldev->tail = 0;

	ldev->use_dl = false;
	if (!lg_engine_idle(ldev))
		drm_warn(&ldev->drm, "engine busy at load (status 0x%08x)\n",
			 lg_es(ldev));
	ldev->use_dl = lg_use_dl;
	lg_engine_setup(ldev);
	return 0;
}

void lg_dma_fini(struct lg_device *ldev)
{
	mutex_lock(&ldev->submit_lock);
	if (lg_seq_wait(ldev, ldev->seq_queued))
		lg_engine_reset(ldev);
	if (ldev->use_dl) {
		lg_dl_pause(ldev);
		LG_WRITE(LG_DL_START, LG_DL_HALT);
		LG_WRITE(LG_DL_BASE, 0);
	}
	kfree(ldev->hang_list);
	ldev->hang_list = NULL;
	ldev->hang_len = 0;
	mutex_unlock(&ldev->submit_lock);
}

static int lg_regs_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct lg_device *ldev = to_lg_device(entry->dev);
	static const u16 regs[] = { LG_DL_BASE, LG_DL_CONTROL, LG_ENGINE_STATUS,
				    LG_ENGINE_CLOCK, LG_DL_START, LG_DL_TAIL,
				    LG_3D_RENDER, LG_3D_RT_X, LG_3D_BASE_Y,
				    LG_3D_TEX_CONTROL, LG_3D_TEX_BASE };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		seq_printf(m, "%04x 0x%08x\n", regs[i], LG_READ(regs[i]));
	seq_printf(m, "STATUS 0x%04x QFREE %u CONTROL 0x%04x TILE 0x%02x pitch %u\n",
		   LG_READ16(LG_STATUS), LG_READ8(LG_QFREE),
		   LG_READ16(LG_CONTROL), LG_READ8(LG_TILE), lg_pitch(ldev));
	seq_printf(m, "seq queued %llu emitted %llu retired %llu, dl %d owner %d\n",
		   ldev->seq_queued, ldev->seq_emitted, ldev->seq_retired,
		   ldev->use_dl, !!ldev->engine_owner);
	return 0;
}

/* The display list batches not retired yet, '*' marks the 0x4480 word */
static int lg_dl_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct lg_device *ldev = to_lg_device(entry->dev);
	u32 cur, i;
	u64 seq;

	mutex_lock(&ldev->submit_lock);
	if (ldev->hang_len) {
		seq_printf(m, "lockup batch %llu at list word 0x%08x, %u dwords",
			   ldev->hang_seq, ldev->hang_word, ldev->hang_len / 4);
		for (i = 0; i < ldev->hang_len / 4; i++) {
			u32 w = le32_to_cpu(ldev->hang_list[i]);

			seq_printf(m, "%s%08x%s", (i & 7) ? " " : "\n ", w,
				   w == ldev->hang_word ? "*" : "");
		}
		seq_puts(m, "\n");
	}
	cur = LG_READ(LG_DL_START);
	seq_printf(m, "4480 0x%08x 4404 0x%08x 4424 0x%08x\n", cur,
		   LG_READ(LG_DL_CONTROL), lg_es(ldev));
	for (seq = ldev->seq_retired + 1; ldev->use_dl &&
	     seq <= ldev->seq_emitted && seq + LG_SLOTS > ldev->seq_emitted; seq++) {
		const struct lg_slot *slot = &ldev->slot[seq % LG_SLOTS];

		seq_printf(m, "batch %llu tag 0x%02x at 0x%x, %u dwords", seq,
			   lg_tag(ldev, seq), slot->offset, slot->len / 4);
		for (i = 0; i < slot->len / 4; i++) {
			u32 w = le32_to_cpu(slot->cpu[i]);

			seq_printf(m, "%s%08x%s", (i & 7) ? " " : "\n ", w,
				   w == cur ? "*" : "");
		}
		seq_puts(m, "\n");
	}
	mutex_unlock(&ldev->submit_lock);
	return 0;
}

void lg_debugfs_init(struct lg_device *ldev)
{
	drm_debugfs_add_file(&ldev->drm, "laguna_regs", lg_regs_show, NULL);
	drm_debugfs_add_file(&ldev->drm, "laguna_dl", lg_dl_show, NULL);
}
