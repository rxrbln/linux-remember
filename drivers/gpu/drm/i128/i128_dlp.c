// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Display list ring, batch queue and fences of the Number Nine
 * Revolution IV driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The display list processor fetches 16 byte instruction words from local
 * memory; a format 0 word writes up to three drawing engine registers
 * (0x000 - 0x1fc), including the 2D (XY1) and 3D (3D_TRIG) triggers, and
 * waits for the engine before each write.  Lists start with DL_ADR and run
 * to the exclusive end address in DL_CNTRL, which sets STP when reached.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#include <drm/drm_debugfs.h>

#include "i128_drv.h"

static unsigned int i128_ring_kb = 256;
module_param_named(ring_kb, i128_ring_kb, uint, 0444);
MODULE_PARM_DESC(ring_kb, "Display list ring size in KiB, 16 to 1024 (default 256)");

#define I128_POLL_NS		(25 * NSEC_PER_USEC)
#define I128_IDLE_USEC		100000
#define I128_NR_STAGING		4

/* Bus master status write of the engine state on each idle edge */
#define I128_PCI_BMWA		(I128_RBASE_I + 0xe0)
#define I128_PCI_BMTM		(I128_RBASE_I + 0xe4)
#	define I128_BMTM_ALL		0x001fffff
#	define I128_BMTM_IDLE_EDGES	((1 << 4) | (1 << 10) | (1 << 13) | \
					 (1 << 15) | (1 << 19))
#define I128_BMS_REPORTED	(1u << 31)
#define I128_BMS_BUSY		0x5b	/* DLPB, RPB, PRV, MCB, DEB */
/* Polls trusting the status dword before reading the registers anyway */
#define I128_BM_MAX_SKIPS	40

/* ================================================================
 * Engine state
 */

/* Decoders and memory window 0 over all of local memory like the X driver,
 * keeping the rest of CONFIG1; never pulse the soft resets
 */
void i128_hw_init(struct i128_device *idev)
{
	const u32 dec = I128_C1_EG | I128_C1_EW | I128_C1_ED | I128_C1_EI;
	u32 c1 = I128_READ_IO(I128_IO_CONFIG1);
	u32 code = 8;

	if ((c1 & dec) != dec) {
		c1 |= dec;
		I128_WRITE_IO(I128_IO_CONFIG1, c1);
	}
	if (c1 & I128_C1_EW0)
		return;

	while ((SZ_1M << (code - 8)) < idev->vram_size)
		code++;
	I128_WRITE(I128_MW0_CTRL, 0);
	I128_WRITE(I128_MW0_SZ, code);
	I128_WRITE(I128_MW0_ORG, 0);
	I128_WRITE(I128_MW0_MASK, 0xffffffff);
	I128_WRITE_IO(I128_IO_CONFIG1, c1 | I128_C1_EW0);
}

/* The X driver drives the card: graphics core owns memory, window 0 is up */
bool i128_hw_ready(struct i128_device *idev)
{
	return !(I128_READ_IO(I128_IO_VGA_CTL) & I128_VGA_MUX) &&
	       (I128_READ_IO(I128_IO_CONFIG1) & I128_C1_EW0) &&
	       !I128_READ(I128_MW0_ORG);
}

/* Flush the window write cache and drop its read cache: any write to the
 * window registers does both, MWC_FLSH is the documented trigger
 */
void i128_mw_flush(struct i128_device *idev)
{
	int i;

	I128_WRITE(I128_MW0_CTRL, I128_READ(I128_MW0_CTRL) & ~I128_MW_IDLE);
	I128_WRITE(I128_MWC_FLSH, 0);
	for (i = 0; i < 1000; i++) {
		if (I128_READ(I128_MW0_CTRL) & I128_MW_IDLE)
			return;
		udelay(1);
	}
	drm_dbg_driver(&idev->drm, "memory window still busy\n");
}

/* Byte permutation HDF[2:1] of window 0: 01 swaps 16 bit, 11 32 bit units */
u32 i128_aperture_swap(struct i128_device *idev)
{
	switch ((I128_READ(I128_MW0_CTRL) & I128_MW_HDF_MASK) >> (I128_MW_HDF_SHIFT + 1)) {
	case 1:
		return 2;
	case 3:
		return 4;
	default:
		return 0;
	}
}

static bool i128_engine_idle(struct i128_device *idev)
{
	return (I128_READ(I128_D(I128_DL_CNTRL)) & I128_DL_STP) &&
	       !(I128_READ(I128_D(I128_BUSY)) & 1) &&
	       !(I128_READ(I128_D(I128_FLOW)) & I128_FLOW_BUSY);
}

static int i128_wait_engine_idle(struct i128_device *idev)
{
	int i;

	for (i = 0; i < I128_IDLE_USEC; i++) {
		if (i128_engine_idle(idev))
			return 0;
		udelay(1);
	}
	return -EBUSY;
}

/*
 * A soft reset loses the SGRAM setup only the BIOS and the X driver redo,
 * so a lockup aborts the display list and waits; an engine that stays busy
 * is not used any more.
 */
static void i128_lockup(struct i128_device *idev)
{
	unsigned long flags;

	mutex_lock(&idev->access_lock);
	drm_err(&idev->drm, "engine lockup (DL_ADR 0x%08x DL_CNTRL 0x%08x FLOW 0x%02x BUSY 0x%x, batch %llu of %u bytes)\n",
		I128_READ(I128_D(I128_DL_ADR)), I128_READ(I128_D(I128_DL_CNTRL)),
		I128_READ(I128_D(I128_FLOW)), I128_READ(I128_D(I128_BUSY)),
		idev->seq_emitted, idev->seq_emitted != idev->seq_retired ?
		(I128_READ(I128_D(I128_DL_CNTRL)) & I128_DL_ADDR_MASK) -
		idev->ring_gpu : 0);
	atomic64_inc(&idev->stats.lockups);

	hrtimer_cancel(&idev->poll_timer);

	spin_lock_irqsave(&idev->fence_lock, flags);
	I128_WRITE(I128_D(I128_DL_CNTRL), I128_DL_STP);
	/* Queued batches are dropped and fail with the started one */
	idev->seq_emitted = idev->seq_queued;
	spin_unlock_irqrestore(&idev->fence_lock, flags);

	idev->wptr = 0;
	idev->pend_n = 0;
	idev->trig_3d = false;
	i128_ring_shadow_reset(idev);

	/* A FLOW PRV latched by the last 3D triangle clears with a command */
	if (!i128_engine_idle(idev)) {
		I128_WRITE(I128_D(I128_CMD), I128_OPC_TEX_INV);
		I128_WRITE(I128_D(I128_XY1), 0);
	}
	if (i128_wait_engine_idle(idev)) {
		drm_err(&idev->drm, "engine still busy (FLOW 0x%02x), rendering disabled\n",
			I128_READ(I128_D(I128_FLOW)));
		idev->dead = true;
	}
	mutex_unlock(&idev->access_lock);
}

/* ================================================================
 * Fences
 */

static const char *i128_fence_get_driver_name(struct dma_fence *fence)
{
	return DRIVER_NAME;
}

static const char *i128_fence_get_timeline_name(struct dma_fence *fence)
{
	return "i128-dlp";
}

static const struct dma_fence_ops i128_fence_ops = {
	.get_driver_name = i128_fence_get_driver_name,
	.get_timeline_name = i128_fence_get_timeline_name,
};

static bool i128_seq_retired(struct i128_device *idev, u64 seqno)
{
	return seqno <= READ_ONCE(idev->seq_retired);
}

/*
 * Write the newest flip whose batch retired, older ones are never shown;
 * the display takes the address at the next retrace.  fence_lock held.
 */
void i128_flip_write(struct i128_device *idev)
{
	u32 i, n = 0;

	lockdep_assert_held(&idev->fence_lock);

	while (n < idev->flipq_n && idev->flipq[n].seq <= idev->seq_retired)
		n++;
	if (!n)
		return;

	I128_WRITE(I128_DB_ADR, idev->flipq[n - 1].addr);
	idev->flip_written = idev->flipq[n - 1].offset;
	idev->flip_latch = true;
	for (i = n; i < idev->flipq_n; i++)
		idev->flipq[i - n] = idev->flipq[i];
	idev->flipq_n -= n;
	atomic64_inc(&idev->stats.flips);
}

/* A flip in flight: not written yet, or not taken by the display yet */
bool i128_flip_busy(struct i128_device *idev)
{
	unsigned long flags;
	bool busy;

	spin_lock_irqsave(&idev->fence_lock, flags);
	if (idev->flip_latch && !(I128_READ(I128_DB_ADR) & I128_DB_AS)) {
		idev->flip_shown = idev->flip_written;
		idev->flip_latch = false;
	}
	busy = idev->flipq_n || idev->flip_latch;
	spin_unlock_irqrestore(&idev->fence_lock, flags);
	return busy;
}

/* Retire the running batch once the list ended and the engine is idle */
static bool i128_fence_process(struct i128_device *idev)
{
	struct i128_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done);
	bool busy;

	spin_lock_irqsave(&idev->fence_lock, flags);

	/*
	 * The status dword saves the register reads while the engine still
	 * reports busy; written edges can be dropped, so the registers are
	 * read every few polls regardless and decide retirement.
	 */
	if (idev->seq_retired != idev->seq_emitted && idev->bm_status) {
		u32 st = READ_ONCE(*idev->bm_status);

		atomic64_inc(&idev->stats.polls);
		if ((!(st & I128_BMS_REPORTED) || (st & I128_BMS_BUSY)) &&
		    ++idev->bm_skips < I128_BM_MAX_SKIPS) {
			spin_unlock_irqrestore(&idev->fence_lock, flags);
			return true;
		}
		idev->bm_skips = 0;
	} else if (idev->seq_retired != idev->seq_emitted) {
		atomic64_inc(&idev->stats.polls);
	}
	if (idev->seq_retired != idev->seq_emitted) {
		u32 adr = I128_READ(I128_D(I128_DL_ADR)) & I128_DL_ADDR_MASK;

		atomic64_inc(&idev->stats.mmio_polls);
		if (adr != idev->last_dl_adr) {
			idev->last_dl_adr = adr;
			idev->last_progress = jiffies;
		}
		if (i128_engine_idle(idev)) {
			WRITE_ONCE(idev->seq_retired, idev->seq_emitted);
			idev->last_progress = jiffies;
		}
	}
	if (idev->flipq_n)
		i128_flip_write(idev);
	/* The list copy needs process context */
	if (idev->seq_queued != idev->seq_emitted &&
	    idev->seq_retired == idev->seq_emitted)
		queue_work(system_highpri_wq, &idev->start_work);
	busy = idev->seq_retired != idev->seq_emitted;

	list_for_each_entry_safe(f, tmp, &idev->fence_list, node) {
		if (f->base.seqno > idev->seq_retired)
			break;
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}

	spin_unlock_irqrestore(&idev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&idev->fence_queue);
	return busy;
}

static void i128_poll_start(struct i128_device *idev)
{
	if (!hrtimer_is_queued(&idev->poll_timer))
		hrtimer_start(&idev->poll_timer, ns_to_ktime(I128_POLL_NS),
			      HRTIMER_MODE_REL_SOFT);
}

static enum hrtimer_restart i128_poll_timer(struct hrtimer *t)
{
	struct i128_device *idev = container_of(t, struct i128_device, poll_timer);

	if (i128_fence_process(idev))
		hrtimer_start(t, ns_to_ktime(I128_POLL_NS), HRTIMER_MODE_REL_SOFT);
	return HRTIMER_NORESTART;
}

static void i128_fence_fail_all(struct i128_device *idev)
{
	struct i128_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&idev->fence_lock, flags);
	WRITE_ONCE(idev->seq_retired, idev->seq_emitted);
	list_for_each_entry_safe(f, tmp, &idev->fence_list, node) {
		dma_fence_set_error(&f->base, -EIO);
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}
	spin_unlock_irqrestore(&idev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&idev->fence_queue);
}

struct dma_fence *i128_fence_create(struct i128_device *idev, u64 seqno)
{
	struct i128_fence *f;
	unsigned long flags;

	f = kzalloc_obj(*f);
	if (!f)
		return NULL;

	dma_fence_init(&f->base, &i128_fence_ops, &idev->fence_lock,
		       idev->fence_context, seqno);

	spin_lock_irqsave(&idev->fence_lock, flags);
	if (seqno <= idev->seq_retired) {
		dma_fence_signal_locked(&f->base);
	} else {
		/* The pending list holds its own reference */
		dma_fence_get(&f->base);
		list_add_tail(&f->node, &idev->fence_list);
	}
	spin_unlock_irqrestore(&idev->fence_lock, flags);

	return &f->base;
}

/* Uninterruptible: a submission is not restartable once batches are queued */
static int i128_seq_wait(struct i128_device *idev, u64 seqno)
{
	long ret;

	if (i128_fence_process(idev))
		i128_poll_start(idev);
	if (i128_seq_retired(idev, seqno))
		return 0;

	ret = wait_event_timeout(idev->fence_queue, i128_seq_retired(idev, seqno),
				 I128_LOCKUP_TIMEOUT);
	return ret ? 0 : -ETIMEDOUT;
}

/* Wait for a batch, aborting the list when the engine locked up */
int i128_ring_wait(struct i128_device *idev, u64 seqno)
{
	ktime_t t0 = ktime_get();
	int ret = i128_seq_wait(idev, seqno);

	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)),
		     &idev->stats.space_wait_ns);
	if (ret) {
		i128_lockup(idev);
		i128_fence_fail_all(idev);
		return -EIO;
	}
	return 0;
}

/* Detects lockups, the poll timer does the regular work */
static void i128_fence_timer(struct timer_list *t)
{
	struct i128_device *idev = timer_container_of(idev, t, fence_timer);

	if (i128_fence_process(idev))
		i128_poll_start(idev);

	if (READ_ONCE(idev->seq_retired) == READ_ONCE(idev->seq_emitted))
		return;

	if (time_after(jiffies, idev->last_progress + I128_LOCKUP_TIMEOUT))
		schedule_work(&idev->lockup_work);
	else
		mod_timer(&idev->fence_timer, jiffies + msecs_to_jiffies(10));
}

static void i128_lockup_work(struct work_struct *work)
{
	struct i128_device *idev = container_of(work, struct i128_device,
						lockup_work);

	mutex_lock(&idev->submit_lock);
	i128_fence_process(idev);
	if (idev->seq_retired != idev->seq_emitted &&
	    time_after(jiffies, idev->last_progress + I128_LOCKUP_TIMEOUT)) {
		i128_lockup(idev);
		i128_fence_fail_all(idev);
	}
	mutex_unlock(&idev->submit_lock);
}

static void i128_start_work(struct work_struct *work)
{
	struct i128_device *idev = container_of(work, struct i128_device,
						start_work);

	mutex_lock(&idev->access_lock);
	i128_start_locked(idev);
	mutex_unlock(&idev->access_lock);
}

void i128_fence_init(struct i128_device *idev)
{
	mutex_init(&idev->access_lock);
	INIT_WORK(&idev->start_work, i128_start_work);
	spin_lock_init(&idev->fence_lock);
	INIT_LIST_HEAD(&idev->fence_list);
	init_waitqueue_head(&idev->fence_queue);
	timer_setup(&idev->fence_timer, i128_fence_timer, 0);
	hrtimer_setup(&idev->poll_timer, i128_poll_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_SOFT);
	INIT_WORK(&idev->lockup_work, i128_lockup_work);
	idev->fence_context = dma_fence_context_alloc(1);
}

void i128_fence_fini(struct i128_device *idev)
{
	timer_delete_sync(&idev->fence_timer);
	hrtimer_cancel(&idev->poll_timer);
	cancel_work_sync(&idev->lockup_work);
	cancel_work_sync(&idev->start_work);
}

/* ================================================================
 * Batches
 *
 * Register writes are packed into list words in a staging buffer.  A
 * queued batch is copied to the start of the list area and started once
 * the previous batch retired, the list address counter never wraps.
 */

/* Hand the oldest queued batch to the list processor, access_lock held */
void i128_start_locked(struct i128_device *idev)
{
	struct i128_batch *b;
	unsigned long flags;
	u64 seq;

	lockdep_assert_held(&idev->access_lock);

	if (idev->dead || idev->engine_owner ||
	    READ_ONCE(idev->seq_queued) == idev->seq_emitted ||
	    READ_ONCE(idev->seq_retired) != idev->seq_emitted)
		return;

	seq = idev->seq_emitted + 1;
	b = &idev->batch[seq % idev->nr_batches];

	/* CPU mappings fault again and wait for the engine */
	if (idev->cpu_mapped) {
		unmap_mapping_range(idev->drm.anon_inode->i_mapping, 0, 0, 1);
		idev->cpu_mapped = false;
	}
	memcpy_toio(idev->ring_io, b->words, b->size);
	wmb();
	i128_mw_flush(idev);

	spin_lock_irqsave(&idev->fence_lock, flags);
	if (idev->bm_status) {
		WRITE_ONCE(*idev->bm_status, 0);
		idev->bm_skips = 0;
		I128_WRITE(I128_PCI_BMWA, lower_32_bits(idev->bm_bus));
		I128_WRITE(I128_PCI_BMTM, I128_BMTM_ALL & ~I128_BMTM_IDLE_EDGES);
	}
	I128_WRITE(I128_D(I128_DL_ADR), idev->ring_gpu);
	I128_WRITE(I128_D(I128_DL_CNTRL), idev->ring_gpu + b->size);
	idev->seq_emitted = seq;
	idev->last_progress = jiffies;
	idev->last_dl_adr = idev->ring_gpu;
	spin_unlock_irqrestore(&idev->fence_lock, flags);

	atomic64_inc(&idev->stats.batches);
	atomic64_add(b->size, &idev->stats.ring_bytes);
	mod_timer(&idev->fence_timer, jiffies + msecs_to_jiffies(10));
	i128_poll_start(idev);
	/* The staging buffer is free again */
	wake_up_all(&idev->fence_queue);
}

/* The window may swap bytes on the way to memory, lists are little-endian */
static void i128_ring_put(struct i128_device *idev, u32 *p, u32 val)
{
	switch (idev->swap) {
	case 2:
		val = ((val & 0x00ff00ff) << 8) | ((val >> 8) & 0x00ff00ff);
		break;
	case 4:
		val = swab32(val);
		break;
	}
	*p = (__force u32)cpu_to_le32(val);
}

/* Write the pending register writes as one list word, A then B then C */
static void i128_ring_flush_word(struct i128_device *idev)
{
	u32 *w = idev->batch[(idev->seq_queued + 1) % idev->nr_batches].words +
		 idev->wptr / 4;
	u32 n = idev->pend_n, ctl = 0, i;

	if (!n)
		return;

	for (i = 0; i < n; i++) {
		u32 reg = idev->pend_reg[i];

		ctl |= (reg & 0xfc) << (8 * i);
		if (reg & 0x100)
			ctl |= 1 << (28 + i);
	}
	ctl |= (n % 3) << 26;	/* WCNT: 1 A, 2 A and B, 0 all three */

	i128_ring_put(idev, w, ctl);
	for (i = 0; i < 3; i++)
		i128_ring_put(idev, w + 1 + i, i < n ? idev->pend_val[i] : 0);
	idev->wptr += I128_DL_WORD;
	idev->pend_n = 0;
}

/* Engine state registers keep their value, writing the same is dropped */
static bool i128_reg_shadowed(u32 reg)
{
	return reg >= I128_BUF_CTRL && reg != I128_DL_ADR && reg != I128_DL_CNTRL &&
	       (reg < I128_XY0 || reg > I128_XY3) && reg != I128_3D_TRIG;
}

/* The engine keeps the state of a submission, nothing else draws then */
void i128_ring_shadow_reset(struct i128_device *idev)
{
	bitmap_zero(idev->shadow_valid, ARRAY_SIZE(idev->shadow));
}

void i128_ring_reg(struct i128_device *idev, u32 reg, u32 val)
{
	u32 i = reg / 4;

	if (i128_reg_shadowed(reg)) {
		if (test_bit(i, idev->shadow_valid) && idev->shadow[i] == val) {
			atomic64_inc(&idev->stats.reg_skips);
			return;
		}
		idev->shadow[i] = val;
		__set_bit(i, idev->shadow_valid);
		/* U and V of a vertex follow a new W */
		if (reg >= I128_CP(1) && (reg - I128_CP(1)) / 4 % 8 == I128_VC_W) {
			__clear_bit(i + I128_VC_U - I128_VC_W, idev->shadow_valid);
			__clear_bit(i + I128_VC_V - I128_VC_W, idev->shadow_valid);
		}
	}
	atomic64_inc(&idev->stats.reg_writes);

	if (reg == I128_CMD)
		idev->last_cmd = val;
	idev->pend_reg[idev->pend_n] = reg;
	idev->pend_val[idev->pend_n] = val;
	if (++idev->pend_n == 3)
		i128_ring_flush_word(idev);
}

/* A trigger must be the last write of its word */
void i128_ring_trigger(struct i128_device *idev, u32 reg, u32 val)
{
	i128_ring_reg(idev, reg, val);
	i128_ring_flush_word(idev);
	idev->trig_3d = reg == I128_3D_TRIG;
}

/* Make room for nwrites register writes in the batch being built, the
 * partial word and the trailer of i128_ring_kick
 */
int i128_ring_begin(struct i128_device *idev, u32 nwrites)
{
	u32 bytes = (nwrites + 3) * I128_DL_WORD;
	u64 prev;
	int ret;

	if (WARN_ON(bytes > idev->ring_size))
		return -EINVAL;

	if (idev->wptr + bytes > idev->ring_size) {
		ret = i128_ring_kick(idev);
		if (ret)
			return ret;
	}

	/* A new batch reuses the staging of an older one once it started */
	if (!idev->wptr && !idev->pend_n &&
	    idev->seq_queued + 1 > idev->nr_batches) {
		prev = idev->seq_queued + 1 - idev->nr_batches;
		if (READ_ONCE(idev->seq_emitted) < prev) {
			ret = i128_ring_wait(idev, prev);
			if (ret)
				return ret;
		}
	}
	return 0;
}

/* Queue the batch being built, starting it if the engine is idle */
int i128_ring_kick(struct i128_device *idev)
{
	unsigned long flags;
	u64 seq;

	/*
	 * FLOW PRV can stay set after the last 3D triangle of a list until
	 * the next command is dispatched: end with a texture cache invalidate.
	 */
	if (idev->trig_3d) {
		u32 cmd = idev->last_cmd;

		i128_ring_reg(idev, I128_CMD, I128_OPC_TEX_INV);
		i128_ring_trigger(idev, I128_XY1, 0);
		i128_ring_reg(idev, I128_CMD, cmd);
	}
	i128_ring_flush_word(idev);
	if (!idev->wptr)
		return 0;

	seq = idev->seq_queued + 1;
	idev->batch[seq % idev->nr_batches].size = idev->wptr;
	idev->wptr = 0;

	spin_lock_irqsave(&idev->fence_lock, flags);
	idev->seq_queued = seq;
	spin_unlock_irqrestore(&idev->fence_lock, flags);

	mutex_lock(&idev->access_lock);
	i128_start_locked(idev);
	mutex_unlock(&idev->access_lock);
	i128_poll_start(idev);
	return 0;
}

/*
 * Wait until no batch runs before host accesses to video memory,
 * access_lock held so that no batch starts.  The lockup handling needs
 * the lock, a locked up engine times out.
 */
int i128_wait_running(struct i128_device *idev)
{
	lockdep_assert_held(&idev->access_lock);

	if (i128_fence_process(idev))
		i128_poll_start(idev);
	if (!wait_event_timeout(idev->fence_queue,
				READ_ONCE(idev->seq_retired) ==
				READ_ONCE(idev->seq_emitted),
				I128_LOCKUP_TIMEOUT))
		return -ETIMEDOUT;
	return 0;
}

int i128_wait_idle_locked(struct i128_device *idev)
{
	ktime_t t0 = ktime_get();
	int ret;

	ret = i128_ring_kick(idev);
	if (!ret)
		ret = i128_seq_wait(idev, idev->seq_queued);
	if (!ret && i128_hw_ready(idev))
		ret = i128_wait_engine_idle(idev);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)),
		     &idev->stats.idle_wait_ns);
	if (ret) {
		i128_lockup(idev);
		i128_fence_fail_all(idev);
		return -EIO;
	}
	return 0;
}

/* ================================================================
 * Initialization
 */

static void i128_batch_free(struct i128_device *idev)
{
	u32 i;

	for (i = 0; idev->batch && i < idev->nr_batches; i++)
		kvfree(idev->batch[i].words);
	kfree(idev->batch);
	idev->batch = NULL;
}

int i128_dlp_init(struct i128_device *idev)
{
	u32 size = clamp(i128_ring_kb, 16U, 1024U) * SZ_1K;
	u32 i;
	int ret;

	size = rounddown_pow_of_two(size);
	idev->ring_size = size;

	idev->nr_batches = I128_NR_STAGING;
	idev->batch = kcalloc(idev->nr_batches, sizeof(*idev->batch), GFP_KERNEL);
	if (!idev->batch)
		return -ENOMEM;
	for (i = 0; i < idev->nr_batches; i++) {
		idev->batch[i].words = kvmalloc(size, GFP_KERNEL);
		if (!idev->batch[i].words) {
			ret = -ENOMEM;
			goto err_batch;
		}
	}

	ret = i128_bo_create_pinned(idev, size, true, &idev->ring_bo);
	if (ret)
		goto err_batch;
	idev->ring_gpu = i128_bo_vram_offset(idev->ring_bo);
	idev->ring_io = ioremap_wc(idev->fb_base + idev->ring_gpu, size);
	if (!idev->ring_io) {
		ret = -ENOMEM;
		goto err_bo;
	}

	idev->wptr = 0;
	idev->pend_n = 0;
	idev->trig_3d = false;

	/* The status write is a plain PCI master write, also on PCI boards */
	pci_set_master(to_pci_dev(idev->drm.dev));
	if (!dma_set_mask_and_coherent(idev->drm.dev, DMA_BIT_MASK(32)))
		idev->bm_status = dma_alloc_coherent(idev->drm.dev, sizeof(u32),
						     &idev->bm_bus, GFP_KERNEL);
	return 0;

err_bo:
	i128_bo_put(idev->ring_bo);
	idev->ring_bo = NULL;
err_batch:
	i128_batch_free(idev);
	return ret;
}

void i128_dlp_fini(struct i128_device *idev)
{
	mutex_lock(&idev->submit_lock);
	if (idev->seq_queued != idev->seq_retired &&
	    i128_seq_wait(idev, idev->seq_queued)) {
		i128_lockup(idev);
		i128_fence_fail_all(idev);
	}
	mutex_unlock(&idev->submit_lock);

	if (idev->bm_status) {
		I128_WRITE(I128_PCI_BMTM, I128_BMTM_ALL);
		dma_free_coherent(idev->drm.dev, sizeof(u32), idev->bm_status,
				  idev->bm_bus);
		idev->bm_status = NULL;
	}
	if (idev->ring_io)
		iounmap(idev->ring_io);
	idev->ring_io = NULL;
	i128_bo_put(idev->ring_bo);
	idev->ring_bo = NULL;
	i128_batch_free(idev);
}

/* ================================================================
 * Statistics
 */

static int i128_stats_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct i128_device *idev = to_i128_device(entry->dev);
	struct i128_stats *st = &idev->stats;

	seq_printf(m, "seq_queued %llu\nseq_emitted %llu\nseq_retired %llu\n",
		   idev->seq_queued, idev->seq_emitted, idev->seq_retired);
	seq_printf(m, "dl_adr 0x%08x\ndl_cntrl 0x%08x\nflow 0x%02x\nbusy 0x%x\n",
		   I128_READ(I128_D(I128_DL_ADR)), I128_READ(I128_D(I128_DL_CNTRL)),
		   I128_READ(I128_D(I128_FLOW)), I128_READ(I128_D(I128_BUSY)));
	seq_printf(m, "ring_gpu 0x%08x\nring_size %u\nwptr %u\nhw_ready %d\ndead %d\n",
		   idev->ring_gpu, idev->ring_size, idev->wptr,
		   i128_hw_ready(idev), idev->dead);
	seq_printf(m, "config1 0x%08x\nvga_ctl 0x%08x\nmw0_ctrl 0x%08x\nmw0_sz 0x%08x\n",
		   I128_READ_IO(I128_IO_CONFIG1), I128_READ_IO(I128_IO_VGA_CTL),
		   I128_READ(I128_MW0_CTRL), I128_READ(I128_MW0_SZ));
	seq_printf(m, "submits %lld\nbatches %lld\ncmd_bytes %lld\nring_bytes %lld\ntriangles %lld\n",
		   atomic64_read(&st->submits), atomic64_read(&st->batches),
		   atomic64_read(&st->cmd_bytes), atomic64_read(&st->ring_bytes),
		   atomic64_read(&st->triangles));
	seq_printf(m, "submit_ns %lld\nvalidate_ns %lld\nspace_wait_ns %lld\nidle_wait_ns %lld\npolls %lld\nmmio_polls %lld\n",
		   atomic64_read(&st->submit_ns), atomic64_read(&st->validate_ns),
		   atomic64_read(&st->space_wait_ns), atomic64_read(&st->idle_wait_ns),
		   atomic64_read(&st->polls), atomic64_read(&st->mmio_polls));
	seq_printf(m, "reg_writes %lld\nreg_skips %lld\n",
		   atomic64_read(&st->reg_writes), atomic64_read(&st->reg_skips));
	seq_printf(m, "flips %lld\nflip_waits %lld\n", atomic64_read(&st->flips),
		   atomic64_read(&st->flip_waits));
	seq_printf(m, "dma %s\ndma_moves %lld\ndma_bytes %lld\n",
		   idev->dma == I128_DMA_ON ? "on" :
		   idev->dma == I128_DMA_OFF ? "off" : "untested",
		   atomic64_read(&st->dma_moves), atomic64_read(&st->dma_bytes));
	seq_printf(m, "engine_acquires %lld\nengine_held_ns %lld\nlockups %lld\n",
		   atomic64_read(&st->engine_acquires),
		   atomic64_read(&st->engine_held_ns), atomic64_read(&st->lockups));
	seq_printf(m, "moves %lld\nmove_bytes %lld\nmove_ns %lld\nevictions %lld\n",
		   atomic64_read(&st->moves), atomic64_read(&st->move_bytes),
		   atomic64_read(&st->move_ns), atomic64_read(&st->evictions));
	return 0;
}

void i128_stats_init(struct i128_device *idev)
{
	drm_debugfs_add_file(&idev->drm, "i128_stats", i128_stats_show, NULL);
}
