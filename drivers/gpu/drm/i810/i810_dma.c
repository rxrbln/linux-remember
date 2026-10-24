/* i810_dma.c -- DMA support for the i810 -*- linux-c -*-
 * Created: Mon Dec 13 01:50:01 1999 by jhartmann@precisioninsight.com
 *
 * Copyright 1999 Precision Insight, Inc., Cedar Park, Texas.
 * Copyright 2000 VA Linux Systems, Inc., Sunnyvale, California.
 * Copyright 2026 René Rebe <rene@exactco.de>
 * All Rights Reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the next
 * paragraph) shall be included in all copies or substantial portions of the
 * Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * PRECISION INSIGHT AND/OR ITS SUPPLIERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 *
 * Authors: Rickard E. (Rik) Faith <faith@valinux.com>
 *	    Jeff Hartmann <jhartmann@valinux.com>
 *          Keith Whitwell <keith@tungstengraphics.com>
 *
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#include <drm/drm_debugfs.h>

#include "i810_drv.h"

static unsigned int i810_poll_us = 500;
module_param_named(poll_us, i810_poll_us, uint, 0644);
MODULE_PARM_DESC(poll_us, "Status page poll interval in microseconds without interrupt");

#define I810_GTT_PAGE		4096

/* ================================================================
 * Fences
 */

static const char *i810_fence_get_driver_name(struct dma_fence *fence)
{
	return "i810";
}

static const char *i810_fence_get_timeline_name(struct dma_fence *fence)
{
	return "i810-ring";
}

static const struct dma_fence_ops i810_fence_ops = {
	.get_driver_name = i810_fence_get_driver_name,
	.get_timeline_name = i810_fence_get_timeline_name,
};

static bool i810_seq_retired(struct i810_device *idev, u64 seqno)
{
	return seqno <= READ_ONCE(idev->seq_retired);
}

static u32 i810_ring_head(struct i810_device *idev)
{
	return I810_READ(LP_RING + RING_HEAD) & HEAD_ADDR;
}

/* Retire submissions up to the stored sequence number, true while busy */
static bool __i810_fence_process(struct i810_device *idev)
{
	struct i810_fence *f, *tmp;
	unsigned long flags;
	u64 outstanding;
	LIST_HEAD(done);
	u32 hw, delta;
	bool busy;

	spin_lock_irqsave(&idev->fence_lock, flags);

	hw = le32_to_cpu(READ_ONCE(idev->hws[I810_HWS_SEQ]));
	outstanding = idev->seq_emitted - idev->seq_retired;
	delta = hw - lower_32_bits(idev->seq_retired);
	if (delta && delta <= outstanding) {
		WRITE_ONCE(idev->seq_retired, idev->seq_retired + delta);
		idev->last_progress = jiffies;
	}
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

static void i810_poll_arm(struct i810_device *idev)
{
	if (!idev->irq_requested && !hrtimer_is_queued(&idev->poll_timer))
		hrtimer_start(&idev->poll_timer,
			      ns_to_ktime((u64)max(i810_poll_us, 20U) * NSEC_PER_USEC),
			      HRTIMER_MODE_REL_HARD);
}

void i810_fence_process(struct i810_device *idev)
{
	if (__i810_fence_process(idev))
		i810_poll_arm(idev);
}

static enum hrtimer_restart i810_poll_timer(struct hrtimer *t)
{
	struct i810_device *idev = container_of(t, struct i810_device, poll_timer);

	if (__i810_fence_process(idev))
		hrtimer_forward_now(t, ns_to_ktime((u64)max(i810_poll_us, 20U) *
						   NSEC_PER_USEC));
	else
		return HRTIMER_NORESTART;
	return HRTIMER_RESTART;
}

static void i810_fence_fail_all(struct i810_device *idev)
{
	struct i810_fence *f, *tmp;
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

struct dma_fence *i810_fence_create(struct i810_device *idev, u64 seqno)
{
	struct i810_fence *f;
	unsigned long flags;

	f = kzalloc_obj(*f);
	if (!f)
		return NULL;

	dma_fence_init(&f->base, &i810_fence_ops, &idev->fence_lock,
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

/* Progress means a retired submission or a moving ring head */
static bool i810_lockup(struct i810_device *idev)
{
	u32 head = i810_ring_head(idev);

	if (head != idev->last_head) {
		idev->last_head = head;
		idev->last_progress = jiffies;
	}
	return time_after(jiffies, idev->last_progress + I810_LOCKUP_TIMEOUT);
}

static void i810_engine_reset(struct i810_device *idev)
{
	drm_err(&idev->drm,
		"engine lockup: head 0x%08x tail 0x%08x ipeir 0x%08x ipehr 0x%08x instdone 0x%08x esr 0x%04x\n",
		I810_READ(LP_RING + RING_HEAD), I810_READ(LP_RING + RING_TAIL),
		I810_READ(IPEIR), I810_READ(IPEHR), I810_READ(INST_DONE),
		I810_READ16(ESR));
	atomic64_inc(&idev->stats.lockups);

	/* No engine reset is known, stop the ring and start it again later */
	I810_WRITE(LP_RING + RING_LEN,
		   I810_READ(LP_RING + RING_LEN) & ~RING_VALID_MASK);
	idev->ring_active = false;
	i810_fence_fail_all(idev);
}

/*
 * Uninterruptible: emitted commands cannot be taken back.  The interrupt or
 * the poll timer retire submissions, the slices keep waiters going without.
 */
static int i810_seq_wait(struct i810_device *idev, u64 seqno)
{
	idev->last_progress = jiffies;
	idev->last_head = i810_ring_head(idev);

	for (;;) {
		i810_fence_process(idev);
		if (i810_seq_retired(idev, seqno))
			return 0;
		if (i810_lockup(idev))
			return -ETIMEDOUT;
		wait_event_timeout(idev->fence_queue,
				   i810_seq_retired(idev, seqno),
				   msecs_to_jiffies(10));
	}
}

/* Polls for a lost interrupt and detects lockups */
static void i810_fence_timer(struct timer_list *t)
{
	struct i810_device *idev = timer_container_of(idev, t, fence_timer);

	i810_fence_process(idev);

	if (READ_ONCE(idev->seq_retired) == READ_ONCE(idev->seq_emitted))
		return;

	if (i810_lockup(idev))
		schedule_work(&idev->reset_work);
	else
		mod_timer(&idev->fence_timer, jiffies + msecs_to_jiffies(10));
}

static void i810_reset_work(struct work_struct *work)
{
	struct i810_device *idev = container_of(work, struct i810_device,
						reset_work);

	mutex_lock(&idev->submit_lock);
	i810_fence_process(idev);
	if (idev->seq_retired != idev->seq_emitted && i810_lockup(idev))
		i810_engine_reset(idev);
	mutex_unlock(&idev->submit_lock);
}

/* ================================================================
 * Ring buffer
 *
 * All instructions are written by the kernel into its own low priority
 * ring, the client data is limited to validated state and the vertices of
 * primitives whose length the kernel sets.  Each submission ends with a
 * flush and the store of its sequence number into the status page.
 */

static int i810_ring_wait(struct i810_device *idev, u32 bytes)
{
	ktime_t t0 = ktime_get();
	int space;

	atomic64_inc(&idev->stats.ring_waits);
	idev->last_progress = jiffies;
	idev->last_head = i810_ring_head(idev);

	for (;;) {
		space = i810_ring_head(idev) - (idev->tail + 8);
		if (space < 0)
			space += I810_RING_SIZE;
		if (space >= bytes)
			break;
		if (i810_lockup(idev)) {
			i810_engine_reset(idev);
			return -EIO;
		}
		usleep_range(10, 50);
	}

	idev->space = space;
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)),
		     &idev->stats.ring_wait_ns);
	return 0;
}

/* Room for ndw dwords plus a padding dword for the next advance */
int i810_ring_begin(struct i810_device *idev, unsigned int ndw)
{
	u32 bytes = ndw * 4 + 8;
	int ret;

	if (WARN_ON(bytes > I810_RING_SIZE / 2))
		return -EINVAL;

	if (idev->space < bytes) {
		/* What was written so far has to run before space frees up */
		i810_ring_advance(idev);
		ret = i810_ring_wait(idev, bytes);
		if (ret)
			return ret;
	}
	idev->space -= ndw * 4;
	atomic64_add(ndw * 4, &idev->stats.ring_bytes);
	return 0;
}

void i810_ring_advance(struct i810_device *idev)
{
	/* The tail has to be quadword aligned */
	if (idev->tail & 7) {
		i810_out_ring(idev, MI_NOOP);
		idev->space -= 4;
	}

	/* The ring is written through the write-combined aperture */
	wmb();
	I810_WRITE(LP_RING + RING_TAIL, idev->tail);
}

void i810_out_ring_data(struct i810_device *idev, const u32 *data,
			unsigned int ndw)
{
	while (ndw) {
		unsigned int n = min(ndw, (I810_RING_SIZE - idev->tail) / 4);
#ifdef __BIG_ENDIAN
		unsigned int i;

		for (i = 0; i < n; i++)
			writel_relaxed(data[i], idev->ring + idev->tail + i * 4);
#else
		memcpy_toio(idev->ring + idev->tail, data, n * 4);
#endif
		idev->tail = (idev->tail + n * 4) & (I810_RING_SIZE - 1);
		data += n;
		ndw -= n;
	}
}

/* Take the ring over from the display driver, which drained its own ring */
int i810_ring_start(struct i810_device *idev)
{
	unsigned long end = jiffies + I810_LOCKUP_TIMEOUT;
	u32 len, start;
	u8 bltcntl;

	len = I810_READ(LP_RING + RING_LEN);
	while ((len & RING_VALID) &&
	       (I810_READ(LP_RING + RING_TAIL) & TAIL_ADDR) != i810_ring_head(idev)) {
		if (time_after(jiffies, end)) {
			drm_warn(&idev->drm, "previous ring did not drain: head 0x%08x tail 0x%08x\n",
				 I810_READ(LP_RING + RING_HEAD),
				 I810_READ(LP_RING + RING_TAIL));
			break;
		}
		usleep_range(10, 50);
	}

	/* Fills are done in 16 bpp, the display driver gets its depth back */
	bltcntl = I810_READ8(BITBLT_CNTL);
	idev->ddx_colexp = bltcntl & COLEXP_MODE;
	I810_WRITE8(BITBLT_CNTL, (bltcntl & ~COLEXP_MODE) | COLEXP_16BPP);

	I810_WRITE(HWS_PGA, lower_32_bits(idev->hws_bus));

	/* Same sequence as the X driver: disable, reset head/tail, start */
	I810_WRITE(LP_RING + RING_LEN, len & ~RING_VALID_MASK);
	I810_WRITE(LP_RING + RING_TAIL, 0);
	I810_WRITE(LP_RING + RING_HEAD, 0);

	start = I810_READ(LP_RING + RING_START) & ~START_ADDR;
	I810_WRITE(LP_RING + RING_START, start | idev->ring_gtt);

	len &= ~(RING_NR_PAGES | RING_REPORT_MASK | RING_VALID_MASK);
	I810_WRITE(LP_RING + RING_LEN, len | (I810_RING_SIZE - I810_GTT_PAGE) |
		   RING_NO_REPORT | RING_VALID);

	idev->tail = 0;
	idev->space = I810_RING_SIZE - 8;
	idev->ring_active = true;
	return 0;
}

/* Ends a submission: flush, store the sequence number, optionally interrupt */
int i810_ring_emit_seq(struct i810_device *idev, u64 *pseq)
{
	unsigned long flags;
	u64 seq;
	int ret;

	ret = i810_ring_begin(idev, 6);
	if (ret)
		return ret;

	seq = idev->seq_emitted + 1;
	i810_out_ring(idev, MI_FLUSH);
	i810_out_ring(idev, CMD_STORE_DWORD_IDX);
	i810_out_ring(idev, I810_HWS_SEQ * 4);
	i810_out_ring(idev, lower_32_bits(seq));
	i810_out_ring(idev, idev->irq_requested ? GFX_OP_USER_INTERRUPT : MI_NOOP);
	i810_out_ring(idev, MI_NOOP);

	spin_lock_irqsave(&idev->fence_lock, flags);
	idev->seq_emitted = seq;
	spin_unlock_irqrestore(&idev->fence_lock, flags);

	i810_ring_advance(idev);

	idev->last_progress = jiffies;
	i810_poll_arm(idev);
	mod_timer(&idev->fence_timer, jiffies + msecs_to_jiffies(10));

	*pseq = seq;
	return 0;
}

int i810_wait_idle_locked(struct i810_device *idev)
{
	unsigned long end = jiffies + I810_LOCKUP_TIMEOUT;

	if (!idev->ring_active)
		return 0;

	if (i810_seq_wait(idev, idev->seq_emitted))
		goto lockup;

	while ((I810_READ(LP_RING + RING_TAIL) & TAIL_ADDR) != i810_ring_head(idev)) {
		if (time_after(jiffies, end))
			goto lockup;
		usleep_range(10, 50);
	}
	return 0;

lockup:
	i810_engine_reset(idev);
	return -EIO;
}

/* The display driver programs its own ring next, called idle */
void i810_engine_handover(struct i810_device *idev)
{
	u8 bltcntl;

	if (!idev->ring_active)
		return;

	bltcntl = I810_READ8(BITBLT_CNTL) & ~COLEXP_MODE;
	I810_WRITE8(BITBLT_CNTL, bltcntl | idev->ddx_colexp);
	idev->ring_active = false;
}

/* ================================================================
 * Initialization
 */

int i810_dma_init(struct i810_device *idev)
{
	struct device *dev = idev->drm.dev;

	idev->hws = dmam_alloc_coherent(dev, PAGE_SIZE, &idev->hws_bus,
					GFP_KERNEL);
	if (!idev->hws)
		return -ENOMEM;
	memset(idev->hws, 0, PAGE_SIZE);

	/* The scratch page backs texture maps no submission set up */
	idev->scratch_gtt = idev->karea_gtt;
	memset_io(idev->karea_cpu, 0, I810_SCRATCH_SIZE);
	idev->ring_gtt = idev->karea_gtt + I810_SCRATCH_SIZE;
	idev->ring = idev->karea_cpu + I810_SCRATCH_SIZE;
	idev->ring_active = false;

	spin_lock_init(&idev->fence_lock);
	INIT_LIST_HEAD(&idev->fence_list);
	init_waitqueue_head(&idev->fence_queue);
	timer_setup(&idev->fence_timer, i810_fence_timer, 0);
	hrtimer_setup(&idev->poll_timer, i810_poll_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_HARD);
	INIT_WORK(&idev->reset_work, i810_reset_work);
	idev->fence_context = dma_fence_context_alloc(1);
	idev->seq_emitted = 0;
	idev->seq_retired = 0;
	return 0;
}

void i810_dma_fini(struct i810_device *idev)
{
	mutex_lock(&idev->submit_lock);
	if (idev->ring_active && !i810_wait_idle_locked(idev)) {
		I810_WRITE(LP_RING + RING_LEN,
			   I810_READ(LP_RING + RING_LEN) & ~RING_VALID_MASK);
		i810_engine_handover(idev);
	}
	idev->ring_active = false;
	mutex_unlock(&idev->submit_lock);

	timer_delete_sync(&idev->fence_timer);
	hrtimer_cancel(&idev->poll_timer);
	cancel_work_sync(&idev->reset_work);
}

/* ================================================================
 * Interrupts, optional: polling the status page is the default
 */

static irqreturn_t i810_irq_handler(int irq, void *arg)
{
	struct i810_device *idev = arg;
	u16 iir = I810_READ16(IIR);

	if (!(iir & USER_INTERRUPT))
		return IRQ_NONE;

	I810_WRITE16(IIR, USER_INTERRUPT);
	i810_fence_process(idev);
	return IRQ_HANDLED;
}

int i810_irq_init(struct i810_device *idev)
{
	struct pci_dev *pdev = to_pci_dev(idev->drm.dev);
	int ret;

	if (!i810_irq)
		return 0;

	I810_WRITE16(IER, 0);
	I810_WRITE16(IMR, 0xffff);
	I810_WRITE16(IIR, I810_READ16(IIR));

	ret = request_irq(pdev->irq, i810_irq_handler, IRQF_SHARED,
			  DRIVER_NAME, idev);
	if (ret) {
		drm_warn(&idev->drm, "no interrupt (%d), polling for fences\n",
			 ret);
		return 0;
	}

	idev->irq_requested = true;
	I810_WRITE16(IMR, (u16)~USER_INTERRUPT);
	I810_WRITE16(IER, USER_INTERRUPT);
	return 0;
}

void i810_irq_fini(struct i810_device *idev)
{
	struct pci_dev *pdev = to_pci_dev(idev->drm.dev);

	if (!idev->irq_requested)
		return;

	I810_WRITE16(IER, 0);
	I810_WRITE16(IMR, 0xffff);
	free_irq(pdev->irq, idev);
	idev->irq_requested = false;
}

/* ================================================================
 * Statistics and hardware state, debugfs i810_stats
 */

static int i810_stats_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct i810_device *idev = to_i810_device(entry->dev);
	struct i810_stats *st = &idev->stats;

	seq_printf(m, "seq_emitted %llu\nseq_retired %llu\nhws_seq %u\nring_active %d\n",
		   idev->seq_emitted, idev->seq_retired,
		   le32_to_cpu(READ_ONCE(idev->hws[I810_HWS_SEQ])),
		   idev->ring_active);
	seq_printf(m, "ring_head 0x%08x\nring_tail 0x%08x\nring_start 0x%08x\nring_len 0x%08x\n",
		   I810_READ(LP_RING + RING_HEAD), I810_READ(LP_RING + RING_TAIL),
		   I810_READ(LP_RING + RING_START), I810_READ(LP_RING + RING_LEN));
	seq_printf(m, "ipeir 0x%08x\nipehr 0x%08x\ninstdone 0x%08x\ninstpm 0x%02x\n",
		   I810_READ(IPEIR), I810_READ(IPEHR), I810_READ(INST_DONE),
		   I810_READ8(INST_PM));
	seq_printf(m, "eir 0x%04x\nesr 0x%04x\nemr 0x%04x\nbitblt_cntl 0x%02x\nhws_pga 0x%08x\n",
		   I810_READ16(EIR), I810_READ16(ESR), I810_READ16(EMR),
		   I810_READ8(BITBLT_CNTL), I810_READ(HWS_PGA));
	seq_printf(m, "submits %lld\ncmd_bytes %lld\nring_bytes %lld\nring_waits %lld\nring_wait_ns %lld\n",
		   atomic64_read(&st->submits), atomic64_read(&st->cmd_bytes),
		   atomic64_read(&st->ring_bytes), atomic64_read(&st->ring_waits),
		   atomic64_read(&st->ring_wait_ns));
	seq_printf(m, "engine_acquires %lld\nlockups %lld\n",
		   atomic64_read(&st->engine_acquires),
		   atomic64_read(&st->lockups));
	return 0;
}

void i810_stats_init(struct i810_device *idev)
{
	drm_debugfs_add_file(&idev->drm, "i810_stats", i810_stats_show, NULL);
}
