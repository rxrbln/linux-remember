/* savage_bci.c -- BCI support for Savage
 *
 * Copyright 2004  Felix Kuehling
 * Copyright 2026 René Rebe <rene@exactco.de>
 * All Rights Reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sub license,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the
 * next paragraph) shall be included in all copies or substantial portions
 * of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 * NON-INFRINGEMENT. IN NO EVENT SHALL FELIX KUEHLING BE LIABLE FOR
 * ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF
 * CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION
 * WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

#include <drm/drm_debugfs.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_resource.h>

#include "savage_drv.h"

static bool savage_use_dma = true;
module_param_named(dma, savage_use_dma, bool, 0444);
MODULE_PARM_DESC(dma, "Use command DMA on the Savage4 family, otherwise BCI writes by CPU (default: true)");

static bool savage_use_vtx_dma = true;
module_param_named(vtxdma, savage_use_vtx_dma, bool, 0444);
MODULE_PARM_DESC(vtxdma, "Fetch indexed vertices from bus master vertex buffers (default: true)");

/* Experiment: the DRI1 driver never issued vertex DMA from command DMA */
static bool savage_vtx_dma_in_batch;
module_param_named(vtxdma_in_batch, savage_vtx_dma_in_batch, bool, 0644);
MODULE_PARM_DESC(vtxdma_in_batch, "Issue vertex buffer draws inside command DMA batches instead of the BCI (experimental, default: false)");

/* Waiting for FIFO space when the queue is full can take a while */
#define SAVAGE_DEFAULT_USEC_TIMEOUT	1000000	/* 1s */
#define SAVAGE_POLL_NS			(50 * NSEC_PER_USEC)
#define SAVAGE_POLL_MAX_NS		(500 * NSEC_PER_USEC)

/* ================================================================
 * Engine access
 */

static void savage_crtc_unlock(struct savage_device *sdev, u8 *cr38, u8 *cr39)
{
	SAVAGE_WRITE8(SAVAGE_VGA_CRTC_INDEX, 0x38);
	*cr38 = SAVAGE_READ8(SAVAGE_VGA_CRTC_DATA);
	SAVAGE_WRITE8(SAVAGE_VGA_CRTC_DATA, 0x48);
	SAVAGE_WRITE8(SAVAGE_VGA_CRTC_INDEX, 0x39);
	*cr39 = SAVAGE_READ8(SAVAGE_VGA_CRTC_DATA);
	SAVAGE_WRITE8(SAVAGE_VGA_CRTC_DATA, 0xa5);
}

static void savage_crtc_lock(struct savage_device *sdev, u8 cr38, u8 cr39)
{
	SAVAGE_WRITE8(SAVAGE_VGA_CRTC_INDEX, 0x39);
	SAVAGE_WRITE8(SAVAGE_VGA_CRTC_DATA, cr39);
	SAVAGE_WRITE8(SAVAGE_VGA_CRTC_INDEX, 0x38);
	SAVAGE_WRITE8(SAVAGE_VGA_CRTC_DATA, cr38);
}

/* Extended CRTC registers, the index of the display driver is kept */
u8 savage_crtc_read(struct savage_device *sdev, u8 reg)
{
	u8 idx = SAVAGE_READ8(SAVAGE_VGA_CRTC_INDEX);
	u8 cr38, cr39, val;

	savage_crtc_unlock(sdev, &cr38, &cr39);
	SAVAGE_WRITE8(SAVAGE_VGA_CRTC_INDEX, reg);
	val = SAVAGE_READ8(SAVAGE_VGA_CRTC_DATA);
	savage_crtc_lock(sdev, cr38, cr39);
	SAVAGE_WRITE8(SAVAGE_VGA_CRTC_INDEX, idx);
	return val;
}

void savage_crtc_write(struct savage_device *sdev, u8 reg, u8 val)
{
	u8 idx = SAVAGE_READ8(SAVAGE_VGA_CRTC_INDEX);
	u8 cr38, cr39;

	savage_crtc_unlock(sdev, &cr38, &cr39);
	SAVAGE_WRITE8(SAVAGE_VGA_CRTC_INDEX, reg);
	SAVAGE_WRITE8(SAVAGE_VGA_CRTC_DATA, val);
	savage_crtc_lock(sdev, cr38, cr39);
	SAVAGE_WRITE8(SAVAGE_VGA_CRTC_INDEX, idx);
}

static u32 savage_fifo_used(struct savage_device *sdev)
{
	if (savage_is_s3d(sdev))
		return SAVAGE_READ(SAVAGE_STATUS_WORD0) & SAVAGE_FIFO_USED_MASK_S3D;
	return SAVAGE_READ(SAVAGE_ALT_STATUS_WORD0) & SAVAGE_FIFO_USED_MASK_S4;
}

/* Idle engine with an empty BCI FIFO, as the X driver's WaitIdleEmpty */
static bool savage_idle_empty(struct savage_device *sdev)
{
	if (savage_is_s3d(sdev))
		return (SAVAGE_READ(SAVAGE_STATUS_WORD0) & SAVAGE_IDLE_MASK_S3D) ==
		       SAVAGE_IDLE_S3D;
	return (SAVAGE_READ(SAVAGE_ALT_STATUS_WORD0) & SAVAGE_IDLE_MASK_S4) ==
	       SAVAGE_IDLE_S4;
}

static u16 savage_hw_tag(struct savage_device *sdev)
{
	return SAVAGE_READ(SAVAGE_STATUS_WORD1) & SAVAGE_EVENT_TAG_MASK;
}

static int savage_wait_fifo(struct savage_device *sdev, u32 n)
{
	u32 max_used = sdev->bci_limit - n;
	int i;

	for (i = 0; i < SAVAGE_DEFAULT_USEC_TIMEOUT; i++) {
		if (savage_fifo_used(sdev) <= max_used)
			return 0;
		udelay(1);
	}
	return -EBUSY;
}

static int savage_wait_idle_empty(struct savage_device *sdev)
{
	int i;

	for (i = 0; i < SAVAGE_DEFAULT_USEC_TIMEOUT; i++) {
		if (savage_idle_empty(sdev))
			return 0;
		udelay(1);
	}
	return -EBUSY;
}

/* BCI writes start at the window base, consecutive dwords follow */
static int savage_bci_write(struct savage_device *sdev, const __le32 *val,
			    u32 n)
{
	u32 chunk_max = max_t(u32, sdev->bci_limit / 2, 1);
	u32 i;
	int ret;

	while (n) {
		u32 chunk = min_t(u32, n, min_t(u32, chunk_max,
					      SAVAGE_BCI_WINDOW / 4));

		ret = savage_wait_fifo(sdev, chunk);
		if (ret)
			return ret;
		for (i = 0; i < chunk; i++)
			writel(le32_to_cpu(val[i]), sdev->bci + i * 4);
		val += chunk;
		n -= chunk;
	}
	return 0;
}

/*
 * 2D engine, enhanced mode and linear window setup of the X driver
 * (SavageInitialize2DEngine, CR58, CR66), undone when it restores text mode
 */
static void savage_2d_setup(struct savage_device *sdev)
{
	u8 cr58 = savage_crtc_read(sdev, 0x58);
	u8 cr66 = savage_crtc_read(sdev, 0x66);

	if ((cr58 & 0x13) != 0x13)
		savage_crtc_write(sdev, 0x58, (cr58 & 0x80) | 0x13);

	/* Enhanced mode functions: the drawing engine runs only with it */
	if (!(cr66 & 0x01))
		savage_crtc_write(sdev, 0x66, cr66 | 0x01);

	if (savage_crtc_read(sdev, 0x31) & 0x08)
		return;
	savage_crtc_write(sdev, 0x31, 0x0c);
	SAVAGE_WRITE(SAVAGE_PLANE_WRITE_MASK, ~0);
	SAVAGE_WRITE(SAVAGE_PLANE_READ_MASK, ~0);
	writew(0x27, sdev->mmio + SAVAGE_MM8134);
	writew(0x07, sdev->mmio + SAVAGE_MM8136);
	drm_dbg_driver(&sdev->drm, "initialized the 2D engine\n");
}

/*
 * The BCI and its overflow buffer are set up by the X driver; without it
 * the BCI is enabled without overflow buffer.  The overflow buffer is only
 * used when it has the size the X driver configures.
 */
void savage_bci_setup(struct savage_device *sdev)
{
	u32 ctl = SAVAGE_READ(SAVAGE_BCI_CONTROL);
	u32 index = SAVAGE_READ(SAVAGE_COB_CONFIG) >> 29;

	savage_2d_setup(sdev);

	if (!(ctl & SAVAGE_BCI_CTL_ENABLE)) {
		SAVAGE_WRITE(SAVAGE_BCI_CONTROL, (ctl & 0x3ff0) |
			     SAVAGE_BCI_CTL_ENABLE);
		ctl = SAVAGE_READ(SAVAGE_BCI_CONTROL);
		if (sdev->family <= S3_SAVAGE4)
			SAVAGE_WRITE(SAVAGE_BCI_GLB_BD_HIGH,
				     SAVAGE_READ(SAVAGE_BCI_GLB_BD_HIGH) |
				     SAVAGE_GBD_BCI_ENABLE);
		drm_info(&sdev->drm, "enabled the BCI without overflow buffer\n");
	}

	sdev->bci_limit = SAVAGE_BCI_FIFO_SIZE;
	if ((ctl & SAVAGE_BCI_CTL_COB) &&
	    index == (savage_is_s3d(sdev) ? SAVAGE_COB_INDEX_S3D :
					    SAVAGE_COB_INDEX_S4))
		sdev->bci_limit += SAVAGE_COB_ENTRIES;
}

/* Event tags of other engine users are replaced by the current one */
static int savage_tag_resync(struct savage_device *sdev)
{
	__le32 cmd[2];
	int ret;

	ktime_t t0 = ktime_get();

	cmd[0] = cpu_to_le32(BCI_CMD_WAIT | BCI_CMD_WAIT_2D | BCI_CMD_WAIT_3D);
	cmd[1] = cpu_to_le32(BCI_CMD_UPDATE_EVENT_TAG |
			     SAVAGE_TAG(sdev->seq_emitted));
	ret = savage_bci_write(sdev, cmd, 2);
	if (!ret)
		ret = savage_wait_idle_empty(sdev);
	if (!ret)
		sdev->tag_resync = false;
	atomic64_inc(&sdev->stats.resyncs);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)), &sdev->stats.resync_ns);
	return ret;
}

/*
 * CR66 resets only the 2D engine.  The Savage4 resets the 3D engine, the
 * master engine (command DMA, vertex fetch) and the bus masters through
 * CR3F, writable while CR6F bit 0 is set, which is cleared right after.
 */
static void savage_crtc_reset_units(struct savage_device *sdev, u8 units)
{
	u8 cr6f = savage_crtc_read(sdev, 0x6f);

	savage_crtc_write(sdev, 0x6f, cr6f | 0x01);
	savage_crtc_write(sdev, 0x3f, units);
	savage_crtc_write(sdev, 0x6f, cr6f & ~0x01);
}

void savage_engine_reset(struct savage_device *sdev)
{
	u32 fifo = 0, miu = 0, streams = 0, misc = 0;
	u32 bci_ctl, cob, thresh, shadow, gbd_lo, gbd_hi;
	bool save = !S3_SAVAGE_MOBILE_SERIES(sdev->family);
	unsigned long flags;
	int r;
	u8 cr66;

	drm_err(&sdev->drm, "engine lockup, resetting (status 0x%08x 0x%08x)\n",
		SAVAGE_READ(savage_is_s3d(sdev) ? SAVAGE_STATUS_WORD0 :
						  SAVAGE_ALT_STATUS_WORD0),
		SAVAGE_READ(SAVAGE_STATUS_WORD1));

	hrtimer_cancel(&sdev->poll_timer);

	/* The reset clears the memory port setup of the desktop chips */
	if (save) {
		fifo = SAVAGE_READ(SAVAGE_FIFO_CONTROL);
		miu = SAVAGE_READ(SAVAGE_MIU_CONTROL);
		streams = SAVAGE_READ(SAVAGE_STREAMS_TIMEOUT);
		misc = SAVAGE_READ(SAVAGE_MISC_TIMEOUT);
	}
	bci_ctl = SAVAGE_READ(SAVAGE_BCI_CONTROL);
	cob = SAVAGE_READ(SAVAGE_COB_CONFIG);
	thresh = SAVAGE_READ(SAVAGE_BCI_THRESHOLDS);
	shadow = SAVAGE_READ(SAVAGE_SHADOW_STATUS_ADDR);
	gbd_lo = SAVAGE_READ(SAVAGE_BCI_GLB_BD_LOW);
	gbd_hi = SAVAGE_READ(SAVAGE_BCI_GLB_BD_HIGH);

	if (sdev->family == S3_SAVAGE4) {
		/* ME, 3D and PCI master, AGP master when used */
		savage_crtc_reset_units(sdev, sdev->agp_ready ? 0x1e : 0x1a);
		usleep_range(10000, 11000);
		savage_crtc_reset_units(sdev, 0);
	}

	cr66 = savage_crtc_read(sdev, 0x66);
	usleep_range(10000, 11000);
	for (r = 1; r < 10; r++) {
		savage_crtc_write(sdev, 0x66, cr66 | 0x02);
		usleep_range(10000, 11000);
		savage_crtc_write(sdev, 0x66, cr66 & ~0x02);
		usleep_range(10000, 11000);
		if (savage_idle_empty(sdev))
			break;
	}

	if (save) {
		SAVAGE_WRITE(SAVAGE_FIFO_CONTROL, fifo);
		SAVAGE_WRITE(SAVAGE_MIU_CONTROL, miu);
		SAVAGE_WRITE(SAVAGE_STREAMS_TIMEOUT, streams);
		SAVAGE_WRITE(SAVAGE_MISC_TIMEOUT, misc);
	}
	SAVAGE_WRITE(SAVAGE_BCI_CONTROL, bci_ctl & 0x3ff0);
	SAVAGE_WRITE(SAVAGE_BCI_THRESHOLDS, thresh);
	SAVAGE_WRITE(SAVAGE_COB_CONFIG, cob);
	SAVAGE_WRITE(SAVAGE_SHADOW_STATUS_ADDR, shadow);
	SAVAGE_WRITE(SAVAGE_BCI_CONTROL, bci_ctl);
	SAVAGE_WRITE(SAVAGE_BCI_GLB_BD_LOW, gbd_lo);
	SAVAGE_WRITE(SAVAGE_BCI_GLB_BD_HIGH, gbd_hi);

	sdev->tail = 0;

	/* Queued batches are dropped and fail with the started ones */
	spin_lock_irqsave(&sdev->fence_lock, flags);
	sdev->seq_emitted = sdev->seq_queued;
	spin_unlock_irqrestore(&sdev->fence_lock, flags);

	savage_fence_fail_all(sdev);
	sdev->tag_resync = true;
	bitmap_zero(sdev->hw_regs_valid, SAVAGE_REG_LAST - SAVAGE_REG_FIRST + 1);
}

/* ================================================================
 * Fences
 */

static const char *savage_fence_get_driver_name(struct dma_fence *fence)
{
	return DRIVER_NAME;
}

static const char *savage_fence_get_timeline_name(struct dma_fence *fence)
{
	return "savage-bci";
}

static const struct dma_fence_ops savage_fence_ops = {
	.get_driver_name = savage_fence_get_driver_name,
	.get_timeline_name = savage_fence_get_timeline_name,
};

static bool savage_seq_retired(struct savage_device *sdev, u64 seqno)
{
	return seqno <= READ_ONCE(sdev->seq_retired);
}

/* Batches retired according to the event tag, fence_lock held */
static u64 savage_tag_retired(struct savage_device *sdev)
{
	u64 pending = sdev->seq_emitted - sdev->seq_retired;
	u16 tag = savage_hw_tag(sdev);
	u32 behind;

	if (!pending || sdev->tag_resync)
		return sdev->seq_retired;
	if (savage_idle_empty(sdev))
		return sdev->seq_emitted;
	/* 0 is set by the BIOS, other stale values are ignored as well */
	if (!tag)
		return sdev->seq_retired;

	behind = (SAVAGE_TAG(sdev->seq_emitted) + 0xffff - tag) % 0xffff;
	if (behind >= pending)
		return sdev->seq_retired;
	return sdev->seq_emitted - behind;
}

/* Retire finished batches, true while one is still running */
static bool savage_fence_process(struct savage_device *sdev)
{
	struct savage_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done);
	u64 retired;
	bool busy;

	spin_lock_irqsave(&sdev->fence_lock, flags);

	retired = savage_tag_retired(sdev);
	if (retired != sdev->seq_retired) {
		WRITE_ONCE(sdev->seq_retired, retired);
		sdev->last_progress = jiffies;
	}
	busy = sdev->seq_retired != sdev->seq_emitted;
	if (!busy && !sdev->idle_since)
		sdev->idle_since = ktime_get();

	list_for_each_entry_safe(f, tmp, &sdev->fence_list, node) {
		if (f->base.seqno > sdev->seq_retired)
			break;
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}

	spin_unlock_irqrestore(&sdev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&sdev->fence_queue);
	return busy;
}

static void savage_poll_start(struct savage_device *sdev)
{
	if (!hrtimer_is_queued(&sdev->poll_timer)) {
		sdev->poll_ns = SAVAGE_POLL_NS;
		hrtimer_start(&sdev->poll_timer, ns_to_ktime(SAVAGE_POLL_NS),
			      HRTIMER_MODE_REL_SOFT);
	}
}

/*
 * No completion interrupt is used, batches are polled for.  The interval
 * doubles while a batch runs for long, later batches keep the engine busy
 * meanwhile, and drops back after each retirement.
 */
static enum hrtimer_restart savage_poll_timer(struct hrtimer *t)
{
	struct savage_device *sdev = container_of(t, struct savage_device,
						  poll_timer);
	u64 retired = READ_ONCE(sdev->seq_retired);

	if (!savage_fence_process(sdev))
		return HRTIMER_NORESTART;
	if (READ_ONCE(sdev->seq_retired) != retired)
		sdev->poll_ns = SAVAGE_POLL_NS;
	else
		sdev->poll_ns = min(sdev->poll_ns * 2, SAVAGE_POLL_MAX_NS);
	hrtimer_start(t, ns_to_ktime(sdev->poll_ns), HRTIMER_MODE_REL_SOFT);
	return HRTIMER_NORESTART;
}

void savage_fence_fail_all(struct savage_device *sdev)
{
	struct savage_fence *f, *tmp;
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

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&sdev->fence_queue);
}

struct dma_fence *savage_fence_create(struct savage_device *sdev, u64 seqno)
{
	struct savage_fence *f;
	unsigned long flags;

	f = kzalloc_obj(*f);
	if (!f)
		return NULL;

	dma_fence_init(&f->base, &savage_fence_ops, &sdev->fence_lock,
		       sdev->fence_context, seqno);

	spin_lock_irqsave(&sdev->fence_lock, flags);
	if (seqno <= sdev->seq_retired) {
		dma_fence_signal_locked(&f->base);
	} else {
		/* The pending list holds its own reference */
		dma_fence_get(&f->base);
		list_add_tail(&f->node, &sdev->fence_list);
	}
	spin_unlock_irqrestore(&sdev->fence_lock, flags);

	return &f->base;
}

/* Uninterruptible: a submission is not restartable once batches are queued */
static int savage_seq_wait(struct savage_device *sdev, u64 seqno)
{
	long ret;

	if (savage_fence_process(sdev))
		savage_poll_start(sdev);
	if (savage_seq_retired(sdev, seqno))
		return 0;

	ret = wait_event_timeout(sdev->fence_queue,
				 savage_seq_retired(sdev, seqno),
				 SAVAGE_LOCKUP_TIMEOUT);
	return ret ? 0 : -ETIMEDOUT;
}

/* Detects lockups, the poll timer does the regular work */
static void savage_fence_timer(struct timer_list *t)
{
	struct savage_device *sdev = timer_container_of(sdev, t, fence_timer);

	if (savage_fence_process(sdev))
		savage_poll_start(sdev);

	if (READ_ONCE(sdev->seq_retired) == READ_ONCE(sdev->seq_emitted))
		return;

	if (time_after(jiffies, sdev->last_progress + SAVAGE_LOCKUP_TIMEOUT))
		schedule_work(&sdev->reset_work);
	else
		mod_timer(&sdev->fence_timer, jiffies + msecs_to_jiffies(10));
}

static void savage_reset_work(struct work_struct *work)
{
	struct savage_device *sdev = container_of(work, struct savage_device,
						  reset_work);

	mutex_lock(&sdev->submit_lock);
	savage_fence_process(sdev);
	if (sdev->seq_retired != sdev->seq_emitted &&
	    time_after(jiffies, sdev->last_progress + SAVAGE_LOCKUP_TIMEOUT))
		savage_engine_reset(sdev);
	mutex_unlock(&sdev->submit_lock);
}

void savage_fence_init(struct savage_device *sdev)
{
	spin_lock_init(&sdev->fence_lock);
	INIT_LIST_HEAD(&sdev->fence_list);
	init_waitqueue_head(&sdev->fence_queue);
	timer_setup(&sdev->fence_timer, savage_fence_timer, 0);
	hrtimer_setup(&sdev->poll_timer, savage_poll_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_SOFT);
	INIT_WORK(&sdev->reset_work, savage_reset_work);
	sdev->fence_context = dma_fence_context_alloc(1);
	sdev->seq_queued = 0;
	sdev->seq_emitted = 0;
	sdev->seq_retired = 0;
	sdev->tag_resync = true;
}

void savage_fence_fini(struct savage_device *sdev)
{
	timer_delete_sync(&sdev->fence_timer);
	hrtimer_cancel(&sdev->poll_timer);
	cancel_work_sync(&sdev->reset_work);
}

/* ================================================================
 * Batches
 *
 * BCI commands are collected into a slot.  With command DMA (Savage4
 * family) a finished batch is started by writing its address and length
 * to the BCI followed by the event tag, the BCI queues it behind the
 * running ones; up to SAVAGE_SLOTS batches are in flight.  Without command
 * DMA the batch is written to the BCI by CPU at kick time.  Every batch
 * ends with a wait for the 2D and 3D engines and the event tag of its
 * sequence number.
 */

static int savage_wait_batch(struct savage_device *sdev, u64 seq)
{
	ktime_t t0 = ktime_get();
	int ret = savage_seq_wait(sdev, seq);

	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)), &sdev->stats.slot_wait_ns);
	if (ret) {
		savage_engine_reset(sdev);
		return -EIO;
	}
	return 0;
}

/*
 * The CRTC loads the primary stream address at the next vertical retrace
 * after a flip wrote it: shown once the batch behind the write retired and
 * the retrace counter moved on.  It stops while the display is off, the
 * wait ends after 100 ms then.
 */
void savage_flip_wait(struct savage_device *sdev)
{
	ktime_t end;
	u8 count;

	if (!sdev->flip_pending)
		return;
	sdev->flip_pending = false;
	if (savage_seq_wait(sdev, sdev->flip_seq))
		return;

	count = SAVAGE_RETRACE_COUNT(SAVAGE_READ(SAVAGE_STATUS_WORD2));
	end = ktime_add_ms(ktime_get(), 100);
	while (SAVAGE_RETRACE_COUNT(SAVAGE_READ(SAVAGE_STATUS_WORD2)) == count &&
	       ktime_before(ktime_get(), end))
		usleep_range(500, 1000);
}

static struct savage_slot *savage_cur_slot(struct savage_device *sdev)
{
	return &sdev->slot[sdev->use_dma ?
			   (sdev->seq_queued + 1) % SAVAGE_SLOTS : 0];
}

/*
 * A batch ends with its event tag.  Only the last batch of a submission
 * waits for the engine first, its fence covers the buffers; the tag of an
 * intermediate one frees the slot once the batch was fetched.  Tags pass
 * in command order, so a later tag still follows every earlier wait.
 */
int savage_kick(struct savage_device *sdev, bool drain)
{
	struct savage_slot *slot = savage_cur_slot(sdev);
	unsigned long flags;
	__le32 kick[5];
	u32 n = 0;
	int ret;
	u64 seq;

	if (!sdev->tail)
		return 0;

	if (sdev->tag_resync) {
		ret = savage_tag_resync(sdev);
		if (ret) {
			sdev->tail = 0;
			savage_engine_reset(sdev);
			return -EIO;
		}
	}

	seq = sdev->seq_queued + 1;
	slot->len = sdev->tail;
	sdev->tail = 0;

	if (sdev->use_dma) {
		/* The DMA length is counted in qwords */
		if (slot->len % 8)
			slot->cpu[slot->len / 4] = cpu_to_le32(BCI_CMD_WAIT);
		slot->len = ALIGN(slot->len, 8);

		/* Make the batch visible before the engine fetches it */
		wmb();

		kick[n++] = cpu_to_le32(BCI_SET_REGISTERS(SAVAGE_DMABUFADDR, 1));
		kick[n++] = cpu_to_le32(slot->bus | SAVAGE_DMA_PCI);
		kick[n++] = cpu_to_le32(BCI_DMA(slot->len / 4));
	} else {
		ret = savage_bci_write(sdev, slot->cpu, slot->len / 4);
		if (ret)
			goto err;
	}
	if (drain)
		kick[n++] = cpu_to_le32(BCI_CMD_WAIT | BCI_CMD_WAIT_2D |
					BCI_CMD_WAIT_3D);
	kick[n++] = cpu_to_le32(BCI_CMD_UPDATE_EVENT_TAG | SAVAGE_TAG(seq));
	ret = savage_bci_write(sdev, kick, n);
	if (ret)
		goto err;

	atomic64_inc(&sdev->stats.batches);
	atomic64_add(slot->len, &sdev->stats.batch_bytes);
	spin_lock_irqsave(&sdev->fence_lock, flags);
	if (sdev->idle_since) {
		atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), sdev->idle_since)),
			     &sdev->stats.idle_ns);
		atomic64_inc(&sdev->stats.idles);
		sdev->idle_since = 0;
	}
	sdev->seq_queued = seq;
	sdev->seq_emitted = seq;
	sdev->last_progress = jiffies;
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	mod_timer(&sdev->fence_timer, jiffies + msecs_to_jiffies(10));
	savage_poll_start(sdev);

	/* The slot filled next may still hold an older batch */
	seq++;
	if (sdev->use_dma && seq > SAVAGE_SLOTS)
		return savage_wait_batch(sdev, seq - SAVAGE_SLOTS);
	return 0;

err:
	spin_lock_irqsave(&sdev->fence_lock, flags);
	sdev->seq_queued = seq;
	sdev->seq_emitted = seq;
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	savage_engine_reset(sdev);
	return -EIO;
}

/* Room for n dwords in the current batch, kicked first if full */
__le32 *savage_emit_begin(struct savage_device *sdev, u32 n, int *ret)
{
	/* the padding dword of a DMA batch stays free */
	const u32 usable = SAVAGE_SLOT_SIZE - 8;

	*ret = 0;
	if (WARN_ON(!n || n * 4 > usable)) {
		*ret = -EINVAL;
		return NULL;
	}

	if (sdev->tail + n * 4 > usable) {
		*ret = savage_kick(sdev, false);
		if (*ret)
			return NULL;
	}
	return savage_cur_slot(sdev)->cpu + sdev->tail / 4;
}

/*
 * Commands written to the BCI directly, behind the batches kicked so far:
 * the DRI1 driver never fetched vertices by DMA from within command DMA.
 * The batch that follows carries the event tag covering them.
 */
int savage_emit_direct(struct savage_device *sdev, const __le32 *val, u32 n)
{
	__le32 *p;
	int ret;

	if (!sdev->use_dma || READ_ONCE(savage_vtx_dma_in_batch)) {
		p = savage_emit_begin(sdev, n, &ret);
		if (!p)
			return ret;
		memcpy(p, val, n * 4);
		savage_emit_end(sdev, p + n);
		return 0;
	}

	ret = savage_kick(sdev, false);
	if (!ret)
		ret = savage_bci_write(sdev, val, n);
	if (ret) {
		savage_engine_reset(sdev);
		return -EIO;
	}

	p = savage_emit_begin(sdev, 1, &ret);
	if (!p)
		return ret;
	*p++ = cpu_to_le32(BCI_CMD_WAIT);
	savage_emit_end(sdev, p);
	return 0;
}

void savage_emit_end(struct savage_device *sdev, __le32 *p)
{
	sdev->tail = (p - savage_cur_slot(sdev)->cpu) * 4;
}

/* Wait for all batches and the engine to finish, resets it on a lockup */
int savage_wait_idle_locked(struct savage_device *sdev)
{
	int ret;

	ret = savage_seq_wait(sdev, sdev->seq_queued);
	if (!ret)
		ret = savage_wait_idle_empty(sdev);
	if (ret) {
		savage_engine_reset(sdev);
		return -EIO;
	}
	return 0;
}

/* ================================================================
 * Initialization
 */

int savage_dma_init(struct savage_device *sdev)
{
	struct device *dev = sdev->drm.dev;
	int ret, i;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	sdev->use_dma = savage_use_dma && !savage_is_s3d(sdev);
	/* The DRI1 driver did not use vertex DMA on the SuperSavage */
	sdev->use_vtx_dma = savage_use_vtx_dma &&
			    sdev->family != S3_SUPERSAVAGE;

	if (sdev->use_dma) {
		for (i = 0; i < SAVAGE_SLOTS; i++) {
			dma_addr_t bus;

			sdev->slot[i].cpu = dmam_alloc_coherent(dev,
					SAVAGE_SLOT_SIZE, &bus, GFP_KERNEL);
			if (!sdev->slot[i].cpu)
				return -ENOMEM;
			sdev->slot[i].bus = bus;
		}
	} else {
		sdev->slot[0].cpu = devm_kmalloc(dev, SAVAGE_SLOT_SIZE,
						 GFP_KERNEL);
		if (!sdev->slot[0].cpu)
			return -ENOMEM;
	}

	sdev->tail = 0;
	savage_bci_setup(sdev);

	if (savage_wait_idle_empty(sdev))
		drm_warn(&sdev->drm, "engine busy at load (status 0x%08x)\n",
			 SAVAGE_READ(savage_is_s3d(sdev) ? SAVAGE_STATUS_WORD0 :
							   SAVAGE_ALT_STATUS_WORD0));
	return 0;
}

void savage_dma_fini(struct savage_device *sdev)
{
	mutex_lock(&sdev->submit_lock);
	if (savage_seq_wait(sdev, sdev->seq_queued))
		savage_engine_reset(sdev);
	mutex_unlock(&sdev->submit_lock);
}

/* ================================================================
 * Statistics
 */

static int savage_stats_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct savage_device *sdev = to_savage_device(entry->dev);
	struct savage_stats *st = &sdev->stats;
	unsigned int i;

	seq_printf(m, "seq_queued %llu\nseq_emitted %llu\nseq_retired %llu\n",
		   sdev->seq_queued, sdev->seq_emitted, sdev->seq_retired);
	if (!savage_is_s3d(sdev))
		seq_printf(m, "status 0x%08x 0x%08x 0x%08x\n",
			   SAVAGE_READ(SAVAGE_ALT_STATUS_WORD0),
			   SAVAGE_READ(SAVAGE_STATUS_WORD1),
			   SAVAGE_READ(SAVAGE_ALT_STATUS_WORD0 + 4));
	seq_printf(m, "submits %lld\nbatches %lld\ncmd_bytes %lld\nbatch_bytes %lld\n",
		   atomic64_read(&st->submits), atomic64_read(&st->batches),
		   atomic64_read(&st->cmd_bytes), atomic64_read(&st->batch_bytes));
	seq_printf(m, "idle_ns %lld\nidles %lld\n", atomic64_read(&st->idle_ns),
		   atomic64_read(&st->idles));
	seq_printf(m, "submit_ns %lld\nvalidate_ns %lld\nslot_wait_ns %lld\n",
		   atomic64_read(&st->submit_ns), atomic64_read(&st->validate_ns),
		   atomic64_read(&st->slot_wait_ns));
	seq_printf(m, "engine_acquires %lld\nacquire_wait_ns %lld\nresyncs %lld\nresync_ns %lld\n",
		   atomic64_read(&st->engine_acquires),
		   atomic64_read(&st->acquire_wait_ns),
		   atomic64_read(&st->resyncs), atomic64_read(&st->resync_ns));
	seq_printf(m, "moves %lld\nmove_bytes %lld\nmove_ns %lld\n",
		   atomic64_read(&st->moves), atomic64_read(&st->move_bytes),
		   atomic64_read(&st->move_ns));
	seq_printf(m, "global_waits %lld\n", atomic64_read(&st->global_waits));
	seq_printf(m, "flips %lld\nblits %lld\nfills %lld\nvtx_draws %lld\n",
		   atomic64_read(&st->flips), atomic64_read(&st->blits),
		   atomic64_read(&st->fills), atomic64_read(&st->vtx_draws));
	seq_printf(m, "prim_verts %lld\nprim_idx_verts %lld\n",
		   atomic64_read(&st->prim_verts),
		   atomic64_read(&st->prim_idx_verts));
	seq_printf(m, "draw_cmds %lld\ndraw_starts %lld\n",
		   atomic64_read(&st->draw_cmds), atomic64_read(&st->draw_starts));
	for (i = 0; i < ARRAY_SIZE(st->reg_emits); i++) {
		if (!atomic64_read(&st->reg_emits[i]))
			continue;
		seq_printf(m, "reg_%02x emits %lld waits %lld\n",
			   SAVAGE_REG_FIRST + i, atomic64_read(&st->reg_emits[i]),
			   atomic64_read(&st->wait_cause[i]));
	}
	return 0;
}

void savage_stats_init(struct savage_device *sdev)
{
	drm_debugfs_add_file(&sdev->drm, "savage_stats", savage_stats_show, NULL);
	ttm_resource_manager_create_debugfs(ttm_manager_type(&sdev->bdev,
							     TTM_PL_VRAM),
					    sdev->drm.debugfs_root, "vram_mm");
}
