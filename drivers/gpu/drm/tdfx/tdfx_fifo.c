// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Command FIFO, batch queue and fences of the 3dfx Voodoo2/Banshee/
 * Voodoo3/Voodoo4/5 driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The FIFO setup, manual bumping, wrap jumps and the engine reset follow
 * Glide3 (minihwc hwcInitFifo, hwcInitAGPFifo, hwcIdleHardwareWithTimeout,
 * fifo.c) and the xf86-video-tdfx X driver (tdfx_priv.c).
 */

#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

#include <linux/debugfs.h>
#include <drm/drm_debugfs.h>

#include "tdfx_drv.h"

static unsigned int tdfx_fifo_kb = 512;
module_param_named(fifo_kb, tdfx_fifo_kb, uint, 0444);
MODULE_PARM_DESC(fifo_kb, "Command FIFO size in KiB, 16 to 1024 (default 512)");

static int tdfx_agp_fifo;
module_param_named(agp_fifo, tdfx_agp_fifo, int, 0444);
MODULE_PARM_DESC(agp_fifo, "Command FIFO in AGP memory (0 = video memory (default), 1 = AGP at the highest rate, 2/4 = AGP 2x/4x)");

static bool tdfx_use_irq = true;
module_param_named(irq, tdfx_use_irq, bool, 0444);
MODULE_PARM_DESC(irq, "Batch completion by user interrupt when it works (1 = default) or polling (0)");

#define TDFX_POLL_NS		(25 * NSEC_PER_USEC)
#define TDFX_POLL_IRQ_NS	(2 * NSEC_PER_MSEC)	/* backup with interrupts */
#define TDFX_IDLE_USEC		100000
#define TDFX_MAX_BATCH_DW	(64 * 1024 / 4)

#define FIFO_REG(r)		(TDFX_CMDFIFO0 + (r))

/* ================================================================
 * Engine state
 */

u32 tdfx_aperture_swizzle(struct tdfx_device *tdev)
{
	u32 misc0;

	/* The Voodoo2 ring is written through the FIFO window, unswizzled */
	if (tdfx_is_cvg(tdev))
		return 0;
	misc0 = TDFX_READ(TDFX_MISCINIT0);

	return ((misc0 & TDFX_MISC0_LFB_BYTE_SWIZZLE) ? TDFX_SWIZZLE_BYTE : 0) |
	       ((misc0 & TDFX_MISC0_LFB_WORD_SWIZZLE) ? TDFX_SWIZZLE_WORD : 0);
}

/* A tiled region of the linear aperture garbles CPU access to buffers */
void tdfx_check_lfb_tiling(struct tdfx_device *tdev)
{
	u32 cfg;
	u64 begin;

	if (tdfx_is_cvg(tdev))
		return;
	cfg = TDFX_READ(TDFX_LFBMEMORYCONFIG);
	begin = cfg & TDFX_LFB_TILE_BEGIN_LO;

	if (tdfx_is_napalm(tdev))
		begin |= ((cfg >> TDFX_LFB_TILE_BEGIN_HI_SHIFT) & 3) << 13;
	begin <<= 12;
	if (begin < tdev->vram_size)
		drm_warn(&tdev->drm,
			 "linear aperture is tiled above 0x%llx, CPU access to buffers there is garbled\n",
			 begin);
}

/* Three idle reads in a row like Glide and the X driver */
static bool tdfx_hw_idle(struct tdfx_device *tdev)
{
	int i;

	if (tdfx_is_cvg(tdev))
		return tdfx_cvg_idle(tdev);

	if (TDFX_READ(FIFO_REG(TDFX_FIFO_DEPTH)))
		return false;
	for (i = 0; i < 3; i++)
		if (TDFX_READ(TDFX_STATUS) & TDFX_STATUS_BUSY)
			return false;
	return true;
}

static int tdfx_wait_hw_idle(struct tdfx_device *tdev)
{
	int i;

	for (i = 0; i < TDFX_IDLE_USEC; i++) {
		if (tdfx_hw_idle(tdev))
			return 0;
		udelay(1);
	}
	return -EBUSY;
}

/* Install our ring in cmdFifo0 with manual bumping, the engine is idle */
static void tdfx_fifo_install(struct tdfx_device *tdev, u32 start)
{
	u32 base = tdev->ring_gpu + start * 4;
	u32 size = ((tdev->ring_dw * 4) >> 12) - 1;

	if (tdfx_is_cvg(tdev)) {
		tdfx_cvg_fifo_install(tdev, start);
		return;
	}

	TDFX_WRITE(FIFO_REG(TDFX_FIFO_BASESIZE), 0);
	TDFX_WRITE(FIFO_REG(TDFX_FIFO_BASEADDR), tdev->ring_gpu >> 12);
	TDFX_WRITE(FIFO_REG(TDFX_FIFO_BUMP), 0);
	TDFX_WRITE(FIFO_REG(TDFX_FIFO_RDPTRL), base);
	TDFX_WRITE(FIFO_REG(TDFX_FIFO_RDPTRH), 0);
	TDFX_WRITE(FIFO_REG(TDFX_FIFO_AMIN), base - 4);
	TDFX_WRITE(FIFO_REG(TDFX_FIFO_AMAX), base - 4);
	TDFX_WRITE(FIFO_REG(TDFX_FIFO_DEPTH), 0);
	TDFX_WRITE(FIFO_REG(TDFX_FIFO_HOLECNT), 0);
	if (tdev->chip == TDFX_CHIP_BANSHEE)
		TDFX_WRITE(TDFX_CMDFIFO_THRESH, (0x9 << 5) | 0x2);
	else
		TDFX_WRITE(TDFX_CMDFIFO_THRESH, (0xf << 5) | 0x8);
	TDFX_WRITE(FIFO_REG(TDFX_FIFO_BASESIZE), size | TDFX_FIFO_ENABLE |
		   TDFX_FIFO_DISABLE_HOLES | (tdev->ring_agp ? TDFX_FIFO_AGP : 0));
	tdev->last_rdptr = base;
	tdev->fifo_installed = true;
}

/* The display driver installs its own FIFO, the queue is idle */
void tdfx_fifo_uninstall(struct tdfx_device *tdev)
{
	tdev->fifo_installed = false;
}

/* Reset FBI, 2D and the command stream as Glide does after a timeout */
void tdfx_engine_reset(struct tdfx_device *tdev)
{
	u32 misc0, misc1;
	unsigned long flags;
	int i;

	if (tdfx_is_cvg(tdev))
		drm_err(&tdev->drm, "engine lockup, resetting (status 0x%08x, rdptr 0x%08x, depth %u, holes %u, amin 0x%08x, amax 0x%08x, wptr 0x%08x)\n",
			TDFX_READ(CVG_STATUS), TDFX_READ(CVG_FIFO_RDPTR),
			TDFX_READ(CVG_FIFO_DEPTH) & 0xffff, TDFX_READ(CVG_FIFO_HOLES) & 0xffff,
			TDFX_READ(CVG_FIFO_AMIN), TDFX_READ(CVG_FIFO_AMAX),
			tdev->ring_gpu + tdev->wptr * 4);
	else
		drm_err(&tdev->drm, "engine lockup, resetting (status 0x%08x, rdptr 0x%08x, depth %u)\n",
			TDFX_READ(TDFX_STATUS), TDFX_READ(FIFO_REG(TDFX_FIFO_RDPTRL)),
			TDFX_READ(FIFO_REG(TDFX_FIFO_DEPTH)));
	atomic64_inc(&tdev->stats.resets);

	hrtimer_cancel(&tdev->poll_timer);

	if (tdfx_is_cvg(tdev)) {
		tdfx_cvg_reset(tdev);
		spin_lock_irqsave(&tdev->fence_lock, flags);
		tdev->seq_emitted = tdev->seq_queued;
		spin_unlock_irqrestore(&tdev->fence_lock, flags);
		tdev->wptr = 0;
		tdev->batch_start = 0;
		tdev->batch_ndw = 0;
		return;
	}

	spin_lock_irqsave(&tdev->fence_lock, flags);
	TDFX_WRITE(FIFO_REG(TDFX_FIFO_BASESIZE), 0);
	misc0 = TDFX_READ(TDFX_MISCINIT0);
	TDFX_WRITE(TDFX_MISCINIT0, misc0 | TDFX_MISC0_GRX_RESET |
		   TDFX_MISC0_FBI_FIFO_RESET | TDFX_MISC0_2D_RESET);
	misc1 = TDFX_READ(TDFX_MISCINIT1);
	TDFX_WRITE(TDFX_MISCINIT1, misc1 | TDFX_MISC1_CMDSTREAM_RESET);
	for (i = 0; i < 1000; i++)
		TDFX_READ(TDFX_STATUS);
	TDFX_WRITE(TDFX_MISCINIT1, misc1);
	TDFX_WRITE(TDFX_MISCINIT0, misc0);
	for (i = 0; i < 1000; i++)
		TDFX_READ(TDFX_STATUS);

	/* Queued batches are dropped and fail with the started ones */
	tdev->seq_emitted = tdev->seq_queued;
	tdev->fifo_installed = false;
	spin_unlock_irqrestore(&tdev->fence_lock, flags);

	tdev->wptr = 0;
	tdev->batch_start = 0;
	tdev->batch_ndw = 0;

	if (tdfx_wait_hw_idle(tdev))
		drm_err(&tdev->drm, "engine still busy after reset (status 0x%08x)\n",
			TDFX_READ(TDFX_STATUS));
	if (tdev->irq_fence)
		TDFX_WRITE(TDFX_INTRCTRL, TDFX_INTR_USER_EN | TDFX_INTR_PCI_CLEAR);
}

/* ================================================================
 * Fences
 */

static const char *tdfx_fence_get_driver_name(struct dma_fence *fence)
{
	return DRIVER_NAME;
}

static const char *tdfx_fence_get_timeline_name(struct dma_fence *fence)
{
	return "tdfx-cmdfifo";
}

static const struct dma_fence_ops tdfx_fence_ops = {
	.get_driver_name = tdfx_fence_get_driver_name,
	.get_timeline_name = tdfx_fence_get_timeline_name,
};

static bool tdfx_seq_retired(struct tdfx_device *tdev, u64 seqno)
{
	return seqno <= READ_ONCE(tdev->seq_retired);
}

static void tdfx_bump(struct tdfx_device *tdev, u32 ndw)
{
	while (ndw) {
		u32 n = min_t(u32, ndw, TDFX_FIFO_BUMP_MAX);

		TDFX_WRITE(FIFO_REG(TDFX_FIFO_BUMP), n);
		ndw -= n;
	}
}

/* Start the oldest queued batch once the started one retired, fence_lock held */
static void tdfx_start_pending(struct tdfx_device *tdev)
{
	struct tdfx_batch *b;
	u64 seq;

	lockdep_assert_held(&tdev->fence_lock);

	/* Voodoo2 hole counting executes batches as they are written */
	if (tdfx_is_cvg(tdev)) {
		if (tdev->seq_queued == tdev->seq_emitted)
			return;
		atomic64_add(tdev->seq_queued - tdev->seq_emitted, &tdev->stats.batches);
		tdev->seq_emitted = tdev->seq_queued;
		tdev->last_progress = jiffies;
		mod_timer(&tdev->fence_timer, jiffies + msecs_to_jiffies(10));
		return;
	}

	if (tdev->seq_queued == tdev->seq_emitted ||
	    tdev->seq_retired != tdev->seq_emitted)
		return;

	seq = tdev->seq_emitted + 1;
	b = &tdev->batch[seq % tdev->nr_batches];
	if (!tdev->fifo_installed)
		tdfx_fifo_install(tdev, b->start);
	tdfx_bump(tdev, b->ndw);

	tdev->seq_emitted = seq;
	tdev->last_progress = jiffies;
	atomic64_inc(&tdev->stats.batches);
	mod_timer(&tdev->fence_timer, jiffies + msecs_to_jiffies(10));
}

/*
 * Voodoo2, fence_lock held: the engine runs all emitted batches as written
 * and touches texture memory only through the FIFO, in stream order.  A
 * batch is done for its users once the read pointer passed its end
 * (DRM_TDFX_CVG_READ and mode sets wait for the idle engine themselves),
 * so CPU and engine overlap and freed space needs no drained pipeline.
 */
static void tdfx_cvg_retire(struct tdfx_device *tdev, u32 rdptr)
{
	u64 seq = tdev->seq_retired + 1;
	u32 start, done;

	if (tdfx_hw_idle(tdev) && !(TDFX_READ(CVG_FIFO_HOLES) & 0xffff)) {
		WRITE_ONCE(tdev->seq_retired, tdev->seq_emitted);
		tdev->last_progress = jiffies;
		return;
	}

	/* Ring distances from the start of the oldest pending batch */
	start = tdev->batch[seq % tdev->nr_batches].start;
	done = ((rdptr - tdev->ring_gpu) / 4 + tdev->ring_dw - start) % tdev->ring_dw;
	for (; seq <= tdev->seq_emitted; seq++) {
		const struct tdfx_batch *b = &tdev->batch[seq % tdev->nr_batches];

		if ((b->end + tdev->ring_dw - start) % tdev->ring_dw > done)
			break;
		WRITE_ONCE(tdev->seq_retired, seq);
		tdev->last_progress = jiffies;
	}
}

/* Retire the running batch once the FIFO is drained and the engine idle */
static bool tdfx_fence_process(struct tdfx_device *tdev)
{
	struct tdfx_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done);
	bool busy;

	spin_lock_irqsave(&tdev->fence_lock, flags);

	if (tdev->seq_retired != tdev->seq_emitted && tdev->fifo_installed) {
		struct tdfx_batch *b =
			&tdev->batch[tdev->seq_emitted % tdev->nr_batches];
		u32 rdptr = TDFX_READ(tdfx_is_cvg(tdev) ? CVG_FIFO_RDPTR :
				      FIFO_REG(TDFX_FIFO_RDPTRL));

		if (rdptr != tdev->last_rdptr) {
			tdev->last_rdptr = rdptr;
			tdev->last_progress = jiffies;
		}
		if (tdfx_is_cvg(tdev))
			tdfx_cvg_retire(tdev, rdptr);
		else if (rdptr == tdev->ring_gpu + b->end * 4 && tdfx_hw_idle(tdev)) {
			WRITE_ONCE(tdev->seq_retired, tdev->seq_emitted);
			tdev->last_progress = jiffies;
		}
	}
	tdfx_start_pending(tdev);
	busy = tdev->seq_retired != tdev->seq_emitted;

	list_for_each_entry_safe(f, tmp, &tdev->fence_list, node) {
		if (f->base.seqno > tdev->seq_retired)
			break;
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}

	spin_unlock_irqrestore(&tdev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&tdev->fence_queue);
	return busy;
}

/*
 * With user interrupts the running batch reports its end, the poll is a
 * backup; it is short only while the engine finishes after the interrupt.
 */
static u64 tdfx_poll_ns(struct tdfx_device *tdev)
{
	if (!tdev->irq_fence ||
	    READ_ONCE(tdev->irq_tag) == (u8)READ_ONCE(tdev->seq_emitted))
		return TDFX_POLL_NS;
	return TDFX_POLL_IRQ_NS;
}

static void tdfx_poll_start(struct tdfx_device *tdev)
{
	if (!hrtimer_is_queued(&tdev->poll_timer))
		hrtimer_start(&tdev->poll_timer, ns_to_ktime(tdfx_poll_ns(tdev)),
			      HRTIMER_MODE_REL_SOFT);
}

static enum hrtimer_restart tdfx_poll_timer(struct hrtimer *t)
{
	struct tdfx_device *tdev = container_of(t, struct tdfx_device, poll_timer);

	if (tdfx_fence_process(tdev))
		hrtimer_start(t, ns_to_ktime(tdfx_poll_ns(tdev)),
			      HRTIMER_MODE_REL_SOFT);
	return HRTIMER_NORESTART;
}

static void tdfx_fence_fail_all(struct tdfx_device *tdev)
{
	struct tdfx_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&tdev->fence_lock, flags);
	WRITE_ONCE(tdev->seq_retired, tdev->seq_emitted);
	list_for_each_entry_safe(f, tmp, &tdev->fence_list, node) {
		dma_fence_set_error(&f->base, -EIO);
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}
	spin_unlock_irqrestore(&tdev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&tdev->fence_queue);
}

struct dma_fence *tdfx_fence_create(struct tdfx_device *tdev, u64 seqno)
{
	struct tdfx_fence *f;
	unsigned long flags;

	f = kzalloc_obj(*f);
	if (!f)
		return NULL;

	dma_fence_init(&f->base, &tdfx_fence_ops, &tdev->fence_lock,
		       tdev->fence_context, seqno);

	spin_lock_irqsave(&tdev->fence_lock, flags);
	if (seqno <= tdev->seq_retired) {
		dma_fence_signal_locked(&f->base);
	} else {
		/* The pending list holds its own reference */
		dma_fence_get(&f->base);
		list_add_tail(&f->node, &tdev->fence_list);
	}
	spin_unlock_irqrestore(&tdev->fence_lock, flags);

	return &f->base;
}

/* Uninterruptible: a submission is not restartable once batches are queued */
static int tdfx_seq_wait(struct tdfx_device *tdev, u64 seqno)
{
	long ret;

	if (tdfx_fence_process(tdev))
		tdfx_poll_start(tdev);
	if (tdfx_seq_retired(tdev, seqno))
		return 0;

	ret = wait_event_timeout(tdev->fence_queue, tdfx_seq_retired(tdev, seqno),
				 TDFX_LOCKUP_TIMEOUT);
	return ret ? 0 : -ETIMEDOUT;
}

/* Wait for a batch, resetting the engine when it locked up */
static int tdfx_ring_wait(struct tdfx_device *tdev, u64 seqno)
{
	ktime_t t0 = ktime_get();
	int ret = tdfx_seq_wait(tdev, seqno);

	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)),
		     &tdev->stats.space_wait_ns);
	if (ret) {
		tdfx_engine_reset(tdev);
		tdfx_fence_fail_all(tdev);
		return -EIO;
	}
	return 0;
}

/* Detects lockups, the poll timer does the regular work */
static void tdfx_fence_timer(struct timer_list *t)
{
	struct tdfx_device *tdev = timer_container_of(tdev, t, fence_timer);

	if (tdfx_fence_process(tdev))
		tdfx_poll_start(tdev);

	if (READ_ONCE(tdev->seq_retired) == READ_ONCE(tdev->seq_emitted))
		return;

	if (time_after(jiffies, tdev->last_progress + TDFX_LOCKUP_TIMEOUT))
		schedule_work(&tdev->reset_work);
	else
		mod_timer(&tdev->fence_timer, jiffies + msecs_to_jiffies(10));
}

static void tdfx_reset_work(struct work_struct *work)
{
	struct tdfx_device *tdev = container_of(work, struct tdfx_device,
						reset_work);

	mutex_lock(&tdev->submit_lock);
	tdfx_fence_process(tdev);
	if (tdev->seq_retired != tdev->seq_emitted &&
	    time_after(jiffies, tdev->last_progress + TDFX_LOCKUP_TIMEOUT)) {
		tdfx_engine_reset(tdev);
		tdfx_fence_fail_all(tdev);
	}
	mutex_unlock(&tdev->submit_lock);
}

void tdfx_fence_init(struct tdfx_device *tdev)
{
	spin_lock_init(&tdev->fence_lock);
	INIT_LIST_HEAD(&tdev->fence_list);
	init_waitqueue_head(&tdev->fence_queue);
	timer_setup(&tdev->fence_timer, tdfx_fence_timer, 0);
	hrtimer_setup(&tdev->poll_timer, tdfx_poll_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_SOFT);
	INIT_WORK(&tdev->reset_work, tdfx_reset_work);
	tdev->fence_context = dma_fence_context_alloc(1);
}

void tdfx_fence_fini(struct tdfx_device *tdev)
{
	timer_delete_sync(&tdev->fence_timer);
	hrtimer_cancel(&tdev->poll_timer);
	cancel_work_sync(&tdev->reset_work);
}

/* ================================================================
 * Ring
 *
 * Batches are appended to the ring and started one at a time by bumping
 * the FIFO write pointer once the previous batch retired.  A batch that
 * does not fit before the end of the ring jumps back to its start.
 */

/* First dword still needed by a queued batch, U32_MAX without */
static u32 tdfx_ring_tail(struct tdfx_device *tdev)
{
	u64 oldest = READ_ONCE(tdev->seq_retired) + 1;

	if (oldest <= tdev->seq_queued)
		return tdev->batch[oldest % tdev->nr_batches].start;
	if (tdev->batch_ndw)
		return tdev->batch_start;
	return U32_MAX;
}

static void tdfx_ring_put(struct tdfx_device *tdev, u32 pos, u32 val)
{
	if (tdev->ring_agp) {
		tdev->ring_cpu[pos] = cpu_to_le32(val);
		return;
	}

	switch (tdev->swizzle) {
	case TDFX_SWIZZLE_BYTE:
		val = swab32(val);
		break;
	case TDFX_SWIZZLE_BYTE | TDFX_SWIZZLE_WORD:
		val = ((val & 0x00ff00ff) << 8) | ((val >> 8) & 0x00ff00ff);
		break;
	case TDFX_SWIZZLE_WORD:
		val = ror32(val, 16);
		break;
	}
	iowrite32(val, tdev->ring_io + pos * 4);
}

static void tdfx_ring_jump(struct tdfx_device *tdev)
{
	u32 addr = tdev->ring_gpu;

	if (tdev->ring_agp) {
		tdfx_ring_put(tdev, tdev->wptr, TDFX_PKT0_JMP_AGP | (addr << 4));
		tdfx_ring_put(tdev, tdev->wptr + 1, addr >> 25);
		tdev->batch_ndw += 2;
	} else {
		tdfx_ring_put(tdev, tdev->wptr, TDFX_PKT0_JMP_LOCAL | (addr << 4));
		tdev->batch_ndw += 1;
	}
	/* The jump reaches the FIFO before the words at its start (Glide
	 * fences it): the Voodoo2 hole counting would miss it otherwise
	 */
	wmb();
	tdev->wptr = 0;
}

/* Make room for ndw contiguous dwords in the batch being built */
int tdfx_ring_begin(struct tdfx_device *tdev, u32 ndw)
{
	/* Glide keeps 16 bytes at the end of the Voodoo2 FIFO unused */
	const u32 jmp = tdfx_is_cvg(tdev) ? 4 : TDFX_JMP_DW;
	int ret;

	/* room for the end of batch marker stays reserved */
	ndw += TDFX_MARKER_DW;

	if (WARN_ON(ndw + jmp + 1 > tdev->ring_dw / 2))
		return -EINVAL;

	/* The Voodoo2 counts only the words written with its FIFO enabled */
	if (tdfx_is_cvg(tdev) && !tdev->fifo_installed)
		tdfx_cvg_fifo_install(tdev, tdev->wptr);

	if (tdev->batch_ndw + ndw > TDFX_MAX_BATCH_DW) {
		ret = tdfx_ring_kick(tdev);
		if (ret)
			return ret;
	}

	for (;;) {
		u32 tail = tdfx_ring_tail(tdev);
		u64 oldest;

		if (tail == U32_MAX || tail <= tdev->wptr) {
			if (tdev->wptr + ndw + jmp <= tdev->ring_dw)
				return 0;
			/* Wrap, the data at the start must have been read */
			if (ndw < (tail == U32_MAX ? tdev->wptr : tail)) {
				tdfx_ring_jump(tdev);
				return 0;
			}
		} else if (tdev->wptr + ndw < tail) {
			return 0;
		}

		/* Wait for the oldest batch, kicking the one being built; the
		 * Voodoo2 already runs it and idles only after its nopCMD
		 */
		oldest = tdev->seq_retired + 1;
		if (oldest > tdev->seq_queued || tdfx_is_cvg(tdev)) {
			ret = tdfx_ring_kick(tdev);
			if (ret)
				return ret;
		}
		ret = tdfx_ring_wait(tdev, oldest);
		if (ret)
			return ret;
	}
}

void tdfx_ring_write(struct tdfx_device *tdev, const u32 *data, u32 ndw)
{
	u32 i;

	if (!tdev->ring_agp && !tdev->swizzle &&
	    !IS_ENABLED(CONFIG_CPU_BIG_ENDIAN)) {
		memcpy_toio(tdev->ring_io + tdev->wptr * 4, data, ndw * 4);
	} else {
		for (i = 0; i < ndw; i++)
			tdfx_ring_put(tdev, tdev->wptr + i, data[i]);
	}
	tdev->wptr += ndw;
	tdev->batch_ndw += ndw;
	atomic64_add(ndw * 4, &tdev->stats.ring_bytes);
}

/* Queue the batch being built, starting it if the engine is idle */
int tdfx_ring_kick(struct tdfx_device *tdev)
{
	struct tdfx_batch *b;
	unsigned long flags;
	u64 seq;
	int ret;

	if (!tdev->batch_ndw)
		return 0;

	seq = tdev->seq_queued + 1;

	/* The Voodoo2 stays busy after triangles until the next command, the
	 * nopCMD of Glide sst1InitIdle lets it go idle; it runs the words as
	 * written, so before waiting for the descriptor below
	 */
	if (tdfx_is_cvg(tdev)) {
		const u32 nop[2] = {
			TDFX_CP_PKT1 | (1 << 16) | (TDFX_REG_NOPCMD << 3), 0,
		};

		tdfx_ring_write(tdev, nop, ARRAY_SIZE(nop));
		wmb();
	}

	/* The descriptor may still describe an older batch */
	if (seq > tdev->nr_batches && !tdfx_seq_retired(tdev, seq - tdev->nr_batches)) {
		ret = tdfx_ring_wait(tdev, seq - tdev->nr_batches);
		if (ret)
			return ret;
	}

	/* The pipeline drains (nopCMD) before the interrupt reports the end */
	if (tdev->irq_fence) {
		const u32 marker[TDFX_MARKER_DW] = {
			TDFX_CP_PKT1 | (1 << 16) | (TDFX_REG_NOPCMD << 3), 0,
			TDFX_CP_PKT1 | (1 << 16) | (TDFX_REG_USERINTRCMD << 3),
			(u32)(u8)seq << TDFX_USERINTR_TAG_SHIFT,
		};

		tdfx_ring_write(tdev, marker, TDFX_MARKER_DW);
	}

	b = &tdev->batch[seq % tdev->nr_batches];
	b->start = tdev->batch_start;
	b->end = tdev->wptr;
	b->ndw = tdev->batch_ndw;

	/* Make the batch visible before the engine fetches it; the Voodoo2
	 * FIFO window reads undefined data, its status read posts the writes
	 */
	wmb();
	if (tdfx_is_cvg(tdev))
		TDFX_READ(CVG_STATUS);
	else if (!tdev->ring_agp)
		ioread32(tdev->ring_io + b->start * 4);

	spin_lock_irqsave(&tdev->fence_lock, flags);
	tdev->seq_queued = seq;
	tdfx_start_pending(tdev);
	spin_unlock_irqrestore(&tdev->fence_lock, flags);

	tdev->batch_start = tdev->wptr;
	tdev->batch_ndw = 0;
	tdfx_poll_start(tdev);
	return 0;
}

int tdfx_wait_idle_locked(struct tdfx_device *tdev)
{
	ktime_t t0 = ktime_get();
	int ret;

	ret = tdfx_ring_kick(tdev);
	if (!ret)
		ret = tdfx_seq_wait(tdev, tdev->seq_queued);
	if (!ret)
		ret = tdfx_wait_hw_idle(tdev);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)),
		     &tdev->stats.idle_wait_ns);
	if (ret) {
		tdfx_engine_reset(tdev);
		tdfx_fence_fail_all(tdev);
		return -EIO;
	}
	return 0;
}

/* ================================================================
 * Initialization
 */

#if IS_ENABLED(CONFIG_AGP)
static int tdfx_agp_fifo_init(struct tdfx_device *tdev, u32 size)
{
	struct pci_dev *pdev = to_pci_dev(tdev->drm.dev);
	unsigned long pages = size >> PAGE_SHIFT, aper_pages;
	struct agp_kern_info info;
	struct agp_memory *mem;
	u32 rates, mode;
	int ret;

	if (!pci_find_capability(pdev, PCI_CAP_ID_AGP))
		return -ENODEV;

	tdev->agp_bridge = agp_backend_acquire(pdev);
	if (!tdev->agp_bridge)
		return -ENODEV;

	ret = agp_copy_info(tdev->agp_bridge, &info);
	if (ret)
		goto err_release;

	/* Select one of the 1x/2x/4x rates supported by both sides */
	rates = info.mode & 0x7;
	if (tdfx_agp_fifo > 1)
		rates &= tdfx_agp_fifo;
	if (!rates) {
		ret = -EINVAL;
		goto err_release;
	}
	mode = (info.mode & ~0x7) | (1 << __fls(rates));
	agp_enable(tdev->agp_bridge, mode);

	aper_pages = (info.aper_size * SZ_1M) >> PAGE_SHIFT;
	if (aper_pages < pages || info.aper_base + info.aper_size * SZ_1M > SZ_4G) {
		ret = -ENOSPC;
		goto err_release;
	}

	mem = agp_allocate_memory(tdev->agp_bridge, pages, AGP_NORMAL_MEMORY);
	if (!mem) {
		ret = -ENOMEM;
		goto err_release;
	}

	ret = agp_bind_memory(mem, aper_pages - pages);
	if (ret)
		goto err_free;

	/* Uncached CPU view, AGP memory is not snooped on all chipsets */
	tdev->ring_cpu = vmap(mem->pages, mem->page_count, VM_MAP,
			      pgprot_noncached(PAGE_KERNEL));
	if (!tdev->ring_cpu) {
		ret = -ENOMEM;
		goto err_unbind;
	}

	tdev->agp_mem = mem;
	tdev->ring_gpu = info.aper_base + ((aper_pages - pages) << PAGE_SHIFT);
	tdev->ring_agp = true;
	drm_info(&tdev->drm, "AGP %ux command FIFO at 0x%08x\n",
		 1 << __fls(rates), tdev->ring_gpu);
	return 0;

err_unbind:
	agp_unbind_memory(mem);
err_free:
	agp_free_memory(mem);
err_release:
	agp_backend_release(tdev->agp_bridge);
	tdev->agp_bridge = NULL;
	return ret;
}

static void tdfx_agp_fifo_fini(struct tdfx_device *tdev)
{
	if (!tdev->agp_bridge)
		return;
	if (tdev->agp_mem) {
		vunmap(tdev->ring_cpu);
		agp_unbind_memory(tdev->agp_mem);
		agp_free_memory(tdev->agp_mem);
		tdev->agp_mem = NULL;
	}
	agp_backend_release(tdev->agp_bridge);
	tdev->agp_bridge = NULL;
}
#else
static int tdfx_agp_fifo_init(struct tdfx_device *tdev, u32 size)
{
	return -ENODEV;
}

static void tdfx_agp_fifo_fini(struct tdfx_device *tdev)
{
}
#endif

int tdfx_fifo_init(struct tdfx_device *tdev)
{
	u32 size = clamp(tdfx_fifo_kb, 16U, 1024U) * SZ_1K;
	int ret;

	size = rounddown_pow_of_two(size);
	if (tdfx_is_cvg(tdev))
		size = min_t(u32, size, CVG_FIFO_MAX);
	tdev->ring_dw = size / 4;

	/* At most one batch per 256 bytes of ring can be queued */
	tdev->nr_batches = max_t(u32, size / 256, 16);
	tdev->batch = kcalloc(tdev->nr_batches, sizeof(*tdev->batch), GFP_KERNEL);
	if (!tdev->batch)
		return -ENOMEM;

	if (tdfx_agp_fifo) {
		ret = tdfx_agp_fifo_init(tdev, size);
		if (ret)
			drm_info(&tdev->drm, "AGP command FIFO unavailable (%d), using video memory\n",
				 ret);
	}

	if (!tdev->ring_agp) {
		ret = tdfx_bo_create_pinned(tdev, size, true, &tdev->ring_bo);
		if (ret)
			goto err_batch;
		tdev->ring_gpu = tdfx_bo_vram_offset(tdev->ring_bo);
		/* The Voodoo2 ring is written through its FIFO window */
		if (tdfx_is_cvg(tdev))
			tdev->ring_io = ioremap_wc(pci_resource_start(to_pci_dev(tdev->drm.dev), 0) +
						   CVG_FIFO_WINDOW, size);
		else
			tdev->ring_io = ioremap_wc(tdev->fb_base + tdev->ring_gpu, size);
		if (!tdev->ring_io) {
			ret = -ENOMEM;
			goto err_bo;
		}
	}

	tdev->wptr = 0;
	tdev->batch_start = 0;
	tdev->batch_ndw = 0;
	tdev->fifo_installed = false;
	return 0;

err_bo:
	tdfx_bo_put(tdev->ring_bo);
	tdev->ring_bo = NULL;
err_batch:
	kfree(tdev->batch);
	tdev->batch = NULL;
	return ret;
}

void tdfx_fifo_fini(struct tdfx_device *tdev)
{
	mutex_lock(&tdev->submit_lock);
	if (tdev->seq_queued != tdev->seq_retired &&
	    tdfx_seq_wait(tdev, tdev->seq_queued)) {
		tdfx_engine_reset(tdev);
		tdfx_fence_fail_all(tdev);
	}
	/* Leave the FIFO to a display driver loaded later */
	if (tdfx_is_cvg(tdev))
		tdfx_cvg_fifo_off(tdev);
	else if (tdev->fifo_installed)
		TDFX_WRITE(FIFO_REG(TDFX_FIFO_BASESIZE), 0);
	tdev->fifo_installed = false;
	mutex_unlock(&tdev->submit_lock);

	if (tdev->ring_io)
		iounmap(tdev->ring_io);
	tdev->ring_io = NULL;
	tdfx_bo_put(tdev->ring_bo);
	tdev->ring_bo = NULL;
	tdfx_agp_fifo_fini(tdev);
	kfree(tdev->batch);
	tdev->batch = NULL;
}

/* ================================================================
 * Statistics
 */

static int tdfx_stats_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct tdfx_device *tdev = to_tdfx_device(entry->dev);
	struct tdfx_stats *st = &tdev->stats;

	seq_printf(m, "seq_queued %llu\nseq_emitted %llu\nseq_retired %llu\n",
		   tdev->seq_queued, tdev->seq_emitted, tdev->seq_retired);
	if (tdfx_is_cvg(tdev)) {
		seq_printf(m, "status 0x%08x\nfifo_base 0x%08x\nfifo_rdptr 0x%08x\nfifo_depth %u\nfifo_holes %u\nfbiinit7 0x%08x\n",
			   TDFX_READ(CVG_STATUS), TDFX_READ(CVG_FIFO_BASEADDR),
			   TDFX_READ(CVG_FIFO_RDPTR), TDFX_READ(CVG_FIFO_DEPTH) & 0xffff,
			   TDFX_READ(CVG_FIFO_HOLES) & 0xffff, TDFX_READ(CVG_FBIINIT7));
		seq_printf(m, "ring_gpu 0x%08x\nring_dw %u\nwptr %u\nfifo_installed %d\n",
			   tdev->ring_gpu, tdev->ring_dw, tdev->wptr, tdev->fifo_installed);
		seq_printf(m, "submits %lld\nbatches %lld\ncmd_bytes %lld\nring_bytes %lld\n",
			   atomic64_read(&st->submits), atomic64_read(&st->batches),
			   atomic64_read(&st->cmd_bytes), atomic64_read(&st->ring_bytes));
		seq_printf(m, "submit_ns %lld\nvalidate_ns %lld\nspace_wait_ns %lld\nidle_wait_ns %lld\nresets %lld\n",
			   atomic64_read(&st->submit_ns), atomic64_read(&st->validate_ns),
			   atomic64_read(&st->space_wait_ns), atomic64_read(&st->idle_wait_ns),
			   atomic64_read(&st->resets));
		return 0;
	}
	seq_printf(m, "status 0x%08x\nfifo_basesize 0x%08x\nfifo_rdptr 0x%08x\nfifo_depth %u\n",
		   TDFX_READ(TDFX_STATUS), TDFX_READ(FIFO_REG(TDFX_FIFO_BASESIZE)),
		   TDFX_READ(FIFO_REG(TDFX_FIFO_RDPTRL)),
		   TDFX_READ(FIFO_REG(TDFX_FIFO_DEPTH)));
	seq_printf(m, "ring_gpu 0x%08x\nring_dw %u\nwptr %u\nring_agp %d\nfifo_installed %d\n",
		   tdev->ring_gpu, tdev->ring_dw, tdev->wptr, tdev->ring_agp,
		   tdev->fifo_installed);
	seq_printf(m, "lfbmemoryconfig 0x%08x\nmiscinit0 0x%08x\n",
		   TDFX_READ(TDFX_LFBMEMORYCONFIG), TDFX_READ(TDFX_MISCINIT0));
	seq_printf(m, "submits %lld\nbatches %lld\ncmd_bytes %lld\nring_bytes %lld\n",
		   atomic64_read(&st->submits), atomic64_read(&st->batches),
		   atomic64_read(&st->cmd_bytes), atomic64_read(&st->ring_bytes));
	seq_printf(m, "submit_ns %lld\nvalidate_ns %lld\nspace_wait_ns %lld\nidle_wait_ns %lld\n",
		   atomic64_read(&st->submit_ns), atomic64_read(&st->validate_ns),
		   atomic64_read(&st->space_wait_ns), atomic64_read(&st->idle_wait_ns));
	seq_printf(m, "engine_acquires %lld\nengine_held_ns %lld\nresets %lld\n",
		   atomic64_read(&st->engine_acquires),
		   atomic64_read(&st->engine_held_ns), atomic64_read(&st->resets));
	seq_printf(m, "moves %lld\nmove_bytes %lld\nmove_ns %lld\nevictions %lld\n",
		   atomic64_read(&st->moves), atomic64_read(&st->move_bytes),
		   atomic64_read(&st->move_ns), atomic64_read(&st->evictions));
	seq_printf(m, "irqs %lld\nirq_fence %d\nintrctrl 0x%08x\n",
		   atomic64_read(&st->irqs), tdev->irq_fence,
		   TDFX_READ(TDFX_INTRCTRL));
	return 0;
}

void tdfx_stats_init(struct tdfx_device *tdev)
{
	drm_debugfs_add_file(&tdev->drm, "tdfx_stats", tdfx_stats_show, NULL);
}

/* Writing tdfx_reset runs the lockup recovery, to test it */
static ssize_t tdfx_reset_write(struct file *f, const char __user *buf,
				size_t len, loff_t *pos)
{
	struct tdfx_device *tdev = file_inode(f)->i_private;

	mutex_lock(&tdev->submit_lock);
	tdfx_engine_reset(tdev);
	tdfx_fence_fail_all(tdev);
	mutex_unlock(&tdev->submit_lock);
	return len;
}

static const struct file_operations tdfx_reset_fops = {
	.owner = THIS_MODULE,
	.write = tdfx_reset_write,
};

void tdfx_debugfs_register(struct tdfx_device *tdev)
{
	debugfs_create_file("tdfx_reset", 0200, tdev->drm.debugfs_root, tdev,
			    &tdfx_reset_fops);
}

/* ================================================================
 * User interrupts
 */

static irqreturn_t tdfx_irq_handler(int irq, void *arg)
{
	struct tdfx_device *tdev = arg;
	u32 ctrl = TDFX_READ(TDFX_INTRCTRL);

	if (!(ctrl & TDFX_INTR_USER))
		return IRQ_NONE;

	/* writing 0 to the generated bit and 1 to bit 31 clears it */
	TDFX_WRITE(TDFX_INTRCTRL, (ctrl & TDFX_INTR_ENABLES) | TDFX_INTR_PCI_CLEAR);
	WRITE_ONCE(tdev->irq_tag, (ctrl >> TDFX_INTR_TAG_SHIFT) & 0xff);
	atomic64_inc(&tdev->stats.irqs);

	/* a running poll callback reschedules itself */
	if (tdfx_fence_process(tdev) &&
	    hrtimer_try_to_cancel(&tdev->poll_timer) >= 0)
		hrtimer_start(&tdev->poll_timer, ns_to_ktime(tdfx_poll_ns(tdev)),
			      HRTIMER_MODE_REL_SOFT);
	return IRQ_HANDLED;
}

/*
 * The spec describes userIntrCMD bit 0 both ways (8.32 and 8.74.5); with 0
 * a tagged interrupt is expected, 1 stalls the engine until the interrupt
 * is cleared.  The Voodoo Banshee (rev 3) sets no interrupt, the other
 * chips are probed.
 */
static bool tdfx_user_intr_probe(struct tdfx_device *tdev)
{
	const u8 tag = 0x5a;
	const u32 cmd[TDFX_MARKER_DW] = {
		TDFX_CP_PKT1 | (1 << 16) | (TDFX_REG_NOPCMD << 3), 0,
		TDFX_CP_PKT1 | (1 << 16) | (TDFX_REG_USERINTRCMD << 3),
		(u32)tag << TDFX_USERINTR_TAG_SHIFT,
	};
	u32 ctrl = 0;
	int i, ret;

	TDFX_WRITE(TDFX_INTRCTRL, TDFX_INTR_USER_EN | TDFX_INTR_PCI_CLEAR);
	ret = tdfx_ring_begin(tdev, TDFX_MARKER_DW);
	if (ret)
		return false;
	tdfx_ring_write(tdev, cmd, TDFX_MARKER_DW);
	ret = tdfx_ring_kick(tdev);
	for (i = 0; !ret && i < 50; i++) {
		ctrl = TDFX_READ(TDFX_INTRCTRL);
		if (ctrl & TDFX_INTR_USER)
			break;
		usleep_range(1000, 2000);
	}
	TDFX_WRITE(TDFX_INTRCTRL, TDFX_INTR_USER_EN | TDFX_INTR_PCI_CLEAR);
	if (!ret)
		ret = tdfx_wait_idle_locked(tdev);
	drm_dbg_driver(&tdev->drm, "userIntrCMD 0x%x: intrCtrl 0x%08x\n",
		       cmd[3], ctrl);
	return !ret && (ctrl & TDFX_INTR_USER) &&
	       ((ctrl >> TDFX_INTR_TAG_SHIFT) & 0xff) == tag;
}

void tdfx_irq_init(struct tdfx_device *tdev)
{
	struct pci_dev *pdev = to_pci_dev(tdev->drm.dev);
	int ret;

	if (!tdfx_use_irq || !pdev->irq || tdfx_is_cvg(tdev))
		return;

	mutex_lock(&tdev->submit_lock);
	if (!tdfx_user_intr_probe(tdev))
		goto off;

	ret = request_irq(pdev->irq, tdfx_irq_handler, IRQF_SHARED, "tdfx", tdev);
	if (ret) {
		drm_info(&tdev->drm, "interrupt %u unavailable (%d), polling\n",
			 pdev->irq, ret);
		goto off;
	}
	tdev->irq = pdev->irq;
	tdev->irq_fence = true;
	mutex_unlock(&tdev->submit_lock);
	drm_info(&tdev->drm, "batch completion by user interrupt on irq %u\n",
		 tdev->irq);
	return;

off:
	TDFX_WRITE(TDFX_INTRCTRL, TDFX_INTR_PCI_CLEAR);
	mutex_unlock(&tdev->submit_lock);
	drm_info(&tdev->drm, "no user interrupt, batches are polled\n");
}

void tdfx_irq_fini(struct tdfx_device *tdev)
{
	if (!tdev->irq)
		return;

	mutex_lock(&tdev->submit_lock);
	if (tdev->seq_queued != tdev->seq_retired)
		tdfx_seq_wait(tdev, tdev->seq_queued);
	tdev->irq_fence = false;
	TDFX_WRITE(TDFX_INTRCTRL, TDFX_INTR_PCI_CLEAR);
	mutex_unlock(&tdev->submit_lock);
	free_irq(tdev->irq, tdev);
	tdev->irq = 0;
}
