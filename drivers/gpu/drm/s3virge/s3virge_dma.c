// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Command DMA, batch queue and fences of the S3 ViRGE 3D render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The command DMA programming follows the experimental s3v DRI driver by
 * Max Lingua <sunmax@libero.it>, the engine reset the xf86-video-s3virge
 * X driver.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/slab.h>

#include <drm/drm_debugfs.h>

#include "s3virge_drv.h"

/* Command DMA locked up a ViRGE/DX once the X driver had set up the chip */
static bool s3v_use_dma;
module_param_named(dma, s3v_use_dma, bool, 0444);
MODULE_PARM_DESC(dma, "Use command DMA, otherwise program the registers by CPU (default: false)");

#define S3V_USEC_TIMEOUT	100000
#define S3V_POLL_NS		(50 * NSEC_PER_USEC)

/* Writing the full 64 KiB would wrap the write pointer to the read pointer */
#define S3V_SLOT_USABLE		(S3V_SLOT_SIZE - sizeof(u32))

/* ================================================================
 * Engine access
 */

/* Extended CRTC registers need the S3 register unlock */
static void s3v_crtc_unlock(struct s3v_device *sdev, u8 *cr38, u8 *cr39)
{
	S3V_WRITE8(sdev->crtc_port, 0x38);
	*cr38 = S3V_READ8(sdev->crtc_port + 1);
	S3V_WRITE8(sdev->crtc_port + 1, 0x48);
	S3V_WRITE8(sdev->crtc_port, 0x39);
	*cr39 = S3V_READ8(sdev->crtc_port + 1);
	S3V_WRITE8(sdev->crtc_port + 1, 0xa5);
}

static void s3v_crtc_lock(struct s3v_device *sdev, u8 cr38, u8 cr39)
{
	S3V_WRITE8(sdev->crtc_port, 0x39);
	S3V_WRITE8(sdev->crtc_port + 1, cr39);
	S3V_WRITE8(sdev->crtc_port, 0x38);
	S3V_WRITE8(sdev->crtc_port + 1, cr38);
}

u8 s3v_crtc_read(struct s3v_device *sdev, u8 reg)
{
	u8 cr38, cr39, val;

	s3v_crtc_unlock(sdev, &cr38, &cr39);
	S3V_WRITE8(sdev->crtc_port, reg);
	val = S3V_READ8(sdev->crtc_port + 1);
	s3v_crtc_lock(sdev, cr38, cr39);
	return val;
}

void s3v_crtc_write(struct s3v_device *sdev, u8 reg, u8 val)
{
	u8 cr38, cr39;

	s3v_crtc_unlock(sdev, &cr38, &cr39);
	S3V_WRITE8(sdev->crtc_port, reg);
	S3V_WRITE8(sdev->crtc_port + 1, val);
	s3v_crtc_lock(sdev, cr38, cr39);
}

/*
 * Linear window (CR58, largest size), enhanced functions (MM850C) and enhanced
 * memory mapping (CR31), all off after a VGA text mode boot or when the X
 * driver restored text mode; the engine must be idle (databook 15.2.1).
 */
void s3v_linear_setup(struct s3v_device *sdev)
{
	u32 bar = pci_resource_start(to_pci_dev(sdev->drm.dev), 0) >> 16;
	u32 adv = S3V_READ(S3V_ADV_FUNC_CNTR);
	u8 cr58 = s3v_crtc_read(sdev, 0x58);
	u8 cr31 = s3v_crtc_read(sdev, 0x31);

	/* Window position from BAR0, some DX do not follow it (X driver) */
	if (s3v_crtc_read(sdev, 0x59) != ((bar >> 8) & 0xff) ||
	    s3v_crtc_read(sdev, 0x5a) != (bar & 0xff)) {
		s3v_crtc_write(sdev, 0x5a, bar & 0xff);
		s3v_crtc_write(sdev, 0x59, (bar >> 8) & 0xff);
	}

	if ((cr58 & 0x13) != 0x13)
		s3v_crtc_write(sdev, 0x58, cr58 | 0x13);
	if (!(cr31 & 0x08))
		s3v_crtc_write(sdev, 0x31, cr31 | 0x08);
	if (!(adv & S3V_ADV_ENHANCED))
		S3V_WRITE(S3V_ADV_FUNC_CNTR, adv | S3V_ADV_ENHANCED);
}

static bool s3v_gx2_series(struct s3v_device *sdev)
{
	return sdev->chip == S3_VIRGE_GX2 || sdev->chip == S3_TRIO3D_2X;
}

/* Free command FIFO slots, the GX2 series reports them differently */
static u32 s3v_fifo_free(struct s3v_device *sdev)
{
	u32 stat = S3V_READ(S3V_SUBSYS_STAT);

	if (s3v_gx2_series(sdev))
		return (stat >> 9) & 0x60;
	return (stat >> 8) & 0x1f;
}

static int s3v_wait_fifo(struct s3v_device *sdev, u32 slots)
{
	int i;

	for (i = 0; i < S3V_USEC_TIMEOUT; i++) {
		if (s3v_fifo_free(sdev) >= slots)
			return 0;
		udelay(1);
	}
	return -EBUSY;
}

static bool s3v_engine_idle(struct s3v_device *sdev)
{
	return (S3V_READ(S3V_SUBSYS_STAT) & S3V_STAT_IDLE_MASK) >= S3V_STAT_IDLE;
}

static bool s3v_dma_done(struct s3v_device *sdev)
{
	u32 wp = S3V_READ(S3V_CMD_DMA_WRITEP) & S3V_CMD_DMA_PTR_MASK;
	u32 rp = S3V_READ(S3V_CMD_DMA_READP) & S3V_CMD_DMA_PTR_MASK;

	return wp == rp;
}

static int s3v_wait_engine_idle(struct s3v_device *sdev)
{
	int i;

	for (i = 0; i < S3V_USEC_TIMEOUT; i++) {
		/* The read pointer passes a command before the engine ran it */
		if ((!sdev->use_dma || s3v_dma_done(sdev)) && s3v_engine_idle(sdev))
			return 0;
		udelay(1);
	}
	return -EBUSY;
}

static void s3v_dma_disable(struct s3v_device *sdev)
{
	if (!s3v_wait_fifo(sdev, 1))
		S3V_WRITE(S3V_CMD_DMA_ENABLE, 0);
}

/* Restart the DMA pointers, the experimental driver did so for every buffer */
static void s3v_dma_pointer_reset(struct s3v_device *sdev)
{
	u32 adv = S3V_READ(S3V_ADV_FUNC_CNTR);

	s3v_wait_fifo(sdev, 2);
	S3V_WRITE(S3V_ADV_FUNC_CNTR, adv | S3V_ADV_DMA_RESET);
	S3V_WRITE(S3V_ADV_FUNC_CNTR, adv & ~S3V_ADV_DMA_RESET);
}

static void s3v_dma_start(struct s3v_device *sdev, struct s3v_slot *slot)
{
	s3v_dma_pointer_reset(sdev);

	s3v_wait_fifo(sdev, 4);
	S3V_WRITE(S3V_CMD_DMA_BASE, slot->bus | S3V_CMD_DMA_SIZE_64K);
	S3V_WRITE(S3V_CMD_DMA_WRITEP, 0);
	S3V_WRITE(S3V_CMD_DMA_READP, 0);
	S3V_WRITE(S3V_CMD_DMA_ENABLE, 1);

	s3v_wait_fifo(sdev, 1);
	S3V_WRITE(S3V_CMD_DMA_WRITEP, slot->len | S3V_CMD_DMA_UPDATE);
}

/* Register writes by CPU, used without command DMA */
static int s3v_pio_run(struct s3v_device *sdev, struct s3v_slot *slot)
{
	u32 pos = 0, ndw = slot->len / sizeof(u32);

	while (pos < ndw) {
		u32 hdr = le32_to_cpu(slot->cpu[pos++]);
		u32 reg = (hdr >> 14) & 0xfffc, n = hdr & 0xffff, i;

		for (i = 0; i < n; i++) {
			if (!(i % 8) && s3v_wait_fifo(sdev, min(n - i, 8U)))
				return -EBUSY;
			S3V_WRITE(reg + i * sizeof(u32), le32_to_cpu(slot->cpu[pos + i]));
		}
		pos += n;
	}
	return 0;
}

void s3v_engine_reset(struct s3v_device *sdev)
{
	u32 fifo = 0, miu = 0, streams = 0, misc = 0;
	bool save = sdev->chip == S3_VIRGE || sdev->chip == S3_VIRGE_VX ||
		    sdev->chip == S3_VIRGE_DXGX;
	u8 idx = sdev->chip == S3_VIRGE_VX ? 0x63 : 0x66;
	unsigned long flags;
	u8 cr;
	int r;

	drm_err(&sdev->drm, "engine lockup, resetting (status 0x%08x)\n",
		S3V_READ(S3V_SUBSYS_STAT));

	hrtimer_cancel(&sdev->poll_timer);

	/* The reset clears the memory port setup of the older chips */
	if (save) {
		fifo = S3V_READ(S3V_FIFO_CONTROL);
		miu = S3V_READ(S3V_MIU_CONTROL);
		streams = S3V_READ(S3V_STREAMS_TIMEOUT);
		misc = S3V_READ(S3V_MISC_TIMEOUT);
	}

	S3V_WRITE(S3V_CMD_DMA_ENABLE, 0);

	/* Repeated as the ViRGE/MX may not come back on the first attempt */
	cr = s3v_crtc_read(sdev, idx);
	for (r = 0; r < 10; r++) {
		s3v_crtc_write(sdev, idx, cr | 0x02);
		usleep_range(10000, 11000);
		s3v_crtc_write(sdev, idx, cr & ~0x02);
		usleep_range(10000, 11000);
		if ((S3V_READ(S3V_SUBSYS_STAT) & S3V_STAT_IDLE_MASK) == S3V_STAT_IDLE)
			break;
	}

	if (save) {
		S3V_WRITE(S3V_FIFO_CONTROL, fifo);
		S3V_WRITE(S3V_MIU_CONTROL, miu);
		S3V_WRITE(S3V_STREAMS_TIMEOUT, streams);
		S3V_WRITE(S3V_MISC_TIMEOUT, misc);
	}

	s3v_dma_pointer_reset(sdev);
	sdev->tail = 0;

	/* Queued batches are dropped and fail with the started ones */
	spin_lock_irqsave(&sdev->fence_lock, flags);
	sdev->seq_emitted = sdev->seq_queued;
	spin_unlock_irqrestore(&sdev->fence_lock, flags);

	s3v_fence_fail_all(sdev);
}

/* ================================================================
 * Fences
 */

static const char *s3v_fence_get_driver_name(struct dma_fence *fence)
{
	return DRIVER_NAME;
}

static const char *s3v_fence_get_timeline_name(struct dma_fence *fence)
{
	return "s3virge-cmd";
}

static const struct dma_fence_ops s3v_fence_ops = {
	.get_driver_name = s3v_fence_get_driver_name,
	.get_timeline_name = s3v_fence_get_timeline_name,
};

static bool s3v_seq_retired(struct s3v_device *sdev, u64 seqno)
{
	return seqno <= READ_ONCE(sdev->seq_retired);
}

/* Start the oldest queued batch once the started one retired, fence_lock held */
static void s3v_start_pending(struct s3v_device *sdev)
{
	u64 seq;

	lockdep_assert_held(&sdev->fence_lock);

	if (sdev->seq_queued == sdev->seq_emitted ||
	    sdev->seq_retired != sdev->seq_emitted)
		return;

	seq = sdev->seq_emitted + 1;
	s3v_dma_start(sdev, &sdev->slot[seq % S3V_SLOTS]);
	sdev->seq_emitted = seq;
	sdev->last_progress = jiffies;
	mod_timer(&sdev->fence_timer, jiffies + msecs_to_jiffies(10));
}

/* Retire finished batches, true while one is still running */
static bool s3v_fence_process(struct s3v_device *sdev)
{
	struct s3v_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done);
	bool busy;

	spin_lock_irqsave(&sdev->fence_lock, flags);

	if (sdev->seq_retired != sdev->seq_emitted &&
	    (!sdev->use_dma || s3v_dma_done(sdev)) && s3v_engine_idle(sdev)) {
		WRITE_ONCE(sdev->seq_retired, sdev->seq_emitted);
		sdev->last_progress = jiffies;
	}
	if (sdev->use_dma)
		s3v_start_pending(sdev);
	busy = sdev->seq_retired != sdev->seq_emitted;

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

static void s3v_poll_start(struct s3v_device *sdev)
{
	if (!hrtimer_is_queued(&sdev->poll_timer))
		hrtimer_start(&sdev->poll_timer, ns_to_ktime(S3V_POLL_NS),
			      HRTIMER_MODE_REL_SOFT);
}

/* No completion interrupt is known, batches are polled for */
static enum hrtimer_restart s3v_poll_timer(struct hrtimer *t)
{
	struct s3v_device *sdev = container_of(t, struct s3v_device, poll_timer);

	if (s3v_fence_process(sdev))
		hrtimer_start(t, ns_to_ktime(S3V_POLL_NS), HRTIMER_MODE_REL_SOFT);
	return HRTIMER_NORESTART;
}

void s3v_fence_fail_all(struct s3v_device *sdev)
{
	struct s3v_fence *f, *tmp;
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

struct dma_fence *s3v_fence_create(struct s3v_device *sdev, u64 seqno)
{
	struct s3v_fence *f;
	unsigned long flags;

	f = kzalloc_obj(*f);
	if (!f)
		return NULL;

	dma_fence_init(&f->base, &s3v_fence_ops, &sdev->fence_lock,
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
static int s3v_seq_wait(struct s3v_device *sdev, u64 seqno)
{
	long ret;

	if (s3v_fence_process(sdev))
		s3v_poll_start(sdev);
	if (s3v_seq_retired(sdev, seqno))
		return 0;

	ret = wait_event_timeout(sdev->fence_queue, s3v_seq_retired(sdev, seqno),
				 S3V_LOCKUP_TIMEOUT);
	return ret ? 0 : -ETIMEDOUT;
}

/* Detects lockups, the poll timer does the regular work */
static void s3v_fence_timer(struct timer_list *t)
{
	struct s3v_device *sdev = timer_container_of(sdev, t, fence_timer);

	if (s3v_fence_process(sdev))
		s3v_poll_start(sdev);

	if (READ_ONCE(sdev->seq_retired) == READ_ONCE(sdev->seq_emitted))
		return;

	if (time_after(jiffies, sdev->last_progress + S3V_LOCKUP_TIMEOUT))
		schedule_work(&sdev->reset_work);
	else
		mod_timer(&sdev->fence_timer, jiffies + msecs_to_jiffies(10));
}

static void s3v_reset_work(struct work_struct *work)
{
	struct s3v_device *sdev = container_of(work, struct s3v_device,
					       reset_work);

	mutex_lock(&sdev->submit_lock);
	s3v_fence_process(sdev);
	if (sdev->seq_retired != sdev->seq_emitted &&
	    time_after(jiffies, sdev->last_progress + S3V_LOCKUP_TIMEOUT))
		s3v_engine_reset(sdev);
	mutex_unlock(&sdev->submit_lock);
}

void s3v_fence_init(struct s3v_device *sdev)
{
	spin_lock_init(&sdev->fence_lock);
	INIT_LIST_HEAD(&sdev->fence_list);
	init_waitqueue_head(&sdev->fence_queue);
	timer_setup(&sdev->fence_timer, s3v_fence_timer, 0);
	hrtimer_setup(&sdev->poll_timer, s3v_poll_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_SOFT);
	INIT_WORK(&sdev->reset_work, s3v_reset_work);
	sdev->fence_context = dma_fence_context_alloc(1);
	sdev->seq_queued = 0;
	sdev->seq_emitted = 0;
	sdev->seq_retired = 0;
}

void s3v_fence_fini(struct s3v_device *sdev)
{
	timer_delete_sync(&sdev->fence_timer);
	hrtimer_cancel(&sdev->poll_timer);
	cancel_work_sync(&sdev->reset_work);
}

/* ================================================================
 * Batches
 *
 * Register writes are collected as command DMA blocks (header with the
 * register and count, followed by the values) into a slot.  A finished
 * batch queues behind the running one and is started by the fence
 * processing once the engine consumed the previous buffer.  Without
 * command DMA the blocks are written by CPU at kick time.
 */

static int s3v_wait_batch(struct s3v_device *sdev, u64 seq)
{
	if (s3v_seq_wait(sdev, seq)) {
		s3v_engine_reset(sdev);
		return -EIO;
	}
	return 0;
}

int s3v_kick(struct s3v_device *sdev)
{
	struct s3v_slot *slot;
	unsigned long flags;
	int ret = 0;
	u64 seq;

	if (!sdev->tail)
		return 0;

	seq = sdev->seq_queued + 1;
	slot = &sdev->slot[seq % S3V_SLOTS];
	slot->len = sdev->tail;
	sdev->tail = 0;

	if (!sdev->use_dma) {
		ret = s3v_pio_run(sdev, slot);
		spin_lock_irqsave(&sdev->fence_lock, flags);
		sdev->seq_queued = seq;
		sdev->seq_emitted = seq;
		sdev->last_progress = jiffies;
		spin_unlock_irqrestore(&sdev->fence_lock, flags);
		if (ret) {
			s3v_engine_reset(sdev);
			return -EIO;
		}
		mod_timer(&sdev->fence_timer, jiffies + msecs_to_jiffies(10));
		s3v_poll_start(sdev);
		return 0;
	}

	/* Make the batch visible before the engine fetches it */
	wmb();

	spin_lock_irqsave(&sdev->fence_lock, flags);
	sdev->seq_queued = seq;
	s3v_start_pending(sdev);
	spin_unlock_irqrestore(&sdev->fence_lock, flags);
	s3v_poll_start(sdev);

	/* The slot filled next may still hold an older batch */
	seq++;
	return seq > S3V_SLOTS ? s3v_wait_batch(sdev, seq - S3V_SLOTS) : 0;
}

int s3v_emit(struct s3v_device *sdev, u32 reg, const u32 *val, u32 n)
{
	u32 need = (n + 1) * sizeof(u32), i;
	__le32 *p;
	int ret;

	if (WARN_ON(!n || need > S3V_SLOT_USABLE))
		return -EINVAL;

	if (sdev->tail + need > S3V_SLOT_USABLE) {
		ret = s3v_kick(sdev);
		if (ret)
			return ret;
	}

	p = sdev->slot[(sdev->seq_queued + 1) % S3V_SLOTS].cpu + sdev->tail / 4;
	/* The engine fetches little-endian, independent of the host */
	p[0] = cpu_to_le32(S3V_DMA_HEADER(reg, n));
	for (i = 0; i < n; i++)
		p[i + 1] = cpu_to_le32(val[i]);
	sdev->tail += need;
	return 0;
}

/* Wait for all batches and the engine to finish, resets it on a lockup */
int s3v_wait_idle_locked(struct s3v_device *sdev)
{
	int ret;

	ret = s3v_seq_wait(sdev, sdev->seq_queued);
	if (!ret)
		ret = s3v_wait_engine_idle(sdev);
	if (ret) {
		s3v_engine_reset(sdev);
		return -EIO;
	}
	if (sdev->use_dma)
		s3v_dma_disable(sdev);
	return 0;
}

/* ================================================================
 * Initialization
 */

static int s3v_slot_alloc(struct s3v_device *sdev, struct s3v_slot *slot)
{
	struct device *dev = sdev->drm.dev;
	dma_addr_t bus;
	void *cpu;

	/* The buffer base register takes a 64 KiB aligned buffer */
	cpu = dmam_alloc_coherent(dev, S3V_SLOT_SIZE, &bus, GFP_KERNEL);
	if (!cpu)
		return -ENOMEM;
	if (bus & (S3V_SLOT_SIZE - 1)) {
		dmam_free_coherent(dev, S3V_SLOT_SIZE, cpu, bus);
		cpu = dmam_alloc_coherent(dev, 2 * S3V_SLOT_SIZE, &bus, GFP_KERNEL);
		if (!cpu)
			return -ENOMEM;
		cpu += ALIGN(bus, S3V_SLOT_SIZE) - bus;
		bus = ALIGN(bus, S3V_SLOT_SIZE);
	}
	slot->cpu = cpu;
	slot->bus = bus;
	return 0;
}

int s3v_dma_init(struct s3v_device *sdev)
{
	int ret, i;

	ret = dma_set_mask_and_coherent(sdev->drm.dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	for (i = 0; i < S3V_SLOTS; i++) {
		ret = s3v_slot_alloc(sdev, &sdev->slot[i]);
		if (ret)
			return ret;
	}

	sdev->tail = 0;

	/* Command DMA is not started yet, only the engine counts */
	sdev->use_dma = false;
	if (s3v_wait_engine_idle(sdev))
		drm_warn(&sdev->drm, "engine busy at load (status 0x%08x)\n",
			 S3V_READ(S3V_SUBSYS_STAT));
	s3v_linear_setup(sdev);

	sdev->use_dma = s3v_use_dma;
	if (!sdev->use_dma)
		s3v_dma_disable(sdev);
	return 0;
}

void s3v_dma_fini(struct s3v_device *sdev)
{
	mutex_lock(&sdev->submit_lock);
	if (s3v_seq_wait(sdev, sdev->seq_queued))
		s3v_engine_reset(sdev);
	s3v_dma_disable(sdev);
	mutex_unlock(&sdev->submit_lock);
}

/*
 * Engine setup registers for debugging the hand over with the X driver.
 * The CRTC index is shared with the X driver: read while it is idle.
 */
static int s3v_regs_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct s3v_device *sdev = to_s3v_device(entry->dev);
	static const u8 cr[] = { 0x31, 0x3a, 0x40, 0x53, 0x54, 0x58, 0x59,
				 0x5a, 0x63, 0x66, 0x86 };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cr); i++)
		seq_printf(m, "CR%02X 0x%02x\n", cr[i], s3v_crtc_read(sdev, cr[i]));
	seq_printf(m, "SUBSYS_STAT 0x%08x\n", S3V_READ(S3V_SUBSYS_STAT));
	seq_printf(m, "ADV_FUNC_CNTR 0x%08x\n", S3V_READ(S3V_ADV_FUNC_CNTR));
	seq_printf(m, "CMD_DMA_BASE 0x%08x\n", S3V_READ(S3V_CMD_DMA_BASE));
	seq_printf(m, "CMD_DMA_WRITEP 0x%08x\n", S3V_READ(S3V_CMD_DMA_WRITEP));
	seq_printf(m, "CMD_DMA_READP 0x%08x\n", S3V_READ(S3V_CMD_DMA_READP));
	seq_printf(m, "CMD_DMA_ENABLE 0x%08x\n", S3V_READ(S3V_CMD_DMA_ENABLE));
	seq_printf(m, "use_dma %d engine_owner %d\n", sdev->use_dma,
		   !!sdev->engine_owner);
	return 0;
}

void s3v_debugfs_init(struct s3v_device *sdev)
{
	drm_debugfs_add_file(&sdev->drm, "s3virge_regs", s3v_regs_show, NULL);
}
