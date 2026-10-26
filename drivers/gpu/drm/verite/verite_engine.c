// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Command FIFO, completion and lockup handling of the Rendition Verite
 * driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The validated microcode command stream is written to the 32 entry input
 * FIFO by the CPU.  Commands are complete once the RISC waits for input
 * with an empty FIFO and the pixel, triangle and fill engines idle; every
 * submission ends with such a point, so fences retire in order when the
 * chip is seen idle.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#include "verite_drv.h"

#define VERITE_FIFO_ENTRIES	31	/* FIFOInFree of an empty FIFO */
#define VERITE_POLL_NS		(250 * NSEC_PER_USEC)

/* under a running X server burst writes reach the known lockup within
 * seconds (render-only native mode is stable): single words until the X
 * integration is fixed
 */
static unsigned int verite_fifo_burst = 16;
module_param_named(fifo_burst, verite_fifo_burst, uint, 0644);
MODULE_PARM_DESC(fifo_burst, "FIFO words per write combined burst (1-16, default 16)");

static unsigned int verite_dma = 1;
module_param_named(dma, verite_dma, uint, 0644);
MODULE_PARM_DESC(dma, "bus master command lists, 0 falls back to CPU FIFO writes");

static unsigned int verite_lockup_hold;
module_param_named(lockup_hold, verite_lockup_hold, uint, 0644);
MODULE_PARM_DESC(lockup_hold, "debug: hold the RISC on a lockup instead of resetting");

static unsigned int verite_dma_timeout_s = 2;
module_param_named(dma_timeout_s, verite_dma_timeout_s, uint, 0644);
MODULE_PARM_DESC(dma_timeout_s, "DMA wait timeout in seconds before declaring a lockup (default 2)");

static unsigned int verite_vsync_dma;
module_param_named(vsync_dma, verite_vsync_dma, uint, 0644);
MODULE_PARM_DESC(vsync_dma,
	"kick the bus master only in vertical blank (sleep-poll CRTCStatus), handing the engine the memory controller while the CRTC is not fetching");

/* Sleep until the CRTC leaves active display (vertical blank), bounded to
 * one frame.  Called under submit_lock/access_lock (sleepable), so it yields
 * the CPU instead of spinning - a spin here soft-locks the machine.
 */
static void verite_wait_vblank(struct verite_device *vdev)
{
	ktime_t end = ktime_add_ms(ktime_get(), 20);

	while ((VERITE_RD32(VERITE_CRTCSTATUS) & VERITE_CRTCSTATUS_VERT_MASK) ==
	       VERITE_CRTCSTATUS_VERT_ACTIVE) {
		if (ktime_after(ktime_get(), end))
			return;
		usleep_range(50, 150);
	}
}

/* The kicked command list is fetched FIFO paced in the background;
 * DMABusy clears when it is consumed.  fence_lock or submit_lock held.
 */
static int verite_dma_wait(struct verite_device *vdev)
{
	unsigned long end = jiffies + VERITE_LOCKUP_TIMEOUT;

	if (!vdev->dma_running)
		return 0;
	/* The vendor VxD waits for the DMA command list to drain on DMACmdPtr
	 * bit 0 (list active), not MemEndian DMABusy.  Poll the same bit. */
	end = jiffies + verite_dma_timeout_s * HZ;
	while (VERITE_RD32(VERITE_DMACMDPTR) & 1) {
		if (VERITE_RD16(VERITE_INTR) & VERITE_INTR_DMAERR ||
		    time_after(jiffies, end)) {
			drm_err(&vdev->drm,
				"DMA %s, cmdptr 0x%08x memendian 0x%02x status 0x%02x intr 0x%04x\n",
				time_after(jiffies, end) ? "timeout" : "error",
				VERITE_RD32(VERITE_DMACMDPTR), VERITE_RD8(VERITE_MEMENDIAN),
				VERITE_RD8(VERITE_STATUS), VERITE_RD16(VERITE_INTR));
			verite_lockup(vdev);
			return -EIO;
		}
		cpu_relax();
	}
	vdev->dma_running = false;
	return 0;
}

/* Responses of sync commands are not used: drain them so the RISC never
 * stalls on a full output FIFO.  A read of the empty output FIFO holds the
 * PCI bus until data arrives, so the poll timer and submissions on other
 * CPUs must not both read an entry seen as valid.
 */
static void verite_drain_output(struct verite_device *vdev)
{
	unsigned long flags;

	spin_lock_irqsave(&vdev->out_lock, flags);
	while (VERITE_RD8(VERITE_FIFOOUTVALID) & 7)
		ioread32(vdev->fifo_out);
	spin_unlock_irqrestore(&vdev->out_lock, flags);
}

bool verite_engine_idle(struct verite_device *vdev)
{
	u8 st = VERITE_RD8(VERITE_STATUS);
	const u8 idle = VERITE_STATUS_IDLE | VERITE_STATUS_PIXELIDLE | VERITE_STATUS_FILLIDLE;

	verite_drain_output(vdev);
	return (st & idle) == idle &&
	       (VERITE_RD8(VERITE_FIFOINFREE) & 0x1f) == VERITE_FIFO_ENTRIES &&
	       !(VERITE_RD8(VERITE_MEMENDIAN) & VERITE_MEMENDIAN_DMABUSY);
}

/* ================================================================
 * Fences
 */

static const char *verite_fence_get_driver_name(struct dma_fence *fence)
{
	return DRIVER_NAME;
}

static const char *verite_fence_get_timeline_name(struct dma_fence *fence)
{
	return "verite-engine";
}

static const struct dma_fence_ops verite_fence_ops = {
	.get_driver_name = verite_fence_get_driver_name,
	.get_timeline_name = verite_fence_get_timeline_name,
};

/* Retire everything emitted when the chip idles; fence_lock held */
static bool verite_fence_process(struct verite_device *vdev)
{
	struct verite_fence *f, *tmp;

	if (vdev->seq_retired == vdev->seq_emitted)
		return true;
	if (!vdev->uc_running || !verite_engine_idle(vdev))
		return false;

	vdev->seq_retired = vdev->seq_emitted;
	list_for_each_entry_safe(f, tmp, &vdev->fence_list, node) {
		list_del_init(&f->node);
		dma_fence_signal_locked(&f->base);
		dma_fence_put(&f->base);
	}
	wake_up_all(&vdev->fence_queue);
	return true;
}

static enum hrtimer_restart verite_poll_timer(struct hrtimer *t)
{
	struct verite_device *vdev = container_of(t, struct verite_device, poll_timer);
	unsigned long flags;
	bool done;

	spin_lock_irqsave(&vdev->fence_lock, flags);
	done = verite_fence_process(vdev);
	spin_unlock_irqrestore(&vdev->fence_lock, flags);
	atomic64_inc(&vdev->stats.polls);
	if (done)
		return HRTIMER_NORESTART;
	hrtimer_forward_now(t, ns_to_ktime(VERITE_POLL_NS));
	return HRTIMER_RESTART;
}

static void verite_fence_fail_all(struct verite_device *vdev)
{
	struct verite_fence *f, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&vdev->fence_lock, flags);
	vdev->seq_retired = vdev->seq_emitted;
	list_for_each_entry_safe(f, tmp, &vdev->fence_list, node) {
		list_del_init(&f->node);
		dma_fence_set_error(&f->base, -EIO);
		dma_fence_signal_locked(&f->base);
		dma_fence_put(&f->base);
	}
	spin_unlock_irqrestore(&vdev->fence_lock, flags);
	wake_up_all(&vdev->fence_queue);
}

/* Fence of everything written to the FIFO so far; submit_lock held */
struct dma_fence *verite_fence_emit(struct verite_device *vdev)
{
	struct verite_fence *f;
	unsigned long flags;

	f = kzalloc_obj(*f);
	if (!f)
		return NULL;

	spin_lock_irqsave(&vdev->fence_lock, flags);
	vdev->seq_emitted++;
	dma_fence_init(&f->base, &verite_fence_ops, &vdev->fence_lock,
		       vdev->fence_context, vdev->seq_emitted);
	INIT_LIST_HEAD(&f->node);
	if (verite_fence_process(vdev)) {
		dma_fence_signal_locked(&f->base);
	} else {
		dma_fence_get(&f->base);
		list_add_tail(&f->node, &vdev->fence_list);
		vdev->last_progress = jiffies;
		if (!hrtimer_active(&vdev->poll_timer))
			hrtimer_start(&vdev->poll_timer, ns_to_ktime(VERITE_POLL_NS),
				      HRTIMER_MODE_REL);
		mod_timer(&vdev->lockup_timer, jiffies + VERITE_LOCKUP_TIMEOUT);
	}
	spin_unlock_irqrestore(&vdev->fence_lock, flags);
	return &f->base;
}

/* All emitted commands done; submit_lock held */
int verite_wait_idle_locked(struct verite_device *vdev)
{
	unsigned long end = jiffies + VERITE_LOCKUP_TIMEOUT;
	ktime_t t0 = ktime_get();
	unsigned long flags;
	bool done;

	if (!vdev->uc_running)
		return 0;
	for (;;) {
		spin_lock_irqsave(&vdev->fence_lock, flags);
		done = verite_fence_process(vdev) && verite_engine_idle(vdev);
		spin_unlock_irqrestore(&vdev->fence_lock, flags);
		if (done)
			break;
		if (time_after(jiffies, end)) {
			verite_lockup(vdev);
			return -EIO;
		}
		usleep_range(50, 200);
	}
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)), &vdev->stats.idle_wait_ns);
	return 0;
}

/* ================================================================
 * Lockups: the RISC is held, the context lost and the microcode reloaded
 * by the next submission.
 */

void verite_lockup(struct verite_device *vdev)
{
	u32 crtc;

	drm_err(&vdev->drm, "engine lockup: status 0x%02x fifo free %u intr 0x%04x\n",
		VERITE_RD8(VERITE_STATUS), VERITE_RD8(VERITE_FIFOINFREE) & 0x1f,
		VERITE_RD16(VERITE_INTR));
	atomic64_inc(&vdev->stats.lockups);
	if (verite_lockup_hold) {
		/* touch nothing more: every later path short-circuits on dead,
		 * so verite_last stays readable for an autopsy
		 */
		vdev->dead = true;
		vdev->uc_running = false;
		vdev->dma_running = false;
		verite_fence_fail_all(vdev);
		return;
	}
	/*
	 * A fill/pixel engine stuck busy under active scanout hangs the
	 * memory controller: display fetch keeps hammering it, so the reset
	 * cannot clear it and the register writes below would hang on the
	 * bus.  Control registers (BAR2) answer independent of VRAM traffic,
	 * so stop display fetch first, reset, then restore it.
	 */
	crtc = VERITE_RD32(VERITE_CRTCCTL);
	if (crtc & VERITE_CRTCCTL_VIDEOEN) {
		VERITE_WR32(VERITE_CRTCCTL, crtc & ~VERITE_CRTCCTL_VIDEOEN);
		/* kept blanked across the reset AND the next ucode reload: the
		 * aperture writes of the reload also hang on a scanout-busy
		 * bus; verite_ucode_start restores it
		 */
		vdev->crtc_blanked = true;
	}

	verite_risc_hold(vdev);
	/* SoftReset empties the FIFOs, the memory controller keeps its setup */
	VERITE_WR8(VERITE_MODE, VERITE_RD8(VERITE_MODE) & ~VERITE_MODE_DMA_EN);
	vdev->dma_running = false;
	VERITE_WR8(VERITE_DEBUG, VERITE_RD8(VERITE_DEBUG) | VERITE_DEBUG_SOFTRESET);
	udelay(5);
	VERITE_WR8(VERITE_DEBUG, (VERITE_RD8(VERITE_DEBUG) & ~VERITE_DEBUG_SOFTRESET) |
		   VERITE_DEBUG_HOLDRISC);

	vdev->uc_running = false;
	verite_fence_fail_all(vdev);
}

static void verite_lockup_work(struct work_struct *work)
{
	struct verite_device *vdev = container_of(work, struct verite_device, lockup_work);

	mutex_lock(&vdev->submit_lock);
	if (vdev->seq_retired != vdev->seq_emitted &&
	    time_after(jiffies, vdev->last_progress + VERITE_LOCKUP_TIMEOUT))
		verite_lockup(vdev);
	mutex_unlock(&vdev->submit_lock);
}

static void verite_lockup_timer(struct timer_list *t)
{
	struct verite_device *vdev = timer_container_of(vdev, t, lockup_timer);
	u8 free = VERITE_RD8(VERITE_FIFOINFREE) & 0x1f;

	if (vdev->seq_retired == vdev->seq_emitted)
		return;
	if (free != vdev->last_free) {
		vdev->last_free = free;
		vdev->last_progress = jiffies;
	}
	if (time_after(jiffies, vdev->last_progress + VERITE_LOCKUP_TIMEOUT))
		schedule_work(&vdev->lockup_work);
	else
		mod_timer(&vdev->lockup_timer, jiffies + HZ / 4);
}

/* ================================================================
 * FIFO
 */

/* submit_lock held; flow controlled by the free entry count */
int verite_fifo_write(struct verite_device *vdev, const u32 *words, u32 n)
{
	unsigned long end = jiffies + VERITE_LOCKUP_TIMEOUT;
	ktime_t t0 = 0;
	int ret;

	atomic64_add(n, &vdev->stats.fifo_words);
	ret = verite_dma_wait(vdev);
	if (ret)
		return ret;
	if (vdev->dma_buf && verite_dma) {
		while (n) {
			u32 chunk = min_t(u32, n, vdev->dma_buf_size / 4);

			memcpy(vdev->dma_buf, words, chunk * 4);
			/* address even, length odd; then a link to null = stop */
			vdev->dma_cmd[0] = cpu_to_le32(vdev->dma_buf_bus);
			vdev->dma_cmd[1] = cpu_to_le32(chunk << 2);
			vdev->dma_cmd[2] = cpu_to_le32(0);
			vdev->dma_cmd[3] = cpu_to_le32(BIT(31));
			wmb();
			if (verite_vsync_dma)
				verite_wait_vblank(vdev);
			VERITE_WR8(VERITE_MODE, VERITE_RD8(VERITE_MODE) | VERITE_MODE_DMA_EN);
			VERITE_WR32(VERITE_DMACMDPTR, vdev->dma_cmd_bus);
			vdev->dma_running = true;
			atomic64_inc(&vdev->stats.dma_kicks);
			words += chunk;
			n -= chunk;
			if (n) {
				ret = verite_dma_wait(vdev);
				if (ret)
					return ret;
			}
		}
		return 0;
	}
	while (n) {
		u32 free = VERITE_RD8(VERITE_FIFOINFREE) & 0x1f;

		if (!free) {
			if (!t0)
				t0 = ktime_get();
			verite_drain_output(vdev);
			if (time_after(jiffies, end)) {
				verite_lockup(vdev);
				return -EIO;
			}
			cpu_relax();
			continue;
		}
		end = jiffies + VERITE_LOCKUP_TIMEOUT;
		/* one 64 byte line of the write combined window per burst, so
		 * the words leave as a single in order write; the uncached
		 * FIFOInFree read above flushes the buffer between bursts
		 */
		free = min3(free, n, clamp(verite_fifo_burst, 1U, 16U));
		n -= free;
		__iowrite32_copy(vdev->fifo, words, free);
		words += free;
	}
	(void)VERITE_RD8(VERITE_FIFOINFREE);	/* flush the last burst */
	if (t0)
		atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)), &vdev->stats.fifo_wait_ns);
	return 0;
}

void verite_fence_init(struct verite_device *vdev)
{
	spin_lock_init(&vdev->fence_lock);
	spin_lock_init(&vdev->out_lock);
	vdev->fence_context = dma_fence_context_alloc(1);
	INIT_LIST_HEAD(&vdev->fence_list);
	init_waitqueue_head(&vdev->fence_queue);
	hrtimer_setup(&vdev->poll_timer, verite_poll_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	timer_setup(&vdev->lockup_timer, verite_lockup_timer, 0);
	INIT_WORK(&vdev->lockup_work, verite_lockup_work);
}

void verite_fence_fini(struct verite_device *vdev)
{
	hrtimer_cancel(&vdev->poll_timer);
	timer_delete_sync(&vdev->lockup_timer);
	cancel_work_sync(&vdev->lockup_work);
	verite_fence_fail_all(vdev);
	kvfree(vdev->last_words);
	vdev->last_words = NULL;
}

/* ================================================================
 * debugfs
 */

static int verite_stats_show(struct seq_file *m, void *unused)
{
	struct verite_device *vdev = m->private;
	struct verite_stats *st = &vdev->stats;

	seq_printf(m, "submits %lld\ncmd_bytes %lld\nfifo_words %lld\ntriangles %lld\n",
		   atomic64_read(&st->submits), atomic64_read(&st->cmd_bytes),
		   atomic64_read(&st->fifo_words), atomic64_read(&st->triangles));
	seq_printf(m, "submit_ns %lld\nfifo_wait_ns %lld\nidle_wait_ns %lld\n",
		   atomic64_read(&st->submit_ns), atomic64_read(&st->fifo_wait_ns),
		   atomic64_read(&st->idle_wait_ns));
	seq_printf(m, "engine_acquires %lld\nucode_loads %lld\nlockups %lld\npolls %lld\n",
		   atomic64_read(&st->engine_acquires), atomic64_read(&st->ucode_loads),
		   atomic64_read(&st->lockups), atomic64_read(&st->polls));
	seq_printf(m, "dma_kicks %lld\n", atomic64_read(&st->dma_kicks));
	seq_printf(m, "moves %lld\nmove_bytes %lld\nmove_ns %lld\nevictions %lld\n",
		   atomic64_read(&st->moves), atomic64_read(&st->move_bytes),
		   atomic64_read(&st->move_ns), atomic64_read(&st->evictions));
	seq_printf(m, "status 0x%02x fifo_free %u intr 0x%04x memendian 0x%02x mode 0x%02x\n",
		   VERITE_RD8(VERITE_STATUS), VERITE_RD8(VERITE_FIFOINFREE) & 0x1f,
		   VERITE_RD16(VERITE_INTR), VERITE_RD8(VERITE_MEMENDIAN),
		   VERITE_RD8(VERITE_MODE));
	seq_printf(m, "seq emitted %llu retired %llu ucode %s\n", vdev->seq_emitted,
		   vdev->seq_retired, vdev->uc_running ? "running" : "stopped");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(verite_stats);

/* Copy of the words of the last submission (at most 64K), submit_lock held */
void verite_keep_last(struct verite_device *vdev, const u32 *words, u32 n)
{
	n = min_t(u32, n, SZ_64K);
	if (!vdev->last_words)
		vdev->last_words = kvmalloc_array(SZ_64K, sizeof(u32), GFP_KERNEL);
	if (!vdev->last_words)
		return;
	memcpy(vdev->last_words, words, n * sizeof(u32));
	vdev->last_n = n;
}

static int verite_last_show(struct seq_file *m, void *unused)
{
	struct verite_device *vdev = m->private;
	u32 i;

	mutex_lock(&vdev->submit_lock);
	for (i = 0; i < vdev->last_n; i++)
		seq_printf(m, "%08x\n", vdev->last_words[i]);
	mutex_unlock(&vdev->submit_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(verite_last);

void verite_stats_init(struct verite_device *vdev)
{
	debugfs_create_file("verite_stats", 0444, vdev->drm.primary->debugfs_root,
			    vdev, &verite_stats_fops);
	debugfs_create_file("verite_last", 0444, vdev->drm.primary->debugfs_root,
			    vdev, &verite_last_fops);
}
