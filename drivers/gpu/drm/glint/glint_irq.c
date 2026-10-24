// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Fences and interrupts of the 3Dlabs GLINT Gamma driver.
 *
 * Every batch ends with a Sync passed to the output FIFO of each MX, a
 * batch is retired once all rasterizers reported it.  The command interrupt
 * at the end of the batch, the delay timer interrupt of the DRI1 driver and
 * a fallback timer drive the processing.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/interrupt.h>
#include <linux/slab.h>

#include "glint_drv.h"

#define GLINT_IDLE_POLL_NS	(20 * NSEC_PER_USEC)
#define GLINT_DELAY_TIMER	0x39090		/* DRI1 setup */
#define GLINT_DELAY_RELOAD	(0xc350 / 2)	/* DRI1 interrupt handler */
#define GLINT_OUTPUT_MAX_READS	1024

static const char *glint_fence_get_driver_name(struct dma_fence *fence)
{
	return "glint";
}

static const char *glint_fence_get_timeline_name(struct dma_fence *fence)
{
	return "glint-dma";
}

static const struct dma_fence_ops glint_fence_ops = {
	.get_driver_name = glint_fence_get_driver_name,
	.get_timeline_name = glint_fence_get_timeline_name,
};

bool glint_seq_retired(struct glint_device *gdev, u64 seqno)
{
	return seqno <= READ_ONCE(gdev->seq_retired);
}

/* Count the Sync tags in the output FIFO of one MX, fence_lock and hw_lock held */
static void glint_read_output(struct glint_device *gdev, unsigned int n,
			      bool count)
{
	u32 base = GLINT_MX_OFFSET(n);
	unsigned int reads = 0;
	u32 words;

	/* Bounded, a removed device reads all ones */
	while (reads < GLINT_OUTPUT_MAX_READS &&
	       (words = GLINT_READ(base + GLINT_OUTFIFOWORDS))) {
		for (; words && reads < GLINT_OUTPUT_MAX_READS; words--, reads++) {
			/* Tags without a started batch are stray */
			if (GLINT_READ(base + GLINT_OUTPUTFIFO) == GLINT_TAG_SYNC &&
			    count && gdev->sync_tags[n] < gdev->seq_emitted)
				gdev->sync_tags[n]++;
		}
	}
}

/* Discard the output FIFO contents, e.g. left by the display driver */
void glint_drain_output(struct glint_device *gdev)
{
	unsigned int i;

	for (i = 0; i < gdev->num_rast; i++)
		glint_read_output(gdev, i, false);
}

/* Retire batches reported by all rasterizers, true while some still run */
static bool __glint_fence_process(struct glint_device *gdev)
{
	struct glint_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done);
	unsigned int i;
	bool poll;
	u64 seq;

	spin_lock_irqsave(&gdev->fence_lock, flags);

	/* The display driver reads its own Sync while owning the engine */
	spin_lock(&gdev->hw_lock);
	seq = U64_MAX;
	for (i = 0; i < gdev->num_rast; i++) {
		if (!gdev->fifo_owned)
			glint_read_output(gdev, i, true);
		seq = min(seq, gdev->sync_tags[i]);
	}
	spin_unlock(&gdev->hw_lock);

	seq = min(seq, gdev->seq_emitted);
	if (seq > gdev->seq_retired) {
		WRITE_ONCE(gdev->seq_retired, seq);
		gdev->last_progress = jiffies;
	}
	glint_dma_start_pending(gdev);
	poll = gdev->seq_retired != gdev->seq_emitted;

	list_for_each_entry_safe(f, tmp, &gdev->fence_list, node) {
		if (f->base.seqno > gdev->seq_retired)
			break;
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}

	spin_unlock_irqrestore(&gdev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&gdev->fence_queue);
	return poll;
}

void glint_fence_process(struct glint_device *gdev)
{
	if (__glint_fence_process(gdev) && !hrtimer_is_queued(&gdev->idle_timer))
		hrtimer_start(&gdev->idle_timer, ns_to_ktime(GLINT_IDLE_POLL_NS),
			      HRTIMER_MODE_REL_HARD);
}

static enum hrtimer_restart glint_idle_timer(struct hrtimer *t)
{
	if (__glint_fence_process(container_of(t, struct glint_device, idle_timer)))
		hrtimer_start(t, ns_to_ktime(GLINT_IDLE_POLL_NS), HRTIMER_MODE_REL_HARD);
	return HRTIMER_NORESTART;
}

void glint_fence_fail_all(struct glint_device *gdev)
{
	struct glint_fence *f, *tmp;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&gdev->fence_lock, flags);
	WRITE_ONCE(gdev->seq_retired, gdev->seq_emitted);
	list_for_each_entry_safe(f, tmp, &gdev->fence_list, node) {
		dma_fence_set_error(&f->base, -EIO);
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->node, &done);
	}
	spin_unlock_irqrestore(&gdev->fence_lock, flags);

	list_for_each_entry_safe(f, tmp, &done, node) {
		list_del(&f->node);
		dma_fence_put(&f->base);
	}

	wake_up_all(&gdev->fence_queue);
}

struct dma_fence *glint_fence_create(struct glint_device *gdev, u64 seqno)
{
	struct glint_fence *f;
	unsigned long flags;

	f = kzalloc_obj(*f);
	if (!f)
		return NULL;

	dma_fence_init(&f->base, &glint_fence_ops, &gdev->fence_lock,
		       gdev->fence_context, seqno);

	spin_lock_irqsave(&gdev->fence_lock, flags);
	if (seqno <= gdev->seq_retired) {
		dma_fence_signal_locked(&f->base);
	} else {
		/* The pending list holds its own reference */
		dma_fence_get(&f->base);
		list_add_tail(&f->node, &gdev->fence_list);
	}
	spin_unlock_irqrestore(&gdev->fence_lock, flags);

	return &f->base;
}

/* Uninterruptible: a submission is not restartable once batches are queued */
int glint_seq_wait(struct glint_device *gdev, u64 seqno)
{
	long ret;

	glint_fence_process(gdev);
	if (glint_seq_retired(gdev, seqno))
		return 0;

	ret = wait_event_timeout(gdev->fence_queue,
				 glint_seq_retired(gdev, seqno),
				 GLINT_LOCKUP_TIMEOUT);
	return ret ? 0 : -ETIMEDOUT;
}

static irqreturn_t glint_irq_handler(int irq, void *arg)
{
	struct glint_device *gdev = arg;
	unsigned long flags;
	u32 status;

	spin_lock_irqsave(&gdev->hw_lock, flags);
	status = GLINT_READ(GAMMA_GINTFLAGS) & GAMMA_GINT_MASK;
	if (status) {
		GLINT_WRITE(GAMMA_GDELAYTIMER, GLINT_DELAY_RELOAD);
		GLINT_WRITE(GAMMA_GCOMMANDINTFLAGS, GAMMA_COMMAND_INT);
		GLINT_WRITE(GAMMA_GINTFLAGS, GAMMA_GINT_MASK);
	}
	spin_unlock_irqrestore(&gdev->hw_lock, flags);

	if (!status)
		return IRQ_NONE;

	glint_fence_process(gdev);
	return IRQ_HANDLED;
}

/* Polls for progress in case an interrupt got lost and detects lockups */
static void glint_fence_timer(struct timer_list *t)
{
	struct glint_device *gdev = timer_container_of(gdev, t, fence_timer);

	glint_fence_process(gdev);

	if (READ_ONCE(gdev->seq_retired) == READ_ONCE(gdev->seq_queued))
		return;

	if (time_after(jiffies, gdev->last_progress + GLINT_LOCKUP_TIMEOUT))
		schedule_work(&gdev->reset_work);
	else
		mod_timer(&gdev->fence_timer, jiffies + msecs_to_jiffies(10));
}

static void glint_reset_work(struct work_struct *work)
{
	struct glint_device *gdev = container_of(work, struct glint_device,
						 reset_work);

	mutex_lock(&gdev->submit_lock);
	glint_fence_process(gdev);
	if (gdev->seq_retired != gdev->seq_queued &&
	    time_after(jiffies, gdev->last_progress + GLINT_LOCKUP_TIMEOUT))
		glint_engine_reset(gdev);
	mutex_unlock(&gdev->submit_lock);
}

int glint_irq_init(struct glint_device *gdev)
{
	struct pci_dev *pdev = to_pci_dev(gdev->drm.dev);
	int ret;

	spin_lock_init(&gdev->fence_lock);
	spin_lock_init(&gdev->hw_lock);
	INIT_LIST_HEAD(&gdev->fence_list);
	init_waitqueue_head(&gdev->fence_queue);
	timer_setup(&gdev->fence_timer, glint_fence_timer, 0);
	hrtimer_setup(&gdev->idle_timer, glint_idle_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_HARD);
	INIT_WORK(&gdev->reset_work, glint_reset_work);
	gdev->fence_context = dma_fence_context_alloc(1);

	/* Stale output of earlier users would count as Sync tags */
	glint_drain_output(gdev);

	GLINT_WRITE(GAMMA_GDELAYTIMER, 0);
	GLINT_WRITE(GAMMA_GCOMMANDINTENABLE, 0);
	GLINT_WRITE(GAMMA_GINTENABLE, 0);
	GLINT_WRITE(GAMMA_GCOMMANDINTFLAGS, GAMMA_COMMAND_INT);
	GLINT_WRITE(GAMMA_GINTFLAGS, GAMMA_GINT_MASK);

	ret = request_irq(pdev->irq, glint_irq_handler, IRQF_SHARED,
			  DRIVER_NAME, gdev);
	if (ret) {
		drm_warn(&gdev->drm, "no interrupt (%d), polling for fences\n",
			 ret);
		return 0;
	}

	gdev->irq_requested = true;
	GLINT_WRITE(GAMMA_GINTENABLE, GAMMA_GINT_MASK);
	GLINT_WRITE(GAMMA_GCOMMANDINTENABLE, GAMMA_COMMAND_INT);
	GLINT_WRITE(GAMMA_GDELAYTIMER, GLINT_DELAY_TIMER);
	return 0;
}

void glint_irq_fini(struct glint_device *gdev)
{
	struct pci_dev *pdev = to_pci_dev(gdev->drm.dev);

	GLINT_WRITE(GAMMA_GDELAYTIMER, 0);
	GLINT_WRITE(GAMMA_GCOMMANDINTENABLE, 0);
	GLINT_WRITE(GAMMA_GINTENABLE, 0);
	if (gdev->irq_requested)
		free_irq(pdev->irq, gdev);
	gdev->irq_requested = false;
	timer_delete_sync(&gdev->fence_timer);
	hrtimer_cancel(&gdev->idle_timer);
	cancel_work_sync(&gdev->reset_work);
}
