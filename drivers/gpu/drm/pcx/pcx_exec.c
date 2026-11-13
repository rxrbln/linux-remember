// SPDX-License-Identifier: GPL-2.0
/*
 * Render execution of the PowerVR PCX1 / PCX2 render driver: one render
 * at a time in submission order, kicked from a work item, completed by the
 * end of render interrupt or by polling INTSTATUS (hrtimer), aborted by a
 * SOFTRESET pulse and engine re-init when it does not finish in time.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/dma-resv.h>
#include <linux/slab.h>

#include "pcx_drv.h"

/* ================================================================
 * Fences
 */

static const char *pcx_fence_get_driver_name(struct dma_fence *fence)
{
	return "pcx";
}

static const char *pcx_fence_get_timeline_name(struct dma_fence *fence)
{
	return "pcx-render";
}

static const struct dma_fence_ops pcx_fence_ops = {
	.get_driver_name = pcx_fence_get_driver_name,
	.get_timeline_name = pcx_fence_get_timeline_name,
};

struct pcx_fence *pcx_fence_alloc(void)
{
	return kzalloc_obj(struct pcx_fence);
}

/* submit_lock held: seqnos follow the queue order */
u64 pcx_fence_publish(struct pcx_device *ldev, struct pcx_fence *f)
{
	u64 seqno = READ_ONCE(ldev->seq_emitted) + 1;

	dma_fence_init(&f->base, &pcx_fence_ops, &ldev->fence_lock,
		       ldev->fence_context, seqno);
	WRITE_ONCE(ldev->seq_emitted, seqno);
	return seqno;
}

void pcx_job_free(struct pcx_job *job)
{
	u32 i;

	for (i = 0; i < job->nr_deps; i++)
		dma_fence_put(job->deps[i]);
	for (i = 0; i < job->nr_bos; i++)
		drm_gem_object_put(job->bos[i]);
	if (job->target)
		drm_gem_object_put(job->target);
	if (job->param)
		drm_gem_object_put(&job->param->base);
	if (job->fence)
		dma_fence_put(&job->fence->base);
	kvfree(job->deps);
	kvfree(job->bos);
	kvfree(job->region);
	kfree(job->fog_table);
	kfree(job);
}

/* irq_lock held: the running render ended */
static void pcx_job_finish_locked(struct pcx_device *ldev, int error)
{
	struct pcx_job *job = ldev->running;

	ldev->running = NULL;
	ldev->last_us = ktime_us_delta(ktime_get(), job->start);
	if (error) {
		dma_fence_set_error(&job->fence->base, error);
		ldev->err_seq = job->seqno;
	}
	dma_fence_signal(&job->fence->base);
	WRITE_ONCE(ldev->seq_retired, job->seqno);
	list_add_tail(&job->node, &ldev->done);
	wake_up_all(&ldev->fence_queue);
	cancel_delayed_work(&ldev->timeout_work);
	queue_work(ldev->wq, &ldev->exec_work);
}

/* irq_lock held: INTSTATUS read (acknowledges) while a render runs */
static bool pcx_check_eor_locked(struct pcx_device *ldev)
{
	u32 status;

	if (!ldev->running)
		return false;
	status = PCX_READ(ldev, PCX_INTSTATUS);
	if (!(status & PCX_INT_EOR))
		return false;
	ldev->last_status = status;
	pcx_job_finish_locked(ldev, 0);
	return true;
}

irqreturn_t pcx_irq_handler(int irq, void *arg)
{
	struct pcx_device *ldev = arg;
	irqreturn_t ret = IRQ_NONE;
	u32 status;

	spin_lock(&ldev->irq_lock);
	/* A polled render runs with INTMASK 0: not ours, keep its status */
	if (ldev->running && ldev->running->poll)
		goto out;
	status = PCX_READ(ldev, PCX_INTSTATUS);
	if (!(status & PCX_INT_EOR))
		goto out;
	ret = IRQ_HANDLED;
	if (ldev->running) {
		ldev->last_status = status;
		ldev->irq_done++;
		pcx_job_finish_locked(ldev, 0);
	}
out:
	spin_unlock(&ldev->irq_lock);
	return ret;
}

static enum hrtimer_restart pcx_poll_timer(struct hrtimer *t)
{
	struct pcx_device *ldev = container_of(t, struct pcx_device, poll_timer);
	enum hrtimer_restart ret = HRTIMER_NORESTART;
	unsigned long flags;
	bool irq_job;

	spin_lock_irqsave(&ldev->irq_lock, flags);
	irq_job = ldev->running && !ldev->running->poll && ldev->irq;
	if (pcx_check_eor_locked(ldev)) {
		ldev->poll_done++;
		if (irq_job && !ldev->irq_missed++)
			drm_warn(&ldev->drm, "end of render interrupt missing, completed by polling\n");
	} else if (ldev->running) {
		hrtimer_forward_now(t, ns_to_ktime((u64)pcx_poll_us * NSEC_PER_USEC));
		ret = HRTIMER_RESTART;
	}
	spin_unlock_irqrestore(&ldev->irq_lock, flags);
	return ret;
}

/* ================================================================
 * Engine
 */

/* Register initialisation, also after a reset; exec_lock held or probe */
void pcx_exec_hw_init(struct pcx_device *ldev)
{
	pcx_hw_init(ldev->regs, ldev->chip);
	ldev->custom_fog = false;
}

static void pcx_kick(struct pcx_device *ldev, struct pcx_job *job)
{
	struct pcx_cbo *param = job->param;
	struct pcx_render *r = &job->r;
	u64 first;

	memcpy((u8 *)param->vaddr + param->user_size, job->region, r->nr_region * 4);
	wmb();

	if (job->fog_table) {
		pcx_hw_fog_table(ldev->regs, job->fog_table);
		ldev->custom_fog = true;
	} else if (ldev->custom_fog) {
		pcx_hw_fog_table(ldev->regs, pcx_fog_table);
		ldev->custom_fog = false;
	}

	r->param_dma = param->dma;
	r->param_alloc = param->alloc;
	r->page_ctrl = PCX_PAGE_CTRL_VALUE(param->dma);
	if (ldev->chip->tlb_regions)
		r->object_offset = param->user_size | PCX_OBJECT_TLB;
	else
		r->object_offset = (u32)(param->dma + param->user_size);
	pcx_hw_program(ldev->regs, ldev->chip, r);
	PCX_WRITE(ldev, PCX_INTMASK, job->poll ? 0 : PCX_INT_EOR);
	pcx_hw_softreset(ldev->regs, pcx_reset_reads);

	spin_lock_irq(&ldev->irq_lock);
	ldev->kick_status = pcx_hw_start(ldev->regs);
	job->start = ktime_get();
	ldev->running = job;
	ldev->renders++;
	spin_unlock_irq(&ldev->irq_lock);

	/* Polled renders from the start, interrupt driven ones as a fallback */
	first = (job->poll || !ldev->irq) ? (u64)pcx_poll_us * NSEC_PER_USEC :
					    (u64)pcx_irq_grace_ms * NSEC_PER_MSEC;
	hrtimer_start(&ldev->poll_timer, ns_to_ktime(first), HRTIMER_MODE_REL_SOFT);
	mod_delayed_work(ldev->wq, &ldev->timeout_work, msecs_to_jiffies(pcx_timeout_ms));
}

static void pcx_dep_cb(struct dma_fence *fence, struct dma_fence_cb *cb)
{
	struct pcx_job *job = container_of(cb, struct pcx_job, dep_cb);

	WRITE_ONCE(job->dep_armed, false);
	queue_work(job->ldev->wq, &job->ldev->exec_work);
}

/* exec_lock held: true when the head job may start now */
static bool pcx_deps_ready(struct pcx_job *job)
{
	if (READ_ONCE(job->dep_armed))
		return false;
	while (job->next_dep < job->nr_deps) {
		WRITE_ONCE(job->dep_armed, true);
		if (!dma_fence_add_callback(job->deps[job->next_dep], &job->dep_cb,
					    pcx_dep_cb))
			return false;
		WRITE_ONCE(job->dep_armed, false);
		job->next_dep++;
	}
	return true;
}

static void pcx_exec_work(struct work_struct *w)
{
	struct pcx_device *ldev = container_of(w, struct pcx_device, exec_work);
	struct pcx_job *job, *tmp;
	LIST_HEAD(done);

	mutex_lock(&ldev->exec_lock);
	spin_lock_irq(&ldev->irq_lock);
	list_splice_init(&ldev->done, &done);
	job = ldev->running || list_empty(&ldev->queue) ? NULL :
		list_first_entry(&ldev->queue, struct pcx_job, node);
	spin_unlock_irq(&ldev->irq_lock);

	if (job && !ldev->stopping && pcx_deps_ready(job)) {
		spin_lock_irq(&ldev->irq_lock);
		list_del(&job->node);
		spin_unlock_irq(&ldev->irq_lock);
		pcx_kick(ldev, job);
	}
	mutex_unlock(&ldev->exec_lock);

	list_for_each_entry_safe(job, tmp, &done, node) {
		list_del(&job->node);
		pcx_job_free(job);
	}
}

/* The render did not end in time: SOFTRESET pulse, registers again */
static void pcx_timeout_work(struct work_struct *w)
{
	struct pcx_device *ldev = container_of(to_delayed_work(w), struct pcx_device,
					       timeout_work);
	struct pcx_job *job;
	s64 left = 0;
	u64 seqno = 0;

	mutex_lock(&ldev->exec_lock);
	spin_lock_irq(&ldev->irq_lock);
	job = ldev->running;
	if (job && !pcx_check_eor_locked(ldev)) {
		left = pcx_timeout_ms - ktime_ms_delta(ktime_get(), job->start);
		if (left <= 0) {
			seqno = job->seqno;
			ldev->timeouts++;
			pcx_job_finish_locked(ldev, -ETIMEDOUT);
		}
	}
	spin_unlock_irq(&ldev->irq_lock);

	if (seqno) {
		drm_err(&ldev->drm, "render %llu timed out after %u ms, INTSTATUS after the kick 0x%08x, resetting\n",
			seqno, pcx_timeout_ms, ldev->kick_status);
		pcx_hw_softreset(ldev->regs, pcx_reset_reads);
		pcx_exec_hw_init(ldev);
		ldev->resets++;
	} else if (left > 0) {
		mod_delayed_work(ldev->wq, &ldev->timeout_work, msecs_to_jiffies(left));
	}
	mutex_unlock(&ldev->exec_lock);
}

void pcx_exec_queue(struct pcx_device *ldev, struct pcx_job *job)
{
	job->ldev = ldev;
	spin_lock_irq(&ldev->irq_lock);
	list_add_tail(&job->node, &ldev->queue);
	spin_unlock_irq(&ldev->irq_lock);
	queue_work(ldev->wq, &ldev->exec_work);
}

int pcx_exec_init(struct pcx_device *ldev)
{
	mutex_init(&ldev->submit_lock);
	mutex_init(&ldev->exec_lock);
	spin_lock_init(&ldev->irq_lock);
	spin_lock_init(&ldev->fence_lock);
	INIT_LIST_HEAD(&ldev->queue);
	INIT_LIST_HEAD(&ldev->done);
	init_waitqueue_head(&ldev->fence_queue);
	INIT_WORK(&ldev->exec_work, pcx_exec_work);
	INIT_DELAYED_WORK(&ldev->timeout_work, pcx_timeout_work);
	hrtimer_setup(&ldev->poll_timer, pcx_poll_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_SOFT);
	ldev->fence_context = dma_fence_context_alloc(1);
	ldev->wq = alloc_ordered_workqueue("pcx", 0);
	return ldev->wq ? 0 : -ENOMEM;
}

/* Device removal: the running render ends or is reset, queued ones fail */
void pcx_exec_fini(struct pcx_device *ldev)
{
	struct pcx_job *job, *tmp;
	LIST_HEAD(dead);
	bool reset;

	/* No submission queues after this */
	mutex_lock(&ldev->submit_lock);
	mutex_lock(&ldev->exec_lock);
	WRITE_ONCE(ldev->stopping, true);
	mutex_unlock(&ldev->exec_lock);
	mutex_unlock(&ldev->submit_lock);

	wait_event_timeout(ldev->fence_queue, !READ_ONCE(ldev->running),
			   msecs_to_jiffies(pcx_timeout_ms));
	mutex_lock(&ldev->exec_lock);
	spin_lock_irq(&ldev->irq_lock);
	reset = ldev->running;
	if (reset)
		pcx_job_finish_locked(ldev, -ENODEV);
	list_splice_init(&ldev->queue, &dead);
	spin_unlock_irq(&ldev->irq_lock);
	if (reset)
		pcx_hw_softreset(ldev->regs, pcx_reset_reads);
	mutex_unlock(&ldev->exec_lock);

	hrtimer_cancel(&ldev->poll_timer);
	cancel_delayed_work_sync(&ldev->timeout_work);
	flush_workqueue(ldev->wq);

	list_for_each_entry_safe(job, tmp, &dead, node) {
		list_del(&job->node);
		if (job->nr_deps && READ_ONCE(job->dep_armed))
			dma_fence_remove_callback(job->deps[job->next_dep], &job->dep_cb);
		dma_fence_set_error(&job->fence->base, -ENODEV);
		dma_fence_signal(&job->fence->base);
		WRITE_ONCE(ldev->seq_retired, job->seqno);
		pcx_job_free(job);
	}
	wake_up_all(&ldev->fence_queue);
	destroy_workqueue(ldev->wq);
}

/* ================================================================
 * WAIT
 */

int pcx_wait_ioctl(struct drm_device *dev, void *data, struct drm_file *file_priv)
{
	struct pcx_device *ldev = to_pcx_device(dev);
	struct drm_pcx_wait *args = data;
	u64 seqno = args->seqno ? args->seqno : READ_ONCE(ldev->seq_emitted);
	long timeout, ret;

	if (args->pad || (args->flags & ~PCX_WAIT_NOWAIT) ||
	    seqno > READ_ONCE(ldev->seq_emitted))
		return -EINVAL;

	if (args->flags & PCX_WAIT_NOWAIT) {
		if (READ_ONCE(ldev->seq_retired) < seqno)
			return -EBUSY;
	} else {
		timeout = args->timeout_ns > 0 ? nsecs_to_jiffies(args->timeout_ns) :
						 MAX_SCHEDULE_TIMEOUT;
		ret = wait_event_interruptible_timeout(ldev->fence_queue,
						       READ_ONCE(ldev->seq_retired) >= seqno,
						       timeout);
		if (ret < 0)
			return ret;
		if (!ret)
			return -ETIME;
	}
	/* The waited for render itself failed (timeout, removal) */
	return READ_ONCE(ldev->err_seq) == seqno ? -EIO : 0;
}

void pcx_exec_debugfs(struct pcx_device *ldev, struct drm_printer *p)
{
	u32 queued = 0;
	struct pcx_job *job;

	spin_lock_irq(&ldev->irq_lock);
	list_for_each_entry(job, &ldev->queue, node)
		queued++;
	drm_printf(p, "running %llu, queued %u\n",
		   ldev->running ? ldev->running->seqno : 0, queued);
	spin_unlock_irq(&ldev->irq_lock);
	drm_printf(p, "seqno emitted %llu retired %llu, last error %llu\n",
		   READ_ONCE(ldev->seq_emitted), READ_ONCE(ldev->seq_retired),
		   READ_ONCE(ldev->err_seq));
	drm_printf(p, "renders %llu: interrupt %llu, polled %llu (interrupt missing %llu), timeouts %llu, resets %llu\n",
		   ldev->renders, ldev->irq_done, ldev->poll_done, ldev->irq_missed,
		   ldev->timeouts, ldev->resets);
	drm_printf(p, "INTSTATUS after the last pulse 0x%08x, at the last completion 0x%08x, last render %llu us\n",
		   ldev->kick_status, ldev->last_status, ldev->last_us);
}
