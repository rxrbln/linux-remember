// SPDX-License-Identifier: GPL-2.0
/*
 * Render execution of the PowerVR PCX1 / PCX2 render driver: one render
 * at a time in submission order, kicked from a work item, completed by the
 * end of render interrupt or by polling INTSTATUS (hrtimer), aborted by a
 * SOFTRESET pulse and engine re-init when it does not finish in time.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/math64.h>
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

	/* Inline lock: fences in an exporter's reservation outlive the device */
	dma_fence_init(&f->base, &pcx_fence_ops, NULL, ldev->fence_context, seqno);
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

/* irq_lock held: job ended (running cleared by the caller) */
static void pcx_job_finish_locked(struct pcx_device *ldev, struct pcx_job *job, int error)
{
	ldev->last_us = ktime_us_delta(ktime_get(), job->start);
	if (error)
		dma_fence_set_error(&job->fence->base, error);
	dma_fence_signal(&job->fence->base);
	WRITE_ONCE(ldev->seq_retired, job->seqno);
	list_add_tail(&job->node, &ldev->done);
	wake_up_all(&ldev->fence_queue);
	cancel_delayed_work(&ldev->timeout_work);
	queue_work(ldev->wq, &ldev->exec_work);
	queue_work(system_dfl_wq, &ldev->free_work);
}

/* irq_lock held: the running render ended normally */
static void pcx_running_done_locked(struct pcx_device *ldev)
{
	struct pcx_job *job = ldev->running;

	ldev->running = NULL;
	pcx_job_finish_locked(ldev, job, 0);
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
	pcx_running_done_locked(ldev);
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
		pcx_running_done_locked(ldev);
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
	pcx_hw_init(ldev->regs, ldev->chip, &ldev->shadow);
}

static void pcx_kick(struct pcx_device *ldev, struct pcx_job *job)
{
	struct pcx_cbo *param = job->param;
	struct pcx_render *r = &job->r;
	ktime_t kick;
	u64 first;

	pcx_param_upload(ldev->drm.dev, param->param, job->region, r->nr_region);
	wmb();

	kick = ktime_get();
	pcx_hw_fog_table(ldev->regs, job->fog_table ? job->fog_table : pcx_fog_table,
			 &ldev->shadow);

	r->tlb = param->param->tlb;
	r->page_ctrl = param->param->page_ctrl;
	if (ldev->chip->tlb_regions)
		r->object_offset = param->user_size | PCX_OBJECT_TLB;
	else
		r->object_offset = (u32)param->param->region_dma;
	pcx_hw_program(ldev->regs, ldev->chip, r, &ldev->shadow);
	/* Masked without a handler: an unhandled shared line gets disabled */
	PCX_WRITE(ldev, PCX_INTMASK, (job->poll || !ldev->irq) ? 0 : PCX_INT_EOR);
	pcx_hw_softreset(ldev->regs, pcx_reset_reads);
	/* A late poll of the previous render must not see this one */
	hrtimer_cancel(&ldev->poll_timer);

	spin_lock_irq(&ldev->irq_lock);
	ldev->kick_status = pcx_hw_start(ldev->regs);
	job->start = ktime_get();
	ldev->kick_ns = ktime_to_ns(ktime_sub(job->start, kick));
	ldev->kick_ns_max = max(ldev->kick_ns_max, ldev->kick_ns);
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

/*
 * exec_lock held: true while the head waits for a foreign fence (a
 * callback is armed); signalled dependencies are skipped
 */
static bool pcx_deps_pending(struct pcx_job *job)
{
	if (READ_ONCE(job->dep_armed))
		return true;
	while (job->next_dep < job->nr_deps) {
		if (!job->dep_since)
			job->dep_since = ktime_get();
		WRITE_ONCE(job->dep_armed, true);
		if (!dma_fence_add_callback(job->deps[job->next_dep], &job->dep_cb,
					    pcx_dep_cb))
			return true;
		WRITE_ONCE(job->dep_armed, false);
		job->next_dep++;
	}
	return false;
}

static void pcx_record_failure(struct pcx_device *ldev, u64 seqno);

/*
 * exec_lock held, nothing running: the head's foreign fence did not signal
 * in time, the job fails without rendering and the queue goes on.  False
 * when the fence signalled meanwhile (its callback ran or runs).
 */
static bool pcx_dep_fail(struct pcx_device *ldev, struct pcx_job *job)
{
	struct dma_fence *dep = job->deps[job->next_dep];

	if (!dma_fence_remove_callback(dep, &job->dep_cb))
		return false;
	WRITE_ONCE(job->dep_armed, false);
	drm_err(&ldev->drm, "render %llu: foreign fence %s:%s %llu not signalled after %u ms, render dropped\n",
		job->seqno, dep->ops->get_driver_name(dep), dep->ops->get_timeline_name(dep),
		dep->seqno, pcx_dep_timeout_ms);
	ldev->dep_timeouts++;
	pcx_record_failure(ldev, job->seqno);
	spin_lock_irq(&ldev->irq_lock);
	list_del(&job->node);
	job->start = ktime_get();
	pcx_job_finish_locked(ldev, job, -ETIMEDOUT);
	spin_unlock_irq(&ldev->irq_lock);
	return true;
}

static void pcx_exec_work(struct work_struct *w)
{
	struct pcx_device *ldev = container_of(w, struct pcx_device, exec_work);
	struct pcx_job *job;
	bool running, pending = false;
	s64 waited = 0;

	mutex_lock(&ldev->exec_lock);
	spin_lock_irq(&ldev->irq_lock);
	running = ldev->running;
	job = list_first_entry_or_null(&ldev->queue, struct pcx_job, node);
	spin_unlock_irq(&ldev->irq_lock);

	if (job && !running && !ldev->stopping) {
		bool first = !job->dep_since;

		pending = pcx_deps_pending(job);
		if (pending && first)
			ldev->sub_dep_waits++;
		if (pending)
			waited = ktime_ms_delta(ktime_get(), job->dep_since);
	}
	switch (pcx_queue_next(running, ldev->stopping, job, pending, waited,
			       pcx_dep_timeout_ms)) {
	case PCX_NEXT_KICK:
		spin_lock_irq(&ldev->irq_lock);
		list_del(&job->node);
		spin_unlock_irq(&ldev->irq_lock);
		pcx_kick(ldev, job);
		break;
	case PCX_NEXT_WAIT:
		/* The callback kicks again; this one only enforces the timeout */
		if (pcx_dep_timeout_ms)
			mod_delayed_work(ldev->wq, &ldev->dep_work,
					 msecs_to_jiffies(pcx_dep_timeout_ms - waited + 1));
		break;
	case PCX_NEXT_FAIL:
		pcx_dep_fail(ldev, job);
		queue_work(ldev->wq, &ldev->exec_work);
		break;
	default:
		break;
	}
	mutex_unlock(&ldev->exec_lock);
}

static void pcx_dep_work(struct work_struct *w)
{
	struct pcx_device *ldev = container_of(to_delayed_work(w), struct pcx_device, dep_work);

	queue_work(ldev->wq, &ldev->exec_work);
}

/*
 * Finished jobs drop their references outside the kick queue: a last put
 * of an imported target or a local bo takes reservation locks
 */
static void pcx_free_work(struct work_struct *w)
{
	struct pcx_device *ldev = container_of(w, struct pcx_device, free_work);
	struct pcx_job *job, *tmp;
	LIST_HEAD(done);

	spin_lock_irq(&ldev->irq_lock);
	list_splice_init(&ldev->done, &done);
	spin_unlock_irq(&ldev->irq_lock);
	list_for_each_entry_safe(job, tmp, &done, node) {
		list_del(&job->node);
		pcx_job_free(job);
	}
}

/* A failed render: WAIT on its seqno returns -EIO */
static void pcx_record_failure(struct pcx_device *ldev, u64 seqno)
{
	WRITE_ONCE(ldev->err_seq, seqno);
	xa_store(&ldev->failed, (unsigned long)seqno, xa_mk_value(1), GFP_KERNEL);
}

/*
 * The render did not end in time: detach it, SOFTRESET pulse and register
 * init, only then its fence signals (the engine may write until the reset)
 */
static void pcx_timeout_work(struct work_struct *w)
{
	struct pcx_device *ldev = container_of(to_delayed_work(w), struct pcx_device,
					       timeout_work);
	struct pcx_job *job, *hung = NULL;
	s64 left = 0;

	mutex_lock(&ldev->exec_lock);
	spin_lock_irq(&ldev->irq_lock);
	job = ldev->running;
	if (job && !pcx_check_eor_locked(ldev)) {
		left = pcx_timeout_ms - ktime_ms_delta(ktime_get(), job->start);
		if (left <= 0) {
			hung = job;
			ldev->running = NULL;
			ldev->timeouts++;
		}
	}
	spin_unlock_irq(&ldev->irq_lock);

	if (hung) {
		drm_err(&ldev->drm, "render %llu timed out after %u ms, INTSTATUS after the kick 0x%08x, resetting\n",
			hung->seqno, pcx_timeout_ms, ldev->kick_status);
		pcx_hw_softreset(ldev->regs, pcx_reset_reads);
		pcx_exec_hw_init(ldev);
		ldev->resets++;
		pcx_record_failure(ldev, hung->seqno);
		spin_lock_irq(&ldev->irq_lock);
		pcx_job_finish_locked(ldev, hung, -ETIMEDOUT);
		spin_unlock_irq(&ldev->irq_lock);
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
	INIT_LIST_HEAD(&ldev->queue);
	INIT_LIST_HEAD(&ldev->done);
	init_waitqueue_head(&ldev->fence_queue);
	INIT_WORK(&ldev->exec_work, pcx_exec_work);
	INIT_WORK(&ldev->free_work, pcx_free_work);
	xa_init(&ldev->failed);
	INIT_DELAYED_WORK(&ldev->timeout_work, pcx_timeout_work);
	INIT_DELAYED_WORK(&ldev->dep_work, pcx_dep_work);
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
	struct pcx_job *hung;
	LIST_HEAD(dead);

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
	hung = ldev->running;
	ldev->running = NULL;
	list_splice_init(&ldev->queue, &dead);
	spin_unlock_irq(&ldev->irq_lock);
	if (hung) {
		pcx_hw_softreset(ldev->regs, pcx_reset_reads);
		pcx_record_failure(ldev, hung->seqno);
		spin_lock_irq(&ldev->irq_lock);
		pcx_job_finish_locked(ldev, hung, -ENODEV);
		spin_unlock_irq(&ldev->irq_lock);
	}
	mutex_unlock(&ldev->exec_lock);

	hrtimer_cancel(&ldev->poll_timer);
	cancel_delayed_work_sync(&ldev->timeout_work);
	cancel_delayed_work_sync(&ldev->dep_work);
	flush_workqueue(ldev->wq);

	list_for_each_entry_safe(job, tmp, &dead, node) {
		list_del(&job->node);
		if (job->nr_deps && READ_ONCE(job->dep_armed))
			dma_fence_remove_callback(job->deps[job->next_dep], &job->dep_cb);
		pcx_record_failure(ldev, job->seqno);
		dma_fence_set_error(&job->fence->base, -ENODEV);
		dma_fence_signal(&job->fence->base);
		WRITE_ONCE(ldev->seq_retired, job->seqno);
		pcx_job_free(job);
	}
	wake_up_all(&ldev->fence_queue);
	flush_work(&ldev->free_work);
	destroy_workqueue(ldev->wq);
	xa_destroy(&ldev->failed);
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
	return xa_load(&ldev->failed, (unsigned long)seqno) ? -EIO : 0;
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
	drm_printf(p, "renders %llu: interrupt %llu, polled %llu (interrupt missing %llu), timeouts %llu, resets %llu, dependency timeouts %llu\n",
		   ldev->renders, ldev->irq_done, ldev->poll_done, ldev->irq_missed,
		   ldev->timeouts, ldev->resets, ldev->dep_timeouts);
	drm_printf(p, "SUBMIT us last / max: validate %u / %u, lock %u / %u, fence %u / %u, total %u / %u; foreign fences %llu, waited for %llu\n",
		   ldev->sub_us[0][0], ldev->sub_us[0][1], ldev->sub_us[1][0], ldev->sub_us[1][1],
		   ldev->sub_us[2][0], ldev->sub_us[2][1], ldev->sub_us[3][0], ldev->sub_us[3][1],
		   ldev->sub_deps, ldev->sub_dep_waits);
	drm_printf(p, "INTSTATUS after the last pulse 0x%08x, at the last completion 0x%08x, last render %llu us\n",
		   ldev->kick_status, ldev->last_status, ldev->last_us);
	drm_printf(p, "last kick %llu us (max %llu us, reset_reads %u): %u register writes, %u skipped as unchanged\n",
		   div_u64(ldev->kick_ns, NSEC_PER_USEC),
		   div_u64(ldev->kick_ns_max, NSEC_PER_USEC), pcx_reset_reads,
		   ldev->shadow.writes, ldev->shadow.skipped);
}
