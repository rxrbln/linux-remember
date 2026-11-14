// SPDX-License-Identifier: GPL-2.0
/*
 * SUBMIT ioctl of the PowerVR PCX1 / PCX2 render driver: buffer lookup,
 * validation (pcx_parse.c), implicit sync dependencies and fences; the
 * render itself starts from the executor (pcx_exec.c).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_drv.h>
#include <drm/drm_exec.h>

#include "pcx_drv.h"

static struct drm_gem_object *pcx_lookup_cbo(struct drm_file *file_priv, u32 handle,
					     u32 domain, u32 domain2)
{
	struct drm_gem_object *gem = drm_gem_object_lookup(file_priv, handle);

	if (gem && (!pcx_gem_is_cbo(gem) || (to_pcx_cbo(gem)->domain != domain &&
					      to_pcx_cbo(gem)->domain != domain2))) {
		drm_gem_object_put(gem);
		return ERR_PTR(-EINVAL);
	}
	return gem ? gem : ERR_PTR(-ENOENT);
}

static int pcx_job_lookup(struct pcx_job *job, struct drm_file *file_priv,
			  const struct drm_pcx_submit *args)
{
	struct drm_pcx_submit_bo *ubos;
	struct drm_gem_object *gem;
	int ret = 0;
	u32 i;

	gem = pcx_lookup_cbo(file_priv, args->param, PCX_GEM_DOMAIN_PARAM,
			     PCX_GEM_DOMAIN_PARAM);
	if (IS_ERR(gem))
		return PTR_ERR(gem);
	job->param = to_pcx_cbo(gem);

	gem = pcx_lookup_cbo(file_priv, args->target.handle, PCX_GEM_DOMAIN_CONTIG,
			     PCX_GEM_DOMAIN_IMPORT);
	if (IS_ERR(gem))
		return PTR_ERR(gem);
	job->target = gem;

	if (!args->nr_bos)
		return 0;
	ubos = kvmalloc_array(args->nr_bos, sizeof(*ubos), GFP_KERNEL);
	job->bos = kvmalloc_array(args->nr_bos, sizeof(*job->bos), GFP_KERNEL);
	if (!ubos || !job->bos) {
		ret = -ENOMEM;
		goto out;
	}
	if (copy_from_user(ubos, u64_to_user_ptr(args->bos),
			   (size_t)args->nr_bos * sizeof(*ubos))) {
		ret = -EFAULT;
		goto out;
	}
	for (i = 0; i < args->nr_bos; i++) {
		if (ubos[i].flags) {
			ret = -EINVAL;
			break;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			break;
		}
		job->bos[job->nr_bos++] = gem;
		if (!pcx_gem_is_local(gem)) {
			ret = -EINVAL;
			break;
		}
	}
out:
	kvfree(ubos);
	return ret;
}

static int pcx_job_add_dep(struct pcx_job *job, struct dma_fence *f, u32 *cap)
{
	struct dma_fence **deps;

	if (job->nr_deps == *cap) {
		*cap = *cap ? 2 * *cap : 8;
		deps = kvrealloc(job->deps, *cap * sizeof(*deps), GFP_KERNEL);
		if (!deps)
			return -ENOMEM;
		job->deps = deps;
	}
	job->deps[job->nr_deps++] = dma_fence_get(f);
	return 0;
}

/*
 * Unsignaled fences of other contexts: writers for buffers the render
 * reads, everybody for the target it writes.  Own renders run in order.
 */
static int pcx_job_collect_deps(struct pcx_device *ldev, struct pcx_job *job,
				struct drm_gem_object *gem, enum dma_resv_usage usage,
				u32 *cap)
{
	struct dma_resv_iter cursor;
	struct dma_fence *f;
	int ret;

	dma_resv_for_each_fence(&cursor, gem->resv, usage, f) {
		if (f->context == ldev->fence_context || dma_fence_is_signaled(f))
			continue;
		ret = pcx_job_add_dep(job, f, cap);
		if (ret)
			return ret;
	}
	return 0;
}

static void pcx_sub_time(struct pcx_device *ldev, int phase, ktime_t from, ktime_t to)
{
	u32 us = (u32)ktime_us_delta(to, from);

	ldev->sub_us[phase][0] = us;
	ldev->sub_us[phase][1] = max(ldev->sub_us[phase][1], us);
}

/* submit_lock held; locking waits only for other holders of the reservations */
static int pcx_job_fence(struct pcx_device *ldev, struct pcx_job *job)
{
	ktime_t t0 = ktime_get(), t1;
	struct dma_fence *fence = &job->fence->base;
	struct drm_gem_object *param = &job->param->base;
	struct drm_exec exec;
	u32 i, cap = 0;
	int ret = 0;

	drm_exec_init(&exec, DRM_EXEC_INTERRUPTIBLE_WAIT | DRM_EXEC_IGNORE_DUPLICATES,
		      job->nr_bos + 2);
	drm_exec_until_all_locked(&exec) {
		ret = drm_exec_prepare_obj(&exec, param, 1);
		drm_exec_retry_on_contention(&exec);
		if (ret)
			goto out;
		ret = drm_exec_prepare_obj(&exec, job->target, 1);
		drm_exec_retry_on_contention(&exec);
		if (ret)
			goto out;
		for (i = 0; i < job->nr_bos; i++) {
			ret = drm_exec_prepare_obj(&exec, job->bos[i], 1);
			drm_exec_retry_on_contention(&exec);
			if (ret)
				goto out;
		}
	}

	t1 = ktime_get();
	pcx_sub_time(ldev, 1, t0, t1);
	ret = pcx_job_collect_deps(ldev, job, param, DMA_RESV_USAGE_WRITE, &cap) ?:
	      pcx_job_collect_deps(ldev, job, job->target, DMA_RESV_USAGE_READ, &cap);
	for (i = 0; !ret && i < job->nr_bos; i++)
		ret = pcx_job_collect_deps(ldev, job, job->bos[i], DMA_RESV_USAGE_WRITE, &cap);
	if (ret)
		goto out;

	job->seqno = pcx_fence_publish(ldev, job->fence);
	dma_resv_add_fence(param->resv, fence, DMA_RESV_USAGE_READ);
	dma_resv_add_fence(job->target->resv, fence, DMA_RESV_USAGE_WRITE);
	for (i = 0; i < job->nr_bos; i++)
		dma_resv_add_fence(job->bos[i]->resv, fence, DMA_RESV_USAGE_READ);
	ldev->sub_deps += job->nr_deps;
	pcx_sub_time(ldev, 2, t1, ktime_get());
out:
	drm_exec_fini(&exec);
	return ret;
}

static int pcx_submit(struct drm_device *dev, void *data, struct drm_file *file_priv)
{
	struct pcx_device *ldev = to_pcx_device(dev);
	struct drm_pcx_submit *args = data;
	struct pcx_parse_ctx ctx = { .drm = dev, .chip = ldev->chip };
	ktime_t t0 = ktime_get();
	struct pcx_cbo *target;
	struct pcx_job *job;
	u32 ndw;
	int ret;

	if ((args->flags & ~PCX_SUBMIT_POLL) || args->nr_bos > PCX_MAX_SUBMIT_BOS ||
	    !args->region_size || args->region_size % 4 ||
	    args->region_size > PCX_TLB_SPACE) {
		drm_dbg_driver(dev, "submit rejected: flags 0x%x, %u bos, %u region bytes\n",
			       args->flags, args->nr_bos, args->region_size);
		return -EINVAL;
	}
	ndw = args->region_size / 4;

	job = kzalloc_obj(*job);
	if (!job)
		return -ENOMEM;
	job->poll = args->flags & PCX_SUBMIT_POLL;
	job->fence = pcx_fence_alloc();
	job->region = kvmalloc_array(ndw, sizeof(*job->region), GFP_KERNEL);
	if (!job->fence || !job->region) {
		ret = -ENOMEM;
		goto err;
	}
	ret = pcx_job_lookup(job, file_priv, args);
	if (ret)
		goto err;

	/* Validated in place: host endian in, little endian out */
	if (copy_from_user(job->region, u64_to_user_ptr(args->regions), args->region_size)) {
		ret = -EFAULT;
		goto err;
	}
	if (args->state.fog_table) {
		job->fog_table = kmalloc_array(PCX_FOG_TABLE_SIZE, sizeof(u32), GFP_KERNEL);
		if (!job->fog_table) {
			ret = -ENOMEM;
			goto err;
		}
		if (copy_from_user(job->fog_table, u64_to_user_ptr(args->state.fog_table),
				   PCX_FOG_TABLE_SIZE * sizeof(u32))) {
			ret = -EFAULT;
			goto err;
		}
	}

	target = to_pcx_cbo(job->target);
	ctx.target_dma = target->dma;
	ctx.target_size = target->base.size;
	ctx.plane_size = job->param->user_size;
	ctx.region_cap = job->param->region_size;
	ret = pcx_parse_target(&ctx, &args->target, &job->r) ?:
	      pcx_parse_state(&ctx, &args->state, &job->r) ?:
	      pcx_parse_regions(&ctx, (const u32 *)job->region, ndw, job->region, &job->r);
	if (ret)
		goto err;

	pcx_sub_time(ldev, 0, t0, ktime_get());
	ret = mutex_lock_interruptible(&ldev->submit_lock);
	if (ret)
		goto err;
	if (READ_ONCE(ldev->stopping)) {
		ret = -ENODEV;
	} else {
		ret = pcx_job_fence(ldev, job);
		if (!ret) {
			args->seqno = job->seqno;
			pcx_exec_queue(ldev, job);
		}
	}
	pcx_sub_time(ldev, 3, t0, ktime_get());
	mutex_unlock(&ldev->submit_lock);
	if (!ret)
		return 0;
err:
	/* A fence never initialised is freed as memory only */
	if (job->fence && !job->seqno) {
		kfree(job->fence);
		job->fence = NULL;
	}
	pcx_job_free(job);
	return ret;
}

int pcx_submit_ioctl(struct drm_device *dev, void *data, struct drm_file *file_priv)
{
	int idx, ret;

	if (!drm_dev_enter(dev, &idx))
		return -ENODEV;
	ret = pcx_submit(dev, data, file_priv);
	drm_dev_exit(idx);
	return ret;
}
