// SPDX-License-Identifier: GPL-2.0
/*
 * Command submission of the SiS 310 family render driver: buffer lookup
 * and placement, validation into the queue (sis315_parse.c) and fences.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/log2.h>
#include <linux/slab.h>

#include <drm/drm_auth.h>
#include <drm/drm_exec.h>

#include "sis315_submit.h"

/* ================================================================
 * Per file submission buffers, grown on demand and kept for reuse
 */

struct sis315_file {
	struct mutex lock;
	u32 *cmds;
	struct drm_sis315_submit_bo *ubos;
	struct drm_sis315_reloc *relocs;
	struct sis315_submit_bo *bos;
	u32 cmds_cap, ubos_cap, relocs_cap, bos_cap;
	struct sis315_submit s;
};

static int __sis315_grow(void **buf, u32 *cap, u32 n, size_t size)
{
	void *p;

	if (n <= *cap)
		return 0;
	n = max_t(u32, roundup_pow_of_two(n), 16);
	p = kvmalloc_array(n, size, GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	kvfree(*buf);
	*buf = p;
	*cap = n;
	return 0;
}

#define sis315_grow(buf, cap, n) \
	__sis315_grow((void **)&(buf), &(cap), n, sizeof(*(buf)))

int sis315_submit_open(struct drm_file *file_priv)
{
	struct sis315_file *sf = kzalloc_obj(*sf);

	if (!sf)
		return -ENOMEM;
	mutex_init(&sf->lock);
	file_priv->driver_priv = sf;
	return 0;
}

void sis315_submit_close(struct drm_file *file_priv)
{
	struct sis315_file *sf = file_priv->driver_priv;

	kvfree(sf->cmds);
	kvfree(sf->ubos);
	kvfree(sf->relocs);
	kvfree(sf->bos);
	mutex_destroy(&sf->lock);
	kfree(sf);
}

/* ================================================================
 * Submission
 */

int sis315_submit_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct sis315_device *sdev = to_sis315_device(dev);
	struct sis315_file *sf = file_priv->driver_priv;
	struct sis315_submit *s = &sf->s;
	struct drm_sis315_submit *args = data;
	struct sis315_fence *sfence;
	struct dma_fence *fence;
	struct drm_exec exec;
	u32 max_submit = sdev->qsize / 4, ndw, i;
	bool scratch = false;
	u64 seqno;
	int ret;

	if (args->flags || !args->cmds_size || args->cmds_size % 4 ||
	    args->cmds_size > max_submit || args->nr_bos > SIS315_MAX_SUBMIT_BOS ||
	    args->nr_relocs > args->cmds_size / 4) {
		drm_dbg_driver(dev, "submit rejected: flags 0x%x, %u bytes, %u bos, %u relocs\n",
			       args->flags, args->cmds_size, args->nr_bos,
			       args->nr_relocs);
		return -EINVAL;
	}
	ndw = args->cmds_size / 4;

	sfence = sis315_fence_alloc();
	if (!sfence)
		return -ENOMEM;
	ret = mutex_lock_interruptible(&sf->lock);
	if (ret)
		goto out_fence;

	s->sdev = sdev;
	s->nr_bos = 0;
	ret = sis315_grow(sf->cmds, sf->cmds_cap, ndw) ?:
	      sis315_grow(sf->ubos, sf->ubos_cap, args->nr_bos) ?:
	      sis315_grow(sf->relocs, sf->relocs_cap, args->nr_relocs) ?:
	      sis315_grow(sf->bos, sf->bos_cap, args->nr_bos + 1);
	if (ret)
		goto out_file;
	s->bos = sf->bos;

	if (copy_from_user(sf->cmds, u64_to_user_ptr(args->cmds), args->cmds_size) ||
	    copy_from_user(sf->ubos, u64_to_user_ptr(args->bos),
			   (size_t)args->nr_bos * sizeof(*sf->ubos)) ||
	    copy_from_user(sf->relocs, u64_to_user_ptr(args->relocs),
			   (size_t)args->nr_relocs * sizeof(*sf->relocs))) {
		ret = -EFAULT;
		goto out_file;
	}

	for (i = 0; i < args->nr_relocs; i++) {
		const struct drm_sis315_reloc *r = &sf->relocs[i];

		if (r->pad || r->dword >= ndw || (i && r->dword <= r[-1].dword)) {
			ret = SIS315_REJECT(s, "relocation %u", i);
			goto out_file;
		}
		scratch |= r->bo == SIS315_NO_BO;
	}
	s->relocs = sf->relocs;
	s->nr_relocs = args->nr_relocs;

	for (i = 0; i < args->nr_bos; i++) {
		const struct drm_sis315_submit_bo *ubo = &sf->ubos[i];
		struct drm_gem_object *gem;

		if (!ubo->flags || ubo->flags &
		    ~(SIS315_SUBMIT_BO_READ | SIS315_SUBMIT_BO_WRITE)) {
			ret = SIS315_REJECT(s, "bo %u flags 0x%x", i, ubo->flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubo->handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s->bos[s->nr_bos].bo = to_sis315_bo(gem);
		s->bos[s->nr_bos].flags = ubo->flags;
		s->nr_bos++;
		if (to_sis315_bo(gem)->domain != SIS315_GEM_DOMAIN_VRAM) {
			ret = SIS315_REJECT(s, "bo %u is a system memory bo", i);
			goto out_put;
		}
	}
	s->nr_user = s->nr_bos;
	if (scratch) {
		drm_gem_object_get(&sdev->scratch_bo->tbo.base);
		s->bos[s->nr_bos].bo = sdev->scratch_bo;
		s->bos[s->nr_bos].flags = SIS315_SUBMIT_BO_READ;
		s->nr_bos++;
	}

	/* Writes to an image a flip moves off the display wait for the retrace */
	ret = sis315_flip_wait_writes(sdev, s);
	if (ret)
		goto out_put;

	ret = sis315_engine_wait(sdev, file_priv);
	if (ret)
		goto out_put;

	if (sdev->reserve_lost || READ_ONCE(sdev->hung))
		ret = -EIO;
	else
		ret = sis315_engine_ready(sdev);
	/* Completion is polled, bound the submissions in flight */
	if (!ret && sdev->seq_emitted - READ_ONCE(sdev->seq_retired) >= SIS315_MAX_INFLIGHT)
		ret = sis315_seq_wait(sdev, sdev->seq_emitted - SIS315_MAX_INFLIGHT / 2,
				      true, MAX_SCHEDULE_TIMEOUT);
	if (ret) {
		mutex_unlock(&sdev->submit_lock);
		goto out_put;
	}

	drm_exec_init(&exec, DRM_EXEC_INTERRUPTIBLE_WAIT |
		      DRM_EXEC_IGNORE_DUPLICATES, s->nr_bos);
	drm_exec_until_all_locked(&exec) {
		for (i = 0; i < s->nr_bos; i++) {
			ret = drm_exec_prepare_obj(&exec, &s->bos[i].bo->tbo.base, 1);
			drm_exec_retry_on_contention(&exec);
			if (ret)
				goto out_unlock;
		}
	}

	for (i = 0; i < s->nr_bos; i++) {
		struct sis315_bo *bo = s->bos[i].bo;

		sis315_bo_placement(bo, SIS315_GEM_DOMAIN_VRAM);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(dev, "submit: bo %u of %zu bytes not placed: %d\n",
				       i, bo->tbo.base.size, ret);
			goto out_unlock;
		}
	}
	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s->nr_bos; i++)
		s->bos[i].addr = sis315_bo_vram_offset(s->bos[i].bo);

	/* Validated into the queue behind the write pointer, published at the end */
	seqno = sdev->seq_emitted + 1;
	sis315_parse_init(s, &sdev->hw);
	s->master = drm_is_current_master(file_priv);
	sis315_queue_begin(sdev, &s->q);
	ret = sis315_parse(s, sf->cmds, ndw) ?: sis315_parse_finish(s, seqno);
	if (ret) {
		sis315_flip_abort(sdev, &s->flip);
		goto out_unlock;
	}
	sis315_queue_publish(sdev, &s->q);

	sdev->hw = s->hw;
	sfence->has_2d = s->has_2d;
	fence = sis315_fence_publish(sdev, sfence, seqno);
	sfence = NULL;
	args->seqno = seqno;

	/* One fence per object, a buffer may be listed twice */
	for (i = 0; i < s->nr_bos; i++)
		s->bos[i].bo->submit_flags = 0;
	for (i = 0; i < s->nr_bos; i++)
		s->bos[i].bo->submit_flags |= s->bos[i].flags;
	for (i = 0; i < s->nr_bos; i++) {
		struct sis315_bo *bo = s->bos[i].bo;

		if (!bo->submit_flags)
			continue;
		dma_resv_add_fence(bo->tbo.base.resv, fence,
				   (bo->submit_flags & SIS315_SUBMIT_BO_WRITE) ?
				   DMA_RESV_USAGE_WRITE : DMA_RESV_USAGE_READ);
		bo->submit_flags = 0;
	}
	if (s->flip.bo)
		sis315_flip_commit(sdev, &s->flip, fence, file_priv);
	dma_fence_put(fence);

out_unlock:
	drm_exec_fini(&exec);
	mutex_unlock(&sdev->submit_lock);
out_put:
	for (i = 0; i < s->nr_bos; i++)
		drm_gem_object_put(&s->bos[i].bo->tbo.base);
out_file:
	mutex_unlock(&sf->lock);
out_fence:
	kfree(sfence);
	return ret;
}
