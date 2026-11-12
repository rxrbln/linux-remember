// SPDX-License-Identifier: GPL-2.0
/*
 * Command submission of the SiS 310 family render driver: buffer lookup
 * and placement, validation (sis315_parse.c), queue write and fences.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/slab.h>

#include <drm/drm_exec.h>

#include "sis315_submit.h"

/* ================================================================
 * Submission
 */

int sis315_submit_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct sis315_device *sdev = to_sis315_device(dev);
	struct drm_sis315_submit *args = data;
	struct drm_sis315_submit_bo *ubos = NULL;
	struct drm_sis315_reloc *relocs = NULL;
	struct sis315_submit *s;
	struct sis315_fence *sfence = NULL;
	struct dma_fence *fence;
	struct drm_exec exec;
	u32 max_submit = sdev->qsize / 4, ndw, i;
	bool scratch = false;
	u32 *cmds = NULL;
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

	s = kzalloc_obj(*s);
	if (!s)
		return -ENOMEM;
	s->sdev = sdev;

	sfence = sis315_fence_alloc();
	cmds = kvmalloc_array(ndw, sizeof(u32), GFP_KERNEL);
	/* 2D packets grow by less than twice, plus padding and the fence */
	s->out = kvmalloc_array(2 * ndw + 8, sizeof(u32), GFP_KERNEL);
	ubos = kvmalloc_array(args->nr_bos, sizeof(*ubos), GFP_KERNEL);
	relocs = kvmalloc_array(args->nr_relocs, sizeof(*relocs), GFP_KERNEL);
	s->bos = kvcalloc(args->nr_bos + 1, sizeof(*s->bos), GFP_KERNEL);
	if (!sfence || !cmds || !s->out || !s->bos ||
	    (args->nr_bos && !ubos) || (args->nr_relocs && !relocs)) {
		ret = -ENOMEM;
		goto out_free;
	}

	if (copy_from_user(cmds, u64_to_user_ptr(args->cmds), args->cmds_size) ||
	    copy_from_user(ubos, u64_to_user_ptr(args->bos),
			   (size_t)args->nr_bos * sizeof(*ubos)) ||
	    copy_from_user(relocs, u64_to_user_ptr(args->relocs),
			   (size_t)args->nr_relocs * sizeof(*relocs))) {
		ret = -EFAULT;
		goto out_free;
	}

	for (i = 0; i < args->nr_relocs; i++) {
		if (relocs[i].pad || relocs[i].dword >= ndw ||
		    (i && relocs[i].dword <= relocs[i - 1].dword)) {
			ret = SIS315_REJECT(s, "relocation %u", i);
			goto out_free;
		}
		scratch |= relocs[i].bo == SIS315_NO_BO;
	}
	s->relocs = relocs;
	s->nr_relocs = args->nr_relocs;

	for (i = 0; i < args->nr_bos; i++) {
		struct drm_gem_object *gem;

		if (!ubos[i].flags || ubos[i].flags &
		    ~(SIS315_SUBMIT_BO_READ | SIS315_SUBMIT_BO_WRITE)) {
			ret = SIS315_REJECT(s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s->bos[s->nr_bos].bo = to_sis315_bo(gem);
		s->bos[s->nr_bos].flags = ubos[i].flags;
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

	ret = sis315_engine_wait(sdev, file_priv);
	if (ret)
		goto out_put;

	if (sdev->reserve_lost || READ_ONCE(sdev->hung)) {
		mutex_unlock(&sdev->submit_lock);
		ret = -EIO;
		goto out_put;
	}
	ret = sis315_engine_ready(sdev);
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

	sis315_parse_init(s, &sdev->hw);
	ret = sis315_parse(s, cmds, ndw);
	if (ret)
		goto out_unlock;

	/* Completion is polled, bound the submissions in flight */
	if (sdev->seq_emitted - READ_ONCE(sdev->seq_retired) >= SIS315_MAX_INFLIGHT) {
		ret = sis315_seq_wait(sdev, sdev->seq_emitted - SIS315_MAX_INFLIGHT / 2,
				      true, MAX_SCHEDULE_TIMEOUT);
		if (ret)
			goto out_unlock;
	}

	seqno = sdev->seq_emitted + 1;
	s->out_pos = sis315_fence_dwords(sdev, s->out, s->out_pos, seqno);
	ret = sis315_emit(sdev, s->out, s->out_pos);
	if (ret)
		goto out_unlock;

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
	dma_fence_put(fence);

out_unlock:
	drm_exec_fini(&exec);
	mutex_unlock(&sdev->submit_lock);
out_put:
	for (i = 0; i < s->nr_bos; i++)
		drm_gem_object_put(&s->bos[i].bo->tbo.base);
out_free:
	kfree(sfence);
	kvfree(s->bos);
	kvfree(s->out);
	kvfree(relocs);
	kvfree(ubos);
	kvfree(cmds);
	kfree(s);
	return ret;
}
