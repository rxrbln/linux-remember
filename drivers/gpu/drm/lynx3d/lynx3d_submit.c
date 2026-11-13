// SPDX-License-Identifier: GPL-2.0
/*
 * Command submission of the Lynx3D render driver: buffer lookup and
 * placement, validation of the whole stream (lynx3d_parse.c), execution
 * (lynx3d_exec.c) and fences.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-resv.h>
#include <linux/log2.h>
#include <linux/slab.h>

#include <drm/drm_auth.h>
#include <drm/drm_exec.h>

#include "lynx3d_submit.h"

/* ================================================================
 * Per file submission buffers, grown on demand and kept for reuse
 */

struct lynx3d_file {
	struct mutex lock;
	u32 *cmds;
	struct drm_lynx3d_submit_bo *ubos;
	struct drm_lynx3d_reloc *relocs;
	struct lynx3d_submit_bo *bos;
	u32 cmds_cap, ubos_cap, relocs_cap, bos_cap;
	struct lynx3d_submit s;
};

static int __lynx3d_grow(void **buf, u32 *cap, u32 n, size_t size)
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

#define lynx3d_grow(buf, cap, n) \
	__lynx3d_grow((void **)&(buf), &(cap), n, sizeof(*(buf)))

int lynx3d_submit_open(struct drm_file *file_priv)
{
	struct lynx3d_file *lf = kzalloc_obj(*lf);

	if (!lf)
		return -ENOMEM;
	mutex_init(&lf->lock);
	file_priv->driver_priv = lf;
	return 0;
}

void lynx3d_submit_close(struct drm_file *file_priv)
{
	struct lynx3d_file *lf = file_priv->driver_priv;

	kvfree(lf->cmds);
	kvfree(lf->ubos);
	kvfree(lf->relocs);
	kvfree(lf->bos);
	kvfree(lf->s.kops);
	mutex_destroy(&lf->lock);
	kfree(lf);
}

/* ================================================================
 * Submission
 */

int lynx3d_submit_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct lynx3d_device *ldev = to_lynx3d_device(dev);
	struct lynx3d_file *lf = file_priv->driver_priv;
	struct lynx3d_submit *s = &lf->s;
	struct drm_lynx3d_submit *args = data;
	struct lynx3d_fence *lfence;
	struct dma_fence *fence;
	struct drm_exec exec;
	bool scratch = false;
	u32 ndw, i;
	u64 seqno;
	int ret, eret;

	if (args->flags || !args->cmds_size || args->cmds_size % 4 ||
	    args->cmds_size > LYNX3D_MAX_SUBMIT ||
	    args->nr_bos > LYNX3D_MAX_SUBMIT_BOS ||
	    args->nr_relocs > args->cmds_size / 4) {
		drm_dbg_driver(dev, "submit rejected: flags 0x%x, %u bytes, %u bos, %u relocs\n",
			       args->flags, args->cmds_size, args->nr_bos,
			       args->nr_relocs);
		return -EINVAL;
	}
	ndw = args->cmds_size / 4;

	lfence = lynx3d_fence_alloc();
	if (!lfence)
		return -ENOMEM;
	ret = mutex_lock_interruptible(&lf->lock);
	if (ret)
		goto out_fence;

	s->ldev = ldev;
	s->nr_bos = 0;
	ret = lynx3d_grow(lf->cmds, lf->cmds_cap, ndw) ?:
	      lynx3d_grow(lf->ubos, lf->ubos_cap, args->nr_bos) ?:
	      lynx3d_grow(lf->relocs, lf->relocs_cap, args->nr_relocs) ?:
	      lynx3d_grow(lf->bos, lf->bos_cap, args->nr_bos + 1);
	if (ret)
		goto out_file;
	s->bos = lf->bos;

	if (copy_from_user(lf->cmds, u64_to_user_ptr(args->cmds), args->cmds_size) ||
	    copy_from_user(lf->ubos, u64_to_user_ptr(args->bos),
			   (size_t)args->nr_bos * sizeof(*lf->ubos)) ||
	    copy_from_user(lf->relocs, u64_to_user_ptr(args->relocs),
			   (size_t)args->nr_relocs * sizeof(*lf->relocs))) {
		ret = -EFAULT;
		goto out_file;
	}

	for (i = 0; i < args->nr_relocs; i++) {
		const struct drm_lynx3d_reloc *r = &lf->relocs[i];

		if (r->pad || r->dword >= ndw || (i && r->dword <= r[-1].dword)) {
			ret = LYNX3D_REJECT(s, "relocation %u", i);
			goto out_file;
		}
		scratch |= r->bo == LYNX3D_NO_BO;
	}
	s->relocs = lf->relocs;
	s->nr_relocs = args->nr_relocs;

	for (i = 0; i < args->nr_bos; i++) {
		const struct drm_lynx3d_submit_bo *ubo = &lf->ubos[i];
		struct drm_gem_object *gem;

		if (!ubo->flags || ubo->flags &
		    ~(LYNX3D_SUBMIT_BO_READ | LYNX3D_SUBMIT_BO_WRITE)) {
			ret = LYNX3D_REJECT(s, "bo %u flags 0x%x", i, ubo->flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubo->handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s->bos[s->nr_bos].bo = to_lynx3d_bo(gem);
		s->bos[s->nr_bos].flags = ubo->flags;
		/* staging memory: only an upload source, read */
		s->bos[s->nr_bos].system = to_lynx3d_bo(gem)->domain != LYNX3D_GEM_DOMAIN_VRAM;
		s->nr_bos++;
		if (s->bos[s->nr_bos - 1].system && ubo->flags != LYNX3D_SUBMIT_BO_READ) {
			ret = LYNX3D_REJECT(s, "system memory bo %u not read only", i);
			goto out_put;
		}
	}
	s->nr_user = s->nr_bos;
	if (scratch) {
		drm_gem_object_get(&ldev->scratch_bo->tbo.base);
		s->bos[s->nr_bos].bo = ldev->scratch_bo;
		s->bos[s->nr_bos].flags = LYNX3D_SUBMIT_BO_READ | LYNX3D_SUBMIT_BO_WRITE;
		s->nr_bos++;
	}

	/* Writes to an image a flip moves off the display wait for the retrace */
	ret = lynx3d_flip_wait_writes(ldev, s);
	if (ret)
		goto out_put;

	ret = lynx3d_engine_wait(ldev, file_priv);
	if (ret)
		goto out_put;

	if (ldev->reserve_lost || READ_ONCE(ldev->hung))
		ret = -EIO;
	else
		ret = lynx3d_engine_ready(ldev) ?: lynx3d_3d_enable(ldev);
	if (ret) {
		mutex_unlock(&ldev->submit_lock);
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
		struct lynx3d_bo *bo = s->bos[i].bo;

		lynx3d_bo_placement(bo, s->bos[i].system ? LYNX3D_GEM_DOMAIN_SYSTEM :
					LYNX3D_GEM_DOMAIN_VRAM);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(dev, "submit: bo %u of %zu bytes not placed: %d\n",
				       i, bo->tbo.base.size, ret);
			goto out_unlock;
		}
	}
	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s->nr_bos; i++)
		s->bos[i].addr = s->bos[i].system ? 0 : lynx3d_bo_vram_offset(s->bos[i].bo);

	/* The whole stream is validated before the first register write */
	lynx3d_parse_init(s, &ldev->hw);
	s->master = drm_is_current_master(file_priv);
	ret = lynx3d_parse(s, lf->cmds, ndw);
	if (ret) {
		lynx3d_flip_abort(ldev, &s->flip);
		goto out_unlock;
	}

	eret = lynx3d_exec(s, lf->cmds, ndw);
	if (eret) {
		/* partly written: the state shadow is unknown */
		ldev->hw.known = 0;
		drm_err(dev, "submit: execution failed: %d\n", eret);
	} else {
		ldev->hw = s->hw;
	}

	/* Fenced either way: the engine may still write the buffers */
	seqno = ldev->seq_emitted + 1;
	fence = lynx3d_fence_publish(ldev, lfence, seqno);
	lfence = NULL;
	args->seqno = seqno;

	/* One fence per object, a buffer may be listed twice */
	for (i = 0; i < s->nr_bos; i++)
		s->bos[i].bo->submit_flags = 0;
	for (i = 0; i < s->nr_bos; i++)
		s->bos[i].bo->submit_flags |= s->bos[i].flags;
	for (i = 0; i < s->nr_bos; i++) {
		struct lynx3d_bo *bo = s->bos[i].bo;

		if (!bo->submit_flags)
			continue;
		dma_resv_add_fence(bo->tbo.base.resv, fence,
				   (bo->submit_flags & LYNX3D_SUBMIT_BO_WRITE) ?
				   DMA_RESV_USAGE_WRITE : DMA_RESV_USAGE_READ);
		bo->submit_flags = 0;
	}
	if (s->flip.executed)
		lynx3d_flip_commit(ldev, &s->flip, file_priv);
	else
		lynx3d_flip_abort(ldev, &s->flip);
	dma_fence_put(fence);
	ret = eret;

out_unlock:
	drm_exec_fini(&exec);
	mutex_unlock(&ldev->submit_lock);
out_put:
	for (i = 0; i < s->nr_bos; i++)
		drm_gem_object_put(&s->bos[i].bo->tbo.base);
out_file:
	mutex_unlock(&lf->lock);
out_fence:
	kfree(lfence);
	return ret;
}
