// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT buffer objects: shmem host objects and board regions.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/log2.h>
#include <linux/module.h>
#include <linux/slab.h>

#include <drm/drm_auth.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>
#include <drm/drm_vma_manager.h>

#include "impact_drv.h"

#define IMPACT_MAX_HOST_BO	(256u << 20)
#define IMPACT_TEX_ALIGN	8192

static unsigned int tex_mem_kb;
module_param(tex_mem_kb, uint, 0444);
MODULE_PARM_DESC(tex_mem_kb, "Texture memory (TRAM) size in KiB, overrides the board info size [S] (default 0: board info)");

struct impact_tex {
	struct drm_mm_node node;
	struct list_head link;
	u64 tag;			/* deferred: retire seq before reuse */
};

/*
 * IP28 (R10000, non-coherent): a cached CPU mapping of memory the board
 * writes may be filled or written back speculatively during the DMA.  As
 * IRIX's unmaptlb_range, the submission zaps the user mappings of objects
 * it writes, and the fault path waits until the writing job has retired
 * and its pages were synced for the CPU.  The mappings stay cached:
 * uncached ones would make every CPU access to readback data slow and
 * IRIX keeps them cached too; MIPS has no write-combining.
 */
#define IMPACT_FAULT_WAIT_MS	2000

static struct vm_operations_struct impact_spec_vm_ops;

static bool impact_bo_cpu_ready(struct impact_bo *bo)
{
	return atomic64_read(&bo->synced_seq) >= atomic64_read(&bo->write_seq);
}

static vm_fault_t impact_spec_fault(struct vm_fault *vmf)
{
	struct drm_gem_object *obj = vmf->vma->vm_private_data;
	struct impact_device *p = to_impact(obj->dev);
	struct impact_bo *bo = to_impact_bo(obj);

	if (!wait_event_timeout(p->fence_wq, impact_bo_cpu_ready(bo),
				msecs_to_jiffies(IMPACT_FAULT_WAIT_MS)))
		drm_warn_once(&p->drm, "mapping a buffer the board may still write\n");
	return drm_gem_shmem_vm_ops.fault(vmf);
}

/* a freed host object a DMA table still names waits for the table's teardown */
static void impact_host_bo_free(struct drm_gem_object *obj)
{
	struct impact_device *p = to_impact(obj->dev);
	struct impact_bo *bo = to_impact_bo(obj);

	if (impact_dma_owner_installed(p, bo->id)) {
		spin_lock(&p->zombie_lock);
		list_add_tail(&bo->zombie, &p->zombies);
		spin_unlock(&p->zombie_lock);
		schedule_work(&p->zombie_work);
		return;
	}
	drm_gem_shmem_object_free(obj);
}

void impact_gem_zombie_work(struct work_struct *work)
{
	struct impact_device *p = container_of(work, struct impact_device, zombie_work);
	struct impact_bo *bo, *tmp;
	LIST_HEAD(list);

	spin_lock(&p->zombie_lock);
	list_splice_init(&p->zombies, &list);
	spin_unlock(&p->zombie_lock);
	if (list_empty(&list))
		return;
	impact_hw_lock(p);
	list_for_each_entry(bo, &list, zombie)
		impact_dma_release_owner(p, bo->id);
	impact_hw_unlock(p);
	list_for_each_entry_safe(bo, tmp, &list, zombie) {
		list_del(&bo->zombie);
		drm_gem_shmem_object_free(&bo->base.base);
	}
}

static const struct drm_gem_object_funcs impact_host_funcs = {
	.free = impact_host_bo_free,
	.print_info = drm_gem_shmem_object_print_info,
	.pin = drm_gem_shmem_object_pin,
	.unpin = drm_gem_shmem_object_unpin,
	.get_sg_table = drm_gem_shmem_object_get_sg_table,
	.vmap = drm_gem_shmem_object_vmap,
	.vunmap = drm_gem_shmem_object_vunmap,
	.mmap = drm_gem_shmem_object_mmap,
	.vm_ops = &drm_gem_shmem_vm_ops,
};

static const struct drm_gem_object_funcs impact_spec_funcs = {
	.free = impact_host_bo_free,
	.print_info = drm_gem_shmem_object_print_info,
	.pin = drm_gem_shmem_object_pin,
	.unpin = drm_gem_shmem_object_unpin,
	.get_sg_table = drm_gem_shmem_object_get_sg_table,
	.vmap = drm_gem_shmem_object_vmap,
	.vunmap = drm_gem_shmem_object_vunmap,
	.mmap = drm_gem_shmem_object_mmap,
	.vm_ops = &impact_spec_vm_ops,
};

void impact_gem_module_init(void)
{
	impact_spec_vm_ops = drm_gem_shmem_vm_ops;
	impact_spec_vm_ops.fault = impact_spec_fault;
}

/* Before the job that writes obj is emitted; hw_lock held */
void impact_bo_spec_unmap(struct impact_device *p, struct drm_gem_object *obj)
{
	if (!p->spec_unmap || impact_bo_is_board(obj))
		return;
	atomic64_set(&to_impact_bo(obj)->write_seq, U64_MAX);
	drm_vma_node_unmap(&obj->vma_node, obj->dev->anon_inode->i_mapping);
}

struct drm_gem_object *impact_gem_create_object(struct drm_device *drm, size_t size)
{
	struct impact_device *p = to_impact(drm);
	struct impact_bo *bo = kzalloc_obj(*bo);

	if (!bo)
		return ERR_PTR(-ENOMEM);
	bo->id = atomic64_inc_return(&p->bo_ids);
	bo->base.base.funcs = p->spec_unmap ? &impact_spec_funcs : &impact_host_funcs;
	return &bo->base.base;
}

static void impact_board_bo_free(struct drm_gem_object *obj)
{
	struct impact_bo *bo = to_impact_bo(obj);

	drm_gem_object_release(obj);
	kfree(bo);
}

static const struct drm_gem_object_funcs impact_board_bo_funcs = {
	.free = impact_board_bo_free,
};

bool impact_bo_is_board(struct drm_gem_object *obj)
{
	return obj->funcs == &impact_board_bo_funcs;
}

static int impact_board_bo_create(struct impact_device *p, struct drm_file *file,
				  struct drm_impact_gem_create *args)
{
	struct impact_bo *bo;
	size_t size;
	u32 w = p->width, h = p->height;
	int ret;

	/* banks >= 2: pbuffer pairs {2 + 2k, 3 + 2k} of the screen (RE-PHASE2 §1.5) */
	/* the screen's banks 0/1 are the master's; clients get their DIDs and pbuffer banks */
	if (!args->did && args->bank < 2 && !drm_is_current_master(file))
		return -EACCES;
	if (!args->width || !args->height || args->did > p->num_dids ||
	    (args->bank >= 2 && (args->did || (args->bank | 1) >= impact_mode_banks(p))))
		return -EINVAL;
	/*
	 * A display ID's object is its window, which may reach past the screen
	 * (IRIX: XYWIN keeps the window origin, the clip rectangle is the screen
	 * part [T MgrasValidateClip]); fixed regions and pbuffers lie in a bank
	 */
	/* the screen's banks grow before the mode set that lays RDRAM out for them (X resize) */
	if (!args->did && args->bank < 2)
		impact_mode_max_size(p, &w, &h);
	if (args->did ? args->x + args->width > IMPACT_RSS_SPAN || args->y + args->height > IMPACT_RSS_SPAN :
	    args->x + args->width > w || args->y + args->height > h)
		return -EINVAL;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;
	size = PAGE_ALIGN((size_t)args->width * args->height * 4);
	bo->base.base.funcs = &impact_board_bo_funcs;
	drm_gem_private_object_init(&p->drm, &bo->base.base, size);
	bo->id = atomic64_inc_return(&p->bo_ids);
	bo->board = true;
	bo->x = args->x;
	bo->y = args->y;
	bo->width = args->width;
	bo->height = args->height;
	bo->bank = args->bank;
	bo->did = args->did;

	ret = drm_gem_handle_create(file, &bo->base.base, &args->handle);
	drm_gem_object_put(&bo->base.base);
	if (!ret)
		args->size = size;
	return ret;
}

int impact_ioctl_gem_create(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_device *p = to_impact(drm);
	struct drm_impact_gem_create *args = data;
	struct drm_gem_shmem_object *shmem;
	int ret;

	impact_mtrace_mark("ioctl gem_create");
	if (args->flags == IMPACT_BO_BOARD)
		return impact_board_bo_create(p, file, args);
	if (args->flags != IMPACT_BO_HOST || !args->size || args->size > IMPACT_MAX_HOST_BO)
		return -EINVAL;

	shmem = drm_gem_shmem_create(drm, PAGE_ALIGN(args->size));
	if (IS_ERR(shmem))
		return PTR_ERR(shmem);
	ret = drm_gem_handle_create(file, &shmem->base, &args->handle);
	drm_gem_object_put(&shmem->base);
	if (!ret)
		args->size = shmem->base.size;
	return ret;
}

int impact_ioctl_bo_window(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_device *p = to_impact(drm);
	struct drm_impact_bo_window *args = data;
	struct drm_gem_object *obj;
	struct impact_bo *bo;

	if (args->pad || args->pad2)
		return -EINVAL;
	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;
	if (!impact_bo_is_board(obj)) {
		drm_gem_object_put(obj);
		return -EINVAL;
	}
	bo = to_impact_bo(obj);
	/* DID_SET changes the window under hw_lock */
	mutex_lock(&p->hw_lock);
	if (bo->did) {
		args->x = p->did[bo->did].x;
		args->y = p->did[bo->did].y;
		args->width = p->did[bo->did].width;
		args->height = p->did[bo->did].height;
	} else {
		args->x = bo->x;
		args->y = bo->y;
		args->width = bo->width;
		args->height = bo->height;
	}
	args->screen_width = p->width;
	args->screen_height = p->height;
	mutex_unlock(&p->hw_lock);
	drm_gem_object_put(obj);
	return 0;
}

int impact_ioctl_gem_mmap_offset(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_impact_gem_mmap_offset *args = data;
	struct drm_gem_object *obj;
	int ret;

	impact_mtrace_mark("ioctl gem_mmap_offset");
	if (args->pad)
		return -EINVAL;
	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;
	if (impact_bo_is_board(obj)) {
		ret = -EINVAL;
		goto out;
	}
	ret = drm_gem_create_mmap_offset(obj);
	if (!ret)
		args->offset = drm_vma_node_offset_addr(&obj->vma_node);
out:
	drm_gem_object_put(obj);
	return ret;
}

/* Freed ranges return to the allocator once the submissions that read them retired */
static void impact_tex_reclaim(struct impact_device *p, bool all)
{
	struct impact_tex *t, *tmp;

	list_for_each_entry_safe(t, tmp, &p->tex_deferred, link) {
		if (!all && !impact_seq_retired(p, t->tag))
			continue;
		list_del(&t->link);
		drm_mm_remove_node(&t->node);
		kfree(t);
	}
}

/* the allocator outlives remove: files closed later free their nodes into it */
static void impact_tex_mm_release(struct drm_device *drm, void *arg)
{
	struct impact_device *p = arg;

	drm_mm_takedown(&p->tex_mm);
}

void impact_tex_init(struct impact_device *p)
{
	mutex_init(&p->tex_lock);
	INIT_LIST_HEAD(&p->tex_deferred);
	p->tex_mem = tex_mem_kb ? (u32)min(tex_mem_kb, 1u << 21) * 1024 : p->tram_mb << 20;
	drm_mm_init(&p->tex_mm, 0, p->tex_mem);
	if (drmm_add_action(&p->drm, impact_tex_mm_release, p))
		drm_warn(&p->drm, "texture allocator not released at device release\n");
}

void impact_tex_fini(struct impact_device *p)
{
	mutex_lock(&p->tex_lock);
	impact_tex_reclaim(p, true);
	mutex_unlock(&p->tex_lock);
}

void impact_tex_file_close(struct impact_device *p, struct impact_file *f)
{
	u64 tag = atomic64_read(&f->last_seq);
	struct impact_tex *t, *tmp;

	mutex_lock(&p->tex_lock);
	list_for_each_entry_safe(t, tmp, &f->tex, link) {
		t->tag = tag;
		list_move_tail(&t->link, &p->tex_deferred);
	}
	impact_tex_reclaim(p, false);
	mutex_unlock(&p->tex_lock);
}

int impact_ioctl_tex_alloc(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_device *p = to_impact(drm);
	struct impact_file *f = file->driver_priv;
	struct drm_impact_tex_alloc *args = data;
	u32 align = args->align ? args->align : IMPACT_TEX_ALIGN;
	struct impact_tex *t;
	int ret;

	if (!args->size || args->pad || !is_power_of_2(align))
		return -EINVAL;
	t = kzalloc_obj(*t);
	if (!t)
		return -ENOMEM;

	mutex_lock(&p->tex_lock);
	impact_tex_reclaim(p, false);
	/* lowest fit first: client slot encodings reach low offsets only */
	ret = drm_mm_insert_node_in_range(&p->tex_mm, &t->node, args->size, align, 0,
					  0, p->tex_mem, DRM_MM_INSERT_LOW);
	/*
	 * Ranges a client freed to make room stay deferred until the board ran its
	 * submissions: wait for the newest of them, then reclaim and retry [I]
	 */
	if (ret == -ENOSPC && !list_empty(&p->tex_deferred)) {
		struct impact_tex *d;
		u64 tag = 0;

		list_for_each_entry(d, &p->tex_deferred, link)
			tag = max(tag, d->tag);
		mutex_unlock(&p->tex_lock);
		impact_fence_wait(p, tag, NSEC_PER_SEC, false);
		mutex_lock(&p->tex_lock);
		impact_tex_reclaim(p, false);
		ret = drm_mm_insert_node_in_range(&p->tex_mm, &t->node, args->size, align, 0,
						  0, p->tex_mem, DRM_MM_INSERT_LOW);
	}
	if (ret) {
		struct impact_tex *d;
		u64 own = 0, def = 0, tag = U64_MAX;
		unsigned int ndef = 0;

		list_for_each_entry(d, &f->tex, link)
			own += d->node.size;
		list_for_each_entry(d, &p->tex_deferred, link) {
			def += d->node.size;
			tag = min(tag, d->tag);
			ndef++;
		}
		drm_dbg_driver(drm, "TEX_ALLOC %u failed: %u bytes, this file %llu, deferred %u / %llu (oldest seq %llu, retired %llu)\n",
			       args->size, p->tex_mem, own, ndef, def, tag, p->seq_retired);
	}
	if (!ret)
		list_add_tail(&t->link, &f->tex);
	mutex_unlock(&p->tex_lock);
	if (ret) {
		kfree(t);
		return ret;
	}
	args->offset = t->node.start;
	return 0;
}

int impact_ioctl_tex_free(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_device *p = to_impact(drm);
	struct impact_file *f = file->driver_priv;
	struct drm_impact_tex_free *args = data;
	struct impact_tex *t;
	int ret = -ENOENT;

	if (args->pad)
		return -EINVAL;
	mutex_lock(&p->tex_lock);
	list_for_each_entry(t, &f->tex, link) {
		if (t->node.start != args->offset)
			continue;
		t->tag = atomic64_read(&f->last_seq);
		list_move_tail(&t->link, &p->tex_deferred);
		ret = 0;
		break;
	}
	impact_tex_reclaim(p, false);
	mutex_unlock(&p->tex_lock);
	return ret;
}
