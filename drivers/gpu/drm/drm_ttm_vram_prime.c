// SPDX-License-Identifier: GPL-2.0
/*
 * PRIME export of TTM video memory buffer objects, for render-only devices
 * drawing into another card's frame buffer (PowerVR PCX): the importer gets
 * the buffer's range of the PCI BAR mapped for its own device with
 * dma_map_resource(), the buffer stays pinned in video memory while
 * attached.  The exporter's TTM_PL_VRAM manager must be a range manager
 * (one contiguous node per resource) whose io_mem_reserve returns the BAR
 * address in bus.offset; the reservation object is shared for implicit
 * sync.  The exporter's submissions wait for foreign fences synchronously
 * (drm_ttm_vram_prime_foreign_fence()) or are queued until they signal
 * (drm_ttm_vram_prime_queue).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/dma-buf.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/dma-resv.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_ttm_helper.h>
#include <drm/drm_prime.h>
#include <drm/drm_ttm_vram_prime.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>
#include <drm/ttm/ttm_resource.h>

static const struct dma_buf_ops drm_ttm_vram_prime_ops;

static struct ttm_buffer_object *vram_prime_bo(struct dma_buf *dma_buf)
{
	return drm_gem_ttm_of_gem((struct drm_gem_object *)dma_buf->priv);
}

/* Pinned in video memory while attached: the importer holds bus addresses */
static int vram_prime_attach(struct dma_buf *dma_buf,
			     struct dma_buf_attachment *attach)
{
	static const struct ttm_place vram = { .mem_type = TTM_PL_VRAM };
	struct ttm_placement placement = { .num_placement = 1, .placement = &vram };
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct ttm_buffer_object *tbo = vram_prime_bo(dma_buf);
	int ret;

	ret = ttm_bo_reserve(tbo, true, false, NULL);
	if (ret)
		return ret;
	ret = ttm_bo_validate(tbo, &placement, &ctx);
	if (!ret)
		ttm_bo_pin(tbo);
	ttm_bo_unreserve(tbo);
	return ret;
}

static void vram_prime_detach(struct dma_buf *dma_buf,
			      struct dma_buf_attachment *attach)
{
	struct ttm_buffer_object *tbo = vram_prime_bo(dma_buf);

	ttm_bo_reserve(tbo, false, false, NULL);
	ttm_bo_unpin(tbo);
	ttm_bo_unreserve(tbo);
}

/* CPU physical address of the buffer in the frame buffer BAR */
static int vram_prime_bus(struct ttm_buffer_object *tbo, phys_addr_t *bus)
{
	struct ttm_resource *res = tbo->resource;
	int ret;

	if (!res || res->mem_type != TTM_PL_VRAM || !tbo->pin_count)
		return -EINVAL;
	if (!res->bus.offset && !res->bus.addr && tbo->bdev->funcs->io_mem_reserve) {
		ret = tbo->bdev->funcs->io_mem_reserve(tbo->bdev, res);
		if (ret)
			return ret;
	}
	if (!res->bus.is_iomem || !res->bus.offset)
		return -EINVAL;
	*bus = res->bus.offset;
	return 0;
}

/* One dma_map_resource() range, split at the importer's segment size */
static struct sg_table *vram_prime_map(struct dma_buf_attachment *attach,
				       enum dma_data_direction dir)
{
	struct ttm_buffer_object *tbo = vram_prime_bo(attach->dmabuf);
	struct device *dev = attach->dev;
	size_t size = tbo->base.size;
	size_t seg, off = 0;
	struct scatterlist *sg;
	struct sg_table *sgt;
	phys_addr_t bus;
	dma_addr_t dma;
	unsigned int i;
	int ret;

	dma_resv_assert_held(tbo->base.resv);
	ret = vram_prime_bus(tbo, &bus);
	if (ret)
		return ERR_PTR(ret);

	dma = dma_map_resource(dev, bus, size, dir, DMA_ATTR_SKIP_CPU_SYNC);
	if (dma_mapping_error(dev, dma))
		return ERR_PTR(-EIO);
	if ((u64)dma + size - 1 > dma_get_mask(dev)) {
		ret = -EINVAL;
		goto err_unmap;
	}

	seg = max_t(size_t, dma_get_max_seg_size(dev) & PAGE_MASK, PAGE_SIZE);
	sgt = kmalloc_obj(*sgt);
	if (!sgt) {
		ret = -ENOMEM;
		goto err_unmap;
	}
	ret = sg_alloc_table(sgt, DIV_ROUND_UP(size, seg), GFP_KERNEL);
	if (ret)
		goto err_free;

	for_each_sgtable_sg(sgt, sg, i) {
		size_t len = min(size - off, seg);

		sg_set_page(sg, NULL, len, 0);
		sg_dma_address(sg) = dma + off;
		sg_dma_len(sg) = len;
		off += len;
	}
	return sgt;

err_free:
	kfree(sgt);
err_unmap:
	dma_unmap_resource(dev, dma, size, dir, DMA_ATTR_SKIP_CPU_SYNC);
	return ERR_PTR(ret);
}

static void vram_prime_unmap(struct dma_buf_attachment *attach,
			     struct sg_table *sgt, enum dma_data_direction dir)
{
	dma_unmap_resource(attach->dev, sg_dma_address(sgt->sgl),
			   attach->dmabuf->size, dir, DMA_ATTR_SKIP_CPU_SYNC);
	sg_free_table(sgt);
	kfree(sgt);
}

/* mmap goes through the TTM fault handler: the BAR with the bo's caching */
static const struct dma_buf_ops drm_ttm_vram_prime_ops = {
	.attach = vram_prime_attach,
	.detach = vram_prime_detach,
	.map_dma_buf = vram_prime_map,
	.unmap_dma_buf = vram_prime_unmap,
	.release = drm_gem_dmabuf_release,
	.mmap = drm_gem_dmabuf_mmap,
};

/* &drm_gem_object_funcs.export of buffers that may live in video memory */
struct dma_buf *drm_ttm_vram_prime_export(struct drm_gem_object *obj, int flags)
{
	struct drm_device *dev = obj->dev;
	struct dma_buf_export_info exp_info = {
		.exp_name = dev->driver->name,
		.owner = dev->driver->fops->owner,
		.ops = &drm_ttm_vram_prime_ops,
		.size = obj->size,
		.flags = flags,
		.priv = obj,
		.resv = obj->resv,
	};

	return drm_gem_dmabuf_export(dev, &exp_info);
}
EXPORT_SYMBOL(drm_ttm_vram_prime_export);

/* &drm_driver.gem_prime_import: own buffers only */
struct drm_gem_object *drm_ttm_vram_prime_import(struct drm_device *dev,
						 struct dma_buf *dma_buf)
{
	struct drm_gem_object *obj = dma_buf->priv;

	if (dma_buf->ops != &drm_ttm_vram_prime_ops || obj->dev != dev)
		return ERR_PTR(-EOPNOTSUPP);
	drm_gem_object_get(obj);
	return obj;
}
EXPORT_SYMBOL(drm_ttm_vram_prime_import);

/*
 * First unsignaled fence of another context (an importer's render) the
 * access has to wait for, referenced, or NULL.  Called with the reservation
 * held; the caller drops its locks before it waits, so the exporter's own
 * fence signalling and lockup recovery never wait for the importer.
 */
struct dma_fence *drm_ttm_vram_prime_foreign_fence(struct drm_gem_object *obj,
						   u64 context, bool write)
{
	struct dma_resv_iter cursor;
	struct dma_fence *fence;

	dma_resv_assert_held(obj->resv);
	dma_resv_for_each_fence(&cursor, obj->resv, dma_resv_usage_rw(write), fence) {
		if (fence->context != context && !dma_fence_is_signaled(fence))
			return dma_fence_get(fence);
	}
	return NULL;
}
EXPORT_SYMBOL(drm_ttm_vram_prime_foreign_fence);

/* ================================================================
 * Queue of submissions waiting for an importer's fences
 */

static unsigned int dep_timeout_ms = 10000;
module_param(dep_timeout_ms, uint, 0644);
MODULE_PARM_DESC(dep_timeout_ms, "Wait for a foreign fence before a queued submission fails (default 10000)");

/* Outlives queue and job in reservation objects, hence the inline lock */
struct drm_ttm_vram_prime_fence {
	struct dma_fence base;
	spinlock_t lock;
	struct dma_fence_cb cb;
};

struct drm_ttm_vram_prime_queue {
	const struct drm_ttm_vram_prime_queue_ops *ops;
	struct workqueue_struct *wq;
	struct work_struct work;
	struct delayed_work timeout_work;
	spinlock_t lock;
	struct list_head jobs;
	atomic_t pending;		/* pushed and not yet run */
	wait_queue_head_t idle;
	u64 context;
	u64 seqno;
	struct dma_fence *last;		/* fence of the previous job */
	bool dead;
};

static const char *vram_prime_fence_name(struct dma_fence *f)
{
	return "drm_ttm_vram_prime";
}

static const struct dma_fence_ops vram_prime_fence_ops = {
	.get_driver_name = vram_prime_fence_name,
	.get_timeline_name = vram_prime_fence_name,
};

static void vram_prime_fence_cb(struct dma_fence *after, struct dma_fence_cb *cb)
{
	struct drm_ttm_vram_prime_fence *f =
		container_of(cb, struct drm_ttm_vram_prime_fence, cb);

	if (after->error && !f->base.error)
		dma_fence_set_error(&f->base, after->error);
	dma_fence_signal(&f->base);
	dma_fence_put(&f->base);
}

/* Signals f with error once @after signalled, at once without @after */
static void vram_prime_fence_chain(struct drm_ttm_vram_prime_fence *f,
				   struct dma_fence *after, int error)
{
	if (error)
		dma_fence_set_error(&f->base, error);
	if (after) {
		dma_fence_get(&f->base);
		if (!dma_fence_add_callback(after, &f->cb, vram_prime_fence_cb))
			return;
		dma_fence_put(&f->base);
		if (after->error && !error)
			dma_fence_set_error(&f->base, after->error);
	}
	dma_fence_signal(&f->base);
}

static void vram_prime_dep_cb(struct dma_fence *dep, struct dma_fence_cb *cb)
{
	struct drm_ttm_vram_prime_job *job =
		container_of(cb, struct drm_ttm_vram_prime_job, cb);

	queue_work(job->queue->wq, &job->queue->work);
}

/* Next unsignaled dependency armed (false), or all done / failed (true) */
static bool vram_prime_deps_ready(struct drm_ttm_vram_prime_job *job, int *error)
{
	struct drm_ttm_vram_prime_queue *q = job->queue;

	while (job->next_dep < job->nr_deps) {
		struct dma_fence *dep = job->deps[job->next_dep];

		if (job->cb_armed) {
			job->cb_armed = false;
			if (!dma_fence_remove_callback(dep, &job->cb)) {
				job->next_dep++;
				continue;
			}
		}
		if (dma_fence_is_signaled(dep)) {
			job->next_dep++;
			continue;
		}
		if (READ_ONCE(q->dead)) {
			*error = -ENODEV;
			return true;
		}
		if (time_after_eq(jiffies, job->deadline)) {
			pr_warn("drm_ttm_vram_prime: fence %llu:%llu not signalled in %u ms, submission dropped\n",
				dep->context, dep->seqno, dep_timeout_ms);
			*error = -ETIMEDOUT;
			return true;
		}
		if (!dma_fence_add_callback(dep, &job->cb, vram_prime_dep_cb)) {
			job->cb_armed = true;
			mod_delayed_work(system_wq, &q->timeout_work, job->deadline - jiffies);
			return false;
		}
		job->next_dep++;
	}
	return true;
}

static void vram_prime_job_put_deps(struct drm_ttm_vram_prime_job *job)
{
	unsigned int i;

	for (i = 0; i < job->nr_deps; i++)
		dma_fence_put(job->deps[i]);
	kfree(job->deps);
	job->deps = NULL;
	job->nr_deps = 0;
}

/* Jobs run in push order: a later one waits behind an unready head */
static void vram_prime_queue_work(struct work_struct *work)
{
	struct drm_ttm_vram_prime_queue *q =
		container_of(work, struct drm_ttm_vram_prime_queue, work);
	struct drm_ttm_vram_prime_job *job;
	struct drm_ttm_vram_prime_fence *f;
	struct dma_fence *hw;
	int error;

	for (;;) {
		spin_lock(&q->lock);
		job = list_first_entry_or_null(&q->jobs, struct drm_ttm_vram_prime_job, node);
		spin_unlock(&q->lock);
		if (!job)
			return;
		error = 0;
		if (!vram_prime_deps_ready(job, &error))
			return;
		spin_lock(&q->lock);
		list_del(&job->node);
		spin_unlock(&q->lock);

		hw = NULL;
		if (!error && READ_ONCE(q->dead))
			error = -ENODEV;
		if (!error)
			error = q->ops->run(job, &hw);

		/* in order: after the hardware, else after the previous job */
		f = job->fence;
		vram_prime_fence_chain(f, hw ?: q->last, error);
		dma_fence_put(hw);
		dma_fence_put(q->last);
		q->last = &f->base;

		vram_prime_job_put_deps(job);
		q->ops->free(job);
		atomic_dec(&q->pending);
		wake_up_all(&q->idle);
	}
}

static void vram_prime_queue_timeout(struct work_struct *work)
{
	struct drm_ttm_vram_prime_queue *q =
		container_of(to_delayed_work(work), struct drm_ttm_vram_prime_queue,
			     timeout_work);

	queue_work(q->wq, &q->work);
}

struct drm_ttm_vram_prime_queue *
drm_ttm_vram_prime_queue_create(const char *name,
				const struct drm_ttm_vram_prime_queue_ops *ops)
{
	struct drm_ttm_vram_prime_queue *q;

	q = kzalloc_obj(*q);
	if (!q)
		return ERR_PTR(-ENOMEM);
	q->wq = alloc_ordered_workqueue("%s-prime", 0, name);
	if (!q->wq) {
		kfree(q);
		return ERR_PTR(-ENOMEM);
	}
	q->ops = ops;
	INIT_WORK(&q->work, vram_prime_queue_work);
	INIT_DELAYED_WORK(&q->timeout_work, vram_prime_queue_timeout);
	spin_lock_init(&q->lock);
	INIT_LIST_HEAD(&q->jobs);
	atomic_set(&q->pending, 0);
	init_waitqueue_head(&q->idle);
	q->context = dma_fence_context_alloc(1);
	return q;
}
EXPORT_SYMBOL(drm_ttm_vram_prime_queue_create);

/* Jobs still waiting fail with -ENODEV; run() must not block on the device */
void drm_ttm_vram_prime_queue_destroy(struct drm_ttm_vram_prime_queue *q)
{
	if (IS_ERR_OR_NULL(q))
		return;
	WRITE_ONCE(q->dead, true);
	queue_work(q->wq, &q->work);
	flush_workqueue(q->wq);
	cancel_delayed_work_sync(&q->timeout_work);
	destroy_workqueue(q->wq);
	dma_fence_put(q->last);
	kfree(q);
}
EXPORT_SYMBOL(drm_ttm_vram_prime_queue_destroy);

/* Under the exporter's submission lock: later submissions queue as well */
bool drm_ttm_vram_prime_queue_busy(struct drm_ttm_vram_prime_queue *q)
{
	return atomic_read(&q->pending) != 0;
}
EXPORT_SYMBOL(drm_ttm_vram_prime_queue_busy);

/* All pushed jobs handed to the hardware (or failed) */
int drm_ttm_vram_prime_queue_wait_idle(struct drm_ttm_vram_prime_queue *q)
{
	return wait_event_interruptible(q->idle, !atomic_read(&q->pending));
}
EXPORT_SYMBOL(drm_ttm_vram_prime_queue_wait_idle);

int drm_ttm_vram_prime_job_init(struct drm_ttm_vram_prime_queue *q,
				struct drm_ttm_vram_prime_job *job)
{
	memset(job, 0, sizeof(*job));
	job->queue = q;
	INIT_LIST_HEAD(&job->node);
	job->fence = kzalloc_obj(*job->fence);
	return job->fence ? 0 : -ENOMEM;
}
EXPORT_SYMBOL(drm_ttm_vram_prime_job_init);

/*
 * Unsignaled fences of other contexts than the exporter's own (@context)
 * and the queue's: any usage for writes, writers for reads.  With the
 * reservation held.
 */
int drm_ttm_vram_prime_job_add_deps(struct drm_ttm_vram_prime_job *job,
				    struct drm_gem_object *obj, u64 context,
				    bool write)
{
	struct dma_resv_iter cursor;
	struct dma_fence *fence, **deps;
	unsigned int i;

	dma_resv_assert_held(obj->resv);
	dma_resv_for_each_fence(&cursor, obj->resv, dma_resv_usage_rw(write), fence) {
		if (fence->context == context || fence->context == job->queue->context ||
		    dma_fence_is_signaled(fence))
			continue;
		for (i = 0; i < job->nr_deps && job->deps[i] != fence; i++)
			;
		if (i < job->nr_deps)
			continue;
		if (job->nr_deps == job->max_deps) {
			deps = krealloc_array(job->deps, max(2 * job->max_deps, 4u),
					      sizeof(*deps), GFP_KERNEL);
			if (!deps)
				return -ENOMEM;
			job->deps = deps;
			job->max_deps = max(2 * job->max_deps, 4u);
		}
		job->deps[job->nr_deps++] = dma_fence_get(fence);
	}
	return 0;
}
EXPORT_SYMBOL(drm_ttm_vram_prime_job_add_deps);

/* An unsignaled fence the job would wait for, without allocating */
bool drm_ttm_vram_prime_queue_waits(struct drm_ttm_vram_prime_queue *q,
				    struct drm_gem_object *obj, u64 context,
				    bool write)
{
	struct dma_resv_iter cursor;
	struct dma_fence *fence;

	dma_resv_assert_held(obj->resv);
	dma_resv_for_each_fence(&cursor, obj->resv, dma_resv_usage_rw(write), fence) {
		if (fence->context != context && fence->context != q->context &&
		    !dma_fence_is_signaled(fence))
			return true;
	}
	return false;
}
EXPORT_SYMBOL(drm_ttm_vram_prime_queue_waits);

/* A job not pushed */
void drm_ttm_vram_prime_job_cleanup(struct drm_ttm_vram_prime_job *job)
{
	vram_prime_job_put_deps(job);
	kfree(job->fence);
	job->fence = NULL;
}
EXPORT_SYMBOL(drm_ttm_vram_prime_job_cleanup);

/*
 * Queues the job under the exporter's submission lock; returns its fence
 * for the reservation objects of the job's buffers (the queue keeps the
 * reference).  The job belongs to the queue from here on.
 */
struct dma_fence *drm_ttm_vram_prime_job_push(struct drm_ttm_vram_prime_job *job)
{
	struct drm_ttm_vram_prime_queue *q = job->queue;
	struct drm_ttm_vram_prime_fence *f = job->fence;
	bool head;

	spin_lock_init(&f->lock);
	job->deadline = jiffies + msecs_to_jiffies(dep_timeout_ms);
	spin_lock(&q->lock);
	dma_fence_init(&f->base, &vram_prime_fence_ops, &f->lock, q->context, ++q->seqno);
	head = list_empty(&q->jobs);
	list_add_tail(&job->node, &q->jobs);
	atomic_inc(&q->pending);
	spin_unlock(&q->lock);
	/* behind a queued job the worker gets here by itself */
	if (head)
		queue_work(q->wq, &q->work);
	return &f->base;
}
EXPORT_SYMBOL(drm_ttm_vram_prime_job_push);

MODULE_DESCRIPTION("DRM PRIME export of TTM video memory");
MODULE_AUTHOR("René Rebe <rene@exactco.de>");
MODULE_LICENSE("GPL");
