// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT command lists: runs of GE immediate token packets validated
 * once and kept as final segments in the command pool's list zone (after
 * the cmd_dma ring), executed by 0x00080c08 as libGLcore's display lists
 * (3D reference §5.11).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/log2.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

#include <drm/drm_file.h>
#include <drm/drm_print.h>

#include "impact_drv.h"

#define IMP_HQ_DL_EXEC		0x00080c08u
#define IMP_HQ_DL_LAST		0x00083904u

struct impact_list_seg {
	struct drm_mm_node node;
	u32 len;		/* words incl. header and filler */
};

struct impact_list {
	u32 nseg;
	struct impact_list_seg seg[];
};

/* one final segment as impact_ring_exec builds it, in a power-of-two block of its size */
static int impact_list_seg_put(struct impact_device *p, struct impact_list_seg *sg,
			       const u32 *w, u32 n)
{
	u32 len = 2 + n + (n < 30 ? 30 - n : 0), blk = roundup_pow_of_two(len) * 4, i;
	u32 *d;
	int ret;

	ret = drm_mm_insert_node_generic(&p->list_mm, &sg->node, blk, blk, 0, DRM_MM_INSERT_BEST);
	if (ret)
		return ret;
	d = p->ring + sg->node.start / 4;
	d[0] = IMP_HQ_DL_LAST;
	d[1] = 0;
	memcpy(d + 2, w, n * sizeof(u32));
	for (i = 2 + n; i < len; i++)
		d[i] = IMP_HQ_DMA_READY;
	impact_ring_flush(p, sg->node.start, len * sizeof(u32));
	sg->len = len;
	return 0;
}

static void impact_list_free(struct impact_device *p, struct impact_list *l)
{
	u32 i;

	for (i = 0; i < l->nseg; i++)
		if (drm_mm_node_allocated(&l->seg[i].node))
			drm_mm_remove_node(&l->seg[i].node);
	kfree(l);
}

/* segment ends at packet boundaries, at most IMPACT_SEG_MAX words */
static u32 impact_list_segments(const u32 *w, u32 n, u32 *ends, u32 max)
{
	u32 i = 0, start = 0, nseg = 0;

	while (i < n) {
		u32 k = 1 + DIV_ROUND_UP(IMP_HDR_BYTES(w[i]), 4);

		if (!impact_packet_poolable(w[i]) || k > IMPACT_SEG_MAX || i + k > n)
			return 0;
		if (i + k - start > IMPACT_SEG_MAX) {
			if (nseg == max)
				return 0;
			ends[nseg++] = i;
			start = i;
		}
		i += k;
	}
	if (nseg == max)
		return 0;
	ends[nseg++] = n;
	return nseg;
}

int impact_ioctl_list_create(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_device *p = to_impact(drm);
	struct impact_file *f = file->driver_priv;
	struct drm_impact_list_create *args = data;
	struct impact_list *l;
	u32 *w, *ends, nseg, i, start = 0, id;
	int ret;

	if (!p->list_size || !args->ndw || args->ndw > IMPACT_LIST_MAX_DW)
		return -EINVAL;
	w = kvmalloc_array(args->ndw, sizeof(u32), GFP_KERNEL);
	ends = kvmalloc_array(args->ndw / IMPACT_SEG_MAX + 2, sizeof(u32), GFP_KERNEL);
	if (!w || !ends) {
		ret = -ENOMEM;
		goto out;
	}
	if (copy_from_user(w, u64_to_user_ptr(args->words), args->ndw * sizeof(u32))) {
		ret = -EFAULT;
		goto out;
	}
	nseg = impact_list_segments(w, args->ndw, ends, args->ndw / IMPACT_SEG_MAX + 2);
	if (!nseg) {
		ret = -EINVAL;
		goto out;
	}
	l = kzalloc(struct_size(l, seg, nseg), GFP_KERNEL);
	if (!l) {
		ret = -ENOMEM;
		goto out;
	}
	impact_hw_lock(p);
	for (i = 0, ret = 0; i < nseg && !ret; start = ends[i++]) {
		l->nseg = i + 1;
		ret = impact_list_seg_put(p, &l->seg[i], w + start, ends[i] - start);
	}
	impact_hw_unlock(p);
	if (!ret)
		ret = xa_alloc(&f->lists, &id, l, xa_limit_32b, GFP_KERNEL);
	if (ret) {
		impact_hw_lock(p);
		impact_list_free(p, l);
		impact_hw_unlock(p);
		ret = ret == -EBUSY ? -ENOSPC : ret;
		goto out;
	}
	args->handle = id;
out:
	kvfree(ends);
	kvfree(w);
	return ret;
}

/* the board read the list (pool barrier) before its blocks are reused; hw_lock held */
static void impact_list_release(struct impact_device *p, struct impact_list *l)
{
	if (!p->hung && !p->board_dead)
		impact_ring_sync(p);
	impact_list_free(p, l);
}

int impact_ioctl_list_destroy(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_device *p = to_impact(drm);
	struct impact_file *f = file->driver_priv;
	struct drm_impact_list_destroy *args = data;
	struct impact_list *l;

	if (args->pad)
		return -EINVAL;
	l = xa_erase(&f->lists, args->handle);
	if (!l)
		return -ENOENT;
	impact_hw_lock(p);
	impact_list_release(p, l);
	impact_hw_unlock(p);
	return 0;
}

/* a stream's exec packet: the list's segments into the FIFO; hw_lock held */
int impact_list_exec(struct impact_device *p, struct impact_file *f, u32 handle)
{
	struct impact_list *l = xa_load(&f->lists, handle);
	u32 i;
	int ret;

	if (!l)
		return -ENOENT;
	ret = impact_ring_attach(p);
	for (i = 0; i < l->nseg && !ret; i++) {
		ret = impact_wait_fifo(p, 4);
		if (ret)
			break;
		impact_fifo_w32(p, 0, IMP_HQ_DL_EXEC);
		impact_fifo_w32(p, 0, l->seg[i].node.start);
		impact_fifo_w32(p, 0, l->seg[i].len);
		impact_ring_mark(p, l->seg[i].len - 2);
	}
	return ret;
}

void impact_list_file_close(struct impact_device *p, struct impact_file *f)
{
	struct impact_list *l;
	unsigned long id;

	impact_hw_lock(p);
	xa_for_each(&f->lists, id, l)
		impact_list_release(p, l);
	impact_hw_unlock(p);
	xa_destroy(&f->lists);
}
