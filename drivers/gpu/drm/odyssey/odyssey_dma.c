// SPDX-License-Identifier: GPL-2.0-only
/*
 * SGI VPro (Odyssey): pixel DMA between host memory and board memory with
 * the 0x80-byte descriptors of odsyDMAOp (3D §6, §6a, X ref TrueColor; T),
 * submitted on the kernel port and completed by a host write region token.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/dma-mapping.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>

#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_print.h>
#include <drm/odyssey_drm.h>

#include "odyssey_drv.h"

struct odsy_host {
	struct sg_table *sgt;		/* or one contiguous bus range */
	dma_addr_t bus;
	u64 size;
	/* walk cursor: the sg entry holding the current row, monotonic */
	struct scatterlist *cur;
	u64 cur_pos;
	unsigned int cur_left;
};

#define ODSY_MAX_DESC	4096	/* descriptors per transfer */

/* pack(x) of odsy_DmaRegion_DoTransfer: 17 low bits, 7 high bits << 6 (S + T) */
static u32 odsy_pack(u64 x)
{
	return (x & 0x1ffff) | ((x & 0xfe0000) << 6);
}

static void host_seek(struct odsy_host *h, u64 start)
{
	if (!h->cur || start < h->cur_pos) {
		h->cur = h->sgt->sgl;
		h->cur_pos = 0;
		h->cur_left = h->sgt->nents;
	}
	while (h->cur_left && h->cur_pos + sg_dma_len(h->cur) <= start) {
		h->cur_pos += sg_dma_len(h->cur);
		h->cur = sg_next(h->cur);
		h->cur_left--;
	}
}

static int host_span(dma_addr_t a, dma_addr_t e, __be32 *out, int n, int max)
{
	while (a < e) {
		u64 len = min_t(u64, e - a, ODSY_SPAN_MAX - (a & (ODSY_SPAN_MAX - 1)));

		if (n == max)
			return -E2BIG;
		if (out) {
			out[2 * n] = cpu_to_be32(a >> 16);
			out[2 * n + 1] = cpu_to_be32((a & 0xffff) << 16 | len);
		}
		n++;
		a += len;
	}
	return n;
}

/*
 * Page entries for host bytes [start, end): phys >> 16, (phys & 0xffff) << 16
 * | length (generatePageTable, S + T), split at 16 KiB boundaries; returns
 * the count, or -E2BIG above max.  The sg walk starts at the cursor.
 */
static int host_entries(struct odsy_host *h, u64 start, u64 end, __be32 *out, int max)
{
	struct scatterlist *sg;
	unsigned int left;
	u64 pos;
	int n = 0;

	if (end > h->size || start >= end)
		return -EINVAL;
	if (!h->sgt)
		return host_span(h->bus + start, h->bus + end, out, 0, max);
	host_seek(h, start);
	for (sg = h->cur, pos = h->cur_pos, left = h->cur_left; left && pos < end;
	     pos += sg_dma_len(sg), sg = sg_next(sg), left--) {
		u64 s0 = pos, s1 = pos + sg_dma_len(sg);

		n = host_span(sg_dma_address(sg) + (max(start, s0) - s0),
			      sg_dma_address(sg) + (min(end, s1) - s0), out, n, max);
		if (n < 0)
			return n;
	}
	return pos < end ? -EINVAL : n;
}

/* bytes per host pixel of a direction word: bits 23..16 class (3D §6a, I) */
static u32 dir_cpp(u32 dir)
{
	switch ((dir >> 16) & 0xff) {
	case 1: return 4;
	case 7: return 3;
	case 5: return 1;
	case 0: return 2;
	case 2: return 8;
	}
	return 0;
}

/*
 * Rows per descriptor as far as the page list holds (at most 11 entries);
 * the descriptor words: board address, start row << 16 | x, board pitch / 16,
 * rows << 16 | width, format, 0, host pitch, direction, page list.
 */
static int odsy_dma_build(const struct odsy_xfer_desc *d, struct odsy_host *h,
			  u64 off, __be32 *desc, u32 *ndesc)
{
	u32 rowbytes = d->width * dir_cpp(d->dir), r0 = 0, n = 0;

	if (!rowbytes || d->host_pitch < rowbytes)
		return -EINVAL;
	h->cur = NULL;
	while (r0 < d->height) {
		u64 s = off + (u64)r0 * d->host_pitch;
		u32 rows = 1;
		__be32 *p;
		int ne;

		ne = host_entries(h, s, s + rowbytes, NULL, ODSY_DESC_PAGES);
		if (ne < 0)
			return ne;
		while (r0 + rows < d->height &&
		       host_entries(h, s, s + (u64)rows * d->host_pitch + rowbytes, NULL,
				    ODSY_DESC_PAGES) > 0)
			rows++;
		if (n == ODSY_MAX_DESC)
			return -E2BIG;
		if (desc) {
			p = desc + n * (ODSY_DESC_SIZE / 4);
			memset(p, 0, ODSY_DESC_SIZE);
			p[0] = cpu_to_be32(d->board_base);
			p[1] = cpu_to_be32((d->y + r0) << 16 | d->x);
			p[2] = cpu_to_be32(d->pitch16);
			p[3] = cpu_to_be32(rows << 16 | d->width);
			p[4] = cpu_to_be32(d->fmt);
			p[6] = cpu_to_be32(d->host_pitch);
			p[7] = cpu_to_be32(d->dir);
			host_entries(h, s, s + (u64)(rows - 1) * d->host_pitch + rowbytes, p + 8,
				     ODSY_DESC_PAGES);
		}
		n++;
		r0 += rows;
		cond_resched();
	}
	*ndesc = n;
	return 0;
}

static void odsy_dma_op_free(struct odsy_device *odsy, struct odsy_dma_op *op)
{
	if (op->desc)
		dma_free_coherent(odsy->drm.dev, op->desc_size, op->desc, op->desc_bus);
	kvfree(op->w);
	if (op->host)
		drm_gem_object_put(op->host);
	if (op->board)
		drm_gem_object_put(op->board);
	kfree(op);
}

/* passed ops go to dma_done; the work frees them outside submit_lock */
void odsy_dma_retire(struct odsy_device *odsy)
{
	struct odsy_dma_op *op, *tmp;
	bool any = false;

	lockdep_assert_held(&odsy->submit_lock);
	list_for_each_entry_safe(op, tmp, &odsy->dma_ops, node) {
		if (!odsy_fence_passed(odsy, ODSY_PORT_KERNEL, op->seq))
			break;
		list_move_tail(&op->node, &odsy->dma_done);
		any = true;
	}
	if (any)
		schedule_work(&odsy->retire_work);
}

static void odsy_retire_work(struct work_struct *work)
{
	struct odsy_device *odsy = container_of(work, struct odsy_device, retire_work);
	struct odsy_dma_op *op, *tmp;
	LIST_HEAD(done);

	mutex_lock(&odsy->submit_lock);
	odsy_dma_retire(odsy);
	list_splice_init(&odsy->dma_done, &done);
	mutex_unlock(&odsy->submit_lock);
	list_for_each_entry_safe(op, tmp, &done, node) {
		odsy_dma_op_free(odsy, op);
		cond_resched();
	}
}

/* from the Ssync interrupt and file close */
void odsy_dma_kick(struct odsy_device *odsy)
{
	schedule_work(&odsy->retire_work);
}

void odsy_dma_init(struct odsy_device *odsy)
{
	INIT_LIST_HEAD(&odsy->dma_ops);
	INIT_LIST_HEAD(&odsy->dma_done);
	INIT_WORK(&odsy->retire_work, odsy_retire_work);
}

/* at removal: what has not passed in a second is freed anyway (board stopped) */
void odsy_dma_fini(struct odsy_device *odsy)
{
	struct odsy_dma_op *op, *tmp;
	LIST_HEAD(all);

	cancel_work_sync(&odsy->retire_work);
	mutex_lock(&odsy->submit_lock);
	list_for_each_entry(op, &odsy->dma_ops, node)
		if (op->seq != U64_MAX &&
		    odsy_fence_wait_kernel(odsy, ODSY_PORT_KERNEL, op->seq, NSEC_PER_SEC))
			break;
	list_splice_init(&odsy->dma_done, &all);
	list_splice_tail_init(&odsy->dma_ops, &all);
	mutex_unlock(&odsy->submit_lock);
	list_for_each_entry_safe(op, tmp, &all, node)
		odsy_dma_op_free(odsy, op);
}

/*
 * Descriptors and the kernel port words of one transfer, built before
 * submit_lock is taken: odsyDMAOp's 0x10658 0x120000, per descriptor 0x0e01
 * pack(P >> 24) pack(P) 0.
 */
static int odsy_dma_prepare(struct odsy_device *odsy, const struct odsy_xfer_desc *d,
			    struct odsy_host *h, u64 off, struct odsy_dma_op *op)
{
	u32 ndesc, i, n = 0;
	int ret;

	ret = odsy_dma_build(d, h, off, NULL, &ndesc);
	if (ret)
		return ret;
	op->desc_size = ndesc * ODSY_DESC_SIZE;
	op->desc = dma_alloc_coherent(odsy->drm.dev, op->desc_size, &op->desc_bus, GFP_KERNEL);
	op->w = kvmalloc_array(2 + 4 * ndesc, sizeof(u32), GFP_KERNEL);
	if (!op->desc || !op->w)
		return -ENOMEM;
	odsy_dma_build(d, h, off, op->desc, &ndesc);
	wmb();
	op->w[n++] = CMD_UNIT_SEL;
	op->w[n++] = 0x00120000;
	for (i = 0; i < ndesc; i++) {
		u64 p = op->desc_bus + i * ODSY_DESC_SIZE;

		op->w[n++] = CMD_DMA_ADDR;
		op->w[n++] = odsy_pack(p >> 24);
		op->w[n++] = odsy_pack(p);
		op->w[n++] = 0;
	}
	op->nw = n;
	return 0;
}

/*
 * The prepared words on the kernel port after the user port work before
 * (port order unknown), the +0x101c flags clear 0x800 after the unit
 * select, then the token.  A failure after the first word leaves the board
 * possibly fetching the descriptors: the board is stopped and the op kept.
 */
static int odsy_dma_queue(struct odsy_device *odsy, struct odsy_dma_op *op)
{
	u32 i;
	int ret;

	lockdep_assert_held(&odsy->submit_lock);
	if (READ_ONCE(odsy->dead))
		return -EIO;
	ret = odsy_fence_wait(odsy, ODSY_PORT_USER, odsy->emitted[ODSY_PORT_USER], -1);
	if (!ret)
		ret = odsy_fence_room(odsy, ODSY_PORT_KERNEL);
	if (ret)
		return ret;
	for (i = 0; i < op->desc_size / ODSY_DESC_SIZE; i++)
		odsy_trace_mem(odsy, op->desc_bus + i * ODSY_DESC_SIZE,
			       op->desc + i * ODSY_DESC_SIZE, ODSY_DESC_SIZE);
	ret = odsy_kport_write(odsy, op->w, 2);
	if (!ret) {
		odsy_wr(odsy, ODSY_FLAGS_CLR, 0x800);
		ret = odsy_kport_write(odsy, op->w + 2, op->nw - 2);
	}
	if (!ret)
		ret = odsy_fence_emit(odsy, ODSY_PORT_KERNEL, &op->seq);
	if (ret) {
		drm_err(&odsy->drm, "DMA submission cut off (%d): board stopped\n", ret);
		WRITE_ONCE(odsy->dead, true);
		op->seq = U64_MAX;
	}
	list_add_tail(&op->node, &odsy->dma_ops);
	return ret;
}

/* contiguous host buffer (the KMS staging buffer), waits for completion */
int odsy_dma_stage_upload(struct odsy_device *odsy, const struct odsy_xfer_desc *d,
			  dma_addr_t bus, u64 *seq)
{
	struct odsy_host h = { .bus = bus, .size = odsy->stage_size };
	struct odsy_dma_op *op;
	int ret;

	*seq = 0;
	if (odsy->dma_stuck || READ_ONCE(odsy->dead))
		return -EIO;
	op = kzalloc(sizeof(*op), GFP_KERNEL);
	if (!op)
		return -ENOMEM;
	ret = odsy_dma_prepare(odsy, d, &h, bus - odsy->stage_bus, op);
	if (ret) {
		odsy_dma_op_free(odsy, op);
		return ret;
	}
	mutex_lock(&odsy->submit_lock);
	ret = odsy_dma_queue(odsy, op);
	if (!ret)
		*seq = op->seq;
	else if (op->seq != U64_MAX)
		odsy_dma_op_free(odsy, op);
	mutex_unlock(&odsy->submit_lock);
	if (ret)
		return ret;
	/* the staging buffer is reused next: no interruption */
	ret = odsy_fence_wait_kernel(odsy, ODSY_PORT_KERNEL, *seq, NSEC_PER_SEC);
	if (ret == -ETIMEDOUT) {
		odsy->dma_stuck = true;
		drm_err(&odsy->drm, "DMA completion token %llu not written (slot %04x), uploads stopped\n",
			*seq, ((u16 *)odsy->hwr)[ODSY_SLOT_KERNEL]);
	}
	return ret;
}

struct odsy_fmt {
	u32 format;
	u32 fmt[2], dir[2];	/* [ODYSSEY_XFER_TO_BOARD], [ODYSSEY_XFER_TO_HOST]; 0: not traced */
	bool screen_only;	/* GL pixel path words: the client's drawable and pixel state */
};

/*
 * 3D §6a (GL DrawPixels / ReadPixels through the pixel path, board word a
 * GL buffer code) and X ref TrueColor PutImage/GetImage (board memory).
 */
static const struct odsy_fmt odsy_fmts[] = {
	{ ODYSSEY_FMT_XBGR8888, { 0x8223305a, 0x8223305a }, { 0x3201004c, 0x3301004c }, false },
	{ ODYSSEY_FMT_RGBA8888, { 0x02643000, 0x12643042 }, { 0x7201004b, 0x73010000 }, true },
	{ ODYSSEY_FMT_BGRA8888, { 0x02643000, 0x12643022 }, { 0x72010051, 0x73010000 }, true },
	{ ODYSSEY_FMT_ABGR8888, { 0x02643000, 0x1264305a }, { 0x7201004c, 0x73010000 }, true },
	{ ODYSSEY_FMT_RGB888, { 0x02643000, 0x1264300a }, { 0x72070049, 0x73070000 }, true },
	{ ODYSSEY_FMT_L8, { 0x02643000, 0 }, { 0x72050242, 0 }, true },
	{ ODYSSEY_FMT_LA88, { 0x02643000, 0 }, { 0x72000248, 0 }, true },
	{ ODYSSEY_FMT_A8, { 0x02643000, 0 }, { 0x72050047, 0 }, true },
	{ ODYSSEY_FMT_DEPTH, { 0, 0x10443012 }, { 0, 0x73010000 }, true },
	{ ODYSSEY_FMT_STENCIL8, { 0, 0x10441000 }, { 0, 0x73050000 }, true },
};

/*
 * GL pixel path words by drawable (memory reference 2a.2, gl-drawbuffer*,
 * x-gl-drawbuffer captures; w4 bits 19..16 follow the buffer depth, I):
 * double-buffered windows and the screen at depth 32 take odsy_fmts with
 * bit 31 = logical front (T for RGBA, I for the others); the rest is only
 * what was traced, RGBA: depth 16 windows read 0x92633042 / 0x12633042,
 * single-buffered windows (depth 32) read 0x92243042 / draw 0x82243000,
 * pbuffers (cpp 8) read 0x92623042 / 0x12623042.
 */
static int odsy_gl_words(struct odsy_device *odsy, struct odsy_bo *bo, const struct odsy_fmt *f,
			 u32 dirn, bool front, u32 *fmt, u32 *dir)
{
	bool rgba = f->format == ODYSSEY_FMT_RGBA8888, rd = dirn == ODYSSEY_XFER_TO_HOST;
	u32 frontbit = front ? BIT(31) : 0;

	if (bo->screen || (bo->win && bo->win->flags & ODYSSEY_WINDOW_DOUBLE)) {
		if (odsy->scan_depth == 4) {
			if (!f->dir[dirn])
				return -EINVAL;
			*fmt = f->fmt[dirn];
			if (f->format != ODYSSEY_FMT_DEPTH && f->format != ODYSSEY_FMT_STENCIL8)
				*fmt |= frontbit;
			*dir = f->dir[dirn];
			return 0;
		}
		if (odsy->scan_depth == 3 && rgba && rd) {
			*fmt = 0x12633042 | frontbit;
			*dir = 0x73010000;
			return 0;
		}
		return -EINVAL;
	}
	if (bo->win) {
		if (odsy->scan_depth != 4 || !rgba)
			return -EINVAL;
		*fmt = rd ? 0x92243042 : 0x82243000;
		*dir = rd ? 0x73010000 : 0x7201004b;
		return 0;
	}
	if (bo->type == ODYSSEY_GEM_TYPE_COLOR && bo->cpp == 8 && rgba && rd) {
		*fmt = 0x12623042 | frontbit;
		*dir = 0x73010000;
		return 0;
	}
	return -EINVAL;
}

/* GL buffer codes of the traced DrawPixels / ReadPixels descriptors */
#define GL_DRAW_BUFFER_CODE	0x30000010
#define GL_READ_BUFFER_CODE	0x30000019
/* texture upload, host RGBA bytes -> texture memory (3D §6, T) */
#define TEX_UPLOAD_FMT		0x80013000
#define TEX_UPLOAD_DIR		0x3201004b

int odsy_ioctl_xfer(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct odsy_device *odsy = to_odsy(drm);
	struct drm_odyssey_xfer *x = data;
	struct drm_gem_object *hobj, *bobj = NULL;
	const struct odsy_fmt *f = NULL;
	struct odsy_xfer_desc d = { };
	struct odsy_host h = { };
	struct odsy_dma_op *op;
	struct odsy_bo *bo;
	u32 dirn = x->direction, i;
	bool gl_path = false, front = false;
	int ret;

	if (READ_ONCE(odsy->dead))
		return -EIO;
	if (dirn > ODYSSEY_XFER_TO_HOST || !x->width || !x->height ||
	    x->width > 0xffff || x->height > 0xffff || x->x > 0xffff || x->y > 0xffff ||
	    x->flags & ~(ODYSSEY_XFER_FLAG_WAIT | ODYSSEY_XFER_FLAG_FRONT))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(odsy_fmts); i++)
		if (odsy_fmts[i].format == x->format)
			f = &odsy_fmts[i];
	if (!f)
		return -EINVAL;

	if (x->board_handle == ODYSSEY_XFER_SCREEN_FRONT || x->board_handle == ODYSSEY_XFER_SCREEN_BACK) {
		bo = odsy->screen[x->board_handle == ODYSSEY_XFER_SCREEN_BACK];
		if (!bo)
			return -ENODEV;
		bobj = &bo->base;
		drm_gem_object_get(bobj);
	} else {
		bobj = drm_gem_object_lookup(file, x->board_handle);
		if (!bobj)
			return -ENOENT;
		if (!odsy_is_board(bobj)) {
			ret = -EINVAL;
			goto out_board;
		}
		bo = to_odsy_bo(bobj);
	}
	if (x->x + x->width > bo->width || x->y + x->height > bo->height) {
		ret = -EINVAL;
		goto out_board;
	}

	d.x = x->x;
	d.y = x->y;
	d.width = x->width;
	d.height = x->height;
	d.pitch16 = bo->pitch16;
	d.host_pitch = x->host_pitch;
	if (f->format == ODYSSEY_FMT_RGBA8888 && !bo->screen && bo->type == ODYSSEY_GEM_TYPE_TEXTURE &&
	    dirn == ODYSSEY_XFER_TO_BOARD) {
		d.board_base = bo->board_base;
		d.fmt = TEX_UPLOAD_FMT;
		d.dir = TEX_UPLOAD_DIR;
	} else if (f->screen_only) {
		/*
		 * The GL pixel path: the GL buffer code of the select emitted below;
		 * w4 bit 31 = logical front (MEM §2a.2: read 0x92643042 / 0x12643042,
		 * draw 0x82643000 / 0x02643000, traced for RGBA; I for the others).
		 */
		front = bo->screen ? bo->screen == 1 : !!(x->flags & ODYSSEY_XFER_FLAG_FRONT);
		ret = odsy_gl_words(odsy, bo, f, dirn, front, &d.fmt, &d.dir);
		if (ret)
			goto out_board;
		d.board_base = dirn == ODYSSEY_XFER_TO_BOARD ? GL_DRAW_BUFFER_CODE : GL_READ_BUFFER_CODE;
		gl_path = true;
	} else {
		/* the back buffer of the display set and windows have no traced board address */
		ret = -EINVAL;
		if (bo->screen == 2 || bo->win)
			goto out_board;
		d.board_base = bo->board_base;
		d.fmt = f->fmt[dirn];
		d.dir = f->dir[dirn];
	}

	if (bo->win) {
		ret = odsy_window_wait_swap(odsy, bo);
		if (ret)
			goto out_board;
	}
	hobj = drm_gem_object_lookup(file, x->host_handle);
	if (!hobj) {
		ret = -ENOENT;
		goto out_board;
	}
	if (odsy_is_board(hobj)) {
		ret = -EINVAL;
		goto out_host;
	}
	h.sgt = drm_gem_shmem_get_pages_sgt(to_drm_gem_shmem_obj(hobj));
	if (IS_ERR(h.sgt)) {
		ret = PTR_ERR(h.sgt);
		goto out_host;
	}
	h.size = hobj->size;
	op = kzalloc(sizeof(*op), GFP_KERNEL);
	if (!op) {
		ret = -ENOMEM;
		goto out_host;
	}
	ret = odsy_dma_prepare(odsy, &d, &h, x->host_offset, op);
	if (ret) {
		odsy_dma_op_free(odsy, op);
		goto out_host;
	}
	/* the references go with the op from here */
	op->host = hobj;
	op->board = bobj;
	dma_sync_sgtable_for_device(drm->dev, h.sgt, DMA_BIDIRECTIONAL);
	mutex_lock(&odsy->submit_lock);
	odsy_dma_retire(odsy);
	ret = 0;
	if (gl_path)
		ret = odsy_select(odsy, bo->screen ? NULL : bo, bo->screen ? NULL : bo,
				  front ? ODYSSEY_BUF_FRONT_LEFT : ODYSSEY_BUF_BACK_LEFT, false);
	if (ret) {
		mutex_unlock(&odsy->submit_lock);
		odsy_dma_op_free(odsy, op);
		return ret;
	}
	ret = odsy_dma_queue(odsy, op);
	if (!ret) {
		x->fence = op->seq << 1 | ODSY_PORT_KERNEL;
		bo->last_use[ODSY_PORT_KERNEL] = op->seq;
	} else if (op->seq != U64_MAX) {
		mutex_unlock(&odsy->submit_lock);
		odsy_dma_op_free(odsy, op);
		return ret;
	}
	mutex_unlock(&odsy->submit_lock);
	if (ret)
		return ret;
	if (x->flags & ODYSSEY_XFER_FLAG_WAIT) {
		ret = odsy_fence_wait(odsy, ODSY_PORT_KERNEL, x->fence >> 1, -1);
		if (!ret && dirn == ODYSSEY_XFER_TO_HOST)
			dma_sync_sgtable_for_cpu(drm->dev, h.sgt, DMA_BIDIRECTIONAL);
	}
	/* the references go with the op */
	return ret;

out_host:
	drm_gem_object_put(hobj);
out_board:
	drm_gem_object_put(bobj);
	return ret;
}
