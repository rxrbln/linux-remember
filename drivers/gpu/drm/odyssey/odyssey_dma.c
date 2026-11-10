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

struct odsy_ent {
	dma_addr_t a;
	u32 len;
};

/* pieces of host bytes [start, start + len): split at sg entries and 16 KiB blocks */
static int host_pieces(struct odsy_host *h, u64 start, u32 len, struct odsy_ent *out, int max)
{
	u64 end = start + len, pos = start;
	int n = 0;

	if (end > h->size || !len)
		return -EINVAL;
	if (h->sgt)
		host_seek(h, start);
	while (pos < end) {
		dma_addr_t a;
		u64 room;

		if (h->sgt) {
			while (h->cur_left && h->cur_pos + sg_dma_len(h->cur) <= pos) {
				h->cur_pos += sg_dma_len(h->cur);
				h->cur = sg_next(h->cur);
				h->cur_left--;
			}
			if (!h->cur_left)
				return -EINVAL;
			a = sg_dma_address(h->cur) + (pos - h->cur_pos);
			room = h->cur_pos + sg_dma_len(h->cur) - pos;
		} else {
			a = h->bus + pos;
			room = end - pos;
		}
		room = min_t(u64, min_t(u64, room, end - pos), ODSY_SPAN_MAX - (a & (ODSY_SPAN_MAX - 1)));
		if (n == max)
			return -E2BIG;
		out[n++] = (struct odsy_ent){ a, room };
		pos += room;
	}
	return n;
}

/*
 * Page entries of a band (generatePageTable, S + T; variants reference §4a
 * dmasplit, T): one entry per 16 KiB host block from the first transferred
 * byte in it, its length the transferred bytes only (the board skips +0x14
 * after each row); a row crossing a block continues in the next entry (I).
 */
struct odsy_band {
	struct odsy_ent e[ODSY_DESC_PAGES];
	int n;
	dma_addr_t next;	/* where the board reads next within the last entry */
};

static int band_add_row(struct odsy_host *h, struct odsy_band *b, u64 s, u32 rowbytes, u32 gap)
{
	struct odsy_ent pc[ODSY_DESC_PAGES];
	struct odsy_band t = *b;
	int np, i;

	np = host_pieces(h, s, rowbytes, pc, ODSY_DESC_PAGES);
	if (np < 0)
		return np;
	for (i = 0; i < np; i++) {
		struct odsy_ent *l = t.n ? &t.e[t.n - 1] : NULL;
		dma_addr_t want = t.next + (i == 0 ? gap : 0);

		if (l && pc[i].a == want &&
		    (pc[i].a & ~(dma_addr_t)(ODSY_SPAN_MAX - 1)) == (l->a & ~(dma_addr_t)(ODSY_SPAN_MAX - 1))) {
			l->len += pc[i].len;
		} else {
			if (t.n == ODSY_DESC_PAGES)
				return -E2BIG;
			t.e[t.n++] = pc[i];
		}
		t.next = pc[i].a + pc[i].len;
	}
	*b = t;
	return 0;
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
	case 3: return 16;
	case 4: return 12;
	case 6: return 6;
	}
	return 0;
}

/*
 * Rows per descriptor as far as the page list holds (at most 11 entries);
 * the descriptor words: board address, start row << 16 | x, board pitch / 16,
 * rows << 16 | width, format, host gap after each row, host row bytes,
 * direction, page list (texture reference §1.4, §3.5).
 */
static int odsy_dma_build_rect(const struct odsy_xfer_desc *d, struct odsy_host *h,
			       u64 off, u32 x, u32 width, __be32 *desc, u32 *ndesc)
{
	u32 rowbytes = width * dir_cpp(d->dir), r0 = 0, n = *ndesc, gap, i;

	if (!rowbytes || d->host_pitch < rowbytes)
		return -EINVAL;
	gap = d->host_pitch - rowbytes;
	h->cur = NULL;
	while (r0 < d->height) {
		struct odsy_band b = { };
		u32 rows = 0;
		__be32 *p;
		int ret;

		u32 cap = max_t(u32, 1, ODSY_BAND_BYTES / d->host_pitch);

		/* whole rows while the entries fit, at most the vendor's band */
		while (r0 + rows < d->height && rows < cap) {
			ret = band_add_row(h, &b, off + (u64)(r0 + rows) * d->host_pitch, rowbytes, gap);
			if (ret == -E2BIG && rows)
				break;
			if (ret)
				return ret;
			rows++;
		}
		if (n == ODSY_MAX_DESC)
			return -E2BIG;
		if (desc) {
			p = desc + n * (ODSY_DESC_SIZE / 4);
			memset(p, 0, ODSY_DESC_SIZE);
			p[0] = cpu_to_be32(d->board_base);
			/* GL bands: the first carries host rows 0.. and names the bottom band (TEX §3.5) */
			p[1] = cpu_to_be32((d->bottom_up ? d->y + d->height - r0 - rows : d->y + r0) << 16 | x);
			p[2] = cpu_to_be32(d->pitch16);
			p[3] = cpu_to_be32(rows << 16 | width);
			p[4] = cpu_to_be32(d->fmt);
			p[5] = cpu_to_be32(gap);
			p[6] = cpu_to_be32(rowbytes);
			p[7] = cpu_to_be32(d->dir);
			for (i = 0; i < b.n; i++) {
				p[8 + 2 * i] = cpu_to_be32(b.e[i].a >> 16);
				p[9 + 2 * i] = cpu_to_be32((b.e[i].a & 0xffff) << 16 | b.e[i].len);
			}
		}
		n++;
		r0 += rows;
		cond_resched();
	}
	*ndesc = n;
	return 0;
}

static u32 odsy_strip_step(const struct odsy_xfer_desc *d)
{
	return d->strip ? d->strip : d->width;
}

/*
 * The vendor sends some layouts as column strips (+0x14 the rest of the
 * row); strip_end[i]: descriptors up to and including strip i (or NULL).
 */
static int odsy_dma_build(const struct odsy_xfer_desc *d, struct odsy_host *h,
			  u64 off, __be32 *desc, u32 *ndesc, u32 *strip_end)
{
	u32 step = odsy_strip_step(d), x0, i = 0;
	int ret = 0;

	if ((u64)d->width * dir_cpp(d->dir) > d->host_pitch)
		return -EINVAL;
	*ndesc = 0;
	for (x0 = 0; x0 < d->width && !ret; x0 += step) {
		ret = odsy_dma_build_rect(d, h, off + (u64)x0 * dir_cpp(d->dir), d->x + x0,
					  min(step, d->width - x0), desc, ndesc);
		if (strip_end)
			strip_end[i++] = *ndesc;
	}
	return ret;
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

/* IEEE single of a small integer (rectangle corners) */
static u32 odsy_f32(u32 v)
{
	u32 e;

	if (!v)
		return 0;
	e = fls(v) - 1;
	return (127 + e) << 23 | ((e <= 23 ? v << (23 - e) : v >> (e - 23)) & 0x7fffff);
}

/* odsy_flush of odyssey_window.c: after every strip primitive (T) */
static const u32 odsy_strip_flush[] = {
	0x00010443, 0xfa, 0x00010046, 0x00010046, 0x00010019, 0x00010443, 0x96,
	0x00010046, 0x00010046, 0x00010046, 0x00010046, 0x00010443, 0xfa,
	0x00010046, 0x00010046,
};

#define ODSY_STRIP_DW	(2 + 11 + 2 + 3 + 1 + ARRAY_SIZE(odsy_strip_flush))

/*
 * Descriptors and the kernel port words of one transfer, built before
 * submit_lock is taken: odsyDMAOp's 0x10658 0x120000, per descriptor 0x0e01
 * pack(P >> 24) pack(P) 0.  Read-modify-write transfers (+0x1c bit 27:
 * column strips, host gaps) are pixel rectangle primitives on the kernel
 * port, one per column strip (odsyDMAOps 0xc0c, S; gl-pix, texture
 * uploads, T): 0x10658, rectangle 0xcf80a92f {RGBA, x0, y0, 0, x1, y1, 0}
 * with y0 at host row 0, Begin 0xa, Vertex2i 0 0, the strip's descriptors,
 * End, the flush preamble.  The vendor takes the rectangle colour from the
 * context shadow; it is 0 in the 16-byte X-window traces (gl-pix
 * 0x200023), and the data words carry these draws' fragments.  GL draws
 * through the fragment pipeline (XFER_FLAG_FRAGMENT) have colour 1.0 and
 * the raster position's z (3D §12m, T).
 */
static int odsy_dma_prepare(struct odsy_device *odsy, const struct odsy_xfer_desc *d,
			    struct odsy_host *h, u64 off, struct odsy_dma_op *op)
{
	const bool rmw = d->dir & BIT(27);
	const u32 step = odsy_strip_step(d), nstrip = rmw ? DIV_ROUND_UP(d->width, step) : 0;
	u32 ndesc, i, s, n = 0, *strip_end = NULL;
	int ret;

	if (rmw) {
		strip_end = kvmalloc_array(nstrip, sizeof(u32), GFP_KERNEL);
		if (!strip_end)
			return -ENOMEM;
	}
	ret = odsy_dma_build(d, h, off, NULL, &ndesc, NULL);
	if (ret)
		goto out;
	ret = -ENOMEM;
	op->desc_size = ndesc * ODSY_DESC_SIZE;
	op->desc = dma_alloc_coherent(odsy->drm.dev, op->desc_size, &op->desc_bus, GFP_KERNEL);
	op->w = kvmalloc_array(2 + 4 * ndesc + nstrip * ODSY_STRIP_DW, sizeof(u32), GFP_KERNEL);
	if (!op->desc || !op->w)
		goto out;
	odsy_dma_build(d, h, off, op->desc, &ndesc, strip_end);
	wmb();
	for (s = 0, i = 0; s < (rmw ? nstrip : 1); s++) {
		const u32 end = rmw ? strip_end[s] : ndesc;

		op->w[n++] = CMD_UNIT_SEL;
		op->w[n++] = 0x00120000;
		if (rmw) {
			const u32 x0 = d->x + s * step, x1 = x0 + min(step, d->width - s * step);
			const u32 ya = d->bottom_up ? d->y + d->height : d->y;
			const u32 yb = d->bottom_up ? d->y : d->y + d->height;

			const u32 c = d->fragment ? 0x3f800000 : 0, z = d->fragment ? d->rect_z : 0;

			op->w[n++] = 0xcf80a92f;
			op->w[n++] = c;
			op->w[n++] = c;
			op->w[n++] = c;
			op->w[n++] = c;
			op->w[n++] = odsy_f32(x0);
			op->w[n++] = odsy_f32(ya);
			op->w[n++] = z;
			op->w[n++] = odsy_f32(x1);
			op->w[n++] = odsy_f32(yb);
			op->w[n++] = z;
			op->w[n++] = CMD_BEGIN;
			op->w[n++] = 0xa;
			op->w[n++] = 0x8080c800;
			op->w[n++] = 0;
			op->w[n++] = 0;
		}
		for (; i < end; i++) {
			u64 p = op->desc_bus + i * ODSY_DESC_SIZE;

			op->w[n++] = CMD_DMA_ADDR;
			op->w[n++] = odsy_pack(p >> 24);
			op->w[n++] = odsy_pack(p);
			op->w[n++] = 0;
		}
		if (rmw) {
			op->w[n++] = CMD_END;
			memcpy(op->w + n, odsy_strip_flush, sizeof(odsy_strip_flush));
			n += ARRAY_SIZE(odsy_strip_flush);
		}
	}
	op->nw = n;
	ret = 0;
out:
	kvfree(strip_end);
	return ret;
}

/*
 * The prepared words on the kernel port after the user port work before
 * (port order unknown), the +0x101c flags clear 0x800 before the first
 * descriptor of every group, then the token.  A failure after the first word leaves the board
 * possibly fetching the descriptors: the board is stopped and the op kept.
 */
static int odsy_dma_queue(struct odsy_device *odsy, struct odsy_dma_op *op)
{
	u32 i, start, prev = 0;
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
	for (i = 0, start = 0; !ret && i < op->nw; i += 1 + CMD_COUNT(op->w[i])) {
		if (op->w[i] != CMD_DMA_ADDR || prev == CMD_DMA_ADDR) {
			prev = op->w[i];
			continue;
		}
		if (i > start)
			ret = odsy_kport_write(odsy, op->w + start, i - start);
		if (!ret)
			odsy_wr(odsy, ODSY_FLAGS_CLR, 0x800);
		start = i;
		prev = op->w[i];
	}
	if (!ret)
		ret = odsy_kport_write(odsy, op->w + start, op->nw - start);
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

/* contiguous host buffer from bus (size bytes, transfer at off), waits for completion */
static int odsy_dma_contig(struct odsy_device *odsy, const struct odsy_xfer_desc *d,
			   dma_addr_t bus, size_t size, u64 off, u64 *seq)
{
	struct odsy_host h = { .bus = bus, .size = size };
	struct odsy_dma_op *op;
	int ret;

	*seq = 0;
	if (odsy->dma_stuck || READ_ONCE(odsy->dead))
		return -EIO;
	op = kzalloc(sizeof(*op), GFP_KERNEL);
	if (!op)
		return -ENOMEM;
	ret = odsy_dma_prepare(odsy, d, &h, off, op);
	if (ret) {
		odsy_dma_op_free(odsy, op);
		return ret;
	}
	odsy_board_lock(odsy, NULL);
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

/* the KMS staging buffer */
int odsy_dma_stage_upload(struct odsy_device *odsy, const struct odsy_xfer_desc *d,
			  dma_addr_t bus, u64 *seq)
{
	return odsy_dma_contig(odsy, d, odsy->stage_bus, odsy->stage_size, bus - odsy->stage_bus,
			       seq);
}

/*
 * A new pool object gets zeros: the PMM's eviction restore words (MEM 1.4,
 * mm-2026-11-05 evict, T) from a zeroed host buffer, rows of 512 4-byte
 * words at board pitch 0x20, format 00013002, direction 32010000, the
 * start row counting from the object base.  Objects are 16 KiB aligned,
 * so the last row may run past the object end, not into the next one.
 */
#define ODSY_ZERO_ROW		2048
#define ODSY_ZERO_BYTES		(128 * ODSY_ZERO_ROW)

int odsy_dma_zero(struct odsy_device *odsy, struct odsy_bo *bo)
{
	const u32 rows = DIV_ROUND_UP(bo->node.size * ODSY_UNIT, ODSY_ZERO_ROW);
	struct odsy_xfer_desc d = {
		.board_base = bo->node.start, .pitch16 = ODSY_ZERO_ROW / 4 / 16,
		.width = ODSY_ZERO_ROW / 4, .fmt = 0x00013002, .dir = 0x32010000,
		.host_pitch = ODSY_ZERO_ROW,
	};
	u32 r0;
	u64 seq;
	int ret = 0;

	if (rows > 0xffff)
		return -EINVAL;
	mutex_lock(&odsy->mm_lock);
	if (!odsy->zero)
		odsy->zero = dmam_alloc_coherent(odsy->drm.dev, ODSY_ZERO_BYTES, &odsy->zero_bus,
						 GFP_KERNEL);
	mutex_unlock(&odsy->mm_lock);
	if (!odsy->zero)
		return -ENOMEM;
	for (r0 = 0; r0 < rows && !ret; r0 += ODSY_ZERO_BYTES / ODSY_ZERO_ROW) {
		d.y = r0;
		d.height = min_t(u32, rows - r0, ODSY_ZERO_BYTES / ODSY_ZERO_ROW);
		ret = odsy_dma_contig(odsy, &d, odsy->zero_bus, ODSY_ZERO_BYTES, 0, &seq);
	}
	return ret;
}

/*
 * GL pixel path layouts (texture reference §3.4, gl-pix-matrix.txt, T):
 * w4 low 16 bits, whether w4 carries the colour bit 21, the direction word
 * (+0x1c) per direction, and the 64-pixel column strips of the DMA draws.
 * w4 = source class (1 read, 0 draw) << 28 | colour bits 25, 21 | double << 22 |
 * depth code << 16 | low (§3.3, §3.4); bit 31 = front.
 */
struct odsy_layout {
	u32 format;
	u16 rd_low, dr_low;	/* 0: not available in that direction */
	bool rd_colour, dr_colour;
	u32 rd_dir, dr_dir;
	bool dr_strip;
};

static const struct odsy_layout odsy_layouts[] = {
	{ ODYSSEY_FMT_RGBA8888, 0x3042, 0x3000, true, true, 0x73010000, 0x7201004b, false },
	{ ODYSSEY_FMT_RGB888, 0x300a, 0x3000, true, true, 0x73070000, 0x72070049, false },
	{ ODYSSEY_FMT_BGRA8888, 0x3022, 0x3000, true, true, 0x73010000, 0x72010051, false },
	{ ODYSSEY_FMT_ABGR8888, 0x305a, 0x3000, true, true, 0x73010000, 0x7201004c, false },
	{ ODYSSEY_FMT_L8, 0, 0x3000, false, true, 0, 0x72050242, false },
	{ ODYSSEY_FMT_LA88, 0, 0x3000, false, true, 0, 0x72000248, false },
	{ ODYSSEY_FMT_A8, 0, 0x3000, false, true, 0, 0x72050047, false },
	{ ODYSSEY_FMT_R8, 0, 0x3000, false, true, 0, 0x72050044, false },
	{ ODYSSEY_FMT_G8, 0, 0x3000, false, true, 0, 0x72050045, false },
	{ ODYSSEY_FMT_B8, 0, 0x3000, false, true, 0, 0x72050046, false },
	{ ODYSSEY_FMT_RGBA4444, 0, 0x1000, false, true, 0, 0x7a0000cb, true },
	{ ODYSSEY_FMT_RGBA5551, 0, 0x1000, false, true, 0, 0x7a0000eb, true },
	{ ODYSSEY_FMT_BGRA4444, 0, 0x1000, false, true, 0, 0x7a0000d1, true },
	{ ODYSSEY_FMT_BGRA5551, 0, 0x1000, false, true, 0, 0x7a0000f1, true },
	{ ODYSSEY_FMT_ABGR4444, 0, 0x1000, false, true, 0, 0x7a0000cc, true },
	{ ODYSSEY_FMT_RGB332, 0, 0x1000, false, true, 0, 0x7a0500a9, true },
	{ ODYSSEY_FMT_RGBA1010102, 0, 0x3000, false, true, 0, 0x7a01010b, true },
	{ ODYSSEY_FMT_BGRA1010102, 0, 0x3000, false, true, 0, 0x7a010111, true },
	{ ODYSSEY_FMT_RGBA16, 0, 0x5000, false, true, 0, 0x7a02006b, true },
	{ ODYSSEY_FMT_RGB16, 0, 0x5000, false, true, 0, 0x7a060069, true },
	{ ODYSSEY_FMT_RGBA32, 0, 0x5000, false, true, 0, 0x7a03008b, true },
	{ ODYSSEY_FMT_RGB32, 0, 0x5000, false, true, 0, 0x7a040089, true },
	/* EyeZ24 words; stencil reads bytes, draws index << 16 words (§3.1, §3.2) */
	{ ODYSSEY_FMT_DEPTH, 0x3012, 0x3000, false, false, 0x73010000, 0x7a010080, true },
	{ ODYSSEY_FMT_STENCIL8, 0x1000, 0x1000, false, false, 0x73050000, 0x7a010080, true },
};

/*
 * Texture DMA (texture reference §1.4, §1.6; GetTexImage coverage audit
 * 5.2; T): +0x10 and +0x1c per direction, storage class and host layout,
 * 64-texel column strips where traced.
 */
struct odsy_tex_words {
	u32 dirn, tex, format;
	u32 fmt, dir;
	bool strip;
	u32 bpe;		/* board bytes per texel */
};

/* odsyDMAOps: column strip width by Buzz major (board+0x118: 0 64, 1 128; S + T) */
static u32 odsy_strip_px(struct odsy_device *odsy)
{
	return odsy->buzz_major == 1 ? 128 : 64;
}

#define TB ODYSSEY_XFER_TO_BOARD
static const struct odsy_tex_words odsy_tex_table[] = {
	{ TB, ODYSSEY_TEX_RGBA8, ODYSSEY_FMT_RGBA8888, 0x80013000, 0x3201004b, false, 4 },
	{ TB, ODYSSEY_TEX_RGBA8, ODYSSEY_FMT_RGB888, 0x80013000, 0x32070049, false, 4 },
	{ TB, ODYSSEY_TEX_RGBA8, ODYSSEY_FMT_ABGR8888, 0x80013000, 0x3201004c, false, 4 },
	{ TB, ODYSSEY_TEX_RGBA8, ODYSSEY_FMT_BGRA8888, 0x80013000, 0x32010051, false, 4 },
	{ TB, ODYSSEY_TEX_RGBA8, ODYSSEY_FMT_RGBA16, 0x80015000, 0x3a02006b, true, 4 },
	{ TB, ODYSSEY_TEX_RGBA8, ODYSSEY_FMT_RGBA1010102, 0x80013000, 0x3a01010b, true, 4 },
	{ TB, ODYSSEY_TEX_RGB10_A2, ODYSSEY_FMT_RGBA8888, 0x80013000, 0x3a01004b, true, 4 },
	{ TB, ODYSSEY_TEX_RGBA12, ODYSSEY_FMT_RGBA8888, 0x80025000, 0x3201016b, false, 8 },
	{ TB, ODYSSEY_TEX_16BIT, ODYSSEY_FMT_RGBA8888, 0x80003000, 0x3a01004b, true, 2 },
	{ TB, ODYSSEY_TEX_LA16, ODYSSEY_FMT_RGBA8888, 0x80013000, 0x3a01004b, true, 4 },
	{ ODYSSEY_XFER_TO_HOST, ODYSSEY_TEX_RGBA8, ODYSSEY_FMT_RGBA8888, 0x80013042, 0x33010000, false, 4 },
};
#undef TB

/* X server TrueColor PutImage/GetImage on board memory (X ref) */
/*
 * X TrueColor PutImage/GetImage DMA words per display set depth code: w4
 * bits 19..16 follow 0x2809, all other words are equal (X ref, 16 bytes;
 * variants reference §5b, 8 bytes, T).  No X trace exists at 32 bytes: the
 * 16-byte words are used there with a warning.
 */
struct odsy_ximage {
	u32 depth_code, fmt, to_board, to_host;
};

static const struct odsy_ximage odsy_ximage_words[] = {
	{ 2, 0x8222305a, 0x3201004c, 0x3301004c },
	{ 3, 0x8223305a, 0x3201004c, 0x3301004c },
};

void odsy_ximage(struct odsy_device *odsy, bool to_host, u32 *fmt, u32 *dir)
{
	const struct odsy_ximage *x = &odsy_ximage_words[ARRAY_SIZE(odsy_ximage_words) - 1];
	u32 i;

	for (i = 0; i < ARRAY_SIZE(odsy_ximage_words); i++)
		if (odsy_ximage_words[i].depth_code == odsy->scan_depth)
			x = &odsy_ximage_words[i];
	if (x->depth_code != odsy->scan_depth)
		drm_warn_once(&odsy->drm, "no traced X image words for depth code %u, 16-byte set's used\n",
			      odsy->scan_depth);
	*fmt = x->fmt;
	*dir = to_host ? x->to_host : x->to_board;
}
/* GL buffer codes of the traced DrawPixels / ReadPixels descriptors */
#define GL_DRAW_BUFFER_CODE	0x30000010
#define GL_READ_BUFFER_CODE	0x30000019

/* w4 of a GL target: depth code, double/single, front (§3.3; bits T, combinations I);
 * 8-byte windows (VAR §5c, T): no bit 22, colour bit 25 only with zpixel; RGBA4
 * (double with depth) draws colour bits 25, 21, 20 in column strips, its reads
 * are staged by the client through a texture level */
static int odsy_gl_words(struct odsy_device *odsy, struct odsy_bo *bo, const struct odsy_layout *l,
			 u32 dirn, bool front, bool zpixel, bool rgba4, u32 *fmt, u32 *dir, bool *strip)
{
	bool rd = dirn == ODYSSEY_XFER_TO_HOST, dbl, colour = rd ? l->rd_colour : l->dr_colour;
	u32 code, low = rd ? l->rd_low : l->dr_low, cbits = 0x02200000;

	if (!low || (rgba4 && (!bo->win || odsy->scan_depth != 2 || !zpixel || (rd && colour))))
		return -EINVAL;
	if (bo->screen) {
		code = odsy->scan_depth;
		dbl = true;
		if (code == 2)
			return -EINVAL;
	} else if (bo->win) {
		code = odsy->scan_depth;
		dbl = code != 2 && (bo->win->flags & ODYSSEY_WINDOW_DOUBLE);
		if (code == 2 && !zpixel)
			cbits = 0x00200000;
		if (rgba4)
			cbits = 0x02300000;
	} else if (bo->type == ODYSSEY_GEM_TYPE_COLOR && bo->cpp == 8 &&
		   (odsy->scan_depth == 2 || odsy->scan_depth == 3)) {
		/* the single-buffered pbuffer of the 16 and 8-byte layers: w4 x2223042 (MEM §2c.4, T) */
		code = 2;
		dbl = false;
	} else {
		return -EINVAL;
	}
	if (code < 2 || code > 4)
		return -EINVAL;
	*fmt = (rd ? 0x10000000 : 0) | (dbl ? BIT(22) : 0) | (colour ? cbits : 0) | code << 16 |
	       low | (front ? BIT(31) : 0);
	*dir = rd ? l->rd_dir : l->dr_dir;
	*strip = !rd && (l->dr_strip || rgba4);
	return 0;
}

/*
 * Eye of a GL pixel transfer on a stereo window (3D reference §12, MEM
 * 2a.2, coverage §9.8): descriptors are the same for both eyes, the 0x10424
 * select picks the eye of draws (T); that reads follow it too is I
 * (coverage §9.7 item 11).  *m: the logical buffer, left eye in, the eye
 * asked for out.
 */
static int odsy_xfer_right_eye(struct odsy_bo *bo, bool right, u32 *m)
{
	bool stereo = bo->win && bo->win->flags & ODYSSEY_WINDOW_STEREO;

	if (right && !stereo)
		return -EINVAL;
	if (right)
		*m <<= 1;	/* FL 1 -> FR 2, BL 4 -> BR 8 */
	return 0;
}

int odsy_ioctl_xfer(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct odsy_device *odsy = to_odsy(drm);
	struct drm_odyssey_xfer *x = data;
	struct drm_gem_object *hobj, *bobj = NULL;
	const struct odsy_layout *l = NULL;
	struct odsy_xfer_desc d = { };
	struct odsy_host h = { };
	struct odsy_dma_op *op;
	struct odsy_bo *bo;
	u32 dirn = x->direction, i;
	bool gl_path = false, front = false;
	u32 sel = 0;
	int ret;

	if (READ_ONCE(odsy->dead))
		return -EIO;
	odsy_stat(odsy, dirn == ODYSSEY_XFER_TO_HOST ? ODSY_ST_XFER_TO_HOST : ODSY_ST_XFER_TO_BOARD, 1);
	odsy_stat(odsy, ODSY_ST_XFER_BYTES, (s64)x->width * x->height * 4);
	if (dirn > ODYSSEY_XFER_TO_HOST || !x->width || !x->height ||
	    (u64)x->x + x->width > 0x10000 || (u64)x->y + x->height > 0x10000 ||
	    x->flags & ~(ODYSSEY_XFER_FLAG_WAIT | ODYSSEY_XFER_FLAG_FRONT |
			 ODYSSEY_XFER_FLAG_SWAP_BYTES | ODYSSEY_XFER_FLAG_RIGHT |
			 ODYSSEY_XFER_FLAG_DEPTH | ODYSSEY_XFER_FLAG_RGBA4 |
			 ODYSSEY_XFER_FLAG_FRAGMENT) ||
	    (x->raster_z && !(x->flags & ODYSSEY_XFER_FLAG_FRAGMENT)))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(odsy_layouts); i++)
		if (odsy_layouts[i].format == x->format)
			l = &odsy_layouts[i];
	if (!l && x->format != ODYSSEY_FMT_XBGR8888)
		return -EINVAL;
	if (x->flags & ODYSSEY_XFER_FLAG_SWAP_BYTES && dirn != ODYSSEY_XFER_TO_BOARD)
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

	d.x = x->x;
	d.y = x->y;
	d.width = x->width;
	d.height = x->height;
	d.pitch16 = bo->pitch16;
	d.host_pitch = x->host_pitch;
	ret = -EINVAL;
	if (bo->type == ODYSSEY_GEM_TYPE_TEXTURE && !bo->screen && !bo->win) {
		const struct odsy_tex_words *t = NULL;
		u64 end;

		for (i = 0; i < ARRAY_SIZE(odsy_tex_table); i++)
			if (odsy_tex_table[i].dirn == dirn && odsy_tex_table[i].tex == x->tex_format &&
			    odsy_tex_table[i].format == x->format)
				t = &odsy_tex_table[i];
		if (!t || !x->level_pitch16 ||
		    x->x + x->width > x->level_pitch16 * 16)
			goto out_board;
		/* the level must lie in the object: tile rows of the touched rectangle */
		end = x->level_offset + (u64)x->level_pitch16 *
		      DIV_ROUND_UP(x->y + x->height, 16) * 256 * t->bpe / ODSY_UNIT;
		if (end > bo->node.size)
			goto out_board;
		d.board_base = bo->board_base + x->level_offset;
		d.pitch16 = x->level_pitch16;
		d.fmt = t->fmt;
		d.dir = t->dir;
		d.strip = t->strip ? odsy_strip_px(odsy) : 0;
	} else if (x->tex_format || x->level_offset || x->level_pitch16) {
		goto out_board;
	} else if (x->x + x->width > bo->width || x->y + x->height > bo->height) {
		goto out_board;
	} else if (!l) {
		/* X TrueColor words on board memory; no traced address of the back buffer */
		if (bo->screen == 2 || bo->win)
			goto out_board;
		d.board_base = bo->board_base;
		odsy_ximage(odsy, dirn == ODYSSEY_XFER_TO_HOST, &d.fmt, &d.dir);
	} else {
		bool strip;

		front = bo->screen ? bo->screen == 1 : !!(x->flags & ODYSSEY_XFER_FLAG_FRONT);
		ret = odsy_gl_words(odsy, bo, l, dirn, front, x->flags & ODYSSEY_XFER_FLAG_DEPTH,
				    x->flags & ODYSSEY_XFER_FLAG_RGBA4, &d.fmt, &d.dir, &strip);
		sel = front ? ODYSSEY_BUF_FRONT_LEFT : ODYSSEY_BUF_BACK_LEFT;
		if (!ret)
			ret = odsy_xfer_right_eye(bo, x->flags & ODYSSEY_XFER_FLAG_RIGHT, &sel);
		if (ret)
			goto out_board;
		d.board_base = dirn == ODYSSEY_XFER_TO_BOARD ? GL_DRAW_BUFFER_CODE : GL_READ_BUFFER_CODE;
		d.strip = strip ? odsy_strip_px(odsy) : 0;
		d.bottom_up = true;
		/* fragment operations: the read-modify-write layout in strips (3D §12m) */
		if (x->flags & ODYSSEY_XFER_FLAG_FRAGMENT) {
			if (dirn != ODYSSEY_XFER_TO_BOARD) {
				ret = -EINVAL;
				goto out_board;
			}
			d.dir |= BIT(27);
			d.strip = odsy_strip_px(odsy);
			d.fragment = true;
			d.rect_z = x->raster_z;
		}
		/* IRIX never reads with a host gap; +0x1c bit 27 would go with it (TEX §3.4, I) */
		if (dirn == ODYSSEY_XFER_TO_HOST &&
		    (u64)x->width * dir_cpp(d.dir) != x->host_pitch) {
			ret = -EINVAL;
			goto out_board;
		}
		gl_path = true;
	}
	/* UNPACK_SWAP_BYTES: host layout bit 10, traced for DrawPixels only (§3.5) */
	if (x->flags & ODYSSEY_XFER_FLAG_SWAP_BYTES) {
		if (!gl_path) {
			ret = -EINVAL;
			goto out_board;
		}
		d.dir |= BIT(10);
	}

	if (bo->win) {
		ret = odsy_window_wait_swap(odsy, bo, file);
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
	ret = odsy_board_lock(odsy, file);
	if (ret) {
		odsy_dma_op_free(odsy, op);
		return ret;
	}
	odsy_dma_retire(odsy);
	/*
	 * The ports run independently: the user batches using the object
	 * first; windows and the screen objects alias the main layer: all.
	 */
	ret = odsy_fence_wait(odsy, ODSY_PORT_USER, bo->win || bo->screen ?
			      odsy->emitted[ODSY_PORT_USER] : bo->last_use[ODSY_PORT_USER], -1);
	if (!ret && gl_path)
		ret = odsy_select(odsy, bo->screen ? NULL : bo, bo->screen ? NULL : bo,
				  sel, false);
	if (ret) {
		mutex_unlock(&odsy->submit_lock);
		odsy_dma_op_free(odsy, op);
		return ret;
	}
	ret = odsy_dma_queue(odsy, op);
	/* the transfer's eye select is not the client's: the next SUBMIT selects again */
	if (gl_path)
		odsy_select_invalidate(odsy);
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
	/*
	 * The DMA is queued: an interrupted wait would be restarted by the
	 * caller and queue it again (X's SIGALRM every few ms on large
	 * transfers spun forever); the hang watchdog bounds this wait.
	 */
	if (x->flags & ODYSSEY_XFER_FLAG_WAIT) {
		ret = odsy_fence_wait_kernel(odsy, ODSY_PORT_KERNEL, x->fence >> 1, -1);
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
