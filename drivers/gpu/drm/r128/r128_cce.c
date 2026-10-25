/* r128_cce.c -- ATI Rage 128 driver -*- linux-c -*-
 * Created: Wed Apr  5 19:24:19 2000 by kevin@precisioninsight.com
 */
/*
 * Copyright 2000 Precision Insight, Inc., Cedar Park, Texas.
 * Copyright 2000 VA Linux Systems, Inc., Sunnyvale, California.
 * Copyright 2026 René Rebe <rene@exactco.de>
 * All Rights Reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the next
 * paragraph) shall be included in all copies or substantial portions of the
 * Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * PRECISION INSIGHT AND/OR ITS SUPPLIERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 *
 * Authors:
 *    Gareth Hughes <gareth@valinux.com>
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

#include <drm/drm_debugfs.h>
#include <drm/ttm/ttm_tt.h>

#include "r128_drv.h"

#define FIRMWARE_NAME		"r128/r128_cce.bin"

MODULE_FIRMWARE(FIRMWARE_NAME);

#define R128_UCODE_WORDS	256

/* Vertex chunks follow the ring and its read-past-the-end page */
#define R128_VTX_AREA_OFS	(R128_RING_SIZE + PAGE_SIZE)

/* ================================================================
 * Engine, FIFO control
 */

static u32 r128_pll_read(struct r128_device *rdev, u32 addr)
{
	R128_WRITE8(R128_CLOCK_CNTL_INDEX, addr & 0x1f);
	return R128_READ(R128_CLOCK_CNTL_DATA);
}

static void r128_pll_write(struct r128_device *rdev, u32 addr, u32 val)
{
	R128_WRITE8(R128_CLOCK_CNTL_INDEX, (addr & 0x1f) | R128_PLL_WR_EN);
	R128_WRITE(R128_CLOCK_CNTL_DATA, val);
}

static int r128_do_pixcache_flush(struct r128_device *rdev)
{
	int i;

	R128_WRITE(R128_PC_NGUI_CTLSTAT,
		   R128_READ(R128_PC_NGUI_CTLSTAT) | R128_PC_FLUSH_ALL);

	for (i = 0; i < R128_USEC_TIMEOUT; i++) {
		if (!(R128_READ(R128_PC_NGUI_CTLSTAT) & R128_PC_BUSY))
			return 0;
		udelay(1);
	}
	return -EBUSY;
}

static int r128_do_wait_for_fifo(struct r128_device *rdev, u32 entries)
{
	int i;

	for (i = 0; i < R128_USEC_TIMEOUT; i++) {
		if ((R128_READ(R128_GUI_STAT) & R128_GUI_FIFOCNT_MASK) >= entries)
			return 0;
		udelay(1);
	}
	return -EBUSY;
}

/* MMIO idle wait, only valid with the CCE stopped */
static int r128_do_wait_for_idle(struct r128_device *rdev)
{
	int i, ret;

	ret = r128_do_wait_for_fifo(rdev, 64);
	if (ret)
		return ret;

	for (i = 0; i < R128_USEC_TIMEOUT; i++) {
		if (!(R128_READ(R128_GUI_STAT) & R128_GUI_ACTIVE))
			return r128_do_pixcache_flush(rdev);
		udelay(1);
	}
	return -EBUSY;
}

/* ================================================================
 * CCE control
 */

static int r128_cce_request_microcode(struct r128_device *rdev)
{
	const struct firmware *fw;
	const __be32 *data;
	int ret, i;

	ret = request_firmware(&fw, FIRMWARE_NAME, rdev->drm.dev);
	if (ret) {
		drm_err(&rdev->drm, "failed to load firmware \"%s\": %d\n",
			FIRMWARE_NAME, ret);
		return ret;
	}

	if (fw->size != R128_UCODE_WORDS * 8) {
		drm_err(&rdev->drm, "bogus length %zu in firmware \"%s\"\n",
			fw->size, FIRMWARE_NAME);
		ret = -EINVAL;
		goto out;
	}

	rdev->ucode = kmalloc_array(R128_UCODE_WORDS * 2, sizeof(u32),
				    GFP_KERNEL);
	if (!rdev->ucode) {
		ret = -ENOMEM;
		goto out;
	}

	data = (const __be32 *)fw->data;
	for (i = 0; i < R128_UCODE_WORDS * 2; i++)
		rdev->ucode[i] = be32_to_cpu(data[i]);
out:
	release_firmware(fw);
	return ret;
}

static void r128_cce_load_microcode(struct r128_device *rdev)
{
	int i;

	r128_do_wait_for_idle(rdev);

	R128_WRITE(R128_PM4_MICROCODE_ADDR, 0);
	for (i = 0; i < R128_UCODE_WORDS; i++) {
		R128_WRITE(R128_PM4_MICROCODE_DATAH, rdev->ucode[i * 2]);
		R128_WRITE(R128_PM4_MICROCODE_DATAL, rdev->ucode[i * 2 + 1]);
	}
}

static void r128_do_cce_stop(struct r128_device *rdev)
{
	R128_WRITE(R128_PM4_MICRO_CNTL, 0);
	R128_WRITE(R128_PM4_BUFFER_CNTL,
		   R128_PM4_NONPM4 | R128_PM4_BUFFER_CNTL_NOUPDATE);
	rdev->cce_running = false;
}

static void r128_do_cce_reset_ring(struct r128_device *rdev)
{
	R128_WRITE(R128_PM4_BUFFER_DL_WPTR, 0);
	R128_WRITE(R128_PM4_BUFFER_DL_RPTR, 0);
	rdev->ring_tail = 0;
	rdev->ring_committed = 0;
}

/* GUI soft reset, stops the CCE */
static void r128_do_engine_reset(struct r128_device *rdev)
{
	u32 clock_cntl_index, mclk_cntl, gen_reset_cntl;

	r128_do_pixcache_flush(rdev);

	clock_cntl_index = R128_READ(R128_CLOCK_CNTL_INDEX);
	mclk_cntl = r128_pll_read(rdev, R128_MCLK_CNTL);

	r128_pll_write(rdev, R128_MCLK_CNTL,
		       mclk_cntl | R128_FORCE_GCP | R128_FORCE_PIPE3D_CP);

	gen_reset_cntl = R128_READ(R128_GEN_RESET_CNTL);

	/* Taken from the sample code - do not change */
	R128_WRITE(R128_GEN_RESET_CNTL, gen_reset_cntl | R128_SOFT_RESET_GUI);
	R128_READ(R128_GEN_RESET_CNTL);
	R128_WRITE(R128_GEN_RESET_CNTL, gen_reset_cntl & ~R128_SOFT_RESET_GUI);
	R128_READ(R128_GEN_RESET_CNTL);

	r128_pll_write(rdev, R128_MCLK_CNTL, mclk_cntl);
	R128_WRITE(R128_CLOCK_CNTL_INDEX, clock_cntl_index);
	R128_WRITE(R128_GEN_RESET_CNTL, gen_reset_cntl);

	r128_do_cce_reset_ring(rdev);
	rdev->cce_running = false;
}

/* Keep the ring from a bit before the CCE read pointer up to the write
 * pointer for debugfs r128_lockup
 */
static void r128_lockup_snapshot(struct r128_device *rdev, u32 rptr, u32 wptr)
{
	u32 start = (rptr - 512) & rdev->ring_mask;
	u32 count = ((wptr - start) & rdev->ring_mask) + 8;
	u32 i;

	kvfree(rdev->lockup_ring);
	rdev->lockup_ring = kvmalloc_array(count, sizeof(u32), GFP_KERNEL);
	if (!rdev->lockup_ring)
		return;
	for (i = 0; i < count; i++)
		rdev->lockup_ring[i] =
			le32_to_cpu(rdev->ring[(start + i) & rdev->ring_mask]);
	rdev->lockup_start = start;
	rdev->lockup_count = count;
	rdev->lockup_rptr = rptr;
	rdev->lockup_wptr = wptr;
}

/* Recover from a lockup, outstanding batches fail.  submit_lock held. */
void r128_engine_reset(struct r128_device *rdev)
{
	u32 rptr = R128_READ(R128_PM4_BUFFER_DL_RPTR) & rdev->ring_mask;
	unsigned long flags;

	drm_err(&rdev->drm, "engine lockup, resetting (GUI_STAT 0x%08x PM4_STAT 0x%08x RPTR 0x%x WPTR 0x%x)\n",
		R128_READ(R128_GUI_STAT), R128_READ(R128_PM4_STAT), rptr,
		R128_READ(R128_PM4_BUFFER_DL_WPTR));
	drm_err(&rdev->drm, "BUS_CNTL 0x%08x AGP_BASE 0x%08x AGP_CNTL 0x%08x BM_CHUNK_0 0x%08x PCI_GART 0x%08x\n",
		R128_READ(R128_BUS_CNTL), R128_READ(R128_AGP_BASE),
		R128_READ(R128_AGP_CNTL), R128_READ(R128_BM_CHUNK_0_VAL),
		R128_READ(R128_PCI_GART_PAGE));
	r128_lockup_snapshot(rdev, rptr, R128_READ(R128_PM4_BUFFER_DL_WPTR) & rdev->ring_mask);
	atomic64_inc(&rdev->stats.lockups);

	/* The poll timer touches the pixel cache control, keep it off */
	hrtimer_cancel(&rdev->poll_timer);
	r128_do_cce_stop(rdev);
	r128_do_engine_reset(rdev);

	/* A partially built batch is dropped with the ring contents */
	spin_lock_irqsave(&rdev->fence_lock, flags);
	if (rdev->batch_open) {
		rdev->seq_emitted++;
		rdev->batch_open = false;
	}
	rdev->reset_seq = rdev->seq_emitted;
	spin_unlock_irqrestore(&rdev->fence_lock, flags);

	r128_fence_fail_all(rdev);
	R128_WRITE(R128_FENCE_REG, lower_32_bits(rdev->seq_emitted));
}

/* Program the bus master window and the ring, load the microcode and start
 * the CCE in bus master ring mode.  submit_lock held, engine not owned.
 */
int r128_cce_resume(struct r128_device *rdev)
{
	u32 tmp;

	if (rdev->cce_running)
		return 0;

	if (r128_do_wait_for_idle(rdev))
		r128_do_engine_reset(rdev);

	r128_gart_hw_setup(rdev);

	/* The ring address is in bus master (AGP) space */
	R128_WRITE(R128_PM4_BUFFER_OFFSET, rdev->ring_gart | R128_AGP_OFFSET);
	R128_WRITE(R128_PM4_BUFFER_DL_WPTR, 0);
	R128_WRITE(R128_PM4_BUFFER_DL_RPTR, 0);
	R128_WRITE(R128_PM4_BUFFER_WM_CNTL,
		   ((R128_WATERMARK_L / 4) << R128_WMA_SHIFT) |
		   ((R128_WATERMARK_M / 4) << R128_WMB_SHIFT) |
		   ((R128_WATERMARK_N / 4) << R128_WMC_SHIFT) |
		   ((R128_WATERMARK_K / 64) << R128_WB_WM_SHIFT));
	/* Force read, as the sample code does */
	R128_READ(R128_PM4_BUFFER_ADDR);

	tmp = R128_READ(R128_BUS_CNTL) & ~R128_BUS_MASTER_DIS;
	R128_WRITE(R128_BUS_CNTL, tmp);

	r128_cce_load_microcode(rdev);

	if (rdev->need_reset) {
		r128_do_engine_reset(rdev);
		rdev->need_reset = false;
	}

	r128_do_cce_reset_ring(rdev);
	R128_WRITE(R128_FENCE_REG, lower_32_bits(rdev->seq_emitted));

	r128_do_wait_for_idle(rdev);
	R128_WRITE(R128_PM4_BUFFER_CNTL, rdev->cce_mode |
		   rdev->ring_size_l2qw | R128_PM4_BUFFER_CNTL_NOUPDATE);
	R128_READ(R128_PM4_BUFFER_ADDR);
	R128_WRITE(R128_PM4_MICRO_CNTL, R128_PM4_MICRO_FREERUN);

	rdev->cce_running = true;
	atomic64_inc(&rdev->stats.cce_starts);
	return 0;
}

/* Wait for the CCE and the engine to finish, then stop the CCE and reset the
 * engine for MMIO use like the DRI1 CCE_STOP did.  submit_lock held.
 */
int r128_cce_stop(struct r128_device *rdev)
{
	int ret;

	if (!rdev->cce_running)
		return r128_do_wait_for_idle(rdev) ? -EBUSY : 0;

	ret = r128_wait_idle_locked(rdev);
	if (ret)
		return ret;

	r128_do_cce_stop(rdev);
	r128_do_engine_reset(rdev);
	return 0;
}

/* ================================================================
 * Ring
 */

/* Write back the ring dwords start..end (exclusive) and their copies behind
 * the end of the ring
 */
static void r128_ring_clean(struct r128_device *rdev, u32 start, u32 end)
{
	if (start < end) {
		r128_dma_clean(rdev->ring + start, (end - start) * 4);
	} else {
		r128_dma_clean(rdev->ring + start, (rdev->ring_dw - start) * 4);
		r128_dma_clean(rdev->ring, end * 4);
	}
	if (start >= end || start < R128_RING_SHADOW)
		r128_dma_clean(rdev->ring + rdev->ring_dw, R128_RING_SHADOW * 4);
}

void r128_ring_commit(struct r128_device *rdev)
{
	if (rdev->ring_tail == rdev->ring_committed)
		return;

	/* The ring must be visible before the CCE fetches it */
	r128_ring_clean(rdev, rdev->ring_committed, rdev->ring_tail);
	wmb();
	mutex_lock(&rdev->gart_lock);
	R128_WRITE(R128_PM4_BUFFER_DL_WPTR, rdev->ring_tail);
	R128_READ(R128_PM4_BUFFER_DL_WPTR);
	WRITE_ONCE(rdev->ring_committed, rdev->ring_tail);
	mutex_unlock(&rdev->gart_lock);
}

/* Room for ndw dwords and the batch trailer, a new batch starts with an
 * invalidation of the pixel cache: the CPU may have written video memory
 * (mappings, buffer moves) behind its back, textures are read through it
 */
int r128_ring_begin(struct r128_device *rdev, u32 ndw)
{
	bool open = rdev->batch_open;
	u32 need = ndw + R128_TRAILER_DW + (open ? 0 : R128_HEADER_DW);
	unsigned long progress = jiffies;
	u32 rptr, last_rptr = ~0;
	ktime_t t0;

	if (WARN_ON(need > rdev->ring_dw / 2))
		return -EINVAL;

	if (r128_ring_space(rdev) >= need)
		goto out;

	t0 = ktime_get();
	r128_ring_commit(rdev);
	while (r128_ring_space(rdev) < need) {
		rptr = R128_READ(R128_PM4_BUFFER_DL_RPTR);
		if (rptr != last_rptr) {
			last_rptr = rptr;
			progress = jiffies;
		} else if (time_after(jiffies, progress + R128_LOCKUP_TIMEOUT)) {
			r128_engine_reset(rdev);
			return -EIO;
		}
		usleep_range(20, 100);
	}
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)),
		     &rdev->stats.ring_wait_ns);
out:
	rdev->batch_open = true;
	if (!open) {
		r128_ring_out(rdev, CCE_PACKET0(R128_PC_GUI_CTLSTAT, 0));
		r128_ring_out(rdev, R128_PC_RI_GUI | R128_PC_FLUSH_GUI);
	}
	return 0;
}

/* End the batch with a pixel cache flush and its fence tag and hand it to
 * the CCE
 */
int r128_batch_end(struct r128_device *rdev)
{
	unsigned long flags;
	u64 seq;

	if (!rdev->batch_open)
		return 0;

	seq = rdev->seq_emitted + 1;
	r128_ring_out(rdev, CCE_PACKET0(R128_PC_GUI_CTLSTAT, 0));
	r128_ring_out(rdev, R128_PC_FLUSH_GUI);
	r128_ring_out(rdev, CCE_PACKET0(R128_FENCE_REG, 0));
	r128_ring_out(rdev, lower_32_bits(seq));

	spin_lock_irqsave(&rdev->fence_lock, flags);
	rdev->seq_emitted = seq;
	rdev->batch_open = false;
	/* The idle flush has to be repeated for the new batch */
	rdev->pc_flushed = false;
	spin_unlock_irqrestore(&rdev->fence_lock, flags);

	r128_ring_commit(rdev);
	atomic64_inc(&rdev->stats.batches);
	r128_fence_kick(rdev);
	return 0;
}

/* Finish all batches, resetting the engine when it locked up */
int r128_wait_idle_locked(struct r128_device *rdev)
{
	int ret;

	r128_batch_end(rdev);
	if (rdev->cce_running)
		R128_WRITE(R128_PM4_BUFFER_DL_WPTR,
			   rdev->ring_committed | R128_PM4_BUFFER_DL_DONE);
	ret = r128_seq_wait(rdev, rdev->seq_emitted);
	if (ret) {
		r128_engine_reset(rdev);
		return -EIO;
	}
	return 0;
}

/* ================================================================
 * Vertex chunks, sub-allocated in order and recycled per batch
 */

int r128_vtx_alloc(struct r128_device *rdev, u32 bytes, u32 *gart, void **cpu)
{
	u32 size = ALIGN(bytes, R128_VTX_ALIGN);
	struct r128_vtx_chunk *c;
	u32 ofs;
	int ret;

	if (!size || size > R128_VTX_CHUNK_SIZE)
		return -EINVAL;

	if (rdev->vtx_used + size > R128_VTX_CHUNK_SIZE) {
		unsigned int next = (rdev->vtx_cur + 1) % R128_VTX_CHUNKS;

		/* The current vertex buffer stays in place */
		if (next == rdev->vtx_hold)
			next = (next + 1) % R128_VTX_CHUNKS;
		c = &rdev->vtx[next];
		/* Wrapped around within the batch being built; without an open
		 * batch the ring does not reference the chunk
		 */
		if (c->seqno > rdev->seq_emitted) {
			if (rdev->batch_open) {
				ret = r128_batch_end(rdev);
				if (ret)
					return ret;
			} else {
				c->seqno = 0;
			}
		}
		if (!r128_seq_retired(rdev, c->seqno)) {
			ret = r128_seq_wait(rdev, c->seqno);
			if (ret) {
				r128_engine_reset(rdev);
				return -EIO;
			}
		}
		rdev->vtx_cur = next;
		rdev->vtx_used = 0;
	}

	c = &rdev->vtx[rdev->vtx_cur];
	c->seqno = rdev->seq_emitted + 1;
	ofs = R128_VTX_AREA_OFS + rdev->vtx_cur * R128_VTX_CHUNK_SIZE +
	      rdev->vtx_used;
	rdev->vtx_used += size;

	*gart = rdev->dma_gart + ofs;
	*cpu = rdev->dma_cpu + ofs;
	return 0;
}

/* Keep the chunk of the last allocation, the vertex buffer of index packets,
 * from being recycled until released at the end of the submission
 */
void r128_vtx_hold(struct r128_device *rdev, bool hold)
{
	rdev->vtx_hold = hold ? rdev->vtx_cur : -1;
}

/* The held chunk is used by the batch being built */
void r128_vtx_touch(struct r128_device *rdev)
{
	if (rdev->vtx_hold >= 0)
		rdev->vtx[rdev->vtx_hold].seqno = rdev->seq_emitted + 1;
}

/* ================================================================
 * Initialization
 */

int r128_cce_init(struct r128_device *rdev)
{
	int ret, i;

	ret = r128_cce_request_microcode(rdev);
	if (ret)
		return ret;

	ret = r128_bo_create_pinned(rdev, R128_DMA_AREA_SIZE, TTM_PL_TT,
				    &rdev->dma_bo);
	if (ret) {
		drm_err(&rdev->drm, "failed to allocate the ring: %d\n", ret);
		goto err_ucode;
	}

	ret = ttm_bo_reserve(&rdev->dma_bo->tbo, true, false, NULL);
	if (ret)
		goto err_bo;
#ifdef CONFIG_PPC
	/* Kernel only pages, the uncached views are never used */
	iosys_map_set_vaddr(&rdev->dma_map,
			    vmap(rdev->dma_bo->tbo.ttm->pages,
				 rdev->dma_bo->tbo.ttm->num_pages, VM_MAP,
				 PAGE_KERNEL));
	ret = rdev->dma_map.vaddr ? 0 : -ENOMEM;
#else
	ret = ttm_bo_vmap(&rdev->dma_bo->tbo, &rdev->dma_map);
#endif
	ttm_bo_unreserve(&rdev->dma_bo->tbo);
	if (ret)
		goto err_bo;

	rdev->dma_cpu = rdev->dma_map.vaddr;
	rdev->dma_gart = r128_bo_offset(rdev->dma_bo);

	rdev->ring = (__le32 *)rdev->dma_cpu;
	rdev->ring_gart = rdev->dma_gart;
	rdev->ring_dw = R128_RING_SIZE / sizeof(u32);
	rdev->ring_mask = rdev->ring_dw - 1;
	rdev->ring_size_l2qw = order_base_2(R128_RING_SIZE / 8);
	rdev->ring_tail = 0;
	rdev->ring_committed = 0;
	rdev->cce_mode = R128_PM4_64BM_64VCBM_64INDBM;
	rdev->cce_fifo_size = 64;
	rdev->cce_running = false;
	rdev->need_reset = true;

	/* The first allocation moves to chunk 0 */
	for (i = 0; i < R128_VTX_CHUNKS; i++)
		rdev->vtx[i].seqno = 0;
	rdev->vtx_cur = R128_VTX_CHUNKS - 1;
	rdev->vtx_used = R128_VTX_CHUNK_SIZE;
	rdev->vtx_hold = -1;
	return 0;

err_bo:
	r128_bo_put(rdev->dma_bo);
	rdev->dma_bo = NULL;
err_ucode:
	kfree(rdev->ucode);
	rdev->ucode = NULL;
	return ret;
}

void r128_cce_fini(struct r128_device *rdev)
{
	if (!rdev->dma_bo)
		return;

	mutex_lock(&rdev->submit_lock);
	if (rdev->cce_running && !r128_wait_idle_locked(rdev)) {
		r128_do_cce_stop(rdev);
		r128_do_engine_reset(rdev);
	}
	mutex_unlock(&rdev->submit_lock);

#ifdef CONFIG_PPC
	vunmap(rdev->dma_map.vaddr);
#else
	ttm_bo_reserve(&rdev->dma_bo->tbo, false, false, NULL);
	ttm_bo_vunmap(&rdev->dma_bo->tbo, &rdev->dma_map);
	ttm_bo_unreserve(&rdev->dma_bo->tbo);
#endif
	r128_bo_put(rdev->dma_bo);
	rdev->dma_bo = NULL;
	kfree(rdev->ucode);
	rdev->ucode = NULL;
	kvfree(rdev->lockup_ring);
	rdev->lockup_ring = NULL;
}

/* ================================================================
 * Statistics
 */

static int r128_stats_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct r128_device *rdev = to_r128_device(entry->dev);
	struct r128_stats *st = &rdev->stats;
	static const char * const pl[3] = { "system", "gart", "vram" };
	int i, j;

	seq_printf(m, "seq_emitted %llu\nseq_retired %llu\nfence_reg 0x%08x\n",
		   rdev->seq_emitted, rdev->seq_retired,
		   R128_READ(R128_FENCE_REG));
	seq_printf(m, "cce_running %d\nring_tail 0x%x\nring_committed 0x%x\n",
		   rdev->cce_running, rdev->ring_tail, rdev->ring_committed);
	seq_printf(m, "rptr 0x%08x\nwptr 0x%08x\ngui_stat 0x%08x\npm4_stat 0x%08x\n",
		   R128_READ(R128_PM4_BUFFER_DL_RPTR),
		   R128_READ(R128_PM4_BUFFER_DL_WPTR),
		   R128_READ(R128_GUI_STAT), R128_READ(R128_PM4_STAT));
	seq_printf(m, "submits %lld\nbatches %lld\ncmd_bytes %lld\nvtx_bytes %lld\nindices %lld\nvtx_bo_bytes %lld\n",
		   atomic64_read(&st->submits), atomic64_read(&st->batches),
		   atomic64_read(&st->cmd_bytes), atomic64_read(&st->vtx_bytes),
		   atomic64_read(&st->indices),
		   atomic64_read(&st->vtx_bo_bytes));
	seq_printf(m, "submit_ns %lld\nvalidate_ns %lld\nring_wait_ns %lld\nseq_wait_ns %lld\n",
		   atomic64_read(&st->submit_ns), atomic64_read(&st->validate_ns),
		   atomic64_read(&st->ring_wait_ns),
		   atomic64_read(&st->seq_wait_ns));
	seq_printf(m, "cce_starts %lld\nengine_acquires %lld\nengine_held_ns %lld\nlockups %lld\n",
		   atomic64_read(&st->cce_starts),
		   atomic64_read(&st->engine_acquires),
		   atomic64_read(&st->engine_held_ns),
		   atomic64_read(&st->lockups));
	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++)
			if (atomic64_read(&st->moves[i][j]))
				seq_printf(m, "move_%s_%s %lld %lld\n", pl[i], pl[j],
					   atomic64_read(&st->moves[i][j]),
					   atomic64_read(&st->move_bytes[i][j]));
	seq_printf(m, "evictions %lld\n", atomic64_read(&st->evictions));
	return 0;
}

static int r128_lockup_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct r128_device *rdev = to_r128_device(entry->dev);
	u32 i, j;

	mutex_lock(&rdev->submit_lock);
	if (rdev->lockup_ring) {
		seq_printf(m, "rptr 0x%05x wptr 0x%05x\n", rdev->lockup_rptr,
			   rdev->lockup_wptr);
		for (i = 0; i < rdev->lockup_count; i += 8) {
			u32 p = (rdev->lockup_start + i) & rdev->ring_mask;

			seq_printf(m, "%05x%c", p,
				   ((rdev->lockup_rptr - p) & rdev->ring_mask) < 8 ? '*' : ':');
			for (j = i; j < i + 8 && j < rdev->lockup_count; j++)
				seq_printf(m, " %08x", rdev->lockup_ring[j]);
			seq_putc(m, '\n');
		}
	}
	mutex_unlock(&rdev->submit_lock);
	return 0;
}

void r128_stats_init(struct r128_device *rdev)
{
	drm_debugfs_add_file(&rdev->drm, "r128_stats", r128_stats_show, NULL);
	drm_debugfs_add_file(&rdev->drm, "r128_lockup", r128_lockup_show, NULL);
}
