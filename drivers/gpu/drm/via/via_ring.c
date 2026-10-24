// SPDX-License-Identifier: MIT
/*
 * Copyright 2003 Tungsten Graphics, Inc., Cedar Park, Texas.
 * Copyright 2004 Digeo, Inc., Palo Alto, CA, U.S.A. All Rights Reserved.
 * Copyright 2004 The Unichrome project. All Rights Reserved.
 * Copyright 2004 BEAM Ltd.
 * Copyright 2005 Thomas Hellstrom. All Rights Reserved.
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sub license,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the
 * next paragraph) shall be included in all copies or substantial portions
 * of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT. IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 *
 * Command emission.
 *
 * With AGP the command regulator (CR) fetches batches from a ring in the
 * aperture; the ring management, pause address hooking and wrap jump are
 * those of the DRI1 via_dma.c.  Batches are staged in system memory and
 * copied into the ring as a whole, each one ending with a 2D engine fill of
 * its sequence number into the fence page.  Ring space is reclaimed by
 * waiting for the batches last written into a segment.
 *
 * Without AGP the commands are written through the transmission space
 * registers as they are emitted, a batch is complete once the engine is
 * idle.
 */

#include <linux/delay.h>
#include <linux/seq_file.h>

#include <drm/drm_debugfs.h>

#include "via_drv.h"

#define VIA_RING_POLL_LOOPS	10000000

/* ================================================================
 * AGP ring, from via_dma.c
 */

static inline __le32 *via_ring_ptr(struct via_ring *ring)
{
	return (__le32 *)((u8 *)ring->cpu + ring->dma_low);
}

static inline void via_ring_qw(struct via_ring *ring, u32 w1, u32 w2)
{
	__le32 *p = via_ring_ptr(ring);

	p[0] = cpu_to_le32(w1);
	p[1] = cpu_to_le32(w2);
	ring->dma_low += 8;
}

static inline u32 via_ring_reader(struct via_device *vdev)
{
	return VIA_READ(vdev->pause_reg);
}

/* Mark the segments written by the current batch */
static void via_ring_mark(struct via_device *vdev, u32 start, u32 end, u64 seq)
{
	struct via_ring *ring = &vdev->ring;
	u32 i;

	for (i = start / VIA_RING_SEGMENT;
	     i <= (end - 1) / VIA_RING_SEGMENT && i < ring->nr_segs; i++)
		ring->seg_seq[i] = seq;
}

/*
 * Before writing [start, start + len) wait for the batches of the previous
 * lap in the segments entered by the write; the segment of start was
 * entered before, unless start is its first byte.
 */
static int via_ring_wait_space(struct via_device *vdev, u32 start, u32 len,
			       u64 cur)
{
	struct via_ring *ring = &vdev->ring;
	ktime_t t0 = ktime_get();
	u32 i, end = min(start + len, ring->size);
	int ret = 0;

	for (i = DIV_ROUND_UP(start, VIA_RING_SEGMENT);
	     i <= (end - 1) / VIA_RING_SEGMENT && i < ring->nr_segs; i++) {
		u64 seq = ring->seg_seq[i];

		if (!seq || seq >= cur || via_seq_retired(vdev, seq))
			continue;
		ret = via_seq_wait(vdev, seq);
		if (ret)
			break;
	}
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)),
		     &vdev->stats.space_wait_ns);
	return ret;
}

static void via_ring_dummies(struct via_ring *ring, int qw_count)
{
	for (; qw_count > 0; --qw_count)
		via_ring_qw(ring, HC_DUMMY, HC_DUMMY);
}

/*
 * Emit a pause, jump or stop command aligned to the end of a 256 byte
 * block; its address points to the command itself.  Returns a pointer to
 * the low address dword, which a later segment rewrites.
 */
static __le32 *via_align_cmd(struct via_device *vdev, u32 cmd_type,
			     u32 *cmd_addr_hi, u32 *cmd_addr_lo)
{
	struct via_ring *ring = &vdev->ring;
	u32 cmd_addr, qw_pad_count;

	via_ring_qw(ring, HC_HEADER2 | ((VIA_REG_TRANSET >> 2) << 12) |
		    (VIA_REG_TRANSPACE >> 2), HC_ParaType_PreCR << 16);
	qw_pad_count = (VIA_CMDBUF_ALIGN >> 3) -
		       ((ring->dma_low & (VIA_CMDBUF_ALIGN - 1)) >> 3);

	cmd_addr = ring->bus + ring->dma_low - 8 + (qw_pad_count << 3);
	*cmd_addr_lo = (HC_SubA_HAGPBpL << 24) | (cmd_type & HC_HAGPBpID_MASK) |
		       (cmd_addr & HC_HAGPBpL_MASK);
	*cmd_addr_hi = (HC_SubA_HAGPBpH << 24) | (cmd_addr >> 24);

	via_ring_dummies(ring, qw_pad_count - 1);
	via_ring_qw(ring, *cmd_addr_hi, *cmd_addr_lo);
	return via_ring_ptr(ring) - 1;
}

/*
 * Hook a segment into the tail by rewriting the pause address stored in
 * the ring.  If the regulator already paused at the old address it may miss
 * the update, then the new pause address is programmed through MMIO.
 */
static void via_hook_segment(struct via_device *vdev, u32 pause_addr_hi,
			     u32 pause_addr_lo)
{
	struct via_ring *ring = &vdev->ring;
	__le32 *paused_at = ring->last_pause_ptr;
	u32 reader, ptr, diff;
	int count;
	bool paused;

	/* Order the new commands before the pause address update */
	mb();
	(void)READ_ONCE(*(via_ring_ptr(ring) - 1));

	WRITE_ONCE(*paused_at, cpu_to_le32(pause_addr_lo));
	mb();
	(void)READ_ONCE(*paused_at);

	reader = via_ring_reader(vdev);
	ptr = ((u8 *)paused_at - (u8 *)ring->cpu) + ring->bus + 4;

	ring->last_pause_ptr = via_ring_ptr(ring) - 1;

	/* Wait while the reader may still miss the new pause address */
	diff = (u32)(ptr - reader) - ring->dma_diff;
	count = VIA_RING_POLL_LOOPS;
	while (diff == 0 && count--) {
		if (VIA_READ(VIA_REG_CR_PAUSED) & VIA_CR_IN_PAUSE)
			break;
		reader = via_ring_reader(vdev);
		diff = (u32)(ptr - reader) - ring->dma_diff;
	}

	paused = VIA_READ(VIA_REG_CR_PAUSED) & VIA_CR_IN_PAUSE;
	if (!paused)
		return;

	reader = via_ring_reader(vdev);
	diff = (u32)(ptr - reader) - ring->dma_diff;
	diff &= ring->size - 1;
	if (diff != 0 && diff < (ring->size >> 1)) {
		drm_err(&vdev->drm, "CR paused at an incorrect address 0x%08x, 0x%08x 0x%08x\n",
			ptr, reader, ring->dma_diff);
	} else if (diff == 0) {
		VIA_WRITE(VIA_REG_TRANSET, HC_ParaType_PreCR << 16);
		VIA_WRITE(VIA_REG_TRANSPACE, pause_addr_hi);
		VIA_WRITE(VIA_REG_TRANSPACE, pause_addr_lo);
		VIA_READ(VIA_REG_TRANSPACE);
		atomic64_inc(&vdev->stats.pause_rekicks);
	}
}

static void via_ring_start(struct via_device *vdev)
{
	struct via_ring *ring = &vdev->ring;
	u32 pause_addr_lo, pause_addr_hi;
	u32 start_addr_lo, end_addr_lo;
	u32 start_addr, end_addr;
	u32 command, ptr, reader;
	int count;

	ring->dma_low = 0;
	ring->dma_wrap = ring->size;
	memset(ring->seg_seq, 0, ring->nr_segs * sizeof(*ring->seg_seq));

	start_addr = ring->bus;
	end_addr = ring->bus + ring->size;

	start_addr_lo = (HC_SubA_HAGPBstL << 24) | (start_addr & 0xFFFFFF);
	end_addr_lo = (HC_SubA_HAGPBendL << 24) | (end_addr & 0xFFFFFF);
	command = (HC_SubA_HAGPCMNT << 24) | (start_addr >> 24) |
		  ((end_addr & 0xff000000) >> 16);

	ring->last_pause_ptr = via_align_cmd(vdev, HC_HAGPBpID_PAUSE,
					     &pause_addr_hi, &pause_addr_lo) - 1;
	mb();
	(void)READ_ONCE(*ring->last_pause_ptr);

	VIA_WRITE(VIA_REG_TRANSET, HC_ParaType_PreCR << 16);
	VIA_WRITE(VIA_REG_TRANSPACE, command);
	VIA_WRITE(VIA_REG_TRANSPACE, start_addr_lo);
	VIA_WRITE(VIA_REG_TRANSPACE, end_addr_lo);

	VIA_WRITE(VIA_REG_TRANSPACE, pause_addr_hi);
	VIA_WRITE(VIA_REG_TRANSPACE, pause_addr_lo);
	wmb();
	VIA_WRITE(VIA_REG_TRANSPACE, command | HC_HAGPCMNT_MASK);
	VIA_READ(VIA_REG_TRANSPACE);

	ring->dma_diff = 0;

	count = VIA_RING_POLL_LOOPS;
	while (!(VIA_READ(VIA_REG_CR_PAUSED) & VIA_CR_IN_PAUSE) && count--)
		cpu_relax();

	reader = via_ring_reader(vdev);
	ptr = ((u8 *)ring->last_pause_ptr - (u8 *)ring->cpu) + ring->bus + 4;

	/* Where the regulator reports to pause differs between chips */
	ring->dma_diff = ptr - reader;
	ring->running = true;
	drm_dbg_driver(&vdev->drm, "CR started, pause address difference %d\n",
		       (int)ring->dma_diff);
}

static void via_dummy_bitblt(struct via_ring *ring)
{
	via_ring_qw(ring, VIA_HEADER1(VIA_REG_DSTPOS), 0);
	via_ring_qw(ring, VIA_HEADER1(VIA_REG_DIMENSION), 0);
	via_ring_qw(ring, VIA_HEADER1(VIA_REG_GECMD), 0x1 | 0x2000 | 0xAA000000);
}

/* Room needed at the ring start by the wrap jump */
#define VIA_JUMP_HEAD	(6 * VIA_CMDBUF_ALIGN)

static int via_ring_jump(struct via_device *vdev, u64 seq)
{
	struct via_ring *ring = &vdev->ring;
	u32 pause_addr_lo, pause_addr_hi;
	u32 jump_addr_lo, jump_addr_hi;
	u32 dma_low_save1, dma_low_save2;
	u32 old = ring->dma_low;
	__le32 *last_pause_ptr;
	int ret;

	ret = via_ring_wait_space(vdev, old, 2 * VIA_CMDBUF_ALIGN, seq);
	if (ret)
		return ret;
	via_align_cmd(vdev, HC_HAGPBpID_JUMP, &jump_addr_hi, &jump_addr_lo);
	via_ring_mark(vdev, old, ring->dma_low, seq);

	ring->dma_wrap = ring->dma_low;

	/* Wrap the command buffer to the beginning */
	ring->dma_low = 0;
	ret = via_ring_wait_space(vdev, 0, VIA_JUMP_HEAD, seq);
	if (ret)
		return ret;

	via_dummy_bitblt(ring);
	via_dummy_bitblt(ring);

	last_pause_ptr = via_align_cmd(vdev, HC_HAGPBpID_PAUSE, &pause_addr_hi,
				       &pause_addr_lo) - 1;
	via_align_cmd(vdev, HC_HAGPBpID_PAUSE, &pause_addr_hi, &pause_addr_lo);

	WRITE_ONCE(*last_pause_ptr, cpu_to_le32(pause_addr_lo));
	dma_low_save1 = ring->dma_low;

	/*
	 * A trap that pauses the regulator if it reruns the old buffer, which
	 * happens when the jump is reissued through MMIO after the regulator
	 * already took it and paused at the buffer end.
	 */
	last_pause_ptr = via_align_cmd(vdev, HC_HAGPBpID_PAUSE, &pause_addr_hi,
				       &pause_addr_lo) - 1;
	via_align_cmd(vdev, HC_HAGPBpID_PAUSE, &pause_addr_hi, &pause_addr_lo);
	WRITE_ONCE(*last_pause_ptr, cpu_to_le32(pause_addr_lo));

	dma_low_save2 = ring->dma_low;
	via_ring_mark(vdev, 0, dma_low_save2, seq);
	ring->dma_low = dma_low_save1;
	via_hook_segment(vdev, jump_addr_hi, jump_addr_lo);
	ring->dma_low = dma_low_save2;
	via_hook_segment(vdev, pause_addr_hi, pause_addr_lo);
	return 0;
}

static void via_ring_flush(struct via_device *vdev, u32 cmd_type)
{
	u32 pause_addr_lo, pause_addr_hi;

	via_align_cmd(vdev, cmd_type, &pause_addr_hi, &pause_addr_lo);
	via_hook_segment(vdev, pause_addr_hi, pause_addr_lo);
}

/* Small submissions stall the CPU on some chipsets, pad them to 256 bytes */
static void via_pad_cache(struct via_ring *ring, int qwords)
{
	via_ring_qw(ring, HC_HEADER2, HC_ParaType_NotTex << 16);
	via_ring_dummies(ring, qwords);
}

/* Called with submit_lock held and all batches retired */
void via_ring_stop(struct via_device *vdev)
{
	struct via_ring *ring = &vdev->ring;

	if (!via_agp_dma(vdev) || !ring->running)
		return;

	if (ring->dma_low + 4 * VIA_CMDBUF_ALIGN > ring->size &&
	    via_ring_jump(vdev, vdev->seq_emitted))
		return;
	via_ring_flush(vdev, HC_HAGPBpID_STOP);
	via_wait_engine_idle(vdev);
	ring->running = false;
}

/* Copy the staged batch into the ring and let the regulator run it */
static int via_ring_submit(struct via_device *vdev, u64 seq)
{
	struct via_ring *ring = &vdev->ring;
	u32 bytes = vdev->batch_used * 4;
	u32 need = max_t(u32, bytes, 0x102);
	u32 start, i;
	__le32 *p;
	int ret;

	if (!ring->running)
		via_ring_start(vdev);

	if (ring->dma_low + need + 4 * VIA_CMDBUF_ALIGN > ring->size) {
		ret = via_ring_jump(vdev, seq);
		if (ret)
			return ret;
	}

	start = ring->dma_low;
	ret = via_ring_wait_space(vdev, start, need + 2 * VIA_CMDBUF_ALIGN, seq);
	if (ret)
		return ret;

	p = via_ring_ptr(ring);
	for (i = 0; i < vdev->batch_used; i++)
		p[i] = cpu_to_le32(vdev->batch[i]);
	ring->dma_low += bytes;

	if (bytes < 0x100)
		via_pad_cache(ring, (0x100 - bytes) >> 3);
	via_ring_flush(vdev, HC_HAGPBpID_PAUSE);
	via_ring_mark(vdev, start, ring->dma_low, seq);

	atomic64_add(ring->dma_low - start, &vdev->stats.ring_bytes);
	return 0;
}

/* ================================================================
 * Emission
 */

/* Make room for ndw staged dwords plus the batch trailer, kicking a full batch */
int via_batch_reserve(struct via_device *vdev, u32 ndw)
{
	if (WARN_ON(ndw > VIA_BATCH_MAX_DW))
		return -EINVAL;
	if (!via_agp_dma(vdev))
		return 0;
	if (vdev->batch_used + ndw > VIA_BATCH_MAX_DW)
		return via_batch_kick(vdev);
	return 0;
}

static void via_batch_pad(struct via_device *vdev)
{
	if (!(vdev->batch_used & 1))
		return;
	/* Vertex data has to be padded by the verified stream itself */
	WARN_ON(vdev->batch_paratype == HC_ParaType_CmdVdata);
	vdev->batch[vdev->batch_used++] = HC_DUMMY;
}

/* MMIO: 2D registers are written once the engine and the queue are idle */
static void via_mmio_wait_idle(struct via_device *vdev)
{
	if (via_wait_engine_idle(vdev))
		drm_dbg_driver(&vdev->drm, "engine busy, status 0x%08x\n",
			       VIA_READ(VIA_REG_STATUS));
}

void via_emit_h2(struct via_device *vdev, u32 paratype)
{
	vdev->batch_paratype = paratype >> 16;
	vdev->batch_dirty = true;

	if (via_agp_dma(vdev)) {
		via_batch_pad(vdev);
		vdev->batch[vdev->batch_used++] = HC_HEADER2;
		vdev->batch[vdev->batch_used++] = paratype;
		return;
	}

	/* 3D commands do not wait for a preceding 2D operation */
	if (vdev->last_2d)
		via_mmio_wait_idle(vdev);
	vdev->last_2d = false;
	VIA_WRITE(VIA_REG_TRANSET, paratype);
	vdev->burst = 0;
}

void via_emit_data(struct via_device *vdev, const u32 *data, u32 ndw)
{
	u32 i;

	if (via_agp_dma(vdev)) {
		memcpy(vdev->batch + vdev->batch_used, data, ndw * 4);
		vdev->batch_used += ndw;
		return;
	}

	/* Bursts cycle through the 64 bytes of the transmission space */
	for (i = 0; i < ndw; i++) {
		VIA_WRITE(VIA_REG_TRANSPACE + (vdev->burst & 63), data[i]);
		vdev->burst += 4;
	}
}

void via_emit_reg(struct via_device *vdev, u32 subaddr, u32 val)
{
	u32 w = (subaddr << 24) | (val & 0xffffff);

	via_emit_data(vdev, &w, 1);
}

/* Start of a 2D engine operation, a group of register writes */
void via_emit_2d_begin(struct via_device *vdev)
{
	vdev->batch_paratype = ~0;
	vdev->batch_dirty = true;
	if (!via_agp_dma(vdev))
		via_mmio_wait_idle(vdev);
}

void via_emit_h1(struct via_device *vdev, u32 reg, u32 val)
{
	if (via_agp_dma(vdev)) {
		via_batch_pad(vdev);
		vdev->batch[vdev->batch_used++] = VIA_HEADER1(reg);
		vdev->batch[vdev->batch_used++] = val;
		return;
	}
	VIA_WRITE(reg, val);
	vdev->last_2d = true;
}

static void via_emit_breadcrumb(struct via_device *vdev, u32 value)
{
	via_emit_2d_begin(vdev);
	via_emit_h1(vdev, VIA_REG_GEMODE, VIA_GEM_32bpp);
	via_emit_h1(vdev, VIA_REG_FGCOLOR, value);
	via_emit_h1(vdev, VIA_REG_KEYCONTROL, 0);
	via_emit_h1(vdev, VIA_REG_DSTBASE,
		    (vdev->fence_addr + VIA_FENCE_CRUMB_OFS) >> 3);
	via_emit_h1(vdev, VIA_REG_PITCH,
		    VIA_PITCH_ENABLE | (32 >> 3) | ((32 >> 3) << 16));
	via_emit_h1(vdev, VIA_REG_DSTPOS, 0);
	via_emit_h1(vdev, VIA_REG_DIMENSION, 0);
	via_emit_h1(vdev, VIA_REG_GECMD, VIA_GEC_BLT | VIA_GEC_FIXCOLOR_PAT |
		    (VIA_ROP_PATCOPY << 24));
}

/* Finish the batch being built and hand it to the engine */
int via_batch_kick(struct via_device *vdev)
{
	u64 seq = vdev->seq_emitted + 1;
	int ret;

	if (!vdev->batch_dirty)
		return 0;
	vdev->batch_dirty = false;

	/* MMIO commands were written already, the batch retires when idle */
	if (!via_agp_dma(vdev)) {
		via_fence_emitted(vdev, seq);
		return 0;
	}

	via_emit_breadcrumb(vdev, lower_32_bits(seq));
	via_batch_pad(vdev);

	ret = via_ring_submit(vdev, seq);
	vdev->batch_used = 0;
	vdev->batch_paratype = 0;
	if (ret)
		return ret;

	via_fence_emitted(vdev, seq);
	return 0;
}

void via_batch_discard(struct via_device *vdev)
{
	vdev->batch_used = 0;
	vdev->batch_paratype = 0;
	vdev->batch_dirty = false;
}

/* ================================================================
 * Setup
 */

int via_ring_init(struct via_device *vdev)
{
	struct via_ring *ring = &vdev->ring;

	if (!vdev->agp_mem)
		return 0;

	ring->nr_segs = DIV_ROUND_UP(ring->size, VIA_RING_SEGMENT);
	ring->seg_seq = kcalloc(ring->nr_segs, sizeof(*ring->seg_seq),
				GFP_KERNEL);
	vdev->batch = kvmalloc_array(VIA_BATCH_MAX_DW + 64, sizeof(u32),
				     GFP_KERNEL);
	if (!ring->seg_seq || !vdev->batch) {
		kfree(ring->seg_seq);
		kvfree(vdev->batch);
		ring->seg_seq = NULL;
		vdev->batch = NULL;
		return -ENOMEM;
	}
	vdev->batch_paratype = 0;
	ring->running = false;
	return 0;
}

void via_ring_fini(struct via_device *vdev)
{
	kfree(vdev->ring.seg_seq);
	vdev->ring.seg_seq = NULL;
	kvfree(vdev->batch);
	vdev->batch = NULL;
}

/* ================================================================
 * Statistics
 */

static int via_stats_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct via_device *vdev = to_via_device(entry->dev);
	struct via_stats *st = &vdev->stats;
	static const char * const pl[3] = { "system", "agp", "vram" };
	int i, j;

	seq_printf(m, "seq_emitted %llu\nseq_retired %llu\n",
		   vdev->seq_emitted, vdev->seq_retired);
	seq_printf(m, "status 0x%08x\ncr_paused 0x%08x\nreader 0x%08x\n",
		   VIA_READ(VIA_REG_STATUS), VIA_READ(VIA_REG_CR_PAUSED),
		   VIA_READ(vdev->pause_reg));
	if (vdev->fence_map)
		seq_printf(m, "breadcrumb 0x%08x\n",
			   readl(vdev->fence_map + VIA_FENCE_CRUMB_OFS));
	if (via_agp_dma(vdev))
		seq_printf(m, "ring_bus 0x%08x\nring_low 0x%08x\nring_diff %d\nring_running %d\n",
			   vdev->ring.bus, vdev->ring.dma_low,
			   (int)vdev->ring.dma_diff, vdev->ring.running);

	seq_printf(m, "submits %lld\nbatches %lld\ncmd_bytes %lld\nring_bytes %lld\n",
		   atomic64_read(&st->submits), atomic64_read(&st->batches),
		   atomic64_read(&st->cmd_bytes), atomic64_read(&st->ring_bytes));
	seq_printf(m, "submit_ns %lld\nvalidate_ns %lld\nspace_wait_ns %lld\nidle_wait_ns %lld\n",
		   atomic64_read(&st->submit_ns), atomic64_read(&st->validate_ns),
		   atomic64_read(&st->space_wait_ns),
		   atomic64_read(&st->idle_wait_ns));
	seq_printf(m, "engine_acquires %lld\nengine_held_ns %lld\nmove_ns %lld\n",
		   atomic64_read(&st->engine_acquires),
		   atomic64_read(&st->engine_held_ns),
		   atomic64_read(&st->move_ns));
	seq_printf(m, "lockups %lld\npause_rekicks %lld\n",
		   atomic64_read(&st->lockups), atomic64_read(&st->pause_rekicks));
	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++)
			if (atomic64_read(&st->moves[i][j]))
				seq_printf(m, "move_%s_%s %lld %lld\n", pl[i], pl[j],
					   atomic64_read(&st->moves[i][j]),
					   atomic64_read(&st->move_bytes[i][j]));
	seq_printf(m, "evictions %lld\n", atomic64_read(&st->evictions));
	return 0;
}

void via_stats_init(struct via_device *vdev)
{
	drm_debugfs_add_file(&vdev->drm, "via_stats", via_stats_show, NULL);
}
