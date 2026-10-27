/* mga_dma.c -- DMA support for mga 1064sg/2164w/g200/g400 -*- linux-c -*-
 * Created: Mon Dec 13 01:50:01 1999 by jhartmann@precisioninsight.com
 *
 * Copyright 1999 Precision Insight, Inc., Cedar Park, Texas.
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
 */

/*
 * \file mga_dma.c
 * DMA support for MGA G200 / G400.
 *
 * \author Rickard E. (Rik) Faith <faith@valinux.com>
 * \author Jeff Hartmann <jhartmann@valinux.com>
 * \author Keith Whitwell <keith@tungstengraphics.com>
 * \author Gareth Hughes <gareth@valinux.com>
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/pci.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>

#include <drm/drm_debugfs.h>

#include "mga_drv.h"

#define MGA_DEFAULT_USEC_TIMEOUT	10000

static bool mga_storm_dma = true;
module_param_named(storm_dma, mga_storm_dma, bool, 0444);
MODULE_PARM_DESC(storm_dma, "Bus master DMA on the 1064SG/2164W, 0: CPU writes to the pseudo-DMA window (default 1)");

/* ================================================================
 * Engine control
 */

int mga_do_wait_for_idle(struct mga_device *mdev)
{
	u32 status = 0;
	int i;

	for (i = 0; i < MGA_DEFAULT_USEC_TIMEOUT; i++) {
		if (mga_is_idle(mdev)) {
			mga_flush_host_read_cache(mdev);
			return 0;
		}
		udelay(1);
	}
	status = MGA_READ(MGA_STATUS);

	drm_dbg_driver(&mdev->drm, "wait for idle failed, status=0x%08x\n",
		       status);
	return -EBUSY;
}

void mga_engine_reset(struct mga_device *mdev)
{
	unsigned long flags;

	/* The PIO worker gives up within the lockup timeout */
	if (mdev->pio_wq && current_work() != &mdev->pio_work)
		cancel_work_sync(&mdev->pio_work);

	drm_err(&mdev->drm, "engine lockup, resetting (status 0x%08x, primary 0x%08x..0x%08x)\n",
		MGA_READ(MGA_STATUS), MGA_READ(MGA_PRIMADDRESS),
		MGA_READ(MGA_PRIMEND));

	{	/* dump the primary command block at the hung fetch address */
		u32 pa = MGA_READ(MGA_PRIMADDRESS) & ~3u;
		int i;

		for (i = 0; i < MGA_PRIM_SLOTS; i++) {
			struct mga_prim_slot *s = &mdev->prim[i];
			u32 off;

			if (!s->cpu || pa < s->bus ||
			    pa >= s->bus + MGA_PRIM_SLOT_SIZE)
				continue;
			off = (pa - s->bus) & ~63u;
			drm_err(&mdev->drm, "hung in prim slot %d at off 0x%x:\n",
				i, pa - s->bus);
			print_hex_dump(KERN_ERR, "mga prim: ", DUMP_PREFIX_OFFSET,
				       16, 4, s->cpu + off, 128, false);
			break;
		}
	}

	spin_lock_irqsave(&mdev->hw_lock, flags);
	MGA_WRITE(MGA_IEN, 0);
	MGA_WRITE(MGA_RST, MGA_SOFTRESET);
	udelay(200);
	MGA_WRITE(MGA_RST, 0);
	udelay(200);
	MGA_WRITE(MGA_ICLEAR, ~0);
	MGA_WRITE(MGA_IEN, MGA_SOFTRAPIEN);
	spin_unlock_irqrestore(&mdev->hw_lock, flags);

	if (!mga_is_storm(mdev))
		mga_warp_init(mdev);
	mdev->warp_pipe = ~0;
	mdev->prim_tail = 0;
	mdev->dma_started = false;

	/* Queued batches are dropped and fail with the started ones */
	spin_lock_irqsave(&mdev->fence_lock, flags);
	mdev->seq_emitted = mdev->seq_queued;
	spin_unlock_irqrestore(&mdev->fence_lock, flags);

	mga_fence_fail_all(mdev);
}

/* ================================================================
 * Primary DMA stream
 *
 * Batches are built into one half of the primary buffer while the engine
 * executes the other half.  Each batch ends with a DWGSYNC tag carrying its
 * sequence number and a soft trap.  A finished batch queues behind the
 * running one and is started on the idle engine by the fence processing,
 * without waiting for the submitting thread.
 */

static void mga_ring_trailer(struct mga_device *mdev, u64 seq)
{
	/* Without DWGSYNC the batch retires once the engine is idle, CPU
	 * written batches are polled without soft trap
	 */
	DMA_BLOCK(MGA_DMAPAD, 0x00000000,
		  MGA_DMAPAD, 0x00000000,
		  mga_is_storm(mdev) ? MGA_DMAPAD : MGA_DWGSYNC,
		  MGA_SYNC_TAG(seq & MGA_SYNC_SEQ_MASK),
		  mga_is_storm(mdev) ? MGA_DMAPAD : MGA_SOFTRAP, 0x00000000);

	if (mdev->storm_flush) {
		u32 m = mdev->storm_maccess;

		DMA_BLOCK(MGA_MACCESS, m, MGA_MACCESS, m, MGA_MACCESS, m, MGA_MACCESS, m);
		DMA_BLOCK(MGA_MACCESS, m, MGA_MACCESS, m, MGA_MACCESS, m, MGA_MACCESS, m);
	}

	/* The engine reads ahead, see page 4-16 of the G400 manual */
	DMA_BLOCK(MGA_DMAPAD, 0x00000000,
		  MGA_DMAPAD, 0x00000000,
		  MGA_DMAPAD, 0x00000000, MGA_DMAPAD, 0x00000000);
}

void mga_ring_block(struct mga_device *mdev, u32 reg0, u32 val0,
		    u32 reg1, u32 val1, u32 reg2, u32 val2, u32 reg3, u32 val3)
{
	struct mga_prim_slot *slot =
		&mdev->prim[(mdev->seq_queued + 1) % MGA_PRIM_SLOTS];
	__le32 *p = (__le32 *)(slot->cpu + mdev->prim_tail);

	/* The engine fetches little-endian, independent of the host */
	p[0] = cpu_to_le32((DMAREG(reg0) << 0) | (DMAREG(reg1) << 8) |
			   (DMAREG(reg2) << 16) | (DMAREG(reg3) << 24));
	p[1] = cpu_to_le32(val0);
	p[2] = cpu_to_le32(val1);
	p[3] = cpu_to_le32(val2);
	p[4] = cpu_to_le32(val3);
	mdev->prim_tail += DMA_BLOCK_SIZE;
}

/* Blocks already in the pseudo-DMA format, header indices included */
void mga_ring_raw(struct mga_device *mdev, const u32 *blocks, u32 nblocks)
{
	struct mga_prim_slot *slot =
		&mdev->prim[(mdev->seq_queued + 1) % MGA_PRIM_SLOTS];
	u32 ndw = nblocks * DMA_BLOCK_SIZE / sizeof(u32);

#ifdef __BIG_ENDIAN
	__le32 *p = (__le32 *)(slot->cpu + mdev->prim_tail);
	u32 i;

	for (i = 0; i < ndw; i++)
		p[i] = cpu_to_le32(blocks[i]);
#else
	memcpy(slot->cpu + mdev->prim_tail, blocks, ndw * sizeof(u32));
#endif
	mdev->prim_tail += nblocks * DMA_BLOCK_SIZE;
}

int mga_wait_idle_locked(struct mga_device *mdev)
{
	ktime_t t0 = ktime_get();
	ktime_t t1;
	int ret;

	ret = mga_seq_wait(mdev, mdev->seq_queued);
	t1 = ktime_get();
	if (!ret)
		ret = mga_do_wait_for_idle(mdev);
	atomic64_add(ktime_to_ns(ktime_sub(t1, t0)), &mdev->stats.seq_wait_ns);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t1)),
		     &mdev->stats.idle_poll_ns);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)),
		     &mdev->stats.kick_wait_ns);
	if (ret) {
		mga_engine_reset(mdev);
		return -EIO;
	}
	return 0;
}

/* OPMODE bits of the display driver: the 1064SG/2164W also take the
 * pseudo-DMA mode from OPMODE, the X server keeps it in BLIT mode
 */
static u32 mga_dma_opmode_mask(struct mga_device *mdev)
{
	return MGA_OPMODE_DMADATASIZ_MASK |
	       (mga_is_storm(mdev) ? MGA_OPMODE_DMAMOD_MASK : 0);
}

/* Our DMA data is little-endian general purpose packets */
static void mga_dma_noswap(struct mga_device *mdev)
{
	u32 mask = mga_dma_opmode_mask(mdev);
	u32 opmode = MGA_READ(MGA_OPMODE);

	if (opmode & mask)
		MGA_WRITE(MGA_OPMODE, opmode & ~mask);
}

/* Hand the DMA mode of the display driver back for its own transfers, as
 * it left it: the mode at load is the console's, the X driver sets its own
 */
void mga_dma_restore_swap(struct mga_device *mdev)
{
	u32 opmode = MGA_READ(MGA_OPMODE) & ~mga_dma_opmode_mask(mdev);

	if (mdev->ddx_dmadatasiz_saved)
		MGA_WRITE(MGA_OPMODE, opmode | mdev->ddx_dmadatasiz);
}

void mga_dma_save_swap(struct mga_device *mdev)
{
	mdev->ddx_dmadatasiz = MGA_READ(MGA_OPMODE) & mga_dma_opmode_mask(mdev);
}

/* Primary list of the 1064SG/2164W as traced from the Win9x HAL: 32 byte
 * entries running the batch as secondary buffer.  The HAL pads them with a
 * zero header, the engine executes that partial packet and reads ahead:
 * DWGCTL writes of 0 break draw packets continued across batches, so the
 * list and the space behind each batch hold pads.
 * An ended primary DMA (STATUS bit 17) restarts only through PRIMADDRESS,
 * a PRIMEND write alone is dropped then.  The HAL also requires bit 5
 * clear, which is vlinepen: the 1064SG latches it every frame.  A running
 * one gets the entry appended, the status read behind the write tells
 * whether the DMA ended before it: no batch completes that fast.
 */
#define MGA_STORM_ENTRY		32

/* Pad headers and data: words the engine reads ahead of PRIMEND or SECEND
 * execute (zeros would write DWGCTL), these only write DMAPAD
 */
#define MGA_STORM_READAHEAD	32

static void mga_storm_pad(__le32 *p, unsigned int bytes)
{
	unsigned int i;

	for (i = 0; i < bytes / 4; i++)
		p[i] = cpu_to_le32(DMAREG(MGA_DMAPAD) * 0x01010101u);
}

static bool mga_storm_ended(u32 status)
{
	return status & MGA_ENDPRDMASTS;
}

static bool mga_storm_kick(struct mga_device *mdev, const struct mga_prim_slot *slot)
{
	bool ended = mga_storm_ended(MGA_READ(MGA_STATUS));
	u32 start;
	__le32 *p;

	/* The list wraps only behind an ended DMA */
	if (mdev->storm_list_tail + MGA_STORM_ENTRY > PAGE_SIZE) {
		if (!ended)
			return false;
		mdev->storm_list_tail = 0;
	}
	start = mdev->storm_list_bus + mdev->storm_list_tail;
	p = mdev->storm_list + mdev->storm_list_tail / 4;
	mdev->storm_list_tail += MGA_STORM_ENTRY;

	mga_storm_pad(p, MGA_STORM_ENTRY);
	p[0] = cpu_to_le32(DMAREG(MGA_SECADDRESS) | DMAREG(MGA_SECEND) << 8 |
			   DMAREG(MGA_DMAPAD) << 16 | DMAREG(MGA_DMAPAD) << 24);
	p[1] = cpu_to_le32(slot->bus | MGA_DMA_GENERAL);
	p[2] = cpu_to_le32(slot->bus + slot->len);
	wmb();

	if (!ended) {
		MGA_WRITE(MGA_PRIMEND, start + MGA_STORM_ENTRY);
		if (!mga_storm_ended(MGA_READ(MGA_STATUS)))
			return true;
	}
	MGA_WRITE(MGA_PRIMADDRESS, start | MGA_DMA_GENERAL);
	MGA_WRITE(MGA_PRIMEND, start);
	MGA_WRITE(MGA_PRIMEND, start + MGA_STORM_ENTRY);
	return true;
}

static void mga_dma_started(struct mga_device *mdev, u64 seq)
{
	if (mdev->starved_since) {
		atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), mdev->starved_since)),
			     &mdev->stats.gpu_starved_ns);
		mdev->starved_since = 0;
	}
	mdev->dma_started = true;
	mdev->seq_emitted = seq;
	mdev->last_progress = jiffies;
	atomic64_inc(&mdev->stats.batches);
	mod_timer(&mdev->fence_timer, jiffies + msecs_to_jiffies(10));
}

/*
 * Start queued batches, fence_lock held: the storm list chains all of
 * them behind the running DMA, other chips start the oldest one once the
 * started ones retired.
 */
void mga_dma_start_pending(struct mga_device *mdev)
{
	struct mga_prim_slot *slot;
	unsigned long flags;
	u64 seq;

	lockdep_assert_held(&mdev->fence_lock);

	if (mdev->pio || mdev->seq_queued == mdev->seq_emitted)
		return;

	if (mdev->storm_list) {
		spin_lock_irqsave(&mdev->hw_lock, flags);
		mga_dma_noswap(mdev);
		while (mdev->seq_emitted != mdev->seq_queued) {
			seq = mdev->seq_emitted + 1;
			if (!mga_storm_kick(mdev, &mdev->prim[seq % MGA_PRIM_SLOTS]))
				break;
			mga_dma_started(mdev, seq);
		}
		spin_unlock_irqrestore(&mdev->hw_lock, flags);
		/* No interrupt: the poll retires and retries a deferred start */
		mga_fence_poll_arm(mdev);
		return;
	}

	if (mdev->seq_retired != mdev->seq_emitted)
		return;

	seq = mdev->seq_emitted + 1;
	slot = &mdev->prim[seq % MGA_PRIM_SLOTS];

	spin_lock_irqsave(&mdev->hw_lock, flags);
	mga_dma_noswap(mdev);
	MGA_WRITE(MGA_PRIMADDRESS, slot->bus | MGA_DMA_GENERAL);
	MGA_WRITE(MGA_PRIMEND, (slot->bus + slot->len) | mdev->dma_access);
	spin_unlock_irqrestore(&mdev->hw_lock, flags);
	mga_dma_started(mdev, seq);
}

/* Wait for a batch, resetting the engine when it locked up */
static int mga_ring_wait(struct mga_device *mdev, u64 seq)
{
	ktime_t t0 = ktime_get();
	int ret = mga_seq_wait(mdev, seq);

	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)),
		     &mdev->stats.kick_wait_ns);
	if (ret) {
		mga_engine_reset(mdev);
		return -EIO;
	}
	return 0;
}

/* Feed a batch through the pseudo-DMA window (2164W manual 4.5.1) as the
 * bus FIFO frees up, the window address wraps
 */
static int mga_pio_write(struct mga_device *mdev, const struct mga_prim_slot *slot)
{
	const __le32 *p = (const __le32 *)slot->cpu;
	unsigned long timeout = jiffies + MGA_LOCKUP_TIMEOUT;
	u32 n = slot->len / 4, i = 0, off = 0, free;

	/* A write to OPMODE byte 0 also ends any partial packet */
	MGA_WRITE(MGA_OPMODE, MGA_READ(MGA_OPMODE) & ~mga_dma_opmode_mask(mdev));

	while (i < n) {
		free = MGA_READ(MGA_FIFOSTATUS) & MGA_FIFOCOUNT_MASK;
		if (!free) {
			if (time_after(jiffies, timeout))
				return -EIO;
			cpu_relax();
			continue;
		}
		for (; free && i < n; free--, i++) {
			writel(le32_to_cpu(p[i]), mdev->mmio + off);
			off = (off + 4) % MGA_DMAWIN_SIZE;
		}
	}
	return 0;
}

/* Write the queued batches in order while the submitter builds the next */
static void mga_pio_worker(struct work_struct *work)
{
	struct mga_device *mdev = container_of(work, struct mga_device, pio_work);
	unsigned long flags;
	u64 seq;

	for (;;) {
		spin_lock_irqsave(&mdev->fence_lock, flags);
		if (mdev->seq_emitted == mdev->seq_queued) {
			spin_unlock_irqrestore(&mdev->fence_lock, flags);
			return;
		}
		seq = mdev->seq_emitted + 1;
		if (mdev->seq_retired == mdev->seq_emitted && mdev->starved_since) {
			atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), mdev->starved_since)),
				     &mdev->stats.gpu_starved_ns);
			mdev->starved_since = 0;
		}
		mdev->last_progress = jiffies;
		spin_unlock_irqrestore(&mdev->fence_lock, flags);

		mod_timer(&mdev->fence_timer, jiffies + msecs_to_jiffies(10));
		if (mga_pio_write(mdev, &mdev->prim[seq % MGA_PRIM_SLOTS])) {
			/* The fence timer resets the engine once it stalls */
			drm_err(&mdev->drm, "bus FIFO stalled writing batch %llu\n", seq);
			return;
		}

		spin_lock_irqsave(&mdev->fence_lock, flags);
		mdev->seq_emitted = seq;
		mdev->last_progress = jiffies;
		spin_unlock_irqrestore(&mdev->fence_lock, flags);
		atomic64_inc(&mdev->stats.batches);
		mga_fence_process(mdev);
	}
}

static int mga_pio_kick(struct mga_device *mdev, u64 seq)
{
	unsigned long flags;
	long ret;

	spin_lock_irqsave(&mdev->fence_lock, flags);
	mdev->seq_queued = seq;
	spin_unlock_irqrestore(&mdev->fence_lock, flags);
	mdev->prim_tail = 0;
	queue_work(mdev->pio_wq, &mdev->pio_work);

	/* The slot filled next may still be waiting to be written */
	seq++;
	if (seq <= MGA_PRIM_SLOTS)
		return 0;
	ret = wait_event_timeout(mdev->fence_queue,
				 READ_ONCE(mdev->seq_emitted) >= seq - MGA_PRIM_SLOTS,
				 MGA_LOCKUP_TIMEOUT);
	if (!ret) {
		mga_engine_reset(mdev);
		return -EIO;
	}
	return 0;
}

/* Batch completion of the storm family: the seq of the last batch the
 * engine filled into the marker pixel, false without progress
 */
bool mga_storm_marker_retire(struct mga_device *mdev, u64 *seq)
{
	u32 m, delta;

	if (!mdev->marker)
		return false;
	mga_flush_host_read_cache(mdev);
	m = ioread32(mdev->marker);
	delta = m - (u32)mdev->seq_retired;
	if (!delta || delta > mdev->seq_emitted - mdev->seq_retired)
		return false;
	*seq = mdev->seq_retired + delta;
	return true;
}

/* Last kick of a submission: the storm family marks the batch end */
int mga_ring_kick_final(struct mga_device *mdev)
{
	u32 org, cmd;
	int ret;

	if (!mdev->marker || !mdev->prim_tail)
		return mga_ring_kick(mdev);

	/* A full slot was kicked unmarked, the marker then starts the next */
	ret = mga_ring_begin(mdev, 3);
	if (ret)
		return ret;

	/* One pixel at 32 bpp, a pitch of 512 pixels, clipped to it */
	org = mdev->marker_offset / 4;
	cmd = (MGA_DWGCTL_CLEAR & ~MGA_CLIPDIS) | MGA_ATYPE_RPL;
	DMA_BLOCK(MGA_MACCESS, MGA_MA_PWIDTH_32 | MGA_MA_NODITHER,
		  MGA_PITCH, 512, MGA_YDSTORG, org, MGA_PLNWT, 0xffffffff);
	DMA_BLOCK(MGA_CXBNDRY, 0, MGA_YTOP, org, MGA_YBOT, org,
		  MGA_FCOL, (u32)(mdev->seq_queued + 1));
	DMA_BLOCK(MGA_YDSTLEN, 1, MGA_FXBNDRY, 1 << 16, MGA_DMAPAD, 0,
		  MGA_DWGCTL + MGA_EXEC, cmd);
	mdev->storm_maccess = MGA_MA_PWIDTH_32 | MGA_MA_NODITHER;
	return mga_ring_kick(mdev);
}

int mga_ring_kick(struct mga_device *mdev)
{
	unsigned long flags;
	u64 seq;

	if (!mdev->prim_tail)
		return 0;

	seq = mdev->seq_queued + 1;
	mga_ring_trailer(mdev, seq);
	mdev->prim[seq % MGA_PRIM_SLOTS].len = mdev->prim_tail;
	if (mdev->storm_list)
		mga_storm_pad((__le32 *)(mdev->prim[seq % MGA_PRIM_SLOTS].cpu +
					 mdev->prim_tail), MGA_STORM_READAHEAD);

	if (mdev->pio)
		return mga_pio_kick(mdev, seq);

	/* Make the batch visible before the engine fetches it */
	wmb();

	spin_lock_irqsave(&mdev->fence_lock, flags);
	mdev->seq_queued = seq;
	mga_dma_start_pending(mdev);
	spin_unlock_irqrestore(&mdev->fence_lock, flags);

	mdev->prim_tail = 0;

	/* The slot filled next may still hold an older batch */
	seq++;
	return seq > MGA_PRIM_SLOTS ? mga_ring_wait(mdev, seq - MGA_PRIM_SLOTS) : 0;
}

int mga_ring_begin(struct mga_device *mdev, unsigned int nblocks)
{
	/* Four blocks are always kept for the batch trailer, the storm list
	 * pads behind it
	 */
	u32 need = (nblocks + 4) * DMA_BLOCK_SIZE +
		   (mdev->storm_list ? MGA_STORM_READAHEAD : 0);

	if (WARN_ON(need > MGA_PRIM_SLOT_SIZE))
		return -EINVAL;

	if (mdev->prim_tail + need > MGA_PRIM_SLOT_SIZE)
		return mga_ring_kick(mdev);
	return 0;
}

/* ================================================================
 * Secondary (vertex) DMA chunks
 */

int mga_vtx_alloc(struct mga_device *mdev, struct mga_vtx_chunk **chunk)
{
	struct mga_vtx_chunk *c = &mdev->vtx[mdev->vtx_next];
	int ret;

	/* Wrapped around within the batch being built */
	if (c->seqno == mdev->seq_queued + 1) {
		ret = mga_ring_kick(mdev);
		if (ret)
			return ret;
	}

	if (!mga_seq_retired(mdev, c->seqno)) {
		ret = mga_ring_wait(mdev, c->seqno);
		if (ret)
			return ret;
	}

	mdev->vtx_next = (mdev->vtx_next + 1) % MGA_VTX_CHUNKS;
	*chunk = c;
	return 0;
}

/* ================================================================
 * Initialization
 */

int mga_dma_init(struct mga_device *mdev)
{
	struct device *dev = mdev->drm.dev;
	int ret, i;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	mdev->pio = mga_is_storm(mdev) && !mga_storm_dma;
	if (mdev->pio) {
		mdev->pio_wq = alloc_ordered_workqueue("mga-pio", WQ_HIGHPRI);
		if (!mdev->pio_wq)
			return -ENOMEM;
		INIT_WORK(&mdev->pio_work, mga_pio_worker);
	}

	if (mdev->agp_mem) {
		/* One contiguous area in the aperture, set up by mga_agp_init */
		for (i = 0; i < MGA_PRIM_SLOTS; i++) {
			mdev->prim[i].cpu = mdev->agp_dma_cpu + i * MGA_PRIM_SLOT_SIZE;
			mdev->prim[i].bus = mdev->agp_dma_bus + i * MGA_PRIM_SLOT_SIZE;
		}
		for (i = 0; i < MGA_VTX_CHUNKS; i++) {
			u32 ofs = MGA_PRIM_SLOTS * MGA_PRIM_SLOT_SIZE +
				  i * MGA_VTX_CHUNK_SIZE;

			mdev->vtx[i].cpu = mdev->agp_dma_cpu + ofs;
			mdev->vtx[i].bus = mdev->agp_dma_bus + ofs;
			mdev->vtx[i].seqno = 0;
		}
	} else {
		dma_addr_t bus;

		for (i = 0; i < MGA_PRIM_SLOTS; i++) {
			mdev->prim[i].cpu = dmam_alloc_coherent(dev,
								MGA_PRIM_SLOT_SIZE,
								&bus, GFP_KERNEL);
			if (!mdev->prim[i].cpu)
				return -ENOMEM;
			mdev->prim[i].bus = bus;
		}

		/* VERTEX-mode secondary DMA is VRAM-relative without AGP (like
		 * the WARP), so the vertex chunks must live in video memory. */
		if (!mga_is_storm(mdev)) {
			u32 vtx_bytes = MGA_VTX_CHUNKS * MGA_VTX_CHUNK_SIZE;
			void __iomem *vbase;
			u32 voff;

			ret = mga_bo_create_pinned_anywhere(mdev, vtx_bytes,
							    &mdev->vtx_bo);
			if (ret)
				return ret;
			voff = mga_bo_vram_offset(mdev->vtx_bo);
			vbase = ioremap_wc(mdev->fb_base + voff, vtx_bytes);
			if (!vbase) {
				mga_bo_put(mdev->vtx_bo);
				mdev->vtx_bo = NULL;
				return -ENOMEM;
			}
			for (i = 0; i < MGA_VTX_CHUNKS; i++) {
				mdev->vtx[i].cpu = (void __force *)
					(vbase + i * MGA_VTX_CHUNK_SIZE);
				mdev->vtx[i].bus = voff + i * MGA_VTX_CHUNK_SIZE;
				mdev->vtx[i].seqno = 0;
			}
		}
	}

	if (mga_is_storm(mdev)) {
		if (!mdev->pio) {
			dma_addr_t bus;

			mdev->storm_list = dmam_alloc_coherent(dev, PAGE_SIZE,
							       &bus, GFP_KERNEL);
			if (!mdev->storm_list)
				return -ENOMEM;
			mdev->storm_list_bus = bus;
			mga_storm_pad(mdev->storm_list, PAGE_SIZE);
		}
		goto no_warp;
	}

	/* The WARP pipes need 256 byte alignment, both areas are page aligned */
	if (mdev->agp_mem) {
		mdev->warp_cpu = mdev->agp_dma_cpu + MGA_AGP_DMA_WARP_OFS;
		mdev->warp_bus = mdev->agp_dma_bus + MGA_AGP_DMA_WARP_OFS;
	} else {
		/* Without AGP the WARP reads its microcode from local video
		 * memory (WMODE has no WAGP bit set), so WIADDR is a VRAM
		 * offset: keep the microcode in a pinned VRAM buffer, not in
		 * system memory (which the WARP cannot reach over PCI). */
		void __iomem *vcpu;

		ret = mga_bo_create_pinned_anywhere(mdev, MGA_WARP_UCODE_SIZE,
						    &mdev->warp_bo);
		if (ret)
			return ret;
		mdev->warp_bus = mga_bo_vram_offset(mdev->warp_bo);
		vcpu = ioremap_wc(mdev->fb_base + mdev->warp_bus,
				  MGA_WARP_UCODE_SIZE);
		if (!vcpu) {
			mga_bo_put(mdev->warp_bo);
			mdev->warp_bo = NULL;
			return -ENOMEM;
		}
		mdev->warp_cpu = (void __force *)vcpu;
	}

	ret = mga_warp_install_microcode(mdev);
	if (ret < 0) {
		drm_err(&mdev->drm, "failed to install WARP ucode: %d\n", ret);
		return ret;
	}

	ret = mga_warp_init(mdev);
	if (ret < 0) {
		drm_err(&mdev->drm, "failed to init WARP engine: %d\n", ret);
		return ret;
	}

no_warp:
	if (mdev->sgram)
		mdev->clear_cmd = MGA_DWGCTL_CLEAR | MGA_ATYPE_BLK;
	else
		mdev->clear_cmd = MGA_DWGCTL_CLEAR | MGA_ATYPE_RSTR;
	/* The 1064SG/2164W cannot disable the clipper, bit 31 is reserved */
	if (mga_is_storm(mdev))
		mdev->clear_cmd &= ~MGA_CLIPDIS;

	mdev->warp_pipe = ~0;
	mdev->prim_tail = 0;
	mdev->dma_started = false;
	mdev->vtx_next = 0;

	mga_dma_save_swap(mdev);
	mga_do_wait_for_idle(mdev);
	return 0;
}

void mga_dma_fini(struct mga_device *mdev)
{
	mutex_lock(&mdev->submit_lock);
	if (mga_seq_wait(mdev, mdev->seq_queued))
		mga_engine_reset(mdev);
	mutex_unlock(&mdev->submit_lock);
	if (mdev->pio_wq) {
		destroy_workqueue(mdev->pio_wq);
		mdev->pio_wq = NULL;
	}
	if (mdev->warp_bo) {
		iounmap((void __iomem *)mdev->warp_cpu);
		mdev->warp_cpu = NULL;
		mga_bo_put(mdev->warp_bo);
		mdev->warp_bo = NULL;
	}
	if (mdev->vtx_bo) {
		iounmap((void __iomem *)mdev->vtx[0].cpu);
		mga_bo_put(mdev->vtx_bo);
		mdev->vtx_bo = NULL;
	}
}

/* ================================================================
 * Statistics
 */

static int mga_stats_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct mga_device *mdev = to_mga_device(entry->dev);
	struct mga_stats *st = &mdev->stats;
	static const char * const pl[3] = { "system", "agp", "vram" };
	int i, j;

	seq_printf(m, "seq_queued %llu\nseq_emitted %llu\nseq_retired %llu\n",
		   mdev->seq_queued, mdev->seq_emitted, mdev->seq_retired);
	seq_printf(m, "status 0x%08x\ndwgsync 0x%08x\nprimaddress 0x%08x\nprimend 0x%08x\n",
		   MGA_READ(MGA_STATUS), MGA_READ(MGA_DWGSYNC),
		   MGA_READ(MGA_PRIMADDRESS), MGA_READ(MGA_PRIMEND));

	seq_printf(m, "submits %lld\nbatches %lld\ncmd_bytes %lld\nvtx_bytes %lld\n",
		   atomic64_read(&st->submits), atomic64_read(&st->batches),
		   atomic64_read(&st->cmd_bytes), atomic64_read(&st->vtx_bytes));
	seq_printf(m, "submit_ns %lld\nvalidate_ns %lld\nkick_wait_ns %lld\nmove_ns %lld\n",
		   atomic64_read(&st->submit_ns), atomic64_read(&st->validate_ns),
		   atomic64_read(&st->kick_wait_ns), atomic64_read(&st->move_ns));
	seq_printf(m, "seq_wait_ns %lld\nidle_poll_ns %lld\ncopy_ns %lld\ngpu_starved_ns %lld\n",
		   atomic64_read(&st->seq_wait_ns), atomic64_read(&st->idle_poll_ns),
		   atomic64_read(&st->copy_ns), atomic64_read(&st->gpu_starved_ns));
	seq_printf(m, "engine_acquires %lld\nengine_held_ns %lld\n",
		   atomic64_read(&st->engine_acquires), atomic64_read(&st->engine_held_ns));
	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++)
			if (atomic64_read(&st->moves[i][j]))
				seq_printf(m, "move_%s_%s %lld %lld %lld\n", pl[i], pl[j],
					   atomic64_read(&st->moves[i][j]),
					   atomic64_read(&st->move_bytes[i][j]),
					   atomic64_read(&st->move_pair_ns[i][j]));
	seq_printf(m, "evictions %lld\n", atomic64_read(&st->evictions));
	seq_printf(m, "scanout_pins %u\n", READ_ONCE(mdev->scanout_nr));
	return 0;
}

/* ================================================================
 * Bus master bring-up probe of the 1064SG/2164W
 *
 * "step [count]" written to storm_dma_probe runs one stage on the idle
 * engine, the primary list in the format of the Win9x HAL (32 byte
 * entries, only PRIMEND advanced):
 *   1 pad entry, 2 marker fill in the primary list, 3 secondary of pads,
 *   4 marker fill from a secondary, 5 two secondary entries, 6 count
 *   raster fills of the marker page from a secondary
 */

#define MGA_PROBE_POLL_US	20000

struct mga_storm_probe {
	struct mga_device *mdev;
	__le32 *list, *sec;
	dma_addr_t list_bus, sec_bus;
	u32 entry, sec_tail;
};

static void mga_probe_block(__le32 *p, u32 r0, u32 v0, u32 r1, u32 v1,
			    u32 r2, u32 v2, u32 r3, u32 v3)
{
	p[0] = cpu_to_le32(DMAREG(r0) | DMAREG(r1) << 8 | DMAREG(r2) << 16 |
			   DMAREG(r3) << 24);
	p[1] = cpu_to_le32(v0);
	p[2] = cpu_to_le32(v1);
	p[3] = cpu_to_le32(v2);
	p[4] = cpu_to_le32(v3);
}

static void mga_probe_sec(struct mga_storm_probe *pr, u32 r0, u32 v0, u32 r1,
			  u32 v1, u32 r2, u32 v2, u32 r3, u32 v3)
{
	mga_probe_block(pr->sec + pr->sec_tail / 4, r0, v0, r1, v1, r2, v2, r3, v3);
	pr->sec_tail += DMA_BLOCK_SIZE;
}

/* Wait for the fetch to reach PRIMEND and the engine to go idle */
static int mga_probe_wait(struct mga_storm_probe *pr, const char *what)
{
	struct mga_device *mdev = pr->mdev;
	u32 end = pr->list_bus + pr->entry, addr = 0, status = 0, id = 0;
	u32 fmin = MGA_FIFOCOUNT_MASK, ended = 0, samples = 0;
	int us;

	for (us = 0; us < MGA_PROBE_POLL_US; us += 10) {
		fmin = min(fmin, MGA_READ(MGA_FIFOSTATUS) & MGA_FIFOCOUNT_MASK);
		addr = MGA_READ(MGA_PRIMADDRESS) & ~3;
		status = MGA_READ(MGA_STATUS);
		if (addr == end && !(status & MGA_DWGENGSTS))
			break;
		samples++;
		ended += !!(status & MGA_ENDPRDMASTS);
		udelay(10);
	}
	drm_info(&mdev->drm, "probe %s: end of primary DMA in %u of %u busy samples\n",
		 what, ended, samples);
	pci_read_config_dword(to_pci_dev(mdev->drm.dev), PCI_VENDOR_ID, &id);
	drm_info(&mdev->drm, "probe %s: %s after %d us, primary 0x%08x of 0x%08x, status 0x%08x, fifo 0x%08x min free %u, id 0x%08x\n",
		 what, us < MGA_PROBE_POLL_US ? "done" : "TIMEOUT", us, addr, end,
		 status, MGA_READ(MGA_FIFOSTATUS), fmin, id);
	return us < MGA_PROBE_POLL_US ? 0 : -ETIMEDOUT;
}

/* An ended primary DMA (STATUS bit 17) only restarts through PRIMADDRESS */
static int mga_probe_kick(struct mga_storm_probe *pr, u32 len, const char *what)
{
	struct mga_device *mdev = pr->mdev;
	u32 start = pr->list_bus + pr->entry, st;

	pr->entry += len;
	wmb();
	st = MGA_READ(MGA_STATUS);
	if (mga_storm_ended(st)) {
		MGA_WRITE(MGA_PRIMADDRESS, start | MGA_DMA_GENERAL);
		MGA_WRITE(MGA_PRIMEND, start);
	}
	MGA_WRITE(MGA_PRIMEND, pr->list_bus + pr->entry);
	return mga_probe_wait(pr, what);
}

/* One 32 byte primary entry, the HAL pads with a zero header */
static int mga_probe_entry(struct mga_storm_probe *pr, bool secondary,
			   const char *what)
{
	__le32 *p = pr->list + pr->entry / 4;
	u32 sec = pr->sec_bus + pr->sec_tail;

	memset(p, 0, 32);
	if (secondary)
		mga_probe_block(p, MGA_SECADDRESS, pr->sec_bus | MGA_DMA_GENERAL,
				MGA_SECEND, sec, MGA_DMAPAD, 0, MGA_DMAPAD, 0);
	else
		mga_probe_block(p, MGA_DMAPAD, 0, MGA_DMAPAD, 0, MGA_DMAPAD, 0,
				MGA_DMAPAD, 0);
	return mga_probe_kick(pr, 32, what);
}

/* The secondary blocks copied into the primary list, padded to whole
 * blocks ending 32 byte aligned
 */
static int mga_probe_inline(struct mga_storm_probe *pr, const char *what)
{
	__le32 *p = pr->list + pr->entry / 4;
	u32 len = pr->sec_tail;

	memcpy(p, pr->sec, len);
	while (len % 32) {
		mga_probe_block(p + len / 4, MGA_DMAPAD, 0, MGA_DMAPAD, 0,
				MGA_DMAPAD, 0, MGA_DMAPAD, 0);
		len += DMA_BLOCK_SIZE;
	}
	return mga_probe_kick(pr, len, what);
}

static void mga_probe_marker_fill(struct mga_storm_probe *pr, u32 val, u32 rows,
				  u32 atype)
{
	u32 org = pr->mdev->marker_offset / 4;

	mga_probe_sec(pr, MGA_MACCESS, MGA_MA_PWIDTH_32 | MGA_MA_NODITHER,
		      MGA_PITCH, 512, MGA_YDSTORG, org, MGA_PLNWT, 0xffffffff);
	mga_probe_sec(pr, MGA_CXBNDRY, 511 << 16, MGA_YTOP, org,
		      MGA_YBOT, org + 512 * (rows - 1), MGA_FCOL, val);
	mga_probe_sec(pr, MGA_YDSTLEN, rows, MGA_FXBNDRY, 512 << 16, MGA_DMAPAD, 0,
		      MGA_DWGCTL + MGA_EXEC, (MGA_DWGCTL_CLEAR & ~MGA_CLIPDIS) | atype);
}

static int mga_probe_check_marker(struct mga_storm_probe *pr, u32 want)
{
	struct mga_device *mdev = pr->mdev;
	u32 m = 0;
	int us;

	for (us = 0; us < 2000; us += 10) {
		mga_flush_host_read_cache(mdev);
		m = ioread32(mdev->marker);
		if (m == want)
			break;
		udelay(10);
	}
	drm_info(&mdev->drm, "probe marker 0x%08x after %d us, want 0x%08x, status 0x%08x\n",
		 m, us, want, MGA_READ(MGA_STATUS));
	return m == want ? 0 : -EIO;
}

static int mga_storm_probe_run(struct mga_device *mdev, u32 step, u32 count)
{
	struct device *dev = mdev->drm.dev;
	struct mga_storm_probe pr = { .mdev = mdev };
	u32 old, i, rows = PAGE_SIZE / 4 / 512;
	unsigned long flags;
	int ret;

	pr.list = dma_alloc_coherent(dev, PAGE_SIZE, &pr.list_bus, GFP_KERNEL);
	pr.sec = dma_alloc_coherent(dev, 16 * PAGE_SIZE, &pr.sec_bus, GFP_KERNEL);
	if (!pr.list || !pr.sec) {
		ret = -ENOMEM;
		goto out;
	}
	memset(pr.list, 0, PAGE_SIZE);
	old = ioread32(mdev->marker);

	spin_lock_irqsave(&mdev->hw_lock, flags);
	mga_dma_noswap(mdev);
	MGA_WRITE(MGA_PRIMADDRESS, pr.list_bus | MGA_DMA_GENERAL);
	MGA_WRITE(MGA_PRIMEND, pr.list_bus);
	spin_unlock_irqrestore(&mdev->hw_lock, flags);
	drm_info(&mdev->drm, "probe step %u count %u: list 0x%llx, secondary 0x%llx, status 0x%08x, fifo 0x%08x\n",
		 step, count, (u64)pr.list_bus, (u64)pr.sec_bus,
		 MGA_READ(MGA_STATUS), MGA_READ(MGA_FIFOSTATUS));

	/* Step 0: the same fill by CPU through the pseudo-DMA window */
	if (!step) {
		u32 n;

		mga_probe_marker_fill(&pr, 0xa5a50000, 1, MGA_ATYPE_RPL);
		for (n = 0; n < pr.sec_tail / 4; n++)
			writel(le32_to_cpu(pr.sec[n]), mdev->mmio + n * 4);
		ret = mga_probe_check_marker(&pr, 0xa5a50000);
		goto restore;
	}

	ret = mga_probe_entry(&pr, false, "pad entry");
	if (ret || step < 2)
		goto restore;

	mga_probe_marker_fill(&pr, 0xa5a50002, 1, MGA_ATYPE_RPL);
	ret = mga_probe_inline(&pr, "primary marker");
	if (!ret)
		ret = mga_probe_check_marker(&pr, 0xa5a50002);
	if (ret || step < 3)
		goto restore;

	pr.sec_tail = 0;
	mga_probe_sec(&pr, MGA_DMAPAD, 0, MGA_DMAPAD, 0, MGA_DMAPAD, 0, MGA_DMAPAD, 0);
	mga_probe_sec(&pr, MGA_DMAPAD, 0, MGA_DMAPAD, 0, MGA_DMAPAD, 0, MGA_DMAPAD, 0);
	ret = mga_probe_entry(&pr, true, "secondary pads");
	if (ret || step < 4)
		goto restore;

	pr.sec_tail = 0;
	mga_probe_marker_fill(&pr, 0xa5a50004, 1, MGA_ATYPE_RPL);
	ret = mga_probe_entry(&pr, true, "secondary marker");
	if (!ret)
		ret = mga_probe_check_marker(&pr, 0xa5a50004);
	if (ret || step < 5)
		goto restore;

	for (i = 0; i < 2; i++) {
		pr.sec_tail = 0;
		mga_probe_marker_fill(&pr, 0xa5a50040 + i, 1, MGA_ATYPE_RPL);
		ret = mga_probe_entry(&pr, true, "ring marker");
		if (!ret)
			ret = mga_probe_check_marker(&pr, 0xa5a50040 + i);
		if (ret)
			goto restore;
	}
	if (step < 6)
		goto restore;

	/* The engine fills slower than the FIFO is fed: back pressure */
	pr.sec_tail = 0;
	count = clamp(count, 1u, (16 * PAGE_SIZE / DMA_BLOCK_SIZE - 3) / 3);
	for (i = 0; i < count; i++)
		mga_probe_marker_fill(&pr, 0xa5a60000 + i, rows, MGA_ATYPE_RSTR);
	ret = mga_probe_entry(&pr, true, "fifo pressure");
	if (!ret)
		ret = mga_probe_check_marker(&pr, 0xa5a60000 + count - 1);

restore:
	if (ret == -ETIMEDOUT)
		drm_err(&mdev->drm, "probe step %u did not complete, reload or power cycle\n", step);
	else
		iowrite32(old, mdev->marker);
out:
	if (pr.sec && ret != -ETIMEDOUT)
		dma_free_coherent(dev, 16 * PAGE_SIZE, pr.sec, pr.sec_bus);
	if (pr.list && ret != -ETIMEDOUT)
		dma_free_coherent(dev, PAGE_SIZE, pr.list, pr.list_bus);
	return ret;
}

static ssize_t mga_storm_probe_write(struct file *f, const char __user *ubuf,
				     size_t len, loff_t *pos)
{
	struct mga_device *mdev = f->private_data;
	u32 step, count = 1;
	char buf[32];
	int ret;

	if (len >= sizeof(buf) || copy_from_user(buf, ubuf, len))
		return -EINVAL;
	buf[len] = 0;
	if (sscanf(buf, "%u %u", &step, &count) < 1)
		return -EINVAL;

	mutex_lock(&mdev->submit_lock);
	if (mdev->pio_wq)
		flush_workqueue(mdev->pio_wq);
	if (mdev->seq_retired != mdev->seq_queued || !mga_is_idle(mdev) ||
	    !mdev->marker)
		ret = -EBUSY;
	else
		ret = mga_storm_probe_run(mdev, step, count);
	mutex_unlock(&mdev->submit_lock);
	return ret ? ret : len;
}

static const struct file_operations mga_storm_probe_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = mga_storm_probe_write,
};

void mga_stats_init(struct mga_device *mdev)
{
	drm_debugfs_add_file(&mdev->drm, "mga_stats", mga_stats_show, NULL);
	if (mga_is_storm(mdev))
		debugfs_create_file("storm_dma_probe", 0200, mdev->drm.debugfs_root,
				    mdev, &mga_storm_probe_fops);
}
