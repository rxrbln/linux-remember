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

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/seq_file.h>

#include <drm/drm_debugfs.h>

#include "mga_drv.h"

#define MGA_DEFAULT_USEC_TIMEOUT	10000

static bool mga_storm_dma;
module_param_named(storm_dma, mga_storm_dma, bool, 0444);
MODULE_PARM_DESC(storm_dma, "Bus master DMA on the 1064SG/2164W instead of CPU writes to the pseudo-DMA window (experimental)");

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

/* Hand the DMA mode of the display driver back for its own transfers */
void mga_dma_restore_swap(struct mga_device *mdev)
{
	u32 opmode = MGA_READ(MGA_OPMODE) & ~mga_dma_opmode_mask(mdev);

	MGA_WRITE(MGA_OPMODE, opmode | mdev->ddx_dmadatasiz);
}

void mga_dma_save_swap(struct mga_device *mdev)
{
	mdev->ddx_dmadatasiz = MGA_READ(MGA_OPMODE) & mga_dma_opmode_mask(mdev);
}

/* Primary list of the 1064SG/2164W as traced from the Win9x HAL: the
 * batch runs as secondary buffer (general purpose packets), the soft trap
 * follows in the primary list, then a padding block for the read ahead
 */
static u32 mga_storm_list(struct mga_device *mdev, const struct mga_prim_slot *slot)
{
	static const u8 idx[3][4] = {
		{ DMAREG(MGA_SECADDRESS), DMAREG(MGA_SECEND),
		  DMAREG(MGA_DMAPAD), DMAREG(MGA_DMAPAD) },
		{ DMAREG(MGA_SOFTRAP), DMAREG(MGA_DMAPAD),
		  DMAREG(MGA_DMAPAD), DMAREG(MGA_DMAPAD) },
		{ DMAREG(MGA_DMAPAD), DMAREG(MGA_DMAPAD),
		  DMAREG(MGA_DMAPAD), DMAREG(MGA_DMAPAD) },
	};
	__le32 *p = mdev->storm_list;
	int i;

	memset(p, 0, 3 * DMA_BLOCK_SIZE);
	for (i = 0; i < 3; i++)
		p[5 * i] = cpu_to_le32(idx[i][0] | idx[i][1] << 8 |
				       idx[i][2] << 16 | idx[i][3] << 24);
	p[1] = cpu_to_le32(slot->bus | MGA_DMA_GENERAL);
	p[2] = cpu_to_le32(slot->bus + slot->len);
	wmb();
	return 3 * DMA_BLOCK_SIZE;
}

/* Start the oldest queued batch once the started ones retired, fence_lock held */
void mga_dma_start_pending(struct mga_device *mdev)
{
	struct mga_prim_slot *slot;
	unsigned long flags;
	u64 seq;

	lockdep_assert_held(&mdev->fence_lock);

	if (mdev->pio || mdev->seq_queued == mdev->seq_emitted ||
	    mdev->seq_retired != mdev->seq_emitted)
		return;

	seq = mdev->seq_emitted + 1;
	slot = &mdev->prim[seq % MGA_PRIM_SLOTS];

	spin_lock_irqsave(&mdev->hw_lock, flags);
	mga_dma_noswap(mdev);
	if (mdev->storm_list) {
		u32 len = mga_storm_list(mdev, slot);

		MGA_WRITE(MGA_PRIMADDRESS, mdev->storm_list_bus | MGA_DMA_GENERAL);
		MGA_WRITE(MGA_PRIMEND, mdev->storm_list_bus + len);
	} else {
		MGA_WRITE(MGA_PRIMADDRESS, slot->bus | MGA_DMA_GENERAL);
		MGA_WRITE(MGA_PRIMEND, (slot->bus + slot->len) | mdev->dma_access);
	}
	spin_unlock_irqrestore(&mdev->hw_lock, flags);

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
	/* Four blocks are always kept for the batch trailer */
	u32 need = (nblocks + 4) * DMA_BLOCK_SIZE;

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

		for (i = 0; i < MGA_VTX_CHUNKS && !mga_is_storm(mdev); i++) {
			mdev->vtx[i].cpu = dmam_alloc_coherent(dev,
							       MGA_VTX_CHUNK_SIZE,
							       &bus, GFP_KERNEL);
			if (!mdev->vtx[i].cpu)
				return -ENOMEM;
			mdev->vtx[i].bus = bus;
			mdev->vtx[i].seqno = 0;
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
		}
		goto no_warp;
	}

	/* The WARP pipes need 256 byte alignment, both areas are page aligned */
	if (mdev->agp_mem) {
		mdev->warp_cpu = mdev->agp_dma_cpu + MGA_AGP_DMA_WARP_OFS;
		mdev->warp_bus = mdev->agp_dma_bus + MGA_AGP_DMA_WARP_OFS;
	} else {
		dma_addr_t bus;

		mdev->warp_cpu = dmam_alloc_coherent(dev, MGA_WARP_UCODE_SIZE,
						     &bus, GFP_KERNEL);
		if (!mdev->warp_cpu)
			return -ENOMEM;
		mdev->warp_bus = bus;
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
	return 0;
}

void mga_stats_init(struct mga_device *mdev)
{
	drm_debugfs_add_file(&mdev->drm, "mga_stats", mga_stats_show, NULL);
}
