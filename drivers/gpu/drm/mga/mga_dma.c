/* mga_dma.c -- DMA support for mga g200/g400 -*- linux-c -*-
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

#include "mga_drv.h"

#define MGA_DEFAULT_USEC_TIMEOUT	10000

/* ================================================================
 * Engine control
 */

int mga_do_wait_for_idle(struct mga_device *mdev)
{
	u32 status = 0;
	int i;

	for (i = 0; i < MGA_DEFAULT_USEC_TIMEOUT; i++) {
		if (mga_is_idle(mdev)) {
			MGA_WRITE8(MGA_CRTC_INDEX, 0);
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

	drm_err(&mdev->drm, "engine lockup, resetting (status 0x%08x)\n",
		MGA_READ(MGA_STATUS));

	spin_lock_irqsave(&mdev->hw_lock, flags);
	MGA_WRITE(MGA_IEN, 0);
	MGA_WRITE(MGA_RST, MGA_SOFTRESET);
	udelay(200);
	MGA_WRITE(MGA_RST, 0);
	udelay(200);
	MGA_WRITE(MGA_ICLEAR, ~0);
	MGA_WRITE(MGA_IEN, MGA_SOFTRAPIEN);
	spin_unlock_irqrestore(&mdev->hw_lock, flags);

	mga_warp_init(mdev);
	mdev->warp_pipe = ~0;
	mdev->prim_half = 0;
	mdev->prim_tail = 0;
	mdev->dma_started = false;

	mga_fence_fail_all(mdev);
}

/* ================================================================
 * Primary DMA stream
 *
 * Batches are built into one half of the primary buffer while the engine
 * executes the other half.  Each batch ends with a DWGSYNC tag carrying its
 * sequence number and a soft trap, the engine is idle before the next batch
 * is started.
 */

static void mga_ring_trailer(struct mga_device *mdev, u64 seq)
{
	DMA_BLOCK(MGA_DMAPAD, 0x00000000,
		  MGA_DMAPAD, 0x00000000,
		  MGA_DWGSYNC, MGA_SYNC_TAG(seq & MGA_SYNC_SEQ_MASK),
		  MGA_SOFTRAP, 0x00000000);

	/* The engine reads ahead, see page 4-16 of the G400 manual */
	DMA_BLOCK(MGA_DMAPAD, 0x00000000,
		  MGA_DMAPAD, 0x00000000,
		  MGA_DMAPAD, 0x00000000, MGA_DMAPAD, 0x00000000);
}

void mga_ring_block(struct mga_device *mdev, u32 reg0, u32 val0,
		    u32 reg1, u32 val1, u32 reg2, u32 val2, u32 reg3, u32 val3)
{
	__le32 *p = (__le32 *)(mdev->prim_cpu + mdev->prim_half *
			       MGA_PRIM_HALF_SIZE + mdev->prim_tail);

	/* The engine fetches little-endian, independent of the host */
	p[0] = cpu_to_le32((DMAREG(reg0) << 0) | (DMAREG(reg1) << 8) |
			   (DMAREG(reg2) << 16) | (DMAREG(reg3) << 24));
	p[1] = cpu_to_le32(val0);
	p[2] = cpu_to_le32(val1);
	p[3] = cpu_to_le32(val2);
	p[4] = cpu_to_le32(val3);
	mdev->prim_tail += DMA_BLOCK_SIZE;
}

int mga_wait_idle_locked(struct mga_device *mdev)
{
	int ret;

	ret = mga_seq_wait(mdev, mdev->seq_emitted);
	if (!ret)
		ret = mga_do_wait_for_idle(mdev);
	if (ret) {
		mga_engine_reset(mdev);
		return -EIO;
	}
	return 0;
}

/* Our DMA data is little-endian, keep the engine from swapping it */
static void mga_dma_noswap(struct mga_device *mdev)
{
	u32 opmode = MGA_READ(MGA_OPMODE);

	if (opmode & MGA_OPMODE_DMADATASIZ_MASK)
		MGA_WRITE(MGA_OPMODE, opmode & ~MGA_OPMODE_DMADATASIZ_MASK);
}

/* Hand the DMA swapping of the display driver back for its own transfers */
void mga_dma_restore_swap(struct mga_device *mdev)
{
	u32 opmode = MGA_READ(MGA_OPMODE) & ~MGA_OPMODE_DMADATASIZ_MASK;

	MGA_WRITE(MGA_OPMODE, opmode | mdev->ddx_dmadatasiz);
}

void mga_dma_save_swap(struct mga_device *mdev)
{
	mdev->ddx_dmadatasiz = MGA_READ(MGA_OPMODE) & MGA_OPMODE_DMADATASIZ_MASK;
}

int mga_ring_kick(struct mga_device *mdev)
{
	u32 start = mdev->prim_bus + mdev->prim_half * MGA_PRIM_HALF_SIZE;
	unsigned long flags;
	u64 seq;
	int ret;

	if (!mdev->prim_tail)
		return 0;

	seq = mdev->seq_emitted + 1;
	mga_ring_trailer(mdev, seq);

	ret = mga_wait_idle_locked(mdev);
	if (ret)
		return ret;

	/* Make the batch visible before the engine fetches it */
	wmb();

	spin_lock_irqsave(&mdev->hw_lock, flags);
	mga_dma_noswap(mdev);
	MGA_WRITE(MGA_PRIMADDRESS, start | MGA_DMA_GENERAL);
	MGA_WRITE(MGA_PRIMEND, (start + mdev->prim_tail) | mdev->dma_access);
	spin_unlock_irqrestore(&mdev->hw_lock, flags);
	mdev->dma_started = true;

	spin_lock_irqsave(&mdev->fence_lock, flags);
	mdev->seq_emitted = seq;
	mdev->last_progress = jiffies;
	spin_unlock_irqrestore(&mdev->fence_lock, flags);
	mod_timer(&mdev->fence_timer, jiffies + msecs_to_jiffies(10));

	mdev->prim_half ^= 1;
	mdev->prim_tail = 0;
	return 0;
}

int mga_ring_begin(struct mga_device *mdev, unsigned int nblocks)
{
	/* Two blocks are always kept for the batch trailer */
	u32 need = (nblocks + 2) * DMA_BLOCK_SIZE;

	if (WARN_ON(need > MGA_PRIM_HALF_SIZE))
		return -EINVAL;

	if (mdev->prim_tail + need > MGA_PRIM_HALF_SIZE)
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
	if (c->seqno == mdev->seq_emitted + 1) {
		ret = mga_ring_kick(mdev);
		if (ret)
			return ret;
	}

	if (!mga_seq_retired(mdev, c->seqno)) {
		ret = mga_wait_idle_locked(mdev);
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

	if (mdev->agp_mem) {
		/* One contiguous area in the aperture, set up by mga_agp_init */
		mdev->prim_cpu = mdev->agp_dma_cpu;
		mdev->prim_bus = mdev->agp_dma_bus;
		for (i = 0; i < MGA_VTX_CHUNKS; i++) {
			u32 ofs = 2 * MGA_PRIM_HALF_SIZE + i * MGA_VTX_CHUNK_SIZE;

			mdev->vtx[i].cpu = mdev->agp_dma_cpu + ofs;
			mdev->vtx[i].bus = mdev->agp_dma_bus + ofs;
			mdev->vtx[i].seqno = 0;
		}
	} else {
		dma_addr_t bus;

		mdev->prim_cpu = dmam_alloc_coherent(dev, 2 * MGA_PRIM_HALF_SIZE,
						     &bus, GFP_KERNEL);
		if (!mdev->prim_cpu)
			return -ENOMEM;
		mdev->prim_bus = bus;

		for (i = 0; i < MGA_VTX_CHUNKS; i++) {
			mdev->vtx[i].cpu = dmam_alloc_coherent(dev,
							       MGA_VTX_CHUNK_SIZE,
							       &bus, GFP_KERNEL);
			if (!mdev->vtx[i].cpu)
				return -ENOMEM;
			mdev->vtx[i].bus = bus;
			mdev->vtx[i].seqno = 0;
		}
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

	if (mdev->sgram)
		mdev->clear_cmd = MGA_DWGCTL_CLEAR | MGA_ATYPE_BLK;
	else
		mdev->clear_cmd = MGA_DWGCTL_CLEAR | MGA_ATYPE_RSTR;

	mdev->warp_pipe = ~0;
	mdev->prim_half = 0;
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
	if (mga_seq_wait(mdev, mdev->seq_emitted))
		mga_engine_reset(mdev);
	mutex_unlock(&mdev->submit_lock);
}
