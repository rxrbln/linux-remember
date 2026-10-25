/* mach64_dma.c -- DMA support for mach64 (Rage Pro) driver -*- linux-c -*- */
/*
 * \file mach64_dma.c
 * DMA support for mach64 (Rage Pro) driver
 *
 * \author Gareth Hughes <gareth@valinux.com>
 * \author Frank C. Earl <fearl@airmail.net>
 * \author Leif Delgass <ldelgass@retinalburn.net>
 * \author José Fonseca <j_r_fonseca@yahoo.co.uk>
 */

/*
 * Copyright 2000 Gareth Hughes
 * Copyright 2002 Frank C. Earl
 * Copyright 2002-2003 Leif Delgass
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
 * THE COPYRIGHT OWNER(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/seq_file.h>

#include <drm/drm_debugfs.h>

#include "mach64_drv.h"

#define MACH64_USEC_TIMEOUT	100000

/* ================================================================
 * Engine control
 */

/* The command FIFO has 16 entries, each pending one sets a bit */
static int mach64_do_wait_for_fifo(struct mach64_device *mdev, int entries)
{
	u32 slots = 0;
	int i;

	for (i = 0; i < MACH64_USEC_TIMEOUT; i++) {
		slots = MACH64_READ(MACH64_FIFO_STAT) & MACH64_FIFO_SLOT_MASK;
		if (slots <= (0x8000 >> entries))
			return 0;
		udelay(1);
	}

	drm_dbg_driver(&mdev->drm, "wait for fifo failed, slots=0x%x\n", slots);
	return -EBUSY;
}

int mach64_do_wait_for_idle(struct mach64_device *mdev)
{
	int i, ret;

	ret = mach64_do_wait_for_fifo(mdev, 16);
	if (ret)
		return ret;

	for (i = 0; i < MACH64_USEC_TIMEOUT; i++) {
		if (!(MACH64_READ(MACH64_GUI_STAT) & MACH64_GUI_ACTIVE))
			return 0;
		udelay(1);
	}

	drm_dbg_driver(&mdev->drm, "wait for idle failed, GUI_STAT=0x%08x\n",
		       MACH64_READ(MACH64_GUI_STAT));
	return -EBUSY;
}

void mach64_engine_reset(struct mach64_device *mdev)
{
	unsigned long flags;
	u32 tmp;

	drm_err(&mdev->drm, "engine lockup, resetting (GUI_STAT 0x%08x, BM_GUI_TABLE 0x%08x)\n",
		MACH64_READ(MACH64_GUI_STAT), MACH64_READ(MACH64_BM_GUI_TABLE));
	atomic64_inc(&mdev->stats.resets);

	spin_lock_irqsave(&mdev->hw_lock, flags);

	/* Kill off any outstanding DMA transfers */
	tmp = MACH64_READ(MACH64_BUS_CNTL);
	MACH64_WRITE(MACH64_BUS_CNTL, tmp | MACH64_BUS_MASTER_DIS);

	/* Reset the GUI engine (high to low transition) */
	tmp = MACH64_READ(MACH64_GEN_TEST_CNTL);
	MACH64_WRITE(MACH64_GEN_TEST_CNTL, tmp & ~MACH64_GUI_ENGINE_ENABLE);
	tmp = MACH64_READ(MACH64_GEN_TEST_CNTL);
	MACH64_WRITE(MACH64_GEN_TEST_CNTL, tmp | MACH64_GUI_ENGINE_ENABLE);

	/* Clear FIFO and host errors that may keep the engine locked */
	tmp = MACH64_READ(MACH64_BUS_CNTL);
	MACH64_WRITE(MACH64_BUS_CNTL, tmp | MACH64_BUS_FIFO_ERR_ACK |
		     MACH64_BUS_HOST_ERR_ACK);

	MACH64_WRITE(MACH64_SRC_CNTL, 0);
	spin_unlock_irqrestore(&mdev->hw_lock, flags);

	mdev->tail = 0;
	mdev->hw_dirty = true;

	/* Queued batches are dropped and fail with the started ones */
	spin_lock_irqsave(&mdev->fence_lock, flags);
	mdev->seq_emitted = mdev->seq_queued;
	spin_unlock_irqrestore(&mdev->fence_lock, flags);

	mach64_fence_fail_all(mdev);
}

/* Bus mastering setup, lost on engine reset and display driver use */
static int mach64_hw_setup(struct mach64_device *mdev)
{
	u32 tmp;
	int ret;

	ret = mach64_do_wait_for_idle(mdev);
	if (ret)
		return ret;

	/* Changing the FIFO size from the default causes problems with DMA,
	 * it must be empty to change the depth
	 */
	tmp = MACH64_READ(MACH64_GUI_CNTL);
	if ((tmp & MACH64_CMDFIFO_SIZE_MASK) != MACH64_CMDFIFO_SIZE_128) {
		MACH64_WRITE(MACH64_GUI_CNTL, (tmp & ~MACH64_CMDFIFO_SIZE_MASK) |
			     MACH64_CMDFIFO_SIZE_128);
		ret = mach64_do_wait_for_idle(mdev);
		if (ret)
			return ret;
	}

	tmp = MACH64_READ(MACH64_BUS_CNTL);
	MACH64_WRITE(MACH64_BUS_CNTL, (tmp & ~MACH64_BUS_MASTER_DIS) |
		     MACH64_BUS_EXT_REG_EN);

	mach64_agp_setup(mdev);
	mach64_irq_enable(mdev);
	mdev->hw_dirty = false;
	return 0;
}

/* Stop bus mastering for MMIO use of the engine, the engine is idle */
void mach64_dma_stop(struct mach64_device *mdev)
{
	unsigned long flags;

	spin_lock_irqsave(&mdev->hw_lock, flags);
	MACH64_WRITE(MACH64_SRC_CNTL, 0);
	spin_unlock_irqrestore(&mdev->hw_lock, flags);
	mdev->hw_dirty = true;
}

/* ================================================================
 * Batches
 *
 * Batches are register write streams built into one of the slots while
 * the engine executes another one.  Each slot owns a fixed range of the
 * descriptor table, a finished batch gets its descriptors with the end of
 * list flag on the last one.  The bus master stops there; a finished batch
 * queues behind the running one and is started on the idle engine by the
 * fence processing, so descriptors are never modified while fetched.
 */

static struct mach64_slot *mach64_build_slot(struct mach64_device *mdev)
{
	return &mdev->slot[(mdev->seq_queued + 1) % MACH64_SLOTS];
}

void mach64_out_reg(struct mach64_device *mdev, u32 reg, u32 val)
{
	struct mach64_slot *slot = mach64_build_slot(mdev);
	__le32 *p = slot->cpu + mdev->tail / 4;

	/* The engine fetches little-endian, independent of the host */
	p[0] = cpu_to_le32(DMAREG(reg));
	p[1] = cpu_to_le32(val);
	mdev->tail += 2 * sizeof(u32);
}

/* n consecutive registers starting at reg */
void mach64_out_regs(struct mach64_device *mdev, u32 reg, unsigned int n,
		     const u32 *vals)
{
	struct mach64_slot *slot = mach64_build_slot(mdev);
	__le32 *p = slot->cpu + mdev->tail / 4;
	unsigned int i;

	p[0] = cpu_to_le32(DMAREG(reg) | ((n - 1) << 16));
	for (i = 0; i < n; i++)
		p[1 + i] = cpu_to_le32(vals[i]);
	mdev->tail += (n + 1) * sizeof(u32);
}

/* Copy an already little-endian register stream */
void mach64_out_le(struct mach64_device *mdev, const void *data,
		   unsigned int ndw)
{
	struct mach64_slot *slot = mach64_build_slot(mdev);

	memcpy(slot->cpu + mdev->tail / 4, data, ndw * sizeof(u32));
	mdev->tail += ndw * sizeof(u32);
}

/* True once the running batch reached its end of list and drained */
bool mach64_batch_done(struct mach64_device *mdev)
{
	struct mach64_slot *slot = &mdev->slot[mdev->seq_emitted % MACH64_SLOTS];
	u32 gui_active, head;

	lockdep_assert_held(&mdev->hw_lock);

	/* GUI_ACTIVE must be read before BM_GUI_TABLE, which points past
	 * the descriptor being processed
	 */
	gui_active = MACH64_READ(MACH64_GUI_STAT) & MACH64_GUI_ACTIVE;
	head = MACH64_READ(MACH64_BM_GUI_TABLE) & 0xfffffff0;
	if (gui_active || head != slot->end)
		return false;
	return !(MACH64_READ(MACH64_FIFO_STAT) & MACH64_FIFO_SLOT_MASK);
}

/* Start the oldest queued batch once the started ones retired, fence_lock held */
void mach64_dma_start_pending(struct mach64_device *mdev)
{
	unsigned long flags;
	u32 first;
	u64 seq;

	lockdep_assert_held(&mdev->fence_lock);

	if (mdev->seq_queued == mdev->seq_emitted ||
	    mdev->seq_retired != mdev->seq_emitted)
		return;

	seq = mdev->seq_emitted + 1;
	first = (seq % MACH64_SLOTS) * MACH64_SLOT_DESCS;

	spin_lock_irqsave(&mdev->hw_lock, flags);
	MACH64_WRITE(MACH64_BM_GUI_TABLE_CMD, (mdev->ring_bus + first * 16) |
		     MACH64_CIRCULAR_BUF_SIZE_16KB);
	MACH64_WRITE(MACH64_SRC_CNTL, MACH64_SRC_BM_ENABLE | MACH64_SRC_BM_SYNC |
		     MACH64_SRC_BM_OP_SYSTEM_TO_REG);
	/* Kick off the transfer */
	MACH64_WRITE(MACH64_DST_HEIGHT_WIDTH, 0);
	spin_unlock_irqrestore(&mdev->hw_lock, flags);

	mdev->seq_emitted = seq;
	mdev->last_progress = jiffies;
	atomic64_inc(&mdev->stats.batches);
	mod_timer(&mdev->fence_timer, jiffies + msecs_to_jiffies(10));
	mach64_poll_start(mdev);
}

/* Wait for a batch, resetting the engine when it locked up */
static int mach64_ring_wait(struct mach64_device *mdev, u64 seq)
{
	ktime_t t0 = ktime_get();
	int ret = mach64_seq_wait(mdev, seq);

	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)),
		     &mdev->stats.kick_wait_ns);
	if (ret) {
		mach64_engine_reset(mdev);
		return -EIO;
	}
	return 0;
}

int mach64_wait_idle_locked(struct mach64_device *mdev)
{
	int ret = mach64_ring_wait(mdev, mdev->seq_queued);

	if (!ret && mach64_do_wait_for_idle(mdev)) {
		mach64_engine_reset(mdev);
		ret = -EIO;
	}
	return ret;
}

int mach64_ring_kick(struct mach64_device *mdev)
{
	struct mach64_slot *slot;
	unsigned long flags;
	u32 first, n, i;
	__le32 *desc;
	u64 seq;
	int ret;

	if (!mdev->tail)
		return 0;

	/* Nothing runs or is queued while the setup is pending */
	if (mdev->hw_dirty) {
		ret = mach64_hw_setup(mdev);
		if (ret) {
			mach64_engine_reset(mdev);
			return -EIO;
		}
	}

	seq = mdev->seq_queued + 1;
	slot = &mdev->slot[seq % MACH64_SLOTS];
	slot->len = mdev->tail;

	first = (seq % MACH64_SLOTS) * MACH64_SLOT_DESCS;
	n = DIV_ROUND_UP(slot->len, MACH64_DMA_CHUNKSIZE);
	desc = mdev->ring_cpu + first * 4;
	for (i = 0; i < n; i++, desc += 4) {
		u32 bytes = min_t(u32, slot->len - i * MACH64_DMA_CHUNKSIZE,
				  MACH64_DMA_CHUNKSIZE);

		desc[MACH64_DMA_FRAME_BUF_OFFSET] =
			cpu_to_le32(MACH64_APERTURE_OFFSET + MACH64_BM_ADDR);
		desc[MACH64_DMA_SYS_MEM_ADDR] =
			cpu_to_le32(slot->bus + i * MACH64_DMA_CHUNKSIZE);
		desc[MACH64_DMA_COMMAND] =
			cpu_to_le32(bytes | MACH64_DMA_HOLD_OFFSET |
				    (i == n - 1 ? MACH64_DMA_EOL : 0));
		desc[MACH64_DMA_RESERVED] = 0;
	}
	slot->end = mdev->ring_bus + ((first + n) % MACH64_RING_ENTRIES) * 16;

	/* Make the batch visible before the engine fetches it */
	wmb();

	spin_lock_irqsave(&mdev->fence_lock, flags);
	mdev->seq_queued = seq;
	mach64_dma_start_pending(mdev);
	spin_unlock_irqrestore(&mdev->fence_lock, flags);

	mdev->tail = 0;

	/* The slot filled next may still hold an older batch */
	seq++;
	return seq > MACH64_SLOTS ? mach64_ring_wait(mdev, seq - MACH64_SLOTS) : 0;
}

int mach64_ring_begin(struct mach64_device *mdev, unsigned int ndw)
{
	u32 need = ndw * sizeof(u32);

	if (WARN_ON(need > MACH64_SLOT_SIZE))
		return -EINVAL;

	if (mdev->tail + need > MACH64_SLOT_SIZE)
		return mach64_ring_kick(mdev);
	return 0;
}

/* ================================================================
 * Initialization
 */

int mach64_dma_init(struct mach64_device *mdev)
{
	struct device *dev = mdev->drm.dev;
	int ret, i;

	BUILD_BUG_ON(MACH64_SLOT_SIZE / MACH64_DMA_CHUNKSIZE > MACH64_SLOT_DESCS);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* Coherent allocations are aligned to their size, as the table needs */
	mdev->ring_cpu = dmam_alloc_coherent(dev, MACH64_RING_SIZE,
					     &mdev->ring_bus, GFP_KERNEL);
	if (!mdev->ring_cpu)
		return -ENOMEM;
	if (mdev->ring_bus & (MACH64_RING_SIZE - 1)) {
		drm_err(&mdev->drm, "misaligned descriptor table %pad\n",
			&mdev->ring_bus);
		return -ENOMEM;
	}

	for (i = 0; i < MACH64_SLOTS; i++) {
		mdev->slot[i].cpu = dmam_alloc_coherent(dev, MACH64_SLOT_SIZE,
							&mdev->slot[i].bus,
							GFP_KERNEL);
		if (!mdev->slot[i].cpu)
			return -ENOMEM;
	}

	mdev->tail = 0;
	mdev->hw_dirty = true;
	return 0;
}

void mach64_dma_fini(struct mach64_device *mdev)
{
	mutex_lock(&mdev->submit_lock);
	if (mach64_seq_wait(mdev, mdev->seq_queued))
		mach64_engine_reset(mdev);
	else if (!mdev->engine_owner && !mach64_do_wait_for_idle(mdev))
		mach64_dma_stop(mdev);
	mutex_unlock(&mdev->submit_lock);
}

/* ================================================================
 * Statistics
 */

static int mach64_stats_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct mach64_device *mdev = to_mach64_device(entry->dev);
	struct mach64_stats *st = &mdev->stats;
	static const char * const pl[3] = { "system", "agp", "vram" };
	int i, j;

	seq_printf(m, "submits %lld\nbatches %lld\ncmd_bytes %lld\nvtx_bytes %lld\n",
		   atomic64_read(&st->submits), atomic64_read(&st->batches),
		   atomic64_read(&st->cmd_bytes), atomic64_read(&st->vtx_bytes));
	seq_printf(m, "submit_ns %lld\nvalidate_ns %lld\nkick_wait_ns %lld\nmove_ns %lld\n",
		   atomic64_read(&st->submit_ns), atomic64_read(&st->validate_ns),
		   atomic64_read(&st->kick_wait_ns), atomic64_read(&st->move_ns));
	seq_printf(m, "eol_irqs %lld\npolls %lld\nresets %lld\n",
		   atomic64_read(&st->eol_irqs), atomic64_read(&st->polls),
		   atomic64_read(&st->resets));
	seq_printf(m, "crtc_int_cntl 0x%08x\n", MACH64_READ(MACH64_CRTC_INT_CNTL));
	seq_printf(m, "engine_acquires %lld\nengine_held_ns %lld\n",
		   atomic64_read(&st->engine_acquires),
		   atomic64_read(&st->engine_held_ns));
	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++)
			if (atomic64_read(&st->moves[i][j]))
				seq_printf(m, "move_%s_%s %lld %lld\n", pl[i], pl[j],
					   atomic64_read(&st->moves[i][j]),
					   atomic64_read(&st->move_bytes[i][j]));
	return 0;
}

void mach64_stats_init(struct mach64_device *mdev)
{
	drm_debugfs_add_file(&mdev->drm, "mach64_stats", mach64_stats_show, NULL);
}
