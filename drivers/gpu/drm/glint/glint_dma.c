// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Command DMA of the 3Dlabs GLINT driver.
 *
 * Batches of GLINT commands are built in DMA slots in host memory; each
 * batch ends with a chip specific trailer reporting its completion in the
 * output FIFOs.  A queued batch is started once the DMA engine fetched the
 * previous one.  The Gamma fetches through its page table of logical 4 KiB
 * pages, the slots are mapped back to back into its logical address space.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>

#include "glint_drv.h"

#define GLINT_USEC_TIMEOUT	10000
#define GLINT_TRAILER_DWORDS	6
#define GLINT_KICK_USEC		100

/* The FIFO space counts tag/data pairs (Gamma PRM p.13), n words is conservative */
bool glint_wait_fifo(struct glint_device *gdev, u32 n)
{
	int i;

	for (i = 0; i < GLINT_USEC_TIMEOUT; i++) {
		if (GLINT_READ(GLINT_INFIFOSPACE) >= n)
			return true;
		udelay(1);
	}
	return false;
}

bool glint_dma_busy(struct glint_device *gdev)
{
	return GLINT_READ(GLINT_DMACOUNT) != 0;
}

/* Logical address setup of the DRI1 driver: command mode, AGP and page table */
void glint_gamma_dma_hw_init(struct glint_device *gdev)
{
	if (!glint_wait_fifo(gdev, 4))
		drm_warn(&gdev->drm, "input FIFO full during DMA setup\n");

	GLINT_WRITE(GAMMA_GCOMMANDMODE, GAMMA_COMMAND_MODE);
	GLINT_WRITE(GAMMA_GDMACONTROL, gdev->dma_control);
	GLINT_WRITE(GAMMA_GPAGETABLEADDR, (u32)gdev->page_table_bus);
	GLINT_WRITE(GAMMA_GPAGETABLELENGTH, GLINT_PAGE_TABLE_LENGTH);

	if (gdev->num_rast == 2)
		GLINT_WRITE(GAMMA_GCSRAPERTURE,
			    GLINT_READ(GAMMA_GCSRAPERTURE) | GAMMA_CSR_SECONDARY_MAP);
}

void glint_gamma_reset_hw(struct glint_device *gdev)
{
	/* Writing DMACount 0 does not stop a transfer, abort it (Gamma PRM table 5.1) */
	GLINT_WRITE(GAMMA_GCOMMANDMODE, GAMMA_COMMAND_MODE |
		    GAMMA_ABORT_INPUT_DMA | GAMMA_ABORT_OUTPUT_DMA);
	glint_gamma_dma_hw_init(gdev);
	glint_drain_output(gdev);
}

void glint_engine_reset(struct glint_device *gdev)
{
	unsigned long flags;

	drm_err(&gdev->drm, "engine lockup (DMA count %u), reinitializing\n",
		GLINT_READ(GLINT_DMACOUNT));

	spin_lock_irqsave(&gdev->hw_lock, flags);
	gdev->ops->reset_hw(gdev);
	spin_unlock_irqrestore(&gdev->hw_lock, flags);

	gdev->slot_tail = 0;

	/* Queued batches are dropped and fail with the started ones */
	spin_lock_irqsave(&gdev->fence_lock, flags);
	gdev->seq_emitted = gdev->seq_queued;
	glint_sync_reset(gdev);
	spin_unlock_irqrestore(&gdev->fence_lock, flags);

	glint_fence_fail_all(gdev);
}

static struct glint_dma_slot *glint_build_slot(struct glint_device *gdev)
{
	return &gdev->slot[(gdev->seq_queued + 1) % GLINT_DMA_SLOTS];
}

void glint_ring_emit(struct glint_device *gdev, u32 dw)
{
	struct glint_dma_slot *slot = glint_build_slot(gdev);

	/* The engine fetches little-endian, independent of the host */
	*(__le32 *)(slot->cpu + gdev->slot_tail) = cpu_to_le32(dw);
	gdev->slot_tail += 4;
}

/* n data dwords of a command, reserved before */
void glint_ring_emit_data(struct glint_device *gdev, const u32 *data, unsigned int n)
{
	struct glint_dma_slot *slot = glint_build_slot(gdev);
	__le32 *dst = slot->cpu + gdev->slot_tail;
	unsigned int i;

	if (IS_ENABLED(CONFIG_CPU_LITTLE_ENDIAN))
		memcpy(dst, data, n * 4);
	else
		for (i = 0; i < n; i++)
			dst[i] = cpu_to_le32(data[i]);
	gdev->slot_tail += n * 4;
}

void glint_ring_reg(struct glint_device *gdev, u32 tag, u32 val)
{
	glint_ring_emit(gdev, GLINT_CMD_HOLD(tag, 1));
	glint_ring_emit(gdev, val);
}

void glint_gamma_dma_start(struct glint_device *gdev, struct glint_dma_slot *slot)
{
	int i;

	GLINT_WRITE(GLINT_DMAADDRESS, slot->addr);
	for (i = 0; i < GLINT_KICK_USEC; i++) {
		if (GLINT_READ(GAMMA_GCOMMANDSTATUS) == GAMMA_COMMAND_READY)
			break;
		udelay(1);
	}
	if (i == GLINT_KICK_USEC)
		drm_warn_once(&gdev->drm, "command status 0x%x before DMA start\n",
			      GLINT_READ(GAMMA_GCOMMANDSTATUS));
	GLINT_WRITE(GLINT_DMACOUNT, slot->len / 4);
}

/* Start the oldest queued batch once the engine fetched the previous one */
void glint_dma_start_pending(struct glint_device *gdev)
{
	struct glint_dma_slot *slot;
	unsigned long flags;
	u64 seq;

	lockdep_assert_held(&gdev->fence_lock);

	if (gdev->seq_queued == gdev->seq_emitted)
		return;

	spin_lock_irqsave(&gdev->hw_lock, flags);
	if (glint_dma_busy(gdev) || GLINT_READ(GLINT_INFIFOSPACE) < 2) {
		spin_unlock_irqrestore(&gdev->hw_lock, flags);
		return;
	}

	seq = gdev->seq_emitted + 1;
	slot = &gdev->slot[seq % GLINT_DMA_SLOTS];
	gdev->ops->dma_start(gdev, slot);
	spin_unlock_irqrestore(&gdev->hw_lock, flags);

	gdev->seq_emitted = seq;
	gdev->last_progress = jiffies;
	gdev->poll_ns = gdev->poll_min_ns;
	mod_timer(&gdev->fence_timer, jiffies + msecs_to_jiffies(10));
}

/* Wait for a batch, reinitializing the engine when it locked up */
static int glint_ring_wait(struct glint_device *gdev, u64 seq)
{
	if (glint_seq_wait(gdev, seq)) {
		glint_engine_reset(gdev);
		return -EIO;
	}
	return 0;
}

/* Each MX reports the batch in its output FIFO, then the Gamma interrupts */
void glint_gamma_emit_trailer(struct glint_device *gdev, u64 seq)
{
	glint_ring_reg(gdev, GLINT_TAG_FILTERMODE, GLINT_FILTER_PASS_SYNC);
	glint_ring_reg(gdev, GLINT_TAG_SYNC, 0);
	glint_ring_reg(gdev, GLINT_TAG_COMMANDINTERRUPT, 0);
}

int glint_ring_kick(struct glint_device *gdev)
{
	struct glint_dma_slot *slot;
	unsigned long flags;
	u64 seq;

	if (!gdev->slot_tail)
		return 0;

	seq = gdev->seq_queued + 1;
	gdev->ops->emit_trailer(gdev, seq);

	slot = glint_build_slot(gdev);
	slot->len = gdev->slot_tail;

	/* Make the batch visible before the engine fetches it */
	wmb();

	spin_lock_irqsave(&gdev->fence_lock, flags);
	gdev->seq_queued = seq;
	glint_dma_start_pending(gdev);
	spin_unlock_irqrestore(&gdev->fence_lock, flags);

	gdev->slot_tail = 0;

	/* The slot filled next may still hold an older batch */
	seq++;
	return seq > GLINT_DMA_SLOTS ? glint_ring_wait(gdev, seq - GLINT_DMA_SLOTS) : 0;
}

/* Reserve ndw dwords in the slot being built, the trailer stays free */
int glint_ring_begin(struct glint_device *gdev, unsigned int ndw)
{
	u32 need = (ndw + GLINT_TRAILER_DWORDS) * 4;

	if (WARN_ON(need > GLINT_DMA_SLOT_SIZE))
		return -EINVAL;

	if (gdev->slot_tail + need > GLINT_DMA_SLOT_SIZE)
		return glint_ring_kick(gdev);
	return 0;
}

int glint_wait_idle_locked(struct glint_device *gdev)
{
	int ret = glint_seq_wait(gdev, gdev->seq_queued);
	int i;

	for (i = 0; !ret && glint_dma_busy(gdev); i++) {
		if (i == GLINT_USEC_TIMEOUT)
			ret = -ETIMEDOUT;
		udelay(1);
	}
	if (ret) {
		glint_engine_reset(gdev);
		return -EIO;
	}
	return 0;
}

/* Map the slots back to back into the logical DMA address space */
static void glint_map_slots(struct glint_device *gdev, const dma_addr_t *bus)
{
	unsigned int pages = GLINT_DMA_SLOT_SIZE >> GLINT_GPAGE_SHIFT;
	unsigned int i, j;

	memset(gdev->page_table, 0, GLINT_PAGE_TABLE_SIZE);
	for (i = 0; i < GLINT_DMA_SLOTS; i++) {
		gdev->slot[i].addr = i * GLINT_DMA_SLOT_SIZE;
		for (j = 0; j < pages; j++)
			((__le32 *)gdev->page_table)[i * pages + j] =
				cpu_to_le32((u32)(bus[i] + j * GLINT_GPAGE_SIZE) |
					    GLINT_PTE_FLAGS);
	}
}

/* Coherent slots of the PCI DMA, or the AGP slots when bound */
int glint_dma_alloc_slots(struct glint_device *gdev, dma_addr_t *bus)
{
	struct device *dev = gdev->drm.dev;
	int ret, i;

	BUILD_BUG_ON(GLINT_DMA_SLOT_SIZE / 4 >= 65536);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	for (i = 0; i < GLINT_DMA_SLOTS; i++) {
		if (gdev->agp_mem) {
			gdev->slot[i].cpu = gdev->agp_cpu + i * GLINT_DMA_SLOT_SIZE;
			bus[i] = gdev->agp_bus + i * GLINT_DMA_SLOT_SIZE;
		} else {
			gdev->slot[i].cpu = dmam_alloc_coherent(dev,
								GLINT_DMA_SLOT_SIZE,
								&bus[i], GFP_KERNEL);
			if (!gdev->slot[i].cpu)
				return -ENOMEM;
		}
	}
	gdev->slot_tail = 0;
	return 0;
}

int glint_gamma_dma_init(struct glint_device *gdev)
{
	struct device *dev = gdev->drm.dev;
	dma_addr_t bus[GLINT_DMA_SLOTS];
	int ret;

	BUILD_BUG_ON(GLINT_DMA_SIZE / GLINT_GPAGE_SIZE * 4 > GLINT_PAGE_TABLE_SIZE);

	ret = glint_agp_init(gdev);
	if (ret)
		return ret;

	ret = glint_dma_alloc_slots(gdev, bus);
	if (ret)
		return ret;

	gdev->page_table = dmam_alloc_coherent(dev, GLINT_PAGE_TABLE_SIZE,
					       &gdev->page_table_bus, GFP_KERNEL);
	if (!gdev->page_table)
		return -ENOMEM;
	glint_map_slots(gdev, bus);

	gdev->dma_control = gdev->agp_mem ? GAMMA_DMA_AGP : 0;

	/* The page table is complete before the engine sees its address */
	wmb();
	glint_gamma_dma_hw_init(gdev);
	return 0;
}

void glint_dma_fini(struct glint_device *gdev)
{
	mutex_lock(&gdev->submit_lock);
	if (glint_seq_wait(gdev, gdev->seq_queued))
		glint_engine_reset(gdev);
	mutex_unlock(&gdev->submit_lock);
}
