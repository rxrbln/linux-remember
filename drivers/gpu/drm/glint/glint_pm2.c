// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * TI TVP4020 / 3Dlabs Permedia 2 family of the GLINT driver: probe and
 * unified memory, command DMA from physically contiguous slots, Sync fences
 * through the single output FIFO and the soft reset.
 *
 * The TVP4020 Programmer's Reference Manual ("PRM p." = PDF page) leaves
 * the control registers to the hardware reference manual; memory setup,
 * reset and aperture handling follow pm2fb and the X driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/seq_file.h>

#include <drm/drm_debugfs.h>

#include "glint_drv.h"

/* Measured on a TVP4020: a Sync with interrupt request sets IntFlags bit 1 */
static int glint_pm2_irq_bit = 1;
module_param_named(sync_irq_bit, glint_pm2_irq_bit, int, 0444);
MODULE_PARM_DESC(sync_irq_bit, "Permedia 2: IntFlags bit of the Sync interrupt (default 1, -1 = poll; see irq_probe)");

static bool glint_pm2_irq_probe;
module_param_named(irq_probe, glint_pm2_irq_probe, bool, 0444);
MODULE_PARM_DESC(irq_probe, "Permedia 2 and 3: log the IntFlags bits set by batches with and without Sync interrupt request at load (default 0)");

static bool glint_pm2_reset = true;
module_param_named(pm2_reset, glint_pm2_reset, bool, 0444);
MODULE_PARM_DESC(pm2_reset, "Permedia 2: soft reset the chip after a lockup (default 1)");

#define PM2_USEC_TIMEOUT	10000
#define PM2_OUTPUT_MAX_READS	1024
#define PM2_MIN_RESERVE		SZ_1M
#define PM2_POLL_IRQ_NS		(2 * NSEC_PER_MSEC)	/* backup with interrupts */

/* Memory setup of a board the video BIOS did not initialize (pm2fb) */
#define PM2_UNPOSTED_BOOT	0x31
#define PM2_UNPOSTED_CONFIG	0x259fffff
#define PM2_DEFAULT_BOOT	0x20
#define PM2_DEFAULT_CONFIG	0xe6002021

/* ================================================================
 * Probe
 */

static void glint_pm2_restore_memory(struct glint_device *gdev)
{
	GLINT_WRITE(PM2_MEMCONTROL, gdev->pm2_mem_control);
	GLINT_WRITE(PM2_BOOTADDRESS, gdev->pm2_boot_address);
	wmb();
	GLINT_WRITE(PM2_MEMCONFIG, gdev->pm2_mem_config);
}

/* Video memory scanned out now, at least PM2_MIN_RESERVE, at most half */
static u64 glint_pm2_console_size(struct glint_device *gdev)
{
	u64 size = PM2_MIN_RESERVE;
	u32 lines;

	if (GLINT_READ(PM2_VIDEOCONTROL) & PM2_VIDEO_ENABLE) {
		/* VTotal and VbEnd as programmed by pm2fb and the X driver */
		lines = GLINT_READ(PM2_VTOTAL) + 1 - GLINT_READ(PM2_VBEND);
		size = max_t(u64, size, ((u64)GLINT_READ(PM2_SCREENBASE) +
					 (u64)GLINT_READ(PM2_SCREENSTRIDE) *
					 (lines + 32)) * 8);
	}
	return min_t(u64, PAGE_ALIGN(size), round_down(gdev->fb_size / 2, PAGE_SIZE));
}

static int glint_pm2_probe(struct glint_device *gdev, struct pci_dev *pdev)
{
	struct drm_device *dev = &gdev->drm;
	resource_size_t bar_len;
	u64 size;

	if (pci_resource_len(pdev, 0) < PM2_REGS_SIZE) {
		drm_err(dev, "register aperture too small\n");
		return -ENODEV;
	}
	/* The little-endian register copy, readl/writel swap on big-endian hosts */
	gdev->mmio = pcim_iomap_region(pdev, 0, "glint-mmio");
	if (IS_ERR(gdev->mmio))
		return PTR_ERR(gdev->mmio);

	gdev->fb_base = pci_resource_start(pdev, 1);
	bar_len = pci_resource_len(pdev, 1);
	if (!gdev->fb_base || !bar_len) {
		drm_err(dev, "no memory aperture\n");
		return -ENODEV;
	}

	gdev->pm2_mem_control = GLINT_READ(PM2_MEMCONTROL);
	gdev->pm2_boot_address = GLINT_READ(PM2_BOOTADDRESS);
	gdev->pm2_mem_config = GLINT_READ(PM2_MEMCONFIG);
	if (!gdev->pm2_mem_control &&
	    gdev->pm2_boot_address == PM2_UNPOSTED_BOOT &&
	    gdev->pm2_mem_config == PM2_UNPOSTED_CONFIG) {
		/* needs hw test: pm2fb's setup for boards without BIOS POST */
		drm_warn(dev, "memory not initialized by the video BIOS, using the pm2fb setup\n");
		gdev->pm2_boot_address = PM2_DEFAULT_BOOT;
		gdev->pm2_mem_config = PM2_DEFAULT_CONFIG;
		glint_pm2_restore_memory(gdev);
	}

	/* CPU writes through the apertures are masked, undefined at boot (PRM p.147) */
	GLINT_WRITE(PM2_BYPASSWRITEMASK, 0xffffffff);
	GLINT_WRITE(PM2_FBWRITEMASK, 0xffffffff);

	/* 2 MiB per bank (pm2fb, X driver; PRM p.155 bank organization) */
	size = (u64)(((gdev->pm2_mem_config & PM2_MEMCONFIG_BANKS_MASK) >>
		      PM2_MEMCONFIG_BANKS_SHIFT) + 1) * SZ_2M;
	gdev->fb_size = min_t(u64, size, bar_len);
	gdev->lb_size = 0;
	gdev->num_rast = 1;
	gdev->num_sync = 1;
	gdev->reserve_size = glint_pm2_console_size(gdev);
	return 0;
}

static void glint_pm2_remove(struct glint_device *gdev)
{
}

/* ================================================================
 * Command DMA (PRM p.18-21, p.26)
 */

/* DMAAddress is a physical bus address of a contiguous buffer */
int glint_pm2_dma_init(struct glint_device *gdev)
{
	dma_addr_t bus[GLINT_DMA_SLOTS];
	int ret, i;

	ret = glint_dma_alloc_slots(gdev, bus);
	if (ret)
		return ret;
	for (i = 0; i < GLINT_DMA_SLOTS; i++)
		gdev->slot[i].addr = (u32)bus[i];
	return 0;
}

/* Interrupt enables are lost when the display driver used the engine */
void glint_pm2_dma_hw_init(struct glint_device *gdev)
{
	if (gdev->pm2_irq_mask)
		GLINT_WRITE(PM2_INTENABLE, gdev->pm2_irq_mask);
}

/* DMACount read 0 before (glint_dma_busy()), the count is below 64K words */
void glint_pm2_dma_start(struct glint_device *gdev,
			 struct glint_dma_slot *slot)
{
	GLINT_WRITE(GLINT_DMAADDRESS, slot->addr);
	GLINT_WRITE(GLINT_DMACOUNT, slot->len / 4);
}

/* The Sync data carries the low 31 bits of the batch number (PRM p.254) */
void glint_pm2_emit_trailer(struct glint_device *gdev, u64 seq)
{
	u32 data = lower_32_bits(seq) & ~PM2_SYNC_INTERRUPT;

	if (gdev->pm2_sync_intr)
		data |= PM2_SYNC_INTERRUPT;
	glint_ring_reg(gdev, GLINT_TAG_FILTERMODE, PM2_FILTER_SYNC_TAG_DATA);
	glint_ring_reg(gdev, GLINT_TAG_SYNC, data);
}

/* ================================================================
 * Output FIFO and fences
 */

static void glint_pm2_sync_seen(struct glint_device *gdev, u32 data)
{
	u32 diff = (lower_32_bits(gdev->seq_emitted) - data) & ~PM2_SYNC_INTERRUPT;
	u64 seq;

	/* A Sync of a batch not started yet is stray */
	if (diff > gdev->seq_emitted)
		return;
	seq = gdev->seq_emitted - diff;
	if (seq > gdev->sync_seq[0])
		gdev->sync_seq[0] = seq;
}

/* Only the kernel's Sync tag and data pass FilterMode, fence_lock and hw_lock held */
static void glint_pm2_read_fifo(struct glint_device *gdev, bool count)
{
	unsigned int reads = 0;
	u32 words, val;

	/* Bounded, a removed device reads all ones */
	while (reads < PM2_OUTPUT_MAX_READS &&
	       (words = GLINT_READ(GLINT_OUTFIFOWORDS))) {
		for (; words && reads < PM2_OUTPUT_MAX_READS; words--, reads++) {
			val = GLINT_READ(GLINT_OUTPUTFIFO);
			if (gdev->pm2_sync_data) {
				gdev->pm2_sync_data = false;
				if (count)
					glint_pm2_sync_seen(gdev, val);
			} else if (val == GLINT_TAG_SYNC) {
				gdev->pm2_sync_data = true;
			}
		}
	}
}

void glint_pm2_read_output(struct glint_device *gdev)
{
	glint_pm2_read_fifo(gdev, true);
}

void glint_pm2_drain_output(struct glint_device *gdev)
{
	glint_pm2_read_fifo(gdev, false);
	gdev->pm2_sync_data = false;
}

/* ================================================================
 * Soft reset (pm2fb reset_card), there is no DMA abort
 */

static const u32 glint_pm2_saved_regs[] = {
	PM2_CHIPCONFIG, PM2_APERTURE0, PM2_APERTURE1, PM2_FIFODISCON,
	PM2_BYPASSWRITEMASK, PM2_FBWRITEMASK,
};

#define PM2_NUM_VIDEO_REGS	((PM2_VIDEO_REGS_END - PM2_VIDEO_REGS_START) / 8 + 1)

static void glint_pm2_reset_hw(struct glint_device *gdev)
{
	u32 saved[ARRAY_SIZE(glint_pm2_saved_regs)];
	u32 video[PM2_NUM_VIDEO_REGS];
	unsigned int i;

	if (!glint_pm2_reset) {
		drm_err(&gdev->drm, "soft reset disabled (pm2_reset=0), engine left as is\n");
		glint_drain_output(gdev);
		return;
	}

	/* needs hw test: the reset may also clear the display setup, restore it */
	for (i = 0; i < ARRAY_SIZE(saved); i++)
		saved[i] = GLINT_READ(glint_pm2_saved_regs[i]);
	for (i = 0; i < PM2_NUM_VIDEO_REGS; i++)
		video[i] = GLINT_READ(PM2_VIDEO_REGS_START + i * 8);

	if (gdev->family == GLINT_FAMILY_PERMEDIA2V)
		GLINT_WRITE(PM2V_RD_INDEX_HIGH, 0);
	GLINT_WRITE(PM2_RESETSTATUS, 0);
	mb();
	for (i = 0; i < PM2_USEC_TIMEOUT; i++) {
		if (!(GLINT_READ(PM2_RESETSTATUS) & PM2_BEING_RESET))
			break;
		udelay(1);
	}
	if (i == PM2_USEC_TIMEOUT)
		drm_err(&gdev->drm, "soft reset did not complete\n");
	mb();

	glint_pm2_restore_memory(gdev);
	for (i = 0; i < ARRAY_SIZE(saved); i++)
		GLINT_WRITE(glint_pm2_saved_regs[i], saved[i]);
	for (i = 0; i < PM2_NUM_VIDEO_REGS; i++)
		GLINT_WRITE(PM2_VIDEO_REGS_START + i * 8, video[i]);
	if (gdev->pm2_irq_mask)
		GLINT_WRITE(PM2_INTENABLE, gdev->pm2_irq_mask);
	glint_drain_output(gdev);
}

/* ================================================================
 * Interrupts
 *
 * The IntEnable/IntFlags bit positions are not documented (PRM p.26, p.30
 * name the DMA and Sync interrupts).  Fences are polled unless the Sync
 * interrupt bit is given with sync_irq_bit; irq_probe logs the IntFlags
 * bits a batch sets without and with the Sync interrupt request.
 */

static irqreturn_t glint_pm2_irq_handler(int irq, void *arg)
{
	struct glint_device *gdev = arg;
	u32 flags = GLINT_READ(PM2_INTFLAGS) & gdev->pm2_irq_mask;

	if (!flags)
		return IRQ_NONE;
	GLINT_WRITE(PM2_INTFLAGS, flags);
	glint_fence_process(gdev);
	return IRQ_HANDLED;
}

/* Sync interrupt on IntFlags bit 'bit', polled fences for bit < 0 */
int glint_pm2_irq_setup(struct glint_device *gdev, int bit)
{
	struct pci_dev *pdev = to_pci_dev(gdev->drm.dev);
	int ret;

	/* Stale output of earlier users would count as Syncs */
	glint_drain_output(gdev);

	if (bit < 0)
		return 0;
	if (bit > 31 || !pdev->irq) {
		drm_warn(&gdev->drm, "Sync interrupt bit %d unusable, polling\n", bit);
		return 0;
	}

	GLINT_WRITE(PM2_INTENABLE, 0);
	GLINT_WRITE(PM2_INTFLAGS, BIT(bit));
	gdev->pm2_irq_mask = BIT(bit);
	ret = request_irq(pdev->irq, glint_pm2_irq_handler, IRQF_SHARED,
			  DRIVER_NAME, gdev);
	if (ret) {
		drm_warn(&gdev->drm, "no interrupt (%d), polling for fences\n", ret);
		gdev->pm2_irq_mask = 0;
		return 0;
	}

	gdev->irq_requested = true;
	gdev->pm2_sync_intr = true;
	gdev->poll_max_ns = PM2_POLL_IRQ_NS;
	GLINT_WRITE(PM2_INTENABLE, gdev->pm2_irq_mask);
	drm_info(&gdev->drm, "Sync interrupt on IntFlags bit %d, irq %u\n",
		 bit, pdev->irq);
	return 0;
}

static int glint_pm2_irq_init(struct glint_device *gdev)
{
	return glint_pm2_irq_setup(gdev, glint_pm2_irq_bit);
}

void glint_pm2_irq_fini(struct glint_device *gdev)
{
	struct pci_dev *pdev = to_pci_dev(gdev->drm.dev);

	if (!gdev->irq_requested)
		return;
	GLINT_WRITE(PM2_INTENABLE, 0);
	free_irq(pdev->irq, gdev);
	gdev->irq_requested = false;
	gdev->pm2_irq_mask = 0;
	gdev->pm2_sync_intr = false;
}

/* IntFlags bits newly set by one batch ending in a Sync, acknowledged after */
static u32 glint_pm2_probe_batch(struct glint_device *gdev, bool intr)
{
	u32 before, after;
	int ret;

	before = GLINT_READ(PM2_INTFLAGS);
	gdev->pm2_sync_intr = intr;
	ret = glint_ring_begin(gdev, 2);
	if (!ret) {
		glint_ring_reg(gdev, GLINT_TAG_WAITFORCOMPLETION, 0);
		ret = glint_ring_kick(gdev);
	}
	if (!ret)
		ret = glint_wait_idle_locked(gdev);
	gdev->pm2_sync_intr = gdev->pm2_irq_mask != 0;
	if (ret)
		return 0;

	udelay(10);
	after = GLINT_READ(PM2_INTFLAGS);
	if (after & ~before)
		GLINT_WRITE(PM2_INTFLAGS, after & ~before);
	return after & ~before;
}

/* With irq_probe and polled fences */
void glint_pm2_irq_discover(struct glint_device *gdev)
{
	u32 plain, intr, cand;

	if (!glint_pm2_irq_probe || gdev->pm2_irq_mask)
		return;

	mutex_lock(&gdev->submit_lock);
	plain = glint_pm2_probe_batch(gdev, false);
	intr = glint_pm2_probe_batch(gdev, true);
	mutex_unlock(&gdev->submit_lock);

	cand = intr & ~plain;
	drm_info(&gdev->drm, "IntEnable 0x%08x, IntFlags 0x%08x; new flags after a batch: 0x%08x, with Sync interrupt request: 0x%08x\n",
		 GLINT_READ(PM2_INTENABLE), GLINT_READ(PM2_INTFLAGS), plain, intr);
	if (hweight32(cand) == 1)
		drm_info(&gdev->drm, "Sync interrupt flag candidate: bit %u (try %s=%u)\n",
			 ffs(cand) - 1, gdev->family == GLINT_FAMILY_PERMEDIA3 ?
			 "pm3_sync_irq_bit" : "sync_irq_bit", ffs(cand) - 1);
}

/* ================================================================
 * Debugfs
 */

static int glint_pm2_state_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct glint_device *gdev = to_glint_device(entry->dev);
	static const struct {
		const char *name;
		u32 reg;
	} regs[] = {
		{ "ResetStatus", PM2_RESETSTATUS },
		{ "IntEnable", PM2_INTENABLE },
		{ "IntFlags", PM2_INTFLAGS },
		{ "InFIFOSpace", GLINT_INFIFOSPACE },
		{ "OutFIFOWords", GLINT_OUTFIFOWORDS },
		{ "DMAAddress", GLINT_DMAADDRESS },
		{ "DMACount", GLINT_DMACOUNT },
		{ "ErrorFlags", PM2_ERRORFLAGS },
		{ "Aperture0", PM2_APERTURE0 },
		{ "Aperture1", PM2_APERTURE1 },
		{ "FIFODiscon", PM2_FIFODISCON },
		{ "ChipConfig", PM2_CHIPCONFIG },
		{ "MemControl", PM2_MEMCONTROL },
		{ "BootAddress", PM2_BOOTADDRESS },
		{ "MemConfig", PM2_MEMCONFIG },
		{ "ScreenBase", PM2_SCREENBASE },
		{ "ScreenStride", PM2_SCREENSTRIDE },
		{ "VideoControl", PM2_VIDEOCONTROL },
	};
	unsigned int i;

	seq_printf(m, "seq_queued %llu\nseq_emitted %llu\nseq_retired %llu\nsync_seq %llu\n",
		   gdev->seq_queued, gdev->seq_emitted, gdev->seq_retired,
		   gdev->sync_seq[0]);
	seq_printf(m, "poll_ns %llu\nirq_mask 0x%08x\nengine_owned %d\n",
		   gdev->poll_ns, gdev->pm2_irq_mask, gdev->fifo_owned);
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		seq_printf(m, "%s 0x%08x\n", regs[i].name, GLINT_READ(regs[i].reg));
	return 0;
}

static void glint_pm2_late_init(struct glint_device *gdev)
{
	drm_debugfs_add_file(&gdev->drm, "glint_pm2_state", glint_pm2_state_show, NULL);
	glint_pm2_irq_discover(gdev);
}

const struct glint_chip_ops glint_pm2_ops = {
	.name = "Permedia 2",
	.probe = glint_pm2_probe,
	.remove = glint_pm2_remove,
	.dma_init = glint_pm2_dma_init,
	.dma_hw_init = glint_pm2_dma_hw_init,
	.dma_start = glint_pm2_dma_start,
	.emit_trailer = glint_pm2_emit_trailer,
	.irq_init = glint_pm2_irq_init,
	.irq_fini = glint_pm2_irq_fini,
	.late_init = glint_pm2_late_init,
	.read_output = glint_pm2_read_output,
	.drain_output = glint_pm2_drain_output,
	.reset_hw = glint_pm2_reset_hw,
	.emit_reset = glint_pm2_emit_reset,
	.submit_parse = glint_pm2_submit_parse,
	.poll_min_ns = 20 * NSEC_PER_USEC,
	.poll_max_ns = 200 * NSEC_PER_USEC,
};
