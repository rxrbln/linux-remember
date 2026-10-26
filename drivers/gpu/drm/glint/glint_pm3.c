// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * 3Dlabs GLINT R3 / Permedia 3 family of the GLINT driver: probe and
 * unified memory, the soft reset and debugfs.  Command DMA, the Sync fences
 * through the output FIFO and the interrupt use the Permedia 2 control
 * registers at the same offsets and are shared with glint_pm2.c.
 *
 * Memory sizing, aperture and video register usage follow pm3fb and the X
 * driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/module.h>
#include <linux/seq_file.h>

#include <drm/drm_debugfs.h>

#include "glint_drv.h"

/* needs hw test: the Permedia 2 Sync interrupt bit, polled until confirmed */
static int glint_pm3_irq_bit = -1;
module_param_named(pm3_sync_irq_bit, glint_pm3_irq_bit, int, 0444);
MODULE_PARM_DESC(pm3_sync_irq_bit, "Permedia 3: IntFlags bit of the Sync interrupt (default -1 = poll; see irq_probe)");

static bool glint_pm3_reset;
module_param_named(pm3_reset, glint_pm3_reset, bool, 0444);
MODULE_PARM_DESC(pm3_reset, "Permedia 3: soft reset the chip after a lockup (default 0, untested)");

#define PM3_USEC_TIMEOUT	10000
#define PM3_MIN_RESERVE		SZ_1M
#define PM3_PROBE_STEP		SZ_1M
#define PM3_PROBE_PATTERN	0x00345678

/* ================================================================
 * Probe
 */

/*
 * Memory size as pm3fb detects it: 32 MiB banks are mirrored, smaller
 * configurations wrap.  The probed words are restored, high offsets first
 * so mirrored words end with their original value.
 */
static u64 glint_pm3_memory_size(struct glint_device *gdev, resource_size_t len)
{
	unsigned int steps = min_t(resource_size_t, len, PM3_APERTURE_SIZE) / PM3_PROBE_STEP;
	unsigned int half = steps / 2, i, size = 0;
	void __iomem *fb;
	u32 *saved, bypass;

	fb = ioremap(gdev->fb_base, (resource_size_t)steps * PM3_PROBE_STEP);
	saved = kcalloc(steps, sizeof(*saved), GFP_KERNEL);
	if (!fb || !saved || !half) {
		kfree(saved);
		if (fb)
			iounmap(fb);
		return 0;
	}

	bypass = GLINT_READ(PM3_MEMBYPASSWRITEMASK);
	GLINT_WRITE(PM3_MEMBYPASSWRITEMASK, 0xffffffff);
	for (i = 0; i < steps; i++)
		saved[i] = readl(fb + i * PM3_PROBE_STEP);

	for (i = 0; i < half; i++) {
		writel(i * PM3_PROBE_PATTERN, fb + i * PM3_PROBE_STEP);
		mb();
		if (readl(fb + i * PM3_PROBE_STEP) != i * PM3_PROBE_PATTERN)
			break;
		size = i + 1;
	}
	/* All of the first half: the second is more memory or a mirror */
	if (size == half) {
		for (i = 0; i < half; i++)
			writel(0, fb + i * PM3_PROBE_STEP);
		wmb();
		for (i = half; i < steps; i++) {
			writel(i * PM3_PROBE_PATTERN, fb + i * PM3_PROBE_STEP);
			mb();
			if (readl(fb + i * PM3_PROBE_STEP) != i * PM3_PROBE_PATTERN ||
			    readl(fb + (i - half) * PM3_PROBE_STEP))
				break;
			size = i + 1;
		}
	}

	for (i = steps; i-- > 0;)
		writel(saved[i], fb + i * PM3_PROBE_STEP);
	wmb();
	GLINT_WRITE(PM3_MEMBYPASSWRITEMASK, bypass);
	kfree(saved);
	iounmap(fb);
	return (u64)size * PM3_PROBE_STEP;
}

/* Video memory scanned out now, at least PM3_MIN_RESERVE, at most half */
static u64 glint_pm3_console_size(struct glint_device *gdev)
{
	u64 size = PM3_MIN_RESERVE;
	u32 lines;

	if (GLINT_READ(PM3_VIDEOCONTROL) & PM3_VIDEO_ENABLE) {
		/* VTotal and VbEnd as programmed by pm3fb and the X driver */
		lines = GLINT_READ(PM3_VTOTAL) + 1 - GLINT_READ(PM3_VBEND);
		size = max_t(u64, size, ((u64)GLINT_READ(PM3_SCREENBASE) +
					 (u64)GLINT_READ(PM3_SCREENSTRIDE) *
					 (lines + 32)) * 16);
	}
	return min_t(u64, PAGE_ALIGN(size), round_down(gdev->fb_size / 2, PAGE_SIZE));
}

static void glint_pm3_save_memory(struct glint_device *gdev)
{
	unsigned int i;

	for (i = 0; i < PM3_LOCALMEM_REGS; i++)
		gdev->pm3_local_mem[i] = GLINT_READ(PM3_LOCALMEMCAPS + i * 8);
}

static int glint_pm3_probe(struct glint_device *gdev, struct pci_dev *pdev)
{
	struct drm_device *dev = &gdev->drm;
	resource_size_t bar_len;
	u64 size;

	if (pci_resource_len(pdev, 0) < PM3_REGS_SIZE) {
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

	glint_pm3_save_memory(gdev);
	size = glint_pm3_memory_size(gdev, bar_len);
	if (!size) {
		drm_err(dev, "no video memory found\n");
		return -ENODEV;
	}

	/* CPU writes through the apertures are masked */
	GLINT_WRITE(PM3_MEMBYPASSWRITEMASK, 0xffffffff);

	gdev->fb_size = min_t(u64, size, bar_len);
	gdev->lb_size = 0;
	gdev->num_rast = 1;
	gdev->num_sync = 1;
	gdev->reserve_size = glint_pm3_console_size(gdev);
	return 0;
}

static void glint_pm3_remove(struct glint_device *gdev)
{
}

static int glint_pm3_irq_init(struct glint_device *gdev)
{
	return glint_pm2_irq_setup(gdev, glint_pm3_irq_bit);
}

/* ================================================================
 * Soft reset, there is no DMA abort
 */

static const u32 glint_pm3_saved_regs[] = {
	PM2_CHIPCONFIG, PM2_APERTURE0, PM2_APERTURE1, PM2_FIFODISCON,
	PM3_MEMBYPASSWRITEMASK, PM3_BYAPERTURE1MODE, PM3_BYAPERTURE2MODE,
};

#define PM3_NUM_VIDEO_REGS	((PM3_VIDEO_REGS_END - PM2_VIDEO_REGS_START) / 8 + 1)

static void glint_pm3_reset_hw(struct glint_device *gdev)
{
	u32 saved[ARRAY_SIZE(glint_pm3_saved_regs)];
	u32 video[PM3_NUM_VIDEO_REGS];
	unsigned int i;

	if (!glint_pm3_reset) {
		drm_err(&gdev->drm, "soft reset disabled (pm3_reset=0), engine left as is\n");
		glint_drain_output(gdev);
		return;
	}

	/* needs hw test: the reset may also clear memory and display setup */
	for (i = 0; i < ARRAY_SIZE(saved); i++)
		saved[i] = GLINT_READ(glint_pm3_saved_regs[i]);
	for (i = 0; i < PM3_NUM_VIDEO_REGS; i++)
		video[i] = GLINT_READ(PM2_VIDEO_REGS_START + i * 8);

	GLINT_WRITE(PM2_RESETSTATUS, 0);
	mb();
	for (i = 0; i < PM3_USEC_TIMEOUT; i++) {
		if (!(GLINT_READ(PM2_RESETSTATUS) & PM2_BEING_RESET))
			break;
		udelay(1);
	}
	if (i == PM3_USEC_TIMEOUT)
		drm_err(&gdev->drm, "soft reset did not complete\n");
	mb();

	for (i = 0; i < PM3_LOCALMEM_REGS; i++)
		GLINT_WRITE(PM3_LOCALMEMCAPS + i * 8, gdev->pm3_local_mem[i]);
	wmb();
	for (i = 0; i < ARRAY_SIZE(saved); i++)
		GLINT_WRITE(glint_pm3_saved_regs[i], saved[i]);
	for (i = 0; i < PM3_NUM_VIDEO_REGS; i++)
		GLINT_WRITE(PM2_VIDEO_REGS_START + i * 8, video[i]);
	if (gdev->pm2_irq_mask)
		GLINT_WRITE(PM2_INTENABLE, gdev->pm2_irq_mask);
	glint_drain_output(gdev);
}

/* ================================================================
 * Debugfs
 */

static int glint_pm3_state_show(struct seq_file *m, void *data)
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
		{ "DMAControl", GAMMA_GDMACONTROL },
		{ "FIFODiscon", PM2_FIFODISCON },
		{ "ChipConfig", PM2_CHIPCONFIG },
		{ "ByAperture1Mode", PM3_BYAPERTURE1MODE },
		{ "ByAperture2Mode", PM3_BYAPERTURE2MODE },
		{ "MemBypassWriteMask", PM3_MEMBYPASSWRITEMASK },
		{ "LocalMemCaps", PM3_LOCALMEMCAPS },
		{ "LocalMemTimings", PM3_LOCALMEMCAPS + 8 },
		{ "LocalMemControl", PM3_LOCALMEMCAPS + 16 },
		{ "LocalMemRefresh", PM3_LOCALMEMCAPS + 24 },
		{ "LocalMemPowerDown", PM3_LOCALMEMCAPS + 32 },
		{ "ScreenBase", PM3_SCREENBASE },
		{ "ScreenStride", PM3_SCREENSTRIDE },
		{ "VideoControl", PM3_VIDEOCONTROL },
		{ "LineCount", PM2_LINECOUNT },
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

static void glint_pm3_late_init(struct glint_device *gdev)
{
	drm_debugfs_add_file(&gdev->drm, "glint_pm3_state", glint_pm3_state_show, NULL);
	glint_pm2_irq_discover(gdev);
}

const struct glint_chip_ops glint_pm3_ops = {
	.name = "Permedia 3",
	.probe = glint_pm3_probe,
	.remove = glint_pm3_remove,
	.dma_init = glint_pm2_dma_init,
	.dma_hw_init = glint_pm2_dma_hw_init,
	.dma_start = glint_pm2_dma_start,
	.emit_trailer = glint_pm2_emit_trailer,
	.irq_init = glint_pm3_irq_init,
	.irq_fini = glint_pm2_irq_fini,
	.late_init = glint_pm3_late_init,
	.read_output = glint_pm2_read_output,
	.drain_output = glint_pm2_drain_output,
	.reset_hw = glint_pm3_reset_hw,
	.emit_reset = glint_pm3_emit_reset,
	.submit_parse = glint_pm3_submit_parse,
	.poll_min_ns = 20 * NSEC_PER_USEC,
	.poll_max_ns = 200 * NSEC_PER_USEC,
};
