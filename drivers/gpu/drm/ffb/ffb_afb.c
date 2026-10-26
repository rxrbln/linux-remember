// SPDX-License-Identifier: GPL-2.0-only
/*
 * Elite3D (AFB) float processor microcode
 *
 * The boot firmware leaves the AFB float processors with a minimal program
 * (FloatEnableMask 0x01) on which raster acceleration locks the machine up.
 * Load Sun's afb.ucode through the firmware loader the way afbinit
 * (David S. Miller, 1999) does from user space: stop the floats, write the
 * microcode into the SRAM of floats 1..n, then of float 0, by 64 byte block
 * stores, restart them.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/vmalloc.h>
#include <linux/delay.h>
#include <linux/preempt.h>
#include <asm/asi.h>
#include <asm/visasm.h>

#include <drm/drm_print.h>

#include "ffb_drv.h"

#define AFB_UCODE_FILE		"afb.ucode"

#define AFB_REG_SRAMAR		0x1550	/* float SRAM address, user regs */
#define AFB_KREG_ASCR		0x0800	/* float control, kernel regs */
#define   AFB_ASCR_RESTART	0x00040000
#define   AFB_ASCR_STOP		0x00020000
#define   AFB_ASCR_FLOATS	0x0000003f	/* present float processors */
#define AFB_KREG_SRAM36		0x14c0	/* SRAM write port, 64 byte blocks */
#define AFB_FEM_BOOT		0x01	/* boot firmware only */

/* afb.ucode: 8 byte ident, word count, 2 unused words, the words */
struct afb_ucode_header {
	char ident[8];
	u32 words;
	u32 unused[2];
};

bool ffb_afb_ucode_missing(struct ffb_device *fdev)
{
	return fdev->board == FFB_BOARD_AFB &&
	       (ffb_rreg(fdev, FFB_REG_AFB_FEM) & 0x7f) == AFB_FEM_BOOT;
}

#if IS_ENABLED(CONFIG_VMAP_PFN)

static int afb_fifo(struct ffb_device *fdev, u32 n)
{
	unsigned long timeout = jiffies + HZ;

	while (((ffb_rreg(fdev, FFB_REG_UCSR) & FFB_UCSR_FIFO_MASK) - 8) < n) {
		if (time_after(jiffies, timeout))
			return -ETIMEDOUT;
		udelay(1);
	}
	return 0;
}

/*
 * One 64 byte block into the SRAM port; the words of each double word go
 * swapped as afbinit sends them.  Called with the FPU enabled.
 */
static void afb_sram_block(const u32 *src, void *sram)
{
	__asm__ __volatile__(
		"ld	[%0 + 0x00], %%f1\n\t"
		"ld	[%0 + 0x04], %%f0\n\t"
		"ld	[%0 + 0x08], %%f3\n\t"
		"ld	[%0 + 0x0c], %%f2\n\t"
		"ld	[%0 + 0x10], %%f5\n\t"
		"ld	[%0 + 0x14], %%f4\n\t"
		"ld	[%0 + 0x18], %%f7\n\t"
		"ld	[%0 + 0x1c], %%f6\n\t"
		"ld	[%0 + 0x20], %%f9\n\t"
		"ld	[%0 + 0x24], %%f8\n\t"
		"ld	[%0 + 0x28], %%f11\n\t"
		"ld	[%0 + 0x2c], %%f10\n\t"
		"ld	[%0 + 0x30], %%f13\n\t"
		"ld	[%0 + 0x34], %%f12\n\t"
		"ld	[%0 + 0x38], %%f15\n\t"
		"ld	[%0 + 0x3c], %%f14\n\t"
		"membar	#Sync\n\t"
		"stda	%%f0, [%1] %2\n\t"
		"membar	#Sync"
		: : "r" (src), "r" (sram), "i" (ASI_BLK_P)
		: "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7",
		  "f8", "f9", "f10", "f11", "f12", "f13", "f14", "f15",
		  "memory");
}

static int afb_sram_load(struct ffb_device *fdev, void *sram, const u32 *ucode,
			 u32 blocks)
{
	int ret = 0;
	u32 i;

	ffb_wreg(fdev, AFB_REG_SRAMAR, 0);
	preempt_disable();
	save_and_clear_fpu();
	__asm__ __volatile__("wr %%g0, %0, %%fprs" : : "i" (FPRS_FEF));
	for (i = 0; i < blocks && !ret; i++) {
		ret = afb_fifo(fdev, 16);
		if (!ret)
			afb_sram_block(ucode + 16 * i, sram);
	}
	if (!ret)
		ret = ffb_wait_idle(fdev);
	/* the read back makes sure the last block arrived */
	if (!ret)
		__asm__ __volatile__("ldda	[%0] %1, %%f0\n\t"
				     "membar	#Sync"
				     : : "r" (sram), "i" (ASI_BLK_P)
				     : "f0", "f1", "f2", "f3", "f4", "f5", "f6",
				       "f7", "f8", "f9", "f10", "f11", "f12",
				       "f13", "f14", "f15", "memory");
	__asm__ __volatile__("wr %%g0, 0, %%fprs" : : : "memory");
	preempt_enable();
	return ret;
}

static int afb_upload(struct ffb_device *fdev, void __iomem *kregs, void *sram,
		      const u32 *ucode, u32 blocks)
{
	const u32 floats = ioread32be(kregs + AFB_KREG_ASCR) & AFB_ASCR_FLOATS;
	int ret;

	/* touching the enable mask while the floats run can lock up */
	ret = ffb_wait_idle(fdev);
	if (ret)
		return ret;
	ffb_wreg(fdev, FFB_REG_AFB_FEM, floats);
	iowrite32be(AFB_ASCR_STOP, kregs + AFB_KREG_ASCR);
	ret = ffb_wait_idle(fdev);
	if (ret)
		return ret;

	/* floats 1..n first, float 0 on its own */
	if (floats & ~1u) {
		ffb_wreg(fdev, FFB_REG_AFB_FEM, floats & ~1u);
		ret = afb_sram_load(fdev, sram, ucode, blocks);
		if (ret)
			return ret;
	}
	ffb_wreg(fdev, FFB_REG_AFB_FEM, floats & 1u);
	ret = afb_sram_load(fdev, sram, ucode, blocks);
	if (ret)
		return ret;

	ffb_wreg(fdev, FFB_REG_AFB_FEM, floats);
	iowrite32be(AFB_ASCR_RESTART, kregs + AFB_KREG_ASCR);
	return ffb_wait_idle(fdev);
}

int ffb_afb_load_ucode(struct ffb_device *fdev, phys_addr_t board_base)
{
	const struct afb_ucode_header *hdr;
	const struct firmware *fw;
	phys_addr_t kregs_phys = board_base + FFB_FBC_KREGS_POFF;
	unsigned long pfn = kregs_phys >> PAGE_SHIFT;
	void __iomem *kregs;
	void *map;
	const u32 *ucode;
	u32 words;
	int ret;

	if (!ffb_afb_ucode_missing(fdev))
		return 0;

	ret = request_firmware(&fw, AFB_UCODE_FILE, fdev->drm.dev);
	if (ret)
		return ret;

	hdr = (const void *)fw->data;
	words = fw->size >= sizeof(*hdr) ? hdr->words : 0;
	if (!words || words % 16 ||
	    fw->size < sizeof(*hdr) + (size_t)words * 4 ||
	    words * 4 < 0x408) {
		drm_err(&fdev->drm, "%s: bad microcode file\n", AFB_UCODE_FILE);
		ret = -EINVAL;
		goto out;
	}
	ucode = (const u32 *)(fw->data + sizeof(*hdr));

	/* block stores need a virtual mapping of the SRAM port */
	kregs = ioremap(kregs_phys, FFB_FBC_KREGS_SIZE);
	map = vmap_pfn(&pfn, 1, pgprot_noncached(PAGE_KERNEL));
	if (!kregs || !map) {
		ret = -ENOMEM;
		goto out_unmap;
	}

	mutex_lock(&fdev->hw_lock);
	ret = afb_upload(fdev, kregs, map + offset_in_page(kregs_phys) +
			 AFB_KREG_SRAM36, ucode, words / 16);
	fdev->hw_ctx = NULL;
	mutex_unlock(&fdev->hw_lock);

	if (ret)
		drm_err(&fdev->drm, "loading the float microcode failed: %d\n", ret);
	else
		drm_info(&fdev->drm, "float microcode revision %u.%u.%u loaded, FEM 0x%02x\n",
			 (ucode[0x404 / 4] >> 16) & 0xff, (ucode[0x404 / 4] >> 8) & 0xff,
			 ucode[0x404 / 4] & 0xff,
			 ffb_rreg(fdev, FFB_REG_AFB_FEM) & 0x7f);
out_unmap:
	if (map)
		vunmap(map);
	if (kregs)
		iounmap(kregs);
out:
	release_firmware(fw);
	return ret;
}

#else

int ffb_afb_load_ucode(struct ffb_device *fdev, phys_addr_t board_base)
{
	/* without VMAP_PFN the SRAM port can not be block written */
	return ffb_afb_ucode_missing(fdev) ? -EOPNOTSUPP : 0;
}

#endif

MODULE_FIRMWARE(AFB_UCODE_FILE);
