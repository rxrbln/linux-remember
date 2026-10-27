// SPDX-License-Identifier: GPL-2.0-only
/*
 * Elite3D (AFB) float processors: microcode, geometry engine commands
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
#include <linux/module.h>
#include <linux/vmalloc.h>
#include <linux/delay.h>
#include <linux/preempt.h>
#include <linux/slab.h>
#include <asm/asi.h>
#include <asm/visasm.h>

#include <drm/drm_print.h>

#include "ffb_drv.h"

#define AFB_UCODE_FILE		"afb.ucode"

static bool afb_load_ucode;
module_param_named(ucode, afb_load_ucode, bool, 0444);
MODULE_PARM_DESC(ucode, "Load the Elite3D float microcode from afb.ucode (default 0)");

static bool afb_blockstore;
module_param_named(blockstore, afb_blockstore, bool, 0644);
MODULE_PARM_DESC(blockstore, "VIS block stores for the Elite3D float stream (default 0)");

#define AFB_REG_SRAMAR		0x1550	/* float SRAM address, user regs */
#define AFB_KREG_ASCR		0x0800	/* float control, kernel regs */
#define   AFB_ASCR_RESTART	0x00040000
#define   AFB_ASCR_STOP		0x00020000
#define   AFB_ASCR_FLOATS	0x0000003f	/* present float processors */
#define AFB_KREG_SRAM36		0x14c0	/* SRAM write port, 64 byte blocks */
#define AFB_KREG_KCSR		0x0900	/* interrupt control/status */
#define   AFB_KCSR_FIELDS	0x00000555
#define AFB_REG_CMD		0x1180
#define AFB_REG_CMD_LAST	0x11c8
#define AFB_REG_CMD_TEX_LAST	0x11c0	/* end of texture load packets */
#define AFB_REG_STREAM		0x1400
#define AFB_REG_STATUS		0x0940
#define   AFB_STATUS_IDLE	0x00200000
#define   AFB_STATUS_EMPTY	0x00000080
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

	/* Sun's load_sram test: (UCSR & 0xfff) >= 16 */
	while ((ffb_rreg(fdev, FFB_REG_UCSR) & FFB_UCSR_FIFO_MASK) < n) {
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

static int afb_sram_load(struct ffb_device *fdev, void __iomem *kregs,
			 void *sram, const u32 *ucode, u32 blocks)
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
		if (!(i & 511))
			drm_dbg_driver(&fdev->drm, "ucode: block %u UCSR 0x%08x KCSR 0x%08x\n", i,
				       ffb_rreg(fdev, FFB_REG_UCSR),
				       ioread32be(kregs + AFB_KREG_KCSR));
	}
	drm_dbg_driver(&fdev->drm, "ucode: %u blocks, UCSR 0x%08x KCSR 0x%08x\n", i,
		       ffb_rreg(fdev, FFB_REG_UCSR), ioread32be(kregs + AFB_KREG_KCSR));
	if (!ret)
		ret = ffb_wait_raster_idle(fdev);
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

/*
 * Sun's afb_floatcmd_complete: PATTERN[0] written back once per float
 * processor as a drain marker (3 on M3, 6 on M6), between idle waits.
 */
static int afb_floatcmd_complete(struct ffb_device *fdev, u32 floats)
{
	unsigned long timeout = jiffies + HZ;
	u32 v, i;
	int ret;

	ret = ffb_wait_raster_idle(fdev);
	if (ret)
		return ret;
	v = ffb_rreg(fdev, FFB_REG_PATTERN(0));
	while ((ffb_rreg(fdev, AFB_REG_STATUS) & 0xfff) < 14) {
		if (time_after(jiffies, timeout))
			return -ETIMEDOUT;
		udelay(1);
	}
	for (i = 0; i < (floats == 0x07 ? 3 : 6); i++)
		ffb_wreg(fdev, FFB_REG_PATTERN(0), v);
	return ffb_wait_raster_idle(fdev);
}

static int afb_upload(struct ffb_device *fdev, void __iomem *kregs, void *sram,
		      const u32 *ucode, u32 blocks)
{
	const u32 floats = ioread32be(kregs + AFB_KREG_ASCR) & AFB_ASCR_FLOATS;
	u32 kcsr, inmode;
	int ret;

	/* touching the enable mask while the floats run can lock up */
	drm_dbg_driver(&fdev->drm, "ucode: floats 0x%02x, idle\n", floats);
	ret = ffb_wait_raster_idle(fdev);
	if (ret)
		return ret;
	drm_dbg_driver(&fdev->drm, "ucode: FEM 0x%02x, stop\n", floats);
	ffb_wreg(fdev, FFB_REG_AFB_FEM, floats);
	iowrite32be(AFB_ASCR_STOP, kregs + AFB_KREG_ASCR);
	ret = ffb_wait_raster_idle(fdev);
	if (ret)
		return ret;

	/* floats 1..n first, float 0 on its own */
	if (floats & ~1u) {
		drm_dbg_driver(&fdev->drm, "ucode: SRAM of floats 0x%02x\n", floats & ~1u);
		ffb_wreg(fdev, FFB_REG_AFB_FEM, floats & ~1u);
		ret = afb_sram_load(fdev, kregs, sram, ucode, blocks);
		if (ret)
			return ret;
	}
	drm_dbg_driver(&fdev->drm, "ucode: SRAM of float 0\n");
	ffb_wreg(fdev, FFB_REG_AFB_FEM, floats & 1u);
	ret = afb_sram_load(fdev, kregs, sram, ucode, blocks);
	if (ret)
		return ret;

	/* Sun's afb_ucode_loaded */
	drm_dbg_driver(&fdev->drm, "ucode: FEM 0x%02x, run\n", floats);
	kcsr = ioread32be(kregs + AFB_KREG_KCSR);
	iowrite32be((kcsr & ~AFB_KCSR_FIELDS) | 0x41, kregs + AFB_KREG_KCSR);
	ffb_wreg(fdev, FFB_REG_AFB_FEM, floats);
	iowrite32be(AFB_ASCR_RESTART, kregs + AFB_KREG_ASCR);
	ret = afb_floatcmd_complete(fdev, floats);
	if (ret)
		return ret;
	drm_dbg_driver(&fdev->drm, "ucode: float command 0x05\n");
	inmode = ffb_rreg(fdev, FFB_REG_AFB_INMODE);
	ffb_wreg(fdev, FFB_REG_AFB_INMODE, 0x17);
	ffb_wreg(fdev, AFB_REG_CMD, 0x05);
	ffb_wreg(fdev, AFB_REG_CMD_LAST, 0);
	ffb_wreg(fdev, FFB_REG_AFB_INMODE, inmode);
	ffb_wreg(fdev, FFB_REG_UCSR, FFB_UCSR_READ_ERR);
	kcsr = ioread32be(kregs + AFB_KREG_KCSR);
	iowrite32be((kcsr & ~AFB_KCSR_FIELDS) | 0x40, kregs + AFB_KREG_KCSR);
	return ffb_wait_raster_idle(fdev);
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
	if (!afb_load_ucode)
		return -EPERM;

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

	/* the block store mapping must reach the same registers */
	drm_dbg_driver(&fdev->drm, "ucode: KCSR 0x%08x mapped 0x%08x\n",
		       ioread32be(kregs + AFB_KREG_KCSR),
		       *(volatile u32 *)(map + offset_in_page(kregs_phys) + AFB_KREG_KCSR));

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

/*
 * Float processor commands: opcode, parameter words to the command port,
 * the last one to the end-of-packet port.  Encodings from Sun's
 * oglSUNWafb.so.8.  Light blocks and clip planes carry their slot in word
 * 0 as a multiple of slot_div.
 */

struct afb_float_op {
	u8 op, words, slots, slot_div;
};

static const struct afb_float_op afb_float_ops[] = {
	{ 0x05, 1, 1, 0 },	/* stereo */
	{ 0x50, 16, 1, 0 },	/* model -> clip matrix */
	{ 0x52, 6, 1, 0 },	/* clip -> device */
	{ 0x53, 16, 1, 0 },	/* clip -> eye matrix */
	{ 0x54, 9, 1, 0 },	/* normal matrix */
	{ 0x55, 5, 1, 0 },	/* device -> eye vector */
	{ 0x57, 6, 1, 0 },	/* eye direction, position */
	{ 0x59, 6, 1, 0 },	/* eye vector */
	{ 0x60, 12, 1, 0 },	/* front material */
	{ 0x61, 12, 1, 0 },	/* back material */
	{ 0x62, 4, 1, 0 },	/* front ambient, shininess */
	{ 0x63, 4, 1, 0 },	/* back ambient, shininess */
	{ 0x64, 1, 1, 0 },	/* color material */
	{ 0x65, 1, 1, 0 },	/* lighting mode */
	{ 0x66, 13, 8, 12 },	/* light */
	{ 0x67, 16, 8, 15 },	/* positional light */
	{ 0x68, 5, 1, 0 },	/* light list */
	{ 0x69, 1, 1, 0 },	/* clip planes enable */
	{ 0x6a, 5, 6, 4 },	/* clip plane */
	{ 0x6b, 1, 1, 0 },	/* clip plane count */
	{ 0x6c, 1, 1, 0 },
	{ 0x6d, 1, 1, 0 },	/* point radius */
	{ 0x6e, 2, 1, 0 },	/* line width */
	{ 0x6f, 1, 1, 0 },	/* min != mag filter */
	{ 0x70, 1, 1, 0 },	/* two sided lighting */
	{ 0x71, 1, 1, 0 },	/* cull face */
	{ 0x72, 1, 1, 0 },	/* two sided lighting */
	{ 0x73, 1, 1, 0 },	/* perspective */
	{ 0x76, 2, 1, 0 },	/* texture header */
	{ 0x77, 1, 1, 0 },	/* infinite viewer */
	{ 0x78, 3, 1, 0 },	/* scene ambient */
	{ 0x7a, 1, 1, 0 },
	{ 0x7b, 1, 1, 0 },
	{ 0x7f, 3, 1, 0 },	/* polygon offset */
};

#define AFB_FLOAT_NOPS		ARRAY_SIZE(afb_float_ops)
#define AFB_FLOAT_MAX_SLOTS	8
#define AFB_FLOAT_MAX_WORDS	16

struct ffb_float_shadow {
	u8 valid[AFB_FLOAT_NOPS];	/* slot bit mask */
	u32 words[AFB_FLOAT_NOPS][AFB_FLOAT_MAX_SLOTS][AFB_FLOAT_MAX_WORDS];
};

/* The geometry engine needs the Sun microcode */
bool ffb_afb_floats(struct ffb_device *fdev)
{
	return fdev->board == FFB_BOARD_AFB && !fdev->afb_no_ucode;
}

static const struct afb_float_op *afb_float_lookup(u32 op, unsigned int *idx)
{
	unsigned int i;

	for (i = 0; i < AFB_FLOAT_NOPS; i++)
		if (afb_float_ops[i].op == op) {
			*idx = i;
			return &afb_float_ops[i];
		}
	return NULL;
}

static int afb_float_write(struct ffb_device *fdev, u32 op, const u32 *w,
			   unsigned int n)
{
	unsigned int i;
	int ret;

	ret = ffb_fifo_reserve(fdev, n + 1);
	if (ret)
		return ret;
	ffb_wreg(fdev, AFB_REG_CMD, op);
	for (i = 0; i + 1 < n; i++)
		ffb_wreg(fdev, AFB_REG_CMD, w[i]);
	ffb_wreg(fdev, AFB_REG_CMD_LAST, w[n - 1]);
	return 0;
}

/*
 * End of a texture tile download: makes the texture unit sample the newly
 * loaded bank.  Header 0x0c000021 with one data word of 0 through the
 * texture load end port 0x11c0, exactly as Sun's library sends it; the
 * normal end port locks the raster processor up.
 */
#define AFB_CMD_TEX_LOAD_END	0x0c000021

static int afb_tex_load_end(struct ffb_device *fdev, const u32 *data, u32 n)
{
	int ret;

	if (n != 2 || data[1])
		return -EINVAL;
	ret = ffb_fifo_reserve(fdev, 2);
	if (ret)
		return ret;
	ffb_wreg(fdev, AFB_REG_CMD, AFB_CMD_TEX_LOAD_END);
	ffb_wreg(fdev, AFB_REG_CMD_TEX_LAST, 0);
	return 0;
}

int ffb_afb_float_pkt(struct ffb_device *fdev, struct ffb_ctx *ctx,
		      const u32 *data, u32 n)
{
	const struct afb_float_op *fop;
	unsigned int idx, slot = 0;
	int ret;

	if (!ffb_afb_floats(fdev) || n < 2)
		return -EINVAL;
	if (data[0] == AFB_CMD_TEX_LOAD_END)
		return afb_tex_load_end(fdev, data, n);
	fop = afb_float_lookup(data[0], &idx);
	if (!fop || n - 1 != fop->words)
		return -EINVAL;
	if (fop->slot_div) {
		if (data[1] % fop->slot_div)
			return -EINVAL;
		slot = data[1] / fop->slot_div;
		if (slot >= fop->slots)
			return -EINVAL;
	}

	if (!ctx->fshadow) {
		ctx->fshadow = kzalloc(sizeof(*ctx->fshadow), GFP_KERNEL);
		if (!ctx->fshadow)
			return -ENOMEM;
	}
	if (fdev->float_ctx != ctx) {
		ret = ffb_afb_restore(fdev, ctx);
		if (ret)
			return ret;
	}

	memcpy(ctx->fshadow->words[idx][slot], data + 1, fop->words * 4);
	ctx->fshadow->valid[idx] |= 1U << slot;
	return afb_float_write(fdev, data[0], data + 1, fop->words);
}

#if IS_ENABLED(CONFIG_VMAP_PFN)
static void afb_unmap_stream(void *map)
{
	vunmap(map);
}

/* Block stores need a virtual mapping of the stream port */
void ffb_afb_map_stream(struct ffb_device *fdev, phys_addr_t fbc_phys)
{
	phys_addr_t phys = fbc_phys + AFB_REG_STREAM;
	unsigned long pfn = phys >> PAGE_SHIFT;
	void *map = vmap_pfn(&pfn, 1, pgprot_noncached(PAGE_KERNEL));

	if (!map || devm_add_action_or_reset(fdev->drm.dev, afb_unmap_stream, map))
		return;
	fdev->afb_stream_va = map + offset_in_page(phys);
}

/* 16 words in one 64 byte block store, like Sun's tile writer; FPU enabled */
static void afb_stream_block(const u32 *src, void *dst)
{
	__asm__ __volatile__(
		"ld	[%0 + 0x00], %%f0\n\t"
		"ld	[%0 + 0x04], %%f1\n\t"
		"ld	[%0 + 0x08], %%f2\n\t"
		"ld	[%0 + 0x0c], %%f3\n\t"
		"ld	[%0 + 0x10], %%f4\n\t"
		"ld	[%0 + 0x14], %%f5\n\t"
		"ld	[%0 + 0x18], %%f6\n\t"
		"ld	[%0 + 0x1c], %%f7\n\t"
		"ld	[%0 + 0x20], %%f8\n\t"
		"ld	[%0 + 0x24], %%f9\n\t"
		"ld	[%0 + 0x28], %%f10\n\t"
		"ld	[%0 + 0x2c], %%f11\n\t"
		"ld	[%0 + 0x30], %%f12\n\t"
		"ld	[%0 + 0x34], %%f13\n\t"
		"ld	[%0 + 0x38], %%f14\n\t"
		"ld	[%0 + 0x3c], %%f15\n\t"
		"stda	%%f0, [%1] %2\n\t"
		"membar	#Sync"
		: : "r" (src), "r" (dst), "i" (ASI_BLK_P)
		: "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7",
		  "f8", "f9", "f10", "f11", "f12", "f13", "f14", "f15",
		  "memory");
}

static int afb_stream_blocks(struct ffb_device *fdev, const u32 **data, u32 *n)
{
	int ret = 0;

	preempt_disable();
	save_and_clear_fpu();
	__asm__ __volatile__("wr %%g0, %0, %%fprs\n\tmembar #Sync" : : "i" (FPRS_FEF));
	while (*n >= 16) {
		ret = ffb_fifo_reserve(fdev, 16);
		if (ret)
			break;
		afb_stream_block(*data, fdev->afb_stream_va);
		*data += 16;
		*n -= 16;
	}
	__asm__ __volatile__("wr %%g0, 0, %%fprs" : : : "memory");
	preempt_enable();
	return ret;
}
#else
void ffb_afb_map_stream(struct ffb_device *fdev, phys_addr_t fbc_phys)
{
}

static int afb_stream_blocks(struct ffb_device *fdev, const u32 **data, u32 *n)
{
	return 0;
}
#endif

/* Block stores when mapped, else two words per 64-bit store */
int ffb_afb_stream(struct ffb_device *fdev, const u32 *data, u32 n)
{
	u32 i, chunk;
	int ret;

	if (!ffb_afb_floats(fdev))
		return -EINVAL;
	if (fdev->afb_stream_va && afb_blockstore) {
		ret = afb_stream_blocks(fdev, &data, &n);
		if (ret)
			return ret;
	}
	while (n) {
		chunk = min_t(u32, n, 64);
		ret = ffb_fifo_reserve(fdev, chunk);
		if (ret)
			return ret;
		for (i = 0; i + 1 < chunk; i += 2)
			__raw_writeq((u64)data[i] << 32 | data[i + 1],
				     fdev->fbc + AFB_REG_STREAM);
		if (i < chunk)
			ffb_wreg(fdev, AFB_REG_STREAM, data[i]);
		data += chunk;
		n -= chunk;
	}
	return 0;
}

/*
 * Texture memory: tile banks A and B, then the color table every texel is
 * looked up in per channel.  The table is zero after power up, which makes
 * all texels black; it gets an identity ramp loaded the way the Solaris
 * kernel restores texture memory (afb_cntxt_write_texbuf): download mode,
 * packets through the float command port, the last word to 0x11c0.
 */
#define AFB_TEX_CLUT		0x1000
#define AFB_CLUT_ENTRIES	256
#define AFB_CLUT_PKT		11

static bool afb_clut_identity(struct ffb_device *fdev)
{
	return ioread32be(fdev->afb_tex + AFB_TEX_CLUT + 4) == 0x01010101 &&
	       ioread32be(fdev->afb_tex + AFB_TEX_CLUT + 4 * 3) == 0x03030303 &&
	       ioread32be(fdev->afb_tex + AFB_TEX_CLUT + 4 * 255) == 0xffffffff;
}

/* The table address wraps at 256 entries: padding continues the ramp */
static int afb_clut_packet(struct ffb_device *fdev, u32 *next, unsigned int n)
{
	unsigned int i;
	int ret;

	ret = ffb_fifo_reserve(fdev, n);
	if (ret)
		return ret;
	for (i = 0; i < n; i++, (*next)++)
		ffb_wreg(fdev, i + 1 < n ? AFB_REG_CMD : AFB_REG_CMD_TEX_LAST,
			 (*next % AFB_CLUT_ENTRIES) * 0x01010101);
	return 0;
}

static int afb_clut_load(struct ffb_device *fdev)
{
	const unsigned int full = AFB_CLUT_ENTRIES / AFB_CLUT_PKT;
	const unsigned int rest = AFB_CLUT_ENTRIES % AFB_CLUT_PKT;
	/* the tail packet is odd and at least 7 words */
	const unsigned int tail = max(rest, 7U) | 1;
	u32 next = 0, i;
	int ret;

	ret = ffb_fifo_reserve(fdev, 5);
	if (ret)
		return ret;
	ffb_wreg(fdev, FFB_REG_AFB_TEXFMT, 0x1400 | AFB_CLUT_PKT << 2);
	ffb_wreg(fdev, FFB_REG_AFB_DLCTL, 0x03800020 | (AFB_CLUT_PKT + 1));
	ffb_wreg(fdev, FFB_REG_AFB_INMODE, 0x3e);
	ffb_wreg(fdev, FFB_REG_AFB_PRIM, 0x600);
	ffb_wreg(fdev, FFB_REG_AFB_DLADDR, 0);
	for (i = 0; i < full && !ret; i++)
		ret = afb_clut_packet(fdev, &next, AFB_CLUT_PKT);
	if (!ret && rest) {
		ret = ffb_fifo_reserve(fdev, 1);
		if (!ret) {
			ffb_wreg(fdev, FFB_REG_AFB_DLCTL, 0x03800020 | (tail + 1));
			ret = afb_clut_packet(fdev, &next, tail);
		}
	}
	if (!ret)
		ret = ffb_fifo_reserve(fdev, 2);
	if (ret)
		return ret;
	ffb_wreg(fdev, FFB_REG_AFB_INMODE, 0x17);
	ffb_wreg(fdev, FFB_REG_AFB_PRIM, 0x600);
	ret = ffb_wait_idle(fdev);
	if (!ret && !afb_clut_identity(fdev)) {
		drm_err(&fdev->drm, "Elite3D texture color table load failed\n");
		ret = -EIO;
	}
	return ret;
}

/*
 * Make the float processors hold the state of ctx: Sun's register init,
 * then the last command of each kind.
 */
int ffb_afb_restore(struct ffb_device *fdev, struct ffb_ctx *ctx)
{
	static const u32 init[][2] = { { 0x6c, 2 }, { 0x6f, 1 }, { 0x05, 0 } };
	unsigned int i, slot;
	int ret;

	if (!ffb_afb_floats(fdev))
		return 0;
	fdev->float_ctx = NULL;

	ret = ffb_fifo_reserve(fdev, 3);
	if (ret)
		return ret;
	ffb_wreg(fdev, FFB_REG_AFB_PRIM, 0);
	ffb_wreg(fdev, FFB_REG_AFB_INMODE, 0x17);
	ffb_wreg(fdev, FFB_REG_AFB_MER, 0x03);
	for (i = 0; i < ARRAY_SIZE(init); i++) {
		ret = afb_float_write(fdev, init[i][0], &init[i][1], 1);
		if (ret)
			return ret;
	}
	/* only this driver writes the table: check it once, with the engine idle */
	if (!fdev->afb_clut_ok) {
		ret = ffb_wait_idle(fdev);
		if (!ret && !afb_clut_identity(fdev))
			ret = afb_clut_load(fdev);
		if (ret)
			return ret;
		fdev->afb_clut_ok = true;
	}

	if (ctx->fshadow) {
		for (i = 0; i < AFB_FLOAT_NOPS; i++)
			for (slot = 0; slot < afb_float_ops[i].slots; slot++) {
				if (!(ctx->fshadow->valid[i] & (1U << slot)))
					continue;
				ret = afb_float_write(fdev, afb_float_ops[i].op,
						      ctx->fshadow->words[i][slot],
						      afb_float_ops[i].words);
				if (ret)
					return ret;
			}
	}
	fdev->float_ctx = ctx;
	return 0;
}

/* Raster writes that are not FIFO ordered wait until the floats are empty */
int ffb_afb_drain(struct ffb_device *fdev)
{
	unsigned long timeout = jiffies + 2 * HZ;
	u32 v;

	if (!ffb_afb_floats(fdev))
		return 0;
	for (;;) {
		v = ffb_rreg(fdev, AFB_REG_STATUS);
		if ((v & AFB_STATUS_IDLE) && (v & 0xfff) == AFB_STATUS_EMPTY)
			break;
		if (time_after(jiffies, timeout)) {
			drm_err(&fdev->drm, "float processors busy, status 0x%08x\n", v);
			return -EIO;
		}
		udelay(1);
	}
	fdev->fifo_cache = 0;
	return 0;
}

void ffb_afb_ctx_fini(struct ffb_ctx *ctx)
{
	kfree(ctx->fshadow);
	ctx->fshadow = NULL;
}

MODULE_FIRMWARE(AFB_UCODE_FILE);
