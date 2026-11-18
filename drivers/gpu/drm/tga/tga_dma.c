// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Host to video memory DMA of the DEC TGA2 render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * As tga2.dll func_1ac90 copies to the screen (docs/tga/2D-NOTES.md 4.9):
 * DMA read copy mode, then per chunk (one source page, at most 8 KiB) the
 * pixel shift, the bus address into 0x98 and the command word stored into
 * the frame buffer at the aligned destination, then a spin until command
 * status 0.  In DMA mode every frame buffer store is a DMA command, so the
 * CPU mappings of all VRAM buffers are zapped and their faults wait until
 * the engine is back in simple mode.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/mm.h>
#include <linux/pci.h>
#include <linux/slab.h>

#include <drm/drm_drv.h>

#include "tga_drv.h"

#define TGA_DMA_CHUNK			SZ_8K
#define TGA_DMA_TIMEOUT_US		100000

struct tga_dma_src {
	struct page **pages;
	dma_addr_t *bus;
	unsigned int npages;
	unsigned long start;		/* page aligned user address */
};

static void tga_dma_unpin(struct device *dev, struct tga_dma_src *src,
			  unsigned int mapped)
{
	unsigned int i;

	for (i = 0; i < mapped; i++)
		dma_unmap_page(dev, src->bus[i], PAGE_SIZE, DMA_TO_DEVICE);
	unpin_user_pages(src->pages, src->npages);
	kvfree(src->bus);
	kvfree(src->pages);
}

static int tga_dma_pin(struct device *dev, struct tga_dma_src *src,
		       unsigned long addr, size_t len)
{
	unsigned int i;
	int pinned;

	src->start = addr & PAGE_MASK;
	src->npages = DIV_ROUND_UP(addr + len - src->start, PAGE_SIZE);
	src->pages = kvmalloc_array(src->npages, sizeof(*src->pages), GFP_KERNEL);
	src->bus = kvmalloc_array(src->npages, sizeof(*src->bus), GFP_KERNEL);
	if (!src->pages || !src->bus) {
		kvfree(src->bus);
		kvfree(src->pages);
		return -ENOMEM;
	}

	pinned = pin_user_pages_fast(src->start, src->npages, 0, src->pages);
	if (pinned != src->npages) {
		if (pinned > 0)
			unpin_user_pages(src->pages, pinned);
		kvfree(src->bus);
		kvfree(src->pages);
		return pinned < 0 ? pinned : -EFAULT;
	}

	for (i = 0; i < src->npages; i++) {
		src->bus[i] = dma_map_page(dev, src->pages[i], 0, PAGE_SIZE,
					   DMA_TO_DEVICE);
		if (dma_mapping_error(dev, src->bus[i])) {
			tga_dma_unpin(dev, src, i);
			return -ENOMEM;
		}
	}
	return 0;
}

/* The command word and aligned destination of one chunk (func_1ac90
 * 0x1ae18..0x1aefc), the 0xff mask constant at 0x2f460 */
static u32 tga_dma_cmd(u32 dst, u32 bus, u32 len, u32 *shift, u32 *dst_aligned)
{
	u32 doff = dst & 3, s, pad, cnt, lm, rm;
	s32 sh = (s32)doff - (s32)(bus & 3);

	if (sh < 0) {
		sh += 4;
		doff += 4;
	}
	s = sh;
	pad = -(len + doff) & 3;
	cnt = (len + (bus & 3) - 1) >> 2;
	lm = (0xff << doff) & 0xff;
	rm = 0xff >> pad;
	if (rm >> (s + 4))
		rm >>= 4;
	if (!cnt)
		rm &= lm;
	else if (cnt == 1)
		rm &= (lm >> 4) | 0xf0;

	*shift = s;
	*dst_aligned = dst - doff;
	return cnt << 16 | rm << 8 | lm;
}

static int tga_dma_rows(struct tga_device *tdev, const struct drm_tga_dma *args,
			const struct tga_dma_src *src, u32 dst, u32 cpp)
{
	u32 row, stat;

	for (row = 0; row < args->height; row++) {
		unsigned long va = args->src + (u64)row * args->src_pitch;
		u32 d = dst + row * args->dst_pitch, left = args->width * cpp;

		while (left) {
			unsigned long poff = (va - src->start) & ~PAGE_MASK;
			unsigned int page = (va - src->start) >> PAGE_SHIFT;
			u32 bus = src->bus[page] + poff, len, shift, da, cmd;

			len = min_t(u32, left, min_t(unsigned long, PAGE_SIZE - poff,
						    TGA_DMA_CHUNK));
			cmd = tga_dma_cmd(d, bus, len, &shift, &da);

			tga_write(tdev, TGA_PIXELSHIFT, shift);
			mb();
			tga_write(tdev, TGA_DMA_BASE, bus & ~3);
			mb();
			__raw_writel(cmd, tdev->fb + da);
			mb();
			if (readl_poll_timeout_atomic(tdev->regs + TGA_CMD_STAT, stat,
						      !stat, 1, TGA_DMA_TIMEOUT_US)) {
				drm_err(&tdev->drm, "DMA lockup (command status 0x%08x)\n",
					stat);
				WRITE_ONCE(tdev->dead, true);
				return -EIO;
			}
			d += len;
			va += len;
			left -= len;
		}
		cond_resched();
	}
	return 0;
}

int tga_dma_ioctl(struct drm_device *dev, void *data, struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct tga_device *tdev = to_tga(dev);
	struct drm_tga_dma *args = data;
	struct tga_dma_src src;
	struct drm_gem_object *gem;
	struct tga_bo *bo, *vbo;
	u32 cpp, bpp, dst, shift, da;
	size_t len;
	int idx, ret;

	if (!tdev->fb)
		return -EOPNOTSUPP;
	cpp = args->format == TGA_FMT_32 ? 4 : args->format == TGA_FMT_8 ? 1 : 0;
	if (args->flags || cpp != tdev->display_cpp || !args->width ||
	    !args->height || args->width > TGA_MAX_COORD ||
	    args->height > TGA_MAX_COORD || args->x >= TGA_MAX_COORD ||
	    args->y >= TGA_MAX_COORD || args->src_pitch < args->width * cpp ||
	    args->dst_offset % 4 || args->dst_pitch % 4 ||
	    (u64)(args->x + args->width) * cpp > args->dst_pitch)
		return -EINVAL;

	if (!drm_dev_enter(dev, &idx))
		return -ENODEV;

	gem = drm_gem_object_lookup(file_priv, args->dst_bo);
	if (!gem) {
		ret = -ENOENT;
		goto out_exit;
	}
	bo = to_tga_bo(gem);
	if (bo->domain != TGA_GEM_DOMAIN_VRAM ||
	    (u64)args->dst_offset + (u64)(args->y + args->height - 1) *
	    args->dst_pitch + (u64)(args->x + args->width) * cpp >
	    bo->tbo.base.size) {
		ret = -EINVAL;
		goto out_put;
	}

	len = (size_t)(args->height - 1) * args->src_pitch + args->width * cpp;
	ret = tga_dma_pin(dev->dev, &src, args->src, len);
	if (ret)
		goto out_put;

	/* faults wait from here, before the mappings go */
	down_write(&tdev->dma_sem);
	ret = tga_engine_wait(tdev, file_priv);
	if (ret)
		goto out_sem;

	ret = ttm_bo_reserve(&bo->tbo, true, false, NULL);
	if (ret)
		goto out_engine;
	tga_bo_placement(bo, TGA_GEM_DOMAIN_VRAM);
	ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
	if (ret)
		goto out_unreserve;

	dst = tga_bo_vram_offset(bo) + args->dst_offset +
	      args->y * args->dst_pitch + args->x * cpp;
	/* the first chunk's aligned destination, the only one that can
	 * move below its row start */
	tga_dma_cmd(dst, src.bus[0] + ((args->src - src.start) & ~PAGE_MASK),
		    1, &shift, &da);
	if (da > dst) {
		ret = -EINVAL;
		goto out_unreserve;
	}

	mutex_lock(&tdev->vram_lock);
	list_for_each_entry(vbo, &tdev->vram_bos, vram_node)
		ttm_bo_unmap_virtual(&vbo->tbo);
	mutex_unlock(&tdev->vram_lock);

	/* the engine idle, client stores landed, then DMA mode */
	wmb();
	ret = tga_fence_wait_idle(tdev, true);
	if (!ret)
		ret = tga_wait_idle(tdev);
	if (ret)
		goto out_unreserve;

	bpp = cpp == 4 ? TGA_MODE_BPP24 : 0;
	tga_write(tdev, TGA_RASTEROP, TGA_ROP_COPY | bpp);
	tga_write(tdev, TGA_PLANEMASK, 0xffffffff);
	tga_write(tdev, TGA_MODE, TGA_MODE_DMA_READ_COPY | bpp);
	mb();
	ret = tga_dma_rows(tdev, args, &src, dst, cpp);
	tga_write(tdev, TGA_PIXELSHIFT, 0);
	tga_write(tdev, TGA_MODE, TGA_MODE_SIMPLE | tdev->display_bpp_bits);
	wmb();

out_unreserve:
	ttm_bo_unreserve(&bo->tbo);
out_engine:
	mutex_unlock(&tdev->submit_lock);
out_sem:
	up_write(&tdev->dma_sem);
	tga_dma_unpin(dev->dev, &src, src.npages);
out_put:
	drm_gem_object_put(gem);
out_exit:
	drm_dev_exit(idx);
	return ret;
}
