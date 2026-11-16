// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP VISUALIZE-FX5/FX10 DMA read back: card surface rectangles into a 32 KB
 * host buffer of 2 KB blocks, as the X server's legoDmaReadFramebuffer, the
 * blocks round robin with several in flight as HP's GL legoDmaGetBlock
 * (hp-visualize docs/dma-readback.md, dma.md, irq-dma.md).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Per block: three marker words after the data preset to 1, the kick word
 * (n + 3) << 18 | block offset | 1 to 0xaa007c, the rectangle and start, the
 * data words 2, 3, 4 to 0xaa0080; the card stores the rows back to back
 * from the block start and 2 into the first marker when done.  Words land
 * in host order (HP's fast copy takes them as they are).  Which channel
 * window HP's GCDMA_SET programs is open, so both point at our buffer, which
 * bounds the card's writes either way (card verified exact, dma=0: PIO).
 */
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/module.h>

#include <drm/drm_print.h>

#include "visfx_drv.h"

static bool visfx_use_dma = true;
module_param_named(dma, visfx_use_dma, bool, 0444);
MODULE_PARM_DESC(dma, "Read back 32 bpp surfaces by DMA (default on, 0: PIO)");

/* HP's kernel limit 32 KB (graph_dma_alloc), HP GL's largest block 2 KB */
#define VISFX_DMA_BUF		0x8000
#define VISFX_DMA_BLOCK		0x800
#define VISFX_DMA_NBLOCKS	(VISFX_DMA_BUF / VISFX_DMA_BLOCK)
#define VISFX_DMA_WORDS		(VISFX_DMA_BLOCK / 4 - 3)	/* 509 data words */
#define VISFX_DMA_TIMEOUT_US	100000

/* buffer window registers of the two channels (sys region), start / end */
static const u32 visfx_dma_windows[] = { 0x2d4070, 0x254870 };

static void visfx_dma_window(struct visfx_device *vfx, bool on)
{
	unsigned int i;
	u32 lo = lower_32_bits(vfx->dma_addr);

	for (i = 0; i < ARRAY_SIZE(visfx_dma_windows); i++) {
		u32 r = visfx_dma_windows[i];

		visfx_wr_sys(vfx, r, on ? upper_32_bits(vfx->dma_addr) : 0);
		/* start | priv << 1 | valid, last page | valid; user window (priv 0) as X */
		visfx_wr_sys(vfx, r + 4, on ? (lo & 0xfffff000) | 1 : 0);
		visfx_wr_sys(vfx, r + 8, on ? ((lo + VISFX_DMA_BUF - 0x1000) & 0xfffff000) | 1 : 0);
	}
}

int visfx_dma_init(struct visfx_device *vfx)
{
	if (!visfx_use_dma || !vfx->screen.bmap)
		return 0;
	if (dma_set_mask_and_coherent(&vfx->pdev->dev, DMA_BIT_MASK(32)))
		return 0;
	vfx->dma_buf = dma_alloc_coherent(&vfx->pdev->dev, VISFX_DMA_BUF, &vfx->dma_addr,
					  GFP_KERNEL);
	if (!vfx->dma_buf) {
		drm_warn(&vfx->drm, "no DMA buffer, PIO read back\n");
		return 0;
	}
	mutex_lock(&vfx->hw_lock);
	visfx_dma_window(vfx, true);
	mutex_unlock(&vfx->hw_lock);
	drm_info(&vfx->drm, "DMA read back through %pad\n", &vfx->dma_addr);
	return 0;
}

void visfx_dma_fini(struct visfx_device *vfx)
{
	if (!vfx->dma_buf)
		return;
	mutex_lock(&vfx->hw_lock);
	if (!visfx_direct_begin(vfx))
		visfx_wait_idle(vfx);
	visfx_dma_window(vfx, false);
	mutex_unlock(&vfx->hw_lock);
	dma_free_coherent(&vfx->pdev->dev, VISFX_DMA_BUF, vfx->dma_buf, vfx->dma_addr);
	vfx->dma_buf = NULL;
}

bool visfx_dma_usable(struct visfx_device *vfx, const struct visfx_surface *src)
{
	/* kind 2: 4 bytes per pixel, one word each */
	return vfx->dma_buf && !vfx->dma_failed && (src->bmap & 3) == 2;
}

struct visfx_dma_job {
	u32 cx, row, w, rows;
};

/* block idx: rows x w pixels from (x, y), queued behind the blocks in flight */
static int visfx_dma_kick(struct visfx_device *vfx, u32 idx, u32 x, u32 y, u32 w, u32 rows)
{
	u32 *blk = (u32 *)(vfx->dma_buf + idx * VISFX_DMA_BLOCK);
	u32 n = w * rows;
	int ret;

	WRITE_ONCE(blk[n], 1);
	WRITE_ONCE(blk[n + 1], 1);
	WRITE_ONCE(blk[n + 2], 1);
	wmb();
	ret = visfx_fifo_reserve(vfx, 8);
	if (ret)
		return ret;
	visfx_wr(vfx, VISFX_DMA_KICK, (n + 3) << 18 | idx * VISFX_DMA_BLOCK | 1);
	visfx_wr(vfx, VISFX_RECT_DST, VISFX_XY(x, y));
	visfx_wr(vfx, VISFX_RECT_SIZE, VISFX_XY(w, rows));
	visfx_wr(vfx, VISFX_RECT_SRC + VISFX_START_ALIAS, VISFX_XY(x, y));
	visfx_wr(vfx, VISFX_DMA_DATA, 2);
	visfx_wr(vfx, VISFX_DMA_DATA, 3);
	visfx_wr(vfx, VISFX_DMA_DATA, 4);
	return 0;
}

/* LegoScreen::dmaFinish: the first marker 1 pending, 2 done, anything else a fault */
static int visfx_dma_wait(struct visfx_device *vfx, u32 idx, u32 n)
{
	const u32 *blk = (const u32 *)(vfx->dma_buf + idx * VISFX_DMA_BLOCK);
	u32 m;
	int ret;

	ret = read_poll_timeout(READ_ONCE, m, m != 1, 1, VISFX_DMA_TIMEOUT_US, false, blk[n]);
	if (!ret && m == 2) {
		rmb();
		return 0;
	}
	drm_err_ratelimited(&vfx->drm, "DMA block marker 0x%08x, status 0x%08x\n", ret ? 1 : m,
			    visfx_rd(vfx, VISFX_STATUS));
	return ret ?: -EIO;
}

/*
 * legoDmaReadFramebuffer: full screen clip, read command fmt << 24 | 0x30 << 16
 * with the source map, then blocks of up to 509 words; rows wider than a
 * block are split into column strips.
 */
int visfx_dma_download(struct visfx_device *vfx, const struct visfx_surface *src,
		       u32 x, u32 y, u32 w, u32 h, u8 *dst, u32 pitch)
{
	struct visfx_dma_job jobs[VISFX_DMA_NBLOCKS];
	u32 cx, row, total = 0, kicked = 0, done = 0;
	int ret;

	ret = visfx_wait_idle(vfx) ?: visfx_fifo_reserve(vfx, 10);
	if (ret)
		return ret;
	visfx_wr(vfx, VISFX_OP_MARK, VISFX_OP_BEGIN);
	visfx_wr(vfx, VISFX_ROP, 0);
	visfx_wr(vfx, VISFX_CLIP_MIN, 0);
	visfx_wr(vfx, VISFX_CLIP_MAX, VISFX_XY(0x7fff, 0x7fff));
	visfx_wr(vfx, VISFX_PIX_OFFSET, 0);
	visfx_wr(vfx, VISFX_CLIP_REC, 0);
	visfx_wr(vfx, VISFX_ENGINE_CTRL, 0);
	visfx_wr(vfx, VISFX_SRC_FMT, VISFX_CMD_FMT(src->fmt));
	visfx_wr(vfx, VISFX_CMD, VISFX_CMD_FMT(src->fmt) | VISFX_CMD_DMA_READ);
	visfx_wr(vfx, VISFX_SRC_BMAP, src->bmap);

	/* blocks round robin, up to all of them queued while finished ones are copied out */
	for (cx = 0; cx < w; cx += VISFX_DMA_WORDS) {
		u32 sw = min(w - cx, (u32)VISFX_DMA_WORDS), per = VISFX_DMA_WORDS / sw;

		for (row = 0; row < h; row += per)
			total++;
	}
	cx = row = 0;
	while (!ret && done < total) {
		while (kicked < total && kicked - done < VISFX_DMA_NBLOCKS) {
			struct visfx_dma_job *j = &jobs[kicked % VISFX_DMA_NBLOCKS];
			u32 sw = min(w - cx, (u32)VISFX_DMA_WORDS);

			j->cx = cx;
			j->row = row;
			j->w = sw;
			j->rows = min(VISFX_DMA_WORDS / sw, h - row);
			ret = visfx_dma_kick(vfx, kicked % VISFX_DMA_NBLOCKS, x + cx, y + row, sw,
					     j->rows);
			if (ret)
				break;
			kicked++;
			row += j->rows;
			if (row >= h) {
				row = 0;
				cx += VISFX_DMA_WORDS;
			}
		}
		if (!ret) {
			const struct visfx_dma_job *j = &jobs[done % VISFX_DMA_NBLOCKS];
			const u32 *blk = (const u32 *)(vfx->dma_buf +
						       (done % VISFX_DMA_NBLOCKS) * VISFX_DMA_BLOCK);
			u32 r, i;

			ret = visfx_dma_wait(vfx, done % VISFX_DMA_NBLOCKS, j->w * j->rows);
			for (r = 0; !ret && r < j->rows; r++) {
				u32 *d = (u32 *)(dst + (j->row + r) * pitch) + j->cx;

				for (i = 0; i < j->w; i++)
					d[i] = READ_ONCE(blk[r * j->w + i]);
			}
			done++;
		}
	}
	/* blocks still queued write into the buffer: drained before it is reused */
	if (ret)
		visfx_wait_idle(vfx);
	if (!visfx_fifo_reserve(vfx, 1))
		visfx_wr(vfx, VISFX_OP_MARK, 0);
	return ret;
}
