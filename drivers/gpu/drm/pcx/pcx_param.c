// SPDX-License-Identifier: GPL-2.0
/*
 * Parameter buffers of the PowerVR PCX1 / PCX2 render driver: 16 KB
 * chunks of system memory, one TLB slot each (PAGE_CTRL page size code
 * 2), so no large physically contiguous allocation is needed.  The plane
 * area is mapped to user space page by page, the region area behind it
 * stays the kernel's.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * PAGE_CTRL carries address bits 31:24 of slot 0 (VxD, VERIFIED with one
 * contiguous buffer); whether the other slots may lie in another 16 MB
 * window is OPEN, so by default all chunks come from one window (module
 * parameter tlb_window, board probe "tlbwindow").
 */

#include <linux/dma-mapping.h>
#include <linux/gfp.h>
#include <linux/mm.h>
#include <linux/slab.h>

#include "pcx_drv.h"

#define PCX_CHUNK_PAGES		(PCX_PARAM_PAGE >> PAGE_SHIFT)
#define PCX_CHUNK_ORDER		ilog2(PCX_CHUNK_PAGES)
#define PCX_WINDOWS		256	/* 16 MB windows of the 32 bit bus */
#define PCX_CAND_MIN		4096	/* candidate chunks before a fallback, 64 MB */

/* 1: one 16 MB window, 0: any, 2: chunk 0 below 16 MB, the others above (probe) */
int pcx_tlb_window = 1;

struct pcx_chunk {
	struct page *page;	/* first of PCX_CHUNK_PAGES order 0 pages */
	dma_addr_t dma;
};

struct pcx_cand {
	struct pcx_chunk *c;
	u32 n, cap;
	u16 *count;		/* chunks per window */
};

static void pcx_chunk_free(struct device *dev, struct pcx_chunk *c)
{
	unsigned int i;

	dma_unmap_page(dev, c->dma, PCX_PARAM_PAGE, DMA_BIDIRECTIONAL);
	for (i = 0; i < PCX_CHUNK_PAGES; i++)
		__free_page(c->page + i);
}

static int pcx_cand_add(struct pcx_cand *cd, struct pcx_chunk *c)
{
	if (cd->n == cd->cap) {
		u32 cap = cd->cap ? 2 * cd->cap : 256;
		struct pcx_chunk *p = kvrealloc(cd->c, cap * sizeof(*p), GFP_KERNEL);

		if (!p)
			return -ENOMEM;
		cd->c = p;
		cd->cap = cap;
	}
	cd->c[cd->n++] = *c;
	cd->count[c->dma >> 24]++;
	return 0;
}

/*
 * Blocks as large as the allocator gives (down to one chunk), split into
 * order 0 pages and mapped per chunk, collected by window until one
 * window (or any, without the rule) holds n chunks.  Returns the window,
 * -1 for any, or a negative errno.
 */
static int pcx_cand_collect(struct device *dev, struct pcx_cand *cd, u32 n, gfp_t zone,
			    int mode, u32 limit)
{
	int order = min_t(int, MAX_PAGE_ORDER, ilog2(roundup_pow_of_two(n)) + PCX_CHUNK_ORDER);

	while (cd->n < limit) {
		gfp_t gfp = zone | __GFP_NOWARN | __GFP_ZERO |
			    (order > PCX_CHUNK_ORDER ? __GFP_NORETRY : 0);
		struct page *page = alloc_pages(gfp, order);
		unsigned int k;

		if (!page) {
			if (order > PCX_CHUNK_ORDER) {
				order--;
				continue;
			}
			return -ENOMEM;
		}
		split_page(page, order);
		for (k = 0; k < (1u << order) / PCX_CHUNK_PAGES; k++) {
			struct pcx_chunk c = { .page = page + k * PCX_CHUNK_PAGES };
			u32 w;

			c.dma = dma_map_page(dev, c.page, 0, PCX_PARAM_PAGE, DMA_BIDIRECTIONAL);
			if (dma_mapping_error(dev, c.dma)) {
				c.dma = 0;
				for (w = 0; w < PCX_CHUNK_PAGES; w++)
					__free_page(c.page + w);
				continue;
			}
			if ((u64)c.dma + PCX_PARAM_PAGE > (1ull << 32) ||
			    (c.dma & (PAGE_SIZE - 1)) ||
			    (c.dma >> 24) != ((c.dma + PCX_PARAM_PAGE - 1) >> 24) ||
			    (mode == 2 && !(c.dma >> 24))) {
				pcx_chunk_free(dev, &c);
				continue;
			}
			if (pcx_cand_add(cd, &c)) {
				pcx_chunk_free(dev, &c);
				return -ENOMEM;
			}
			w = c.dma >> 24;
			if (mode == 1 && cd->count[w] >= n)
				return w;
			if (mode != 1 && cd->n >= n)
				return -1;
		}
	}
	return -ENOMEM;
}

/* n chunks of window win (-1: the first n) into out, all others freed */
static void pcx_cand_take(struct device *dev, struct pcx_cand *cd, int win, u32 n,
			  struct pcx_chunk *out)
{
	u32 i, taken = 0;

	for (i = 0; i < cd->n; i++) {
		if (taken < n && (win < 0 || (cd->c[i].dma >> 24) == (u32)win))
			out[taken++] = cd->c[i];
		else
			pcx_chunk_free(dev, &cd->c[i]);
	}
	cd->n = 0;
}

static void pcx_cand_drop(struct device *dev, struct pcx_cand *cd)
{
	u32 i;

	for (i = 0; i < cd->n; i++)
		pcx_chunk_free(dev, &cd->c[i]);
	cd->n = 0;
	memset(cd->count, 0, PCX_WINDOWS * sizeof(*cd->count));
}

static int pcx_param_chunks(struct device *dev, u32 n, struct pcx_chunk *out)
{
	struct pcx_cand cd = { 0 };
	u32 limit = max_t(u32, 4 * n, PCX_CAND_MIN);
	int mode = READ_ONCE(pcx_tlb_window), win, ret = 0;

	cd.count = kcalloc(PCX_WINDOWS, sizeof(*cd.count), GFP_KERNEL);
	if (!cd.count)
		return -ENOMEM;
	if (mode == 2) {
		/* Probe of the window rule: slot 0 below 16 MB, the rest above */
		win = pcx_cand_collect(dev, &cd, 1, GFP_KERNEL | GFP_DMA, 0, limit);
		if (win == -1) {
			pcx_cand_take(dev, &cd, -1, 1, out);
			win = pcx_cand_collect(dev, &cd, n - 1, GFP_KERNEL | __GFP_DMA32, 2,
					       limit);
			if (win == -1)
				pcx_cand_take(dev, &cd, -1, n - 1, out + 1);
			else
				pcx_chunk_free(dev, out);
		}
	} else {
		win = pcx_cand_collect(dev, &cd, n, GFP_KERNEL | __GFP_DMA32, mode, limit);
		if (win < -1 && mode == 1) {
			/* The first 16 MB always share address bits 31:24 */
			pcx_cand_drop(dev, &cd);
			win = pcx_cand_collect(dev, &cd, n, GFP_KERNEL | GFP_DMA, mode, limit);
		}
		if (win >= -1)
			pcx_cand_take(dev, &cd, win, n, out);
	}
	if (win < -1)
		ret = win;
	pcx_cand_drop(dev, &cd);
	kvfree(cd.c);
	kfree(cd.count);
	return ret;
}

void pcx_param_free(struct device *dev, struct pcx_param *p)
{
	u32 i;

	for (i = 0; i < p->owned; i++) {
		struct pcx_chunk c = { .page = p->pages[i * PCX_CHUNK_PAGES], .dma = p->dma[i] };

		pcx_chunk_free(dev, &c);
	}
	if (p->region)
		dma_free_coherent(dev, p->region_bytes, p->region, p->region_dma);
	kvfree(p->pages);
	kvfree(p->dma);
	kfree(p);
}

/*
 * size bytes of planes (TLB slots from 0) and region_bytes of region area:
 * PCX2 in the chunks after the planes (OBJECT_OFFSET = size | 1), PCX1 a
 * contiguous buffer at a bus address (OBJECT_OFFSET physical)
 */
struct pcx_param *pcx_param_alloc(struct pcx_device *ldev, u32 size, u32 region_bytes)
{
	struct device *dev = ldev->drm.dev;
	bool tlb_regions = ldev->chip->tlb_regions;
	u32 pchunks = size / PCX_PARAM_PAGE, i, j;
	struct pcx_chunk *c;
	struct pcx_param *p;
	int ret;

	p = kzalloc_obj(*p);
	if (!p)
		return ERR_PTR(-ENOMEM);
	p->region_bytes = tlb_regions ? ALIGN(region_bytes, PCX_PARAM_PAGE) :
					PAGE_ALIGN(region_bytes);
	p->nchunks = pchunks + (tlb_regions ? p->region_bytes / PCX_PARAM_PAGE : 0);
	p->plane_chunks = pchunks;
	if (p->nchunks > PCX_TLB_SLOTS) {
		kfree(p);
		return ERR_PTR(-EINVAL);
	}
	c = kcalloc(p->nchunks, sizeof(*c), GFP_KERNEL);
	p->pages = kvcalloc(p->nchunks * PCX_CHUNK_PAGES, sizeof(*p->pages), GFP_KERNEL);
	p->dma = kvcalloc(p->nchunks, sizeof(*p->dma), GFP_KERNEL);
	if (!c || !p->pages || !p->dma) {
		ret = -ENOMEM;
		goto err;
	}
	ret = pcx_param_chunks(dev, p->nchunks, c);
	if (ret)
		goto err;
	for (i = 0; i < p->nchunks; i++) {
		p->dma[i] = c[i].dma;
		for (j = 0; j < PCX_CHUNK_PAGES; j++)
			p->pages[i * PCX_CHUNK_PAGES + j] = c[i].page + j;
	}
	p->owned = p->nchunks;
	kfree(c);
	c = NULL;
	if (!tlb_regions) {
		p->region = dma_alloc_coherent(dev, p->region_bytes, &p->region_dma,
					       GFP_KERNEL | __GFP_NOWARN);
		if (!p->region) {
			ret = -ENOMEM;
			goto err;
		}
	}

	/* Unused slots repeat chunk 0: every ISP offset reads the client's buffer */
	for (i = 0; i < p->nchunks; i++)
		p->tlb[i] = (u32)(p->dma[i] >> 12);
	for (; i < PCX_TLB_SLOTS; i++)
		p->tlb[i] = p->tlb[0];
	p->page_ctrl = PCX_PAGE_CTRL_VALUE(p->dma[0]);
	if (READ_ONCE(pcx_tlb_window) != 1)
		drm_info(&ldev->drm, "parameter buffer: slot 0 at %pad, last slot at %pad\n",
			 &p->dma[0], &p->dma[p->nchunks - 1]);
	return p;
err:
	kfree(c);
	pcx_param_free(dev, p);
	return ERR_PTR(ret);
}

/* Region stream (little endian words) to the region area, then the CPU writes to the device */
void pcx_param_upload(struct device *dev, struct pcx_param *p, const __le32 *words, u32 ndw)
{
	size_t bytes = (size_t)ndw * 4, off = 0;
	u32 i;

	if (p->region) {
		memcpy(p->region, words, bytes);
	} else {
		while (off < bytes) {
			size_t pg = p->plane_chunks * PCX_CHUNK_PAGES + off / PAGE_SIZE;
			size_t n = min_t(size_t, bytes - off, PAGE_SIZE);

			memcpy(page_address(p->pages[pg]), (const u8 *)words + off, n);
			off += n;
		}
	}
	for (i = 0; i < p->nchunks; i++)
		dma_sync_single_for_device(dev, p->dma[i], PCX_PARAM_PAGE, DMA_BIDIRECTIONAL);
}

/* CPU mapping of the plane area, page by page */
vm_fault_t pcx_param_fault(struct pcx_param *p, pgoff_t pgoff, struct vm_fault *vmf)
{
	struct page *page;

	if (pgoff >= (pgoff_t)p->plane_chunks * PCX_CHUNK_PAGES)
		return VM_FAULT_SIGBUS;
	page = p->pages[pgoff];
	get_page(page);
	vmf->page = page;
	return 0;
}
