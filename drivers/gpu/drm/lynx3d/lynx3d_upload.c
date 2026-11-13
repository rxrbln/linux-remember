// SPDX-License-Identifier: GPL-2.0
/*
 * LYNX3D_KPKT_UPLOAD by the CPU: the staging (or VRAM) source mapped by
 * TTM, copied into the VRAM destination through its write combined (on
 * the TM5800 uncached) mapping in ascending order.  Both bos are reserved
 * by the submission.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/slab.h>

#include <drm/ttm/ttm_bo.h>

#include "lynx3d_submit.h"

struct lynx3d_kmap {
	struct ttm_bo_kmap_obj map;
	void *virt;
	bool iomem;
};

/* size bytes at offset of bo */
static int lynx3d_kmap(struct lynx3d_bo *bo, u32 offset, u32 size,
		       struct lynx3d_kmap *m)
{
	unsigned long first = offset >> PAGE_SHIFT;
	unsigned long last = (offset + size - 1) >> PAGE_SHIFT;
	int ret;

	ret = ttm_bo_kmap(&bo->tbo, first, last - first + 1, &m->map);
	if (ret)
		return ret;
	m->virt = (u8 *)ttm_kmap_obj_virtual(&m->map, &m->iomem) +
		  (offset & ~PAGE_MASK);
	return 0;
}

const void *lynx3d_upload_map(struct lynx3d_submit *s, const struct lynx3d_kop *k,
			      void **cookie)
{
	struct lynx3d_kmap *m = kzalloc_obj(*m);

	*cookie = m;
	if (!m)
		return NULL;
	if (lynx3d_kmap(k->src_bo, k->src_off, k->size, m)) {
		kfree(m);
		*cookie = NULL;
		return NULL;
	}
	/* the DMA path maps system memory sources only */
	WARN_ON_ONCE(m->iomem);
	return m->virt;
}

void lynx3d_upload_unmap(void *cookie)
{
	struct lynx3d_kmap *m = cookie;

	if (!m)
		return;
	ttm_bo_kunmap(&m->map);
	kfree(m);
}

#define LYNX3D_BOUNCE	4096

int lynx3d_upload_cpu(struct lynx3d_submit *s, const struct lynx3d_kop *k)
{
	struct lynx3d_kmap src = { 0 }, dst = { 0 };
	u32 done, n;
	void *bounce;
	int ret;

	ret = lynx3d_kmap(k->src_bo, k->src_off, k->size, &src);
	if (ret)
		return ret;
	ret = lynx3d_kmap(k->dst_bo, k->dst_off, k->size, &dst);
	if (ret)
		goto out_src;

	if (!src.iomem && dst.iomem) {
		memcpy_toio((void __iomem *)dst.virt, src.virt, k->size);
	} else if (!dst.iomem) {
		/* evicted destinations are impossible while reserved in VRAM */
		ret = -EINVAL;
	} else {
		/* VRAM to VRAM through a cached bounce buffer */
		bounce = kmalloc(LYNX3D_BOUNCE, GFP_KERNEL);
		if (!bounce) {
			ret = -ENOMEM;
			goto out_dst;
		}
		for (done = 0; done < k->size; done += n) {
			n = min(k->size - done, (u32)LYNX3D_BOUNCE);
			memcpy_fromio(bounce, (void __iomem *)src.virt + done, n);
			memcpy_toio((void __iomem *)dst.virt + done, bounce, n);
		}
		kfree(bounce);
	}
out_dst:
	ttm_bo_kunmap(&dst.map);
out_src:
	ttm_bo_kunmap(&src.map);
	return ret;
}
