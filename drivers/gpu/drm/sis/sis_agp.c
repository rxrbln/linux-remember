// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * AGP support for the SiS 300 series driver: textures may be fetched from
 * the GART, vertices optionally through the AGP command list of the 3D
 * engine (REG_3D_AGPCmBase), which the DRI1 driver had disabled by default.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/module.h>
#include <linux/vmalloc.h>

#include <drm/ttm/ttm_range_manager.h>

#include "sis_drv.h"

static int sis_agpmode = -1;
module_param_named(agpmode, sis_agpmode, int, 0444);
MODULE_PARM_DESC(agpmode, "AGP mode (-1 = highest supported, 0 = no AGP, 1, 2, 4)");

static bool sis_agp_vertex;
module_param_named(agp_vertex, sis_agp_vertex, bool, 0444);
MODULE_PARM_DESC(agp_vertex, "Fetch vertices from AGP memory instead of MMIO writes (default: off)");

#if IS_ENABLED(CONFIG_AGP)

#define SIS_AGP_VTX_SIZE	(SIS_VTX_CHUNKS * SIS_VTX_CHUNK_SIZE)

int sis_agp_init(struct sis_device *sdev)
{
	struct pci_dev *pdev = to_pci_dev(sdev->drm.dev);
	unsigned long aper_pages, pg_start, vtx_pages = 0;
	struct agp_kern_info info;
	struct agp_memory *mem = NULL;
	u32 rates, mode;
	unsigned int i;
	int ret;

	/* The integrated chips sit on the AGP bus of their host bridge, the
	 * 6326 fetches only textures by its own system memory addresses
	 */
	if (!sis_agpmode || sis_is_6326(sdev) ||
	    (sdev->chipset == SIS_CHIP_300 &&
	     !pci_find_capability(pdev, PCI_CAP_ID_AGP)))
		return 0;

	sdev->agp_bridge = agp_backend_acquire(pdev);
	if (!sdev->agp_bridge) {
		drm_info(&sdev->drm, "AGP unavailable, textures in video memory only\n");
		return 0;
	}

	ret = agp_copy_info(sdev->agp_bridge, &info);
	if (ret)
		goto err_release;

	rates = info.mode & 0x7;
	if (sis_agpmode > 0)
		rates &= sis_agpmode;
	if (!rates) {
		ret = -EINVAL;
		goto err_release;
	}
	mode = (info.mode & ~0x7) | (1 << __fls(rates));
	agp_enable(sdev->agp_bridge, mode);

	aper_pages = (info.aper_size * SZ_1M) >> PAGE_SHIFT;
	pg_start = aper_pages;

	if (sis_agp_vertex) {
		vtx_pages = SIS_AGP_VTX_SIZE >> PAGE_SHIFT;
		if (aper_pages < 2 * vtx_pages) {
			ret = -ENOSPC;
			goto err_release;
		}

		mem = agp_allocate_memory(sdev->agp_bridge, vtx_pages,
					  AGP_NORMAL_MEMORY);
		if (!mem) {
			ret = -ENOMEM;
			goto err_release;
		}

		pg_start = aper_pages - vtx_pages;
		ret = agp_bind_memory(mem, pg_start);
		if (ret)
			goto err_free;

		/* Uncached CPU view, AGP memory is not snooped on all chipsets */
		sdev->agp_vtx_cpu = vmap(mem->pages, mem->page_count, VM_MAP,
					 pgprot_noncached(PAGE_KERNEL));
		if (!sdev->agp_vtx_cpu) {
			ret = -ENOMEM;
			goto err_unbind;
		}

		for (i = 0; i < SIS_VTX_CHUNKS; i++) {
			sdev->vtx[i].cpu = sdev->agp_vtx_cpu + i * SIS_VTX_CHUNK_SIZE;
			sdev->vtx[i].bus = info.aper_base + (pg_start << PAGE_SHIFT) +
					   i * SIS_VTX_CHUNK_SIZE;
			sdev->vtx[i].seqno = 0;
		}
		sdev->agp_vertex = true;
	}

	sdev->agp_mem = mem;
	sdev->agp_base = info.aper_base;
	sdev->agp_tt_pages = pg_start;

	drm_info(&sdev->drm, "AGP %ux, %zu MiB aperture\n", 1 << __fls(rates),
		 info.aper_size);
	return 0;

err_unbind:
	agp_unbind_memory(mem);
err_free:
	agp_free_memory(mem);
err_release:
	agp_backend_release(sdev->agp_bridge);
	sdev->agp_bridge = NULL;
	drm_info(&sdev->drm, "AGP setup failed (%d), textures in video memory only\n",
		 ret);
	return 0;
}

void sis_agp_fini(struct sis_device *sdev)
{
	if (!sdev->agp_bridge)
		return;

	if (sdev->agp_mem) {
		vunmap(sdev->agp_vtx_cpu);
		agp_unbind_memory(sdev->agp_mem);
		agp_free_memory(sdev->agp_mem);
		sdev->agp_mem = NULL;
	}
	agp_backend_release(sdev->agp_bridge);
	sdev->agp_bridge = NULL;
	sdev->agp_vertex = false;
	sdev->agp_tt_pages = 0;
}

int sis_agp_ttm_init(struct sis_device *sdev)
{
	if (!sdev->agp_tt_pages)
		return 0;
	return ttm_range_man_init(&sdev->bdev, TTM_PL_TT, true,
				  sdev->agp_tt_pages);
}

void sis_agp_ttm_fini(struct sis_device *sdev)
{
	if (sdev->agp_tt_pages)
		ttm_range_man_fini(&sdev->bdev, TTM_PL_TT);
}

/* Called with submit_lock held, the oldest chunk is reused round robin */
int sis_vtx_alloc(struct sis_device *sdev, struct sis_vtx_chunk **chunk)
{
	struct sis_vtx_chunk *c = &sdev->vtx[sdev->vtx_next];
	int ret;

	/* Used by the batch being written, close it to wait for it */
	if (c->seqno > sdev->seq_emitted)
		sis_batch_emitted(sdev);
	ret = sis_seq_wait(sdev, c->seqno);
	if (ret)
		return ret;

	sdev->vtx_next = (sdev->vtx_next + 1) % SIS_VTX_CHUNKS;
	c->seqno = sdev->seq_emitted + 1;
	*chunk = c;
	return 0;
}

#else

int sis_agp_init(struct sis_device *sdev)
{
	return 0;
}

void sis_agp_fini(struct sis_device *sdev)
{
}

int sis_agp_ttm_init(struct sis_device *sdev)
{
	return 0;
}

void sis_agp_ttm_fini(struct sis_device *sdev)
{
}

int sis_vtx_alloc(struct sis_device *sdev, struct sis_vtx_chunk **chunk)
{
	return -ENODEV;
}

#endif
