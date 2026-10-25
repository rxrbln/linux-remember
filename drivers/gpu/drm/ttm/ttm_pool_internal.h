/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/* Copyright (c) 2025 Valve Corporation
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#ifndef _TTM_POOL_INTERNAL_H_
#define _TTM_POOL_INTERNAL_H_

#include <linux/highmem.h>
#include <drm/ttm/ttm_allocation.h>
#include <drm/ttm/ttm_pool.h>

#ifdef CONFIG_PPC
#include <asm/cacheflush.h>
#endif

static inline bool ttm_pool_uses_dma_alloc(struct ttm_pool *pool)
{
	return pool->alloc_flags & TTM_ALLOCATION_POOL_USE_DMA_ALLOC;
}

static inline bool ttm_pool_uses_dma32(struct ttm_pool *pool)
{
	return pool->alloc_flags & TTM_ALLOCATION_POOL_USE_DMA32;
}

/*
 * Without page attribute changes (x86 only) the cached kernel mapping aliases
 * the uncached or write-combined CPU and device views of a page: write back
 * its dirty lines after kernel writes, before the page is used through those.
 */
static inline void ttm_pool_flush_alias(struct page *p)
{
#ifdef CONFIG_PPC
	void *va = kmap_local_page(p);

	flush_dcache_range((unsigned long)va, (unsigned long)va + PAGE_SIZE);
	kunmap_local(va);
#endif
}

static inline unsigned int ttm_pool_beneficial_order(struct ttm_pool *pool)
{
	return pool->alloc_flags & 0xff;
}

/*
 * Implemented in ttm_pool.c, used by ttm_backup.c. Returns true if a fault
 * should be injected mid-compound to test the reactive split-and-retry
 * fallback in ttm_pool_backup(). Always returns false when
 * CONFIG_FAULT_INJECTION is disabled.
 */
bool ttm_backup_fault_inject_folio(void);

#endif
