/* SPDX-License-Identifier: GPL-2.0 */
/*
 * PRIME export of TTM video memory buffer objects (drm_ttm_vram_prime.c).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#ifndef DRM_TTM_VRAM_PRIME_H
#define DRM_TTM_VRAM_PRIME_H

#include <linux/types.h>

struct dma_buf;
struct dma_fence;
struct drm_device;
struct drm_gem_object;

struct dma_buf *drm_ttm_vram_prime_export(struct drm_gem_object *obj, int flags);
struct drm_gem_object *drm_ttm_vram_prime_import(struct drm_device *dev,
						 struct dma_buf *dma_buf);
struct dma_fence *drm_ttm_vram_prime_foreign_fence(struct drm_gem_object *obj,
						   u64 context, bool write);

#endif
