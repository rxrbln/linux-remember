// SPDX-License-Identifier: GPL-2.0
/*
 * PRIME export of the Matrox driver's video memory buffers, for render-only
 * devices drawing into them (PowerVR PCX).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include "mga_drv.h"

/* Video memory buffers only, pinned there while an importer is attached */
struct dma_buf *mga_gem_prime_export(struct drm_gem_object *gem, int flags)
{
	if (to_mga_bo(gem)->domain != MGA_GEM_DOMAIN_VRAM)
		return ERR_PTR(-EINVAL);
	return drm_ttm_vram_prime_export(gem, flags);
}
