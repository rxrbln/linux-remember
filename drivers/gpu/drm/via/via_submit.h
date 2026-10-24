/* SPDX-License-Identifier: MIT */
/*
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#ifndef __VIA_SUBMIT_H__
#define __VIA_SUBMIT_H__

#include "via_drv.h"

struct via_submit_bo {
	struct via_bo *bo;
	u32 flags;
	u32 addr;		/* video memory or AGP address once validated */
	bool agp;		/* placed in AGP memory */
	bool vram_only;		/* used other than as texture */
};

struct via_submit {
	struct via_device *vdev;
	struct via_submit_bo *bos;
	u32 nr_bos;
	bool emit;		/* second pass, buffers are placed */

	bool surface_valid;
	u32 width, height;
	bool multitex;		/* HTXSMD two texture mode, sets the vertex size */
	bool tex_valid[2];
	bool tex_dummy_done;	/* unbound units got the dummy image */
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define VIA_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->vdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

int via_submit_prepare_draw(struct via_submit *s);

#endif
