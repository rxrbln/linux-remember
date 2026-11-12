/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Command stream validation state of the SiS 310 family render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#ifndef __SIS315_SUBMIT_H__
#define __SIS315_SUBMIT_H__

#include "sis315_drv.h"

#define SIS315_ADDR_UNSET	-1

struct sis315_submit_bo {
	struct sis315_bo *bo;
	u32 flags;
	u32 addr;		/* video memory offset */
};

struct sis315_addr {
	int bo;			/* submit bo index, SIS315_ADDR_UNSET */
	u32 offset;
};

struct sis315_submit {
	struct sis315_device *sdev;
	struct sis315_submit_bo *bos;
	u32 nr_bos;		/* user bos, the scratch bo follows when used */
	u32 nr_user;
	const struct drm_sis315_reloc *relocs;
	u32 nr_relocs;
	u32 next_reloc;

	struct sis315_hw_state hw;
	struct sis315_addr color, z;
	struct sis315_addr tex[SIS315_TEX_STAGES][SIS315_TEX_LEVELS];

	u32 *out;
	u32 out_pos;
	bool has_2d;
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define SIS315_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->sdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

void sis315_parse_init(struct sis315_submit *s, const struct sis315_hw_state *hw);
int sis315_parse(struct sis315_submit *s, u32 *cmds, u32 ndw);

#endif
