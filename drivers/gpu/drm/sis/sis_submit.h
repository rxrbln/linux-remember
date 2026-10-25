/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * Packet validation state shared by the SiS 300 series and 6326 paths.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#ifndef _SIS_SUBMIT_H_
#define _SIS_SUBMIT_H_

#include "sis_drv.h"

#define SIS_DIRTY_CONTEXT	0x1
#define SIS_DIRTY_TEX0		0x2
#define SIS_DIRTY_TEX1		0x4
#define SIS_DIRTY_CLIP		0x8

/* Limits of the 12 bit pitch fields (dwords) and the 13 bit clip fields */
#define SIS_MAX_PITCH		(SIS_DST_PITCH_MASK * 4)
#define SIS_MAX_DIM		4096
#define SIS_2D_MAX_PITCH	0xfffc
#define SIS_2D_MAX_HEIGHT	2048
#define SIS_TEX_MAX_LOG2	10	/* 1024 texels like the DRI1 driver */

struct sis_submit_bo {
	struct sis_bo *bo;
	u32 flags;
	u32 addr;		/* video memory offset or AGP bus address */
	bool agp;		/* placed in AGP memory */
	bool vram_only;		/* used other than as texture */
};

struct sis_tex_regs {
	bool valid;
	u32 set;
	u32 mip;
	u32 border;
	u32 nlevels;
	u32 addr[SIS_TEX_LEVELS];
	u32 pitch[SIS_TEX_LEVELS];	/* hardware encoding */
};

struct sis_submit {
	struct sis_device *sdev;
	struct sis_submit_bo *bos;
	u32 nr_bos;
	bool emit;
	bool wrote;		/* registers written in the emit pass */

	/* Sanitized 3D state */
	bool ctx_valid;
	u32 width, height;
	u32 tenable, tenable2, zset, zbias, zmask, zaddr;
	u32 alphaset, dstset, dstmask, dstaddr;
	u32 fogset, fogfar, foginv, fogdensity;
	u32 stencilset, stencilset2, blend;
	u32 texblend[5];
	struct sis_tex_regs tex[2];
	struct drm_sis_pkt_clip clip;
	u32 dirty;

	/* SiS 6326 3D state */
	u32 translow;
	u32 alphaaddr;
	u32 primset;		/* last primitive setting written, 0 none */
	struct sis6326_tex_regs {
		bool valid;
		u32 set, blend, trans_high, size, color0, color1, lum, border;
		u32 nlevels;
		u32 addr[SIS_TEX_LEVELS_6326];
		u32 pitch[SIS_TEX_LEVELS_6326];	/* hardware encoding */
	} tex6326;
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define SIS_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->sdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

int sis_check_bo(struct sis_submit *s, u32 index, u32 offset, u64 size,
		 u32 flags, struct sis_submit_bo **psbo);
int sis_lookup_bo(struct sis_submit *s, u32 index, u32 offset, u64 size,
		  u32 flags, u32 *addr);
u64 sis_rect_extent(u32 pitch, u32 cpp, u32 w, u32 h);

				/* sis6326.c */
int sis6326_pkt_context(struct sis_submit *s, const u32 *data);
int sis6326_pkt_texture(struct sis_submit *s, const u32 *data);
int sis6326_pkt_vertex(struct sis_submit *s, const u32 *data, u32 ndw);
int sis6326_pkt_fill(struct sis_submit *s, const u32 *data);
int sis6326_pkt_blit(struct sis_submit *s, const u32 *data);

#endif
