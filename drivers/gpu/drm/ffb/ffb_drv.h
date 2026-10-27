/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/* ffb_drv.h: Creator/Creator3D/Elite3D direct rendering driver.
 *
 * Copyright (C) 2000 David S. Miller (davem@redhat.com)
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#ifndef __FFB_DRV_H__
#define __FFB_DRV_H__

#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/wait.h>
#include <linux/xarray.h>

#include <drm/drm_device.h>
#include <drm/drm_gem.h>
#include <drm/ffb_drm.h>

#define DRIVER_AUTHOR		"David S. Miller, René Rebe"

#define DRIVER_NAME		"ffb"
#define DRIVER_DESC		"Creator/Creator3D/Elite3D"

#define DRIVER_MAJOR		2
#define DRIVER_MINOR		0
#define DRIVER_PATCHLEVEL	0

/* Physical offsets from the board base (OF reg entry 0) */
#define FFB_EXP_POFF		0x00200000UL	/* board strapping bits */
#define FFB_FBC_KREGS_POFF	0x00610000UL	/* FBC kernel registers */
#define FFB_FBC_KREGS_SIZE	0x00002000UL
#define FFB_SFB32_POFF		0x05000000UL	/* 32-bit smart frame buffer */
#define FFB_SFB32_SIZE		0x01000000UL
#define FFB_FBC_SIZE		0x00002000UL
#define FFB_AFB_TEX_OFF		0x00002000UL	/* after the FBC page */
#define FFB_AFB_TEX_SIZE	0x00002000UL

#define FFB_SFB_STRIDE_SHIFT	13		/* 2048 pixels of 4 bytes */
#define FFB_MAX_DIM		2048
#define FFB_MAX_COORD		32767	/* X window coordinate range */

/* Kernel only registers */
#define FFB_REG_SUVTX		0x100
#define FFB_REG_FBCFG0		0x270
#define FFB_REG_RAWSTENCILCTL	0x2cc
#define FFB_REG_UCSR		0x900
#define FFB_REG_MER		0x980	/* mode enable */
#define FFB_MER_DRA		0x00000040	/* no SFB read-ahead */
#define FFB_MER_EIRA		0x00000080	/* read-ahead, increasing addresses */
#define FFB_REG_AFB_FEM		0x1540

/* Pixel processor control, two bit fields of zero keep the old value */
#define FFB_PPC_FW_DISABLE	0x800000
#define FFB_PPC_FW_ENABLE	0xc00000
#define FFB_PPC_FW_MASK		0xc00000
#define FFB_PPC_ACE_DISABLE	0x040000
#define FFB_PPC_ACE_AUX_SUB	0x080000
#define FFB_PPC_ACE_AUX_ADD	0x0c0000
#define FFB_PPC_ACE_MASK	0x0c0000
#define FFB_PPC_DCE_DISABLE	0x020000
#define FFB_PPC_DCE_MASK	0x030000
#define FFB_PPC_ABE_DISABLE	0x008000
#define FFB_PPC_ABE_MASK	0x00c000
#define FFB_PPC_VCE_DISABLE	0x001000
#define FFB_PPC_VCE_2D		0x002000
#define FFB_PPC_VCE_3D		0x003000
#define FFB_PPC_VCE_MASK	0x003000
#define FFB_PPC_APE_DISABLE	0x000800
#define FFB_PPC_APE_MASK	0x000c00
#define FFB_PPC_TBE_OPAQUE	0x000200
#define FFB_PPC_ZS_VAR		0x000080
#define FFB_PPC_ZS_CONST	0x0000c0
#define FFB_PPC_YS_VAR		0x000020
#define FFB_PPC_YS_CONST	0x000030
#define FFB_PPC_YS_MASK		0x000030
#define FFB_PPC_XS_WID		0x000004
#define FFB_PPC_XS_MASK		0x00000c
#define FFB_PPC_CS_VAR		0x000002
#define FFB_PPC_CS_CONST	0x000003

#define FFB_XCLIP_TEST_ALWAYS	0x00000000

/* Frame buffer control */
#define FFB_FBC_WB_A		0x20000000
#define FFB_FBC_WB_B		0x40000000
#define FFB_FBC_WB_C		0x80000000
#define FFB_FBC_WB_MASK		0xe0000000
#define FFB_FBC_WB_SHIFT	29
#define FFB_FBC_WE_FORCEOFF	0x00100000
#define FFB_FBC_WE_FORCEON	0x00200000
#define FFB_FBC_WE_MASK		0x00300000
#define FFB_FBC_WM_COMBINED	0x00080000
#define FFB_FBC_RB_A		0x00004000
#define FFB_FBC_RB_MASK		0x0000c000
#define FFB_FBC_RB_SHIFT	14
#define FFB_FBC_SB_BOTH		0x00003000
#define FFB_FBC_ZE_OFF		0x00000400
#define FFB_FBC_ZE_ON		0x00000800
#define FFB_FBC_ZE_MASK		0x00000c00
#define FFB_FBC_YE_OFF		0x00000100
#define FFB_FBC_YE_ON		0x00000200
#define FFB_FBC_YE_MASK		0x00000300
#define FFB_FBC_XE_OFF		0x00000040
#define FFB_FBC_XE_ON		0x00000080
#define FFB_FBC_XE_MASK		0x000000c0
#define FFB_FBC_RGBE_OFF	0x00000015
#define FFB_FBC_RGBE_ON		0x0000002a
#define FFB_FBC_RGBE_MASK	0x0000003f
#define FFB_FBC_ENABLES_MASK	(FFB_FBC_WE_MASK | FFB_FBC_ZE_MASK | \
				 FFB_FBC_YE_MASK | FFB_FBC_XE_MASK | \
				 FFB_FBC_RGBE_MASK)
#define FFB_FBC_DISABLED	(FFB_FBC_WE_FORCEOFF | FFB_FBC_ZE_OFF | \
				 FFB_FBC_YE_OFF | FFB_FBC_XE_OFF | \
				 FFB_FBC_RGBE_OFF)

#define FFB_ROP_NEW		0x83

/* Compare: the A/B match test against the WID planes is kernel owned */
#define FFB_CMP_MATCHAB_SHIFT	8
#define FFB_CMP_MATCH_ALWAYS	0x80
#define FFB_CMP_MATCH_EQ	0x82
#define FFB_CMP_MAGN_ALWAYS	0x80
#define FFB_MATCHAB_WID		0xff000000

/* Stencil control: fail, zfail, zpass ops and function nibbles */
#define FFB_STENCILCTL_OFF	0x11100000	/* keep, always */
#define FFB_STENCILCTL_REPLACE	0x33300000
#define FFB_STENCILCTL_RSVD	0x00080000	/* always written as zero */
#define FFB_STENCIL_DEFAULT	0xf0000000

#define FFB_UCSR_PICK_CLEAR	0x00020000
#define FFB_UCSR_PICK_DISABLE	0x00080000
#define FFB_UCSR_PICK_ENABLE	0x000c0000
#define FFB_UCSR_PICK_HIT	0x00030000
#define FFB_UCSR_FIFO_MASK	0x00000fff
#define FFB_UCSR_FB_BUSY	0x01000000
#define FFB_UCSR_RP_BUSY	0x02000000
#define FFB_UCSR_ALL_BUSY	(FFB_UCSR_RP_BUSY | FFB_UCSR_FB_BUSY)
#define FFB_UCSR_READ_ERR	0x40000000
#define FFB_UCSR_FIFO_OVFL	0x80000000
#define FFB_UCSR_ALL_ERRORS	(FFB_UCSR_READ_ERR | FFB_UCSR_FIFO_OVFL)

#define FFB_FBCFG0_RES_MASK	0x00000030
#define FFB_FBCFG0_RES_HIGH	0x00000030
#define FFB_FBCFG0_RES_STD	0x00000020

/* Register file shadowed per context: the FBC page, Elite3D floats above 0x1000 */
#define FFB_NREGS		(0x2000 / 4)
#define FFB_REG_IDX(off)	((off) >> 2)

/* Largest command stream accepted by one submission */
#define FFB_CMDS_MAX		(4 << 20)

struct ffb_device {
	struct drm_device drm;

	void __iomem *fbc;
	void __iomem *sfb32;
	void __iomem *afb_tex;		/* Elite3D texture memory, read only */
	void *afb_stream_va;		/* stream port for block stores, or NULL */
	u32 board;			/* FFB_BOARD_* */
	u32 caps;			/* FFB_CAP_* */
	u32 width, height;		/* screen */
	u32 of_node;			/* phandle */

	/* Serializes all FBC access */
	struct mutex hw_lock;
	int fifo_cache;
	struct ffb_ctx *hw_ctx;		/* context the registers belong to */

	/* Command submission waits for the X server and the VT */
	wait_queue_head_t engine_queue;
	struct drm_file *engine_owner;
	bool have_master;
	bool afb_no_ucode;		/* Elite3D floats without microcode */
	bool afb_clut_ok;		/* texture color table holds the identity */
	struct ffb_ctx *float_ctx;	/* context the float state belongs to */
	struct ffb_ctx *pick_ctx;	/* context with pick enabled */

	u32 view_seq;
};

#define to_ffb_device(dev)	container_of(dev, struct ffb_device, drm)

/* A window's part of a frame buffer plane, see ffb_drm.h */
struct ffb_view {
	struct drm_gem_object base;
	u32 plane;
	u32 wid;
	s32 x, y;
	u32 width, height;
	u32 flags;		/* FFB_VIEW_* */
	u32 seq;
};

#define to_ffb_view(obj)	container_of(obj, struct ffb_view, base)

/*
 * Current render target binding, resolved from the views at bind time.
 * Slots: 0 and 1 color views, 2 depth view, selected by the FBC WB/RB
 * fields A, B and C.
 */
#define FFB_BIND_SLOTS		3

struct ffb_binding {
	u32 slots;		/* bound slots, as FBC WB bits */
	u8 plane[FFB_BIND_SLOTS];
	u32 wid;
	s32 x1, y1, x2, y2;	/* clip, exclusive */
	bool unobscured;	/* all bound views FFB_VIEW_UNOBSCURED */
};

struct ffb_float_shadow;

struct ffb_ctx {
	u32 regs[FFB_NREGS];	/* effective register values */
	struct ffb_binding bind;
	struct ffb_float_shadow *fshadow;	/* last float commands */
	bool pick_active, pick_hit;
};

struct ffb_file {
	struct xarray ctxs;
};

/* ffb_afb.c */
bool ffb_afb_ucode_missing(struct ffb_device *fdev);
int ffb_afb_load_ucode(struct ffb_device *fdev, phys_addr_t board_base);
bool ffb_afb_floats(struct ffb_device *fdev);
int ffb_afb_float_pkt(struct ffb_device *fdev, struct ffb_ctx *ctx,
		      const u32 *data, u32 n);
int ffb_afb_stream(struct ffb_device *fdev, const u32 *data, u32 n);
void ffb_afb_map_stream(struct ffb_device *fdev, phys_addr_t fbc_phys);
int ffb_afb_restore(struct ffb_device *fdev, struct ffb_ctx *ctx);
int ffb_afb_drain(struct ffb_device *fdev);
void ffb_afb_ctx_fini(struct ffb_ctx *ctx);

/* ffb_hw.c */
static inline u32 ffb_rreg(struct ffb_device *fdev, u32 off)
{
	return ioread32be(fdev->fbc + off);
}

int ffb_fifo_reserve(struct ffb_device *fdev, int n);

static inline void ffb_wreg(struct ffb_device *fdev, u32 off, u32 val)
{
	iowrite32be(val, fdev->fbc + off);
}

int ffb_wait_raster_idle(struct ffb_device *fdev);
int ffb_wait_idle(struct ffb_device *fdev);
void ffb_ctx_init_regs(struct ffb_device *fdev, struct ffb_ctx *ctx);
int ffb_hw_fill(struct ffb_device *fdev, struct ffb_ctx *ctx,
		const struct drm_ffb_pkt_fill *pkt);
int ffb_ctx_restore(struct ffb_device *fdev, struct ffb_ctx *ctx);
int ffb_apply_binding(struct ffb_device *fdev, struct ffb_ctx *ctx);
u32 ffb_effective_fbc(const struct ffb_ctx *ctx);
void ffb_clip_vclip(const struct ffb_ctx *ctx, u32 *vmin, u32 *vmax);
int ffb_hw_copy(struct ffb_device *fdev, struct ffb_view *src,
		struct ffb_view *dst, const struct drm_ffb_pkt_copy *copy);
int ffb_hw_pixels(struct ffb_device *fdev, struct ffb_view *view,
		  const struct drm_ffb_pixels *args);
int ffb_hw_paint_wid(struct ffb_device *fdev, const struct drm_clip_rect *rects,
		     u32 nr_rects, u32 wid, u32 planes);
void ffb_hw_init(struct ffb_device *fdev);
int ffb_pick_suspend(struct ffb_device *fdev);
int ffb_pick_resume(struct ffb_device *fdev, struct ffb_ctx *ctx);

/* ffb_submit.c */
int ffb_hw_begin(struct ffb_device *fdev, struct drm_file *file_priv);
int ffb_submit_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv);
int ffb_wait_ioctl(struct drm_device *dev, void *data,
		   struct drm_file *file_priv);
int ffb_pixels_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv);
int ffb_paint_wid_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv);
int ffb_engine_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv);
int ffb_pick_ioctl(struct drm_device *dev, void *data,
		   struct drm_file *file_priv);
void ffb_engine_release(struct ffb_device *fdev, struct drm_file *file_priv);

/* ffb_drv.c */
struct ffb_view *ffb_view_lookup(struct drm_file *file_priv, u32 handle);
bool ffb_view_valid(const struct ffb_view *view);

#endif
