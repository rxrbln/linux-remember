/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Command stream validation and execution state of the Lynx3D render
 * driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#ifndef __LYNX3D_SUBMIT_H__
#define __LYNX3D_SUBMIT_H__

#include "lynx3d_drv.h"

#define LYNX3D_ADDR_UNSET	-1

struct lynx3d_submit_bo {
	struct lynx3d_bo *bo;
	u32 flags;
	u32 addr;		/* video memory offset, 0 for system memory */
	bool system;		/* staging bo: upload source only */
};

struct lynx3d_addr {
	int bo;			/* submit bo index, LYNX3D_ADDR_UNSET */
	u32 offset;
};

/* State written in this submission (lynx3d_submit.written) */
#define LYNX3D_W_FB		0x01
#define LYNX3D_W_Z		0x02
#define LYNX3D_W_STRIDES	0x04
#define LYNX3D_W_TEX1		0x08
#define LYNX3D_W_TEX2		0x10
#define LYNX3D_W_VTX(vs)	(0x20 << (vs))
#define LYNX3D_W_VTX_ALL	(LYNX3D_W_VTX(0) | LYNX3D_W_VTX(1) | LYNX3D_W_VTX(2))

/* The flip packet of a submission, lynx3d_flip.c */
struct lynx3d_flip_req {
	struct lynx3d_bo *bo;	/* NULL: no flip */
	u32 addr;		/* video memory offset of the image */
	u32 flags;		/* LYNX3D_FLIP_* */
	bool executed;		/* VPR0C written */
	void *entry;		/* tracking allocated by lynx3d_flip_prepare */
};

/*
 * Kernel packets resolved by the validator for the executor, in stream
 * order: video memory addresses instead of bo / offset pairs.
 */
struct lynx3d_kop {
	u32 type;		/* LYNX3D_KPKT_* */
	u32 src, dst;		/* base addresses, 8 byte aligned */
	u32 src_pitch, dst_pitch;	/* pixels */
	u32 cpp;
	u32 sx, sy, dx, dy, w, h;
	u32 value;
	bool r2l;		/* blit from the bottom right corner */

	/* LYNX3D_KPKT_UPLOAD: dst is the video memory address of dst_bo + dst_off */
	struct lynx3d_bo *src_bo, *dst_bo;
	u32 src_off, dst_off, size;
	bool src_system;

	/* LYNX3D_KPKT_MC: slot Y addresses (~0 unbound), stream positions */
	u32 slot[LYNX3D_MC_SLOTS];
	u32 icmd, nr_icmd, idct, nr_idct;	/* dword index in the stream, count */
};

struct lynx3d_submit {
	struct lynx3d_device *ldev;
	struct lynx3d_submit_bo *bos;
	u32 nr_bos;		/* user bos, the scratch bo follows when used */
	u32 nr_user;
	const struct drm_lynx3d_reloc *relocs;
	u32 nr_relocs;
	u32 next_reloc;

	struct lynx3d_hw_state hw;
	u32 strides;
	u32 written;		/* LYNX3D_W_* */
	struct lynx3d_addr fb, z, tex1, tex2;
	u32 vx[3], vy[3];	/* IEEE bits of the vertex sets' x / y */

	/* Bounds of the current draw state, valid while draw_ok */
	bool draw_ok;
	u32 xlim, ylim;		/* IEEE bits of the exclusive x / y limits */
	bool swap_xy;		/* X major lines: x registers hold y */
	u32 sets;		/* LYNX3D_W_VTX() the draw command reads */
	bool tex2_ok;		/* texture 2 checked for this state */

	/* Resolved kernel packets, grown by the caller */
	struct lynx3d_kop *kops;
	u32 nr_kops, kops_cap;

	bool master;		/* DRM master: may flip */
	struct lynx3d_flip_req flip;
	u32 nr_draws;
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define LYNX3D_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->ldev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

/* Dwords of one vertex of fvf: x, y, z, 1/w, diffuse, specular, s, t, s2, t2 */
static inline u32 lynx3d_fvf_dwords(u32 fvf)
{
	return 3 + (fvf & LYNX3D_FVF_TEX1 ? 3 : 0) +
	       (fvf & LYNX3D_FVF_DIFFUSE ? 1 : 0) +
	       (fvf & LYNX3D_FVF_SPECULAR ? 1 : 0) +
	       (fvf & LYNX3D_FVF_TEX2 ? 2 : 0);
}

/* Go register value of the uAPI go bits: [5:0] as is, 9 / 8 to 7 / 6 */
static inline u32 lynx3d_go_hw(u32 go)
{
	return (go & 0x3f) | (go & LYNX3D_GO_PERSP_OFF ? LYNX3D_GO_HW_PERSP_OFF : 0) |
	       (go & LYNX3D_GO_TWO_TEX ? LYNX3D_GO_HW_TWO_TEX : 0);
}

/*
 * The HAL's flip (sub_baa16580): VPR0C address field replaced, pending
 * flag set, other bits kept; with SR31 bit 2 also the panel / TV address
 * VPR44 = VPR10 [15:0] + address (vendor README "VPR44 should be set to
 * VPR0C+VPR10", VPR0C units)
 */
static inline void lynx3d_flip_write(struct lynx3d_device *ldev, u32 addr8)
{
	const struct lynx3d_chip *chip = ldev->chip;
	u32 v = readl(ldev->regs + LYNX3D_VPR_START);

	addr8 &= chip->flip_addr_mask;
	v &= ~(chip->flip_addr_mask | chip->flip_pending);
	writel(v | addr8 | chip->flip_pending, ldev->regs + LYNX3D_VPR_START);
	if (lynx3d_sr_read(ldev, LYNX3D_SR_PANEL) & LYNX3D_SR31_VPR44)
		writel((readl(ldev->regs + LYNX3D_VPR_OFFSET) & 0xffff) + addr8,
		       ldev->regs + LYNX3D_VPR_START2);
}

/*
 * Immediate data bytes of an MC instruction (MC-NOTES.md section 10): the
 * coded blocks only, IH0 / IH1 the left / right half of hsize, all of it
 * for the CbCr pairs of LHB; twice that without IM8.  0 without IMM or
 * with IMM and no block.
 */
static inline u32 lynx3d_mc_imm_bytes(u16 a, u16 b)
{
	u32 hs = (b >> 9) & 0x1f, vs = (b >> 1) & 0x1f, w;

	if (!(a & 0x8000) || !(a & 0x0400))
		return 0;
	if (a & 0x0040)
		w = hs;
	else
		w = (a & 0x0020 ? hs / 2 : 0) + (a & 0x0010 ? hs / 2 : 0);
	return w * vs * (a & 0x1000 ? 1 : 2);
}

				/* lynx3d_parse.c */
void lynx3d_parse_init(struct lynx3d_submit *s, const struct lynx3d_hw_state *hw);
int lynx3d_parse(struct lynx3d_submit *s, u32 *cmds, u32 ndw);
u32 lynx3d_f32_bits(u32 n);
u64 lynx3d_tex_extent(u32 cmd0);
int lynx3d_kops_grow(struct lynx3d_submit *s);

				/* lynx3d_exec.c */
int lynx3d_exec(struct lynx3d_submit *s, const u32 *cmds, u32 ndw);

				/* lynx3d_upload.c, lynx3d_mc.c, the host tests' own */
int lynx3d_upload_cpu(struct lynx3d_submit *s, const struct lynx3d_kop *k);
const void *lynx3d_upload_map(struct lynx3d_submit *s, const struct lynx3d_kop *k,
			      void **cookie);
void lynx3d_upload_unmap(void *cookie);
int lynx3d_mc_dma(struct lynx3d_device *ldev, const u32 *icmd, u32 nr_icmd,
		  const u32 *idct, u32 nr_idct);

				/* lynx3d_flip.c, the host tests' own */
int lynx3d_flip_prepare(struct lynx3d_device *ldev, struct lynx3d_flip_req *req);
int lynx3d_flip_execute(struct lynx3d_device *ldev, struct lynx3d_flip_req *req);

				/* lynx3d_flip.c */
int lynx3d_flip_wait_writes(struct lynx3d_device *ldev, struct lynx3d_submit *s);
void lynx3d_flip_commit(struct lynx3d_device *ldev, struct lynx3d_flip_req *req,
			struct drm_file *file_priv);
void lynx3d_flip_abort(struct lynx3d_device *ldev, struct lynx3d_flip_req *req);

#endif
