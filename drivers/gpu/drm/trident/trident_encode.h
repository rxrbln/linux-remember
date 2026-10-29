/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * Graphics engine register sequences of the Trident 3DImage 9750/9850.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Pure translation of validated operations into register writes, without
 * kernel dependencies so tools/trident-encode-test.c checks it on the host.
 * Addresses are video memory byte offsets resolved by the caller.
 */
#ifndef __TRIDENT_ENCODE_H__
#define __TRIDENT_ENCODE_H__

#ifdef __KERNEL__
#include <linux/math.h>
#include <linux/types.h>
#else
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
typedef uint32_t u32;
typedef int32_t s32;
#endif

struct tr_enc {
	void (*out)(struct tr_enc *e, u32 reg, u32 val);	/* host tests */
};

void trident_enc_out(struct tr_enc *e, u32 reg, u32 val);

struct tr_enc_state {
	u32 color_base;
	u32 pitch_px;
	u32 width, height;
	u32 cpp;
	bool depth;
	u32 depth_base;
	u32 zfunc;
	bool zwrite;
	bool tex;
	u32 tex_base[11];	/* one per level */
	u32 tex_log2w, tex_log2h;
	u32 tex_levels;
	bool perspective;
	bool modulate;
	bool bilinear;
	bool mipmap;
	bool clamp;
	bool dither;
	bool blend;
	u32 blend_src, blend_dst;
	bool alpha_test;
	u32 alpha_func, alpha_ref;
	bool tex_key;
	u32 tex_key_color;
	bool scissor;		/* else the whole target */
	u32 clip_x0, clip_y0, clip_x1, clip_y1;	/* inclusive */
	bool logic_op;
	u32 rop;		/* ternary ROP byte, S = 0xCC, D = 0xAA */
	bool fog;
	u32 fog_color;		/* target format */
	bool color_rgb;		/* colour attribute without the alpha word */
};

/* Two pass draw window (TRIDENT_PKT_STRIP_TRI) */
struct tr_enc_strip {
	u32 base;		/* strip in video memory */
	u32 x, y;		/* window origin on the target */
	u32 log2w;		/* window 2^log2w x TGE_STRIP_PIXELS >> log2w */
};

/* The engine blends untextured SRC_ALPHA, INV_SRC_ALPHA with a constant */
#define TR_ENC_CONST_ALPHA(s)	((s)->blend && !(s)->tex && \
				 (s)->blend_src == 4 && (s)->blend_dst == 5)

u32 tr_enc_bpp_sel(u32 cpp);

void tr_enc_surface_2d(struct tr_enc *e, u32 src_base, u32 src_pitch_px,
		       u32 dst_base, u32 dst_pitch_px, u32 cpp);
void tr_enc_fill(struct tr_enc *e, u32 x, u32 y, u32 w, u32 h, u32 color,
		 u32 cpp);
void tr_enc_copy(struct tr_enc *e, u32 sx, u32 sy, u32 dx, u32 dy, u32 w,
		 u32 h, bool same_surface);

void tr_enc_3d_state(struct tr_enc *e, const struct tr_enc_state *s);
int tr_enc_tri_check(const struct tr_enc_state *s, const u32 *w, u32 n);
void tr_enc_tri(struct tr_enc *e, const struct tr_enc_state *s, const u32 *w,
		u32 n);
void tr_enc_tri_end(struct tr_enc *e, const struct tr_enc_state *s);
int tr_enc_vtx_check(const struct tr_enc_state *s, const u32 *w, u32 n);
void tr_enc_vtx(struct tr_enc *e, const struct tr_enc_state *s, const u32 *w,
		u32 n);
int tr_enc_line_check(const struct tr_enc_state *s, const u32 *w, u32 n,
		      bool point);
void tr_enc_lines(struct tr_enc *e, const struct tr_enc_state *s,
		  const u32 *w, u32 n, bool point);
int tr_enc_multi_check(const struct tr_enc_state *s, const u32 *w1, u32 n1,
		       const u32 *ws, u32 ns, const u32 *wf, u32 nf);
void tr_enc_multi(struct tr_enc *e, const struct tr_enc_state *s, u32 count,
		  const u32 *w1, u32 n1, const u32 *ws, u32 ns,
		  const u32 *wf, u32 nf);
int tr_enc_strip_check(const struct tr_enc_state *s,
		       const struct tr_enc_strip *k, const u32 *w1, u32 n1,
		       const u32 *w2, u32 n2);
void tr_enc_strip(struct tr_enc *e, const struct tr_enc_state *s,
		  const struct tr_enc_strip *k, const u32 *w1, u32 n1,
		  const u32 *w2, u32 n2);
void tr_enc_key_off(struct tr_enc *e);
void tr_enc_pixel_off(struct tr_enc *e);

#endif /* __TRIDENT_ENCODE_H__ */
