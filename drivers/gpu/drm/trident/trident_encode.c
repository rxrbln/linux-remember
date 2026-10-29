// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Graphics engine register sequences of the Trident 3DImage 9750/9850.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * 2D follows tridentfb's image accel (init_accel, fill_rect, copy_rect), the
 * verified reference for these chips.  3D follows the vendor TRID_D3D.dll:
 * render target, depth and texture as in the state flush (fn 0xB00C4140,
 * 0xB00C4697-0xB00C49E0, 0xB00C4D8D, 0xB00C4E89-0xB00C530D), the triangle
 * batch as in fns 0xB00CD130 / 0xB00DDxxx.  See docs/trident-3d/3D-NOTES.md.
 */
#include "trident_encode.h"
#include "trident_regs.h"

#define OUT(reg, val)	e->out(e, (reg), (val))

u32 tr_enc_bpp_sel(u32 cpp)
{
	return cpp == 1 ? 0 : cpp == 2 ? 1 : 2;
}

/* The fill colour register takes the pixel replicated over the dword */
static u32 tr_enc_replicate(u32 color, u32 cpp)
{
	switch (cpp) {
	case 1:
		color &= 0xff;
		return color * 0x01010101u;
	case 2:
		color &= 0xffff;
		return color | (color << 16);
	default:
		return color;
	}
}

void tr_enc_surface_2d(struct tr_enc *e, u32 src_base, u32 src_pitch_px,
		       u32 dst_base, u32 dst_pitch_px, u32 cpp)
{
	OUT(TGE_CMD, TGE_OP_INIT);
	OUT(TGE_CMD, TGE_OP_DSTBPP(tr_enc_bpp_sel(cpp)));
	OUT(TGE_CMD, TGE_OP_STATE);
	OUT(TGE_COLOR_FG, 0);
	OUT(TGE_COLOR_BG, 0);
	OUT(TGE_PAT0, 0);
	OUT(TGE_PAT1, 0);
	OUT(TGE_CMD, TGE_OP_PITCH(dst_pitch_px, src_pitch_px));
	OUT(TGE_SRC_BASE, src_base);
	OUT(TGE_Z_BASE, 0);
	OUT(TGE_DST_BASE, dst_base);
	OUT(TGE_CMD, TGE_OP_COMMIT);
	OUT(TGE_EXTENT, (2047u << 16) | 2047u);
}

void tr_enc_fill(struct tr_enc *e, u32 x, u32 y, u32 w, u32 h, u32 color,
		 u32 cpp)
{
	OUT(TGE_CMD, TGE_OP_STATE);
	OUT(TGE_CMD, TGE_OP_ROP(TGE_ROP_SRCCOPY));
	OUT(TGE_COLOR_FG, tr_enc_replicate(color, cpp));
	OUT(TGE_DST1, (y << 16) | x);
	OUT(TGE_DST2, ((y + h - 1) << 16) | (x + w - 1));
	OUT(TGE_FIRE, TGE_FIRE_FILL);
}

void tr_enc_copy(struct tr_enc *e, u32 sx, u32 sy, u32 dx, u32 dy, u32 w,
		 u32 h, bool same_surface)
{
	u32 s1 = (sy << 16) | sx, s2 = ((sy + h - 1) << 16) | (sx + w - 1);
	u32 d1 = (dy << 16) | dx, d2 = ((dy + h - 1) << 16) | (dx + w - 1);
	u32 dir = TGE_FIRE_REVERSE;

	/* Run backwards unless the source lies after the destination */
	if (!same_surface || sy > dy || (sy == dy && sx > dx))
		dir = 0;

	OUT(TGE_CMD, TGE_OP_STATE);
	OUT(TGE_CMD, TGE_OP_ROP(TGE_ROP_SRCCOPY));
	OUT(TGE_SRC1, dir ? s2 : s1);
	OUT(TGE_SRC2, dir ? s1 : s2);
	OUT(TGE_DST1, dir ? d2 : d1);
	OUT(TGE_DST2, dir ? d1 : d2);
	OUT(TGE_FIRE, TGE_FIRE_COPY | dir);
}

void tr_enc_3d_state(struct tr_enc *e, const struct tr_enc_state *s)
{
	/* render target */
	OUT(TGE_CMD, TGE_OP_PITCH(s->pitch_px, 0));
	OUT(TGE_DST_BASE, s->color_base);
	OUT(TGE_CMD, TGE_OP_INIT);
	OUT(TGE_CMD, TGE_OP_COMMIT);
	OUT(TGE_EXTENT, ((s->width - 1) << 16) | (s->height - 1));
	OUT(TGE_CMD, TGE_OP_DSTBPP(tr_enc_bpp_sel(s->cpp)));
	OUT(TGE_CMD, TGE_OP_3D_SETUP);
	OUT(TGE_CMD, TGE_OP_STATE | 0x200);
	OUT(TGE_CMD, TGE_OP_ROP(TGE_ROP_SRCCOPY));

	if (s->depth)
		OUT(TGE_Z_BASE, s->depth_base);

	if (s->tex) {
		OUT(TGE_CMD, TGE_OP_TEXFMT | (s->tex_log2h << 4) | s->tex_log2w);
		OUT(TGE_CMD, TGE_OP_TEXWIDTH | (((1u << s->tex_log2w) - 1) << 16));
		OUT(TGE_EXTENT, ((1u << s->tex_log2h) - 1) << 16);
		OUT(TGE_TEX_BASE, s->tex_base);
		OUT(TGE_CMD, TGE_OP_TEXMODE |
		    (s->perspective ? TGE_TEXMODE_PERSPECTIVE : 0));
		OUT(TGE_TEXCTRL, 0);
	}
}

void tr_enc_tri_begin(struct tr_enc *e, const struct tr_enc_state *s)
{
	u32 fire = TGE_FIRE_TRI;
	u32 z = TGE_OP_ZFUNC_MASK;	/* ALWAYS, as the vendor's 0xA0000007 */

	if (s->depth) {
		z = s->zfunc & TGE_OP_ZFUNC_MASK;
		if (s->zwrite)
			z |= TGE_OP_ZWRITE;
		fire |= TGE_FIRE_TRI_Z;
	}
	if (s->tex) {
		fire |= TGE_FIRE_TRI_TEX;
		if (s->modulate)
			fire |= TGE_FIRE_TRI_MODULATE;
	}

	OUT(TGE_CMD, TGE_OP_ALPHA);
	OUT(TGE_CMD, TGE_OP_ZSTATE | z);
	OUT(TGE_FIRE, fire);
}

/* Index order of the vertices by Y, top first; rows compare the integer part */
static u32 tr_enc_order(const struct tr_enc_vertex v[3])
{
	u32 i[3] = { 0, 1, 2 }, t, mode;
	int a, b;

	for (a = 0; a < 2; a++)
		for (b = 0; b < 2 - a; b++)
			if ((s32)v[i[b]].y > (s32)v[i[b + 1]].y) {
				t = i[b];
				i[b] = i[b + 1];
				i[b + 1] = t;
			}

	mode = TGE_VM_ORDER(i[0], i[1], i[2]);
	if (!((v[i[0]].y ^ v[i[1]].y) & ~0xfu))
		mode |= TGE_VM_TIE_TOP;
	if (!((v[i[1]].y ^ v[i[2]].y) & ~0xfu))
		mode |= TGE_VM_TIE_BOT;
	return mode;
}

void tr_enc_tri(struct tr_enc *e, const struct tr_enc_state *s,
		const struct tr_enc_vertex v[3])
{
	bool color = !s->tex || s->modulate;
	bool w = s->tex && s->perspective;
	u32 mode = TGE_VM_3VERT | tr_enc_order(v);
	int i;

	if (s->depth)
		mode |= TGE_VM_Z;
	if (color)
		mode |= TGE_VM_COLOR;
	if (s->tex)
		mode |= TGE_VM_UV;
	if (w)
		mode |= TGE_VM_W;

	OUT(TGE_V_MODE, mode);
	for (i = 0; i < 3; i++) {
		if (s->depth)
			OUT(TGE_V_Z, v[i].z);
		if (color)
			OUT(TGE_V_COLOR, v[i].argb);
		if (s->tex)
			OUT(TGE_V_UV, ((u32)(v[i].v & 0xffff) << 16) |
				      ((u32)v[i].u & 0xffff));
		if (w)
			OUT(TGE_V_W, v[i].w);
		OUT(TGE_V_XY, ((v[i].y & 0xffff) << 16) | (v[i].x & 0xffff));
	}
}

void tr_enc_tri_end(struct tr_enc *e)
{
	OUT(TGE_V_MODE, TGE_VM_CLOSE);
}
