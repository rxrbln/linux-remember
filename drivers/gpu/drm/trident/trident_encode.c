// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Graphics engine register sequences of the Trident 3DImage 9750/9850.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * 2D follows tridentfb's image accel (init_accel, fill_rect, copy_rect), the
 * verified reference for these chips.  3D follows the register writes of the
 * vendor TRID_D3D.dll HAL: the state flush (fn 0xB00C4140) and the edge
 * setup blocks of its triangles (writer 0xB00E5550), docs/trident-3d/
 * SETUP-NOTES.md.
 */
#include "trident_encode.h"
#include "trident_regs.h"

/* a direct call in the kernel: no retpoline per register write */
#ifdef __KERNEL__
#define OUT(reg, val)	trident_enc_out(e, (reg), (val))
#else
#define OUT(reg, val)	e->out(e, (reg), (val))
#endif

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

/* Opens the 3D state with a one pixel line through the setup registers */
static void tr_enc_prelude(struct tr_enc *e)
{
	OUT(TGE_CMD, TGE_OP_INIT_3D);
	OUT(TGE_FIRE, TGE_FIRE_3D_INIT);
	OUT(TGE_SETUP, TGE_SETUP_PRELUDE);
	OUT(TGE_SETUP_DATA, TGE_SETUP_PRELUDE_XY);
	OUT(TGE_SETUP_DATA + 4, 0);
	OUT(TGE_SETUP_DATA + 8, 0);
	OUT(TGE_CMD, TGE_OP_INIT);
}

/* C8: the factors and alpha test reference stay set while switched off */
static u32 tr_enc_pixel(const struct tr_enc_state *s)
{
	u32 pixel = TGE_OP_PIXEL |
		    TGE_PIXEL_FACTORS(s->blend_src, s->blend_dst) |
		    TGE_PIXEL_ALPHA_FUNC(s->alpha_func) |
		    TGE_PIXEL_ALPHA_REF(s->alpha_ref);

	if (s->blend)
		pixel |= TGE_PIXEL_BLEND;
	if (s->alpha_test)
		pixel |= TGE_PIXEL_ALPHA_TEST;
	return pixel;
}

static void tr_enc_tex(struct tr_enc *e, const struct tr_enc_state *s)
{
	u32 levels = s->mipmap ? s->tex_levels : 1;
	u32 i;

	OUT(TGE_CMD, TGE_OP_TEXFMT |
	    (s->clamp ? TGE_TEXFMT_CLAMP : TGE_TEXFMT_WRAP) |
	    TGE_TEXFMT_SIZE(levels - 1, s->tex_log2h, s->tex_log2w));
	OUT(TGE_CMD, TGE_OP_TEXWIDTH | (((1u << s->tex_log2w) - 1) << 16));
	OUT(TGE_EXTENT, ((1u << s->tex_log2h) - 1) << 16);
	for (i = 0; i < levels; i++)
		OUT(TGE_TEX_BASE + 4 * i, s->tex_base[i]);
	OUT(TGE_CMD, TGE_OP_TEXMODE |
	    (s->mipmap ? TGE_TEXMODE_MIPMAP : 0) |
	    (s->perspective ? TGE_TEXMODE_PERSPECTIVE : 0));
	OUT(TGE_TEXCTRL, 0);
}

/* C4: Z function, sent without a depth buffer as well */
static u32 tr_enc_zstate(const struct tr_enc_state *s)
{
	return TGE_OP_ZSTATE | (s->zfunc & TGE_OP_ZFUNC_MASK) |
	       (s->zwrite ? 0 : TGE_OP_ZWRITE_OFF);
}

void tr_enc_3d_state(struct tr_enc *e, const struct tr_enc_state *s)
{
	tr_enc_prelude(e);

	/* render target */
	OUT(TGE_CMD, TGE_OP_PITCH(s->pitch_px, 0));
	OUT(TGE_DST_BASE, s->color_base);
	OUT(TGE_CMD, TGE_OP_INIT);
	/* the clip window is a scissor (docs/trident-3d/ROP-CLIP-NOTES.md) */
	if (s->scissor) {
		OUT(TGE_CMD, TGE_OP_COMMIT | (s->clip_y0 << 16) | s->clip_x0);
		OUT(TGE_EXTENT, (s->clip_y1 << 16) | s->clip_x1);
	} else {
		OUT(TGE_CMD, TGE_OP_COMMIT);
		OUT(TGE_EXTENT, ((s->height - 1) << 16) | (s->width - 1));
	}
	OUT(TGE_CMD, TGE_OP_DSTBPP(s->cpp == 4 ? 2 : 1) |
	    (s->dither ? TGE_DSTBPP_DITHER : 0));
	OUT(TGE_CMD, TGE_OP_3D_SETUP);
	OUT(TGE_CMD, TGE_OP_STATE | 0x200);
	OUT(TGE_CMD, TGE_OP_ROP(s->logic_op ? s->rop : TGE_ROP_SRCCOPY));

	/* the next prelude switches the key off again */
	if (s->tex && s->tex_key) {
		OUT(TGE_COLOR_FG, tr_enc_replicate(s->tex_key_color, 2));
		OUT(TGE_CMD, TGE_OP_TEXKEY | TGE_TEXKEY_ON);
	}

	/*
	 * Blending and alpha test share their word with the texture combine
	 * and with untextured fog, which lerps with TGE_COLOR_BG.
	 */
	if (!s->tex && s->fog) {
		OUT(TGE_COLOR_BG, s->fog_color);
		OUT(TGE_CMD, TGE_OP_PIXEL_FOG);
	} else {
		OUT(TGE_CMD, s->tex && s->modulate ? TGE_OP_PIXEL_MODULATE :
						     tr_enc_pixel(s));
	}

	if (s->depth)
		OUT(TGE_Z_BASE, s->depth_base);
	OUT(TGE_CMD, tr_enc_zstate(s));

	if (s->tex)
		tr_enc_tex(e, s);
}

static u32 tr_enc_fire(const struct tr_enc_state *s)
{
	u32 fire = TGE_FIRE_TRI;

	if (s->depth)
		fire |= TGE_FIRE_TRI_Z;
	if (s->logic_op)
		fire |= TGE_FIRE_TRI_ROP;
	if (s->tex) {
		fire |= TGE_FIRE_TRI_TEX;
		if (s->modulate)
			fire |= TGE_FIRE_TRI_MODULATE;
		if (s->bilinear)
			fire |= TGE_FIRE_TRI_BILINEAR;
	}
	return fire;
}

/* Attribute flags and words of a first block for the state */
static u32 tr_enc_attrs(const struct tr_enc_state *s, u32 *words)
{
	u32 flags = 0, n = 0;

	if (s->depth) {
		flags |= TGE_SETUP_Z;
		n += 3;
	}
	if (s->tex) {
		flags |= TGE_SETUP_TEX;
		n += 3;
		if (s->perspective) {
			flags |= TGE_SETUP_W;
			n += 2;
		}
	}
	if (s->color_rgb) {
		flags |= TGE_SETUP_COLOR_RGB;
		n += 4;
	} else if (!s->tex || s->modulate) {
		flags |= TGE_SETUP_COLOR;
		n += 5;
	}
	*words = n;
	return flags;
}

/*
 * One Bresenham edge (start, step words) in canonical form; returns its
 * start row; fails (-1) unless its x stays on the target over the given
 * number of rows (at least one).
 */
static int tr_enc_edge(const struct tr_enc_state *s, const u32 *w, u32 rows,
		       u32 *y0)
{
	u32 x0 = w[0] & 0xfff, b = w[1] & 0x7ff, i = w[2] & 0xffff;
	u32 left = w[1] & TGE_EDGE_LEFT, reach;

	*y0 = (w[0] >> 16) & 0xfff;
	if ((w[0] & 0xf000f000) || (b & 7) ||
	    (w[1] & ~TGE_EDGE_LEFT) != (TGE_EDGE_BASE | (b << 16) | b) ||
	    w[2] != ((b << 16) | i) || x0 > s->width)
		return -1;

	/*
	 * The error starts at -B (the DDX line setup), so the walked x carries
	 * no earlier than the edge itself: whole steps plus the carries of the
	 * fraction over the rows after the first.
	 */
	reach = i * (rows - 1) + ((b * (rows - 1)) >> 11);
	if (left ? reach > x0 : x0 + reach > s->width)
		return -1;
	return 0;
}

/*
 * Checks one triangle at w (n words left) against the state: block layout,
 * attribute flags, rows and edges inside the render target.  Returns its
 * length in words, or -1.
 */
int tr_enc_tri_check(const struct tr_enc_state *s, const u32 *w, u32 n)
{
	const u32 known = TGE_SETUP_KIND_MASK | TGE_SETUP_ATTRS |
			  TGE_SETUP_ALWAYS | TGE_SETUP_RIGHT |
			  TGE_SETUP_MINOR | TGE_SETUP_LAST_ROW;
	u32 attrs, flags = tr_enc_attrs(s, &attrs);
	u32 len = 1 + 3 + attrs + 3, hdr = w[0], last, top, y, last2;
	const u32 *major;

	if (n < len + 1 || (hdr & ~known) ||
	    (hdr & TGE_SETUP_KIND_MASK) != TGE_SETUP_KIND_FIRST ||
	    !(hdr & TGE_SETUP_ALWAYS) || !(hdr & TGE_SETUP_MINOR) ||
	    (hdr & TGE_SETUP_ATTRS) != flags)
		return -1;
	last = hdr & TGE_SETUP_LAST_ROW;
	major = &w[1];

	/* the minor edge starts on the major edge's row */
	if (tr_enc_edge(s, &w[len - 3], last - ((w[len - 3] >> 16) & 0xfff) + 1,
			&y) || last < y || last >= s->height)
		return -1;
	top = y;

	last2 = last;
	if ((w[len] & TGE_SETUP_KIND_MASK) == TGE_SETUP_KIND_NEXT) {
		hdr = w[len];
		if (n < len + 4 + 1 || (hdr & ~known) || !(hdr & TGE_SETUP_ALWAYS) ||
		    (hdr & (TGE_SETUP_ATTRS | TGE_SETUP_MINOR)) ||
		    (hdr & TGE_SETUP_RIGHT) != (w[0] & TGE_SETUP_RIGHT))
			return -1;
		last2 = hdr & TGE_SETUP_LAST_ROW;
		if (tr_enc_edge(s, &w[len + 1], last2 - last, &y) ||
		    y != last + 1 || last2 < y || last2 >= s->height)
			return -1;
		len += 4;
	}
	if (tr_enc_edge(s, major, last2 - top + 1, &y) || y != top ||
	    w[len] != TGE_SETUP_CLOSE)
		return -1;
	return len + 1;
}

/* One checked triangle: fire, then the blocks into the setup registers */
void tr_enc_tri(struct tr_enc *e, const struct tr_enc_state *s, const u32 *w,
		u32 n)
{
	u32 attrs, i, len;

	tr_enc_attrs(s, &attrs);
	len = 1 + 3 + attrs + 3;

	/* the alpha of the colour start word, see TR_ENC_CONST_ALPHA */
	if (TR_ENC_CONST_ALPHA(s)) {
		tr_enc_prelude(e);
		OUT(TGE_CONST_ALPHA, (w[4 + (s->depth ? 3 : 0)] >> 24) << 8);
		OUT(TGE_CMD, tr_enc_pixel(s) | TGE_PIXEL_CONST_ALPHA);
	}
	OUT(TGE_FIRE, tr_enc_fire(s));
	OUT(TGE_SETUP, w[0]);
	for (i = 1; i < len; i++)
		OUT(TGE_SETUP_DATA + 4 * (i - 1), w[i]);
	if (len + 4 < n) {
		OUT(TGE_SETUP, w[len]);
		for (i = 0; i < 3; i++)
			OUT(TGE_SETUP_DATA + 4 * i, w[len + 1 + i]);
		len += 4;
	}
	OUT(TGE_SETUP, w[len]);
}

/* Pass 2 of a two pass draw: the strip as texture, no modulate */
static void tr_enc_strip_state(struct tr_enc_state *st, const struct tr_enc_state *s)
{
	*st = *s;
	st->modulate = false;
	st->bilinear = false;
	st->perspective = false;
	st->mipmap = false;
}

/*
 * Pass 1 is the triangle's setup moved to the window origin, checked
 * against the window; pass 2 maps the strip (texture only, and Z), checked
 * against the target.  Both in the usual form, with the close word.
 */
int tr_enc_strip_check(const struct tr_enc_state *s,
		       const struct tr_enc_strip *k, const u32 *w1, u32 n1,
		       const u32 *w2, u32 n2)
{
	struct tr_enc_state st = *s;

	if (!s->tex || s->cpp != 2 || k->log2w < TGE_STRIP_TEX_LOG2W ||
	    k->log2w > 8 || k->x >= s->width || k->y >= s->height)
		return -1;
	st.width = 1u << k->log2w;
	st.height = TGE_STRIP_PIXELS >> k->log2w;
	if (tr_enc_tri_check(&st, w1, n1) != (int)n1)
		return -1;
	tr_enc_strip_state(&st, s);
	return tr_enc_tri_check(&st, w2, n2) == (int)n2 ? 0 : -1;
}

/* The blocks of a checked triangle, the last one ending it (no close) */
static void tr_enc_blocks_end(struct tr_enc *e, const struct tr_enc_state *s,
			      const u32 *w, u32 n)
{
	u32 attrs, len, i;
	bool two;

	tr_enc_attrs(s, &attrs);
	len = 1 + 3 + attrs + 3;
	two = n > len + 1;
	OUT(TGE_SETUP, w[0] | (two ? 0 : TGE_SETUP_END));
	for (i = 1; i < len; i++)
		OUT(TGE_SETUP_DATA + 4 * (i - 1), w[i]);
	if (two) {
		OUT(TGE_SETUP, w[len] | TGE_SETUP_END);
		for (i = 0; i < 3; i++)
			OUT(TGE_SETUP_DATA + 4 * i, w[len + 1 + i]);
	}
}

/*
 * Textured, modulated and blended triangles in two passes as the vendor HAL
 * draws them (TRID_D3D.dll 0xB00E1xxx, docs/trident-3d/SETUP-NOTES.md):
 * modulated into the offscreen strip, then the strip blended onto the
 * target, then the state's texture again.
 */
void tr_enc_strip(struct tr_enc *e, const struct tr_enc_state *s,
		  const struct tr_enc_strip *k, const u32 *w1, u32 n1,
		  const u32 *w2, u32 n2)
{
	const u32 w = 1u << k->log2w, h = TGE_STRIP_PIXELS >> k->log2w;
	struct tr_enc_state st;

	tr_enc_prelude(e);
	OUT(TGE_CMD, TGE_OP_PITCH(w, 0));
	OUT(TGE_DST_BASE, k->base);
	OUT(TGE_CMD, TGE_OP_COMMIT);
	OUT(TGE_EXTENT, ((h - 1) << 16) | (w - 1));
	OUT(TGE_CMD, TGE_OP_PIXEL_MODULATE);
	/* the strip has no depth: test always, never write */
	OUT(TGE_CMD, s->depth ? TGE_OP_ZSTATE | TGE_OP_ZFUNC_ALWAYS |
			       TGE_OP_ZWRITE_OFF : tr_enc_zstate(s));
	OUT(TGE_CMD, TGE_OP_TEXKEY);
	OUT(TGE_FIRE, tr_enc_fire(s));
	tr_enc_blocks_end(e, s, w1, n1);

	tr_enc_strip_state(&st, s);
	tr_enc_prelude(e);
	OUT(TGE_CMD, TGE_OP_PITCH(s->pitch_px, 0));
	OUT(TGE_DST_BASE, s->color_base);
	OUT(TGE_DST_BASE, s->color_base);
	OUT(TGE_CMD, TGE_OP_COMMIT | (k->y << 16) | k->x);
	OUT(TGE_EXTENT, ((k->y + h - 1) << 16) | (k->x + w - 1));
	if (s->depth)
		OUT(TGE_CMD, tr_enc_zstate(s));
	OUT(TGE_CMD, TGE_OP_TEXFMT | TGE_TEXFMT_STRIP |
	    TGE_TEXFMT_SIZE(0, TGE_STRIP_TEX_LOG2H, TGE_STRIP_TEX_LOG2W));
	OUT(TGE_CMD, TGE_OP_TEXWIDTH | (((1u << TGE_STRIP_TEX_LOG2W) - 1) << 16));
	OUT(TGE_EXTENT, ((1u << TGE_STRIP_TEX_LOG2H) - 1) << 16);
	OUT(TGE_TEX_BASE, k->base);
	OUT(TGE_CMD, TGE_OP_TEXMODE);
	OUT(TGE_TEXCTRL, 0);
	OUT(TGE_CMD, tr_enc_pixel(s));
	OUT(TGE_FIRE, tr_enc_fire(&st));
	tr_enc_blocks_end(e, &st, w2, n2);

	tr_enc_prelude(e);
	tr_enc_tex(e, s);
}

/* The key stays on for 2D too, where TGE_COLOR_FG is the fill colour; the
 * X driver's ImageSync switches it off the same way
 */
void tr_enc_key_off(struct tr_enc *e)
{
	OUT(TGE_CMD, TGE_OP_TEXKEY);
}

/* C8 also applies to 2D fills (fog tints them, seen on a 9750) and the X
 * driver never writes it: plain again before 2D
 */
void tr_enc_pixel_off(struct tr_enc *e)
{
	OUT(TGE_CMD, TGE_OP_PIXEL_PLAIN);
}

/* After the last triangle: the fog colour six times pushes the pipeline */
void tr_enc_tri_end(struct tr_enc *e, const struct tr_enc_state *s)
{
	int i;

	for (i = 0; i < 6; i++)
		OUT(TGE_COLOR_BG, s->fog_color);
}

/* The untextured passes after the textured one: specular (RGB) or fog */
static void tr_enc_pass_state(struct tr_enc_state *st,
			      const struct tr_enc_state *s, bool rgb)
{
	*st = *s;
	st->tex = false;
	st->modulate = false;
	st->color_rgb = rgb;
}

/* The triangles of a pass region, each checked, or -1 */
static int tr_enc_tri_count(const struct tr_enc_state *s, const u32 *w, u32 n)
{
	u32 pos = 0;
	int len, count = 0;

	while (pos < n) {
		len = tr_enc_tri_check(s, &w[pos], n - pos);
		if (len < 0)
			return -1;
		pos += len;
		count++;
	}
	return count;
}

/*
 * Textured triangles with specular or fog (docs/trident-3d/FOGSPEC-NOTES.md):
 * the textured triangles, their specular colours (Z and colour without
 * alpha) and fog passes (Z and colour, alpha the fog factor), each pass
 * region with the same number of triangles.  Returns that number or -1.
 */
int tr_enc_multi_check(const struct tr_enc_state *s, const u32 *w1, u32 n1,
		       const u32 *ws, u32 ns, const u32 *wf, u32 nf)
{
	struct tr_enc_state st;
	int count;

	if (!s->tex || s->blend || s->alpha_test || s->tex_key || (nf && !s->fog) ||
	    (!ns && !nf))
		return -1;
	count = tr_enc_tri_count(s, w1, n1);
	if (count <= 0)
		return -1;
	tr_enc_pass_state(&st, s, true);
	if (ns && tr_enc_tri_count(&st, ws, ns) != count)
		return -1;
	tr_enc_pass_state(&st, s, false);
	if (nf && tr_enc_tri_count(&st, wf, nf) != count)
		return -1;
	return count;
}

/* The later passes: specular adds, the fog pass lerps to TGE_COLOR_FG */
static void tr_enc_pass_head(struct tr_enc *e, const struct tr_enc_state *s,
			     bool specular, u32 z)
{
	tr_enc_prelude(e);
	if (specular) {
		OUT(TGE_CMD, TGE_OP_PIXEL_ADD);
	} else {
		OUT(TGE_COLOR_FG, s->fog_color);
		OUT(TGE_CMD, TGE_OP_PIXEL_FOG_PASS);
	}
	OUT(TGE_CMD, z);
}

/* Fire and blocks of every triangle of a later pass region */
static void tr_enc_pass_tris(struct tr_enc *e, const struct tr_enc_state *st,
			     const u32 *w, u32 n)
{
	u32 pos;
	int len;

	for (pos = 0; pos < n; pos += len) {
		len = tr_enc_tri_check(st, &w[pos], n - pos);
		OUT(TGE_FIRE, tr_enc_fire(st));
		tr_enc_blocks_end(e, st, &w[pos], len);
	}
}

/*
 * Several triangles with Z written: pass 1 of all of them resolves the
 * visibility and each later pass adds where Z is equal, the state words
 * once per pass, as the vendor's equal Z fog pass after a specular pass.
 * Otherwise per triangle as the vendor HAL draws them (0xB00CE310): only
 * the last pass writes Z, the earlier ones test it.
 */
void tr_enc_multi(struct tr_enc *e, const struct tr_enc_state *s, u32 count,
		  const u32 *w1, u32 n1, const u32 *ws, u32 ns,
		  const u32 *wf, u32 nf)
{
	const u32 z = tr_enc_zstate(s);
	const u32 equal = (z & ~5u) | TGE_OP_ZFUNC_EQUAL;
	const u32 pixel = s->modulate ? TGE_OP_PIXEL_MODULATE : tr_enc_pixel(s);
	struct tr_enc_state sts, stf;
	u32 p1 = 0, ps = 0, pf = 0, l1, ls, lf;

	tr_enc_pass_state(&sts, s, true);
	tr_enc_pass_state(&stf, s, false);

	if (count > 1 && s->depth && s->zwrite) {
		tr_enc_prelude(e);
		OUT(TGE_CMD, pixel);
		OUT(TGE_CMD, z);
		for (; p1 < n1; p1 += l1) {
			l1 = tr_enc_tri_check(s, &w1[p1], n1 - p1);
			tr_enc_tri(e, s, &w1[p1], l1);
		}
		if (ns) {
			tr_enc_pass_head(e, s, true, equal);
			tr_enc_pass_tris(e, &sts, ws, ns);
		}
		if (nf) {
			tr_enc_pass_head(e, s, false, equal);
			tr_enc_pass_tris(e, &stf, wf, nf);
		}
		return;
	}

	for (; p1 < n1; p1 += l1, ps += ls, pf += lf) {
		l1 = tr_enc_tri_check(s, &w1[p1], n1 - p1);
		ls = ns ? tr_enc_tri_check(&sts, &ws[ps], ns - ps) : 0;
		lf = nf ? tr_enc_tri_check(&stf, &wf[pf], nf - pf) : 0;

		tr_enc_prelude(e);
		OUT(TGE_CMD, pixel);
		OUT(TGE_CMD, z | TGE_OP_ZWRITE_OFF);
		tr_enc_tri(e, s, &w1[p1], l1);
		if (ns) {
			tr_enc_pass_head(e, s, true, z);
			OUT(TGE_FIRE, tr_enc_fire(&sts));
			tr_enc_blocks_end(e, &sts, &ws[ps], ls);
		}
		if (nf) {
			tr_enc_pass_head(e, s, false, ns ? equal : z);
			OUT(TGE_FIRE, tr_enc_fire(&stf));
			tr_enc_blocks_end(e, &stf, &wf[pf], lf);
		}
	}
}

/* Attribute flags and words of a line or point: no W, no LOD */
static u32 tr_enc_line_attrs(const struct tr_enc_state *s, u32 *words)
{
	struct tr_enc_state st = *s;

	st.perspective = false;
	return tr_enc_attrs(&st, words);
}

/*
 * One line or point block (docs/trident-3d/LINE-POINT-NOTES.md) against the
 * state and the target: the Bresenham words in the vendor's form, so the
 * drawn pixels are known, all inside.  Returns the block length or -1.
 */
int tr_enc_line_check(const struct tr_enc_state *s, const u32 *w, u32 n,
		      bool point)
{
	u32 attrs, flags = tr_enc_line_attrs(s, &attrs);
	u32 len = 4 + attrs, hdr = w[0];
	u32 maj0, min0, hi, lo, dmaj, dmin, end, err, majlim, minlim;
	bool xmaj, majdec, mindec;

	if (n < len || s->mipmap ||
	    (hdr & ~(TGE_SETUP_ATTRS | TGE_SETUP_LAST_ROW)) !=
	    (point ? TGE_SETUP_KIND_POINT : TGE_SETUP_KIND_LINE) ||
	    (hdr & TGE_SETUP_ATTRS) != flags)
		return -1;

	if (point) {
		u32 x = w[1] & 0xfff, y = (w[1] >> 16) & 0xfff;

		if ((w[1] & 0xf000f000) || w[2] || w[3] ||
		    (hdr & TGE_SETUP_LAST_ROW) != y || x >= s->width ||
		    y >= s->height)
			return -1;
		return len;
	}

	xmaj = w[1] & TGE_LINE_XMAJOR;
	maj0 = (w[1] >> 16) & 0xfff;
	min0 = w[1] & 0xfff;
	majdec = w[2] & 0x80000000;
	mindec = w[2] & 0x40000000;
	hi = (w[2] >> 16) & 0xfff;
	lo = w[2] & 0xfff;
	if ((w[1] & 0xb000f000) || (w[2] & 0x3000f000) || (hi & 1) || (lo & 1))
		return -1;
	dmin = ((0x1000 - lo) & 0xfff) / 2;
	dmaj = hi / 2 + dmin;
	err = mindec ? 2 * (dmaj - dmin) - 1 : 1 - 2 * dmin;
	if (!dmaj || dmaj > TGE_LINE_MAX || w[3] != (err & 0xfff) << 16)
		return -1;

	/* the major steps to the last pixel drawn, the minor at most dmin */
	end = hdr & TGE_SETUP_LAST_ROW;
	if (end != (majdec ? maj0 - (dmaj - 1) : maj0 + (dmaj - 1)))
		return -1;
	majlim = xmaj ? s->width : s->height;
	minlim = xmaj ? s->height : s->width;
	if ((majdec ? maj0 : end) >= majlim || (majdec && maj0 < dmaj - 1) ||
	    (mindec ? min0 : min0 + dmin) >= minlim || (mindec && min0 < dmin))
		return -1;
	return len;
}

/* Lines fire before each block, points once; the close word after all */
void tr_enc_lines(struct tr_enc *e, const struct tr_enc_state *s,
		  const u32 *w, u32 n, bool point)
{
	const u32 fire = tr_enc_fire(s) & TGE_FIRE_LINE_MASK;
	u32 attrs, pos, i;

	tr_enc_line_attrs(s, &attrs);
	OUT(TGE_FIRE, fire);
	for (pos = 0; pos + 4 + attrs <= n; pos += 4 + attrs) {
		if (!point)
			OUT(TGE_FIRE, fire);
		OUT(TGE_SETUP, w[pos]);
		for (i = 1; i < 4 + attrs; i++)
			OUT(TGE_SETUP_DATA + 4 * (i - 1), w[pos + i]);
	}
	OUT(TGE_SETUP, TGE_SETUP_CLOSE);
}

/* Words per vertex of the vertex setup and the mode bits for the state */
static u32 tr_enc_vtx_mode(const struct tr_enc_state *s, u32 *words)
{
	u32 mode = TGE_VTX_FULL, n = 1;

	if (s->depth) {
		mode |= TGE_VTX_Z_ON;
		n++;
	}
	if (!s->tex || s->modulate) {
		mode |= TGE_VTX_COLOR_ON;
		n++;
	}
	if (s->tex) {
		mode |= TGE_VTX_TEX_ON;
		n++;
		if (s->perspective) {
			mode |= TGE_VTX_W_ON;
			n++;
		}
	}
	*words = n;
	return mode;
}

/* Top, middle, bottom vertex and their shared rows (vendor fn 0xB00D58C0) */
static u32 tr_enc_vtx_order(const u32 y[3])
{
	u32 t, m, b, o;

	if (y[0] < y[1]) {
		if (y[1] < y[2]) {
			t = 0; m = 1; b = 2;
		} else if (y[0] < y[2]) {
			t = 0; m = 2; b = 1;
		} else {
			t = 2; m = 0; b = 1;
		}
	} else if (y[1] < y[2]) {
		if (y[0] < y[2]) {
			t = 1; m = 0; b = 2;
		} else {
			t = 1; m = 2; b = 0;
		}
	} else {
		t = 2; m = 1; b = 0;
	}
	o = (t << 4) | (m << 2) | b;
	if (!((y[t] ^ y[m]) & ~0xfu))
		o |= TGE_VTX_TIE_TOP;
	if (!((y[m] ^ y[b]) & ~0xfu))
		o |= TGE_VTX_TIE_BOTTOM;
	return o;
}

/*
 * One vertex setup triangle (docs/trident-3d/VERTEX-SETUP-NOTES.md): the
 * mode for the state, the vertices on whole pixels inside the target and
 * within the vendor's 32 pixels, the order bits matching them.  Returns
 * its length or -1.
 */
int tr_enc_vtx_check(const struct tr_enc_state *s, const u32 *w, u32 n)
{
	u32 per, mode = tr_enc_vtx_mode(s, &per), x[3], y[3], i;

	if (n < 1 + 3 * per || (w[0] & ~0xffu) != mode)
		return -1;
	for (i = 0; i < 3; i++) {
		const u32 xy = w[1 + per * i + per - 1];

		x[i] = xy & 0xffff;
		y[i] = xy >> 16;
		/* vertices may lie on the right and bottom edge: the fill rule
		 * leaves those pixels out, as for the edge setup */
		if ((x[i] & 0xf) || (y[i] & 0xf) || (x[i] >> 4) > s->width ||
		    (y[i] >> 4) > s->height)
			return -1;
	}
	for (i = 0; i < 3; i++) {
		const u32 j = (i + 1) % 3;

		if (abs((int)x[j] - (int)x[i]) > TGE_VTX_LIMIT << 4 ||
		    abs((int)y[j] - (int)y[i]) > TGE_VTX_LIMIT << 4)
			return -1;
	}
	if ((w[0] & 0xff) != tr_enc_vtx_order(y))
		return -1;
	return 1 + 3 * per;
}

/* Checked triangles: one fire, the mode and vertex words, the close word */
void tr_enc_vtx(struct tr_enc *e, const struct tr_enc_state *s, const u32 *w,
		u32 n)
{
	u32 per, pos, i;

	tr_enc_vtx_mode(s, &per);
	OUT(TGE_FIRE, tr_enc_fire(s));
	for (pos = 0; pos + 1 + 3 * per <= n; pos += 1 + 3 * per) {
		const u32 *v = &w[pos + 1];

		OUT(TGE_VTX_MODE, w[pos]);
		for (i = 0; i < 3; i++, v += per) {
			u32 k = 0;

			if (s->depth)
				OUT(TGE_VTX_Z, v[k++]);
			if (!s->tex || s->modulate)
				OUT(TGE_VTX_COLOR, v[k++]);
			if (s->tex) {
				OUT(TGE_VTX_UV, v[k++]);
				if (s->perspective)
					OUT(TGE_VTX_W, v[k++]);
			}
			OUT(TGE_VTX_XY, v[k]);
		}
	}
	OUT(TGE_VTX_MODE, TGE_VTX_CLOSE);
}
