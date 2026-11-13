// SPDX-License-Identifier: GPL-2.0
/*
 * Submission validator of the PowerVR PCX1 / PCX2 render driver: render
 * target, per render state and region stream, the inputs that decide where
 * the hardware writes.  Built into the host tests too (tools/pcx).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Stream layout: PCX-Hardware-Reference.md 5.3 / 5.4, decode of the PCX2
 * behavioural model (Source/simulat3/hwsabren.c HWISPRenderer).
 */

#include <linux/errno.h>
#include <linux/kernel.h>

#include <drm/drm_print.h>

#include "pcx_regs.h"

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define PCX_REJECT(c, fmt, ...) ({					\
	drm_dbg_driver((struct drm_device *)(c)->drm,			\
		       "submit rejected: " fmt "\n", ##__VA_ARGS__);	\
	-EINVAL;							\
})

u32 pcx_format_bpp(u32 format)
{
	switch (format & PCX_FMT_MASK) {
	case PCX_FMT_8888:
		return 4;
	case PCX_FMT_888:
		return 3;
	default:
		return 2;
	}
}

/*
 * The chip writes the target in 32 bit words (VERIFIED: an unaligned
 * SOFADDR touches the neighbour pixel), so extents are rounded out to words
 */
int pcx_parse_target(const struct pcx_parse_ctx *c, const struct drm_pcx_target *t,
		     struct pcx_render *r)
{
	u64 row, surface, sof, end;
	u32 bpp, cells;

	if (t->pad || (t->format & ~PCX_PACKMODE_MASK))
		return PCX_REJECT(c, "target format 0x%x", t->format);
	bpp = pcx_format_bpp(t->format);

	if (!t->w || !t->h || t->w > PCX_MAX_DIM || t->h > PCX_MAX_DIM ||
	    !t->width || !t->height ||
	    (u64)t->x + t->w > t->width || (u64)t->y + t->h > t->height)
		return PCX_REJECT(c, "window %ux%u at %u,%u in %ux%u", t->w, t->h,
				  t->x, t->y, t->width, t->height);
	if (t->clip_x0 >= t->clip_x1 || t->clip_x1 > t->w)
		return PCX_REJECT(c, "clip %u..%u in width %u", t->clip_x0,
				  t->clip_x1, t->w);

	row = ALIGN((u64)t->width * bpp, 4);
	if (t->pitch % 4 || t->pitch < (u64)t->width * bpp)
		return PCX_REJECT(c, "pitch %u for %u pixels of %u bytes", t->pitch,
				  t->width, bpp);
	surface = (u64)(t->height - 1) * t->pitch + row;
	if (t->offset > c->target_size || surface > c->target_size - t->offset)
		return PCX_REJECT(c, "surface of %llu bytes at %llu in a %llu byte bo",
				  surface, t->offset, c->target_size);

	sof = c->target_dma + t->offset + (u64)t->y * t->pitch + (u64)t->x * bpp;
	end = sof + (u64)(t->h - 1) * t->pitch + ALIGN((u64)t->clip_x1 * bpp, 4);
	if (sof % 4 || end > (1ull << 32))
		return PCX_REJECT(c, "window start 0x%llx not 32 bit aligned or above 4 GB",
				  sof);

	cells = DIV_ROUND_UP(t->w, 1u << PCX_REG_CELL_SHIFT);
	r->packmode = t->format;
	r->sofaddr = (u32)sof;
	r->lstride = t->pitch;
	r->cells = cells;
	r->lines = t->h;
	r->xclip = 0;
	if (t->clip_x1 < cells << PCX_REG_CELL_SHIFT)
		r->xclip |= PCX_XCLIP_RIGHT_EN | (t->clip_x1 << 16);
	if (t->clip_x0)
		r->xclip |= PCX_XCLIP_LEFT_EN | t->clip_x0;
	return 0;
}

int pcx_parse_state(const struct pcx_parse_ctx *c, const struct drm_pcx_state *s,
		    struct pcx_render *r)
{
	const struct pcx_chip *chip = c->chip;

	if (s->fog_amount > PCX_FOGAMOUNT_MAX || (s->fog_color & ~PCX_FOGCOL_MASK) ||
	    s->camera > PCX_CAMERA_MAX)
		return PCX_REJECT(c, "fog %u / 0x%x, camera %u", s->fog_amount,
				  s->fog_color, s->camera);
	if (chip->pcx2_regs) {
		if ((s->filter & ~PCX_BILINEAR_MASK) || (s->fast_fog & ~PCX_FASTFOG_MASK) ||
		    (s->ieee & ~PCX_IEEEFP_MASK))
			return PCX_REJECT(c, "filter 0x%x, fast fog 0x%x, ieee 0x%x",
					  s->filter, s->fast_fog, s->ieee);
		r->words_per_plane = (s->ieee & PCX_IEEE_FLOAT) ? 4 : 3;
	} else {
		if (s->filter || s->fast_fog || s->ieee)
			return PCX_REJECT(c, "PCX2 state on a %s", chip->name);
		r->words_per_plane = chip->words_per_plane;
	}
	r->fogamount = s->fog_amount;
	r->fogcol = s->fog_color;
	r->camera = s->camera;
	r->bilinear = s->filter;
	r->fastfog = s->fast_fog;
	r->ieeefp = s->ieee;
	return 0;
}

static int pcx_tile_done(const struct pcx_parse_ctx *c, u32 hdr, u32 objs, u32 planes)
{
	if (!objs)
		return PCX_REJECT(c, "tile at dword %u without objects", hdr);
	if (planes < c->chip->min_planes)
		return PCX_REJECT(c, "tile at dword %u: %u planes, minimum %u", hdr,
				  planes, c->chip->min_planes);
	return 0;
}

/*
 * Checks the stream and writes the little endian copy the hardware reads.
 * r->cells / lines (target) and r->words_per_plane (state) must be set.
 */
int pcx_parse_regions(const struct pcx_parse_ctx *c, const u32 *in, u32 ndw,
		      __le32 *out, struct pcx_render *r)
{
	u32 plane_dw = c->plane_size / 4;
	u32 hdr = 0, objs = 0, planes = 0;
	u32 i;
	int ret;

	if (ndw < 2 || ndw > c->region_cap / 4)
		return PCX_REJECT(c, "%u region dwords, area holds %u", ndw,
				  c->region_cap / 4);
	if (!(in[0] & PCX_OBJ_HEADER_BIT))
		return PCX_REJECT(c, "stream does not start with a tile header");
	if ((in[ndw - 1] & (PCX_OBJ_HEADER_BIT | PCX_OBJ_LAST)) != PCX_OBJ_LAST)
		return PCX_REJECT(c, "last dword 0x%08x is not a last object pointer",
				  in[ndw - 1]);

	r->tiles = 0;
	r->planes = 0;
	for (i = 0; i < ndw; i++) {
		u32 v = in[i];

		if (v & PCX_OBJ_HEADER_BIT) {
			u32 xs = PCX_REG_HDR_XSIZE(v), ys = PCX_REG_HDR_YSIZE(v);
			u32 xp = PCX_REG_HDR_XPOS(v), yp = PCX_REG_HDR_YPOS(v);

			if (v & PCX_OBJ_LAST)
				return PCX_REJECT(c, "header 0x%08x at dword %u with bit 31", v, i);
			if (i) {
				ret = pcx_tile_done(c, hdr, objs, planes);
				if (ret)
					return ret;
			}
			if (xp + xs >= r->cells || yp + ys >= r->lines)
				return PCX_REJECT(c, "tile %u,%u size %u,%u outside the %ux%u grid",
						  xp, yp, xs + 1, ys + 1, r->cells, r->lines);
			hdr = i;
			objs = 0;
			planes = 0;
			r->tiles++;
		} else {
			u32 n = PCX_OBJ_PLANES(v), a = PCX_OBJ_ADDR(v);

			if (v & PCX_OBJ_LINK)
				return PCX_REJECT(c, "linked list pointer 0x%08x at dword %u", v, i);
			if ((v & PCX_OBJ_LAST) && i != ndw - 1)
				return PCX_REJECT(c, "last pointer at dword %u of %u", i, ndw);
			if (!n || (u64)a + (u64)n * r->words_per_plane > plane_dw)
				return PCX_REJECT(c, "object 0x%08x at dword %u: %u planes at %u, plane area %u dwords",
						  v, i, n, a, plane_dw);
			planes += n;
			if (planes > c->chip->max_planes)
				return PCX_REJECT(c, "tile at dword %u: more than %u planes", hdr,
						  c->chip->max_planes);
			objs++;
			r->planes += n;
		}
		out[i] = cpu_to_le32(v);
	}
	ret = pcx_tile_done(c, hdr, objs, planes);
	if (ret)
		return ret;
	r->nr_region = ndw;
	return 0;
}
