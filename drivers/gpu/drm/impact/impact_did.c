// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT display IDs (RE-PHASE2 §1): VC3 DID line tables, XMAP DID
 * modes and displayed-buffer mask, and the window state of a GE context
 * (MgrasValidateClip token 0xe43c, MgrasValidateBanks token 0x9808).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/sort.h>

#include <drm/drm_fourcc.h>
#include <drm/drm_print.h>

#include "impact_drv.h"

static unsigned int client_dids = IMPACT_HW_DIDS - 1;
module_param(client_dids, uint, 0444);
MODULE_PARM_DESC(client_dids, "Display IDs for GL windows, 1..31 (VC3 DID line tables [T], buffer mask [S]); 0: screen only (default 31)");

static unsigned int screen_mode = 0x7a4;
module_param(screen_mode, uint, 0444);
MODULE_PARM_DESC(screen_mode, "XMAP mode word of the screen's display ID 0, written at probe: 0x7a4 as the fbdev driver (= IRIX reserved DID 13) [T value]; 0: keep the PROM's (default 0x7a4)");

static unsigned int did_mode;
module_param(did_mode, uint, 0444);
MODULE_PARM_DESC(did_mode, "XMAP mode word of a GL window's display ID; 0: TrueColor 24 (pixel mode 0x15) | 0x400 in the colormap bank of display ID 0 [I], 0x7b5 with screen_mode 0x7a4 = IRIX reserved DID 9 [T value] (default 0)");

#define VC3_SRAM_END		0x8000	/* vc3Init heap end [S] */
#define DID_RUN(x, did)		((u16)((x) << 5 | (did)))
#define DID_RUN_END		0xffe0	/* x field 0x7ff [T] */

#define DID_MODE_BANK		(0x1f << 5)	/* colormap bank [S sll 5] */
#define DID_MODE_MAIN		0x400		/* main-plane visual [S] */
#define DID_MODE_TC24		0x15		/* pixel mode of the 24-bit TrueColor visuals [T] */

struct impact_did_rect {
	s16 x1, y1, x2, y2;
	u16 did;
};

struct impact_did_ev {
	s16 x;
	s16 delta;
	u16 did;
};

static void impact_did_set_mode(struct impact_device *p, u32 did, u32 mode);

void impact_did_init(struct impact_device *p)
{
	/* traced on HQ4 only; the Indigo2 keeps the screen DID */
	p->num_dids = p->chip->hq4 ? min(client_dids, IMPACT_HW_DIDS - 1) : 0;
	p->did_frame[0] = 0x500;
	p->did_frame[1] = 0x93e;
	if (p->chip->hq4 && screen_mode) {
		impact_did_set_mode(p, 0, screen_mode);
		p->did0_mode = screen_mode;
	}
	/* the PROM's screen mode is taken to be the fbdev value [I] */
	p->did_mode = did_mode ? did_mode : DID_MODE_MAIN | DID_MODE_TC24 |
		      ((screen_mode ? screen_mode : 0x7a4) & DID_MODE_BANK);
}

/* DID_SET mode words: the IRIX main-plane pixel modes [T X §9a], bank 9:5, bit 10 */
bool impact_did_mode_valid(u32 mode)
{
	switch (mode & 0x1f) {
	case 0x01: case 0x03: case 0x05: case 0x07: case 0x15:
		break;
	default:
		return false;
	}
	return !(mode & ~0x7ffu) && (mode & DID_MODE_MAIN);
}

/*
 * DID 0's mode word from the scanout format (the bank is never CPU mapped,
 * the format only selects the mode): C8 = IRIX root DID 1 0x621 (bank 0x11)
 * [T], XRGB4444 = 0x7a5 [T value, channel order I], XRGB1555 = 0x7a7 [T
 * value], 32-bit formats screen_mode.  Called with hw_lock held.
 */
void impact_did_screen_format(struct impact_device *p, u32 format)
{
	u32 mode;

	if (!p->chip->hq4)
		return;
	switch (format) {
	case DRM_FORMAT_C8:
		mode = 0x400 | IMPACT_CMAP_ROOT << 5 | 0x01;
		break;
	case DRM_FORMAT_XRGB4444:
		mode = 0x7a5;
		break;
	case DRM_FORMAT_XRGB1555:
		mode = 0x7a7;
		break;
	default:
		/* back from another format without screen_mode: the fbdev value [I] */
		mode = screen_mode ? screen_mode : p->did0_mode ? 0x7a4 : 0;
		break;
	}
	if (mode && mode != p->did0_mode) {
		impact_did_set_mode(p, 0, mode);
		p->did0_mode = mode;
	}
}

u32 impact_did_count(struct impact_device *p)
{
	return p->num_dids;
}

/*
 * X server layout (vc3Init [T]): frame table 0 at 0x500, frame table 1 at
 * 0x501 + h, table-0 line lists in two alternating halves of
 * [0x502 + 2h, M), table 1 at M = middle of the rest up to 0x8000.
 * Called with hw_lock held; VC3 registers 4/5 are the caller's.
 */
void impact_did_layout(struct impact_device *p, u32 h)
{
	static const u16 list0[2] = { DID_RUN(0, 0), DID_RUN_END };
	static const u16 list1[2] = { 0x0000, 0xffff };
	u16 a, m;

	p->did_frame[0] = 0x500;
	p->did_frame[1] = 0x501 + h;
	a = p->did_frame[1] + h + 1;
	m = a + (VC3_SRAM_END - a) / 2;
	p->did_heap[0] = a;
	p->did_heap[1] = a + (m - a) / 2;
	p->did_heap[2] = m;
	p->did_half = 0;
	p->did_lines = h;

	impact_vc3_load(p, a, list0, 2);
	impact_vc3_load(p, m, list1, 2);
	impact_vc3_fill(p, p->did_frame[0], a, h, 0xffff);
	impact_vc3_fill(p, p->did_frame[1], m, h, 0xffff);
	p->did_tables = true;
}

/* MgrasSetDisplayMode [S, values T]: XMAP index 8 ready read, then the DID's mode word */
static void impact_did_set_mode(struct impact_device *p, u32 did, u32 mode)
{
	const struct impact_chip *c = p->chip;
	unsigned long flags;
	int i;

	impact_dcb_wait(p, 6);
	spin_lock_irqsave(&p->swap_lock, flags);
	for (i = 0; i < 1000; i++) {
		imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 8);
		if (imp_rd32(p, c->xmap + IMP_XMAP_CONFIG))
			break;
		cpu_relax();
	}
	if (i == 1000)
		dev_warn_once(p->dev, "XMAP index 8 never ready, writing the DID mode anyway\n");
	p->xmap_index = (did & 0x1f) << 2;
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, p->xmap_index);
	imp_wr32(p, c->xmap + (did < 32 ? IMP_XMAP_MAIN_MODE : IMP_XMAP_OVL_MODE), mode & ~BIT(30));
	spin_unlock_irqrestore(&p->swap_lock, flags);
}

/*
 * MgrasRetraceHandler [S 0x368..0x37c, T values]: one 32-bit mask per 32
 * DIDs, bit set = second buffer shown, then the XMAP index byte of the
 * other users back [T disp-20261106/did-a-gl].  slots: free FIFO entries,
 * 5 at the retrace, 7 for an immediate change [S].  Caller holds swap_lock.
 */
void __impact_did_show(struct impact_device *p, u32 slots)
{
	const struct impact_chip *c = p->chip;
	u32 mask = 0, i;

	for (i = 0; i < IMPACT_HW_DIDS; i++)
		mask |= (p->did[i].bank & 1) << i;
	/* status bit 19 while set, at most 10 us [S] */
	for (i = 0; i < 10 && imp_rd32(p, c->status) & BIT(19); i++)
		udelay(1);
	impact_dcb_wait(p, slots);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
	imp_wr32(p, c->xmap + IMP_XMAP_BUF_SELECT, mask);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 4);
	imp_wr32(p, c->xmap + IMP_XMAP_BUF_SELECT, 0);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, p->xmap_index);
}

static int impact_did_cmp_y(const void *a, const void *b)
{
	const u16 *ya = a, *yb = b;

	return *ya - *yb;
}

static int impact_did_ev_cmp(const void *a, const void *b)
{
	const struct impact_did_ev *ea = a, *eb = b;

	return ea->x - eb->x;
}

/* Visible rectangles of all client DIDs in screen coordinates, clipped to the screen */
static u32 impact_did_gather(struct impact_device *p, struct impact_did_rect *out)
{
	u32 n = 0, d, i;

	for (d = 1; d <= p->num_dids; d++) {
		struct impact_did *dd = &p->did[d];

		for (i = 0; i < dd->nr_rects; i++) {
			const struct drm_impact_rect *r = &dd->rects[i];
			int x1 = max(dd->x + max_t(int, r->x1, 0), 0);
			int y1 = max(dd->y + max_t(int, r->y1, 0), 0);
			int x2 = min3(dd->x + min_t(int, r->x2, dd->width), (int)p->width, 2047);
			int y2 = min(dd->y + min_t(int, r->y2, dd->height), (int)p->height);

			if (x1 >= x2 || y1 >= y2)
				continue;
			out[n++] = (struct impact_did_rect){ x1, y1, x2, y2, d };
		}
	}
	return n;
}

/*
 * Run list of one band: DID 0 where no client DID is visible, else the
 * visible DID set last (rank = DID_SET order: B above A in the traced
 * overlap, DIR §1.2 [T]; the rule in general [I]), 0xffe0 at the end.
 */
static u32 impact_did_band(const struct impact_did_rect *r, u32 n, int ya,
			   const u8 *rank, const u8 *by_rank, struct impact_did_ev *ev, u16 *w)
{
	u16 cnt[IMPACT_HW_DIDS] = { 0 };
	u32 k = 0, ne = 0, active = 0, i;
	int x, cur, top;

	for (i = 0; i < n; i++) {
		if (r[i].y1 > ya || r[i].y2 <= ya)
			continue;
		ev[ne++] = (struct impact_did_ev){ r[i].x1, 1, r[i].did };
		ev[ne++] = (struct impact_did_ev){ r[i].x2, -1, r[i].did };
	}
	sort(ev, ne, sizeof(*ev), impact_did_ev_cmp, NULL);

	for (i = 0, x = 0, cur = -1;; x = ev[i].x) {
		for (; i < ne && ev[i].x <= x; i++) {
			u32 rk = rank[ev[i].did];

			cnt[rk] += ev[i].delta;
			if (cnt[rk])
				active |= BIT(rk);
			else
				active &= ~BIT(rk);
		}
		top = active ? by_rank[fls(active) - 1] : 0;
		if (top != cur) {
			w[k++] = DID_RUN(x, top);
			cur = top;
		}
		if (i == ne)
			break;
	}
	w[k++] = DID_RUN_END;
	return k;
}

/*
 * Rebuild DID frame table 0 from the client DIDs: line lists into the half
 * of the heap the display does not reference, then the table entries, so a
 * line always points at a complete list.  vc3LoadDIDTable writes the frame
 * table right after the lists, without a retrace wait (did-a-x seq
 * 26084..26095 [T]); so does this.  Called with hw_lock held.
 */
int impact_did_update(struct impact_device *p)
{
	struct impact_did_rect *r = NULL;
	struct impact_did_ev *ev = NULL;
	u16 *lists = NULL, *frame = NULL, *ys = NULL;
	u32 nrect = 0, ny = 0, cap, half, base, used = 0, prev = 0, prev_len = 0, d, i, b;
	u8 rank[IMPACT_HW_DIDS] = { 0 }, by_rank[IMPACT_HW_DIDS] = { 0 };
	int ret = 0;

	if (!p->num_dids)
		return 0;
	if (!p->did_tables || p->did_lines != p->height) {
		impact_did_layout(p, p->height);
		impact_vc3_write(p, IMP_VC3_DIDFRAME0, p->did_frame[0]);
		impact_vc3_write(p, IMP_VC3_DIDFRAME1, p->did_frame[1]);
	}

	for (d = 1; d <= p->num_dids; d++)
		nrect += p->did[d].nr_rects;
	half = !p->did_half;
	base = p->did_heap[half];
	cap = p->did_heap[half + 1] - base;

	r = kvmalloc_array(max(nrect, 1u), sizeof(*r), GFP_KERNEL);
	ev = kvmalloc_array(2 * max(nrect, 1u), sizeof(*ev), GFP_KERNEL);
	ys = kvmalloc_array(2 * nrect + 2, sizeof(*ys), GFP_KERNEL);
	lists = kvmalloc_array(cap, sizeof(*lists), GFP_KERNEL);
	frame = kvmalloc_array(p->height + 1, sizeof(*frame), GFP_KERNEL);
	if (!r || !ev || !ys || !lists || !frame) {
		ret = -ENOMEM;
		goto out;
	}
	/* rank 1.. in DID_SET order: the DID set last is on top */
	for (d = 1; d <= p->num_dids; d++) {
		u32 above = 1;

		for (i = 1; i <= p->num_dids; i++)
			above += p->did[i].stack < p->did[d].stack ||
				 (p->did[i].stack == p->did[d].stack && i < d);
		rank[d] = above;
		by_rank[above] = d;
	}
	nrect = impact_did_gather(p, r);
	ys[ny++] = 0;
	for (i = 0; i < nrect; i++) {
		ys[ny++] = r[i].y1;
		ys[ny++] = r[i].y2;
	}
	ys[ny++] = p->height;
	sort(ys, ny, sizeof(*ys), impact_did_cmp_y, NULL);

	for (b = 0; b + 1 < ny; b++) {
		u32 len, y, k, cover = 0;

		if (ys[b] == ys[b + 1] || ys[b] >= p->height)
			continue;
		for (k = 0; k < nrect; k++)
			cover += r[k].y1 <= ys[b] && r[k].y2 > ys[b];
		if (cap - used < 2 * cover + 2) {
			ret = -ENOSPC;
			goto out;
		}
		len = impact_did_band(r, nrect, ys[b], rank, by_rank, ev, lists + used);
		/* consecutive bands with the same runs share one list */
		if (!prev_len || len != prev_len || memcmp(lists + prev, lists + used, len * 2)) {
			prev = used;
			prev_len = len;
			used += len;
		}
		for (y = ys[b]; y < ys[b + 1] && y < p->height; y++)
			frame[y] = base + prev;
	}
	frame[p->height] = 0xffff;

	impact_vc3_load(p, base, lists, used);
	impact_vc3_load(p, p->did_frame[0], frame, p->height + 1);
	p->did_half = half;

	for (d = 1; d <= p->num_dids; d++) {
		if (p->did[d].nr_rects && !(p->did_moded & BIT(d))) {
			impact_did_set_mode(p, d, p->did[d].mode ? p->did[d].mode : p->did_mode);
			p->did_moded |= BIT(d);
		}
	}
out:
	if (ret == -ENOSPC)
		dev_warn_ratelimited(p->dev, "DID line tables: %u rectangles exceed VC3 SRAM\n", nrect);
	kvfree(frame);
	kvfree(lists);
	kvfree(ys);
	kvfree(ev);
	kvfree(r);
	return ret;
}

/* Clip rectangle words of MgrasValidateClip [S 0x3854..0x3898]: min << 16 | max, y from the bottom */
static void impact_did_clip_words(struct impact_device *p, int x1, int y1, int x2, int y2,
				  u32 *xw, u32 *yw)
{
	int by = (int)p->height - y2;

	*xw = (u32)x1 << 16 | ((x2 - 1) & 0xffff);
	*yw = (u32)by << 16 | ((by + y2 - y1 - 1) & 0xffff);
}

/*
 * Payload of the GE window token 0xe43c (MgrasValidateClip 0x3650..0x3714
 * [S]): XYWIN, WINMODE, 0x17b word, clip rectangles 3..0 (x, y), draw DRB
 * pointers, 0, read XYWIN, read DRB pointers.  The hardware has four clip
 * rectangles; more visible rectangles are merged into four bands [I].
 */
static void impact_window_words(struct impact_device *p, int x, int y, int ht,
				const struct drm_impact_rect *rects, int nr, u32 drb, u32 w[15])
{
	int by = (int)p->height - (y + ht), i;
	u32 xw[4] = { 0 }, yw[4] = { 0 }, winmode = 0x10;

	if (!nr) {
		/* invisible: one empty rectangle (min > max) [I] */
		xw[0] = 1 << 16;
		yw[0] = 1 << 16;
		winmode |= 1;
	} else {
		int per = DIV_ROUND_UP(nr, 4);

		for (i = 0; i < 4 && i * per < nr; i++) {
			int k, x1 = INT_MAX, y1 = INT_MAX, x2 = INT_MIN, y2 = INT_MIN;

			for (k = i * per; k < min((i + 1) * per, nr); k++) {
				x1 = min(x1, x + rects[k].x1);
				y1 = min(y1, y + rects[k].y1);
				x2 = max(x2, x + rects[k].x2);
				y2 = max(y2, y + rects[k].y2);
			}
			impact_did_clip_words(p, x1, y1, x2, y2, &xw[i], &yw[i]);
			winmode |= BIT(i);
		}
	}

	w[0] = (u32)by << 16 | (x & 0xffff);
	w[1] = winmode;
	w[2] = (x & 3) | (by & 3) << 2;
	for (i = 0; i < 4; i++) {
		w[3 + 2 * i] = xw[3 - i];
		w[4 + 2 * i] = yw[3 - i];
	}
	w[11] = drb;
	w[12] = 0;
	w[13] = w[0];
	w[14] = drb;
}

/* Windows take DRBpointers_main (compute_drb_pointers 0x31ac [S], T 0xc8240) */
void impact_did_window_words(struct impact_device *p, u32 did, u32 w[15])
{
	struct impact_did *d = &p->did[did];
	struct drm_impact_rect screen = { 0, 0, p->width, p->height };

	if (!did) {
		impact_window_words(p, 0, 0, p->height, &screen, 1, p->drb_draw, w);
		return;
	}
	if (d->nr_rects > 4)
		drm_dbg_driver(&p->drm, "DID %u: %u visible rectangles, clip merged\n", did,
			       d->nr_rects);
	impact_window_words(p, d->x, d->y, d->height, d->rects, d->nr_rects, p->drb_draw, w);
}

/*
 * Pbuffer bank pair P = {first, first + 1}: DRBPOINTERS = DRB_banks[first + 1]
 * | DRB_banks[first] << 10 (compute_drb_pointers, DIR §1.6 [T]); origin and
 * the one clip rectangle are the object's rectangle.
 */
static u32 impact_pbuf_drb(struct impact_device *p, const struct impact_bo *bo)
{
	u32 banks[6], first = bo->bank & ~1u;

	if (impact_mode_drb_banks(p, banks) > first + 1)
		return (banks[first + 1] & 0x3ff) | (banks[first] & 0x3ff) << 10;
	return 0;
}

void impact_pbuf_window_words(struct impact_device *p, const struct impact_bo *bo, u32 w[15])
{
	struct drm_impact_rect r = { 0, 0, bo->width, bo->height };

	impact_window_words(p, bo->x, bo->y, bo->height, &r, 1, impact_pbuf_drb(p, bo), w);
}

/* Read pane words 13/14 of 0xe43c: XYWIN and DRB pointers of the read drawable [S] */
void impact_pane_read_words(struct impact_device *p, const struct impact_bo *bo, u32 *xywin, u32 *drb)
{
	int x = 0, y = 0, h = p->height;

	if (bo && bo->bank >= 2) {
		x = bo->x;
		y = bo->y;
		h = bo->height;
		*drb = impact_pbuf_drb(p, bo);
	} else {
		if (bo && bo->did) {
			x = p->did[bo->did].x;
			y = p->did[bo->did].y;
			h = p->did[bo->did].height;
		}
		*drb = p->drb_draw;
	}
	*xywin = (u32)((int)p->height - (y + h)) << 16 | (x & 0xffff);
}

void impact_did_fini(struct impact_device *p)
{
	u32 i;

	for (i = 0; i < IMPACT_HW_DIDS; i++) {
		if (p->did[i].swap_event)
			drm_event_cancel_free(&p->drm, &p->did[i].swap_event->base);
		p->did[i].swap_event = NULL;
		kfree(p->did[i].rects);
		p->did[i].rects = NULL;
	}
}
