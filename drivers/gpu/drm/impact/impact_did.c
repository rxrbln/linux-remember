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
MODULE_PARM_DESC(did_mode, "XMAP mode word of a GL window's display ID; 0: TrueColor 24 (pixel mode 0x15 with DB32, 0x04 without) | 0x400 in the colormap bank of display ID 0 [I], 0x7b5 with screen_mode 0x7a4 = IRIX reserved DID 9 [T value] (default 0)");

#define VC3_SRAM_END		0x8000	/* vc3Init heap end [S] */
#define DID_RUN(x, did)		((u16)((x) << 5 | (did)))
#define DID_RUN_END		0xffe0	/* x field 0x7ff [T] */

#define DID_MODE_BANK		(0x1f << 5)	/* colormap bank [S sll 5] */
#define DID_MODE_MAIN		0x400		/* main-plane visual [S] */
#define DID_MODE_TC24		0x15		/* pixel mode of the 24-bit TrueColor visuals with DB32 [T] */
#define DID_MODE_TC24_SB	0x04		/* without DB32: 1-RSS reserved DID 0x7a4 [T irixemu octane-si] */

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

/* MgrasInitXMAP's form [S]: DCB credits, index, mode word, no readiness poll */
static void impact_did_init_mode(struct impact_device *p, u32 did, u32 mode)
{
	const struct impact_chip *c = p->chip;
	unsigned long flags;

	spin_lock_irqsave(&p->swap_lock, flags);
	if (!impact_dcb_wait(p, 6)) {
		imp_wr8(p, c->xmap + IMP_XMAP_INDEX, (did & 0x1f) << 2);
		imp_wr32(p, c->xmap + (did < 32 ? IMP_XMAP_MAIN_MODE : IMP_XMAP_OVL_MODE), mode & ~BIT(30));
	}
	spin_unlock_irqrestore(&p->swap_lock, flags);
}

void impact_did_init(struct impact_device *p)
{
	/* traced on HQ4 only; the Indigo2 keeps the screen DID */
	p->num_dids = p->chip->dids ? min(client_dids, IMPACT_HW_DIDS - 1) : 0;
	p->did_frame[0] = 0x500;
	p->did_frame[1] = 0x93e;
	if (p->chip->xmap_mode && screen_mode) {
		impact_did_init_mode(p, 0, screen_mode);
		p->did0_mode = screen_mode;
	}
	/* the PROM's screen mode is taken to be the fbdev value [I] */
	p->did_mode = did_mode ? did_mode : DID_MODE_MAIN |
		      ((screen_mode ? screen_mode : 0x7a4) & DID_MODE_BANK);
}

/* DID 0's mode word, the screen's scanout format; the fbdev value before any [I] */
u32 impact_did_screen_mode(struct impact_device *p)
{
	return p->did0_mode ? p->did0_mode : screen_mode ? screen_mode : 0x7a4;
}

/*
 * A client DID's default mode: did_mode=, else the screen's TrueColor class
 * double buffered in the pixel (15-bit 0x07, 12-bit 0x05, IRIX's reserved
 * DIDs 0x7a7 / 0x7a5 [T]), else 24-bit TrueColor of the mode's layout
 */
static u32 impact_did_default_mode(struct impact_device *p)
{
	const u32 px = impact_did_screen_mode(p) & 0x1f;

	if (did_mode)
		return did_mode;
	if (px == 0x07 || px == 0x05)
		return p->did_mode | px;
	return p->did_mode | (impact_mode_layout(p) & IMPACT_LAYOUT_DB32 ? DID_MODE_TC24 : DID_MODE_TC24_SB);
}

/* DID_SET mode words: the IRIX main-plane pixel modes [T X §9a, 0x04 octane-si], bank 9:5, bit 10 */
bool impact_did_mode_valid(u32 mode)
{
	switch (mode & 0x1f) {
	case 0x01: case 0x03: case 0x04: case 0x05: case 0x07: case 0x15:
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

	if (!p->chip->xmap_mode)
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
		/* client DIDs' default modes follow the screen's class */
		p->did_moded = 0;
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
	/* vc3Init's two lists: 0000 ffff each [T x-octane-20261106/did-a-x.txt] */
	static const u16 list0[2] = { 0x0000, 0xffff };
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
/*
 * MgrasSetDisplayMode [S mgras_retrace.o 0x1468..0x14b8]: DCB credits <
 * 6, then { sb 8 at 0x71c88; lw 0x71d00 } until nonzero, unbounded under
 * the board spinlock, then sb (did & 31) << 2, sw mode & ~bit 30 at
 * 0x71e00/0x71e80.  IRIX's retrace path writes mode words without that
 * poll [S 0x39c..0x42c], so the index-8 word is taken as a retrace state
 * [I]: each try holds swap_lock only for one poll and, when ready, the
 * mode word; between tries interrupts run.  Never a mode word written
 * into a not-ready XMAP: after about one and a half frames it is dropped.
 */
static void impact_did_set_mode(struct impact_device *p, u32 did, u32 mode)
{
	const struct impact_chip *c = p->chip;
	ktime_t t0 = ktime_get(), end = ktime_add_ms(t0, 25);
	static unsigned int logged;
	unsigned long flags;
	unsigned int tries = 0;
	bool ready = false;

	for (;;) {
		spin_lock_irqsave(&p->swap_lock, flags);
		if (impact_dcb_wait(p, 6)) {
			spin_unlock_irqrestore(&p->swap_lock, flags);
			return;
		}
		imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 8);
		ready = imp_rd32(p, c->xmap + IMP_XMAP_CONFIG) != 0;
		if (ready) {
			imp_wr8(p, c->xmap + IMP_XMAP_INDEX, (did & 0x1f) << 2);
			imp_wr32(p, c->xmap + (did < 32 ? IMP_XMAP_MAIN_MODE : IMP_XMAP_OVL_MODE),
				 mode & ~BIT(30));
		}
		spin_unlock_irqrestore(&p->swap_lock, flags);
		tries++;
		if (ready || ktime_after(ktime_get(), end))
			break;
		udelay(20);
	}
	/* the first ones tell how the index-8 word behaves on the board */
	if (logged < 8) {
		logged++;
		dev_info(p->dev, "XMAP mode DID %u: %s after %u tries, %lld us\n", did,
			 ready ? "ready" : "NOT ready, mode word dropped", tries,
			 ktime_us_delta(ktime_get(), t0));
	}
}

/*
 * MgrasRetraceHandler [S 0x368..0x37c, T values]: one 32-bit mask per 32
 * DIDs, bit set = second buffer shown, then XMAP index 0: the Octane DDX
 * never writes the shadow the handler restores (X reference §0.1 D5 [T]),
 * and every kernel XMAP access holds swap_lock.  slots: free FIFO entries,
 * 5 at the retrace, 7 for an immediate change [S].  Caller holds swap_lock.
 */
static bool did_show_skip;
module_param(did_show_skip, bool, 0644);
MODULE_PARM_DESC(did_show_skip, "Diagnostic: buffer swaps complete without the XMAP buffer-select writes (no board access; the display does not flip) (default off)");

void __impact_did_show(struct impact_device *p, u32 slots)
{
	const struct impact_chip *c = p->chip;
	u32 mask = 0, i;

	if (did_show_skip || p->hung)
		return;
	for (i = 0; i < IMPACT_HW_DIDS; i++)
		mask |= (p->did[i].bank & 1) << i;
	/* status bit 19 while set, at most 10 us [S]; GIO: HPC3 EXT_IO (§7.3) */
	if (c->xio)
		for (i = 0; i < 10 && imp_rd32(p, c->status) & BIT(19); i++)
			udelay(1);
	else
		impact_gio_vstate_wait(p);
	impact_dcb_wait(p, slots);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
	imp_wr32(p, c->xmap + IMP_XMAP_BUF_SELECT, mask);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 4);
	imp_wr32(p, c->xmap + IMP_XMAP_BUF_SELECT, 0);
	imp_wr8(p, c->xmap + IMP_XMAP_INDEX, 0);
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

	/* IRIX order: RRM_LoadDisplayMode before vc3LoadDIDTable, a DID shows only with its mode [S] */
	for (d = 1; d <= p->num_dids; d++) {
		if (p->did[d].nr_rects && !(p->did_moded & BIT(d))) {
			impact_did_set_mode(p, d, p->did[d].mode ? p->did[d].mode : impact_did_default_mode(p));
			p->did_moded |= BIT(d);
		}
	}
	impact_vc3_load(p, base, lists, used);
	impact_vc3_load(p, p->did_frame[0], frame, p->height + 1);
	p->did_half = half;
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

struct impact_box {
	int x1, y1, x2, y2;
};

/* The GE window clip: rectangle 0 includes, rectangles 1..3 exclude [I, H15] */
struct impact_clip {
	u32 n, winmode, w17b;
	struct impact_box r[4];
};

static s64 impact_box_area(const struct impact_box *b)
{
	return b->x2 > b->x1 && b->y2 > b->y1 ? (s64)(b->x2 - b->x1) * (b->y2 - b->y1) : 0;
}

static void impact_box_and(struct impact_box *d, const struct impact_box *a, const struct impact_box *b)
{
	d->x1 = max(a->x1, b->x1);
	d->y1 = max(a->y1, b->y1);
	d->x2 = min(a->x2, b->x2);
	d->y2 = min(a->y2, b->y2);
}

static int impact_int_cmp(const void *a, const void *b)
{
	const int *x = a, *y = b;

	return *x < *y ? -1 : *x > *y;
}

static int impact_box_x_cmp(const void *a, const void *b)
{
	const struct impact_box *x = a, *y = b;

	return x->x1 < y->x1 ? -1 : x->x1 > y->x1;
}

/* a - b as up to four disjoint boxes */
static u32 impact_box_sub(const struct impact_box *a, const struct impact_box *b, struct impact_box o[4])
{
	struct impact_box m;
	u32 n = 0;

	impact_box_and(&m, a, b);
	if (!impact_box_area(&m)) {
		o[0] = *a;
		return impact_box_area(a) ? 1 : 0;
	}
	if (m.y1 > a->y1)
		o[n++] = (struct impact_box){ a->x1, a->y1, a->x2, m.y1 };
	if (m.y2 < a->y2)
		o[n++] = (struct impact_box){ a->x1, m.y2, a->x2, a->y2 };
	if (m.x1 > a->x1)
		o[n++] = (struct impact_box){ a->x1, m.y1, m.x1, m.y2 };
	if (m.x2 < a->x2)
		o[n++] = (struct impact_box){ m.x2, m.y1, a->x2, m.y2 };
	return n;
}

/* Append a box to a kvmalloc'ed array that grows by doubling */
static int impact_box_push(struct impact_box **v, u32 *n, u32 *cap, const struct impact_box *b)
{
	if (*n == *cap) {
		u32 ncap = max(*cap * 2, 16u);
		struct impact_box *nv = kvmalloc_array(ncap, sizeof(*nv), GFP_KERNEL);

		if (!nv)
			return -ENOMEM;
		if (*v)
			memcpy(nv, *v, *n * sizeof(*nv));
		kvfree(*v);
		*v = nv;
		*cap = ncap;
	}
	(*v)[(*n)++] = *b;
	return 0;
}

/*
 * The window's holes = window - visible boxes, y-x banded with bands of
 * equal spans merged as an X region (mgrasNeedCID's winSize - clipList [S]).
 */
static int impact_did_holes(const struct impact_box *win, const struct impact_did *d,
			    struct impact_box **out, u32 *nout)
{
	struct impact_box *vis = NULL, *band = NULL, *h = NULL;
	u32 nv = 0, nh = 0, caph = 0, prev = 0, nprev = 0, i, k, ny = 0;
	int *ys = NULL, ret = 0;

	vis = kvmalloc_array(max(d->nr_rects, 1u), sizeof(*vis), GFP_KERNEL);
	band = kvmalloc_array(max(d->nr_rects, 1u), sizeof(*band), GFP_KERNEL);
	ys = kvmalloc_array(2 * d->nr_rects + 2, sizeof(*ys), GFP_KERNEL);
	if (!vis || !band || !ys) {
		ret = -ENOMEM;
		goto out;
	}
	for (i = 0; i < d->nr_rects; i++) {
		struct impact_box r = { d->x + d->rects[i].x1, d->y + d->rects[i].y1,
					d->x + d->rects[i].x2, d->y + d->rects[i].y2 };

		impact_box_and(&vis[nv], &r, win);
		if (impact_box_area(&vis[nv]))
			nv++;
	}
	ys[ny++] = win->y1;
	ys[ny++] = win->y2;
	for (i = 0; i < nv; i++) {
		ys[ny++] = vis[i].y1;
		ys[ny++] = vis[i].y2;
	}
	sort(ys, ny, sizeof(*ys), impact_int_cmp, NULL);

	for (k = 0; k + 1 < ny; k++) {
		int ya = ys[k], yb = ys[k + 1], x = win->x1;
		u32 nb = 0, start = nh, j;

		if (ya == yb)
			continue;
		for (i = 0; i < nv; i++)
			if (vis[i].y1 <= ya && vis[i].y2 > ya)
				band[nb++] = vis[i];
		sort(band, nb, sizeof(*band), impact_box_x_cmp, NULL);
		for (i = 0; i <= nb && x < win->x2; i++) {
			int e = i < nb ? band[i].x1 : win->x2;
			struct impact_box hb = { x, ya, e, yb };

			if (e > x) {
				ret = impact_box_push(&h, &nh, &caph, &hb);
				if (ret)
					goto out;
			}
			if (i < nb)
				x = max(x, band[i].x2);
		}
		/* a band with the spans of the band above extends it */
		if (nh - start && nh - start == nprev && h[prev].y2 == ya) {
			for (j = 0; j < nprev; j++)
				if (h[prev + j].x1 != h[start + j].x1 || h[prev + j].x2 != h[start + j].x2)
					break;
			if (j == nprev) {
				for (j = 0; j < nprev; j++)
					h[prev + j].y2 = yb;
				nh = start;
				continue;
			}
		}
		prev = start;
		nprev = nh - start;
	}
out:
	kvfree(ys);
	kvfree(band);
	kvfree(vis);
	if (ret) {
		kvfree(h);
		h = NULL;
		nh = 0;
	}
	*out = h;
	*nout = nh;
	return ret;
}

/*
 * mgrasCoalesceClip [S impact.so 0x55fac0]: a top box T grown from the first
 * hole downwards over holes starting at its bottom and spanning its width, a
 * bottom box B grown likewise upwards from the last hole outside T's column,
 * X = H - T - B; X empty: {T, B}; X one box or its extents inside H: {T, B,
 * extents}; else -1 (CID).  The three boxes are filled in either case.
 */
static int impact_did_coalesce(const struct impact_box *h, u32 n, struct impact_box b[3])
{
	struct impact_box ext = { INT_MAX, INT_MAX, INT_MIN, INT_MIN };
	s64 xarea = 0, inside = 0;
	u32 i, k;

	b[0] = h[0];
	for (i = 1; i < n; i++)
		if (h[i].y1 == b[0].y2 && h[i].x1 <= b[0].x1 && h[i].x2 >= b[0].x2)
			b[0].y2 = h[i].y2;
	/* T down to the bottom: B starts at the last box outside T's column [S 0x55fb84, 0x55fecc] */
	k = n - 1;
	if (b[0].y2 >= h[n - 1].y2)
		while (k && h[k].x1 == b[0].x1 && h[k].x2 == b[0].x2)
			k--;
	b[1] = h[k];
	for (i = k; i-- > 0;)
		if (h[i].y2 == b[1].y1 && h[i].x1 <= b[1].x1 && h[i].x2 >= b[1].x2)
			b[1].y1 = h[i].y1;

	/* X = H - T - B: area and extents of the parts of H in neither box */
	for (i = 0; i < n; i++) {
		struct impact_box p1[4], p2[4];
		u32 n1 = impact_box_sub(&h[i], &b[0], p1), j, m;

		for (j = 0; j < n1; j++) {
			u32 n2 = impact_box_sub(&p1[j], &b[1], p2);

			for (m = 0; m < n2; m++) {
				xarea += impact_box_area(&p2[m]);
				ext.x1 = min(ext.x1, p2[m].x1);
				ext.y1 = min(ext.y1, p2[m].y1);
				ext.x2 = max(ext.x2, p2[m].x2);
				ext.y2 = max(ext.y2, p2[m].y2);
			}
		}
	}
	if (!xarea) {
		b[2] = b[1];
		return 2;
	}
	b[2] = ext;
	for (k = 0; k < n; k++) {
		struct impact_box t;

		impact_box_and(&t, &h[k], &ext);
		inside += impact_box_area(&t);
	}
	return inside == impact_box_area(&ext) ? 3 : -1;
}

/*
 * MgrasValidateClip's clip state [S 0x3410..0x392c, T xcov2-cid]: rect 0 =
 * window on the screen, rects 1..3 = holes, WINMODE = rect bits | 1 << 4;
 * a CID window: rect 0 only, 0x17b bit 4 + cid; an empty window: two
 * screen rects, WINMODE 0x23.
 */
static void impact_did_clip(struct impact_device *p, const struct impact_did *d, struct impact_clip *c)
{
	struct impact_box screen = { 0, 0, p->width, p->height }, win, *h = NULL;
	struct impact_box w0 = { d->x, d->y, d->x + d->width, d->y + d->height };
	u32 nh = 0, i;
	int r;

	memset(c, 0, sizeof(*c));
	impact_box_and(&win, &w0, &screen);
	if (!impact_box_area(&win)) {
		c->n = 2;
		c->r[0] = c->r[1] = screen;
		c->winmode = 0x23;
		return;
	}
	c->r[0] = win;
	c->n = 1;
	c->winmode = 0x11;
	if (d->cid) {
		c->w17b = BIT(4 + d->cid);
		return;
	}
	if (impact_did_holes(&win, d, &h, &nh)) {
		/* no memory: draw nothing rather than over other windows */
		c->r[1] = win;
		c->n = 2;
	} else if (nh && nh <= 3) {
		for (i = 0; i < nh; i++)
			c->r[1 + i] = h[i];
		c->n = 1 + nh;
	} else if (nh) {
		r = impact_did_coalesce(h, nh, &c->r[1]);
		c->n = r == 2 ? 3 : 4;
		if (r < 0)
			dev_info_once(p->dev, "GL window clip needs a clip ID; holes excluded by their bounding box [I]\n");
	}
	kvfree(h);
	c->winmode = GENMASK(c->n - 1, 0) | 0x10;
}

/*
 * Payload of the GE window token 0xe43c (MgrasValidateClip 0x3650..0x3714
 * [S]): XYWIN, WINMODE, 0x17b word, clip rectangles 3..0 (x, y), draw DRB
 * pointers, 0, read XYWIN, read DRB pointers.
 */
static void impact_window_words(struct impact_device *p, int x, int y, int ht,
				const struct impact_clip *c, u32 drb, u32 w[15])
{
	int by = (int)p->height - (y + ht), i;
	u32 xw[4] = { 0 }, yw[4] = { 0 };

	for (i = 0; i < c->n; i++)
		impact_did_clip_words(p, c->r[i].x1, c->r[i].y1, c->r[i].x2, c->r[i].y2, &xw[i], &yw[i]);
	w[0] = (u32)by << 16 | (x & 0xffff);
	w[1] = c->winmode;
	w[2] = (x & 3) | (by & 3) << 2 | c->w17b;
	for (i = 0; i < 4; i++) {
		w[3 + 2 * i] = xw[3 - i];
		w[4 + 2 * i] = yw[3 - i];
	}
	w[11] = drb;
	w[12] = 0;
	w[13] = w[0];
	w[14] = drb;
}

static void impact_clip_box(struct impact_clip *c, int x, int y, int w, int h)
{
	memset(c, 0, sizeof(*c));
	c->r[0] = (struct impact_box){ x, y, x + w, y + h };
	c->n = 1;
	c->winmode = 0x11;
}

/* Windows take DRBpointers_main (compute_drb_pointers 0x31ac [S], T 0xc8240) */
void impact_did_window_words(struct impact_device *p, u32 did, u32 w[15])
{
	struct impact_did *d = &p->did[did];
	struct impact_clip c;

	if (!did) {
		impact_clip_box(&c, 0, 0, p->width, p->height);
		impact_window_words(p, 0, 0, p->height, &c, p->drb_draw, w);
		return;
	}
	impact_did_clip(p, d, &c);
	impact_window_words(p, d->x, d->y, d->height, &c, p->drb_draw, w);
}

/*
 * A context without a window: MgrasSetNullClip's request (x = y = w = h = 0)
 * through MgrasValidateClip [S 0x3944, 0x390c]: two screen rectangles,
 * WINMODE 0x23, no pixel drawn [T(hw) 2026-11-10, a fully covered window]
 */
void impact_null_window_words(struct impact_device *p, u32 w[15])
{
	struct impact_clip c = { .n = 2, .winmode = 0x23 };

	c.r[0] = c.r[1] = (struct impact_box){ 0, 0, p->width, p->height };
	impact_window_words(p, 0, 0, 0, &c, p->drb_draw, w);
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
	struct impact_clip c;

	impact_clip_box(&c, bo->x, bo->y, bo->width, bo->height);
	impact_window_words(p, bo->x, bo->y, bo->height, &c, impact_pbuf_drb(p, bo), w);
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
