// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Validated command submission of the DEC TGA / TGA2 render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The packet stream is copied from user memory and parsed once: every
 * packet is checked against the surfaces of the last state packet, whose
 * buffers were placed and bounds checked, and only then written to the
 * engine registers in the vendor driver's order (docs/tga/3D-NOTES.md).
 * Video memory addresses are computed here from checked coordinates, no
 * client value reaches an address register.  The engine has no command
 * DMA; the submission returns with a fence while the engine still works.
 */

#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_auth.h>
#include <drm/drm_drv.h>
#include <drm/drm_exec.h>

#include "tga_drv.h"

#define TGA_SPIN_US			5000
#define TGA_IDLE_TIMEOUT_US		1000000
#define TGA_RESCHED_WRITES		16384

struct tga_submit_bo {
	struct tga_bo *bo;
	u32 flags;
	u32 offset;		/* VRAM offset once validated */
};

struct tga_submit {
	struct tga_device *tdev;
	struct tga_submit_bo *bos;
	u32 nr_bos;
	u32 writes;		/* register writes since the last resched */

	/* the last state packet, checked */
	bool have_state;
	bool state_lost;	/* a fill changed mode, rop, plane mask or data */
	struct drm_tga_pkt_state st;
	u32 caddr, cpitch, cpp;
	u32 zaddr, zpitch;
	u32 mode;		/* register value */
	u32 rop;		/* register value */
	u32 zhi_or;		/* stencil reference in the Z value high word */

	bool master;		/* may flip */
	struct tga_bo *flip_bo;	/* flipped to after this submission */
	u32 flip_base;
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define TGA_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->tdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

/* ================================================================
 * Engine access
 */

/* The vendor spins on command status until it reads 0 */
int tga_wait_idle(struct tga_device *tdev)
{
	u32 stat;

	if (READ_ONCE(tdev->dead))
		return -EIO;
	if (!readl_poll_timeout_atomic(tdev->regs + TGA_CMD_STAT, stat, !stat,
				       1, TGA_SPIN_US))
		return 0;
	if (!readl_poll_timeout(tdev->regs + TGA_CMD_STAT, stat, !stat, 100,
				TGA_IDLE_TIMEOUT_US))
		return 0;
	drm_err(&tdev->drm, "engine lockup (command status 0x%08x)\n", stat);
	WRITE_ONCE(tdev->dead, true);
	return -EIO;
}

static inline void tga_out(struct tga_submit *s, u32 reg, u32 val)
{
	tga_write(s->tdev, reg, val);
	s->writes++;
}

static inline void tga_out64(struct tga_submit *s, u32 reg, u32 lo, u32 hi)
{
	tga_write64(s->tdev, reg, lo, hi);
	s->writes += 2;
}

/* Large submissions keep the CPU busy in stalled bus writes */
static void tga_maybe_resched(struct tga_submit *s)
{
	if (s->writes >= TGA_RESCHED_WRITES) {
		s->writes = 0;
		cond_resched();
	}
}

/* The engine as the display driver expects it: simple mode, copy, all planes */
static void tga_engine_reset_state(struct tga_device *tdev)
{
	tga_write(tdev, TGA_MODE, TGA_MODE_SIMPLE | tdev->display_bpp_bits);
	tga_write(tdev, TGA_RASTEROP, TGA_ROP_COPY | tdev->display_bpp_bits);
	tga_write(tdev, TGA_PLANEMASK, 0xffffffff);
	tga_wmb();
}

/* ================================================================
 * Buffer validation
 */

static int tga_lookup_bo(struct tga_submit *s, u32 index, u32 offset,
			 u64 size, u32 flags, u32 *addr)
{
	struct tga_submit_bo *sbo;

	if (index >= s->nr_bos)
		return TGA_REJECT(s, "bo index %u of %u", index, s->nr_bos);

	sbo = &s->bos[index];
	if ((sbo->flags & flags) != flags)
		return TGA_REJECT(s, "bo %u flags 0x%x, need 0x%x", index,
				  sbo->flags, flags);
	if ((u64)offset + size > sbo->bo->tbo.base.size)
		return TGA_REJECT(s, "bo %u access 0x%x+0x%llx beyond 0x%zx",
				  index, offset, size, sbo->bo->tbo.base.size);

	*addr = sbo->offset + offset;
	return 0;
}

/* The board's own pixel format only: 8 bpp packed or 32-bit pixels */
static int tga_format_cpp(struct tga_submit *s, u32 format)
{
	u32 cpp = format == TGA_FMT_32 ? 4 : format == TGA_FMT_8 ? 1 : 0;

	return cpp == s->tdev->display_cpp ? cpp : 0;
}

/* Surface of pitch bytes covering width x height pixels */
static int tga_check_surface(struct tga_submit *s, u32 index, u32 offset,
			     u32 pitch, u32 cpp, u32 width, u32 height,
			     u32 flags, u32 *addr)
{
	if (offset % 4 || pitch % 4 || pitch / cpp > 0xffff ||
	    (u64)width * cpp > pitch)
		return TGA_REJECT(s, "surface offset 0x%x pitch %u cpp %u width %u",
				  offset, pitch, cpp, width);
	return tga_lookup_bo(s, index, offset,
			     (u64)(height - 1) * pitch + (u64)width * cpp, flags,
			     addr);
}

static inline u32 tga_pix(struct tga_submit *s, u32 x, u32 y)
{
	return s->caddr + y * s->cpitch + x * s->cpp;
}

static inline u32 tga_zpix(struct tga_submit *s, u32 x, u32 y)
{
	return s->zaddr + y * s->zpitch + x * 4;
}

/* Colour value with the dither row / column of dithered modes in 31:27 */
static inline u32 tga_dither(struct tga_submit *s, u32 val, u32 coord)
{
	val &= 0x07ffffff;
	if (s->st.mode & TGA_MODE_DITHER)
		val |= coord << 27;
	return val;
}

/* ================================================================
 * Packets
 */

/* The span and line modes of the vendor's mode list (3D-NOTES section 4) */
static bool tga_mode_ok(struct tga_device *tdev, u32 mode)
{
	static const u8 modes[] = {
		0x02, 0x06, 0x0e, 0x12, 0x16, 0x1a, 0x1e, 0x2e, 0x3a, 0x3e,
		0x4e, 0x5a, 0x5e,
	};
	u32 extra = TGA_MODE_WIN32 | TGA_MODE_CAP_ENDS;
	int i;

	if (tdev->chip == TGA_DEV_TGA2)
		extra |= TGA_MODE_TGA2_LINE;
	if (mode & ~(extra | 0x7f))
		return false;
	for (i = 0; i < ARRAY_SIZE(modes); i++)
		if ((mode & 0x7f) == modes[i])
			return true;
	return false;
}

static void tga_emit_state(struct tga_submit *s)
{
	u32 zpitch_px = s->st.depth_bo == TGA_NO_BO ? 0 : s->zpitch / 4;

	tga_out(s, TGA_PLANEMASK, s->st.planemask);
	tga_out(s, TGA_MODE, s->mode);
	tga_out(s, TGA_RASTEROP, s->rop);
	tga_out(s, TGA_STENCIL_MODE, s->st.stencil);
	tga_out(s, TGA_FOREGROUND, s->st.fg);
	tga_out(s, TGA_DATA, s->st.data);
	tga_out(s, TGA_BRES_WIDTH, zpitch_px << 16 | (s->cpitch >> (s->cpp == 4 ? 2 : 0)));
	tga_wmb();
	s->state_lost = false;
}

static int tga_pkt_state(struct tga_submit *s, const u32 *data)
{
	struct drm_tga_pkt_state *p = &s->st;
	u32 bpp;
	int ret;

	memcpy(p, data, sizeof(*p));
	s->have_state = false;

	s->cpp = tga_format_cpp(s, p->format);
	if (!s->cpp || !p->width || !p->height || p->width > TGA_MAX_COORD ||
	    p->height > TGA_MAX_COORD || p->rop > 15 || p->stencil_ref > 255)
		return TGA_REJECT(s, "state %ux%u format %u rop %u ref %u",
				  p->width, p->height, p->format, p->rop,
				  p->stencil_ref);
	if (!tga_mode_ok(s->tdev, p->mode))
		return TGA_REJECT(s, "mode 0x%x", p->mode);

	ret = tga_check_surface(s, p->color_bo, p->color_offset, p->color_pitch,
				s->cpp, p->width, p->height,
				TGA_SUBMIT_BO_WRITE, &s->caddr);
	if (ret)
		return ret;
	s->cpitch = p->color_pitch;

	if (p->depth_bo != TGA_NO_BO) {
		ret = tga_check_surface(s, p->depth_bo, p->depth_offset,
					p->depth_pitch, 4, p->width, p->height,
					TGA_SUBMIT_BO_READ | TGA_SUBMIT_BO_WRITE,
					&s->zaddr);
		if (ret)
			return ret;
		s->zpitch = p->depth_pitch;
	} else if (p->mode & TGA_MODE_Z) {
		return TGA_REJECT(s, "Z mode without depth buffer");
	}

	bpp = s->cpp == 4 ? TGA_MODE_BPP24 : 0;
	s->mode = p->mode | bpp;
	s->rop = p->rop | (s->cpp == 4 ? TGA_ROP_BPP24 : 0);
	s->zhi_or = p->stencil_ref << 24;
	s->have_state = true;
	tga_emit_state(s);
	return 0;
}

static int tga_need_state(struct tga_submit *s)
{
	if (!s->have_state)
		return TGA_REJECT(s, "primitive without state");
	if (s->state_lost)
		tga_emit_state(s);
	return 0;
}

/* Colour words of the mode: none flat, R only for colour index */
static inline bool tga_smooth(struct tga_submit *s)
{
	return s->st.mode & TGA_MODE_CINTER;
}

static inline bool tga_seq(struct tga_submit *s)
{
	return s->st.mode & TGA_MODE_SEQ;
}

static u32 tga_span_ndw(u32 flags, u32 n)
{
	u32 ndw = 2;

	if (flags & TGA_SPANS_Z)
		ndw += 1;
	if (flags & TGA_SPANS_SMOOTH)
		ndw += 3;
	if (flags & TGA_SPANS_DATA)
		ndw += 1;
	if (flags & TGA_SPANS_MASK)
		ndw += (DIV_ROUND_UP(n, 16) + 1) / 2;
	return ndw;
}

/*
 * One span, func_1005f440 (hardware Z) or func_10065250 (CPU Z masks):
 * Z address and value, address, colour, then the length starts the first
 * chunk and every CONTINUE one more, ordered by write barriers.
 */
static void tga_emit_span(struct tga_submit *s, u32 flags, const u32 *w,
			  u32 x, u32 y, u32 n, u32 zhi)
{
	u32 k, chunks;

	if (flags & TGA_SPANS_Z) {
		tga_out(s, TGA_Z_ADDR, tga_zpix(s, x, y));
		tga_out64(s, TGA_Z_VALUE_LO, *w++, zhi | s->zhi_or);
	}
	tga_out(s, TGA_SPAN_ADDR, tga_pix(s, x, y));
	if (flags & TGA_SPANS_SMOOTH) {
		tga_out(s, TGA_RED_VALUE, tga_dither(s, w[0], y & 31));
		if (!tga_seq(s)) {
			tga_out(s, TGA_GREEN_VALUE, tga_dither(s, w[1], x & 31));
			tga_out(s, TGA_BLUE_VALUE, w[2] & 0x07ffffff);
		}
		w += 3;
	}
	if (flags & TGA_SPANS_DATA)
		tga_out(s, TGA_DATA, *w++);
	tga_wmb();

	if (flags & TGA_SPANS_MASK) {
		tga_out(s, TGA_NOSLOPE(TGA_OCT_LTR), n);
		tga_wmb();
		chunks = DIV_ROUND_UP(n, 16);
		for (k = 0; k < chunks; k++) {
			tga_out(s, TGA_CONTINUE,
				0xffff0000 | ((w[k / 2] >> (16 * (k & 1))) & 0xffff));
			tga_wmb();
		}
		return;
	}

	tga_out(s, TGA_SPAN_WIDTH, n);
	tga_wmb();
	while (n > 16) {
		n -= 16;
		tga_out(s, TGA_CONTINUE, 0xffffffff);
		tga_wmb();
	}
}

static int tga_pkt_spans(struct tga_submit *s, const u32 *data, u32 ndw)
{
	const u32 hdr = sizeof(struct drm_tga_pkt_spans) / 4;
	const u32 known = TGA_SPANS_Z | TGA_SPANS_SMOOTH | TGA_SPANS_DATA |
			  TGA_SPANS_MASK | TGA_SPANS_FG;
	struct drm_tga_pkt_spans p;
	u32 i, pos = hdr;
	int ret;

	if (ndw < hdr)
		return TGA_REJECT(s, "spans packet of %u dwords", ndw);
	memcpy(&p, data, sizeof(p));

	ret = tga_need_state(s);
	if (ret)
		return ret;
	if (p.flags & ~known ||
	    !(p.flags & TGA_SPANS_Z) != !(s->st.mode & TGA_MODE_Z) ||
	    !(p.flags & TGA_SPANS_SMOOTH) != !tga_smooth(s) ||
	    ((p.flags & TGA_SPANS_MASK) && (p.flags & TGA_SPANS_Z)))
		return TGA_REJECT(s, "spans flags 0x%x, mode 0x%x", p.flags,
				  s->st.mode);

	if (p.flags & TGA_SPANS_FG)
		tga_out(s, TGA_FOREGROUND, p.fg);
	if (p.flags & TGA_SPANS_SMOOTH) {
		tga_out(s, TGA_RED_INCR, p.drdx);
		if (!tga_seq(s)) {
			tga_out(s, TGA_GREEN_INCR, p.dgdx);
			tga_out(s, TGA_BLUE_INCR, p.dbdx);
		}
	}
	if (p.flags & TGA_SPANS_Z)
		tga_out64(s, TGA_Z_INCR_LO, p.dzdx_lo, p.dzdx_hi & 0xf);

	for (i = 0; i < p.count; i++) {
		u32 x, y, n, zhi, len, flags;

		if (ndw - pos < 2)
			return TGA_REJECT(s, "span %u truncated", i);
		x = data[pos] & 0xffff;
		y = data[pos] >> 16;
		n = data[pos + 1] & 0xffff;
		zhi = data[pos + 1] >> 16;
		/* a masked packet's span of only passing pixels: no masks */
		flags = p.flags;
		if ((flags & TGA_SPANS_MASK) && (n & TGA_SPAN_FULL)) {
			flags &= ~TGA_SPANS_MASK;
			n &= ~TGA_SPAN_FULL;
		}
		if (!n || x + n > s->st.width || y >= s->st.height || zhi > 0xf)
			return TGA_REJECT(s, "span %u,%u n %u zhi 0x%x", x, y, n, zhi);
		len = tga_span_ndw(flags, n);
		if (len > ndw - pos)
			return TGA_REJECT(s, "span %u truncated", i);

		tga_emit_span(s, flags, data + pos + 2, x, y, n, zhi);
		pos += len;
		tga_maybe_resched(s);
	}
	if (pos != ndw)
		return TGA_REJECT(s, "spans packet %u of %u dwords", pos, ndw);
	return 0;
}

/*
 * Lines, func_100d2400 / func_100d4670: octant x major << 2 | (dx >= 0) << 1
 * | (dy >= 0), the slope register takes |dy| << 16 | |dx| and draws the
 * first ((len - 1) & 15) + 1 pixels, every CONTINUE 0xffff 16 more.
 */
static int tga_pkt_lines(struct tga_submit *s, const u32 *data, u32 ndw)
{
	const u32 hdr = sizeof(struct drm_tga_pkt_lines) / 4;
	struct drm_tga_pkt_lines p;
	u32 i, pos = hdr, len_dw;
	int ret;

	if (ndw < hdr)
		return TGA_REJECT(s, "lines packet of %u dwords", ndw);
	memcpy(&p, data, sizeof(p));

	ret = tga_need_state(s);
	if (ret)
		return ret;
	if (p.flags & ~(TGA_LINES_Z | TGA_LINES_SMOOTH | TGA_LINES_FG) ||
	    !(p.flags & TGA_LINES_Z) != !(s->st.mode & TGA_MODE_Z) ||
	    !(p.flags & TGA_LINES_SMOOTH) != !tga_smooth(s))
		return TGA_REJECT(s, "lines flags 0x%x, mode 0x%x", p.flags,
				  s->st.mode);

	len_dw = 2 + (p.flags & TGA_LINES_Z ? 4 : 0) +
		 (p.flags & TGA_LINES_SMOOTH ? 6 : 0);
	if ((u64)p.count * len_dw != ndw - hdr)
		return TGA_REJECT(s, "%u lines in %u dwords", p.count, ndw);
	if (p.flags & TGA_LINES_FG)
		tga_out(s, TGA_FOREGROUND, p.fg);

	for (i = 0; i < p.count; i++, pos += len_dw) {
		const u32 *w = data + pos + 2;
		u32 x = data[pos] & 0xffff, y = data[pos] >> 16;
		s32 dx = (s16)(data[pos + 1] & 0xffff);
		s32 dy = (s16)(data[pos + 1] >> 16);
		u32 adx = abs(dx), ady = abs(dy);
		bool xmajor = adx >= ady;
		u32 len = max(adx, ady), minor = min(adx, ady), oct, rem;
		s32 xe, ye, me;

		if (!len || x >= s->st.width || y >= s->st.height)
			return TGA_REJECT(s, "line %u,%u d %d,%d", x, y, dx, dy);
		/* the last pixel drawn: len - 1 major steps, a Bresenham
		 * minor offset of at most ceil((len - 1) * minor / len) */
		me = DIV_ROUND_UP((len - 1) * minor, len);
		if (xmajor) {
			xe = x + (dx < 0 ? -(s32)(len - 1) : (s32)(len - 1));
			ye = y + (dy < 0 ? -me : me);
		} else {
			ye = y + (dy < 0 ? -(s32)(len - 1) : (s32)(len - 1));
			xe = x + (dx < 0 ? -me : me);
		}
		if (xe < 0 || ye < 0 || xe >= s->st.width || ye >= s->st.height)
			return TGA_REJECT(s, "line %u,%u d %d,%d leaves the target",
					  x, y, dx, dy);

		if (p.flags & TGA_LINES_Z) {
			tga_out64(s, TGA_Z_VALUE_LO, w[0], (w[1] & 0xf) | s->zhi_or);
			tga_out(s, TGA_Z_ADDR, tga_zpix(s, x, y));
		}
		tga_out(s, TGA_SPAN_ADDR, tga_pix(s, x, y));
		if (p.flags & TGA_LINES_SMOOTH) {
			const u32 *c = w + (p.flags & TGA_LINES_Z ? 4 : 0);

			tga_out(s, TGA_RED_VALUE, tga_dither(s, c[0], y & 31));
			if (!tga_seq(s)) {
				tga_out(s, TGA_GREEN_VALUE, tga_dither(s, c[1], x & 31));
				tga_out(s, TGA_BLUE_VALUE, c[2] & 0x07ffffff);
			}
			tga_out(s, TGA_RED_INCR, c[3]);
			if (!tga_seq(s)) {
				tga_out(s, TGA_GREEN_INCR, c[4]);
				tga_out(s, TGA_BLUE_INCR, c[5]);
			}
		}
		if (p.flags & TGA_LINES_Z)
			tga_out64(s, TGA_Z_INCR_LO, w[2], w[3] & 0xf);
		tga_wmb();

		oct = (xmajor ? 4 : 0) | (dx >= 0 ? 2 : 0) | (dy >= 0 ? 1 : 0);
		tga_out(s, TGA_SLOPE(oct), ady << 16 | adx);
		rem = len - (((len - 1) & 15) + 1);
		while (rem) {
			tga_wmb();
			tga_out(s, TGA_CONTINUE, 0xffff);
			rem -= 16;
		}
		tga_wmb();
		tga_maybe_resched(s);
	}
	return 0;
}

/*
 * TGA2 trapezoid, V3.1 func_10060fe0 = V4.8 func_1006fdd0: start values,
 * x and edge increments, the direction register (octant 7 left to right,
 * 5 right to left) with the step code of the programmed increments, one
 * barrier, then one ring word per scan line chunk.
 */
static void tga_trap_ring(struct tga_submit *s, u32 word)
{
	struct tga_device *tdev = s->tdev;

	tga_out(s, TGA2_TRAP_RING + 4 * tdev->trap_ring, word);
	tdev->trap_ring = (tdev->trap_ring + 1) % TGA2_TRAP_RING_WORDS;
}

static int tga_pkt_trap(struct tga_submit *s, const u32 *data, u32 ndw)
{
	const u32 hdr = sizeof(struct drm_tga_pkt_trap) / 4;
	const u32 known = TGA_TRAP_Z | TGA_TRAP_SMOOTH | TGA_TRAP_RTL |
			  TGA_TRAP_CARRY;
	const u32 *lines = data + hdr;
	struct drm_tga_pkt_trap p;
	bool dither, smooth, z;
	s32 dir, v0, cx;
	u32 i, row;
	int ret;

	if (!tga_has_trap(s->tdev))
		return TGA_REJECT(s, "no trapezoid engine");
	if (ndw < hdr)
		return TGA_REJECT(s, "trapezoid packet of %u dwords", ndw);
	memcpy(&p, data, sizeof(p));

	ret = tga_need_state(s);
	if (ret)
		return ret;
	z = p.flags & TGA_TRAP_Z;
	smooth = p.flags & TGA_TRAP_SMOOTH;
	if (p.flags & ~known || !z != !(s->st.mode & TGA_MODE_Z) ||
	    !smooth != !tga_smooth(s) || s->st.stencil_ref ||
	    p.nlines != ndw - hdr || p.nlines > TGA_MAX_COORD ||
	    abs(p.step) >= TGA_MAX_COORD || p.x >= s->st.width ||
	    p.y >= s->st.height)
		return TGA_REJECT(s, "trapezoid flags 0x%x at %u,%u step %d, %u lines",
				  p.flags, p.x, p.y, p.step, p.nlines);

	/* walk the scan lines as the engine steps them */
	dir = p.flags & TGA_TRAP_RTL ? -1 : 1;
	cx = p.x;
	for (i = 0, row = p.y; i < p.nlines; i++) {
		u32 code = lines[i] >> 28, n = lines[i] & 0x0fffffff;
		s32 lo;

		if (code > 2 || !i != !code || n > TGA_MAX_COORD)
			return TGA_REJECT(s, "trapezoid line %u word 0x%x", i, lines[i]);
		if (i) {
			cx += p.step + (code == 2 ? dir : 0);
			row++;
		}
		if (!n)
			continue;
		lo = dir > 0 ? cx : cx - (s32)(n - 1);
		if (row >= s->st.height || lo < 0 || lo + n > s->st.width)
			return TGA_REJECT(s, "trapezoid line %u at %d,%u n %u", i,
					  cx, row, n);
	}

	dither = s->st.mode & TGA_MODE_DITHER;
	v0 = p.step + (p.flags & TGA_TRAP_CARRY ? dir : 0);

	if (!smooth && z) {
		tga_out64(s, TGA2_TRAP_ZE_LO, p.dze_lo, p.dze_hi & 0xf);
		tga_out64(s, TGA2_TRAP_DZDX_LO, p.dzdx_lo, p.dzdx_hi & 0xf);
		tga_out64(s, TGA2_TRAP_Z_LO, p.z_lo, p.z_hi & 0xf);
		tga_out(s, TGA2_TRAP_ZADDR, tga_zpix(s, p.x, p.y));
		tga_out(s, TGA2_TRAP_ZADDR_INC, s->zpitch + p.step * 4);
	}
	if (smooth) {
		tga_out(s, TGA2_TRAP_RED, tga_dither(s, p.r, p.y & 31));
		if (!tga_seq(s)) {
			tga_out(s, TGA2_TRAP_GREEN, tga_dither(s, p.g, p.x & 31));
			tga_out(s, TGA2_TRAP_BLUE, p.b & 0x07ffffff);
		}
	}
	tga_out(s, TGA2_TRAP_ADDR, tga_pix(s, p.x, p.y));
	if (smooth) {
		tga_out(s, TGA2_TRAP_DRDX, p.drdx);
		if (!tga_seq(s)) {
			tga_out(s, TGA2_TRAP_DGDX, p.dgdx);
			tga_out(s, TGA2_TRAP_DBDX, p.dbdx);
		}
	}
	tga_out(s, TGA2_TRAP_ADDR_INC, s->cpitch + p.step * (s32)s->cpp);
	if (smooth && z) {
		tga_out64(s, TGA2_TRAP_ZE_LO, p.dze_lo, p.dze_hi & 0xf);
		tga_out64(s, TGA2_TRAP_DZDX_LO, p.dzdx_lo, p.dzdx_hi & 0xf);
		tga_out64(s, TGA2_TRAP_Z_LO, p.z_lo, p.z_hi & 0xf);
		tga_out(s, TGA2_TRAP_ZADDR, tga_zpix(s, p.x, p.y));
		tga_out(s, TGA2_TRAP_ZADDR_INC, s->zpitch + p.step * 4);
	}
	if (smooth) {
		tga_out(s, TGA2_TRAP_RED_INC,
			(p.dre & 0x07ffffff) | (dither ? 1u << 27 : 0));
		if (!tga_seq(s)) {
			tga_out(s, TGA2_TRAP_GREEN_INC, (p.dge & 0x07ffffff) |
				(dither ? (u32)(v0 & 31) << 27 : 0));
			tga_out(s, TGA2_TRAP_BLUE_INC, p.dbe & 0x07ffffff);
		}
	}
	tga_out(s, TGA_NOSLOPE(dir > 0 ? TGA_OCT_LTR : TGA_OCT_RTL),
		(p.flags & TGA_TRAP_CARRY ? 1 : 0) + 1);
	tga_wmb();

	for (i = 0; i < p.nlines; i++) {
		u32 code = lines[i] >> 28, n = lines[i] & 0x0fffffff;

		if (!n) {
			if (code)
				tga_trap_ring(s, code << 28);
			continue;
		}
		tga_trap_ring(s, code << 28 | TGA2_TRAP_WORD_DRAW |
			      (n & 15) << 16 | 0xffff);
		for (n = DIV_ROUND_UP(n, 16) - 1; n; n--)
			tga_trap_ring(s, TGA2_TRAP_WORD_DRAW | 0xffff);
	}
	tga_maybe_resched(s);
	return 0;
}

/*
 * Block fill as the X driver and tgafb do it: block colours, all ones
 * data, block fill mode, then per line the start address and the pixel
 * count less one (at most 2048 pixels).
 */
static int tga_pkt_fill(struct tga_submit *s, const u32 *data)
{
	struct drm_tga_pkt_fill p;
	u32 addr, cpp, color, pm, bpp, i;
	int ret;

	memcpy(&p, data, sizeof(p));
	cpp = tga_format_cpp(s, p.format);
	if (!cpp || !p.width || !p.height ||
	    (u64)p.x + p.width > TGA_MAX_COORD ||
	    (u64)p.y + p.height > TGA_MAX_COORD)
		return TGA_REJECT(s, "fill %u,%u %ux%u format %u", p.x, p.y,
				  p.width, p.height, p.format);
	ret = tga_check_surface(s, p.bo, p.offset, p.pitch, cpp, p.x + p.width,
				p.y + p.height, TGA_SUBMIT_BO_WRITE, &addr);
	if (ret)
		return ret;

	color = p.color;
	pm = p.planemask;
	if (cpp == 1) {
		color = (color & 0xff) * 0x01010101;
		pm = (pm & 0xff) * 0x01010101;
	}
	bpp = cpp == 4 ? TGA_MODE_BPP24 : 0;

	for (i = 0; i < (cpp == 4 ? 8 : 2); i++)
		tga_out(s, TGA_BLOCK_COLOR(i), color);
	tga_out(s, TGA_DATA, 0xffffffff);
	tga_out(s, TGA_RASTEROP, TGA_ROP_COPY | bpp);
	tga_out(s, TGA_MODE, TGA_MODE_BLOCK_FILL | bpp);
	tga_out(s, TGA_PLANEMASK, pm);
	tga_wmb();

	addr += p.y * p.pitch + p.x * cpp;
	for (i = 0; i < p.height; i++, addr += p.pitch) {
		tga_out(s, TGA_ADDRESS, addr);
		tga_wmb();
		tga_out(s, TGA_CONTINUE, p.width - 1);
		tga_wmb();
		tga_maybe_resched(s);
	}

	tga_out(s, TGA_MODE, TGA_MODE_SIMPLE | bpp);
	tga_out(s, TGA_PLANEMASK, 0xffffffff);
	tga_wmb();
	s->state_lost = true;
	return 0;
}

/*
 * One line forwards, TGACopyLineForwards() of xf86-video-tga: per chunk
 * the pixel shift, the source mask at the 8 byte aligned source and the
 * destination mask at the aligned destination; a destination less aligned
 * than its source primes the residue with a store 8 bytes earlier.  TGA2
 * takes the masks as frame buffer stores (the vendor and X driver), TGA
 * through the address and continue registers.
 */
static void tga_copy_store(struct tga_submit *s, u32 addr, u32 mask)
{
	if (s->tdev->fb) {
		__raw_writel(mask, s->tdev->fb + addr);
		s->writes++;
	} else {
		tga_out(s, TGA_ADDRESS, addr);
		tga_wmb();
		tga_out(s, TGA_CONTINUE, mask);
	}
	tga_wmb();
}

static void tga_copy_line(struct tga_submit *s, u32 src, u32 dst, u32 w,
			  u32 cpp, u32 cando, u32 *last_shift)
{
	const u32 cando_mask = cando == 32 ? 0xffffffff : 0xffff;
	u32 read = 0;

	while (read < w) {
		u32 ms = cando_mask, md, sa, da, shift;

		md = w - read >= cando ? cando_mask : cando_mask >> (cando - (w - read));

		sa = src & 7;
		src -= sa;
		ms <<= sa / cpp;

		da = dst & 7;
		dst -= da;
		md <<= da / cpp;

		if (da >= sa) {
			shift = da - sa;
		} else {
			shift = 8 - (sa - da);
			dst -= 8;
			md <<= 8 / cpp;
			md &= cando_mask;
		}

		if (shift != *last_shift) {
			tga_out(s, TGA_PIXELSHIFT, shift);
			tga_wmb();
			*last_shift = shift;
		}
		tga_copy_store(s, src, ms);
		tga_copy_store(s, dst, md);

		src += (cando - shift / cpp) * cpp;
		dst += cando * cpp;
		read += cando - da / cpp;
		if (da < sa)
			read -= 8 / cpp;
	}
}

static int tga_pkt_copy(struct tga_submit *s, const u32 *data)
{
	struct tga_device *tdev = s->tdev;
	struct drm_tga_pkt_copy p;
	u32 src, dst, cpp, cando, bpp, i, shift = ~0u;
	int ret;

	memcpy(&p, data, sizeof(p));
	cpp = tga_format_cpp(s, p.format);
	if (!cpp || !p.width || !p.height ||
	    (u64)p.src_x + p.width > TGA_MAX_COORD ||
	    (u64)p.src_y + p.height > TGA_MAX_COORD ||
	    (u64)p.dst_x + p.width > TGA_MAX_COORD ||
	    (u64)p.dst_y + p.height > TGA_MAX_COORD)
		return TGA_REJECT(s, "copy %ux%u format %u", p.width, p.height,
				  p.format);
	ret = tga_check_surface(s, p.src_bo, p.src_offset, p.src_pitch, cpp,
				p.src_x + p.width, p.src_y + p.height,
				TGA_SUBMIT_BO_READ, &src);
	if (!ret)
		ret = tga_check_surface(s, p.dst_bo, p.dst_offset, p.dst_pitch,
					cpp, p.dst_x + p.width,
					p.dst_y + p.height, TGA_SUBMIT_BO_WRITE,
					&dst);
	if (ret)
		return ret;

	src += p.src_y * p.src_pitch + p.src_x * cpp;
	dst += p.dst_y * p.dst_pitch + p.dst_x * cpp;

	/* byte ranges of the two rectangles, overlapping ones are refused */
	if (src < dst + (p.height - 1) * p.dst_pitch + p.width * cpp &&
	    dst < src + (p.height - 1) * p.src_pitch + p.width * cpp)
		return TGA_REJECT(s, "copy overlaps");
	if (dst < 8 && (dst & 7) < (src & 7) && !tdev->fb)
		return TGA_REJECT(s, "copy primes below video memory");

	/* 16 pixel masks at 32 bpp on TGA and TGA2 before rev 0x21 */
	cando = cpp == 4 && (tdev->chip == TGA_DEV_TGA || tdev->revision < 0x21) ?
		16 : 32;
	bpp = cpp == 4 ? TGA_MODE_BPP24 : 0;

	tga_out(s, TGA_MODE, TGA_MODE_COPY | bpp);
	tga_out(s, TGA_RASTEROP, TGA_ROP_COPY | bpp);
	tga_out(s, TGA_PLANEMASK, 0xffffffff);
	tga_wmb();
	for (i = 0; i < p.height; i++) {
		u32 ls = src + i * p.src_pitch, ld = dst + i * p.dst_pitch;
		u32 w = p.width, k, j;

		/* the priming store would land below video memory: the CPU
		 * copies up to the first 8 byte aligned destination */
		if (ld < 8 && (ld & 7) < (ls & 7)) {
			k = min(8 - ld, w * cpp);
			tga_out(s, TGA_MODE, TGA_MODE_SIMPLE | bpp);
			tga_wmb();
			ret = tga_wait_idle(tdev);
			if (ret)
				return ret;
			for (j = 0; j < k; j++)
				writeb(readb(tdev->fb + ls + j), tdev->fb + ld + j);
			tga_out(s, TGA_MODE, TGA_MODE_COPY | bpp);
			tga_wmb();
			w -= k / cpp;
			ls += k;
			ld += k;
			if (!w)
				continue;
		}
		tga_copy_line(s, ls, ld, w, cpp, cando, &shift);
		tga_maybe_resched(s);
	}
	tga_out(s, TGA_MODE, TGA_MODE_SIMPLE | bpp);
	tga_wmb();
	s->state_lost = true;
	return 0;
}

static int tga_pkt_flip(struct tga_submit *s, const u32 *data)
{
	struct drm_tga_pkt_flip p;

	memcpy(&p, data, sizeof(p));
	if (!s->master)
		return TGA_REJECT(s, "flip by a client");
	if (p.bo >= s->nr_bos)
		return TGA_REJECT(s, "flip bo index %u of %u", p.bo, s->nr_bos);
	if (tga_flip_base(s->tdev, s->bos[p.bo].bo, p.offset, &s->flip_base))
		return TGA_REJECT(s, "flip to bo %u offset 0x%x", p.bo, p.offset);
	s->flip_bo = s->bos[p.bo].bo;
	return 0;
}

static int tga_submit_parse(struct tga_submit *s, const u32 *cmds, u32 ndw)
{
	u32 pos = 0;
	int ret = 0;

	while (pos < ndw && !ret) {
		u32 hdr = cmds[pos++], type = TGA_PKT_TYPE(hdr);
		u32 len = TGA_PKT_NDW(hdr);
		const u32 *data = cmds + pos;

		if (len > ndw - pos)
			return TGA_REJECT(s, "packet 0x%x of %u dwords at %u",
					  type, len, pos);

		switch (type) {
		case TGA_PKT_STATE:
			ret = len == sizeof(struct drm_tga_pkt_state) / 4 ?
			      tga_pkt_state(s, data) :
			      TGA_REJECT(s, "state packet of %u dwords", len);
			break;
		case TGA_PKT_SPANS:
			ret = tga_pkt_spans(s, data, len);
			break;
		case TGA_PKT_LINES:
			ret = tga_pkt_lines(s, data, len);
			break;
		case TGA_PKT_TRAP:
			ret = tga_pkt_trap(s, data, len);
			break;
		case TGA_PKT_FILL:
			ret = len == sizeof(struct drm_tga_pkt_fill) / 4 ?
			      tga_pkt_fill(s, data) :
			      TGA_REJECT(s, "fill packet of %u dwords", len);
			break;
		case TGA_PKT_COPY:
			ret = len == sizeof(struct drm_tga_pkt_copy) / 4 ?
			      tga_pkt_copy(s, data) :
			      TGA_REJECT(s, "copy packet of %u dwords", len);
			break;
		case TGA_PKT_FLIP:
			ret = len == sizeof(struct drm_tga_pkt_flip) / 4 ?
			      tga_pkt_flip(s, data) :
			      TGA_REJECT(s, "flip packet of %u dwords", len);
			break;
		default:
			ret = TGA_REJECT(s, "packet type 0x%x", type);
			break;
		}
		pos += len;
	}
	return ret;
}

/* ================================================================
 * Submission
 */

/* Returns with submit_lock held */
int tga_engine_wait(struct tga_device *tdev, struct drm_file *file_priv)
{
	int ret;

	for (;;) {
		ret = wait_event_interruptible(tdev->engine_queue,
					       !tdev->engine_owner ||
					       tdev->engine_owner == file_priv);
		if (ret)
			return ret;

		mutex_lock(&tdev->submit_lock);
		if (!tdev->engine_owner || tdev->engine_owner == file_priv)
			return 0;
		mutex_unlock(&tdev->submit_lock);
	}
}

int tga_submit_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct tga_device *tdev = to_tga(dev);
	struct drm_tga_submit *args = data;
	struct drm_tga_submit_bo *ubos = NULL;
	struct tga_submit s = { .tdev = tdev };
	struct dma_fence *fence;
	struct drm_exec exec;
	u32 *cmds = NULL;
	u32 i;
	int idx, ret;

	/* The register mapping goes away with the device */
	if (!drm_dev_enter(dev, &idx))
		return -ENODEV;

	if (args->flags || args->pad || !args->cmds_size ||
	    args->cmds_size % 4 || args->cmds_size > TGA_MAX_SUBMIT_SIZE ||
	    args->nr_bos > TGA_MAX_SUBMIT_BOS) {
		drm_dev_exit(idx);
		return TGA_REJECT(&s, "flags 0x%x, %u bytes, %u bos", args->flags,
				  args->cmds_size, args->nr_bos);
	}

	cmds = kvmalloc(args->cmds_size, GFP_KERNEL);
	ubos = kvmalloc_array(args->nr_bos, sizeof(*ubos), GFP_KERNEL);
	s.bos = kvcalloc(args->nr_bos, sizeof(*s.bos), GFP_KERNEL);
	if (!cmds || (args->nr_bos && (!ubos || !s.bos))) {
		ret = -ENOMEM;
		goto out_free;
	}

	if (copy_from_user(cmds, u64_to_user_ptr(args->cmds), args->cmds_size) ||
	    copy_from_user(ubos, u64_to_user_ptr(args->bos),
			   args->nr_bos * sizeof(*ubos))) {
		ret = -EFAULT;
		goto out_free;
	}

	for (i = 0; i < args->nr_bos; i++) {
		struct drm_gem_object *gem;

		if (!ubos[i].flags ||
		    ubos[i].flags & ~(TGA_SUBMIT_BO_READ | TGA_SUBMIT_BO_WRITE)) {
			ret = TGA_REJECT(&s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s.bos[s.nr_bos].bo = to_tga_bo(gem);
		s.bos[s.nr_bos].flags = ubos[i].flags;
		s.nr_bos++;
		if (to_tga_bo(gem)->domain != TGA_GEM_DOMAIN_VRAM) {
			ret = TGA_REJECT(&s, "bo %u is a system memory bo", i);
			goto out_put;
		}
	}

	ret = tga_engine_wait(tdev, file_priv);
	if (ret)
		goto out_put;
	if (tdev->dead) {
		ret = -EIO;
		goto out_engine;
	}

	drm_exec_init(&exec, DRM_EXEC_INTERRUPTIBLE_WAIT |
		      DRM_EXEC_IGNORE_DUPLICATES, s.nr_bos);
	drm_exec_until_all_locked(&exec) {
		for (i = 0; i < s.nr_bos; i++) {
			ret = drm_exec_prepare_obj(&exec, &s.bos[i].bo->tbo.base, 1);
			drm_exec_retry_on_contention(&exec);
			if (ret)
				goto out_unlock;
		}
	}

	for (i = 0; i < s.nr_bos; i++) {
		struct tga_bo *bo = s.bos[i].bo;

		tga_bo_placement(bo, TGA_GEM_DOMAIN_VRAM);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(dev, "submit: bo %u of %zu bytes not placed: %d\n",
				       i, bo->tbo.base.size, ret);
			goto out_unlock;
		}
	}

	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s.nr_bos; i++)
		s.bos[i].offset = tga_bo_vram_offset(s.bos[i].bo);

	/* the buffer still on display until the queued flip is not drawn */
	for (i = 0; READ_ONCE(tdev->flip_pending) && i < s.nr_bos; i++)
		if ((s.bos[i].flags & TGA_SUBMIT_BO_WRITE) &&
		    s.bos[i].bo == tdev->flip_prev_bo)
			tga_flip_wait(tdev);

	/* client stores into the buffers land before the engine reads them */
	wmb();

	s.master = drm_is_current_master(file_priv);
	ret = tga_submit_parse(&s, cmds, args->cmds_size / 4);
	tga_engine_reset_state(tdev);

	/* the engine works on while the caller prepares the next batch */
	fence = tga_fence_emit(tdev);
	if (fence) {
		for (i = 0; i < s.nr_bos; i++)
			dma_resv_add_fence(s.bos[i].bo->tbo.base.resv, fence,
					   s.bos[i].flags & TGA_SUBMIT_BO_WRITE ?
					   DMA_RESV_USAGE_WRITE :
					   DMA_RESV_USAGE_READ);
		dma_fence_put(fence);
		tga_fence_process(tdev);
	} else {
		int idle = tga_wait_idle(tdev);

		if (idle && !ret)
			ret = idle;
	}
	if (!ret && s.flip_bo)
		tga_flip_queue(tdev, s.flip_bo, s.flip_base);

out_unlock:
	drm_exec_fini(&exec);
out_engine:
	mutex_unlock(&tdev->submit_lock);
out_put:
	for (i = 0; i < s.nr_bos; i++)
		drm_gem_object_put(&s.bos[i].bo->tbo.base);
out_free:
	kvfree(s.bos);
	kvfree(ubos);
	kvfree(cmds);
	drm_dev_exit(idx);
	return ret;
}

/* ================================================================
 * Engine ownership of the display driver
 */

int tga_engine_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv)
{
	struct tga_device *tdev = to_tga(dev);
	struct drm_tga_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	switch (args->op) {
	case TGA_ENGINE_ACQUIRE:
		mutex_lock(&tdev->submit_lock);
		if (tdev->engine_owner && tdev->engine_owner != file_priv) {
			ret = -EBUSY;
		} else {
			/* the display driver expects an idle engine */
			tga_fence_wait_idle(tdev, false);
			tdev->engine_owner = file_priv;
		}
		mutex_unlock(&tdev->submit_lock);
		return ret;
	case TGA_ENGINE_RELEASE:
		if (tdev->engine_owner != file_priv)
			return -EINVAL;
		tga_engine_release(tdev, file_priv);
		return 0;
	default:
		return -EINVAL;
	}
}

void tga_engine_release(struct tga_device *tdev, struct drm_file *file_priv)
{
	mutex_lock(&tdev->submit_lock);
	if (tdev->engine_owner == file_priv) {
		tdev->engine_owner = NULL;
		/* the display driver initialised the engine for its own use */
		tdev->dead = false;
	}
	mutex_unlock(&tdev->submit_lock);
	wake_up_all(&tdev->engine_queue);
}
