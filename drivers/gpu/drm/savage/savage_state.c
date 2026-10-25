/* savage_state.c -- State and drawing support for Savage
 *
 * Copyright 2004  Felix Kuehling
 * Copyright 2026 René Rebe <rene@exactco.de>
 * All Rights Reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sub license,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the
 * next paragraph) shall be included in all copies or substantial portions
 * of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 * NON-INFRINGEMENT. IN NO EVENT SHALL FELIX KUEHLING BE LIABLE FOR
 * ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF
 * CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION
 * WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */

#include <linux/bitmap.h>
#include <linux/dma-resv.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_exec.h>

#include "savage_drv.h"

#define SAVAGE_NR_REGS		(SAVAGE_REG_LAST - SAVAGE_REG_FIRST + 1)
#define R(reg)			((reg) - SAVAGE_REG_FIRST)

/* Default watermarks of the DRI driver */
#define SAVAGE_ZWATERMARK_S4_DEFAULT	0x00001818
#define SAVAGE_ZWATERMARK_S3D_DEFAULT	0x18001808
#define SAVAGE_DESTTEXWATERMARK_DEFAULT	0x4f000000

enum savage_engine {
	SAVAGE_ENGINE_NONE,
	SAVAGE_ENGINE_2D,
	SAVAGE_ENGINE_3D,
};

struct savage_submit_bo {
	struct drm_gem_object *gem;
	struct savage_bo *bo;	/* NULL for a vertex buffer */
	u32 flags;
	u32 addr;		/* engine address once validated */
	bool agp;		/* placed in AGP memory */
	bool vram_only;		/* used other than as texture */
	bool depth;		/* bound as depth buffer */
};

struct savage_tex_bind {
	bool valid;
	u32 addr;		/* with the VRAM/AGP bits */
	u64 avail;		/* bytes from the image to the buffer end */
};

struct savage_submit {
	struct savage_device *sdev;
	struct drm_file *file_priv;
	struct savage_submit_bo *bos;
	u32 nr_bos;
	bool emit;

	u32 regs[SAVAGE_NR_REGS];	/* client values */
	u32 hw[SAVAGE_NR_REGS];		/* emitted in this submission */
	DECLARE_BITMAP(hw_valid, SAVAGE_NR_REGS);
	bool tex_checked;

	bool target_valid;
	bool have_depth;
	bool flip_wait;		/* waits for the last flip to be shown */
	u32 destctrl;
	u32 zbufoff;
	u32 width, height;
	u32 clip_x1, clip_y1, clip_x2, clip_y2;	/* clamped, exclusive */

	struct savage_tex_bind tex[2];
	enum savage_engine last;
	bool planemask_set;
	u32 vertbufaddr;	/* VertBufAddr written in this submission */
	bool waited;		/* a wait was emitted, see savage_pkt_vtx_idx */
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define SAVAGE_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->sdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

/* ================================================================
 * Buffer validation
 */

static int savage_check_bo(struct savage_submit *s, u32 index, u64 offset,
			   u64 size, u32 flags, struct savage_submit_bo **psbo)
{
	struct savage_submit_bo *sbo;

	if (index >= s->nr_bos)
		return SAVAGE_REJECT(s, "bo index %u of %u", index, s->nr_bos);

	sbo = &s->bos[index];
	if (!(sbo->flags & flags))
		return SAVAGE_REJECT(s, "bo %u flags 0x%x, need 0x%x", index,
				     sbo->flags, flags);
	if (!sbo->bo)
		return SAVAGE_REJECT(s, "bo %u is a vertex buffer", index);
	if (offset + size > sbo->gem->size)
		return SAVAGE_REJECT(s, "bo %u access 0x%llx+0x%llx beyond 0x%zx",
				     index, offset, size, sbo->gem->size);

	*psbo = sbo;
	return 0;
}

/* The image a pending flip replaces may still be shown */
static void savage_check_scanout_write(struct savage_submit *s,
				       struct savage_submit_bo *sbo,
				       u64 offset, u64 size)
{
	struct savage_device *sdev = s->sdev;

	if (sdev->flip_pending && sbo->bo == sdev->reserve_bo &&
	    offset < sdev->flip_prev + sdev->flip_size &&
	    offset + size > sdev->flip_prev)
		s->flip_wait = true;
}

/* Render targets and 2D surfaces only work in video memory */
static int savage_lookup_bo(struct savage_submit *s, u32 index, u32 offset,
			    u64 size, u32 flags, u32 *addr)
{
	struct savage_submit_bo *sbo;
	int ret;

	ret = savage_check_bo(s, index, offset, size, flags, &sbo);
	if (ret)
		return ret;

	sbo->vram_only = true;
	*addr = sbo->addr + offset;
	if (flags & SAVAGE_SUBMIT_BO_WRITE)
		savage_check_scanout_write(s, sbo, offset, size);
	return 0;
}

/* Bitmap descriptor tile format of a tiled surface */
static u32 savage_bd_tile(struct savage_device *sdev, u32 cpp)
{
	if (sdev->family <= S3_SAVAGE4)
		return cpp == 2 ? SAVAGE_BD_TILE_16BPP : SAVAGE_BD_TILE_32BPP;
	return SAVAGE_BD_TILE_DEST;
}

/* A tiled surface of height rows ends at the last full tile row */
static u64 savage_tiled_size(u32 pitch, u32 height)
{
	return (u64)ALIGN(height, SAVAGE_TILE_ROWS) * pitch;
}

/* ================================================================
 * BCI emission
 */

static int savage_out(struct savage_submit *s, const u32 *val, u32 n)
{
	__le32 *p;
	int ret;
	u32 i;

	if (!s->emit)
		return 0;
	p = savage_emit_begin(s->sdev, n, &ret);
	if (!p)
		return ret;
	for (i = 0; i < n; i++)
		*p++ = cpu_to_le32(val[i]);
	savage_emit_end(s->sdev, p);
	return 0;
}

static int savage_out1(struct savage_submit *s, u32 val)
{
	return savage_out(s, &val, 1);
}

/*
 * The 2D wait ends before the last 2D writes reach video memory: 3D
 * drawing right after a blit to the same pixels was overwritten by it
 * (piglit copypixels-draw-sync, 3 of 4 runs).  No-op waits after it close
 * the window, 16 sufficed in the measurement.  3D to 2D needs no padding
 * (tools/savage-drawcopy-test.c).
 */
#define SAVAGE_2D_WRITE_NOPS	64

static int savage_switch_engine(struct savage_submit *s, enum savage_engine e)
{
	int ret = 0, i;

	if (s->last == SAVAGE_ENGINE_3D && e == SAVAGE_ENGINE_2D) {
		ret = savage_out1(s, BCI_CMD_WAIT | BCI_CMD_WAIT_3D);
	} else if (s->last == SAVAGE_ENGINE_2D && e == SAVAGE_ENGINE_3D) {
		ret = savage_out1(s, BCI_CMD_WAIT | BCI_CMD_WAIT_2D);
		for (i = 0; !ret && i < SAVAGE_2D_WRITE_NOPS; i++)
			ret = savage_out1(s, BCI_CMD_WAIT);
	}
	if (s->last != SAVAGE_ENGINE_NONE && s->last != e)
		s->waited = true;
	s->last = e;
	return ret;
}

/* ================================================================
 * 3D state
 */

static bool savage_reg_allowed(struct savage_device *sdev, u32 reg)
{
	if (savage_is_s3d(sdev))
		return (reg >= SAVAGE_REG_TEXPALADDR_S3D &&
			reg <= SAVAGE_REG_TEXCTRL_S3D) ||
		       (reg >= SAVAGE_REG_FOGTABLE_S3D &&
			reg <= SAVAGE_REG_DESTTEXRWWATERMARK_S3D);
	return reg >= SAVAGE_REG_DRAWLOCALCTRL_S4 &&
	       reg <= SAVAGE_REG_TEXBLENDCOLOR_S4;
}

/* Texture registers and DrawLocalCtrl (S4), fog control (S3D) are local */
/*
 * Bits of a register that affect rendering with the state in out: fields
 * of a disabled function (alpha test, fog, stencil, depth test) are don't
 * care, a change limited to them is not emitted.
 */
static u32 savage_reg_live(struct savage_submit *s, u32 reg, const u32 *out)
{
	if (savage_is_s3d(s->sdev)) {
		u32 draw = out[R(SAVAGE_REG_DRAWCTRL_S3D)];
		u32 zbuf = out[R(SAVAGE_REG_ZBUFCTRL_S3D)];
		u32 fog = out[R(SAVAGE_REG_FOGCTRL_S3D)];

		switch (reg) {
		case SAVAGE_REG_DRAWCTRL_S3D:
			return (draw & SAVAGE_DRAWCTRL_ALPHATEST_S3D) ? ~0u :
				~SAVAGE_DRAWCTRL_ALPHAFUNC_S3D;
		case SAVAGE_REG_ZBUFCTRL_S3D:
			return (zbuf & SAVAGE_ZBUFCTRL_ZBUFEN) ? ~0u :
				~SAVAGE_ZBUFCTRL_ZCMP;
		case SAVAGE_REG_FOGCTRL_S3D:
			return (fog & SAVAGE_FOGCTRL_FOGEN) ? ~0u :
				SAVAGE_FOGCTRL_FOGEN;
		default:
			if (reg >= SAVAGE_REG_FOGTABLE_S3D &&
			    reg < SAVAGE_REG_FOGCTRL_S3D)
				return (fog & SAVAGE_FOGCTRL_FOGEN) &&
				       !(fog & SAVAGE_FOGCTRL_VERTEX) ? ~0u : 0;
			return ~0u;
		}
	} else {
		u32 draw1 = out[R(SAVAGE_REG_DRAWCTRL1_S4)];
		u32 zbuf = out[R(SAVAGE_REG_ZBUFCTRL_S4)];
		u32 fog = out[R(SAVAGE_REG_FOGCTRL_S4)];
		u32 stencil = out[R(SAVAGE_REG_STENCILCTRL_S4)];
		u32 live;

		switch (reg) {
		case SAVAGE_REG_DRAWCTRL0_S4:
			return (draw1 & SAVAGE_DRAWCTRL1_ALPHATEST_S4) ? ~0u :
				~SAVAGE_DRAWCTRL0_ALPHAREF_S4;
		case SAVAGE_REG_DRAWCTRL1_S4:
			return (draw1 & SAVAGE_DRAWCTRL1_ALPHATEST_S4) ? ~0u :
				~SAVAGE_DRAWCTRL1_ALPHAFUNC_S4;
		case SAVAGE_REG_ZBUFCTRL_S4:
			live = ~0u;
			if (!(zbuf & SAVAGE_ZBUFCTRL_ZBUFEN))
				live &= ~SAVAGE_ZBUFCTRL_ZCMP;
			if (!(stencil & SAVAGE_STENCILCTRL_EN_S4))
				live &= ~SAVAGE_ZBUFCTRL_STENCILREF_S4;
			return live;
		case SAVAGE_REG_STENCILCTRL_S4:
			return (stencil & SAVAGE_STENCILCTRL_EN_S4) ? ~0u :
				SAVAGE_STENCILCTRL_EN_S4;
		case SAVAGE_REG_FOGCTRL_S4:
			return (fog & SAVAGE_FOGCTRL_FOGEN) ? ~0u :
				SAVAGE_FOGCTRL_FOGEN;
		default:
			if (reg >= SAVAGE_REG_FOGTABLE_S4 &&
			    reg < SAVAGE_REG_FOGCTRL_S4)
				return (fog & SAVAGE_FOGCTRL_FOGEN) &&
				       !(fog & SAVAGE_FOGCTRL_VERTEX) ? ~0u : 0;
			return ~0u;
		}
	}
}

/* Bits that need an idle 3D engine when changed, the others are local */
static u32 savage_reg_global(struct savage_submit *s, u32 reg)
{
	if (!savage_is_s3d(s->sdev))
		return reg > SAVAGE_REG_TEXDESCR_S4 ? ~0u : 0;

	if (reg <= SAVAGE_REG_TEXCTRL_S3D || reg == SAVAGE_REG_FOGCTRL_S3D)
		return 0;
	if (reg == SAVAGE_REG_DRAWCTRL_S3D)
		return SAVAGE_DRAWCTRL_S3D_GLOBAL;
	if (reg == SAVAGE_REG_ZBUFCTRL_S3D)
		return SAVAGE_ZBUFCTRL_S3D_GLOBAL;
	return ~0u;
}

static void savage_state_init(struct savage_submit *s)
{
	memset(s->regs, 0, sizeof(s->regs));
	/* The registers keep their values between submissions */
	memcpy(s->hw, s->sdev->hw_regs, sizeof(s->hw));
	bitmap_copy(s->hw_valid, s->sdev->hw_regs_valid, SAVAGE_NR_REGS);
	s->regs[R(SAVAGE_REG_DESTTEXRWWATERMARK_S4)] =
		SAVAGE_DESTTEXWATERMARK_DEFAULT;
	s->regs[R(SAVAGE_REG_ZWATERMARK_S4)] = savage_is_s3d(s->sdev) ?
		SAVAGE_ZWATERMARK_S3D_DEFAULT : SAVAGE_ZWATERMARK_S4_DEFAULT;
	s->tex_checked = false;
	s->target_valid = false;
	memset(s->tex, 0, sizeof(s->tex));
	s->last = SAVAGE_ENGINE_NONE;
	s->planemask_set = false;
	s->vertbufaddr = 0;
	/* earlier submissions end with a wait for the engine */
	s->waited = true;
}

/* Hardware values: client state with the kernel owned fields */
static void savage_state_compute(struct savage_submit *s, u32 *out)
{
	u32 x1 = 0, y1 = 0, x2 = 0, y2 = 0;

	/* Primitives are dropped while the clip rectangle is empty */
	if (s->clip_x1 < s->clip_x2 && s->clip_y1 < s->clip_y2) {
		x1 = s->clip_x1;
		y1 = s->clip_y1;
		x2 = s->clip_x2 - 1;
		y2 = s->clip_y2 - 1;
	}

	memcpy(out, s->regs, sizeof(s->regs));

	/* zbufoff and destctrl have the same position and layout */
	out[R(SAVAGE_REG_ZBUFOFF_S4)] = s->zbufoff;
	out[R(SAVAGE_REG_DESTCTRL_S4)] = s->destctrl;

	if (savage_is_s3d(s->sdev)) {
		out[R(SAVAGE_REG_TEXPALADDR_S3D)] = 0;
		out[R(SAVAGE_REG_TEXADDR_S3D)] = s->tex[0].valid ?
			s->tex[0].addr : SAVAGE_TEXADDR_VRAM;
		out[R(SAVAGE_REG_TEXDESCR_S3D)] &= ~SAVAGE_TEXDESCR_NEWPAL;
		out[R(SAVAGE_REG_DRAWCTRL_S3D)] &= ~SAVAGE_DRAWCTRL_XYOFFSET_S3D;
		out[R(SAVAGE_REG_SCSTART_S3D)] &= ~SAVAGE_SCISSOR_MASK_S3D;
		out[R(SAVAGE_REG_SCSTART_S3D)] |= x1 | (y1 << 16);
		out[R(SAVAGE_REG_SCEND_S3D)] &= ~SAVAGE_SCISSOR_MASK_S3D;
		out[R(SAVAGE_REG_SCEND_S3D)] |= x2 | (y2 << 16);
		if (!s->have_depth)
			out[R(SAVAGE_REG_ZBUFCTRL_S3D)] &=
				~SAVAGE_ZBUFCTRL_ZUPDATE_S3D;
	} else {
		out[R(SAVAGE_REG_TEXPALADDR_S4)] = 0;
		out[R(SAVAGE_REG_TEXADDR0_S4)] = s->tex[0].valid ?
			s->tex[0].addr : SAVAGE_TEXADDR_VRAM;
		out[R(SAVAGE_REG_TEXADDR1_S4)] = s->tex[1].valid ?
			s->tex[1].addr : SAVAGE_TEXADDR_VRAM;
		out[R(SAVAGE_REG_TEXDESCR_S4)] &= ~SAVAGE_TEXDESCR_NEWPAL;
		out[R(SAVAGE_REG_ZBUFCTRL_S4)] &= ~SAVAGE_ZBUFCTRL_AUTOZ_S4;
		out[R(SAVAGE_REG_DRAWCTRL0_S4)] &= ~SAVAGE_SCISSOR_MASK_S4;
		out[R(SAVAGE_REG_DRAWCTRL0_S4)] |= x1 | (y1 << 12);
		out[R(SAVAGE_REG_DRAWCTRL1_S4)] &= ~(SAVAGE_SCISSOR_MASK_S4 |
						    SAVAGE_DRAWCTRL1_XYOFFSET_S4);
		out[R(SAVAGE_REG_DRAWCTRL1_S4)] |= x2 | (y2 << 12);
		if (!s->have_depth) {
			out[R(SAVAGE_REG_DRAWLOCALCTRL_S4)] &=
				~SAVAGE_DRAWLOCAL_ZUPDATE_S4;
			out[R(SAVAGE_REG_STENCILCTRL_S4)] &=
				~SAVAGE_STENCILCTRL_EN_S4;
		}
	}
}

static bool savage_texfmt_allowed(struct savage_device *sdev, u32 fmt)
{
	switch (fmt) {
	case SAVAGE_TEXFMT_DXT1:
	case SAVAGE_TEXFMT_ARGB8888:
	case SAVAGE_TEXFMT_ARGB1555:
	case SAVAGE_TEXFMT_ARGB4444:
	case SAVAGE_TEXFMT_RGB565:
		return true;
	case SAVAGE_TEXFMT_DXT3:
	case SAVAGE_TEXFMT_DXT5:
	case SAVAGE_TEXFMT_L8:
	case SAVAGE_TEXFMT_A4L4:
	case SAVAGE_TEXFMT_I8:
	case SAVAGE_TEXFMT_A8:
		return !savage_is_s3d(sdev);
	default:
		return false;
	}
}

/* The mip map chain of an enabled unit must lie inside its buffer */
static int savage_check_texture(struct savage_submit *s, const u32 *out,
				u32 unit)
{
	u32 descr, ctrl, wl, hl, fmt, levels, l;
	bool mip;
	u64 size = 0;

	if (savage_is_s3d(s->sdev)) {
		descr = out[R(SAVAGE_REG_TEXDESCR_S3D)];
		ctrl = out[R(SAVAGE_REG_TEXCTRL_S3D)];
		if (!(ctrl & SAVAGE_TEXCTRL_TEXEN_MASK))
			return 0;
		wl = descr & 0xf;
		hl = (descr >> 8) & 0xf;
		fmt = (descr >> 16) & 0x7;
		mip = !(ctrl & SAVAGE_TEXCTRL_MIPMAP_DISABLE_S3D);
	} else {
		descr = out[R(SAVAGE_REG_TEXDESCR_S4)];
		ctrl = out[R(SAVAGE_REG_TEXCTRL0_S4) + unit];
		if (!(descr & (unit ? SAVAGE_TEXDESCR_TEX1EN_MASK :
				      SAVAGE_TEXDESCR_TEX0EN_MASK)))
			return 0;
		wl = (descr >> (unit ? 12 : 0)) & 0xf;
		hl = (descr >> (unit ? 16 : 4)) & 0xf;
		fmt = (descr >> (unit ? 20 : 8)) & 0xf;
		mip = ctrl & SAVAGE_TEXCTRL_MIPMAP_ENABLE_S4;
	}

	if (!s->tex[unit].valid)
		return SAVAGE_REJECT(s, "texture unit %u enabled without image",
				     unit);
	if (!savage_texfmt_allowed(s->sdev, fmt) || wl > SAVAGE_TEX_MAX_LOG2 ||
	    hl > SAVAGE_TEX_MAX_LOG2)
		return SAVAGE_REJECT(s, "texture unit %u format %u 2^%ux2^%u",
				     unit, fmt, wl, hl);

	levels = mip ? max(wl, hl) + 1 : 1;
	for (l = 0; l < levels; l++) {
		u32 w = max(1u, (1u << wl) >> l), h = max(1u, (1u << hl) >> l);

		size += SAVAGE_TEX_LEVEL_BOUND(fmt, w, h);
	}
	if (size > s->tex[unit].avail)
		return SAVAGE_REJECT(s, "texture unit %u needs %llu bytes, %llu left",
				     unit, size, s->tex[unit].avail);
	return 0;
}

/* Emit the registers whose hardware value changed, ahead of a primitive */
static int savage_flush_state(struct savage_submit *s)
{
	DECLARE_BITMAP(todo, SAVAGE_NR_REGS);
	DECLARE_BITMAP(cause, SAVAGE_NR_REGS);
	u32 out[SAVAGE_NR_REGS];
	bool wait = false;
	u32 i, u;
	int ret;

	savage_state_compute(s, out);

	if (!s->tex_checked) {
		for (u = 0; u < (savage_is_s3d(s->sdev) ? 1 : 2); u++) {
			ret = savage_check_texture(s, out, u);
			if (ret)
				return ret;
		}
		s->tex_checked = true;
	}

	bitmap_zero(todo, SAVAGE_NR_REGS);
	bitmap_zero(cause, SAVAGE_NR_REGS);
	for (i = 0; i < SAVAGE_NR_REGS; i++) {
		u32 reg = SAVAGE_REG_FIRST + i;
		u32 diff;

		if (!savage_reg_allowed(s->sdev, reg))
			continue;
		diff = test_bit(i, s->hw_valid) ? out[i] ^ s->hw[i] : ~0u;
		diff &= savage_reg_live(s, reg, out);
		if (!diff)
			continue;
		__set_bit(i, todo);
		if (diff & savage_reg_global(s, reg)) {
			__set_bit(i, cause);
			wait = true;
		}
	}

	/* Savage3D texture registers need to be emitted in one chunk */
	if (savage_is_s3d(s->sdev) &&
	    (test_bit(R(SAVAGE_REG_TEXADDR_S3D), todo) ||
	     test_bit(R(SAVAGE_REG_TEXDESCR_S3D), todo) ||
	     test_bit(R(SAVAGE_REG_TEXCTRL_S3D), todo)))
		for (i = SAVAGE_REG_TEXADDR_S3D; i <= SAVAGE_REG_TEXCTRL_S3D; i++)
			__set_bit(R(i), todo);

	ret = savage_switch_engine(s, SAVAGE_ENGINE_3D);
	if (ret || bitmap_empty(todo, SAVAGE_NR_REGS) || !s->emit)
		return ret;

	if (wait) {
		ret = savage_out1(s, BCI_CMD_WAIT | BCI_CMD_WAIT_3D);
		if (ret)
			return ret;
		s->waited = true;
		atomic64_inc(&s->sdev->stats.global_waits);
		for_each_set_bit(i, cause, SAVAGE_NR_REGS)
			atomic64_inc(&s->sdev->stats.wait_cause[i]);
	}
	for_each_set_bit(i, todo, SAVAGE_NR_REGS)
		atomic64_inc(&s->sdev->stats.reg_emits[i]);

	for (i = 0; i < SAVAGE_NR_REGS; ) {
		u32 start, n, buf[SAVAGE_NR_REGS + 1];

		if (!test_bit(i, todo)) {
			i++;
			continue;
		}
		start = i;
		while (i < SAVAGE_NR_REGS && test_bit(i, todo))
			i++;
		n = i - start;
		buf[0] = BCI_SET_REGISTERS(SAVAGE_REG_FIRST + start, n);
		memcpy(&buf[1], &out[start], n * 4);
		ret = savage_out(s, buf, n + 1);
		if (ret)
			return ret;
		memcpy(&s->hw[start], &out[start], n * 4);
		bitmap_set(s->hw_valid, start, n);
	}
	return 0;
}

/* ================================================================
 * Packets
 */

static int savage_pkt_state(struct savage_submit *s, const u32 *data, u32 ndw)
{
	u32 start, count, i;

	if (ndw < 2)
		return SAVAGE_REJECT(s, "state packet of %u dwords", ndw);
	start = data[0];
	count = ndw - 1;
	if (start < SAVAGE_REG_FIRST || start > SAVAGE_REG_LAST ||
	    count > SAVAGE_REG_LAST - start + 1)
		return SAVAGE_REJECT(s, "state registers 0x%x+%u", start, count);
	for (i = 0; i < count; i++) {
		if (!savage_reg_allowed(s->sdev, start + i))
			return SAVAGE_REJECT(s, "state register 0x%x", start + i);
	}

	memcpy(&s->regs[R(start)], &data[1], count * 4);
	s->tex_checked = false;
	return 0;
}

static int savage_check_tiled(struct savage_submit *s, const char *what,
			      u32 offset, u32 pitch, u32 cpp, u32 width,
			      u32 max_tiles)
{
	if ((cpp != 2 && cpp != 4) || offset % SAVAGE_TILE_SIZE ||
	    !pitch || pitch % SAVAGE_TILE_PITCH ||
	    pitch / SAVAGE_TILE_PITCH > max_tiles || (u64)width * cpp > pitch)
		return SAVAGE_REJECT(s, "%s offset 0x%x pitch %u cpp %u width %u",
				     what, offset, pitch, cpp, width);
	return 0;
}

static int savage_pkt_target(struct savage_submit *s, const u32 *data)
{
	struct drm_savage_pkt_target t;
	u32 color, depth;
	int ret;

	memcpy(&t, data, sizeof(t));

	if (!t.width || t.width > SAVAGE_MAX_COORD ||
	    !t.height || t.height > SAVAGE_MAX_COORD)
		return SAVAGE_REJECT(s, "target %ux%u", t.width, t.height);

	ret = savage_check_tiled(s, "color", t.color_offset, t.color_pitch,
				 t.color_cpp, t.width, 127);
	if (ret)
		return ret;
	ret = savage_lookup_bo(s, t.color_bo, t.color_offset,
			       savage_tiled_size(t.color_pitch, t.height),
			       SAVAGE_SUBMIT_BO_WRITE, &color);
	if (ret)
		return ret;

	s->have_depth = t.depth_bo != SAVAGE_NO_BO;
	if (s->have_depth) {
		ret = savage_check_tiled(s, "depth", t.depth_offset,
					 t.depth_pitch, t.depth_cpp, t.width, 63);
		if (ret)
			return ret;
		ret = savage_lookup_bo(s, t.depth_bo, t.depth_offset,
				       savage_tiled_size(t.depth_pitch, t.height),
				       SAVAGE_SUBMIT_BO_WRITE, &depth);
		if (ret)
			return ret;
		s->bos[t.depth_bo].depth = true;
	} else {
		/* Depth reads stay inside the color buffer, writes are off */
		if (t.color_pitch / SAVAGE_TILE_PITCH > 63)
			return SAVAGE_REJECT(s, "color pitch %u without depth",
					     t.color_pitch);
		depth = color;
		t.depth_pitch = t.color_pitch;
		t.depth_cpp = 2;
	}

	s->destctrl = (t.color_pitch / SAVAGE_TILE_PITCH) |
		      SAVAGE_DESTCTRL_RESERVED7 |
		      ((color / SAVAGE_TILE_SIZE) << 8) |
		      (t.color_cpp == 4 ? SAVAGE_DESTCTRL_8888 : 0);
	s->zbufoff = (depth / SAVAGE_TILE_SIZE) |
		     ((t.depth_pitch / SAVAGE_TILE_PITCH) << 25) |
		     (t.depth_cpp == 4 ? SAVAGE_ZBUFOFF_DEPTH24 : 0);
	s->width = t.width;
	s->height = t.height;
	s->clip_x1 = 0;
	s->clip_y1 = 0;
	s->clip_x2 = t.width;
	s->clip_y2 = t.height;
	s->target_valid = true;
	return 0;
}

static int savage_pkt_clip(struct savage_submit *s, const u32 *data)
{
	const struct drm_savage_pkt_clip *c = (const void *)data;

	if (!s->target_valid)
		return SAVAGE_REJECT(s, "clip without target");

	s->clip_x1 = min(c->x1, s->width);
	s->clip_y1 = min(c->y1, s->height);
	s->clip_x2 = min(c->x2, s->width);
	s->clip_y2 = min(c->y2, s->height);
	return 0;
}

static int savage_pkt_texture(struct savage_submit *s, const u32 *data)
{
	const struct drm_savage_pkt_texture *t = (const void *)data;
	struct savage_submit_bo *sbo;
	u32 units = savage_is_s3d(s->sdev) ? 1 : 2;
	int ret;

	if (t->unit >= units || t->pad || t->offset % SAVAGE_TILE_SIZE)
		return SAVAGE_REJECT(s, "texture unit %u offset 0x%x", t->unit,
				     t->offset);
	ret = savage_check_bo(s, t->bo, t->offset, 1, SAVAGE_SUBMIT_BO_READ,
			      &sbo);
	if (ret)
		return ret;

	s->tex[t->unit].valid = true;
	s->tex[t->unit].avail = sbo->gem->size - t->offset;
	s->tex[t->unit].addr = (sbo->addr + t->offset) |
			       (sbo->agp ? SAVAGE_TEXADDR_AGP : SAVAGE_TEXADDR_VRAM);
	s->tex_checked = false;

	/* A new address also flushes the texture cache */
	clear_bit(R(savage_is_s3d(s->sdev) ? SAVAGE_REG_TEXADDR_S3D :
		    SAVAGE_REG_TEXADDR0_S4 + t->unit), s->hw_valid);
	return 0;
}

static u32 savage_vertex_size(struct savage_device *sdev, u32 skip)
{
	return (savage_is_s3d(sdev) ? 8 : 10) - hweight8(skip);
}

/* Validates the primitive dword, returns the vertex size or 0 */
static u32 savage_check_prim(struct savage_submit *s, u32 primw, u32 n,
			     u32 *prim, u32 *skip)
{
	u32 all = savage_is_s3d(s->sdev) ? SAVAGE_SKIP_ALL_S3D :
					   SAVAGE_SKIP_ALL_S4;

	*prim = primw & 0xff;
	*skip = primw >> 8;

	if (*skip & ~all) {
		SAVAGE_REJECT(s, "skip flags 0x%x", *skip);
		return 0;
	}
	switch (*prim) {
	case SAVAGE_PRIM_TRILIST:
	case SAVAGE_PRIM_TRILIST_201:
		if (n % 3) {
			SAVAGE_REJECT(s, "%u vertices in a triangle list", n);
			return 0;
		}
		break;
	case SAVAGE_PRIM_TRISTRIP:
	case SAVAGE_PRIM_TRIFAN:
		if (n < 3) {
			SAVAGE_REJECT(s, "%u vertices in a strip or fan", n);
			return 0;
		}
		break;
	default:
		SAVAGE_REJECT(s, "primitive type %u", *prim);
		return 0;
	}
	return savage_vertex_size(s->sdev, *skip);
}

/*
 * Draw n vertices given by index (or in order without indices) in
 * commands of up to 255 vertices, the continuation flag keeps strips and
 * fans going.  TRILIST_201 rotates each triangle to (2, 0, 1).
 */
static int savage_emit_vertices(struct savage_submit *s, u32 prim, u32 skip,
				u32 vsize, const u32 *verts, const u16 *idx,
				u32 n)
{
	u32 hwprim = prim == SAVAGE_PRIM_TRILIST_201 ? SAVAGE_PRIM_TRILIST :
						       prim;
	u32 cont = 0, i = 0, j, k;
	int ret;

	while (i < n) {
		u32 count = min_t(u32, n - i, BCI_CMD_DRAW_MAX);
		__le32 *p;

		p = savage_emit_begin(s->sdev, 1 + count * vsize, &ret);
		if (!p)
			return ret;
		*p++ = cpu_to_le32(BCI_CMD_DRAW_PRIM | cont | skip |
				   (hwprim << BCI_CMD_DRAW_PRIM_SHIFT) |
				   (count << 16));
		if (!idx && prim != SAVAGE_PRIM_TRILIST_201 &&
		    !IS_ENABLED(CONFIG_CPU_BIG_ENDIAN)) {
			/* The vertices are in engine order already */
			memcpy(p, &verts[i * vsize], count * vsize * 4);
			p += count * vsize;
		} else {
			for (j = i; j < i + count; j++) {
				u32 v = j;

				if (prim == SAVAGE_PRIM_TRILIST_201)
					v = j % 3 ? j - 1 : j + 2;
				if (idx)
					v = idx[v];
				for (k = 0; k < vsize; k++)
					*p++ = cpu_to_le32(verts[v * vsize + k]);
			}
		}
		savage_emit_end(s->sdev, p);
		atomic64_inc(&s->sdev->stats.draw_cmds);
		if (!cont)
			atomic64_inc(&s->sdev->stats.draw_starts);
		i += count;
		cont = BCI_CMD_DRAW_CONT;
	}
	return 0;
}

static bool savage_clip_empty(struct savage_submit *s)
{
	return s->clip_x1 >= s->clip_x2 || s->clip_y1 >= s->clip_y2;
}

static int savage_pkt_prim(struct savage_submit *s, const u32 *data, u32 ndw)
{
	u32 prim, skip, vsize, n;
	int ret;

	if (ndw < 2)
		return SAVAGE_REJECT(s, "primitive packet of %u dwords", ndw);
	n = data[1];
	vsize = savage_check_prim(s, data[0], n, &prim, &skip);
	if (!vsize)
		return -EINVAL;
	if ((u64)n * vsize != ndw - 2)
		return SAVAGE_REJECT(s, "%u vertices of %u dwords in %u dwords",
				     n, vsize, ndw);
	if (!s->target_valid)
		return SAVAGE_REJECT(s, "primitive without target");

	ret = savage_flush_state(s);
	if (ret || !s->emit || savage_clip_empty(s))
		return ret;
	atomic64_add(n, &s->sdev->stats.prim_verts);
	return savage_emit_vertices(s, prim, skip, vsize, &data[2], NULL, n);
}

static int savage_pkt_prim_idx(struct savage_submit *s, const u32 *data,
			       u32 ndw)
{
	u32 prim, skip, vsize, nv, ni, i;
	const u16 *idx;
	int ret;

	if (ndw < 3)
		return SAVAGE_REJECT(s, "indexed packet of %u dwords", ndw);
	nv = data[1];
	ni = data[2];
	vsize = savage_check_prim(s, data[0], ni, &prim, &skip);
	if (!vsize)
		return -EINVAL;
	if ((u64)nv * vsize + DIV_ROUND_UP(ni, 2) != ndw - 3)
		return SAVAGE_REJECT(s, "%u vertices, %u indices in %u dwords",
				     nv, ni, ndw);
	if (!s->target_valid)
		return SAVAGE_REJECT(s, "primitive without target");

	idx = (const u16 *)&data[3 + nv * vsize];
	for (i = 0; !s->emit && i < ni; i++) {
		if (idx[i] >= nv)
			return SAVAGE_REJECT(s, "index %u of %u", idx[i], nv);
	}

	ret = savage_flush_state(s);
	if (ret || !s->emit || savage_clip_empty(s))
		return ret;
	atomic64_add(ni, &s->sdev->stats.prim_idx_verts);
	return savage_emit_vertices(s, prim, skip, vsize, &data[3], idx, ni);
}

/* Primitives of one vertex array, a new primitive per run */
static int savage_pkt_prim_runs(struct savage_submit *s, const u32 *data,
				u32 ndw)
{
	u32 prim, skip, vsize, nv, nr, ni, i, off;
	const u32 *runs;
	const u16 *idx;
	int ret;

	if (ndw < 4)
		return SAVAGE_REJECT(s, "run packet of %u dwords", ndw);
	nv = data[1];
	nr = data[2];
	ni = data[3];
	vsize = savage_check_prim(s, data[0] & ~0xffu, 3, &prim, &skip);
	if (!vsize)
		return -EINVAL;
	if ((u64)nv * vsize + nr + DIV_ROUND_UP(ni, 2) != ndw - 4)
		return SAVAGE_REJECT(s, "%u vertices, %u runs, %u indices in %u dwords",
				     nv, nr, ni, ndw);
	if (!s->target_valid)
		return SAVAGE_REJECT(s, "primitive without target");

	runs = &data[4 + nv * vsize];
	idx = (const u16 *)&runs[nr];
	if (!s->emit) {
		for (i = 0, off = 0; i < nr; i++) {
			u32 count = SAVAGE_RUN_COUNT(runs[i]);

			if (!savage_check_prim(s, SAVAGE_RUN_PRIM(runs[i]) |
					       (skip << 8), count, &prim, &skip) ||
			    SAVAGE_RUN_PRIM(runs[i]) == SAVAGE_PRIM_TRILIST_201)
				return SAVAGE_REJECT(s, "run 0x%x", runs[i]);
			off += count;
			if (off > ni)
				return SAVAGE_REJECT(s, "runs beyond %u indices", ni);
		}
		if (off != ni)
			return SAVAGE_REJECT(s, "runs of %u of %u indices", off, ni);
		for (i = 0; i < ni; i++) {
			if (idx[i] >= nv)
				return SAVAGE_REJECT(s, "index %u of %u", idx[i], nv);
		}
	}

	ret = savage_flush_state(s);
	if (ret || !s->emit || savage_clip_empty(s))
		return ret;

	atomic64_add(ni, &s->sdev->stats.prim_idx_verts);
	for (i = 0, off = 0; i < nr; i++) {
		u32 count = SAVAGE_RUN_COUNT(runs[i]);

		ret = savage_emit_vertices(s, SAVAGE_RUN_PRIM(runs[i]), skip,
					   vsize, &data[4], idx + off, count);
		if (ret)
			return ret;
		off += count;
	}
	return 0;
}

/*
 * Indexed primitives from a bus master vertex buffer, as the DRI1 driver
 * drew from its DMA buffers: VertBufAddr and DRAW_INDEXED_PRIM commands of
 * up to 255 indices.  On the Savage3D the first index goes into the
 * command; it locks up when a wait preceded the draw unless 63 nops follow
 * the wait.
 */
static int savage_pkt_vtx_idx(struct savage_submit *s, const u32 *data,
			      u32 ndw)
{
	struct savage_device *sdev = s->sdev;
	const bool s3d = savage_is_s3d(sdev);
	u32 prim, skip, vsize, index, offset, nv, ni, i, cont = 0;
	struct savage_submit_bo *sbo;
	bool rotate;
	const u16 *idx;
	__le32 buf[2 + 1 + BCI_CMD_DRAW_MAX / 2 + 1];
	u32 addr;
	int ret;

	if (!sdev->use_vtx_dma)
		return SAVAGE_REJECT(s, "vertex DMA disabled");
	if (ndw < 5)
		return SAVAGE_REJECT(s, "vertex buffer packet of %u dwords", ndw);
	index = data[1];
	offset = data[2];
	nv = data[3];
	ni = data[4];
	vsize = savage_check_prim(s, data[0], ni, &prim, &skip);
	if (!vsize)
		return -EINVAL;
	if (vsize != SAVAGE_VERTEX_DMA_DWORDS || (s3d && skip))
		return SAVAGE_REJECT(s, "vertex buffer skip flags 0x%x", skip);
	if (DIV_ROUND_UP(ni, 2) != ndw - 5 || offset % 32 || !nv || nv > 0x10000)
		return SAVAGE_REJECT(s, "vertex buffer offset 0x%x, %u vertices, %u indices in %u dwords",
				     offset, nv, ni, ndw);
	if (index >= s->nr_bos || s->bos[index].bo ||
	    !(s->bos[index].flags & SAVAGE_SUBMIT_BO_READ))
		return SAVAGE_REJECT(s, "bo %u is no readable vertex buffer", index);
	sbo = &s->bos[index];
	if ((u64)offset + (u64)nv * vsize * 4 > sbo->gem->size)
		return SAVAGE_REJECT(s, "%u vertices at 0x%x beyond 0x%zx", nv,
				     offset, sbo->gem->size);
	if (!s->target_valid)
		return SAVAGE_REJECT(s, "primitive without target");

	idx = (const u16 *)&data[5];
	for (i = 0; !s->emit && i < ni; i++) {
		if (idx[i] >= nv)
			return SAVAGE_REJECT(s, "index %u of %u", idx[i], nv);
	}

	ret = savage_flush_state(s);
	if (ret || !s->emit || savage_clip_empty(s))
		return ret;

	addr = sbo->addr + offset;
	if (addr != s->vertbufaddr) {
		buf[0] = cpu_to_le32(BCI_SET_REGISTERS(SAVAGE_VERTBUFADDR, 1));
		buf[1] = cpu_to_le32(addr | SAVAGE_DMA_PCI);
		ret = savage_emit_direct(sdev, buf, 2);
		if (ret)
			return ret;
		s->vertbufaddr = addr;
	}

	if (s3d && s->waited) {
		for (i = 0; i < 63; i++) {
			ret = savage_out1(s, BCI_CMD_WAIT);
			if (ret)
				return ret;
		}
	}
	s->waited = false;
	atomic64_inc(&sdev->stats.vtx_draws);

	rotate = prim == SAVAGE_PRIM_TRILIST_201;
	if (rotate)
		prim = SAVAGE_PRIM_TRILIST;

	for (i = 0; i < ni; ) {
		u32 count = min_t(u32, ni - i, BCI_CMD_DRAW_MAX);
		u32 n = 0, j, v[2], k = 0;
		u32 cmd = BCI_CMD_DRAW_INDEXED_PRIM | cont | (count << 16) |
			  (prim << BCI_CMD_DRAW_PRIM_SHIFT);

		for (j = i; j < i + count; j++) {
			u32 src = j;

			/* TRILIST_201 rotates each triangle to (2, 0, 1) */
			if (rotate)
				src = j % 3 ? j - 1 : j + 2;
			if (s3d && j == i) {
				cmd |= idx[src];
				buf[n++] = cpu_to_le32(cmd);
				continue;
			}
			if (j == i)
				buf[n++] = cpu_to_le32(cmd | skip);
			v[k++] = idx[src];
			if (k == 2) {
				buf[n++] = cpu_to_le32(v[0] | (v[1] << 16));
				k = 0;
			}
		}
		if (k)
			buf[n++] = cpu_to_le32(v[0]);

		ret = savage_emit_direct(sdev, buf, n);
		if (ret)
			return ret;
		i += count;
		cont = BCI_CMD_DRAW_CONT;
	}
	return 0;
}

/* Scanout switch inside the display driver's reservation, as the DRI1
 * driver flipped from the BCI: primary stream address 0 and PageFlip.
 */
static int savage_pkt_flip(struct savage_submit *s, const u32 *data)
{
	const struct drm_savage_pkt_flip *f = (const void *)data;
	struct savage_device *sdev = s->sdev;
	struct savage_submit_bo *sbo;
	__le32 buf[4];
	bool latch;
	int ret;

	if (!sdev->can_flip || sdev->reserve_owner != s->file_priv ||
	    !sdev->reserve_bo)
		return SAVAGE_REJECT(s, "flip without the scanout reservation");
	if (f->offset % SAVAGE_TILE_SIZE || !f->pitch ||
	    f->pitch % SAVAGE_TILE_PITCH || !f->height ||
	    f->height > SAVAGE_2D_MAX_COORD)
		return SAVAGE_REJECT(s, "flip offset 0x%x pitch %u height %u",
				     f->offset, f->pitch, f->height);
	ret = savage_check_bo(s, f->bo, f->offset,
			      savage_tiled_size(f->pitch, f->height),
			      SAVAGE_SUBMIT_BO_READ, &sbo);
	if (ret)
		return ret;
	if (sbo->bo != sdev->reserve_bo)
		return SAVAGE_REJECT(s, "flip of bo %u, not the reservation",
				     f->bo);
	sbo->vram_only = true;
	/* One flip per vertical retrace */
	s->flip_wait = true;
	if (!s->emit)
		return 0;

	/*
	 * With CR66_4 clear the CRTC loads the address at every retrace, the
	 * PageFlip command is not needed and would hold the engine until the
	 * retrace; writes into the replaced image wait for it instead.
	 */
	latch = !(savage_crtc_read(sdev, 0x66) & 0x10);

	/* The image is complete before it is shown */
	buf[0] = cpu_to_le32(BCI_CMD_WAIT | BCI_CMD_WAIT_2D | BCI_CMD_WAIT_3D);
	buf[1] = cpu_to_le32(BCI_SET_REGISTERS(SAVAGE_PRI_STREAM_FBADDR0, 1));
	buf[2] = cpu_to_le32((sbo->addr + f->offset) | SAVAGE_PSTREAM_VSYNC_OFF);
	buf[3] = cpu_to_le32(BCI_CMD_PAGE_FLIP);
	s->waited = true;
	ret = savage_emit_direct(sdev, buf, latch ? 3 : 4);
	if (ret)
		return ret;

	atomic64_inc(&sdev->stats.flips);
	sdev->flip_prev = sdev->flip_cur;
	sdev->flip_cur = f->offset;
	sdev->flip_size = savage_tiled_size(f->pitch, f->height);
	sdev->flip_seq = sdev->seq_queued + 1;
	sdev->flip_pending = latch;
	return 0;
}

/* A 2D surface rectangle, returns the engine address and descriptor */
static int savage_check_surface(struct savage_submit *s, u32 index,
				u32 offset, u32 pitch, u32 cpp, u32 tiled,
				u32 x, u32 y, u32 w, u32 h, u32 flags,
				u32 *addr, u32 *bd)
{
	u64 size;
	int ret;

	if (!w || !h || (u64)x + w > SAVAGE_2D_MAX_COORD ||
	    (u64)y + h > SAVAGE_2D_MAX_COORD || tiled > 1 ||
	    (cpp != 1 && cpp != 2 && cpp != 4) || (tiled && cpp == 1) ||
	    !pitch || pitch % cpp || (u64)(x + w) * cpp > pitch ||
	    pitch / cpp > SAVAGE_2D_MAX_COORD * 4)
		return SAVAGE_REJECT(s, "surface %u,%u %ux%u pitch %u cpp %u",
				     x, y, w, h, pitch, cpp);

	if (tiled) {
		if (offset % SAVAGE_TILE_SIZE || pitch % SAVAGE_TILE_PITCH)
			return SAVAGE_REJECT(s, "tiled surface offset 0x%x pitch %u",
					     offset, pitch);
		size = savage_tiled_size(pitch, y + h);
	} else {
		if (offset % 16 || pitch % 32)
			return SAVAGE_REJECT(s, "linear surface offset 0x%x pitch %u",
					     offset, pitch);
		size = (u64)(y + h - 1) * pitch + (u64)(x + w) * cpp;
	}

	ret = savage_lookup_bo(s, index, offset, size, flags, addr);
	if (ret)
		return ret;

	*bd = (pitch / cpp) | ((cpp * 8) << SAVAGE_BD_BPP_SHIFT) |
	      SAVAGE_BD_BW_DISABLE |
	      ((tiled ? savage_bd_tile(s->sdev, cpp) : SAVAGE_BD_TILE_LINEAR) <<
	       SAVAGE_BD_TILE_SHIFT);
	return 0;
}

static int savage_begin_2d(struct savage_submit *s)
{
	u32 buf[2];
	int ret;

	ret = savage_switch_engine(s, SAVAGE_ENGINE_2D);
	if (ret || s->planemask_set)
		return ret;

	/* The display driver leaves its own plane mask */
	buf[0] = BCI_SET_REGISTERS(SAVAGE_BITPLANEWTMASK, 1);
	buf[1] = ~0u;
	s->planemask_set = true;
	return savage_out(s, buf, 2);
}

static int savage_pkt_fill(struct savage_submit *s, const u32 *data)
{
	struct drm_savage_pkt_fill f;
	u32 addr, bd, buf[10], n = 0, cmd;
	int ret;

	memcpy(&f, data, sizeof(f));

	ret = savage_check_surface(s, f.bo, f.offset, f.pitch, f.cpp, f.tiled,
				   f.x, f.y, f.width, f.height,
				   SAVAGE_SUBMIT_BO_WRITE, &addr, &bd);
	if (ret || !s->emit)
		return ret;

	ret = savage_begin_2d(s);
	if (ret)
		return ret;

	cmd = BCI_CMD_RECT | BCI_CMD_RECT_XP | BCI_CMD_RECT_YP |
	      BCI_CMD_SEND_COLOR | BCI_CMD_DEST_PBD_NEW | BCI_CMD_SRC_SOLID;
	BCI_CMD_SET_ROP(cmd, 0xCC);

	if (f.mask != ~0u) {
		buf[n++] = BCI_SET_REGISTERS(SAVAGE_BITPLANEWTMASK, 1);
		buf[n++] = f.mask;
	}
	buf[n++] = cmd;
	buf[n++] = addr;
	buf[n++] = bd;
	buf[n++] = f.color;
	buf[n++] = BCI_X_Y(f.x, f.y);
	buf[n++] = BCI_W_H(f.width, f.height);
	if (f.mask != ~0u) {
		buf[n++] = BCI_SET_REGISTERS(SAVAGE_BITPLANEWTMASK, 1);
		buf[n++] = ~0u;
	}
	atomic64_inc(&s->sdev->stats.fills);
	return savage_out(s, buf, n);
}

static int savage_pkt_blit(struct savage_submit *s, const u32 *data)
{
	struct drm_savage_pkt_blit b;
	u32 src, dst, sbd, dbd, cmd, buf[10];
	u32 sx, sy, dx, dy;
	int ret;

	memcpy(&b, data, sizeof(b));

	ret = savage_check_surface(s, b.src_bo, b.src_offset, b.src_pitch,
				   b.cpp, b.src_tiled, b.src_x, b.src_y,
				   b.width, b.height, SAVAGE_SUBMIT_BO_READ,
				   &src, &sbd);
	if (ret)
		return ret;
	ret = savage_check_surface(s, b.dst_bo, b.dst_offset, b.dst_pitch,
				   b.cpp, b.dst_tiled, b.dst_x, b.dst_y,
				   b.width, b.height, SAVAGE_SUBMIT_BO_WRITE,
				   &dst, &dbd);
	if (ret || !s->emit)
		return ret;

	ret = savage_begin_2d(s);
	if (ret)
		return ret;

	cmd = BCI_CMD_RECT | BCI_CMD_DEST_PBD | BCI_CMD_SRC_SBD_COLOR;
	BCI_CMD_SET_ROP(cmd, 0xCC);

	sx = b.src_x;
	sy = b.src_y;
	dx = b.dst_x;
	dy = b.dst_y;

	/* Overlapping copies inside one surface run against the move */
	if (src == dst && sbd == dbd) {
		if (sy >= dy)
			cmd |= BCI_CMD_RECT_YP;
		if (sy != dy || sx >= dx)
			cmd |= BCI_CMD_RECT_XP;
	} else {
		cmd |= BCI_CMD_RECT_XP | BCI_CMD_RECT_YP;
	}

	/* The X driver's convention: negative directions start at the end */
	if (!(cmd & BCI_CMD_RECT_XP)) {
		sx += b.width - 1;
		dx += b.width - 1;
	}
	if (!(cmd & BCI_CMD_RECT_YP)) {
		sy += b.height - 1;
		dy += b.height - 1;
	}

	buf[0] = BCI_SET_REGISTERS(SAVAGE_SBD_1, 2);
	buf[1] = src;
	buf[2] = sbd;
	buf[3] = BCI_SET_REGISTERS(SAVAGE_PBD_1, 2);
	buf[4] = dst;
	buf[5] = dbd;
	buf[6] = cmd;
	buf[7] = BCI_X_Y(sx, sy);
	buf[8] = BCI_X_Y(dx, dy);
	buf[9] = BCI_W_H(b.width, b.height);
	atomic64_inc(&s->sdev->stats.blits);
	return savage_out(s, buf, 10);
}

static const u32 savage_pkt_size[] = {
	[SAVAGE_PKT_TARGET] = sizeof(struct drm_savage_pkt_target) / 4,
	[SAVAGE_PKT_CLIP] = sizeof(struct drm_savage_pkt_clip) / 4,
	[SAVAGE_PKT_TEXTURE] = sizeof(struct drm_savage_pkt_texture) / 4,
	[SAVAGE_PKT_FILL] = sizeof(struct drm_savage_pkt_fill) / 4,
	[SAVAGE_PKT_BLIT] = sizeof(struct drm_savage_pkt_blit) / 4,
	[SAVAGE_PKT_FLIP] = sizeof(struct drm_savage_pkt_flip) / 4,
};

static int savage_submit_parse(struct savage_submit *s, const u32 *cmds, u32 ndw)
{
	u32 pos = 0;
	int ret;

	savage_state_init(s);

	while (pos < ndw) {
		u32 hdr = cmds[pos++];
		u32 type = SAVAGE_PKT_TYPE(hdr);
		u32 len = SAVAGE_PKT_NDW(hdr);
		const u32 *data = &cmds[pos];

		if (len > ndw - pos)
			return SAVAGE_REJECT(s, "packet 0x%x at %u overruns %u dwords",
					     hdr, pos - 1, ndw);
		if (type != SAVAGE_PKT_STATE && type != SAVAGE_PKT_PRIM &&
		    type != SAVAGE_PKT_PRIM_IDX && type != SAVAGE_PKT_VTX_IDX &&
		    type != SAVAGE_PKT_PRIM_RUNS &&
		    (type >= ARRAY_SIZE(savage_pkt_size) ||
		     !savage_pkt_size[type] || len != savage_pkt_size[type]))
			return SAVAGE_REJECT(s, "packet 0x%x at %u", hdr, pos - 1);

		switch (type) {
		case SAVAGE_PKT_STATE:
			ret = savage_pkt_state(s, data, len);
			break;
		case SAVAGE_PKT_TARGET:
			ret = savage_pkt_target(s, data);
			break;
		case SAVAGE_PKT_CLIP:
			ret = savage_pkt_clip(s, data);
			break;
		case SAVAGE_PKT_TEXTURE:
			ret = savage_pkt_texture(s, data);
			break;
		case SAVAGE_PKT_PRIM:
			ret = savage_pkt_prim(s, data, len);
			break;
		case SAVAGE_PKT_PRIM_IDX:
			ret = savage_pkt_prim_idx(s, data, len);
			break;
		case SAVAGE_PKT_VTX_IDX:
			ret = savage_pkt_vtx_idx(s, data, len);
			break;
		case SAVAGE_PKT_PRIM_RUNS:
			ret = savage_pkt_prim_runs(s, data, len);
			break;
		case SAVAGE_PKT_FLIP:
			ret = savage_pkt_flip(s, data);
			break;
		case SAVAGE_PKT_FILL:
			ret = savage_pkt_fill(s, data);
			break;
		case SAVAGE_PKT_BLIT:
			ret = savage_pkt_blit(s, data);
			break;
		default:
			ret = -EINVAL;
		}
		if (ret)
			return ret;
		pos += len;
	}
	return 0;
}

/* ================================================================
 * Submission
 */

/* Scratch flags of the object, combining the uses of listed duplicates */
static u32 *savage_submit_flags(struct savage_submit_bo *sbo)
{
	return sbo->bo ? &sbo->bo->submit_flags :
			 &to_savage_vbo(sbo->gem)->submit_flags;
}

static int savage_engine_wait(struct savage_device *sdev,
			      struct drm_file *file_priv)
{
	int ret;

	for (;;) {
		ret = wait_event_interruptible(sdev->engine_queue,
				!sdev->engine_owner ||
				sdev->engine_owner == file_priv);
		if (ret)
			return ret;

		mutex_lock(&sdev->submit_lock);
		if (!sdev->engine_owner || sdev->engine_owner == file_priv)
			return 0;
		mutex_unlock(&sdev->submit_lock);
	}
}

int savage_submit_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct savage_device *sdev = to_savage_device(dev);
	struct drm_savage_submit *args = data;
	struct drm_savage_submit_bo *ubos = NULL;
	struct savage_submit *s;
	struct dma_fence *fence;
	struct drm_exec exec;
	ktime_t t0 = ktime_get(), tv;
	u64 seq_start;
	u32 *cmds = NULL;
	u32 i;
	int ret;

	s = kzalloc_obj(*s);
	if (!s)
		return -ENOMEM;
	s->sdev = sdev;
	s->file_priv = file_priv;

	if (args->flags || args->pad || !args->cmds_size ||
	    args->cmds_size % 4 || args->cmds_size > SAVAGE_MAX_SUBMIT_SIZE ||
	    args->nr_bos > SAVAGE_MAX_SUBMIT_BOS) {
		ret = SAVAGE_REJECT(s, "flags 0x%x, %u bytes, %u bos",
				    args->flags, args->cmds_size, args->nr_bos);
		goto out_free;
	}

	cmds = kvmalloc(args->cmds_size, GFP_KERNEL);
	ubos = kvmalloc_array(args->nr_bos, sizeof(*ubos), GFP_KERNEL);
	s->bos = kvcalloc(args->nr_bos, sizeof(*s->bos), GFP_KERNEL);
	if (!cmds || (args->nr_bos && (!ubos || !s->bos))) {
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
		    ubos[i].flags & ~(SAVAGE_SUBMIT_BO_READ | SAVAGE_SUBMIT_BO_WRITE)) {
			ret = SAVAGE_REJECT(s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s->bos[s->nr_bos].gem = gem;
		s->bos[s->nr_bos].flags = ubos[i].flags;
		if (!savage_gem_is_vbo(gem))
			s->bos[s->nr_bos].bo = to_savage_bo(gem);
		s->nr_bos++;
		if (savage_gem_is_vbo(gem)) {
			/* The engine only reads vertex buffers */
			if (ubos[i].flags & SAVAGE_SUBMIT_BO_WRITE) {
				ret = SAVAGE_REJECT(s, "bo %u vertex buffer written", i);
				goto out_put;
			}
		} else if (to_savage_bo(gem)->domain != SAVAGE_GEM_DOMAIN_VRAM) {
			ret = SAVAGE_REJECT(s, "bo %u is a system memory bo", i);
			goto out_put;
		}
	}

	ret = savage_engine_wait(sdev, file_priv);
	if (ret)
		goto out_put;

	drm_exec_init(&exec, DRM_EXEC_INTERRUPTIBLE_WAIT |
		      DRM_EXEC_IGNORE_DUPLICATES, s->nr_bos);
	drm_exec_until_all_locked(&exec) {
		for (i = 0; i < s->nr_bos; i++) {
			ret = drm_exec_prepare_obj(&exec, s->bos[i].gem, 1);
			drm_exec_retry_on_contention(&exec);
			if (ret)
				goto out_unlock;
		}
	}

	/* Validate the whole stream before anything reaches the engine, this
	 * also finds the buffers used only as textures
	 */
	ret = savage_submit_parse(s, cmds, args->cmds_size / 4);
	if (ret)
		goto out_unlock;

	/* Any non texture use of a buffer listed twice keeps it in VRAM */
	for (i = 0; i < s->nr_bos; i++)
		if (s->bos[i].bo)
			s->bos[i].bo->submit_vram_only = false;
	for (i = 0; i < s->nr_bos; i++)
		if (s->bos[i].bo)
			s->bos[i].bo->submit_vram_only |= s->bos[i].vram_only;
	for (i = 0; i < s->nr_bos; i++)
		if (s->bos[i].bo)
			s->bos[i].vram_only = s->bos[i].bo->submit_vram_only;

	tv = ktime_get();
	for (i = 0; i < s->nr_bos; i++) {
		struct savage_bo *bo = s->bos[i].bo;

		if (!bo)
			continue;
		if (s->bos[i].vram_only)
			savage_bo_placement(bo, SAVAGE_GEM_DOMAIN_VRAM);
		else
			savage_bo_placement_texture(bo);
		/* Depth at the other end of video memory than the color
		 * buffers: fewer SDRAM page misses between Z and color */
		if (s->bos[i].depth)
			bo->places[0].flags |= TTM_PL_FLAG_TOPDOWN;
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(dev, "submit: bo %u of %zu bytes not placed: %d\n",
				       i, bo->tbo.base.size, ret);
			goto out_unlock;
		}
	}

	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), tv)), &sdev->stats.validate_ns);

	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s->nr_bos; i++) {
		if (!s->bos[i].bo) {
			s->bos[i].addr = to_savage_vbo(s->bos[i].gem)->dma.dma_addr;
			continue;
		}
		s->bos[i].agp = savage_bo_in_agp(s->bos[i].bo);
		s->bos[i].addr = savage_bo_addr(sdev, s->bos[i].bo);
	}

	if (s->flip_wait)
		savage_flip_wait(sdev);

	seq_start = sdev->seq_queued;
	s->emit = true;
	ret = savage_submit_parse(s, cmds, args->cmds_size / 4);
	if (!ret) {
		memcpy(sdev->hw_regs, s->hw, sizeof(s->hw));
		bitmap_copy(sdev->hw_regs_valid, s->hw_valid, SAVAGE_NR_REGS);
	} else {
		bitmap_zero(sdev->hw_regs_valid, SAVAGE_NR_REGS);
	}
	if (!ret)
		ret = savage_kick(sdev, true);
	if (ret)
		sdev->tail = 0;

	/* Batches queued before a failure still reference the buffers */
	if (sdev->seq_queued != seq_start) {
		fence = savage_fence_create(sdev, sdev->seq_queued);
		if (!fence) {
			savage_wait_idle_locked(sdev);
		} else {
			/* One fence per object: a listed duplicate has only
			 * one reserved slot, its uses are combined
			 */
			for (i = 0; i < s->nr_bos; i++)
				*savage_submit_flags(&s->bos[i]) = 0;
			for (i = 0; i < s->nr_bos; i++)
				*savage_submit_flags(&s->bos[i]) |= s->bos[i].flags;
			for (i = 0; i < s->nr_bos; i++) {
				u32 *flags = savage_submit_flags(&s->bos[i]);

				if (!*flags)
					continue;
				dma_resv_add_fence(s->bos[i].gem->resv, fence,
						   (*flags & SAVAGE_SUBMIT_BO_WRITE) ?
						   DMA_RESV_USAGE_WRITE :
						   DMA_RESV_USAGE_READ);
				*flags = 0;
			}
			dma_fence_put(fence);
		}
	}

out_unlock:
	drm_exec_fini(&exec);
	mutex_unlock(&sdev->submit_lock);
	atomic64_inc(&sdev->stats.submits);
	atomic64_add(args->cmds_size, &sdev->stats.cmd_bytes);
	atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)), &sdev->stats.submit_ns);
out_put:
	for (i = 0; i < s->nr_bos; i++)
		drm_gem_object_put(s->bos[i].gem);
out_free:
	kvfree(s->bos);
	kvfree(ubos);
	kvfree(cmds);
	kfree(s);
	return ret;
}

/* ================================================================
 * Engine ownership of the display driver
 */

int savage_engine_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct savage_device *sdev = to_savage_device(dev);
	struct drm_savage_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	switch (args->op) {
	case SAVAGE_ENGINE_ACQUIRE:
		mutex_lock(&sdev->submit_lock);
		if (sdev->engine_owner && sdev->engine_owner != file_priv) {
			ret = -EBUSY;
		} else {
			ktime_t t0 = ktime_get();

			ret = savage_wait_idle_locked(sdev);
			if (!ret)
				sdev->engine_owner = file_priv;
			atomic64_inc(&sdev->stats.engine_acquires);
			atomic64_add(ktime_to_ns(ktime_sub(ktime_get(), t0)),
				     &sdev->stats.acquire_wait_ns);
		}
		mutex_unlock(&sdev->submit_lock);
		return ret;
	case SAVAGE_ENGINE_RELEASE:
		if (sdev->engine_owner != file_priv)
			return -EINVAL;
		savage_engine_release(sdev, file_priv);
		return 0;
	default:
		return -EINVAL;
	}
}

void savage_engine_release(struct savage_device *sdev,
			   struct drm_file *file_priv)
{
	mutex_lock(&sdev->submit_lock);
	if (sdev->engine_owner == file_priv) {
		sdev->engine_owner = NULL;
		/* The display driver may have reset the engine */
		bitmap_zero(sdev->hw_regs_valid,
			    SAVAGE_REG_LAST - SAVAGE_REG_FIRST + 1);
		/* The display driver may have set up the BCI and used tags */
		savage_bci_setup(sdev);
		sdev->tag_resync = true;
	}
	mutex_unlock(&sdev->submit_lock);
	wake_up_all(&sdev->engine_queue);
}
