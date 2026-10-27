// SPDX-License-Identifier: GPL-2.0 OR MIT
/* ffb_submit.c: validated command submission for the FFB.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_print.h>

#include "ffb_drv.h"

/* Register classes of the user visible register file */
enum {
	FFB_RC_FORBID = 0,
	FFB_RC_DATA,		/* vertex and draw trigger registers */
	FFB_RC_STATE,		/* free state, shadowed per context */
	FFB_RC_STATE2,		/* free state, FFB2 and later only */
	FFB_RC_DRAWOP,
	FFB_RC_PPC,
	FFB_RC_FBC,
	FFB_RC_CMP,
	FFB_RC_ROP,
	FFB_RC_VCLIP,
	FFB_RC_STENCIL,		/* stencil state, FFB_CAP_STENCIL only */
	FFB_RC_AFB_DATA,	/* Elite3D vertex attributes */
	FFB_RC_AFB_STATE,	/* Elite3D float and texture state */
	FFB_RC_AFB_CHECKED,	/* Elite3D float state with checked values */
};

#define RC(off, cls)	[FFB_REG_IDX(off)] = (cls)

static const u8 ffb_reg_class[FFB_NREGS] = {
	RC(FFB_REG_ALPHA, FFB_RC_DATA),
	RC(FFB_REG_RED, FFB_RC_DATA),
	RC(FFB_REG_GREEN, FFB_RC_DATA),
	RC(FFB_REG_BLUE, FFB_RC_DATA),
	RC(FFB_REG_Z, FFB_RC_DATA),
	RC(FFB_REG_Y, FFB_RC_DATA),
	RC(FFB_REG_X, FFB_RC_DATA),
	RC(FFB_REG_RYF, FFB_RC_DATA),
	RC(FFB_REG_RXF, FFB_RC_DATA),
	RC(FFB_REG_DMYF, FFB_RC_DATA),
	RC(FFB_REG_DMXF, FFB_RC_DATA),
	RC(FFB_REG_EBYI, FFB_RC_DATA),
	RC(FFB_REG_EBXI, FFB_RC_DATA),
	RC(FFB_REG_BY, FFB_RC_DATA),
	RC(FFB_REG_BX, FFB_RC_DATA),
	RC(FFB_REG_DY, FFB_RC_DATA),
	RC(FFB_REG_DX, FFB_RC_DATA),
	RC(FFB_REG_BH, FFB_RC_DATA),
	RC(FFB_REG_BW, FFB_RC_DATA),
	RC(FFB_REG_PPC, FFB_RC_PPC),
	RC(FFB_REG_FG, FFB_RC_STATE),
	RC(FFB_REG_BG, FFB_RC_STATE),
	RC(FFB_REG_CONSTY, FFB_RC_STATE),
	RC(FFB_REG_CONSTZ, FFB_RC_STATE),
	RC(FFB_REG_XCLIP, FFB_RC_STATE),
	RC(FFB_REG_DCSS, FFB_RC_STATE),
	RC(FFB_REG_VCLIPMIN, FFB_RC_VCLIP),
	RC(FFB_REG_VCLIPMAX, FFB_RC_VCLIP),
	RC(FFB_REG_VCLIPZMIN, FFB_RC_STATE),
	RC(FFB_REG_VCLIPZMAX, FFB_RC_STATE),
	RC(FFB_REG_DCSF, FFB_RC_STATE),
	RC(FFB_REG_DCSB, FFB_RC_STATE),
	RC(FFB_REG_DCZF, FFB_RC_STATE),
	RC(FFB_REG_DCZB, FFB_RC_STATE),
	RC(FFB_REG_BLENDC, FFB_RC_STATE),
	RC(FFB_REG_BLENDC1, FFB_RC_STATE),
	RC(FFB_REG_BLENDC2, FFB_RC_STATE),
	RC(FFB_REG_FBC, FFB_RC_FBC),
	RC(FFB_REG_ROP, FFB_RC_ROP),
	RC(FFB_REG_CMP, FFB_RC_CMP),
	RC(FFB_REG_MATCHC, FFB_RC_STATE),
	RC(FFB_REG_MAGNAB, FFB_RC_STATE),
	RC(FFB_REG_MAGNC, FFB_RC_STATE),
	RC(FFB_REG_PMASK, FFB_RC_STATE),
	RC(FFB_REG_YPMASK, FFB_RC_STATE),
	RC(FFB_REG_ZPMASK, FFB_RC_STATE),
	RC(FFB_REG_AUXCLIP(0), FFB_RC_STATE),
	RC(FFB_REG_AUXCLIP(0) + 4, FFB_RC_STATE),
	RC(FFB_REG_AUXCLIP(1), FFB_RC_STATE),
	RC(FFB_REG_AUXCLIP(1) + 4, FFB_RC_STATE),
	RC(FFB_REG_AUXCLIP(2), FFB_RC_STATE),
	RC(FFB_REG_AUXCLIP(2) + 4, FFB_RC_STATE),
	RC(FFB_REG_AUXCLIP(3), FFB_RC_STATE),
	RC(FFB_REG_AUXCLIP(3) + 4, FFB_RC_STATE),
	RC(FFB_REG_DRAWOP, FFB_RC_DRAWOP),
	RC(FFB_REG_LPAT, FFB_RC_STATE),
	RC(FFB_REG_FONTXY, FFB_RC_STATE),
	RC(FFB_REG_FONTW, FFB_RC_STATE),
	RC(FFB_REG_FONTINC, FFB_RC_STATE),
	RC(FFB_REG_FONT, FFB_RC_DATA),
	RC(FFB_REG_STENCIL, FFB_RC_STENCIL),
	RC(FFB_REG_STENCILCTL, FFB_RC_STENCIL),
	RC(FFB_REG_DCSS1, FFB_RC_STATE2),
	RC(FFB_REG_DCSS2, FFB_RC_STATE2),
	RC(FFB_REG_DCSS3, FFB_RC_STATE2),
	RC(FFB_REG_DCS2, FFB_RC_STATE2),
	RC(FFB_REG_DCS3, FFB_RC_STATE2),
	RC(FFB_REG_DCS4, FFB_RC_STATE2),
	RC(FFB_REG_DCD2, FFB_RC_STATE2),
	RC(FFB_REG_DCD3, FFB_RC_STATE2),
	RC(FFB_REG_DCD4, FFB_RC_STATE2),
	[FFB_REG_IDX(FFB_REG_PATTERN(0)) ...
	 FFB_REG_IDX(FFB_REG_PATTERN(31))] = FFB_RC_STATE,
	RC(FFB_REG_AFB_TPPCR, FFB_RC_AFB_STATE),
	RC(FFB_REG_AFB_TEXENV, FFB_RC_AFB_STATE),
	RC(FFB_REG_AFB_TEXFMT, FFB_RC_AFB_STATE),
	RC(FFB_REG_AFB_TEXLVL, FFB_RC_AFB_STATE),
	RC(FFB_REG_AFB_MER, FFB_RC_AFB_CHECKED),
	/* the command ports at 0x1180 and their launch aliases are excluded */
	[FFB_REG_IDX(0x1000) ... FFB_REG_IDX(0x107c)] = FFB_RC_AFB_DATA,
	RC(FFB_REG_AFB_XHR, FFB_RC_AFB_CHECKED),
	[FFB_REG_IDX(0x1084) ... FFB_REG_IDX(0x117c)] = FFB_RC_AFB_DATA,
	[FFB_REG_IDX(0x1200) ... FFB_REG_IDX(0x137c)] = FFB_RC_AFB_DATA,
	[FFB_REG_IDX(FFB_REG_AFB_FCO(0)) ...
	 FFB_REG_IDX(FFB_REG_AFB_FCO(3))] = FFB_RC_AFB_CHECKED,
	RC(FFB_REG_AFB_PRIM, FFB_RC_AFB_CHECKED),
	RC(FFB_REG_AFB_RASTER, FFB_RC_AFB_CHECKED),
	RC(FFB_REG_AFB_SHADE, FFB_RC_AFB_CHECKED),
	RC(FFB_REG_AFB_INMODE, FFB_RC_AFB_CHECKED),
	RC(FFB_REG_AFB_DLADDR, FFB_RC_AFB_STATE),
	RC(FFB_REG_AFB_DLCTL, FFB_RC_AFB_STATE),
};

#undef RC

/* Two bit fields of zero keep their previous value */
static u32 ffb_merge_fields2(u32 old, u32 val)
{
	u32 m = (val | (val >> 1)) & 0x55555555;

	m |= m << 1;
	return (old & ~m) | (val & m);
}

/* Byte fields without their edit bit (0x80) keep their previous value */
static u32 ffb_merge_edit_bytes(u32 old, u32 val)
{
	u32 m = val & 0x80808080;

	m = (m >> 7) * 0xff;
	return (old & ~m) | (val & m);
}

/* Stream routing codes: attribute word, launch 0x40, raw 0x80 */
static bool ffb_afb_fco_valid(u32 val)
{
	int i;

	for (i = 0; i < 4; i++, val >>= 8) {
		u32 code = val & 0x3f;

		if (code > 0x0c && code != 0x20)
			return false;
	}
	return true;
}

/* Elite3D float header registers, values as Sun's library writes them */
static bool ffb_afb_value_valid(u32 off, u32 val)
{
	switch (off) {
	case FFB_REG_AFB_MER:
		return !(val & ~0x33);
	case FFB_REG_AFB_XHR:
		return val <= 0xf;
	case FFB_REG_AFB_PRIM:
		return !(val & ~0x17f7f);
	case FFB_REG_AFB_RASTER:
		return !(val & ~0x070c001f);
	case FFB_REG_AFB_SHADE:
		return !(val & ~0x11800);
	case FFB_REG_AFB_INMODE:
		return val == 0x17 || val == 0x3e;
	default:
		return ffb_afb_fco_valid(val);
	}
}

static int ffb_write_user_reg(struct ffb_device *fdev, struct ffb_ctx *ctx,
			      u32 off, u32 val)
{
	u32 idx = FFB_REG_IDX(off), field, vmin, vmax;
	int ret;

	if (idx >= FFB_NREGS)
		return -EINVAL;

	switch (ffb_reg_class[idx]) {
	case FFB_RC_DATA:
		break;
	case FFB_RC_STATE2:
		if (fdev->board == FFB_BOARD_FFB1)
			return -EINVAL;
		fallthrough;
	case FFB_RC_STATE:
		ctx->regs[idx] = val;
		break;
	case FFB_RC_AFB_DATA:
		if (!ffb_afb_floats(fdev))
			return -EINVAL;
		break;
	case FFB_RC_AFB_CHECKED:
		if (!ffb_afb_value_valid(off, val))
			return -EINVAL;
		fallthrough;
	case FFB_RC_AFB_STATE:
		if (!ffb_afb_floats(fdev))
			return -EINVAL;
		ctx->regs[idx] = val;
		break;
	case FFB_RC_STENCIL:
		if (!(fdev->caps & FFB_CAP_STENCIL))
			return -EINVAL;
		if (off == FFB_REG_STENCILCTL)
			val &= ~FFB_STENCILCTL_RSVD;
		ctx->regs[idx] = val;
		break;
	case FFB_RC_DRAWOP:
		if (val > FFB_DRAWOP_RECTANGLE)
			return -EINVAL;
		ctx->regs[idx] = val;
		break;
	case FFB_RC_PPC:
		val = ffb_merge_fields2(ctx->regs[idx], val);
		/* View clip stays on, aux clips may only cut away */
		if ((val & FFB_PPC_VCE_MASK) == FFB_PPC_VCE_DISABLE ||
		    (val & FFB_PPC_ACE_MASK) == FFB_PPC_ACE_AUX_ADD ||
		    (val & FFB_PPC_FW_MASK) == FFB_PPC_FW_ENABLE)
			return -EINVAL;
		ctx->regs[idx] = val;
		break;
	case FFB_RC_FBC:
		/* WB/RB select bound views, see ffb_effective_fbc */
		field = val & FFB_FBC_WB_MASK;
		if (!field || (field & ~ctx->bind.slots))
			return -EINVAL;
		val = field | ffb_merge_fields2(ctx->regs[idx] & ~FFB_FBC_WB_MASK,
						val & ~FFB_FBC_WB_MASK);
		/* The X (WID) planes are never written */
		if ((val & FFB_FBC_XE_MASK) != FFB_FBC_XE_OFF)
			return -EINVAL;
		ctx->regs[idx] = val;
		val = ffb_effective_fbc(ctx);
		break;
	case FFB_RC_CMP:
		val = ffb_merge_edit_bytes(ctx->regs[idx], val);
		if (((val >> FFB_CMP_MATCHAB_SHIFT) & 0xff) != FFB_CMP_MATCH_EQ)
			return -EINVAL;
		ctx->regs[idx] = val;
		break;
	case FFB_RC_ROP:
		val = ffb_merge_edit_bytes(ctx->regs[idx], val & 0x00ffffff);
		ctx->regs[idx] = val;
		break;
	case FFB_RC_VCLIP:
		/* Both limits depend on each other's user value: an empty
		 * intersection with the stale other half leaves the empty marker
		 */
		ctx->regs[idx] = val;
		ffb_clip_vclip(ctx, &vmin, &vmax);
		ret = ffb_fifo_reserve(fdev, 2);
		if (ret)
			return ret;
		ffb_wreg(fdev, FFB_REG_VCLIPMIN, vmin);
		ffb_wreg(fdev, FFB_REG_VCLIPMAX, vmax);
		return 0;
	default:
		return -EINVAL;
	}

	/* The line pattern is not ordered behind queued float work */
	if (off == FFB_REG_LPAT) {
		ret = ffb_afb_drain(fdev);
		if (ret)
			return ret;
	}

	ret = ffb_fifo_reserve(fdev, 1);
	if (ret)
		return ret;
	ffb_wreg(fdev, off, val);
	return 0;
}

static int ffb_pkt_bind(struct ffb_device *fdev, struct ffb_ctx *ctx,
			struct ffb_view **views, u32 nr_views, const u32 *data)
{
	const struct drm_ffb_pkt_bind *pkt = (const void *)data;
	const u32 idx[3] = { pkt->color[0], pkt->color[1], pkt->depth };
	struct ffb_view *ref = NULL;
	struct ffb_binding b = { .unobscured = true };
	int i;

	for (i = 0; i < 3; i++) {
		struct ffb_view *v;

		if (idx[i] == FFB_NO_BO)
			continue;
		if (idx[i] >= nr_views)
			return -EINVAL;
		v = views[idx[i]];
		if (!ffb_view_valid(v))
			return -EINVAL;
		if ((i < 2) != (v->plane != FFB_PLANE_C))
			return -EINVAL;
		/* All views of one binding belong to the same window */
		if (ref && (v->wid != ref->wid || v->x != ref->x ||
			    v->y != ref->y || v->width != ref->width ||
			    v->height != ref->height))
			return -EINVAL;
		ref = v;
		if (!(v->flags & FFB_VIEW_UNOBSCURED))
			b.unobscured = false;
		b.slots |= 1U << (FFB_FBC_WB_SHIFT + i);
		b.plane[i] = v->plane;
	}

	if (ref) {
		b.wid = ref->wid;
		b.x1 = max(ref->x, 0);
		b.y1 = max(ref->y, 0);
		b.x2 = min_t(s32, ref->x + (s32)ref->width, fdev->width);
		b.y2 = min_t(s32, ref->y + (s32)ref->height, fdev->height);
	}
	ctx->bind = b;
	return ffb_apply_binding(fdev, ctx);
}

static int ffb_pkt_copy(struct ffb_device *fdev, struct ffb_ctx *ctx,
			struct ffb_view **views, u32 nr_views, const u32 *data)
{
	const struct drm_ffb_pkt_copy *pkt = (const void *)data;
	struct ffb_view *src, *dst;
	int ret;

	if (pkt->src >= nr_views || pkt->dst >= nr_views)
		return -EINVAL;
	src = views[pkt->src];
	dst = views[pkt->dst];
	if (!ffb_view_valid(src) || !ffb_view_valid(dst))
		return -EINVAL;

	ret = ffb_hw_copy(fdev, src, dst, pkt);
	if (ret)
		return ret;
	/* The copy used its own register state */
	return ffb_ctx_restore(fdev, ctx);
}

static int ffb_execute(struct ffb_device *fdev, struct ffb_ctx *ctx,
		       struct ffb_view **views, u32 nr_views,
		       const u32 *cmds, u32 ndw)
{
	const u32 *p = cmds, *end = cmds + ndw;
	u32 since_resched = 0;
	int ret = 0;

	u32 hdr = 0, n = 0, i = 0;

	while (p < end && !ret) {
		hdr = *p++;
		n = FFB_CMD_COUNT(hdr);

		if (!n || n > end - p) {
			ret = -EINVAL;
			break;
		}

		if (FFB_CMD_IS_PKT(hdr)) {
			switch (FFB_CMD_TYPE(hdr)) {
			case FFB_PKT_BIND:
				if (n != sizeof(struct drm_ffb_pkt_bind) / 4) {
					ret = -EINVAL;
					break;
				}
				ret = ffb_pkt_bind(fdev, ctx, views, nr_views, p);
				break;
			case FFB_PKT_COPY:
				if (n != sizeof(struct drm_ffb_pkt_copy) / 4) {
					ret = -EINVAL;
					break;
				}
				ret = ffb_pkt_copy(fdev, ctx, views, nr_views, p);
				break;
			case FFB_PKT_FLOAT:
				ret = ffb_afb_float_pkt(fdev, ctx, p, n);
				break;
			case FFB_PKT_STREAM:
				ret = ffb_afb_stream(fdev, p, n);
				break;
			case FFB_PKT_FILL:
				if (n != sizeof(struct drm_ffb_pkt_fill) / 4) {
					ret = -EINVAL;
					break;
				}
				ret = ffb_hw_fill(fdev, ctx, (const void *)p);
				break;
			default:
				ret = -EINVAL;
			}
		} else {
			u32 reg = FFB_CMD_REG(hdr);

			for (i = 0; i < n && !ret; i++)
				ret = ffb_write_user_reg(fdev, ctx, reg + 4 * i,
							 p[i]);
		}
		if (ret)
			break;
		p += n;

		since_resched += n + 1;
		if (since_resched >= 4096) {
			since_resched = 0;
			cond_resched();
		}
	}
	if (ret && !FFB_CMD_IS_PKT(hdr) && i)
		drm_dbg(&fdev->drm, "register 0x%x value 0x%08x rejected: %d\n",
			FFB_CMD_REG(hdr) + 4 * (i - 1), p[i - 1], ret);
	else if (ret)
		drm_dbg(&fdev->drm, "command at dword %td header 0x%08x data 0x%08x: %d\n",
			p - 1 - cmds, hdr, n && p < end ? *p : 0, ret);
	return ret;
}

/*
 * Take the FBC: wait until the X server releases its exclusive access and
 * owns the VT.  Returns with hw_lock held on success.
 */
int ffb_hw_begin(struct ffb_device *fdev, struct drm_file *file_priv)
{
	int ret;

	mutex_lock(&fdev->hw_lock);
	while ((fdev->engine_owner && fdev->engine_owner != file_priv) ||
	       !fdev->have_master) {
		mutex_unlock(&fdev->hw_lock);
		ret = wait_event_interruptible(fdev->engine_queue,
				(!fdev->engine_owner ||
				 fdev->engine_owner == file_priv) &&
				fdev->have_master);
		if (ret)
			return ret;
		mutex_lock(&fdev->hw_lock);
	}

	/* Elite3D without float microcode locks up; afbinit may load it later */
	if (fdev->afb_no_ucode) {
		fdev->afb_no_ucode = ffb_afb_ucode_missing(fdev);
		if (fdev->afb_no_ucode) {
			mutex_unlock(&fdev->hw_lock);
			return -ENODEV;
		}
	}

	/* The X server uses the FBC directly while it owns the engine */
	if (fdev->engine_owner) {
		fdev->fifo_cache = 0;
		fdev->hw_ctx = NULL;
	}
	return 0;
}

int ffb_pick_ioctl(struct drm_device *dev, void *data,
		   struct drm_file *file_priv)
{
	struct ffb_device *fdev = to_ffb_device(dev);
	struct ffb_file *ffile = file_priv->driver_priv;
	struct drm_ffb_pick *args = data;
	struct ffb_ctx *ctx;
	int ret;

	if (args->pad || !(fdev->caps & FFB_CAP_PICK) ||
	    (args->op != FFB_PICK_BEGIN && args->op != FFB_PICK_END))
		return -EINVAL;

	ret = ffb_hw_begin(fdev, file_priv);
	if (ret)
		return ret;
	ctx = xa_load(&ffile->ctxs, args->ctx_id);
	if (!ctx) {
		ret = -EINVAL;
	} else if (args->op == FFB_PICK_BEGIN) {
		ctx->pick_active = true;
		ctx->pick_hit = false;
		if (fdev->hw_ctx == ctx)
			ret = ffb_pick_resume(fdev, ctx);
	} else {
		if (fdev->pick_ctx == ctx)
			ret = ffb_pick_suspend(fdev);
		args->result = ctx->pick_hit;
		ctx->pick_active = false;
	}
	mutex_unlock(&fdev->hw_lock);
	return ret;
}

static void ffb_put_views(struct ffb_view **views, u32 n)
{
	u32 i;

	for (i = 0; i < n; i++)
		if (views[i])
			drm_gem_object_put(&views[i]->base);
	kvfree(views);
}

int ffb_submit_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv)
{
	struct ffb_device *fdev = to_ffb_device(dev);
	struct ffb_file *ffile = file_priv->driver_priv;
	struct drm_ffb_submit *args = data;
	struct ffb_view **views = NULL;
	struct ffb_ctx *ctx;
	u32 *handles = NULL, *cmds, i;
	int ret;

	if (args->flags || !args->cmds_size || args->cmds_size % 4 ||
	    args->cmds_size > FFB_CMDS_MAX ||
	    args->nr_bos > args->cmds_size / 4)
		return -EINVAL;

	cmds = vmemdup_user(u64_to_user_ptr(args->cmds), args->cmds_size);
	if (IS_ERR(cmds))
		return PTR_ERR(cmds);

	if (args->nr_bos) {
		handles = vmemdup_array_user(u64_to_user_ptr(args->bos),
					     args->nr_bos, sizeof(u32));
		if (IS_ERR(handles)) {
			ret = PTR_ERR(handles);
			handles = NULL;
			goto out;
		}
		views = kvcalloc(args->nr_bos, sizeof(*views), GFP_KERNEL);
		if (!views) {
			ret = -ENOMEM;
			goto out;
		}
		for (i = 0; i < args->nr_bos; i++) {
			views[i] = ffb_view_lookup(file_priv, handles[i]);
			if (!views[i]) {
				ret = -ENOENT;
				goto out;
			}
		}
	}

	ret = ffb_hw_begin(fdev, file_priv);
	if (ret)
		goto out;

	ctx = xa_load(&ffile->ctxs, args->ctx_id);
	if (!ctx) {
		ret = -EINVAL;
		goto out_unlock;
	}

	/* Bindings do not carry over, the views may have moved */
	memset(&ctx->bind, 0, sizeof(ctx->bind));
	if (fdev->hw_ctx != ctx)
		ret = ffb_ctx_restore(fdev, ctx);
	else
		ret = ffb_apply_binding(fdev, ctx);
	if (!ret)
		ret = ffb_execute(fdev, ctx, views, args->nr_bos, cmds,
				  args->cmds_size / 4);
	if (ret == -EINVAL)
		drm_dbg(dev, "rejected command stream\n");

out_unlock:
	mutex_unlock(&fdev->hw_lock);
out:
	if (views)
		ffb_put_views(views, args->nr_bos);
	kvfree(handles);
	kvfree(cmds);
	return ret;
}

int ffb_wait_ioctl(struct drm_device *dev, void *data,
		   struct drm_file *file_priv)
{
	struct ffb_device *fdev = to_ffb_device(dev);
	struct drm_ffb_wait *args = data;
	int ret;

	if (args->flags || args->pad)
		return -EINVAL;

	mutex_lock(&fdev->hw_lock);
	ret = ffb_wait_idle(fdev);
	mutex_unlock(&fdev->hw_lock);
	return ret;
}

int ffb_pixels_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv)
{
	struct ffb_device *fdev = to_ffb_device(dev);
	struct drm_ffb_pixels *args = data;
	struct ffb_view *view;
	int ret;

	if ((args->flags & ~FFB_PIXELS_STENCIL) || args->op > FFB_PIXELS_WRITE ||
	    ((args->flags & FFB_PIXELS_STENCIL) &&
	     (args->op != FFB_PIXELS_WRITE || !(fdev->caps & FFB_CAP_STENCIL))))
		return -EINVAL;

	view = ffb_view_lookup(file_priv, args->handle);
	if (!view)
		return -ENOENT;

	ret = ffb_hw_begin(fdev, file_priv);
	if (!ret) {
		ret = ffb_view_valid(view) ? ffb_hw_pixels(fdev, view, args) :
					     -EINVAL;
		mutex_unlock(&fdev->hw_lock);
	}
	drm_gem_object_put(&view->base);
	return ret;
}

int ffb_paint_wid_ioctl(struct drm_device *dev, void *data,
			struct drm_file *file_priv)
{
	struct ffb_device *fdev = to_ffb_device(dev);
	struct drm_ffb_paint_wid *args = data;
	struct drm_clip_rect *rects;
	int ret;

	if (args->pad || args->wid > 0xff || !args->planes ||
	    (args->planes & ~(FFB_PAINT_PLANE_A | FFB_PAINT_PLANE_B)) ||
	    ((args->planes & FFB_PAINT_PLANE_B) &&
	     !(fdev->caps & FFB_CAP_DOUBLE_BUFFER)))
		return -EINVAL;
	if (!args->nr_rects)
		return 0;
	if (args->nr_rects > FFB_CMDS_MAX / sizeof(*rects))
		return -EINVAL;

	rects = vmemdup_array_user(u64_to_user_ptr(args->rects),
				   args->nr_rects, sizeof(*rects));
	if (IS_ERR(rects))
		return PTR_ERR(rects);

	ret = ffb_hw_begin(fdev, file_priv);
	if (!ret) {
		ret = ffb_hw_paint_wid(fdev, rects, args->nr_rects, args->wid,
				       args->planes);
		mutex_unlock(&fdev->hw_lock);
	}
	kvfree(rects);
	return ret;
}

int ffb_engine_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv)
{
	struct ffb_device *fdev = to_ffb_device(dev);
	struct drm_ffb_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	switch (args->op) {
	case FFB_ENGINE_ACQUIRE:
		mutex_lock(&fdev->hw_lock);
		if (fdev->engine_owner && fdev->engine_owner != file_priv) {
			ret = -EBUSY;
		} else {
			ret = ffb_pick_suspend(fdev);
			if (!ret)
				ret = ffb_wait_idle(fdev);
			if (!ret)
				fdev->engine_owner = file_priv;
		}
		mutex_unlock(&fdev->hw_lock);
		return ret;
	case FFB_ENGINE_RELEASE:
		if (fdev->engine_owner != file_priv)
			return -EINVAL;
		ffb_engine_release(fdev, file_priv);
		return 0;
	default:
		return -EINVAL;
	}
}

void ffb_engine_release(struct ffb_device *fdev, struct drm_file *file_priv)
{
	mutex_lock(&fdev->hw_lock);
	if (fdev->engine_owner == file_priv) {
		fdev->engine_owner = NULL;
		/* The X server may have changed any register */
		fdev->hw_ctx = NULL;
		fdev->fifo_cache = 0;
	}
	mutex_unlock(&fdev->hw_lock);
	wake_up_all(&fdev->engine_queue);
}
