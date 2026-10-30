// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Validated command submission of the Trident 3DImage render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Follows the s3virge driver: the packet stream is copied from user memory,
 * every buffer access is checked against its buffer object and only then
 * translated into engine register writes (trident_encode.c).  The engine has
 * no command DMA, the writes go through the MMIO command FIFO and the
 * submission waits for the engine, so no fences are needed.
 */

#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_auth.h>
#include <drm/drm_drv.h>
#include <drm/drm_exec.h>

#include "trident_drv.h"
#include "trident_encode.h"

#define TRIDENT_FIFO_TIMEOUT_US		100000
#define TRIDENT_IDLE_TIMEOUT_US		1000000

struct trident_submit_bo {
	struct trident_bo *bo;
	u32 flags;
	u32 offset;		/* VRAM address once validated */
};

struct trident_submit {
	struct tr_enc enc;	/* first, see trident_enc_out() */
	struct trident_device *tdev;
	struct trident_submit_bo *bos;
	u32 nr_bos;
	bool emit;
	int err;		/* first engine error while emitting */
	u32 fifo_writes;	/* since the last FIFO room check */

	struct tr_enc_state st;
	bool ctx_valid;
	bool st_dirty;		/* 3D state lost to a 2D operation */
	bool batch;		/* triangles sent since the last list end */
	bool key_on;		/* texture key enabled in the engine */
	bool master;		/* may flip */
	struct trident_bo *flip_bo;	/* flipped to by this submission */
	bool pixel_on;		/* 3D left its C8 word in the engine */
	bool strip_ready;	/* a two pass draw left what the next one needs */
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define TR_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->tdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

/* ================================================================
 * Engine access
 */

/*
 * Engine status waits spin first, as the vendor HAL does: with a periodic
 * tick every sleep of a sleeping poll lasts a whole tick (3.3 ms at 300 Hz).
 * Waits longer than TRIDENT_SPIN_US (large fills) sleep.
 */
#define TRIDENT_SPIN_US			5000

int trident_wait_status(struct trident_device *tdev, u32 reg, u32 mask,
			u32 want, u32 timeout_us, u32 *status)
{
	if (!readl_poll_timeout_atomic(tdev->mmio + reg, *status,
				       (*status & mask) == want, 1,
				       TRIDENT_SPIN_US))
		return 0;
	return readl_poll_timeout(tdev->mmio + reg, *status,
				  (*status & mask) == want, 100, timeout_us);
}

/*
 * The room bit stands for 8 writes: the vendor HAL checks it before every
 * 8th engine write (counter 0xB0108964, on by default via 0xB0108960).
 */
#define TRIDENT_FIFO_BURST		8

void trident_enc_out(struct tr_enc *e, u32 reg, u32 val)
{
	struct trident_submit *s = container_of(e, struct trident_submit, enc);
	struct trident_device *tdev = s->tdev;
	const u32 room = tdev->chip == TRIDENT_DEV_IMAGE975 ? TGE_STATUS_FIFO : 0;
	u32 status;

	if (s->err)
		return;
	if (tdev->cmd.cpu) {
		s->err = trident_cmd_out(tdev, reg, val);
		return;
	}
	if (s->fifo_writes >= TRIDENT_FIFO_BURST) {
		if (trident_wait_status(tdev, TGE_STATUS, TGE_STATUS_FIFO, room,
					TRIDENT_FIFO_TIMEOUT_US, &status)) {
			s->err = -EIO;
			return;
		}
		s->fifo_writes = 0;
	}
	s->fifo_writes++;
	TR_WRITE(reg, val);
}

/*
 * Idle reads can be transient: before CPU accesses to video memory the
 * vendor HAL waits for the busy bits to clear six times in a row
 * (TRID_D3D.dll 0xB00C5B4F, texel conversion).  Called with submit_lock held.
 */
#define TRIDENT_IDLE_CONFIRM		6

int trident_wait_idle_locked(struct trident_device *tdev)
{
	u32 status;
	int i;

	if (tdev->dead)
		return -EIO;
	for (i = 0; i < TRIDENT_IDLE_CONFIRM; i++) {
		if (trident_wait_status(tdev, TGE_STATUS, TGE_STATUS_BUSY_MASK, 0,
					TRIDENT_IDLE_TIMEOUT_US, &status)) {
			drm_err(&tdev->drm, "engine lockup (status 0x%08x)\n",
				status);
			tdev->dead = true;
			return -EIO;
		}
	}
	return 0;
}

/*
 * A queued flip is done once the engine executed it and the display start
 * latched at the retrace (0x2164 bit 21 clear, as the vendor's flip status
 * reads it).  Called with submit_lock held.
 */
#define TRIDENT_FLIP_TIMEOUT_US		100000

void trident_flip_wait_locked(struct trident_device *tdev)
{
	u32 status;

	if (!trident_fence_wait_idle(tdev, false) &&
	    trident_wait_status(tdev, TGE_STATUS, TGE_STATUS_FLIP, 0,
				TRIDENT_FLIP_TIMEOUT_US, &status))
		drm_warn_once(&tdev->drm, "flip did not latch (status 0x%08x)\n",
			      status);
	tdev->flip_pending = false;
}

/* ================================================================
 * Buffer validation
 */

static int tr_lookup_bo(struct trident_submit *s, u32 index, u32 offset,
			u64 size, u32 flags, u32 *addr)
{
	struct trident_submit_bo *sbo;

	if (index >= s->nr_bos)
		return TR_REJECT(s, "bo index %u of %u", index, s->nr_bos);

	sbo = &s->bos[index];
	if ((sbo->flags & flags) != flags)
		return TR_REJECT(s, "bo %u flags 0x%x, need 0x%x", index,
				 sbo->flags, flags);
	if ((u64)offset + size > sbo->bo->tbo.base.size)
		return TR_REJECT(s, "bo %u access 0x%x+0x%llx beyond 0x%zx",
				 index, offset, size, sbo->bo->tbo.base.size);

	*addr = sbo->offset + offset;
	return 0;
}

static bool tr_cpp_ok(u32 cpp)
{
	return cpp == 1 || cpp == 2 || cpp == 4;
}

/* Surface with a pixel pitch the engine takes, covering w x h at x, y */
static int tr_check_rect(struct trident_submit *s, u32 index, u32 offset,
			 u32 pitch, u32 cpp, u32 x, u32 y, u32 w, u32 h,
			 u32 flags, u32 *addr)
{
	if (!tr_cpp_ok(cpp) || !w || !h || (u64)x + w > TRIDENT_MAX_COORD ||
	    (u64)y + h > TRIDENT_MAX_COORD)
		return TR_REJECT(s, "rect %u,%u %ux%u cpp %u", x, y, w, h, cpp);
	/* the engine drops the low 3 bits of the pixel pitch (a 500 pixel
	 * pitch draws as 496, measured on a 9750) */
	if (offset % 8 || !pitch || pitch % cpp || (pitch / cpp) % 8 ||
	    pitch / cpp > TRIDENT_MAX_PITCH_PX || (u64)(x + w) * cpp > pitch)
		return TR_REJECT(s, "surface offset 0x%x pitch %u cpp %u", offset,
				 pitch, cpp);
	return tr_lookup_bo(s, index, offset,
			    (u64)(y + h - 1) * pitch + (u64)(x + w) * cpp, flags,
			    addr);
}

/* ================================================================
 * Packets
 */

static void tr_batch_close(struct trident_submit *s)
{
	if (s->batch) {
		tr_enc_tri_end(&s->enc, &s->st);
		s->batch = false;
	}
}

/* Close the triangle list, switch the texture key and C8 off */
static void tr_end_3d(struct trident_submit *s)
{
	tr_batch_close(s);
	if (s->key_on) {
		tr_enc_key_off(&s->enc);
		s->key_on = false;
	}
	if (s->pixel_on) {
		tr_enc_pixel_off(&s->enc);
		s->pixel_on = false;
	}
}

static int tr_pkt_context(struct trident_submit *s, const u32 *data)
{
	struct drm_trident_pkt_context pkt;
	struct tr_enc_state st = { 0 };
	int ret;

	memcpy(&pkt, data, sizeof(pkt));
	s->ctx_valid = false;

	if ((pkt.cpp != 2 && pkt.cpp != 4) || !pkt.width || !pkt.height ||
	    pkt.width > TRIDENT_MAX_COORD || pkt.height > TRIDENT_MAX_COORD ||
	    pkt.flags & ~TRIDENT_CTX_FLAGS)
		return TR_REJECT(s, "context %ux%u cpp %u flags 0x%x", pkt.width,
				 pkt.height, pkt.cpp, pkt.flags);

	/*
	 * One pixel after the last row in case spans include their right end;
	 * the engine also clips to the target (0x2130), not relied upon here.
	 */
	ret = tr_check_rect(s, pkt.color_bo, pkt.color_offset, pkt.color_pitch,
			    pkt.cpp, 0, 0, pkt.width, pkt.height,
			    TRIDENT_SUBMIT_BO_WRITE, &st.color_base);
	if (!ret)
		ret = tr_lookup_bo(s, pkt.color_bo, pkt.color_offset,
				   (u64)pkt.height * pkt.color_pitch + pkt.cpp,
				   TRIDENT_SUBMIT_BO_WRITE, &st.color_base);
	if (ret)
		return ret;
	st.pitch_px = pkt.color_pitch / pkt.cpp;
	st.width = pkt.width;
	st.height = pkt.height;
	st.cpp = pkt.cpp;
	st.dither = pkt.flags & TRIDENT_CTX_DITHER;

	/* compare functions and factors are sent while switched off as well */
	if (pkt.zfunc > TRIDENT_ZCMP_ALWAYS ||
	    pkt.alpha_func > TRIDENT_ZCMP_ALWAYS || pkt.alpha_ref > 255 ||
	    pkt.blend_src > TRIDENT_BLEND_SRC_ALPHA_SAT ||
	    pkt.blend_dst > TRIDENT_BLEND_SRC_ALPHA_SAT)
		return TR_REJECT(s, "zfunc %u alpha %u %u blend %u %u", pkt.zfunc,
				 pkt.alpha_func, pkt.alpha_ref, pkt.blend_src,
				 pkt.blend_dst);
	st.zfunc = pkt.zfunc;
	st.zwrite = pkt.flags & TRIDENT_CTX_ZWRITE;
	st.blend = pkt.flags & TRIDENT_CTX_BLEND;
	st.blend_src = pkt.blend_src;
	st.blend_dst = pkt.blend_dst;
	st.alpha_test = pkt.flags & TRIDENT_CTX_ALPHA_TEST;
	st.alpha_func = pkt.alpha_func;
	st.alpha_ref = pkt.alpha_ref;

	/* 16 bit depth with the pixel pitch of the colour buffer */
	if (pkt.depth_bo != TRIDENT_NO_BO) {
		ret = tr_check_rect(s, pkt.depth_bo, pkt.depth_offset,
				    st.pitch_px * 2, 2, 0, 0, pkt.width,
				    pkt.height, TRIDENT_SUBMIT_BO_READ |
				    (st.zwrite ? TRIDENT_SUBMIT_BO_WRITE : 0),
				    &st.depth_base);
		if (!ret)
			ret = tr_lookup_bo(s, pkt.depth_bo, pkt.depth_offset,
					   (u64)pkt.height * st.pitch_px * 2 + 2,
					   TRIDENT_SUBMIT_BO_READ |
					   (st.zwrite ? TRIDENT_SUBMIT_BO_WRITE : 0),
					   &st.depth_base);
		if (ret)
			return ret;
		st.depth = true;
	}

	if (pkt.tex_bo != TRIDENT_NO_BO) {
		u32 lw = pkt.tex_log2_width, lh = pkt.tex_log2_height, i;
		u64 size = 0, off = pkt.tex_offset;

		st.mipmap = pkt.flags & TRIDENT_CTX_MIPMAP;
		st.tex_levels = st.mipmap ? pkt.tex_levels : 1;
		/* the vendor driver enlarges textures below 16 texels */
		if (lw > TRIDENT_MAX_TEX_LOG2 || lh > TRIDENT_MAX_TEX_LOG2 ||
		    max(lw, lh) < 4 || pkt.tex_offset % 8 || !st.tex_levels ||
		    st.tex_levels > max(lw, lh) + 1 ||
		    st.tex_levels > TRIDENT_MAX_TEX_LEVELS ||
		    (st.mipmap && !(pkt.flags & TRIDENT_CTX_PERSPECTIVE)))
			return TR_REJECT(s, "texture 2^%u x 2^%u, %u levels at 0x%x",
					 lw, lh, pkt.tex_levels, pkt.tex_offset);

		/* the levels follow each other, each half the previous size */
		for (i = 0; i < st.tex_levels; i++) {
			size = ALIGN(size, TRIDENT_TEX_LEVEL_ALIGN);
			st.tex_base[i] = off + size;
			size += ((u64)pkt.cpp << (lw > i ? lw - i : 0)) <<
				(lh > i ? lh - i : 0);
		}
		ret = tr_lookup_bo(s, pkt.tex_bo, pkt.tex_offset, size,
				   TRIDENT_SUBMIT_BO_READ, &st.tex_base[0]);
		if (ret)
			return ret;
		/* the lookup returned the first level's address */
		for (i = 1; i < st.tex_levels; i++)
			st.tex_base[i] += st.tex_base[0] - pkt.tex_offset;

		st.tex = true;
		st.tex_log2w = lw;
		st.tex_log2h = lh;
		st.perspective = pkt.flags & TRIDENT_CTX_PERSPECTIVE;
		st.modulate = pkt.flags & TRIDENT_CTX_MODULATE;
		st.bilinear = pkt.flags & TRIDENT_CTX_BILINEAR;
		st.clamp = pkt.flags & TRIDENT_CTX_CLAMP;
		st.tex_key = pkt.flags & TRIDENT_CTX_TEX_KEY;
		st.tex_key_color = pkt.tex_key;
	}

	/* fog colour as the vendor packs it: truncated to the target format */
	st.fog = pkt.flags & TRIDENT_CTX_FOG;
	st.fog_color = pkt.cpp == 2 ? ((pkt.fog_color >> 8) & 0xf800) |
		       ((pkt.fog_color >> 5) & 0x07e0) |
		       ((pkt.fog_color >> 3) & 0x001f) :
		       pkt.fog_color & 0xffffff;
	if (st.fog && !st.tex && (st.blend || st.alpha_test))
		return TR_REJECT(s, "untextured fog with blend or alpha test");

	st.logic_op = pkt.flags & TRIDENT_CTX_LOGIC_OP;
	st.rop = pkt.rop & 0xff;
	st.scissor = pkt.flags & TRIDENT_CTX_SCISSOR;
	if (st.scissor) {
		if (pkt.clip_x0 > pkt.clip_x1 || pkt.clip_y0 > pkt.clip_y1 ||
		    pkt.clip_x1 >= pkt.width || pkt.clip_y1 >= pkt.height)
			return TR_REJECT(s, "scissor %u,%u %u,%u", pkt.clip_x0,
					 pkt.clip_y0, pkt.clip_x1, pkt.clip_y1);
		st.clip_x0 = pkt.clip_x0;
		st.clip_y0 = pkt.clip_y0;
		st.clip_x1 = pkt.clip_x1;
		st.clip_y1 = pkt.clip_y1;
	}

	if ((pkt.flags & TRIDENT_CTX_TEX_KEY) &&
	    (!st.tex || pkt.cpp != 2 || pkt.tex_key > 0xffff))
		return TR_REJECT(s, "texture key 0x%x at cpp %u", pkt.tex_key, pkt.cpp);

	/*
	 * The texture combine replaces the blend and alpha test word: modulate
	 * under blending takes two passes (TRIDENT_PKT_STRIP_TRI).
	 */
	if (st.modulate && st.alpha_test)
		return TR_REJECT(s, "texture modulate with alpha test");

	s->st = st;
	s->ctx_valid = true;
	s->st_dirty = true;
	s->strip_ready = false;
	if (s->emit)
		tr_batch_close(s);
	return 0;
}

static int tr_pkt_tri(struct trident_submit *s, const u32 *data, u32 ndw)
{
	u32 pos;
	int len;

	if (!ndw)
		return TR_REJECT(s, "empty triangle packet");
	if (!s->ctx_valid)
		return TR_REJECT(s, "triangles without context");
	if (s->st.modulate && s->st.blend)
		return TR_REJECT(s, "texture modulate with blend in one pass");

	/* The engine draws where the setup says, keep it on the target */
	for (pos = 0; pos < ndw; pos += len) {
		len = tr_enc_tri_check(&s->st, &data[pos], ndw - pos);
		if (len < 0)
			return TR_REJECT(s, "triangle setup at dword %u", pos);
	}
	if (!s->emit)
		return 0;

	if (s->st_dirty) {
		if (s->st.tex && s->st.tex_key)
			tr_batch_close(s);
		else
			tr_end_3d(s);
		tr_enc_3d_state(&s->enc, &s->st);
		s->key_on |= s->st.tex && s->st.tex_key;
		s->st_dirty = false;
	}
	for (pos = 0; pos < ndw; pos += len) {
		len = tr_enc_tri_check(&s->st, &data[pos], ndw - pos);
		tr_enc_tri(&s->enc, &s->st, &data[pos], len);
	}
	s->batch = true;
	s->pixel_on = true;
	return 0;
}

static int tr_pkt_strip(struct trident_submit *s, const u32 *data, u32 ndw)
{
	const u32 head = sizeof(struct drm_trident_pkt_strip_tri) / 4;
	struct drm_trident_pkt_strip_tri pkt;
	struct tr_enc_strip k;
	const u32 *w1, *w2;
	int ret;

	if (ndw < head)
		return TR_REJECT(s, "two pass packet of %u dwords", ndw);
	memcpy(&pkt, data, sizeof(pkt));
	if (!s->ctx_valid)
		return TR_REJECT(s, "two pass triangle without context");
	if (pkt.pass1_dwords > ndw - head ||
	    pkt.pass2_dwords != ndw - head - pkt.pass1_dwords ||
	    pkt.strip_offset % 8)
		return TR_REJECT(s, "two pass setups %u + %u in %u dwords",
				 pkt.pass1_dwords, pkt.pass2_dwords, ndw);
	ret = tr_lookup_bo(s, pkt.strip_bo, pkt.strip_offset, TRIDENT_STRIP_SIZE,
			   TRIDENT_SUBMIT_BO_READ | TRIDENT_SUBMIT_BO_WRITE,
			   &k.base);
	if (ret)
		return ret;
	k.x = pkt.x;
	k.y = pkt.y;
	k.log2w = pkt.log2_width;
	w1 = &data[head];
	w2 = &w1[pkt.pass1_dwords];
	if (tr_enc_strip_check(&s->st, &k, w1, pkt.pass1_dwords, w2,
			       pkt.pass2_dwords))
		return TR_REJECT(s, "two pass triangle at %u,%u, 2^%u wide",
				 pkt.x, pkt.y, pkt.log2_width);
	if (!s->emit)
		return 0;

	/* pass 1 needs the target format and the texture of the state */
	if (s->st_dirty && !s->strip_ready) {
		tr_end_3d(s);
		tr_enc_3d_state(&s->enc, &s->st);
		s->key_on |= s->st.tex && s->st.tex_key;
	}
	tr_enc_strip(&s->enc, &s->st, &k, w1, pkt.pass1_dwords, w2,
		     pkt.pass2_dwords);
	/* the strip switched the key off, pass 2 left its window as clip */
	s->key_on = false;
	s->st_dirty = true;
	s->strip_ready = true;
	s->batch = true;
	s->pixel_on = true;
	return 0;
}

static int tr_pkt_multi(struct trident_submit *s, const u32 *data, u32 ndw)
{
	const u32 head = sizeof(struct drm_trident_pkt_multi_tri) / 4;
	struct drm_trident_pkt_multi_tri pkt;
	const u32 *w1, *ws, *wf;
	int count;

	if (ndw < head)
		return TR_REJECT(s, "multi pass packet of %u dwords", ndw);
	memcpy(&pkt, data, sizeof(pkt));
	if (!s->ctx_valid)
		return TR_REJECT(s, "multi pass triangle without context");
	if (pkt.tri_dwords > ndw - head ||
	    pkt.specular_dwords > ndw - head - pkt.tri_dwords ||
	    pkt.fog_dwords != ndw - head - pkt.tri_dwords - pkt.specular_dwords)
		return TR_REJECT(s, "multi pass setups %u + %u + %u in %u dwords",
				 pkt.tri_dwords, pkt.specular_dwords,
				 pkt.fog_dwords, ndw);
	w1 = &data[head];
	ws = &w1[pkt.tri_dwords];
	wf = &ws[pkt.specular_dwords];
	count = tr_enc_multi_check(&s->st, w1, pkt.tri_dwords, ws,
				   pkt.specular_dwords, wf, pkt.fog_dwords);
	if (count < 0)
		return TR_REJECT(s, "multi pass triangle setups");
	if (!s->emit)
		return 0;

	/* the passes set what differs from the state, the rest comes first */
	if (s->st_dirty && !s->strip_ready) {
		tr_end_3d(s);
		tr_enc_3d_state(&s->enc, &s->st);
	}
	tr_enc_multi(&s->enc, &s->st, count, w1, pkt.tri_dwords, ws,
		     pkt.specular_dwords, wf, pkt.fog_dwords);
	s->st_dirty = true;
	s->strip_ready = true;
	s->batch = true;
	s->pixel_on = true;
	return 0;
}

static int tr_pkt_vtx(struct trident_submit *s, const u32 *data, u32 ndw)
{
	u32 pos;
	int len;

	if (!ndw)
		return TR_REJECT(s, "empty vertex packet");
	if (!s->ctx_valid)
		return TR_REJECT(s, "vertices without context");
	if (TR_ENC_CONST_ALPHA(&s->st) || (s->st.modulate && s->st.blend) ||
	    (s->st.tex && s->st.tex_key))
		return TR_REJECT(s, "vertex setup in this state");
	for (pos = 0; pos < ndw; pos += len) {
		len = tr_enc_vtx_check(&s->st, &data[pos], ndw - pos);
		if (len < 0)
			return TR_REJECT(s, "vertex setup at dword %u", pos);
	}
	if (!s->emit)
		return 0;

	if (s->st_dirty) {
		tr_end_3d(s);
		tr_enc_3d_state(&s->enc, &s->st);
		s->key_on |= s->st.tex && s->st.tex_key;
		s->st_dirty = false;
	}
	tr_enc_vtx(&s->enc, &s->st, data, ndw);
	s->batch = true;
	s->pixel_on = true;
	return 0;
}

static int tr_pkt_lines(struct trident_submit *s, const u32 *data, u32 ndw)
{
	bool point;
	u32 pos;
	int len;

	if (ndw < 2 || (data[0] & ~TRIDENT_LINES_POINTS))
		return TR_REJECT(s, "line packet of %u dwords", ndw);
	if (!s->ctx_valid)
		return TR_REJECT(s, "lines without context");
	point = data[0] & TRIDENT_LINES_POINTS;
	for (pos = 1; pos < ndw; pos += len) {
		len = tr_enc_line_check(&s->st, &data[pos], ndw - pos, point);
		if (len < 0)
			return TR_REJECT(s, "%s at dword %u", point ? "point" : "line",
					 pos);
	}
	if (!s->emit)
		return 0;

	if (s->st_dirty) {
		tr_end_3d(s);
		tr_enc_3d_state(&s->enc, &s->st);
		s->key_on |= s->st.tex && s->st.tex_key;
		s->st_dirty = false;
	}
	tr_enc_lines(&s->enc, &s->st, &data[1], ndw - 1, point);
	s->batch = true;
	s->pixel_on = true;
	return 0;
}

static int tr_pkt_fill(struct trident_submit *s, const u32 *data)
{
	struct drm_trident_pkt_fill pkt;
	u32 dst;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	ret = tr_check_rect(s, pkt.bo, pkt.offset, pkt.pitch, pkt.cpp, pkt.x,
			    pkt.y, pkt.width, pkt.height,
			    TRIDENT_SUBMIT_BO_WRITE, &dst);
	if (ret || !s->emit)
		return ret;

	tr_end_3d(s);
	tr_enc_surface_2d(&s->enc, dst, pkt.pitch / pkt.cpp, dst,
			  pkt.pitch / pkt.cpp, pkt.cpp);
	tr_enc_fill(&s->enc, pkt.x, pkt.y, pkt.width, pkt.height, pkt.color,
		    pkt.cpp);
	s->st_dirty = true;
	s->strip_ready = false;
	return 0;
}

static int tr_pkt_blit(struct trident_submit *s, const u32 *data)
{
	struct drm_trident_pkt_blit pkt;
	u32 src, dst;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	ret = tr_check_rect(s, pkt.src_bo, pkt.src_offset, pkt.src_pitch,
			    pkt.cpp, pkt.src_x, pkt.src_y, pkt.width,
			    pkt.height, TRIDENT_SUBMIT_BO_READ, &src);
	if (ret)
		return ret;
	ret = tr_check_rect(s, pkt.dst_bo, pkt.dst_offset, pkt.dst_pitch,
			    pkt.cpp, pkt.dst_x, pkt.dst_y, pkt.width,
			    pkt.height, TRIDENT_SUBMIT_BO_WRITE, &dst);
	if (ret || !s->emit)
		return ret;

	tr_end_3d(s);
	tr_enc_surface_2d(&s->enc, src, pkt.src_pitch / pkt.cpp, dst,
			  pkt.dst_pitch / pkt.cpp, pkt.cpp);
	tr_enc_copy(&s->enc, pkt.src_x, pkt.src_y, pkt.dst_x, pkt.dst_y,
		    pkt.width, pkt.height,
		    src == dst && pkt.src_pitch == pkt.dst_pitch);
	s->st_dirty = true;
	s->strip_ready = false;
	return 0;
}

static int tr_pkt_flip(struct trident_submit *s, const u32 *data)
{
	struct drm_trident_pkt_flip pkt;
	u32 addr;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));
	if (!s->master)
		return TR_REJECT(s, "flip without being DRM master");
	if (pkt.offset % 8 || !pkt.pitch || pkt.pitch % 8 || !pkt.height)
		return TR_REJECT(s, "flip offset 0x%x pitch %u height %u",
				 pkt.offset, pkt.pitch, pkt.height);
	ret = tr_lookup_bo(s, pkt.bo, pkt.offset, (u64)pkt.pitch * pkt.height,
			   TRIDENT_SUBMIT_BO_READ, &addr);
	if (ret || !s->emit)
		return ret;

	tr_end_3d(s);
	trident_enc_out(&s->enc, TGE_DISPLAY_START,
			(addr >> 2) | TGE_DISPLAY_START_GO);
	drm_dbg_driver(&s->tdev->drm, "flip to 0x%x\n", addr);
	s->flip_bo = s->bos[pkt.bo].bo;
	s->st_dirty = true;
	return 0;
}

static const u32 tr_pkt_size[] = {
	[TRIDENT_PKT_CONTEXT] = sizeof(struct drm_trident_pkt_context) / 4,
	[TRIDENT_PKT_FILL] = sizeof(struct drm_trident_pkt_fill) / 4,
	[TRIDENT_PKT_BLIT] = sizeof(struct drm_trident_pkt_blit) / 4,
	[TRIDENT_PKT_FLIP] = sizeof(struct drm_trident_pkt_flip) / 4,
};

static int tr_submit_parse(struct trident_submit *s, const u32 *cmds, u32 ndw)
{
	u32 pos = 0;
	int ret = 0;

	s->ctx_valid = false;
	s->st_dirty = true;
	s->strip_ready = false;
	s->batch = false;

	while (pos < ndw) {
		u32 hdr = cmds[pos++];
		u32 type = TRIDENT_PKT_TYPE(hdr);
		u32 len = TRIDENT_PKT_NDW(hdr);
		const u32 *data = &cmds[pos];

		if (len > ndw - pos) {
			ret = TR_REJECT(s, "packet 0x%x at %u overruns %u dwords",
					hdr, pos - 1, ndw);
			break;
		}
		if (type != TRIDENT_PKT_TRI && type != TRIDENT_PKT_STRIP_TRI &&
		    type != TRIDENT_PKT_MULTI_TRI && type != TRIDENT_PKT_LINES &&
		    type != TRIDENT_PKT_VTX &&
		    (type >= ARRAY_SIZE(tr_pkt_size) || !tr_pkt_size[type] ||
		     len != tr_pkt_size[type])) {
			ret = TR_REJECT(s, "packet 0x%x at %u", hdr, pos - 1);
			break;
		}

		switch (type) {
		case TRIDENT_PKT_CONTEXT:
			ret = tr_pkt_context(s, data);
			break;
		case TRIDENT_PKT_TRI:
			ret = tr_pkt_tri(s, data, len);
			break;
		case TRIDENT_PKT_FILL:
			ret = tr_pkt_fill(s, data);
			break;
		case TRIDENT_PKT_BLIT:
			ret = tr_pkt_blit(s, data);
			break;
		case TRIDENT_PKT_STRIP_TRI:
			ret = tr_pkt_strip(s, data, len);
			break;
		case TRIDENT_PKT_MULTI_TRI:
			ret = tr_pkt_multi(s, data, len);
			break;
		case TRIDENT_PKT_LINES:
			ret = tr_pkt_lines(s, data, len);
			break;
		case TRIDENT_PKT_VTX:
			ret = tr_pkt_vtx(s, data, len);
			break;
		case TRIDENT_PKT_FLIP:
			ret = tr_pkt_flip(s, data);
			break;
		}
		if (ret)
			break;
		if (s->emit) {
			if (s->err) {
				ret = s->err;
				break;
			}
			if (fatal_signal_pending(current)) {
				ret = -EINTR;
				break;
			}
		}
		pos += len;
	}

	if (s->emit)
		tr_end_3d(s);
	return ret;
}

/* ================================================================
 * Submission
 */

/* Returns with submit_lock held */
static int trident_engine_wait(struct trident_device *tdev,
			       struct drm_file *file_priv)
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

int trident_submit_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct ttm_operation_ctx ctx = { .interruptible = true };
	struct trident_device *tdev = to_trident(dev);
	struct drm_trident_submit *args = data;
	struct drm_trident_submit_bo *ubos = NULL;
	struct trident_submit s = { .tdev = tdev };
	struct dma_fence *fence;
	struct drm_exec exec;
	u32 *cmds = NULL;
	u32 i;
	int idx, ret;

	/* The register mappings go away with the device */
	if (!drm_dev_enter(dev, &idx))
		return -ENODEV;

	if (args->flags || args->pad || !args->cmds_size ||
	    args->cmds_size % 4 || args->cmds_size > TRIDENT_MAX_SUBMIT_SIZE ||
	    args->nr_bos > TRIDENT_MAX_SUBMIT_BOS) {
		drm_dev_exit(idx);
		return TR_REJECT(&s, "flags 0x%x, %u bytes, %u bos", args->flags,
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
		    ubos[i].flags & ~(TRIDENT_SUBMIT_BO_READ | TRIDENT_SUBMIT_BO_WRITE)) {
			ret = TR_REJECT(&s, "bo %u flags 0x%x", i, ubos[i].flags);
			goto out_put;
		}
		gem = drm_gem_object_lookup(file_priv, ubos[i].handle);
		if (!gem) {
			ret = -ENOENT;
			goto out_put;
		}
		s.bos[s.nr_bos].bo = to_trident_bo(gem);
		s.bos[s.nr_bos].flags = ubos[i].flags;
		s.nr_bos++;
		if (to_trident_bo(gem)->domain != TRIDENT_GEM_DOMAIN_VRAM) {
			ret = TR_REJECT(&s, "bo %u is a system memory bo", i);
			goto out_put;
		}
	}

	ret = trident_engine_wait(tdev, file_priv);
	if (ret)
		goto out_put;

	/* placing buffers copies through the aperture */
	ret = tdev->dead ? -EIO : trident_check_mmio(tdev);
	if (ret)
		goto out_engine;

	drm_exec_init(&exec, DRM_EXEC_INTERRUPTIBLE_WAIT |
		      DRM_EXEC_IGNORE_DUPLICATES, s.nr_bos);
	drm_exec_until_all_locked(&exec) {
		for (i = 0; i < s.nr_bos; i++) {
			ret = drm_exec_prepare_obj(&exec,
						   &s.bos[i].bo->tbo.base, 1);
			drm_exec_retry_on_contention(&exec);
			if (ret)
				goto out_unlock;
		}
	}

	for (i = 0; i < s.nr_bos; i++) {
		struct trident_bo *bo = s.bos[i].bo;

		trident_bo_placement(bo, TRIDENT_GEM_DOMAIN_VRAM);
		ret = ttm_bo_validate(&bo->tbo, &bo->placement, &ctx);
		if (ret) {
			drm_dbg_driver(dev, "submit: bo %u of %zu bytes not placed: %d\n",
				       i, bo->tbo.base.size, ret);
			goto out_unlock;
		}
	}

	/* Reserved buffers are not evicted by the validation of later ones */
	for (i = 0; i < s.nr_bos; i++)
		s.bos[i].offset = trident_bo_vram_offset(s.bos[i].bo);

	/* Validate the whole stream before anything reaches the engine */
	s.master = drm_is_current_master(file_priv);
	ret = tr_submit_parse(&s, cmds, args->cmds_size / 4);
	if (ret)
		goto out_unlock;

	/* the buffer shown before a flip stays on screen until the flip
	 * latches: no rendering into it before */
	for (i = 0; tdev->flip_pending && i < s.nr_bos; i++)
		if ((s.bos[i].flags & TRIDENT_SUBMIT_BO_WRITE) &&
		    s.bos[i].bo == tdev->flip_prev_bo)
			trident_flip_wait_locked(tdev);

	/* texels the validation copied in, or the client wrote, through write
	 * combined mappings reach video memory before the engine reads them */
	wmb();

	s.emit = true;
	s.fifo_writes = TRIDENT_FIFO_BURST;
	ret = tr_submit_parse(&s, cmds, args->cmds_size / 4);
	if (!ret)
		ret = trident_cmd_flush(tdev);
	if (ret == -EIO)
		drm_err(dev, "command FIFO stalled\n");
	if (!ret && s.flip_bo) {
		tdev->flip_prev_bo = tdev->scanout_bo;
		tdev->scanout_bo = s.flip_bo;
		tdev->flip_pending = true;
	}

	/* the engine works on while the caller prepares the next batch */
	fence = trident_fence_emit(tdev);
	if (fence) {
		for (i = 0; i < s.nr_bos; i++)
			dma_resv_add_fence(s.bos[i].bo->tbo.base.resv, fence,
					   s.bos[i].flags & TRIDENT_SUBMIT_BO_WRITE ?
					   DMA_RESV_USAGE_WRITE :
					   DMA_RESV_USAGE_READ);
		dma_fence_put(fence);
		trident_fence_process(tdev);
	} else {
		int idle = trident_wait_idle_locked(tdev);

		if (idle && !ret)
			ret = idle;
	}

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
 * MMIO engine ownership of the display driver
 */

int trident_engine_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv)
{
	struct trident_device *tdev = to_trident(dev);
	struct drm_trident_engine *args = data;
	int ret = 0;

	if (args->pad)
		return -EINVAL;

	switch (args->op) {
	case TRIDENT_ENGINE_ACQUIRE:
		mutex_lock(&tdev->submit_lock);
		if (tdev->engine_owner && tdev->engine_owner != file_priv) {
			ret = -EBUSY;
		} else {
			/* the display driver expects an idle engine */
			trident_fence_wait_idle(tdev, false);
			tdev->engine_owner = file_priv;
		}
		mutex_unlock(&tdev->submit_lock);
		return ret;
	case TRIDENT_ENGINE_RELEASE:
		if (tdev->engine_owner != file_priv)
			return -EINVAL;
		trident_engine_release(tdev, file_priv);
		return 0;
	default:
		return -EINVAL;
	}
}

void trident_engine_release(struct trident_device *tdev,
			    struct drm_file *file_priv)
{
	mutex_lock(&tdev->submit_lock);
	if (tdev->engine_owner == file_priv) {
		tdev->engine_owner = NULL;
		/* The display driver initialised the engine for its own use */
		tdev->dead = false;
	}
	mutex_unlock(&tdev->submit_lock);
	wake_up_all(&tdev->engine_queue);
}
