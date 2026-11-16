// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP VISUALIZE-FX5/FX10 command stream submission and pixel transfers.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Client packets (count << 27 | flags << 24 | register) are range checked
 * and written to the 32 KB FIFO window at 0x380000 as the GL driver does.
 * 0xe43038 commits the window (docs/gl-misc.md): 0x04000000 = consume all
 * and restart at the window start, written at the window end and after
 * every submission.
 */
#include <linux/iopoll.h>
#include <linux/iosys-map.h>
#include <linux/mm.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_print.h>
#include <drm/visfx_drm.h>

#include "visfx_drv.h"

#define VISFX_MAX_SUBMIT_DW	(64 * 1024)

/* client writable register ranges [start, end) */
static const struct {
	u32 start, end;
} visfx_client_ranges[] = {
	{ 0x8e0000, 0x9c3000 },		/* pixel pipe, 2D raster, pattern RAM, 0x9c2000 alias */
	{ 0x9c3120, 0xa41000 },		/* (redirect table 0x9c3000.. kernel only) rasterizer, 2D state */
	{ 0xa4303c, 0xa43040 },		/* host write byte lanes */
	{ 0xa60000, 0xa70000 },		/* host data and bitmap ports */
	{ 0xa78000, 0xa80000 },		/* texel upload windows */
	{ 0xaa0408, 0xaa040c },		/* read byte lanes; rest of 0xaa0000 is DMA */
	{ 0xac0000, 0xad0000 },		/* attribute / host transfer control */
	{ 0xb00000, 0xb40000 },		/* line and rectangle engine */
	{ 0xc80000, 0xe40000 },		/* geometry accelerator, rasterizer, retargeter */
	{ 0xe50000, 0xef0000 },		/* (0xe43xxx FIFO control kernel only) rasterizer / texture */
};

/*
 * Kernel only inside the client ranges, at either window: 0x800000..0xbfffff
 * is a +0x400000 alias of 0xc00000..0xffffff (docs/pixel-pipe.md).  DMA
 * (0xaa0000 except the read byte lanes) and fault / read back control, the
 * 0x9c2000 input block beyond the 9 retargeter unit inputs (0xdc2000 + 0x38 n:
 * their words go where the unit's validated program words point), the memory
 * controller (0x9211f0..f8, 0x922008), the
 * geometry / raster PLLs (0xcb4030 / 0xcb4038) and their drain 0xca8000.
 */
static const struct {
	u32 start, end;
} visfx_kernel_holes[] = {
	{ 0x9c2000 + 9 * 0x38, 0x9c3000 },
	{ 0x9211f0, 0x921200 },
	{ 0x922000, 0x922010 },
	{ 0xa41000, 0xa4303c },
	{ 0xa43040, 0xa60000 },
	{ 0xaa0000, 0xaa0408 },
	{ 0xaa040c, 0xab0000 },
	{ 0xca8000, 0xca8010 },
	{ 0xcb4030, 0xcb4040 },
};

#define VISFX_ALIAS		0x400000

static bool visfx_hole_hit(u32 reg, u32 last)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(visfx_kernel_holes); i++) {
		u32 s = visfx_kernel_holes[i].start, e = visfx_kernel_holes[i].end;
		u32 as = s >= 0xc00000 ? s - VISFX_ALIAS : s + VISFX_ALIAS;

		if ((reg < e && last >= s) ||
		    (s >= 0x800000 && reg < as + (e - s) && last >= as))
			return true;
	}
	return false;
}

static bool visfx_client_range(u32 reg, u32 count)
{
	u32 last = reg + 4 * (count - 1);
	unsigned int i;

	if (reg & 3)
		return false;
	/* the vertex / geometry and rasterizer blocks: no hole, hole alias or retargeter word */
	if ((reg >= 0xc80000 && last < 0xca8000) || (reg >= 0xec0000 && last < 0xef0000))
		return true;
	if (visfx_hole_hit(reg, last))
		return false;
	for (i = 0; i < ARRAY_SIZE(visfx_client_ranges); i++)
		if (reg >= visfx_client_ranges[i].start && last < visfx_client_ranges[i].end)
			return true;
	return false;
}

/*
 * Retargeter program memory (9 units of 0x38 bytes) and component registers
 * hold destination word addresses: 0xc00000 | bits 19..0 << 2 (0x00328c11 -> 0xca3044,
 * docs/misc-final.md): the card stores later input words there, so each
 * destination must pass the same check.
 */
static bool visfx_rt_addr_reg(u32 reg)
{
	return (reg >= 0xdc3000 && reg < 0xdc3000 + 9 * 0x38) ||
	       (reg >= 0xdc4000 && reg < 0xdc4020);
}

static bool visfx_rt_words_ok(u32 reg, const u32 *w, u32 count)
{
	const u32 last = reg + 4 * count;
	u32 i;

	/* only packets reaching the retargeter address registers carry addresses */
	if (last <= 0xdc3000 || reg >= 0xdc4020 || (reg >= 0xdc3000 + 9 * 0x38 && last <= 0xdc4000))
		return true;

	/* program word: bits 31..28 0, 27..20 field, 19..0 word address in the 0xc00000 block */
	for (i = 0; i < count; i++, reg += 4) {
		u32 dst = 0xc00000 | (w[i] & 0xfffff) << 2;

		if (visfx_rt_addr_reg(reg) && w[i] &&
		    ((w[i] >> 28) || visfx_rt_addr_reg(dst) || !visfx_client_range(dst, 1)))
			return false;
	}
	return true;
}

/* flags 0 and 2 are the only ones the HP drivers emit */
static int visfx_validate(const u32 *w, u32 ndw)
{
	u32 i = 0;

	while (i < ndw) {
		u32 count = w[i] >> 27, flags = (w[i] >> 24) & 7, reg = w[i] & 0xffffff;

		if (!count || (flags && flags != 2) || i + 1 + count > ndw ||
		    !visfx_client_range(reg, count) || !visfx_rt_words_ok(reg, w + i + 1, count)) {
			pr_warn_ratelimited("visfx: packet %u of %u rejected: 0x%08x\n", i, ndw, w[i]);
			return -EINVAL;
		}
		i += 1 + count;
	}
	return 0;
}


/* the queued doublewords to the window */
static void visfx_fifo_drain(struct visfx_device *vfx)
{
	void __iomem *win = vfx->regs + VISFX_FIFO_WINDOW + vfx->fifo_qptr;

	if (!vfx->fifo_nq)
		return;
#ifdef CONFIG_64BIT
	{
		u32 i;

		for (i = 0; i < vfx->fifo_nq; i++)
			__raw_writeq(vfx->fifo_q[i], win + 8 * i);
	}
#else
	visfx_fstd_burst(win, vfx->fifo_q, vfx->fifo_nq);
#endif
	vfx->fifo_nq = 0;
}

/* one word; with 64 bit stores the window pointer advances when a pair completes */
static void visfx_fifo_put(struct visfx_device *vfx, u32 v)
{
	if (!visfx_fifo_wide_stores()) {
		__raw_writel(v, vfx->regs + VISFX_FIFO_WINDOW + vfx->fifo_ptr);
		vfx->fifo_ptr += 4;
		return;
	}
	if (!vfx->fifo_half_valid) {
		vfx->fifo_half = v;
		vfx->fifo_half_valid = true;
		return;
	}
	if (!vfx->fifo_nq)
		vfx->fifo_qptr = vfx->fifo_ptr;
	vfx->fifo_q[vfx->fifo_nq++] = (u64)vfx->fifo_half << 32 | v;
	vfx->fifo_half_valid = false;
	vfx->fifo_ptr += 8;
	if (vfx->fifo_nq == ARRAY_SIZE(vfx->fifo_q))
		visfx_fifo_drain(vfx);
}

/* between packets (each packet ends on a doubleword): all pairs go out */
static void visfx_fifo_flush(struct visfx_device *vfx)
{
	if (vfx->fifo_half_valid)
		visfx_fifo_put(vfx, 0);
	visfx_fifo_drain(vfx);
}

static void visfx_fifo_commit(struct visfx_device *vfx)
{
	visfx_fifo_flush(vfx);
	visfx_wr(vfx, VISFX_FIFO_FLUSH, VISFX_FIFO_FLUSH_WORD);
	vfx->fifo_ptr = 0;
}

static int visfx_fifo_write(struct visfx_device *vfx, const u32 *w, u32 ndw)
{
	u32 i = 0, j, n;
	int ret;

	while (i < ndw) {
		n = 1 + (w[i] >> 27);
		ret = visfx_fifo_reserve(vfx, n + 1);
		if (ret) {
			visfx_fifo_flush(vfx);
			return ret;
		}
		if (vfx->fifo_ptr >= VISFX_FIFO_WINDOW_SIZE)
			visfx_fifo_commit(vfx);
		/* 64 bit stores: no two packets share a doubleword, a zero header leads odd ones */
		if (visfx_fifo_wide_stores() && (n & 1))
			visfx_fifo_put(vfx, 0);
		for (j = 0; j < n; j++)
			visfx_fifo_put(vfx, w[i + j]);
		i += n;
	}
	vfx->st_words += ndw;
	visfx_fifo_commit(vfx);
	vfx->stream_pending = true;
	return 0;
}

/* glFinish order: commit, then idle */
static int visfx_stream_finish(struct visfx_device *vfx)
{
	if (!vfx->stream_pending)
		return 0;
	visfx_fifo_commit(vfx);
	vfx->stream_pending = false;
	return visfx_wait_idle(vfx);
}

/*
 * Kernel 2D work writes the registers directly; whether direct writes are
 * ordered behind window packets is open, so the stream is drained first.
 */
int visfx_direct_begin(struct visfx_device *vfx)
{
	lockdep_assert_held(&vfx->hw_lock);
	vfx->ctx_owner = NULL;
	return visfx_stream_finish(vfx);
}

void visfx_ctx_forget(struct visfx_device *vfx, struct drm_file *file)
{
	mutex_lock(&vfx->hw_lock);
	if (vfx->ctx_owner == file)
		vfx->ctx_owner = NULL;
	mutex_unlock(&vfx->hw_lock);
}

static u32 *visfx_copy_stream(u64 ptr, u32 ndw)
{
	u32 *w = kvmalloc_array(ndw, sizeof(*w), GFP_KERNEL);

	if (!w)
		return ERR_PTR(-ENOMEM);
	if (copy_from_user(w, u64_to_user_ptr(ptr), ndw * sizeof(*w))) {
		kvfree(w);
		return ERR_PTR(-EFAULT);
	}
	if (visfx_validate(w, ndw)) {
		kvfree(w);
		return ERR_PTR(-EINVAL);
	}
	return w;
}

int visfx_ioctl_submit(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct visfx_device *vfx = to_visfx(drm);
	struct drm_visfx_submit *args = data;
	u32 *w, *r = NULL;
	int ret = 0;

	if (!vfx->screen.bmap)
		return -ENODEV;
	if (!args->ndw || args->ndw > VISFX_MAX_SUBMIT_DW || (args->flags & ~VISFX_SUBMIT_FLUSH) ||
	    args->restore_ndw > VISFX_MAX_SUBMIT_DW || args->pad)
		return -EINVAL;
	w = visfx_copy_stream(args->words, args->ndw);
	if (IS_ERR(w))
		return PTR_ERR(w);

	mutex_lock(&vfx->hw_lock);
	/* the restore stream only when another file used the card since this one's last batch */
	if (args->restore_ndw && vfx->ctx_owner != file) {
		r = visfx_copy_stream(args->restore, args->restore_ndw);
		ret = IS_ERR(r) ? PTR_ERR(r) : visfx_fifo_write(vfx, r, args->restore_ndw);
		if (IS_ERR(r))
			r = NULL;
	}
	if (!ret)
		ret = visfx_fifo_write(vfx, w, args->ndw);
	vfx->ctx_owner = ret ? NULL : file;
	mutex_unlock(&vfx->hw_lock);
	kvfree(r);
	kvfree(w);
	return ret;
}

int visfx_ioctl_wait_idle(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct visfx_device *vfx = to_visfx(drm);
	int ret;

	mutex_lock(&vfx->hw_lock);
	ret = visfx_stream_finish(vfx);
	if (!ret)
		ret = visfx_wait_idle(vfx);
	mutex_unlock(&vfx->hw_lock);
	return ret;
}

/*
 * legoFbToVm_FullDepthBlt: format, source offset, map, one idle wait, then
 * per row a start word row << 16, 0xa0085c = 0 and exactly the row's words
 * pulled from the fixed port 0xa60000 (no read ready poll, no length).
 */
static int visfx_download_rect(struct visfx_device *vfx, const struct visfx_surface *src,
			       u32 x, u32 y, u32 w, u32 h, u8 *dst, u32 pitch)
{
	u32 row, i;
	int ret;

	ret = visfx_wait_idle(vfx) ?: visfx_fifo_reserve(vfx, 3);
	if (ret)
		return ret;
	visfx_wr(vfx, VISFX_SRC_FMT, VISFX_CMD_FMT(src->fmt));
	visfx_wr(vfx, VISFX_PIX_OFFSET, VISFX_YX(x, y));
	visfx_wr(vfx, VISFX_SRC_BMAP, src->bmap);
	ret = visfx_wait_idle(vfx);
	if (ret)
		return ret;
	for (row = 0; row < h; row++) {
		u32 *d = (u32 *)(dst + row * pitch);

		visfx_wr(vfx, VISFX_HOST_READ, row << 16);
		visfx_wr(vfx, 0xa0085c, 0);
		for (i = 0; i < w; i++)
			d[i] = visfx_rd(vfx, VISFX_HOST_DATA);
	}
	return 0;
}

int visfx_ioctl_xfer(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct visfx_device *vfx = to_visfx(drm);
	struct drm_visfx_xfer *args = data;
	struct drm_gem_object *host, *card = NULL;
	const struct visfx_surface *surf = &vfx->screen;
	struct iosys_map map;
	u32 sw = vfx->width, sh = vfx->height;
	u32 dir = args->direction & ~VISFX_XFER_RAW;
	u64 need;
	size_t span;
	int ret;

	if (!vfx->screen.bmap)
		return -ENODEV;
	if (dir > VISFX_XFER_TO_HOST || !args->width || !args->height ||
	    args->host_pitch < args->width * 4 || (args->host_pitch & 3) ||
	    (args->host_offset & 3))
		return -EINVAL;

	host = drm_gem_object_lookup(file, args->host_handle);
	if (!host)
		return -ENOENT;
	ret = -EINVAL;
	if (visfx_card_bo(host))
		goto put_host;
	if (check_mul_overflow((u64)(args->height - 1), (u64)args->host_pitch, &need) ||
	    check_add_overflow(need, (u64)args->width * 4, &need) ||
	    check_add_overflow(need, args->host_offset, &need) || need > host->size)
		goto put_host;

	if (args->card_handle) {
		struct visfx_card_bo *bo;

		ret = -ENOENT;
		card = drm_gem_object_lookup(file, args->card_handle);
		if (!card)
			goto put_host;
		ret = -EINVAL;
		bo = visfx_card_bo(card);
		if (!bo)
			goto put_card;
		surf = visfx_bo_surface(vfx, bo, &sw, &sh);
	}
	if ((u32)args->x + args->width > sw || (u32)args->y + args->height > sh)
		goto put_card;
	ret = -ENODEV;
	if (!surf->bmap)
		goto put_card;
	ret = -EINVAL;

	ret = drm_gem_vmap(host, &map);
	if (ret)
		goto put_card;

	span = need - args->host_offset;
	visfx_shmem_sync(host, map.vaddr, args->host_offset, span);
	mutex_lock(&vfx->hw_lock);
	ret = visfx_direct_begin(vfx);
	if (!ret) {
		u8 *p = (u8 *)map.vaddr + args->host_offset;

		if (dir == VISFX_XFER_TO_CARD)
			ret = visfx_upload_rect(vfx, surf, args->x, args->y, args->width,
						args->height, p, args->host_pitch,
						args->direction & VISFX_XFER_RAW ? 0 :
						DRM_FORMAT_BGRX8888);
		else if (visfx_dma_usable(vfx, surf) &&
			 !visfx_dma_download(vfx, surf, args->x, args->y, args->width,
					     args->height, p, args->host_pitch))
			ret = 0;
		else if (visfx_dma_usable(vfx, surf) && !vfx->dead) {
			/* the same rectangle by PIO, DMA off from now on */
			vfx->dma_failed = true;
			drm_warn(&vfx->drm, "DMA read back failed, PIO from now on\n");
			ret = visfx_download_rect(vfx, surf, args->x, args->y, args->width,
						  args->height, p, args->host_pitch);
		} else
			ret = visfx_download_rect(vfx, surf, args->x, args->y, args->width,
						  args->height, p, args->host_pitch);
	}
	mutex_unlock(&vfx->hw_lock);
	if (dir == VISFX_XFER_TO_HOST)
		visfx_shmem_sync(host, map.vaddr, args->host_offset, span);
	drm_gem_vunmap(host, &map);
put_card:
	if (card)
		drm_gem_object_put(card);
put_host:
	drm_gem_object_put(host);
	return ret;
}

/* result registers the read back may name (docs/gl-occlusion.md) */
static bool visfx_result_reg(u32 reg)
{
	return (reg >= 0xd21804 && reg <= 0xd21810) || reg == 0xd21840 ||
	       (reg >= 0xd21900 && reg <= 0xd2190c);
}

/*
 * lego_saveState / read_dma_data: 0xe00888 = 0x01000001, kick with the word
 * count, read back mode 0xa43030 = 3, the marker 0x66666666 to each read
 * address, then one word from 0xe41480 per request whenever status bits
 * 29..28 are 1 or 3, read back mode off.
 */
static int visfx_read_regs(struct visfx_device *vfx, const u32 *regs, u32 *vals, u32 n)
{
	u32 i, st;
	int ret;

	ret = visfx_stream_finish(vfx) ?: visfx_wait_idle(vfx) ?: visfx_fifo_reserve(vfx, 3 + n);
	if (ret)
		return ret;
	visfx_wr(vfx, VISFX_READBACK_SETUP, 0x01000001);
	visfx_wr(vfx, VISFX_DMA_KICK, n << 18 | 1);
	visfx_wr(vfx, VISFX_READBACK_MODE, 3);
	for (i = 0; i < n; i++)
		visfx_wr(vfx, regs[i], VISFX_READBACK_MARKER);
	for (i = 0; i < n && !ret; i++) {
		ret = readx_poll_timeout(__raw_readl, vfx->regs + VISFX_STATUS, st,
					 (st >> 28 & 3) == 1 || (st >> 28 & 3) == 3, 1, 100000);
		if (!ret)
			vals[i] = visfx_rd(vfx, VISFX_READBACK_DATA);
	}
	visfx_wr(vfx, VISFX_READBACK_MODE, 2);
	vfx->ctx_owner = NULL;
	if (ret)
		drm_err(&vfx->drm, "register read back timeout, status 0x%08x\n", st);
	return ret;
}

int visfx_ioctl_read_regs(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct visfx_device *vfx = to_visfx(drm);
	struct drm_visfx_read_regs *args = data;
	u32 regs[VISFX_READ_REGS_MAX], vals[VISFX_READ_REGS_MAX], i;
	int ret;

	if (!vfx->screen.bmap)
		return -ENODEV;
	if (!args->count || args->count > VISFX_READ_REGS_MAX || args->pad)
		return -EINVAL;
	if (copy_from_user(regs, u64_to_user_ptr(args->regs), args->count * sizeof(u32)))
		return -EFAULT;
	for (i = 0; i < args->count; i++)
		if (!visfx_result_reg(regs[i]))
			return -EINVAL;
	mutex_lock(&vfx->hw_lock);
	ret = visfx_read_regs(vfx, regs, vals, args->count);
	mutex_unlock(&vfx->hw_lock);
	if (!ret && copy_to_user(u64_to_user_ptr(args->values), vals, args->count * sizeof(u32)))
		ret = -EFAULT;
	return ret;
}
