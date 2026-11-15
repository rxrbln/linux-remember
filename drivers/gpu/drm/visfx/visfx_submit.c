// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP VISUALIZE-FX5/FX10 command stream submission and pixel transfers.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Client packets (count << 27 | flags << 24 | register) are range checked
 * and written to the 32 KB FIFO window at 0x380000 as the GL driver does:
 * before a packet, a pointer past the window end is reset to its start
 * after the wrap word 0x04000000 to 0xe43038 (hp-visualize docs/sync.md).
 */
#include <linux/iopoll.h>
#include <linux/iosys-map.h>
#include <linux/mm.h>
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

static bool visfx_client_range(u32 reg, u32 count)
{
	u32 last = reg + 4 * (count - 1);
	unsigned int i;

	if (reg & 3)
		return false;
	for (i = 0; i < ARRAY_SIZE(visfx_client_ranges); i++)
		if (reg >= visfx_client_ranges[i].start && last < visfx_client_ranges[i].end)
			return true;
	return false;
}

/* flags 0 and 2 are the only ones the HP drivers emit */
static int visfx_validate(const u32 *w, u32 ndw)
{
	u32 i = 0;

	while (i < ndw) {
		u32 count = w[i] >> 27, flags = (w[i] >> 24) & 7, reg = w[i] & 0xffffff;

		if (!count || (flags && flags != 2) || i + 1 + count > ndw ||
		    !visfx_client_range(reg, count))
			return -EINVAL;
		i += 1 + count;
	}
	return 0;
}

static int visfx_fifo_write(struct visfx_device *vfx, const u32 *w, u32 ndw)
{
	void __iomem *win = vfx->regs + VISFX_FIFO_WINDOW;
	u32 i = 0, j, n;
	int ret;

	while (i < ndw) {
		n = 1 + (w[i] >> 27);
		ret = visfx_fifo_reserve(vfx, n + 1);
		if (ret)
			return ret;
		if (vfx->fifo_ptr >= VISFX_FIFO_WINDOW_SIZE) {
			visfx_wr(vfx, VISFX_FIFO_FLUSH, VISFX_FIFO_FLUSH_WORD);
			vfx->fifo_ptr = 0;
		}
		for (j = 0; j < n; j++, vfx->fifo_ptr += 4)
			__raw_writel(w[i + j], win + vfx->fifo_ptr);
		i += n;
	}
	vfx->stream_pending = true;
	return 0;
}

/* glFinish order: wrap word, then idle */
static int visfx_stream_finish(struct visfx_device *vfx)
{
	if (!vfx->stream_pending)
		return 0;
	visfx_wr(vfx, VISFX_FIFO_FLUSH, VISFX_FIFO_FLUSH_WORD);
	vfx->fifo_ptr = 0;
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
	return visfx_stream_finish(vfx);
}

int visfx_ioctl_submit(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct visfx_device *vfx = to_visfx(drm);
	struct drm_visfx_submit *args = data;
	u32 *w;
	int ret;

	if (!args->ndw || args->ndw > VISFX_MAX_SUBMIT_DW || (args->flags & ~VISFX_SUBMIT_FLUSH))
		return -EINVAL;
	w = kvmalloc_array(args->ndw, sizeof(*w), GFP_KERNEL);
	if (!w)
		return -ENOMEM;
	if (copy_from_user(w, u64_to_user_ptr(args->words), args->ndw * sizeof(*w))) {
		ret = -EFAULT;
		goto out;
	}
	ret = visfx_validate(w, args->ndw);
	if (ret)
		goto out;

	mutex_lock(&vfx->hw_lock);
	ret = visfx_fifo_write(vfx, w, args->ndw);
	if (!ret && (args->flags & VISFX_SUBMIT_FLUSH)) {
		visfx_wr(vfx, VISFX_FIFO_FLUSH, VISFX_FIFO_FLUSH_WORD);
		vfx->fifo_ptr = 0;
	}
	mutex_unlock(&vfx->hw_lock);
out:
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
 * legoFbToVm_FullDepthBlt: source offset, map and format once, per row a
 * start word row << 16, the pixels read from the fixed port 0xa60000.
 * Where the width comes from is open: the corners are set as for uploads.
 * Polling the read ready bit per row (legoGieReadLut polls per value) is ours.
 */
static int visfx_download_rect(struct visfx_device *vfx, const struct visfx_surface *src,
			       u32 x, u32 y, u32 w, u32 h, u8 *dst, u32 pitch)
{
	u32 row, i, st;
	int ret;

	ret = visfx_wait_idle(vfx);
	if (ret)
		return ret;
	visfx_wr(vfx, VISFX_CLIP_MIN, VISFX_XY(x, y));
	visfx_wr(vfx, VISFX_CLIP_MAX, VISFX_XY(x + w, y + h));
	visfx_wr(vfx, VISFX_PIX_OFFSET, VISFX_XY(x, y));
	visfx_wr(vfx, VISFX_SRC_BMAP, src->bmap);
	visfx_wr(vfx, VISFX_SRC_FMT, VISFX_CMD_FMT(src->fmt));
	visfx_wr(vfx, VISFX_FASTCLEAR_MODE, 0);
	for (row = 0; row < h; row++) {
		u32 *d = (u32 *)(dst + row * pitch);

		visfx_wr(vfx, VISFX_HOST_READ, row << 16);
		visfx_wr(vfx, 0xa0085c, 0);
		ret = readx_poll_timeout(__raw_readl, vfx->regs + VISFX_STATUS, st,
					 st & VISFX_STATUS_READ_RDY, 1, 100000);
		if (ret) {
			drm_err(&vfx->drm, "read back timeout, status 0x%08x\n", st);
			return ret;
		}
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
	u64 need;
	int ret;

	if (args->direction > VISFX_XFER_TO_HOST || !args->width || !args->height ||
	    args->host_pitch < args->width * 4)
		return -EINVAL;

	host = drm_gem_object_lookup(file, args->host_handle);
	if (!host)
		return -ENOENT;
	ret = -EINVAL;
	if (visfx_card_bo(host))
		goto put_host;
	need = args->host_offset + (u64)(args->height - 1) * args->host_pitch + args->width * 4;
	if (need > host->size)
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
		surf = &bo->surf;
		sw = bo->width;
		sh = bo->height;
	}
	if ((u32)args->x + args->width > sw || (u32)args->y + args->height > sh)
		goto put_card;

	ret = drm_gem_vmap(host, &map);
	if (ret)
		goto put_card;

	mutex_lock(&vfx->hw_lock);
	ret = visfx_direct_begin(vfx);
	if (!ret) {
		u8 *p = (u8 *)map.vaddr + args->host_offset;

		if (args->direction == VISFX_XFER_TO_CARD)
			ret = visfx_upload_rect(vfx, surf, args->x, args->y, args->width,
						args->height, p, args->host_pitch,
						DRM_FORMAT_BGRX8888);
		else
			ret = visfx_download_rect(vfx, surf, args->x, args->y, args->width,
						  args->height, p, args->host_pitch);
	}
	mutex_unlock(&vfx->hw_lock);
	drm_gem_vunmap(host, &map);
put_card:
	if (card)
		drm_gem_object_put(card);
put_host:
	drm_gem_object_put(host);
	return ret;
}
