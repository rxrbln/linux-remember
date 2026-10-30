// SPDX-License-Identifier: GPL-2.0-only
/*
 * 3Dlabs Wildcat II command FIFO, geometry microcode and the ioctls
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The FIFO is written through the 1 KiB window at BAR1+0x1000 with the free
 * count from 0x3014 (wcgdd 0x38404).  The geometry accelerator microcode
 * comes from the vendor driver's image (wcgga2.img, TCAT format,
 * docs/wildcat2/OVERVIEW.md) as firmware and is loaded with the 0xa0 packet
 * that wcgdd 0x5e6a2 sends by DMA.
 */
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/iopoll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_print.h>
#include <drm/wildcat2_drm.h>

#include "wildcat2_drv.h"

#define WC2_FIFO_WINDOW		0x400
#define WC2_TIMEOUT_US		1000000
#define WC2_UCODE		"wildcat2/wcgga2.img"
#define WC2_SUBMIT_MAX		(1 << 21)	/* words per ioctl: a 1024x1024 texture upload */

MODULE_FIRMWARE(WC2_UCODE);

static int wc2_fifo_room(struct wc2_device *wdev, u32 want)
{
	u32 v;

	if (wdev->fifo_free >= want)
		return 0;
	if (readl_poll_timeout(wdev->regs + WC2_FIFO_STATUS, v, (v & 0x3ff) >= want, 1, WC2_TIMEOUT_US)) {
		drm_err(&wdev->drm, "FIFO stalled (status %08x)\n", v);
		return -ETIMEDOUT;
	}
	wdev->fifo_free = v & 0x3ff;
	return 0;
}

/* Words into the FIFO window in runs of at most the free count */
int wc2_fifo_write(struct wc2_device *wdev, const u32 *w, u32 n)
{
	u32 k, i;
	int ret;

	/* PIO words follow a DMA buffer only after the engine took all of it */
	ret = wc2_dma_idle(wdev);
	if (ret)
		return ret;

	while (n) {
		k = min_t(u32, n, 0x40);
		ret = wc2_fifo_room(wdev, k);
		if (ret)
			return ret;
		if ((wdev->fifo_pos & (WC2_FIFO_WINDOW - 1)) + 4 * k >= WC2_FIFO_WINDOW)
			wdev->fifo_pos &= ~(WC2_FIFO_WINDOW - 1);
		for (i = 0; i < k; i++)
			writel(w[i], wdev->regs + WC2_FIFO + (wdev->fifo_pos + 4 * i) % WC2_FIFO_WINDOW);
		wdev->fifo_pos = (wdev->fifo_pos + 4 * k) % WC2_FIFO_WINDOW;
		wdev->fifo_free -= k;
		w += k;
		n -= k;
	}
	return 0;
}

/*
 * FIFO drained (0x100 free), idle (bit 15) and the unit ready (0x4010 bit 2).
 * The display driver reads 0x4010 as a byte (wcgdd traces): a 32 bit read
 * while the geometry processor works ends in a bus error on the XVR-500.
 */
int wc2_wait_idle(struct wc2_device *wdev, u32 timeout_us)
{
	u32 v;
	u8 b;

	if (wc2_dma_idle(wdev))
		return -ETIMEDOUT;
	if (readl_poll_timeout(wdev->regs + WC2_FIFO_STATUS, v, (v & 0x3ff) == 0x100, 1, timeout_us) ||
	    readl_poll_timeout(wdev->regs + WC2_FIFO_STATUS, v, v & 0x8000, 1, timeout_us) ||
	    readb_poll_timeout(wdev->regs + WC2_STATUS4010, b, b & 4, 1, timeout_us)) {
		drm_err(&wdev->drm, "engine busy (0x3014 %08x 0x4010 %02x)\n",
			wc2_rd(wdev, WC2_FIFO_STATUS), readb(wdev->regs + WC2_STATUS4010));
		return -ETIMEDOUT;
	}
	wdev->fifo_free = 0x100;
	return 0;
}

/* wcgdd 0x391a2: byte count to 0x3018, then 0x3014 >> 16 words at a time */
static int wc2_fifo_read(struct wc2_device *wdev, u32 *dst, u32 n)
{
	u32 avail, v;
	int ret;

	ret = wc2_wait_idle(wdev, WC2_TIMEOUT_US);
	if (ret)
		return ret;
	wc2_wr(wdev, WC2_FIFO_READBACK, n * 4);
	while (n) {
		if (readl_poll_timeout(wdev->regs + WC2_FIFO_STATUS, v, v >> 16, 1, WC2_TIMEOUT_US))
			return -ETIMEDOUT;
		for (avail = min(v >> 16, n); avail; avail--, n--)
			*dst++ = readl(wdev->regs + WC2_FIFO);
	}
	return 0;
}

/*
 * 2D context of wcgdd (0x3bc74): the 2D bracket opened, COPY, all planes, 2D
 * defaults.  The bracket stays open while the display driver draws; 0x3bcce
 * closes it first when the state is not known.
 */
static const u32 wc2_2d_close[] = { 0x00400002, 0x5a000001, 0x5b000001 };
static const u32 wc2_2d_open[] = { 0x00400002, 0x5b000002, 0x5a000000 };
static const u32 wc2_ctx2d[] = {
	0x0040000e, 0x54ff01ff, 0x61000001, 0x00000000, 0x6301c280, 0x00000000, 0x00000000,
	0x00330000, 0xffffffff, 0x00000000, 0x64000303, 0x00000000, 0x00000000, 0x00030000,
	0x02000104,
};

/* pipeline sync (0x383b8): a 1x1 read at (0, 0) collected, then fg = 0 */
static const u32 wc2_sync_rd[] = {
	0x00400007, 0x41001000, 0x00000000, 0x00010001,
	0x51000000, 0x51000000, 0x51000000, 0x51000000,
};
static const u32 wc2_sync_fg[] = { 0x00400002, 0x61080000, 0x00000000 };

/* GA init blocks of wcgdd 0x5e5e8 for Wildcat II (0x6ebb0, 0x6ec88) */
static const u32 wc2_ga_init[] = {
	0x1140001a, 0x00000000, 0x00000000, 0x00000027, 0x00000000, 0x00000088, 0x00000000,
	0x42000000, 0xf0000000, 0x42000000, 0x60000000, 0x40000000, 0x60000000, 0x00000016,
	0x00000000, 0x80009800, 0x7f000000, 0x00000013, 0x00000000, 0x00003f00, 0x00000000,
	0x000000d9, 0x00000000, 0x00000f80, 0x00000000, 0xffc00000, 0xc4000000,
};

/* sin/cos of k * 7.5 degrees for the GA (address 0x1e80) */
static const u32 wc2_ga_sincos[] = {
	0x109e8018, 0x00000000, 0x3f800000, 0x3e05a8a8, 0x3f7dcf55, 0x3e8483ee, 0x3f7746ea,
	0x3ec3ef15, 0x3f6c835e, 0x3f000000, 0x3f5db3d7, 0x3f1bd7ca, 0x3f4b1934, 0x3f3504f3,
	0x3f3504f3, 0x3f4b1934, 0x3f1bd7ca, 0x3f5db3d7, 0x3f000000, 0x3f6c835e, 0x3ec3ef15,
	0x3f7746ea, 0x3e8483ee, 0x3f7dcf55, 0x3e05a8a8,
};

/*
 * Submissions are open to authenticated clients (DRM_AUTH).  The FIFO
 * reaches the board only: host memory is touched by kernel built DMA
 * descriptors alone.
 *
 * TCAT: 16 byte header {"TCAT", u32, u32, version << 8 | segments}, then
 * segments {id, class, load address, n} followed by n 256 bit words.  The
 * main segment (id 0) is resident; overlays are loaded per context.
 */
static int wc2_ucode_load(struct wc2_device *wdev)
{
	const struct firmware *fw;
	const __le32 *p, *end;
	u32 id, addr, n, i, *buf;
	int ret;

	ret = request_firmware(&fw, WC2_UCODE, wdev->drm.dev);
	if (ret) {
		drm_info(&wdev->drm, "no %s, 2D and 3D acceleration off\n", WC2_UCODE);
		return ret;
	}
	p = (const __le32 *)fw->data;
	end = p + fw->size / 4;
	if (fw->size < 32 || memcmp(fw->data, "TCAT", 4) || (le32_to_cpu(p[3]) >> 8) > 3) {
		drm_err(&wdev->drm, "%s: not a TCAT image\n", WC2_UCODE);
		ret = -EINVAL;
		goto out;
	}
	ret = wc2_wait_idle(wdev, WC2_TIMEOUT_US);
	if (ret)
		goto out;
	for (p += 4; p + 4 <= end; p += 4 + 8 * n) {
		id = le32_to_cpu(p[0]);
		addr = le32_to_cpu(p[2]);
		n = le32_to_cpu(p[3]);
		if (p + 4 + 8 * n > end) {
			ret = -EINVAL;
			goto out;
		}
		if (id)
			continue;
		buf = kvmalloc_array(8 * n + 1, sizeof(*buf), GFP_KERNEL);
		if (!buf) {
			ret = -ENOMEM;
			goto out;
		}
		buf[0] = 0xa0000000 | addr << 12 | n;
		for (i = 0; i < 8 * n; i++)
			buf[1 + i] = le32_to_cpu(p[4 + i]);
		ret = wc2_fifo_write(wdev, buf, 8 * n + 1);
		kvfree(buf);
		if (ret)
			goto out;
		wdev->ucode_words = n;
		drm_info(&wdev->drm, "geometry microcode: %u words at %#x\n", n, addr);
	}
	ret = wc2_wait_idle(wdev, WC2_TIMEOUT_US);
	if (!ret)
		ret = wc2_fifo_write(wdev, wc2_ga_init, ARRAY_SIZE(wc2_ga_init));
	if (!ret)
		ret = wc2_fifo_write(wdev, wc2_ga_sincos, ARRAY_SIZE(wc2_ga_sincos));
	if (!ret)
		ret = wc2_wait_idle(wdev, WC2_TIMEOUT_US);
out:
	release_firmware(fw);
	return ret;
}

static int wc2_2d_context(struct wc2_device *wdev, bool reenter)
{
	int ret = 0;

	if (reenter)
		ret = wc2_fifo_write(wdev, wc2_2d_close, ARRAY_SIZE(wc2_2d_close));
	if (!ret)
		ret = wc2_fifo_write(wdev, wc2_2d_open, ARRAY_SIZE(wc2_2d_open));
	if (!ret)
		ret = wc2_fifo_write(wdev, wc2_ctx2d, ARRAY_SIZE(wc2_ctx2d));
	return ret;
}

static int wc2_sync_read(struct wc2_device *wdev)
{
	u32 v;
	int ret;

	ret = wc2_fifo_write(wdev, wc2_sync_rd, ARRAY_SIZE(wc2_sync_rd));
	if (!ret)
		ret = wc2_fifo_read(wdev, &v, 1);
	if (!ret)
		ret = wc2_fifo_write(wdev, wc2_sync_fg, ARRAY_SIZE(wc2_sync_fg));
	return ret;
}

/*
 * The tail of the wcgdd mode set (0x3949a..0x395e7), hw_lock held: unit 0
 * window opened, the FIFO clear block (g4[10] = 0x2000 / (units * 64) << 16,
 * all memory filled with 0), the 2D context re-entered, a pipeline sync and
 * the window and size of the w x h mode.
 */
int wc2_engine_surface(struct wc2_device *wdev, u32 w, u32 h)
{
	struct wc2_hw *hw = &wdev->hw;
	u32 units = hw->cfg.units;
	u32 clear[] = {
		0x0040000d, 0x61081000, 0x00000000, 0x00000000,
		0x64000600, 0x00000018, (0x2000 / (units * 64)) << 16,
		0x54ff0101, 0x11000000, 0x00000000, hw->cfg.memfill | 0x2000,
		0x54ff01ff, 0x64000200, 0x02000104,
	};
	int ret;

	/* only the one unit clear is traced */
	if (units != 1)
		return -EOPNOTSUPP;
	if (!wdev->open2d) {
		ret = wc2_2d_context(wdev, true);
		if (ret)
			return ret;
	}
	wc2_unit_select(hw, WC2_UNIT(0));
	wc2_wr(wdev, 0x8068, 0);
	wc2_wr(wdev, 0x806c, 0xffffffff);
	ret = wc2_fifo_write(wdev, clear, ARRAY_SIZE(clear));
	wc2_unit_select(hw, WC2_UNIT_ALL);
	if (!ret)
		ret = wc2_2d_context(wdev, true);
	if (!ret)
		ret = wc2_sync_read(wdev);
	wc2_unit_select(hw, WC2_UNIT(0));
	wc2_wr(wdev, 0x8068, 0);
	wc2_wr(wdev, 0x806c, h << 16 | (w - 1));
	wc2_wr(wdev, WC2_DISP_WH, (h - 1) << 16 | (w - 1));
	wc2_unit_select(hw, WC2_UNIT_ALL);
	wdev->open2d = !ret;
	return ret;
}

/* wcgdd 0x5ffd8 after the microcode, the 2D context and a sync (0x3bc74) */
int wc2_engine_init(struct wc2_device *wdev)
{
	struct wc2_hw *hw = &wdev->hw;
	int ret;

	mutex_lock(&wdev->hw_lock);
	wdev->fifo_pos = 0;
	wdev->fifo_free = 0;
	ret = wc2_ucode_load(wdev);
	if (ret)
		goto out;
	/* the Bobcat's W2K driver (0x94966) clears 0x31a0 and stalls 10 ms first */
	if (hw->cls == WC2_CLASS_BOBCAT) {
		wc2_wr(wdev, 0x31a0, 0);
		usleep_range(10000, 11000);
	}
	wc2_unit_select(hw, WC2_UNIT(0));
	wc2_wr(wdev, 0x8134, 0x80000000);
	wc2_unit_select(hw, 0x010f01fe);
	wc2_wr(wdev, 0x8134, 0);
	wc2_unit_select(hw, WC2_UNIT_ALL);
	wc2_wr(wdev, WC2_CTL3188, 0x10);
	wc2_wr(wdev, 0x8138, 0);
	wc2_wr(wdev, 0x813c, 0);
	ret = wc2_2d_context(wdev, false);
	if (!ret)
		ret = wc2_sync_read(wdev);
	wdev->open2d = !ret;
	/* the firmware's mode: its size from the display registers */
	if (!ret && wdev->fw_running) {
		u32 wh;

		wc2_unit_select(hw, WC2_UNIT(0));
		wh = wc2_rd(wdev, WC2_DISP_WH);
		wc2_unit_select(hw, WC2_UNIT_ALL);
		ret = wc2_engine_surface(wdev, (wh & 0xffff) + 1, (wh >> 16 & 0x7fff) + 1);
	}
	if (!ret)
		ret = wc2_wait_idle(wdev, WC2_TIMEOUT_US);
	/*
	 * Before CPU access to the aperture wcgdd sets 0x3010 bit 0, once, after a
	 * read in the 2D context (XP 0x4b0cc, W2K 0x7f1ae, SYNC-NOTES); without it
	 * the XVR-500 returned stale pixels to repeated CPU reads of one address.
	 */
	if (!ret)
		wc2_wr(wdev, 0x3010, 0x41);
	wdev->ucode = !ret;
out:
	mutex_unlock(&wdev->hw_lock);
	return ret;
}

static int wc2_ioctl_getparam(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct wc2_device *wdev = to_wc2(drm);
	struct drm_wildcat2_getparam *gp = data;
	struct wc2_layout *l = &wdev->layout;

	switch (gp->param) {
	case WILDCAT2_PARAM_FAMILY: gp->value = wdev->hw.cfg.family; break;
	case WILDCAT2_PARAM_CLASS: gp->value = wdev->hw.cls; break;
	case WILDCAT2_PARAM_MEMSIZE: gp->value = wdev->hw.cfg.memsize; break;
	case WILDCAT2_PARAM_UNITS: gp->value = wdev->hw.cfg.units; break;
	case WILDCAT2_PARAM_UCODE: gp->value = wdev->ucode; break;
	case WILDCAT2_PARAM_UCODE_WORDS: gp->value = wdev->ucode ? wdev->ucode_words : 0; break;
	case WILDCAT2_PARAM_LAYOUT_FRONT: gp->value = l->base; break;
	case WILDCAT2_PARAM_LAYOUT_BACK: gp->value = l->back; break;
	case WILDCAT2_PARAM_LAYOUT_DEPTH: gp->value = l->depth; break;
	case WILDCAT2_PARAM_LAYOUT_AUX: gp->value = l->aux; break;
	case WILDCAT2_PARAM_LAYOUT_PITCH: gp->value = l->pitch; break;
	case WILDCAT2_PARAM_LAYOUT_SIZE: gp->value = l->width << 16 | l->height; break;
	case WILDCAT2_PARAM_ACCUM: gp->value = l->accum; break;
	case WILDCAT2_PARAM_PLANES: gp->value = wdev->hw.fb96 ? 96 : 128; break;
	default: return -EINVAL;
	}
	return 0;
}

static u32 *wc2_copy_words(u64 uptr, u32 n)
{
	u32 *w;

	if (!n || n > WC2_SUBMIT_MAX)
		return ERR_PTR(-EINVAL);
	w = kvmalloc_array(n, sizeof(*w), GFP_KERNEL);
	if (!w)
		return ERR_PTR(-ENOMEM);
	if (copy_from_user(w, u64_to_user_ptr(uptr), n * sizeof(*w))) {
		kvfree(w);
		return ERR_PTR(-EFAULT);
	}
	return w;
}

/*
 * wcgdd occlusion readout after a buffer (W2K 0x94292, FEATURES-NOTES 10):
 * the GL barrier with its read-back word, then per unit 0x82dc bits 20..23
 * under the select of that unit alone; 0x82dc is read only after the barrier.
 */
static int wc2_occlusion_read(struct wc2_device *wdev, bool *passed)
{
	static const u32 sync[] = {
		0x0040000d, 0x5b000002, 0x5a000000, 0x54ff01ff, 0x51000000, 0x61000001, 0,
		0x41001000, 0, 0x00010001, 0x51000000, 0x51000000, 0x51000000, 0x51000000,
	};
	static const u32 close[] = { 0x00400002, 0x5a000001, 0x5b000001 };
	u32 v, u;
	int ret;

	ret = wc2_fifo_write(wdev, sync, ARRAY_SIZE(sync));
	if (!ret)
		ret = wc2_fifo_read(wdev, &v, 1);
	if (!ret)
		ret = wc2_fifo_write(wdev, close, ARRAY_SIZE(close));
	if (ret)
		return ret;
	for (u = 0; u < wdev->hw.cfg.units; u++) {
		wc2_unit_select(&wdev->hw, 0x01000000 | 1 << (8 + u));
		if (wc2_rd(wdev, 0x82dc) & 0x00f00000)
			*passed = true;
	}
	wc2_unit_select(&wdev->hw, WC2_UNIT_ALL);
	return 0;
}

static int wc2_ioctl_submit(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct wc2_device *wdev = to_wc2(drm);
	struct wc2_file *wf = file->driver_priv;
	struct drm_wildcat2_submit *s = data;
	u32 *w;
	int ret;

	if (!wdev->ucode || s->flags)
		return -EINVAL;
	if (wdev->dma.on) {
		if (!s->count || s->count > WC2_SUBMIT_MAX)
			return -EINVAL;
		mutex_lock(&wdev->hw_lock);
		ret = wc2_dma_submit_user(wdev, s->words, s->count);
		wdev->open2d = false;
		if (!ret && wf->query)
			ret = wc2_occlusion_read(wdev, &wf->passed);
		mutex_unlock(&wdev->hw_lock);
		return ret;
	}
	w = wc2_copy_words(s->words, s->count);
	if (IS_ERR(w))
		return PTR_ERR(w);
	mutex_lock(&wdev->hw_lock);
	ret = wc2_fifo_write(wdev, w, s->count);
	wdev->open2d = false;
	/* the next buffer's state image clears the flags again */
	if (!ret && wf->query)
		ret = wc2_occlusion_read(wdev, &wf->passed);
	mutex_unlock(&wdev->hw_lock);
	kvfree(w);
	return ret;
}

static int wc2_ioctl_query(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct wc2_file *wf = file->driver_priv;
	struct drm_wildcat2_query *q = data;

	switch (q->op) {
	case WILDCAT2_QUERY_BEGIN:
		wf->query = true;
		wf->passed = false;
		return 0;
	case WILDCAT2_QUERY_END:
		q->result = wf->query && wf->passed;
		wf->query = false;
		return 0;
	default:
		return -EINVAL;
	}
}

static int wc2_ioctl_wait(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct wc2_device *wdev = to_wc2(drm);
	struct drm_wildcat2_wait *wt = data;
	int ret;

	if (!(wt->flags & WILDCAT2_WAIT_IDLE) || wt->flags & ~(WILDCAT2_WAIT_IDLE | WILDCAT2_WAIT_CPU))
		return -EINVAL;
	mutex_lock(&wdev->hw_lock);
	ret = wc2_wait_idle(wdev, (wt->timeout_ms ? wt->timeout_ms : 1000) * 1000);
	/* the last page of the aperture holds no buffer the CPU maps */
	if (!ret && wt->flags & WILDCAT2_WAIT_CPU)
		readl(wdev->vram + wdev->vram_size - PAGE_SIZE);
	mutex_unlock(&wdev->hw_lock);
	return ret;
}

static int wc2_ioctl_read(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct wc2_device *wdev = to_wc2(drm);
	struct drm_wildcat2_read *rd = data;
	u32 *w, *out;
	int ret;

	if (!wdev->ucode || !rd->nread || rd->nread > WC2_SUBMIT_MAX)
		return -EINVAL;
	w = wc2_copy_words(rd->words, rd->count);
	if (IS_ERR(w))
		return PTR_ERR(w);
	out = kvmalloc_array(rd->nread, sizeof(*out), GFP_KERNEL);
	ret = out ? 0 : -ENOMEM;
	if (!ret) {
		mutex_lock(&wdev->hw_lock);
		ret = wc2_fifo_write(wdev, w, rd->count);
		wdev->open2d = false;
		if (!ret)
			ret = wc2_fifo_read(wdev, out, rd->nread);
		mutex_unlock(&wdev->hw_lock);
	}
	if (!ret && copy_to_user(u64_to_user_ptr(rd->data), out, rd->nread * sizeof(*out)))
		ret = -EFAULT;
	kvfree(out);
	kvfree(w);
	return ret;
}

/* read ops and their bytes per pixel (FEATURES-NOTES 7 "ReadPixels") */
static int wc2_read_bpp(u32 op)
{
	switch (op) {
	case 0x41f08002: case 0x41f88002: case 0x43001002:
		return 4;
	case 0x41708002: case 0x41788002:
		return 3;
	case 0x41809002:
		return 2;
	case 0x41108002: case 0x41208002: case 0x41408002: case 0x41808002: case 0x41009002:
	case 0x4400a002:
		return 1;
	default:
		return 0;
	}
}

#define WC2_READ_MAX	0x12c000	/* bytes per read block, the vendor's largest (W2K 0x6c3a1) */

/*
 * The ICD's g1[0] bracket and wcgdd's read block (W2K 0x78f89), then the
 * data drained to the exact byte count of the op.  Large rectangles go in
 * row bands from the bottom.
 */
static int wc2_ioctl_read_pixels(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct wc2_device *wdev = to_wc2(drm);
	struct drm_wildcat2_read_pixels *rp = data;
	int bpp = wc2_read_bpp(rp->op);
	u32 row = rp->w * bpp, rows, done, n, i, *buf;
	u8 __user *dst = u64_to_user_ptr(rp->data);
	int ret = 0;

	if (!wdev->ucode || !bpp || !rp->w || !rp->h || rp->w > 8192 || rp->h > 8192 ||
	    rp->x + rp->w > wdev->layout.width || rp->y >= wdev->layout.height || rp->h > rp->y + 1u)
		return -EINVAL;
	rows = max(1u, WC2_READ_MAX / row);
	buf = kvmalloc(DIV_ROUND_UP(min(rows, (u32)rp->h) * row, 4) * 4, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	for (done = 0; done < rp->h && !ret; done += n) {
		u32 open[] = {
			0x00400002, 0x5b000002, 0x5a000000,
			0x00400004, 0x61000001, rp->g1_0, 0x5a000001, 0x5b000001,
			0x00400002, 0x5b000002, 0x5a000000,
			0x00400010, 0x54ff01ff, 0x51000000, 0x64080200, rp->g4_9, 0,
			0x51000000, 0x51000000, 0x51000000, 0x51000000, rp->op, 0, 0,
			0x51000000, 0x51000000, 0x51000000, 0x51000000,
		};
		static const u32 close[] = { 0x00400002, 0x5a000001, 0x5b000001 };
		u32 words, bytes;

		n = min(rows, rp->h - done);
		bytes = n * row;
		words = DIV_ROUND_UP(bytes, 4);
		open[22] = (u32)(rp->y - done) << 16 | rp->x;
		open[23] = n << 16 | rp->w;
		mutex_lock(&wdev->hw_lock);
		ret = wc2_fifo_write(wdev, open, ARRAY_SIZE(open));
		if (!ret)
			ret = wc2_fifo_read(wdev, buf, words);
		if (!ret)
			ret = wc2_fifo_write(wdev, close, ARRAY_SIZE(close));
		wdev->open2d = false;
		mutex_unlock(&wdev->hw_lock);
		if (ret)
			break;
		/* the byte stream: byte i in bits 8 (i mod 4) of word i / 4; depth as words */
		if (rp->op != 0x43001002)
			for (i = 0; i < words; i++)
				buf[i] = (__force u32)cpu_to_le32(buf[i]);
		if (copy_to_user(dst + (size_t)done * row, buf, bytes))
			ret = -EFAULT;
	}
	kvfree(buf);
	return ret;
}

const struct drm_ioctl_desc wc2_ioctls[WC2_NUM_IOCTLS] = {
	DRM_IOCTL_DEF_DRV(WILDCAT2_GETPARAM, wc2_ioctl_getparam, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(WILDCAT2_SUBMIT, wc2_ioctl_submit, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(WILDCAT2_READ_PIXELS, wc2_ioctl_read_pixels, DRM_AUTH | DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(WILDCAT2_WAIT, wc2_ioctl_wait, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(WILDCAT2_READ, wc2_ioctl_read, DRM_AUTH),
	DRM_IOCTL_DEF_DRV(WILDCAT2_GEM_CREATE, wc2_ioctl_gem_create, DRM_AUTH | DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(WILDCAT2_GEM_INFO, wc2_ioctl_gem_info, DRM_AUTH | DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(WILDCAT2_QUERY, wc2_ioctl_query, DRM_AUTH),
};
