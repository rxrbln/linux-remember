// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP VISUALIZE-FX5/FX10: 2D engine setup, idle and FIFO waits, fills and
 * host to screen uploads, colour map and video control.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Register sequences follow the HP-UX X server (rw.1 setupHardware,
 * legoSolid_PolyFillRect, legoVmToFb_FullDepthBlt) and the card's STI ROM
 * (idle and flow control helpers) as documented in hp-visualize/docs.
 */
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/module.h>

#include <drm/drm_color_mgmt.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_print.h>

#include "visfx_drv.h"

static uint visfx_screen_bmap;
module_param_named(screen_bmap, visfx_screen_bmap, uint, 0444);
MODULE_PARM_DESC(screen_bmap, "Buffer map descriptor of the screen, overrides screen_buf");

static uint visfx_screen_fmt;
module_param_named(screen_fmt, visfx_screen_fmt, uint, 0444);
MODULE_PARM_DESC(screen_fmt, "2D format code (command bits 26..24) of the screen buffer (default 0)");

/* ROM idle wait: 0x80000 polls; ROM flow_ctrl: 0xfffff polls */
#define VISFX_IDLE_TIMEOUT_US	500000
#define VISFX_FIFO_TIMEOUT_US	500000
#define VISFX_FIFO_SLACK	10

int visfx_wait_idle(struct visfx_device *vfx)
{
	u32 st;
	int ret;

	if (vfx->dead)
		return -EIO;
	/* as the ROM idle wait: a fault ends it with an error */
	ret = readx_poll_timeout_atomic(__raw_readl, vfx->regs + VISFX_STATUS, st,
					!(st & VISFX_STATUS_BUSY) || (st & VISFX_STATUS_FAULT),
					1, VISFX_IDLE_TIMEOUT_US);
	if (ret || (st & VISFX_STATUS_FAULT)) {
		drm_err(&vfx->drm, "engine %s, status 0x%08x\n",
			ret ? "busy" : "fault", st);
		vfx->dead = true;
		return -EIO;
	}
	return 0;
}

/*
 * As the ROM's flow_ctrl helper: n register writes need 2n + 10 free
 * entries in 0x641440; the count read is cached and consumed by 2n.
 */
int visfx_fifo_reserve(struct visfx_device *vfx, unsigned int n)
{
	u32 need = 2 * n + VISFX_FIFO_SLACK;
	u32 free;
	int ret;

	if (vfx->dead)
		return -EIO;
	if (vfx->fifo_free < need) {
		ret = readx_poll_timeout_atomic(__raw_readl, vfx->regs + VISFX_FIFO_FREE,
						free, free >= need, 0,
						VISFX_FIFO_TIMEOUT_US);
		if (ret) {
			drm_err(&vfx->drm, "FIFO full: %u free, %u needed, status 0x%08x\n",
				free, need, visfx_rd(vfx, VISFX_STATUS));
			vfx->dead = true;
			return -EIO;
		}
		vfx->fifo_free = free;
	}
	vfx->fifo_free -= 2 * n;
	return 0;
}

static int visfx_screen_buf = VISFX_STATIC_IMAGE;
module_param_named(screen_buf, visfx_screen_buf, int, 0444);
MODULE_PARM_DESC(screen_buf, "Static buffer 0..4 the screen is drawn to (default 2, image, 0x800320)");

/*
 * Static buffer 2 is the scanned out image (0x800320), the STI console's
 * destination; at boot every attribute entry shows it (docs/x-attr.md).
 * Its 2D format 0 is inferred from the X command template table 0xc70.
 */
int visfx_screen_surface(struct visfx_device *vfx)
{
	vfx->screen.bmap = visfx_screen_bmap;
	vfx->screen.fmt = visfx_screen_fmt;
	if (!vfx->screen.bmap && vfx->card_mem && visfx_screen_buf >= 0 &&
	    visfx_screen_buf < VISFX_NUM_STATIC)
		vfx->screen.bmap = vfx->static_surf[visfx_screen_buf].bmap;
	if (!vfx->screen.bmap) {
		drm_warn(&vfx->drm, "screen buffer unknown (screen_bmap= or card_mem_kb= screen_buf=): display updates off\n");
		return -ENODEV;
	}
	drm_info(&vfx->drm, "screen buffer map 0x%08x, 2D format %u\n",
		 vfx->screen.bmap, vfx->screen.fmt);
	return 0;
}

static bool visfx_xinit;
module_param_named(xinit, visfx_xinit, bool, 0444);
MODULE_PARM_DESC(xinit, "Program the video buffer registers with the computed static buffers as the X server does (default off: keep the ROM's)");

/* STI sti_util op 3: idle, bracket with 0x24b00c / 0xac1020 unless 0x800040 bit 25 */
static int visfx_sti_reg_write(struct visfx_device *vfx, u32 reg, u32 val)
{
	bool bracket;
	int ret;

	ret = visfx_wait_idle(vfx);
	if (ret)
		return ret;
	bracket = !(visfx_rd(vfx, VISFX_VIDEO_STATE) & VISFX_VIDEO_STATE_LATCH);
	if (bracket) {
		visfx_wr(vfx, VISFX_VIDEO_WRITE_EN, VISFX_VIDEO_STATE_LATCH);
		visfx_wr(vfx, VISFX_ATTR_UPDATE, 1);
	}
	visfx_wr(vfx, reg, val);
	if (bracket)
		visfx_wr(vfx, VISFX_VIDEO_WRITE_EN, 0);
	return 0;
}

/* LegoScreen::initMiscHardware register part, in its order */
static int visfx_init_misc(struct visfx_device *vfx)
{
	int ret;

	ret = visfx_sti_reg_write(vfx, 0x800244, vfx->static_surf[1].bmap) ?:
	      visfx_sti_reg_write(vfx, 0x800320, vfx->static_surf[2].bmap);
	if (ret)
		return ret;
	visfx_wr(vfx, VISFX_CLIP_BMAP, vfx->static_surf[3].bmap);
	ret = visfx_sti_reg_write(vfx, 0x800270, vfx->static_surf[4].bmap) ?:
	      visfx_sti_reg_write(vfx, 0x800324, 0) ?:
	      visfx_sti_reg_write(vfx, 0x800240, 0x81030002) ?:
	      visfx_sti_reg_write(vfx, 0x800268, 0);
	if (ret)
		return ret;
	visfx_wr(vfx, VISFX_PLANE_MASK, 0xff);
	visfx_wr(vfx, VISFX_VIDEO_CTRL, VISFX_VIDEO_ON);
	return 0;
}

/* constant part of LegoScreen::setupHardware */
int visfx_hw_init(struct visfx_device *vfx)
{
	int ret;

	ret = visfx_wait_idle(vfx);
	if (ret)
		return ret;
	if (visfx_xinit && vfx->card_mem) {
		ret = visfx_init_misc(vfx);
		if (ret)
			return ret;
	}
	ret = visfx_fifo_reserve(vfx, 19);
	if (ret)
		return ret;

	visfx_wr(vfx, VISFX_DMA_600, 0);
	visfx_wr(vfx, VISFX_BYTE_LANE_R, VISFX_LANE_DEFAULT);
	visfx_wr(vfx, VISFX_BYTE_LANE_W, VISFX_LANE_DEFAULT);
	visfx_wr(vfx, 0xb08044, VISFX_LANE_DEFAULT);
	visfx_wr(vfx, 0xb08048, VISFX_LANE_DEFAULT);
	visfx_wr(vfx, 0xb08008, 0x35);
	visfx_wr(vfx, 0xb0800c, 0x99);
	visfx_wr(vfx, 0xa00858, 0);
	visfx_wr(vfx, 0xa00404, 1);
	visfx_wr(vfx, VISFX_ROP, 0);
	visfx_wr(vfx, 0xb08004, 0);
	visfx_wr64(vfx, VISFX_CLIP_MIN, ((u64)VISFX_XY(0, 0) << 32) |
		   VISFX_XY(vfx->width, vfx->height));
	visfx_wr(vfx, VISFX_PIX_OFFSET, 0);
	visfx_wr(vfx, VISFX_CLIP_REC, 0);
	visfx_wr(vfx, VISFX_OP_MARK, 0);
	visfx_wr(vfx, 0x921120, 0x00080000);
	visfx_wr(vfx, 0x8e5800, 0);
	visfx_wr(vfx, VISFX_FASTCLEAR_MODE, 0);
	if (visfx_xinit && vfx->card_mem)
		visfx_wr(vfx, VISFX_CLIP_BMAP, vfx->static_surf[3].bmap);
	visfx_wr(vfx, 0x9211cc, 0);

	return visfx_wait_idle(vfx);
}

/* clip extents in 0xac1050/0xac1054 straight from an X BoxRec */
static void visfx_set_clip(struct visfx_device *vfx, u32 x, u32 y, u32 w, u32 h)
{
	visfx_wr64(vfx, VISFX_CLIP_MIN, ((u64)VISFX_XY(x, y) << 32) |
		   VISFX_XY(x + w, y + h));
}

/* legoSolid_PolyFillRect, one rectangle, GXcopy, all planes */
int visfx_fill_rect(struct visfx_device *vfx, const struct visfx_surface *dst,
		    u32 x, u32 y, u32 w, u32 h, u32 pixel)
{
	int ret;

	if (!w || !h)
		return 0;
	ret = visfx_fifo_reserve(vfx, 14);
	if (ret)
		return ret;

	visfx_wr(vfx, VISFX_OP_MARK, VISFX_OP_BEGIN);
	visfx_wr(vfx, VISFX_PMASK, 0xffffffff);
	visfx_wr(vfx, VISFX_FG, pixel);
	visfx_wr(vfx, VISFX_REG_9211E8, 0);
	visfx_wr(vfx, VISFX_DST_BMAP, dst->bmap);
	visfx_wr(vfx, VISFX_CMD, VISFX_CMD_SOLID);
	visfx_wr(vfx, VISFX_ENGINE_CTRL, 0);
	visfx_wr(vfx, VISFX_PIX_OFFSET, 0);
	visfx_set_clip(vfx, x, y, w, h);
	visfx_wr(vfx, VISFX_CLIP_REC, 0);
	visfx_wr(vfx, VISFX_RECT_DST, VISFX_XY(x, y));
	visfx_wr(vfx, VISFX_RECT_FILL, VISFX_XY(w, h));
	visfx_wr(vfx, VISFX_OP_MARK, 0);
	return 0;
}

/*
 * 32 bpp image pixel as 0x00RRGGBB, the LUT data layout (inferred for
 * image buffers, default byte lanes).
 */
static inline u32 visfx_pixel(const void *p, u32 drm_format)
{
	/* BGRX8888 is XRGB in host (big endian) order */
	if (drm_format == DRM_FORMAT_BGRX8888)
		return *(const u32 *)p & 0x00ffffff;
	return le32_to_cpup(p) & 0x00ffffff;
}

/*
 * legoVmToFb_FullDepthBlt: destination corners, then per row a start word
 * row << 16 and the row's pixels as 64 bit stores upward from 0xa60000.
 */
int visfx_upload_rect(struct visfx_device *vfx, const struct visfx_surface *dst,
		      u32 x, u32 y, u32 w, u32 h, const void *src, u32 pitch,
		      u32 drm_format)
{
	u32 row, i;
	int ret;

	if (!w || !h)
		return 0;
	if (w * 4 > VISFX_HOST_DATA_SIZE)
		return -EINVAL;
	ret = visfx_fifo_reserve(vfx, 9);
	if (ret)
		return ret;

	visfx_wr(vfx, VISFX_CMD, VISFX_CMD_FMT(dst->fmt));
	visfx_wr(vfx, VISFX_PMASK, 0xffffffff);
	visfx_wr(vfx, VISFX_PIX_OFFSET, 0);
	visfx_wr(vfx, VISFX_CLIP_MIN, VISFX_XY(x, y));
	visfx_wr(vfx, VISFX_CLIP_MAX, VISFX_XY(x + w, y + h));
	visfx_wr(vfx, VISFX_CLIP_REC, 0);
	visfx_wr(vfx, VISFX_ROP, 0);
	visfx_wr(vfx, VISFX_REG_9211E8, 0);
	visfx_wr(vfx, VISFX_DST_BMAP, dst->bmap);

	for (row = 0; row < h; row++) {
		const u8 *s = src + row * pitch;

		ret = visfx_fifo_reserve(vfx, 1);
		if (ret)
			return ret;
		visfx_wr(vfx, VISFX_HOST_WRITE, row << 16);

		for (i = 0; i < w; i += 2) {
			u64 q = (u64)visfx_pixel(s + 4 * i, drm_format) << 32;

			if (i + 1 < w)
				q |= visfx_pixel(s + 4 * (i + 1), drm_format);
			if (!(i & 31)) {
				ret = visfx_fifo_reserve(vfx, 32);
				if (ret)
					return ret;
			}
			visfx_wr64(vfx, VISFX_HOST_DATA + 4 * i, q);
		}
	}
	return 0;
}

void visfx_set_video(struct visfx_device *vfx, u8 ctrl)
{
	vfx->video_ctrl = ctrl;
	if (!visfx_fifo_reserve(vfx, 1))
		visfx_wr(vfx, VISFX_VIDEO_CTRL, ctrl);
}

/* legoLoadLut: control word with LUT and index, then 0x00RRGGBB; NULL: linear */
void visfx_load_lut(struct visfx_device *vfx, unsigned int lut,
		    const struct drm_color_lut *c, unsigned int n)
{
	unsigned int i;
	u32 v;

	for (i = 0; i < n; i++) {
		if (visfx_fifo_reserve(vfx, 2))
			return;
		if (c)
			v = (c[i].red >> 8) << 16 | (c[i].green >> 8) << 8 | c[i].blue >> 8;
		else
			v = i << 16 | i << 8 | i;
		visfx_wr(vfx, VISFX_LUT_CTRL, VISFX_LUT_CTRL_WRITE | VISFX_LUT_SEL(lut) | i);
		visfx_wr(vfx, VISFX_LUT_DATA, v);
	}
}
