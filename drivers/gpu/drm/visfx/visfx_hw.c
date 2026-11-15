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
#include <linux/ktime.h>
#include <linux/module.h>

#include <video/sticore.h>
#include <linux/unaligned.h>

#include <drm/drm_color_mgmt.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_modes.h>
#include <drm/drm_print.h>
#include <drm/visfx_drm.h>

#include "visfx_drv.h"

static uint visfx_screen_bmap;
module_param_named(screen_bmap, visfx_screen_bmap, uint, 0444);
MODULE_PARM_DESC(screen_bmap, "Buffer map descriptor of the screen, overrides screen_buf");

static int visfx_screen_fmt = -1;
module_param_named(screen_fmt, visfx_screen_fmt, int, 0444);
MODULE_PARM_DESC(screen_fmt, "2D format code (command bits 26..24) of the screen (default: 2 at 8 bpp, 0 at 32 bpp)");

static bool visfx_recover;
module_param_named(recover, visfx_recover, bool, 0644);
MODULE_PARM_DESC(recover, "Reset the chip as the ROM's excep_hdlr clr_be does after a fault or hang (default off)");

#ifndef CONFIG_64BIT
bool visfx_store64 = true;
module_param_named(store64, visfx_store64, bool, 0444);
MODULE_PARM_DESC(store64, "32 bit kernels: 64 bit FIFO window and data port stores through an FP register, as HP's fstd,o (default on; off: word stores)");

/* one doubleword bus store; %fr22 of the interrupted context is kept */
void visfx_fstd(void __iomem *addr, u64 val)
{
	u64 save __aligned(8), v __aligned(8) = val;
	unsigned long flags;

	local_irq_save(flags);
	asm volatile("fstds %%fr22,0(%0)\n\t"
		     "fldds 0(%1),%%fr22\n\t"
		     "fstds %%fr22,0(%2)\n\t"
		     "fldds 0(%0),%%fr22"
		     : : "r" (&save), "r" (&v), "r" (addr) : "memory");
	local_irq_restore(flags);
}

/* n doubleword stores to consecutive addresses, %fr22 saved once */
void visfx_fstd_burst(void __iomem *addr, const u64 *q, unsigned int n)
{
	u64 save __aligned(8);
	unsigned long flags;
	unsigned int i;

	local_irq_save(flags);
	asm volatile("fstds %%fr22,0(%0)" : : "r" (&save) : "memory");
	for (i = 0; i < n; i++)
		asm volatile("fldds 0(%0),%%fr22\n\t"
			     "fstds %%fr22,0(%1)"
			     : : "r" (&q[i]), "r" (addr + 8 * i) : "memory");
	asm volatile("fldds 0(%0),%%fr22" : : "r" (&save) : "memory");
	local_irq_restore(flags);
}
#endif

/* ROM idle wait: 0x80000 polls; ROM flow_ctrl: 0xfffff polls */
#define VISFX_IDLE_TIMEOUT_US	500000
#define VISFX_FIFO_TIMEOUT_US	500000
#define VISFX_FIFO_SLACK	10
#define VISFX_FIFO_STRETCH	0x300	/* cycle stretch threshold 0x2cb028 */
#define VISFX_FIFO_LOW_WATER	0x3e8	/* low water count 0x2cb020 */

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
		if (visfx_recover && !vfx->resetting)
			visfx_hw_reset(vfx);
		return -EIO;
	}
	return 0;
}

/*
 * ROM helper 0x599c for the geometry / raster clocks: p0, p1, p0 | strobe,
 * then per 0x2491c0 bits 31..26 an idle wait and three zero stores to
 * 0xca8000 instead of a lock poll (the store target pattern is inferred).
 */
static void visfx_ga_pll(struct visfx_device *vfx, u32 reg, u32 p0, u32 p1)
{
	u32 i, n;

	visfx_wr(vfx, reg, p0);
	mdelay(10);
	visfx_wr(vfx, reg, p1);
	mdelay(10);
	visfx_wr(vfx, reg, p0 | 0x10000);
	mdelay(10);
	n = visfx_rd(vfx, VISFX_HW_CONFIG) >> 26;
	for (i = 0; i < n; i++) {
		u32 st;

		if (readx_poll_timeout_atomic(__raw_readl, vfx->regs + VISFX_STATUS, st,
					      !(st & VISFX_STATUS_BUSY), 1, VISFX_IDLE_TIMEOUT_US))
			return;
		visfx_wr(vfx, 0xca8000, 0);
		visfx_wr(vfx, 0xca8000, 0);
		visfx_wr(vfx, 0xca8000, 0);
	}
}

/*
 * excep_hdlr clr_be: chip reset (ROM 0x5b34: 0x249000 = 0x100 until it
 * reads back, 0x249080 = 0x30000, enables back without 0x2000, 0xa00818 = 0)
 * and, if 0x2491c0 bits 15..12 are set, the 0xcb4038 / 0xcb4030 clocks again
 * from the ROM's PLL config table (user data + 0x34 / + 0x44).
 */
static int visfx_hw_reset_once(struct visfx_device *vfx);

int visfx_hw_reset(struct visfx_device *vfx)
{
	int ret;

	if (vfx->resetting)
		return -EBUSY;
	vfx->resetting = true;
	ret = visfx_hw_reset_once(vfx);
	vfx->resetting = false;
	return ret;
}

static int visfx_hw_reset_once(struct visfx_device *vfx)
{
	const struct sti_rom *raw = vfx->sti->rom ? vfx->sti->rom->raw : NULL;
	u32 saved, v;
	int ret;

	drm_warn(&vfx->drm, "chip reset, status 0x%08x\n", visfx_rd(vfx, VISFX_STATUS));
	saved = visfx_rd(vfx, VISFX_INT_CTRL) & ~(VISFX_INT_PENDING | VISFX_INT_EOI);
	visfx_wr_sys(vfx, VISFX_INT_CTRL, VISFX_INT_RESET);
	ret = readx_poll_timeout_atomic(__raw_readl, vfx->regs + VISFX_INT_CTRL, v,
					v & VISFX_INT_RESET, 1, VISFX_IDLE_TIMEOUT_US);
	if (ret) {
		drm_err(&vfx->drm, "chip reset not acknowledged\n");
		return ret;
	}
	visfx_wr_sys(vfx, 0x249080, 0x30000);
	visfx_wr_sys(vfx, VISFX_INT_CTRL, saved & ~VISFX_INT_BE_ACTIVE);
	visfx_wr(vfx, VISFX_PIX_OFFSET, 0);
	if ((visfx_rd(vfx, VISFX_HW_CONFIG) & 0xf000) && raw && raw->user_data_addr) {
		const u8 *t = (const u8 *)raw + raw->user_data_addr;

		visfx_ga_pll(vfx, 0xcb4038, get_unaligned_be32(t + 0x34),
			     get_unaligned_be32(t + 0x38));
		visfx_ga_pll(vfx, 0xcb4030, get_unaligned_be32(t + 0x44),
			     get_unaligned_be32(t + 0x48));
	}
	if (visfx_rd(vfx, VISFX_STATUS) & VISFX_STATUS_FAULT) {
		drm_err(&vfx->drm, "fault persists after reset\n");
		return -EIO;
	}
	vfx->dead = false;
	vfx->fifo_free = 0;
	vfx->fifo_ptr = 0;
	vfx->fifo_nq = 0;
	vfx->fifo_half_valid = false;
	vfx->stream_pending = false;
	vfx->ctx_owner = NULL;
	ret = visfx_hw_init(vfx);
	drm_info(&vfx->drm, "chip reset %s\n", ret ? "failed" : "done");
	return ret;
}

/*
 * As the ROM's flow_ctrl helper: n register writes need 2n + 10 free
 * entries in 0x641440; the count read is cached and consumed by 2n.
 */
int visfx_fifo_reserve(struct visfx_device *vfx, unsigned int n)
{
	/*
	 * 32 bit stores: 2 entries per word.  64 bit stores: 4 entries per doubleword and above
	 * the cycle stretch threshold 0x2cb028, refilled to the low water 0x2cb020 (docs/sync.md):
	 * a FIFO filled deeper latched the bus error on the C3700
	 */
	const bool wide = visfx_fifo_wide_stores();
	u32 cost = wide ? 4 * DIV_ROUND_UP(n, 2) : 2 * n;
	u32 need = cost + (wide ? VISFX_FIFO_STRETCH + VISFX_FIFO_SLACK : VISFX_FIFO_SLACK);
	u32 refill = wide ? max(need, VISFX_FIFO_LOW_WATER + cost) : need;
	u32 free;
	int ret;

	if (vfx->dead)
		return -EIO;
	if (vfx->fifo_free < need) {
		u64 t0 = ktime_get_ns();

		ret = readx_poll_timeout_atomic(__raw_readl, vfx->regs + VISFX_FIFO_FREE,
						free, free >= refill, 1,
						VISFX_FIFO_TIMEOUT_US);
		vfx->st_waits++;
		vfx->st_wait_ns += ktime_get_ns() - t0;
		if (ret) {
			drm_err(&vfx->drm, "FIFO full: %u free, %u needed, status 0x%08x\n",
				free, need, visfx_rd(vfx, VISFX_STATUS));
			vfx->dead = true;
			return -EIO;
		}
		vfx->fifo_free = free;
	}
	vfx->fifo_free -= cost;
	return 0;
}

static int visfx_screen_buf = -1;
module_param_named(screen_buf, visfx_screen_buf, int, 0444);
MODULE_PARM_DESC(screen_buf, "fbm buffer 0..4 the screen is drawn to (default: 1, image A, with xinit=1, else the ROM's console surface)");

static bool visfx_xinit = true;
module_param_named(xinit, visfx_xinit, bool, 0444);
MODULE_PARM_DESC(xinit, "Set up the X server's 32 bpp layout: video buffer registers, attribute tables and planes, LUT 0 (default on; off: the ROM's 8 bpp console, uploads to it hang on the FX5)");

/* monitor records in STI region 0 (docs/mode-setting.md) */
static const u32 visfx_mon_records[VISFX_NUM_MON_RECORDS] = { 0x60000, 0x50000, 0x40000 };
static const char visfx_mon_magic[] = "VALID USER HEADER";

u32 visfx_mon_record_addr(unsigned int i)
{
	return visfx_mon_records[i];
}

bool visfx_mon_valid(struct visfx_device *vfx, u32 rec)
{
	char magic[20];
	unsigned int i;

	for (i = 0; i < sizeof(magic); i += 4)
		put_unaligned_be32(visfx_flash_rd(vfx, rec + i), magic + i);
	return !memcmp(magic, visfx_mon_magic, sizeof(visfx_mon_magic) - 1);
}

/* the valid record of the boot size (+0x22 width, +0x24 height) */
void visfx_find_mon_record(struct visfx_device *vfx)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(visfx_mon_records); i++) {
		u32 rec = visfx_mon_records[i];

		if (!visfx_mon_valid(vfx, rec))
			continue;
		if ((visfx_flash_rd(vfx, rec + 0x20) & 0xffff) != vfx->width ||
		    visfx_flash_rd(vfx, rec + 0x24) >> 16 != vfx->height)
			continue;
		vfx->mon_rec = rec;
		return;
	}
	drm_warn(&vfx->drm, "no valid monitor record for %ux%u\n", vfx->width, vfx->height);
}

/* init_graph loads record +0x54 into 0x800320 / 0xa008a0: the console surface */
static u32 visfx_console_bmap(struct visfx_device *vfx)
{
	u32 bmap;

	if (vfx->cur_timing >= 0)
		return vfx->timings[vfx->cur_timing].console_bmap;
	if (!vfx->mon_rec)
		return 0;
	bmap = visfx_flash_rd(vfx, vfx->mon_rec + 0x54);
	drm_info(&vfx->drm, "monitor record 0x%x: console surface 0x%08x\n", vfx->mon_rec, bmap);
	return bmap;
}

/*
 * The screen: the ROM's console surface (8 bpp) as long as the video buffer
 * registers are the ROM's, fbm 1 (the X server's 32 bpp image A, 0x800320)
 * with xinit=1.  2D format 0 is inferred for both.
 */
int visfx_screen_surface(struct visfx_device *vfx)
{
	static const u8 kind_cpp[4] = { 1, 2, 4, 0 };
	int buf = visfx_screen_buf;

	vfx->screen.fmt = 0;
	vfx->screen.bmap = visfx_screen_bmap;
	if (!vfx->screen.bmap) {
		if (buf < 0 && visfx_xinit)
			buf = VISFX_STATIC_IMAGE;
		if (buf >= 0 && buf < VISFX_NUM_STATIC && vfx->static_surf[buf].bmap)
			vfx->screen.bmap = vfx->static_surf[buf].bmap;
		else if (buf < 0)
			vfx->screen.bmap = visfx_console_bmap(vfx);
	}
	if (!vfx->screen.bmap) {
		drm_warn(&vfx->drm, "screen buffer unknown (screen_bmap=, screen_buf=): display updates off\n");
		return -ENODEV;
	}
	vfx->screen_cpp = kind_cpp[vfx->screen.bmap & 3];
	if (vfx->screen_cpp != 1 && vfx->screen_cpp != 4) {
		drm_warn(&vfx->drm, "screen buffer map 0x%08x: %u bytes/pixel unsupported\n",
			 vfx->screen.bmap, vfx->screen_cpp);
		vfx->screen.bmap = 0;
		return -ENODEV;
	}
	/* 1 byte per pixel takes X's 8 bit overlay path (format 2, packed), inferred */
	if (visfx_screen_fmt >= 0)
		vfx->screen.fmt = visfx_screen_fmt;
	else
		vfx->screen.fmt = vfx->screen_cpp == 1 ? VISFX_FMT_OVERLAY : VISFX_FMT_IMAGE;
	drm_info(&vfx->drm, "screen buffer map 0x%08x, %u bpp, 2D format %u\n",
		 vfx->screen.bmap, vfx->screen_cpp * 8, vfx->screen.fmt);
	return 0;
}

bool visfx_xinit_wanted(void)
{
	return visfx_xinit;
}

bool visfx_console_layout(struct visfx_device *vfx)
{
	return !visfx_xinit && !visfx_screen_bmap && visfx_screen_buf < 0;
}

/* STI sti_util op 3: idle, bracket with 0x24b00c / 0xac1020 unless 0x800040 bit 25 */
int visfx_sti_reg_write(struct visfx_device *vfx, u32 reg, u32 val)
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

	ret = visfx_sti_reg_write(vfx, 0x800244, vfx->static_surf[VISFX_STATIC_ATTR].bmap) ?:
	      visfx_sti_reg_write(vfx, 0x800320, vfx->static_surf[VISFX_STATIC_IMAGE].bmap);
	if (ret)
		return ret;
	visfx_wr(vfx, VISFX_CLIP_BMAP, vfx->static_surf[VISFX_STATIC_CLIP].bmap);
	ret = visfx_sti_reg_write(vfx, 0x800270, vfx->static_surf[VISFX_STATIC_OVERLAY].bmap) ?:
	      visfx_sti_reg_write(vfx, 0x800324, vfx->static_surf[VISFX_STATIC_IMAGE_B].bmap) ?:
	      visfx_sti_reg_write(vfx, 0x800240, 0x81030002) ?:
	      visfx_sti_reg_write(vfx, 0x800268, 0);
	if (ret)
		return ret;
	/* legoRegisterWindow: right eye fbm 5 / 6 through op 3 */
	if (visfx_stereo_buffers(vfx)) {
		ret = visfx_sti_reg_write(vfx, 0x800078, vfx->right[0].bmap) ?:
		      visfx_sti_reg_write(vfx, 0x80007c, vfx->right[1].bmap);
		if (ret)
			return ret;
	}
	visfx_wr(vfx, VISFX_PLANE_MASK, 0xff);
	visfx_wr(vfx, VISFX_VIDEO_CTRL, VISFX_VIDEO_ON);
	return 0;
}

/*
 * legoClipPlanePaint over the whole screen: bit 7 of every clip plane pixel
 * gates all 2D writes (1 = writable); X never paints it, our fills found it
 * random.  Boxes of up to 0x5f rows per store.
 */
static int visfx_clip_planes_paint(struct visfx_device *vfx, bool on)
{
	const struct visfx_surface *cp = &vfx->static_surf[VISFX_STATIC_CLIP];
	u32 y, h;
	int ret;

	if (!cp->bmap)
		return 0;
	ret = visfx_fifo_reserve(vfx, 10);
	if (ret)
		return ret;
	visfx_wr64(vfx, VISFX_CLIP_MIN, VISFX_XY(vfx->max_w, vfx->max_h));
	visfx_wr(vfx, VISFX_PIX_OFFSET, 0);
	visfx_wr(vfx, VISFX_CLIP_REC, 0);
	visfx_wr(vfx, VISFX_ENGINE_CTRL, 0);
	visfx_wr(vfx, VISFX_PMASK, cp->bmap & 3 ? VISFX_CLIP_BIT : VISFX_CLIP_BIT * 0x01010101u);
	visfx_wr(vfx, VISFX_FG, on ? VISFX_CLIP_BIT : 0);
	visfx_wr(vfx, VISFX_REG_9211E8, 0);
	visfx_wr(vfx, VISFX_DST_BMAP, cp->bmap);
	visfx_wr(vfx, VISFX_CMD, VISFX_CMD_CLIP_PAINT);
	for (y = 0; y < vfx->max_h; y += h) {
		h = min(vfx->max_h - y, (u32)VISFX_RECT_BOX_ROWS);
		ret = visfx_fifo_reserve(vfx, 2);
		if (ret)
			return ret;
		visfx_wr(vfx, VISFX_RECT_BOX, VISFX_XY(0, y));
		visfx_wr(vfx, VISFX_RECT_BOX + 4, VISFX_XY(vfx->max_w, h));
	}
	return 0;
}

/*
 * legoInitializeAttributes and the root window (docs/x-attr.md section 7):
 * clear the 8 attribute table entries, attribute index 0 = 24 bit image on
 * LUT 0 showing buffer 0, attribute planes filled with nibble 0.
 */
static int visfx_init_attributes(struct visfx_device *vfx)
{
	unsigned int i;
	int ret;

	ret = visfx_fifo_reserve(vfx, 3 * VISFX_ATTR_ENTRIES);
	if (ret)
		return ret;
	for (i = 0; i < VISFX_ATTR_ENTRIES; i++) {
		visfx_wr(vfx, VISFX_ATTR_EXTRA + 4 * i, 0);
		visfx_wr(vfx, VISFX_ATTR_TABLE + 4 * i, 0);
		visfx_wr(vfx, VISFX_ATTR_DBUF + 4 * i, 0);
	}
	ret = visfx_sti_reg_write(vfx, 0x800260, 0x02000000) ?: visfx_fifo_reserve(vfx, 5);
	if (ret)
		return ret;
	visfx_wr(vfx, 0x800264, 2);
	visfx_wr(vfx, 0x80026c, 0);
	visfx_wr(vfx, VISFX_ATTR_TABLE, VISFX_ATTR_IMAGE24_LUT0);
	visfx_wr(vfx, VISFX_ATTR_DBUF, 0);
	visfx_wr(vfx, VISFX_ATTR_EXTRA, 0);
	ret = visfx_fill_rect(vfx, &vfx->static_surf[VISFX_STATIC_ATTR], 0, 0,
			      vfx->max_w, vfx->max_h, 0);
	if (ret)
		return ret;
	/* legoInitColormapRegs, both screen options off */
	ret = visfx_fifo_reserve(vfx, 3);
	if (ret)
		return ret;
	visfx_wr(vfx, 0x800264, 0x00010002);
	visfx_wr(vfx, 0x800248, 0);
	visfx_wr(vfx, 0x80024c, 0);
	visfx_load_lut(vfx, 0, NULL, 256);
	/* the overlay planes are always scanned out on top: transparent */
	if (vfx->static_surf[VISFX_STATIC_OVERLAY].bmap)
		return visfx_overlay_hw_init(vfx);
	return 0;
}

/* constant part of LegoScreen::setupHardware */
int visfx_hw_init(struct visfx_device *vfx)
{
	int ret;

	ret = visfx_wait_idle(vfx);
	if (ret)
		return ret;
	if (visfx_xinit && vfx->static_surf[VISFX_STATIC_IMAGE].bmap) {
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
	if (visfx_xinit && vfx->static_surf[VISFX_STATIC_IMAGE].bmap)
		visfx_wr(vfx, VISFX_CLIP_BMAP, vfx->static_surf[VISFX_STATIC_CLIP].bmap);
	visfx_wr(vfx, 0x9211cc, 0);

	if (visfx_xinit && vfx->static_surf[VISFX_STATIC_IMAGE].bmap) {
		ret = visfx_clip_planes_paint(vfx, true) ?: visfx_init_attributes(vfx);
		if (ret)
			return ret;
	}
	return visfx_wait_idle(vfx);
}

/* clip min / max corners 0xac1050 / 0xac1054, straight from an X BoxRec */
static void visfx_set_clip(struct visfx_device *vfx, u32 x, u32 y, u32 w, u32 h)
{
	visfx_wr64(vfx, VISFX_CLIP_MIN, ((u64)VISFX_XY(x, y) << 32) |
		   VISFX_XY(x + w, y + h));
}

/* legoSolid_PolyFillRect, one rectangle, GXcopy, all planes */
int visfx_fill_rect(struct visfx_device *vfx, const struct visfx_surface *dst,
		    u32 x, u32 y, u32 w, u32 h, u32 pixel)
{
	return visfx_fill_rect_mask(vfx, dst, x, y, w, h, pixel, 0xffffffff);
}

int visfx_fill_rect_mask(struct visfx_device *vfx, const struct visfx_surface *dst,
			 u32 x, u32 y, u32 w, u32 h, u32 pixel, u32 pmask)
{
	int ret;

	if (!w || !h)
		return 0;
	ret = visfx_fifo_reserve(vfx, 14);
	if (ret)
		return ret;

	visfx_wr(vfx, VISFX_OP_MARK, VISFX_OP_BEGIN);
	visfx_wr(vfx, VISFX_PMASK, pmask);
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
	/* BGRX8888 is XRGB in host (big endian) order; 0: raw words */
	if (!drm_format)
		return *(const u32 *)p;
	if (drm_format == DRM_FORMAT_BGRX8888)
		return *(const u32 *)p & 0x00ffffff;
	return le32_to_cpup(p) & 0x00ffffff;
}

/*
 * 8 bpp rows (docs/x-2d.md): format 2 (overlay) destinations take 8 pixels
 * per 64 bit store, leftmost in the MSB, under byte lanes 0xe4e4e4e4;
 * others take one pixel per 32 bit word (bits 7..0), two per store.
 */
static int visfx_upload_row8(struct visfx_device *vfx, const u8 *s, u32 w, bool packed)
{
	u32 i, step = packed ? 8 : 2;
	int ret;

	if (packed) {
		ret = visfx_fifo_reserve(vfx, 1);
		if (ret)
			return ret;
		visfx_wr(vfx, VISFX_BYTE_LANE_W, VISFX_LANE_24);
	}
	for (i = 0; i < w; i += step) {
		u64 q = 0;
		u32 j;

		if (!(i & (16 * step - 1))) {
			ret = visfx_fifo_reserve(vfx, 32);
			if (ret)
				return ret;
		}
		if (packed && i + 8 <= w)
			q = get_unaligned_be64(s + i);
		else
			for (j = 0; j < step; j++)
				q = q << (packed ? 8 : 32) | (i + j < w ? s[i + j] : 0);
		visfx_wr64(vfx, VISFX_HOST_DATA + i * 8 / step, q);
	}
	return 0;
}

static int visfx_upload_row32(struct visfx_device *vfx, const u8 *s, u32 w, u32 drm_format)
{
	u32 i;
	int ret;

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
	return 0;
}

/*
 * legoVmToFb_FullDepthBlt: origin in 0xa00818, the rectangle as clip
 * corners, then per row a start word row << 16 and the row's pixels as
 * 64 bit stores upward from 0xa60000 (the engine streams from origin + row).
 */
int visfx_upload_rect(struct visfx_device *vfx, const struct visfx_surface *dst,
		      u32 x, u32 y, u32 w, u32 h, const void *src, u32 pitch,
		      u32 drm_format)
{
	u32 cpp = drm_format == DRM_FORMAT_C8 ? 1 : 4;
	u32 row;
	int ret;

	if (!w || !h)
		return 0;
	if (round_up(w * 4, 8) > VISFX_HOST_DATA_SIZE)
		return -EINVAL;
	ret = visfx_fifo_reserve(vfx, 10);
	if (ret)
		return ret;

	visfx_wr(vfx, VISFX_OP_MARK, VISFX_OP_BEGIN);
	visfx_wr(vfx, VISFX_CMD, VISFX_CMD_FMT(dst->fmt));
	visfx_wr(vfx, VISFX_PMASK, 0xffffffff);
	visfx_wr(vfx, VISFX_PIX_OFFSET, VISFX_YX(x, y));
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
		ret = cpp == 1 ? visfx_upload_row8(vfx, s, w, dst->fmt == VISFX_FMT_OVERLAY) :
				 visfx_upload_row32(vfx, s, w, drm_format);
		if (ret)
			return ret;
	}
	ret = visfx_fifo_reserve(vfx, 2);
	if (ret)
		return ret;
	if (cpp == 1 && dst->fmt == VISFX_FMT_OVERLAY)
		visfx_wr(vfx, VISFX_BYTE_LANE_W, VISFX_LANE_DEFAULT);
	visfx_wr(vfx, VISFX_OP_MARK, 0);
	return 0;
}

void visfx_set_video(struct visfx_device *vfx, u8 ctrl)
{
	vfx->video_ctrl = ctrl;
	if (!vfx->screen.bmap)
		return;
	if (!visfx_fifo_reserve(vfx, 1))
		visfx_wr(vfx, VISFX_VIDEO_CTRL, ctrl);
}

/* legoLoadLut: control word with LUT and index, then 0x00RRGGBB; NULL: linear */
void visfx_load_lut(struct visfx_device *vfx, unsigned int lut,
		    const struct drm_color_lut *c, unsigned int n)
{
	unsigned int i;
	u32 v;

	if (!vfx->screen.bmap)
		return;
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

/*
 * legoStereoSyncControl: 0x800048 bit 24 (stereo) set and bit 25 cleared,
 * 70 ms, then bit 25 up to 1920 pixels wide and 30 ms; off clears both,
 * 30 ms.  Bit 26 is always cleared.  The waits are HP's 0x8000b8 timer
 * counts at 20.25 MHz.
 */
static int visfx_stereo(struct visfx_device *vfx, bool on)
{
	u32 v;
	int ret;

	ret = visfx_wait_idle(vfx);
	if (ret)
		return ret;
	v = visfx_rd(vfx, VISFX_STEREO_CTRL) & ~VISFX_STEREO_BIT26;
	if (!on) {
		visfx_wr(vfx, VISFX_STEREO_CTRL, v & ~(VISFX_STEREO_ON | VISFX_STEREO_STAGE2));
		msleep(30);
		return 0;
	}
	if (!(v & VISFX_STEREO_ON)) {
		v = (v | VISFX_STEREO_ON) & ~VISFX_STEREO_STAGE2;
		visfx_wr(vfx, VISFX_STEREO_CTRL, v);
		msleep(70);
	}
	if (vfx->width <= 1920 && !(v & VISFX_STEREO_STAGE2)) {
		visfx_wr(vfx, VISFX_STEREO_CTRL, v | VISFX_STEREO_STAGE2);
		msleep(30);
	}
	return visfx_wait_idle(vfx);
}

/* the display attribute table: X's paintAttrVal / paintDattrVal, direct stores */
int visfx_ioctl_attr(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct visfx_device *vfx = to_visfx(drm);
	struct drm_visfx_attr *args = data;
	u32 known = VISFX_ATTR_SET_ATTR | VISFX_ATTR_SET_DBUF | VISFX_ATTR_SCANWIN |
		    VISFX_ATTR_SET_STEREO;
	int ret;

	if (!args->flags || (args->flags & ~known) ||
	    (!(args->flags & VISFX_ATTR_SET_STEREO) && args->index >= VISFX_ATTR_ENTRIES))
		return -EINVAL;
	if (!vfx->screen.bmap)
		return -ENODEV;
	mutex_lock(&vfx->hw_lock);
	ret = visfx_direct_begin(vfx) ?: visfx_fifo_reserve(vfx, 3);
	if (!ret && (args->flags & VISFX_ATTR_SET_ATTR))
		visfx_wr(vfx, VISFX_ATTR_TABLE + 4 * args->index, args->attr);
	if (!ret && (args->flags & VISFX_ATTR_SET_DBUF)) {
		if (args->flags & VISFX_ATTR_SCANWIN)
			visfx_wr(vfx, VISFX_SCAN_WINDOW,
				 (u32)max(args->y1 - 2, 0) << 16 | (u32)(args->y2 + 2));
		visfx_wr(vfx, VISFX_ATTR_DBUF + 4 * args->index, args->dbuf);
	}
	if (!ret && (args->flags & VISFX_ATTR_SET_STEREO))
		ret = visfx_stereo(vfx, args->stereo);
	mutex_unlock(&vfx->hw_lock);
	return ret;
}
