// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT (MGRAS) DRM/KMS driver: Octane IMPACTSR (HQ4, XIO platform
 * device "impact") and Indigo2 IMPACT (HQ3, GIO id 0x10).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Hardware sequences from drivers/video/fbdev/impact.c (Skowronek, Fuerst,
 * Dickgreber, Bogendoerfer, Kinard) and the IRIX 6.5.22 RE notes.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_drv.h>
#include <drm/drm_fbdev_shmem.h>
#include <drm/drm_file.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_print.h>

#include "impact_drv.h"

#ifdef IMPACT_GIO
#include <asm/gio_device.h>
#endif

static bool boardinfo = true;
module_param(boardinfo, bool, 0444);
MODULE_PARM_DESC(boardinfo, "RSS count and TRAM size from the board configuration bits (MgrasGatherInfo) [S] (default on)");

static unsigned int ge_rev;
module_param(ge_rev, uint, 0444);
MODULE_PARM_DESC(ge_rev, "GE revision as IRIX gfxinfo prints it (GE11 rev A = 1, B = 2, GE12 >= 3): board name, the GE start operand and, on Product ID 0/1 boards, the _revB microcode (default 0: the GE-alive program's answer at 0x28004 low byte when ge_reset=1 ran it: 0x15 on an unreset MXI, 3 after the attach sequence [T hw])");

static int bufpio_adj;
module_param(bufpio_adj, int, 0444);
MODULE_PARM_DESC(bufpio_adj, "Indigo2 CFIFO high water 0x20 (IP28) / 0x24 (IP22) - 2 * n as IRIX ip22_bufpio_adjustment [T IP28, S IP22; IRIX's n = 3 condition on IP22 not decoded], 2 = the fbdev value 0x20 on IP22 (default 0)");

static bool vendor_port;
module_param(vendor_port, bool, 0444);
MODULE_PARM_DESC(vendor_port, "HQ4 user command port at the IRIX offset +0x120400 instead of the fbdev +0x020400 before the GE is started; after GFX_START the IRIX port is used always (default off)");

static const struct impact_chip impact_hq4 = {
	.name = "IMPACTSR (HQ4)",
	.hq = 4,
	.status = IMP4_STATUS,
	.fifostatus = IMP4_FIFOSTATUS,
	.giostatus = IMP4_GIOSTATUS,
	.dmabusy = IMP4_DMABUSY,
	.flags = IMP4_FLAGS,
	.flags_clr = IMP4_FLAGS_CLR,
	.cfifo = IMP4_CFIFO,
	.cfifop = IMP4_CFIFOP,
	.cfifo_vendor = IMP4_CFIFO_VENDOR,
	.fifo_reg = { 0x040000, 0x040008, 0x040010, 0x040020, 0x040028, 0x040030 },
	.fifo_val = { 0x47, 0x14, 0x64, 0x40, 0x10, 0 },
	.cnt_mask = 0xff,
	.cfifo_max = 128,
	.xmap = IMP4_XMAP,
	.vc3 = IMP4_VC3,
	.rss = 0x02c000,
	.dac_index = IMP4_DAC_INDEX,
	.dac_data = IMP4_DAC_DATA,
	.dispen = 0x070d88,
	.monitor_id = IMP4_MONITOR_ID,
	.hq_cfg0 = IMP4_HQ_CTL0,
	.hq_cfg1 = IMP4_HQ_CTL1,
	.pools = 5,
	.kp_484 = true,
	.xio = true,
	.dcb_halved = true,
	.pp1_upload = 0x6300,
	.alpha_preload = true,
	.irq = IMPACT_IRQ_XIO,
	.timing = true,
	.ddc = true,
	.dids = true,
	.xmap_mode = true,
	.gamma = true,
	.cmap = true,
	.cursor = true,
	.ge = true,
	.pcd = IMP4_PCD,
	.clockcfg = IMP4_CLOCKCFG,
	.clk_pll = 0xc8000000,
	.clk_run = 0xe8000000,
	.gamma_addr = IMP4_GAMMA_ADDR,
	.gamma_data = IMP4_GAMMA_DATA,
	.cmap_addr = IMP4_CMAP_ADDR,
	.cmap_data = IMP4_CMAP_DATA,
	.cmap_status = IMP4_CMAP_STATUS,
	.ddc_s0 = IMP4_DDC_S0,
	.ddc_s1 = IMP4_DDC_S1,
	.hq_ucode = IMP4_HQ_UCODE,
	.ge_readback = 0x058230,
	.ge_ucode_data = IMP4_GE_UCODE_DATA,
	.ge_ucode_addr = IMP4_GE_UCODE_ADDR,
	.ctxsw_port = IMP4_CTXSW_PORT,
	.intr_status = IMP4_HQ_INTR_STATUS,
	.intr_ack = IMP4_HQ_INTR_ACK,
	.intr_mask = IMP4_HQ_INTR_MASK,
	.intr_disable = IMP4_HQ_INTR_DISABLE,
	.r11030 = 0x011030,
	.r11038 = 0x011038,
	.r11058 = 0x011058,
	.r60008 = 0x060008,
	.r40088 = 0x040088,
};

#ifdef IMPACT_GIO
/*
 * Indigo2 HQ3 on GIO: the fbdev driver's register map [fbdev: status, FIFO,
 * kernel port, XMAP/VC3/RSS blocks, DAC index/data, DMA tables without the
 * 484 words, VC3 cursor control] and the GIO kernel's (display/IRQ reference
 * §7): DCB devices 0x10000 below the Octane's, mode setting with clock
 * register values 0x40000000/0x60000000 and no PCD, DIDs, gamma and CMAP at
 * those offsets [T IP28 traces equal to IP30 access by access], water marks
 * 0x50020.. [T], FIFO-credit rule [S], interrupt status/acknowledge/enable
 * set/enable clear 0x50008/0x5000c/0x50018/0x5001c on GIO levels 1/2 [T],
 * DMA tables with the end word 0x50900 and none of the HQ4 words [T], GE
 * bring-up, GFX_START and context switch of the GIO kernel (3D §10 [T IP28]).
 * No DDC code exists for Indigo2.
 */
static const struct impact_chip impact_hq3 = {
	.name = "IMPACT (HQ3)",
	.hq = 3,
	.status = 0x070000,
	.fifostatus = 0x070004,
	.giostatus = 0x070100,
	.dmabusy = 0x070104,
	.cfifo = 0x070080,
	.cfifop = 0x050080,
	.fifo_reg = { 0x050020, 0x050024, 0x050028, 0x05002c, 0x050030, 0x050034 },
	.fifo_val = { 0x20, 0x14, 0x64, 0x28, 0x14, 0xfff },
	.cnt_mask = 0x7f,
	.cfifo_max = 64,
	.xmap = 0x061c00,
	.vc3 = 0x062000,
	.rss = 0x07c000,
	.dac_index = 0x061811,
	.dac_data = 0x061910,
	.dispen = 0x060d88,
	.monitor_id = 0x061308,
	.hq_cfg0 = 0x050000,
	.hq_cfg1 = 0x050114,
	.pools = 4,
	.tbl_end = 0x050900,
	.pp1_upload = 0x6200,
	.irq = IMPACT_IRQ_GIO,
	.timing = true,
	.dids = true,
	.xmap_mode = true,
	.gamma = true,
	.cmap = true,
	.cursor = true,
	.clockcfg = 0x062408,
	.clk_pll = 0x40000000,
	.clk_run = 0x60000000,
	.gamma_addr = 0x061810,
	.gamma_data = 0x061890,
	.cmap_addr = 0x060c30,
	.cmap_data = 0x060d18,
	.cmap_status = 0x061208,
	.intr_status = 0x050008,
	.intr_ack = 0x05000c,
	.intr_mask = 0x050018,
	.intr_disable = 0x05001c,
	.ge = true,
	.hq_ucode = 0x040000,
	.ge_ucode_data = 0x050040,
	.ge_ucode_addr = 0x050044,
	.ctxsw_port = IMP3_CTXSW,
	.ge_readback = 0x050230,
	.ge_rb_wait = true,
	.cfifo_tok = 4,
	.r11030 = IMP3_HQ_50010,
	.r11038 = IMP3_HQ_50014,
};
#endif

static int impact_ioctl_getparam(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_device *p = to_impact(drm);
	struct drm_impact_getparam *args = data;
	u32 banks[6];

	if (args->pad)
		return -EINVAL;
	/* DRB_banks of the mode's bank record (DIR §1.6 [T]) */
	if (args->param >= IMPACT_PARAM_DRB_BANK(0) && args->param < IMPACT_PARAM_DRB_BANK(ARRAY_SIZE(banks))) {
		if (args->param - IMPACT_PARAM_DRB_BANK(0) >= impact_mode_drb_banks(p, banks))
			return -EINVAL;
		args->value = banks[args->param - IMPACT_PARAM_DRB_BANK(0)] & 0x3ff;
		return 0;
	}
	if (args->param >= IMPACT_PARAM_GE_SYMBOL(0) &&
	    args->param < IMPACT_PARAM_GE_SYMBOL(IMPACT_GE_SYMBOLS)) {
		if (!p->ge.ge_loaded || !p->ge.symbols)
			return -ENODEV;
		args->value = p->ge.symbols[args->param - IMPACT_PARAM_GE_SYMBOL(0)];
		return 0;
	}
	if (args->param >= IMPACT_PARAM_DID_BANK(0) &&
	    args->param <= IMPACT_PARAM_DID_BANK(p->num_dids)) {
		unsigned long flags;

		spin_lock_irqsave(&p->swap_lock, flags);
		args->value = p->did[args->param - IMPACT_PARAM_DID_BANK(0)].bank;
		spin_unlock_irqrestore(&p->swap_lock, flags);
		return 0;
	}
	switch (args->param) {
	case IMPACT_PARAM_CHIP:
		args->value = p->chip->hq == 4 ? IMPACT_CHIP_HQ4 : IMPACT_CHIP_HQ3;
		break;
	case IMPACT_PARAM_NUM_GE:
		args->value = p->num_ge;
		break;
	case IMPACT_PARAM_NUM_RSS:
		args->value = p->num_rss;
		break;
	case IMPACT_PARAM_FB_WIDTH:
		args->value = p->width;
		break;
	case IMPACT_PARAM_FB_HEIGHT:
		args->value = p->height;
		break;
	case IMPACT_PARAM_FB_BANKS:
		args->value = impact_mode_banks(p);
		break;
	case IMPACT_PARAM_FB_LAYOUT:
		args->value = impact_mode_layout(p);
		break;
	case IMPACT_PARAM_SCREEN_MODE:
		args->value = impact_did_screen_mode(p);
		break;
	case IMPACT_PARAM_TEX_MEM:
		args->value = p->tex_mem;
		break;
	case IMPACT_PARAM_GE_UCODE:
		args->value = p->ge.ge_loaded;
		break;
	case IMPACT_PARAM_GE_CONTEXTS:
		args->value = p->ge.ge_loaded ? hweight_long(p->ge.slot_mask) : 0;
		break;
	case IMPACT_PARAM_NUM_DIDS:
		/* client display IDs 1..n; DID 0 (the screen) belongs to the master */
		args->value = p->num_dids;
		break;
	case IMPACT_PARAM_MAX_SELECTORS:
		args->value = 3;
		break;
	case IMPACT_PARAM_DRB_POINTERS:
		args->value = p->drb_draw;
		break;
	case IMPACT_PARAM_ERAM_FREE:
		args->value = p->ge.ge_loaded ? p->ge.eram_free : 0;
		break;
	case IMPACT_PARAM_NUM_CIDS:
		args->value = p->num_dids ? IMPACT_NUM_CIDS : 0;
		break;
	case IMPACT_PARAM_CMD_LISTS:
		args->value = p->list_size != 0;
		break;
	case IMPACT_PARAM_GE_UCODE_SET:
		args->value = p->ge.ge_loaded ? p->ge.set : IMPACT_UCODE_NONE;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int impact_open(struct drm_device *drm, struct drm_file *file)
{
	struct impact_file *f = kzalloc_obj(*f);

	if (!f)
		return -ENOMEM;
	mutex_init(&f->lock);
	xa_init_flags(&f->ctxs, XA_FLAGS_ALLOC1);
	INIT_LIST_HEAD(&f->tex);
	xa_init_flags(&f->lists, XA_FLAGS_ALLOC1);
	file->driver_priv = f;
	return 0;
}

static void impact_postclose(struct drm_device *drm, struct drm_file *file)
{
	struct impact_file *f = file->driver_priv;
	struct impact_device *p = to_impact(drm);

	/* a hold of the closing file ends here, before its teardown takes hw_lock */
	mutex_lock(&p->hw_lock);
	impact_hold_release(p, file);
	mutex_unlock(&p->hw_lock);
	impact_ge_file_close(to_impact(drm), f);
	impact_tex_file_close(to_impact(drm), f);
	impact_list_file_close(to_impact(drm), f);
	kfree(f);
}

/*
 * ioctls touching the board or its tables run inside drm_dev_enter (none
 * after unplug); those using the file's contexts also under its lock, so a
 * parallel CTX_DESTROY / CTX_BIND cannot free what another one uses.
 */
#define IMPACT_GATED(fn, locked)							\
static int fn##_gated(struct drm_device *drm, void *data, struct drm_file *file)	\
{											\
	struct impact_file *f = file->driver_priv;					\
	const char *bc;									\
	int idx, ret;									\
											\
	if (!drm_dev_enter(drm, &idx))							\
		return -ENODEV;								\
	/* lock-up bisection: mmio_echo=ioctl_client starts at a render client's first ioctl */\
	impact_mtrace_mark(drm_is_current_master(file) ? "ioctl_master " #fn : "ioctl_client " #fn);\
	if (locked)									\
		mutex_lock(&f->lock);							\
	bc = impact_bc_enter(#fn);							\
	ret = fn(drm, data, file);							\
	impact_bc_leave(bc);								\
	if (locked)									\
		mutex_unlock(&f->lock);							\
	drm_dev_exit(idx);								\
	return ret;									\
}

IMPACT_GATED(impact_ioctl_tex_alloc, false)
IMPACT_GATED(impact_ioctl_tex_free, false)
IMPACT_GATED(impact_ioctl_did_set, false)
IMPACT_GATED(impact_ioctl_cmap_load, false)
IMPACT_GATED(impact_ioctl_submit, true)
IMPACT_GATED(impact_ioctl_ctx_create, true)
IMPACT_GATED(impact_ioctl_ctx_destroy, true)
IMPACT_GATED(impact_ioctl_ctx_bind, true)
IMPACT_GATED(impact_ioctl_swap, true)
IMPACT_GATED(impact_ioctl_eram_alloc, true)
IMPACT_GATED(impact_ioctl_list_create, true)
IMPACT_GATED(impact_ioctl_list_destroy, true)
IMPACT_GATED(impact_ioctl_eram_free, true)

static const struct drm_ioctl_desc impact_ioctls[] = {
	DRM_IOCTL_DEF_DRV(IMPACT_GETPARAM, impact_ioctl_getparam, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(IMPACT_GEM_CREATE, impact_ioctl_gem_create, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(IMPACT_GEM_MMAP_OFFSET, impact_ioctl_gem_mmap_offset, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(IMPACT_SUBMIT, impact_ioctl_submit_gated, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(IMPACT_WAIT, impact_ioctl_wait, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(IMPACT_CTX_CREATE, impact_ioctl_ctx_create_gated, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(IMPACT_CTX_DESTROY, impact_ioctl_ctx_destroy_gated, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(IMPACT_CTX_BIND, impact_ioctl_ctx_bind_gated, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(IMPACT_SWAP, impact_ioctl_swap_gated, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(IMPACT_DID_SET, impact_ioctl_did_set_gated, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(IMPACT_TEX_ALLOC, impact_ioctl_tex_alloc_gated, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(IMPACT_TEX_FREE, impact_ioctl_tex_free_gated, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(IMPACT_ERAM_ALLOC, impact_ioctl_eram_alloc_gated, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(IMPACT_ERAM_FREE, impact_ioctl_eram_free_gated, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(IMPACT_CMAP_LOAD, impact_ioctl_cmap_load_gated, DRM_MASTER),
	DRM_IOCTL_DEF_DRV(IMPACT_BO_WINDOW, impact_ioctl_bo_window, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(IMPACT_LIST_CREATE, impact_ioctl_list_create_gated, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(IMPACT_LIST_DESTROY, impact_ioctl_list_destroy_gated, DRM_RENDER_ALLOW),
};

DEFINE_DRM_GEM_FOPS(impact_fops);

static const struct drm_driver impact_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC | DRIVER_RENDER,
	.open = impact_open,
	.postclose = impact_postclose,
	.ioctls = impact_ioctls,
	.num_ioctls = ARRAY_SIZE(impact_ioctls),
	.fops = &impact_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.gem_create_object = impact_gem_create_object,
	DRM_GEM_SHMEM_DRIVER_OPS,
	DRM_FBDEV_SHMEM_DRIVER_OPS,
};

/*
 * hinv's "Graphics board" name from GE/RE/TRAM counts and the architecture
 * (DIR §6.2 [S]): HQ3 Indigo2 names, HQ4 Octane names, the E-series (MOT)
 * for GE revision >= 3 (GE12).
 */
static const char *impact_board_name(struct impact_device *p, int arch, char *buf, size_t n)
{
	static const char * const names[4][3] = {
		{ "Solid Impact", "SI", "ESI" },
		{ "High Impact", "SI with texture option", "ESI with texture option" },
		{ "Super Solid Impact", "SSI", "ESSI" },
		{ "Maximum Impact", "MXI", "EMXI" },
	};
	const char *name = "Impact";

	if (p->num_ge == 1 && p->num_rss == 1)
		name = names[!!p->tram_mb][arch];
	else if (p->num_ge == 2 && p->num_rss == 2)
		name = names[2 + !!p->tram_mb][arch];
	else if (p->num_ge == 2 && p->num_rss == 1 && p->tram_mb)
		name = "High-AA Impact";
	snprintf(buf, n, "%s%s", name, !arch && p->tram_mb >= 3 ? "/TRAM option card" : "");
	return buf;
}

bool impact_probe_trace;
module_param_named(probe_trace, impact_probe_trace, bool, 0444);
MODULE_PARM_DESC(probe_trace, "Log each probe step at emergency level and pause 30 ms so netconsole flushes it (bring-up) (default off)");

void impact_trace(struct impact_device *p, const char *s, bool regs)
{
	impact_mtrace_mark(s);
	if (!impact_probe_trace)
		return;
	if (regs)
		pr_emerg("impact-drm: probe: %s (status 0x%x fifo 0x%x dma 0x%x)\n", s,
			 imp_rd32(p, p->chip->status), imp_rd32(p, p->chip->fifostatus),
			 imp_rd32(p, p->chip->dmabusy));
	else
		pr_emerg("impact-drm: probe: %s\n", s);
	msleep(30);
}

#define PROBE_STEP(s) impact_trace(p, s, false)

/*
 * MgrasGatherInfo [S 0xbbc..0x1094, DIR §3.1, §6.1; same decode on IP22/IP28
 * and IP30]: c = probe byte at VC3 +0x488 (GEs 1:0, Product ID 6:5), t = VC3
 * +0x408 (RSS/TRAM codes).  Product ID 1: one RSS, no TRAM; 0: t[6:4] 3 or 7
 * one RSS else two, TRAM 1 << t[1:0] MiB per RSS; >= 2: RSS = GEs, TRAM 4 MiB
 * unless the code is 3.  Read at probe; with ge_reset=1 after the IRIX
 * table's attach sequence as IRIX's GatherInfo reads it (MXI: c 0xf2, t
 * 0xf5 [T hw]; the driver's own link reset clears bit 7 of c).
 */
static void impact_board_info(struct impact_device *p)
{
	const struct impact_chip *c = p->chip;
	u32 cfg, clk, cls, rss, t34 = 7, t0 = 0, t1 = 0;
	char name[80], a[32], b[32];

	PROBE_STEP("board config byte (fbdev BDVERS1)");
	cfg = imp_rd8(p, c->vc3 + 0x488);
	PROBE_STEP("clock config byte (BDVERS0)");
	clk = imp_rd8(p, c->vc3 + 0x408);
	cls = (cfg >> 5) & 3;

	p->num_ge = cfg & 3;
	p->num_rss = max(p->num_ge, 1u);
	p->board_class = cls;
	p->ge_rev = ge_rev ?: p->ge_probed;
	if (cls == 1) {
		rss = 1;
	} else if (cls == 0) {
		t34 = (clk >> 4) & 7;
		t0 = 1 << (clk & 3);
		t1 = 1 << ((clk >> 2) & 3);
		rss = t34 == 7 || t34 == 3 ? 1 : 2;
		if (rss == 1)
			t1 = 0;
	} else {
		rss = p->num_ge;
		t0 = (clk & 3) == 3 ? 0 : 4;
		t1 = ((clk >> 2) & 3) == 3 ? 0 : 4;
	}
	drm_info(&p->drm, "board config 0x%02x, clock config 0x%02x: Product ID %u, %u GE, %u RSS (t[6:4] %u), TRAM %u/%u MiB%s\n",
		 cfg, clk, cls, p->num_ge, rss, t34, t0, t1, boardinfo ? "" : " (ignored)");
	/* cmn_err 0xab1/0xab2 "TRAM mismatch detected"; IRIX keeps RSS-A's code */
	if (rss == 2 && t0 != t1)
		drm_warn(&p->drm, "TRAM mismatch detected (%u/%u MiB), check TRAM numbers and seating\n", t0, t1);
	if (boardinfo) {
		p->num_rss = max(rss, 1u);
		p->tram_mb = t0;
	}
	/* IP30 inventory arch HQ4, or MOT for a GE12 (GE revision >= 3, ge_rev=) */
	if (!c->xio)
		impact_board_name(p, 0, name, sizeof(name));
	else if (p->ge_rev)
		impact_board_name(p, p->ge_rev >= 3 ? 2 : 1, name, sizeof(name));
	else
		snprintf(name, sizeof(name), "%s (%s with a GE12)",
			 impact_board_name(p, 1, a, sizeof(a)), impact_board_name(p, 2, b, sizeof(b)));
	drm_info(&p->drm, "Graphics board: %s, GL_RENDERER IMPACT/%u/%u/%u\n", name,
		 p->num_ge, p->num_rss, p->tram_mb);
}

/* Features without register data for this chip stay off */
static void impact_chip_report(struct impact_device *p)
{
	const struct impact_chip *c = p->chip;

	if (c->timing && c->ddc && c->dids && c->gamma && c->cmap && c->ge && c->irq != IMPACT_IRQ_NONE)
		return;
	drm_info(&p->drm, "%s: no register data yet for%s%s%s%s%s%s%s; these stay off\n", c->name,
		 c->timing ? "" : " mode setting", c->ddc ? "" : " DDC",
		 c->dids ? "" : " display-IDs", c->gamma ? "" : " gamma", c->cmap ? "" : " CMAP",
		 c->irq != IMPACT_IRQ_NONE ? "" : " interrupts", c->ge ? "" : " GE");
}

/*
 * The display state the next load or the firmware console finds, as at
 * probe: PROM timing, the probe's RSS/XMAP set-up (DID 0 mode 0x7a4), every
 * DID on buffer 0 and all DID table lines on DID 0, a linear gamma if it was
 * changed [I: the PROM's ramp], unblanked.  Remove, shutdown, failed probe.
 */
void impact_fw_restore(struct impact_device *p)
{
	struct drm_color_lut *lut;
	unsigned long flags;
	u32 i;

	if (p->board_dead)
		return;
	impact_hw_lock(p);
	/* the IRIX microcode takes 2D only in a client context (impact_ge_x_ctx) */
	impact_ge_x_ctx(p);
	impact_wait_idle(p);
	impact_mode_restore(p);
	p->did0_mode = p->did0_probe;
	impact_vc3_cursor_reset(p);
	impact_rss_init(p);
	if (p->did_tables) {
		impact_did_layout(p, p->height);
		impact_vc3_write(p, IMP_VC3_DIDFRAME0, p->did_frame[0]);
		impact_vc3_write(p, IMP_VC3_DIDFRAME1, p->did_frame[1]);
	}
	spin_lock_irqsave(&p->swap_lock, flags);
	for (i = 0; i < IMPACT_HW_DIDS; i++)
		p->did[i].bank = 0;
	__impact_did_show(p, 7);
	spin_unlock_irqrestore(&p->swap_lock, flags);
	lut = p->gamma_set ? kmalloc_array(256, sizeof(*lut), GFP_KERNEL) : NULL;
	if (lut) {
		for (i = 0; i < 256; i++)
			lut[i].red = lut[i].green = lut[i].blue = i * 0x101;
		impact_set_gamma(p, lut, 256);
		kfree(lut);
		p->gamma_set = false;
	}
	p->blanked = true;
	impact_set_blank(p, false);
	impact_hw_unlock(p);
}

static int impact_probe_hw(struct device *dev, const struct impact_chip *chip,
			   phys_addr_t phys, bool noncoherent, u64 dma_mask, int gio_slot,
			   int gio_irq)
{
	struct impact_device *p;
	int ret;

	impact_trace(NULL, "dma mask", false);
	ret = dma_set_mask_and_coherent(dev, dma_mask);
	if (ret)
		return ret;
	p = devm_drm_dev_alloc(dev, &impact_driver, struct impact_device, drm);
	if (IS_ERR(p))
		return PTR_ERR(p);
	dev_set_drvdata(dev, p);
	p->dev = dev;
	p->chip = chip;
	p->noncoherent = noncoherent;
	p->gio_slot = gio_slot;
	p->spec_unmap = noncoherent && IS_ENABLED(CONFIG_SGI_IP28);
	p->gio_irq = gio_irq;
	p->rss_pio = gio_slot >= 0 && IS_ENABLED(CONFIG_SGI_IP22);
	/* MgrasInitHQ: IP28 0x20, IP22 0x24, - 2 * ip22_bufpio_adjustment when > 0 [T/S] */
	p->cfifo_hw = chip->fifo_val[0];
	if (gio_slot >= 0) {
		int hw = IS_ENABLED(CONFIG_SGI_IP22) ? 0x24 : 0x20;

		if (bufpio_adj > 0)
			hw = max(hw - 2 * bufpio_adj, 1);
		p->cfifo_hw = hw;
	}
	p->mmio_phys = phys;
	PROBE_STEP("ioremap");
	p->mmio = devm_ioremap(dev, phys, IMPACT_MMIO_SIZE);
	if (!p->mmio)
		return -ENOMEM;
	impact_xio_setup(p);
	impact_widget_save(p);
	mutex_init(&p->hw_lock);
	/*
	 * ge_reset=1: mgrasInitBoard's MgrasReset .. MgrasInitDMA from the IRIX
	 * table first, so the board info below reads a reset board as IRIX's
	 * GatherInfo; the driver's MgrasReset (xwidget_reset's link reset, not
	 * the attach form: config bit 7 clears [T hw]) when the table does not
	 * apply.
	 */
	if (impact_ge_reset && chip->xio) {
		PROBE_STEP("board reset");
		ret = impact_board_init_irix(p);
		if (ret == -ENODEV) {
			impact_mtrace_mark("phase: mgrasInitBoard");
			ret = impact_board_reset(p);
		}
		if (ret) {
			drm_err(&p->drm, "board reset failed (%d), giving up\n", ret);
			return ret;
		}
	}
	p->cfifo = chip->cfifo_vendor && vendor_port ? chip->cfifo_vendor : chip->cfifo;

	spin_lock_init(&p->swap_lock);
	init_waitqueue_head(&p->swap_wq);
	PROBE_STEP("fence init");
	impact_fence_init(p);
	PROBE_STEP("board info");
	impact_board_info(p);
	PROBE_STEP("chip report");
	impact_chip_report(p);
	PROBE_STEP("tex init");
	impact_tex_init(p);
	PROBE_STEP("did init");
	impact_did_init(p);
	p->width = 1280;
	p->height = 1024;
	p->dib_topscan = 0x3ff;	/* PROM 1024 lines, mgrasBlackCmap's value [T] */
	PROBE_STEP("prom drb");
	p->drb_draw = impact_mode_prom_drb(p);
	p->vc3_ctl = IMP_VC3_DCTL_NORMAL;
	p->did0_probe = p->did0_mode;

	/* ge_reset=1: mgrasInitBoard's raster back end after the attach sequence, with ge=1 as well */
	if (impact_ge_reset && chip->xio) {
		PROBE_STEP("raster back end after the board reset");
		impact_hw_lock(p);
		ret = impact_raster_init(p, true);
		impact_hw_unlock(p);
		/* a dead raster back end hangs the bus on the first DMA: stop here */
		if (ret) {
			drm_err(&p->drm, "board reset failed (%d), giving up\n", ret);
			return ret;
		}
	}
	impact_mtrace_mark("phase: driver set-up");
	PROBE_STEP("vc3 cursor reset");
	impact_vc3_cursor_reset(p);
	PROBE_STEP("rss init");
	impact_rss_init(p);
	p->blanked = true;
	PROBE_STEP("unblank + cmap init");
	impact_set_blank(p, false);
	impact_cmap_init(p);
	/* DMA first: GFX_INITIALIZE runs MgrasInitDMA after MgrasInitHQ (3D §3.3.2) */
	PROBE_STEP("dma init");
	ret = impact_dma_init(p);
	if (ret)
		goto err_dma;
	/* IRIX has its HQ vectors and handler before GFX_INITIALIZE: the GE bring-up's switch waits on them */
	PROBE_STEP("irq init");
	impact_irq_init(p);
	PROBE_STEP("ge init");
	ret = impact_ge_init(p);
	if (ret)
		goto err_irq;
	/* the GE bring-up reset the board: DID 0's mode, the colormap ramp and the cursor again */
	if (p->ge.ge_loaded) {
		impact_hw_lock(p);
		impact_rss_init(p);
		impact_hw_unlock(p);
		impact_vc3_cursor_reset(p);
		impact_cmap_init(p);
	}
	PROBE_STEP("ddc init");
	ret = impact_ddc_init(p);
	if (ret)
		goto err_irq;
	PROBE_STEP("kms init");
	ret = impact_kms_init(p);
	if (ret)
		goto err_ddc;
	PROBE_STEP("drm register");
	ret = drm_dev_register(&p->drm, 0);
	if (ret)
		goto err_ddc;

	drm_info(&p->drm, "%s at %pa, %u GE, monitor ID 0x%x%s\n", chip->name, &phys,
		 p->num_ge, p->monitor_id, p->ddc_registered ? ", DDC" : "");
	PROBE_STEP("client setup");
	drm_client_setup(&p->drm, NULL);
	impact_watch_init(p);
	return 0;

err_ddc:
	impact_ddc_fini(p);
err_irq:
	/* the restore's context switch writes the HQ enables: the interrupts go after it */
	impact_fw_restore(p);
	impact_irq_fini(p);
	goto err_tables;
err_dma:
	impact_fw_restore(p);
err_tables:
	impact_dma_fini(p);
	impact_ge_fini(p);
	impact_fence_fini(p);
	impact_tex_fini(p);
	return ret;
}

/* the MMIO trace (mmio_trace=N) covers the whole probe incl. the GE path */
static int impact_probe(struct device *dev, const struct impact_chip *chip,
			phys_addr_t phys, bool noncoherent, u64 dma_mask, int gio_slot,
			int gio_irq)
{
	int ret;

	impact_mtrace_start();
	impact_mtrace_mark("phase: probe");
	ret = impact_probe_hw(dev, chip, phys, noncoherent, dma_mask, gio_slot, gio_irq);
	impact_mtrace_stop();
	return ret;
}

static void impact_remove(struct device *dev)
{
	struct impact_device *p = dev_get_drvdata(dev);

	impact_watch_fini();
	drm_dev_unplug(&p->drm);
	drm_atomic_helper_shutdown(&p->drm);
	/* the restore's context switch writes the HQ enables: the interrupts go after it */
	impact_fw_restore(p);
	impact_irq_fini(p);
	impact_did_fini(p);
	impact_fence_fini(p);
	impact_tex_fini(p);
	/* the tables go with the microcode still in charge: the IRIX forms need flow_active */
	impact_dma_fini(p);
	impact_ge_fini(p);
	impact_ddc_fini(p);
	impact_mode_fini(p);
}

/*
 * Octane: platform device "impact" with the widget ID as id, created by the
 * T2 ip30-xtalk patch; its xtalk_get_swin() is IP30_SWIN_BASE(widget).
 */
static int impact_xio_probe(struct platform_device *pdev)
{
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	phys_addr_t phys;

	if (res)
		phys = res->start;
	else if (IS_ENABLED(CONFIG_SGI_IP30) && pdev->id >= 0 && pdev->id < 16)
		phys = 0x10000000ull | ((u64)pdev->id << 24);
	else
		return -ENODEV;
	/* page table entries are 32-bit 4 KiB frame numbers (3D §5.2) */
	return impact_probe(&pdev->dev, &impact_hq4, phys, false, DMA_BIT_MASK(44), -1, -1);
}

static void impact_xio_remove(struct platform_device *pdev)
{
	impact_remove(&pdev->dev);
}

static void impact_xio_shutdown(struct platform_device *pdev)
{
	struct impact_device *p = dev_get_drvdata(&pdev->dev);

	drm_atomic_helper_shutdown(&p->drm);
	impact_fw_restore(p);
	/* kexec / reboot: no HEART flow control left attached */
	impact_ge_flow_release(p);
}

static const struct platform_device_id impact_xio_ids[] = {
	{ "impact" },
	{ }
};
MODULE_DEVICE_TABLE(platform, impact_xio_ids);

/* fbdev impact binds "impact" by driver name: register under another name */
static struct platform_driver impact_xio_driver = {
	.probe = impact_xio_probe,
	.remove = impact_xio_remove,
	.shutdown = impact_xio_shutdown,
	.id_table = impact_xio_ids,
	.driver = {
		.name = "impact-drm",
	},
};

#ifdef IMPACT_GIO
static int impact_gio_probe(struct gio_device *gdev, const struct gio_device_id *id)
{
	int ret;

	if (!gdev->resource.start)
		return -EINVAL;
	if (!devm_request_mem_region(&gdev->dev, gdev->resource.start, IMPACT_MMIO_SIZE,
				     "impact"))
		return -EBUSY;
	gio_set_master(gdev);
	ret = impact_probe(&gdev->dev, &impact_hq3, gdev->resource.start, true,
			   DMA_BIT_MASK(32), gdev->slotno, gdev->irq);
	return ret;
}

static void impact_gio_remove(struct gio_device *gdev)
{
	impact_remove(&gdev->dev);
}

static void impact_gio_shutdown(struct gio_device *gdev)
{
	struct impact_device *p = dev_get_drvdata(&gdev->dev);

	drm_atomic_helper_shutdown(&p->drm);
	impact_fw_restore(p);
}

static const struct gio_device_id impact_gio_ids[] = {
	{ .id = 0x10 },
	{ .id = 0xff }
};

static struct gio_driver impact_gio_driver = {
	.name = "impact-drm",
	.id_table = impact_gio_ids,
	.probe = impact_gio_probe,
	.remove = impact_gio_remove,
	.shutdown = impact_gio_shutdown,
};
#endif

static int __init impact_init(void)
{
	int ret;

	if (drm_firmware_drivers_only())
		return -ENODEV;
	impact_gem_module_init();
	impact_mtrace_init();
	ret = platform_driver_register(&impact_xio_driver);
	if (ret) {
		impact_mtrace_fini();
		return ret;
	}
#ifdef IMPACT_GIO
	ret = gio_register_driver(&impact_gio_driver);
	if (ret) {
		platform_driver_unregister(&impact_xio_driver);
		impact_mtrace_fini();
	}
#endif
	return ret;
}

static void __exit impact_exit(void)
{
#ifdef IMPACT_GIO
	gio_unregister_driver(&impact_gio_driver);
#endif
	platform_driver_unregister(&impact_xio_driver);
	impact_mtrace_fini();
}

module_init(impact_init);
module_exit(impact_exit);

MODULE_AUTHOR("René Rebe <rene@exactco.de>");
MODULE_DESCRIPTION("SGI IMPACT (MGRAS) DRM/KMS driver");
MODULE_LICENSE("GPL");
