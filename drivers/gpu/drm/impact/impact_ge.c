// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT 3D: HQ3/GE11 microcode download, GE context slots and the
 * context switch (3D §3, §5.8, X §11), GFX_START and the ERAM resources of
 * GE contexts (RE-PHASE2 §2, §5).  Octane: GFX_INITIALIZE through
 * MgrasStart's idle switch replayed from the IRIX table (impact_sq.c).
 * Opt-in (ge=1); the Octane needs irq on and the _revB_HQ4 set.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>

#include "impact_drv.h"
#include "impact_sq.h"

#define HQ3_BIN_SIZE	20480
#define GE11_BIN_SIZE	712704
#define HQ3_U_MIN	0x82c

/* context backing: IRIX 16 KiB pages; selector 2 map blocks of 0x400 entries in a u32 space [S] */
#define IMPACT_BACK_PAGE	0x4000
#define IMPACT_TX_BLOCK		0x400u
#define IMPACT_TX_ENTRIES	(1u << (32 - IMP_DMA_PAGE_SHIFT))

static bool ge;
module_param(ge, bool, 0444);
MODULE_PARM_DESC(ge, "Load the IRIX HQ3/GE11 microcode and .u from sgi/mgras/ (set chosen as gfxinit does) and enable GE contexts; on the Octane from the IRIX table and only with irq on [T downloads, S start word] (default off)");

static unsigned int ge_verify = 1;
module_param(ge_verify, uint, 0444);
MODULE_PARM_DESC(ge_verify, "GE11 readback compare where the IRIX table has the verify (readback order [S]): 1 as IRIX, a GE with mismatches is not started; 2 log the count, start anyway; 0 no compare (the readback reads stay); 3 no verify, as IRIX's mgras_noverify; 4 the verify's writes and clock holds without the readback (default 1); the Octane table is of IRIX's noverify run: no readback entries (after a reset the readback hangs XIO [T hw])");

static bool ge_probe;
module_param(ge_probe, bool, 0444);
MODULE_PARM_DESC(ge_probe, "Run MgrasGatherInfo's GE-alive program sgi/mgras/ge11_probe.bin (0x300 bytes of IRIX mgras_init.o .data) first and log the GE revision it answers; used for the start operand when ge_rev= is unset [T sequence] (default off); with ge_reset=1 on the Octane the IRIX table runs it already (redundant)");

static bool ge_start = true;
module_param(ge_start, bool, 0444);
MODULE_PARM_DESC(ge_start, "Start each GE after its GE11 download as MgrasDownloadGE11Ucode does and run GFX_START; 0 loads (and verifies) only, for bisecting (default on)");

static bool impact_ctx_virt = true;
module_param_named(ctx_virt, impact_ctx_virt, bool, 0444);
MODULE_PARM_DESC(ctx_virt, "Octane: GL contexts take a GE context slot at switch-in; with none free the least recently used one is evicted to host memory and restored at its next switch-in, as IRIX MgrasPcxSwap (EramRead/EramWrite [T irixemu, S]); 0: a slot per context from its creation, EBUSY when none is free (default on)");

MODULE_FIRMWARE("sgi/mgras/hq3.bin");
MODULE_FIRMWARE("sgi/mgras/ge11.bin");
MODULE_FIRMWARE("sgi/mgras/hq3.u");
MODULE_FIRMWARE("sgi/mgras/hq3_revB.bin");
MODULE_FIRMWARE("sgi/mgras/ge11_revB.bin");
MODULE_FIRMWARE("sgi/mgras/hq3_revB.u");
MODULE_FIRMWARE("sgi/mgras/hq3_revB_HQ4.bin");
MODULE_FIRMWARE("sgi/mgras/ge11_revB_HQ4.bin");
MODULE_FIRMWARE("sgi/mgras/hq3_revB_HQ4.u");

/*
 * gfxinit's microcode choice (0x10009278 [S], DIR §6.3): Product ID 2/3
 * _revB_HQ4; 0/1 _revB with a GE revision > 1, plain otherwise and always
 * for 2 GE + 1 RSS.  The .u carries the matching config_args (§6.5).
 */
static u32 impact_ge_set(struct impact_device *p)
{
	if (p->board_class >= 2)
		return IMPACT_UCODE_REVB_HQ4;
	if (p->ge_rev > 1 && !(p->num_ge == 2 && p->num_rss == 1))
		return IMPACT_UCODE_REVB;
	return IMPACT_UCODE_PLAIN;
}

static const char * const impact_ge_set_name[] = {
	[IMPACT_UCODE_PLAIN] = "", [IMPACT_UCODE_REVB] = "_revB", [IMPACT_UCODE_REVB_HQ4] = "_revB_HQ4",
};

/*
 * gfxinit config_args from the first 0x82c bytes of the .u (3D §3.5): context
 * count/base/size, then blockxy start/end, xfrsize, re_fillmode, crambackup,
 * texmode1, emh_offset, em_screenres; HQ4 .u: every GE address +0x8c (§6.5).
 */
static void impact_tx_mm_release(struct drm_device *drm, void *arg)
{
	struct impact_device *p = arg;

	drm_mm_takedown(&p->ge.tx_mm);
}

static int impact_ge_config(struct impact_device *p, const struct firmware *u)
{
	static const u16 off[8] = { 0x94, 0x98, 0x80, 0x180, 0x430, 0x100, 0x42c, 0x49c };
	struct impact_ge *g = &p->ge;
	int i;

	g->ctx_base = get_unaligned_be32(u->data + 0x380);
	g->ctx_size = get_unaligned_be32(u->data + 0x384);
	if (!g->ctx_size || g->ctx_base >= 0xc000)
		return -EINVAL;
	g->ctx_count = min_t(u32, (0xc000 - g->ctx_base) / g->ctx_size, IMPACT_MAX_CTX);
	if (g->ctx_count < 2)
		return -EINVAL;
	g->cfg[0] = g->ctx_count;
	g->cfg[1] = g->ctx_base;
	g->cfg[2] = g->ctx_size;
	g->cfg[3] = 0xa2;
	for (i = 0; i < ARRAY_SIZE(off); i++)
		g->cfg[4 + i] = get_unaligned_be32(u->data + off[i]);
	/* slot 0 is the idle context (GFX_START) */
	g->slot_mask = GENMASK(g->ctx_count - 1, 1);
	g->virt = impact_ctx_virt && p->chip->xio;
	INIT_LIST_HEAD(&g->lru);
	g->x.x = true;
	/* MgrasStart 0x2380..0x23b8: entries 1 + 0x400k.. (k + 1) * 0x400 of the u32 translation space [S] */
	drm_mm_init(&g->tx_mm, 0, IMPACT_TX_ENTRIES);
	if (drmm_add_action(&p->drm, impact_tx_mm_release, p))
		drm_warn(&p->drm, "context backing allocator not released at device release\n");
	/* free ERAM above the slots: (0x10000 - (base + size * count)) & ~0xff (3D §3.5) */
	g->eram_free = (0x10000 - (g->ctx_base + g->ctx_size * g->ctx_count)) & ~0xffu;
	if (g->ctx_base + g->ctx_size * g->ctx_count > 0x10000)
		g->eram_free = 0;
	return 0;
}

/* the 2D context: the first free slot, kept for good */
void impact_ge_x_slot(struct impact_device *p)
{
	struct impact_ge *g = &p->ge;
	u32 s = find_first_bit(&g->slot_mask, BITS_PER_LONG);

	g->x.slot = s < BITS_PER_LONG ? s : 0;
	if (g->x.slot)
		clear_bit(s, &g->slot_mask);
}

/*
 * MgrasInitRSS (GFX_START, kbringup-1ge GFX_START seq 3631326..) [T at
 * 1280x1024]: RSS register defaults the PROM's 2D setup does not cover,
 * incl. a block fill 0x46/0x47/exec 0x45.  Header words as traced; SZ_*
 * entries carry the screen size [S: width/height - 1] and the TRAM bit.
 */
enum { SZ_NONE, SZ_W1, SZ_H1, SZ_WH1, SZ_TRAM };

static int impact_ge_switch_flag(struct impact_device *p, struct impact_gectx *in, u32 flag);
static void impact_ctx_free(struct impact_device *p, struct impact_ctx *ctx);

static const struct {
	u32 hdr, val;
	u8 sz;
} impact_init_rss[] = {
	{ 0x00191204, 0x00000004 }, { 0x00196004, 0x00000000 }, { 0x00196204, 0x00000000 },
	{ 0x00196304, 0xffffffff }, { 0x00196404, 0xffffffff }, { 0x00196504, 0x58840000 },
	{ 0x00196604, 0x00000007 }, { 0x00196704, 0x0000ffff }, { 0x00196804, 0x0ffffff1 },
	{ 0x00196904, 0x00000007 }, { 0x00196a04, 0x00000000 }, { 0x00196f04, 0x00000000 },
	{ 0x00197004, 0x00081a19 }, { 0x00197104, 0x0008807f }, { 0x00197204, 0x0008807f },
	{ 0x00197304, 0x000000ff }, { 0x00197404, 0x00000000 }, { 0x00197604, 0x01a08190 },
	{ 0x00197704, 0x000807f8 }, { 0x00197804, 0x000807f8 }, { 0x00197904, 0xfff00ff0 },
	{ 0x00197b04, 0x00000000 }, { 0x00186804, 0x00000000 }, { 0x00186904, 0x00000000 },
	{ 0x00191104, 0x00040400, SZ_TRAM }, { 0x00191304, 0xffffffff }, { 0x00191404, 0xffffffff },
	{ 0x00191504, 0x00000000 }, { 0x00194204, 0x00000000 }, { 0x00194304, 0x00000000 },
	{ 0x00194404, 0x00000000 }, { 0x00194504, 0x00000000 }, { 0x00194704, 0, SZ_W1 },
	{ 0x00194804, 0, SZ_H1 }, { 0x00194904, 0, SZ_W1 }, { 0x00194a04, 0, SZ_H1 },
	{ 0x00194b04, 0, SZ_W1 }, { 0x00194c04, 0, SZ_H1 }, { 0x00194d04, 0, SZ_W1 },
	{ 0x00194e04, 0, SZ_H1 }, { 0x00194f04, 0x00000000 }, { 0x00195604, 0xffffffff },
	{ 0x00195704, 0xffffffff }, { 0x00195904, 0x00040000 }, { 0x00195a04, 0xffffffff },
	{ 0x00195b04, 0x000f0000 }, { 0x001a6804, 0x00000000 }, { 0x00197604, 0x00100000 },
	{ 0x00197704, 0x00100000 }, { 0x00197804, 0x00100000 }, { 0x00197904, 0xfff00ff0 },
	{ 0x00197004, 0x00000100 }, { 0x00197104, 0x000000ff }, { 0x00197204, 0x000000ff },
	{ 0x00197304, 0x000000ff }, { 0x00191004, 0x00100000 }, { 0x00196104, 0x00004203 },
	{ 0x00184604, 0x00000000 }, { 0x00184704, 0, SZ_WH1 }, { 0x001c4504, 0x00000018 },
	{ 0x00191004, 0x00005000 }, { 0x00196104, 0x0c004203 }, { 0x00196004, 0x00000000 },
	{ 0x00196204, 0x00000000 }, { 0x00196304, 0xffffffff }, { 0x00196404, 0xffffffff },
	{ 0x00196504, 0x58840000 }, { 0x00196604, 0x00000007 }, { 0x00196704, 0x0000ffff },
	{ 0x00196804, 0x0ffffff1 }, { 0x00196904, 0x00000007 }, { 0x00196a04, 0x00000000 },
	{ 0x00196f04, 0x00000000 }, { 0x00197004, 0x00081a19 }, { 0x00197104, 0x0008807f },
	{ 0x00197204, 0x0008807f }, { 0x00197304, 0x000000ff }, { 0x00197404, 0x00000000 },
	{ 0x00197604, 0x01a08190 }, { 0x00197704, 0x000807f8 }, { 0x00197804, 0x000807f8 },
	{ 0x00197904, 0xfff00ff0 }, { 0x00197b04, 0x00000000 }, { 0x00186804, 0x00000000 },
	{ 0x00186904, 0x00000000 }, { 0x00191204, 0x00000004 }, { 0x00191104, 0x00040400, SZ_TRAM },
	{ 0x00191304, 0xffffffff }, { 0x00191404, 0xffffffff }, { 0x00191504, 0x00000000 },
	{ 0x00194204, 0x00000000 }, { 0x00194304, 0x00000000 }, { 0x00194404, 0x00000000 },
	{ 0x00194504, 0x00000000 }, { 0x00194704, 0, SZ_W1 }, { 0x00194804, 0, SZ_H1 },
	{ 0x00194904, 0, SZ_W1 }, { 0x00194a04, 0, SZ_H1 }, { 0x00194b04, 0, SZ_W1 },
	{ 0x00194c04, 0, SZ_H1 }, { 0x00194d04, 0, SZ_W1 }, { 0x00194e04, 0, SZ_H1 },
	{ 0x00194f04, 0x00000000 }, { 0x00195604, 0xffffffff }, { 0x00195704, 0xffffffff },
	{ 0x00195904, 0x00040000 }, { 0x00195a04, 0xffffffff }, { 0x00195b04, 0x000f0000 },
	{ 0x001a6804, 0x00000000 },
};

/* MgrasInitRSS's 110 FIFO words (§2.3 [T]); IP22 by PIO after CFIFO level 0 [S].  hw_lock held. */
int impact_init_rss_send(struct impact_device *p)
{
	u32 w1 = p->width - 1, h1 = p->height - 1, i;
	int ret;

	if (p->rss_pio) {
		ret = impact_wait_fifo_empty(p);
		if (ret)
			return ret;
	}
	for (i = 0; i < ARRAY_SIZE(impact_init_rss); i++) {
		u32 v = impact_init_rss[i].val;

		if (!(i % 16) && !p->rss_pio) {
			ret = impact_wait_fifo(p, 32);
			if (ret)
				return ret;
		}
		if (impact_init_rss[i].sz == SZ_W1)
			v = w1;
		else if (impact_init_rss[i].sz == SZ_H1)
			v = h1;
		else if (impact_init_rss[i].sz == SZ_WH1)
			v = w1 << 16 | h1;
		else if (impact_init_rss[i].sz == SZ_TRAM && p->tram_mb >= 2)
			v |= 0x40;	/* TRAM 2 MiB and more (3D §4.6.1 rule 1, MgrasInitRSS 0x6440 [S], T 0x40440) */
		impact_rss_set(p, impact_init_rss[i].hdr, v);
	}
	return 0;
}

/*
 * MgrasStart after its tokens and the idle switch: MgrasInitRasterBackend
 * (IP30: all of it, the IRIX table reset the board; GIO: MgrasInitRSS
 * only, PROM state [I]), then 0x000a0704 {0}; 2 GEs end with 0xf200,
 * 0x000a0704 on both chips (ge-start-20261106 [T]).  hw_lock held.
 */
static int impact_ge_start_tail(struct impact_device *p)
{
	int ret;

	ret = p->chip->xio ? impact_raster_init(p, false) : impact_init_rss_send(p);
	if (ret)
		return ret;
	ret = impact_wait_fifo(p, 2);
	if (!ret)
		impact_fifo_cmd(p, imp_cmd(0x000a0704, 0));
	if (!ret && p->num_ge == 2) {
		ret = impact_wait_fifo(p, 4);
		if (!ret) {
			impact_fifo_tok(p, 0xf200);
			impact_fifo_cmd(p, imp_cmd(0x000a0704, 0));
		}
	}
	/* MgrasStart clears the manager flag (board+0x658 = 0) [S]; the GE screen height comes with a mode set */
	p->ge.manager_texmode = false;
	/* MgrasStart +0x294..0x2b0: the idle context's record flag after its switch-in [S, T irixemu] */
	if (p->chip->xio)
		p->ge.idle.flag = 0x90000000;
	return ret;
}

/*
 * GFX_START on GIO (3D §10.4 [T IP28]): 0xff04 {GEs} and 0x8c04 {RSS >> 1},
 * HQ control (0x7e8c | GEs) & ~8, flags 0x70008 = 0x10000, the switch to
 * the idle context 0 (0xf400 inside it), 0xff04 {numge}, 0xf200, the tail.
 * Called with hw_lock held.
 */
static int impact_ge_start(struct impact_device *p)
{
	const struct impact_chip *c = p->chip;
	int ret;

	ret = impact_wait_fifo(p, 4);
	if (ret)
		return ret;
	impact_fifo_cmd(p, imp_cmd(0x0000ff04, p->num_ge));
	impact_fifo_cmd(p, imp_cmd(0x00008c04, p->num_rss >> 1));
	imp_wr32(p, c->hq_cfg0, (0x7e8c | (p->num_ge & 3)) & ~8);
	imp_wr32(p, IMP3_FLAGS, 0x10000);
	ret = impact_ge_switch_flag(p, &p->ge.idle, 0) ?: impact_wait_fifo(p, 4);
	if (ret)
		return ret;
	impact_fifo_cmd(p, imp_cmd(0x0000ff04, p->num_ge));
	impact_fifo_tok(p, 0xf200);
	return impact_ge_start_tail(p);
}

/*
 * GE variable write packet: 0xfd04 {2}, 0x80000008, {addr, 0}, 0xfb08 {var},
 * {1, 0xfa00}; on GIO the 32-bit command words 0x80000008, 1, 0xfa00 go to
 * 0x70084, the data words to 0x70080 (§7.2.1 [T]).
 */
static void impact_ge_var_write(struct impact_device *p, u32 addr, u32 var)
{
	impact_fifo_cmd(p, imp_cmd(0x0000fd04, 2));
	impact_fifo_tok(p, 0x80000008);
	impact_fifo_w32(p, 0, addr);
	impact_fifo_w32(p, 0, 0);
	impact_fifo_cmd(p, imp_cmd(0x0000fb08, var));
	if (p->chip->cfifo_tok) {
		impact_fifo_tok(p, 1);
		impact_fifo_tok(p, 0x0000fa00);
	} else {
		impact_fifo_cmd(p, imp_cmd(1, 0x0000fa00));
	}
}

/*
 * MgrasSetTiming's GE write of the screen height, once per GE (xgl-rrm
 * mgrasInit [T]: 0xfd04 {2}, raw {0x3ff, 0}, 0xfb08 {em_screenres, 1}, 0xfa00
 * with em_screenres 0xa9a / 0xb26 from the .u): value = timing height - 1
 * [S lhu, T 0x3ff at 1024 lines].  IRIX sends it on the X server's mode set,
 * not at boot (in the idle context after GFX_START it stalls the FIFO [T
 * hw]); here on every mode set.  hw_lock held.
 */
int impact_ge_screenres(struct impact_device *p)
{
	u32 i;
	int ret;

	if (!p->ge.ge_loaded)
		return 0;
	for (i = 0; i < p->num_ge; i++) {
		ret = impact_wait_fifo(p, 8);
		if (ret)
			return ret;
		impact_ge_var_write(p, p->height - 1, p->ge.cfg[11]);
	}
	return 0;
}

/*
 * MgrasPcxSwap +0x1060 [S, T xgl-rrm mgrasInit]: on the first switch to the
 * manager after MgrasStart, RE register list 0x7c08 {1, 4} {0x111, 0x40000,
 * texmode1 tag, 0} and 0xf200, then board+0x658 = 1.  Here before the DRM
 * master's first submission after GFX_START [I: the master is IRIX's manager].
 * hw_lock held.
 */
int impact_ge_manager_texmode(struct impact_device *p)
{
	int ret;

	if (!p->ge.ge_loaded || p->ge.manager_texmode)
		return 0;
	ret = impact_wait_fifo(p, 8);
	if (ret)
		return ret;
	impact_fifo_cmd(p, imp_cmd(0x00007c08, 1));
	impact_fifo_cmd(p, imp_cmd(4, IMP_RAW_BLOCK | 4 * 4));
	impact_fifo_w32(p, 0, 0x111);
	impact_fifo_w32(p, 0, 0x40000);
	impact_fifo_w32(p, 0, p->ge.cfg[9]);
	impact_fifo_w32(p, 0, 0);
	impact_fifo_tok(p, 0xf200);
	p->ge.manager_texmode = true;
	return 0;
}

/*
 * MgrasInitialize/MgrasInitHQ: HQ control 0x108c | GEs (0x108d/0x108e [T]),
 * interrupt masks (3D §3.1).  GIO (3D §10.2 [T IP28]): 0x7e8c | GEs, water
 * marks, 0x5010c/0x50108/0x50110, FIFO 0x000c0004 {0xe00}, 0x5000c/0x50014
 * = -1, 0x50010 = 0x0011000f, 0x5001c = -1.
 */
/* MgrasInitHQ(B, numGE) on IP30 (3D §3.3.2 [T]; 0 at board init); hw_lock held */
void impact_hq_init(struct impact_device *p, u32 num_ge)
{
	const struct impact_chip *c = p->chip;
	int i;

	imp_wr32(p, c->hq_cfg0, 0x108c | (num_ge & 3));
	imp_wr32(p, c->hq_cfg1, IMP_HQ_CFG1_RUN);
	for (i = 0; i < 6; i++)
		imp_wr32(p, c->fifo_reg[i], i ? c->fifo_val[i] : p->cfifo_hw);
	imp_wr32(p, c->r60008, 2);
	if (!impact_wait_fifo(p, 2))
		impact_fifo_cmd(p, imp_cmd(0x000c0004, 0xe00));
	imp_wr32(p, c->intr_ack, 0xffffffff);
	imp_wr32(p, c->r11038, 0xffffffff);
	imp_wr32(p, c->r11030, 0x0011000f);
	imp_wr32(p, c->intr_disable, 0xffffffff);
	imp_wr32(p, c->r11058, 0xffffffff);
}

/* GFX_INITIALIZE on GIO: MgrasInitHQ and the interrupt set-up (3D §10.3 [T IP28]) */
static void impact_ge_initialize(struct impact_device *p)
{
	const struct impact_chip *c = p->chip;
	int i;

	imp_wr32(p, c->hq_cfg0, 0x7e8c | (p->num_ge & 3));
	imp_wr32(p, c->hq_cfg1, IMP_HQ_CFG1_RUN);
	for (i = 0; i < 6; i++)
		imp_wr32(p, c->fifo_reg[i], i ? c->fifo_val[i] : p->cfifo_hw);
	imp_wr32(p, IMP3_HQ_5010C, 2);
	imp_wr32(p, IMP3_HQ_50108, 6);
	imp_wr32(p, IMP3_HQ_50110, 0x8c);
	impact_fifo_cmd(p, imp_cmd(0x000c0004, 0xe00));
	imp_wr32(p, c->intr_ack, 0xffffffff);
	imp_wr32(p, IMP3_HQ_50014, 0xffffffff);
	imp_wr32(p, IMP3_HQ_50010, 0x0011000f);
	imp_wr32(p, c->intr_disable, 0xffffffff);
}

/* HQ3 microcode: 5120 words, 32-bit readback compared under 0xffffff on both chips (3D §3.2, §10.3 [T]) */
static int impact_ge_load_hq(struct impact_device *p, const struct firmware *fw)
{
	u32 m = 0x00ffffff, i, bad = 0;

	impact_mtrace_quiet(true);
	for (i = 0; i < HQ3_BIN_SIZE / 4; i++)
		imp_wr32(p, p->chip->hq_ucode + 4 * i, get_unaligned_be32(fw->data + 4 * i));
	for (i = 0; i < HQ3_BIN_SIZE / 4; i += 2) {
		u32 hi = imp_rd32(p, p->chip->hq_ucode + 4 * i);
		u32 lo = imp_rd32(p, p->chip->hq_ucode + 4 * i + 4);

		bad += (hi ^ get_unaligned_be32(fw->data + 4 * i)) & m ? 1 : 0;
		bad += (lo ^ get_unaligned_be32(fw->data + 4 * i + 4)) & m ? 1 : 0;
	}
	impact_mtrace_quiet(false);
	if (bad)
		drm_err(&p->drm, "HQ3 microcode verify: %u mismatches\n", bad);
	return bad ? -EIO : 0;
}

/* MgrasDownloadGE11Ucode: busy bit 0 polled after every store */
static int impact_ge11_wait(struct impact_device *p)
{
	ktime_t end = ktime_add_ms(ktime_get(), 10);

	while (imp_rd32(p, p->chip->dmabusy) & 1) {
		if (ktime_after(ktime_get(), end))
			return -ETIMEDOUT;
		cpu_relax();
	}
	return 0;
}

static int impact_ge11_w(struct impact_device *p, u32 off, u32 v)
{
	imp_wr32(p, off, v);
	return impact_ge11_wait(p);
}

/* GE11 readback pair: first then second register, only the second is compared; GIO after status bit 18 */
static int impact_ge11_pair(struct impact_device *p, u32 *v)
{
	const struct impact_chip *c = p->chip;
	ktime_t end = ktime_add_ms(ktime_get(), 10);

	while (c->ge_rb_wait && !(imp_rd32(p, c->intr_status) & BIT(18))) {
		if (ktime_after(ktime_get(), end))
			return -ETIMEDOUT;
		cpu_relax();
	}
	imp_rd32(p, c->ge_readback);
	*v = imp_rd32(p, c->ge_readback - 4);
	return 0;
}

static u32 impact_ge11_word(const struct firmware *fw, u32 inst, u32 w)
{
	return get_unaligned_be32(fw->data + 12 * inst + 4 * w);
}

/* One compare of the verify; ge_verify=0 reads without comparing, 2 logs the first mismatches */
static int impact_ge11_check(struct impact_device *p, u32 got, u32 want, u32 pass, u32 k, u32 w)
{
	static const char * const what[3] = { "word 0", "word 2 & 0xff", "next word 1" };
	static unsigned int logged;

	if (!ge_verify || got == want)
		return 0;
	if (ge_verify == 2 && logged++ < 8)
		drm_info(&p->drm, "GE11 verify pass %u k %u %s: expected 0x%08x, read 0x%08x\n",
			 pass, k, what[w], want, got);
	return 1;
}

/*
 * Verify of the GE at address/data ports a/d (3D §3.3, §10.3 [S, T emu]):
 * 0xd1 to GE address 0x40038; pass p: address 0x200000 + p, 0x80000000 | N,
 * 50 ms, clock register bit 25 pulsed (0xea/0xe8, GIO 0x62/0x60), 50 ms, busy,
 * 20 us; pass 1 reads two pairs uncompared; per k < N/2 word 0 and word 2
 * (& 0xff) of instruction 2k + p, word 1 of instruction 2k + p + 1 (not for
 * the last k of pass 1); then 0xd0 to 0x40038.  Mismatch count or < 0.
 */
static int impact_ge11_verify(struct impact_device *p, const struct firmware *fw, u32 a, u32 d)
{
	const struct impact_chip *c = p->chip;
	u32 n = fw->size / 12, pass, k, i, v;
	int bad = 0, ret;

	ret = impact_ge11_w(p, a, 0x40038) ?: impact_ge11_w(p, d, 0xd1);
	for (pass = 0; pass < 2 && !ret; pass++) {
		impact_mtrace_mark(pass ? "GE11 verify: pass 1" : "GE11 verify: pass 0");
		ret = impact_ge11_w(p, a, 0x200000 + pass);
		if (ret)
			break;
		imp_wr32(p, a, 0x80000000 | n);
		msleep(50);
		imp_wr32(p, c->clockcfg, c->clk_run | 0x02000000);
		msleep(50);
		imp_wr32(p, c->clockcfg, c->clk_run);
		msleep(50);
		ret = impact_ge11_wait(p);
		udelay(20);
		impact_mtrace_quiet(true);
		/* ge_verify=4: IRIX's verify writes and clock holds, no readback (it hangs XIO after a reset) */
		if (ge_verify == 4) {
			impact_mtrace_quiet(false);
			continue;
		}
		for (k = 0; k < 2 * pass && !ret; k++)
			ret = impact_ge11_pair(p, &v);
		for (k = 0; k < n / 2 && !ret; k++) {
			i = 2 * k + pass;
			ret = impact_ge11_pair(p, &v);
			if (!ret)
				bad += impact_ge11_check(p, v, impact_ge11_word(fw, i, 0), pass, k, 0);
			ret = ret ?: impact_ge11_pair(p, &v);
			if (!ret)
				bad += impact_ge11_check(p, v & 0xff, impact_ge11_word(fw, i, 2) & 0xff,
							 pass, k, 1);
			if (ret || (pass && k == n / 2 - 1))
				continue;
			ret = impact_ge11_pair(p, &v);
			if (!ret)
				bad += impact_ge11_check(p, v, impact_ge11_word(fw, i + 1, 1), pass, k, 2);
		}
		impact_mtrace_quiet(false);
	}
	ret = ret ?: impact_ge11_w(p, a, 0x40038) ?: impact_ge11_w(p, d, 0xd0);
	return ret ?: bad;
}

/*
 * Start of a verified GE (3D §3.3.1, §10.3.1 [T emu readback model, S]):
 * GE address 0x200000, instruction 0 again, 0x40010 = 0x100, 0x40018 = X,
 * 0x40000 = 1.  X = 0x493 for GE revision >= 3 (GE12), else 0x9b61
 * (MgrasDownload passes 2 < revision).
 */
static int impact_ge11_run(struct impact_device *p, const struct firmware *fw, u32 a, u32 d, u32 x)
{
	const u32 ctl[3][2] = { { 0x40010, 0x100 }, { 0x40018, x }, { 0x40000, 1 } };
	u32 i;
	int ret;

	ret = impact_ge11_w(p, a, 0x200000);
	for (i = 0; i < 3 && !ret; i++)
		ret = impact_ge11_w(p, d, impact_ge11_word(fw, 0, i));
	for (i = 0; i < 3 && !ret; i++)
		ret = impact_ge11_w(p, a, ctl[i][0]) ?: impact_ge11_w(p, d, ctl[i][1]);
	return ret;
}

/*
 * MgrasDownloadGE11Ucode for every GE (3D §3.3, §3.3.1, §10.3 [T]): HQ
 * config C and companion C2 saved once; per GE g: (C | 8) with bits 5:4 =
 * 2 + g, read back, C2 | 0x40, 25 us; address 0x200000 and all words
 * through GE g's ports (GE1 +8); verify; start when it matched.  Then C2
 * and C restored.  Returns the number of GEs that failed verify, or < 0.
 */
static int impact_ge_load_ge11(struct impact_device *p, const struct firmware *fw, u32 x)
{
	const struct impact_chip *c = p->chip;
	u32 cfg0 = imp_rd32(p, c->hq_cfg0), cfg1 = imp_rd32(p, c->hq_cfg1), g, i, a, d;
	/* MgrasDownloadGE11Ucode +0xd4 / +0x280 / +0x704: as read | 0x40, then as read again [S, T table] */
	const u32 c2 = cfg1;
	int failed = 0, ret = 0, bad;

	drm_info(&p->drm, "GE11 download: HQ config 0x%08x, companion 0x%08x as found\n", cfg0, cfg1);
	for (g = 0; g < min(p->num_ge, 2u) && !ret; g++) {
		a = c->ge_ucode_addr + 8 * g;
		d = c->ge_ucode_data + 8 * g;
		imp_wr32(p, c->hq_cfg0, ((cfg0 | 8) & ~0x30) | (2 + g) << 4);
		imp_rd32(p, c->hq_cfg0);
		imp_wr32(p, c->hq_cfg1, c2 | 0x40);
		udelay(25);
		impact_mtrace_mark(g ? "GE11: GE1 image" : "GE11: GE0 image");
		ret = impact_ge11_w(p, a, 0x00200000);
		impact_mtrace_quiet(true);
		for (i = 0; i < fw->size / 4 && !ret; i++)
			ret = impact_ge11_w(p, d, get_unaligned_be32(fw->data + 4 * i));
		impact_mtrace_quiet(false);
		if (ret) {
			drm_err(&p->drm, "GE%u: GE11 download stalled at word %u\n", g, i);
			break;
		}
		/* the Octane MXI read a constant 0x1644100e and then stalled: model readback [M] */
		if (ge_verify == 3) {
			/* mgras_noverify: 0x40038 = 0xd0 before the start all the same (3D §3.3.2 [T]) */
			bad = 0;
			ret = impact_ge11_w(p, a, 0x40038) ?: impact_ge11_w(p, d, 0xd0);
			if (ret)
				break;
		} else {
			bad = impact_ge11_verify(p, fw, a, d);
		}
		if (bad < 0) {
			ret = bad;
			drm_err(&p->drm, "GE%u: GE11 verify stalled (busy or readback valid bit)\n", g);
			break;
		}
		if (bad && ge_verify == 2) {
			drm_warn(&p->drm, "GE%u: GE11 verify: %d mismatches, started anyway (ge_verify=2)\n",
				 g, bad);
		} else if (bad) {
			drm_err(&p->drm, "GE%u: GE11 verify: %d mismatches, GE not started\n", g, bad);
			failed++;
			continue;
		}
		impact_mtrace_mark("GE11: start words");
		if (ge_start)
			ret = impact_ge11_run(p, fw, a, d, x);
	}
	imp_wr32(p, c->hq_cfg1, c2);
	imp_wr32(p, c->hq_cfg0, cfg0);
	return ret ?: failed;
}

/*
 * MgrasGatherInfo's GE-alive test (3D §3.3.2, §10.3.1 [T emu, S]): flag
 * bit 17 cleared (IP30 0x20018, GIO 0x7000c = 0x20000), the 64-instruction
 * program downloaded and started with operand 0x9b61, then IP30 13 us, GIO
 * flags bit 17; the GE revision is the low byte of the second answer word
 * (IP30 0x28004, GIO 0x70014).  Returns it, or < 0.  hw_lock held.
 */
static int impact_ge_probe(struct impact_device *p)
{
	const struct firmware *fw = NULL;
	ktime_t end;
	u32 v;
	int ret;

	impact_mtrace_mark("phase: GE probe (GatherInfo diagnostic)");
	if (firmware_request_nowarn(&fw, "sgi/mgras/ge11_probe.bin", p->dev)) {
		drm_info(&p->drm, "ge_probe: no sgi/mgras/ge11_probe.bin\n");
		return -ENOENT;
	}
	ret = fw->size == 0x300 ? 0 : -EINVAL;
	if (!ret) {
		imp_wr32(p, p->chip->xio ? IMP4_FLAGS_CLR : IMP3_FLAGS_CLR, 0x20000);
		ret = impact_ge_load_ge11(p, fw, 0x9b61);
	}
	if (!ret && p->chip->xio) {
		udelay(13);
		imp_rd32(p, IMP4_GE_DIAG0);
		v = imp_rd32(p, IMP4_GE_DIAG1);
	} else if (!ret) {
		end = ktime_add_ms(ktime_get(), 10);
		while (!(imp_rd32(p, IMP3_FLAGS) & BIT(17)) && !ktime_after(ktime_get(), end))
			cpu_relax();
		imp_rd32(p, IMP3_GE_DIAG0);
		v = imp_rd32(p, IMP3_GE_DIAG1);
	}
	release_firmware(fw);
	if (ret) {
		drm_warn(&p->drm, "ge_probe: GE-alive program not run (%d)\n", ret);
		return ret < 0 ? ret : -EIO;
	}
	drm_info(&p->drm, "ge_probe: GE answers 0x%08x, revision %u\n", v, v & 0xff);
	return v & 0xff;
}

/* impact_sq.c on the board: accesses through the traced helpers, waits bounded */
static u64 impact_sq_rd(void *ctx, u32 off, u8 size)
{
	struct impact_device *p = ctx;

	if (size == 1)
		return imp_rd8(p, off);
	return size == 2 ? imp_rd16(p, off) : imp_rd32(p, off);
}

static void impact_sq_wr(void *ctx, u32 off, u8 size, u64 v)
{
	struct impact_device *p = ctx;

	if (size == 1)
		imp_wr8(p, off, v);
	else if (size == 2)
		imp_wr16(p, off, v);
	else if (size == 4)
		imp_wr32(p, off, v);
	else
		imp_wr64(p, off, v);
}

static u64 impact_sq_hrd(void *ctx, u32 off)
{
	return impact_heart_rd(off);
}

static void impact_sq_hwr(void *ctx, u32 off, u64 v)
{
	impact_heart_wr(off, v);
}

/* IRIX us_delay spins; sleeping at least as long is the same to the board */
static void impact_sq_delay(void *ctx, u32 us)
{
	if (us < 20)
		udelay(us);
	else if (us < 20000)
		usleep_range(us, us + us / 8);
	else
		msleep(DIV_ROUND_UP(us, 1000));
}

static u64 impact_sq_now(void *ctx)
{
	return ktime_to_us(ktime_get());
}

static int impact_sq_xbow(void *ctx)
{
	struct impact_device *p = ctx;
	int ret;

	/* no handler reads the board while its link is reset */
	impact_irq_hold(p, true, true);
	ret = impact_xbow_reset_link(p);
	impact_irq_hold(p, true, false);

	if (!ret) {
		p->hung = false;
		p->was_reset = true;
	}
	return ret;
}

static int impact_sq_xbow_fb(void *ctx)
{
	struct impact_device *p = ctx;
	int ret;

	impact_irq_hold(p, true, true);
	ret = impact_xbow_reset_fallback(p);
	impact_irq_hold(p, true, false);

	if (!ret) {
		p->hung = false;
		p->was_reset = true;
	}
	return ret;
}

static int impact_ge_hq4_wait(struct impact_device *p, u32 bit, const char *what);

static void impact_sq_wait_hq(void *ctx, u32 bit, const char *what)
{
	impact_ge_hq4_wait(ctx, bit, what);
}

static bool ge_watch;
module_param(ge_watch, bool, 0444);
MODULE_PARM_DESC(ge_watch, "IRIX replay: from GFX_START on (200 ms earlier) a CPU 1 thread reports HEART ISR/cause/status/bus error changes, every 100 ms at least, over the console, no board or Xbow access (lock-up diagnosis) (default off)");

static bool impact_watch_on;

#ifdef CONFIG_SGI_IP30

/* busy waits only: the thread must not depend on CPU 0; HEART only, no Xbow access */
static int impact_watch_fn(void *arg)
{
	u64 v[6], last[6] = { 0 }, t0 = 0;
	u32 n = 0, k;

	while (!kthread_should_stop()) {
		if (!READ_ONCE(impact_watch_on)) {
			msleep(1);
			continue;
		}
		v[0] = impact_heart_rd(0x20000);
		v[1] = impact_heart_rd(0x10030);
		v[2] = impact_heart_rd(0x10040);
		v[3] = impact_heart_rd(0x80);
		v[4] = impact_heart_rd(0x88);
		v[5] = impact_heart_rd(0x90);
		/* HEART status bit 15 toggles on its own */
		for (k = 1; k < 6 && (v[k] == last[k] || (k == 3 && !((v[k] ^ last[k]) & ~0x8000ull))); k++)
			;
		if (k < 6 || v[0] - t0 > 1250000) {
			pr_emerg("impact-drm: watch %u: count %llx isr %llx cause %llx status %llx berr %llx/%llx\n",
				 n++, v[0], v[1], v[2], v[3], v[4], v[5]);
			memcpy(last, v, sizeof(v));
			t0 = v[0];
		}
		udelay(200);
	}
	return 0;
}

static struct task_struct *impact_watch_start(struct impact_device *p)
{
	struct task_struct *t;

	if (!ge_watch || num_online_cpus() < 2)
		return NULL;
	t = kthread_create(impact_watch_fn, p, "impact-watch");
	if (IS_ERR(t))
		return NULL;
	kthread_bind(t, 1);
	wake_up_process(t);
	return t;
}
#else
static struct task_struct *impact_watch_start(struct impact_device *p)
{
	return NULL;
}
#endif

static void impact_sq_mark(void *ctx, const char *s)
{
	impact_mtrace_mark(s);
	/* ge_watch: the CPU 1 report runs 200 ms before GFX_START's first access */
	if (ge_watch && !strcmp(s, "phase: GFX_START")) {
		WRITE_ONCE(impact_watch_on, true);
		msleep(200);
	}
}

static void impact_sq_quiet(void *ctx, bool on)
{
	impact_mtrace_quiet(on);
}

static void impact_sq_summary(void *ctx, const char *kind, u8 size, u32 off, u64 n)
{
	impact_mtrace_sum(kind, size, off, n);
}

static void impact_sq_fail(void *ctx, u32 idx, const char *what, int err, u64 v)
{
	struct impact_device *p = ctx;

	drm_err(&p->drm, "IRIX table entry %u (%s): error %d, last read 0x%llx\n", idx, what ?: "-", err, v);
}

static const struct impact_sq_ops impact_sq_board = {
	.rd = impact_sq_rd, .wr = impact_sq_wr, .hrd = impact_sq_hrd, .hwr = impact_sq_hwr,
	.delay = impact_sq_delay, .now_us = impact_sq_now, .xbow_reset = impact_sq_xbow,
	.xbow_reset_fb = impact_sq_xbow_fb,
	.wait_hq = impact_sq_wait_hq, .mark = impact_sq_mark, .quiet = impact_sq_quiet,
	.summary = impact_sq_summary, .fail = impact_sq_fail,
};

/*
 * The IRIX table of the board from its config byte (BDVERS1) as the PROM
 * left it: Product ID 2 and 3 (the Octane boards) with numGE in bits 1:0;
 * the bring-up differs by the GE count only (SI = SI+T, SSI = MXI tables
 * [T emulator]).  NULL: no table for the board.
 */
static const struct impact_sq_table *impact_board_irixseq(struct impact_device *p)
{
	u32 cfg = imp_rd8(p, p->chip->vc3 + 0x488);

	if (((cfg >> 5) & 3) < 2)
		return NULL;
	return impact_sq_table(cfg & 3);
}

/*
 * mgras_attach's mgrasInitBoard on IP30 up to MgrasInitDac from the IRIX
 * table: MgrasReset without switch info, MgrasGatherInfo with the GE-alive
 * program (sgi/mgras/ge11_probe.bin) on every GE, MgrasInitHQ, MgrasInitDMA
 * and MgrasInitDCBctrl; its display I2C probes are not replayed.  The GE
 * answer at 0x28004 gives the GE revision.  -ENODEV: the table does not
 * apply (other board, no probe image), the caller resets the board itself.
 */
int impact_board_init_irix(struct impact_device *p)
{
	struct impact_sq_run r = { .ops = &impact_sq_board, .ctx = p, .poll_us = 100000 };
	const struct firmware *fw = NULL;
	int first, end;
	u64 v = 0;
	int ret;

	r.tab = impact_board_irixseq(p);
	if (!r.tab)
		return -ENODEV;
	first = impact_sq_find(r.tab, "phase: mgrasInitBoard");
	end = impact_sq_find(r.tab, "phase: GFX_INITIALIZE");
	if (first < 0 || end < 0)
		return -ENODEV;
	if (firmware_request_nowarn(&fw, "sgi/mgras/ge11_probe.bin", p->dev)) {
		drm_info(&p->drm, "no sgi/mgras/ge11_probe.bin: board reset without the IRIX table\n");
		return -ENODEV;
	}
	r.first = first;
	r.end = end;
	r.probe = fw->data;
	r.probe_words = fw->size / 4;
	r.sub[SQS_WCTRL] = p->widget_ctrl;
	r.val = kcalloc(impact_sq_len(r.tab), sizeof(*r.val), GFP_KERNEL);
	ret = r.val ? impact_sq_check(&r) : -ENOMEM;
	if (ret == -EINVAL)
		drm_err(&p->drm, "IRIX table %s (ref %s): ge11_probe.bin does not fit\n", r.tab->config, r.tab->ref);
	if (!ret) {
		impact_hw_lock(p);
		ret = impact_sq_replay(&r);
		impact_hw_unlock(p);
	}
	if (!ret && !impact_sq_read_of(&r, IMP4_GE_DIAG1, &v))
		p->ge_probed = v & 0xff;
	p->board_irix = !ret;
	drm_info(&p->drm, "mgrasInitBoard from the IRIX table %s (ref %s): %d, GE answers 0x%08llx\n",
		 r.tab->config, r.tab->ref, ret, v);
	kfree(r.val);
	release_firmware(fw);
	return ret;
}

/*
 * IP30 GFX_INITIALIZE, GFX_DOWNLOAD hq3 / ge11 and GFX_START through
 * MgrasStart's idle MgrasCtxsw and its 0xff04 / 0xf200 tokens: IRIX's
 * accesses replayed from the generated table (impact_irixseq.h), board
 * values substituted; then the rest of MgrasStart.  The board was reset:
 * if the replay fails the raster back end is brought up all the same for
 * the console, 3D stays off.  hw_lock held, on CPU 0.
 */
static int impact_ge_irix(struct impact_device *p, const struct firmware *hq, const struct firmware *ge11,
			  const char *hq_name, const char *ge_name)
{
	struct impact_sq_run r = {
		.ops = &impact_sq_board, .ctx = p, .verify = ge_verify, .start = ge_start, .poll_us = 100000,
		.hq = hq->data, .hq_words = hq->size / 4, .ge = ge11->data, .ge_words = ge11->size / 4,
	};
	struct task_struct *watch;
	int first;
	u32 w[5], i;
	int ret;

	r.tab = impact_sq_table(p->num_ge);
	if (!r.tab) {
		drm_err(&p->drm, "no IRIX table for %u GE; 3D disabled\n", p->num_ge);
		return -ENODEV;
	}
	first = impact_sq_find(r.tab, "phase: GFX_INITIALIZE");
	if (first < 0)
		return -EINVAL;
	r.first = first;
	if (p->num_rss != r.tab->num_rss || strcmp(kbasename(hq_name), r.tab->hq3) ||
	    strcmp(kbasename(ge_name), r.tab->ge11)) {
		drm_err(&p->drm, "IRIX table is of %s (%u GE, %u RSS, %s): board has %u GE, %u RSS, %s; 3D disabled\n",
			r.tab->config, r.tab->num_ge, r.tab->num_rss, r.tab->hq3, p->num_ge, p->num_rss,
			kbasename(hq_name));
		return -ENODEV;
	}
	impact_irq_vector_words(p, w);
	r.sub[SQS_WCTRL] = p->widget_ctrl;
	r.sub[SQS_VEC70] = w[0];
	r.sub[SQS_VEC60] = w[1];
	r.sub[SQS_VEC68] = w[2];
	r.sub[SQS_WID30] = w[3];
	r.sub[SQS_WID38] = w[4];
	r.sub[SQS_FCADDR] = impact_fc_addr(p);
	r.sub[SQS_SLOT] = p->ge.ctx_base;
	for (i = 0; i < 3; i++)
		r.sub[SQS_IMG0 + i] = get_unaligned_be32(ge11->data + 4 * i);
	/* MgrasDownload: 0x493 for GE revision >= 3, else 0x9b61 (3D §3.3.1 [S, T]) */
	r.sub[SQS_XOP] = p->ge_rev >= 3 ? 0x493 : 0x9b61;
	r.sub[SQS_GE_N] = ge11->size / 12;
	/* gfx_flow_credit_tnum_get: 0x18 + the pipe, CPU 0 [S] */
	r.sub[SQS_TOKEN] = 0x18 << 3;
	/*
	 * MgrasInitialize: 0x40070 = 0x1000 | masterid << 8 | tnum << 3 [S];
	 * masterid = HEART status & 0xf as heart_startup keeps it [S]: the
	 * board's credit returns go to that widget (the stub's 0 lost them)
	 */
	r.sub[SQS_FCINIT] = 0x1000 | (impact_heart_rd(0x80) & 0xf) << 8 | r.sub[SQS_TOKEN];
	drm_info(&p->drm, "flow control credit returns to widget %llu (0x40070 = %#llx)\n",
		 (r.sub[SQS_FCINIT] >> 8) & 0xf, r.sub[SQS_FCINIT]);
	if (impact_sq_check(&r)) {
		drm_err(&p->drm, "IRIX table %s (ref %s) does not fit the microcode files; 3D disabled\n",
			r.tab->config, r.tab->ref);
		return -EINVAL;
	}
	r.val = kcalloc(impact_sq_len(r.tab), sizeof(*r.val), GFP_KERNEL);
	if (!r.val)
		return -ENOMEM;
	if (!p->ge_rev)
		drm_info(&p->drm, "GE revision unknown: GE start operand 0x9b61 (GE11); GE12 boards need ge_reset=1 (GE-alive program) or ge_rev=3\n");
	atomic_andnot(BIT(19) | BIT(28), &p->hq_seen);
	p->fc_on = true;
	p->fc_cpu = 0;
	p->fc_credit = 0x80;
	p->was_reset = false;
	watch = impact_watch_start(p);
	ret = impact_sq_replay(&r);
	WRITE_ONCE(impact_watch_on, false);
	if (watch)
		kthread_stop(watch);
	/* the idle context's HQ values as MgrasStart's switch saved them (new nodes copy them) */
	if (!ret) {
		static const u32 off[5] = { 0x11000, 0x11008, 0x11040, 0x11030, 0x11050 };
		u64 v[5] = { 0 };

		for (i = 0; i < 5; i++)
			impact_sq_read_of(&r, off[i], &v[i]);
		p->ge.idle.hq = (struct impact_ctx_hq){ v[0], v[1], v[2], v[3], v[4] };
	}
	kfree(r.val);
	drm_info(&p->drm, "IRIX table %s (ref %s): %d at entry %u, HQ3 mismatches %u, GE11 %u/%u\n",
		 r.tab->config, r.tab->ref, ret, r.at, r.hq_bad, r.ge_bad[0], r.ge_bad[1]);
	impact_dma_forget(p);
	if (!p->was_reset) {
		p->board_dead = true;
		return ret ?: -EIO;
	}
	if (!ret && ge_start) {
		p->ge.hq_loaded = p->ge.ge_loaded = true;
		p->ge.idle.started = true;
		p->ge.cur = &p->ge.idle;
		p->ge.cur_slot = 0;
		p->flow_active = true;
		/* IRIX writes the user port at +0x120400 from GFX_INITIALIZE on [T] */
		if (p->chip->cfifo_vendor)
			p->cfifo = p->chip->cfifo_vendor;
		ret = impact_ge_start_tail(p);
		/* the 2D context: the first free slot, like the X server's node the first client of the board */
		impact_ge_x_slot(p);
		/* tables only while a client context is in (mgrasDmaUtil's RRM_CheckValidFault [S]) */
		if (!ret)
			ret = impact_ge_x_ctx(p);
		/* the IRIX microcode runs without a usable context: no 2D either */
		if (ret) {
			p->ge.ge_loaded = false;
			p->board_dead = true;
		}
	} else if (impact_raster_init(p, false)) {
		p->board_dead = true;
	}
	if (!p->board_dead && impact_kpool_install(p))
		drm_warn(&p->drm, "kernel DMA pool table not reinstalled\n");
	return ret;
}

static int impact_ge_init_hw(struct impact_device *p);

static long impact_ge_init_fn(void *arg)
{
	return impact_ge_init_hw(arg);
}

/*
 * On IP30 the user port is HEART flow-controlled for CPU 0 from GFX_INITIALIZE
 * on (fc_mode 0x100): the whole GE bring-up runs there.  Afterwards the flow
 * stays attached as IRIX keeps it for the graphics process, and follows the
 * CPU that stores to the user port (impact_flow_own).
 */
int impact_ge_init(struct impact_device *p)
{
	if (!p->chip->xio || !cpu_online(0))
		return impact_ge_init_hw(p);
	return work_on_cpu(0, impact_ge_init_fn, p);
}

/*
 * MgrasCtxsw's flow hand-over [T hw, irixseq Ctxsw]: 0x40068 = 1, B+0 read,
 * gfx_flow_detach_me, CFIFO level, 0x40080 = 0, credits 0x80 - level
 * (gfx_flow_credit_count_set), gfx_flow_attach_me for cpu, 0x40070 & ~0xf8 |
 * credit tnum (0x18 + pipe) << 3, 0x40068 = 0.  hw_lock held, preemption off.
 */
void impact_flow_handover(struct impact_device *p, int cpu)
{
	u32 lvl;

	imp_wr32(p, IMP4_FLOW_40068, 1);
	imp_rd32(p, 0);
	impact_fc_detach(p);
	lvl = imp_rd32(p, p->chip->fifostatus) & 0xff;
	imp_wr32(p, IMP4_FLOW_40080, 0);
	p->fc_credit = (u32)((0x80 - lvl) << 3) >> 3;
	impact_fc_attach(p, cpu);
	imp_wr32(p, IMP4_FLOW_40070, (imp_rd32(p, IMP4_FLOW_40070) & ~0xf8u) | (0x18u + cpu) << 3);
	imp_wr32(p, IMP4_FLOW_40068, 0);
}

/*
 * The FIFO writer moved to another CPU: MgrasSuspend (mgras.o 0x51f0 [S]:
 * 0x40068 = 1, B+0 read, gfx_flow_detach_me keeping the HEART count) and
 * MgrasResume (0x5270 [S]: gfx_flow_attach_me with that count, 0x40070 &
 * ~0xf8 | tnum << 3, 0x40068 = 0).  IRIX carries the count: returns held
 * while 0x40068 = 1 [I] arrive after the release, so a count below
 * 0x80 - level at the detach is expected.  hw_lock held, preemption off.
 */
void impact_flow_own(struct impact_device *p)
{
	int cpu = smp_processor_id();

	if (!p->flow_active || p->board_dead || (p->fc_on && p->fc_cpu == cpu))
		return;
	if (p->fc_on) {
		imp_wr32(p, IMP4_FLOW_40068, 1);
		imp_rd32(p, 0);
		impact_fc_detach(p);
	}
	impact_fc_attach(p, cpu);
	imp_wr32(p, IMP4_FLOW_40070, (imp_rd32(p, IMP4_FLOW_40070) & ~0xf8u) | (0x18u + cpu) << 3);
	imp_wr32(p, IMP4_FLOW_40068, 0);
}

static void impact_eram_mm_release(struct drm_device *drm, void *arg)
{
	struct impact_device *p = arg;

	drm_mm_takedown(&p->ge.eram_mm);
}

static int impact_ge_init_hw(struct impact_device *p)
{
	const struct firmware *hq = NULL, *ge11 = NULL, *u = NULL;
	const char *set;
	char name[3][40];
	u32 i;
	int ret;

	if (!ge || !p->chip->ge)
		return 0;
	if (!p->num_ge) {
		drm_info(&p->drm, "no GE on the board, 3D disabled\n");
		return 0;
	}
	/*
	 * Octane: the IRIX bring-up needs real HEART vectors: with the board's
	 * interrupts on vector 0 MgrasStart's context save request locks the
	 * XIO fabric [T hw]
	 */
	if (p->chip->xio && !p->irq_ok) {
		drm_err(&p->drm, "ge=1 needs irq=1 (HEART interrupt vectors) on the Octane; 3D disabled\n");
		return 0;
	}
	if (ge_probe) {
		impact_hw_lock(p);
		ret = impact_wait_idle(p) ?: impact_ge_probe(p);
		impact_hw_unlock(p);
		if (ret >= 0 && !p->ge_rev)
			p->ge_rev = ret;
	}
	p->ge.set = impact_ge_set(p);
	set = impact_ge_set_name[p->ge.set];
	snprintf(name[0], sizeof(name[0]), "sgi/mgras/hq3%s.bin", set);
	snprintf(name[1], sizeof(name[1]), "sgi/mgras/ge11%s.bin", set);
	snprintf(name[2], sizeof(name[2]), "sgi/mgras/hq3%s.u", set);
	if (firmware_request_nowarn(&hq, name[0], p->dev) ||
	    firmware_request_nowarn(&ge11, name[1], p->dev) ||
	    firmware_request_nowarn(&u, name[2], p->dev)) {
		drm_info(&p->drm, "no IRIX microcode %s, %s, %s: 3D disabled\n",
			 name[0], name[1], name[2]);
		goto out;
	}
	if (hq->size != HQ3_BIN_SIZE || ge11->size != GE11_BIN_SIZE || u->size < HQ3_U_MIN) {
		drm_err(&p->drm, "unexpected microcode sizes %zu/%zu/%zu\n",
			hq->size, ge11->size, u->size);
		goto out;
	}
	if (impact_ge_config(p, u)) {
		drm_err(&p->drm, "%s: no usable context configuration\n", name[2]);
		goto out;
	}
	/* libGLcore's SYMBOL_LOCATION copy of the .u: bytes 0x2c..0x82b */
	p->ge.symbols = kmalloc_array(IMPACT_GE_SYMBOLS, sizeof(u32), GFP_KERNEL);
	if (!p->ge.symbols)
		goto out;
	for (i = 0; i < IMPACT_GE_SYMBOLS; i++)
		p->ge.symbols[i] = get_unaligned_be32(u->data + 0x2c + 4 * i);

	impact_hw_lock(p);
	if (p->chip->xio) {
		ret = impact_ge_irix(p, hq, ge11, name[0], name[1]);
		goto loaded;
	}
	ret = impact_wait_idle(p);
	if (!ret) {
		impact_mtrace_mark("phase: GFX_INITIALIZE");
		impact_ge_initialize(p);
		impact_mtrace_mark("phase: GFX_DOWNLOAD hq3");
		ret = impact_ge_load_hq(p, hq);
	}
	if (!ret) {
		p->ge.hq_loaded = true;
		impact_mtrace_mark("phase: GFX_DOWNLOAD ge11");
		/* MgrasDownload: 0x493 for GE revision >= 3, else 0x9b61 (3D §3.3.1 [S, T]) */
		ret = impact_ge_load_ge11(p, ge11, p->ge_rev >= 3 ? 0x493 : 0x9b61);
		if (ret > 0)
			ret = -EIO;
	}
	if (!ret && ge_start) {
		p->ge.ge_loaded = true;
		impact_mtrace_mark("phase: GFX_START");
		ret = impact_ge_start(p);
		if (ret)
			p->ge.ge_loaded = false;
	}
loaded:
	if (p->ge.ge_loaded && p->ge.eram_free && !p->ge.eram_init) {
		drm_mm_init(&p->ge.eram_mm, 0x10000 - p->ge.eram_free, p->ge.eram_free);
		p->ge.eram_init = true;
		/* contexts of files closed after remove still free their nodes */
		if (drmm_add_action(&p->drm, impact_eram_mm_release, p))
			drm_warn(&p->drm, "ERAM allocator not released at device release\n");
	}
	impact_hw_unlock(p);
	drm_info(&p->drm, "microcode set \"%s\" %s for %u GE, %u GE contexts at 0x%x size 0x%x, emh 0x%x\n",
		 set, p->ge.ge_loaded ? "loaded" : "failed", p->num_ge, p->ge.ctx_count - 1,
		 p->ge.ctx_base, p->ge.ctx_size, p->ge.cfg[10]);
out:
	release_firmware(u);
	release_firmware(ge11);
	release_firmware(hq);
	/* a failed reset bring-up leaves no usable board: give up the probe */
	return p->board_dead ? -EIO : 0;
}

/*
 * MgrasDestroyDDRN, last request gone: flow detached, B+0x40070 = 0 [S];
 * also when the replay attached it (GFX_INITIALIZE's pipe_head_init) and
 * failed before GFX_START completed.
 */
void impact_ge_flow_release(struct impact_device *p)
{
	mutex_lock(&p->hw_lock);
	p->flow_active = false;
	if (p->fc_on && !p->board_dead) {
		imp_wr32(p, IMP4_FLOW_40068, 1);
		imp_rd32(p, 0);
		impact_fc_detach(p);
		imp_wr32(p, IMP4_FLOW_40070, 0);
	}
	mutex_unlock(&p->hw_lock);
}

void impact_ge_fini(struct impact_device *p)
{
	impact_ge_flow_release(p);
	p->ge.ge_loaded = false;
	kfree(p->ge.symbols);
	p->ge.symbols = NULL;
	if (p->ge.tx_tbl)
		dma_free_coherent(p->dev, (size_t)p->ge.tx_cap * sizeof(u32), p->ge.tx_tbl, p->ge.tx_dma);
	p->ge.tx_tbl = NULL;
	p->ge.tx_cap = 0;
}

/*
 * Wait for an HQ3 status bit the IRIX switch sleeps on, enabled alone in the
 * mask: polled [I], or taken by the irq=1 handler, which disables it.  As
 * the handler: bits 19 and 6 acknowledged and disabled, bit 16 disabled.
 */
static int impact_ge_hq3_wait(struct impact_device *p, u32 bit, const char *what)
{
	const struct impact_chip *c = p->chip;
	ktime_t end = ktime_add_ms(ktime_get(), 10);

	for (;;) {
		if (imp_rd32(p, c->intr_status) & bit) {
			if (bit != BIT(16))
				imp_wr32(p, c->intr_ack, bit);
			imp_wr32(p, c->intr_disable, bit);
			return 0;
		}
		if (!(imp_rd32(p, c->intr_mask) & bit))
			return 0;
		if (ktime_after(ktime_get(), end))
			break;
		cpu_relax();
	}
	drm_warn_once(&p->drm, "context switch: no HQ3 status 0x%x (%s)\n", bit, what);
	return -ETIMEDOUT;
}

/*
 * MgrasCtxsw on GIO (3D §10.6 [T IP28 idle switch, S]): save HQ config,
 * companion, enable mask and 0x50010; HQ config & ~0x88; DMA wait: unless
 * flags bit 16, 0x70104 bits 2:0 clear while bit 9 is clear, else interrupt
 * bit 16; idle incoming: 0x70104 bit 9 clear; enable bit 19 alone, save
 * request 0x50050 = 0x4fc, wait; enable bit 6 alone, companion back; the 63
 * words as 32-bit stores to 0x70084, each after CFIFO level <= threshold - 2;
 * wait bit 6; restore 0x5000c = 0xf0, HQ config, 0x5001c = -1, enables
 * (current 31:26 | saved 25:0), 0x50014 = -1, 0x50010; idle incoming: 0xf400.
 * No HEART flow control.  hw_lock held.
 */
static int impact_ge_switch_gio(struct impact_device *p, u32 slot, const u32 w[63])
{
	const struct impact_chip *c = p->chip;
	u32 cfg0 = imp_rd32(p, c->hq_cfg0);
	u32 en = imp_rd32(p, c->intr_mask), r10 = imp_rd32(p, IMP3_HQ_50010), v, i;
	ktime_t end = ktime_add_ms(ktime_get(), 100);
	int ret = 0;

	if (p->num_ge)
		imp_wr32(p, c->hq_cfg0, cfg0 & ~0x88);
	if (!(imp_rd32(p, IMP3_FLAGS) & BIT(16))) {
		for (;;) {
			v = imp_rd32(p, c->dmabusy);
			if (!(v & BIT(9)) && !(v & 7))
				break;
			if (v & BIT(9)) {
				imp_wr32(p, c->intr_mask, BIT(16));
				imp_wr32(p, c->intr_disable, 0xfffeffff);
				ret = impact_ge_hq3_wait(p, BIT(16), "DMA");
				break;
			}
			if (ktime_after(ktime_get(), end)) {
				ret = -ETIMEDOUT;
				break;
			}
			cpu_relax();
		}
	}
	if (!slot && !ret)
		ret = impact_wait_reg(p, c->dmabusy, BIT(9), 0, "DMA bit 9");
	if (ret)
		return ret;

	imp_wr32(p, c->intr_mask, BIT(19));
	imp_wr32(p, c->intr_disable, 0xfff7ffff);
	imp_wr32(p, c->ctxsw_port, 0x4fc);
	ret = impact_ge_hq3_wait(p, BIT(19), "save");
	imp_wr32(p, c->intr_mask, BIT(6));
	imp_wr32(p, c->intr_disable, 0xffffffbf);
	imp_wr32(p, c->hq_cfg1, IMP_HQ_CFG1_RUN);
	for (i = 0; i < 63 && !ret; i++) {
		end = ktime_add_ms(ktime_get(), 10);
		for (;;) {
			v = imp_rd32(p, c->fifostatus);
			if ((v & 0x7f) + 2 <= ((v >> 22) & 0x7f))
				break;
			if (ktime_after(ktime_get(), end)) {
				impact_hw_fault(p, "context words");
				ret = -ETIMEDOUT;
				break;
			}
			cpu_relax();
		}
		if (!ret)
			impact_fifo_tok(p, w[i]);
	}
	if (!ret)
		ret = impact_ge_hq3_wait(p, BIT(6), "restore");

	imp_wr32(p, c->intr_ack, 0xf0);
	imp_wr32(p, c->hq_cfg0, cfg0);
	imp_wr32(p, c->intr_disable, 0xffffffff);
	imp_wr32(p, c->intr_mask, (imp_rd32(p, c->intr_mask) & 0xfc000000) | (en & 0x03ffffff));
	imp_wr32(p, IMP3_HQ_50014, 0xffffffff);
	imp_wr32(p, IMP3_HQ_50010, r10);
	if (!slot)
		impact_fifo_tok(p, 0xf400);
	return ret;
}

/*
 * HQ status bit of an IRIX semaphore sleep: polled, or taken by the irq=1
 * handler; bounded by MgrasCtxsw's itimeout of 100 ticks (1 s at HZ 100) [S]
 */
static int impact_ge_hq4_wait(struct impact_device *p, u32 bit, const char *what)
{
	ktime_t end = ktime_add_ms(ktime_get(), 1000);

	while (!(imp_rd32(p, p->chip->intr_status) & bit) && !(atomic_read(&p->hq_seen) & bit)) {
		if (ktime_after(ktime_get(), end)) {
			drm_warn_once(&p->drm, "context switch: no HQ status 0x%x (%s)\n", bit, what);
			impact_hw_fault(p, what);
			return -ETIMEDOUT;
		}
		cpu_relax();
	}
	return 0;
}

/*
 * MgrasCtxsw on IP30 as the IRIX table replays it on the board (MgrasStart's
 * idle switch [T hw], S for the per-context values): 0x11028 = 0x80, the
 * outgoing context's 0x11000 / 0x11008 / 0x11040 / 0x11030 / 0x11050
 * saved; HQ config & ~0x88; outgoing idle: 0x20200 bit 9 clear; 0x11058 =
 * 0xffffffef, save request 0x130500 = 0x4fc; bit 19; the incoming
 * context's companion; the 63 words; bit 28; flow: 0x40068 = 1, B+0 read,
 * detach, CFIFO level, 0x40080 = 0, credit 0x80 - level
 * (gfx_flow_credit_count_set), attach, credit token, 0x40068 = 0; 0x11048 =
 * -1, 0x40088 = 1, 0x11020 = 0x80, its read, 0x11028 = 0x70; the incoming
 * context's HQ config and enables, 0x11050 = (saved & ~0x1f8) | (current &
 * 0x1e8), 0x11038 = -1, 0x11030; idle incoming: 0xf400.  One CPU without
 * preemption, as IRIX switches at splhi: the flow is not moved inside.
 * hw_lock held.
 */
static int impact_ge_switch_xio(struct impact_device *p, struct impact_gectx *ic, const u32 w[63])
{
	const struct impact_chip *c = p->chip;
	struct impact_ge *g = &p->ge;
	struct impact_ctx_hq cur, in;
	u32 i;
	int ret = 0;

	/* a hung board would only spin the save and restore waits */
	if (p->hung || p->board_dead)
		return -EIO;
	impact_irq_hold(p, false, true);
	preempt_disable();
	impact_flow_own(p);
	impact_mtrace_mark("MgrasCtxsw");
	imp_wr32(p, c->intr_ack, 0x80);
	cur.cfg0 = imp_rd32(p, c->hq_cfg0);
	cur.cfg1 = imp_rd32(p, c->hq_cfg1);
	cur.en = imp_rd32(p, c->intr_mask);
	cur.r30 = imp_rd32(p, c->r11030);
	cur.r50 = imp_rd32(p, IMP4_HQ_FC_ENABLE);
	if (g->cur)
		g->cur->hq = cur;
	in = ic->started ? ic->hq : g->idle.hq;
	imp_wr32(p, c->hq_cfg0, cur.cfg0 & ~0x88);
	if (!g->cur_slot) {
		ret = impact_wait_reg(p, c->dmabusy, BIT(9), 0, "DMA bit 9");
		if (ret)
			goto restore;
	}
	atomic_andnot(BIT(19) | BIT(28), &p->hq_seen);
	imp_wr32(p, c->r11058, 0xffffffef);
	imp_wr32(p, c->ctxsw_port, 0x4fc);
	ret = impact_ge_hq4_wait(p, BIT(19), "save");
	if (ret)
		goto restore;
	/* MgrasGeneralInterrupt's acknowledge of bit 19 [S]: its handler is held here */
	imp_wr32(p, c->intr_ack, BIT(19));
	imp_wr32(p, c->hq_cfg1, in.cfg1);
	ret = impact_wait_fifo(p, 63);
	for (i = 0; i < 63 && !ret; i++)
		impact_fifo_w32(p, 0, w[i]);
	if (!ret)
		ret = impact_ge_hq4_wait(p, BIT(28), "restore");
	if (!ret)
		imp_wr32(p, c->intr_ack, BIT(28));

	impact_flow_handover(p, p->fc_cpu);
restore:
	imp_wr32(p, c->intr_disable, 0xffffffff);
	imp_wr32(p, c->r40088, 1);
	imp_wr32(p, c->intr_status, 0x80);
	imp_rd32(p, c->intr_status);
	imp_wr32(p, c->intr_ack, 0x70);
	imp_wr32(p, c->hq_cfg0, in.cfg0);
	imp_wr32(p, c->intr_mask, in.en);
	imp_wr32(p, IMP4_HQ_FC_ENABLE, (in.r50 & ~0x1f8u) | (cur.r50 & 0x1e8u));
	imp_wr32(p, c->r11038, 0xffffffff);
	imp_wr32(p, c->r11030, in.r30);
	if (ic == &g->idle && !ret)
		impact_fifo_w32(p, 0, 0xf400);
	preempt_enable();
	impact_irq_hold(p, false, false);
	return ret;
}

/*
 * MgrasCtxsw's record words 2..62 (index 0 here = word 2) and their flag
 * bits [S mgras.o]: 0x20000000 words 2..15 window state (MgrasValidateClip,
 * for the X server MgrasThrowManagerRssShadow), 0x04000000 words 16/17 the
 * draw banks (MgrasValidateBanks, the 0x9808 values), 0x08000000 words
 * 18..39 the RSS registers the X server may have changed
 * (MgrasThrowManagerRssShadow), 0xc0000000 the first switch-in.
 */
static const u16 impact_rec_win[14] = {
	0x115, 0x14f, 0x17b, 0x14d, 0x14e, 0x14b, 0x14c, 0x149, 0x14a, 0x147, 0x148, 0x16d, 0x115, 0x16d
};
static const u16 impact_rec_xregs[22] = {
	0x046, 0x047, 0x153, 0x110, 0x140, 0x141, 0x112, 0x161, 0x162, 0x163, 0x164,
	0x176, 0x177, 0x178, 0x160, 0x16f, 0x068, 0x069, 0x113, 0x114, 0x157, 0x156
};

bool impact_ge_in_x(struct impact_device *p)
{
	struct impact_ge *g = &p->ge;

	return !g->ge_loaded || (g->cur && g->cur->x);
}

/* an RSS register write of the X role (kernel or X server) into the X shadow */
void impact_ge_xshadow(struct impact_device *p, u64 w)
{
	u32 h = w >> 32, unit = IMP_HDR_UNIT(h), reg = IMP_HDR_OP(h);

	if (IMP_HDR_PREFIX(h) || IMP_HDR_BYTES(h) != 4 ||
	    (unit != IMP_UNIT_RSS && unit != IMP_UNIT_RSS_EXEC) || reg >= IMPACT_RSS_REGS)
		return;
	if (impact_ge_in_x(p))
		p->ge.x_rss[reg] = (u32)w;
}

/* MgrasValidateClip / MgrasValidateBanks for a GL context: its window words (0xe43c form) and banks */
void impact_ge_record_window(struct impact_device *p, struct impact_gectx *c, const u32 win[15], const u32 back[2])
{
	u32 *r = c->rec, i;

	/* 0xe43c words 0..11, 13, 14 (word 12 is the token's own) */
	for (i = 0; i < 12; i++)
		r[i] = win[i];
	r[12] = win[13];
	r[13] = win[14];
	c->flag |= 0x20000000;
	r[14] = back[0];
	r[15] = back[1];
	c->flag |= 0x04000000;
}

/* MgrasThrowManagerRssShadow: the X role switches out to the incoming context */
static void impact_ge_throw_x(struct impact_device *p, struct impact_gectx *out, struct impact_gectx *in)
{
	struct impact_ge *g = &p->ge;
	u32 i;

	for (i = 0; i < ARRAY_SIZE(impact_rec_win); i++)
		out->rec[i] = g->x_rss[impact_rec_win[i]];
	out->flag |= 0x20000000;
	for (i = 0; i < ARRAY_SIZE(impact_rec_xregs); i++)
		in->rec[16 + i] = g->x_rss[impact_rec_xregs[i]];
	in->flag |= 0x08000000;
}

static int impact_ge_switch_flag(struct impact_device *p, struct impact_gectx *in, u32 flag)
{
	struct impact_ge *g = &p->ge;
	u32 w[63] = { 0 };
	int ret;

	if (!g->ge_loaded)
		return 0;
	/* no command pool segment of the outgoing context left in the HQ at its save */
	ret = impact_ring_sync(p);
	if (ret)
		return ret;
	/* the incoming context's first words: its ERAM slot (idle: the .u base, 0xb27 [T]), flag */
	w[0] = g->ctx_base + in->slot * g->ctx_size;
	w[1] = flag;
	if (p->chip->xio) {
		/* the idle context's MgrasStart switch-in sends 0 (later its 0x90000000) [T] */
		if (in != &g->idle && !in->started)
			in->flag |= 0xc0000000;
		w[1] = in->flag;
		memcpy(&w[2], in->rec, sizeof(in->rec));
	}
	if (!p->chip->xio) {
		ret = impact_ge_switch_gio(p, in->slot, w);
		if (ret)
			return ret;
		if (in != &g->idle && !in->started) {
			ret = impact_wait_fifo(p, 2);
			if (ret)
				return ret;
			impact_fifo_cmd(p, imp_cmd(0x0000eb04, 0));
		}
		in->started = true;
		g->cur = in;
		g->cur_slot = in->slot;
		return 0;
	}
	ret = impact_ge_switch_xio(p, in, w);
	if (ret)
		return ret;
	/* MgrasCtxsw +0x264..0x2b8: one-shot flag bits, of the idle context only 0x08000000 [S] */
	in->flag &= in != &g->idle ? ~0xec000000u : ~0x08000000u;
	/* MgrasAddTexSpace: texture base slot 0 for a new GL context (3D §5.3 step 1); X takes none [T] */
	if (in != &g->idle && !in->started && !in->x && !impact_wait_fifo(p, 2))
		impact_fifo_cmd(p, imp_cmd(0x0000eb04, 0));

	in->started = true;
	g->cur = in;
	g->cur_slot = in->slot;
	/* the command pool table is HQ context state: install it again into the incoming context */
	p->tbl[4].owner_id = 0;
	p->tbl[4].entries = 0;
	/* MgrasPcxSwap +0x1060: the manager's first switch-in sends the texmode1 list [S] */
	if (in == &g->x)
		return impact_ge_manager_texmode(p);
	return 0;
}

/*
 * 2D work after GFX_START runs in a context of its own, as the IRIX X server
 * draws only in its node's context and MgrasStart leaves the idle context
 * parked behind its 0xf200 / 0x000a0704 tokens (the next FIFO words stay in
 * the FIFO [T hw]): switched in before kernel uploads, mode sets and
 * submissions without a GE context.  hw_lock held.
 */
int impact_ge_x_ctx(struct impact_device *p)
{
	if (!p->ge.ge_loaded || !p->ge.x.slot || impact_ge_is_current(p, &p->ge.x))
		return 0;
	return impact_ge_switch(p, &p->ge.x);
}

/* c is the context in the board (a freed one is not) */
bool impact_ge_is_current(struct impact_device *p, struct impact_gectx *c)
{
	return c == p->ge.cur;
}

/* MgrasResetTxTbl_Kern(selector) [S mgras_dma.o 0x290, T irix_seq_rrm x-fill-after-a] */
static void impact_ge_reset_txtbl(struct impact_device *p, u32 s)
{
	u32 i;

	impact_kport_w32(p, 0, IMP_KP_TXBASE(s));
	impact_kport_cmd(p, 9);
	impact_kport_cmd(p, imp_cmd(IMP_KP_TXMAX(s), 0));
	impact_kport_cmd(p, imp_cmd(IMP_KP_PGBITS(s), 0));
	impact_kport_cmd(p, imp_cmd(IMP_KP_484B(s), 0x00180000));
	for (i = 0; i < 5; i++)
		impact_kport_w32(p, 0, IMP_HQ_DMA_READY);
}

/*
 * MgrasInstallTxTbl_Kern(B, 2, board+0x6a8, board+0x6b0) [S mgras_dma.o 0x1a8, T irixemu
 * ctx8]: TXBASE, the table, TXMAX entries, PGBITS 10, 0x84b + 2 0x180000, five 0x000e0100.
 */
static void impact_ge_tx_install(struct impact_device *p)
{
	struct impact_ge *g = &p->ge;
	u32 i;

	dma_wmb();
	impact_kport_w32(p, 0, IMP_KP_TXBASE(2));
	impact_kport_cmd(p, g->tx_dma);
	impact_kport_cmd(p, imp_cmd(IMP_KP_TXMAX(2), g->tx_cap));
	impact_kport_cmd(p, imp_cmd(IMP_KP_PGBITS(2), 10));
	impact_kport_cmd(p, imp_cmd(IMP_KP_484B(2), 0x00180000));
	for (i = 0; i < 5; i++)
		impact_kport_w32(p, 0, IMP_HQ_DMA_READY);
}

/* PG_LIST_0 of selector 2 offset v: (0x8000 + (v >> 22)) << 16 [S] */
static u32 impact_ge_tx_list(u32 v)
{
	return (0x8000u + (u32)((s32)v >> 22)) << 16;
}

/*
 * MgrasEramRead(board, U, V, W) [S mgras.o 0xf18, T irixemu ctx8 octane-mxi-hw]: per GE the
 * page set-up of selector 2 offset V (width 0x20000, offset V & 0xfff, start V & ~0xfff, one
 * line of W words), DMACTRL 0xbd, then 0xfc08 {index, count} 0x100 chunks of up to 0x3ffe
 * words, 0xf900 after each full one; index U, count W + 1 to even, from U - 1 when V is 4
 * mod 8; V advances by W words per GE.  No completion wait.
 */
static int impact_ge_eram_read(struct impact_device *p, u32 u, u32 v, u32 w)
{
	u32 i, idx, n, k;
	bool full;
	int ret;

	impact_ge_tx_install(p);
	for (i = 0; i < p->num_ge; i++) {
		ret = impact_wait_fifo(p, 14);
		if (ret)
			return ret;
		impact_fifo_cmd(p, imp_cmd(IMP_HQ_PG_LIST_0, impact_ge_tx_list(v)));
		impact_fifo_cmd(p, imp_cmd(IMP_HQ_PG_WIDTH, 0x20000));
		impact_fifo_cmd(p, imp_cmd(IMP_HQ_PG_OFFSET, v & 0xfff));
		impact_fifo_cmd(p, imp_cmd(IMP_HQ_PG_STARTADDR, v & 0xfffff000));
		impact_fifo_cmd(p, imp_cmd(IMP_HQ_PG_LINECNT, 1));
		impact_fifo_cmd(p, imp_cmd(IMP_HQ_PG_WIDTHA, w << 2));
		impact_fifo_cmd(p, imp_cmd(IMP_HQ_DMACTRL, 0xbd));
		idx = v & 4 ? u - 1 : u;
		n = (v & 4 ? w + 2 : w + 1) & ~1u;
		v += w << 2;
		for (; n; n -= k, idx += k) {
			full = n >= 0x3fff;
			k = full ? 0x3ffe : n;
			ret = impact_wait_fifo(p, 5);
			if (ret)
				return ret;
			impact_fifo_cmd(p, imp_cmd(0x0000fc08, idx));
			impact_fifo_cmd(p, imp_cmd(k, 0x100));
			if (full)
				impact_fifo_w32(p, 0, 0xf900);
		}
	}
	p->ge.tx_busy = true;
	return 0;
}

/*
 * MgrasEramWrite(board, V, U, W) [S mgras.o 0x11f0, T irixemu ctx8 octane-mxi-hw]: PIXELFORMAT
 * 0xe00; per GE chunks of up to 0x384 words: PG_LIST_0 as the read, width 0x20000, start V,
 * one line, offset (bytes so far, on over the GEs), 0xfd04 {chunk}, WIDTHA chunk * 4,
 * DMACTRL 0xa5, 0xfb08 {address, chunk}; 0xfa00 after each GE.
 */
static int impact_ge_eram_write(struct impact_device *p, u32 v, u32 u, u32 w)
{
	u32 i, left, at, k, off = 0;
	int ret;

	impact_ge_tx_install(p);
	ret = impact_wait_fifo(p, 2);
	if (ret)
		return ret;
	impact_fifo_cmd(p, imp_cmd(IMP_HQ_PIXELFORMAT, 0xe00));
	for (i = 0; i < p->num_ge; i++) {
		for (left = w, at = u; left; left -= k, at += k, off += k << 2) {
			k = min(left, 0x384u);
			ret = impact_wait_fifo(p, 19);
			if (ret)
				return ret;
			impact_fifo_cmd(p, imp_cmd(IMP_HQ_PG_LIST_0, impact_ge_tx_list(v)));
			impact_fifo_cmd(p, imp_cmd(IMP_HQ_PG_WIDTH, 0x20000));
			impact_fifo_cmd(p, imp_cmd(IMP_HQ_PG_STARTADDR, v));
			impact_fifo_cmd(p, imp_cmd(IMP_HQ_PG_LINECNT, 1));
			impact_fifo_cmd(p, imp_cmd(IMP_HQ_PG_OFFSET, off));
			impact_fifo_cmd(p, imp_cmd(0x0000fd04, k));
			impact_fifo_cmd(p, imp_cmd(IMP_HQ_PG_WIDTHA, k << 2));
			impact_fifo_cmd(p, imp_cmd(IMP_HQ_DMACTRL, 0xa5));
			impact_fifo_cmd(p, imp_cmd(0x0000fb08, at));
			impact_fifo_w32(p, 0, k);
		}
		ret = impact_wait_fifo(p, 1);
		if (ret)
			return ret;
		impact_fifo_w32(p, 0, 0xfa00);
	}
	p->ge.tx_busy = true;
	return 0;
}

/* the board done with earlier ERAM transfers before their table or backing change [I: the table edit rule] */
static int impact_ge_tx_quiet(struct impact_device *p)
{
	int ret;

	if (!p->ge.tx_busy || !p->ge.ge_loaded || p->hung || p->board_dead)
		return 0;
	ret = p->flow_active && !impact_ge_in_x(p) ? impact_ge_fence(p) : impact_wait_idle(p);
	if (!ret)
		p->ge.tx_busy = false;
	return ret;
}

/* the selector 2 table for at least need entries; hw_lock held */
static int impact_ge_tx_reserve(struct impact_device *p, u32 need)
{
	struct impact_ge *g = &p->ge;
	u32 cap = max(g->tx_cap, IMPACT_TX_BLOCK), *t;
	dma_addr_t dma;
	int ret;

	if (need <= g->tx_cap)
		return 0;
	while (cap < need)
		cap *= 2;
	t = dma_alloc_coherent(p->dev, (size_t)cap * sizeof(u32), &dma, GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	if (g->tx_tbl) {
		ret = impact_ge_tx_quiet(p);
		if (ret) {
			dma_free_coherent(p->dev, (size_t)cap * sizeof(u32), t, dma);
			return ret;
		}
		memcpy(t, g->tx_tbl, (size_t)g->tx_cap * sizeof(u32));
		dma_free_coherent(p->dev, (size_t)g->tx_cap * sizeof(u32), g->tx_tbl, g->tx_dma);
	}
	g->tx_tbl = t;
	g->tx_dma = dma;
	g->tx_cap = cap;
	return 0;
}

/*
 * MgrasCreateDDRN 0x29ec..0x2a98 [S]: host backing of ctx_size words per GE in 16 KiB pages,
 * four selector 2 entries (4 KiB frames) per page from the translation map; its blocks of
 * 0x3ff entries never cross a 0x400 boundary.  hw_lock held.
 */
static int impact_ge_back_alloc(struct impact_device *p, struct impact_gectx *gc)
{
	struct impact_ge *g = &p->ge;
	u32 n, k, i;
	int ret;

	gc->back_size = ALIGN((size_t)g->ctx_size * p->num_ge * 4, IMPACT_BACK_PAGE);
	n = gc->back_size >> IMP_DMA_PAGE_SHIFT;
	if (n >= IMPACT_TX_BLOCK)
		return -E2BIG;
	gc->back = dma_alloc_coherent(p->dev, gc->back_size, &gc->back_dma, GFP_KERNEL);
	if (!gc->back)
		return -ENOMEM;
	for (k = 0; k < IMPACT_TX_ENTRIES / IMPACT_TX_BLOCK; k++)
		if (!drm_mm_insert_node_in_range(&g->tx_mm, &gc->tx, n, 0, 0, k * IMPACT_TX_BLOCK + 1,
						 (k + 1) * IMPACT_TX_BLOCK, DRM_MM_INSERT_LOW))
			break;
	ret = k < IMPACT_TX_ENTRIES / IMPACT_TX_BLOCK ? impact_ge_tx_reserve(p, (k + 1) * IMPACT_TX_BLOCK) : -ENOSPC;
	if (ret) {
		if (drm_mm_node_allocated(&gc->tx))
			drm_mm_remove_node(&gc->tx);
		dma_free_coherent(p->dev, gc->back_size, gc->back, gc->back_dma);
		gc->back = NULL;
		return ret;
	}
	for (i = 0; i < n; i++)
		g->tx_tbl[gc->tx.start + i] = (u32)(gc->back_dma >> IMP_DMA_PAGE_SHIFT) + i;
	return 0;
}

/* MgrasDestroyDDRN 0x2d58..0x2da0 [S]: the backing freed, its table entries zeroed; hw_lock held */
static void impact_ge_back_free(struct impact_device *p, struct impact_gectx *gc)
{
	struct impact_ge *g = &p->ge;

	if (!gc->back)
		return;
	if (g->tx_tbl)
		memset(&g->tx_tbl[gc->tx.start], 0, gc->tx.size * sizeof(u32));
	drm_mm_remove_node(&gc->tx);
	/* a transfer the board may still run keeps its memory */
	if (impact_ge_tx_quiet(p))
		drm_warn(&p->drm, "GE context backing kept: earlier ERAM transfers not done\n");
	else
		dma_free_coherent(p->dev, gc->back_size, gc->back, gc->back_dma);
	gc->back = NULL;
}

/* diagnostic: a new context avoids the freed slot the board still holds (stale) */
static bool ctx_avoid_stale;
module_param(ctx_avoid_stale, bool, 0644);
MODULE_PARM_DESC(ctx_avoid_stale, "Diagnostic: a new GE context takes another free slot than the freed one still loaded on the board (default off)");

/* MgrasGlContextAlloc [S mgras.o 0xd74]: the lowest free slot, 0: none */
static u32 impact_ge_slot_alloc(struct impact_device *p)
{
	struct impact_ge *g = &p->ge;
	u32 s = find_first_bit(&g->slot_mask, BITS_PER_LONG);

	if (ctx_avoid_stale && !g->cur && s == g->cur_slot) {
		u32 next = find_next_bit(&g->slot_mask, BITS_PER_LONG, s + 1);

		if (next < BITS_PER_LONG)
			s = next;
	}
	if (s >= BITS_PER_LONG)
		return 0;
	clear_bit(s, &g->slot_mask);
	return s;
}

/*
 * MgrasPcxSwap 0x4b08..0x4b80, 0x4de8..0x4e1c [S, T irixemu ctx8]: the board to the idle
 * context before an ERAM transfer; the incoming context's X register words (0x08000000,
 * record words 18..39) move to the idle record.
 */
static int impact_ge_idle_in(struct impact_device *p, struct impact_gectx *in)
{
	struct impact_ge *g = &p->ge;

	if (g->cur == &g->idle)
		return 0;
	if (in->flag & 0x08000000) {
		g->idle.flag |= 0x08000000;
		memcpy(&g->idle.rec[16], &in->rec[16], ARRAY_SIZE(impact_rec_xregs) * sizeof(u32));
		in->flag &= ~0x08000000u;
	}
	return impact_ge_switch_flag(p, &g->idle, 0);
}

/*
 * MgrasPcxSwap, a context without a GL ID [S 0x4264..0x4f30, T irixemu ctx8 octane-mxi-hw]:
 * GlContextAlloc; none free: idle in, the first context of the board list with an ID that
 * is not the manager's (+0x440) has its slot read to its backing (EramRead) and loses the
 * ID, until one is free; a context that ran before (flag bit 30 clear) is written back from
 * its backing (idle in, EramWrite).  hw_lock held.
 */
static int impact_ge_slot_in(struct impact_device *p, struct impact_gectx *in)
{
	struct impact_ge *g = &p->ge;
	struct impact_gectx *v;
	u32 s;
	int ret;

	while (!(s = impact_ge_slot_alloc(p))) {
		ret = impact_ge_idle_in(p, in);
		if (ret)
			return ret;
		ret = -EBUSY;
		list_for_each_entry(v, &g->lru, lru) {
			if (!v->slot || v->x)
				continue;
			ret = impact_ge_eram_read(p, g->ctx_base + v->slot * g->ctx_size,
						  v->tx.start << IMP_DMA_PAGE_SHIFT, g->ctx_size);
			if (!ret) {
				drm_dbg_driver(&p->drm, "GE context slot %u evicted\n", v->slot);
				set_bit(v->slot, &g->slot_mask);
				v->slot = 0;
			}
			break;
		}
		if (ret == -EBUSY)
			drm_warn_once(&p->drm, "no GE context slot to evict: the X role holds them all\n");
		if (ret)
			return ret;
	}
	if (in->started) {
		ret = impact_ge_idle_in(p, in) ?:
		      impact_ge_eram_write(p, in->tx.start << IMP_DMA_PAGE_SHIFT, g->ctx_base + s * g->ctx_size,
					   g->ctx_size);
		if (ret) {
			set_bit(s, &g->slot_mask);
			return ret;
		}
		drm_dbg_driver(&p->drm, "GE context restored to slot %u\n", s);
	}
	in->slot = s;
	return 0;
}

/*
 * MgrasPcxSwap before its MgrasCtxsw [S mgras.o 0x3f88..0x4048, 0x4764..0x4790,
 * T irix_seq_rrm, irixemu ctx8]: out of the manager (X) MgrasFlushHQ3 poll (0x20200 &
 * 0x17) and MgrasThrowManagerRssShadow; out of any context but idle a pending glFlush
 * (0x20010 bit 20) acknowledged and the FIFO empty (MgrasFlushHQ3 level 0); the GL ID
 * (impact_ge_slot_in); then with the idle context in the board MgrasResetTxTbl_Kern(2)
 * and the 0x20200 & 0x17 poll.
 */
static int impact_ge_pcx_pre(struct impact_device *p, struct impact_gectx *in)
{
	const struct impact_chip *c = p->chip;
	struct impact_ge *g = &p->ge;
	struct impact_gectx *out = g->cur;
	int ret = 0;

	if (!c->xio || !g->ge_loaded)
		return 0;
	if (p->hung || p->board_dead)
		return in->slot ? 0 : -EIO;
	if (out != &g->idle) {
		preempt_disable();
		impact_flow_own(p);
		if (out && out->x) {
			ret = impact_wait_reg(p, c->dmabusy, 0x17, 0, "manager shadow");
			if (!ret && !in->x)
				impact_ge_throw_x(p, out, in);
		}
		if (!ret && (imp_rd32(p, c->flags) & BIT(20))) {
			imp_wr32(p, c->flags_clr, 0x00100000);
			ret = impact_wait_fifo_empty(p);
		}
		preempt_enable();
	}
	if (!ret && !in->slot)
		ret = impact_ge_slot_in(p, in);
	if (ret || g->cur != &g->idle)
		return ret;
	preempt_disable();
	impact_flow_own(p);
	impact_ge_reset_txtbl(p, 2);
	ret = impact_wait_reg(p, c->dmabusy, 0x17, 0, "TX table 2 reset");
	preempt_enable();
	return ret;
}

int impact_ge_switch(struct impact_device *p, struct impact_gectx *in)
{
	struct impact_ge *g = &p->ge;
	int ret;

	if (in == &g->idle)
		return 0;
	ret = impact_ge_pcx_pre(p, in);
	if (ret)
		return ret;
	/* MgrasPcxSwap 0x47a4..0x47dc: the incoming node to the board list's tail [S] */
	if (in != &g->x)
		list_move_tail(&in->lru, &g->lru);
	return impact_ge_switch_flag(p, in, in->started ? 0 : 0xc0000000);
}

int impact_ioctl_ctx_create(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_device *p = to_impact(drm);
	struct impact_file *f = file->driver_priv;
	struct drm_impact_ctx_create *args = data;
	struct impact_ctx *ctx;
	u32 id;
	int ret;

	if (args->flags)
		return -EINVAL;
	if (!p->ge.ge_loaded)
		return -ENODEV;
	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->win[0].gen = -1;
	/* the master's GE contexts are the X server's: X/GL switch flag words, never evicted */
	ctx->ge.x = drm_is_current_master(file);

	impact_hw_lock(p);
	/* virt: the slot at switch-in (MgrasPcxSwap), the backing now (MgrasCreateDDRN) */
	ret = p->ge.virt ? impact_ge_back_alloc(p, &ctx->ge) : 0;
	if (!ret && !p->ge.virt) {
		ctx->ge.slot = impact_ge_slot_alloc(p);
		if (!ctx->ge.slot)
			ret = -EBUSY;
	}
	/* MgrasCreateDDRN 0x2ab8..0x2acc: a new node at the board list's head [S] */
	if (!ret)
		list_add(&ctx->ge.lru, &p->ge.lru);
	impact_hw_unlock(p);
	if (ret) {
		kfree(ctx);
		return ret;
	}

	ret = xa_alloc(&f->ctxs, &id, ctx, xa_limit_31b, GFP_KERNEL);
	if (ret) {
		impact_ctx_free(p, ctx);
		return ret;
	}
#ifdef MODULE
	/* which process takes which context (an X server GL context is marked an X context) */
	dev_info_ratelimited(p->dev, "GE context %u%s for %s %d%s\n", id, p->ge.virt ? "" : " (fixed slot)",
			     current->comm, task_pid_nr(current), ctx->ge.x ? " (master: X context)" : "");
#endif
	args->ctx = id;
	return 0;
}

/*
 * MgrasDestroyDDRN 0x2f50..0x30d4 [S]: a dying context the board still holds
 * (board+0x1a8) is switched out first: flow attach, 0x40070 tnum, 0x40068 =
 * 0, MgrasCtxsw(board, idle context board+0x1b8, dying) [S: a1 restored,
 * a2 saved, 0x7b00..0x7f20], flow detach; only then MgrasGlContextFree
 * returns the slot.  Off: the slot stays loaded (stale) and the next
 * context may get it.
 */
bool impact_ctx_free_idle = true;
module_param_named(ctx_free_idle, impact_ctx_free_idle, bool, 0644);
MODULE_PARM_DESC(ctx_free_idle, "A destroyed GE context the board still holds is switched out to the idle context before its slot is freed, as IRIX MgrasDestroyDDRN (default on)");

static void impact_ctx_free(struct impact_device *p, struct impact_ctx *ctx)
{
	struct impact_ge *g = &p->ge;
	struct impact_gectx *gc = &ctx->ge;
	int i;

	impact_hw_lock(p);
	if (impact_ctx_free_idle && p->chip->xio && g->ge_loaded && gc->slot && g->cur == gc &&
	    !p->hung && !p->board_dead && impact_ge_switch_flag(p, &g->idle, 0))
		drm_dbg_driver(&p->drm, "context %u: switch to the idle context failed\n", gc->slot);
	for (i = 0; i < IMPACT_ERAM_RES; i++)
		if (drm_mm_node_allocated(&ctx->eram[i].node))
			drm_mm_remove_node(&ctx->eram[i].node);
	/* the board keeps that context until the next switch: no save into it, no "already in" */
	if (g->cur == gc)
		g->cur = NULL;
	if (gc->slot)
		set_bit(gc->slot, &g->slot_mask);
	list_del(&gc->lru);
	impact_ge_back_free(p, gc);
	impact_hw_unlock(p);
	if (ctx->bound)
		drm_gem_object_put(ctx->bound);
	if (ctx->bound_read)
		drm_gem_object_put(ctx->bound_read);
	kfree(ctx);
}

int impact_ioctl_ctx_destroy(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_file *f = file->driver_priv;
	struct drm_impact_ctx_destroy *args = data;
	struct impact_ctx *ctx;

	if (args->pad)
		return -EINVAL;
	ctx = xa_erase(&f->ctxs, args->ctx);
	if (!ctx)
		return -ENOENT;
	impact_ctx_free(to_impact(drm), ctx);
	return 0;
}

void impact_ge_file_close(struct impact_device *p, struct impact_file *f)
{
	struct impact_ctx *ctx;
	unsigned long id;

	xa_for_each(&f->ctxs, id, ctx) {
		xa_erase(&f->ctxs, id);
		impact_ctx_free(p, ctx);
	}
	xa_destroy(&f->ctxs);
}

/*
 * MgrasPrivate 0x6d670012 [S 0x62f4..0x6338, 0x6944; T disp-20261106/eram.txt]:
 * size max(0x100, power of two), the lowest free of the context's resource
 * variables, returned to the caller.  MgrasValidateEramRes [S 0x1458..0x14c0,
 * T scene-ext-1ge]: per GE 0xfd04 {2}, raw block {address, 0}, 0xfb08
 * {variable, 1}, 0xfa00; variable = slot base + emh (config_args word 10) +
 * index.  Block placement: lowest aligned fit [I]; no host backing store.
 */
int impact_ioctl_eram_alloc(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_device *p = to_impact(drm);
	struct impact_file *f = file->driver_priv;
	struct drm_impact_eram_alloc *args = data;
	struct impact_ge *g = &p->ge;
	struct impact_ctx *ctx;
	struct drm_mm_node *node;
	u32 size, var, i, res;
	int ret;

	if (!args->size)
		return -EINVAL;
	if (!g->eram_init)
		return -ENODEV;
	if (args->size > g->eram_free)
		return -EINVAL;
	ctx = xa_load(&f->ctxs, args->ctx);
	if (!ctx)
		return -ENOENT;
	size = max_t(u32, roundup_pow_of_two(args->size), 0x100);
	if (size > g->eram_free)
		return -EINVAL;

	impact_hw_lock(p);
	for (res = 0; res < IMPACT_ERAM_RES; res++)
		if (!drm_mm_node_allocated(&ctx->eram[res].node))
			break;
	if (res == IMPACT_ERAM_RES) {
		ret = -E2BIG;
		goto out;
	}
	node = &ctx->eram[res].node;
	ret = drm_mm_insert_node_generic(&g->eram_mm, node, size, size, 0, DRM_MM_INSERT_LOW);
	if (ret) {
		ret = -ENOSPC;
		goto out;
	}
	if (!impact_ge_is_current(p, &ctx->ge)) {
		ret = impact_ge_switch(p, &ctx->ge);
		if (ret)
			goto err;
		ctx->win[0].gen = -1;
	}
	var = g->ctx_base + ctx->ge.slot * g->ctx_size + g->cfg[10] + res;
	for (i = 0; i < p->num_ge; i++) {
		ret = impact_wait_fifo(p, 8);
		if (ret)
			goto err;
		impact_ge_var_write(p, node->start, var);
	}
	args->index = res;
	args->addr = node->start;
	goto out;
err:
	drm_mm_remove_node(node);
out:
	impact_hw_unlock(p);
	return ret;
}

int impact_ioctl_eram_free(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct impact_device *p = to_impact(drm);
	struct impact_file *f = file->driver_priv;
	struct drm_impact_eram_free *args = data;
	struct impact_ctx *ctx;
	int ret = 0;

	if (args->index >= IMPACT_ERAM_RES)
		return -EINVAL;
	ctx = xa_load(&f->ctxs, args->ctx);
	if (!ctx)
		return -ENOENT;
	/* MgrasEramBufFree: no board access [S, T] */
	impact_hw_lock(p);
	if (drm_mm_node_allocated(&ctx->eram[args->index].node))
		drm_mm_remove_node(&ctx->eram[args->index].node);
	else
		ret = -EINVAL;
	impact_hw_unlock(p);
	return ret;
}
