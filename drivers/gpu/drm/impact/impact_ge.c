// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT 3D: HQ3/GE11 microcode download, GE context slots and the
 * context switch (3D §3, §5.8, X §11), GFX_START after a PROM boot and
 * the ERAM resources of GE contexts (RE-PHASE2 §2, §5).  Opt-in (ge=1).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_print.h>

#include "impact_drv.h"

#define HQ3_BIN_SIZE	20480
#define GE11_BIN_SIZE	712704
#define HQ3_U_MIN	0x82c

static bool ge;
module_param(ge, bool, 0444);
MODULE_PARM_DESC(ge, "Load the IRIX HQ3/GE11 microcode and .u from sgi/mgras/ (set chosen as gfxinit does) and enable GE contexts [T downloads, S start word] (default off)");

static unsigned int ge_verify = 1;
module_param(ge_verify, uint, 0444);
MODULE_PARM_DESC(ge_verify, "GE11 readback compare (readback order [M]): 1 as IRIX, a GE with mismatches is not started; 2 log the count and the first mismatches, start anyway; 0 no compare (the readback reads stay); 3 no verify at all, start after the download (default 1)");

static bool ge_start = true;
module_param(ge_start, bool, 0444);
MODULE_PARM_DESC(ge_start, "Start each GE after its verified GE11 download as MgrasDownloadGE11Ucode does [T emu readback model]; 0 loads and verifies only, for bisecting (default on)");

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
	/* free ERAM above the slots: (0x10000 - (base + size * count)) & ~0xff (3D §3.5) */
	g->eram_free = (0x10000 - (g->ctx_base + g->ctx_size * g->ctx_count)) & ~0xffu;
	if (g->ctx_base + g->ctx_size * g->ctx_count > 0x10000)
		g->eram_free = 0;
	return 0;
}

/*
 * MgrasInitRSS (GFX_START, kbringup-1ge GFX_START seq 3631326..) [T at
 * 1280x1024]: RSS register defaults the PROM's 2D setup does not cover,
 * incl. a block fill 0x46/0x47/exec 0x45.  Header words as traced; SZ_*
 * entries carry the screen size [S: width/height - 1] and the TRAM bit.
 */
enum { SZ_NONE, SZ_W1, SZ_H1, SZ_WH1, SZ_TRAM };

static int impact_ge_switch_flag(struct impact_device *p, u32 slot, u32 flag);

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

/*
 * GFX_START after a PROM boot (MgrasStart, kbringup-1ge/2ge [T]):
 * 0xff04 {GEs} and 0x8c04 {RSS >> 1}, HQ control 0x41084 | GEs, the switch to the idle
 * context 0 (flag 0, zero words), 0xf400, 0xff04 {numge}, 0xf200, then of
 * MgrasInitRasterBackend only MgrasInitRSS: DAC, timing, VC3, XMAP and the
 * RDRAM current calibration (MgrasInitCCR) are the PROM's [I], then
 * 0x000a0704 {0}.  GIO (3D §10.4 [T IP28]): HQ control (0x7e8c | GEs) & ~8,
 * flags 0x70008 = 0x10000, 0xf400 inside the switch, MgrasInitRSS by PIO on
 * IP22 after CFIFO level 0 [S].  2 GEs end with 0x000a0704, 0xf200,
 * 0x000a0704 on both chips (ge-start-20261106 [T]).
 * Called with hw_lock held.
 */
static int impact_ge_start(struct impact_device *p)
{
	const struct impact_chip *c = p->chip;
	u32 w1 = p->width - 1, h1 = p->height - 1, i;
	int ret;

	ret = impact_wait_fifo(p, 4);
	if (ret)
		return ret;
	impact_fifo_cmd(p, imp_cmd(0x0000ff04, p->num_ge));
	impact_fifo_cmd(p, imp_cmd(0x00008c04, p->num_rss >> 1));
	if (c->xio) {
		imp_wr32(p, c->hq_cfg0, 0x41084 | (p->num_ge & 3));
	} else {
		imp_wr32(p, c->hq_cfg0, (0x7e8c | (p->num_ge & 3)) & ~8);
		imp_wr32(p, IMP3_FLAGS, 0x10000);
	}
	impact_trace(p, "ge start: tokens ff04/8c04 sent, switch flag", true);
	ret = impact_ge_switch_flag(p, 0, 0);
	impact_trace(p, "ge start: switched", true);
	if (ret)
		return ret;
	ret = impact_wait_fifo(p, 4);
	if (ret)
		return ret;
	if (c->xio)
		impact_fifo_w32(p, 0, 0xf400);
	impact_fifo_cmd(p, imp_cmd(0x0000ff04, p->num_ge));
	impact_fifo_tok(p, 0xf200);
	impact_trace(p, "ge start: f400/ff04/f200 sent", true);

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
		else if (impact_init_rss[i].sz == SZ_TRAM && p->tram_mb == 4)
			v |= 0x40;	/* 4 MiB TRAM (MgrasInitRSS 0x6440 [S], T 0x40440) */
		impact_rss_set(p, impact_init_rss[i].hdr, v);
	}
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
	/* MgrasStart clears the manager flag (board+0x658 = 0) [S] */
	p->ge.manager_texmode = false;
	return ret ?: impact_ge_screenres(p);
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
 * not at boot; here after GFX_START and on every mode set [I].  hw_lock held.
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
static void impact_ge_initialize(struct impact_device *p)
{
	const struct impact_chip *c = p->chip;
	int i;

	if (!c->xio) {
		imp_wr32(p, c->hq_cfg0, 0x7e8c | (p->num_ge & 3));
		imp_wr32(p, c->hq_cfg1, 0x765b900f);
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
		return;
	}
	imp_wr32(p, c->hq_cfg0, 0x108c | (p->num_ge & 3));
	imp_wr32(p, c->hq_cfg1, 0x765b900f);
	imp_wr32(p, c->r60008, 2);
	imp_wr32(p, c->intr_ack, 0xffffffff);
	imp_wr32(p, c->r11038, 0xffffffff);
	imp_wr32(p, c->intr_disable, 0xffffffff);
	imp_wr32(p, c->r11058, 0xffffffff);
	imp_wr32(p, c->r11030, 0x0011000f);
}

/* HQ3 microcode: 5120 words, 32-bit readback compared under 0xffffff on both chips (3D §3.2, §10.3 [T]) */
static int impact_ge_load_hq(struct impact_device *p, const struct firmware *fw)
{
	u32 m = 0x00ffffff, i, bad = 0;

	for (i = 0; i < HQ3_BIN_SIZE / 4; i++)
		imp_wr32(p, p->chip->hq_ucode + 4 * i, get_unaligned_be32(fw->data + 4 * i));
	for (i = 0; i < HQ3_BIN_SIZE / 4; i += 2) {
		u32 hi = imp_rd32(p, p->chip->hq_ucode + 4 * i);
		u32 lo = imp_rd32(p, p->chip->hq_ucode + 4 * i + 4);

		bad += (hi ^ get_unaligned_be32(fw->data + 4 * i)) & m ? 1 : 0;
		bad += (lo ^ get_unaligned_be32(fw->data + 4 * i + 4)) & m ? 1 : 0;
	}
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
	u32 n = GE11_BIN_SIZE / 12, pass, k, i, v;
	int bad = 0, ret;

	ret = impact_ge11_w(p, a, 0x40038) ?: impact_ge11_w(p, d, 0xd1);
	for (pass = 0; pass < 2 && !ret; pass++) {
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
static int impact_ge11_run(struct impact_device *p, const struct firmware *fw, u32 a, u32 d)
{
	const u32 ctl[3][2] = {
		{ 0x40010, 0x100 }, { 0x40018, p->ge_rev >= 3 ? 0x493 : 0x9b61 }, { 0x40000, 1 },
	};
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
static int impact_ge_load_ge11(struct impact_device *p, const struct firmware *fw)
{
	const struct impact_chip *c = p->chip;
	u32 cfg0 = imp_rd32(p, c->hq_cfg0), cfg1 = imp_rd32(p, c->hq_cfg1), g, i, a, d;
	int failed = 0, ret = 0, bad;

	for (g = 0; g < min(p->num_ge, 2u) && !ret; g++) {
		a = c->ge_ucode_addr + 8 * g;
		d = c->ge_ucode_data + 8 * g;
		imp_wr32(p, c->hq_cfg0, ((cfg0 | 8) & ~0x30) | (2 + g) << 4);
		imp_rd32(p, c->hq_cfg0);
		imp_wr32(p, c->hq_cfg1, cfg1 | 0x40);
		udelay(25);
		ret = impact_ge11_w(p, a, 0x00200000);
		for (i = 0; i < GE11_BIN_SIZE / 4 && !ret; i++)
			ret = impact_ge11_w(p, d, get_unaligned_be32(fw->data + 4 * i));
		if (ret) {
			drm_err(&p->drm, "GE%u: GE11 download stalled at word %u\n", g, i);
			break;
		}
		/* the Octane MXI read a constant 0x1644100e and then stalled: model readback [M] */
		bad = ge_verify == 3 ? 0 : impact_ge11_verify(p, fw, a, d);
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
		if (ge_start)
			ret = impact_ge11_run(p, fw, a, d);
	}
	imp_wr32(p, c->hq_cfg1, cfg1);
	imp_wr32(p, c->hq_cfg0, cfg0);
	return ret ?: failed;
}

int impact_ge_init(struct impact_device *p)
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

	mutex_lock(&p->hw_lock);
	ret = impact_wait_idle(p);
	if (!ret) {
		impact_trace(p, "ge: initialize", true);
		impact_ge_initialize(p);
		impact_trace(p, "ge: load hq", true);
		ret = impact_ge_load_hq(p, hq);
	}
	if (!ret)
		p->ge.hq_loaded = true;
	if (!ret) {
		if (!p->ge_rev)
			drm_info(&p->drm, "GE revision unknown: GE start operand 0x9b61 (GE11); E-series (GE12) boards need ge_rev=3\n");
		impact_trace(p, "ge: load ge11", true);
		ret = impact_ge_load_ge11(p, ge11);
		impact_trace(p, "ge: ge11 loaded", true);
		if (ret > 0)
			ret = -EIO;
	}
	if (!ret) {
		p->ge.ge_loaded = true;
		impact_trace(p, "ge: start", true);
		ret = impact_ge_start(p);
		impact_trace(p, "ge: started", true);
		if (ret)
			p->ge.ge_loaded = false;
	}
	if (p->ge.ge_loaded && p->ge.eram_free) {
		drm_mm_init(&p->ge.eram_mm, 0x10000 - p->ge.eram_free, p->ge.eram_free);
		p->ge.eram_init = true;
	}
	mutex_unlock(&p->hw_lock);
	drm_info(&p->drm, "microcode set \"%s\" %s for %u GE, %u GE contexts at 0x%x size 0x%x, emh 0x%x\n",
		 set, p->ge.ge_loaded ? "loaded" : "failed", p->num_ge, p->ge.ctx_count - 1,
		 p->ge.ctx_base, p->ge.ctx_size, p->ge.cfg[10]);
out:
	release_firmware(u);
	release_firmware(ge11);
	release_firmware(hq);
	return 0;
}

void impact_ge_fini(struct impact_device *p)
{
	p->ge.ge_loaded = false;
	kfree(p->ge.symbols);
	p->ge.symbols = NULL;
	if (p->ge.eram_init)
		drm_mm_takedown(&p->ge.eram_mm);
	p->ge.eram_init = false;
}

/*
 * MgrasCtxsw (X §11): acknowledge, mask, save request 0x130500 = 0x4fc, then
 * 63 words on the command FIFO: ERAM slot address, flag, 61 shadow words.
 * Only the first switch-in form is traced with known words (flag 0xc0000000,
 * zeros); later switch-ins send flag 0 and zeros [I].  The semaphore waits on
 * interrupt bits 19/28 are polled [I].  Called with hw_lock held.
 */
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
	u32 cfg0 = imp_rd32(p, c->hq_cfg0), cfg1 = imp_rd32(p, c->hq_cfg1);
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
	imp_wr32(p, c->hq_cfg1, cfg1);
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

static int impact_ge_switch_flag(struct impact_device *p, u32 slot, u32 flag)
{
	struct impact_ge *g = &p->ge;
	u32 w[63] = { 0 }, ctl0, i;
	ktime_t end;
	int ret;

	if (!g->ge_loaded)
		return 0;
	if (!p->chip->xio) {
		w[0] = g->ctx_base + slot * g->ctx_size;
		w[1] = flag;
		ret = impact_ge_switch_gio(p, slot, w);
		if (ret)
			return ret;
		if (slot && !test_bit(slot, &g->started)) {
			ret = impact_wait_fifo(p, 2);
			if (ret)
				return ret;
			impact_fifo_cmd(p, imp_cmd(0x0000eb04, 0));
		}
		set_bit(slot, &g->started);
		g->current_slot = slot;
		return 0;
	}
	ctl0 = imp_rd32(p, p->chip->hq_cfg0);
	imp_wr32(p, p->chip->intr_ack, 0x80);
	imp_wr32(p, p->chip->hq_cfg0, ctl0 & ~0x80);
	imp_wr32(p, p->chip->r11058, 0xffffffef);
	imp_wr32(p, p->chip->ctxsw_port, 0x4fc);

	w[0] = g->ctx_base + slot * g->ctx_size;
	w[1] = flag;
	if (impact_wait_fifo(p, 64))
		return -EIO;
	for (i = 0; i + 1 < ARRAY_SIZE(w); i += 2)
		impact_fifo_cmd(p, (u64)w[i] << 32 | w[i + 1]);
	impact_fifo_w32(p, 0, w[ARRAY_SIZE(w) - 1]);
	/* MgrasAddTexSpace: texture base slot 0 for a new context (3D §5.3 step 1) */
	if (slot && !test_bit(slot, &g->started))
		impact_fifo_cmd(p, imp_cmd(0x0000eb04, 0));

	end = ktime_add_ms(ktime_get(), 10);
	while (!(imp_rd32(p, p->chip->intr_status) & (BIT(19) | BIT(28)))) {
		if (ktime_after(ktime_get(), end)) {
			drm_warn_once(&p->drm, "context switch: no HQ status bit 19/28\n");
			break;
		}
		cpu_relax();
	}
	imp_wr32(p, p->chip->intr_disable, 0xffffffff);
	imp_wr32(p, p->chip->r40088, 1);
	imp_wr32(p, p->chip->hq_cfg0, ctl0);

	set_bit(slot, &g->started);
	g->current_slot = slot;
	return 0;
}

int impact_ge_switch(struct impact_device *p, u32 slot)
{
	if (!slot)
		return 0;
	return impact_ge_switch_flag(p, slot, test_bit(slot, &p->ge.started) ? 0 : 0xc0000000);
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

	mutex_lock(&p->hw_lock);
	ctx->slot = find_first_bit(&p->ge.slot_mask, BITS_PER_LONG);
	if (ctx->slot < BITS_PER_LONG)
		clear_bit(ctx->slot, &p->ge.slot_mask);
	mutex_unlock(&p->hw_lock);
	if (ctx->slot >= BITS_PER_LONG) {
		kfree(ctx);
		return -EBUSY;
	}

	ret = xa_alloc(&f->ctxs, &id, ctx, xa_limit_31b, GFP_KERNEL);
	if (ret) {
		mutex_lock(&p->hw_lock);
		set_bit(ctx->slot, &p->ge.slot_mask);
		mutex_unlock(&p->hw_lock);
		kfree(ctx);
		return ret;
	}
	args->ctx = id;
	return 0;
}

static void impact_ctx_free(struct impact_device *p, struct impact_ctx *ctx)
{
	int i;

	mutex_lock(&p->hw_lock);
	for (i = 0; i < IMPACT_ERAM_RES; i++)
		if (drm_mm_node_allocated(&ctx->eram[i].node))
			drm_mm_remove_node(&ctx->eram[i].node);
	clear_bit(ctx->slot, &p->ge.started);
	if (p->ge.current_slot == ctx->slot)
		p->ge.current_slot = 0;
	set_bit(ctx->slot, &p->ge.slot_mask);
	mutex_unlock(&p->hw_lock);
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

	mutex_lock(&p->hw_lock);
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
	if (ctx->slot != g->current_slot) {
		ret = impact_ge_switch(p, ctx->slot);
		if (ret)
			goto err;
		ctx->win[0].gen = -1;
	}
	var = g->ctx_base + ctx->slot * g->ctx_size + g->cfg[10] + res;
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
	mutex_unlock(&p->hw_lock);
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
	mutex_lock(&p->hw_lock);
	if (drm_mm_node_allocated(&ctx->eram[args->index].node))
		drm_mm_remove_node(&ctx->eram[args->index].node);
	else
		ret = -EINVAL;
	mutex_unlock(&p->hw_lock);
	return ret;
}
