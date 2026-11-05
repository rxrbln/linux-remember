// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT 3D: HQ3/GE11 microcode download, GE context slots and the
 * context switch (3D §3, §5.8, X §11).  Opt-in (ge=1): GFX_START's
 * MgrasInitRasterBackend is not replayed, so 3D needs hardware bring-up.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/bitops.h>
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
MODULE_PARM_DESC(ge, "Load sgi/mgras/{hq3.bin,ge11.bin,hq3.u} and enable GE contexts [T downloads, S start word] (default off)");

MODULE_FIRMWARE("sgi/mgras/hq3.bin");
MODULE_FIRMWARE("sgi/mgras/ge11.bin");
MODULE_FIRMWARE("sgi/mgras/hq3.u");

/* gfxinit config_args from the first 0x82c bytes of hq3.u (3D §3.5) */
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
	return 0;
}

/* MgrasInitialize HQ control and interrupt masks before the downloads (3D §3.1) */
static void impact_ge_initialize(struct impact_device *p)
{
	imp_wr32(p, IMP4_HQ_CTL0, 0x108c);
	imp_wr32(p, IMP4_HQ_CTL1, 0x765b900f);
	imp_wr32(p, 0x060008, 2);
	imp_wr32(p, IMP4_HQ_INTR_ACK, 0xffffffff);
	imp_wr32(p, 0x011038, 0xffffffff);
	imp_wr32(p, IMP4_HQ_INTR_DISABLE, 0xffffffff);
	imp_wr32(p, 0x011058, 0xffffffff);
	imp_wr32(p, 0x011030, 0x0011000f);
}

/* HQ3 microcode: 5120 words to 0x50000, 64-bit readback compare (3D §3.2) */
static int impact_ge_load_hq(struct impact_device *p, const struct firmware *fw)
{
	u32 i, bad = 0;

	for (i = 0; i < HQ3_BIN_SIZE / 4; i++)
		imp_wr32(p, IMP4_HQ_UCODE + 4 * i, get_unaligned_be32(fw->data + 4 * i));
	for (i = 0; i < HQ3_BIN_SIZE / 4; i += 2) {
		u32 hi = imp_rd32(p, IMP4_HQ_UCODE + 4 * i);
		u32 lo = imp_rd32(p, IMP4_HQ_UCODE + 4 * i + 4);

		bad += hi != get_unaligned_be32(fw->data + 4 * i);
		bad += lo != get_unaligned_be32(fw->data + 4 * i + 4);
	}
	if (bad)
		drm_err(&p->drm, "HQ3 microcode verify: %u mismatches\n", bad);
	return bad ? -EIO : 0;
}

/* GE11 microcode: 0x58044 load mode, words to 0x58040, busy 0x20200 bit 0 (3D §3.3) */
static int impact_ge_load_ge11(struct impact_device *p, const struct firmware *fw)
{
	u32 i;
	ktime_t end;

	imp_wr32(p, IMP4_HQ_CTL0, imp_rd32(p, IMP4_HQ_CTL0) | 0x20);
	imp_wr32(p, IMP4_HQ_CTL1, imp_rd32(p, IMP4_HQ_CTL1) | 0x40);
	imp_wr32(p, IMP4_GE_UCODE_ADDR, 0x00200000);
	for (i = 0; i < GE11_BIN_SIZE / 4; i++) {
		end = ktime_add_ms(ktime_get(), 10);
		while (imp_rd32(p, IMP4_DMABUSY) & 1) {
			if (ktime_after(ktime_get(), end)) {
				drm_err(&p->drm, "GE11 download stalled at word %u\n", i);
				return -ETIMEDOUT;
			}
			cpu_relax();
		}
		imp_wr32(p, IMP4_GE_UCODE_DATA, get_unaligned_be32(fw->data + 4 * i));
	}
	return 0;
}

int impact_ge_init(struct impact_device *p)
{
	const struct firmware *hq = NULL, *ge11 = NULL, *u = NULL;
	int ret;

	if (!ge || !p->chip->hq4)
		return 0;
	if (firmware_request_nowarn(&hq, "sgi/mgras/hq3.bin", p->dev) ||
	    firmware_request_nowarn(&ge11, "sgi/mgras/ge11.bin", p->dev) ||
	    firmware_request_nowarn(&u, "sgi/mgras/hq3.u", p->dev)) {
		drm_info(&p->drm, "no IRIX microcode in sgi/mgras/, 3D disabled\n");
		goto out;
	}
	if (hq->size != HQ3_BIN_SIZE || ge11->size != GE11_BIN_SIZE || u->size < HQ3_U_MIN) {
		drm_err(&p->drm, "unexpected microcode sizes %zu/%zu/%zu\n",
			hq->size, ge11->size, u->size);
		goto out;
	}
	if (impact_ge_config(p, u)) {
		drm_err(&p->drm, "hq3.u: no usable context configuration\n");
		goto out;
	}

	mutex_lock(&p->hw_lock);
	ret = impact_wait_idle(p);
	if (!ret) {
		impact_ge_initialize(p);
		ret = impact_ge_load_hq(p, hq);
	}
	if (!ret) {
		p->ge.hq_loaded = true;
		ret = impact_ge_load_ge11(p, ge11);
	}
	if (!ret) {
		/* MgrasStart: (0x3fc1 << 34) | numge to the command FIFO [S] */
		impact_fifo_cmd(p, (u64)0x3fc1 << 34 | p->num_ge);
		p->ge.ge_loaded = true;
	}
	mutex_unlock(&p->hw_lock);
	drm_info(&p->drm, "HQ3/GE11 microcode %s, %u GE contexts at 0x%x size 0x%x\n",
		 p->ge.ge_loaded ? "loaded" : "failed", p->ge.ctx_count - 1,
		 p->ge.ctx_base, p->ge.ctx_size);
out:
	release_firmware(u);
	release_firmware(ge11);
	release_firmware(hq);
	return 0;
}

void impact_ge_fini(struct impact_device *p)
{
	p->ge.ge_loaded = false;
}

/*
 * MgrasCtxsw (X §11): acknowledge, mask, save request 0x130500 = 0x4fc, then
 * 63 words on the command FIFO: ERAM slot address, flag, 61 shadow words.
 * Only the first switch-in form is traced with known words (flag 0xc0000000,
 * zeros); later switch-ins send flag 0 and zeros [I].  The semaphore waits on
 * interrupt bits 19/28 are polled [I].  Called with hw_lock held.
 */
int impact_ge_switch(struct impact_device *p, u32 slot)
{
	struct impact_ge *g = &p->ge;
	u32 w[63] = { 0 }, ctl0, i;
	ktime_t end;

	if (!slot || !g->ge_loaded)
		return 0;
	ctl0 = imp_rd32(p, IMP4_HQ_CTL0);
	imp_wr32(p, IMP4_HQ_INTR_ACK, 0x80);
	imp_wr32(p, IMP4_HQ_CTL0, ctl0 & ~0x80);
	imp_wr32(p, 0x011058, 0xffffffef);
	imp_wr32(p, IMP4_CTXSW_PORT, 0x4fc);

	w[0] = g->ctx_base + slot * g->ctx_size;
	w[1] = test_bit(slot, &g->started) ? 0 : 0xc0000000;
	if (impact_wait_fifo(p, 64))
		return -EIO;
	for (i = 0; i + 1 < ARRAY_SIZE(w); i += 2)
		impact_fifo_cmd(p, (u64)w[i] << 32 | w[i + 1]);
	impact_fifo_w32(p, 0, w[ARRAY_SIZE(w) - 1]);
	/* MgrasAddTexSpace: texture base slot 0 for a new context (3D §5.3 step 1) */
	if (!test_bit(slot, &g->started))
		impact_fifo_cmd(p, imp_cmd(0x0000eb04, 0));

	end = ktime_add_ms(ktime_get(), 10);
	while (!(imp_rd32(p, IMP4_HQ_INTR_STATUS) & (BIT(19) | BIT(28)))) {
		if (ktime_after(ktime_get(), end)) {
			drm_warn_once(&p->drm, "context switch: no HQ status bit 19/28\n");
			break;
		}
		cpu_relax();
	}
	imp_wr32(p, IMP4_HQ_INTR_DISABLE, 0xffffffff);
	imp_wr32(p, 0x040088, 1);
	imp_wr32(p, IMP4_HQ_CTL0, ctl0);

	set_bit(slot, &g->started);
	g->current_slot = slot;
	return 0;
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
	mutex_lock(&p->hw_lock);
	clear_bit(ctx->slot, &p->ge.started);
	if (p->ge.current_slot == ctx->slot)
		p->ge.current_slot = 0;
	set_bit(ctx->slot, &p->ge.slot_mask);
	mutex_unlock(&p->hw_lock);
	if (ctx->bound)
		drm_gem_object_put(ctx->bound);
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
