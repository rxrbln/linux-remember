// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP VISUALIZE-FX5/FX10 interrupts: the card sends a PA-RISC external
 * interrupt message (EIM) itself, programmed in 0x249200 / 0x249240
 * (hp-visualize docs/irq-dma.md, ROM excep_hdlr write_eim).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Source bits, write-1-to-clear pending and the end of interrupt bit are
 * inferred from the ROM, so the interrupt is opt-in (irq=1); it needs the
 * txn_alloc_* exports (patches/linux/parisc-export-txn-alloc.patch) and
 * CONFIG_DRM_VISFX_EIM.
 */
#include <linux/interrupt.h>
#include <linux/module.h>

#include <asm/irq.h>

#include <drm/drm_print.h>
#include <drm/drm_vblank.h>

#include "visfx_drv.h"

static bool visfx_use_irq;
module_param_named(irq, visfx_use_irq, bool, 0444);
MODULE_PARM_DESC(irq, "Retrace interrupt by EIM (default off: vblank timer)");

static void visfx_int_update(struct visfx_device *vfx, u32 clear, u32 set)
{
	unsigned long flags;
	u32 ctrl;

	spin_lock_irqsave(&vfx->irq_lock, flags);
	ctrl = visfx_rd(vfx, VISFX_INT_CTRL) & ~(VISFX_INT_PENDING | VISFX_INT_EOI);
	visfx_wr_sys(vfx, VISFX_INT_CTRL, (ctrl & ~clear) | set);
	spin_unlock_irqrestore(&vfx->irq_lock, flags);
}

static irqreturn_t visfx_irq_handler(int irq, void *arg)
{
	struct visfx_device *vfx = arg;
	u32 ctrl, pending, st;

	spin_lock(&vfx->irq_lock);
	ctrl = visfx_rd(vfx, VISFX_INT_CTRL);
	pending = ctrl & VISFX_INT_PENDING;
	if (!(ctrl & VISFX_INT_VBLANK_EN))
		pending &= ~VISFX_INT_VBLANK_PEND;
	if (!pending) {
		spin_unlock(&vfx->irq_lock);
		return IRQ_NONE;
	}
	ctrl &= ~(VISFX_INT_PENDING | VISFX_INT_EOI);
	visfx_wr_sys(vfx, VISFX_INT_CTRL, ctrl | pending);
	visfx_wr_sys(vfx, VISFX_INT_CTRL, ctrl | VISFX_INT_EOI);
	spin_unlock(&vfx->irq_lock);

	st = visfx_rd(vfx, VISFX_STATUS);
	if (st & VISFX_STATUS_FAULT)
		drm_err_ratelimited(&vfx->drm, "fault, status 0x%08x\n", st);
	if ((pending & VISFX_INT_VBLANK_PEND) && vfx->crtc.dev)
		drm_crtc_handle_vblank(&vfx->crtc);
	return IRQ_HANDLED;
}

int visfx_enable_vblank(struct drm_crtc *crtc)
{
	visfx_int_update(to_visfx(crtc->dev), 0, VISFX_INT_VBLANK_EN);
	return 0;
}

void visfx_disable_vblank(struct drm_crtc *crtc)
{
	visfx_int_update(to_visfx(crtc->dev), VISFX_INT_VBLANK_EN, 0);
}

int visfx_irq_init(struct visfx_device *vfx)
{
	unsigned long addr = 0;
	u32 data = 0;
	int irq, ret;

	spin_lock_init(&vfx->irq_lock);
	vfx->irq = -1;
	if (!visfx_use_irq)
		return 0;

	/* the txn_alloc_* exports need patches/linux/parisc-export-txn-alloc.patch */
#if IS_ENABLED(CONFIG_DRM_VISFX_EIM)
	irq = txn_alloc_irq(8);
#else
	drm_warn(&vfx->drm, "built without DRM_VISFX_EIM, vblank timer\n");
	irq = -1;
#endif
	if (irq < 0) {
		drm_warn(&vfx->drm, "no CPU interrupt bit free, vblank timer\n");
		return 0;
	}
#if IS_ENABLED(CONFIG_DRM_VISFX_EIM)
	addr = txn_alloc_addr(irq);
	data = txn_alloc_data(irq);
#endif
	ret = request_irq(irq, visfx_irq_handler, 0, DRIVER_NAME, vfx);
	if (ret) {
		drm_warn(&vfx->drm, "irq %d: %d, vblank timer\n", irq, ret);
		return 0;
	}
	/* write_eim: message address and the byte swapped data word */
	visfx_wr_sys(vfx, VISFX_EIM_ADDR, (u32)addr);
	visfx_wr_sys(vfx, VISFX_EIM_DATA, swab32(data));
	vfx->irq = irq;
	drm_info(&vfx->drm, "EIM interrupt %d, address 0x%lx\n", irq, addr);
	return 0;
}

/* after the CRTC and vblank setup: stale pending bits cleared, global enable, EOI */
void visfx_irq_enable(struct visfx_device *vfx)
{
	if (vfx->irq < 0)
		return;
	visfx_wr_sys(vfx, VISFX_INT_CTRL, (visfx_rd(vfx, VISFX_INT_CTRL) &
		     ~(VISFX_INT_ENABLES | VISFX_INT_EOI)) | VISFX_INT_PENDING);
	visfx_int_update(vfx, VISFX_INT_ENABLES, VISFX_INT_GLOBAL);
	/* the message logic starts in service: no EIM message before a first EOI (measured) */
	visfx_int_update(vfx, 0, VISFX_INT_EOI);
}

void visfx_irq_fini(struct visfx_device *vfx)
{
	if (vfx->irq < 0)
		return;
	visfx_int_update(vfx, VISFX_INT_ENABLES | VISFX_INT_GLOBAL, 0);
	free_irq(vfx->irq, vfx);
	vfx->irq = -1;
}
