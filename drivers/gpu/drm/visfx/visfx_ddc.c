// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP VISUALIZE-FX5/FX10 DDC: I2C bit banging on B2_DDC as HP's Windows 2000
 * miniport HPFXLMP (hp-visualize docs/ddc.md: ReadClock / ReadData / WriteClock /
 * WriteData callbacks, register names from HP's lego_hw.h), with B2_CFG VMS set
 * around the transfer as its pre / post hooks.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/i2c-algo-bit.h>
#include <linux/module.h>

#include <drm/drm_print.h>

#include "visfx_drv.h"

#define VISFX_DDC		0x8000d4	/* B2_DDC */
#define  VISFX_DDC_SCL_PIN	BIT(3)
#define  VISFX_DDC_SDA_PIN	BIT(2)
#define  VISFX_DDC_SCL_REG	BIT(1)		/* 1: released, 0: driven low */
#define  VISFX_DDC_SDA_REG	BIT(0)
#define VISFX_CFG_VMS		BIT(9)		/* B2_CFG 0x800044 */

static bool visfx_use_ddc = true;
module_param_named(ddc, visfx_use_ddc, bool, 0444);
MODULE_PARM_DESC(ddc, "Read the EDID over DDC (default on, 0: no DDC)");

/*
 * Two unpaced EDID reads (50 kHz, thousands of bit operations in one burst) reset the C3700
 * with no oops; every read with a pause every 128 bit operations ran clean. Cause open; the
 * reads stay paced so (25 kHz, 2 ms every 128 operations).
 */
#define VISFX_DDC_UDELAY	20
#define VISFX_DDC_BURST		128
#define VISFX_DDC_PAUSE_US	2000

static void visfx_ddc_pace(struct visfx_device *vfx)
{
	if (!(++vfx->ddc_ops % VISFX_DDC_BURST))
		usleep_range(VISFX_DDC_PAUSE_US, VISFX_DDC_PAUSE_US + 500);
}

bool visfx_ddc_enabled(void)
{
	return visfx_use_ddc;
}

static void visfx_ddc_drive(struct visfx_device *vfx, u32 bit, int state)
{
	u32 v = visfx_rd(vfx, VISFX_DDC) & (VISFX_DDC_SCL_REG | VISFX_DDC_SDA_REG);

	visfx_ddc_pace(vfx);
	visfx_wr(vfx, VISFX_DDC, state ? v | bit : v & ~bit);
}

static void visfx_ddc_setsda(void *data, int state)
{
	visfx_ddc_drive(data, VISFX_DDC_SDA_REG, state);
}

static void visfx_ddc_setscl(void *data, int state)
{
	visfx_ddc_drive(data, VISFX_DDC_SCL_REG, state);
}

static int visfx_ddc_getsda(void *data)
{
	visfx_ddc_pace(data);
	return !!(visfx_rd(data, VISFX_DDC) & VISFX_DDC_SDA_PIN);
}

static int visfx_ddc_getscl(void *data)
{
	visfx_ddc_pace(data);
	return !!(visfx_rd(data, VISFX_DDC) & VISFX_DDC_SCL_PIN);
}

/* the engine idle as for a mode set; B2_CFG saved and VMS set until post_xfer */
static int visfx_ddc_pre_xfer(struct i2c_adapter *adap)
{
	struct visfx_device *vfx = i2c_get_adapdata(adap);
	int ret;

	mutex_lock(&vfx->hw_lock);
	ret = visfx_direct_begin(vfx) ?: visfx_wait_idle(vfx);
	if (ret) {
		mutex_unlock(&vfx->hw_lock);
		return ret;
	}
	vfx->ddc_cfg = visfx_rd(vfx, VISFX_OUTPUT_CTRL);
	visfx_wr(vfx, VISFX_OUTPUT_CTRL, vfx->ddc_cfg | VISFX_CFG_VMS);
	return 0;
}

static void visfx_ddc_post_xfer(struct i2c_adapter *adap)
{
	struct visfx_device *vfx = i2c_get_adapdata(adap);

	visfx_wr(vfx, VISFX_OUTPUT_CTRL, vfx->ddc_cfg);
	mutex_unlock(&vfx->hw_lock);
}

static void visfx_ddc_release(void *data)
{
	i2c_del_adapter(data);
}

int visfx_ddc_init(struct visfx_device *vfx)
{
	struct i2c_algo_bit_data *bit = &vfx->ddc_bit;
	struct i2c_adapter *adap = &vfx->ddc;
	int ret;

	if (!visfx_use_ddc)
		return 0;
	bit->data = vfx;
	bit->setsda = visfx_ddc_setsda;
	bit->setscl = visfx_ddc_setscl;
	bit->getsda = visfx_ddc_getsda;
	bit->getscl = visfx_ddc_getscl;
	bit->pre_xfer = visfx_ddc_pre_xfer;
	bit->post_xfer = visfx_ddc_post_xfer;
	bit->udelay = VISFX_DDC_UDELAY;
	bit->timeout = usecs_to_jiffies(2200);
	adap->owner = THIS_MODULE;
	adap->algo_data = bit;
	adap->dev.parent = &vfx->pdev->dev;
	strscpy(adap->name, "visfx DDC", sizeof(adap->name));
	i2c_set_adapdata(adap, vfx);
	ret = i2c_bit_add_bus(adap);
	if (ret)
		return ret;
	return devm_add_action_or_reset(&vfx->pdev->dev, visfx_ddc_release, adap);
}
