// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT DDC: PCF8584 I2C controller on the monitor connector (DDC §2-§5)
 * through i2c-algo-pcf, EDID with the IRIX SGI-monitor repairs.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>
#include <linux/module.h>

#include <drm/drm_edid.h>
#include <drm/drm_print.h>

#include "impact_drv.h"

#define EDID_LEN	128

static bool ddc = true;
module_param(ddc, bool, 0444);
MODULE_PARM_DESC(ddc, "Monitor DDC/EDID through the board's PCF8584 (default on)");

static unsigned int pcf_traced;

static const u8 edid_header[8] = { 0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00 };

/* Every DDC byte access waits for ((giostatus & 0x1f) + 1) >> 1 < 8 (DDC §2) */
static void impact_pcf_set(void *data, int ctl, int val)
{
	struct impact_device *p = data;

	if (impact_probe_trace && pcf_traced++ < 24)
		pr_emerg("impact-drm: pcf write S%d = 0x%02x\n", ctl, val);
	impact_dcb_wait(p, 8);
	imp_wr8(p, ctl ? p->chip->ddc_s1 : p->chip->ddc_s0, val);
	udelay(1);
}

static int impact_pcf_get(void *data, int ctl)
{
	struct impact_device *p = data;
	int v;

	if (impact_probe_trace && pcf_traced++ < 24)
		pr_emerg("impact-drm: pcf read S%d\n", ctl);
	impact_dcb_wait(p, 8);
	v = imp_rd8(p, ctl ? p->chip->ddc_s1 : p->chip->ddc_s0);
	if (impact_probe_trace && pcf_traced < 24)
		pr_emerg("impact-drm: pcf read S%d -> 0x%02x\n", ctl, v);
	udelay(1);
	return v;
}

static int impact_pcf_own(void *data)
{
	return 0x28;	/* S0': 0x50 >> 1 */
}

static int impact_pcf_clock(void *data)
{
	return 0x18;	/* S2 as IRIX writes it [I: input clock / SCL rate] */
}

static void impact_pcf_waitforpin(void *data)
{
	udelay(100);
}

int impact_ddc_init(struct impact_device *p)
{
	int ret;

	p->monitor_id = 0;
	impact_trace(p, "ddc: monitor ID read", false);
	if (p->chip->monitor_id)
		p->monitor_id = (imp_rd8(p, p->chip->monitor_id) >> 4) & 0xf;
	impact_trace(p, "ddc: monitor ID done", false);
	if (!p->chip->ddc || !ddc)
		return 0;

	p->pcf.data = p;
	p->pcf.setpcf = impact_pcf_set;
	p->pcf.getpcf = impact_pcf_get;
	p->pcf.getown = impact_pcf_own;
	p->pcf.getclock = impact_pcf_clock;
	p->pcf.waitforpin = impact_pcf_waitforpin;

	p->ddc.owner = THIS_MODULE;
	p->ddc.dev.parent = p->dev;
	p->ddc.algo_data = &p->pcf;
	p->ddc.timeout = HZ / 2;
	p->ddc.retries = 1;
	strscpy(p->ddc.name, "impact DDC", sizeof(p->ddc.name));

	impact_trace(p, "ddc: i2c_pcf_add_bus", true);
	ret = i2c_pcf_add_bus(&p->ddc);
	impact_trace(p, "ddc: add_bus returned", false);
	if (ret) {
		/* i2c-algo-pcf checks S1 readbacks IRIX never does (DDC §11) */
		drm_info(&p->drm, "DDC controller not usable (%d), no EDID\n", ret);
		return 0;
	}
	p->ddc_registered = true;
	return 0;
}

void impact_ddc_fini(struct impact_device *p)
{
	if (p->ddc_registered)
		i2c_del_adapter(&p->ddc);
	p->ddc_registered = false;
}

static int impact_ddc_read_raw(struct impact_device *p, u8 *buf)
{
	u8 off = 0;
	struct i2c_msg msgs[] = {
		{ .addr = 0x50, .flags = 0, .len = 1, .buf = &off },
		{ .addr = 0x50, .flags = I2C_M_RD, .len = EDID_LEN, .buf = buf },
	};
	u8 tmp[EDID_LEN];
	int i, start = -1;

	if (i2c_transfer(&p->ddc, msgs, 2) != 2)
		return -EIO;
	for (i = 1; i < 16 && buf[i] == buf[0]; i++)
		;
	if (i == 16)
		return -EIO;	/* blank or no device (all bytes equal) */

	/* findStartOfEDID: realign a read that did not start at offset 0 */
	for (i = 0; i < EDID_LEN && start < 0; i++) {
		int j;

		for (j = 0; j < 8 && buf[(i + j) % EDID_LEN] == edid_header[j]; j++)
			;
		if (j == 8)
			start = i;
	}
	if (start > 0) {
		for (i = 0; i < EDID_LEN; i++)
			tmp[i] = buf[(start + i) % EDID_LEN];
		memcpy(buf, tmp, EDID_LEN);
	}
	return 0;
}

static u8 impact_edid_sum(const u8 *e)
{
	u8 s = 0;
	int i;

	for (i = 0; i < EDID_LEN; i++)
		s += e[i];
	return s;
}

/* mgras_validate_ddc_data repairs for SGI/SGX monitors (DDC §5) */
static bool impact_edid_sgi_repair(u8 *e)
{
	bool sgi = e[8] == 0x4c && (e[9] == 0xe9 || e[9] == 0xf8);
	u8 w = e[0x15], h = e[0x16];

	if (!sgi || e[0x0a])
		return false;
	switch (e[0x0b]) {
	case 0x10:
	case 0x12:
		if (w != 33 || h != 24)
			return false;
		break;
	case 0x01:
	case 0x02:
		if (w != 38 || h != 29)
			return false;
		break;
	case 0x11:
		if (w != 48 || h != 31)
			return false;
		break;
	default:
		return false;
	}
	e[0x24] |= 1;	/* 1280x1024@75 */
	memcpy(e, edid_header, sizeof(edid_header));
	return true;
}

/* mgrasFixupSony24 */
static void impact_edid_sony24(u8 *e)
{
	bool sgi = e[8] == 0x4c && (e[9] == 0xe9 || e[9] == 0xf8);

	if (sgi && e[0x0a] == 0x00 && e[0x0b] == 0x01 && e[0x15] == 48)
		e[0x0b] = 0x11;
}

const struct drm_edid *impact_ddc_read_edid(struct impact_device *p)
{
	const struct drm_edid *drm_edid;
	u8 e[EDID_LEN];
	bool valid;

	if (!p->ddc_registered)
		return NULL;
	if (impact_ddc_read_raw(p, e))
		return NULL;

	valid = !memcmp(e, edid_header, sizeof(edid_header)) && !impact_edid_sum(e);
	if (valid && e[0x7e]) {
		drm_edid = drm_edid_read_ddc(&p->connector, &p->ddc);
		if (drm_edid)
			goto out;
	}
	if (!valid && !impact_edid_sgi_repair(e))
		return NULL;
	impact_edid_sony24(e);
	e[0x7e] = 0;
	e[0x7f] -= impact_edid_sum(e);	/* ours: DRM needs a good checksum */
	drm_edid = drm_edid_alloc(e, EDID_LEN);
out:
	if (drm_edid) {
		const struct edid *raw = drm_edid_raw(drm_edid);

		p->edid_dpms = raw && (raw->features & DRM_EDID_FEATURE_PM_ACTIVE_OFF);
	}
	return drm_edid;
}
