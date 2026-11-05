// SPDX-License-Identifier: GPL-2.0-only
/*
 * SGI VPro (Odyssey): the two DBE I2C controllers, port 0 the monitor DDC,
 * port 1 the board bus (pixel PLL, option board, compositor), driven
 * through the DBE command port and polled as the IRIX odsy_i2c_* primitives
 * do (DDC reference §2-4, §9; control words T, meaning I/M).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/delay.h>
#include <linux/i2c.h>

#include <drm/drm_print.h>

#include "odyssey_drv.h"

#define ST_BYTE		0x000000ff
#define ST_NACK		0x00000100
#define ST_DONE		0x00000200
#define ST_IDLE		0x00400000
#define I2C_POLLS	400		/* x 50 us (odsy_i2c_xfer_done_loop) */

static void ctl_write(struct odsy_i2c *p, u32 w)
{
	odsy_dbe_write(p->odsy, p->reg, w);
	p->shadow = w;
}

static u32 ctl_read(struct odsy_i2c *p)
{
	return odsy_rd(p->odsy, ODSY_DBE_RDHI(p->reg));
}

static u32 st_read(struct odsy_i2c *p)
{
	return odsy_rd(p->odsy, ODSY_DBE_RDHI(p->reg + 1));
}

static int wait_st(struct odsy_i2c *p, u32 mask, u32 val, u32 *st)
{
	int i;

	for (i = 0; i < I2C_POLLS; i++) {
		*st = st_read(p);
		if ((*st & mask) == val)
			return 0;
		usleep_range(50, 60);
	}
	return -ETIMEDOUT;
}

/* odsy_i2c_start: clear/hold word, release, START with the address byte */
static int i2c_start(struct odsy_i2c *p, u8 abyte, bool expect_ack)
{
	u32 c, st;
	int ret;

	ctl_write(p, p->shadow | 0x4000);
	ctl_write(p, p->shadow & ~0x6000);
	c = ctl_read(p);
	st_read(p);
	ctl_write(p, (c & 0xffffd700) | 0x1300 | abyte);
	ret = wait_st(p, ST_DONE, ST_DONE, &st);
	if (!ret)
		ret = wait_st(p, ST_NACK, expect_ack ? 0 : ST_NACK, &st);
	if (ret == -ETIMEDOUT && expect_ack && (st & ST_NACK))
		return -ENXIO;
	if (!ret)
		ret = wait_st(p, ST_IDLE, ST_IDLE, &st);
	return ret;
}

/* odsy_i2c_sendbyte: 0x1200 | b, with stop a second word (bit 9 off, bit 11 on: 0x1812 traced) */
static int i2c_send(struct odsy_i2c *p, u8 b, bool stop)
{
	u32 w = (p->shadow & 0xffff9600) | 0x1200 | b, st;
	int ret;

	ctl_write(p, w);
	ret = wait_st(p, ST_DONE, ST_DONE, &st);
	if (!ret)
		ret = wait_st(p, ST_NACK, 0, &st);
	if (ret)
		return (st & ST_NACK) ? -EREMOTEIO : ret;
	if (stop) {
		ctl_write(p, (w & ~0x200) | 0x800);
		return wait_st(p, ST_DONE, ST_DONE, &st);
	}
	return wait_st(p, ST_IDLE, ST_IDLE, &st);
}

/* odsy_i2c_long_recvbyte: receive word (bit 10 = no ack), status byte, then the stop word */
static int i2c_recv_long(struct odsy_i2c *p, bool ack, bool stop, u8 *b)
{
	u32 w = ctl_read(p) & ~(0x1000 | 0x100), st;
	int ret;

	w = ack ? w & ~0x400 : w | 0x400;
	ctl_write(p, w);
	ret = wait_st(p, ST_DONE, ST_DONE, &st);
	if (ret)
		return ret;
	if (!(st & ST_IDLE))
		return -EIO;
	*b = st & ST_BYTE;
	w = stop ? w | 0x800 : w & ~0x800;
	if (!ack)
		w &= ~0x400;
	ctl_write(p, w);
	return 0;
}

/* odsy_i2c_short_recvbyte: no control write, the next status word with bit 9 */
static int i2c_recv_short(struct odsy_i2c *p, u8 *b)
{
	u32 st;
	int ret = wait_st(p, ST_DONE, ST_DONE, &st);

	*b = st & ST_BYTE;
	return ret;
}

/* odsy_i2c_stop: shadow | 0x2000, bits 14, 11, 9, 8 cleared */
static void i2c_stop(struct odsy_i2c *p)
{
	u32 st;

	ctl_write(p, (p->shadow | 0x2000) & ~(0x4000 | 0x800 | 0x200 | 0x100));
	wait_st(p, ST_DONE, ST_DONE, &st);
}

/* odsy_i2cReset */
static void i2c_reset(struct odsy_i2c *p)
{
	ctl_write(p, p->shadow | 0x4000);
	st_read(p);
	ctl_write(p, p->shadow & ~0x6000);
	i2c_stop(p);
}

/*
 * odsy_i2cProbe2b step 2: DBE 0x2700 probe value, nine SCL pulses through
 * bits 15/16 with 10 us delays, 0x2700 restored without bits 10/11.  IRIX
 * restores the probe value & ~0xc00, which is its boot value 0x6d3e0; after
 * a timing load (other I2C/DDC dividers) the value read before is restored.
 */
static void ddc_recover(struct odsy_i2c *p)
{
	struct odsy_device *odsy = p->odsy;
	u32 c = odsy_dbe_read(odsy, DBE_CONTROL), probe;
	int i;

	probe = ((c | 0x800) & ~0x38000) | 0x28180;
	odsy_dbe_write(odsy, DBE_CONTROL, probe);
	ctl_write(p, 0x8000);
	for (i = 0; i < 9; i++) {
		ctl_write(p, 0x18000);
		udelay(10);
		ctl_write(p, 0x8000);
		udelay(10);
	}
	ctl_write(p, 0x18000);
	odsy_dbe_write(odsy, DBE_CONTROL, c & ~0xc00);
}

static int odsy_i2c_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
	struct odsy_i2c *p = i2c_get_adapdata(adap);
	struct odsy_device *odsy = p->odsy;
	int i, j, ret = 0;

	mutex_lock(&odsy->hw_lock);
	if (p->ddc)
		ddc_recover(p);
	for (i = 0; i < num && !ret; i++) {
		struct i2c_msg *m = &msgs[i];
		bool rd = m->flags & I2C_M_RD, last = i == num - 1;

		ret = i2c_start(p, (m->addr << 1) | rd, true);
		if (ret)
			break;
		if (!m->len) {
			if (last)
				i2c_stop(p);
			continue;
		}
		if (!rd) {
			for (j = 0; j < m->len && !ret; j++)
				ret = i2c_send(p, m->buf[j], last && j == m->len - 1);
			continue;
		}
		if (m->len == 1) {
			ret = i2c_recv_long(p, false, last, &m->buf[0]);
			continue;
		}
		ret = i2c_recv_long(p, true, false, &m->buf[0]);
		for (j = 1; j < m->len - 1 && !ret; j++)
			ret = i2c_recv_short(p, &m->buf[j]);
		if (!ret)
			ret = i2c_recv_long(p, false, last, &m->buf[m->len - 1]);
	}
	if (ret)
		i2c_reset(p);
	mutex_unlock(&odsy->hw_lock);
	return ret ? ret : num;
}

static u32 odsy_i2c_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm odsy_i2c_algo = {
	.master_xfer = odsy_i2c_xfer,
	.functionality = odsy_i2c_func,
};

/* odsy_i2cPLLRegWrite: S addr W, reg, val + STOP */
int odsy_pll_write(struct odsy_device *odsy, u8 addr, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg m = { .addr = addr, .len = 2, .buf = buf };
	int ret = i2c_transfer(&odsy->i2c[1].adap, &m, 1);

	return ret == 1 ? 0 : ret < 0 ? ret : -EIO;
}

int odsy_i2c_init(struct odsy_device *odsy)
{
	static const char * const names[] = { "VPro DDC", "VPro board I2C" };
	static const u32 regs[] = { DBE_I2C0, DBE_I2C1 };
	int i, ret;

	for (i = 0; i < 2; i++) {
		struct odsy_i2c *p = &odsy->i2c[i];

		p->odsy = odsy;
		p->reg = regs[i];
		p->ddc = i == 0;
		p->adap.owner = THIS_MODULE;
		p->adap.algo = &odsy_i2c_algo;
		p->adap.dev.parent = odsy->drm.dev;
		p->adap.retries = 0;
		p->adap.timeout = HZ;
		snprintf(p->adap.name, sizeof(p->adap.name), "%s %d", names[i], odsy->widget);
		i2c_set_adapdata(&p->adap, p);
		ret = i2c_add_adapter(&p->adap);
		if (ret) {
			while (i--)
				i2c_del_adapter(&odsy->i2c[i].adap);
			return ret;
		}
	}
	/* compositor (DDC §6a): 0x55 register 0x57 once, a NACK means none */
	{
		u8 reg = 0x57, val;
		struct i2c_msg m[2] = {
			{ .addr = 0x55, .len = 1, .buf = &reg },
			{ .addr = 0x55, .flags = I2C_M_RD, .len = 1, .buf = &val },
		};

		odsy->compositor = i2c_transfer(&odsy->i2c[1].adap, m, 2) == 2;
	}
	return 0;
}

void odsy_i2c_fini(struct odsy_device *odsy)
{
	i2c_del_adapter(&odsy->i2c[1].adap);
	i2c_del_adapter(&odsy->i2c[0].adap);
}
