// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP VISUALIZE-FX5/FX10 debugfs: STI region 0 (the flash with the monitor
 * records the ROM's init_graph reads) and the status / FIFO registers.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/math64.h>
#include <linux/fs.h>
#include <linux/kstrtox.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_file.h>

#include "visfx_drv.h"

/* byte reads, as the ROM reads its flash */
static ssize_t visfx_region0_read(struct file *f, char __user *buf, size_t len, loff_t *ppos)
{
	struct visfx_device *vfx = f->private_data;
	loff_t pos = *ppos & ~3;
	size_t skip = *ppos & 3, n, done = 0;
	__be32 *tmp;

	if (*ppos >= VISFX_REGION0_SIZE)
		return 0;
	len = min_t(size_t, len, VISFX_REGION0_SIZE - *ppos);
	n = min_t(size_t, round_up(len + skip, 4), PAGE_SIZE);
	tmp = kmalloc(n, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;

	while (done < len) {
		size_t words = min_t(size_t, round_up(len - done + skip, 4), n) / 4, i, c;

		mutex_lock(&vfx->hw_lock);
		for (i = 0; i < words; i++)
			tmp[i] = cpu_to_be32(visfx_flash_rd(vfx, pos + 4 * i));
		mutex_unlock(&vfx->hw_lock);
		c = min_t(size_t, words * 4 - skip, len - done);
		if (copy_to_user(buf + done, (u8 *)tmp + skip, c)) {
			kfree(tmp);
			return -EFAULT;
		}
		done += c;
		pos += words * 4;
		skip = 0;
	}
	kfree(tmp);
	*ppos += done;
	return done;
}

static const struct file_operations visfx_region0_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = visfx_region0_read,
	.llseek = default_llseek,
};

static int visfx_status_show(struct seq_file *m, void *unused)
{
	struct visfx_device *vfx = m->private;

	mutex_lock(&vfx->hw_lock);
	seq_printf(m, "screen_flips %llu\nasync_flips %llu\ndamage_uploads %llu\n", vfx->st_flips,
		   vfx->st_flips_async, vfx->st_uploads);
	seq_printf(m, "words %llu\nfifo_waits %llu\nfifo_wait_ms %llu\n", vfx->st_words,
		   vfx->st_waits, div_u64(vfx->st_wait_ns, 1000000));
	seq_printf(m, "status 0x%08x\nfifo_free %u\nfifo_ptr 0x%x\nstream_pending %d\ndead %d\n",
		   visfx_rd(vfx, VISFX_STATUS), visfx_rd(vfx, VISFX_FIFO_FREE),
		   vfx->fifo_ptr, vfx->stream_pending, vfx->dead);
	mutex_unlock(&vfx->hw_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(visfx_status);

static bool visfx_debug_regs;
module_param_named(debug_regs, visfx_debug_regs, bool, 0444);
MODULE_PARM_DESC(debug_regs, "debugfs visfx_reg register peek/poke for the card tests (default off)");

/*
 * visfx_reg: write "off" to read a register, "off=value" to write one;
 * a value above 32 bits is one 64 bit store (visfx_wr64, store64=).
 * Reading the file returns the last access.  Aligned offsets below 16 MB.
 */
static ssize_t visfx_reg_write(struct file *f, const char __user *ubuf, size_t len, loff_t *ppos)
{
	struct visfx_device *vfx = f->private_data;
	char buf[40], *eq;
	u64 val = 0;
	u32 off;
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	eq = strchr(buf, '=');
	if (eq) {
		*eq = 0;
		ret = kstrtou64(eq + 1, 0, &val);
		if (ret)
			return ret;
	}
	ret = kstrtou32(strim(buf), 0, &off);
	if (ret)
		return ret;
	if ((off & 3) || off >= VISFX_REG_SIZE || (val >> 32 && (off & 7)))
		return -EINVAL;

	mutex_lock(&vfx->hw_lock);
	if (eq && val >> 32)
		visfx_wr64(vfx, off, val);
	else if (eq)
		visfx_wr(vfx, off, val);
	else
		val = visfx_rd(vfx, off);
	vfx->dbg_off = off;
	vfx->dbg_val = val;
	vfx->dbg_write = eq;
	mutex_unlock(&vfx->hw_lock);
	return len;
}

static ssize_t visfx_reg_read(struct file *f, char __user *ubuf, size_t len, loff_t *ppos)
{
	struct visfx_device *vfx = f->private_data;
	char buf[40];
	int n;

	n = scnprintf(buf, sizeof(buf), "%c 0x%06x 0x%08x\n", vfx->dbg_write ? 'W' : 'R',
		      vfx->dbg_off, vfx->dbg_val);
	return simple_read_from_buffer(ubuf, len, ppos, buf, n);
}

static const struct file_operations visfx_reg_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = visfx_reg_read,
	.write = visfx_reg_write,
	.llseek = default_llseek,
};

/*
 * visfx_fbwin (debug_regs=1): the 16 MB frame buffer window, an aperture on
 * the surface 0xa008a0 names (docs/fb-layout.md); read only, test W1.
 */
static ssize_t visfx_fbwin_read(struct file *f, char __user *buf, size_t len, loff_t *ppos)
{
	struct visfx_device *vfx = f->private_data;
	loff_t pos = *ppos & ~3;
	size_t skip = *ppos & 3, done = 0;
	__be32 *tmp;

	if (*ppos >= VISFX_FB_SIZE)
		return 0;
	len = min_t(size_t, len, VISFX_FB_SIZE - *ppos);
	tmp = kmalloc(PAGE_SIZE, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;
	while (done < len) {
		size_t words = min_t(size_t, round_up(len - done + skip, 4), PAGE_SIZE) / 4, i, c;

		mutex_lock(&vfx->hw_lock);
		for (i = 0; i < words; i++)
			tmp[i] = cpu_to_be32(__raw_readl(vfx->fbwin + pos + 4 * i));
		mutex_unlock(&vfx->hw_lock);
		c = min_t(size_t, words * 4 - skip, len - done);
		if (copy_to_user(buf + done, (u8 *)tmp + skip, c)) {
			kfree(tmp);
			return -EFAULT;
		}
		done += c;
		pos += words * 4;
		skip = 0;
	}
	kfree(tmp);
	*ppos += done;
	return done;
}

static const struct file_operations visfx_fbwin_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = visfx_fbwin_read,
	.llseek = default_llseek,
};

/*
 * vblank events for debugfs probes (irq=0 only): the EIM message (a write of the data word to
 * the address, irq-dma.md) into a coherent word of our own, sent after a first EOI and then
 * once per acknowledged vblank (pending written back, EOI as the ISR); restored after
 */
#define VISFX_EIM_PROBE_DATA	0x5a5a0001

struct visfx_eim_probe {
	u32 *word;
	dma_addr_t bus;
	u32 ctrl, on, eim_a, eim_d;
};

static int visfx_eim_probe_begin(struct visfx_device *vfx, struct visfx_eim_probe *p)
{
	if (vfx->irq >= 0)
		return -EBUSY;
	p->word = dma_alloc_coherent(&vfx->pdev->dev, PAGE_SIZE, &p->bus, GFP_KERNEL);
	if (!p->word)
		return -ENOMEM;
	if (upper_32_bits(p->bus)) {
		dma_free_coherent(&vfx->pdev->dev, PAGE_SIZE, p->word, p->bus);
		return -ERANGE;
	}
	WRITE_ONCE(*p->word, 0);
	wmb();
	mutex_lock(&vfx->hw_lock);
	p->eim_a = visfx_rd(vfx, VISFX_EIM_ADDR);
	p->eim_d = visfx_rd(vfx, VISFX_EIM_DATA);
	visfx_wr_sys(vfx, VISFX_EIM_ADDR, lower_32_bits(p->bus));
	visfx_wr_sys(vfx, VISFX_EIM_DATA, swab32(VISFX_EIM_PROBE_DATA));
	p->ctrl = visfx_rd(vfx, VISFX_INT_CTRL) &
		  ~(VISFX_INT_ENABLES | VISFX_INT_GLOBAL | VISFX_INT_EOI | VISFX_INT_PENDING);
	p->on = p->ctrl | VISFX_INT_GLOBAL | VISFX_INT_VBLANK_EN;
	visfx_wr_sys(vfx, VISFX_INT_CTRL, p->ctrl | VISFX_INT_PENDING);
	visfx_wr_sys(vfx, VISFX_INT_CTRL, p->on);
	/* the message logic starts in service: a first EOI */
	visfx_wr_sys(vfx, VISFX_INT_CTRL, p->on | VISFX_INT_EOI);
	return 0;
}

/* the next vblank message within timeout_us, acknowledged; its time in ns, 0: none */
static u64 visfx_eim_probe_vblank(struct visfx_device *vfx, struct visfx_eim_probe *p,
				  u32 timeout_us)
{
	const u64 t0 = ktime_get_ns();
	u64 now;

	while ((now = ktime_get_ns()) - t0 < (u64)timeout_us * NSEC_PER_USEC) {
		if (READ_ONCE(*p->word) == VISFX_EIM_PROBE_DATA) {
			WRITE_ONCE(*p->word, 0);
			visfx_wr_sys(vfx, VISFX_INT_CTRL, p->on | VISFX_INT_VBLANK_PEND);
			visfx_wr_sys(vfx, VISFX_INT_CTRL, p->on | VISFX_INT_EOI);
			return now;
		}
		usleep_range(100, 200);
	}
	return 0;
}

static void visfx_eim_probe_end(struct visfx_device *vfx, struct visfx_eim_probe *p)
{
	visfx_wr_sys(vfx, VISFX_INT_CTRL, p->ctrl | VISFX_INT_PENDING);
	visfx_wr_sys(vfx, VISFX_EIM_ADDR, p->eim_a);
	visfx_wr_sys(vfx, VISFX_EIM_DATA, p->eim_d);
	mutex_unlock(&vfx->hw_lock);
	dma_free_coherent(&vfx->pdev->dev, PAGE_SIZE, p->word, p->bus);
}

/* visfx_vrefresh: the pixel PLL lock bit and the refresh from 500 ms of vblank messages */
#define VISFX_VREFRESH_MS	500

static int visfx_vrefresh_show(struct seq_file *m, void *unused)
{
	struct visfx_device *vfx = m->private;
	struct visfx_eim_probe p;
	u64 t0, t, first = 0, last = 0;
	u32 pll, msgs = 0;
	int ret = visfx_eim_probe_begin(vfx, &p);

	if (ret)
		return ret;
	pll = visfx_rd(vfx, VISFX_PIXEL_PLL);
	t0 = ktime_get_ns();
	while ((t = visfx_eim_probe_vblank(vfx, &p, 100000)) &&
	       t - t0 < VISFX_VREFRESH_MS * NSEC_PER_MSEC) {
		if (!msgs++)
			first = t;
		last = t;
	}
	visfx_eim_probe_end(vfx, &p);

	seq_printf(m, "pll 0x%08x %s, %u vblank messages in %u ms", pll,
		   pll & 0x01000000 ? "locked" : "NOT locked", msgs, VISFX_VREFRESH_MS);
	if (msgs > 1) {
		u64 mhz = div64_u64((u64)(msgs - 1) * NSEC_PER_SEC * 1000, last - first);
		u32 frac;
		u64 hz = div_u64_rem(mhz, 1000, &frac);

		seq_printf(m, ": %llu.%03u Hz", hz, frac);
	}
	seq_putc(m, '\n');
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(visfx_vrefresh);

/* visfx_reset: writing anything runs the ROM's chip reset sequence */
static ssize_t visfx_reset_write(struct file *f, const char __user *ubuf, size_t len, loff_t *ppos)
{
	struct visfx_device *vfx = f->private_data;
	int ret;

	mutex_lock(&vfx->hw_lock);
	ret = visfx_hw_reset(vfx);
	mutex_unlock(&vfx->hw_lock);
	return ret ?: len;
}

static const struct file_operations visfx_reset_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = visfx_reset_write,
	.llseek = noop_llseek,
};

/* after drm_dev_register: the primary minor's debugfs root exists */
void visfx_debugfs_init(struct visfx_device *vfx)
{
	struct dentry *root = vfx->drm.debugfs_root;

	if (!root)
		return;
	debugfs_create_file("visfx_region0", 0400, root, vfx, &visfx_region0_fops);
	debugfs_create_file("visfx_status", 0400, root, vfx, &visfx_status_fops);
	debugfs_create_file("visfx_reset", 0200, root, vfx, &visfx_reset_fops);
	debugfs_create_file("visfx_vrefresh", 0400, root, vfx, &visfx_vrefresh_fops);
	if (!visfx_debug_regs)
		return;
	debugfs_create_file("visfx_reg", 0600, root, vfx, &visfx_reg_fops);
	vfx->fbwin = devm_ioremap(vfx->drm.dev, vfx->fb_phys, VISFX_FB_SIZE);
	if (vfx->fbwin)
		debugfs_create_file("visfx_fbwin", 0400, root, vfx, &visfx_fbwin_fops);
}
