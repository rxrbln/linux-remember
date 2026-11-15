// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP VISUALIZE-FX5/FX10 debugfs: STI region 0 (the flash with the monitor
 * records the ROM's init_graph reads) and the status / FIFO registers.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/debugfs.h>
#include <linux/fs.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_file.h>

#include "visfx_drv.h"

/* 32 bit reads in big endian byte order, as the ROM reads its records */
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
			tmp[i] = cpu_to_be32(visfx_rd(vfx, pos + 4 * i));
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
	seq_printf(m, "status 0x%08x\nfifo_free %u\nfifo_ptr 0x%x\nstream_pending %d\ndead %d\n",
		   visfx_rd(vfx, VISFX_STATUS), visfx_rd(vfx, VISFX_FIFO_FREE),
		   vfx->fifo_ptr, vfx->stream_pending, vfx->dead);
	mutex_unlock(&vfx->hw_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(visfx_status);

/* after drm_dev_register: the primary minor's debugfs root exists */
void visfx_debugfs_init(struct visfx_device *vfx)
{
	struct dentry *root = vfx->drm.debugfs_root;

	if (!root)
		return;
	debugfs_create_file("visfx_region0", 0400, root, vfx, &visfx_region0_fops);
	debugfs_create_file("visfx_status", 0400, root, vfx, &visfx_status_fops);
}
