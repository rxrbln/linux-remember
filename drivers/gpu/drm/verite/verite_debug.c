// SPDX-License-Identifier: GPL-2.0-only
/*
 * Microcode validation through debugfs (root only): raw FIFO streams for
 * the running GL module and access to a pinned scratch area of local
 * memory, so every microcode command can be checked on the hardware.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/uaccess.h>

#include "verite_drv.h"

#define VERITE_RAW_BASE		SZ_2M
#define VERITE_RAW_SIZE		SZ_2M
#define VERITE_RAW_MAX		SZ_16M	/* bytes of one stream */
#define VERITE_RAW_SYNC		(0xdb << 16 | VUC_CMD_SYNC)

/* submit_lock held */
static int verite_raw_scratch(struct verite_device *vdev)
{
	if (vdev->raw_bo)
		return 0;
	if (vdev->vram_size < VERITE_RAW_BASE + VERITE_RAW_SIZE)
		return -ENOSPC;
	return verite_bo_create_pinned(vdev, VERITE_RAW_SIZE, VERITE_RAW_BASE, &vdev->raw_bo);
}

/* submit_lock held, no display driver owning the engine */
static int verite_raw_begin(struct verite_device *vdev)
{
	if (vdev->engine_owner)
		return -EBUSY;
	if (vdev->dead || !verite_hw_ready(vdev))
		return vdev->dead ? -EIO : -ENODEV;
	return verite_raw_scratch(vdev) ?: verite_wait_idle_locked(vdev);
}

static ssize_t verite_raw_write(struct file *f, const char __user *ubuf,
				size_t len, loff_t *ppos)
{
	struct verite_device *vdev = f->private_data;
	unsigned long end = jiffies + VERITE_LOCKUP_TIMEOUT;
	size_t n = len / 4;
	ktime_t t0;
	u32 *w;
	int ret;

	if (!len || len % 4 || len > VERITE_RAW_MAX)
		return -EINVAL;
	w = kvmalloc(len + 4, GFP_KERNEL);
	if (!w)
		return -ENOMEM;
	if (copy_from_user(w, ubuf, len)) {
		kvfree(w);
		return -EFAULT;
	}
	/* the last command completes before the RISC reads the FIFO again */
	w[n++] = VERITE_RAW_SYNC;

	mutex_lock(&vdev->submit_lock);
	ret = verite_raw_begin(vdev);
	if (ret)
		goto out;

	mutex_lock(&vdev->access_lock);
	ret = verite_ucode_start(vdev);
	t0 = ktime_get();
	ret = ret ?: verite_fifo_write(vdev, w, n);
	while (!ret && !verite_engine_idle(vdev)) {
		if (time_after(jiffies, end)) {
			verite_lockup(vdev);
			ret = -EIO;
			break;
		}
		usleep_range(20, 50);
	}
	if (!ret)
		vdev->raw_ns = ktime_to_ns(ktime_sub(ktime_get(), t0));
	mutex_unlock(&vdev->access_lock);
out:
	mutex_unlock(&vdev->submit_lock);
	kvfree(w);
	return ret ?: len;
}

static ssize_t verite_raw_read(struct file *f, char __user *ubuf, size_t len, loff_t *ppos)
{
	struct verite_device *vdev = f->private_data;
	char buf[96];
	int n;

	n = scnprintf(buf, sizeof(buf), "base 0x%x size 0x%x ns %llu\n",
		      VERITE_RAW_BASE, VERITE_RAW_SIZE, vdev->raw_ns);
	return simple_read_from_buffer(ubuf, len, ppos, buf, n);
}

/* the pinned scratch starves rendering on 4 MB boards: hold it only while
 * a debugfs user has the file open
 */
static int verite_scratch_open(struct inode *inode, struct file *f)
{
	struct verite_device *vdev = inode->i_private;

	mutex_lock(&vdev->submit_lock);
	vdev->raw_users++;
	mutex_unlock(&vdev->submit_lock);
	return simple_open(inode, f);
}

static int verite_scratch_release(struct inode *inode, struct file *f)
{
	struct verite_device *vdev = inode->i_private;

	mutex_lock(&vdev->submit_lock);
	if (!--vdev->raw_users) {
		verite_bo_put(vdev->raw_bo);
		vdev->raw_bo = NULL;
	}
	mutex_unlock(&vdev->submit_lock);
	return 0;
}

static const struct file_operations verite_raw_fops = {
	.owner = THIS_MODULE,
	.open = verite_scratch_open,
	.release = verite_scratch_release,
	.read = verite_raw_read,
	.write = verite_raw_write,
	.llseek = default_llseek,
};

/* File offset = local address inside the scratch area, engine byte order */
static int verite_vram_range(loff_t pos, size_t len)
{
	if (pos % 4 || len % 4 || pos < VERITE_RAW_BASE ||
	    pos + len > VERITE_RAW_BASE + VERITE_RAW_SIZE)
		return -EINVAL;
	return 0;
}

static ssize_t verite_vram_io(struct file *f, char __user *ubuf, size_t len,
			      loff_t *ppos, bool write)
{
	struct verite_device *vdev = f->private_data;
	u32 mode, addr, i;
	__be32 *buf;
	int ret;

	len = min_t(size_t, len, SZ_1M);
	ret = verite_vram_range(*ppos, len);
	if (ret || !len)
		return ret;
	buf = kvmalloc(len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	if (write && copy_from_user(buf, ubuf, len)) {
		kvfree(buf);
		return -EFAULT;
	}

	mutex_lock(&vdev->submit_lock);
	ret = verite_raw_begin(vdev);
	if (!ret) {
		mutex_lock(&vdev->access_lock);
		mode = verite_aperture_swap(vdev);
		addr = *ppos;
		for (i = 0; i < len / 4; i++, addr += 4) {
			if (write)
				iowrite32(verite_ap_word(mode, be32_to_cpu(buf[i])), vdev->vram + addr);
			else
				buf[i] = cpu_to_be32(verite_ap_word(mode, ioread32(vdev->vram + addr)));
		}
		/* queued aperture writes land before the next stream */
		if (write)
			ioread32(vdev->vram + *ppos);
		mutex_unlock(&vdev->access_lock);
	}
	mutex_unlock(&vdev->submit_lock);

	if (!ret && !write && copy_to_user(ubuf, buf, len))
		ret = -EFAULT;
	kvfree(buf);
	if (ret)
		return ret;
	*ppos += len;
	return len;
}

static ssize_t verite_vram_read(struct file *f, char __user *ubuf, size_t len, loff_t *ppos)
{
	return verite_vram_io(f, ubuf, len, ppos, false);
}

static ssize_t verite_vram_write(struct file *f, const char __user *ubuf, size_t len,
				 loff_t *ppos)
{
	return verite_vram_io(f, (char __user *)ubuf, len, ppos, true);
}

static const struct file_operations verite_vram_fops = {
	.owner = THIS_MODULE,
	.open = verite_scratch_open,
	.release = verite_scratch_release,
	.read = verite_vram_read,
	.write = verite_vram_write,
	.llseek = default_llseek,
};

void verite_debug_init(struct verite_device *vdev)
{
	debugfs_create_file("verite_raw", 0600, vdev->drm.primary->debugfs_root,
			    vdev, &verite_raw_fops);
	debugfs_create_file("verite_vram", 0600, vdev->drm.primary->debugfs_root,
			    vdev, &verite_vram_fops);
}

/* submit_lock held */
void verite_debug_fini(struct verite_device *vdev)
{
	verite_bo_put(vdev->raw_bo);
	vdev->raw_bo = NULL;
}
