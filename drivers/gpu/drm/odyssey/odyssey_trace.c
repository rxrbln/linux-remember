// SPDX-License-Identifier: GPL-2.0-only
/*
 * SGI VPro (Odyssey): write trace for conformance checks against the IRIX
 * reference streams (tools/irixemu/odsy_check.py).  Every store to the
 * board in order, the DMA descriptors as host memory and user markers in a
 * ring of trace=N records; debugfs dri/N/odyssey_trace reads it as JSON
 * lines and clears it.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/debugfs.h>
#include <linux/fs.h>
#include <linux/hardirq.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>

#include <drm/drm_file.h>

#include "odyssey_drv.h"

static unsigned int odsy_trace_n;
module_param_named(trace, odsy_trace_n, uint, 0444);
MODULE_PARM_DESC(trace, "Write trace ring size in records (default 0: off), debugfs dri/N/odyssey_trace");

#define TRACE_BYTES	ODSY_DESC_SIZE	/* a descriptor, or a marker string */

struct odsy_trace_rec {
	u64 ts;
	u64 val;			/* store value, or the bus address of a mem record */
	u64 client;			/* drm_file client id, 0 kernel */
	u32 off;
	u32 ctx;
	u8 kind;
	u8 size;			/* store size, or the byte count of mem/mark */
	u8 bytes[TRACE_BYTES];
};

struct odsy_trace {
	spinlock_t lock;
	struct odsy_trace_rec *ring;
	u32 n, head, count;
};

static const char * const odsy_port_name[] = {
	[ODSY_TR_USER] = "user", [ODSY_TR_KERNEL] = "kernel", [ODSY_TR_CTX] = "ctx",
	[ODSY_TR_DBE] = "dbe", [ODSY_TR_MMIO] = "mmio",
};

static struct odsy_trace_rec *odsy_trace_slot(struct odsy_trace *t)
{
	struct odsy_trace_rec *r = &t->ring[(t->head + t->count) % t->n];

	if (t->count < t->n)
		t->count++;
	else
		t->head = (t->head + 1) % t->n;
	return r;
}

void __odsy_trace_store(struct odsy_device *odsy, int kind, u32 off, u32 size, u64 val)
{
	struct odsy_trace *t = odsy->trace;
	struct odsy_trace_rec *r;
	unsigned long flags;

	spin_lock_irqsave(&t->lock, flags);
	r = odsy_trace_slot(t);
	r->ts = ktime_get_ns();
	r->kind = kind;
	r->off = off;
	r->size = size;
	r->val = val;
	/* interrupt handlers' acknowledges belong to no submitter */
	r->ctx = in_hardirq() ? 0 : odsy->trace_ctx;
	r->client = in_hardirq() ? 0 : odsy->trace_client;
	spin_unlock_irqrestore(&t->lock, flags);
}

static void odsy_trace_bytes(struct odsy_device *odsy, int kind, u64 val, const void *p, u32 n)
{
	struct odsy_trace *t = odsy->trace;
	struct odsy_trace_rec *r;
	unsigned long flags;

	n = min_t(u32, n, TRACE_BYTES);
	spin_lock_irqsave(&t->lock, flags);
	r = odsy_trace_slot(t);
	r->ts = ktime_get_ns();
	r->kind = kind;
	r->off = 0;
	r->size = n;
	r->val = val;
	r->ctx = odsy->trace_ctx;
	r->client = odsy->trace_client;
	memcpy(r->bytes, p, n);
	spin_unlock_irqrestore(&t->lock, flags);
}

void odsy_trace_mem(struct odsy_device *odsy, u64 bus, const void *p, u32 n)
{
	if (odsy->trace)
		odsy_trace_bytes(odsy, ODSY_TR_MEM, bus, p, n);
}

int odsy_trace_mark(struct odsy_device *odsy, struct drm_file *file, u64 uptr, u32 ndw)
{
	char s[65] = { };
	u32 len = ndw * 4;

	if (!odsy->trace)
		return -EINVAL;
	if (!ndw || len > 64)
		return -EINVAL;
	if (copy_from_user(s, u64_to_user_ptr(uptr), len))
		return -EFAULT;
	if (strnlen(s, len) == len)
		return -EINVAL;
	odsy->trace_client = file->client_id;
	odsy_trace_bytes(odsy, ODSY_TR_MARK, 0, s, strlen(s));
	odsy->trace_client = 0;
	return 0;
}

static size_t odsy_trace_json(char *b, const struct odsy_trace_rec *r)
{
	size_t n = 0;
	u32 i;

	switch (r->kind) {
	case ODSY_TR_MEM:
		n += sprintf(b + n, "{\"mem\":\"0x%llx\",\"bytes\":\"", r->val);
		for (i = 0; i < r->size; i++)
			n += sprintf(b + n, "%02x", r->bytes[i]);
		n += sprintf(b + n, "\"");
		break;
	case ODSY_TR_MARK:
		n += sprintf(b + n, "{\"mark\":\"");
		for (i = 0; i < r->size; i++) {
			u8 c = r->bytes[i];

			if (c == '"' || c == '\\')
				n += sprintf(b + n, "\\%c", c);
			else if (c < 0x20 || c >= 0x7f)
				n += sprintf(b + n, "\\u%04x", c);
			else
				b[n++] = c;
		}
		n += sprintf(b + n, "\"");
		break;
	default:
		n += sprintf(b + n, "{\"port\":\"%s\",\"off\":\"0x%x\",\"size\":%u,", odsy_port_name[r->kind],
			     r->off, r->size);
		if (r->size == 8)
			n += sprintf(b + n, "\"val\":\"0x%016llx\"", r->val);
		else
			n += sprintf(b + n, "\"val\":\"0x%08llx\"", r->val);
		break;
	}
	/* when and by whom, after the record's own keys */
	n += sprintf(b + n, ",\"ts\":%llu,\"ctx\":%u,\"fd\":%llu}\n", r->ts, r->ctx, r->client);
	return n;
}

struct odsy_trace_dump {
	char *buf;
	size_t len;
};

/* a snapshot of the ring at open; the ring is cleared */
static int odsy_trace_open(struct inode *inode, struct file *f)
{
	struct odsy_device *odsy = inode->i_private;
	struct odsy_trace *t = odsy->trace;
	struct odsy_trace_rec *snap;
	struct odsy_trace_dump *d;
	unsigned long flags;
	u32 i, count;

	d = kzalloc(sizeof(*d), GFP_KERNEL);
	snap = kvmalloc_array(t->n, sizeof(*snap), GFP_KERNEL);
	/* longest line: 128 bytes in hex (or 64 escaped marker bytes) plus keys */
	if (d)
		d->buf = kvmalloc_array(t->n, 2 * TRACE_BYTES + 192, GFP_KERNEL);
	if (!d || !snap || !d->buf) {
		if (d)
			kvfree(d->buf);
		kfree(d);
		kvfree(snap);
		return -ENOMEM;
	}
	spin_lock_irqsave(&t->lock, flags);
	count = t->count;
	for (i = 0; i < count; i++)
		snap[i] = t->ring[(t->head + i) % t->n];
	t->head = t->count = 0;
	spin_unlock_irqrestore(&t->lock, flags);
	for (i = 0; i < count; i++)
		d->len += odsy_trace_json(d->buf + d->len, &snap[i]);
	kvfree(snap);
	f->private_data = d;
	return 0;
}

static ssize_t odsy_trace_read(struct file *f, char __user *ubuf, size_t len, loff_t *pos)
{
	struct odsy_trace_dump *d = f->private_data;

	return simple_read_from_buffer(ubuf, len, pos, d->buf, d->len);
}

static int odsy_trace_release(struct inode *inode, struct file *f)
{
	struct odsy_trace_dump *d = f->private_data;

	kvfree(d->buf);
	kfree(d);
	return 0;
}

static const struct file_operations odsy_trace_fops = {
	.owner = THIS_MODULE,
	.open = odsy_trace_open,
	.read = odsy_trace_read,
	.release = odsy_trace_release,
	.llseek = default_llseek,
};

int odsy_trace_init(struct odsy_device *odsy)
{
	struct odsy_trace *t;

	if (!odsy_trace_n)
		return 0;
	t = kzalloc(sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->ring = kvcalloc(odsy_trace_n, sizeof(*t->ring), GFP_KERNEL);
	if (!t->ring) {
		kfree(t);
		return -ENOMEM;
	}
	spin_lock_init(&t->lock);
	t->n = odsy_trace_n;
	odsy->trace = t;
	return 0;
}

static const char * const odsy_stat_names[ODSY_ST_N] = {
	"submits", "submit_words", "selects", "select_waits", "select_wait_ns",
	"fence_waits", "fence_wait_ns", "xfers_to_board", "xfers_to_host", "xfer_bytes",
	"uport_xcpu", "fc_samples", "fc_credit_sum", "fc_credits_lt69", "fc_credits_lt128",
	"fc_credits_lt256", "fc_credits_full", "fc_credits_over", "fc_credits_out",
	"fc_hiwater", "fc_stalls", "swaps", "swap_toggle_us", "swaps_lt1ms", "swaps_lt5ms",
	"swaps_lt17ms", "swaps_forced", "swap_queue_us", "win_waits", "win_wait_us",
	"frame_end_after", "frame_end_before", "frame_end_dropped",
	"swaps_immediate", "swaps_immediate_at_once",
};

static int odsy_stats_show(struct seq_file *m, void *unused)
{
	struct odsy_device *odsy = m->private;
	int i;

	for (i = 0; i < ODSY_ST_N; i++)
		seq_printf(m, "%s %lld\n", odsy_stat_names[i], atomic64_read(&odsy->stats[i]));
	/* a fence the board has not written while idle: words held before the board */
	for (i = 0; i < ODSY_NPORTS; i++)
		seq_printf(m, "fence%d emitted %llu retired %llu board %u\n", i,
			   READ_ONCE(odsy->emitted[i]), READ_ONCE(odsy->retired[i]),
			   READ_ONCE(((u16 *)odsy->hwr)[i == ODSY_PORT_USER ? ODSY_SLOT_USER : ODSY_SLOT_KERNEL]));
	return 0;
}

static int odsy_stats_open(struct inode *inode, struct file *f)
{
	return single_open(f, odsy_stats_show, inode->i_private);
}

/* any write resets the counters */
static ssize_t odsy_stats_write(struct file *f, const char __user *buf, size_t len, loff_t *pos)
{
	struct odsy_device *odsy = ((struct seq_file *)f->private_data)->private;
	int i;

	for (i = 0; i < ODSY_ST_N; i++)
		atomic64_set(&odsy->stats[i], 0);
	return len;
}

static const struct file_operations odsy_stats_fops = {
	.owner = THIS_MODULE,
	.open = odsy_stats_open,
	.read = seq_read,
	.write = odsy_stats_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/* after drm_dev_register: dev->debugfs_root is dri/<unique>, dri/N links to it */
void odsy_trace_debugfs(struct odsy_device *odsy)
{
	if (odsy->drm.debugfs_root)
		debugfs_create_file("odyssey_stats", 0600, odsy->drm.debugfs_root, odsy,
				    &odsy_stats_fops);
	if (odsy->trace && odsy->drm.debugfs_root)
		debugfs_create_file("odyssey_trace", 0400, odsy->drm.debugfs_root, odsy,
				    &odsy_trace_fops);
}

void odsy_trace_fini(struct odsy_device *odsy)
{
	struct odsy_trace *t = odsy->trace;

	if (!t)
		return;
	odsy->trace = NULL;
	kvfree(t->ring);
	kfree(t);
}
