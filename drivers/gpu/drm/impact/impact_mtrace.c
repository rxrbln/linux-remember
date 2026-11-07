// SPDX-License-Identifier: GPL-2.0
/*
 * SGI IMPACT bring-up aid: a ring of the driver's MMIO accesses during
 * probe and GE initialisation (mmio_trace=N entries; mmio_trace_keep=1
 * also later ones, mmio_echo= live over the console), consecutive equal
 * accesses counted in one entry, read out as text from debugfs
 * impact/mmio_trace for tools/impact-mmiodiff.py.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/vmalloc.h>

#include "impact_drv.h"

static unsigned int mmio_trace;
module_param(mmio_trace, uint, 0444);
MODULE_PARM_DESC(mmio_trace, "Record up to N MMIO accesses of probe and GE init (with mmio_trace_keep also later ones) into debugfs impact/mmio_trace (bring-up diff against IRIX captures) (default 0: off)");

static bool mmio_trace_keep;
module_param(mmio_trace_keep, bool, 0444);
MODULE_PARM_DESC(mmio_trace_keep, "With mmio_trace: keep recording after probe (uploads, submits) until unload (default off)");

static bool mmio_echo_dcb;
module_param(mmio_echo_dcb, bool, 0644);
MODULE_PARM_DESC(mmio_echo_dcb, "With mmio_echo: also echo DCB accesses (0x70000 and up; slow for frame table loads) (default off)");

static unsigned int mmio_echo_max;
module_param(mmio_echo_max, uint, 0644);
MODULE_PARM_DESC(mmio_echo_max, "With mmio_echo: echo at most this many accesses per matching marker, the next match re-arms (default 0: no limit)");
static unsigned int impact_mt_live_left;

static char *mmio_echo;
module_param(mmio_echo, charp, 0644);
MODULE_PARM_DESC(mmio_echo, "With mmio_trace: from the first marker containing this text on, echo every new trace entry and each read before it is issued at KERN_EMERG with a 20 ms pause (lock-up bisection over netconsole)");

struct impact_mt_ent {
	u64 val;		/* value, or the marker string */
	const char *kind;	/* S: bulk loop kind */
	u32 off;
	u32 count;		/* equal consecutive accesses */
	char op;		/* R, W, H/G HEART, X/Y Xbow write/read, M marker, Q skipped, S bulk summary */
	u8 size;
};

bool impact_mt_on;
static int impact_mt_quiet;
static u64 impact_mt_skipped;
static struct impact_mt_ent *impact_mt;
static u32 impact_mt_head;
static bool impact_mt_wrapped;
static DEFINE_RAW_SPINLOCK(impact_mt_lock);
static struct dentry *impact_mt_dir;
bool impact_mt_live;

static void impact_mt_put(char op, u8 size, u32 off, u64 val, const char *kind)
{
	struct impact_mt_ent *e;
	unsigned long flags;

	raw_spin_lock_irqsave(&impact_mt_lock, flags);
	if (impact_mt_quiet && op != 'M' && op != 'S') {
		impact_mt_skipped++;
		goto out;
	}
	e = &impact_mt[(impact_mt_head ? impact_mt_head : mmio_trace) - 1];
	if ((impact_mt_head || impact_mt_wrapped) && e->op == op && e->size == size &&
	    e->off == off && e->val == val && op != 'M' && op != 'S' && e->count < U32_MAX) {
		e->count++;
		goto out;
	}
	e = &impact_mt[impact_mt_head];
	e->op = op;
	e->size = size;
	e->off = off;
	e->val = val;
	e->kind = kind;
	e->count = 1;
	if (++impact_mt_head == mmio_trace) {
		impact_mt_head = 0;
		impact_mt_wrapped = true;
	}
	raw_spin_unlock_irqrestore(&impact_mt_lock, flags);
	/*
	 * the live echo covers the HQ, FIFO and DMA range (DCB with mmio_echo_dcb);
	 * interrupt context ("i") without the pause: 20 ms per retrace access would stop the box
	 */
	if (impact_mt_live && op != 'M' && (off < 0x70000 || mmio_echo_dcb)) {
		if (mmio_echo_max && !--impact_mt_live_left)
			WRITE_ONCE(impact_mt_live, false);
		pr_emerg("impact-drm: mt >%s %c%u 0x%06x 0x%llx\n", in_interrupt() ? "i" : "", op,
			 8 * size, off, val);
		/* DCB loads are long and partly under swap_lock: a shorter pause there */
		if (!in_interrupt())
			mdelay(off < 0x70000 ? 20 : 2);
	}
	return;
out:
	raw_spin_unlock_irqrestore(&impact_mt_lock, flags);
}

/* live echo of a read before the bus access; a poll of one register only once */
void impact_mtrace_pre(u8 size, u32 off)
{
	static u32 last = U32_MAX;

	if (off == last || (off >= 0x70000 && !mmio_echo_dcb))
		return;
	last = off;
	pr_emerg("impact-drm: mt <%s R%u 0x%06x\n", in_interrupt() ? "i" : "", 8 * size, off);
	if (!in_interrupt())
		mdelay(20);
}

void impact_mtrace_rec(char op, u8 size, u32 off, u64 val)
{
	impact_mt_put(op, size, off, val, NULL);
}

/* A bulk loop as one record, as tools/impact-irixref.py summarizes IRIX's: kind must be a literal */
void impact_mtrace_sum(const char *kind, u8 size, u32 off, u64 n)
{
	if (READ_ONCE(impact_mt_on))
		impact_mt_put('S', size, off, n, kind);
}

/*
 * With mmio_echo= a marker also goes out at KERN_EMERG with the last 16
 * accesses before it and a 5 ms pause, so netconsole holds the last phase
 * before a lock-up; at most 50 markers per second are echoed.
 */
static void impact_mt_echo(const char *s)
{
	static unsigned long window;
	static unsigned int count;
	struct impact_mt_ent last[16];
	unsigned long flags;
	u32 i, n = 0, idx;

	if (time_after(jiffies, window + HZ)) {
		window = jiffies;
		count = 0;
	}
	if (++count > 50)
		return;
	raw_spin_lock_irqsave(&impact_mt_lock, flags);
	idx = impact_mt_head;
	for (i = 0; i < ARRAY_SIZE(last); i++) {
		if (!idx && !impact_mt_wrapped)
			break;
		idx = (idx ? idx : mmio_trace) - 1;
		if (impact_mt[idx].op == 'M')
			break;
		last[n++] = impact_mt[idx];
	}
	raw_spin_unlock_irqrestore(&impact_mt_lock, flags);
	while (n--)
		pr_emerg("impact-drm: mt   %c%u 0x%06x 0x%llx x%u\n", last[n].op, 8 * last[n].size,
			 last[n].off, last[n].val, last[n].count);
	pr_emerg("impact-drm: mt M %s\n", s);
	mdelay(5);
}

/* The last n entries, markers included, from any context (lock-up watch) */
void impact_mtrace_tail(unsigned int n)
{
	struct impact_mt_ent e;
	unsigned long flags;
	u32 idx, cnt;

	if (!impact_mt || !raw_spin_trylock_irqsave(&impact_mt_lock, flags)) {
		pr_emerg("impact-drm: watch: trace busy or off\n");
		return;
	}
	cnt = min(n, impact_mt_wrapped ? mmio_trace : impact_mt_head);
	idx = (impact_mt_head + mmio_trace - cnt) % mmio_trace;
	while (cnt--) {
		e = impact_mt[idx];
		idx = (idx + 1) % mmio_trace;
		if (e.op == 'M')
			pr_emerg("impact-drm: watch: mt M %s\n", (const char *)(unsigned long)e.val);
		else
			pr_emerg("impact-drm: watch: mt %c%u 0x%06x 0x%llx x%u\n", e.op, 8 * e.size,
				 e.off, e.val, e.count);
	}
	raw_spin_unlock_irqrestore(&impact_mt_lock, flags);
}

/* s must be a string literal: the pointer is kept */
void impact_mtrace_mark(const char *s)
{
	if (!impact_mt_on)
		return;
	/* the marker echo (5 ms each) only for lock-up bisection: it changes the timing */
	if (mmio_echo && *mmio_echo) {
		if (strstr(s, mmio_echo)) {
			impact_mt_live_left = mmio_echo_max;
			impact_mt_live = true;
		}
		impact_mt_echo(s);
	}
	impact_mt_put('M', 0, 0, (unsigned long)s, NULL);
}

/* Bulk loops (microcode words, CCR) are not recorded, only their access count */
void impact_mtrace_quiet(bool on)
{
	unsigned long flags;
	u64 n = 0;

	if (!impact_mt_on)
		return;
	raw_spin_lock_irqsave(&impact_mt_lock, flags);
	if (on) {
		if (!impact_mt_quiet++)
			impact_mt_skipped = 0;
	} else if (impact_mt_quiet && !--impact_mt_quiet) {
		n = impact_mt_skipped;
	}
	raw_spin_unlock_irqrestore(&impact_mt_lock, flags);
	if (!on && n)
		impact_mt_put('Q', 0, 0, n, NULL);
}

void impact_mtrace_start(void)
{
	if (impact_mt)
		WRITE_ONCE(impact_mt_on, true);
}

void impact_mtrace_stop(void)
{
	impact_mtrace_mark("phase: end");
	if (mmio_trace_keep)
		return;
	WRITE_ONCE(impact_mt_on, false);
	impact_mt_live = false;
}

static void *impact_mt_seq_start(struct seq_file *m, loff_t *pos)
{
	u32 n = impact_mt_wrapped ? mmio_trace : impact_mt_head;

	return *pos < n ? pos : NULL;
}

static void *impact_mt_seq_next(struct seq_file *m, void *v, loff_t *pos)
{
	++*pos;
	return impact_mt_seq_start(m, pos);
}

static void impact_mt_seq_stop(struct seq_file *m, void *v)
{
}

static int impact_mt_seq_show(struct seq_file *m, void *v)
{
	loff_t i = *(loff_t *)v;
	const struct impact_mt_ent *e;

	if (impact_mt_wrapped)
		i = (i + impact_mt_head) % mmio_trace;
	e = &impact_mt[i];
	if (e->op == 'M')
		seq_printf(m, "M %s\n", (const char *)(unsigned long)e->val);
	else if (e->op == 'Q')
		seq_printf(m, "Q %llu\n", e->val);
	else if (e->op == 'S')
		seq_printf(m, "S%u 0x%06x 0x%llx %s\n", 8 * e->size, e->off, e->val, e->kind);
	else
		seq_printf(m, "%c%u 0x%06x 0x%llx x%u\n", e->op, 8 * e->size, e->off, e->val, e->count);
	return 0;
}

static const struct seq_operations impact_mt_seq_sops = {
	.start = impact_mt_seq_start,
	.next = impact_mt_seq_next,
	.stop = impact_mt_seq_stop,
	.show = impact_mt_seq_show,
};
DEFINE_SEQ_ATTRIBUTE(impact_mt_seq);

void impact_mtrace_init(void)
{
	if (!mmio_trace)
		return;
	impact_mt = vcalloc(mmio_trace, sizeof(*impact_mt));
	if (!impact_mt) {
		pr_warn("impact-drm: mmio_trace: no memory for %u entries\n", mmio_trace);
		return;
	}
	impact_mt_dir = debugfs_create_dir("impact", NULL);
	debugfs_create_file("mmio_trace", 0400, impact_mt_dir, NULL, &impact_mt_seq_fops);
}

void impact_mtrace_fini(void)
{
	WRITE_ONCE(impact_mt_on, false);
	debugfs_remove_recursive(impact_mt_dir);
	vfree(impact_mt);
	impact_mt = NULL;
}
