// SPDX-License-Identifier: GPL-2.0-only
/*
 * SGI IMPACT DRM: lock-up watch for bring-up kernels without the lockup
 * detectors.  Per CPU a pinned hrtimer (interrupt context) queues a
 * heartbeat work item on its CPU; a CPU whose work has not run for
 * lockup_watch_ms (spinning in the kernel with interrupts on) reports its
 * interrupted registers and stack, a CPU whose hrtimer stopped (interrupts
 * off, or a stalled bus access) is reported by the others with the last
 * interrupted PCs its timer sampled (every 10 ms).  Both reports add the
 * hw_lock owner and the tail of the MMIO trace.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/cpu.h>
#include <linux/hrtimer.h>
#include <linux/kallsyms.h>
#include <linux/mm.h>
#include <linux/mmap_lock.h>
#include <asm/irq_regs.h>
#include <linux/module.h>
#include <linux/percpu.h>
#include <linux/sched.h>
#include <linux/string.h>
#include <linux/sched/debug.h>
#include <linux/workqueue.h>

#include "impact_drv.h"

static unsigned int lockup_watch_ms;
module_param(lockup_watch_ms, uint, 0444);
MODULE_PARM_DESC(lockup_watch_ms, "Report a CPU that has not scheduled (or taken its timer interrupt) for this many ms, with registers, stack, hw_lock owner and trace tail (bring-up; default 0: off)");

#define IMPACT_WATCH_SAMPLES	8

struct impact_watch_sample {
	unsigned long epc, ra, at;
	struct task_struct *task;
	bool user;
};

struct impact_watch_cpu {
	struct hrtimer timer;
	struct impact_watch_sample smp[IMPACT_WATCH_SAMPLES];
	unsigned int nsmp;
	struct work_struct beat;
	unsigned long beat_at;	/* jiffies of the last heartbeat work */
	unsigned long tick_at;	/* jiffies of the last hrtimer */
	bool reported, silent_reported;
	int cpu;
};

static DEFINE_PER_CPU(struct impact_watch_cpu, impact_watch);
static struct impact_device *impact_watch_dev;
static bool impact_watch_on;

static void impact_watch_beat(struct work_struct *work)
{
	struct impact_watch_cpu *w = container_of(work, struct impact_watch_cpu, beat);

	WRITE_ONCE(w->beat_at, jiffies);
	w->reported = false;
}

static void impact_watch_state(void)
{
	unsigned int i;
	struct impact_device *p = READ_ONCE(impact_watch_dev);
	struct task_struct *owner;

	if (p) {
		/* struct mutex keeps the owner task with flag bits 0..2 */
		owner = (struct task_struct *)(atomic_long_read(&p->hw_lock.owner) & ~0x07UL);
		pr_emerg("impact-drm: watch: hw_lock %s%s%s, swap_lock %s, seq written %llu retired %llu\n",
			 owner ? "held by " : "free", owner ? owner->comm : "",
			 owner ? (task_cpu(owner) == 0 ? " (cpu 0)" : " (cpu 1)") : "",
			 spin_is_locked(&p->swap_lock) ? "held" : "free",
			 p->seq_written, p->seq_retired);
		impact_fc_report(p);
	}
	for (i = 0; i < IMPACT_BC_CPUS && i < nr_cpu_ids; i++) {
		const struct impact_bc *b = &impact_bc[i];
		const char *w = READ_ONCE(b->where);

		struct task_struct *t = READ_ONCE(b->task);

		pr_emerg("impact-drm: watch: cpu %u last board access %c%u 0x%06x in %s by %s %d\n", i,
			 READ_ONCE(b->op) ? READ_ONCE(b->op) : '-', 8 * READ_ONCE(b->size),
			 READ_ONCE(b->off), w ? w : "no driver entry", t ? t->comm : "-", t ? t->pid : 0);
	}
	if (p && p->xio_be)
		pr_emerg("impact-drm: watch: HEART widget error type %llx (bit 3 PIO read, 2 PIO write timeout)\n",
			 impact_xio_err_type(p));
	impact_mtrace_tail(24);
}

/* show_regs/show_stack are not exported on MIPS: EPC, RA and the stack's text words */
static void impact_watch_regs(struct pt_regs *regs)
{
	unsigned long *sp = (unsigned long *)regs->regs[29];
	int i;

	pr_emerg("impact-drm: watch: epc %pS ra %pS sp %px status %lx%s\n",
		 (void *)regs->cp0_epc, (void *)regs->regs[31], sp, regs->cp0_status,
		 user_mode(regs) ? " (user mode)" : "");
	if (user_mode(regs) || !virt_addr_valid(sp))
		return;
	/* words kallsyms resolves to symbol+offset: return addresses of the frames */
	for (i = 0; i < 64 && virt_addr_valid(sp + i); i++) {
		char sym[KSYM_SYMBOL_LEN];

		sprint_symbol(sym, sp[i]);
		if (strchr(sym, '+'))
			pr_emerg("impact-drm: watch:   [sp+%03x] %s\n", 8 * i, sym);
	}
}

/* a user PC as file + offset: the task is stuck in user mode, its mm stays */
static void impact_watch_user_pc(const char *what, struct task_struct *t, unsigned long pc)
{
	struct mm_struct *mm = t ? READ_ONCE(t->mm) : NULL;
	struct vm_area_struct *vma;

	if (!mm || !mmap_read_trylock(mm))
		return;
	vma = find_vma(mm, pc);
	if (vma && vma->vm_start <= pc && vma->vm_file)
		pr_emerg("impact-drm: watch:   %s %#lx = %pD + %#lx\n", what, pc, vma->vm_file,
			 pc - vma->vm_start + (vma->vm_pgoff << PAGE_SHIFT));
	else if (vma && vma->vm_start <= pc)
		pr_emerg("impact-drm: watch:   %s %#lx in anonymous %#lx-%#lx\n", what, pc,
			 vma->vm_start, vma->vm_end);
	mmap_read_unlock(mm);
}

/* the interrupted PCs a silent CPU's timer saw last, oldest first */
static void impact_watch_samples(struct impact_watch_cpu *o)
{
	unsigned int n = READ_ONCE(o->nsmp), i;

	for (i = n > IMPACT_WATCH_SAMPLES ? n - IMPACT_WATCH_SAMPLES : 0; i < n; i++) {
		const struct impact_watch_sample *sm = &o->smp[i % IMPACT_WATCH_SAMPLES];

		pr_emerg("impact-drm: watch: cpu %d at -%u ms: epc %pS ra %pS%s, %s %d\n", o->cpu,
			 jiffies_to_msecs(jiffies - sm->at), (void *)sm->epc, (void *)sm->ra,
			 sm->user ? " (user)" : "", sm->task ? sm->task->comm : "-",
			 sm->task ? sm->task->pid : 0);
		if (sm->user && i + 2 >= n) {
			impact_watch_user_pc("epc", sm->task, sm->epc);
			impact_watch_user_pc("ra", sm->task, sm->ra);
		}
	}
}

static enum hrtimer_restart impact_watch_timer(struct hrtimer *t)
{
	struct impact_watch_cpu *w = container_of(t, struct impact_watch_cpu, timer);
	unsigned long now = jiffies, limit = msecs_to_jiffies(lockup_watch_ms);
	struct pt_regs *regs = get_irq_regs();
	int cpu;

	WRITE_ONCE(w->tick_at, now);
	if (regs) {
		struct impact_watch_sample *sm = &w->smp[w->nsmp % IMPACT_WATCH_SAMPLES];

		sm->epc = regs->cp0_epc;
		sm->ra = regs->regs[31];
		sm->user = user_mode(regs);
		sm->task = current;
		sm->at = now;
		WRITE_ONCE(w->nsmp, w->nsmp + 1);
	}
	if (time_after(now, READ_ONCE(w->beat_at) + limit) && !w->reported) {
		w->reported = true;
		pr_emerg("impact-drm: watch: cpu %d not scheduled for %u ms, running %s pid %d\n",
			 w->cpu, jiffies_to_msecs(now - w->beat_at), current->comm, current->pid);
		if (regs)
			impact_watch_regs(regs);
		impact_watch_state();
	}
	for_each_online_cpu(cpu) {
		struct impact_watch_cpu *o = per_cpu_ptr(&impact_watch, cpu);

		if (o == w || !time_after(now, READ_ONCE(o->tick_at) + limit) || o->silent_reported)
			continue;
		o->silent_reported = true;
		pr_emerg("impact-drm: watch: cpu %d silent for %u ms (interrupts off or a stalled access)\n",
			 cpu, jiffies_to_msecs(now - o->tick_at));
		impact_watch_samples(o);
		impact_watch_state();
	}
	queue_work_on(w->cpu, system_highpri_wq, &w->beat);
	hrtimer_forward_now(t, ms_to_ktime(10));
	return HRTIMER_RESTART;
}

static void impact_watch_start_cpu(void *unused)
{
	struct impact_watch_cpu *w = this_cpu_ptr(&impact_watch);

	hrtimer_start(&w->timer, ms_to_ktime(100), HRTIMER_MODE_REL_PINNED_HARD);
}

void impact_watch_init(struct impact_device *p)
{
	int cpu;

	if (!lockup_watch_ms)
		return;
	for_each_online_cpu(cpu) {
		struct impact_watch_cpu *w = per_cpu_ptr(&impact_watch, cpu);

		w->cpu = cpu;
		w->beat_at = w->tick_at = jiffies;
		INIT_WORK(&w->beat, impact_watch_beat);
		hrtimer_setup(&w->timer, impact_watch_timer, CLOCK_MONOTONIC,
			      HRTIMER_MODE_REL_PINNED_HARD);
	}
	WRITE_ONCE(impact_watch_dev, p);
	on_each_cpu(impact_watch_start_cpu, NULL, 1);
	impact_watch_on = true;
	pr_info("impact-drm: lock-up watch every %u ms\n", lockup_watch_ms);
}

void impact_watch_fini(void)
{
	int cpu;

	if (!impact_watch_on)
		return;
	for_each_online_cpu(cpu) {
		struct impact_watch_cpu *w = per_cpu_ptr(&impact_watch, cpu);

		hrtimer_cancel(&w->timer);
		cancel_work_sync(&w->beat);
	}
	WRITE_ONCE(impact_watch_dev, NULL);
	impact_watch_on = false;
}
