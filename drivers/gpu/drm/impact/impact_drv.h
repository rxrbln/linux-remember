/* SPDX-License-Identifier: GPL-2.0 */
/*
 * SGI IMPACT (MGRAS) DRM/KMS driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#ifndef _IMPACT_DRV_H_
#define _IMPACT_DRV_H_

#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/i2c-algo-pcf.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/version.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_encoder.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_mm.h>
#include <drm/drm_plane.h>

#include <drm/impact_drm.h>

#include "impact_regs.h"

#if IS_ENABLED(CONFIG_SGI_IP22) || IS_ENABLED(CONFIG_SGI_IP28)
#define IMPACT_GIO 1
#endif

#define DRIVER_NAME		"impact"
#define DRIVER_DESC		"SGI IMPACT (MGRAS)"
#define DRIVER_MAJOR		1
#define DRIVER_MINOR		0

/* 7.2 still has the .reset hook, drm-next replaced it with atomic_create_state */
#if LINUX_VERSION_CODE < KERNEL_VERSION(7, 3, 0)
#define IMPACT_CRTC_STATE_FUNCS	.reset = drm_atomic_helper_crtc_reset
#else
#define IMPACT_CRTC_STATE_FUNCS	.atomic_create_state = drm_atomic_helper_crtc_create_state
#endif

#define IMPACT_HW_DIDS		32	/* VC3 line table DIDs; 32..39 are overlay [I] */
#define IMPACT_CURSOR_SIZE	32
#define IMPACT_MAX_CTX		16
#define IMPACT_RSS_REGS		0x180
#define IMPACT_CMAP_ROOT	0x11	/* IRIX root (8-bit default map) bank [T] */
#define IMPACT_CMAP_CURSOR	0x1c	/* cursor colours 0xfd..0xff [T] */
#define IMPACT_CMAP_RAMP	0x1d	/* TrueColor linear ramp of mgrasBlackCmap [T] */
#define IMPACT_NUM_CIDS		3	/* rrmCIDInit: 4 records, CID 0 = the screen [S] */

enum impact_irq_flavour {
	IMPACT_IRQ_NONE,	/* vblank timer and polling */
	IMPACT_IRQ_XIO,		/* HQ4 vectors to HEART (MgrasSetHQ4IntrVectors) */
	IMPACT_IRQ_GIO,		/* GIO slot lines 0..2 (MgrasSetGioVectors) */
};

/*
 * Per-chip register data.  A feature runs on a chip only when its flag is
 * set, i.e. when the chip's offsets and sequences for it are known; 0 marks
 * an offset not known for the chip.
 */
struct impact_chip {
	const char *name;
	u8 hq;
	u32 status, fifostatus, giostatus, dmabusy, flags, flags_clr;
	u32 cfifo, cfifop;
	u32 cfifo_vendor;	/* IRIX user command port, 0: none */
	u32 fifo_reg[6], fifo_val[6];
	u32 cnt_mask, cfifo_max;
	u32 xmap, vc3, rss, dac_index, dac_data;
	u32 dispen;		/* fbdev IMP_DAC_DISPEN: 3 display on, 1 off [fbdev] */
	u32 monitor_id;		/* byte, monitor ID in bits 7:4 (MgrasGatherInfo +0x29) */
	u32 hq_cfg0, hq_cfg1;	/* HQ config and its companion (MgrasReset writes) */
	u8 pools;		/* tables the fbdev init resets */
	u32 tbl_end;		/* GIO translation-table end word register, 0: none */
	bool kp_484;		/* kernel-port 484A/484B words */
	bool xio;		/* XIO widget: HEART flow-control words, IP30 board names */
	bool dcb_halved;	/* DCB credit ((v & 0x1f) + 1) >> 1 < N, else v & 0x1f < N - 2 */
	u32 pp1_upload;		/* PP1 fill mode of the host->RSS upload (X 0.3.0) */
	bool alpha_preload;	/* 33 ALPHA writes before a host->RSS transfer */
	enum impact_irq_flavour irq;
	/* features */
	bool timing;		/* VFC timing tables, MgrasSetTiming, PROM mode table */
	bool ddc;		/* PCF8584 DDC and EDID DPMS */
	bool dids;		/* client display IDs (VC3 DID tables, XMAP buffer select) */
	bool xmap_mode;		/* XMAP DID mode writes (DID 0 screen mode) */
	bool gamma;		/* DAC gamma ramp */
	bool cmap;		/* CMAP loads */
	bool cursor;		/* VC3 cursor */
	bool ge;		/* HQ/GE microcode, GE contexts */
	/* register data of those features */
	u32 pcd, clockcfg, gamma_addr, gamma_data;
	u32 clk_pll, clk_run;	/* clockcfg around the DAC PLL change */
	u32 cmap_addr, cmap_data, cmap_status;
	u32 ddc_s0, ddc_s1;
	u32 hq_ucode, ge_ucode_data, ge_ucode_addr, ctxsw_port;
	u32 ge_readback;	/* GE verify readback, the second word 4 below */
	bool ge_rb_wait;	/* status bit 18 before each readback pair (GIO) */
	u32 cfifo_tok;		/* user port offset of 32-bit kernel command words */
	u32 intr_status, intr_ack, intr_mask, intr_disable;
	u32 r11030, r11038, r11058, r60008, r40088;	/* further HQ4 registers of GE bring-up */
};

/* One DMA translation table (selector) */
struct impact_dma_table {
	u32 *vaddr;
	dma_addr_t dma;
	u32 capacity;		/* entries allocated, power of two */
	u32 entries;		/* entries valid on the board */
	u64 owner_id;		/* BO id installed, 0: kernel or none */
	bool board_writes;	/* installed for board -> host transfers */
	u32 pool8;		/* mgrasTeardown's third word: 1 and 5 in turn (pool +8) [S, T] */
};

struct impact_bo {
	struct drm_gem_shmem_object base;	/* first: shmem frees by this pointer */
	u64 id;
	atomic64_t last_seq;
	atomic64_t write_seq;	/* IP28: last job writing it, U64_MAX while one is built */
	atomic64_t synced_seq;	/* IP28: last writing job retired and synced for the CPU */
	bool board;
	u16 x, y, width, height;
	u32 bank, did;
	struct list_head zombie;	/* freed while a DMA table still names it */
};

struct impact_job_obj {
	struct drm_gem_object *obj;
	u32 flags;		/* IMPACT_SUBMIT_BO_* */
};

struct impact_job {
	struct list_head node;
	u64 seq;
	unsigned int nr_objs;
	struct impact_job_obj objs[] __counted_by(nr_objs);
};

struct impact_swap_event {
	struct drm_pending_event base;
	struct drm_impact_event_swap event;
};

struct impact_did {
	s16 x, y;
	u16 width, height;
	u32 nr_rects;
	struct drm_impact_rect *rects;
	u32 bank;		/* bank shown, under swap_lock */
	atomic64_t gen;		/* window or bank change */
	bool swap_pending;
	u64 swap_msc;		/* retrace count to flip at */
	u64 swap_seq;		/* rendering submitted before the swap */
	bool swap_tok;		/* swap_token: 0x3700 sent, HQ status bit 10 not yet seen */
	bool swap_ref;		/* the swap holds a vblank reference of its own */
	bool swap_imm;		/* IMPACT_SWAP_IMMEDIATE: flipped once swap_seq retired */
	struct impact_swap_event *swap_event;
	u64 stack;		/* p->did_stack at the last DID_SET */
	u32 mode;		/* XMAP mode word from DID_SET, 0: did_mode */
	u32 cid;		/* clip ID the master filled in, 0: clip rectangles */
};

struct impact_mode_tables;

/* HQ registers MgrasCtxsw saves per context and restores at its switch-in (+0x20..+0x30 of the node) [S] */
struct impact_ctx_hq {
	u32 cfg0, cfg1, en, r30, r50;
};

/* a GE context (IRIX: the node's payload, MgrasCreateDDRN) */
struct impact_gectx {
	struct list_head lru;		/* board list, least recently switched in first (board+0x820) */
	u32 slot;			/* GE context slot (IRIX GL ID), 0: none (the idle context's is 0) */
	bool x;				/* X role (the 2D context, the master's GE contexts): never evicted */
	bool started;			/* switched in at least once (flag bit 30 clear) */
	struct impact_ctx_hq hq;	/* saved at switch-out; new: the idle's */
	u32 flag;			/* MgrasCtxsw record flag (payload +0x3c) */
	u32 rec[61];			/* record words 2..62 */
	void *back;			/* host backing of its slot image (payload +0x278) */
	dma_addr_t back_dma;
	size_t back_size;
	struct drm_mm_node tx;		/* selector 2 entries, translation offset start << 12 (+0x280) */
};

struct impact_ge {
	bool hq_loaded, ge_loaded;
	u32 cfg[12];		/* config_args from the .u (3D §3.5, DIR §6.5) */
	u32 ctx_count, ctx_base, ctx_size;
	unsigned long slot_mask;	/* free slots, slot 0 reserved */
	bool virt;		/* GL contexts take a slot at switch-in, evicted to host backing (ctx_virt) */
	struct impact_gectx idle;	/* slot 0 */
	struct impact_gectx x;	/* 2D context of the kernel and X (IRIX: the X server's node), slot 0: none */
	struct impact_gectx *cur;	/* in the board, NULL: a freed one still in cur_slot */
	u32 cur_slot;
	struct list_head lru;	/* the GL contexts (board+0x820) */
	/* selector 2 table of the context backings (board+0x6a8, entries board+0x6b0) */
	u32 *tx_tbl;
	dma_addr_t tx_dma;
	u32 tx_cap;
	struct drm_mm tx_mm;
	bool tx_busy;		/* an ERAM transfer was sent since the last wait */
	/* the X role's RSS registers as last written (IRIX: the X server's shadow region, 4 * reg) */
	u32 x_rss[IMPACT_RSS_REGS];
	u32 eram_free;		/* words above the context slots (3D §3.5) */
	struct drm_mm eram_mm;
	bool eram_init;
	u32 set;		/* IMPACT_UCODE_* loaded */
	bool manager_texmode;	/* MgrasPcxSwap's texmode1 list sent (board+0x658) */
	u32 *symbols;		/* .u bytes 0x2c..0x82b, IMPACT_GE_SYMBOLS words */
};

/* SYMBOL_LOCATION index of the .u word at byte offset off */
#define IMPACT_SYM(off)		(((off) - 0x2c) / 4)

#define IMPACT_ERAM_RES		8	/* resource variables per context (MgrasPrivate 0x6304) [S] */

struct impact_device {
	struct drm_device drm;
	struct device *dev;
	const struct impact_chip *chip;
	void __iomem *mmio;
	phys_addr_t mmio_phys;
	u32 cfifo;		/* user port offset in use */
	u32 num_ge, num_rss;
	u32 tram_mb;		/* MgrasGatherInfo info+0x2d: TRAM MiB per RSS [S] */
	u32 board_class;	/* Product ID, info+0x28: 0/1 Indigo2 type, 2/3 Octane [I] */
	u32 ge_rev;		/* GE revision (ge_rev=), 0: unknown */
	u32 ge_probed;		/* GE revision the GE-alive program answered at probe, 0: not run */
	bool board_irix;	/* mgrasInitBoard's reset .. InitDMA ran from the IRIX table */
	u8 monitor_id;
	bool noncoherent;	/* GIO: DMA buffers need cache maintenance */
	bool spec_unmap;	/* IP28: zap user mappings of objects the board writes */
	int gio_slot;		/* GIO slot (0 graphics, 1 expansion), -1: XIO */
	int gio_irq;		/* the slot's GIO level 1 line (gio_device irq) */
	bool rss_pio;		/* IP22: kernel RSS set-up by PIO at rss + 4 * reg */
	u32 cfifo_hw;		/* CFIFO high water written by impact_rss_init */

	struct mutex hw_lock;	/* command FIFO, DMA tables, kernel pool */
	bool hung;
	bool dma_flag_ok;
	bool dma_wr_pending;
	bool was_reset;		/* board reset by the driver: no RE sync (status bit 0) waits */
	bool board_dead;	/* reset bring-up failed: leave the board alone */
	bool fc_on;		/* HEART flow control attached for the user port */
	bool flow_active;	/* after GFX_START: the FIFO writer's CPU stays attached */
	int fc_cpu;		/* CPU the flow is attached for */
	bool xio_be;		/* xio_timeout: the bus error report is installed */
	u32 fc_credit;		/* credit count saved at detach (gfx_flow +0x1c) */
	u32 fc_st32, fc_st64;	/* user port stores since the last fc_check */
	u32 fc_kp;		/* kernel port stores since the last fc_check */
	/* fifo_lowater: MgrasFlushHQ3's sleep, woken by mgras_hq4_lowater_intr */
	wait_queue_head_t lowater_wq;
	spinlock_t lowater_lock;
	bool lowater_hit;

	struct impact_dma_table tbl[IMP_MAX_POOLS];
	void *kpool;		/* selector 0: bounce buffer for uploads */
	dma_addr_t kpool_dma;
	size_t kpool_size;
	/* cmd_dma: selector-4 command pool of GE token segments (3D §5.11) */
	u32 *ring;
	dma_addr_t ring_dma;
	u32 ring_size, ring_head;	/* bytes */
	u32 list_size;			/* command list zone after the ring, bytes */
	struct drm_mm list_mm;		/* its blocks, under hw_lock */
	bool ring_pending;		/* segments executed since the last pool barrier */
	bool ring_order;		/* a segment since the last order point before PIO words */
	atomic64_t bo_ids;

	spinlock_t fence_lock;
	u64 seq_emitted;	/* under hw_lock */
	u64 seq_written;	/* stream complete in the FIFO */
	u64 seq_retired;
	struct list_head jobs;
	struct list_head retired_jobs;
	wait_queue_head_t fence_wq;
	struct hrtimer idle_timer;
	bool alpha_primed;	/* mgrasDrawPixels' 33 ALPHA writes done since the last readback */
	ktime_t busy_since;	/* fence poll: first non-idle look, 0 idle */
	struct work_struct retire_work;
	/* freed host objects whose DMA tables come off the board before their pages go */
	spinlock_t zombie_lock;
	struct list_head zombies;
	struct work_struct zombie_work;
	struct work_struct idle_work;	/* the idle poll under hw_lock (idle_poll_locked) */
	struct work_struct retrace_work;	/* retrace_locked: flips under hw_lock */
	struct drm_file *pix_hold;	/* IMPACT_SUBMIT_HOLD: this file keeps the board */
	struct impact_own_vbl *own_vbl;	/* vblank_own_timer: the driver's vblank timer */
	/* swap_token: one 0x3700 in flight (MgrasSchedSwapBuf psema board+0x770), under swap_lock */
	bool swap_tok_busy;
	u32 swap_tok_did;
	unsigned long swap_vref;	/* bit 0: the token path's lasting vblank reference */
	struct delayed_work swap_tok_work;	/* mgras_finishtimeout stand-in */

	struct drm_plane primary;
	struct drm_plane cursor;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	u16 width, height;	/* current scanout size */
	u8 vc3_ctl;
	bool retrace_irq;	/* retrace interrupt wanted (vblank enabled), OR-ed into vc3_ctl */
	bool blanked;
	bool gamma_set;		/* DAC gamma changed from the PROM's */
	bool edid_dpms;
	atomic_t flip_bank;	/* board scanout bank for the next retrace, -1 none */
	u32 drb_draw;		/* RSS DRBPOINTERS for 2D drawing */
	struct impact_mode_tables *mode_tables;
	u32 cursor_image[IMPACT_CURSOR_SIZE * IMPACT_CURSOR_SIZE / 16];

	struct i2c_adapter ddc;
	struct i2c_algo_pcf_data pcf;
	bool ddc_registered;

	struct impact_ge ge;
	struct mutex tex_lock;
	struct drm_mm tex_mm;		/* board texture memory */
	struct list_head tex_deferred;	/* freed ranges still read by submissions */
	u32 tex_mem;
	spinlock_t swap_lock;	/* DID state against the retrace */
	wait_queue_head_t swap_wq;
	struct impact_did did[IMPACT_HW_DIDS];
	u32 num_dids;		/* client display IDs 1..num_dids */
	bool did_tables;	/* kernel layout of the VC3 DID tables */
	u32 did_mode;		/* default XMAP mode word of client DIDs */
	u32 did0_mode;		/* XMAP mode word written for DID 0, 0: the PROM's */
	u32 did0_probe;		/* did0_mode at probe, restored on unload */
	u16 cursor_ctl;		/* VC3 reg 0x1d as last written */
	u32 widget_ctrl;	/* Octane: widget control word (+0x20) before any reset */
	u32 dib_topscan;	/* XMAP DIB index 4 of the mode */
	bool cmap;		/* CMAP writes enabled (cmap=1) */
	u64 did_stack;		/* DID_SET count, stacking order of overlaps */
	u16 did_frame[2];	/* DID frame tables (VC3 reg 4/5) */
	u16 did_heap[3];	/* table-0 line list halves */
	u16 did_lines;
	u8 did_half;		/* half the display references */
	u32 did_moded;		/* DIDs with the GL window mode word */

	int irq[4];		/* HEART vectors: general, low water, retrace, error */
	struct impact_irq_rate {
		unsigned long window;
		u32 count;
		u64 total;
	} irq_rate[4];		/* storm guard per line */
	u32 irq_vec[4];		/* their HEART interrupt numbers */
	atomic_t hq_seen;	/* HQ status bits the irq=1 handler took (context switch waits) */
	bool irq_ok;
};

struct impact_eram {
	struct drm_mm_node node;
};

/* window state of a pane loaded into a GE context: DID and generation, or pbuffer object */
struct impact_pane_key {
	u32 did;
	s64 gen;
	u64 bo;
};

struct impact_ctx {
	struct impact_gectx ge;
	struct drm_gem_object *bound;		/* drawn object */
	struct drm_gem_object *bound_read;	/* read object, NULL: the drawn one */
	struct impact_pane_key win[2];		/* draw, read pane loaded */
	u32 win_sent[18];			/* its register list values and 0xe43c words */
	bool win_sent_ok;
	struct impact_eram eram[IMPACT_ERAM_RES];
};

struct impact_file {
	struct mutex lock;		/* contexts and their bindings: lookup to last use */
	struct xarray ctxs;
	struct list_head tex;		/* texture memory ranges, under tex_lock */
	struct xarray lists;		/* command lists (impact_list.c) */
	atomic64_t last_seq;		/* last submission of this file */
};

static inline struct impact_device *to_impact(struct drm_device *drm)
{
	return container_of(drm, struct impact_device, drm);
}

static inline struct impact_bo *to_impact_bo(struct drm_gem_object *obj)
{
	return container_of(obj, struct impact_bo, base.base);
}

/* impact_mtrace.c: MMIO access ring (mmio_trace=N) */
extern bool impact_mt_on;
void impact_mtrace_rec(char op, u8 size, u32 off, u64 val);
void impact_mtrace_mark(const char *s);
void impact_mtrace_quiet(bool on);
void impact_mtrace_sum(const char *kind, u8 size, u32 off, u64 n);
void impact_mtrace_start(void);
void impact_mtrace_stop(void);
void impact_mtrace_init(void);
void impact_mtrace_fini(void);
void impact_mtrace_tail(unsigned int n);
void impact_watch_init(struct impact_device *p);
void impact_watch_fini(void);

void impact_flow_own(struct impact_device *p);

/* command FIFO, DMA tables and kernel pool; FIFO stores follow the flow control (impact_fifo.c) */
void impact_board_lock(struct impact_device *p, struct drm_file *file);
void impact_hold_release(struct impact_device *p, struct drm_file *file);

/* hw_lock; waits while another file holds the board (IMPACT_SUBMIT_HOLD) */
static inline void impact_hw_lock(struct impact_device *p)
{
	impact_board_lock(p, NULL);
}

static inline void impact_hw_unlock(struct impact_device *p)
{
	mutex_unlock(&p->hw_lock);
}

/*
 * Per-CPU breadcrumb: the last board access (r = read issued, R = read done,
 * W = write) and the driver entry point, plain stores the lock-up watch
 * prints for a stalled CPU
 */
#define IMPACT_BC_CPUS	4
struct impact_bc {
	u32 off;
	char op;
	u8 size;
	const char *where;
	struct task_struct *task;	/* the task of the last access (where can be stale after a migration) */
};
extern struct impact_bc impact_bc[IMPACT_BC_CPUS];
#define IMP_BC(o, sz, a) do { \
	struct impact_bc *__b = &impact_bc[raw_smp_processor_id() & (IMPACT_BC_CPUS - 1)]; \
	WRITE_ONCE(__b->off, (a)); WRITE_ONCE(__b->size, (sz)); WRITE_ONCE(__b->op, (o)); \
	WRITE_ONCE(__b->task, current); \
} while (0)
/* entry point name; returns the previous one for nested contexts (interrupts) */
static inline const char *impact_bc_enter(const char *s)
{
	struct impact_bc *b = &impact_bc[raw_smp_processor_id() & (IMPACT_BC_CPUS - 1)];
	const char *prev = READ_ONCE(b->where);

	WRITE_ONCE(b->where, s);
	return prev;
}

static inline void impact_bc_leave(const char *prev)
{
	WRITE_ONCE(impact_bc[raw_smp_processor_id() & (IMPACT_BC_CPUS - 1)].where, prev);
}

#define IMP_MT(op, size, off, v) \
	do { IMP_BC(op, size, off); \
	     if (unlikely(READ_ONCE(impact_mt_on))) impact_mtrace_rec(op, size, off, v); } while (0)
extern bool impact_mt_live;
void impact_mtrace_pre(u8 size, u32 off);
#define IMP_MT_PRE(size, off) \
	do { IMP_BC('r', size, off); \
	     if (unlikely(READ_ONCE(impact_mt_live))) impact_mtrace_pre(size, off); } while (0)

/* MMIO: the status registers only answer full-width reads (T2 fbdev fix) */
static inline u32 imp_rd32(struct impact_device *p, u32 off)
{
	u32 v;

	IMP_MT_PRE(4, off);
	v = __raw_readl(p->mmio + off);

	barrier();
	IMP_MT('R', 4, off, v);
	return v;
}

/* 0x20200 bits of a board->host DMA in flight, IRIX's wait after the trigger (mgrasReadPixels +0x65c [S]) */
#define IMPACT_READ_DMA_BUSY	0x162f
/* HQ4 DMA idle: IRIX kernel read-DMA wait 0x1eff (covers 0x162f) [S]; HQ3: the fbdev 0x1f */
#define IMPACT_DMA_IDLE_MASK(p)	((p)->chip->xio ? 0x1eff : 0x1f)

/* reads outside the MMIO trace (the fence poll timer would fill the ring) */
static inline u32 imp_rd32_untraced(struct impact_device *p, u32 off)
{
	u32 v;

	IMP_BC('r', 4, off);
	v = __raw_readl(p->mmio + off);

	barrier();
	IMP_BC('R', 4, off);
	return v;
}

static inline u8 imp_rd8(struct impact_device *p, u32 off)
{
	u8 v;

	IMP_MT_PRE(1, off);
	v = __raw_readb(p->mmio + off);

	IMP_MT('R', 1, off, v);
	return v;
}

static inline u16 imp_rd16(struct impact_device *p, u32 off)
{
	u16 v;

	IMP_MT_PRE(2, off);
	v = __raw_readw(p->mmio + off);

	barrier();
	IMP_MT('R', 2, off, v);
	return v;
}

static inline void imp_wr32(struct impact_device *p, u32 off, u32 v)
{
	IMP_MT('W', 4, off, v);
	__raw_writel(v, p->mmio + off);
}

static inline void imp_wr16(struct impact_device *p, u32 off, u16 v)
{
	IMP_MT('W', 2, off, v);
	__raw_writew(v, p->mmio + off);
}

static inline void imp_wr8(struct impact_device *p, u32 off, u8 v)
{
	IMP_MT('W', 1, off, v);
	__raw_writeb(v, p->mmio + off);
}

/* one 64-bit store also on 32-bit kernels (MIPS __raw_writeq: sd), as the IRIX IP22 kernel does */
static inline void imp_wr64(struct impact_device *p, u32 off, u64 v)
{
	IMP_MT('W', 8, off, v);
	__raw_writeq(v, p->mmio + off);
}

/* impact_fifo.c */
int impact_wait_reg(struct impact_device *p, u32 off, u32 mask, u32 want, const char *what);
int impact_wait_fifo_sleep(struct impact_device *p, u32 slots);
bool impact_fifo_lowater_irq(struct impact_device *p);
int impact_wait_fifo(struct impact_device *p, u32 slots);
int impact_wait_fifo_empty(struct impact_device *p);
int impact_wait_read_done(struct impact_device *p);
int impact_wait_dma_done(struct impact_device *p);
int impact_wait_dma_ready(struct impact_device *p);
int impact_wait_read_dma(struct impact_device *p);
int impact_wait_idle(struct impact_device *p);
bool impact_is_idle(struct impact_device *p);
int impact_dcb_wait(struct impact_device *p, u32 limit);
int impact_fifo_write(struct impact_device *p, const u64 *w, u32 n);
void impact_fifo_cmd(struct impact_device *p, u64 w);
void impact_fifo_pair(struct impact_device *p, u64 w);
void impact_fifo_w32(struct impact_device *p, u32 lo, u32 v);
void impact_fifo_tok(struct impact_device *p, u32 v);
int impact_fifo_batch(struct impact_device *p, const u32 *w, u32 n);
void impact_kport_cmd(struct impact_device *p, u64 w);
void impact_kport_w32(struct impact_device *p, u32 lo, u32 v);
void impact_hw_fault(struct impact_device *p, const char *what);
int impact_fence_init(struct impact_device *p);
void impact_fence_fini(struct impact_device *p);
u64 impact_fence_emit(struct impact_device *p, struct impact_job *job);
bool impact_seq_retired(struct impact_device *p, u64 seq);
int impact_fence_wait(struct impact_device *p, u64 seq, s64 timeout_ns, bool nowait);
int impact_ioctl_wait(struct drm_device *drm, void *data, struct drm_file *file);

/* impact_dma.c */
int impact_dma_init(struct impact_device *p);
int impact_dma_restart(struct impact_device *p);
void impact_dma_reset_irix(struct impact_device *p);
void impact_dma_forget(struct impact_device *p);
int impact_kpool_install(struct impact_device *p);
/* longest segment payload: 1024 words with the 2-word header in one 4 KiB pool page */
#define IMPACT_SEG_MAX		1022
extern unsigned int impact_cmd_dma_min;
extern bool impact_cmd_dma;
int impact_ring_attach(struct impact_device *p);
int impact_ring_sync(struct impact_device *p);
int impact_ring_exec(struct impact_device *p, const u32 *w, u32 n);
void impact_ring_flush(struct impact_device *p, u32 off, u32 bytes);
void impact_ring_mark(struct impact_device *p, u32 words);
bool impact_packet_poolable(u32 h);
#define IMPACT_LIST_MAX_DW	(1u << 18)
int impact_list_exec(struct impact_device *p, struct impact_file *f, u32 handle);
void impact_list_file_close(struct impact_device *p, struct impact_file *f);
int impact_ioctl_list_create(struct drm_device *drm, void *data, struct drm_file *file);
int impact_ioctl_list_destroy(struct drm_device *drm, void *data, struct drm_file *file);

#define IMPACT_FS_SYNC_KINDS	16

struct impact_fifo_stats {
	u64 batches, words, full, level[4];
	u64 segs, seg_words, wraps;
	u64 sync_n[IMPACT_FS_SYNC_KINDS], sync_ns[IMPACT_FS_SYNC_KINDS];	/* stream waits per kind */
};
extern struct impact_fifo_stats impact_fs;
extern bool impact_fifo_stats_on;
void impact_dma_fini(struct impact_device *p);
void impact_dma_teardown(struct impact_device *p, u32 s);
bool impact_dma_owner_installed(struct impact_device *p, u64 id);
void impact_dma_release_owner(struct impact_device *p, u64 id);
void impact_gem_zombie_work(struct work_struct *work);
int impact_dma_install(struct impact_device *p, u32 sel, struct sg_table *sgt,
		       size_t size, u64 owner, bool board_writes);
int impact_upload_rect(struct impact_device *p, const void *src, u32 pitch,
		       u32 cpp, u32 format, int x, int y, int w, int h);
void impact_rss_init(struct impact_device *p);
void impact_vc3_cursor_reset(struct impact_device *p);
void impact_rss_set(struct impact_device *p, u32 hdr, u32 v);
void impact_dma_flag_clear(struct impact_device *p);
int impact_dma_flag_wait(struct impact_device *p);

/* impact_gem.c */
struct drm_gem_object *impact_gem_create_object(struct drm_device *drm, size_t size);
void impact_gem_module_init(void);
void impact_bo_spec_unmap(struct impact_device *p, struct drm_gem_object *obj);
bool impact_bo_is_board(struct drm_gem_object *obj);
int impact_ioctl_gem_create(struct drm_device *drm, void *data, struct drm_file *file);
int impact_ioctl_bo_window(struct drm_device *drm, void *data, struct drm_file *file);
int impact_ioctl_gem_mmap_offset(struct drm_device *drm, void *data, struct drm_file *file);
void impact_tex_init(struct impact_device *p);
void impact_tex_fini(struct impact_device *p);
void impact_tex_file_close(struct impact_device *p, struct impact_file *f);
int impact_ioctl_tex_alloc(struct drm_device *drm, void *data, struct drm_file *file);
int impact_ioctl_tex_free(struct drm_device *drm, void *data, struct drm_file *file);

/* impact_kms.c */
int impact_kms_init(struct impact_device *p);
void impact_show_bank(struct impact_device *p, u32 did, u32 bank, bool retrace);
void impact_retrace(struct impact_device *p);

/* impact_did.c */
void impact_did_init(struct impact_device *p);
u32 impact_did_count(struct impact_device *p);
void impact_did_layout(struct impact_device *p, u32 h);
int impact_did_update(struct impact_device *p);
void __impact_did_show(struct impact_device *p, u32 slots);
void impact_did_window_words(struct impact_device *p, u32 did, u32 w[15]);
void impact_null_window_words(struct impact_device *p, u32 w[15]);
void impact_pbuf_window_words(struct impact_device *p, const struct impact_bo *bo, u32 w[15]);
void impact_pane_read_words(struct impact_device *p, const struct impact_bo *bo, u32 *xywin, u32 *drb);
void impact_did_fini(struct impact_device *p);
bool impact_did_mode_valid(u32 mode);
void impact_did_screen_format(struct impact_device *p, u32 format);

/* impact_irq.c */
int impact_irq_init(struct impact_device *p);
void impact_irq_fini(struct impact_device *p);
void impact_irq_retrace_enable(struct impact_device *p, bool on);
void impact_irq_vector_words(struct impact_device *p, u32 w[5]);

/* impact_gio.c: HPC3 and GIO interrupts of Indigo2 boards */
#ifdef IMPACT_GIO
void impact_gio_vstate_wait(struct impact_device *p);
int impact_gio_irq_init(struct impact_device *p);
void impact_gio_irq_fini(struct impact_device *p);
#else
static inline void impact_gio_vstate_wait(struct impact_device *p) { }
static inline int impact_gio_irq_init(struct impact_device *p) { return 0; }
static inline void impact_gio_irq_fini(struct impact_device *p) { }
#endif

/* impact_mode.c */
int impact_mode_valid_timing(struct impact_device *p, const struct drm_display_mode *m);
int impact_mode_set(struct impact_device *p, const struct drm_display_mode *m);
void impact_mode_fini(struct impact_device *p);
void impact_prom_mode(struct impact_device *p, struct drm_display_mode *m);
void impact_vc3_write(struct impact_device *p, u8 reg, u16 data);
void __impact_vc3_write(struct impact_device *p, u8 reg, u16 data);
void impact_xmap_write(struct impact_device *p, u8 idx, u32 reg, u32 v);
void impact_vc3_load(struct impact_device *p, u16 addr, const u16 *w, u32 n);
void impact_vc3_fill(struct impact_device *p, u16 addr, u16 v, u32 n, u16 term);
u32 impact_mode_banks(struct impact_device *p);
u32 impact_mode_layout(struct impact_device *p);
u32 impact_did_screen_mode(struct impact_device *p);
u32 impact_mode_prom_drb(struct impact_device *p);
u32 impact_mode_drb_banks(struct impact_device *p, u32 banks[6]);
void impact_set_blank(struct impact_device *p, bool blank);
bool impact_mode_is_prom_state(struct impact_device *p, const struct drm_display_mode *m);
void impact_mode_restore(struct impact_device *p);
int impact_mode_boot_timing(struct impact_device *p);
void impact_fw_restore(struct impact_device *p);
struct drm_color_lut;
void impact_set_gamma(struct impact_device *p, const struct drm_color_lut *lut, u32 n);
void impact_cmap_write(struct impact_device *p, u32 addr, const u32 *rgb, u32 n);
void impact_cmap_init(struct impact_device *p);
void impact_cmap_palette(struct impact_device *p, const struct drm_color_lut *lut, u32 n);
int impact_ioctl_cmap_load(struct drm_device *drm, void *data, struct drm_file *file);

/* impact_ddc.c */
int impact_ddc_init(struct impact_device *p);
void impact_ddc_fini(struct impact_device *p);
const struct drm_edid *impact_ddc_read_edid(struct impact_device *p);

/* impact_submit.c */
int impact_ioctl_submit(struct drm_device *drm, void *data, struct drm_file *file);
int impact_ioctl_did_set(struct drm_device *drm, void *data, struct drm_file *file);
int impact_ioctl_ctx_bind(struct drm_device *drm, void *data, struct drm_file *file);
int impact_ioctl_swap(struct drm_device *drm, void *data, struct drm_file *file);
void impact_swap_retrace(struct impact_device *p, u64 msc, ktime_t now);
void impact_swap_immediate(struct impact_device *p);

/* impact_reset.c: Octane board reset and raster back end (ge_reset=1) */
extern bool impact_ge_reset;
void impact_widget_save(struct impact_device *p);
void impact_dcb_ctrl(struct impact_device *p);
int impact_xbow_reset_link(struct impact_device *p);
int impact_board_reset(struct impact_device *p);
int impact_xbow_reset_fallback(struct impact_device *p);
int impact_board_init_irix(struct impact_device *p);
void impact_gather_info(struct impact_device *p);
u64 impact_heart_rd(u32 off);
void impact_heart_wr(u32 off, u64 v);
u64 impact_fc_addr(struct impact_device *p);
void impact_fc_attach(struct impact_device *p, int cpu);
void impact_fc_detach(struct impact_device *p);
void impact_fc_check(struct impact_device *p);
void impact_fc_report(struct impact_device *p);
void impact_xio_setup(struct impact_device *p);
u64 impact_xio_err_type(struct impact_device *p);
void impact_fc_resync(struct impact_device *p);
void impact_flow_handover(struct impact_device *p, int cpu);
extern bool impact_swap_token;
extern bool impact_ctx_free_idle;
void impact_swap_token_done(struct impact_device *p);
void impact_swap_token_init(struct impact_device *p);
int impact_raster_init(struct impact_device *p, bool board);

/* impact_ge.c */
void impact_hq_init(struct impact_device *p, u32 num_ge);
int impact_init_rss_send(struct impact_device *p);
int impact_ge_init(struct impact_device *p);
void impact_ge_fini(struct impact_device *p);
int impact_ioctl_ctx_create(struct drm_device *drm, void *data, struct drm_file *file);
int impact_ioctl_ctx_destroy(struct drm_device *drm, void *data, struct drm_file *file);
int impact_ge_switch(struct impact_device *p, struct impact_gectx *in);
void impact_ge_xshadow(struct impact_device *p, u64 w);
bool impact_ge_in_x(struct impact_device *p);
int impact_ge_fence(struct impact_device *p);
void impact_ge_fence_clear(struct impact_device *p);
int impact_ge_fence_wait(struct impact_device *p);
int impact_ge_answer(struct impact_device *p, u32 *v);
void impact_ge_record_window(struct impact_device *p, struct impact_gectx *c, const u32 win[15], const u32 back[2]);
int impact_ge_screenres(struct impact_device *p);
int impact_ge_x_ctx(struct impact_device *p);
void impact_ge_x_slot(struct impact_device *p);
bool impact_ge_is_current(struct impact_device *p, struct impact_gectx *c);
void impact_ge_flow_release(struct impact_device *p);
void impact_irq_hold(struct impact_device *p, bool all, bool hold);
void impact_hw_recover(struct impact_device *p);
void impact_vc3_dctl_write(struct impact_device *p);
int impact_ge_manager_texmode(struct impact_device *p);
void impact_ge_file_close(struct impact_device *p, struct impact_file *f);
int impact_ioctl_eram_alloc(struct drm_device *drm, void *data, struct drm_file *file);
int impact_ioctl_eram_free(struct drm_device *drm, void *data, struct drm_file *file);

extern bool impact_modeset;
struct drm_connector;
int impact_mode_presets(struct impact_device *p, struct drm_connector *connector);
int impact_mode_preset(struct impact_device *p, int w, int h, struct drm_display_mode *m);
void impact_mode_max_size(struct impact_device *p, u32 *w, u32 *h);

extern bool impact_probe_trace;
void impact_trace(struct impact_device *p, const char *s, bool regs);

#endif /* _IMPACT_DRV_H_ */
