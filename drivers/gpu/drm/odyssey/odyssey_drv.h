/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * SGI VPro (Odyssey) DRM driver
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Register offsets, values and sequences are from the IRIX 6.5.22 traces
 * in /home/ai/src/sgi/docs/octane-odyssey-*.md; grades: T traced in the
 * emulator, S static disassembly, I inference, M emulator model.
 * MS = modesetting reference, DDC = DDC reference, 3D = 3D command
 * reference, X = X command reference, MEM = memory reference.
 */
#ifndef ODYSSEY_DRV_H
#define ODYSSEY_DRV_H

#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/idr.h>
#include <linux/io.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_encoder.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_mm.h>
#include <drm/drm_plane.h>

#include <drm/odyssey_drm.h>

#include "odyssey_vtg.h"

#define DRIVER_NAME	"odyssey-drm"
#define DRIVER_DESC	"SGI VPro (Odyssey)"

/* IP30 widget window (arch/mips/sgi-ip30/ip30-xtalk.c IP30_SWIN_BASE) */
#define IP30_SWIN_BASE(w)	(0x10000000ul | ((unsigned long)(w) << 24))
#define ODSY_MAP_SIZE		0x401000	/* odsy_attach mapping (3D §1, S/T) */
#define IP30_HEART_BASE		0x0ff00000ul	/* asm/sgi/heart.h HEART_XKPHYS_BASE */
#define IP30_HEART_SIZE		0x10040

/* widget registers (3D §1, MEM §1-3, reset-flow analysis) */
#define ODSY_WID_ID		0x000004	/* rev 31..28, part 27..12 */
#define ODSY_WID_STATUS		0x00000c
#define ODSY_WID_CONTROL	0x000024
#define ODSY_INTDEST_UPPER	0x000034	/* error interrupt: vector 31..24, target 19..16 */
#define ODSY_INTDEST_LOWER	0x00003c	/* its Xtalk address, low 32 bits */
#define ODSY_WID_ERR_CMD	0x000044
#define ODSY_INT_5C		0x00005c
#define ODSY_INT1_DEST		0x001044	/* flag/DMA/retrace/Ssync: target 28..25 */
#define ODSY_INT1_ADDR		0x00104c
#define ODSY_INT1_VECTORS	0x001054	/* Ssync, retrace, DMA, flag bytes */
#define ODSY_INT_105C		0x00105c
#define ODSY_FLAGS_EN		0x001004	/* written by odsyReset (T) */
#define ODSY_FLAGS		0x001014	/* raw flags (S: DMA_DONE_FLAG 0x800 ...) */
#define ODSY_FLAGS_CLR		0x00101c
#define ODSY_FLAGS_MASK		0x001034
#define ODSY_FLAGS_DIS		0x00103c
#define ODSY_STATUS0		0x001064	/* odysseyfb: bit 17 command FIFO low water */
#define  ODSY_STATUS0_CFIFO_LW	0x00020000
#define ODSY_STRAP		0x00106c
#define  ODSY_STRAP_MEM(v)	(((v) >> 30) & 3)	/* 0 32, 1 64, 2 128, 3 32 MiB (VAR §1) */
#define  ODSY_STRAP_BANKS4	BIT(29)			/* 4 SDRAM banks, else 2 (VAR §1, S) */
#define  ODSY_STRAP_CAS2	BIT(28)			/* CAS latency 2, else 3 (VAR §1, S) */
#define  ODSY_STRAP_REV(v)	(((v) >> 24) & 0xf)	/* PLL / DDC selection (S) */
#define  ODSY_STRAP_BUSY(v)	(((v) >> 7) & 0x1ff)	/* polled 0 before +0x1084 (S) */
#define  ODSY_STRAP_LEVEL(v)	((v) & 0x7f)		/* FIFO level (S+T, I: display) */
#define ODSY_FC_ATTACH		0x001074	/* 0x8180c8 (T) */
#define ODSY_FC_DETACH		0x00107c	/* 1 before detach, 0 after attach (T) */
#define ODSY_PULSE		0x001084
#define ODSY_SWAP_TOGGLE	0x0010b4	/* per slot (MEM §2.2, S/M) */
#define ODSY_SWAP_GROUP_MASK	0x0010bc	/* per swap slot, swap groups (not an IRQ enable) */
#define ODSY_SWAP_SET		0x0010c4
#define ODSY_SWAP_CLR		0x0010cc
#define ODSY_SWAP_STATE		0x0010d4
#define ODSY_CTXSAVE_HI		0x004004
#define ODSY_CTXSAVE_LO		0x00400c
#define ODSY_HWR_HI		0x004034	/* host write region (GFX_START, T) */
#define ODSY_HWR_LO		0x00403c
#define ODSY_USER_PORT		0x100000
#define ODSY_KERNEL_PORT	0x110000
#define ODSY_CTX_PORT		0x118000
#define ODSY_CFIFO_ID		0x201594	/* 0x003d0046 checked by odsyInitCfifo (T) */
#define ODSY_DBE_PORT		0x400000
#define ODSY_DBE_RD(reg)	(0x220000 + (reg) * 8 + 4)	/* low word (MS §2) */
#define ODSY_DBE_RDHI(reg)	(0x220000 + (reg) * 8)

/* HEART flow control (3D §4; names from asm/sgi/heart.h, I; values T) */
#define HEART_FC_MODE		0x40
#define HEART_STATUS		0x80
#define HEART_FC_TIMER_LIMIT	0x48
#define HEART_FC0_ADDR		0x50
#define HEART_FC0_CR_CNT	0x60
#define HEART_CLR_ISR		0x10028

/* DBE registers (MS §2, §4; MEM §2.1; X ref) */
#define DBE_LINESEQ		0x2000
#define DBE_FRAMETAB		0x2400
#define DBE_VTG_CONTROL		0x2481
#define DBE_VTG_INIT		0x2482
#define DBE_VTG_CHANEN		0x2483
#define DBE_CURSOR_ENABLE	0x2581
#define DBE_DP_CNTRL		0x2600
#define DBE_SM_CNTRL		0x2680
#define DBE_DAC_CNTRL		0x26c0
#define DBE_CONTROL		0x2700
#define DBE_I2C1		0x2740	/* board bus: PLL, option board */
#define DBE_I2C0		0x2780	/* monitor DDC */
#define DBE_GENLOCK		0x27c0
#define DBE_27CC		0x27cc
#define DBE_OVL_BASE		0x2800
#define DBE_MAIN_BASE		0x2801
#define DBE_WIDTH		0x2802
#define DBE_HEIGHT		0x2803
#define DBE_INTERLACE		0x2804
#define DBE_2805		0x2805
#define DBE_2806		0x2806
#define DBE_PITCH		0x2807
#define DBE_DEPTH		0x2809
#define DBE_2929		0x2929
#define DBE_DCB_CLOCK		0x2b00

#define DBE_HDR(op, reg, n)	((u32)(op) << 28 | (u32)(reg) << 14 | (n))

/* command words (3D §2, §5, §6) */
#define CMD_COUNT(h)		((((h) >> 10) & 0xf) == 15 ? 16 : (((h) >> 10) & 0xf))
#define CMD_REG(h)		((h) & 0x3ff)
#define CMD_ATTR		0x8000
#define CMD_UNIT_SEL		0x00010658	/* 1 word: 0x120000 before DMA (T) */
#define CMD_DMA_ADDR		0x00000e01	/* pack(P >> 24), pack(P), 0 (T) */
#define CMD_TOKEN		0x00010a5a	/* slot, token (T) */
#define CMD_BEGIN		0x00014400
#define CMD_END			0x00014001
#define CMD_FAST_CLEAR		0x8f80a92f	/* in Begin 0x0a: RGBA, x0 y0 z, x1 y1 z (3D 9) */
#define CMD_RESTART		0x00010850	/* (hw id << 12) | mode, 0 (MEM §4.2, T) */
#define CMD_SELECT		0x00010424	/* buffer write enables (MEM §2a.1) */
#define CMD_DRAW_BASE		0x00000608	/* draw base | (A shown) << 31 */
#define CMD_READ_BASE		0x00000609	/* read base | (A shown) << 31 */
#define ODSY_HWCTX_MAX		0x7e	/* CreateDDRN ids 0..0x7e (S), 0x7f SaveHwShadow */

#define DBE_DPY_MODE(d)		(0x2900 + (d))	/* per-DID display mode (MEM §2a.3) */
/* TrueColor display modes, LUT 0x1a00 = gamma ramp (variants §5f, T) */
#define ODSY_DPY_MODE_TC	0x5215a6	/* 8888: root, single, 8-byte double */
#define ODSY_DPY_MODE_TC_DB16	0x9655a6	/* 8888 double of the 16-byte layout */
#define ODSY_DPY_MODE_RGBA4	0x4b59a6	/* 4444 double + depth, both layouts */
#define ODSY_NDID		32	/* DIDs that are swap slots */
#define ODSY_ROOT_DID		0x0a	/* the TrueColor root and X's windows (T) */
#define ODSY_OVL_DID		32	/* first overlay DID, X's overlay visual (T) */
#define ODSY_PBUF_DID		1	/* SetReservedID (pbuffer, T); 32..39 overlay */
#define ODSY_MAX_RECTS		4096	/* clip rectangles per window / paint */

#define ODSY_DESC_SIZE		0x80
/*
 * Descriptor split (variants reference §4a, T): bands of whole rows,
 * at most ODSY_BAND_BYTES / host pitch rows (144 at 1 KiB, 72 at 2 KiB),
 * up to 10 page entries (unaligned buffers); column strips 64 pixels wide on
 * Buzz A, 128 on Buzz B (odsyDMAOps, board+0x118).
 */
#define ODSY_DESC_PAGES		10	/* page entries per band, traced maximum; room for 11 */
#define ODSY_BAND_BYTES		(9 * 16384)
#define ODSY_SPAN_MAX		0x4000	/* 16 KiB alenlist chunks (S) */
#define ODSY_HWR_SIZE		0x10000	/* 64 KiB aligned region (3D §5) */
#define ODSY_SLOT_KERNEL	2	/* DMA completion slot (T) */
#define ODSY_SLOT_USER		3	/* our fences of user port work */
#define ODSY_MAX_SUBMIT_DW	(1u << 20)

#define ODSY_UNIT		16	/* bytes per board address unit (MEM §1.1) */
#define ODSY_FB_BASE_UNIT	0x2000	/* ConfigFb main base (MEM §1.2) */
#define ODSY_SWAP_SLOT		ODSY_ROOT_DID	/* KMS flips toggle the root's DID (I) */
#define ODSY_GAMMA_SIZE		4096	/* 12-bit channel values of the 0x1a00 ramp */
#define ODSY_FLAGS_FATAL	0x39f02587	/* odsyFlagInterrupt teardown mask (T) */
#define ODSY_FLAGS_ENABLE	0x79e4259e	/* +0x1034 at init (T) */

enum { ODSY_IRQ_ERROR, ODSY_IRQ_FLAG, ODSY_IRQ_DMA, ODSY_IRQ_RETRACE, ODSY_IRQ_SSYNC, ODSY_NIRQ };

enum odsy_port {
	ODSY_PORT_KERNEL,
	ODSY_PORT_USER,
	ODSY_NPORTS,
};

struct odsy_device;

struct odsy_i2c {
	struct i2c_adapter adap;
	struct odsy_device *odsy;
	u32 reg;			/* DBE control register */
	u32 shadow;			/* CPU shadow of the control word */
	bool ddc;			/* port 0: 0x2700 probe value around transfers */
	bool recovered;			/* 9-pulse SCL recovery done */
};

/* a pending kernel port DMA: freed when its token passed */
struct odsy_dma_op {
	struct list_head node;
	u64 seq;
	void *desc;
	dma_addr_t desc_bus;
	size_t desc_size;
	u32 *w;				/* kernel port words */
	u32 nw;
	struct drm_gem_object *host;	/* reference held */
	struct drm_gem_object *board;
};

struct odsy_ctx {
	u32 id;
	u32 hwid;			/* id of the 0x10850 restart word */
	u32 *restore;			/* last restore stream */
	u32 restore_ndw;
};

struct odsy_bo {
	struct drm_gem_object base;
	struct drm_mm_node node;	/* board memory, 512-byte extents */
	u32 type;
	u32 width, height, cpp;
	u32 board_base;			/* 16-byte units */
	u32 pitch16;
	int screen;			/* 0 none, 1 front (buffer A), 2 back (B) */
	u64 last_use[ODSY_NPORTS];	/* fences that reference the object */
	struct odsy_window *win;	/* domain WINDOW */
};

struct odsy_swap;

/* a GL window of the main layer (MEM §2a): DID = swap slot, parity p */
struct odsy_window {
	struct list_head node;		/* odsy->windows, under submit_lock */
	struct list_head dead;		/* odsy->windows_dead after the GEM free */
	int did;			/* ODSY_ROOT_DID for single-buffered windows */
	u32 flags;			/* ODYSSEY_WINDOW_* */
	s32 x, y;
	u32 width, height;
	struct drm_odyssey_rect *clips;	/* visible part, screen coordinates */
	u32 nclips;
	bool clip_set;			/* a WINDOW_UPDATE came: else the window rectangle */
	u32 serial;			/* changes with origin, size, clips */
	u32 parity;			/* 1: B shown (pairs exchanged) */
	struct odsy_swap *swap;		/* oldest pending, under flip_lock */
	struct list_head queue;		/* pending swaps in request order (odsy_swap.wnode) */
	u32 nqueued;
	/* SUBMIT_FLAG_FRAME_END (under flip_lock): its client, frames no swap took yet */
	struct drm_file *fe_file;
	u32 fe_pending;
};

/* allocated on its own: drm_read() and drm_event_cancel_free() kfree it */
struct odsy_swap_event {
	struct drm_pending_event base;
	struct drm_odyssey_event_swap event;
};

struct odsy_swap {
	struct list_head node;
	struct list_head wnode;		/* odsy_window.queue */
	struct odsy_swap_event *ev;	/* NULL once sent */
	struct drm_file *file;		/* submitter, NULL after its close */
	struct odsy_bo *bo;		/* reference held */
	u64 seq;			/* user port token before the toggle */
	u64 target_msc;
	bool immediate;			/* ODYSSEY_SWAP_IMMEDIATE: +0x10c4 / +0x10cc, no retrace */
	u32 expect;			/* +0x10d4 bit after the toggle */
	u32 waited;			/* vblanks since the toggle */
	bool toggled;
	bool wait_fe;			/* until fe_file's frame-end batch (its seq) */
	ktime_t t_toggle;		/* stats: time of the toggle */
	ktime_t t_queue;		/* stats: time of the swap ioctl */
};

struct odsy_file {
	struct idr ctx_idr;
	u32 nctx;
	struct mutex lock;
};

/* debugfs odyssey_stats counters */
enum odsy_stat {
	ODSY_ST_SUBMIT, ODSY_ST_SUBMIT_DW, ODSY_ST_SELECT, ODSY_ST_SELECT_WAIT,
	ODSY_ST_SELECT_WAIT_NS, ODSY_ST_FENCE_WAIT, ODSY_ST_FENCE_WAIT_NS,
	ODSY_ST_XFER_TO_BOARD, ODSY_ST_XFER_TO_HOST, ODSY_ST_XFER_BYTES, ODSY_ST_UPORT_XCPU,
	/* fc_sample: HEART FC0 credits before user port chunks (3D §12j) */
	ODSY_ST_FC_SAMPLES, ODSY_ST_FC_CR_SUM, ODSY_ST_FC_CR_LT69, ODSY_ST_FC_CR_LT128,
	ODSY_ST_FC_CR_LT256, ODSY_ST_FC_CR_FULL, ODSY_ST_FC_CR_OVER, ODSY_ST_FC_CR_OUT,
	ODSY_ST_FC_HIWATER, ODSY_ST_FC_STALL,
	/* window swaps: time from the +0x10b4 toggle to the +0x10d4 change */
	ODSY_ST_SWAPS, ODSY_ST_SWAP_US, ODSY_ST_SWAP_LT1MS, ODSY_ST_SWAP_LT5MS, ODSY_ST_SWAP_LT17MS,
	ODSY_ST_SWAP_FORCED,
	/* swap ioctl to toggle (the window's batches done), submissions held by a pending swap */
	ODSY_ST_SWAP_QUEUE_US, ODSY_ST_WIN_WAITS, ODSY_ST_WIN_WAIT_US,
	/* frame ends: matched by a swap after them, before them, dropped */
	ODSY_ST_FE_AFTER, ODSY_ST_FE_BEFORE, ODSY_ST_FE_DROPPED,
	/* immediate swaps, those whose +0x10d4 bit followed the +0x10c4/+0x10cc write at once */
	ODSY_ST_SWAP_IMM, ODSY_ST_SWAP_IMM_AT_ONCE,
	ODSY_ST_N
};

struct odsy_device {
	struct drm_device drm;
	atomic64_t stats[ODSY_ST_N];
	struct platform_device *pdev;
	int widget;
	void __iomem *mmio;
	void __iomem *uport;		/* user command port mapping */
	void __iomem *heart;

	u32 widget_id;
	u32 strap;
	u32 rev;			/* strap 27..24 */
	u32 buzz_major, buzz_minor;	/* widget ID 31..28: A 0 / B 1, minor (VAR §1) */
	u64 mem_bytes;
	bool ucode;			/* our GFX_INITIALIZE ran */
	struct odsy_trace *trace;	/* NULL: off */
	u32 trace_ctx;			/* submitter of the stores being made */
	u64 trace_client;
	bool irq;			/* widget interrupts routed through HEART */
	bool dead;			/* fatal flag or Xtalk error: board stopped */
	bool gone;			/* removed: no board or DMA memory access */
	int virq[ODSY_NIRQ];
	u32 int34, int1044;		/* shadows for odsyDisableInterrupts */
	atomic_t retraces;
	wait_queue_head_t fence_wq;	/* fences, board stop, pixel transfer close */
	struct drm_file *pix_hold;	/* SUBMIT_FLAG_HOLD: this file's pixel transfer is open */
	u64 pix_hold_ns;		/* since */
	u32 *pix_close;			/* its end words, run when the hold is broken */
	u32 pix_close_ndw;

	struct mutex hw_lock;		/* DBE port, kernel port */
	struct mutex submit_lock;	/* user port, fences, contexts */
	bool fc;			/* client streams through the flow controlled user port */
	int fc_cpu;
	int fc_virq;			/* HEART high-water interrupt of fc_cpu's channel, 0: none */
	bool fc_stalled;		/* high water without credits back: poll low water */

	void *hwr;			/* host write region */
	dma_addr_t hwr_bus;
	u64 emitted[ODSY_NPORTS];
	/* last submissions for the hang report: port, context, fence, words */
	struct odsy_sublog {
		u64 ts, seq;
		u32 port, ctx, n, head[4], tail[4];
	} sublog[64];
	atomic_t sublog_pos;
	u64 retired[ODSY_NPORTS];
	u64 progress_ns[ODSY_NPORTS];	/* last retirement, or a fence emitted when idle */
	struct list_head dma_ops;	/* under submit_lock */
	struct list_head dma_done;	/* retired, freed by retire_work */
	struct work_struct retire_work;
	bool dma_stuck;			/* a KMS upload's token never came */
	u32 cur_ctx;			/* board context of the last submission, 0 none */

	/* staging buffer of the KMS damage upload */
	void *stage;
	dma_addr_t stage_bus;
	size_t stage_size;
	void *zero;			/* zeroed host buffer of new pool objects */
	dma_addr_t zero_bus;

	struct odsy_i2c i2c[2];
	bool compositor;

	/* display */
	struct drm_plane primary;
	struct drm_plane cursor;
	bool cursor_once;		/* control 3 instead of 1 after the first display */
	bool cursor_shown;
	u32 cursor_image[128], cursor_mask[64], cursor_color[2];	/* loaded */
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	bool keep_prom;			/* timing kept from the PROM until the first real mode set */
	bool stereo;			/* the loaded video format has two eye fields */
	bool monitor72;			/* monitor=72hz on Buzz B: built-in 1280x1024_72 console mode */
	bool configured;		/* the driver issued X's ConfigFb (configfb=1) */
	bool dpy_table;			/* X start's display mode table loaded */
	u32 prom_w, prom_h;
	u32 scan_base, scan_pitch16, scan_depth;	/* DBE 0x2801, 0x2807, 0x2809 */
	u32 cur_w, cur_h;
	bool blanked;			/* by us; the PROM leaves the display on */
	bool dac_valid;
	u32 dac;			/* DAC_Cntrl of the last timing load */
	spinlock_t flip_lock;
	/*
	 * Board register accesses outside a burst (swap toggles and state, flips)
	 * never interleave a command port burst chunk; taken before flip_lock
	 */
	spinlock_t port_lock;
	struct drm_pending_vblank_event *flip_event;
	u32 flip_expect;		/* display state expected in +0x10d4 */
	u32 flip_wait;			/* vblanks waited */
	int displayed;			/* screen buffer shown: 1 front, 2 back */

	/* GL windows: DIDs, buffer select of the last batch, swaps */
	unsigned long did_map;		/* under flip_lock */
	struct ida hwctx_ida;
	struct ida ctx_ida;		/* odsy_ctx.id, 1.. */
	struct list_head swaps;		/* under flip_lock */
	struct hrtimer swap_poll;	/* toggles/completions between retraces */
	struct list_head swaps_done;
	struct work_struct swap_work;
	wait_queue_head_t swap_wq;
	bool sel_valid;
	u32 sel_s, sel_d, sel_r;
	struct odsy_bo *sel_draw, *sel_read;	/* identity only, cleared when freed */
	bool sel_win;			/* a window clip and origin are loaded, also after
					 * the select was invalidated (transfers) */
	u32 sel_serial;
	struct list_head windows;
	struct list_head windows_dead;	/* under flip_lock */
	struct work_struct window_work;
	u32 ovl_base;			/* ConfigFb overlay entry (units), 0 unknown */
	u32 extra_code;			/* ConfigFb extra code of the reserved extras */
	u32 extra_base[ODYSSEY_SCREEN_EXTRAS];	/* entries 3..6 (units), 0 absent */
	bool clip_dirty;		/* a client batch wrote 0x10840/0x10841/0x1204b */
	bool root_db_mode;		/* the root DID holds the double-buffered mode for flips */

	/* board memory pool after the frame buffer set */
	struct drm_mm mm;
	struct mutex mm_lock;
	u64 fb_end_units;
	bool mm_ready;
	struct odsy_bo *screen[2];
};

#define to_odsy(d)	container_of(d, struct odsy_device, drm)
#define to_odsy_bo(o)	container_of(o, struct odsy_bo, base)

/* write trace (odyssey_trace.c) */
enum { ODSY_TR_USER, ODSY_TR_KERNEL, ODSY_TR_CTX, ODSY_TR_DBE, ODSY_TR_MMIO, ODSY_TR_MEM, ODSY_TR_MARK };
struct odsy_trace;
void __odsy_trace_store(struct odsy_device *odsy, int kind, u32 off, u32 size, u64 val);
void odsy_trace_mem(struct odsy_device *odsy, u64 bus, const void *p, u32 n);
int odsy_trace_mark(struct odsy_device *odsy, struct drm_file *file, u64 uptr, u32 ndw);
int odsy_trace_init(struct odsy_device *odsy);
void odsy_trace_debugfs(struct odsy_device *odsy);
void odsy_trace_fini(struct odsy_device *odsy);

static inline u32 odsy_rd(struct odsy_device *odsy, u32 off)
{
	return __raw_readl(odsy->mmio + off);
}

static inline void odsy_stat(struct odsy_device *odsy, enum odsy_stat i, s64 v)
{
	atomic64_add(v, &odsy->stats[i]);
}

static inline void odsy_trace_store(struct odsy_device *odsy, int kind, u32 off, u32 size, u64 val)
{
	if (unlikely(odsy->trace))
		__odsy_trace_store(odsy, kind, off, size, val);
}

static inline void odsy_wr(struct odsy_device *odsy, u32 off, u32 val)
{
	odsy_trace_store(odsy, ODSY_TR_MMIO, off, 4, val);
	__raw_writel(val, odsy->mmio + off);
	wmb();
}

/* odyssey_hw.c */
int odsy_hw_init(struct odsy_device *odsy);
void odsy_hw_fini(struct odsy_device *odsy);
int odsy_poll_level(struct odsy_device *odsy, u32 n);
int odsy_kport_write(struct odsy_device *odsy, const u32 *w, u32 n);
int odsy_uport_write(struct odsy_device *odsy, const u32 *w, u32 n);
int odsy_dbe_write(struct odsy_device *odsy, u32 reg, u32 val);

/* widget revision 2: Buzz A minor 2 (variants reference §5) */
static inline bool odsy_buzz_a2(const struct odsy_device *odsy)
{
	return odsy->buzz_major == 0 && odsy->buzz_minor == 2;
}
int odsy_dbe_op7(struct odsy_device *odsy, u32 reg, u32 val);
void odsy_fence_advance(struct odsy_device *odsy, enum odsy_port port, u64 seq);
void odsy_sublog_add(struct odsy_device *odsy, u32 port, u64 seq, const u32 *w, u32 n);
int odsy_dbe_stream(struct odsy_device *odsy, const u32 *w, u32 n);
u32 odsy_dbe_read(struct odsy_device *odsy, u32 reg);
int odsy_fence_emit(struct odsy_device *odsy, enum odsy_port port, u64 *seq);
int odsy_fence_room(struct odsy_device *odsy, enum odsy_port port);
int odsy_fence_wait_kernel(struct odsy_device *odsy, enum odsy_port port, u64 seq, s64 timeout_ns);
u32 odsy_slot_word(struct odsy_device *odsy, enum odsy_port port);
bool odsy_fence_passed(struct odsy_device *odsy, enum odsy_port port, u64 seq);
int odsy_fence_wait(struct odsy_device *odsy, enum odsy_port port, u64 seq, s64 timeout_ns);
int odsy_ucode_init(struct odsy_device *odsy);

/* odyssey_i2c.c */
int odsy_i2c_init(struct odsy_device *odsy);
void odsy_i2c_fini(struct odsy_device *odsy);
int odsy_pll_write(struct odsy_device *odsy, u8 addr, u8 reg, u8 val);

/* odyssey_kms.c */
int odsy_kms_init(struct odsy_device *odsy);
void odsy_retrace(struct odsy_device *odsy);

/* odyssey_cursor.c */
int odsy_cursor_init(struct odsy_device *odsy);
void odsy_load_gamma(struct odsy_device *odsy, struct drm_property_blob *blob);

/* odyssey_irq.c */
int odsy_irq_init(struct odsy_device *odsy);
void odsy_irq_fini(struct odsy_device *odsy);
void odsy_board_stop(struct odsy_device *odsy, const char *why, u32 a, u32 b);

/* odyssey_gem.c */
extern const struct drm_gem_object_funcs odsy_board_funcs;
static inline bool odsy_is_board(struct drm_gem_object *obj)
{
	return obj->funcs == &odsy_board_funcs;
}
int odsy_mm_init(struct odsy_device *odsy);
void odsy_mm_fini(struct odsy_device *odsy);
int odsy_mm_register(struct odsy_device *odsy);
int odsy_ioctl_gem_create(struct drm_device *drm, void *data, struct drm_file *file);
int odsy_ioctl_gem_info(struct drm_device *drm, void *data, struct drm_file *file);
int odsy_ioctl_gem_mmap_offset(struct drm_device *drm, void *data, struct drm_file *file);
int odsy_ioctl_screen(struct drm_device *drm, void *data, struct drm_file *file);

/* odyssey_dma.c */
struct odsy_xfer_desc {
	u32 board_base, x, y, pitch16, width, height;
	u32 fmt, dir;			/* descriptor +0x10, +0x1c */
	u32 host_pitch;
	u32 strip;			/* column strip width in pixels, 0 none */
	bool bottom_up;			/* GL rows: host row 0 is the rectangle's bottom row */
	bool fragment;			/* strip rectangles colour 1.0 and z rect_z (3D §12m) */
	u32 rect_z;
};
int odsy_dma_stage_upload(struct odsy_device *odsy, const struct odsy_xfer_desc *d,
			  dma_addr_t bus, u64 *seq);
int odsy_dma_zero(struct odsy_device *odsy, struct odsy_bo *bo);
void odsy_dma_retire(struct odsy_device *odsy);
void odsy_ximage(struct odsy_device *odsy, bool to_host, u32 *fmt, u32 *dir);
void odsy_dma_kick(struct odsy_device *odsy);
void odsy_dma_init(struct odsy_device *odsy);
void odsy_dma_fini(struct odsy_device *odsy);
int odsy_ioctl_xfer(struct drm_device *drm, void *data, struct drm_file *file);

/* odyssey_window.c */
int odsy_window_init(struct odsy_device *odsy);
void odsy_window_fini(struct odsy_device *odsy);
int odsy_window_create(struct odsy_device *odsy, struct drm_file *file,
		       struct drm_odyssey_gem_create *a);
void odsy_window_free(struct odsy_device *odsy, struct odsy_bo *bo);
int odsy_board_lock(struct odsy_device *odsy, struct drm_file *file);
void odsy_hold_release(struct odsy_device *odsy, struct drm_file *file);
void odsy_hold_break(struct odsy_device *odsy, const char *why);
u32 *odsy_fast_clear_clip(struct odsy_device *odsy, struct odsy_bo *draw, u32 *w, u32 pre,
			  u32 *ndw);
int odsy_select(struct odsy_device *odsy, struct odsy_bo *draw, struct odsy_bo *read,
		u32 m, bool force);
void odsy_select_invalidate(struct odsy_device *odsy);
int odsy_window_wait_swap(struct odsy_device *odsy, struct odsy_bo *bo, struct drm_file *file);
void odsy_window_frame_end(struct odsy_device *odsy, struct odsy_bo *bo, struct drm_file *file, u64 seq);
void odsy_window_vblank(struct odsy_device *odsy);
void odsy_swaps_cancel(struct odsy_device *odsy, struct drm_file *file);
int odsy_ioctl_window_update(struct drm_device *drm, void *data, struct drm_file *file);
int odsy_ioctl_swap(struct drm_device *drm, void *data, struct drm_file *file);

/* odyssey_submit.c */
int odsy_ioctl_ctx_create(struct drm_device *drm, void *data, struct drm_file *file);
int odsy_ioctl_ctx_destroy(struct drm_device *drm, void *data, struct drm_file *file);
int odsy_ioctl_submit(struct drm_device *drm, void *data, struct drm_file *file);
int odsy_ioctl_wait(struct drm_device *drm, void *data, struct drm_file *file);
void odsy_file_ctx_fini(struct odsy_device *odsy, struct odsy_file *of);
int odsy_validate(const u32 *w, u32 n, bool *clip);
void odsy_did_clear_screen(struct odsy_device *odsy);
void odsy_black_cmap(struct odsy_device *odsy);
void odsy_dpy_mode_table(struct odsy_device *odsy);
void odsy_init_default_hw(struct odsy_device *odsy);
void odsy_root_did_clear(struct odsy_device *odsy);
void odsy_root_flip_mode(struct odsy_device *odsy);

#endif
