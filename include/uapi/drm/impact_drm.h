/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * SGI IMPACT (MGRAS: Octane IMPACTSR, Indigo2 IMPACT) DRM interface.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The board has no CPU-visible frame buffer: host buffer objects live in
 * system memory and reach the board by DMA through the translation tables,
 * board objects name regions of the on-board frame buffer banks.  Commands
 * are the board's 32-bit FIFO word stream (a header, bits 7:0 = payload
 * bytes, then the payload words), validated by the kernel per unit and,
 * for RSS register writes, per register.
 */
#ifndef _IMPACT_DRM_H_
#define _IMPACT_DRM_H_

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_IMPACT_GETPARAM		0x00
#define DRM_IMPACT_GEM_CREATE		0x01
#define DRM_IMPACT_GEM_MMAP_OFFSET	0x02
#define DRM_IMPACT_SUBMIT		0x03
#define DRM_IMPACT_WAIT			0x04
#define DRM_IMPACT_CTX_CREATE		0x05
#define DRM_IMPACT_CTX_DESTROY		0x06
#define DRM_IMPACT_CTX_BIND		0x07
#define DRM_IMPACT_SWAP			0x08
#define DRM_IMPACT_DID_SET		0x09
#define DRM_IMPACT_TEX_ALLOC		0x0a
#define DRM_IMPACT_TEX_FREE		0x0b
#define DRM_IMPACT_ERAM_ALLOC		0x0c
#define DRM_IMPACT_ERAM_FREE		0x0d
#define DRM_IMPACT_CMAP_LOAD		0x0e
#define DRM_IMPACT_BO_WINDOW		0x0f
#define DRM_IMPACT_LIST_CREATE		0x10
#define DRM_IMPACT_LIST_DESTROY		0x11

/* GETPARAM */
#define IMPACT_PARAM_CHIP		0x01	/* IMPACT_CHIP_* */
#define IMPACT_PARAM_NUM_GE		0x02
#define IMPACT_PARAM_NUM_RSS		0x03
#define IMPACT_PARAM_FB_WIDTH		0x04	/* pixels of one bank */
#define IMPACT_PARAM_FB_HEIGHT		0x05
#define IMPACT_PARAM_FB_BANKS		0x06	/* frame buffer banks (front, back, ...) */
#define IMPACT_PARAM_TEX_MEM		0x07	/* texture memory bytes, 0 without TRAM */
#define IMPACT_PARAM_GE_UCODE		0x08	/* 1: HQ3/GE11 microcode loaded, 3D usable */
#define IMPACT_PARAM_GE_CONTEXTS	0x09	/* free GE context slots */
#define IMPACT_PARAM_NUM_DIDS		0x0a	/* client display IDs 1..n; 0 is the screen (master) */
#define IMPACT_PARAM_MAX_SELECTORS	0x0b	/* highest data DMA selector (1..n) */
#define IMPACT_PARAM_DRB_POINTERS	0x0c	/* RSS DRBpointers of the current mode */
#define IMPACT_PARAM_ERAM_FREE		0x0d	/* GE ERAM words above the context slots, 0 without GE11 */
#define IMPACT_PARAM_GE_UCODE_SET	0x0e	/* IMPACT_UCODE_*: microcode set loaded */
#define IMPACT_PARAM_NUM_CIDS		0x0f	/* clip IDs 1..n for DID_SET; 0 is the screen */
#define IMPACT_PARAM_CMD_LISTS		0x10	/* 1: LIST_CREATE / LIST_DESTROY and their exec packet */
#define IMPACT_PARAM_FB_LAYOUT		0x11	/* RDRAM layout of the current mode: IMPACT_LAYOUT_* */
/* visible banks (2 with DB32: a display ID shows bank 0 or 1), DB32, Z bank */
#define IMPACT_LAYOUT_VISIBLE(v)	((v) & 0xff)
#define IMPACT_LAYOUT_DB32		(1 << 8)
#define IMPACT_LAYOUT_Z			(1 << 9)
/* XMAP mode word of the screen's display ID 0 (its scanout format): pixel
 * mode 4:0 0x04 / 0x15 24-bit TrueColor, 0x07 15-bit, 0x05 12-bit, 0x01 C8 */
#define IMPACT_PARAM_SCREEN_MODE	0x12
/* RDRAM pointer of bank n (DRB_banks[n] & 0x3ff) of the current mode, n < FB_BANKS */
#define IMPACT_PARAM_DRB_BANK(n)	(0x100 + (n))
/* bank display ID n shows now (0 or 1), n <= NUM_DIDS */
#define IMPACT_PARAM_DID_BANK(n)	(0x200 + (n))
/*
 * Symbol table of the loaded .u (the bytes 0x2c..0x82b libGLcore copies into
 * SYMBOL_LOCATION): big-endian 32-bit word n, n < IMPACT_GE_SYMBOLS;
 * -ENODEV without GE microcode.  Clients take every HQ/GE symbol from it.
 */
#define IMPACT_PARAM_GE_SYMBOL(n)	(0x400 + (n))
#define IMPACT_GE_SYMBOLS		512

#define IMPACT_UCODE_NONE		0
#define IMPACT_UCODE_PLAIN		1	/* hq3.bin, ge11.bin, hq3.u */
#define IMPACT_UCODE_REVB		2	/* hq3_revB.bin, ge11_revB.bin, hq3_revB.u */
#define IMPACT_UCODE_REVB_HQ4		3	/* hq3_revB_HQ4.bin, ge11_revB_HQ4.bin, hq3_revB_HQ4.u */

#define IMPACT_CHIP_HQ3			3	/* Indigo2 IMPACT */
#define IMPACT_CHIP_HQ4			4	/* Octane IMPACTSR */

struct drm_impact_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;
};

/* GEM_CREATE */
#define IMPACT_BO_HOST			0x0	/* system memory, mmap-able, DMA source/target */
#define IMPACT_BO_BOARD			0x1	/* region of the on-board frame buffer, no mmap */

struct drm_impact_gem_create {
	__u32 flags;		/* IMPACT_BO_* */
	__u32 handle;		/* out */
	__u64 size;		/* host: bytes (rounded up to pages); board: ignored */
	/* board objects: a rectangle of one bank; with a display ID the
	 * rectangle follows that window (DID_SET) and may extend past the
	 * screen up to IMPACT_RSS_SPAN: pixels outside the screen do not
	 * exist, the board clips rendering to the screen part */
	__u16 x, y, width, height;
	__u32 bank;		/* 0 front, 1 back, 2.. further banks */
	__u32 did;		/* 0: fixed region (e.g. the scanout) */
};

/* RSS pixel coordinate range (libGLcore clips reads to 0..0x7ff) */
#define IMPACT_RSS_SPAN			2048

struct drm_impact_gem_mmap_offset {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out: fake offset for mmap(2) */
};

/*
 * SUBMIT: cmds points to ndw 32-bit FIFO words.  Each listed host object is
 * mapped into the DMA translation table of its selector (1..MAX_SELECTORS)
 * for this submission; DMA tokens of the stream may only name those
 * selectors, within the object.  The kernel performs the completion waits
 * a DMA start needs before the following words.  Board objects are listed
 * so the kernel can order rendering against swaps and scanout: rendering
 * to a display ID's banks after a SWAP waits for that swap's retrace.
 * Render clients' GE register lists (0x7c08/0x7f08) may not name the
 * window state the kernel keeps for the display ID.
 */
#define IMPACT_SUBMIT_MAX_DW		(1 << 20)	/* ndw limit */
#define IMPACT_SUBMIT_FLUSH		0x1	/* flush the GE pipeline after the stream (glFlush) */
/*
 * keep the board to this file until its next submission without the flag
 * (a pixel transfer's set-up, DMA and end as one unit); broken after 2 s
 */
#define IMPACT_SUBMIT_HOLD		0x2
#define IMPACT_SUBMIT_BO_READ		0x1	/* the board reads the object (host->board) */
#define IMPACT_SUBMIT_BO_WRITE		0x2	/* the board writes the object (readback) */

struct drm_impact_submit_bo {
	__u32 handle;
	__u32 selector;		/* host objects: 1..MAX_SELECTORS; board objects: 0 */
	__u32 flags;		/* IMPACT_SUBMIT_BO_* */
	__u32 pad;
};

struct drm_impact_submit {
	__u64 cmds;		/* user pointer to __u32 FIFO words */
	__u64 bos;		/* user pointer to struct drm_impact_submit_bo[nr_bos] */
	__u32 ndw;		/* number of 32-bit FIFO words */
	__u32 nr_bos;
	__u32 ctx;		/* GE context from CTX_CREATE, 0: none (2D only) */
	__u32 flags;
	__u64 seq;		/* out: sequence number of this submission */
	/*
	 * Answers of the client's GE queries 0xa20c in stream order (the 32-bit
	 * word the GE returns, IRIX __Mgr_ReturnMode), up to nr_answers into
	 * the user array answers; nanswers: out, the number of queries answered
	 */
	__u64 answers;
	__u32 nr_answers;
	__u32 nanswers;
};

/* WAIT: for a sequence number, or (handle != 0) until the object is idle */
#define IMPACT_WAIT_NOWAIT		0x1	/* -EBUSY instead of sleeping */

struct drm_impact_wait {
	__u64 seq;
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* absolute CLOCK_MONOTONIC, 0: forever */
};

/* CTX_CREATE: a GE context slot (needs IMPACT_PARAM_GE_UCODE).  Depth and
 * stencil are planes of the window's own pixels, not separate objects. */
struct drm_impact_ctx_create {
	__u32 flags;
	__u32 ctx;		/* out */
};

struct drm_impact_ctx_destroy {
	__u32 ctx;
	__u32 pad;
};

/*
 * DID_SET (DRM master only): the window of a display ID, i.e. its screen
 * origin and size and the visible rectangles (window relative) the board
 * clips rendering to; nr_rects 0 makes it invisible.  With
 * IMPACT_DID_SET_MODE, mode is the display ID's XMAP mode word: bits 4:0
 * pixel mode (0x01 CI8, 0x03 CI12, 0x05 TC12, 0x07 TC15, 0x15 TC24), 9:5
 * colormap bank, bit 10 set, nothing else; without it the kernel's
 * TrueColor 24 default applies.  The bank a display ID shows survives
 * DID_SET and the reuse of the display ID by another window.
 *
 * The board clips a GL window with rectangle 0 = the window and up to three
 * excluded rectangles, which the kernel derives from the visible rectangles.
 * Windows whose holes do not reduce to three take a clip ID instead: with
 * IMPACT_DID_SET_CID the master has filled the visible rectangles with cid
 * (1..IMPACT_PARAM_NUM_CIDS) in the clip-ID planes, and the kernel enables
 * the clip-ID test for the display ID; without a clip ID such a window is
 * clipped conservatively (parts may stay undrawn, nothing outside is drawn).
 */
struct drm_impact_rect {
	__s16 x1, y1, x2, y2;	/* x2/y2 exclusive */
};

#define IMPACT_DID_SET_MODE		0x1
#define IMPACT_DID_SET_CID		0x2
/* the display ID shows bank 0 (buffer A) from now: a new window's, as IRIX sets up a window's DID; -EBUSY with a swap pending */
#define IMPACT_DID_SET_BANK0		0x4

struct drm_impact_did_set {
	__u32 did;
	__u32 flags;		/* IMPACT_DID_SET_* */
	__s16 x, y;		/* window origin on the screen */
	__u16 width, height;
	__u64 rects;		/* user pointer to struct drm_impact_rect[nr_rects] */
	__u32 nr_rects;
	__u32 mode;		/* with IMPACT_DID_SET_MODE, else 0 */
	__u32 cid;		/* with IMPACT_DID_SET_CID, else 0 */
	__u32 pad;
};

/*
 * CTX_BIND: a context renders into a board object of a display ID (the
 * drawable's buffer the client got through DRI2): origin and clip come
 * from that display ID; handle 0 unbinds.  read_handle names the board
 * object read by ReadPixels/CopyPixels when it differs from the drawn one
 * (glXMakeContextCurrent), 0: the drawn object.
 */
struct drm_impact_ctx_bind {
	__u32 ctx;
	__u32 handle;
	__u32 read_handle;
	__u32 pad;
};

/*
 * LIST_CREATE: a run of whole GE immediate token packets (the families the
 * command pool takes: vertex/attribute tokens, Begin/End, matrix, material,
 * light, blend/depth/line/shade state), validated once and kept in kernel
 * memory; a render client's stream executes it with the packet
 * 0x00080c08 {handle, 0} (the GE sees the list's words in its place).
 * LIST_DESTROY frees it once the board has read it.
 */
struct drm_impact_list_create {
	__u64 words;		/* user pointer to ndw 32-bit words */
	__u32 ndw;
	__u32 handle;		/* out, per file */
};

struct drm_impact_list_destroy {
	__u32 handle;
	__u32 pad;
};

/*
 * SWAP: show the other bank of a display ID at a retrace after all
 * rendering submitted so far; completion arrives as a DRM event
 * (struct drm_impact_event_swap) on the file.
 */
#define IMPACT_SWAP_ASYNC		0x1	/* at the next retrace without waiting for msc */
#define IMPACT_SWAP_IMMEDIATE		0x2	/* once the rendering retired, not at a retrace (tears) */

struct drm_impact_swap {
	__u32 did;
	__u32 flags;
	__u64 target_msc;	/* 0: next retrace */
	__u64 user_data;	/* returned in the event */
	__u64 msc;		/* out: retrace count the swap is scheduled for */
};

/*
 * TEX_ALLOC/TEX_FREE: a range of the board's texture memory for this file
 * (freed on close); offsets are what the GE texture tokens address.
 */
struct drm_impact_tex_alloc {
	__u32 size;		/* bytes */
	__u32 align;		/* bytes, power of two, 0: default */
	__u32 offset;		/* out */
	__u32 pad;
};

struct drm_impact_tex_free {
	__u32 offset;
	__u32 pad;
};

/*
 * ERAM_ALLOC/ERAM_FREE: a block of the GE's free ERAM for a resource of a
 * GE context (colour table, convolution, histogram, pixel map, selection
 * buffer); the kernel takes the context's lowest free resource variable,
 * returns its index and writes the block address into it.  -E2BIG when
 * all resource variables of the context are taken, -ENOSPC when ERAM is
 * full; freed by index or with the context.
 */
struct drm_impact_eram_alloc {
	__u32 ctx;		/* GE context from CTX_CREATE */
	__u32 index;		/* out: resource variable of the context */
	__u32 size;		/* ERAM words, at least 0x100, rounded up to a power of two */
	__u32 addr;		/* out: ERAM address of the block */
};

struct drm_impact_eram_free {
	__u32 ctx;
	__u32 index;		/* from ERAM_ALLOC */
};

/*
 * CMAP_LOAD (DRM master, module parameter cmap=1, else -ENODEV): count
 * colormap entries from start at CMAP address (bank << 8) + index, words
 * R 31:24 | G 23:16 | B 15:8; a 12-bit map runs on into the following
 * banks.  Banks 0x1c (cursor colours) and 0x1d (the TrueColor ramp) are
 * the kernel's: -EBUSY.
 */
struct drm_impact_cmap {
	__u32 bank;
	__u32 start;
	__u32 count;
	__u32 pad;
	__u64 entries;		/* user pointer to __u32[count] */
};

/*
 * BO_WINDOW: where a board object is on the screen now: for an object of a
 * display ID the window of its last DID_SET (origin negative or size past
 * the screen for windows partly outside it), else the object's rectangle;
 * and the screen size.  Readbacks of pixels outside the screen are
 * undefined: libGLcore asks the GE for the window origin and skips them
 * (__glMgrDoReadPixels), clients use this for the same.
 */
struct drm_impact_bo_window {
	__u32 handle;
	__u32 pad;
	__s16 x, y;		/* out: origin on the screen, rows from the top */
	__u16 width, height;	/* out */
	__u16 screen_width;	/* out */
	__u16 screen_height;	/* out */
	__u32 pad2;
};

#define DRM_IMPACT_EVENT_SWAP		0x80000000

struct drm_impact_event_swap {
	struct drm_event base;
	__u64 user_data;
	__u64 msc;
	__u64 ust;		/* CLOCK_MONOTONIC ns of the retrace that showed it */
	__u32 did;
	__u32 bank;		/* bank shown now */
};

#define DRM_IOCTL_IMPACT_GETPARAM	DRM_IOWR(DRM_COMMAND_BASE + DRM_IMPACT_GETPARAM, struct drm_impact_getparam)
#define DRM_IOCTL_IMPACT_GEM_CREATE	DRM_IOWR(DRM_COMMAND_BASE + DRM_IMPACT_GEM_CREATE, struct drm_impact_gem_create)
#define DRM_IOCTL_IMPACT_GEM_MMAP_OFFSET DRM_IOWR(DRM_COMMAND_BASE + DRM_IMPACT_GEM_MMAP_OFFSET, struct drm_impact_gem_mmap_offset)
#define DRM_IOCTL_IMPACT_SUBMIT		DRM_IOWR(DRM_COMMAND_BASE + DRM_IMPACT_SUBMIT, struct drm_impact_submit)
#define DRM_IOCTL_IMPACT_WAIT		DRM_IOW(DRM_COMMAND_BASE + DRM_IMPACT_WAIT, struct drm_impact_wait)
#define DRM_IOCTL_IMPACT_CTX_CREATE	DRM_IOWR(DRM_COMMAND_BASE + DRM_IMPACT_CTX_CREATE, struct drm_impact_ctx_create)
#define DRM_IOCTL_IMPACT_CTX_DESTROY	DRM_IOW(DRM_COMMAND_BASE + DRM_IMPACT_CTX_DESTROY, struct drm_impact_ctx_destroy)
#define DRM_IOCTL_IMPACT_CTX_BIND	DRM_IOW(DRM_COMMAND_BASE + DRM_IMPACT_CTX_BIND, struct drm_impact_ctx_bind)
#define DRM_IOCTL_IMPACT_SWAP		DRM_IOWR(DRM_COMMAND_BASE + DRM_IMPACT_SWAP, struct drm_impact_swap)
#define DRM_IOCTL_IMPACT_DID_SET	DRM_IOW(DRM_COMMAND_BASE + DRM_IMPACT_DID_SET, struct drm_impact_did_set)
#define DRM_IOCTL_IMPACT_TEX_ALLOC	DRM_IOWR(DRM_COMMAND_BASE + DRM_IMPACT_TEX_ALLOC, struct drm_impact_tex_alloc)
#define DRM_IOCTL_IMPACT_TEX_FREE	DRM_IOW(DRM_COMMAND_BASE + DRM_IMPACT_TEX_FREE, struct drm_impact_tex_free)
#define DRM_IOCTL_IMPACT_ERAM_ALLOC	DRM_IOWR(DRM_COMMAND_BASE + DRM_IMPACT_ERAM_ALLOC, struct drm_impact_eram_alloc)
#define DRM_IOCTL_IMPACT_ERAM_FREE	DRM_IOW(DRM_COMMAND_BASE + DRM_IMPACT_ERAM_FREE, struct drm_impact_eram_free)
#define DRM_IOCTL_IMPACT_CMAP_LOAD	DRM_IOW(DRM_COMMAND_BASE + DRM_IMPACT_CMAP_LOAD, struct drm_impact_cmap)
#define DRM_IOCTL_IMPACT_BO_WINDOW	DRM_IOWR(DRM_COMMAND_BASE + DRM_IMPACT_BO_WINDOW, struct drm_impact_bo_window)
#define DRM_IOCTL_IMPACT_LIST_CREATE	DRM_IOWR(DRM_COMMAND_BASE + DRM_IMPACT_LIST_CREATE, struct drm_impact_list_create)
#define DRM_IOCTL_IMPACT_LIST_DESTROY	DRM_IOW(DRM_COMMAND_BASE + DRM_IMPACT_LIST_DESTROY, struct drm_impact_list_destroy)

#if defined(__cplusplus)
}
#endif

#endif /* _IMPACT_DRM_H_ */
