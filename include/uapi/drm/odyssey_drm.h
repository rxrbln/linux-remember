/* SPDX-License-Identifier: MIT */
/*
 * SGI VPro (Odyssey) DRM uAPI.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The board has no CPU-visible frame buffer: clients build command streams
 * in the board's 32-bit word grammar (header bits 9..0 register, 13..10
 * payload count, 15 = 16 words) and the kernel validates them and writes
 * them to the command FIFO.  Words that make the board touch host memory
 * (DMA descriptor addresses, host write region tokens) are rejected; pixel
 * and texture transfers go through DRM_ODYSSEY_XFER, for which the kernel
 * builds the DMA descriptors.  Each submission may carry a state stream that
 * the kernel replays when the board switches to that context.
 *
 * Trust model: the board has no packet filter, and client streams may load
 * microcode stubs (0x27.../0x40... words, as the traced GL and X streams do)
 * and address any board memory through 0x11017 bases.  So there is no
 * isolation between clients: every authenticated client (DRM_AUTH, DRI2
 * authenticates through X; no render nodes) is trusted with the whole board,
 * like the DRI1-era drivers.  The kernel only keeps host memory and the
 * board's view of it (DMA, tokens, buffer select) to itself.
 */
#ifndef _UAPI_ODYSSEY_DRM_H_
#define _UAPI_ODYSSEY_DRM_H_

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_ODYSSEY_GETPARAM		0x00
#define DRM_ODYSSEY_GEM_CREATE		0x01
#define DRM_ODYSSEY_GEM_INFO		0x02
#define DRM_ODYSSEY_GEM_MMAP_OFFSET	0x03
#define DRM_ODYSSEY_CTX_CREATE		0x04
#define DRM_ODYSSEY_CTX_DESTROY		0x05
#define DRM_ODYSSEY_SUBMIT		0x06
#define DRM_ODYSSEY_WAIT		0x07
#define DRM_ODYSSEY_XFER		0x08
#define DRM_ODYSSEY_SCREEN		0x09
#define DRM_ODYSSEY_WINDOW_UPDATE	0x0a
#define DRM_ODYSSEY_SWAP		0x0b

/* DRM_ODYSSEY_GETPARAM */
#define ODYSSEY_PARAM_BOARD		0x01	/* widget part / revision word */
#define ODYSSEY_PARAM_BOARD_MEM		0x02	/* board memory bytes (frame buffer and textures) */
#define ODYSSEY_PARAM_TEX_MEM		0x03	/* bytes of board memory usable for textures */
#define ODYSSEY_PARAM_UCODE		0x04	/* 1: Buzz microcode loaded, 3D usable */
#define ODYSSEY_PARAM_MAX_SUBMIT_DW	0x05	/* largest command stream per submission */
#define ODYSSEY_PARAM_DUAL_CHANNEL	0x06	/* 1: DCD dual channel option board */

struct drm_odyssey_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;
};

/*
 * DRM_ODYSSEY_GEM_CREATE
 *
 * SYSTEM objects are host memory, CPU-mappable through GEM_MMAP_OFFSET, and
 * serve as DMA source or destination of DRM_ODYSSEY_XFER.  BOARD objects
 * live in board memory and are not CPU-visible: a 2D surface (colour,
 * depth, pbuffer, texture) of width x height pixels of cpp bytes; the kernel
 * returns the board addressing the command stream needs (GEM_INFO).
 *
 * WINDOW objects (DRM master only) are GL-drawn windows of the screen's
 * double-buffered main layer as IRIX renders them: no memory of their own,
 * a display ID (swap slot) and a swap parity in the kernel; front and back
 * are picked by the buffer select the kernel emits for SUBMIT, a swap is
 * DRM_ODYSSEY_SWAP.  x, y, width, height: the window on the screen.
 */
#define ODYSSEY_GEM_DOMAIN_SYSTEM	0x1
#define ODYSSEY_GEM_DOMAIN_BOARD	0x2
#define ODYSSEY_GEM_DOMAIN_WINDOW	0x4

#define ODYSSEY_WINDOW_DOUBLE		0x1	/* double buffered */
#define ODYSSEY_WINDOW_STEREO		0x2	/* left and right buffers */

#define ODYSSEY_GEM_TYPE_COLOR		0x0	/* colour buffer (render target) */
#define ODYSSEY_GEM_TYPE_DEPTH		0x1	/* depth / stencil buffer */
#define ODYSSEY_GEM_TYPE_TEXTURE	0x2	/* texture memory */

struct drm_odyssey_gem_create {
	__u64 size;		/* SYSTEM: bytes; BOARD: 0 (derived) */
	__u32 domain;		/* ODYSSEY_GEM_DOMAIN_* */
	__u32 type;		/* BOARD: ODYSSEY_GEM_TYPE_* */
	__u32 width;		/* BOARD: pixels */
	__u32 height;		/* BOARD: rows */
	__u32 cpp;		/* BOARD: bytes per pixel (1, 2, 4, 8) */
	__u32 handle;		/* out */
	__s32 x;		/* WINDOW: screen origin */
	__s32 y;
	__u32 flags;		/* WINDOW: ODYSSEY_WINDOW_* */
	__u32 pad;
};

/*
 * DRM_ODYSSEY_GEM_INFO: board addressing of a BOARD object as the command
 * stream uses it (base word of the 0x11017 buffer packet or the texture
 * address of 0x11c16, pitch in 16 pixel units), stable for the object's
 * life.  WINDOW objects report the main layer's base and pitch and the
 * window's size.  For SYSTEM objects only size is valid.
 */
struct drm_odyssey_gem_info {
	__u32 handle;
	__u32 domain;		/* out */
	__u64 size;		/* out */
	__u32 board_base;	/* out */
	__u32 pitch16;		/* out: row pitch / 16 pixels */
	__u32 width;		/* out */
	__u32 height;		/* out */
};

struct drm_odyssey_gem_mmap_offset {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out: fake offset for mmap on the DRM fd */
};

/* DRM_ODYSSEY_CTX_CREATE / DESTROY: one hardware state context */
struct drm_odyssey_ctx_create {
	__u32 ctx;		/* out */
	__u32 pad;
};

struct drm_odyssey_ctx_destroy {
	__u32 ctx;
	__u32 pad;
};

/*
 * DRM_ODYSSEY_SUBMIT
 *
 * cmds/ndw: command stream; restore/restore_ndw: state stream of ctx, run
 * first when the board's current context is another one (or was reset).
 * Both are validated.  bos lists every BOARD object the streams address;
 * the kernel keeps them resident until the returned fence passed.
 */
#define ODYSSEY_SUBMIT_FLAG_RESTORE	0x1	/* run the restore stream always */
/*
 * Debugging (module parameter trace): cmds points at a NUL-terminated
 * string of at most 64 bytes, ndw its size in words; nothing goes to the
 * board, the string becomes a {"mark": ...} record of the write trace.
 * Rejected unless the trace is on.
 */
#define ODYSSEY_SUBMIT_FLAG_MARK	0x2

/*
 * Logical draw buffers (SetDrawBuffer request m); the kernel maps them to
 * the physical buffers with the draw window's parity.
 */
#define ODYSSEY_BUF_FRONT_LEFT		0x1
#define ODYSSEY_BUF_FRONT_RIGHT		0x2
#define ODYSSEY_BUF_BACK_LEFT		0x4
#define ODYSSEY_BUF_BACK_RIGHT		0x8

struct drm_odyssey_submit {
	__u64 cmds;		/* user pointer to __u32 words */
	__u64 restore;		/* user pointer, may be 0 */
	__u64 bos;		/* user pointer to __u32 handles */
	__u32 ndw;
	__u32 restore_ndw;
	__u32 nbos;
	__u32 ctx;
	__u32 flags;
	__u32 draw_window;	/* WINDOW object drawn into, 0: the root set */
	__u32 read_window;	/* WINDOW object read from, 0: the root set */
	__u32 buffers;		/* ODYSSEY_BUF_* drawn (draw window) */
	__u64 fence;		/* out: sequence number of this submission */
};

/* DRM_ODYSSEY_WAIT: fence passed, or the last use of bo when handle != 0 */
struct drm_odyssey_wait {
	__u64 fence;
	__u32 handle;
	__u32 flags;		/* ODYSSEY_WAIT_NOWAIT: -EBUSY instead of sleeping */
	__s64 timeout_ns;	/* relative, < 0: no limit */
};
#define ODYSSEY_WAIT_NOWAIT		0x1

/*
 * DRM_ODYSSEY_XFER: pixel rectangle between host memory and board memory
 * by DMA.  The board side is a BOARD object or one of the screen buffers
 * (ODYSSEY_XFER_SCREEN_*), at (x, y) from the top left; the host side is a
 * SYSTEM object at offset with pitch bytes per row.  format selects the
 * host pixel layout and conversion; the kernel issues the traced descriptor
 * words for it.
 */
#define ODYSSEY_XFER_TO_BOARD		0x0	/* host -> board */
#define ODYSSEY_XFER_TO_HOST		0x1	/* board -> host */

#define ODYSSEY_XFER_SCREEN_FRONT	0xffffffff	/* board_handle values */
#define ODYSSEY_XFER_SCREEN_BACK	0xfffffffe

#define ODYSSEY_FMT_RGBA8888		0x01	/* bytes R, G, B, A */
#define ODYSSEY_FMT_BGRA8888		0x02
#define ODYSSEY_FMT_ABGR8888		0x03
#define ODYSSEY_FMT_RGB888		0x04
#define ODYSSEY_FMT_L8			0x05
#define ODYSSEY_FMT_LA88		0x06
#define ODYSSEY_FMT_A8			0x07
#define ODYSSEY_FMT_DEPTH		0x08	/* 32-bit depth words */
#define ODYSSEY_FMT_STENCIL8		0x09
/* X server TrueColor: 32-bit words 0xXXBBGGRR (SGI visual masks, red in the
 * low byte), the board's native colour layout; IRIX X image descriptor words */
#define ODYSSEY_FMT_XBGR8888		0x0a

#define ODYSSEY_XFER_FLAG_WAIT		0x1	/* return after the transfer completed */
/*
 * GL pixel formats on WINDOW objects: the logical front buffer (descriptor
 * w4 bit 31, memory reference 2a.2), else the back.  Screen objects: the
 * front object is front.
 */
#define ODYSSEY_XFER_FLAG_FRONT		0x2

struct drm_odyssey_xfer {
	__u32 direction;	/* ODYSSEY_XFER_TO_* */
	__u32 format;		/* ODYSSEY_FMT_* */
	__u32 board_handle;	/* BOARD object or ODYSSEY_XFER_SCREEN_* */
	__u32 host_handle;	/* SYSTEM object */
	__u64 host_offset;
	__u32 host_pitch;	/* bytes */
	__u32 x, y;		/* board side */
	__u32 width, height;
	__u32 flags;
	__u64 fence;		/* out */
};

/*
 * DRM_ODYSSEY_SCREEN: the screen buffers of the board's display set as
 * BOARD objects (front and back are switched by a KMS page flip at the
 * vertical retrace), for KMS frame buffers and as copy targets.
 */
struct drm_odyssey_screen {
	__u32 front_handle;	/* out */
	__u32 back_handle;	/* out, 0 without a back buffer */
	__u32 width;		/* out */
	__u32 height;		/* out */
	__u32 cpp;		/* out: 4, host bytes per pixel of the XBGR8888 transfers */
	__u32 depth;		/* out: bytes per pixel of the main layer (ConfigFb depth 8/16/32, DBE 0x2809), 0 unknown */
};

/*
 * DRM_ODYSSEY_WINDOW_UPDATE (DRM master): new origin and size of a WINDOW
 * object and its visible part, nclips rectangles of struct
 * drm_odyssey_rect at clips, screen coordinates, x2/y2 exclusive.
 */
struct drm_odyssey_rect {
	__s32 x1, y1, x2, y2;
};

struct drm_odyssey_window_update {
	__u32 handle;
	__u32 flags;		/* ODYSSEY_WINDOW_* */
	__s32 x, y;
	__u32 width, height;
	__u64 clips;		/* user pointer to struct drm_odyssey_rect */
	__u32 nclips;
	__u32 pad;
};

/*
 * DRM_ODYSSEY_SWAP: exchange front and back of a double-buffered WINDOW
 * object after the submissions before it, at the retrace with msc >=
 * target_msc (0: the next one).  Completion is a DRM_ODYSSEY_EVENT_SWAP
 * event on the fd.
 */
struct drm_odyssey_swap {
	__u32 handle;
	__u32 flags;		/* 0 */
	__u64 target_msc;
	__u64 user_data;	/* returned in the event */
};

#define DRM_ODYSSEY_EVENT_SWAP		0x80000000

struct drm_odyssey_event_swap {
	struct drm_event base;	/* type DRM_ODYSSEY_EVENT_SWAP */
	__u64 user_data;
	__u64 msc;		/* retrace counter of the CRTC at the swap */
	__u64 ust;		/* CLOCK_MONOTONIC microseconds of that retrace */
};

#define DRM_IOCTL_ODYSSEY_GETPARAM	DRM_IOWR(DRM_COMMAND_BASE + DRM_ODYSSEY_GETPARAM, struct drm_odyssey_getparam)
#define DRM_IOCTL_ODYSSEY_GEM_CREATE	DRM_IOWR(DRM_COMMAND_BASE + DRM_ODYSSEY_GEM_CREATE, struct drm_odyssey_gem_create)
#define DRM_IOCTL_ODYSSEY_GEM_INFO	DRM_IOWR(DRM_COMMAND_BASE + DRM_ODYSSEY_GEM_INFO, struct drm_odyssey_gem_info)
#define DRM_IOCTL_ODYSSEY_GEM_MMAP_OFFSET DRM_IOWR(DRM_COMMAND_BASE + DRM_ODYSSEY_GEM_MMAP_OFFSET, struct drm_odyssey_gem_mmap_offset)
#define DRM_IOCTL_ODYSSEY_CTX_CREATE	DRM_IOWR(DRM_COMMAND_BASE + DRM_ODYSSEY_CTX_CREATE, struct drm_odyssey_ctx_create)
#define DRM_IOCTL_ODYSSEY_CTX_DESTROY	DRM_IOW(DRM_COMMAND_BASE + DRM_ODYSSEY_CTX_DESTROY, struct drm_odyssey_ctx_destroy)
#define DRM_IOCTL_ODYSSEY_SUBMIT	DRM_IOWR(DRM_COMMAND_BASE + DRM_ODYSSEY_SUBMIT, struct drm_odyssey_submit)
#define DRM_IOCTL_ODYSSEY_WAIT		DRM_IOW(DRM_COMMAND_BASE + DRM_ODYSSEY_WAIT, struct drm_odyssey_wait)
#define DRM_IOCTL_ODYSSEY_XFER		DRM_IOWR(DRM_COMMAND_BASE + DRM_ODYSSEY_XFER, struct drm_odyssey_xfer)
#define DRM_IOCTL_ODYSSEY_SCREEN	DRM_IOWR(DRM_COMMAND_BASE + DRM_ODYSSEY_SCREEN, struct drm_odyssey_screen)
#define DRM_IOCTL_ODYSSEY_WINDOW_UPDATE	DRM_IOW(DRM_COMMAND_BASE + DRM_ODYSSEY_WINDOW_UPDATE, struct drm_odyssey_window_update)
#define DRM_IOCTL_ODYSSEY_SWAP		DRM_IOW(DRM_COMMAND_BASE + DRM_ODYSSEY_SWAP, struct drm_odyssey_swap)

#if defined(__cplusplus)
}
#endif

#endif /* _UAPI_ODYSSEY_DRM_H_ */
