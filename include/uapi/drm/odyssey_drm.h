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
/*
 * Buzz revision from the widget ID bits 31..28 (variants reference §1):
 * major << 8 | minor, major 0 = Buzz A (ID 1..3, minor = ID), 1 = Buzz B
 * (ID 9..15, minor = ID - 8); other IDs report major 0, minor = ID.
 */
#define ODYSSEY_PARAM_BUZZ		0x07
/*
 * The CPU whose user port stores HEART flow control throttles: a submitter
 * running there is written without a hand-off to that CPU; ~0 without flow
 * control.
 */
#define ODYSSEY_PARAM_FC_CPU		0x08
/* the ODYSSEY_SUBMIT_FLAG_* the kernel takes (no parameter: RESTORE, MARK) */
#define ODYSSEY_PARAM_SUBMIT_FLAGS	0x09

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
 * TEXTURE objects may give size: the bytes of the whole texture (all mip
 * levels and 3-D slices, levels contiguous as the vendor places them:
 * tiles · 256 · bytes per texel each, one-byte texels stored in two
 * bytes); width/height/cpp then describe level 0.
 *
 * WINDOW objects (DRM master only) are GL-drawn windows of the screen's
 * double-buffered main layer as IRIX renders them: no memory of their own,
 * a display ID (swap slot) and a swap parity in the kernel; front and back
 * are picked by the buffer select the kernel emits for SUBMIT, a swap is
 * DRM_ODYSSEY_SWAP.  x, y, width, height: the window on the screen.
 * ODYSSEY_WINDOW_STEREO windows only while the CRTC runs a stereo video
 * format (DRM_ODYSSEY_SCREEN flags), else -EINVAL.
 */
#define ODYSSEY_GEM_DOMAIN_SYSTEM	0x1
#define ODYSSEY_GEM_DOMAIN_BOARD	0x2
#define ODYSSEY_GEM_DOMAIN_WINDOW	0x4

#define ODYSSEY_WINDOW_DOUBLE		0x1	/* double buffered */
#define ODYSSEY_WINDOW_STEREO		0x2	/* left and right buffers */
#define ODYSSEY_WINDOW_RGBA4		0x4	/* 4/4/4/4 colour (depth 12 visual) */

#define ODYSSEY_GEM_TYPE_COLOR		0x0	/* colour buffer (render target) */
#define ODYSSEY_GEM_TYPE_DEPTH		0x1	/* depth / stencil buffer */
#define ODYSSEY_GEM_TYPE_TEXTURE	0x2	/* texture memory */

struct drm_odyssey_gem_create {
	__u64 size;		/* SYSTEM: bytes; BOARD: 0 (derived), TEXTURE: 0 or the whole texture */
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
 * The batch ends inside a pixel transfer (pixel program state before a
 * TO_BOARD/TO_HOST XFER): until this file's next SUBMIT without the flag
 * no other client's batches, transfers or kernel streams run (another
 * context inside the pixel program hangs the board).
 */
#define ODYSSEY_SUBMIT_FLAG_HOLD	0x4
/*
 * The batch ends a frame of draw_window before the client's DRI2 swap: the
 * window's next swap toggles after this batch, also when the swap request
 * reaches the kernel first, and this file's later batches and transfers on
 * the window wait until that swap completed.  The client need not wait for
 * its batches to reach the kernel before it asks for the swap.
 */
#define ODYSSEY_SUBMIT_FLAG_FRAME_END	0x8
#define ODYSSEY_MAX_CLOSE_DW		64

/*
 * Logical draw buffers (SetDrawBuffer request m); the kernel maps them to
 * the physical buffers with the draw window's parity.  On a stereo video
 * format the right buffers are the right eye (memory reference 2a.1).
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
	/*
	 * SUBMIT_FLAG_HOLD: the words that end the open pixel transfer, run by
	 * the kernel when the hold ends without this file's closing SUBMIT
	 * (timeout, closed file, failed closing SUBMIT)
	 */
	__u64 close;		/* user pointer to __u32 words */
	__u32 close_ndw;
	__u32 pad;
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
 * host pixel layout; the kernel issues the traced descriptor words for it
 * and the target (texture reference §3: window, screen or pbuffer, its
 * depth, double/single, front/back) or, for TEXTURE objects, for the
 * texture storage tex_format at level_offset (16-byte units within the
 * object) with level_pitch16 tile columns (texture reference §1.4, §1.6);
 * TEXTURE reads (TO_HOST, GetTexImage) only from ODYSSEY_TEX_RGBA8 storage
 * as ODYSSEY_FMT_RGBA8888 (coverage audit 5.2).
 * Conversions between GL types and these layouts are the client's (as
 * libGLcore does); rows go as the client orders them.
 *
 * Host bytes per pixel: RGBA8888/BGRA8888/ABGR8888/XBGR8888/RGBA1010102/
 * BGRA1010102/DEPTH 4, RGB888 3, LA88 and the 16-bit packed formats 2, L8,
 * A8, R8, G8, B8, RGB332 1, RGBA16 8, RGB16 6, RGBA32 16, RGB32 12;
 * STENCIL8 reads 1 byte per pixel and draws 32-bit words index << 16.
 * DEPTH words carry EyeZ24 in bits 23..0 (texture reference §3.1).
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
/* host layouts of DrawPixels (to the board only, texture reference §3.4) */
#define ODYSSEY_FMT_R8			0x0b
#define ODYSSEY_FMT_G8			0x0c
#define ODYSSEY_FMT_B8			0x0d
#define ODYSSEY_FMT_RGBA4444		0x0e	/* GL UNSIGNED_SHORT_4_4_4_4 words */
#define ODYSSEY_FMT_RGBA5551		0x0f
#define ODYSSEY_FMT_BGRA4444		0x10
#define ODYSSEY_FMT_BGRA5551		0x11
#define ODYSSEY_FMT_ABGR4444		0x12
#define ODYSSEY_FMT_RGB332		0x13	/* GL UNSIGNED_BYTE_3_3_2 */
#define ODYSSEY_FMT_RGBA1010102		0x14	/* GL UNSIGNED_INT_10_10_10_2 words */
#define ODYSSEY_FMT_BGRA1010102		0x15
#define ODYSSEY_FMT_RGBA16		0x16	/* 16-bit components */
#define ODYSSEY_FMT_RGB16		0x17
#define ODYSSEY_FMT_RGBA32		0x18	/* 32-bit components (GL UNSIGNED_INT) */
#define ODYSSEY_FMT_RGB32		0x19

/* texture storage of a TEXTURE object's level (tex_format, texture reference §1.6) */
#define ODYSSEY_TEX_RGBA8		0x1	/* RGBA8, RGB8: 4 bytes per texel */
#define ODYSSEY_TEX_RGB10_A2		0x2	/* 4 bytes */
#define ODYSSEY_TEX_RGBA12		0x3	/* RGBA12/16, RGB12/16: 8 bytes */
#define ODYSSEY_TEX_16BIT		0x4	/* RGBA4/2, RGB4, R3_G3_B2, RGB5(_A1), L, I, LA 4/8, L/I 12/16: 2 bytes */
#define ODYSSEY_TEX_LA16		0x5	/* LUMINANCE12_ALPHA4, LUMINANCE16_ALPHA16: 4 bytes */

#define ODYSSEY_XFER_FLAG_WAIT		0x1	/* return after the transfer completed */
/*
 * GL pixel formats on WINDOW objects: the logical front buffer (descriptor
 * w4 bit 31, memory reference 2a.2), else the back.  Screen objects: the
 * front object is front.
 */
#define ODYSSEY_XFER_FLAG_FRONT		0x2
/* GL UNPACK_SWAP_BYTES: the board swaps (host layout bit 10), to the board only */
#define ODYSSEY_XFER_FLAG_SWAP_BYTES	0x4
/* GL pixel formats on STEREO windows: the right eye (by the buffer select), else the left */
#define ODYSSEY_XFER_FLAG_RIGHT		0x8
/* GL pixel formats on WINDOW objects of the 8-byte layer (SCREEN depth 8):
 * the window's visual has depth in its pixel; ignored elsewhere */
#define ODYSSEY_XFER_FLAG_DEPTH		0x10
/* GL pixel formats on WINDOW objects of the 8-byte layer: the visual's colour
 * is 4/4/4/4 (RGBA4 double with depth); refused on other objects and layers */
#define ODYSSEY_XFER_FLAG_RGBA4		0x20
/*
 * TO_BOARD GL colour draws with fragment operations in the pixel state
 * (blend, alpha, logic op, depth, stencil, stipple, a partial colour mask):
 * read-modify-write column strips, each inside a pixel rectangle of colour
 * 1.0 and depth raster_z (3D reference 12m); without it the direct layout
 * writes the pixels as they are.
 */
#define ODYSSEY_XFER_FLAG_FRAGMENT	0x40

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
	__u32 tex_format;	/* TEXTURE objects: ODYSSEY_TEX_*, else 0 */
	__u32 level_offset;	/* TEXTURE: level (or 3-D slice) start, 16-byte units */
	__u32 level_pitch16;	/* TEXTURE: tile columns of the level, max(2, w / 16) */
	__u32 raster_z;		/* FRAGMENT: rectangle z, float bits (EyeZ24 with the depth test, else 0) */
	__u64 fence;		/* out */
};

/*
 * DRM_ODYSSEY_SCREEN: the screen buffers of the board's display set as
 * BOARD objects (front and back are switched by a KMS page flip at the
 * vertical retrace), for KMS frame buffers and as copy targets.
 *
 * The display set's extra buffers (ConfigFb entries 3..6, memory reference
 * 1.2): full-screen buffers of 8 bytes per pixel the client binds by base
 * and pitch (entries 3 and 4 are the 24-bit accumulation buffer, texture
 * reference §5).  extra_code 0 none, 1 entries 3 and 4, 2 entries 3..6;
 * extra_base[k] / extra_pitch16[k] belong to entry 3 + k, 0 if absent.
 *
 * flags at the time of the call: ODYSSEY_SCREEN_STEREO while the CRTC runs a
 * stereo video format (two eye fields, coverage audit §9.4).
 */
#define ODYSSEY_SCREEN_EXTRAS		4
#define ODYSSEY_SCREEN_STEREO		0x1

struct drm_odyssey_screen {
	__u32 front_handle;	/* out */
	__u32 back_handle;	/* out, 0 without a back buffer */
	__u32 width;		/* out */
	__u32 height;		/* out */
	__u32 cpp;		/* out: 4, host bytes per pixel of the XBGR8888 transfers */
	__u32 depth;		/* out: bytes per pixel of the main layer (ConfigFb depth 8/16/32, DBE 0x2809), 0 unknown */
	__u32 extra_code;	/* out: ConfigFb extra code 0, 1, 2 */
	__u32 extra_base[ODYSSEY_SCREEN_EXTRAS];	/* out: board address, 16-byte units */
	__u32 extra_pitch16[ODYSSEY_SCREEN_EXTRAS];	/* out: 16-pixel tile columns */
	__u32 flags;		/* out: ODYSSEY_SCREEN_* */
};	/* 64 bytes */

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
 * event on the fd.  ODYSSEY_SWAP_IMMEDIATE: once the submissions retired,
 * without waiting for a retrace (libGLcore's DECOUPLE_SWAPBUF; it tears),
 * target_msc ignored.
 */
#define ODYSSEY_SWAP_IMMEDIATE		0x1

struct drm_odyssey_swap {
	__u32 handle;
	__u32 flags;		/* ODYSSEY_SWAP_* */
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
