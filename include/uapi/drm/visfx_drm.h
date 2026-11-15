/* SPDX-License-Identifier: MIT */
/*
 * HP VISUALIZE-FX5/FX10 DRM uAPI (draft, not frozen).
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Clients build command streams in the card's FIFO grammar (header bits
 * 31..27 data word count 1..31, 26..24 flags, 23..0 register offset, the
 * data words go to consecutive registers) and the kernel checks every
 * register range against the 2D / 3D state blocks before writing the
 * packets to the FIFO window.  The DMA engine, interrupt, video timing and
 * cursor blocks stay with the kernel.  Host to card and card to host pixel
 * transfers go through DRM_VISFX_XFER.
 *
 * Card surfaces are addressed by buffer map descriptors (base in 4 KB
 * units, tiles across, format, kind) that the kernel computes for each
 * CARD object; clients put them into 0xa008a4 / 0xa008a8 and the GL
 * buffer registers.
 */
#ifndef _UAPI_VISFX_DRM_H_
#define _UAPI_VISFX_DRM_H_

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_VISFX_GETPARAM		0x00
#define DRM_VISFX_GEM_CREATE		0x01
#define DRM_VISFX_GEM_INFO		0x02
#define DRM_VISFX_SUBMIT		0x03
#define DRM_VISFX_WAIT_IDLE		0x04
#define DRM_VISFX_XFER			0x05
#define DRM_VISFX_READ_REGS		0x06
#define DRM_VISFX_ATTR			0x07

#define VISFX_PARAM_STI_ID		0x01	/* STI graphics ID, 0x35acda30 */
#define VISFX_PARAM_WIDTH		0x02	/* screen size of the boot mode */
#define VISFX_PARAM_HEIGHT		0x03
#define VISFX_PARAM_CARD_MEM		0x04	/* bytes of card memory for CARD objects */
#define VISFX_PARAM_MAX_SUBMIT_DW	0x05
#define VISFX_PARAM_SCREEN_BMAP		0x06	/* visible screen buffer: map descriptor */
#define VISFX_PARAM_SCREEN_FMT		0x07	/* and 2D format code */
#define VISFX_PARAM_XINIT		0x08	/* 1: the X server's 32 bpp layout (xinit=1) */
#define VISFX_PARAM_PAGEFLIP		0x09	/* 1: screen objects A / B flip on the primary plane */
#define VISFX_PARAM_STEREO_BUFFERS	0x0a	/* 1: right eye screen objects exist */
/* descriptor of the X server's static buffer i = 0..4 (0 when not placed) */
#define VISFX_PARAM_STATIC_BMAP(i)	(0x10 + (i))

struct drm_visfx_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;
};

/* GEM objects: SYSTEM = shmem, CPU-mappable via DRM_IOCTL_MODE_MAP_DUMB */
#define VISFX_GEM_SYSTEM		0x0
/* CARD = surface in card memory, not CPU-visible */
#define VISFX_GEM_CARD			0x1

/* CARD surface kinds (fbmAllocateSurface type / flag pairs of the X server) */
#define VISFX_SURF_IMAGE		0x0	/* 32 bpp colour */
#define VISFX_SURF_OVERLAY		0x1	/* 8 bpp */
#define VISFX_SURF_DEPTH		0x2	/* Z / stencil */
#define VISFX_SURF_TEXTURE		0x3	/* one 2D texture level, cpp 1 / 2 / 4 */
/* the visible screen surface itself (no allocation, follows mode changes) */
#define VISFX_SURF_SCREEN		0x4
/* image buffer B of the hardware double buffer (pageflip=1), like the screen */
#define VISFX_SURF_SCREEN_B		0x6
/* right eye image buffers A / B (stereo_buffers=1, docs/buffer-index-map.md) */
#define VISFX_SURF_SCREEN_RIGHT		0x7
#define VISFX_SURF_SCREEN_RIGHT_B	0x8
/* one 3D texture level of depth slices, cpp 1 / 2 / 4, two slices per band */
#define VISFX_SURF_TEXTURE3D		0x5

struct drm_visfx_gem_create {
	__u32 domain;		/* VISFX_GEM_* */
	__u32 kind;		/* VISFX_SURF_*, CARD only */
	__u32 width;		/* CARD: pixels; SYSTEM: 0 */
	__u32 height;		/* CARD: rows; SYSTEM: 0 */
	__u64 size;		/* SYSTEM: bytes in; CARD: bytes out */
	__u32 handle;		/* out */
	__u32 bmap;		/* out, CARD: buffer map descriptor */
	__u32 fmt;		/* out, CARD: 2D format code */
	__u32 cpp;		/* in, VISFX_SURF_TEXTURE*: bytes per texel, else 0 */
	__u32 depth;		/* in, VISFX_SURF_TEXTURE3D: slices, else 0 */
	__u32 pad;
};

struct drm_visfx_gem_info {
	__u32 handle;
	__u32 domain;		/* out */
	__u64 size;		/* out */
	__u32 bmap;		/* out */
	__u32 fmt;		/* out */
	__u32 width;		/* out, CARD: pixels (screen: current mode) */
	__u32 height;		/* out */
};

/*
 * DRM_VISFX_SUBMIT: ndw words of packets; an invalid header or register
 * range fails the whole submission with -EINVAL before anything is written.
 * The engine state is shared: when another client (or the kernel's own 2D
 * work) used the card since this client's last submission, the kernel
 * writes the restore stream (the client's full state, same grammar) first.
 */
struct drm_visfx_submit {
	__u64 words;		/* user pointer to __u32[ndw] */
	__u32 ndw;
	__u32 flags;		/* VISFX_SUBMIT_* */
	__u64 restore;		/* user pointer to __u32[restore_ndw], may be 0 */
	__u32 restore_ndw;
	__u32 pad;
};

/* every submission is committed (0xe43038); kept for compatibility */
#define VISFX_SUBMIT_FLUSH		0x1

/*
 * DRM_VISFX_XFER: pixel rectangle between a SYSTEM object (pitch in bytes,
 * 32 bpp 0x00RRGGBB host order rows) and a CARD object or the screen
 * (handle 0).
 */
#define VISFX_XFER_TO_CARD		0x0
#define VISFX_XFER_TO_HOST		0x1
/* or'ed in: 32 bit words as they are (depth / stencil), no colour masking */
#define VISFX_XFER_RAW			0x100

struct drm_visfx_xfer {
	__u32 direction;	/* VISFX_XFER_* */
	__u32 card_handle;	/* 0: visible screen */
	__u32 host_handle;
	__u32 host_pitch;
	__u64 host_offset;
	__u16 x, y, width, height;
};

/*
 * DRM_VISFX_READ_REGS: values of result registers, read back after the
 * stream is idle (occlusion / visibility results 0xd21804..0xd21810,
 * 0xd21840, counters 0xd21900..0xd2190c; others are refused).
 */
#define VISFX_READ_REGS_MAX		16

struct drm_visfx_read_regs {
	__u64 regs;		/* user pointer to __u32[count] register offsets */
	__u64 values;		/* user pointer to __u32[count], out */
	__u32 count;
	__u32 pad;
};

/*
 * DRM_VISFX_ATTR (DRM master): display attribute table entry index 0..7,
 * the per pixel nibble of the attribute planes selects it.  attr goes to
 * 0x800300 + 4 index, dbuf to 0x800340 + 4 index (bit 0: image buffer
 * shown: the hardware double buffer swap, docs/dbuf.md); with
 * VISFX_ATTR_SCANWIN the swap waits for the beam outside rows y1..y2
 * (0xac1024, tear free).  VISFX_ATTR_SET_STEREO switches frame sequential
 * stereo (0x800048, docs/stereo.md); index is then ignored.
 */
#define VISFX_ATTR_SET_ATTR		0x1
#define VISFX_ATTR_SET_DBUF		0x2
#define VISFX_ATTR_SCANWIN		0x4
#define VISFX_ATTR_SET_STEREO		0x8

struct drm_visfx_attr {
	__u32 index;
	__u32 flags;		/* VISFX_ATTR_* */
	__u32 attr;
	__u32 dbuf;
	__u16 y1, y2;		/* VISFX_ATTR_SCANWIN: window rows */
	__u32 stereo;		/* VISFX_ATTR_SET_STEREO: 1 on, 0 off */
};

#define DRM_IOCTL_VISFX_GETPARAM	DRM_IOWR(DRM_COMMAND_BASE + DRM_VISFX_GETPARAM, struct drm_visfx_getparam)
#define DRM_IOCTL_VISFX_GEM_CREATE	DRM_IOWR(DRM_COMMAND_BASE + DRM_VISFX_GEM_CREATE, struct drm_visfx_gem_create)
#define DRM_IOCTL_VISFX_GEM_INFO	DRM_IOWR(DRM_COMMAND_BASE + DRM_VISFX_GEM_INFO, struct drm_visfx_gem_info)
#define DRM_IOCTL_VISFX_SUBMIT		DRM_IOW(DRM_COMMAND_BASE + DRM_VISFX_SUBMIT, struct drm_visfx_submit)
#define DRM_IOCTL_VISFX_WAIT_IDLE	DRM_IO(DRM_COMMAND_BASE + DRM_VISFX_WAIT_IDLE)
#define DRM_IOCTL_VISFX_XFER		DRM_IOW(DRM_COMMAND_BASE + DRM_VISFX_XFER, struct drm_visfx_xfer)
#define DRM_IOCTL_VISFX_READ_REGS	DRM_IOW(DRM_COMMAND_BASE + DRM_VISFX_READ_REGS, struct drm_visfx_read_regs)
#define DRM_IOCTL_VISFX_ATTR		DRM_IOW(DRM_COMMAND_BASE + DRM_VISFX_ATTR, struct drm_visfx_attr)

#if defined(__cplusplus)
}
#endif

#endif
