/* SPDX-License-Identifier: (GPL-2.0-only WITH Linux-syscall-note) OR MIT */
/*
 * 3Dlabs Wildcat II DRM interface
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#ifndef _UAPI_WILDCAT2_DRM_H_
#define _UAPI_WILDCAT2_DRM_H_

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_WILDCAT2_GETPARAM	0x00
#define DRM_WILDCAT2_SUBMIT	0x01
#define DRM_WILDCAT2_WAIT	0x02
#define DRM_WILDCAT2_READ	0x03
#define DRM_WILDCAT2_GEM_CREATE	0x04

#define WILDCAT2_PARAM_FAMILY		1	/* configuration block family: 0..2 Wildcat II */
#define WILDCAT2_PARAM_CLASS		2	/* 1 Wildcat Pro, 2 07a1, 3 07a2 (XVR-500) */
#define WILDCAT2_PARAM_MEMSIZE		3	/* board memory, bytes */
#define WILDCAT2_PARAM_UNITS		4
#define WILDCAT2_PARAM_UCODE		5	/* 1: geometry microcode loaded */
#define WILDCAT2_PARAM_LAYOUT_FRONT	6	/* frame buffer layout of the current mode, bus addresses */
#define WILDCAT2_PARAM_LAYOUT_BACK	7
#define WILDCAT2_PARAM_LAYOUT_DEPTH	8	/* 32 bit depth/stencil */
#define WILDCAT2_PARAM_LAYOUT_AUX	9	/* role unknown */
#define WILDCAT2_PARAM_LAYOUT_PITCH	10	/* pixels */
#define WILDCAT2_PARAM_LAYOUT_SIZE	11	/* width << 16 | height */

struct drm_wildcat2_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;
};

/*
 * Command stream words for the FIFO, as the vendor drivers send them (after
 * the microcode load, rasteriser packets come in 0x0040nnnn blocks).
 */
struct drm_wildcat2_submit {
	__u64 words;		/* user pointer to __u32 */
	__u32 count;		/* words */
	__u32 flags;
};

#define WILDCAT2_WAIT_IDLE	1	/* FIFO drained and the engine idle */

struct drm_wildcat2_wait {
	__u32 flags;
	__u32 timeout_ms;
};

/*
 * Read back: the stream (e.g. a screen-to-host read 41f81000) is sent, then
 * count words are collected through the read-back port.
 */
struct drm_wildcat2_read {
	__u64 words;		/* user pointer to __u32 command words */
	__u32 count;		/* command words */
	__u32 nread;		/* words to read */
	__u64 data;		/* user pointer to __u32[nread] */
};

/*
 * A buffer in the frame buffer aperture: render target, texture or scanout
 * (a KMS frame buffer of such a buffer, XRGB8888 with the pitch of the mode
 * layout, is scanned out directly).
 */
struct drm_wildcat2_gem_create {
	__u64 size;		/* in: bytes, out: rounded */
	__u32 flags;		/* 0 */
	__u32 handle;		/* out */
	__u64 bus;		/* out: address for the engine and the display */
	__u64 mmap_offset;	/* out: for mmap on the DRM fd */
};

#define DRM_IOCTL_WILDCAT2_GETPARAM \
	DRM_IOWR(DRM_COMMAND_BASE + DRM_WILDCAT2_GETPARAM, struct drm_wildcat2_getparam)
#define DRM_IOCTL_WILDCAT2_SUBMIT \
	DRM_IOW(DRM_COMMAND_BASE + DRM_WILDCAT2_SUBMIT, struct drm_wildcat2_submit)
#define DRM_IOCTL_WILDCAT2_WAIT \
	DRM_IOW(DRM_COMMAND_BASE + DRM_WILDCAT2_WAIT, struct drm_wildcat2_wait)
#define DRM_IOCTL_WILDCAT2_READ \
	DRM_IOW(DRM_COMMAND_BASE + DRM_WILDCAT2_READ, struct drm_wildcat2_read)
#define DRM_IOCTL_WILDCAT2_GEM_CREATE \
	DRM_IOWR(DRM_COMMAND_BASE + DRM_WILDCAT2_GEM_CREATE, struct drm_wildcat2_gem_create)

#if defined(__cplusplus)
}
#endif

#endif
