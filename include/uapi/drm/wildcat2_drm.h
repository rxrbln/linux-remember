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
#define DRM_WILDCAT2_GEM_INFO	0x05
#define DRM_WILDCAT2_QUERY	0x06
#define DRM_WILDCAT2_READ_PIXELS	0x07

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
#define WILDCAT2_PARAM_UCODE_WORDS	12	/* main segment words: the build (3543 XP, 3545 W2K) */
#define WILDCAT2_PARAM_ACCUM		13	/* location word of the screen sized accumulation buffer, 0: none */
#define WILDCAT2_PARAM_PLANES		14	/* frame buffer planes per pixel: 128, or 96 without alpha */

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
/*
 * Then the CPU accesses the aperture: the board answers a read of the
 * address it read last from a buffer that engine writes do not update; one
 * read of another address refreshes it (XVR-500).
 */
#define WILDCAT2_WAIT_CPU	2

struct drm_wildcat2_wait {
	__u32 flags;
	__u32 timeout_ms;
};

/*
 * Read back: the stream (e.g. a screen-to-host read 41f81000) is sent, then
 * count words are collected through the read-back port.
 */
/*
 * glReadPixels on the engine (docs/wildcat2/FEATURES-NOTES.md section 7): the
 * kernel sends the read block for op and returns its data, rows bottom
 * first, w * bpp bytes each without padding; byte formats as the byte
 * stream, 32 bit depth as native words.
 */
struct drm_wildcat2_read_pixels {
	__u32 op;		/* 41xx8002 colour, 43001002 depth, 4400a002 stencil ub */
	__u32 g1_0;		/* g1[0] of the read: the GL state without bit 18 */
	__u32 g4_9;		/* buffer select */
	__u16 x, y;		/* screen column of the left, screen row of the bottom row */
	__u16 w, h;
	__u64 data;		/* user pointer, w * h * bpp bytes */
};

struct drm_wildcat2_read {
	__u64 words;		/* user pointer to __u32 command words */
	__u32 count;		/* command words */
	__u32 nread;		/* words to read */
	__u64 data;		/* user pointer to __u32[nread] */
};

/*
 * A buffer in the frame buffer aperture.  flags 0 allocates above the
 * frame buffer layout; a region selects a buffer of the current layout
 * instead (size ignored): the two screens the 3D engine renders into and
 * the display shows (a KMS frame buffer of one is presented by switching
 * the buffer select planes), or the 32 bit depth/stencil buffer.
 */
#define WILDCAT2_GEM_SCREEN_A	1
#define WILDCAT2_GEM_SCREEN_B	2
#define WILDCAT2_GEM_DEPTH	3
/*
 * Texture memory (not CPU visible): 2 KiB pages in one of two banks, bus =
 * the word address with the bank in bit 31 as the texture registers take
 * it (TEXTURE-NOTES).  The bank goes in bits 8..9: 0, 1, or 2 for either.
 */
#define WILDCAT2_GEM_TEXTURE	4
#define WILDCAT2_GEM_BANK(b)	((b) << 8)

struct drm_wildcat2_gem_create {
	__u64 size;		/* in: bytes, out: rounded */
	__u32 flags;		/* 0, WILDCAT2_GEM_SCREEN_A/B, _DEPTH or _TEXTURE | _BANK(b) */
	__u32 handle;		/* out */
	__u64 bus;		/* out: address for the engine and the display, 0 for flags 0:
				 * system memory for the CPU only */
	__u64 mmap_offset;	/* out: for mmap on the DRM fd */
	__u64 map_delta;	/* out: the buffer starts this far into the mapping */
};

/* an object opened by name (DRI2): its size, region, addresses */
/*
 * Occlusion test (FEATURES-NOTES 10): the units keep sticky "fragment passed"
 * flags, cleared by the state image and the begin block of the stream.  After
 * BEGIN the kernel reads them after every SUBMIT of this file; END returns
 * whether any fragment passed since BEGIN.
 */
#define WILDCAT2_QUERY_BEGIN	1
#define WILDCAT2_QUERY_END	2

struct drm_wildcat2_query {
	__u32 op;		/* in: WILDCAT2_QUERY_BEGIN or _END */
	__u32 result;		/* out (END): 1 when a fragment passed, else 0 */
};

struct drm_wildcat2_gem_info {
	__u32 handle;		/* in */
	__u32 region;		/* out: WILDCAT2_GEM_SCREEN_A/B, _DEPTH or 0 */
	__u64 size;		/* out */
	__u64 bus;		/* out */
	__u64 mmap_offset;	/* out */
	__u64 map_delta;	/* out: the buffer starts this far into the mapping */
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
#define DRM_IOCTL_WILDCAT2_GEM_INFO \
	DRM_IOWR(DRM_COMMAND_BASE + DRM_WILDCAT2_GEM_INFO, struct drm_wildcat2_gem_info)
#define DRM_IOCTL_WILDCAT2_QUERY \
	DRM_IOWR(DRM_COMMAND_BASE + DRM_WILDCAT2_QUERY, struct drm_wildcat2_query)
#define DRM_IOCTL_WILDCAT2_READ_PIXELS \
	DRM_IOW(DRM_COMMAND_BASE + DRM_WILDCAT2_READ_PIXELS, struct drm_wildcat2_read_pixels)

#if defined(__cplusplus)
}
#endif

#endif
