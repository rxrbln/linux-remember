/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * UAPI for the Trident 3DImage 9750/9850 render-only DRM driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Render-only (no KMS): modesetting is done by the UMS DDX; this driver
 * manages VRAM buffer objects and submits graphics-engine command streams.
 */
#ifndef __UAPI_TRIDENT_DRM_H__
#define __UAPI_TRIDENT_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_TRIDENT_GEM_NEW		0x00
#define DRM_TRIDENT_GEM_MMAP		0x01
#define DRM_TRIDENT_GEM_INFO		0x02
#define DRM_TRIDENT_SUBMIT		0x03
#define DRM_TRIDENT_WAIT		0x04

/* placement domains */
#define TRIDENT_GEM_DOMAIN_VRAM		0x1	/* on-card VRAM (BAR0)	*/
#define TRIDENT_GEM_DOMAIN_GART		0x2	/* system/AGP (future)	*/

struct drm_trident_gem_new {
	__u64 size;		/* in: bytes (page-rounded)		*/
	__u32 domain;		/* in: TRIDENT_GEM_DOMAIN_*		*/
	__u32 align;		/* in: alignment (0 = PAGE_SIZE)	*/
	__u32 handle;		/* out: GEM handle			*/
	__u32 pad;
	__u64 gpu_addr;		/* out: engine-visible address (VRAM off)*/
};

struct drm_trident_gem_mmap {
	__u32 handle;		/* in					*/
	__u32 pad;
	__u64 offset;		/* out: fake mmap offset for the BO	*/
};

struct drm_trident_gem_info {
	__u32 handle;		/* in					*/
	__u32 pad;
	__u64 size;		/* out					*/
	__u64 gpu_addr;		/* out					*/
};

/*
 * SUBMIT replays a graphics-engine command stream to the MMIO command FIFO
 * (the non-AGP direct-submit path).  The stream is an array of 32-bit words
 * stored in a GEM BO: each record is { reg_off (BAR1 offset, e.g. 0x2120),
 * value }.  The kernel throttles on the FIFO-full status bit and fences on
 * engine idle.  (A later AGP pushbuffer path can supersede this.)
 */
struct drm_trident_submit {
	__u32 cmd_handle;	/* in: GEM BO holding the record stream	*/
	__u32 nr_records;	/* in: number of {reg,val} pairs	*/
	__u32 bo_count;		/* in: referenced BO handles following	*/
	__u32 pad;
	__u64 bo_handles;	/* in: ptr to u32[bo_count]		*/
	__u64 fence;		/* out: fence seqno			*/
};

struct drm_trident_wait {
	__u64 fence;		/* in: seqno to wait for		*/
	__s64 timeout_ns;	/* in: <0 = infinite			*/
};

#define DRM_IOCTL_TRIDENT_GEM_NEW \
	DRM_IOWR(DRM_COMMAND_BASE + DRM_TRIDENT_GEM_NEW, struct drm_trident_gem_new)
#define DRM_IOCTL_TRIDENT_GEM_MMAP \
	DRM_IOWR(DRM_COMMAND_BASE + DRM_TRIDENT_GEM_MMAP, struct drm_trident_gem_mmap)
#define DRM_IOCTL_TRIDENT_GEM_INFO \
	DRM_IOWR(DRM_COMMAND_BASE + DRM_TRIDENT_GEM_INFO, struct drm_trident_gem_info)
#define DRM_IOCTL_TRIDENT_SUBMIT \
	DRM_IOWR(DRM_COMMAND_BASE + DRM_TRIDENT_SUBMIT, struct drm_trident_submit)
#define DRM_IOCTL_TRIDENT_WAIT \
	DRM_IOW(DRM_COMMAND_BASE + DRM_TRIDENT_WAIT, struct drm_trident_wait)

#if defined(__cplusplus)
}
#endif

#endif /* __UAPI_TRIDENT_DRM_H__ */
