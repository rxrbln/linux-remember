/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * 3Dlabs Wildcat II DRM driver
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#ifndef WILDCAT2_DRV_H
#define WILDCAT2_DRV_H

#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/pci.h>

#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_encoder.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_mm.h>
#include <drm/drm_plane.h>

#include "wildcat2_hw.h"

#define DRIVER_NAME	"wildcat2"
#define DRIVER_DESC	"3Dlabs Wildcat II"

#define WC2_DMA_BUFS	4
#define WC2_DMA_BYTES	(256 * 1024)

struct wc2_dma_buf {
	__le32 *cpu;			/* command words, little-endian */
	dma_addr_t bus;
};

struct wc2_dma {
	bool ready;			/* memory and engine set up (self test included) */
	bool on;			/* SUBMIT goes by DMA */
	bool dead;			/* a chain stalled: no engine access until a bus reset */
	bool since_pio;			/* DMA went out since the last flush */
	bool resync;			/* PIO went out since the last DMA */
	struct wc2_dma_buf buf[WC2_DMA_BUFS];
	void *desc;			/* descriptors: per buffer, resync, flush */
	dma_addr_t desc_bus;
	__le32 *scratch;		/* target of the 0x4010 transfers */
	dma_addr_t scratch_bus;
	unsigned int next;		/* buffer filled last */
	int busy;			/* buffer in flight, -1 none */
	u32 busy_last;			/* its last descriptor */
};

struct wc2_device {
	struct drm_device drm;
	struct pci_dev *pdev;

	void __iomem *regs;		/* register BAR */
	void __iomem *vram;		/* frame buffer aperture, write combined */
	resource_size_t vram_size;	/* aperture bytes */
	pci_bus_addr_t vram_bus;	/* bus address the display engine uses */
	int bar_fb, bar_regs, bar_burst;

	struct wc2_hw hw;
	bool fw_running;		/* firmware or a previous load left a mode up */

	struct drm_plane primary;
	struct drm_plane cursor;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;

	struct wc2_layout layout;	/* the buffers of the current mode */
	struct mutex hw_lock;		/* unit select, FIFO */
	u32 fifo_pos;			/* byte offset in the FIFO window */
	u32 fifo_free;			/* entries known free */
	bool ucode;			/* geometry microcode loaded */
	u32 ucode_words;		/* main segment length: identifies the build */
	bool open2d;			/* the 2D bracket of the kernel's context is open */
	int displayed;			/* screen the select planes show: 0 A, 1 B, -1 unknown */

	struct drm_mm tex_mm[2];	/* texture memory banks, bytes */
	u64 tex_used[2];
	bool tex_mm_ready;
	struct mutex tex_lock;

	struct wc2_dma dma;		/* command DMA (wildcat2_dma.c) */
};

struct wc2_bo {
	struct drm_gem_object base;
	struct drm_mm_node node;	/* texture memory pages */
	u32 region;			/* WILDCAT2_GEM_SCREEN_A/B, _DEPTH, _TEXTURE or 0 */
	u32 bank;			/* texture memory bank */
	u64 offset;			/* aperture offset of a layout region */
};

static inline struct wc2_bo *to_wc2_bo(struct drm_gem_object *obj)
{
	return container_of(obj, struct wc2_bo, base);
}

/* per open file */
struct wc2_file {
	bool query;			/* occlusion query active */
	bool passed;			/* a fragment passed since its begin */
};

#define WC2_NUM_IOCTLS	8
extern const struct drm_ioctl_desc wc2_ioctls[WC2_NUM_IOCTLS];

static inline struct wc2_device *to_wc2(struct drm_device *drm)
{
	return container_of(drm, struct wc2_device, drm);
}

static inline u32 wc2_rd(struct wc2_device *wdev, u32 off)
{
	return readl(wdev->regs + off);
}

static inline void wc2_wr(struct wc2_device *wdev, u32 off, u32 val)
{
	writel(val, wdev->regs + off);
}

int wc2_kms_init(struct wc2_device *wdev);
int wc2_engine_init(struct wc2_device *wdev);
int wc2_sync_read(struct wc2_device *wdev);

/* wildcat2_dma.c */
int wc2_dma_init(struct wc2_device *wdev);
void wc2_dma_fini(struct wc2_device *wdev);
int wc2_dma_idle(struct wc2_device *wdev);
int wc2_dma_submit(struct wc2_device *wdev, const u32 *w, u32 n);
int wc2_dma_submit_user(struct wc2_device *wdev, u64 uptr, u32 n);
int wc2_engine_surface(struct wc2_device *wdev, u32 w, u32 h);
int wc2_fifo_write(struct wc2_device *wdev, const u32 *w, u32 n);
int wc2_wait_idle(struct wc2_device *wdev, u32 timeout_us);
bool wc2_is_bo(struct drm_gem_object *obj);
u64 wc2_bo_bus(struct wc2_device *wdev, struct wc2_bo *bo);
void wc2_tex_init(struct wc2_device *wdev);
void wc2_tex_fini(struct wc2_device *wdev);
int wc2_ioctl_gem_create(struct drm_device *drm, void *data, struct drm_file *file);
int wc2_ioctl_gem_info(struct drm_device *drm, void *data, struct drm_file *file);

#endif
