/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * HP VISUALIZE-FX5/FX10 DRM driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#ifndef VISFX_DRV_H
#define VISFX_DRV_H

#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/spinlock.h>
#include <linux/i2c.h>
#include <linux/i2c-algo-bit.h>

#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_encoder.h>
#include <drm/drm_gem.h>
#include <drm/drm_mm.h>
#include <drm/drm_plane.h>

#include "visfx_regs.h"

#define DRIVER_NAME	"visfx"
#define DRIVER_DESC	"HP VISUALIZE-FX5/FX10"

struct drm_color_lut;
struct drm_display_mode;
struct drm_mode_create_dumb;
struct sti_struct;

/* a buffer map descriptor and the matching 2D source/destination format */
struct visfx_surface {
	u32 bmap;
	u32 fmt;
};

struct visfx_layout {
	u32 n, size, align, fmt, kind;
};

struct visfx_timing {
	u32 w, h, pll0, pll1, htim, vtim, output, r58, r48;
	u32 attr_bmap, console_bmap;
	u8 source;
};

#define VISFX_TIMING_ROM	0
#define VISFX_TIMING_FLASH	1
#define VISFX_TIMING_SETMON	2
#define VISFX_TIMING_GEN	3
#define VISFX_NUM_MON_RECORDS	3

#define VISFX_NUM_STATIC	5
#define VISFX_CARD_MEM_MAX	(0x8000ULL << 12)
/* fbm table index (docs/buffer-index-map.md) */
#define VISFX_STATIC_ATTR	0	/* 0x800244 */
#define VISFX_STATIC_IMAGE	1	/* 0x800320, image A */
#define VISFX_STATIC_CLIP	2	/* 0x92113c */
#define VISFX_STATIC_OVERLAY	3	/* 0x800270 */
#define VISFX_STATIC_IMAGE_B	4	/* 0x800324, image B */

/* screen object ids: bit 0 = double buffer half, bit 1 = right eye */
#define VISFX_SCREEN_A		0
#define VISFX_SCREEN_B		1
#define VISFX_SCREEN_RIGHT	2
#define VISFX_SCREEN_RIGHT_B	3
#define VISFX_NUM_SCREENS	4

struct visfx_device {
	struct drm_device drm;
	struct pci_dev *pdev;
	struct sti_struct *sti;

	void __iomem *regs;
	void __iomem *fbwin;	/* debug_regs=1 only */
	void *dma_buf;		/* 32 KB DMA read back ring (dma=0: none) */
	dma_addr_t dma_addr;
	bool dma_failed;		/* a DMA read back failed: PIO from then on */
	resource_size_t fb_phys;

	u16 width, height;	/* current mode */
	u16 max_w, max_h;	/* largest mode, static buffer size */
	struct visfx_timing *timings;
	unsigned int num_timings;
	int cur_timing;
	u32 cfg_boot, cfg_outputs;	/* B2_CFG at load, the output bits kept */
	struct visfx_surface screen;
	struct visfx_surface screen_b;	/* pageflip=1: image buffer B (fbm 4) */
	struct visfx_surface right[2];	/* stereo_buffers=1: fbm 5 / 6, right eye A / B */
	struct drm_mm_node right_node[2];
	u32 screen_cpp;
	u32 mon_rec;		/* boot monitor record in STI region 0, 0: none */

	/* serialises the 2D engine and the FIFO window between KMS and clients */
	struct mutex hw_lock;
	u32 fifo_free;
	u32 fifo_ptr;
	bool stream_pending;
	/* 64 bit window stores: words paired, bursts of them (store64 / 64 bit kernels) */
	u64 fifo_q[64];
	u32 fifo_nq, fifo_qptr;
	u32 fifo_half;
	bool fifo_half_valid;
	/* submission statistics (debugfs visfx_status) */
	u64 st_words, st_waits, st_wait_ns;
	u64 st_flips, st_flips_async, st_uploads;
	/* last client whose state the engine holds, NULL after kernel 2D work */
	struct drm_file *ctx_owner;
	bool dead;
	bool resetting;
	int irq;
	spinlock_t irq_lock;
	u8 video_ctrl;
	u32 dbg_off, dbg_val;	/* debugfs visfx_reg, last access */
	bool dbg_write;

	/* card memory in 4 KB units */
	struct mutex mm_lock;
	struct drm_mm card_mm;
	struct drm_mm_node mm_head;
	/* fbmSetupStaticBuffers fbm 0..4: attributes, image A, clip planes, overlay, image B */
	struct drm_mm_node statics[VISFX_NUM_STATIC];
	struct visfx_surface static_surf[VISFX_NUM_STATIC];
	u64 card_mem;

	struct drm_plane primary;
	struct drm_plane cursor;
	struct drm_plane overlay;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	struct i2c_adapter ddc;
	struct i2c_algo_bit_data ddc_bit;
	u32 ddc_cfg, ddc_ops;
};

struct visfx_card_bo {
	struct drm_gem_object base;
	struct drm_mm_node node;
	struct visfx_surface surf;
	u32 kind, width, height;
	bool screen;		/* VISFX_SURF_SCREEN: vfx->screen, no allocation */
	u8 screen_id;		/* VISFX_SCREEN_* of a screen object */
};

#define to_visfx_card_bo(obj)	container_of(obj, struct visfx_card_bo, base)

static inline struct visfx_device *to_visfx(struct drm_device *drm)
{
	return container_of(drm, struct visfx_device, drm);
}

static inline u32 visfx_rd(struct visfx_device *vfx, u32 reg)
{
	return __raw_readl(vfx->regs + reg);
}

static inline void visfx_wr(struct visfx_device *vfx, u32 reg, u32 val)
{
	__raw_writel(val, vfx->regs + reg);
}

/* region 0 flash: byte loads only, as the ROM reads it (ldb) */
static inline u32 visfx_flash_rd(struct visfx_device *vfx, u32 off)
{
	return __raw_readb(vfx->regs + off) << 24 | __raw_readb(vfx->regs + off + 1) << 16 |
	       __raw_readb(vfx->regs + off + 2) << 8 | __raw_readb(vfx->regs + off + 3);
}

/* ROM: every write to the sys region is mirrored to 0x6415e0 */
static inline void visfx_wr_sys(struct visfx_device *vfx, u32 reg, u32 val)
{
	visfx_wr(vfx, reg, val);
	visfx_wr(vfx, VISFX_SYS_MIRROR, val);
}

/* 32 bit kernels: two ordered word stores, as X sends the port's edge words */
#ifndef CONFIG_64BIT
extern bool visfx_store64;
void visfx_fstd(void __iomem *addr, u64 val);
void visfx_fstd_burst(void __iomem *addr, const u64 *q, unsigned int n);
#endif

static inline bool visfx_fifo_wide_stores(void)
{
#ifdef CONFIG_64BIT
	return true;
#else
	return visfx_store64;
#endif
}

static inline void visfx_wr64(struct visfx_device *vfx, u32 reg, u64 val)
{
#ifdef CONFIG_64BIT
	__raw_writeq(val, vfx->regs + reg);
#else
	if (visfx_store64) {
		visfx_fstd(vfx->regs + reg, val);
		return;
	}
	__raw_writel(val >> 32, vfx->regs + reg);
	__raw_writel(val, vfx->regs + reg + 4);
#endif
}

/* visfx_hw.c */
int visfx_hw_init(struct visfx_device *vfx);
int visfx_hw_reset(struct visfx_device *vfx);
int visfx_ioctl_attr(struct drm_device *drm, void *data, struct drm_file *file);
int visfx_wait_idle(struct visfx_device *vfx);
int visfx_fifo_reserve(struct visfx_device *vfx, unsigned int n);
int visfx_screen_surface(struct visfx_device *vfx);
u32 visfx_mon_record_addr(unsigned int i);
bool visfx_mon_valid(struct visfx_device *vfx, u32 rec);
void visfx_find_mon_record(struct visfx_device *vfx);
int visfx_sti_reg_write(struct visfx_device *vfx, u32 reg, u32 val);

/* visfx_mode.c */
int visfx_modes_init(struct visfx_device *vfx);
void visfx_modes_fini(struct visfx_device *vfx);
void visfx_timing_to_mode(const struct visfx_timing *t, struct drm_display_mode *m);
bool visfx_mode_listed(const struct visfx_device *vfx, unsigned int idx, int vrefresh);
int visfx_ddc_init(struct visfx_device *vfx);
bool visfx_ddc_enabled(void);
void visfx_outputs_add(struct visfx_device *vfx, u32 bits);
#define VISFX_CFG_FP_EN		BIT(16)
#define VISFX_CFG_DUAL_MON	BIT(17)
int visfx_mode_find(struct visfx_device *vfx, const struct drm_display_mode *m);
int visfx_mode_program(struct visfx_device *vfx, unsigned int idx, bool console);
bool visfx_console_layout(struct visfx_device *vfx);
bool visfx_xinit_wanted(void);
int visfx_fill_rect(struct visfx_device *vfx, const struct visfx_surface *dst,
		    u32 x, u32 y, u32 w, u32 h, u32 pixel);
int visfx_fill_rect_mask(struct visfx_device *vfx, const struct visfx_surface *dst,
			 u32 x, u32 y, u32 w, u32 h, u32 pixel, u32 pmask);
int visfx_upload_rect(struct visfx_device *vfx, const struct visfx_surface *dst,
		      u32 x, u32 y, u32 w, u32 h, const void *src, u32 pitch,
		      u32 drm_format);
void visfx_set_video(struct visfx_device *vfx, u8 ctrl);
void visfx_load_lut(struct visfx_device *vfx, unsigned int lut,
		    const struct drm_color_lut *c, unsigned int n);

/* visfx_gem.c */
struct drm_gem_object *visfx_gem_create_object(struct drm_device *drm, size_t size);
void visfx_shmem_sync(struct drm_gem_object *obj, void *vaddr, size_t off, size_t len);
int visfx_dumb_create(struct drm_file *file, struct drm_device *drm,
		      struct drm_mode_create_dumb *args);
int visfx_surface_layout(u32 type, u32 cpp, u32 w, u32 h, struct visfx_layout *l);
int visfx_surface_layout3(u32 type, u32 cpp, u32 w, u32 h, u32 depth, struct visfx_layout *l);
u32 visfx_bmap(u64 offset, const struct visfx_layout *l);
int visfx_card_mm_init(struct visfx_device *vfx);
bool visfx_stereo_buffers(struct visfx_device *vfx);
const struct visfx_surface *visfx_screen_by_id(struct visfx_device *vfx, unsigned int id);
void visfx_card_mm_fini(struct visfx_device *vfx);
struct visfx_card_bo *visfx_card_bo(struct drm_gem_object *obj);
const struct visfx_surface *visfx_bo_surface(struct visfx_device *vfx,
					     const struct visfx_card_bo *bo, u32 *w, u32 *h);
int visfx_ioctl_gem_create(struct drm_device *drm, void *data, struct drm_file *file);
int visfx_ioctl_gem_info(struct drm_device *drm, void *data, struct drm_file *file);

/* visfx_submit.c */
int visfx_direct_begin(struct visfx_device *vfx);
void visfx_ctx_forget(struct visfx_device *vfx, struct drm_file *file);
int visfx_ioctl_submit(struct drm_device *drm, void *data, struct drm_file *file);
int visfx_ioctl_wait_idle(struct drm_device *drm, void *data, struct drm_file *file);
int visfx_ioctl_xfer(struct drm_device *drm, void *data, struct drm_file *file);
int visfx_ioctl_read_regs(struct drm_device *drm, void *data, struct drm_file *file);

/* visfx_cursor.c */
bool visfx_cursor_enabled(void);
int visfx_cursor_init(struct visfx_device *vfx);

/* visfx_dma.c */
int visfx_dma_init(struct visfx_device *vfx);
void visfx_dma_fini(struct visfx_device *vfx);
bool visfx_dma_usable(struct visfx_device *vfx, const struct visfx_surface *src);
int visfx_dma_download(struct visfx_device *vfx, const struct visfx_surface *src,
		       u32 x, u32 y, u32 w, u32 h, u8 *dst, u32 pitch);

/* visfx_overlay.c */
bool visfx_overlay_enabled(struct visfx_device *vfx);
int visfx_overlay_hw_init(struct visfx_device *vfx);
int visfx_overlay_init(struct visfx_device *vfx);
void visfx_overlay_lut(struct visfx_device *vfx, const struct drm_color_lut *c, unsigned int n);

/* visfx_debugfs.c */
void visfx_debugfs_init(struct visfx_device *vfx);

/* visfx_irq.c */
int visfx_irq_init(struct visfx_device *vfx);
void visfx_irq_fini(struct visfx_device *vfx);
void visfx_irq_enable(struct visfx_device *vfx);
int visfx_enable_vblank(struct drm_crtc *crtc);
void visfx_disable_vblank(struct drm_crtc *crtc);

/* visfx_kms.c */
int visfx_kms_init(struct visfx_device *vfx);

#endif
