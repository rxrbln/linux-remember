/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Trident 3DImage 9750/9850 render-only DRM driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#ifndef __TRIDENT_DRV_H__
#define __TRIDENT_DRV_H__

#include <linux/io.h>
#include <linux/mutex.h>
#include <drm/drm_device.h>
#include <drm/drm_gem.h>
#include <drm/drm_mm.h>

#include "trident_regs.h"

struct trident_device {
	struct drm_device drm;
	struct pci_dev *pdev;

	void __iomem *mmio;		/* BAR1: VGA + graphics engine	*/
	void __iomem *mmio_vram;	/* BAR0: VRAM, CPU WC mapping	*/
	resource_size_t vram_base;	/* BAR0 physical		*/
	resource_size_t vram_size;	/* detected usable VRAM		*/

	struct drm_mm vram_mm;		/* VRAM range allocator		*/
	struct mutex vram_lock;

	struct mutex fifo_lock;		/* serialises engine submits	*/
	u32 fence_seqno;		/* last submitted/completed	*/
};

#define to_trident(ddev) container_of(ddev, struct trident_device, drm)

/* VRAM-backed GEM object */
struct trident_bo {
	struct drm_gem_object base;
	struct drm_mm_node vram;	/* offset/size within BAR0	*/
	bool pinned;
};

#define to_trident_bo(obj) container_of(obj, struct trident_bo, base)

/* register access (BAR1) */
static inline u32 tr_rd(struct trident_device *tdev, u32 reg)
{
	return ioread32(tdev->mmio + reg);
}

static inline void tr_wr(struct trident_device *tdev, u32 reg, u32 val)
{
	iowrite32(val, tdev->mmio + reg);
}

/* VGA-extension register helpers (SR/CR/GR index+data in the BAR1 window) */
u8 trident_vga_rd(struct trident_device *tdev, u16 port);
void trident_vga_wr(struct trident_device *tdev, u16 port, u8 val);
u8 trident_sr_rd(struct trident_device *tdev, u8 idx);
void trident_sr_wr(struct trident_device *tdev, u8 idx, u8 val);

/* engine */
int trident_engine_idle(struct trident_device *tdev, long timeout_us);

/* bo */
struct trident_bo *trident_bo_create(struct trident_device *tdev, u64 size,
				     u32 align, u32 domain);
int trident_gem_dumb_create(struct drm_file *file, struct drm_device *dev,
			    struct drm_mode_create_dumb *args);

/* ioctls */
extern const struct drm_ioctl_desc trident_ioctls[];
extern const int trident_num_ioctls;

#endif /* __TRIDENT_DRV_H__ */
