/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * Private header of the 3Dlabs GLINT Gamma, Permedia 2 and Permedia 3 DRM
 * driver.
 *
 * Register usage follows the removed gamma DRM driver, the gamma DRI1 Mesa
 * driver, pm2fb, pm3fb, the xf86-video-glint X driver and, for the
 * Permedia 2, the TVP4020 Programmer's Reference Manual ("PRM p." = PDF
 * page).  Permedia 3 tags not in pm3fb.h or the X driver were taken from
 * the command words of the 3Dlabs Windows 2000 display driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#ifndef __GLINT_DRV_H__
#define __GLINT_DRV_H__

#include <linux/agp_backend.h>
#include <linux/dma-fence.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/pci.h>
#include <linux/timer.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_print.h>
#include <drm/glint_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#define DRIVER_AUTHOR		"René Rebe"
#define DRIVER_NAME		"glint"
#define DRIVER_DESC		"3Dlabs GLINT Gamma, Permedia 2 and Permedia 3"

#define DRIVER_MAJOR		1
#define DRIVER_MINOR		2
#define DRIVER_PATCHLEVEL	0

#define GLINT_MAX_RASTERIZERS	2
#define GLINT_DMA_SLOTS		8	/* one running, the others queued */
#define GLINT_DMA_SLOT_SIZE	(64 * 1024)
#define GLINT_DMA_SIZE		(GLINT_DMA_SLOTS * GLINT_DMA_SLOT_SIZE)
#define GLINT_MAX_CMD		4096	/* data dwords of one GLINT command */
#define GLINT_MAX_SUBMIT_BOS	65536
#define GLINT_MAX_SUBMIT_SIZE	(4 * 1024 * 1024)
#define GLINT_LOCKUP_TIMEOUT	(2 * HZ)
#define GLINT_MAX_SYNC		GLINT_MAX_RASTERIZERS

/* The Gamma translates DMA addresses through a table of 4 KiB pages */
#define GLINT_GPAGE_SHIFT	12
#define GLINT_GPAGE_SIZE	(1 << GLINT_GPAGE_SHIFT)
#define GLINT_PAGE_TABLE_SIZE	8192	/* as allocated by the DRI1 X server */
#define GLINT_PAGE_TABLE_LENGTH	2	/* GPageTableLength of the DRI1 driver */
#define GLINT_PTE_FLAGS		0x7

struct glint_dma_slot {
	void *cpu;
	u32 addr;		/* DMAAddress of the slot */
	u32 len;		/* bytes of the batch queued in the slot */
};

struct glint_device;
struct glint_submit;

enum glint_family {
	GLINT_FAMILY_GAMMA,
	GLINT_FAMILY_PERMEDIA2,
	GLINT_FAMILY_PERMEDIA2V,
	GLINT_FAMILY_PERMEDIA3,
};

/* Chip family specific parts, selected at probe */
struct glint_chip_ops {
	const char *name;
	int (*probe)(struct glint_device *gdev, struct pci_dev *pdev);
	void (*remove)(struct glint_device *gdev);
	int (*dma_init)(struct glint_device *gdev);
	void (*dma_hw_init)(struct glint_device *gdev);
	void (*dma_start)(struct glint_device *gdev, struct glint_dma_slot *slot);
	void (*emit_trailer)(struct glint_device *gdev, u64 seq);
	int (*irq_init)(struct glint_device *gdev);
	void (*irq_fini)(struct glint_device *gdev);
	void (*late_init)(struct glint_device *gdev);	/* optional, engine ready */
	/* Sync tags of the output FIFOs into sync_seq[], fence_lock and hw_lock held */
	void (*read_output)(struct glint_device *gdev);
	void (*drain_output)(struct glint_device *gdev);
	void (*reset_hw)(struct glint_device *gdev);	/* hw_lock held */
	int (*emit_reset)(struct glint_submit *s);
	int (*submit_parse)(struct glint_submit *s, const u32 *cmds, u32 ndw);
	u64 poll_min_ns;	/* fence poll interval, doubled while busy */
	u64 poll_max_ns;
};

struct glint_device {
	struct drm_device drm;
	struct ttm_device bdev;
	enum glint_family family;
	const struct glint_chip_ops *ops;

	void __iomem *mmio;	/* Gamma registers, MX register files behind */
	resource_size_t fb_base;
	resource_size_t fb_size;
	u64 lb_size;		/* per rasterizer */
	unsigned int num_rast;
	struct pci_dev *mx[GLINT_MAX_RASTERIZERS];
	struct pci_dev *fb_pdev;	/* MX whose aperture is used, else NULL */

	/* Command DMA: slots behind the Gamma page table */
	struct glint_dma_slot slot[GLINT_DMA_SLOTS];
	u32 *page_table;
	dma_addr_t page_table_bus;
	u32 slot_tail;		/* fill of the slot being built */
	u32 dma_control;	/* GDMAControl, AGP or PCI */

	/* AGP: the slots live at the top of the aperture */
	struct agp_bridge_data *agp_bridge;
	struct agp_memory *agp_mem;
	void *agp_cpu;
	u32 agp_bus;

	/* Batch sequence numbers, also the dma_fence seqno: queued batches are
	 * built, emitted ones started on the engine, retired ones synced
	 */
	spinlock_t fence_lock;
	u64 fence_context;
	u64 seq_queued;
	u64 seq_emitted;
	u64 seq_retired;
	u64 sync_seq[GLINT_MAX_SYNC];	/* batches reported per output FIFO */
	unsigned int num_sync;
	bool fifo_owned;	/* output FIFOs belong to the engine owner */
	struct list_head fence_list;
	wait_queue_head_t fence_queue;
	struct timer_list fence_timer;
	struct hrtimer idle_timer;
	u64 poll_ns;		/* current fence poll interval */
	u64 poll_min_ns;
	u64 poll_max_ns;
	unsigned long last_progress;
	struct work_struct reset_work;
	spinlock_t hw_lock;	/* DMA kick and FIFO access from irq */
	bool irq_requested;

	struct mutex submit_lock;

	/* DRM master owning the MMIO engine */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;

	/* Scanout area pinned at the start of the FB */
	struct glint_bo *reserve_bo;
	struct drm_file *reserve_owner;

	/* Pinned frame of the last flip, earlier ones released by flip_wq */
	struct glint_bo *scanout_bo;
	struct workqueue_struct *flip_wq;

	/* Kernel owned LB pixels, target of unset LB addresses */
	struct glint_bo *lb_dummy;
	u64 reserve_size;	/* default scanout reservation */
	u32 device_id;		/* PCI vendor << 16 | device */

	/* Permedia 2: memory setup restored after a soft reset */
	u32 pm2_mem_control;
	u32 pm2_boot_address;
	u32 pm2_mem_config;
	/* Permedia 2 and 3: Sync fences through the output FIFO */
	u32 pm2_irq_mask;	/* IntFlags bit of the Sync interrupt, 0 polls */
	bool pm2_sync_data;	/* the next output FIFO word is Sync data */
	bool pm2_sync_intr;	/* Syncs of the trailer request the interrupt */

	/* Permedia 3: LocalMem* setup restored after a soft reset */
	u32 pm3_local_mem[5];
};

struct glint_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place place;
	u32 domain;
	u32 submit_flags;	/* scratch of the submission holding the lock */
};

struct glint_fence {
	struct dma_fence base;
	struct list_head node;
};

static inline struct glint_device *to_glint_device(struct drm_device *dev)
{
	return container_of(dev, struct glint_device, drm);
}

static inline struct glint_device *bdev_to_glint(struct ttm_device *bdev)
{
	return container_of(bdev, struct glint_device, bdev);
}

static inline struct glint_bo *to_glint_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct glint_bo, tbo.base);
}

static inline struct glint_bo *ttm_to_glint_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct glint_bo, tbo);
}

/* Byte offset of a validated buffer in the FB aperture or the LB */
static inline u64 glint_bo_offset(struct glint_bo *bo)
{
	return (u64)bo->tbo.resource->start << PAGE_SHIFT;
}

/* Two rasterizers interleave the scanlines, see GLINT_PARAM_FB_STRIDE */
struct glint_fb_layout {
	u32 stride;		/* aperture bytes per scanline */
	u32 pitch;		/* engine bytes per scanline */
};

struct glint_submit_bo {
	struct glint_bo *bo;
	u32 flags;
	u64 offset;		/* FB aperture or LB byte offset once placed */
};

struct glint_submit {
	struct glint_device *gdev;
	struct glint_submit_bo *bos;
	u32 nr_bos;
	bool emit;

	struct glint_fb_layout layout;
	bool layout_valid;
	u32 lb_dummy;		/* LB pixel address owned by the kernel */

	/* Current render target */
	bool has_color;
	bool has_depth;
	u32 fb_pprod;		/* FBReadMode bits owned by the kernel */
	u32 lb_pprod;		/* LBReadMode bits owned by the kernel */
	u32 lb_base;		/* LBWindowBase */

	/* Permedia 3 render target */
	u32 pm3_lb_mode;	/* LB*Mode width and Packed16 bits */
	u32 pm3_fb_addr;	/* FBWriteBufferAddr0 */
	u32 pm3_pitch;		/* pixels */
	u32 pm3_tex_size[2];	/* log2 height << 4 | log2 width per unit, 0 unbound */
	u32 pm3_tex_slots[2];	/* TextureBaseAddr slots bound per unit */
	u32 pm3_tex_rm0;	/* TextureReadMode0 */
	bool pm3_tex_share;	/* unit 1 reads the texture of unit 0 */
	bool pm3_tex_3d;	/* unit 0 reads a 3D texture with both units */
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define GLINT_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->gdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

				/* glint_drv.c */
bool glint_fb_layout(struct glint_device *gdev, struct glint_fb_layout *l);
extern const struct glint_chip_ops glint_gamma_ops;

				/* glint_dma.c */
int glint_dma_alloc_slots(struct glint_device *gdev, dma_addr_t *bus);
int glint_gamma_dma_init(struct glint_device *gdev);
void glint_gamma_dma_hw_init(struct glint_device *gdev);
void glint_gamma_dma_start(struct glint_device *gdev, struct glint_dma_slot *slot);
void glint_gamma_emit_trailer(struct glint_device *gdev, u64 seq);
void glint_gamma_reset_hw(struct glint_device *gdev);
void glint_dma_fini(struct glint_device *gdev);
bool glint_wait_fifo(struct glint_device *gdev, u32 n);
int glint_ring_begin(struct glint_device *gdev, unsigned int ndw);
void glint_ring_emit(struct glint_device *gdev, u32 dw);
void glint_ring_emit_data(struct glint_device *gdev, const u32 *data, unsigned int n);
void glint_ring_reg(struct glint_device *gdev, u32 tag, u32 val);
int glint_ring_kick(struct glint_device *gdev);
void glint_dma_start_pending(struct glint_device *gdev);
bool glint_dma_busy(struct glint_device *gdev);
int glint_wait_idle_locked(struct glint_device *gdev);
void glint_engine_reset(struct glint_device *gdev);

				/* glint_agp.c */
int glint_agp_init(struct glint_device *gdev);
void glint_agp_fini(struct glint_device *gdev);

				/* glint_irq.c */
void glint_fence_init(struct glint_device *gdev);
void glint_fence_fini(struct glint_device *gdev);
int glint_gamma_irq_init(struct glint_device *gdev);
void glint_gamma_irq_fini(struct glint_device *gdev);
void glint_gamma_read_output(struct glint_device *gdev);
void glint_gamma_drain_output(struct glint_device *gdev);
void glint_sync_reset(struct glint_device *gdev);
void glint_fence_process(struct glint_device *gdev);
struct dma_fence *glint_fence_create(struct glint_device *gdev, u64 seqno);
bool glint_seq_retired(struct glint_device *gdev, u64 seqno);
int glint_seq_wait(struct glint_device *gdev, u64 seqno);
void glint_fence_fail_all(struct glint_device *gdev);
void glint_drain_output(struct glint_device *gdev);

				/* glint_ttm.c */
int glint_ttm_init(struct glint_device *gdev);
void glint_ttm_fini(struct glint_device *gdev);
int glint_bo_create(struct glint_device *gdev, u64 size, u32 domain,
		    struct glint_bo **pbo);
int glint_bo_create_pinned(struct glint_device *gdev, u64 size,
			   struct glint_bo **pbo);
void glint_bo_put(struct glint_bo *bo);
void glint_bo_placement(struct glint_bo *bo, u32 domain);
int glint_gem_create_ioctl(struct drm_device *dev, void *data,
			   struct drm_file *file_priv);
int glint_gem_mmap_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
int glint_gem_wait_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
int glint_fb_reserve_ioctl(struct drm_device *dev, void *data,
			   struct drm_file *file_priv);
int glint_reserve_default(struct glint_device *gdev);
void glint_reserve_file_close(struct glint_device *gdev,
			      struct drm_file *file_priv);

				/* glint_pm2.c, the control helpers shared with the Permedia 3 */
extern const struct glint_chip_ops glint_pm2_ops;
int glint_pm2_dma_init(struct glint_device *gdev);
void glint_pm2_dma_hw_init(struct glint_device *gdev);
void glint_pm2_dma_start(struct glint_device *gdev, struct glint_dma_slot *slot);
void glint_pm2_emit_trailer(struct glint_device *gdev, u64 seq);
void glint_pm2_read_output(struct glint_device *gdev);
void glint_pm2_drain_output(struct glint_device *gdev);
int glint_pm2_irq_setup(struct glint_device *gdev, int bit);
void glint_pm2_irq_fini(struct glint_device *gdev);
void glint_pm2_irq_discover(struct glint_device *gdev);

				/* glint_pm3.c */
extern const struct glint_chip_ops glint_pm3_ops;

				/* glint_pm3_submit.c */
int glint_pm3_emit_reset(struct glint_submit *s);
int glint_pm3_submit_parse(struct glint_submit *s, const u32 *cmds, u32 ndw);

				/* glint_pm2_submit.c */
int glint_pm2_emit_reset(struct glint_submit *s);
int glint_pm2_submit_parse(struct glint_submit *s, const u32 *cmds, u32 ndw);

				/* glint_submit.c */
int glint_check_bo(struct glint_submit *s, u32 index, u32 domain,
		   u32 offset, u64 size, u32 flags,
		   struct glint_submit_bo **psbo);
int glint_pkt_regs(struct glint_submit *s, const u32 *data, u32 ndw,
		   const u8 *tag_class, u32 num_tags,
		   u32 (*fixup)(struct glint_submit *s, u8 cls, u32 val));
int glint_gamma_emit_reset(struct glint_submit *s);
int glint_gamma_submit_parse(struct glint_submit *s, const u32 *cmds, u32 ndw);
int glint_submit_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv);
int glint_engine_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv);
void glint_engine_release(struct glint_device *gdev, struct drm_file *file_priv);
int glint_flip_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv);
void glint_flip_fini(struct glint_device *gdev);

#define GLINT_READ(reg)		readl(gdev->mmio + (reg))
#define GLINT_WRITE(reg, val)	writel(val, gdev->mmio + (reg))

/* Register files of the MX rasterizers behind the Gamma */
#define GLINT_MX_OFFSET(n)	((n) * 0x10000)

/* FIFO and input DMA registers of the Gamma, the same offsets in each MX */
#define GLINT_INFIFOSPACE		0x0018
#define GLINT_OUTFIFOWORDS		0x0020
#define GLINT_DMAADDRESS		0x0028
#define GLINT_DMACOUNT			0x0030
#define GLINT_LBMEMORYCTL		0x1000
#	define GLINT_LBNUMBANKS2		(1 << 0)
#define GLINT_LBMEMORYEDO		0x1008
#	define GLINT_LBEDO_ENABLED		(1 << 0)
#	define GLINT_LBEDO_BANKSIZE_SHIFT	1
#	define GLINT_LBEDO_BANKSIZE_MASK	(7 << 1)
#define GLINT_FBMEMORYCTL		0x1800
#define GLINT_OUTPUTFIFO		0x2000

/* Gamma control registers */
#define GAMMA_GDMACONTROL		0x0060
#	define GAMMA_DMA_AGP			0xe	/* DRI1 AGP setup */
#define GAMMA_GINTENABLE		0x0808
#define GAMMA_GINTFLAGS			0x0810
#	define GAMMA_GINT_MASK			0x2001
#define GAMMA_GCHIPCONFIG		0x0870
#	define GAMMA_CHIP_AGP_CAPABLE		(1 << 0)
#	define GAMMA_CHIP_MULTIAP_SHIFT		19
#	define GAMMA_CHIP_MULTIAP_MASK		(3 << 19)
#define GAMMA_GCSRAPERTURE		0x0878
#	define GAMMA_CSR_SECONDARY_MAP		(1 << 0)
#define GAMMA_GPAGETABLEADDR		0x0c00
#define GAMMA_GPAGETABLELENGTH		0x0c08
#define GAMMA_GDELAYTIMER		0x0c38
#define GAMMA_GCOMMANDMODE		0x0c40
#	define GAMMA_COMMAND_MODE		0x4	/* DMA by register, logical addresses */
#	define GAMMA_ABORT_OUTPUT_DMA		(1 << 3)
#	define GAMMA_ABORT_INPUT_DMA		(1 << 6)
#define GAMMA_GCOMMANDINTENABLE		0x0c48
#define GAMMA_GCOMMANDINTFLAGS		0x0c50
/* CommandInterrupt tag and delay timer (Gamma PRM table 5.3) */
#	define GAMMA_COMMAND_INT		((1 << 2) | (1 << 3))
#define GAMMA_GCOMMANDSTATUS		0x0c60
#	define GAMMA_COMMAND_READY		0x4
#define GAMMA_GMULTGLINTAPERTURE	0x0d08

/* GMultGLINTAperture fields, as encoded by the X driver */
#define GAMMA_MULTIAP_XSPAN_MASK	0x3
#define GAMMA_MULTIAP_16X		(1 << 2)
#define GAMMA_MULTIAP_PRODUCT_SHIFT	3
#define GAMMA_MULTIAP_PRODUCT_MASK	(0xf << 3)
#define GAMMA_MULTIAP_POSTMUL_SHIFT	7
#define GAMMA_MULTIAP_POSTMUL_MASK	(0x7 << 7)

/* Tags of the GLINT DMA stream */
#define GLINT_TAG_STARTXDOM		0x000
#define GLINT_TAG_DXDOM			0x001
#define GLINT_TAG_STARTXSUB		0x002
#define GLINT_TAG_DXSUB			0x003
#define GLINT_TAG_STARTY		0x004
#define GLINT_TAG_DY			0x005
#define GLINT_TAG_COUNT			0x006
#define GLINT_TAG_RENDER		0x007
#	define GLINT_RENDER_FASTFILL		0x00008
#	define GLINT_RENDER_TRAPEZOID		0x00040
#	define GLINT_RENDER_SPAN		0x40000
#define GLINT_TAG_RASTERIZERMODE	0x014
#	define GLINT_RM_MULTIGLINT		0x00020000
#define GLINT_TAG_SCANLINEOWNERSHIP	0x016
#define GLINT_TAG_WAITFORCOMPLETION	0x017
#define GLINT_TAG_PIXELSIZE		0x018
#define GLINT_TAG_SCISSORMODE		0x030
#	define GLINT_SCISSOR_USER		0x1
#	define GLINT_SCISSOR_SCREEN		0x2
#define GLINT_TAG_SCREENSIZE		0x033
#define GLINT_TAG_AREASTIPPLEMODE	0x034
#define GLINT_TAG_LINESTIPPLEMODE	0x035
#define GLINT_TAG_UPDATELINESTIPPLE	0x037
#define GLINT_TAG_WINDOWORIGIN		0x039
#define GLINT_TAG_TEXTUREADDRESSMODE	0x070
#define GLINT_TAG_TEXTUREREADMODE	0x090
#	define GLINT_TRM_WIDTH_SHIFT		1
#	define GLINT_TRM_WIDTH_MASK		0x0000001e
#	define GLINT_TRM_HEIGHT_SHIFT		5
#	define GLINT_TRM_HEIGHT_MASK		0x000001e0
#	define GLINT_TRM_BORDER			0x00001000
#	define GLINT_TRM_FBSOURCEADDR_MASK	0x06000000
#define GLINT_TAG_TXBASEADDR(n)		(0x0a0 + (n))
#define GLINT_TXBASEADDR_COUNT		13
#define GLINT_TAG_TEXTURECOLORMODE	0x0d0
#define GLINT_TAG_FOGMODE		0x0d2
#define GLINT_TAG_COLORDDAMODE		0x0fc
#define GLINT_TAG_ALPHATESTMODE		0x100
#define GLINT_TAG_ANTIALIASMODE		0x101
#define GLINT_TAG_ALPHABLENDMODE	0x102
#define GLINT_TAG_DITHERMODE		0x103
#define GLINT_TAG_FBSOFTWAREWRITEMASK	0x104
#define GLINT_TAG_LOGICALOPMODE		0x105
#	define GLINT_LOGICOP_COPY		((3 << 1) | 1)
#define GLINT_TAG_ROUTERMODE		0x108
#define GLINT_TAG_LBREADMODE		0x110
#	define GLINT_LBRM_USER			0x00030600
#	define GLINT_LBRM_SCANLINEINT2		0x00100000
#define GLINT_TAG_LBSOURCEOFFSET	0x112
#define GLINT_TAG_LBWINDOWBASE		0x117
#define GLINT_TAG_LBWRITEMODE		0x118
#define GLINT_TAG_TEXTUREDATA		0x11d
#define GLINT_TAG_TEXTUREDOWNLOADOFFSET	0x11e
#define GLINT_TAG_LBWINDOWOFFSET	0x11f
#define GLINT_TAG_WINDOW		0x130
#define GLINT_TAG_STENCILMODE		0x131
#define GLINT_TAG_DEPTHMODE		0x134
#define GLINT_TAG_FBREADMODE		0x150
#	define GLINT_FBRM_SRCENABLE		0x00000200
#	define GLINT_FBRM_USER			0x00008600
#	define GLINT_FBRM_SCANLINEINT2		0x00800000
#define GLINT_TAG_FBSOURCEOFFSET	0x151
#define GLINT_TAG_FBPIXELOFFSET		0x152
#define GLINT_TAG_FBWINDOWBASE		0x156
#define GLINT_TAG_FBWRITEMODE		0x157
#define GLINT_TAG_FBHARDWAREWRITEMASK	0x158
#define GLINT_TAG_PATTERNRAMMODE	0x15f
#define GLINT_TAG_FILTERMODE		0x180
#	define GLINT_FILTER_PASS_SYNC		0x400
#define GLINT_TAG_STATISTICMODE		0x181
#define GLINT_TAG_SYNC			0x188
#define GLINT_TAG_CHROMATESTMODE	0x1e3
#define GLINT_TAG_BROADCASTMASK		0x26f
#define GLINT_TAG_COMMANDINTERRUPT	0x532

#define GLINT_NUM_TAGS			0x800
#define GLINT_CMD_RESERVED		0x3800	/* bits between tag and mode */

/* Permedia 2 control registers (pm2fb, X driver; PRM p.15-21) */
#define PM2_RESETSTATUS			0x0000
#	define PM2_BEING_RESET			(1u << 31)
#define PM2_INTENABLE			0x0008	/* bit positions not documented */
#define PM2_INTFLAGS			0x0010	/* write 1 to acknowledge (PRM p.26) */
#define PM2_LINECOUNT			0x3070	/* reset at the vertical blank (PRM p.36) */
#define PM2_ERRORFLAGS			0x0038
#define PM2_APERTURE0			0x0050
#define PM2_APERTURE1			0x0058
#define PM2_FIFODISCON			0x0068
#define PM2_CHIPCONFIG			0x0070
#define PM2_MEMCONTROL			0x1040
#define PM2_BOOTADDRESS			0x1080
#define PM2_MEMCONFIG			0x10c0
#	define PM2_MEMCONFIG_BANKS_SHIFT	29
#	define PM2_MEMCONFIG_BANKS_MASK		(3u << 29)
#define PM2_BYPASSWRITEMASK		0x1100
#define PM2_FBWRITEMASK			0x1140
#define PM2_SCREENBASE			0x3000	/* 64 bit words */
#define PM2_SCREENSTRIDE		0x3008	/* 64 bit words */
#define PM2_VTOTAL			0x3038
#define PM2_VBEND			0x3040
#define PM2_VIDEOCONTROL		0x3058
#	define PM2_VIDEO_ENABLE			(1u << 0)
#define PM2_FIFOCONTROL			0x3078
#define PM2_VIDEO_REGS_START		0x3000	/* timing and video control */
#define PM2_VIDEO_REGS_END		0x3078
#define PM2V_RD_INDEX_HIGH		0x4028
#define PM2_REGS_SIZE			0x10000	/* the byte swapped copy follows */

/* Permedia 2 tags (PRM table E3, p.300-302) */
#define PM2_TAG_RECTANGLEORIGIN		0x01a
#define PM2_TAG_RECTANGLESIZE		0x01b
#define PM2_TAG_PACKEDDATALIMITS	0x02a
#	define PM2_RENDER_RECTANGLE		(3u << 6)
#	define PM2_RENDER_SYNCONBITMASK		(1u << 11)
#	define PM2_RENDER_SYNCONHOSTDATA	(1u << 12)
#	define PM2_RENDER_INCREASEX		(1u << 21)
#	define PM2_RENDER_INCREASEY		(1u << 22)
#define PM2_TAG_TEXELLUTMODE		0x0cf
#define PM2_TAG_TEXTUREBASEADDRESS	0x0b0
#define PM2_TAG_TEXTUREMAPFORMAT	0x0b1
#	define PM2_TMF_TEXEL_SIZE_SHIFT		19
#	define PM2_TMF_TEXEL_SIZE_MASK		(7u << 19)
#	define PM2_TMF_SUBPATCH		(1u << 17)
#define PM2_TAG_TEXTUREREADMODE		0x0ce
#	define PM2_TRM_USER			0x0103fe1f	/* enable, wrap, size, filter, packed */
#	define PM2_TRM_ENABLE			(1u << 0)
#	define PM2_TRM_WIDTH_SHIFT		9
#	define PM2_TRM_HEIGHT_SHIFT		13
#	define PM2_TRM_LOG2_MASK		0xf
#	define PM2_TRM_MAX_LOG2			11
#define PM2_TAG_FBREADPIXEL		0x15a
#define PM2_TAG_SUSPENDUNTILFRAMEBLANK	0x18f
#define PM2_TAG_FBSOURCEBASE		0x1b0
#define PM2_TAG_YUVMODE			0x1e0
#define PM2_TAG_DELTAMODE		0x260
#define PM2_TAG_DRAWTRIANGLE		0x261
#define PM2_TAG_DRAWLINE01		0x263
#define PM2_TAG_DRAWLINE10		0x264
#define PM2_NUM_TAGS			0x266
#	define PM2_FBRM_USER			0x00008600	/* read enables, data type */
#	define PM2_FBRM_PACKED			(1u << 19)
#	define PM2_LBRM_USER			0x00030600	/* read enables, data type */
#	define PM2_WINDOW_FORCELBUPDATE		(1u << 3)
#	define PM2_WINDOW_DISABLELBUPDATE	(1u << 18)
#	define PM2_FILTER_SYNC_TAG_DATA		0xc00	/* PRM p.219 */
#	define PM2_SYNC_INTERRUPT		(1u << 31)	/* PRM p.254 */
#define PM2_MAX_SCREEN			2047	/* 11 bit ScreenSize (PRM p.247) */
#define PM2_MAX_PITCH			2048

/* Permedia 3 control registers (pm3fb.h), the others as on the Permedia 2 */
#define PM3_MEMBYPASSWRITEMASK		0x1008
#define PM3_LOCALMEMCAPS		0x1018	/* LocalMem* registers, 8 apart */
#define PM3_LOCALMEM_REGS		5
#define PM3_BYAPERTURE1MODE		0x0300
#define PM3_BYAPERTURE2MODE		0x0328
#define PM3_SCREENBASE			0x3000	/* 128 bit words */
#define PM3_SCREENSTRIDE		0x3008	/* 128 bit words */
#define PM3_VTOTAL			0x3038
#define PM3_VBEND			0x3040
#define PM3_VIDEOCONTROL		0x3058
#	define PM3_VIDEO_ENABLE			(1u << 0)
#define PM3_VIDEO_REGS_END		0x3080
#define PM3_REGS_SIZE			0x10000	/* the byte swapped copy follows */
#define PM3_APERTURE_SIZE		SZ_64M

/* Permedia 3 tags: register offset 0x8000 + 8 * tag (pm3fb.h) */
#define PM3_TAG_PIXELSIZE		0x018	/* 0 32 bpp, 1 16 bpp, 2 8 bpp */
#	define PM3_PIXELSIZE_ALL_UNITS		0x15555	/* 2 bit fields of 9 units */
#	define PM3_PIXELSIZE_LB_SHIFT		14
#	define PM3_PIXELSIZE_INDIVIDUAL		(1u << 31)
#define PM3_TAG_SPANCOLORMASK		0x02d
#define PM3_TAG_TEXTURECOORDMODE	0x070
#define PM3_TAG_TEXTURECACHECONTROL	0x092
#	define PM3_TCC_INVALIDATE		3	/* glintdd */
#define PM3_TAG_LUTADDRESS		0x09a
#define PM3_TAG_LUTTRANSFER		0x09b
#define PM3_TAG_TEXTUREFILTERMODE	0x09c
#define PM3_TAG_TEXTUREBASEADDR(n)	(0x0a0 + (n))
#define PM3_TEXTUREBASEADDR_COUNT	16
#define PM3_TAG_TEXTUREMAPWIDTH(n)	(0x0b0 + (n))
#	define PM3_TMW_WIDTH_MASK		0xfff
#	define PM3_TMW_BORDERLAYOUT		(1u << 12)
#	define PM3_TMW_LAYOUT_SHIFT		13
#	define PM3_TMW_LAYOUT_MASK		(3u << 13)
#	define PM3_TMW_LAYOUT_PATCH32_2		2
#	define PM3_TMW_LAYOUT_PATCH2		3
#	define PM3_TMW_HOSTTEXTURE		(1u << 15)
#define PM3_TEXTURE_SLOTS		16
#define PM3_TAG_TEXTUREREADMODE		0x0ce	/* the Permedia 2 register */
#define PM3_TAG_TEXTUREAPPLICATIONMODE	0x0d0
#define PM3_TAG_CHROMATESTMODE		0x1e3
#define PM3_TAG_YUVMODE			0x1e0
#define PM3_TAG_DELTAMODE		0x260
#define PM3_TAG_DRAWTRIANGLE		0x261
#define PM3_TAG_DRAWLINE01		0x263
#define PM3_TAG_DRAWLINE10		0x264
#define PM3_TAG_DELTACONTROL		0x26a
#define PM3_TAG_XBIAS			0x290
#define PM3_TAG_YBIAS			0x291
#define PM3_TAG_FBDESTREADBUFFERADDR(n)	(0x5d0 + (n))
#define PM3_TAG_FBDESTREADBUFFEROFFSET(n) (0x5d4 + (n))
#define PM3_TAG_FBDESTREADBUFFERWIDTH(n) (0x5d8 + (n))
#define PM3_TAG_FBDESTREADMODE		0x5dc
#	define PM3_FBDRM_READENABLE		(1u << 0)
#	define PM3_FBDRM_ENABLE0		(1u << 8)
#	define PM3_FBDRM_USER			(PM3_FBDRM_READENABLE | PM3_FBDRM_ENABLE0 | \
						 (1u << 26) | (1u << 27))
#define PM3_TAG_FBDESTREADENABLES	0x5dd
#define PM3_TAG_FBSOURCEREADMODE	0x5e0
#	define PM3_FBSRM_READENABLE		(1u << 0)
#	define PM3_FBSRM_BLOCKING		(1u << 11)
#define PM3_TAG_FBSOURCEREADBUFFERADDR	0x5e1
#define PM3_TAG_FBSOURCEREADBUFFEROFFSET 0x5e2
#define PM3_TAG_FBSOURCEREADBUFFERWIDTH	0x5e3
#define PM3_TAG_ALPHABLENDCOLORMODE	0x5f4
#define PM3_TAG_ALPHABLENDALPHAMODE	0x5f5
#define PM3_TAG_FBWRITEBUFFERADDR(n)	(0x600 + (n))
#define PM3_TAG_FBWRITEBUFFEROFFSET(n)	(0x604 + (n))
#define PM3_TAG_FBWRITEBUFFERWIDTH(n)	(0x608 + (n))
#define PM3_FB_BUFFERS			4
#	define PM3_FBWM_WRITEENABLE		(1u << 0)
#	define PM3_FBWM_REPLICATE		(1u << 4)
#	define PM3_FBWM_OPAQUESPAN		(1u << 5)
#	define PM3_FBWM_ENABLE0			(1u << 12)
#	define PM3_FBWM_USER			(PM3_FBWM_WRITEENABLE | PM3_FBWM_REPLICATE | \
						 PM3_FBWM_OPAQUESPAN)
#define PM3_TAG_SIZEOFFRAMEBUFFER	0x615
#define PM3_TAG_TEXTURECOMPOSITEMODE	0x660
#define PM3_TAG_TEXTURECOMPOSITE(n)	(0x661 + (n))	/* color/alpha mode 0/1 */
#define PM3_TAG_TEXTUREINDEXMODE(n)	(0x667 + (n))
#define PM3_TAG_LUTMODE			0x66f
#	define PM3_LUTMODE_DEFAULT		0x20	/* Windows driver without palette */
/* Named after the Windows driver's state list order, values from its context init */
#define PM3_TAG_TEXTURELODBIAS(n)	(0x08a + (n))	/* S, T; 8 fraction bits */
#define PM3_TAG_LODRANGE(n)		(0x669 + (n))
#	define PM3_LODRANGE_DEFAULT		0xc00000
#define PM3_TAG_TEXTURECACHEREPLACEMENTMODE 0x66b
#	define PM3_TCRM_DEFAULT			7
#define PM3_TAG_TEXTURELAYOUTMODE	0x686
#	define PM3_TLM_DEFAULT			0xc71	/* cache policy of the Windows driver */
#define PM3_TAG_TEXTUREREADMODE01(n)	(0x680 + (n))
/* TextureReadMode0/1 fields as the Windows OpenGL driver programs them */
#	define PM3_TRM_ENABLE			(1u << 0)
#	define PM3_TRM_WIDTH_SHIFT		1	/* log2, 4 bits, then height */
#	define PM3_TRM_LOG2_MASK		0xf
#	define PM3_TRM_MAX_LOG2			11
#	define PM3_TRM_TEXELSIZE_SHIFT		9	/* 0 8, 1 16, 2 32 bit */
#	define PM3_TRM_TEXELSIZE_MASK		(3u << 9)
#	define PM3_TRM_COMBINECACHES		(1u << 12)
#	define PM3_TRM_BASELEVEL_SHIFT		13
#	define PM3_TRM_MAXLEVEL_SHIFT		17
/* bit 21 selects logical (page table) texture addresses (Windows OpenGL driver) */
#	define PM3_TRM_USER			0x019fffff	/* no logical addresses, unknown bits */
#	define PM3_TRM_TYPE_SHIFT		23
#	define PM3_TRM_TYPE_MASK		(3u << 23)	/* 1 LUT, 2 UYVY, 3 YUYV (measured) */
#	define PM3_TRM_LEVELS_MASK		(0xffu << 13)	/* base and maximum slot */
#	define PM3_TRM_3D			(1u << 11)
#define PM3_TIM_SIZE_MASK		0x1fe	/* TextureIndexMode log2 width, height */
#define PM3_TIM_BORDER			(1u << 9)
#define PM3_TIM_3D			(1u << 19)
#define PM3_TCM_SIZE_SHIFT		9	/* TextureCoordMode unit 0 log2 sizes */
#define PM3_TCM_SIZE_MASK		(0xffu << 9)
#define PM3_TAG_TEXTUREMAPSIZE		0x685
#define PM3_TAG_LBDESTREADMODE		0x6a0
#define PM3_TAG_LBDESTREADENABLES	0x6a1
#define PM3_TAG_LBDESTREADBUFFERADDR	0x6a2
#define PM3_TAG_LBDESTREADBUFFEROFFSET	0x6a3
#define PM3_TAG_LBSOURCEREADMODE	0x6a4
#define PM3_TAG_LBSOURCEREADBUFFERADDR	0x6a5
#define PM3_TAG_LBSOURCEREADBUFFEROFFSET 0x6a6
#define PM3_TAG_GIDMODE			0x6a7
#define PM3_TAG_LBWRITEBUFFERADDR	0x6a8
#define PM3_TAG_LBWRITEBUFFEROFFSET	0x6a9
/* LBDestReadMode and LBWriteMode share the width and Packed16 fields */
#	define PM3_LBM_ENABLE			(1u << 0)
#	define PM3_LBDRM_USERREADENABLES	(1u << 10)
#	define PM3_LBM_PACKED16			(1u << 11)
#	define PM3_LBM_WIDTH_SHIFT		12
/* LBWriteMode byte enables, all set by the Windows driver */
#	define PM3_LBWM_BYTEENABLES		(0xfu << 24)
#define PM3_TAG_RECTANGLEPOSITION	0x6c0
#define PM3_TAG_CONFIG2D		0x6c3
#	define PM3_CONFIG2D_FOREGROUNDROP(r)	((1u << 6) | ((r) << 7))
#	define PM3_CONFIG2D_FBWRITEENABLE	(1u << 17)
#	define PM3_CONFIG2D_BLOCKING		(1u << 18)
#define PM3_TAG_RENDER2D		0x6c8
#define PM3_TAG_FBSOURCEDATA		0x155
#	define PM3_RENDER2D_SYNCONHOSTDATA	(1u << 12)
#	define PM3_RENDER2D_FBSOURCEREAD	(1u << 14)
#	define PM3_RENDER2D_SPANOPERATION	(1u << 15)
#	define PM3_RENDER2D_XPOSITIVE		(1u << 28)
#	define PM3_RENDER2D_YPOSITIVE		(1u << 29)
#define PM3_NUM_TAGS			0x6d0
#define PM3_MAX_SCREEN			4095	/* 12 bit buffer widths and 2D sizes */

#endif
