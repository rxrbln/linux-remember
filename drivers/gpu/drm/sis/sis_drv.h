/* sis_drv.h -- Private header for sis driver -*- linux-c -*- */
/*
 * Copyright 1999 Precision Insight, Inc., Cedar Park, Texas.
 * Copyright 2000 VA Linux Systems, Inc., Sunnyvale, California.
 * Copyright 2026 René Rebe <rene@exactco.de>
 * All rights reserved.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the next
 * paragraph) shall be included in all copies or substantial portions of the
 * Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * PRECISION INSIGHT AND/OR ITS SUPPLIERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 *
 */

#ifndef _SIS_DRV_H_
#define _SIS_DRV_H_

#include <linux/agp_backend.h>
#include <linux/dma-fence.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/pci.h>
#include <linux/timer.h>
#include <linux/wait.h>

#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_print.h>
#include <drm/sis_drm.h>
#include <drm/ttm/ttm_bo.h>
#include <drm/ttm/ttm_device.h>
#include <drm/ttm/ttm_placement.h>

#define DRIVER_AUTHOR		"SIS, Tungsten Graphics"
#define DRIVER_NAME		"sis"
#define DRIVER_DESC		"SiS 300/540/630/730, 6326"
#define DRIVER_MAJOR		2
#define DRIVER_MINOR		0
#define DRIVER_PATCHLEVEL	0

#define SIS_VTX_CHUNK_SIZE	(64 * 1024)
#define SIS_VTX_CHUNKS		8
#define SIS_MAX_SUBMIT_BOS	65536
#define SIS_MAX_SUBMIT_SIZE	(4 * 1024 * 1024)
#define SIS_LOCKUP_TIMEOUT	(2 * HZ)
#define SIS_MAX_INFLIGHT	4	/* batches before waiting for idle */
#define SIS_TOP_RESERVE		SZ_1M	/* turbo queue and cursor at load */

/* AGP vertex buffer chunk, reused once its batch retired */
struct sis_vtx_chunk {
	void *cpu;
	u32 bus;
	u64 seqno;
};

struct sis_device {
	struct drm_device drm;
	struct ttm_device bdev;

	void __iomem *mmio;
	bool mmio_wc;		/* registers mapped write combined */
	void __iomem *relio;	/* relocated VGA I/O ports */
	resource_size_t fb_base;
	resource_size_t vram_size;
	int chipset;

	/* Free command queue entries known from the last length read */
	int queue_free;
	bool hung;

	/* AGP: vertex chunks at the top of the aperture, texturing below */
	struct agp_bridge_data *agp_bridge;
	struct agp_memory *agp_mem;
	void *agp_vtx_cpu;
	u32 agp_base;
	unsigned long agp_tt_pages;
	struct sis_vtx_chunk vtx[SIS_VTX_CHUNKS];
	unsigned int vtx_next;
	bool agp_vertex;

	/* Batch sequence numbers, also the dma_fence seqno.  The MMIO writes
	 * of a batch are done when it is emitted, it retires once the engine
	 * is found idle afterwards.
	 */
	spinlock_t fence_lock;
	u64 fence_context;
	u64 seq_emitted;
	u64 seq_retired;
	struct list_head fence_list;
	wait_queue_head_t fence_queue;
	struct timer_list fence_timer;
	struct hrtimer idle_timer;
	unsigned long last_progress;
	u32 last_status;	/* command queue status seen by the lockup check */

	struct mutex submit_lock;

	/* DRM master owning the MMIO 2D engine */
	struct drm_file *engine_owner;
	wait_queue_head_t engine_queue;

	/* Display areas pinned at the start and the end of video memory */
	struct sis_bo *reserve_bo;
	struct sis_bo *reserve_top_bo;
	struct drm_file *reserve_owner;
	u64 reserve_size;
	u64 reserve_top;
	bool reserve_lost;	/* neither reservation could be restored */
};

struct sis_bo {
	struct ttm_buffer_object tbo;
	struct ttm_placement placement;
	struct ttm_place places[2];
	u32 domain;
	bool submit_vram_only;	/* scratches of the submission holding the lock */
	u32 submit_flags;
};

struct sis_fence {
	struct dma_fence base;
	struct list_head node;
};

static inline struct sis_device *to_sis_device(struct drm_device *dev)
{
	return container_of(dev, struct sis_device, drm);
}

static inline struct sis_device *bdev_to_sis(struct ttm_device *bdev)
{
	return container_of(bdev, struct sis_device, bdev);
}

static inline struct sis_bo *to_sis_bo(struct drm_gem_object *gem)
{
	return container_of(gem, struct sis_bo, tbo.base);
}

static inline struct sis_bo *ttm_to_sis_bo(struct ttm_buffer_object *tbo)
{
	return container_of(tbo, struct sis_bo, tbo);
}

static inline bool sis_bo_in_agp(struct sis_bo *bo)
{
	return bo->tbo.resource->mem_type == TTM_PL_TT;
}

				/* sis_drv.c */
u64 sis_tq_top(struct sis_device *sdev);

				/* sis_engine.c */
int sis_engine_init(struct sis_device *sdev);
void sis_engine_fini(struct sis_device *sdev);
int sis_queue_wait(struct sis_device *sdev, int entries);
bool sis_engine_idle(struct sis_device *sdev);
int sis_wait_idle_locked(struct sis_device *sdev);
void sis_fence_process(struct sis_device *sdev);
struct sis_fence *sis_fence_alloc(void);
struct dma_fence *sis_fence_init_seq(struct sis_device *sdev,
				     struct sis_fence *f, u64 seqno);
int sis_seq_wait(struct sis_device *sdev, u64 seqno);
void sis_batch_emitted(struct sis_device *sdev);

				/* sis_agp.c */
int sis_agp_init(struct sis_device *sdev);
void sis_agp_fini(struct sis_device *sdev);
int sis_agp_ttm_init(struct sis_device *sdev);
void sis_agp_ttm_fini(struct sis_device *sdev);
int sis_vtx_alloc(struct sis_device *sdev, struct sis_vtx_chunk **chunk);

				/* sis_ttm.c */
int sis_ttm_init(struct sis_device *sdev);
void sis_ttm_fini(struct sis_device *sdev);
int sis_bo_create(struct sis_device *sdev, u64 size, u32 domain,
		  struct sis_bo **pbo);
void sis_bo_put(struct sis_bo *bo);
void sis_bo_placement(struct sis_bo *bo, u32 domain);
void sis_bo_placement_texture(struct sis_bo *bo);
int sis_gem_create_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
int sis_gem_mmap_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv);
int sis_gem_wait_ioctl(struct drm_device *dev, void *data,
		       struct drm_file *file_priv);
int sis_fb_reserve_ioctl(struct drm_device *dev, void *data,
			 struct drm_file *file_priv);
int sis_reserve_console(struct sis_device *sdev);
void sis_reserve_release(struct sis_device *sdev);
void sis_reserve_file_close(struct sis_device *sdev, struct drm_file *file_priv);

				/* sis6326.c */
int sis6326_hw_init(struct sis_device *sdev);
resource_size_t sis6326_probe_vram(struct sis_device *sdev);
u64 sis6326_tq_top(struct sis_device *sdev);
				/* sis_submit.c */
int sis_submit_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv);
int sis_engine_ioctl(struct drm_device *dev, void *data,
		     struct drm_file *file_priv);
void sis_engine_release(struct sis_device *sdev, struct drm_file *file_priv);

#define SIS_READ(reg)		readl(sdev->mmio + (reg))
#define SIS_WRITE(reg, val)	writel(val, sdev->mmio + (reg))
#define SIS_WRITE8(reg, val)	writeb(val, sdev->mmio + (reg))

/* Sequencer registers behind the relocated I/O ports */
#define SIS_RELIO_SR_INDEX	0x44
#define SIS_RELIO_SR_DATA	0x45

#define SIS_SR_PASSWORD		0x05
#	define SIS_SR_UNLOCK		0x86
#define SIS_SR_DRAM_SIZE	0x14
#define SIS_SR_TQ_ADDR		0x26
#define SIS_SR_TQ_SET		0x27
#	define SIS_SR27_TQ_ENABLE	0xf0
#define SIS_SR_PCI		0x20
#	define SIS_SR20_LINEAR		0x80
#	define SIS_SR20_PCI_IO		0x20
#	define SIS_SR20_MMIO		0x01
#define SIS_SR_ENGINE		0x1e
#	define SIS_SR1E_2D		0x42
#	define SIS_SR1E_3D		0x18

/* 2D engine */
#define SIS_SRC_ADDR		0x8200
#define SIS_SRC_PITCH		0x8204
#	define SIS_BLIT_DEPTH_16	0x80000000
#	define SIS_BLIT_DEPTH_32	0xc0000000
#define SIS_SRC_XY		0x8208
#define SIS_DST_XY		0x820c
#define SIS_DST_ADDR		0x8210
#define SIS_DST_PITCH_HEIGHT	0x8214
#define SIS_WIDTH_HEIGHT	0x8218
#define SIS_PATFG		0x821c
#define SIS_BLIT_CMD		0x823c
#	define SIS_CMD_ROP_PAT		0x0000f000
#	define SIS_CMD_ROP_SRC		0x0000cc00
#	define SIS_CMD_X_INC		0x00010000
#	define SIS_CMD_Y_INC		0x00020000
#define SIS_COMMAND_QUEUE	0x8240
#	define SIS_QUEUE_LEN_MASK	0x0000ffff
#	define SIS_ENG_IDLE		0xe0000000
#define SIS_QUEUE_MARGIN	20	/* entries kept free like the DRI1 driver */

/* 3D engine */
#define SIS_3D_TSFSa		0x8800
#define SIS_3D_TSZa		0x8804
#define SIS_3D_TSXa		0x8808
#define SIS_3D_TSYa		0x880c
#define SIS_3D_TSARGBa		0x8810
#define SIS_3D_TSWGa		0x8814
#define SIS_3D_TSUAa		0x8818
#define SIS_3D_TSVAa		0x881c
#define SIS_3D_TSUBa		0x8820
#define SIS_3D_TSVBa		0x8824
#define SIS_3D_VERTEX_STRIDE	0x30

#define SIS_3D_AGPCmBase	0x89e4
#define SIS_3D_AGPTtDwNum	0x89ec
#	define SIS_AGP_TT_DW_FLAGS	0x50000000
#define SIS_3D_AGPCmFire	0x89f0
#define SIS_3D_ParsingSet	0x89f4
#	define SIS_PS_HAS_XYZ		0x08000000
#	define SIS_PS_HAS_W		0x04000000
#	define SIS_PS_HAS_DIFFUSE	0x01000000
#	define SIS_PS_HAS_SPECULAR	0x02000000
#	define SIS_PS_HAS_UV0		0x00400000
#	define SIS_PS_HAS_UV1		0x00200000
#	define SIS_PS_CULL_CCW		0x00008000
#	define SIS_PS_SHADE_FLAT_A	0x00001000
#	define SIS_PS_SHADE_FLAT_B	0x00002000
#	define SIS_PS_SHADE_FLAT_C	0x00003000
#	define SIS_PS_SHADE_SMOOTH	0x00004000
#	define SIS_PS_TEX1_FROM_B	0x00000040
#	define SIS_PS_BUMP_FROM_C	0x00000020
#	define SIS_PS_POINT_LIST	0x00000000
#	define SIS_PS_LINE_LIST		0x00000004
#	define SIS_PS_TRIANGLE_LIST	0x00000008
#define SIS_3D_PrimitiveSet	0x89f8
#	define SIS_OP_FIRE_TSARGBa	0x00000100
#	define SIS_OP_FIRE_TSARGBb	0x00000900
#	define SIS_OP_FIRE_TSARGBc	0x00001100
#	define SIS_OP_TEX1_FROM_B	0x00040000
#	define SIS_OP_BUMP_FROM_C	0x00020000
#	define SIS_OP_SHADE_FLAT_A	0x01000000
#	define SIS_OP_SHADE_FLAT_B	0x02000000
#	define SIS_OP_SHADE_FLAT_C	0x03000000
#	define SIS_OP_SHADE_GOURAUD	0x04000000
#	define SIS_OP_CULL_CCW		0x08000000
#define SIS_3D_TEnable		0x8a00
#	define SIS_TE_DITHER		0x00000001
#	define SIS_TE_BLEND		0x00000002
#	define SIS_TE_FOG		0x00000008
#	define SIS_TE_SPECULAR		0x00000010
#	define SIS_TE_FOG_PERSPECTIVE	0x00000020
#	define SIS_TE_TEX_CACHE_CLEAR	0x00000040
#	define SIS_TE_TEX_CACHE		0x00000080
#	define SIS_TE_TEX_PERSPECTIVE	0x00000200
#	define SIS_TE_TEXTURE		0x00000400
#	define SIS_TE_CULL		0x00000800
#	define SIS_TE_TEX_NUM_USED	0x0000f000
#	define SIS_TE_ALPHA_TEST	0x00020000
#	define SIS_TE_Z_TEST		0x00080000
#	define SIS_TE_Z_WRITE		0x00100000
#	define SIS_TE_STENCIL_BUFFER	0x00200000
#	define SIS_TE_STENCIL_TEST	0x00400000
#	define SIS_TE_STENCIL_WRITE	0x00800000
#define SIS_3D_TEnable2		0x8a04
#	define SIS_TE2_MIPMAP_BIAS	0x00000040
#	define SIS_TE2_Z_MASK_WRITE	0x00001000
#	define SIS_TE2_STENCIL_MASK_WRITE 0x00002000
#	define SIS_TE2_ALPHA_MASK_WRITE	0x00004000
#	define SIS_TE2_COLOR_MASK_WRITE	0x00008000
#define SIS_3D_ZSet		0x8a08
#	define SIS_ZSET_PITCH_MASK	0x00000fff
#	define SIS_ZSET_TEST_MASK	0x00070000
#	define SIS_ZSET_FORMAT_MASK	0x01f00000
#	define SIS_ZFORMAT_Z16		0x00000000
#	define SIS_ZFORMAT_Z32		0x00800000
#	define SIS_ZFORMAT_S8Z24	0x00f00000
#define SIS_3D_ZBias		0x8a0c
#define SIS_3D_ZStWriteMask	0x8a10
#define SIS_3D_ZAddress		0x8a14
#define SIS_3D_AlphaSet		0x8a18
#	define SIS_ALPHA_KEEP_MASK	0x07ff0000	/* reference, test */
#define SIS_3D_DstSet		0x8a20
#	define SIS_DST_PITCH_MASK	0x00000fff
#	define SIS_DST_ROP_MASK		0x0f000000
#	define SIS_DST_FORMAT_RGB565	0x00110000
#	define SIS_DST_FORMAT_ARGB8888	0x00330000
#define SIS_3D_DstAlphaWriteMask 0x8a24
#define SIS_3D_DstAddress	0x8a28
#define SIS_3D_FogSet		0x8a30
#	define SIS_FOG_KEEP_MASK	0x0fffffff	/* color, mode, Z lookup */
#	define SIS_FOG_DIST_MASK	0x0007ffff
#	define SIS_FOG_DENSITY_MASK	0xff03ffff	/* factor, density */
#define SIS_3D_FogFarDistance	0x8a34
#define SIS_3D_FogInverseDistance 0x8a38
#define SIS_3D_FogFactorDensity	0x8a3c
#define SIS_3D_StencilSet	0x8a44
#	define SIS_STENCIL_KEEP_MASK	0x0700ffff	/* masks, ref, test */
#	define SIS_STENCIL_FORMAT_8	0x30000000
#define SIS_3D_StencilSet2	0x8a48
#	define SIS_STENCIL2_PITCH_MASK	0x00000fff
#	define SIS_STENCIL2_KEEP_MASK	0xff777000	/* write mask, ops */
#define SIS_3D_BlendMode	0x8a50
#define SIS_3D_ClipTopBottom	0x8a54
#define SIS_3D_ClipLeftRight	0x8a58
#	define SIS_CLIP_MAX		0x1fff
#define SIS_3D_TextureSet	0x8a7c
#	define SIS_TEXSET_HEIGHT_MASK	0x0000000f
#	define SIS_TEXSET_WIDTH_MASK	0x000000f0
#	define SIS_TEXSET_LEVEL_MASK	0x00000f00
#	define SIS_TEXSET_MAPPING_MASK	0x00ff0000
#	define SIS_TEXSET_FORMAT_MASK	0xff000000
#define SIS_3D_TextureMip	0x8a80
#	define SIS_TEXMIP_KEEP_MASK	0x0003fff0	/* LOD bias, filters */
#	define SIS_TEXMIP_LEVEL0_SYSTEM	0x00040000
#define SIS_3D_TextureBorderColor 0x8a8c
#define SIS_3D_TextureAddress0	0x8a90
#define SIS_3D_TexturePitch0	0x8ac0
#define SIS_3D_TEXTURE1_OFFSET	0x60	/* unit 1 register block */
#define SIS_3D_TextureBlendFactor 0x8b3c
#define SIS_3D_TextureColorBlendSet0 0x8b40
#define SIS_3D_TextureColorBlendSet1 0x8b44
#define SIS_3D_TextureAlphaBlendSet0 0x8b48
#define SIS_3D_TextureAlphaBlendSet1 0x8b4c
#define SIS_3D_EndPrimitiveList	0x8b50
#define SIS_3D_Stipple0		0x8b60

/* Texel formats accepted for texturing, REG_3D_TextureSet bits 31:24 */
#define SIS_TEXEL_A8		0x43
#define SIS_TEXEL_I8		0x13
#define SIS_TEXEL_L8		0x33
#define SIS_TEXEL_AL88		0x38
#define SIS_TEXEL_RGB332	0x50
#define SIS_TEXEL_RGB565	0x61
#define SIS_TEXEL_ARGB1555	0x62
#define SIS_TEXEL_ARGB4444	0x63
#define SIS_TEXEL_ARGB8888	0x73
#define SIS_TEXEL_YUV422	0x20
#define SIS_TEXEL_VUY422	0x23

/*
 * SiS 6326: older 2D engine and its own 3D register layout (datasheet
 * docs/sis6326.pdf), engines limited to the first 4 MB of video memory
 */
#define SIS6326_ENGINE_VRAM	SZ_4M
#define SIS_SR_6326_MMIO	0x0b
#	define SIS_SR0B_MMIO_PCI	0x60	/* MMIO at PCI BAR 14h */
#	define SIS_SR0B_IO_GATING	0x04	/* while the write buffer drains */
#define SIS_SR_6326_MEMCFG	0x0c
#define SIS_SR_6326_TQ_BASE	0x2c	/* 32 KB units */
#define SIS_SR_6326_ENGINE	0x27
#	define SIS_SR27_6326_TQ		0x80
#	define SIS_SR27_6326_ENGINE	0x40
#define SIS_SR_6326_3D		0x39
#	define SIS_SR39_6326_3D		0x04
#define SIS_SR_6326_TQ_SPLIT	0x3c
#	define SIS_SR3C_TQ_3D		0x03	/* 2D 4 KB, 3D 28 KB */
#define SIS_6326_TOP_RESERVE	SZ_64K	/* turbo queue, cursor above it */

#define SIS6326_SRC_ADDR	0x8280
#define SIS6326_DST_ADDR	0x8284
#define SIS6326_PITCH		0x8288	/* destination << 16 | source */
#define SIS6326_HEIGHT_WIDTH	0x828c	/* rows - 1 << 16 | bytes - 1 */
#define SIS6326_FG		0x8290	/* ROP << 24 | colour */
#define SIS6326_BG		0x8294
#define SIS6326_STATUS		0x82a8
#	define SIS6326_2D_BUSY		0x40000000	/* or queue not empty */
#define SIS6326_CMD		0x82aa	/* 16 bit write starts the engine */
#	define SIS6326_CMD_SRC_BG	0x0000
#	define SIS6326_CMD_SRC_VIDEO	0x0002
#	define SIS6326_CMD_X_INC	0x0010
#	define SIS6326_CMD_Y_INC	0x0020
#define SIS6326_ROP_SRC		0xcc
#define SIS6326_2D_MAX_PITCH	4095
#define SIS6326_2D_MAX_DIM	4096

#define SIS6326_3D_VERTEX	0x8800	/* a, b, c at 0x20 strides */
#	define SIS6326_V_FS		0x00
#	define SIS6326_V_Z		0x04
#	define SIS6326_V_X		0x08
#	define SIS6326_V_Y		0x0c
#	define SIS6326_V_ARGB		0x10
#	define SIS6326_V_U		0x14
#	define SIS6326_V_V		0x18
#	define SIS6326_V_W		0x1c
#define SIS6326_3D_VERTEX_STRIDE 0x20
#define SIS6326_3D_PrimitiveSet	0x89f8
#	define SIS6326_PS_GOURAUD	(4 << 18)
#	define SIS6326_PS_TOP_A		(0 << 16)
#	define SIS6326_PS_MID_B		(1 << 14)
#	define SIS6326_PS_BOT_B		(1 << 12)
#	define SIS6326_PS_BOT_C		(2 << 12)
#	define SIS6326_PS_FIRE_ARGB(v)	((1 + 2 * (v)) << 8)
#	define SIS6326_PS_FIRE_W(v)	((2 + 2 * (v)) << 8)
#	define SIS6326_PS_FIRE_MASK	(0xf << 8)
#	define SIS6326_PS_DIR		(1 << 7)
#define SIS6326_3D_STATUS	0x89fc
#	define SIS6326_3D_QUEUE(st)	(((st) >> 16) & 0xfff)
#	define SIS6326_3D_IDLE		0x00000002	/* and queue empty */
#define SIS6326_3D_TEnable	0x8a00
#	define SIS6326_TE_DITHER	0x00000001
#	define SIS6326_TE_TRANSPARENCY	0x00000002
#	define SIS6326_TE_BLEND		0x00000004
#	define SIS6326_TE_FOG		0x00000008
#	define SIS6326_TE_SPECULAR	0x00000010
#	define SIS6326_TE_LARGE_CACHE	0x00000020
#	define SIS6326_TE_TEX_CACHE	0x00000080
#	define SIS6326_TE_TEX_TRANSP	0x00000100
#	define SIS6326_TE_TEX_PERSP	0x00000200
#	define SIS6326_TE_TEXTURE	0x00000400
#	define SIS6326_TE_SETUP		0x00000800
#	define SIS6326_TE_ALPHA_BUFFER	0x00010000
#	define SIS6326_TE_ALPHA_TEST	0x00020000
#	define SIS6326_TE_ALPHA_WRITE	0x00040000
#	define SIS6326_TE_Z_TEST	0x00100000
#	define SIS6326_TE_Z_WRITE	0x00200000
#	define SIS6326_TE_TEX_MASK	0x00000780
#define SIS6326_3D_ZSet		0x8a04
#	define SIS6326_ZSET_TEST_MASK	0x00070000
#	define SIS6326_ZFORMAT_Z16	0x00100000
#define SIS6326_3D_ZAddress	0x8a08
#define SIS6326_3D_AlphaSet	0x8a0c
#	define SIS6326_ALPHA_KEEP_MASK	0x07ff0000	/* test, reference */
#	define SIS6326_ALPHA_FORMAT_A8	0x30000000
#	define SIS6326_ALPHA_MAX_PITCH	0xfff		/* bytes */
#define SIS6326_3D_AlphaAddress	0x8a10
#define SIS6326_3D_DstSet	0x8a14
#	define SIS6326_DST_ROP_MASK	0x0f000000
#define SIS6326_3D_DstAddress	0x8a18
#define SIS6326_3D_FogSet	0x8a20
#	define SIS6326_FOG_KEEP_MASK	0x01ffffff	/* mode, colour */
#define SIS6326_3D_TransLow	0x8a24
#define SIS6326_3D_Blend	0x8a28
#define SIS6326_3D_ClipTopBottom 0x8a30
#define SIS6326_3D_ClipLeftRight 0x8a34
#define SIS6326_3D_TextureSet	0x8a38
#	define SIS6326_TEXSET_CLEAR_CACHE 0x00000010
#	define SIS6326_TEXSET_LEVEL(set) (((set) >> 8) & 0xf)
#	define SIS6326_TEXSET_KEEP_MASK	0xffffff0f	/* not system memory, cache */
#define SIS6326_3D_TextureBlend	0x8a3c
#define SIS6326_3D_TransHigh	0x8a40
#define SIS6326_3D_TextureAddress0 0x8a44
#define SIS6326_3D_TexturePitch01 0x8a6c
#	define SIS6326_TEX_PITCH_EXP_SHIFT 7	/* (2 M + 1) * 4 << E bytes */
#define SIS6326_3D_TextureSize	0x8a80
#	define SIS6326_TEXSIZE_WLOG2(sz) ((sz) >> 28)
#	define SIS6326_TEXSIZE_HLOG2(sz) (((sz) >> 24) & 0xf)
#define SIS6326_3D_TextureColor0 0x8a84
#define SIS6326_3D_TextureColor1 0x8a88
#define SIS6326_3D_TextureLumColor 0x8a8c
#define SIS6326_3D_TextureBorder 0x8a90
#define SIS6326_3D_EndPrimitiveList 0x8aff

static inline bool sis_is_6326(struct sis_device *sdev)
{
	return sdev->chipset == SIS_CHIP_6326;
}

/* Writes a register through the command queue, counting free entries like
 * the X driver does; writes are dropped once the queue stalled
 */
static inline void sis_out(struct sis_device *sdev, u32 reg, u32 val)
{
	if (sdev->queue_free > 0)
		sdev->queue_free--;
	else if (sis_queue_wait(sdev, 1))
		return;
	SIS_WRITE(reg, val);
	if (sdev->mmio_wc)
		wmb();
}

static inline void sis_out8(struct sis_device *sdev, u32 reg, u8 val)
{
	if (sdev->queue_free > 0)
		sdev->queue_free--;
	else if (sis_queue_wait(sdev, 1))
		return;
	SIS_WRITE8(reg, val);
	if (sdev->mmio_wc)
		wmb();
}

static inline int sis_queue_error(struct sis_device *sdev)
{
	return READ_ONCE(sdev->hung) ? -EIO : 0;
}

static inline u8 sis_sr_read(struct sis_device *sdev, u8 index)
{
	iowrite8(index, sdev->relio + SIS_RELIO_SR_INDEX);
	return ioread8(sdev->relio + SIS_RELIO_SR_DATA);
}

static inline void sis_sr_write(struct sis_device *sdev, u8 index, u8 val)
{
	iowrite8(index, sdev->relio + SIS_RELIO_SR_INDEX);
	iowrite8(val, sdev->relio + SIS_RELIO_SR_DATA);
}

#endif
