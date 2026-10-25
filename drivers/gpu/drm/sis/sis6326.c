// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * SiS 6326: chip setup and the validated packets for its 2D engine and its
 * own 3D register layout (datasheet docs/sis6326.pdf, register probes in
 * tmp/sis6326).  Both engines address the first 4 MB of video memory with
 * byte addresses and pitches and share one command queue.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/delay.h>

#include "sis_drv.h"
#include "sis_submit.h"

#define SIS6326_SR_UNLOCKED	0xa1
#define SIS6326_MAX_PITCH	0x3fff	/* 14 bit destination and Z pitch */
#define SIS6326_MAX_DIM		4096	/* 13 bit sign-magnitude clip edges */

static u8 sis6326_unlock(struct sis_device *sdev)
{
	u8 lock = sis_sr_read(sdev, SIS_SR_PASSWORD);

	if (lock != SIS6326_SR_UNLOCKED)
		sis_sr_write(sdev, SIS_SR_PASSWORD, SIS_SR_UNLOCK);
	return lock;
}

static void sis6326_relock(struct sis_device *sdev, u8 lock)
{
	if (lock != SIS6326_SR_UNLOCKED)
		sis_sr_write(sdev, SIS_SR_PASSWORD, 0x00);
}

/* Memory configuration in SR0C like the X driver's sisOldSetup() */
resource_size_t sis6326_probe_vram(struct sis_device *sdev)
{
	static const u8 mbytes[8] = { 1, 2, 4, 0, 0, 2, 4, 8 };
	u8 cfg = sis_sr_read(sdev, SIS_SR_6326_MEMCFG);

	return (resource_size_t)mbytes[((cfg & 0x10) >> 2) |
				       ((cfg & 0x06) >> 1)] * SZ_1M;
}

/* 3D engine on and most of the turbo queue for 3D commands (SR3C: 2D
 * 4 KB, 3D 28 KB) like the Utah-GLX driver did
 */
static void sis6326_enable_3d(struct sis_device *sdev)
{
	u8 v = sis_sr_read(sdev, SIS_SR_6326_3D);

	if (!(v & SIS_SR39_6326_3D))
		sis_sr_write(sdev, SIS_SR_6326_3D, v | SIS_SR39_6326_3D);
	v = sis_sr_read(sdev, SIS_SR_6326_TQ_SPLIT);
	if ((v & SIS_SR3C_TQ_3D) != SIS_SR3C_TQ_3D)
		sis_sr_write(sdev, SIS_SR_6326_TQ_SPLIT, v | SIS_SR3C_TQ_3D);
}

/*
 * Enables MMIO at BAR 1, the linear aperture at BAR 0 (unless the X driver
 * already placed it there), engine programming and the 3D engine, which
 * reads as all ones while SR39 D2 is clear.
 */
int sis6326_hw_init(struct sis_device *sdev)
{
	struct pci_dev *pdev = to_pci_dev(sdev->drm.dev);
	resource_size_t fb = pci_resource_start(pdev, 0);
	u8 lock, v;

	lock = sis6326_unlock(sdev);
	if (sis_sr_read(sdev, SIS_SR_PASSWORD) != SIS6326_SR_UNLOCKED) {
		drm_err(&sdev->drm, "relocated I/O ports not usable\n");
		return -ENODEV;
	}

	v = sis_sr_read(sdev, SIS_SR_6326_MMIO);
	if ((v & (SIS_SR0B_MMIO_PCI | SIS_SR0B_IO_GATING)) !=
	    (SIS_SR0B_MMIO_PCI | SIS_SR0B_IO_GATING))
		sis_sr_write(sdev, SIS_SR_6326_MMIO, v | SIS_SR0B_MMIO_PCI |
			     SIS_SR0B_IO_GATING);

	/* SR20 holds address bits 26:19, SR21 bits 31:27 and the size */
	if (sis_sr_read(sdev, 0x20) != ((fb & 0x07f80000) >> 19) ||
	    (sis_sr_read(sdev, 0x21) & 0x1f) != ((fb & 0xf8000000) >> 27)) {
		sis_sr_write(sdev, 0x20, (fb & 0x07f80000) >> 19);
		sis_sr_write(sdev, 0x21, ((fb & 0xf8000000) >> 27) | 0x60);
	}

	v = sis_sr_read(sdev, SIS_SR_6326_ENGINE);
	if (!(v & SIS_SR27_6326_ENGINE))
		sis_sr_write(sdev, SIS_SR_6326_ENGINE, v | SIS_SR27_6326_ENGINE);
	sis6326_enable_3d(sdev);

	sdev->vram_size = min3(sis6326_probe_vram(sdev),
			       pci_resource_len(pdev, 0),
			       (resource_size_t)SIS6326_ENGINE_VRAM);

	sis6326_relock(sdev, lock);
	return 0;
}

/* Bytes from the turbo queue (SR2C in 32 KB units) to the end of the
 * engine addressable memory, the hardware cursor lives above it
 */
u64 sis6326_tq_top(struct sis_device *sdev)
{
	u8 lock, base, set;
	u64 start;

	lock = sis6326_unlock(sdev);
	base = sis_sr_read(sdev, SIS_SR_6326_TQ_BASE);
	set = sis_sr_read(sdev, SIS_SR_6326_ENGINE);
	sis6326_relock(sdev, lock);

	if (!(set & SIS_SR27_6326_TQ))
		return 0;
	start = (u64)(base & 0x7f) * SZ_32K;
	return start < sdev->vram_size ? sdev->vram_size - start : 0;
}

/* Bytes per pixel the 2D engine works with: it follows the display mode */
static u32 sis6326_2d_cpp(struct sis_device *sdev)
{
	u8 lock, sr06;

	lock = sis6326_unlock(sdev);
	sr06 = sis_sr_read(sdev, 0x06);
	sis6326_relock(sdev, lock);

	if (sr06 & 0x10)
		return 3;
	return sr06 & 0x0c ? 2 : 1;
}

#define OUT(reg, val)	sis_out(sdev, reg, val)

static inline void sis_out16(struct sis_device *sdev, u32 reg, u16 val)
{
	if (sdev->queue_free > 0)
		sdev->queue_free--;
	else if (sis_queue_wait(sdev, 1))
		return;
	writew(val, sdev->mmio + reg);
	if (sdev->mmio_wc)
		wmb();
}

/* The 2D registers are not to be touched while an operation runs */
static int sis6326_wait_engine(struct sis_device *sdev)
{
	unsigned long timeout = jiffies + SIS_LOCKUP_TIMEOUT;

	while (!sis_engine_idle(sdev)) {
		if (READ_ONCE(sdev->hung))
			return -EIO;
		if (time_after(jiffies, timeout)) {
			drm_err(&sdev->drm, "engine lockup, status 0x%08x 0x%08x\n",
				SIS_READ(SIS6326_STATUS),
				SIS_READ(SIS6326_3D_STATUS));
			WRITE_ONCE(sdev->hung, true);
			wake_up_all(&sdev->fence_queue);
			return -EIO;
		}
		udelay(1);
	}
	sdev->queue_free = 0;
	return 0;
}

/* ================================================================
 * 3D
 */

/* CLEAR, COPY_INVERTED, COPY and SET do not depend on the destination */
static bool sis6326_rop_skips_dst(u32 dstset)
{
	switch ((dstset & SIS6326_DST_ROP_MASK) >> 24) {
	case 0x0: case 0x3: case 0xc: case 0xf:
		return true;
	default:
		return false;
	}
}

int sis6326_pkt_context(struct sis_submit *s, const u32 *data)
{
	struct drm_sis_pkt_context_6326 ctx;
	u32 cpp, dstfmt, zpitch;
	int ret;

	memcpy(&ctx, data, sizeof(ctx));

	switch (ctx.color_format) {
	case SIS_COLOR_RGB565:
		cpp = 2;
		dstfmt = SIS_DST_FORMAT_RGB565;
		break;
	case SIS_COLOR_ARGB8888:
		cpp = 4;
		dstfmt = SIS_DST_FORMAT_ARGB8888;
		break;
	default:
		return SIS_REJECT(s, "context color format %u", ctx.color_format);
	}

	if (ctx.pad || !ctx.width || ctx.width > SIS6326_MAX_DIM ||
	    !ctx.height || ctx.height > SIS6326_MAX_DIM ||
	    !ctx.color_pitch || ctx.color_pitch % 4 ||
	    ctx.color_pitch > SIS6326_MAX_PITCH ||
	    ctx.width * cpp > ctx.color_pitch || ctx.color_offset % 16)
		return SIS_REJECT(s, "context %ux%u pitch %u offset 0x%x",
				  ctx.width, ctx.height, ctx.color_pitch,
				  ctx.color_offset);

	ret = sis_lookup_bo(s, ctx.color_bo, ctx.color_offset,
			    sis_rect_extent(ctx.color_pitch, cpp, ctx.width,
					    ctx.height),
			    SIS_SUBMIT_BO_WRITE, &s->dstaddr);
	if (ret)
		return ret;

	if (ctx.depth_bo != SIS_NO_BO) {
		if (ctx.depth_format != SIS_DEPTH_Z16 || !ctx.depth_pitch ||
		    ctx.depth_pitch % 4 || ctx.depth_pitch > SIS6326_MAX_PITCH ||
		    ctx.width * 2 > ctx.depth_pitch || ctx.depth_offset % 16)
			return SIS_REJECT(s, "context depth format %u pitch %u offset 0x%x",
					  ctx.depth_format, ctx.depth_pitch,
					  ctx.depth_offset);
		ret = sis_lookup_bo(s, ctx.depth_bo, ctx.depth_offset,
				    sis_rect_extent(ctx.depth_pitch, 2,
						    ctx.width, ctx.height),
				    SIS_SUBMIT_BO_WRITE, &s->zaddr);
		if (ret)
			return ret;
		zpitch = ctx.depth_pitch;
	} else {
		/* Stray depth accesses stay inside the color buffer */
		zpitch = ctx.color_pitch;
		s->zaddr = s->dstaddr;
	}

	if (ctx.alpha_bo != SIS_NO_BO) {
		if (cpp != 2 || !ctx.alpha_pitch || ctx.alpha_pitch < ctx.width ||
		    ctx.alpha_pitch > SIS6326_ALPHA_MAX_PITCH)
			return SIS_REJECT(s, "context alpha pitch %u", ctx.alpha_pitch);
		ret = sis_lookup_bo(s, ctx.alpha_bo, ctx.alpha_offset,
				    sis_rect_extent(ctx.alpha_pitch, 1,
						    ctx.width, ctx.height),
				    SIS_SUBMIT_BO_WRITE, &s->alphaaddr);
		if (ret)
			return ret;
	} else {
		s->alphaaddr = s->dstaddr;
	}

	/* Triangle setup is always on, the engine draws nothing without it;
	 * texturing needs a texture packet after this context
	 */
	s->tenable = (ctx.tenable & (SIS6326_TE_DITHER | SIS6326_TE_TRANSPARENCY |
				     SIS6326_TE_BLEND | SIS6326_TE_FOG |
				     SIS6326_TE_SPECULAR | SIS6326_TE_LARGE_CACHE |
				     SIS6326_TE_TEX_MASK |
				     SIS6326_TE_ALPHA_TEST)) | SIS6326_TE_SETUP;
	if (ctx.depth_bo != SIS_NO_BO)
		s->tenable |= ctx.tenable & (SIS6326_TE_Z_TEST | SIS6326_TE_Z_WRITE);
	if (ctx.alpha_bo != SIS_NO_BO)
		s->tenable |= ctx.tenable & (SIS6326_TE_ALPHA_BUFFER |
					     SIS6326_TE_ALPHA_WRITE);
	s->tex6326.valid = false;

	/* Raster operations reading the destination lock the engine up when
	 * combined with alpha buffer writes (blending does not)
	 */
	if ((s->tenable & SIS6326_TE_ALPHA_WRITE) &&
	    !sis6326_rop_skips_dst(ctx.dstset))
		return SIS_REJECT(s, "6326 raster operation 0x%x with alpha writes",
				  (ctx.dstset & SIS6326_DST_ROP_MASK) >> 24);

	s->zset = (ctx.zset & SIS6326_ZSET_TEST_MASK) | SIS6326_ZFORMAT_Z16 |
		  zpitch;
	s->alphaset = ctx.alphaset & SIS6326_ALPHA_KEEP_MASK;
	if (ctx.alpha_bo != SIS_NO_BO)
		s->alphaset |= SIS6326_ALPHA_FORMAT_A8 | ctx.alpha_pitch;
	s->dstset = (ctx.dstset & SIS6326_DST_ROP_MASK) | dstfmt |
		    ctx.color_pitch;
	s->fogset = ctx.fogset & SIS6326_FOG_KEEP_MASK;
	s->translow = ctx.trans_low & 0x00ffffff;
	s->blend = ctx.blend;

	s->width = ctx.width;
	s->height = ctx.height;
	s->ctx_valid = true;
	s->clip.x1 = 0;
	s->clip.y1 = 0;
	s->clip.x2 = ctx.width;
	s->clip.y2 = ctx.height;
	s->dirty |= SIS_DIRTY_CONTEXT | SIS_DIRTY_CLIP;
	return 0;
}

static int sis6326_emit_state(struct sis_submit *s)
{
	struct sis_device *sdev = s->sdev;

	if (s->dirty & SIS_DIRTY_CONTEXT) {
		/* Mode sets through the VGA BIOS clear SR39 (the 3D block then
		 * reads all ones and ignores writes) and the queue split
		 */
		{
			u8 lock = sis6326_unlock(sdev);

			sis6326_enable_3d(sdev);
			sis6326_relock(sdev, lock);
		}
		OUT(SIS6326_3D_TEnable, s->tenable);
		OUT(SIS6326_3D_ZSet, s->zset);
		OUT(SIS6326_3D_ZAddress, s->zaddr);
		OUT(SIS6326_3D_AlphaSet, s->alphaset);
		OUT(SIS6326_3D_AlphaAddress, s->alphaaddr);
		OUT(SIS6326_3D_DstSet, s->dstset);
		OUT(SIS6326_3D_DstAddress, s->dstaddr);
		OUT(SIS6326_3D_FogSet, s->fogset);
		OUT(SIS6326_3D_TransLow, s->translow);
		OUT(SIS6326_3D_Blend, s->blend);
	}
	if (s->dirty & SIS_DIRTY_TEX0) {
		const struct sis6326_tex_regs *t = &s->tex6326;
		u32 i;

		/* Buffers may have moved or been written by the CPU */
		OUT(SIS6326_3D_TextureSet, t->set | SIS6326_TEXSET_CLEAR_CACHE);
		OUT(SIS6326_3D_TextureSet, t->set);
		OUT(SIS6326_3D_TextureBlend, t->blend);
		OUT(SIS6326_3D_TransHigh, t->trans_high);
		OUT(SIS6326_3D_TextureSize, t->size);
		OUT(SIS6326_3D_TextureColor0, t->color0);
		OUT(SIS6326_3D_TextureColor1, t->color1);
		OUT(SIS6326_3D_TextureLumColor, t->lum);
		OUT(SIS6326_3D_TextureBorder, t->border);

		/* Unused levels repeat the last one so no stale address is
		 * ever fetched, even levels in the upper pitch halves
		 */
		for (i = 0; i < SIS_TEX_LEVELS_6326; i++) {
			u32 l = min(i, t->nlevels - 1);

			OUT(SIS6326_3D_TextureAddress0 + i * 4, t->addr[l]);
			if (i & 1)
				continue;
			OUT(SIS6326_3D_TexturePitch01 + i * 2, (t->pitch[l] << 16) |
			    t->pitch[min(i + 1, t->nlevels - 1)]);
		}
	}
	if (s->dirty & SIS_DIRTY_CLIP) {
		/* Inclusive bounds */
		OUT(SIS6326_3D_ClipTopBottom, (s->clip.y1 << 13) | (s->clip.y2 - 1));
		OUT(SIS6326_3D_ClipLeftRight, (s->clip.x1 << 13) | (s->clip.x2 - 1));
	}
	s->dirty = 0;
	return sis_queue_error(sdev);
}

/* Bytes per texel of the byte sized 6326 texel formats, 0 for others */
static u32 sis6326_texel_bytes(u32 format)
{
	switch (format & 0x7f) {
	case 0x33:			/* L8 */
	case 0x38:			/* AL44 */
	case 0x40: case 0x41: case 0x42: case 0x43:	/* 8 bpp RGB */
		return 1;
	case 0x3c:			/* AL88 */
	case 0x50: case 0x51: case 0x52: case 0x53:	/* 16 bpp RGB */
	case 0x57: case 0x5b: case 0x5f:
		return 2;
	case 0x63: case 0x67: case 0x68:		/* 24 bpp */
		return 3;
	case 0x73: case 0x74:				/* 32 bpp */
		return 4;
	default:
		return 0;
	}
}

int sis6326_pkt_texture(struct sis_submit *s, const u32 *data)
{
	struct drm_sis_pkt_texture_6326 pkt;
	struct sis6326_tex_regs *t = &s->tex6326;
	struct sis_submit_bo *sbo;
	u32 bpp, wlog2, hlog2, last, l;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (!s->ctx_valid)
		return SIS_REJECT(s, "texture without context");

	bpp = sis6326_texel_bytes(pkt.set >> 24);
	wlog2 = SIS6326_TEXSIZE_WLOG2(pkt.size);
	hlog2 = SIS6326_TEXSIZE_HLOG2(pkt.size);
	last = SIS6326_TEXSET_LEVEL(pkt.set);
	if (pkt.pad || !bpp || wlog2 > 9 || hlog2 > 9 ||
	    last > max(wlog2, hlog2) || last >= SIS_TEX_LEVELS_6326 ||
	    (pkt.set & 0x7) > 5)
		return SIS_REJECT(s, "6326 texture set 0x%08x size 0x%08x",
				  pkt.set, pkt.size);

	/* One buffer object for all levels */
	ret = sis_check_bo(s, pkt.bo, 0, 1, SIS_SUBMIT_BO_READ, &sbo);
	if (ret)
		return ret;

	for (l = 0; l <= last; l++) {
		u32 w = max(1u << wlog2 >> l, 1u), h = max(1u << hlog2 >> l, 1u);
		u32 pitch = pkt.pitch[l];
		u32 exp;

		/* Power of two pitches only: rows and columns are or'ed */
		if (!is_power_of_2(pitch) || pitch < 4 || pitch < w * bpp)
			return SIS_REJECT(s, "6326 texture level %u pitch %u", l,
					  pitch);
		exp = ilog2(pitch) - 2;
		if (exp > 15 || pkt.offset[l] % 4)
			return SIS_REJECT(s, "6326 texture level %u pitch %u offset 0x%x",
					  l, pitch, pkt.offset[l]);
		ret = sis_check_bo(s, pkt.bo, pkt.offset[l],
				   sis_rect_extent(pitch, bpp, w, h),
				   SIS_SUBMIT_BO_READ, &sbo);
		if (ret)
			return ret;
		t->addr[l] = sbo->addr + pkt.offset[l];
		t->pitch[l] = exp << SIS6326_TEX_PITCH_EXP_SHIFT;
	}
	sbo->vram_only = true;

	t->set = pkt.set & SIS6326_TEXSET_KEEP_MASK;
	t->blend = pkt.blend;
	t->trans_high = pkt.trans_high & 0x00ffffff;
	t->size = pkt.size;
	t->color0 = pkt.color0 & 0x00ffffff;
	t->color1 = pkt.color1 & 0x00ffffff;
	t->lum = pkt.lum_color & 0x00ffffff;
	t->border = pkt.border;
	t->nlevels = last + 1;
	t->valid = true;
	s->dirty |= SIS_DIRTY_TEX0;
	return 0;
}

static u32 sis6326_vertex_dwords(u32 flags)
{
	return 4 + !!(flags & SIS_VTX_W) + !!(flags & SIS_VTX_SPEC) +
	       2 * !!(flags & SIS_VTX_UV0);
}

/* Vertex i of a primitive, the colour write last: it fires the engine */
static void sis6326_emit_vertex(struct sis_device *sdev, unsigned int i,
				const u32 *v, u32 flags)
{
	u32 base = SIS6326_3D_VERTEX + i * SIS6326_3D_VERTEX_STRIDE;
	u32 n = 3, color;

	OUT(base + SIS6326_V_X, v[0]);
	OUT(base + SIS6326_V_Y, v[1]);
	OUT(base + SIS6326_V_Z, v[2]);
	if (flags & SIS_VTX_W)
		OUT(base + SIS6326_V_W, v[n++]);
	color = v[n++];
	if (flags & SIS_VTX_SPEC)
		OUT(base + SIS6326_V_FS, v[n++]);
	if (flags & SIS_VTX_UV0) {
		OUT(base + SIS6326_V_U, v[n]);
		OUT(base + SIS6326_V_V, v[n + 1]);
	}
	OUT(base + SIS6326_V_ARGB, color);
}

/*
 * Write combined, a triangle goes out as PCI bursts of whole vertices (the
 * engine takes single writes at only ~0.65 us each); c fires on W, last
 */
static void sis6326_emit_tri_burst(struct sis_device *sdev, const u32 *v,
				   u32 vsize, u32 flags)
{
	void __iomem *p = sdev->mmio + SIS6326_3D_VERTEX;
	unsigned int i;

	if (sis_queue_wait(sdev, 24))
		return;
	for (i = 0; i < 3; i++, v += vsize, p += SIS6326_3D_VERTEX_STRIDE) {
		u32 n = 3, w = 0x3f800000, fs = 0xff000000, uv[2] = { 0, 0 };
		u32 color;

		if (flags & SIS_VTX_W)
			w = v[n++];
		color = v[n++];
		if (flags & SIS_VTX_SPEC)
			fs = v[n++];
		if (flags & SIS_VTX_UV0) {
			uv[0] = v[n];
			uv[1] = v[n + 1];
		}
		if (i == 2)
			wmb();
		writel(fs, p + SIS6326_V_FS);
		writel(v[2], p + SIS6326_V_Z);
		writel(v[0], p + SIS6326_V_X);
		writel(v[1], p + SIS6326_V_Y);
		writel(color, p + SIS6326_V_ARGB);
		writel(uv[0], p + SIS6326_V_U);
		writel(uv[1], p + SIS6326_V_V);
		if (i == 2)
			wmb();
		writel(w, p + SIS6326_V_W);
	}
	wmb();
}

/*
 * Vertex a is the top/start/point vertex, b the middle (triangles) or end
 * (lines), c the bottom; the direction dword selects right to left spans
 * for triangles and Y major lines.
 */
int sis6326_pkt_vertex(struct sis_submit *s, const u32 *data, u32 ndw)
{
	static const u32 prim_bits[] = {
		[SIS_PRIM_POINTS] = (1 << 18) | SIS6326_PS_TOP_A |
				    SIS6326_PS_FIRE_ARGB(0) | 0,
		[SIS_PRIM_LINES] = SIS6326_PS_GOURAUD | SIS6326_PS_TOP_A |
				   SIS6326_PS_BOT_B | SIS6326_PS_FIRE_ARGB(1) | 1,
		[SIS_PRIM_TRIANGLES] = SIS6326_PS_GOURAUD | SIS6326_PS_TOP_A |
				       SIS6326_PS_MID_B | SIS6326_PS_BOT_C |
				       SIS6326_PS_FIRE_ARGB(2) | 2,
	};
	const struct drm_sis_pkt_vertex *hdr = (const void *)data;
	const u32 hdw = sizeof(*hdr) / 4;
	struct sis_device *sdev = s->sdev;
	bool burst;
	u32 vsize, nv, pdw, i, j;
	const u32 *v;
	int ret;

	if (!s->ctx_valid)
		return SIS_REJECT(s, "vertices without context");
	if (ndw < hdw || hdr->prim > SIS_PRIM_TRIANGLES ||
	    hdr->flags & ~(SIS_VTX_W | SIS_VTX_SPEC | SIS_VTX_UV0 | SIS_VTX_DIR) ||
	    (hdr->prim != SIS_PRIM_POINTS && !(hdr->flags & SIS_VTX_DIR)))
		return SIS_REJECT(s, "6326 vertex packet prim %u flags 0x%x",
				  ndw < hdw ? 0 : hdr->prim,
				  ndw < hdw ? 0 : hdr->flags);

	vsize = sis6326_vertex_dwords(hdr->flags);
	nv = hdr->prim + 1;
	pdw = nv * vsize + !!(hdr->flags & SIS_VTX_DIR);
	ndw -= hdw;
	if (!ndw || ndw % pdw || ndw * 4 > SIS_VTX_CHUNK_SIZE)
		return SIS_REJECT(s, "vertex packet of %u dwords, %u per primitive",
				  ndw, pdw);

	if ((s->tenable & SIS6326_TE_TEXTURE) && !s->tex6326.valid)
		return SIS_REJECT(s, "6326 texturing without texture state");

	if (!s->emit)
		return 0;

	s->wrote = true;
	ret = sis6326_emit_state(s);
	if (ret)
		return ret;

	burst = sdev->mmio_wc && hdr->prim == SIS_PRIM_TRIANGLES;
	v = data + hdw;
	for (i = 0; i < ndw / pdw && !READ_ONCE(sdev->hung); i++) {
		u32 ps = prim_bits[hdr->prim];

		if ((hdr->flags & SIS_VTX_DIR) && (*v++ & 1))
			ps |= SIS6326_PS_DIR;
		if (burst)
			ps = (ps & ~SIS6326_PS_FIRE_MASK) | SIS6326_PS_FIRE_W(2);
		if (ps != s->primset) {
			OUT(SIS6326_3D_PrimitiveSet, ps);
			s->primset = ps;
		}
		if (burst) {
			sis6326_emit_tri_burst(sdev, v, vsize, hdr->flags);
			v += 3 * vsize;
		} else {
			for (j = 0; j < nv; j++, v += vsize)
				sis6326_emit_vertex(sdev, j, v, hdr->flags);
		}
		/* two lines in a row with depth test stop the engine without TEND */
		if (hdr->prim != SIS_PRIM_TRIANGLES)
			sis_out8(sdev, SIS6326_3D_EndPrimitiveList, 0xff);
	}
	if (hdr->prim == SIS_PRIM_TRIANGLES)
		sis_out8(sdev, SIS6326_3D_EndPrimitiveList, 0xff);
	return sis_queue_error(sdev);
}

/* ================================================================
 * 2D
 */

/* Byte address of pixel (x, y) of a rectangle checked against its buffer */
static int sis6326_check_rect(struct sis_submit *s, u32 index, u32 offset,
			      u32 pitch, u32 cpp, u32 x, u32 y, u32 w, u32 h,
			      u32 flags, u32 *addr)
{
	int ret;

	if (!pitch || pitch % cpp || pitch > SIS6326_2D_MAX_PITCH || !w || !h ||
	    (u64)w * cpp > SIS6326_2D_MAX_DIM || h > SIS6326_2D_MAX_DIM ||
	    ((u64)x + w) * cpp > pitch || offset % 16 ||
	    (u64)offset + (u64)y * pitch > U32_MAX)
		return SIS_REJECT(s, "6326 rect %u,%u %ux%u pitch %u offset 0x%x",
				  x, y, w, h, pitch, offset);

	ret = sis_lookup_bo(s, index, offset + y * pitch,
			    sis_rect_extent(pitch, cpp, x + w, h), flags, addr);
	*addr += x * cpp;
	return ret;
}

int sis6326_pkt_fill(struct sis_submit *s, const u32 *data)
{
	struct sis_device *sdev = s->sdev;
	struct drm_sis_pkt_fill pkt;
	u32 dst;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (pkt.cpp != 2 || pkt.pad)
		return SIS_REJECT(s, "6326 fill cpp %u", pkt.cpp);
	ret = sis6326_check_rect(s, pkt.bo, pkt.offset, pkt.pitch, pkt.cpp,
				 pkt.x, pkt.y, pkt.width, pkt.height,
				 SIS_SUBMIT_BO_WRITE, &dst);
	if (ret || !s->emit)
		return ret;
	if (sis6326_2d_cpp(sdev) != pkt.cpp)
		return SIS_REJECT(s, "6326 fill cpp %u in a %u byte display mode",
				  pkt.cpp, sis6326_2d_cpp(sdev));

	s->wrote = true;
	ret = sis6326_wait_engine(sdev);
	if (ret)
		return ret;
	OUT(SIS6326_FG, (SIS6326_ROP_SRC << 24) | (pkt.value & 0xffffff));
	OUT(SIS6326_BG, (SIS6326_ROP_SRC << 24) | (pkt.value & 0xffffff));
	OUT(SIS6326_PITCH, (pkt.pitch << 16) | pkt.pitch);
	OUT(SIS6326_HEIGHT_WIDTH, ((pkt.height - 1) << 16) |
	    (pkt.width * pkt.cpp - 1));
	OUT(SIS6326_DST_ADDR, dst);
	sis_out16(sdev, SIS6326_CMD, SIS6326_CMD_SRC_BG | SIS6326_CMD_X_INC |
		  SIS6326_CMD_Y_INC);
	return sis_queue_error(sdev);
}

int sis6326_pkt_blit(struct sis_submit *s, const u32 *data)
{
	struct sis_device *sdev = s->sdev;
	struct drm_sis_pkt_blit pkt;
	u32 cmd = SIS6326_CMD_SRC_VIDEO | SIS6326_CMD_X_INC | SIS6326_CMD_Y_INC;
	u32 src, dst, last_row, last_byte;
	int ret;

	memcpy(&pkt, data, sizeof(pkt));

	if (pkt.cpp != 2 || pkt.pad)
		return SIS_REJECT(s, "6326 blit cpp %u", pkt.cpp);
	ret = sis6326_check_rect(s, pkt.src_bo, pkt.src_offset, pkt.src_pitch,
				 pkt.cpp, pkt.src_x, pkt.src_y, pkt.width,
				 pkt.height, SIS_SUBMIT_BO_READ, &src);
	if (ret)
		return ret;
	ret = sis6326_check_rect(s, pkt.dst_bo, pkt.dst_offset, pkt.dst_pitch,
				 pkt.cpp, pkt.dst_x, pkt.dst_y, pkt.width,
				 pkt.height, SIS_SUBMIT_BO_WRITE, &dst);
	if (ret || !s->emit)
		return ret;
	if (sis6326_2d_cpp(sdev) != pkt.cpp)
		return SIS_REJECT(s, "6326 blit cpp %u in a %u byte display mode",
				  pkt.cpp, sis6326_2d_cpp(sdev));

	/* Overlapping copies inside one surface run against the move,
	 * decreasing X starts at the last byte of the row
	 */
	if (s->bos[pkt.src_bo].bo == s->bos[pkt.dst_bo].bo &&
	    pkt.src_pitch == pkt.dst_pitch && pkt.src_offset == pkt.dst_offset) {
		last_row = (pkt.height - 1) * pkt.src_pitch;
		last_byte = pkt.width * pkt.cpp - 1;
		if (pkt.src_y < pkt.dst_y) {
			cmd &= ~SIS6326_CMD_Y_INC;
			src += last_row;
			dst += last_row;
		} else if (pkt.src_y == pkt.dst_y && pkt.src_x < pkt.dst_x) {
			cmd &= ~SIS6326_CMD_X_INC;
			src += last_byte;
			dst += last_byte;
		}
	}

	s->wrote = true;
	ret = sis6326_wait_engine(sdev);
	if (ret)
		return ret;
	OUT(SIS6326_FG, SIS6326_ROP_SRC << 24);
	OUT(SIS6326_BG, SIS6326_ROP_SRC << 24);
	OUT(SIS6326_PITCH, (pkt.dst_pitch << 16) | pkt.src_pitch);
	OUT(SIS6326_HEIGHT_WIDTH, ((pkt.height - 1) << 16) |
	    (pkt.width * pkt.cpp - 1));
	OUT(SIS6326_SRC_ADDR, src);
	OUT(SIS6326_DST_ADDR, dst);
	sis_out16(sdev, SIS6326_CMD, cmd);
	return sis_queue_error(sdev);
}
