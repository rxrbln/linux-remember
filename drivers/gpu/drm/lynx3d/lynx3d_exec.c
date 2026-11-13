// SPDX-License-Identifier: GPL-2.0
/*
 * Executor of validated Lynx3D command streams: the kernel's own register
 * writes (PIO), following the vendor D3D HAL's PIO path (D3D-NOTES.md
 * section 2 / 3) and the chip's Caps3D quirk word.  Register packets are
 * state blocks: with Caps3D bit 0 / 1 the engine idle first (the chip's
 * SR16 test, bit 1 bounded; on the 0820 then the SR15 bit 6 pulse), on
 * the 0820 DPR0E = 0x000f, then the MMIO stores in stream order (user
 * space emits the vendor flush order).  After a flip the next engine work
 * waits for 2D idle like the vendor's next kick.  Vertex packets
 * go unthrottled into the D3D vertex register layout with Go last, as the
 * HAL does without AGP textures: the chip holds the PCI write while its
 * FIFO is full, no FIFO count exists.  Kernel packets become the drawing
 * engine sequences of xf86-video-siliconmotion and the VPR0C flip.  A bus
 * master executor (LYNX3D_PARAM_DMA) would take the same validated stream,
 * whose packets already have the DMA layout.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include "lynx3d_submit.h"

struct lynx3d_pio {
	struct lynx3d_device *ldev;
	bool in_state;		/* inside a state block: packets since the idle wait */
	bool busy_2d;		/* 2D operation since the last idle wait */
	bool drawn;		/* 3D draw since the last idle wait */
	bool synced;		/* an idle wait in this submission */
	bool saved;
	u32 save[LYNX3D_2D_NR_SAVE];
};

static const u16 lynx3d_2d_save_regs[LYNX3D_2D_NR_SAVE] = LYNX3D_2D_SAVE_REGS;

static int lynx3d_pio_idle(struct lynx3d_pio *p)
{
	p->busy_2d = false;
	p->drawn = false;
	p->synced = true;
	return lynx3d_wait_hw_idle(p->ldev, "pio");
}

static __always_inline void lynx3d_pio_write(struct lynx3d_pio *p, u32 reg, u32 val)
{
	writel(val, p->ldev->regs + reg);
}

static int lynx3d_2d_save(struct lynx3d_pio *p);

/*
 * State block prologue (sub_baa06530 0xbaa067b1 / sub_baa0bdd0): idle wait
 * by Caps3D bits 0 / 1, on the 0820 the SR15 bit 6 pulse after it and
 * DPR0E = 0x000f as a 16 bit store.  Preceding 2D packets are waited for
 * in any case.  README errata of the 3D context start go here.
 */
static int lynx3d_state_begin(struct lynx3d_pio *p)
{
	struct lynx3d_device *ldev = p->ldev;
	u32 caps = ldev->caps3d;
	int ret = 0;

	if (caps & (LYNX3D_CAPS3D_IDLE_FLUSH | LYNX3D_CAPS3D_IDLE_LIMIT)) {
		ret = lynx3d_wait_state_idle(ldev);
		p->busy_2d = false;
		p->drawn = false;
		p->synced = true;
	} else if (p->busy_2d) {
		ret = lynx3d_pio_idle(p);
	}
	if (ret || !ldev->chip->flush_0e)
		return ret;
	lynx3d_2d_save(p);
	if (caps & LYNX3D_CAPS3D_IDLE_FLUSH)
		lynx3d_abort_pulse(ldev);
	writew(LYNX3D_2D_CMD16_3D, ldev->regs + LYNX3D_2D_CMD16);
	return 0;
}

/* Register packets: consecutive ones form one state block */
static int lynx3d_exec_regs(struct lynx3d_pio *p, u32 reg, const u32 *vals, u32 n)
{
	u32 i;
	int ret;

	if (!p->in_state) {
		ret = lynx3d_state_begin(p);
		if (ret)
			return ret;
		p->in_state = true;
	}
	for (i = 0; i < n; i++)
		lynx3d_pio_write(p, reg + 4 * i, vals[i]);
	return 0;
}

/*
 * One vertex of the DMA layout into the D3D vertex registers of set vs:
 * pos x, y, z; opt [diffuse], [specular], [1/w, s, t]
 */
static void lynx3d_exec_vertex(struct lynx3d_pio *p, u32 vs, u32 fvf,
			       const u32 *pos, const u32 *opt)
{
	u32 k = 0, diffuse = 0, specular = 0;

	lynx3d_pio_write(p, LYNX3D_VTX_REG(vs, LYNX3D_VTX_X), pos[0]);
	lynx3d_pio_write(p, LYNX3D_VTX_REG(vs, LYNX3D_VTX_Y), pos[1]);
	lynx3d_pio_write(p, LYNX3D_VTX_REG(vs, LYNX3D_VTX_Z), pos[2]);
	if (fvf & LYNX3D_FVF_DIFFUSE)
		diffuse = opt[k++];
	if (fvf & LYNX3D_FVF_SPECULAR)
		specular = opt[k++];
	if (fvf & LYNX3D_FVF_TEX1)
		lynx3d_pio_write(p, LYNX3D_VTX_REG(vs, LYNX3D_VTX_RHW), opt[k]);
	if (fvf & LYNX3D_FVF_DIFFUSE)
		lynx3d_pio_write(p, LYNX3D_VTX_REG(vs, LYNX3D_VTX_DIFFUSE), diffuse);
	if (fvf & LYNX3D_FVF_SPECULAR)
		lynx3d_pio_write(p, LYNX3D_VTX_REG(vs, LYNX3D_VTX_SPECULAR), specular);
	if (fvf & LYNX3D_FVF_TEX1) {
		lynx3d_pio_write(p, LYNX3D_VTX_REG(vs, LYNX3D_VTX_S), opt[k + 1]);
		lynx3d_pio_write(p, LYNX3D_VTX_REG(vs, LYNX3D_VTX_T), opt[k + 2]);
	}
	/* no D3D register of the second texture coordinates (validator refuses) */
	WARN_ON_ONCE(fvf & LYNX3D_FVF_TEX2);
}

static int lynx3d_exec_verts(struct lynx3d_pio *p, u32 hdr, const u32 *data)
{
	u32 vs = LYNX3D_VERTS_VS(hdr), fvf = LYNX3D_VERTS_FVF(hdr), go = hdr & 0x3ff;
	u32 nopt = lynx3d_fvf_dwords(fvf) - 3, i, last = vs;
	int ret = 0;

	/* 3D work waits for preceding 2D packets */
	if (p->busy_2d)
		ret = lynx3d_pio_idle(p);
	if (ret)
		return ret;
	p->in_state = false;
	if (vs == LYNX3D_VS_ALL) {
		for (i = 0; i < 3; i++)
			lynx3d_exec_vertex(p, i, fvf, data + 3 * i, data + 9 + nopt * i);
		last = 2;
	} else {
		lynx3d_exec_vertex(p, vs, fvf, data, data + 3);
	}
	/* Go of the last vertex set written, one register behind three addresses */
	if (go & (LYNX3D_GO_XY | LYNX3D_GO_ALL)) {
		lynx3d_pio_write(p, LYNX3D_VTX_REG(last, LYNX3D_VTX_GO), lynx3d_go_hw(go));
		p->drawn = true;
	}
	return 0;
}

/* ================================================================
 * Kernel packets
 */

/* The X server's 2D state, read once per submission with the engine idle */
static int lynx3d_2d_save(struct lynx3d_pio *p)
{
	int i;

	if (p->saved)
		return 0;
	for (i = 0; i < LYNX3D_2D_NR_SAVE; i++)
		p->save[i] = readl(p->ldev->regs + lynx3d_2d_save_regs[i]);
	p->saved = true;
	return 0;
}

/* 3D work before the operation drains first, else the display driver's
 * 2D wait (no hardware polygon / trapezoid commands are ever used)
 */
static int lynx3d_2d_begin(struct lynx3d_pio *p)
{
	int ret;

	p->in_state = false;
	if (p->drawn || !p->synced) {
		ret = lynx3d_pio_idle(p);
	} else {
		ret = lynx3d_wait_2d_idle(p->ldev);
		p->busy_2d = false;
	}
	return ret ?: lynx3d_2d_save(p);
}

/* Restores after the engine went idle, the command without its start bit last */
static int lynx3d_2d_restore(struct lynx3d_pio *p)
{
	int ret, i;

	ret = lynx3d_pio_idle(p);
	if (ret)
		return ret;
	for (i = 0; i < LYNX3D_2D_NR_SAVE; i++) {
		u32 reg = lynx3d_2d_save_regs[i], v = p->save[i];

		if (reg == LYNX3D_2D_CTRL)
			v &= ~LYNX3D_2D_START;
		lynx3d_pio_write(p, reg, v);
	}
	return 0;
}

/* Engine state of SMI_EngineReset / SMI_DisableClipping for one operation;
 * README errata of the 2D engine (Lynx3D copies, burst mode) go here
 */
static void lynx3d_2d_setup(struct lynx3d_pio *p, const struct lynx3d_kop *k)
{
	u32 pitch = k->dst_pitch << 16 | (k->type == LYNX3D_KPKT_BLIT ?
					  k->src_pitch : k->dst_pitch);
	u32 src = k->type == LYNX3D_KPKT_BLIT ? k->src : k->dst;

	lynx3d_pio_write(p, LYNX3D_2D_PITCH, pitch);
	lynx3d_pio_write(p, LYNX3D_2D_FORMAT, LYNX3D_2D_FMT(k->cpp) | LYNX3D_2D_PAT_ORIGIN);
	lynx3d_pio_write(p, LYNX3D_2D_CMP_MASK, 0xffffffff);
	lynx3d_pio_write(p, LYNX3D_2D_MASK, 0xffffffff);
	lynx3d_pio_write(p, LYNX3D_2D_SCISSOR_L, 0);
	lynx3d_pio_write(p, LYNX3D_2D_WINDOW, pitch);
	lynx3d_pio_write(p, LYNX3D_2D_SRC_BASE, src >> 3);
	lynx3d_pio_write(p, LYNX3D_2D_DST_BASE, k->dst >> 3);
}

/* SMI_SetupForSolidFill / SMI_SubsequentSolidFillRect */
static int lynx3d_exec_fill(struct lynx3d_pio *p, const struct lynx3d_kop *k)
{
	lynx3d_2d_setup(p, k);
	lynx3d_pio_write(p, LYNX3D_2D_FG, k->value);
	lynx3d_pio_write(p, LYNX3D_2D_PAT_LO, 0xffffffff);
	lynx3d_pio_write(p, LYNX3D_2D_PAT_HI, 0xffffffff);
	lynx3d_pio_write(p, LYNX3D_2D_DST, k->dx << 16 | k->dy);
	lynx3d_pio_write(p, LYNX3D_2D_DIM, k->w << 16 | k->h);
	lynx3d_pio_write(p, LYNX3D_2D_CTRL, LYNX3D_2D_START | LYNX3D_2D_ROP_PAT);
	return 0;
}

/* SMI_SetupForScreenToScreenCopy / SMI_SubsequentScreenToScreenCopy,
 * which waits for the engine idle before the coordinates
 */
static int lynx3d_exec_blit(struct lynx3d_pio *p, const struct lynx3d_kop *k)
{
	u32 sx = k->sx, sy = k->sy, dx = k->dx, dy = k->dy;
	int ret;

	if (k->r2l) {
		sx += k->w - 1;
		sy += k->h - 1;
		dx += k->w - 1;
		dy += k->h - 1;
	}
	lynx3d_2d_setup(p, k);
	ret = lynx3d_wait_2d_idle(p->ldev);
	if (ret)
		return ret;
	lynx3d_pio_write(p, LYNX3D_2D_SRC, sx << 16 | sy);
	lynx3d_pio_write(p, LYNX3D_2D_DST, dx << 16 | dy);
	lynx3d_pio_write(p, LYNX3D_2D_DIM, k->w << 16 | k->h);
	lynx3d_pio_write(p, LYNX3D_2D_CTRL, LYNX3D_2D_START |
			 (k->r2l ? LYNX3D_2D_R2L : 0) | LYNX3D_2D_ROP_COPY);
	return 0;
}

static int lynx3d_exec_kop(struct lynx3d_pio *p, struct lynx3d_submit *s,
			   const struct lynx3d_kop *k)
{
	int ret;

	switch (k->type) {
	case LYNX3D_KPKT_FILL:
	case LYNX3D_KPKT_BLIT:
		ret = lynx3d_2d_begin(p);
		if (!ret)
			ret = k->type == LYNX3D_KPKT_FILL ? lynx3d_exec_fill(p, k) :
							    lynx3d_exec_blit(p, k);
		p->busy_2d = true;
		return ret;
	case LYNX3D_KPKT_FLIP:
		/* the image is complete once the engine is idle */
		p->in_state = false;
		ret = lynx3d_pio_idle(p);
		if (ret)
			return ret;
		lynx3d_dma_flip(p->ldev);
		return lynx3d_flip_execute(p->ldev, &s->flip);
	}
	return -EINVAL;
}

/* ================================================================
 * Stream
 */

/* ================================================================
 * Bus master DMA (0720): the validated stream copied into the DMA buffer
 */

struct lynx3d_dmab {
	struct lynx3d_device *ldev;
	u32 *buf;
	u32 pos;		/* dwords */
};

/* End of buffer, kick; the other buffer is filled next */
static int lynx3d_dmab_kick(struct lynx3d_dmab *b)
{
	int ret;

	if (!b->pos)
		return 0;
	b->buf[b->pos++] = LYNX3D_DMA_END_BUFFER;
	ret = lynx3d_dma_kick(b->ldev, b->pos);
	b->buf = lynx3d_dma_buffer(b->ldev);
	b->pos = 0;
	return ret;
}

/*
 * One packet, never across a 4 KB block: a block with less room than the
 * packet is closed with the end of block mask and the packet starts at the
 * next block (sub_baa06b50); every block keeps a dword for its mask.  A
 * full buffer is kicked.
 */
static int lynx3d_dmab_put(struct lynx3d_dmab *b, u32 hdr, const u32 *data, u32 n)
{
	const u32 buf_dw = LYNX3D_DMA_BUF_SIZE / 4;
	u32 left;
	int ret;

	if (WARN_ON(n + 2 > LYNX3D_DMA_BLOCK_DW))
		return -EINVAL;
	left = LYNX3D_DMA_BLOCK_DW - b->pos % LYNX3D_DMA_BLOCK_DW;
	if (n + 2 > left) {
		if (b->pos + left + n + 2 > buf_dw) {
			ret = lynx3d_dmab_kick(b);
			if (ret)
				return ret;
		} else {
			b->buf[b->pos] = LYNX3D_DMA_END_BLOCK;
			b->pos += left;
		}
	}
	b->buf[b->pos++] = hdr;
	memcpy(&b->buf[b->pos], data, n * 4);
	b->pos += n;
	return 0;
}

/* Register bursts beyond one block go as several packets */
#define LYNX3D_DMA_REGS_MAX	(LYNX3D_DMA_BLOCK_DW - 2)

static int lynx3d_exec_dma(struct lynx3d_submit *s, const u32 *cmds, u32 ndw)
{
	struct lynx3d_device *ldev = s->ldev;
	struct lynx3d_pio p = { .ldev = ldev };
	struct lynx3d_dmab b = { .ldev = ldev, .buf = lynx3d_dma_buffer(ldev) };
	u32 pos = 0, kop = 0, hdr, n, reg, k, done;
	int ret = 0;

	while (!ret && pos < ndw) {
		hdr = cmds[pos];
		switch (LYNX3D_PKT_TYPE(hdr)) {
		case LYNX3D_PKT_REGS:
			reg = LYNX3D_REGS_REG(hdr);
			n = LYNX3D_REGS_COUNT(hdr);
			for (done = 0; !ret && done < n; done += k) {
				k = min(n - done, (u32)LYNX3D_DMA_REGS_MAX);
				ret = lynx3d_dmab_put(&b, LYNX3D_REGS(reg + 4 * done, k),
						      &cmds[pos + 1 + done], k);
			}
			pos += 1 + n;
			break;
		case LYNX3D_PKT_VERTS:
			n = (LYNX3D_VERTS_VS(hdr) == LYNX3D_VS_ALL ? 3 : 1) *
			    lynx3d_fvf_dwords(LYNX3D_VERTS_FVF(hdr));
			ret = lynx3d_dmab_put(&b, hdr, &cmds[pos + 1], n);
			pos += 1 + n;
			break;
		case LYNX3D_PKT_KERNEL:
			/* 2D and flips by register writes once the DMA drained */
			if (WARN_ON(kop >= s->nr_kops))
				return -EINVAL;
			ret = lynx3d_dmab_kick(&b) ?: lynx3d_dma_wait(ldev);
			if (!ret)
				ret = lynx3d_exec_kop(&p, s, &s->kops[kop++]);
			pos += 1 + LYNX3D_KPKT_NDW(hdr);
			break;
		default:
			WARN_ON_ONCE(1);
			return -EINVAL;
		}
	}
	if (!ret)
		ret = lynx3d_dmab_kick(&b);
	/* the X server's 2D state back, and its own register writes may follow:
	 * for the engine holder's other files (AIGLX) the DMA completes first
	 */
	if (!ret && (p.saved || ldev->engine_owner))
		ret = lynx3d_dma_wait(ldev);
	if (!ret && p.saved)
		ret = lynx3d_2d_restore(&p);
	return ret;
}

/* Runs a stream lynx3d_parse() accepted; submit_lock held, engine ready */
int lynx3d_exec(struct lynx3d_submit *s, const u32 *cmds, u32 ndw)
{
	struct lynx3d_pio p = { .ldev = s->ldev };
	u32 pos = 0, kop = 0, hdr;
	int ret = 0;

	if (s->ldev->dma_active)
		return lynx3d_exec_dma(s, cmds, ndw);
	while (!ret && pos < ndw) {
		hdr = cmds[pos];
		if (s->ldev->flip_2d_wait) {
			ret = lynx3d_wait_2d_idle(s->ldev);
			if (ret)
				break;
			s->ldev->flip_2d_wait = false;
		}
		switch (LYNX3D_PKT_TYPE(hdr)) {
		case LYNX3D_PKT_REGS:
			ret = lynx3d_exec_regs(&p, LYNX3D_REGS_REG(hdr), &cmds[pos + 1],
					       LYNX3D_REGS_COUNT(hdr));
			pos += 1 + LYNX3D_REGS_COUNT(hdr);
			break;
		case LYNX3D_PKT_VERTS:
			ret = lynx3d_exec_verts(&p, hdr, &cmds[pos + 1]);
			pos += 1 + (LYNX3D_VERTS_VS(hdr) == LYNX3D_VS_ALL ? 3 : 1) *
			       lynx3d_fvf_dwords(LYNX3D_VERTS_FVF(hdr));
			break;
		case LYNX3D_PKT_KERNEL:
			if (WARN_ON(kop >= s->nr_kops))
				return -EINVAL;
			ret = lynx3d_exec_kop(&p, s, &s->kops[kop++]);
			pos += 1 + LYNX3D_KPKT_NDW(hdr);
			break;
		default:
			WARN_ON_ONCE(1);
			return -EINVAL;
		}
	}
	if (!ret && p.saved)
		ret = lynx3d_2d_restore(&p);
	return ret;
}
