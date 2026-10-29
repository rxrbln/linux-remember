/*
 * Copyright 2012 Red Hat Inc.
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE COPYRIGHT HOLDER(S) OR AUTHOR(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors: Ben Skeggs
 */
#include "priv.h"
#include "cgrp.h"
#include "chan.h"
#include "chid.h"
#include "runl.h"

#include "regsnv04.h"

#include <core/ramht.h>
#include <subdev/fb.h>
#include <subdev/instmem.h>
#include <subdev/mc.h>
#include <subdev/timer.h>
#include <engine/gr.h>
#include <engine/sw.h>

#include <nvif/class.h>

void
nv04_chan_stop(struct nvkm_chan *chan)
{
	struct nvkm_fifo *fifo = chan->cgrp->runl->fifo;
	struct nvkm_device *device = fifo->engine.subdev.device;
	struct nvkm_memory *fctx = device->imem->ramfc;
	const struct nvkm_ramfc_layout *c;
	unsigned long flags;
	u32 data = chan->ramfc_offset;
	u32 chid;

	/* NV03: a channel runs only while the kernel submits for it, a reused
	 * chid reloads its contexts (nv04_chan_ramfc_write); let a DMA
	 * transfer of it finish before its ctxdma goes away */
	if (device->card_type == NV_03) {
		if ((nvkm_rd32(device, NV03_PFIFO_CACHE1_PUSH1) &
		     fifo->chid->mask) == chan->id)
			nv03_fifo_dma_wait(device);
		return;
	}

	/* prevent fifo context switches */
	spin_lock_irqsave(&fifo->lock, flags);
	nvkm_wr32(device, NV03_PFIFO_CACHES, 0);

	/* if this channel is active, replace it with a null context */
	chid = nvkm_rd32(device, NV03_PFIFO_CACHE1_PUSH1) & fifo->chid->mask;
	if (chid == chan->id) {
		nvkm_mask(device, NV04_PFIFO_CACHE1_DMA_PUSH, 0x00000001, 0);
		nvkm_wr32(device, NV03_PFIFO_CACHE1_PUSH0, 0);
		nvkm_mask(device, NV04_PFIFO_CACHE1_PULL0, 0x00000001, 0);

		c = chan->func->ramfc->layout;
		nvkm_kmap(fctx);
		do {
			u32 rm = ((1ULL << c->bits) - 1) << c->regs;
			u32 cm = ((1ULL << c->bits) - 1) << c->ctxs;
			u32 rv = (nvkm_rd32(device, c->regp) &  rm) >> c->regs;
			u32 cv = (nvkm_ro32(fctx, c->ctxp + data) & ~cm);
			nvkm_wo32(fctx, c->ctxp + data, cv | (rv << c->ctxs));
		} while ((++c)->bits);
		nvkm_done(fctx);

		c = chan->func->ramfc->layout;
		do {
			nvkm_wr32(device, c->regp, 0x00000000);
		} while ((++c)->bits);

		nvkm_wr32(device, NV03_PFIFO_CACHE1_GET, 0);
		nvkm_wr32(device, NV03_PFIFO_CACHE1_PUT, 0);
		nvkm_wr32(device, NV03_PFIFO_CACHE1_PUSH1, fifo->chid->mask);
		nvkm_wr32(device, NV03_PFIFO_CACHE1_PUSH0, 1);
		nvkm_wr32(device, NV04_PFIFO_CACHE1_PULL0, 1);
	}

	/* restore normal operation, after disabling dma mode */
	nvkm_mask(device, NV04_PFIFO_MODE, BIT(chan->id), 0);
	nvkm_wr32(device, NV03_PFIFO_CACHES, 1);
	spin_unlock_irqrestore(&fifo->lock, flags);
}

void
nv04_chan_start(struct nvkm_chan *chan)
{
	struct nvkm_fifo *fifo = chan->cgrp->runl->fifo;
	struct nvkm_device *device = fifo->engine.subdev.device;
	unsigned long flags;

	/* NV03 channels are PIO only: CACHE1 is bound on demand by the submit
	 * path (nv03_fifo_pio_submit), there is no DMA pusher to start */
	if (device->card_type == NV_03)
		return;

	spin_lock_irqsave(&fifo->lock, flags);
	nvkm_mask(device, NV04_PFIFO_MODE, BIT(chan->id), BIT(chan->id));
	spin_unlock_irqrestore(&fifo->lock, flags);
}

/* NV03 PFIFO (NV1 style, verified on hw): clients write methods by PIO into
 * CACHE1 of the channel bound in PUSH1, the puller resolves SET_OBJECT through
 * RAMHT in hw.  CACHE1 serves one channel at a time, so switch channels in
 * software like the vendor RM (fcn 0x1c2ee): drain, save the 8 subchannel
 * object contexts to RAMFC, load the new channel's, rebind PUSH1. */
static void
nv03_fifo_switch(struct nvkm_fifo *fifo, int prev, int next)
{
	struct nvkm_device *device = fifo->engine.subdev.device;
	struct nvkm_memory *ramfc = device->imem->ramfc;
	int s;

	if (nvkm_msec(device, 2000,
		if (nvkm_rd32(device, NV03_PFIFO_CACHE1_STATUS) &
		    NV03_PFIFO_CACHE1_STATUS_EMPTY)
			break;
	) < 0)
		nvkm_warn(&fifo->engine.subdev, "ch %d CACHE1 not drained\n", prev);

	nvkm_wr32(device, NV03_PFIFO_CACHES, 0);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_PUSH0, 0);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_PULL0, 0);
	nvkm_kmap(ramfc);
	for (s = 0; s < 8; s++) {
		if (prev != next)
			nvkm_wo32(ramfc, prev * 0x20 + s * 4,
				  nvkm_rd32(device, NV03_PFIFO_CACHE1_CTX(s)));
		nvkm_wr32(device, NV03_PFIFO_CACHE1_CTX(s),
			  nvkm_ro32(ramfc, next * 0x20 + s * 4));
	}
	nvkm_done(ramfc);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_PUSH1, next);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_PUSH0, 1);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_PULL0, 1);
	nvkm_wr32(device, NV03_PFIFO_CACHES, 1);
}

/* rivafb nv3Busy: CACHE1 drained and PGRAPH STATUS 0x4006b0 bit0 clear */
static int
nv03_fifo_pio_idle(struct nvkm_device *device)
{
	if (nvkm_msec(device, 2000,
		if ((nvkm_rd32(device, NV03_PFIFO_CACHE1_STATUS) &
		     NV03_PFIFO_CACHE1_STATUS_EMPTY) &&
		    !(nvkm_rd32(device, 0x004006b0) & 0x00000001))
			break;
	) < 0)
		return -ETIMEDOUT;
	return 0;
}

/* NV03 DMA pusher (nv3rm.vxd 0x15928/0x15bab, nv3ogl.dll 0x6958db73,
 * docs/nv03/agent-nv3-dma.md): no ring, one transfer of COUNT bytes from
 * byte offset GET of a system memory ctxdma at a time */
#define NV03_PFIFO_CONFIG_0		0x00002200
#define NV03_PFIFO_CACHE1_DMA_RESET	0x00003218
#define NV03_PFIFO_CACHE1_DMA_PUSH	0x00003220
#define NV03_PFIFO_CACHE1_DMA_COUNT	0x00003224
#define NV03_PFIFO_CACHE1_DMA_GET	0x00003228
#define NV03_PFIFO_CACHE1_DMA_TARGET	0x0000322c
#define NV03_PFIFO_CACHE1_DMA_TLB_TAG	0x00003230
#define NV03_PFIFO_CACHE1_DMA_TLB_PTE	0x00003234
#define NV03_PFIFO_CACHE1_DMA_PT	0x00003238

/* shorter hw runs are cheaper by PIO than a kick */
#define NV03_DMA_MIN_DWORDS		32

/* count 0 (RM idle test 0x1a9a1) and not busy (bit 4, ICD 0x6958dca7) */
int
nv03_fifo_dma_wait(struct nvkm_device *device)
{
	if (nvkm_msec(device, 2000,
		if (!(nvkm_rd32(device, NV03_PFIFO_CACHE1_DMA_COUNT) & 0x00fffffc) &&
		    !(nvkm_rd32(device, NV03_PFIFO_CACHE1_DMA_PUSH) & 0x00000010))
			break;
	) < 0)
		return -ETIMEDOUT;
	return 0;
}

/* RM kick 0x15bab on the channel already current in CACHE1 and PGRAPH; the
 * vendor starts a transfer only with CACHE1 drained and PGRAPH idle */
static int
nv03_fifo_dma_kick(struct nvkm_device *device, int chid, u32 inst, u32 target,
		   u32 get, u32 bytes)
{
	int ret;

	ret = nv03_fifo_dma_wait(device);
	if (ret)
		return ret;
	ret = nv03_fifo_pio_idle(device);
	if (ret)
		return ret;

	/* push data written through write-combined mappings */
	wmb();
	nvkm_wr32(device, NV03_PFIFO_CACHES, 0);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_PULL0, 0);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_PUSH0, 0);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_DMA_PUSH, 0);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_PUSH1, chid);
	nvkm_wr32(device, NV03_PFIFO_CONFIG_0, 0x007c0300);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_DMA_PT, inst + 8);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_DMA_TLB_TAG, 0xffffffff);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_DMA_TLB_PTE, 0x00000001);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_DMA_TARGET, target);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_DMA_RESET, 0);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_DMA_GET, get);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_DMA_COUNT, bytes);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_PULL0, 1);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_PUSH0, 1);
	nvkm_wr32(device, NV03_PFIFO_CACHES, 1);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_DMA_PUSH, 1);
	return 0;
}

/* the client may only write as many bytes as FREE last reported (NV1 ref) */
static int
nv03_fifo_pio_wait(struct nvkm_device *device, u32 user, u32 *free)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(2000);
	u32 spins = 0;

	while (*free < 4) {
		*free = min_t(u32, nvkm_rd32(device, user + NV03_USER_FREE) & 0x7f,
			      NV03_FIFO_GUARANTEED);
		if (*free >= 4)
			break;
		if (time_after(jiffies, timeout))
			return -ETIMEDOUT;
		if (++spins < 64)
			cpu_relax();
		else
			usleep_range(10, 50);
	}
	*free -= 4;
	return 0;
}

/* Methods the NV3 RM executes in software (nv3rm.vxd PGRAPH trap list, fcn
 * 0x226b0): notify, patchcords, and per hw class the colour format, ctxdma and
 * surface pitch.  PGRAPH would stop on them, the submitter executes them. */
static bool
nv03_fifo_sw_mthd(u32 hwclass, u32 mthd)
{
	switch (mthd) {
	case 0x0100:
	case 0x0104:
		return true;
	case 0x0300:
		return hwclass != 0x42 && hwclass != 0x45 && hwclass != 0x50 &&
		       hwclass != 0x5c && hwclass != 0x41 && hwclass != 0x43;
	case 0x0304:
		return hwclass == 0x46 || hwclass == 0x4c || hwclass == 0x4d ||
		       hwclass == 0x4e || hwclass == 0x52 || hwclass == 0x54 ||
		       hwclass == 0x5c;
	case 0x0308:
		return hwclass == 0x4d || hwclass == 0x5c;
	default:
		return mthd >= 0x0200 && mthd < 0x0300;
	}
}

/* colour format method data -> instance dword0 format index (fcn 0x2bf63) */
static const u32 nv03_gr_format[] = {
	0x00000000, 0x00000001, 0x00000002, 0x00010000,
	0x00010001, 0x00020000, 0x00020001,
};

/* M2MF ctxdma binds (nv3rm.vxd fcn 0x4fd79/0x4ff3a/0x4f979): one data
 * ctxdma, the VRAM side is implicit; dword1 = (in in VRAM ? out : in),
 * dword2 = notify | in in VRAM << 16, PGRAPH 0x401400 = VRAM limit and the
 * loaded copy if the object is current */
static int
nv03_fifo_m2mf_bind(struct nvkm_fifo *fifo, u32 ctx, u32 mthd, u32 dma, u16 *m2mf)
{
	struct nvkm_device *device = fifo->engine.subdev.device;
	struct nvkm_instmem *imem = device->imem;
	u32 inst = (ctx & 0xffff) << 4, data, in_vram;
	int ret;

	m2mf[(mthd - 0x300) / 4] = dma;
	in_vram = m2mf[0] && !(nvkm_instmem_rd32(imem, m2mf[0] << 4) & 0xff000000);
	data = in_vram ? m2mf[1] : m2mf[0];

	ret = nv03_fifo_pio_idle(device);
	if (ret)
		return ret;
	nvkm_instmem_wr32(imem, inst + 4, data);
	nvkm_instmem_wr32(imem, inst + 8, m2mf[2] | in_vram << 16);
	nvkm_wr32(device, 0x401400, device->fb->ram->size - imem->reserved - 1);
	if ((nvkm_rd32(device, 0x400688) & 0xffff) == (ctx & 0xffff)) {
		nvkm_wr32(device, 0x400680, data);
		nvkm_mask(device, 0x400684, 0x0000ffff, m2mf[2]);
	}
	return 0;
}

static int
nv03_fifo_sw_exec(struct nvkm_fifo *fifo, int chid, u32 ctx, u32 mthd, u32 data,
		  u16 *m2mf)
{
	struct nvkm_subdev *subdev = &fifo->engine.subdev;
	struct nvkm_device *device = subdev->device;
	u32 hwclass = (ctx >> 16) & 0x7f, inst = (ctx & 0xffff) << 4;
	u32 ctx0, fmt;
	int ret;

	if (hwclass == 0x4d && mthd >= 0x0300 && mthd <= 0x0308)
		return nv03_fifo_m2mf_bind(fifo, ctx, mthd,
					   nvkm_ramht_ctx(device->imem->ramht, chid,
							  data) & 0xffff, m2mf);

	if (hwclass == 0x5c && mthd == 0x0308) {
		/* surface pitch: PGRAPH pitch register of the surface's slot,
		 * only drain the engine when it changes */
		u32 reg;

		ctx0 = nvkm_instmem_rd32(device->imem, inst);
		reg = 0x400650 + ((ctx0 >> 16) & 3) * 4;
		if (nvkm_rd32(device, reg) == data)
			return 0;
		ret = nv03_fifo_pio_idle(device);
		if (ret)
			return ret;
		nvkm_wr32(device, reg, data);
		return 0;
	}

	if ((hwclass == 0x57 || hwclass == 0x58) && mthd == 0x0300) {
		/* D3D texture ctxdma: instance dword1 low half = DMA unit, and
		 * the loaded copy if this object is current (RM fcn 0x37da3) */
		u32 dma = nvkm_ramht_ctx(device->imem->ramht, chid, data) & 0xffff;

		ret = nv03_fifo_pio_idle(device);
		if (ret)
			return ret;
		ctx0 = nvkm_instmem_rd32(device->imem, inst + 4);
		nvkm_instmem_wr32(device->imem, inst + 4, (ctx0 & 0xffff0000) | dma);
		if ((nvkm_rd32(device, 0x400688) & 0xffff) == (ctx & 0xffff))
			nvkm_wr32(device, 0x400680, dma);
		return 0;
	}

	if (mthd == 0x0300) {
		for (fmt = 0; fmt < ARRAY_SIZE(nv03_gr_format); fmt++) {
			if (nv03_gr_format[fmt] == (data & 0xfeefffff))
				break;
		}
		if (fmt == ARRAY_SIZE(nv03_gr_format)) {
			nvkm_error(subdev, "ch %d class %02x format %08x\n",
				   chid, hwclass, data);
			return 0;
		}
		fmt |= (data & 0x00100000) ? 8 : 0;
		ctx0 = nvkm_instmem_rd32(device->imem, inst);
		if ((ctx0 & 0xf) != fmt) {
			ret = nv03_fifo_pio_idle(device);
			if (ret)
				return ret;
			nvkm_instmem_wr32(device->imem, inst, (ctx0 & ~0xf) | fmt);
		}
	}

	/* notify, patchcords and ctxdma binds: no state on Linux (VRAM only) */
	return 0;
}

struct nv03_submit {
	struct nvkm_fifo *fifo;
	int chid;
	const u32 *push;
	u32 subc_ctx[8];
	u16 m2mf[3];
	u32 free;
	bool dma;	/* a transfer may be in flight */
};

/* Feed push[from..to) to CACHE1 by PIO.  Methods of software objects
 * (NV_SW: fences) and the RM software methods of hw objects are executed
 * here, everything else goes to the hw. */
static int
nv03_fifo_pio_range(struct nv03_submit *sub, u32 i, u32 to)
{
	struct nvkm_device *device = sub->fifo->engine.subdev.device;
	struct nvkm_ramht *ramht = device->imem->ramht;
	u32 user = NV03_USER(sub->chid);
	int ret = 0;

	while (i < to && !ret) {
		u32 hdr  = sub->push[i++];
		u32 op   = hdr >> 29;
		u32 subc = (hdr >> 13) & 7;
		u32 mthd = hdr & 0x00001ffc;
		u32 cnt  = (hdr >> 18) & 0x000007ff;

		if (op == 1)	/* no jumps: streams are submitted directly */
			continue;
		for (; cnt && i < to; cnt--, i++) {
			u32 data = sub->push[i], ctx = sub->subc_ctx[subc];

			if (!mthd) {
				ctx = sub->subc_ctx[subc] =
					nvkm_ramht_ctx(ramht, sub->chid, data);
				if (ctx & 0x80000000)
					goto next;
			} else
			if (ctx & 0x80000000) {
				/* fences only record, sw/nv04 completes them once
				 * the hw is idle */
				nvkm_sw_mthd(device->sw, sub->chid, subc, mthd, data);
				goto next;
			}

			/* PIO and software methods follow a DMA transfer */
			if (sub->dma) {
				ret = nv03_fifo_dma_wait(device);
				if (ret)
					break;
				sub->dma = false;
				sub->free = 0;
			}

			if (mthd && nv03_fifo_sw_mthd((ctx >> 16) & 0x7f, mthd)) {
				ret = nv03_fifo_sw_exec(sub->fifo, sub->chid, ctx,
							mthd, data, sub->m2mf);
				goto next;
			}

			ret = nv03_fifo_pio_wait(device, user, &sub->free);
			if (ret)
				break;
			nvkm_wr32(device, user + NV03_USER_SUBC(subc) + mthd, data);
next:
			if (op == 0)
				mthd += 4;
		}
	}
	return ret;
}

/* Length of the packet at push[i] if the DMA pusher may carry it: plain
 * incrementing, complete, only hw objects and no RM software methods;
 * else 0.  Hw SET_OBJECTs are tracked for the following packets. */
static u32
nv03_fifo_dma_packet(struct nv03_submit *sub, u32 i, u32 to)
{
	struct nvkm_ramht *ramht = sub->fifo->engine.subdev.device->imem->ramht;
	u32 hdr  = sub->push[i];
	u32 subc = (hdr >> 13) & 7;
	u32 mthd = hdr & 0x00001ffc;
	u32 cnt  = (hdr >> 18) & 0x000007ff;
	u32 ctx  = sub->subc_ctx[subc], k;

	if ((hdr >> 29) || !cnt || i + 1 + cnt > to)
		return 0;
	for (k = 0; k < cnt; k++, mthd += 4) {
		if (!mthd)
			ctx = nvkm_ramht_ctx(ramht, sub->chid, sub->push[i + 1 + k]);
		if ((ctx & 0x80000000) ||
		    (mthd && nv03_fifo_sw_mthd((ctx >> 16) & 0x7f, mthd)))
			return 0;
	}
	sub->subc_ctx[subc] = ctx;
	return 1 + cnt;
}

/* hw run push[from..to): kicked from the ctxdma, short runs by PIO */
static int
nv03_fifo_dma_run(struct nv03_submit *sub, u32 from, u32 to, u32 inst,
		  u32 target, u32 base, const u32 *ctx_from)
{
	struct nvkm_device *device = sub->fifo->engine.subdev.device;
	int ret;

	if (from == to)
		return 0;
	if (to - from < NV03_DMA_MIN_DWORDS) {
		/* PIO replays the run's SET_OBJECTs from its start context */
		memcpy(sub->subc_ctx, ctx_from, sizeof(sub->subc_ctx));
		return nv03_fifo_pio_range(sub, from, to);
	}
	ret = nv03_fifo_dma_kick(device, sub->chid, inst, target,
				 base + from * 4, (to - from) * 4);
	sub->dma = !ret;
	return ret;
}

/* Submit a nouveau (NV04 header format) command stream.  dma_handle != 0
 * names the system memory ctxdma holding it at byte offset dma_offset: runs
 * of hw-only packets then go through the DMA pusher, the rest by PIO. */
int
nv03_fifo_pio_submit(struct nvkm_fifo *fifo, int chid, const u32 *push,
		     u32 dwords, u32 dma_handle, u32 dma_offset)
{
	struct nvkm_device *device = fifo->engine.subdev.device;
	struct nv03_submit sub = { .fifo = fifo, .chid = chid, .push = push };
	u32 inst = 0, target = 0, run_ctx[8], i, rs, n;
	struct nvkm_chan *chan;
	unsigned long flags;
	bool reload;
	int ret = 0;

	chan = nvkm_chan_get_chid(&fifo->engine, chid, &flags);
	if (!chan)
		return -ENODEV;
	memcpy(sub.subc_ctx, chan->nv03_subc, sizeof(sub.subc_ctx));
	memcpy(sub.m2mf, chan->nv03_m2mf, sizeof(sub.m2mf));
	reload = chan->nv03_reload;
	chan->nv03_reload = false;
	nvkm_chan_put(&chan, flags);

	mutex_lock(&fifo->mutex);
	/* a transfer of the last submit may still run */
	sub.dma = true;

	if (dma_handle) {
		u32 ctx = nvkm_ramht_ctx(device->imem->ramht, chid, dma_handle);

		inst = (ctx & 0xffff) << 4;
		target = nvkm_instmem_rd32(device->imem, inst) >> 24;
		if (!ctx || (target != 2 && target != 3))
			dma_handle = 0;
	}

	n = nvkm_rd32(device, NV03_PFIFO_CACHE1_PUSH1) & fifo->chid->mask;
	if (n != chid || reload) {
		ret = nv03_fifo_dma_wait(device);
		sub.dma = false;
		if (!ret)
			nv03_fifo_switch(fifo, n, chid);
	}

	/* PGRAPH has its own current channel (CTX_USER, 0x7f none), it is reset
	 * by a gr (re)init independently of PFIFO */
	n = (nvkm_rd32(device, 0x400194) >> 24) & 0x7f;
	if (!ret && (n != chid || reload)) {
		if (sub.dma)
			ret = nv03_fifo_dma_wait(device);
		sub.dma = false;
		nvkm_wr32(device, NV03_PFIFO_CACHES, 0);
		nvkm_wr32(device, NV03_PFIFO_CACHE1_PULL0, 0);
		if (nv03_gr_chan_switch(device->gr, n, chid))
			nvkm_warn(&fifo->engine.subdev, "PGRAPH not idle\n");
		nvkm_wr32(device, NV03_PFIFO_CACHE1_PULL0, 1);
		nvkm_wr32(device, NV03_PFIFO_CACHES, 1);
	}

	if (!ret && !dma_handle)
		ret = nv03_fifo_pio_range(&sub, 0, dwords);

	for (i = rs = 0; !ret && dma_handle && i < dwords; ) {
		if (i == rs)
			memcpy(run_ctx, sub.subc_ctx, sizeof(run_ctx));
		n = nv03_fifo_dma_packet(&sub, i, dwords);
		if (n) {
			i += n;
			continue;
		}
		ret = nv03_fifo_dma_run(&sub, rs, i, inst, target, dma_offset,
					run_ctx);
		if (ret)
			break;
		n = (push[i] >> 29) == 1 ? i + 1 :
		    min_t(u32, i + 1 + ((push[i] >> 18) & 0x7ff), dwords);
		ret = nv03_fifo_pio_range(&sub, i, n);
		rs = i = n;
	}
	if (!ret && dma_handle)
		ret = nv03_fifo_dma_run(&sub, rs, dwords, inst, target,
					dma_offset, run_ctx);
	mutex_unlock(&fifo->mutex);

	chan = nvkm_chan_get_chid(&fifo->engine, chid, &flags);
	if (chan) {
		memcpy(chan->nv03_subc, sub.subc_ctx, sizeof(sub.subc_ctx));
		memcpy(chan->nv03_m2mf, sub.m2mf, sizeof(sub.m2mf));
		nvkm_chan_put(&chan, flags);
	}
	if (ret)
		nvkm_error(&fifo->engine.subdev, "ch %d submit: %d "
			   "(pgraph intr %08x/%08x trap %08x %08x user %08x "
			   "ctrl %08x fe %08x switch %08x dma %08x %08x)\n",
			   chid, ret,
			   nvkm_rd32(device, 0x400100), nvkm_rd32(device, 0x400104),
			   nvkm_rd32(device, 0x4006b4), nvkm_rd32(device, 0x4006b8),
			   nvkm_rd32(device, 0x400194), nvkm_rd32(device, 0x400190),
			   nvkm_rd32(device, 0x4006a4), nvkm_rd32(device, 0x400180),
			   nvkm_rd32(device, NV03_PFIFO_CACHE1_DMA_PUSH),
			   nvkm_rd32(device, NV03_PFIFO_CACHE1_DMA_COUNT));
	return ret;
}

void
nv04_chan_ramfc_clear(struct nvkm_chan *chan)
{
	struct nvkm_device *device = chan->cgrp->runl->fifo->engine.subdev.device;
	struct nvkm_memory *ramfc = device->imem->ramfc;
	const struct nvkm_ramfc_layout *c = chan->func->ramfc->layout;
	int s;

	nvkm_kmap(ramfc);
	if (device->card_type == NV_03) {
		/* NV1-style RAMFC: 8 subchannel object contexts per channel */
		for (s = 0; s < 8; s++)
			nvkm_wo32(ramfc, chan->ramfc_offset + s * 4, 0x00000000);
	} else {
		do {
			nvkm_wo32(ramfc, chan->ramfc_offset + c->ctxp, 0x00000000);
		} while ((++c)->bits);
	}
	nvkm_done(ramfc);
}

static int
nv04_chan_ramfc_write(struct nvkm_chan *chan, u64 offset, u64 length, u32 devm, bool priv)
{
	struct nvkm_device *device = chan->cgrp->runl->fifo->engine.subdev.device;
	struct nvkm_memory *ramfc = device->imem->ramfc;
	const u32 base = chan->id * 32;
	int s;

	chan->ramfc_offset = base;

	nvkm_kmap(ramfc);
	if (device->card_type == NV_03) {
		/* no DMA state on NV03: the entry holds only subchannel contexts */
		for (s = 0; s < 8; s++)
			nvkm_wo32(ramfc, base + s * 4, 0x00000000);
		nvkm_done(ramfc);
		chan->nv03_reload = true;
		return 0;
	}
	nvkm_wo32(ramfc, base + 0x00, offset);
	nvkm_wo32(ramfc, base + 0x04, offset);
	nvkm_wo32(ramfc, base + 0x08, chan->push->addr >> 4);
	/* 8 outstanding 128 byte fetches run up to 1 KiB ahead into push
	 * memory still being written or patched, and the pusher executes the
	 * stale words; fetch 32 bytes at a time as xf86-video-nv does. */
	nvkm_wo32(ramfc, base + 0x10, NV_PFIFO_CACHE1_DMA_FETCH_TRIG_32_BYTES |
				      NV_PFIFO_CACHE1_DMA_FETCH_SIZE_32_BYTES |
#ifdef __BIG_ENDIAN
				      NV_PFIFO_CACHE1_BIG_ENDIAN |
#endif
				      NV_PFIFO_CACHE1_DMA_FETCH_MAX_REQS_1);
	nvkm_done(ramfc);
	return 0;
}

static const struct nvkm_chan_func_ramfc
nv04_chan_ramfc = {
	.layout = (const struct nvkm_ramfc_layout[]) {
		{ 32,  0, 0x00,  0, NV04_PFIFO_CACHE1_DMA_PUT },
		{ 32,  0, 0x04,  0, NV04_PFIFO_CACHE1_DMA_GET },
		{ 16,  0, 0x08,  0, NV04_PFIFO_CACHE1_DMA_INSTANCE },
		{ 16, 16, 0x08,  0, NV04_PFIFO_CACHE1_DMA_DCOUNT },
		{ 32,  0, 0x0c,  0, NV04_PFIFO_CACHE1_DMA_STATE },
		{ 32,  0, 0x10,  0, NV04_PFIFO_CACHE1_DMA_FETCH },
		{ 32,  0, 0x14,  0, NV04_PFIFO_CACHE1_ENGINE },
		{ 32,  0, 0x18,  0, NV04_PFIFO_CACHE1_PULL1 },
		{}
	},
	.write = nv04_chan_ramfc_write,
	.clear = nv04_chan_ramfc_clear,
	.ctxdma = true,
};

const struct nvkm_chan_func_userd
nv04_chan_userd = {
	.bar = NVKM_BAR0_PRI,
	.base = 0x800000,
	.size = 0x010000,
};

const struct nvkm_chan_func_inst
nv04_chan_inst = {
	.size = 0x1000,
};

static const struct nvkm_chan_func
nv04_chan = {
	.inst = &nv04_chan_inst,
	.userd = &nv04_chan_userd,
	.ramfc = &nv04_chan_ramfc,
	.start = nv04_chan_start,
	.stop = nv04_chan_stop,
};

const struct nvkm_cgrp_func
nv04_cgrp = {
};

void
nv04_eobj_ramht_del(struct nvkm_chan *chan, int hash)
{
	struct nvkm_fifo *fifo = chan->cgrp->runl->fifo;
	struct nvkm_instmem *imem = fifo->engine.subdev.device->imem;

	mutex_lock(&fifo->mutex);
	nvkm_ramht_remove(imem->ramht, hash);
	mutex_unlock(&fifo->mutex);
}

static int
nv04_eobj_ramht_add(struct nvkm_engn *engn, struct nvkm_object *eobj, struct nvkm_chan *chan)
{
	struct nvkm_fifo *fifo = chan->cgrp->runl->fifo;
	struct nvkm_device *device = fifo->engine.subdev.device;
	struct nvkm_instmem *imem = device->imem;
	u32 context;
	int hash;

	if (device->card_type == NV_03) {
		/* NV3 RAMHT ctx (nv3rm.vxd fcn 0x37da3 + RAMHT add 0x1ba35): chid
		 * in [30:24], 0x80 | hwclass in [23:16], instance unit in [15:0]
		 * (added on insert); bit 31 marks the software objects the PIO
		 * submitter executes itself */
		context = chan->id << 24;
		if (engn->engine->subdev.type == NVKM_ENGINE_SW)
			context |= 0x80000000;
		else
		if (engn->engine->subdev.type == NVKM_ENGINE_GR)
			context |= nv03_gr_object_ramht(eobj);
	} else {
		context = 0x80000000 | chan->id << 24 | engn->id << 16;
	}

	mutex_lock(&fifo->mutex);
	hash = nvkm_ramht_insert(imem->ramht, eobj, chan->id, 4, eobj->handle, context);
	mutex_unlock(&fifo->mutex);
	return hash;
}

const struct nvkm_engn_func
nv04_engn = {
	.ramht_add = nv04_eobj_ramht_add,
	.ramht_del = nv04_eobj_ramht_del,
};

void
nv04_fifo_pause(struct nvkm_fifo *fifo, unsigned long *pflags)
__acquires(fifo->lock)
{
	struct nvkm_device *device = fifo->engine.subdev.device;
	unsigned long flags;

	spin_lock_irqsave(&fifo->lock, flags);
	*pflags = flags;

	nvkm_wr32(device, NV03_PFIFO_CACHES, 0x00000000);
	nvkm_mask(device, NV04_PFIFO_CACHE1_PULL0, 0x00000001, 0x00000000);

	/* in some cases the puller may be left in an inconsistent state
	 * if you try to stop it while it's busy translating handles.
	 * sometimes you get a CACHE_ERROR, sometimes it just fails
	 * silently; sending incorrect instance offsets to PGRAPH after
	 * it's started up again.
	 *
	 * to avoid this, we invalidate the most recently calculated
	 * instance.
	 */
	nvkm_msec(device, 2000,
		u32 tmp = nvkm_rd32(device, NV04_PFIFO_CACHE1_PULL0);
		if (!(tmp & NV04_PFIFO_CACHE1_PULL0_HASH_BUSY))
			break;
	);

	if (nvkm_rd32(device, NV04_PFIFO_CACHE1_PULL0) &
			  NV04_PFIFO_CACHE1_PULL0_HASH_FAILED)
		nvkm_wr32(device, NV03_PFIFO_INTR_0, NV_PFIFO_INTR_CACHE_ERROR);

	nvkm_wr32(device, NV04_PFIFO_CACHE1_HASH, 0x00000000);
}

void
nv04_fifo_start(struct nvkm_fifo *fifo, unsigned long *pflags)
__releases(fifo->lock)
{
	struct nvkm_device *device = fifo->engine.subdev.device;
	unsigned long flags = *pflags;

	nvkm_mask(device, NV04_PFIFO_CACHE1_PULL0, 0x00000001, 0x00000001);
	nvkm_wr32(device, NV03_PFIFO_CACHES, 0x00000001);

	spin_unlock_irqrestore(&fifo->lock, flags);
}

const struct nvkm_runl_func
nv04_runl = {
};

static const char *
nv_dma_state_err(u32 state)
{
	static const char * const desc[] = {
		"NONE", "CALL_SUBR_ACTIVE", "INVALID_MTHD", "RET_SUBR_INACTIVE",
		"INVALID_CMD", "IB_EMPTY"/* NV50+ */, "MEM_FAULT", "UNK"
	};
	return desc[(state >> 29) & 0x7];
}

static bool
nv04_fifo_swmthd(struct nvkm_device *device, u32 chid, u32 addr, u32 data)
{
	struct nvkm_sw *sw = device->sw;
	const int subc = (addr & 0x0000e000) >> 13;
	const int mthd = (addr & 0x00001ffc);
	const u32 mask = 0x0000000f << (subc * 4);
	u32 engine = nvkm_rd32(device, 0x003280);
	bool handled = false;

	switch (mthd) {
	case 0x0000 ... 0x0000: /* subchannel's engine -> software */
		nvkm_wr32(device, 0x003280, (engine &= ~mask));
		fallthrough;
	case 0x0180 ... 0x01fc: /* handle -> instance */
		data = nvkm_rd32(device, 0x003258) & 0x0000ffff;
		fallthrough;
	case 0x0100 ... 0x017c:
	case 0x0200 ... 0x1ffc: /* pass method down to sw */
		if (!(engine & mask) && sw)
			handled = nvkm_sw_mthd(sw, chid, subc, mthd, data);
		break;
	default:
		break;
	}

	return handled;
}

static void
nv04_fifo_intr_cache_error(struct nvkm_fifo *fifo, u32 chid, u32 get)
{
	struct nvkm_subdev *subdev = &fifo->engine.subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_chan *chan;
	unsigned long flags;
	u32 pull0 = nvkm_rd32(device, 0x003250);
	u32 mthd, data;
	int ptr;

	/* NV_PFIFO_CACHE1_GET actually goes to 0xffc before wrapping on my
	 * G80 chips, but CACHE1 isn't big enough for this much data.. Tests
	 * show that it wraps around to the start at GET=0x800.. No clue as to
	 * why..
	 */
	ptr = (get & 0x7ff) >> 2;

	if (device->card_type < NV_40) {
		mthd = nvkm_rd32(device, NV04_PFIFO_CACHE1_METHOD(ptr));
		data = nvkm_rd32(device, NV04_PFIFO_CACHE1_DATA(ptr));
	} else {
		mthd = nvkm_rd32(device, NV40_PFIFO_CACHE1_METHOD(ptr));
		data = nvkm_rd32(device, NV40_PFIFO_CACHE1_DATA(ptr));
	}

	if (!(pull0 & 0x00000100) ||
	    !nv04_fifo_swmthd(device, chid, mthd, data)) {
		chan = nvkm_chan_get_chid(&fifo->engine, chid, &flags);
		nvkm_error(subdev, "CACHE_ERROR - "
			   "ch %d [%s] subc %d mthd %04x data %08x\n",
			   chid, chan ? chan->name : "unknown",
			   (mthd >> 13) & 7, mthd & 0x1ffc, data);
		nvkm_chan_put(&chan, flags);
	}

	nvkm_wr32(device, NV04_PFIFO_CACHE1_DMA_PUSH, 0);
	nvkm_wr32(device, NV03_PFIFO_INTR_0, NV_PFIFO_INTR_CACHE_ERROR);

	nvkm_wr32(device, NV03_PFIFO_CACHE1_PUSH0,
		nvkm_rd32(device, NV03_PFIFO_CACHE1_PUSH0) & ~1);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_GET, get + 4);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_PUSH0,
		nvkm_rd32(device, NV03_PFIFO_CACHE1_PUSH0) | 1);
	nvkm_wr32(device, NV04_PFIFO_CACHE1_HASH, 0);

	nvkm_wr32(device, NV04_PFIFO_CACHE1_DMA_PUSH,
		nvkm_rd32(device, NV04_PFIFO_CACHE1_DMA_PUSH) | 1);
	nvkm_wr32(device, NV04_PFIFO_CACHE1_PULL0, 1);
}

static void
nv04_fifo_intr_dma_pusher(struct nvkm_fifo *fifo, u32 chid)
{
	struct nvkm_subdev *subdev = &fifo->engine.subdev;
	struct nvkm_device *device = subdev->device;
	u32 dma_get = nvkm_rd32(device, 0x003244);
	u32 dma_put = nvkm_rd32(device, 0x003240);
	u32 push = nvkm_rd32(device, 0x003220);
	u32 state = nvkm_rd32(device, 0x003228);
	struct nvkm_chan *chan;
	unsigned long flags;
	const char *name;

	chan = nvkm_chan_get_chid(&fifo->engine, chid, &flags);
	name = chan ? chan->name : "unknown";
	if (device->card_type == NV_50) {
		u32 ho_get = nvkm_rd32(device, 0x003328);
		u32 ho_put = nvkm_rd32(device, 0x003320);
		u32 ib_get = nvkm_rd32(device, 0x003334);
		u32 ib_put = nvkm_rd32(device, 0x003330);

		nvkm_error(subdev, "DMA_PUSHER - "
			   "ch %d [%s] get %02x%08x put %02x%08x ib_get %08x "
			   "ib_put %08x state %08x (err: %s) push %08x\n",
			   chid, name, ho_get, dma_get, ho_put, dma_put,
			   ib_get, ib_put, state, nv_dma_state_err(state),
			   push);

		/* METHOD_COUNT, in DMA_STATE on earlier chipsets */
		nvkm_wr32(device, 0x003364, 0x00000000);
		if (dma_get != dma_put || ho_get != ho_put) {
			nvkm_wr32(device, 0x003244, dma_put);
			nvkm_wr32(device, 0x003328, ho_put);
		} else
		if (ib_get != ib_put)
			nvkm_wr32(device, 0x003334, ib_put);
	} else {
		nvkm_error(subdev, "DMA_PUSHER - ch %d [%s] get %08x put %08x "
				   "state %08x (err: %s) push %08x\n",
			   chid, name, dma_get, dma_put, state,
			   nv_dma_state_err(state), push);

		if (dma_get != dma_put)
			nvkm_wr32(device, 0x003244, dma_put);
	}
	nvkm_chan_put(&chan, flags);

	nvkm_wr32(device, 0x003228, 0x00000000);
	nvkm_wr32(device, 0x003220, 0x00000001);
	nvkm_wr32(device, 0x002100, NV_PFIFO_INTR_DMA_PUSHER);
}

/* NV03 CACHE1 GET/PUT are Gray-coded slot indices (hw verified) */
static u32
nv03_fifo_gray_next(u32 g)
{
	u32 b = g;

	while (g >>= 1)
		b ^= g;
	b = (b + 1) & 0x1f;
	return b ^ (b >> 1);
}

/* the puller stopped on a method it could not execute (HASH_FAILED on an
 * unknown handle, or an illegal method): report it and step over it */
static void
nv03_fifo_intr_cache_error(struct nvkm_fifo *fifo, u32 chid, u32 get)
{
	struct nvkm_subdev *subdev = &fifo->engine.subdev;
	struct nvkm_device *device = subdev->device;
	u32 slot = (get >> 2) & 0x1f;
	u32 mthd = nvkm_rd32(device, NV03_PFIFO_CACHE1_METHOD(slot));
	u32 data = nvkm_rd32(device, NV03_PFIFO_CACHE1_DATA(slot));
	u32 pull0 = nvkm_rd32(device, NV03_PFIFO_CACHE1_PULL0);

	nvkm_error(subdev, "CACHE_ERROR ch %d subc %d mthd %04x data %08x pull0 %08x\n",
		   chid, (mthd >> 13) & 7, mthd & 0x1ffc, data, pull0);

	nvkm_wr32(device, NV03_PFIFO_CACHE1_PULL0, 0);
	nvkm_wr32(device, NV03_PFIFO_INTR_0, NV_PFIFO_INTR_CACHE_ERROR);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_GET, nv03_fifo_gray_next(slot) << 2);
	nvkm_wr32(device, NV03_PFIFO_CACHE1_PULL0, 1);
}

/* a rejected PIO write went to RAMRO; while RAMRO is non-empty every later
 * write runs out too (hw verified), so report and empty it */
static void
nv03_fifo_intr_runout(struct nvkm_fifo *fifo, u32 stat)
{
	struct nvkm_subdev *subdev = &fifo->engine.subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_memory *ramro = device->imem->ramro;
	u32 get = nvkm_rd32(device, NV03_PFIFO_RUNOUT_GET) & 0x1ff;
	u32 addr, data;

	nvkm_kmap(ramro);
	addr = nvkm_ro32(ramro, get);
	data = nvkm_ro32(ramro, get + 4);
	nvkm_done(ramro);
	nvkm_error(subdev, "RUNOUT ch %d addr %04x reason %x data %08x (put %03x)\n",
		   (addr >> 16) & 0x7f, addr & 0xffff, addr >> 28, data,
		   nvkm_rd32(device, NV03_PFIFO_RUNOUT_PUT));

	nvkm_wr32(device, NV03_PFIFO_RUNOUT_PUT, 0);
	nvkm_wr32(device, NV03_PFIFO_RUNOUT_GET, 0);
	nvkm_wr32(device, NV03_PFIFO_INTR_0, stat);
}

irqreturn_t
nv04_fifo_intr(struct nvkm_inth *inth)
{
	struct nvkm_fifo *fifo = container_of(inth, typeof(*fifo), engine.subdev.inth);
	struct nvkm_subdev *subdev = &fifo->engine.subdev;
	struct nvkm_device *device = subdev->device;
	u32 mask = nvkm_rd32(device, NV03_PFIFO_INTR_EN_0);
	u32 stat = nvkm_rd32(device, NV03_PFIFO_INTR_0) & mask;
	u32 reassign, chid, get, sem;

	reassign = nvkm_rd32(device, NV03_PFIFO_CACHES) & 1;
	nvkm_wr32(device, NV03_PFIFO_CACHES, 0);

	chid = nvkm_rd32(device, NV03_PFIFO_CACHE1_PUSH1) & fifo->chid->mask;
	get  = nvkm_rd32(device, NV03_PFIFO_CACHE1_GET);

	if (stat & NV_PFIFO_INTR_CACHE_ERROR) {
		if (device->card_type == NV_03)
			nv03_fifo_intr_cache_error(fifo, chid, get);
		else
			nv04_fifo_intr_cache_error(fifo, chid, get);
		stat &= ~NV_PFIFO_INTR_CACHE_ERROR;
	}

	if (device->card_type == NV_03 &&
	    (stat & (NV_PFIFO_INTR_RUNOUT | NV_PFIFO_INTR_RUNOUT_OVERFLOW))) {
		nv03_fifo_intr_runout(fifo, stat & (NV_PFIFO_INTR_RUNOUT |
						    NV_PFIFO_INTR_RUNOUT_OVERFLOW));
		stat &= ~(NV_PFIFO_INTR_RUNOUT | NV_PFIFO_INTR_RUNOUT_OVERFLOW);
	}

	if (stat & NV_PFIFO_INTR_DMA_PUSHER) {
		nv04_fifo_intr_dma_pusher(fifo, chid);
		stat &= ~NV_PFIFO_INTR_DMA_PUSHER;
	}

	if (stat & NV_PFIFO_INTR_SEMAPHORE) {
		stat &= ~NV_PFIFO_INTR_SEMAPHORE;
		nvkm_wr32(device, NV03_PFIFO_INTR_0, NV_PFIFO_INTR_SEMAPHORE);

		sem = nvkm_rd32(device, NV10_PFIFO_CACHE1_SEMAPHORE);
		nvkm_wr32(device, NV10_PFIFO_CACHE1_SEMAPHORE, sem | 0x1);

		nvkm_wr32(device, NV03_PFIFO_CACHE1_GET, get + 4);
		nvkm_wr32(device, NV04_PFIFO_CACHE1_PULL0, 1);
	}

	if (device->card_type == NV_50) {
		if (stat & 0x00000010) {
			stat &= ~0x00000010;
			nvkm_wr32(device, 0x002100, 0x00000010);
		}

		if (stat & 0x40000000) {
			nvkm_wr32(device, 0x002100, 0x40000000);
			nvkm_event_ntfy(&fifo->nonstall.event, 0, NVKM_FIFO_NONSTALL_EVENT);
			stat &= ~0x40000000;
		}
	}

	if (stat) {
		nvkm_warn(subdev, "intr %08x\n", stat);
		nvkm_mask(device, NV03_PFIFO_INTR_EN_0, stat, 0x00000000);
		nvkm_wr32(device, NV03_PFIFO_INTR_0, stat);
	}

	nvkm_wr32(device, NV03_PFIFO_CACHES, reassign);
	return IRQ_HANDLED;
}

void
nv04_fifo_init(struct nvkm_fifo *fifo)
{
	struct nvkm_device *device = fifo->engine.subdev.device;
	struct nvkm_instmem *imem = device->imem;
	struct nvkm_ramht *ramht = imem->ramht;
	struct nvkm_memory *ramro = imem->ramro;
	struct nvkm_memory *ramfc = imem->ramfc;

	nvkm_wr32(device, NV04_PFIFO_DELAY_0, 0x000000ff);
	nvkm_wr32(device, NV04_PFIFO_DMA_TIMESLICE, 0x0101ffff);

	if (device->card_type == NV_03) {
		/* NV3: these registers hold the RAMIN byte address directly (low
		 * 64 KiB), with RAMHT size in bits[16:17] (0=4K,1=8K,2=16K,3=32K);
		 * the NV04 encoding below (addr>>8, size<<16, search<<24) differs. */
		nvkm_wr32(device, NV03_PFIFO_RAMHT,
			  (ramht->gpuobj->addr & 0x0000f000) |
			  ((ramht->bits - 9) << 16));
		nvkm_wr32(device, NV03_PFIFO_RAMRO, nvkm_memory_addr(ramro) & 0x0000fe00);
		nvkm_wr32(device, NV03_PFIFO_RAMFC, nvkm_memory_addr(ramfc) & 0x0000fe00);
	} else {
		nvkm_wr32(device, NV03_PFIFO_RAMHT, (0x03 << 24) /* search 128 */ |
						    ((ramht->bits - 9) << 16) |
						    (ramht->gpuobj->addr >> 8));
		nvkm_wr32(device, NV03_PFIFO_RAMRO, nvkm_memory_addr(ramro) >> 8);
		nvkm_wr32(device, NV03_PFIFO_RAMFC, nvkm_memory_addr(ramfc) >> 8);
	}

	nvkm_wr32(device, NV03_PFIFO_CACHE1_PUSH1, fifo->chid->mask);

	if (device->card_type == NV_03) {
		/* PIO CACHE1, empty, no channel bound; CACHE0 unused */
		nvkm_wr32(device, NV04_PFIFO_CACHE1_DMA_PUSH, 0);
		nvkm_wr32(device, NV03_PFIFO_CACHE0_PUSH0, 0);
		nvkm_wr32(device, NV03_PFIFO_CACHE1_PUT, 0);
		nvkm_wr32(device, NV03_PFIFO_CACHE1_GET, 0);
		nvkm_wr32(device, NV03_PFIFO_RUNOUT_PUT, 0);
		nvkm_wr32(device, NV03_PFIFO_RUNOUT_GET, 0);
		nvkm_wr32(device, NV03_PFIFO_INTR_0, 0xffffffff);
		nvkm_wr32(device, NV03_PFIFO_INTR_EN_0, NV_PFIFO_INTR_CACHE_ERROR |
							NV_PFIFO_INTR_RUNOUT |
							NV_PFIFO_INTR_RUNOUT_OVERFLOW);
		nvkm_wr32(device, NV03_PFIFO_CACHE1_PUSH0, 1);
		nvkm_wr32(device, NV03_PFIFO_CACHE1_PULL0, 1);
		nvkm_wr32(device, NV03_PFIFO_CACHES, 1);
		return;
	}

	nvkm_wr32(device, NV03_PFIFO_INTR_0, 0xffffffff);
	nvkm_wr32(device, NV03_PFIFO_INTR_EN_0, 0xffffffff);

	nvkm_wr32(device, NV03_PFIFO_CACHE1_PUSH0, 1);
	nvkm_wr32(device, NV04_PFIFO_CACHE1_PULL0, 1);
	nvkm_wr32(device, NV03_PFIFO_CACHES, 1);
}

int
nv04_fifo_runl_ctor(struct nvkm_fifo *fifo)
{
	struct nvkm_runl *runl;

	runl = nvkm_runl_new(fifo, 0, 0, 0);
	if (IS_ERR(runl))
		return PTR_ERR(runl);

	nvkm_runl_add(runl, 0, fifo->func->engn_sw, NVKM_ENGINE_SW, 0);
	nvkm_runl_add(runl, 0, fifo->func->engn_sw, NVKM_ENGINE_DMAOBJ, 0);
	nvkm_runl_add(runl, 1, fifo->func->engn   , NVKM_ENGINE_GR, 0);
	nvkm_runl_add(runl, 2, fifo->func->engn   , NVKM_ENGINE_MPEG, 0); /* NV31- */
	return 0;
}

int
nv04_fifo_chid_ctor(struct nvkm_fifo *fifo, int nr)
{
	/* The last CHID is reserved by HW as a "channel invalid" marker. */
	return nvkm_chid_new(&nvkm_chan_event, &fifo->engine.subdev, nr, 0, nr - 1, &fifo->chid);
}

static int
nv04_fifo_chid_nr(struct nvkm_fifo *fifo)
{
	return 16;
}

static const struct nvkm_fifo_func
nv04_fifo = {
	.chid_nr = nv04_fifo_chid_nr,
	.chid_ctor = nv04_fifo_chid_ctor,
	.runl_ctor = nv04_fifo_runl_ctor,
	.init = nv04_fifo_init,
	.intr = nv04_fifo_intr,
	.pause = nv04_fifo_pause,
	.start = nv04_fifo_start,
	.runl = &nv04_runl,
	.engn = &nv04_engn,
	.engn_sw = &nv04_engn,
	.cgrp = {{                        }, &nv04_cgrp },
	.chan = {{ 0, 0, NV03_CHANNEL_DMA }, &nv04_chan },
};

int
nv04_fifo_new(struct nvkm_device *device, enum nvkm_subdev_type type, int inst,
	      struct nvkm_fifo **pfifo)
{
	return nvkm_fifo_new_(&nv04_fifo, device, type, inst, pfifo);
}
