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
#define nv04_dmaobj(p) container_of((p), struct nv04_dmaobj, base)
#include "user.h"

#include <core/gpuobj.h>
#include <subdev/fb.h>
#include <subdev/mmu/vmm.h>

#include <nvif/class.h>

struct nv04_dmaobj {
	struct nvkm_dmaobj base;
	bool clone;
	u32 flags0;
	u32 flags2;
};

static int
nv04_dmaobj_bind(struct nvkm_dmaobj *base, struct nvkm_gpuobj *parent,
		 int align, struct nvkm_gpuobj **pgpuobj)
{
	struct nv04_dmaobj *dmaobj = nv04_dmaobj(base);
	struct nvkm_device *device = dmaobj->base.dma->engine.subdev.device;
	u64 offset = dmaobj->base.start & 0xfffff000;
	u64 adjust = dmaobj->base.start & 0x00000fff;
	u32 length = dmaobj->base.limit - dmaobj->base.start;
	int ret;

	if (dmaobj->clone) {
		struct nvkm_memory *pgt =
			device->mmu->vmm->pd->pt[0]->memory;
		if (!dmaobj->base.start)
			return nvkm_gpuobj_wrap(pgt, pgpuobj);
		nvkm_kmap(pgt);
		offset  = nvkm_ro32(pgt, 8 + (offset >> 10));
		offset &= 0xfffff000;
		nvkm_done(pgt);
	}

	/* NV03 DMA objects use the NV1 instance layout (NV1-HW-REF 6.1, confirmed
	 * against nv3rm.vxd + rivafb nv3TablePRAMIN): dword0 = 0x00010000 |
	 * adjust (the "always set" bit16 + the sub-page byte offset in [11:0]),
	 * dword1 = limit, dword2 = frame0.  VRAM and the AGP aperture are linear
	 * from frame0 (rivafb's all-VRAM object is a single frame covering 8 MiB),
	 * so one clean page-aligned frame suffices; the DMA target/access come
	 * from the CACHE1 DMA_TARGET register, not from object flag bits.  The
	 * pusher dereferences DMA_PT = object + 8 = &frame0.  This differs from
	 * NV04 in dword0 (no class/flags, bit16 set, adjust in [11:0] not [31:20])
	 * and in the frame dwords (no flags2 access bits dirtying the address). */
	if (device->card_type == NV_03) {
		/* NV1-style DMA object: dword0 = target<<24 | 0x00010000 | adjust,
		 * dword1 = limit, then a page table of frame|0x03 PTEs (rivafb
		 * PRAMIN[0x502+i] = (i<<12)|0x03), 0xffffffff terminator.  DMA_PT (the
		 * pusher TLB) points at the PTE array (object+8).  dword0[31:24] =
		 * aperture (0x02 VRAM, 0x03 AGP/PCI) matching CACHE1 DMA_TARGET.  A
		 * single frame without per-page PTEs + valid bits faults the TLB. */
		u32 tgt = (dmaobj->base.target == NV_MEM_TARGET_VRAM) ? 2 : 3;
		u32 npages = (u32)((adjust + length) >> 12) + 1;
		u32 i;

		/* target 2 addresses VRAM through its bus window: the RM writer
		 * (nv3rm.vxd fcn 0x143ad) gets the ICD's whole-VRAM texture
		 * ctxdma as the framebuffer bus base, VRAM offsets would hit
		 * system memory (hw verified) */
		if (tgt == 2)
			offset += device->func->resource_addr(device, NVKM_BAR1_FB);

		/* Always build the full per-page table (rivafb builds the whole-VRAM
		 * table at PRAMIN[0x502+i]); the NV3 pusher TLB does per-page lookups,
		 * so a single frame mistranslates once the pushbuffer crosses a page.
		 * A whole-VRAM object is large, so allocate from general instance
		 * memory (parent=NULL), not the 16-byte channel-inst tail. */
		ret = nvkm_gpuobj_new(device, (2 + npages + 1) * 4, 16, false, NULL, pgpuobj);
		if (ret)
			return ret;
		nvkm_kmap(*pgpuobj);
		nvkm_wo32(*pgpuobj, 0x00, (tgt << 24) | 0x00010000 | (u32)adjust);
		nvkm_wo32(*pgpuobj, 0x04, length);
		for (i = 0; i < npages; i++)	/* contiguous frames + 0x03 valid bits */
			nvkm_wo32(*pgpuobj, 0x08 + i * 4,
				  ((u32)offset + i * 0x1000) | 0x00000003);
		nvkm_wo32(*pgpuobj, 0x08 + npages * 4, 0xffffffff);
		nvkm_done(*pgpuobj);
		return 0;
	}

	ret = nvkm_gpuobj_new(device, 16, align, false, parent, pgpuobj);
	if (ret == 0) {
		nvkm_kmap(*pgpuobj);
		nvkm_wo32(*pgpuobj, 0x00, dmaobj->flags0 | (adjust << 20));
		nvkm_wo32(*pgpuobj, 0x04, length);
		nvkm_wo32(*pgpuobj, 0x08, dmaobj->flags2 | offset);
		nvkm_wo32(*pgpuobj, 0x0c, dmaobj->flags2 | offset);
		nvkm_done(*pgpuobj);
	}

	return ret;
}

static const struct nvkm_dmaobj_func
nv04_dmaobj_func = {
	.bind = nv04_dmaobj_bind,
};

int
nv04_dmaobj_new(struct nvkm_dma *dma, const struct nvkm_oclass *oclass,
		void *data, u32 size, struct nvkm_dmaobj **pdmaobj)
{
	struct nvkm_device *device = dma->engine.subdev.device;
	struct nv04_dmaobj *dmaobj;
	int ret;

	if (!(dmaobj = kzalloc_obj(*dmaobj)))
		return -ENOMEM;
	*pdmaobj = &dmaobj->base;

	ret = nvkm_dmaobj_ctor(&nv04_dmaobj_func, dma, oclass,
			       &data, &size, &dmaobj->base);
	if (ret)
		return ret;

	if (dmaobj->base.target == NV_MEM_TARGET_VM) {
		if (device->mmu->func == &nv04_mmu)
			dmaobj->clone = true;
		dmaobj->base.target = NV_MEM_TARGET_PCI;
		dmaobj->base.access = NV_MEM_ACCESS_RW;
	}

	dmaobj->flags0 = oclass->base.oclass;
	switch (dmaobj->base.target) {
	case NV_MEM_TARGET_VRAM:
		dmaobj->flags0 |= 0x00003000;
		break;
	case NV_MEM_TARGET_PCI:
		dmaobj->flags0 |= 0x00023000;
		break;
	case NV_MEM_TARGET_PCI_NOSNOOP:
		dmaobj->flags0 |= 0x00033000;
		break;
	default:
		return -EINVAL;
	}

	switch (dmaobj->base.access) {
	case NV_MEM_ACCESS_RO:
		dmaobj->flags0 |= 0x00004000;
		break;
	case NV_MEM_ACCESS_WO:
		dmaobj->flags0 |= 0x00008000;
		fallthrough;
	case NV_MEM_ACCESS_RW:
		dmaobj->flags2 |= 0x00000002;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}
