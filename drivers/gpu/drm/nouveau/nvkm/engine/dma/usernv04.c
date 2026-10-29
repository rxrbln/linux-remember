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

	/* NV03 DMA objects (nv3rm.vxd writer fcn 0x143ad): dword0 = target<<24 |
	 * 0x00010000 | adjust, dword1 = limit, then one frame|3 PTE per page and
	 * a 0xffffffff terminator.  Targets (RM memtype classifier fcn 0xb8a5):
	 * 0 VRAM with VRAM offsets (rivafb's PRAMIN 0x500 object), 2 PCI system
	 * memory, 3 AGP, both with bus addresses.  rivafb's VRAM object has no
	 * terminator either. */
	if (device->card_type == NV_03) {
		u32 tgt, npages = (u32)((adjust + length) >> 12) + 1;
		u32 i;

		/* the whole PCI GART: the live VM page table (NV03 header), the
		 * copied PTEs below would go stale on later GART mappings */
		if (dmaobj->clone && !dmaobj->base.start)
			return nvkm_gpuobj_wrap(device->mmu->vmm->pd->pt[0]->memory,
						pgpuobj);

		switch (dmaobj->base.target) {
		case NV_MEM_TARGET_VRAM:
			tgt = 0;
			break;
		case NV_MEM_TARGET_AGP:
			tgt = 3;
			break;
		default:	/* PCI, cached or not, and the nv04 VM */
			tgt = 2;
			break;
		}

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
		for (i = 0; i < npages; i++) {
			u32 frame = (u32)offset + i * 0x1000;

			/* system memory through the nv04 VM: per page bus address */
			if (dmaobj->clone) {
				struct nvkm_memory *pgt =
					device->mmu->vmm->pd->pt[0]->memory;

				nvkm_kmap(pgt);
				frame = nvkm_ro32(pgt, 8 + (((dmaobj->base.start >> 12) + i) << 2)) &
					0xfffff000;
				nvkm_done(pgt);
			}
			nvkm_wo32(*pgpuobj, 0x08 + i * 4, frame | 0x00000003);
		}
		nvkm_wo32(*pgpuobj, 0x08 + npages * 4, 0xffffffff);
		nvkm_done(*pgpuobj);
		return 0;
	}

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

	/* NV03 encodes its own targets in nv04_dmaobj_bind */
	if (device->card_type == NV_03)
		return 0;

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
