// SPDX-License-Identifier: MIT
/*
 * Copyright 2004 The Unichrome Project. All Rights Reserved.
 * Copyright 2005 Thomas Hellstrom. All Rights Reserved.
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sub license,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the
 * next paragraph) shall be included in all copies or substantial portions
 * of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT. IN NO EVENT SHALL
 * THE AUTHOR(S), AND/OR THE COPYRIGHT HOLDER(S) BE LIABLE FOR ANY CLAIM,
 * DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR
 * OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE
 * USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * Author: Thomas Hellstrom 2004, 2005.
 * This code was written using docs obtained under NDA from VIA Inc.
 *
 * Verifier of the raw 3D command stream of VIA_PKT_HC, based on the DRI1
 * via_verifier.c.  All address, format, location and clip registers belong
 * to the kernel and are rejected here, so no relocation tracking is needed.
 */

#include "via_submit.h"

enum via_hazard {
	VIA_HZ_FORBIDDEN = 0,
	VIA_HZ_OK,
	VIA_HZ_DUMMY,
	VIA_HZ_DD,
	VIA_HZ_ENABLE,
	VIA_HZ_TEX_MODE,
};

/* Filler the DRI1 driver puts in front of each primitive list */
#define VIA_DD_DUMMY	0xdddddddd

struct via_hz_init {
	u8 code;
	enum via_hazard hz;
};

/* Parameter type 01h, attributes other than texture */
static const struct via_hz_init via_init_nottex[] = {
	{ HC_DUMMY >> 24, VIA_HZ_DUMMY },
	{ VIA_DD_DUMMY >> 24, VIA_HZ_DD },
	{ HC_SubA_HEnable, VIA_HZ_ENABLE },
	{ HC_SubA_HZBiasL, VIA_HZ_OK },
	{ HC_SubA_HZWBend, VIA_HZ_OK },
	{ HC_SubA_HZWTMD, VIA_HZ_OK },
	{ HC_SubA_HSTREF, VIA_HZ_OK },
	{ HC_SubA_HSTMD, VIA_HZ_OK },
	{ HC_SubA_HATMD, VIA_HZ_OK },
	{ HC_SubA_HABLCsat, VIA_HZ_OK },
	{ HC_SubA_HABLCop, VIA_HZ_OK },
	{ HC_SubA_HABLAsat, VIA_HZ_OK },
	{ HC_SubA_HABLAop, VIA_HZ_OK },
	{ HC_SubA_HABLRCa, VIA_HZ_OK },
	{ HC_SubA_HABLRFCa, VIA_HZ_OK },
	{ HC_SubA_HABLRCbias, VIA_HZ_OK },
	{ HC_SubA_HABLRCb, VIA_HZ_OK },
	{ HC_SubA_HABLRFCb, VIA_HZ_OK },
	{ HC_SubA_HABLRAa, VIA_HZ_OK },
	{ HC_SubA_HABLRAb, VIA_HZ_OK },
	{ HC_SubA_HFBBMSKL, VIA_HZ_OK },
	{ HC_SubA_HROP, VIA_HZ_OK },
	{ HC_SubA_HFogLF, VIA_HZ_OK },
	{ HC_SubA_HFogCL, VIA_HZ_OK },
	{ HC_SubA_HFogCH, VIA_HZ_OK },
	{ HC_SubA_HFogStL, VIA_HZ_OK },
	{ HC_SubA_HFogStH, VIA_HZ_OK },
	{ HC_SubA_HFogOOdMF, VIA_HZ_OK },
	{ HC_SubA_HFogOOdEF, VIA_HZ_OK },
	{ HC_SubA_HFogEndL, VIA_HZ_OK },
	{ HC_SubA_HFogDenst, VIA_HZ_OK },
	{ HC_SubA_HLP, VIA_HZ_OK },
	{ HC_SubA_HLPRF, VIA_HZ_OK },
	{ HC_SubA_HSolidCL, VIA_HZ_OK },
	{ HC_SubA_HPixGC, VIA_HZ_OK },
	{ HC_SubA_HSPXYOS, VIA_HZ_OK },
	{ HC_SubA_HVertexCNT, VIA_HZ_OK },
};

/* Parameter type 02h, texture unit 0/1 attributes besides the image */
static const struct via_hz_init via_init_tex[] = {
	{ HC_DUMMY >> 24, VIA_HZ_DUMMY },
	{ HC_SubA_HTXnTB, VIA_HZ_OK },
	{ HC_SubA_HTXnMPMD, VIA_HZ_OK },
	{ HC_SubA_HTXnCLODu, VIA_HZ_OK },
	{ HC_SubA_HTXnTRCH, VIA_HZ_OK },
	{ HC_SubA_HTXnTRCL, VIA_HZ_OK },
	{ HC_SubA_HTXnTBC, VIA_HZ_OK },
	{ HC_SubA_HTXnTRAH, VIA_HZ_OK },
	{ HC_SubA_HTXnTBLCsat, VIA_HZ_OK },
	{ HC_SubA_HTXnTBLCop, VIA_HZ_OK },
	{ HC_SubA_HTXnTBLMPfog, VIA_HZ_OK },
	{ HC_SubA_HTXnTBLAsat, VIA_HZ_OK },
	{ HC_SubA_HTXnTBLRCa, VIA_HZ_OK },
	{ HC_SubA_HTXnTBLRCb, VIA_HZ_OK },
	{ HC_SubA_HTXnTBLRCc, VIA_HZ_OK },
	{ HC_SubA_HTXnTBLRCbias, VIA_HZ_OK },
	{ HC_SubA_HTXnTBLRAa, VIA_HZ_OK },
	{ HC_SubA_HTXnTBLRFog, VIA_HZ_OK },
	{ HC_SubA_HTXnBumpM00, VIA_HZ_OK },
	{ HC_SubA_HTXnBumpM01, VIA_HZ_OK },
	{ HC_SubA_HTXnBumpM10, VIA_HZ_OK },
	{ HC_SubA_HTXnBumpM11, VIA_HZ_OK },
};

/* Parameter type 02h, sub type FEh: texture general */
static const struct via_hz_init via_init_texgen[] = {
	{ HC_DUMMY >> 24, VIA_HZ_DUMMY },
	{ HC_SubA_HTXSMD, VIA_HZ_TEX_MODE },
};

static u8 via_hz_nottex[256];
static u8 via_hz_tex[256];
static u8 via_hz_texgen[256];

static void via_setup_hazards(const struct via_hz_init *init, unsigned int n,
			      u8 *table)
{
	unsigned int i;

	memset(table, VIA_HZ_FORBIDDEN, 256);
	for (i = 0; i < n; i++)
		table[init[i].code] = init[i].hz;
}

void via_verify_init(void)
{
	via_setup_hazards(via_init_nottex, ARRAY_SIZE(via_init_nottex),
			  via_hz_nottex);
	via_setup_hazards(via_init_tex, ARRAY_SIZE(via_init_tex), via_hz_tex);
	via_setup_hazards(via_init_texgen, ARRAY_SIZE(via_init_texgen),
			  via_hz_texgen);
}

/* Documented enable bits, the reserved bits 22:18 are cleared */
#define VIA_HENABLE_ALLOWED	(HC_HenForce1P_MASK | HC_HenTXEnvMap_MASK | \
				 HC_HenFBCull_MASK | HC_HenCW_MASK |	\
				 HC_HenAA_MASK | HC_HenST_MASK |	\
				 HC_HenZT_MASK | HC_HenZW_MASK |	\
				 HC_HenAT_MASK | HC_HenSP_MASK |	\
				 HC_HenLP_MASK | HC_HenTXCH_MASK |	\
				 HC_HenTXMP_MASK | HC_HenTXPP_MASK |	\
				 HC_HenTXTR_MASK | HC_HenCS_MASK |	\
				 HC_HenFOG_MASK | HC_HenABL_MASK |	\
				 HC_HenDT_MASK | HC_HenAW_MASK)

/* Register section: verify each attribute write, returns the dwords used */
static int via_verify_regs(struct via_submit *s, const u8 *table,
			   const u32 *data, u32 ndw)
{
	u32 pos;

	for (pos = 0; pos < ndw; pos++) {
		u32 w = data[pos];

		if (w == HALCYON_HEADER2)
			break;

		switch (table[w >> 24]) {
		case VIA_HZ_OK:
			break;
		case VIA_HZ_DUMMY:
			if (w != HC_DUMMY)
				return VIA_REJECT(s, "attribute 0x%08x", w);
			break;
		case VIA_HZ_DD:
			if (w != VIA_DD_DUMMY)
				return VIA_REJECT(s, "attribute 0x%08x", w);
			break;
		case VIA_HZ_ENABLE:
			w &= HC_SubA_MASK | VIA_HENABLE_ALLOWED;
			break;
		case VIA_HZ_TEX_MODE:
			s->multitex = w & HC_HTXSMD_DUALTEX;
			break;
		default:
			return VIA_REJECT(s, "attribute 0x%08x", w);
		}

		if (s->emit)
			via_emit_data(s->vdev, &w, 1);
	}
	return pos;
}

/*
 * Primitive lists: command B (vertex layout), command A, vertices, closed
 * by the fire command (command A with end, invalid and fire bits), which
 * may be repeated once to align the end.  As in the DRI1 verifier the fire
 * command is searched at vertex boundaries only, where the command
 * regulator looks for it.
 */
static int via_verify_prims(struct via_submit *s, const u32 *data, u32 ndw)
{
	bool multitex = s->multitex;
	u32 pos = 0;

	while (pos < ndw && data[pos] != HALCYON_HEADER2) {
		u32 bcmd, a_fire, dw_count = 0;
		u32 start = pos;
		bool fire = false;

		if (ndw - pos < 2 ||
		    (data[pos] & HC_ACMD_MASK) != HC_ACMD_HCmdB ||
		    (data[pos + 1] & HC_ACMD_MASK) != HC_ACMD_HCmdA)
			return VIA_REJECT(s, "primitive list at %u: 0x%08x", pos,
					  data[pos]);

		bcmd = data[pos];
		a_fire = data[pos + 1] | HC_HPLEND_MASK | HC_HPMValidN_MASK |
			 HC_HE3Fire_MASK;

		/* Over AGP a vertex must contain one of X, Y, Z or W */
		if (!(bcmd & (HC_HVPMSK_X | HC_HVPMSK_Y | HC_HVPMSK_Z |
			      HC_HVPMSK_W)))
			return VIA_REJECT(s, "vertex layout 0x%08x", bcmd);

		if (bcmd & HC_HVPMSK_T)
			dw_count += multitex ? 2 : 1;
		if (bcmd & HC_HVPMSK_S)
			dw_count += multitex ? 2 : 1;
		dw_count += hweight32(bcmd & (HC_HVPMSK_Cs | HC_HVPMSK_Cd |
					      HC_HVPMSK_W | HC_HVPMSK_Z |
					      HC_HVPMSK_Y | HC_HVPMSK_X));

		pos += 2;
		while (pos < ndw) {
			u32 w = data[pos];

			if (w == a_fire) {
				pos++;
				if (pos < ndw && data[pos] == a_fire)
					pos++;
				fire = true;
				break;
			}
			if (w == HALCYON_HEADER2 ||
			    (w & HALCYON_FIREMASK) == HALCYON_FIRECMD)
				return VIA_REJECT(s, "stray fire or header 0x%08x in vertices at %u",
						  w, pos);
			if (ndw - pos < dw_count)
				return VIA_REJECT(s, "truncated vertex at %u", pos);
			pos += dw_count;
		}
		if (!fire)
			return VIA_REJECT(s, "primitive list at %u without fire", start);
		if (pos & 1)
			return VIA_REJECT(s, "primitive list end at odd dword %u", pos);

		if (s->emit)
			via_emit_data(s->vdev, &data[start], pos - start);
	}
	return pos;
}

int via_verify_hc(struct via_submit *s, const u32 *data, u32 ndw)
{
	struct via_device *vdev = s->vdev;
	u32 pos = 0;
	int ret;

	if (ndw & 1)
		return VIA_REJECT(s, "command stream of %u dwords", ndw);

	while (pos < ndw) {
		u32 para, type;

		if (data[pos] != HALCYON_HEADER2 || ndw - pos < 2)
			return VIA_REJECT(s, "header 0x%08x at %u", data[pos], pos);

		/* Parameter offsets and internal start addresses stay zero */
		para = data[pos + 1];
		if (para & 0xffff)
			return VIA_REJECT(s, "parameter type 0x%08x", para);
		type = para >> 16;
		pos += 2;

		if (type == HC_ParaType_CmdVdata) {
			if (!s->surface_valid)
				return VIA_REJECT(s, "primitives without surface");
			if (s->emit) {
				ret = via_submit_prepare_draw(s);
				if (ret)
					return ret;
			}
		}

		/* A section is never split from its header across batches */
		if (s->emit) {
			ret = via_batch_reserve(vdev, 2 + (ndw - pos));
			if (ret)
				return ret;
			via_emit_h2(vdev, para);
		}

		switch (type) {
		case HC_ParaType_CmdVdata:
			ret = via_verify_prims(s, data + pos, ndw - pos);
			break;
		case HC_ParaType_NotTex:
			ret = via_verify_regs(s, via_hz_nottex, data + pos, ndw - pos);
			break;
		case HC_ParaType_Tex | (HC_SubType_Tex0 << 8):
		case HC_ParaType_Tex | (HC_SubType_Tex1 << 8):
			ret = via_verify_regs(s, via_hz_tex, data + pos, ndw - pos);
			break;
		case HC_ParaType_Tex | (HC_SubType_TexGeneral << 8):
			ret = via_verify_regs(s, via_hz_texgen, data + pos, ndw - pos);
			break;
		case HC_ParaType_Palette | (HC_SubType_Stipple << 8):
			if (ndw - pos < 32)
				return VIA_REJECT(s, "truncated stipple at %u", pos);
			if (s->emit)
				via_emit_data(vdev, data + pos, 32);
			ret = 32;
			break;
		default:
			return VIA_REJECT(s, "parameter type 0x%08x at %u", para, pos - 2);
		}
		if (ret < 0)
			return ret;

		pos += ret;
		if (pos & 1)
			return VIA_REJECT(s, "section end at odd dword %u", pos);
	}
	return 0;
}
