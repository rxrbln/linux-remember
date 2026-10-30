/* SPDX-License-Identifier: MIT */
/*
 * Public header for the Trident 3DImage 9750/9850 render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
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
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 */

#ifndef __TRIDENT_DRM_H__
#define __TRIDENT_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_TRIDENT_GETPARAM	0x00
#define DRM_TRIDENT_GEM_CREATE	0x01
#define DRM_TRIDENT_GEM_MMAP	0x02
#define DRM_TRIDENT_GEM_WAIT	0x03
#define DRM_TRIDENT_SUBMIT	0x04
#define DRM_TRIDENT_FB_RESERVE	0x05
#define DRM_TRIDENT_ENGINE	0x06

#define DRM_IOCTL_TRIDENT_GETPARAM   DRM_IOWR(DRM_COMMAND_BASE + DRM_TRIDENT_GETPARAM, struct drm_trident_getparam)
#define DRM_IOCTL_TRIDENT_GEM_CREATE DRM_IOWR(DRM_COMMAND_BASE + DRM_TRIDENT_GEM_CREATE, struct drm_trident_gem_create)
#define DRM_IOCTL_TRIDENT_GEM_MMAP   DRM_IOWR(DRM_COMMAND_BASE + DRM_TRIDENT_GEM_MMAP, struct drm_trident_gem_mmap)
#define DRM_IOCTL_TRIDENT_GEM_WAIT   DRM_IOW(DRM_COMMAND_BASE + DRM_TRIDENT_GEM_WAIT, struct drm_trident_gem_wait)
#define DRM_IOCTL_TRIDENT_SUBMIT     DRM_IOW(DRM_COMMAND_BASE + DRM_TRIDENT_SUBMIT, struct drm_trident_submit)
#define DRM_IOCTL_TRIDENT_FB_RESERVE DRM_IOWR(DRM_COMMAND_BASE + DRM_TRIDENT_FB_RESERVE, struct drm_trident_fb_reserve)
#define DRM_IOCTL_TRIDENT_ENGINE     DRM_IOW(DRM_COMMAND_BASE + DRM_TRIDENT_ENGINE, struct drm_trident_engine)

#define TRIDENT_PARAM_CHIP_ID		1	/* PCI device id */
#define TRIDENT_PARAM_VRAM_SIZE		2	/* bytes of video memory for buffer objects */
#define TRIDENT_PARAM_VRAM_AVAIL	3	/* VRAM_SIZE minus the pinned display area */
#define TRIDENT_PARAM_DISPLAY_CPP	4	/* bytes per pixel of the display, 0 unknown */

struct drm_trident_getparam {
	__u32 param;
	__u32 pad;
	__u64 value;		/* out */
};

/* Placement domain of a buffer object */
#define TRIDENT_GEM_DOMAIN_VRAM		0x0	/* GPU usable, evicted to system memory */
#define TRIDENT_GEM_DOMAIN_SYSTEM	0x1	/* CPU only staging memory */

struct drm_trident_gem_create {
	__u64 size;
	__u32 flags;		/* TRIDENT_GEM_DOMAIN_* */
	__u32 handle;		/* out */
};

struct drm_trident_gem_mmap {
	__u32 handle;
	__u32 pad;
	__u64 offset;		/* out, fake offset for mmap(2) */
};

#define TRIDENT_GEM_WAIT_NOWAIT	0x1	/* return -EBUSY instead of waiting */

/* SUBMIT returns while the engine still works on it: wait before CPU
 * access to a buffer.  The wait also lets the whole engine run idle, as
 * the vendor driver does before any CPU access to video memory.
 */
struct drm_trident_gem_wait {
	__u32 handle;
	__u32 flags;
	__s64 timeout_ns;	/* relative, <= 0 waits without timeout */
};

/*
 * Command submission.
 *
 * The command stream is a sequence of packets, each starting with a header
 * dword built by TRIDENT_PKT().  The kernel validates the whole stream,
 * resolves buffer object references (indices into the bo list) into video
 * memory addresses, checks every access against the buffer bounds and then
 * translates the packets into graphics engine register writes.  Hardware
 * state is not preserved between submissions; a context packet must precede
 * any triangle.  Packets are host endian 32-bit words.
 */
#define TRIDENT_PKT(type, ndw)		((type) | ((ndw) << 16))
#define TRIDENT_PKT_TYPE(hdr)		((hdr) & 0xffff)
#define TRIDENT_PKT_NDW(hdr)		((hdr) >> 16)

#define TRIDENT_PKT_CONTEXT		0x1	/* struct drm_trident_pkt_context */
#define TRIDENT_PKT_TRI			0x2	/* triangle setup blocks, see below */
#define TRIDENT_PKT_FILL		0x3	/* struct drm_trident_pkt_fill */
#define TRIDENT_PKT_BLIT		0x4	/* struct drm_trident_pkt_blit */
#define TRIDENT_PKT_STRIP_TRI		0x5	/* struct drm_trident_pkt_strip_tri + setups */
#define TRIDENT_PKT_MULTI_TRI		0x6	/* struct drm_trident_pkt_multi_tri + setups */
#define TRIDENT_PKT_LINES		0x7	/* TRIDENT_LINES_* then line or point blocks */
#define TRIDENT_PKT_VTX			0x8	/* small triangles, vertex setup */
#define TRIDENT_PKT_FLIP		0x9	/* struct drm_trident_pkt_flip */

#define TRIDENT_NO_BO			0xffffffff

/* Depth compare (the D3DCMP value minus one, as the engine takes it) */
#define TRIDENT_ZCMP_NEVER		0
#define TRIDENT_ZCMP_LESS		1
#define TRIDENT_ZCMP_EQUAL		2
#define TRIDENT_ZCMP_LEQUAL		3
#define TRIDENT_ZCMP_GREATER		4
#define TRIDENT_ZCMP_NOTEQUAL		5
#define TRIDENT_ZCMP_GEQUAL		6
#define TRIDENT_ZCMP_ALWAYS		7

/* Blend factors (the D3DBLEND value minus one, as the engine takes it) */
#define TRIDENT_BLEND_ZERO		0
#define TRIDENT_BLEND_ONE		1
#define TRIDENT_BLEND_SRC_COLOR		2
#define TRIDENT_BLEND_INV_SRC_COLOR	3
#define TRIDENT_BLEND_SRC_ALPHA		4
#define TRIDENT_BLEND_INV_SRC_ALPHA	5
#define TRIDENT_BLEND_DST_ALPHA		6
#define TRIDENT_BLEND_INV_DST_ALPHA	7
#define TRIDENT_BLEND_DST_COLOR		8
#define TRIDENT_BLEND_INV_DST_COLOR	9
#define TRIDENT_BLEND_SRC_ALPHA_SAT	10

#define TRIDENT_CTX_PERSPECTIVE		0x001	/* textures with W words */
#define TRIDENT_CTX_MODULATE		0x002	/* texels times colour, no blend or alpha test */
#define TRIDENT_CTX_ZWRITE		0x004	/* depth writes, with a depth buffer */
#define TRIDENT_CTX_BLEND		0x008	/* blend_src, blend_dst */
#define TRIDENT_CTX_ALPHA_TEST		0x010	/* alpha_func, alpha_ref */
#define TRIDENT_CTX_BILINEAR		0x020	/* texture filter */
#define TRIDENT_CTX_MIPMAP		0x040	/* tex_levels levels, with PERSPECTIVE */
/* level bases 0x2180..0x219C: the vendor clamps longer chains to 8 levels */
#define TRIDENT_MAX_TEX_LEVELS		8
/* every level starts 8 byte aligned: the engine drops the low bits of the
 * level bases (a 1x1 level 4 bytes after its 1x2 level read that one), the
 * vendor aligns its texture surfaces to 8 */
#define TRIDENT_TEX_LEVEL_ALIGN		8
#define TRIDENT_CTX_CLAMP		0x080	/* clamp texture coordinates, else wrap */
#define TRIDENT_CTX_DITHER		0x100
#define TRIDENT_CTX_TEX_KEY		0x200	/* texels equal to tex_key are not drawn, 16 bpp */
#define TRIDENT_CTX_FOG			0x400	/* fog, see struct drm_trident_pkt_multi_tri */
#define TRIDENT_CTX_LOGIC_OP		0x800	/* rop instead of copy */
#define TRIDENT_CTX_SCISSOR		0x1000	/* draw inside clip_* only */
#define TRIDENT_CTX_FLAGS		0x1fff

/*
 * Render target, depth buffer, texture and fragment state of the following
 * triangles.  Offsets are byte offsets inside the buffer objects and 8 byte
 * aligned, pitches are in bytes and multiples of 8 pixels (the engine drops
 * the low 3 bits of the pixel pitch).  The depth buffer holds
 * 16 bit values with the pixel pitch of the colour buffer (2 * color_pitch /
 * cpp bytes per line).  Textures are 2^log2_width x 2^log2_height texels in
 * the colour buffer's format (the engine reads texels in the render target
 * format), stored without padding; with TRIDENT_CTX_MIPMAP the tex_levels
 * levels follow each other, each half the size of the previous one.  The
 * larger side of a texture is at least 16 texels (the vendor driver enlarges
 * smaller ones).  TRIDENT_CTX_TEX_KEY drops texels of the colour tex_key,
 * how the vendor driver does alpha test and alpha blending of one bit alpha
 * textures at 16 bpp.
 */
struct drm_trident_pkt_context {
	__u32 color_bo;
	__u32 color_offset;
	__u32 color_pitch;
	__u32 width;		/* 1..2048 */
	__u32 height;		/* 1..2048 */
	__u32 cpp;		/* 1, 2 or 4 */
	__u32 depth_bo;		/* TRIDENT_NO_BO without depth test */
	__u32 depth_offset;
	__u32 zfunc;		/* TRIDENT_ZCMP_*, ignored without depth buffer */
	__u32 tex_bo;		/* TRIDENT_NO_BO without texturing */
	__u32 tex_offset;
	__u32 tex_log2_width;	/* 0..10 */
	__u32 tex_log2_height;	/* 0..10 */
	__u32 tex_levels;	/* 1..TRIDENT_MAX_TEX_LEVELS, more than one with TRIDENT_CTX_MIPMAP */
	__u32 blend_src;	/* TRIDENT_BLEND_* */
	__u32 blend_dst;
	__u32 alpha_func;	/* TRIDENT_ZCMP_* */
	__u32 alpha_ref;	/* 0..255 */
	__u32 flags;		/* TRIDENT_CTX_* */
	__u32 tex_key;		/* 0..0xffff, texel value */
	__u32 fog_color;	/* 0x00RRGGBB */
	__u32 rop;		/* ternary ROP byte (source 0xCC, target 0xAA) */
	__u32 clip_x0, clip_y0;	/* inclusive, inside the target */
	__u32 clip_x1, clip_y1;
};

/*
 * Triangles in the engine's edge setup form (docs/trident-3d/SETUP-NOTES.md),
 * one after the other.  A triangle is one or two blocks and the close word:
 *
 *   TRIDENT_SETUP_FIRST | attribute flags | right | last row
 *   major edge (3 words), attribute words, minor edge (3 words)
 *   [TRIDENT_SETUP_NEXT | right | last row, minor edge (3 words)]
 *   TRIDENT_SETUP_CLOSE
 *
 * An edge is the start (y << 16 | x) and its Bresenham step words.  The
 * attribute flags must match the context: Z with a depth buffer, texture
 * coordinates with a texture, W with TRIDENT_CTX_PERSPECTIVE, colour without
 * a texture or with TRIDENT_CTX_MODULATE.  Rows and edges must stay inside
 * the render target.
 */
#define TRIDENT_SETUP_FIRST		0x68120000
#define TRIDENT_SETUP_NEXT		0x60100000
#define TRIDENT_SETUP_CLOSE		0x000a0000
#define TRIDENT_SETUP_Z			0x04000000	/* 3 words */
#define TRIDENT_SETUP_TEX		0x02000000	/* 3 words */
#define TRIDENT_SETUP_W			0x01800000	/* 2 words */
#define TRIDENT_SETUP_COLOR		0x00600000	/* 5 words */
#define TRIDENT_SETUP_RIGHT		0x00040000	/* major edge on the right */
#define TRIDENT_SETUP_LAST_ROW		0x00000fff

/*
 * One textured triangle in two passes, as the vendor driver draws texture
 * modulate under blending (the engine has one word for both): pass 1, the
 * triangle's setup moved to the window origin (x, y), draws it modulated
 * into the strip; pass 2, a setup with texture coordinates (and Z) only,
 * maps the strip back, u = x - x0 and v = (y - y0) * 2^(n-4) + (x - x0) / 16
 * on a 16 x 256 texture, blended onto the target.  Both setups follow the
 * struct, in the TRIDENT_PKT_TRI form.  16 bpp targets, the context with a
 * texture; the strip has no alpha.
 */
#define TRIDENT_STRIP_SIZE		8192

struct drm_trident_pkt_strip_tri {
	__u32 strip_bo;		/* TRIDENT_STRIP_SIZE bytes, read and written */
	__u32 strip_offset;
	__u32 x, y;		/* window origin on the target */
	__u32 log2_width;	/* 4..8: the window is 2^n x 4096 >> n pixels */
	__u32 pass1_dwords;
	__u32 pass2_dwords;
};

/*
 * Fog and specular, as the vendor driver draws them (vertex fog only, the
 * fog factor f in the alpha of the colour attribute, 1.0 = no fog):
 * untextured, TRIDENT_CTX_FOG makes TRIDENT_PKT_TRI blend the colour with
 * fog_color by f (no blending or alpha test then).  Textured triangles with
 * specular or fog take TRIDENT_PKT_MULTI_TRI: the textured triangles, then
 * optionally their specular colours added (Z and the colour attribute
 * without the alpha word, TRIDENT_SETUP_COLOR_RGB), then optionally their
 * fog passes (Z and colour, its alpha the fog factor; needs
 * TRIDENT_CTX_FOG), each region with the same triangles in the same order.
 * With Z written and several triangles, the textured pass writes Z and the
 * later passes test for equal Z; otherwise each triangle is drawn on its
 * own, only its last pass writing Z.  No blending, alpha test or texture key.
 */
#define TRIDENT_SETUP_COLOR_RGB		0x00400000	/* 4 words: start, R, G, B */

struct drm_trident_pkt_multi_tri {
	__u32 tri_dwords;	/* the textured triangles, TRIDENT_PKT_TRI form */
	__u32 specular_dwords;	/* 0 or the specular passes */
	__u32 fog_dwords;	/* 0 or the fog passes */
};

/*
 * Lines and points in the engine's 3D Bresenham mode, as the vendor driver
 * draws them (docs/trident-3d/LINE-POINT-NOTES.md), one block each:
 *
 *   TRIDENT_SETUP_LINE | attribute flags | last major coordinate drawn
 *   (x major << 30) | major start << 16 | minor start
 *   (major decreasing << 31) | (minor decreasing << 30) |
 *	(2 * (dmajor - dminor) & 0xfff) << 16 | (-2 * dminor & 0xfff)
 *   error << 16: 2 * (dmajor - dminor) - 1 with the minor decreasing,
 *	else 1 - 2 * dminor
 *   attribute words: Z, texture, colour, gradients per major step
 *
 * a point: TRIDENT_SETUP_POINT | attribute flags | y, y << 16 | x, 0, 0,
 * the attribute start words.  The attribute flags are the triangles'
 * without W; no mipmapping.  Lines up to 1023 pixels, all pixels drawn and
 * the line's box inside the render target.
 */
#define TRIDENT_LINES_POINTS		0x1	/* points, else lines */
#define TRIDENT_SETUP_LINE		0x280a0000
#define TRIDENT_SETUP_POINT		0x28020000

/*
 * Small triangles through the vertex setup, as the vendor driver sends
 * them (docs/trident-3d/VERTEX-SETUP-NOTES.md), one after the other:
 *
 *   mode: TRIDENT_VTX_FULL | attribute bits | order of the vertices
 *   three vertices: [Z] [colour] [(v << 16) | u, [W]] (y << 16) | x
 *
 * Positions 12.4 on whole pixels inside the render target (right and bottom
 * edge included, the fill rule leaves them out), no more than 32
 * pixels apart; the order bits (top, middle, bottom vertex, the rows they
 * share) as the positions give them.  Z with a depth buffer (z * 2^20),
 * colour without a texture or with TRIDENT_CTX_MODULATE, texture
 * coordinates 12.4 texels, W with TRIDENT_CTX_PERSPECTIVE.  Any texture
 * filter and mipmapping; not with the texture key, constant alpha or
 * modulate under blending.
 */
#define TRIDENT_VTX_FULL		0x8000
#define TRIDENT_VTX_Z			0x1000
#define TRIDENT_VTX_W			0x0800
#define TRIDENT_VTX_TEX			0x0400
#define TRIDENT_VTX_COLOR		0x0300

/* Solid fill of a rectangle */
struct drm_trident_pkt_fill {
	__u32 bo;
	__u32 offset;
	__u32 pitch;		/* bytes */
	__u32 cpp;		/* 1, 2 or 4 */
	__u32 x, y;
	__u32 width, height;	/* x + width, y + height <= 2048 */
	__u32 color;
};

/*
 * Display start at the buffer (page flip), DRM master only: queued behind
 * the preceding packets as the vendor driver flips (engine register
 * 0x2178).  The buffer shown before stays on screen until the next
 * vertical retrace; a later submission writing it waits for that.
 */
struct drm_trident_pkt_flip {
	__u32 bo;
	__u32 offset;		/* 8 byte aligned */
	__u32 pitch;		/* bytes, the display's */
	__u32 height;		/* lines shown */
};

/* Screen to screen copy, source and destination may overlap */
struct drm_trident_pkt_blit {
	__u32 src_bo;
	__u32 src_offset;
	__u32 src_pitch;	/* bytes */
	__u32 dst_bo;
	__u32 dst_offset;
	__u32 dst_pitch;	/* bytes */
	__u32 cpp;		/* 1, 2 or 4 */
	__u32 src_x, src_y;
	__u32 dst_x, dst_y;
	__u32 width, height;
};

#define TRIDENT_SUBMIT_BO_READ		0x1
#define TRIDENT_SUBMIT_BO_WRITE		0x2

struct drm_trident_submit_bo {
	__u32 handle;
	__u32 flags;		/* TRIDENT_SUBMIT_BO_* */
};

struct drm_trident_submit {
	__u64 bos;		/* struct drm_trident_submit_bo array */
	__u64 cmds;		/* packet stream */
	__u32 nr_bos;
	__u32 cmds_size;	/* bytes */
	__u32 flags;		/* must be zero */
	__u32 pad;
};

/* DRM master only: pin the scanout area at the start of video memory for
 * the display driver, replacing the console reservation made at load.
 * Released by a request with size 0 or when the file is closed.
 */
struct drm_trident_fb_reserve {
	__u64 size;
	__u32 handle;		/* out */
	__u32 cpp;		/* bytes per pixel of the display, 0 unknown */
};

/* DRM master only: exclusive MMIO engine access for the display driver,
 * command submission is stalled until released or the file is closed.
 */
#define TRIDENT_ENGINE_ACQUIRE		1
#define TRIDENT_ENGINE_RELEASE		2

struct drm_trident_engine {
	__u32 op;
	__u32 pad;
};

#if defined(__cplusplus)
}
#endif

#endif
