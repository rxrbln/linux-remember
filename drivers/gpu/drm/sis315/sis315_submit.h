/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Command stream validation state of the SiS 310 family render driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#ifndef __SIS315_SUBMIT_H__
#define __SIS315_SUBMIT_H__

#include "sis315_drv.h"

#define SIS315_ADDR_UNSET	-1

struct sis315_submit_bo {
	struct sis315_bo *bo;
	u32 flags;
	u32 addr;		/* video memory offset */
};

struct sis315_addr {
	int bo;			/* submit bo index, SIS315_ADDR_UNSET */
	u32 offset;
};

/* Validated output written at the queue's software write pointer, read by
 * the engine only once published
 */
struct sis315_qout {
	u8 __iomem *ring;
	u32 mask;
	u32 pos;		/* queue offset of the next dword */
	u32 len;		/* bytes written since the write pointer */
	u32 avail;		/* bytes known free at the write pointer */
};

/* The flip packet of a submission, sis315_flip.c */
struct sis315_flip_req {
	struct sis315_bo *bo;	/* NULL: no flip */
	u32 addr;		/* video memory offset of the image */
	u32 flags;		/* SIS315_FLIP_* */
	u32 shown;		/* image on display before the flip */
	void *entry;		/* tracking allocated by sis315_flip_prepare */
};

struct sis315_submit {
	struct sis315_device *sdev;
	struct sis315_submit_bo *bos;
	u32 nr_bos;		/* user bos, the scratch bo follows when used */
	u32 nr_user;
	const struct drm_sis315_reloc *relocs;
	u32 nr_relocs;
	u32 next_reloc;

	struct sis315_hw_state hw;
	struct sis315_addr color, z, cz, vb;
	struct sis315_addr tex[SIS315_TEX_STAGES][SIS315_TEX_LEVELS];

	struct sis315_qout q;
	bool draw_ok;		/* draw state checked, unchanged since */
	bool has_2d;
	bool master;		/* DRM master: may flip */
	struct sis315_flip_req flip;
};

/* Rejections name the failed check, enable with drm.debug=0x2 */
#define SIS315_REJECT(s, fmt, ...) ({					\
	drm_dbg_driver(&(s)->sdev->drm, "submit rejected: " fmt "\n",	\
		       ##__VA_ARGS__);					\
	-EINVAL;							\
})

/* Dword copies into the little endian queue (rep movsl on x86) */
static inline void sis315_copy_le(void __iomem *dst, const u32 *src, u32 ndw)
{
#ifdef __LITTLE_ENDIAN
	memcpy_toio(dst, src, ndw * 4);
#else
	u32 i;

	for (i = 0; i < ndw; i++)
		__raw_writel((__force u32)cpu_to_le32(src[i]), dst + 4 * i);
#endif
}

static __always_inline void sis315_q_put(struct sis315_qout *q, u32 v)
{
	__raw_writel((__force u32)cpu_to_le32(v), q->ring + q->pos);
	q->pos = (q->pos + 4) & q->mask;
	q->len += 4;
}

static inline void sis315_q_copy(struct sis315_qout *q, const u32 *src, u32 ndw)
{
	u32 bytes = ndw * 4, first = min(bytes, q->mask + 1 - q->pos);

	sis315_copy_le(q->ring + q->pos, src, first / 4);
	if (bytes > first)
		sis315_copy_le(q->ring, src + first / 4, (bytes - first) / 4);
	q->pos = (q->pos + bytes) & q->mask;
	q->len += bytes;
}

				/* sis315_queue.c, the host tests' own */
void sis315_queue_begin(struct sis315_device *sdev, struct sis315_qout *q);
int sis315_queue_reserve(struct sis315_device *sdev, struct sis315_qout *q,
			 u32 bytes);
void sis315_queue_publish(struct sis315_device *sdev, struct sis315_qout *q);

void sis315_parse_init(struct sis315_submit *s, const struct sis315_hw_state *hw);
int sis315_parse(struct sis315_submit *s, u32 *cmds, u32 ndw);
int sis315_parse_finish(struct sis315_submit *s, u64 seqno);

				/* sis315_flip.c, the host tests' own */
int sis315_flip_prepare(struct sis315_device *sdev, struct sis315_flip_req *req,
			u32 *val);

				/* sis315_flip.c */
int sis315_flip_wait_writes(struct sis315_device *sdev, struct sis315_submit *s);
void sis315_flip_commit(struct sis315_device *sdev, struct sis315_flip_req *req,
			struct dma_fence *fence, struct drm_file *file_priv);
void sis315_flip_abort(struct sis315_device *sdev, struct sis315_flip_req *req);

#endif
