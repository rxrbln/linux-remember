// SPDX-License-Identifier: GPL-2.0-only
/*
 * SGI VPro (Odyssey): validated command stream submission, per-context
 * restore streams, fences and waits.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_print.h>
#include <drm/odyssey_drm.h>

#include "odyssey_drv.h"

#define ODSY_FILE_CTX_MAX	16	/* contexts per open file */

/*
 * The kernel owns the buffer select (MEM §2a): 0x10424 S, 0x608 D, 0x609 R.
 * The DMA descriptor address 0x0e01/0x0e03 and the bases 0x608/0x609 are
 * traced with header bit 16 clear only; with bit 16 set the same indices
 * are colour-table LUT blocks 0x13e01, 0x13e03, 0x13e08, 0x13e09 that
 * libGLcore writes from the user port (irixemu c-colortable-draw, T).
 */
static bool odsy_kernel_reg(u32 h)
{
	const u32 reg = CMD_REG(h);

	if (reg == 0x201 || reg == 0x203 || reg == 0x208 || reg == 0x209)
		return !(h & 0x10000);
	return reg == 0x25a || reg == 0x024;
}

/*
 * Command grammar (3D §2): header register bits 9..0, payload count bits
 * 13..10 (15 = 16 words).  Headers with bit 15 clear that make the board
 * address host memory are kernel only: 0x201/0x203 DMA descriptor address,
 * 0x25a host write region token (MEM §3); so is the buffer select 0x10424,
 * 0x608, 0x609 (MEM §2a).  Begin/End must balance: the
 * device save area, not the restore stream, holds an open primitive.  They
 * are found by the documented fields (3D §2: bit 14 primitive class, bit 15
 * clear, register 0 Begin / 1 End, whatever bit 16 and the count say); an
 * interrupted PIO pixel transfer (0x4570 rows) is not detectable this way.
 * Writes of the window clip registers 0x10840/0x10841/0x1204b (the null clip
 * of a texture upload, X's own clip) are reported in *clip: the kernel
 * pushes the window clip again before the next window batch.
 */
int odsy_validate(const u32 *w, u32 n, bool *clip)
{
	u32 i = 0, depth = 0;

	while (i < n) {
		u32 h = w[i], reg = CMD_REG(h), cnt = CMD_COUNT(h);

		if (!(h & CMD_ATTR)) {
			if (odsy_kernel_reg(h))
				return -EACCES;
			if (reg == 0x040 || reg == 0x041 || reg == 0x04b)
				*clip = true;
			if ((h & 0x4000) && reg == 0) {
				if (depth)
					return -EINVAL;
				depth = 1;
			} else if ((h & 0x4000) && reg == 1) {
				if (!depth)
					return -EINVAL;
				depth = 0;
			}
		}
		if (cnt > n - i - 1)
			return -EINVAL;
		i += 1 + cnt;
	}
	return depth ? -EINVAL : 0;
}

/* a user stream with room for pre words before and the fence token after it */
static u32 *odsy_copy_stream(u64 uptr, u32 ndw, u32 pre)
{
	u32 *w;

	w = kvmalloc_array(pre + ndw + 3, sizeof(u32), GFP_KERNEL);
	if (!w)
		return ERR_PTR(-ENOMEM);
	if (copy_from_user(w + pre, u64_to_user_ptr(uptr), ndw * sizeof(u32))) {
		kvfree(w);
		return ERR_PTR(-EFAULT);
	}
	return w;
}

int odsy_ioctl_ctx_create(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct odsy_device *odsy = to_odsy(drm);
	struct odsy_file *of = file->driver_priv;
	struct drm_odyssey_ctx_create *a = data;
	struct odsy_ctx *ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	int ret;

	if (!ctx)
		return -ENOMEM;
	mutex_lock(&of->lock);
	ret = of->nctx < ODSY_FILE_CTX_MAX ? 0 : -EBUSY;
	if (!ret)
		of->nctx++;
	mutex_unlock(&of->lock);
	if (ret)
		goto err_free;
	/* lowest free 0..0x7e as gf_OdsyCreateDDRN; 0x7f is the SaveHwShadow id (MEM §2b.3) */
	ret = ida_alloc_range(&odsy->hwctx_ida, 0, ODSY_HWCTX_MAX, GFP_KERNEL);
	if (ret < 0)
		goto err_count;
	ctx->hwid = ret;
	/* board context identity: never 0 (none) and never a live one */
	ret = ida_alloc_min(&odsy->ctx_ida, 1, GFP_KERNEL);
	if (ret < 0)
		goto err_hwid;
	ctx->id = ret;
	mutex_lock(&of->lock);
	ret = idr_alloc(&of->ctx_idr, ctx, 1, 0, GFP_KERNEL);
	mutex_unlock(&of->lock);
	if (ret < 0)
		goto err_id;
	a->ctx = ret;
	return 0;
err_id:
	ida_free(&odsy->ctx_ida, ctx->id);
err_hwid:
	ida_free(&odsy->hwctx_ida, ctx->hwid);
err_count:
	mutex_lock(&of->lock);
	of->nctx--;
	mutex_unlock(&of->lock);
	if (ret == -ENOSPC)
		ret = -EBUSY;
err_free:
	kfree(ctx);
	return ret;
}

static void odsy_ctx_free(struct odsy_device *odsy, struct odsy_ctx *ctx)
{
	mutex_lock(&odsy->submit_lock);
	if (odsy->cur_ctx == ctx->id)
		odsy->cur_ctx = 0;
	mutex_unlock(&odsy->submit_lock);
	ida_free(&odsy->hwctx_ida, ctx->hwid);
	ida_free(&odsy->ctx_ida, ctx->id);
	kvfree(ctx->restore);
	kfree(ctx);
}

int odsy_ioctl_ctx_destroy(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct odsy_file *of = file->driver_priv;
	struct drm_odyssey_ctx_destroy *a = data;
	struct odsy_ctx *ctx;

	mutex_lock(&of->lock);
	ctx = idr_remove(&of->ctx_idr, a->ctx);
	if (ctx)
		of->nctx--;
	mutex_unlock(&of->lock);
	if (!ctx)
		return -ENOENT;
	odsy_ctx_free(to_odsy(drm), ctx);
	return 0;
}

void odsy_file_ctx_fini(struct odsy_device *odsy, struct odsy_file *of)
{
	struct odsy_ctx *ctx;
	int id;

	idr_for_each_entry(&of->ctx_idr, ctx, id)
		odsy_ctx_free(odsy, ctx);
	idr_destroy(&of->ctx_idr);
}

/* draw / read drawable of a submission: 0 the root set, else a board side object */
static int odsy_lookup_drawable(struct drm_file *file, u32 handle, struct odsy_bo **bo)
{
	struct drm_gem_object *obj;

	*bo = NULL;
	if (!handle)
		return 0;
	obj = drm_gem_object_lookup(file, handle);
	if (!obj)
		return -ENOENT;
	if (!odsy_is_board(obj)) {
		drm_gem_object_put(obj);
		return -EINVAL;
	}
	*bo = to_odsy_bo(obj);
	return 0;
}

/*
 * One user port submission: after the kernel port work before it (port
 * order unknown), followed by its fence token; buf has 3 spare words.
 */
static int odsy_uport_submit(struct odsy_device *odsy, u32 *buf, u32 n, u64 *seqp)
{
	u64 seq;
	int ret;

	ret = odsy_fence_wait(odsy, ODSY_PORT_KERNEL, odsy->emitted[ODSY_PORT_KERNEL], -1);
	if (ret)
		return ret;
	ret = odsy_fence_room(odsy, ODSY_PORT_USER);
	if (ret)
		return ret;
	seq = odsy->emitted[ODSY_PORT_USER] + 1;
	buf[n++] = CMD_TOKEN;
	buf[n++] = odsy_slot_word(odsy, ODSY_PORT_USER);
	buf[n++] = seq & 0xffff;
	odsy_fence_advance(odsy, ODSY_PORT_USER, seq);
	ret = odsy_uport_write(odsy, buf, n);
	if (ret) {
		drm_err_ratelimited(&odsy->drm, "command FIFO write failed (%d)\n", ret);
		return ret;
	}
	*seqp = seq;
	return 0;
}

/*
 * A pixel transfer of another file (SUBMIT_FLAG_HOLD up to its closing
 * SUBMIT) runs as one unit: its pixel program state, DMA and end without
 * other contexts' batches or kernel streams between (they hung the board:
 * piglit fbo-nodepth-test, an X fill between texture upload state and
 * end).  The holder's context stays current, so a broken hold ends the
 * pixel program with the holder's own end words.
 */
void odsy_hold_release(struct odsy_device *odsy, struct drm_file *file)
{
	if (file && odsy->pix_hold == file) {
		odsy->pix_hold = NULL;
		kvfree(odsy->pix_close);
		odsy->pix_close = NULL;
		odsy->pix_close_ndw = 0;
		wake_up_all(&odsy->fence_wq);
	}
}

/* an interrupted ioctl wrote nothing and is restarted: a closing batch still to come */
static bool odsy_restarts(int ret)
{
	return ret == -ERESTARTSYS || ret == -EINTR || ret == -EAGAIN;
}

/*
 * the hold ends without the holder's closing SUBMIT: its end words first,
 * waited for uninterruptibly (a pending signal skipped them)
 */
void odsy_hold_break(struct odsy_device *odsy, const char *why)
{
	u64 seq;

	lockdep_assert_held(&odsy->submit_lock);
	if (!odsy->pix_hold)
		return;
	drm_err_ratelimited(&odsy->drm, "pixel transfer of client %llu %s: ended by the kernel\n",
			    odsy->pix_hold->client_id, why);
	if (odsy->pix_close && !READ_ONCE(odsy->dead) &&
	    (odsy_fence_wait_kernel(odsy, ODSY_PORT_KERNEL, odsy->emitted[ODSY_PORT_KERNEL], -1) ||
	     odsy_fence_wait_kernel(odsy, ODSY_PORT_USER, odsy->emitted[ODSY_PORT_USER], -1) ||
	     odsy_uport_submit(odsy, odsy->pix_close, odsy->pix_close_ndw, &seq)))
		drm_err_ratelimited(&odsy->drm, "end words of the pixel transfer not written\n");
	odsy_hold_release(odsy, odsy->pix_hold);
}

/*
 * submit_lock for a writer of command streams, after another file's open
 * pixel transfer; one open for 2 s (from its start: interrupted waiters
 * retry) is broken.  file NULL: kernel work, which waits uninterruptibly.
 */
int odsy_board_lock(struct odsy_device *odsy, struct drm_file *file)
{
	long t;

	mutex_lock(&odsy->submit_lock);
	while (odsy->pix_hold && odsy->pix_hold != file && !READ_ONCE(odsy->dead)) {
		s64 left = (s64)(odsy->pix_hold_ns + 2 * NSEC_PER_SEC - ktime_get_ns());

		if (left <= 0) {
			odsy_hold_break(odsy, "open for 2 s");
			break;
		}
		mutex_unlock(&odsy->submit_lock);
		if (file)
			t = wait_event_interruptible_timeout(odsy->fence_wq,
				!READ_ONCE(odsy->pix_hold) || READ_ONCE(odsy->dead),
				nsecs_to_jiffies(left) + 1);
		else
			t = wait_event_timeout(odsy->fence_wq,
				!READ_ONCE(odsy->pix_hold) || READ_ONCE(odsy->dead),
				nsecs_to_jiffies(left) + 1);
		if (t < 0)
			return t;
		mutex_lock(&odsy->submit_lock);
	}
	return 0;
}

int odsy_ioctl_submit(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct odsy_device *odsy = to_odsy(drm);
	struct odsy_file *of = file->driver_priv;
	struct drm_odyssey_submit *a = data;
	struct drm_gem_object **objs = NULL;
	u32 *cmds = NULL, *restore = NULL, *handles = NULL, *close = NULL;
	struct odsy_bo *draw = NULL, *read = NULL;
	struct odsy_ctx *ctx = NULL;
	u32 i, n = 0, nb = 0, m, ndw = a->ndw;
	bool run_restore, ctx_switch, copy_restore, clip = false, clip_restore = false;
	u64 seq;
	int ret;

	if (READ_ONCE(odsy->dead))
		return -EIO;
	if (a->flags & ODYSSEY_SUBMIT_FLAG_MARK) {
		if (a->flags != ODYSSEY_SUBMIT_FLAG_MARK || a->restore_ndw || a->nbos)
			return -EINVAL;
		a->fence = 0;
		return odsy_trace_mark(odsy, file, a->cmds, a->ndw);
	}
	if (a->ndw > ODSY_MAX_SUBMIT_DW || a->restore_ndw > ODSY_MAX_SUBMIT_DW ||
	    a->flags & ~(ODYSSEY_SUBMIT_FLAG_RESTORE | ODYSSEY_SUBMIT_FLAG_HOLD | ODYSSEY_SUBMIT_FLAG_FRAME_END) ||
	    a->nbos > 4096 || (!a->ndw && !a->restore_ndw) ||
	    a->buffers & ~0xfu)
		return -EINVAL;
	ret = odsy_lookup_drawable(file, a->draw_window, &draw);
	if (!ret)
		ret = odsy_lookup_drawable(file, a->read_window, &read);
	if (!ret)
		ret = odsy_window_wait_swap(odsy, draw, file);
	if (!ret && read != draw)
		ret = odsy_window_wait_swap(odsy, read, file);
	if (ret)
		goto out;
	/* the stream after room for the restart words: no second copy */
	cmds = odsy_copy_stream(a->cmds, a->ndw, 3);
	if (IS_ERR(cmds)) {
		ret = PTR_ERR(cmds);
		cmds = NULL;
		goto out;
	}
	ret = odsy_validate(cmds + 3, a->ndw, &clip);
	if (ret)
		goto out;
	/* the end words of a pixel transfer this batch opens (none: no end on a break) */
	if (a->close_ndw && (!(a->flags & ODYSSEY_SUBMIT_FLAG_HOLD) ||
			     a->close_ndw > ODYSSEY_MAX_CLOSE_DW)) {
		ret = -EINVAL;
		goto out;
	}
	if (a->close_ndw) {
		bool cclip;

		close = odsy_copy_stream(a->close, a->close_ndw, 0);
		if (IS_ERR(close)) {
			ret = PTR_ERR(close);
			close = NULL;
			goto out;
		}
		ret = odsy_validate(close, a->close_ndw, &cclip);
		if (ret)
			goto out;
	}

	if (a->nbos) {
		handles = kvmalloc_array(a->nbos, sizeof(u32), GFP_KERNEL);
		objs = kvcalloc(a->nbos, sizeof(*objs), GFP_KERNEL);
		ret = -ENOMEM;
		if (!handles || !objs)
			goto out;
		ret = -EFAULT;
		if (copy_from_user(handles, u64_to_user_ptr(a->bos), a->nbos * sizeof(u32)))
			goto out;
		for (nb = 0; nb < a->nbos; nb++) {
			objs[nb] = drm_gem_object_lookup(file, handles[nb]);
			ret = -ENOENT;
			if (!objs[nb])
				goto out;
		}
	}

	/*
	 * a new restore stream replaces the stored one, which is stale: kept
	 * also without a switch now, else the next switch has none to replay
	 * and the client draws with the other context's state
	 */
	copy_restore = a->restore_ndw != 0;
retry:
	if (copy_restore && !restore) {
		restore = odsy_copy_stream(a->restore, a->restore_ndw, 0);
		if (IS_ERR(restore)) {
			ret = PTR_ERR(restore);
			restore = NULL;
			goto out;
		}
		ret = odsy_validate(restore, a->restore_ndw, &clip_restore);
		if (ret)
			goto out;
	}
	mutex_lock(&of->lock);
	if (a->ctx) {
		ctx = idr_find(&of->ctx_idr, a->ctx);
		if (!ctx) {
			mutex_unlock(&of->lock);
			ret = -ENOENT;
			goto out;
		}
	}

	ret = odsy_board_lock(odsy, file);
	if (ret) {
		mutex_unlock(&of->lock);
		goto out;
	}
	odsy->trace_ctx = ctx ? ctx->id : 0;
	odsy->trace_client = file->client_id;
	ctx_switch = odsy->cur_ctx != (ctx ? ctx->id : 0);
	run_restore = ctx && (ctx_switch || a->flags & ODYSSEY_SUBMIT_FLAG_RESTORE);
	if (ctx && a->restore_ndw) {
		if (run_restore && !restore) {
			mutex_unlock(&odsy->submit_lock);
			mutex_unlock(&of->lock);
			copy_restore = true;
			goto retry;
		}
		/* a stored stream older than this one is stale */
		kvfree(ctx->restore);
		ctx->restore = restore;
		ctx->restore_ndw = restore ? a->restore_ndw : 0;
		restore = NULL;
	}
	run_restore = run_restore && ctx->restore;
	odsy_dma_retire(odsy);
	/*
	 * The restore stream resets clip and origin state (X's odsyInitDefaultHW
	 * words carry 0x10840/0x10841/0x1204b): it goes first with its own token,
	 * the select and clip push of the kernel port follow it.
	 */
	if (run_restore) {
		ret = odsy_uport_submit(odsy, ctx->restore, ctx->restore_ndw, &seq);
		if (ret)
			goto out_unlock;
		odsy->clip_dirty = true;
	}
	/* the root set's default is X's select 3 (A both eyes, logical front) */
	m = a->buffers;
	if (!draw && !m)
		m = ODYSSEY_BUF_FRONT_LEFT | ODYSSEY_BUF_FRONT_RIGHT;
	ret = odsy_select(odsy, draw, read, m, ctx_switch);
	if (ret)
		goto out_unlock;
	/* fast clear strips per visible rectangle of a DID compare clip */
	{
		u32 *split = odsy_fast_clear_clip(odsy, draw, cmds, 3, &ndw);

		if (!split) {
			ret = -ENOMEM;
			goto out_unlock;
		}
		if (split != cmds) {
			kvfree(cmds);
			cmds = split;
		}
	}
	/*
	 * odsyRestartContext last, after the select as in IRIX's switch-in:
	 * 0x10850 (id << 12) | mode, 0, mode 0xf = no interrupted primitive
	 * (batches end outside Begin/End); traced ids 0, 1, 2, 0x7f (MEM §4.2, T).
	 */
	n = 3;
	if (ctx && ctx_switch) {
		cmds[0] = CMD_RESTART;
		cmds[1] = ctx->hwid << 12 | 0xf;
		cmds[2] = 0;
		n = 0;
	}
	ret = odsy_uport_submit(odsy, cmds + n, 3 - n + ndw, &seq);
	if (ret)
		goto out_unlock;
	odsy->cur_ctx = ctx ? ctx->id : 0;
	/* clip words of the commands themselves: push again before the next */
	if (clip)
		odsy->clip_dirty = true;
	for (i = 0; i < nb; i++)
		if (odsy_is_board(objs[i]))
			to_odsy_bo(objs[i])->last_use[ODSY_PORT_USER] = seq;
	if (draw)
		draw->last_use[ODSY_PORT_USER] = seq;
	if (read)
		read->last_use[ODSY_PORT_USER] = seq;
	if (a->flags & ODYSSEY_SUBMIT_FLAG_FRAME_END)
		odsy_window_frame_end(odsy, draw, file, seq);
	a->fence = seq << 1 | ODSY_PORT_USER;
	odsy_stat(odsy, ODSY_ST_SUBMIT, 1);
	odsy_stat(odsy, ODSY_ST_SUBMIT_DW, a->ndw);
out_unlock:
	if (!ret && a->flags & ODYSSEY_SUBMIT_FLAG_HOLD) {
		odsy_hold_release(odsy, file);
		odsy->pix_hold = file;
		odsy->pix_hold_ns = ktime_get_ns();
		odsy->pix_close = close;
		odsy->pix_close_ndw = close ? a->close_ndw : 0;
		close = NULL;
	} else if (ret && !odsy_restarts(ret) && !(a->flags & ODYSSEY_SUBMIT_FLAG_HOLD) &&
		   odsy->pix_hold == file) {
		/* the closing batch did not run: the end words of the transfer */
		odsy_hold_break(odsy, "closing batch failed");
	} else if (odsy_restarts(ret) && odsy->pix_hold == file) {
		/* restarted: the hold stays for the retried batch */
	} else {
		/* a failed HOLD batch opens no transfer */
		odsy_hold_release(odsy, file);
	}
	odsy->trace_ctx = 0;
	odsy->trace_client = 0;
	mutex_unlock(&odsy->submit_lock);
	mutex_unlock(&of->lock);
out:
	/* a closing batch refused before submit_lock (its window gone) */
	if (ret && !odsy_restarts(ret) && !(a->flags & ODYSSEY_SUBMIT_FLAG_HOLD) &&
	    READ_ONCE(odsy->pix_hold) == file) {
		mutex_lock(&odsy->submit_lock);
		if (odsy->pix_hold == file)
			odsy_hold_break(odsy, "closing batch failed");
		mutex_unlock(&odsy->submit_lock);
	}
	for (i = 0; i < nb; i++)
		if (objs[i])
			drm_gem_object_put(objs[i]);
	kvfree(objs);
	kvfree(handles);
	kvfree(restore);
	kvfree(cmds);
	kvfree(close);
	if (draw)
		drm_gem_object_put(&draw->base);
	if (read)
		drm_gem_object_put(&read->base);
	return ret;
}

int odsy_ioctl_wait(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct odsy_device *odsy = to_odsy(drm);
	struct drm_odyssey_wait *a = data;
	u64 seq[ODSY_NPORTS] = { };
	int p, ret = 0;

	if (a->flags & ~ODYSSEY_WAIT_NOWAIT)
		return -EINVAL;
	if (a->handle) {
		struct drm_gem_object *obj = drm_gem_object_lookup(file, a->handle);
		struct odsy_dma_op *op;

		if (!obj)
			return -ENOENT;
		mutex_lock(&odsy->submit_lock);
		if (odsy_is_board(obj)) {
			for (p = 0; p < ODSY_NPORTS; p++)
				seq[p] = to_odsy_bo(obj)->last_use[p];
		} else {
			list_for_each_entry(op, &odsy->dma_ops, node)
				if (op->host == obj)
					seq[ODSY_PORT_KERNEL] = op->seq;
		}
		mutex_unlock(&odsy->submit_lock);
		drm_gem_object_put(obj);
	} else {
		p = a->fence & 1;
		seq[p] = a->fence >> 1;
		if (seq[p] > READ_ONCE(odsy->emitted[p]))
			return -EINVAL;
	}
	for (p = 0; p < ODSY_NPORTS && !ret; p++) {
		if (!seq[p])
			continue;
		if (a->flags & ODYSSEY_WAIT_NOWAIT)
			ret = odsy_fence_passed(odsy, p, seq[p]) ? 0 : -EBUSY;
		else
			ret = odsy_fence_wait(odsy, p, seq[p], a->timeout_ns);
	}
	if (!ret && !(a->flags & ODYSSEY_WAIT_NOWAIT)) {
		mutex_lock(&odsy->submit_lock);
		odsy_dma_retire(odsy);
		mutex_unlock(&odsy->submit_lock);
	}
	return ret;
}
