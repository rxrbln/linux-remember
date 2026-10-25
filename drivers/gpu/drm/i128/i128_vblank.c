// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Vertical blank counter and events of the Number Nine Revolution IV
 * driver, without mode setting: the display controller raises the vblank
 * interrupt on every field (INT_VCNT 0); the line is level triggered and
 * shared.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 */

#include <linux/interrupt.h>

#include <drm/drm_file.h>

#include "i128_drv.h"

struct i128_vblank_event {
	struct drm_pending_event base;
	struct drm_i128_event_vblank event;
	u64 target;
	struct list_head node;
};

/* Send the events due, drm.event_lock held */
static void i128_vblank_send(struct i128_device *idev)
{
	struct i128_vblank_event *e, *tmp;

	list_for_each_entry_safe(e, tmp, &idev->vbl_events, node) {
		if (e->target > idev->vbl_seq)
			continue;
		list_del(&e->node);
		e->event.sequence = idev->vbl_seq;
		e->event.time_ns = ktime_to_ns(idev->vbl_time);
		drm_send_event_locked(&idev->drm, &e->base);
	}
}

static irqreturn_t i128_irq_handler(int irq, void *arg)
{
	struct i128_device *idev = arg;
	irqreturn_t ret = IRQ_NONE;
	unsigned long flags;
	u32 g = I128_READ(I128_GINTP);

	/* Drawing done is not used; the X driver unmasks it for 2D */
	if (g & I128_GINTP_DD) {
		I128_WRITE(I128_D(I128_INTM), 0);
		I128_WRITE(I128_D(I128_INTP), 0);
		ret = IRQ_HANDLED;
	}
	if (g & I128_GINTP_VB) {
		/* Write zero to clear, also the unused hblank bit */
		I128_WRITE(I128_GINTP, 0);
		spin_lock_irqsave(&idev->drm.event_lock, flags);
		idev->vbl_seq++;
		idev->vbl_time = ktime_get();
		i128_vblank_send(idev);
		spin_unlock_irqrestore(&idev->drm.event_lock, flags);
		wake_up_all(&idev->vbl_queue);
		ret = IRQ_HANDLED;
	}
	return ret;
}

int i128_irq_init(struct i128_device *idev)
{
	struct pci_dev *pdev = to_pci_dev(idev->drm.dev);
	int ret;

	INIT_LIST_HEAD(&idev->vbl_events);
	init_waitqueue_head(&idev->vbl_queue);
	I128_WRITE(I128_GINTM, 0);
	if (!pdev->irq)
		return 0;

	ret = request_irq(pdev->irq, i128_irq_handler, IRQF_SHARED, DRIVER_NAME,
			  idev);
	if (ret) {
		drm_warn(&idev->drm, "no interrupt %d: %d, no vblank counter\n",
			 pdev->irq, ret);
		return 0;
	}
	idev->irq = pdev->irq;

	I128_WRITE(I128_INT_VCNT, 0);
	I128_WRITE(I128_GINTP, 0);
	I128_WRITE(I128_GINTM, I128_GINTM_VB | I128_GINTM_GM);
	return 0;
}

void i128_irq_fini(struct i128_device *idev)
{
	struct i128_vblank_event *e, *tmp;
	unsigned long flags;

	if (!idev->irq)
		return;
	I128_WRITE(I128_GINTM, 0);
	free_irq(idev->irq, idev);
	idev->irq = 0;

	spin_lock_irqsave(&idev->drm.event_lock, flags);
	list_for_each_entry_safe(e, tmp, &idev->vbl_events, node) {
		list_del(&e->node);
		drm_event_cancel_free(&idev->drm, &e->base);
	}
	spin_unlock_irqrestore(&idev->drm.event_lock, flags);
}

int i128_vblank_ioctl(struct drm_device *dev, void *data,
		      struct drm_file *file_priv)
{
	struct i128_device *idev = to_i128_device(dev);
	struct drm_i128_vblank *args = data;
	struct i128_vblank_event *e;
	unsigned long flags;
	u64 frames;
	long ret;

	if (args->pad || args->op > I128_VBLANK_EVENT)
		return -EINVAL;
	if (!idev->irq)
		return -EOPNOTSUPP;

	switch (args->op) {
	case I128_VBLANK_WAIT:
		/* The display may be off: give up a second after the frames
		 * at 20 Hz or more would have passed
		 */
		frames = args->sequence - min(args->sequence, READ_ONCE(idev->vbl_seq));
		ret = wait_event_interruptible_timeout(idev->vbl_queue,
				READ_ONCE(idev->vbl_seq) >= args->sequence,
				HZ + min_t(u64, frames, 1200) * HZ / 20);
		if (ret < 0)
			return ret;
		if (!ret)
			return -ETIMEDOUT;
		break;
	case I128_VBLANK_EVENT:
		e = kzalloc_obj(*e);
		if (!e)
			return -ENOMEM;
		e->event.base.type = I128_EVENT_VBLANK;
		e->event.base.length = sizeof(e->event);
		e->event.user_data = args->user_data;
		e->target = args->sequence;
		ret = drm_event_reserve_init(dev, file_priv, &e->base,
					     &e->event.base);
		if (ret) {
			kfree(e);
			return ret;
		}
		spin_lock_irqsave(&dev->event_lock, flags);
		list_add_tail(&e->node, &idev->vbl_events);
		i128_vblank_send(idev);
		spin_unlock_irqrestore(&dev->event_lock, flags);
		break;
	}

	spin_lock_irqsave(&dev->event_lock, flags);
	args->sequence = idev->vbl_seq;
	args->time_ns = ktime_to_ns(idev->vbl_time);
	spin_unlock_irqrestore(&dev->event_lock, flags);
	return 0;
}
