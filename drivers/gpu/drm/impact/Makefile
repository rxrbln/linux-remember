# SPDX-License-Identifier: GPL-2.0
# Copyright 2026 René Rebe <rene@exactco.de>

impact_drm-y := impact_drv.o impact_ddc.o impact_did.o impact_dma.o impact_fifo.o impact_gem.o \
	    impact_ge.o impact_irq.o impact_kms.o impact_mtrace.o impact_watch.o impact_reset.o impact_mode.o impact_sq.o impact_submit.o impact_vfc.o impact_list.o
impact_drm-$(CONFIG_SGI_IP22) += impact_gio.o
impact_drm-$(CONFIG_SGI_IP28) += impact_gio.o

obj-$(CONFIG_DRM_IMPACT) += impact_drm.o
