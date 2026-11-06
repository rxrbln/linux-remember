# SPDX-License-Identifier: GPL-2.0
# Copyright 2026 René Rebe <rene@exactco.de>

impact-y := impact_drv.o impact_ddc.o impact_did.o impact_dma.o impact_fifo.o impact_gem.o \
	    impact_ge.o impact_irq.o impact_kms.o impact_mode.o impact_submit.o impact_vfc.o
impact-$(CONFIG_SGI_IP22) += impact_gio.o
impact-$(CONFIG_SGI_IP28) += impact_gio.o

obj-$(CONFIG_DRM_IMPACT) += impact.o
