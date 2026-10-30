/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * 3Dlabs Wildcat II (Intergraph "Wildcat Pro" architecture) hardware layer:
 * board configuration, clocks and memory controller bring-up.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * Kept free of DRM so that the same code builds in a host test
 * (tools/wildcat2/init-test.c) and is compared against the register traces
 * of the vendor miniport (docs/wildcat2/MINIPORT-NOTES.md).
 */
#ifndef WILDCAT2_HW_H
#define WILDCAT2_HW_H

#ifdef __KERNEL__
#include <linux/math64.h>
#include <linux/types.h>
#else
#include <stdint.h>
#include <stdbool.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int32_t s32;
typedef int64_t s64;
typedef uint64_t u64;
static inline u64 div_u64(u64 a, u32 b) { return a / b; }
#endif

/* BAR1 register offsets */
#define WC2_FIFO		0x1000	/* 1 KiB command FIFO window */
#define WC2_INTR		0x3000	/* interrupt status (low) and enables (high) */
#define WC2_BUSCTL		0x3004
#define WC2_SDRAM_MODE		0x3008	/* memory mode word, bit 24 go, bit 25 done */
#define WC2_CTL300C		0x300c
#define WC2_CTL3010		0x3010
#define WC2_FIFO_STATUS		0x3014	/* 9:0 free (0x100 empty), 15 idle, 31:16 read-back words */
#define WC2_FIFO_READBACK	0x3018	/* byte count of a read-back */
/* bus-master DMA (MINIPORT-NOTES "DMA") */
#define WC2_DMA_CTL		0x3040	/* 3: engine on; bit 2 busy (inf) */
#define WC2_DMA_CTL_BUSY	(1u << 2)
#define WC2_DMA_CURRENT		0x3044	/* descriptor of the buffer taken last */
#define WC2_DMA_START		0x3048	/* descriptor bus address; reads 0 once taken */
#define WC2_DMA_DEST_FIFO	0x6000	/* descriptor +0x18: the command stream */
#define WC2_DMA_COUNT_FLAGS	0	/* descriptor +0x08 bits 25..31 (pending RE) */
#define WC2_CTL301C		0x301c
#define WC2_CLKCTL		0x3020
#define WC2_CTL302C		0x302c
#define WC2_DMA_CTRL		0x3040	/* 3 = go, bit 2 busy */
#define WC2_DMA_DONE		0x3044	/* bus address of the current descriptor */
#define WC2_DMA_ADDR		0x3048	/* descriptor bus address, 0 when taken */
#define WC2_CTL3068		0x3068
#define WC2_CTL306C		0x306c
#define WC2_RESET		0x3184
#define WC2_CTL3188		0x3188
#define WC2_SER_GO		0x3190	/* external synthesizer: bit 0 busy, bit 1 error */
#define WC2_SER_CLK		0x3194	/* serial clock chip strobes */
#define WC2_CTL3198		0x3198
#define WC2_CTL31A0		0x31a0
#define WC2_SER_B0		0x31a4
#define WC2_SER_B1		0x31a8
#define WC2_SER_B2		0x31ac
#define WC2_DDC0		0x31b0
#define WC2_DDC1		0x31b4
#define WC2_CTL31BC		0x31bc
#define WC2_SENSE		0x31c0
#define WC2_CTL31C8		0x31c8
#define WC2_CTL31D0		0x31d0
#define WC2_CTL31D8		0x31d8
#define WC2_CFGBLK		0x32a0	/* 80 byte board configuration block */
#define WC2_CFGBLK_SIZE		0x50
#define WC2_PLL_FB		0x40a0
#define WC2_PLL_CORE		0x40b0
#define WC2_STATUS4010		0x4010	/* + 0x100 per unit pair, bit 2 ready */
#define WC2_CTL4040		0x4040
#define WC2_CTL40C0		0x40c0
#define WC2_PLL_TEX		0x44a0
#define WC2_PLL_CORE1		0x44b0
#define WC2_CTL6010		0x6010
#define WC2_CTL6040		0x6040
#define WC2_CTL6050		0x6050
#define WC2_CTL6060		0x6060
#define WC2_CTL6070		0x6070
#define WC2_CTL6080		0x6080
#define WC2_CTL6090		0x6090
#define WC2_PLL_BUS		0x60a0
#define WC2_CTL60C0		0x60c0
#define WC2_UNIT_SEL		0x8040	/* 0x010f0000 | 0x101 << unit, 0x010f01ff all */
#define WC2_UNIT_STATUS		0x8044	/* bit 2 ready */
#define WC2_UNIT_CFG		0x8058
#define WC2_CTL8098		0x8098
#define WC2_SETTLE		0x80cc	/* read for dummy writes after a unit change */
#define WC2_CTL80D8		0x80d8
#define WC2_CTL80E8		0x80e8
#define WC2_CTL80F4		0x80f4
#define WC2_CTL8140		0x8140
#define WC2_UNIT_ALL		0x010f01ff
#define WC2_UNIT(n)		(0x010f0000 | (0x101 << (n)))

/* FIFO opcodes of the bring-up (MINIPORT-NOTES.md) */
#define WC2_OP_MEMSEQ		0x5a000000	/* | 1: end */
#define WC2_OP_UNITS		0x54ff0000	/* | 0x101 << unit, 0x1ff all */
#define WC2_OP_MEMWR		0x55000000
#define WC2_OP_MEMRD		0x56000000
#define WC2_OP_MEMFILL		0x58000000
#define WC2_OP_MEMCHK		0x59000000

/* device classes, as the W2K 05.05 miniport keeps them (devext +0x1b8) */
enum wc2_class {
	WC2_CLASS_PRO = 1,	/* 1091:07a0 Wildcat 4000 series */
	WC2_CLASS_II = 2,	/* 3d3d:07a1 Wildcat II / III */
	WC2_CLASS_BOBCAT = 3,	/* 3d3d:07a2 Wildcat II "Bobcat", Sun XVR-500 */
};

/* Board configuration, decoded from the BAR1+0x32a0 block (0x18198). */
struct wc2_cfg {
	u8 blk[WC2_CFGBLK_SIZE];
	u32 units_x, units_y, units;	/* +0x1d8, +0x1e0, +0x1dc */
	u32 heads;			/* +0x1e4: 1, 2, 4 or 8 */
	u32 family;			/* +0x188: byte 0x21 >> 3 */
	u32 features;			/* +0x16c */
	u32 memfill;			/* +0x19c: byte 0x30 << 24 */
	u32 memsize;			/* +0x28c: bytes */
	bool i2c_synth;			/* +0x1f4: byte 0x1a bit 7 */
	bool tex_clock;			/* +0x200: byte 0x19 bit 4 */
	bool ser_synth_off;		/* +0x289: byte 0x1a bit 6 */
	bool ctl3198;			/* +0x288: byte 0x19 bit 5 clear */
	bool core1_alt;			/* +0x210: byte 0x1b bit 0 */
	bool cfg_28a;			/* +0x28a: byte 0x1b bit 1 */
	u32 tclk_tune, tclk_range, tclk_mult, busctl;	/* +0x268 .. +0x274 */
	u32 tbus_pll, tbus_delay, cbus_delay, xclk_pll, xclk_delay;
	u32 cbus_pll, cbus_tdelay, tex_pll, tex_delay, fb_pll, fb_delay;
	u32 f_ser, f_bus, f_core, f_fb, f_tex, f_cougar, f_cougar1;	/* MHz 16.16 */
	u32 pll_fb, pll_tex, pll_bus, pll_core, pll_core1;	/* PLL words */
	u32 r8098, r80e8, r80d8;	/* +0x278, +0x27c, +0x284 */
};

struct wc2_hw;

struct wc2_hw_ops {
	u32 (*rd)(struct wc2_hw *hw, u32 off);
	void (*wr)(struct wc2_hw *hw, u32 off, u32 val);
	u8 (*rd8)(struct wc2_hw *hw, u32 off);
	void (*udelay)(struct wc2_hw *hw, unsigned int us);
	void (*cfg_wr)(struct wc2_hw *hw, int where, u32 val);	/* PCI config dword */
	void (*log)(struct wc2_hw *hw, const char *msg, u32 a, u32 b);
};

/* resumable search state of the serial clock chip (miniport 0x19894..0x198a8) */
struct wc2_sersearch {
	s32 tol, post, c, b, a, m;
};

struct wc2_hw {
	const struct wc2_hw_ops *ops;
	void *priv;
	enum wc2_class cls;
	bool is_5110;			/* XP type 6 / W2K type 5: serial clock chip */
	bool pci_lite;			/* XP type 5 / W2K type 3 */
	bool fb96;			/* 96 planes per pixel (DISPLAY-NOTES 7), else 128 */
	struct wc2_cfg cfg;
	struct wc2_sersearch ser;
};

/* a display mode in pixels and lines, progressive */
struct wc2_mode {
	u32 hdisplay, hsync_start, hsync_end, htotal;
	u32 vdisplay, vsync_start, vsync_end, vtotal;
	u32 clock;			/* kHz */
	bool hsync_pos, vsync_pos;
};

/* frame buffer layout: front at base, then back, depth/stencil (32 bit) and auxiliary buffers */
struct wc2_layout {
	u32 base;			/* bus address of the front buffer */
	u32 width, height, cpp;		/* cpp 4 or 2 */
	u32 pitch;			/* pixels, power of two */
	u32 back, depth, aux;		/* bus addresses */
	u32 size;			/* bytes of all four buffers */
	u32 accum;			/* tile heap location word of the accumulation buffer, 0: none */
};

#define WC2_LUT_INDEX		0x80bc
#define WC2_LUT_DATA		0x80c0
#define WC2_DISP_WH		0x8070
#define WC2_DISP_CFG		0x8074
#define WC2_DISP_FRONT		0x8078
#define WC2_DISP_SYNC		0x80ec

/* kHz to MHz 16.16 */
static inline u32 wc2_khz_to_mhz16(u32 khz)
{
	return (u32)div_u64((u64)khz << 16, 1000);
}

int wc2_cfg_decode(struct wc2_hw *hw);
u32 wc2_units_per_head(struct wc2_hw *hw);
int wc2_display_mode(struct wc2_hw *hw, const struct wc2_mode *m);
void wc2_display_layout(struct wc2_hw *hw, struct wc2_layout *l);
u32 wc2_heap_accum(const struct wc2_hw *hw, u32 w, u32 h);

/* screen tile width per unit: 40 pixels with 96 planes, 32 with 128 */
static inline u32 wc2_tile_px(const struct wc2_hw *hw)
{
	return hw->fb96 ? 40 : 32;
}
void wc2_display_lut(struct wc2_hw *hw, const u16 *r, const u16 *g, const u16 *b);
bool wc2_hw_running(struct wc2_hw *hw);
u32 wc2_pll_word(u32 freq);
u32 wc2_pclk_word(u32 freq);
bool wc2_pclk_ok(struct wc2_hw *hw, u32 freq);
int wc2_hw_init(struct wc2_hw *hw);
bool wc2_fifo_wait_empty(struct wc2_hw *hw);
void wc2_unit_select(struct wc2_hw *hw, u32 sel);

#endif
