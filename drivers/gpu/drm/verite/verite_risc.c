// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * RISC control and microcode loading of the Rendition Verite driver.
 *
 * Copyright 2026 René Rebe <rene@exactco.de>
 *
 * The host controls the RISC through the Debug, StateIndex and StateData
 * registers (spec chapters 5 and 10): hold, force an instruction into the
 * decode stage and single step it.  Microcode modules are big-endian ELF
 * images loaded through the aperture; the kernel enters a module like the
 * resident monitor of the X driver would (%128 = 0 first init, %129 = the
 * context block, ra = a halt trap) and then feeds it commands through the
 * input FIFO.
 */

#include <linux/delay.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/iopoll.h>
#include <linux/unaligned.h>

#include "verite_drv.h"

static char *verite_firmware = VERITE_FIRMWARE_GL;
module_param_named(firmware, verite_firmware, charp, 0444);
MODULE_PARM_DESC(firmware, "GL microcode with the v2000gl.uc protocol (default " VERITE_FIRMWARE_GL ")");

static unsigned int verite_mem_refresh;
module_param_named(mem_refresh, verite_mem_refresh, uint, 0644);
MODULE_PARM_DESC(mem_refresh,
	"override DRAM refresh period (MemCtl 23:16) for GL, 0 = keep the boot/DDX value; a longer period (e.g. 0x33, as native mode) frees memory bandwidth for the engine under scanout");

static unsigned int verite_sclkpll;
module_param_named(sclkpll, verite_sclkpll, uint, 0644);
MODULE_PARM_DESC(sclkpll,
	"override the SClk/MClk PLL (SCLKPLL register) for GL, 0 = keep the boot/DDX clock; e.g. 0x000a4846 for mclk 100 / sclk 50 as native mode (overclock, use with care)");

#define RISC_SP		252
#define RISC_RA		254
#define RISC_FP		255
#define RISC_FLAG	37

#define INSN(op, d, s2, s1)	((u32)(op) << 24 | (d) << 16 | (s2) << 8 | (s1))
#define INSN_LI(op, d, imm)	((u32)(op) << 24 | (d) << 16 | ((imm) & 0xffff))
#define OP_ADDI		0x00
#define OP_ADD		0x10
#define OP_ANDN		0x12
#define OP_OR		0x15
#define OP_ADDIF	0x40
#define OP_ADDSL8	0x4b
#define OP_JMP		0x6c
#define OP_HALT		0x6d
#define OP_LI		0x76
#define OP_LUI		0x77
#define INSN_NOP	0

#define ICACHE_SIZE	2048
#define ICACHE_LINE	32
#define FLAG_ICACHE_OFF	0x20008		/* as the X driver flushes the I-cache */

bool verite_hw_ready(struct verite_device *vdev)
{
	return !(VERITE_RD8(VERITE_MODE) & VERITE_MODE_VGA);
}

u32 verite_aperture_swap(struct verite_device *vdev)
{
	return VERITE_RD8(VERITE_MEMENDIAN) & VERITE_MEMENDIAN_MASK;
}

/*
 * Aperture word for an engine word under the MemEndian mode the display
 * driver set; all modes are involutions.  The kernel never changes the
 * mode: the chip applies it when it processes queued aperture writes, so
 * switching it around accesses corrupts the display driver's writes.
 */
u32 verite_ap_word(u32 mode, u32 v)
{
	switch (mode) {
	case 1:
		return swab32(v);
	case 2:
		return ((v & 0x00ff00ff) << 8) | ((v >> 8) & 0x00ff00ff);
	case 3:
		return ror32(v, 16);
	default:
		return v;
	}
}

static int verite_poll8(struct verite_device *vdev, u32 reg, u8 mask, u8 val)
{
	u8 v;

	return readx_poll_timeout_atomic(ioread8, vdev->mmio + reg,
					 v, (v & mask) == val, 1, 100000);
}

static int verite_poll32(struct verite_device *vdev, u32 reg, u32 val)
{
	u32 v;

	return readx_poll_timeout_atomic(ioread32, vdev->mmio + reg,
					 v, v == val, 1, 100000);
}

int verite_risc_hold(struct verite_device *vdev)
{
	int ret;

	VERITE_WR8(VERITE_DEBUG, VERITE_RD8(VERITE_DEBUG) | VERITE_DEBUG_HOLDRISC);
	/* the hold takes effect once the pixel, triangle and fill engines idle */
	ret = verite_poll8(vdev, VERITE_STATUS, VERITE_STATUS_HELD, VERITE_STATUS_HELD);
	if (!ret)
		return 0;

	/*
	 * A RISC that does not stop must not run while its microcode is
	 * rewritten: SoftReset (FIFOs empty, the memory controller keeps its
	 * setup) and hold again.
	 */
	drm_err(&vdev->drm, "RISC hold timeout, status 0x%02x, soft reset\n",
		VERITE_RD8(VERITE_STATUS));
	VERITE_WR8(VERITE_MODE, VERITE_RD8(VERITE_MODE) & ~VERITE_MODE_DMA_EN);
	VERITE_WR8(VERITE_DEBUG, VERITE_RD8(VERITE_DEBUG) | VERITE_DEBUG_SOFTRESET |
		   VERITE_DEBUG_HOLDRISC);
	udelay(5);
	VERITE_WR8(VERITE_DEBUG, (VERITE_RD8(VERITE_DEBUG) & ~VERITE_DEBUG_SOFTRESET) |
		   VERITE_DEBUG_HOLDRISC);
	vdev->uc_running = false;
	ret = verite_poll8(vdev, VERITE_STATUS, VERITE_STATUS_HELD, VERITE_STATUS_HELD);
	if (ret)
		drm_err(&vdev->drm, "RISC not held after soft reset, status 0x%02x\n",
			VERITE_RD8(VERITE_STATUS));
	return ret;
}

void verite_risc_continue(struct verite_device *vdev)
{
	VERITE_WR8(VERITE_DEBUG, VERITE_RD8(VERITE_DEBUG) & ~VERITE_DEBUG_HOLDRISC);
}

static int verite_forcestep(struct verite_device *vdev, u32 insn)
{
	u8 dbg = VERITE_RD8(VERITE_DEBUG), si = VERITE_RD8(VERITE_STATEINDEX);
	int ret;

	VERITE_WR8(VERITE_STATEINDEX, VERITE_SI_IR);
	VERITE_WR32(VERITE_STATEDATA, insn);
	ret = verite_poll32(vdev, VERITE_STATEDATA, insn);
	if (!ret) {
		VERITE_WR8(VERITE_DEBUG, dbg | VERITE_DEBUG_HOLDRISC | VERITE_DEBUG_STEPRISC);
		ret = verite_poll8(vdev, VERITE_DEBUG,
				   VERITE_DEBUG_HOLDRISC | VERITE_DEBUG_STEPRISC,
				   VERITE_DEBUG_HOLDRISC);
	}
	VERITE_WR8(VERITE_STATEINDEX, si);
	if (ret)
		drm_err(&vdev->drm, "RISC step of %08x timed out\n", insn);
	return ret;
}

static int verite_write_rf(struct verite_device *vdev, int idx, u32 v)
{
	int special = 0, ret;

	if (idx < 64) {
		special = idx;
		idx = RISC_SP;
	}
	if (!(v & 0xff000000)) {
		ret = verite_forcestep(vdev, INSN_LI(OP_LI, idx, v));
		if (!ret && (v & 0x00ff0000))
			ret = verite_forcestep(vdev, INSN(OP_ADDIF, idx, idx, v >> 16));
	} else {
		ret = verite_forcestep(vdev, INSN_LI(OP_LUI, idx, v >> 16));
		if (!ret)
			ret = verite_forcestep(vdev, INSN(OP_ADDSL8, idx, idx, (v >> 8) & 0xff));
		if (!ret)
			ret = verite_forcestep(vdev, INSN(OP_ADDI, idx, idx, v & 0xff));
	}
	if (!ret && special) {
		ret = verite_forcestep(vdev, INSN(OP_ADD, special, 0, RISC_SP));
		/* hazard of a special register write */
		ret = ret ?: verite_forcestep(vdev, INSN_NOP);
		ret = ret ?: verite_forcestep(vdev, INSN_NOP);
		ret = ret ?: verite_forcestep(vdev, INSN_NOP);
	}
	return ret;
}

/* Every I-cache line refetched, the cache back on; the RISC stays held */
static int verite_flush_icache(struct verite_device *vdev)
{
	u32 c;
	int ret;

	ret = verite_write_rf(vdev, RISC_RA, FLAG_ICACHE_OFF);
	ret = ret ?: verite_forcestep(vdev, INSN(OP_OR, RISC_FLAG, RISC_FLAG, RISC_RA));
	ret = ret ?: verite_forcestep(vdev, INSN_NOP);
	ret = ret ?: verite_forcestep(vdev, INSN_NOP);
	ret = ret ?: verite_forcestep(vdev, INSN_NOP);
	for (c = 0; !ret && c < 2 * ICACHE_SIZE; c += ICACHE_LINE)
		ret = verite_forcestep(vdev, ((u32)OP_JMP << 24) | (c >> 2));
	ret = ret ?: verite_write_rf(vdev, RISC_RA, FLAG_ICACHE_OFF);
	ret = ret ?: verite_forcestep(vdev, INSN(OP_ANDN, RISC_FLAG, RISC_FLAG, RISC_RA));
	ret = ret ?: verite_forcestep(vdev, INSN_NOP);
	return ret;
}

/* Kernel writes of engine words into the microcode reserve */
static void verite_uc_write(struct verite_device *vdev, u32 mode, u32 addr, u32 v)
{
	iowrite32(verite_ap_word(mode, v), vdev->vram + addr);
}

static u32 verite_uc_read(struct verite_device *vdev, u32 mode, u32 addr)
{
	return verite_ap_word(mode, ioread32(vdev->vram + addr));
}

/*
 * The PT_LOAD segments of a big-endian ELF module (as the X driver
 * loader), inside the reserve above the context block.  Returns the entry
 * point or a negative error.
 */
static long verite_ucode_load(struct verite_device *vdev, const u8 *img, size_t len)
{
	const struct elf32_hdr *eh = (const void *)img;
	u32 mode = verite_aperture_swap(vdev), i, j;

	if (len < sizeof(*eh) || memcmp(eh->e_ident, ELFMAG, SELFMAG) ||
	    eh->e_ident[EI_CLASS] != ELFCLASS32 || eh->e_ident[EI_DATA] != ELFDATA2MSB)
		return -ENOEXEC;
	if (be16_to_cpu(eh->e_phentsize) != sizeof(struct elf32_phdr) ||
	    be32_to_cpu(eh->e_phoff) + (u64)be16_to_cpu(eh->e_phnum) *
	    sizeof(struct elf32_phdr) > len)
		return -ENOEXEC;

	for (i = 0; i < be16_to_cpu(eh->e_phnum); i++) {
		const struct elf32_phdr *ph = (const void *)(img + be32_to_cpu(eh->e_phoff) +
							     i * sizeof(*ph));
		u32 off = be32_to_cpu(ph->p_offset), pa = be32_to_cpu(ph->p_paddr);
		u32 fsz = be32_to_cpu(ph->p_filesz), msz = be32_to_cpu(ph->p_memsz);

		if (be32_to_cpu(ph->p_type) != PT_LOAD)
			continue;
		if (pa % 4 || fsz > msz || (u64)off + fsz > len ||
		    pa < VERITE_UC_CTX + 0x240 || (u64)pa + msz > VERITE_UCODE_RESERVE)
			return -ENOEXEC;
		for (j = 0; j < msz; j += 4)
			verite_uc_write(vdev, mode, pa + j,
					j + 4 <= fsz ? get_unaligned_be32(img + off + j) : 0);
		for (j = 0; j + 4 <= fsz; j += 4)
			if (verite_uc_read(vdev, mode, pa + j) != get_unaligned_be32(img + off + j)) {
				drm_err(&vdev->drm, "microcode verify failed at 0x%x\n", pa + j);
				return -EIO;
			}
	}
	return be32_to_cpu(eh->e_entry);
}

/*
 * Load and enter the GL module with a fresh context; on return the RISC
 * waits in the module's dispatch loop for the first command.
 */
int verite_ucode_start(struct verite_device *vdev)
{
	u32 mode = verite_aperture_swap(vdev), i;
	long entry;
	int ret;

	if (vdev->uc_running)
		return 0;
	/* V1000: v1000gl.uc speaks another protocol, not analysed yet */
	if (!vdev->has_3d || !verite_hw_ready(vdev))
		return -ENODEV;

	if (!vdev->fw) {
		ret = request_firmware(&vdev->fw, verite_firmware, vdev->drm.dev);
		if (ret) {
			drm_err(&vdev->drm, "microcode %s not found: %d\n",
				verite_firmware, ret);
			return ret;
		}
		drm_info(&vdev->drm, "microcode %s, %zu bytes\n",
			 verite_firmware, vdev->fw->size);
	}

	ret = verite_risc_hold(vdev);
	if (ret)
		return ret;
	VERITE_WR8(VERITE_MODE, VERITE_RD8(VERITE_MODE) & ~VERITE_MODE_DMA_EN);

	/* optional clock override (RISC held, engine idle): reprogram the PLL
	 * before loading the microcode so the aperture writes run at the new
	 * clock; the DDX boot clock is kept unless the user sets sclkpll
	 */
	if (verite_sclkpll) {
		VERITE_WR32(VERITE_SCLKPLL, verite_sclkpll);
		udelay(1000);			/* PLL lock */
		drm_info(&vdev->drm, "clock override: sclkpll 0x%08x\n", verite_sclkpll);
	}

	entry = verite_ucode_load(vdev, vdev->fw->data, vdev->fw->size);
	if (entry < 0) {
		drm_err(&vdev->drm, "unusable microcode image: %ld\n", entry);
		return entry;
	}
	verite_uc_write(vdev, mode, VERITE_UC_HALT, (u32)OP_HALT << 24 | 0x42);
	/* context_init/resume and the aaedge readers read the context block:
	 * power-on garbage there derails the module's command parsing
	 */
	for (i = 0; i < 0x240; i += 4)
		verite_uc_write(vdev, mode, VERITE_UC_CTX + i, 0);
	ioread32(vdev->vram);			/* flush the queued writes */

	ret = verite_flush_icache(vdev);
	ret = ret ?: verite_write_rf(vdev, 128, 0);
	ret = ret ?: verite_write_rf(vdev, 129, VERITE_UC_CTX);
	ret = ret ?: verite_write_rf(vdev, RISC_SP, VERITE_UC_STACK);
	ret = ret ?: verite_write_rf(vdev, RISC_RA, VERITE_UC_HALT);
	ret = ret ?: verite_forcestep(vdev, INSN_NOP);
	ret = ret ?: verite_forcestep(vdev, INSN_NOP);
	ret = ret ?: verite_forcestep(vdev, INSN_NOP);
	ret = ret ?: verite_forcestep(vdev, ((u32)OP_JMP << 24) | ((u32)entry >> 2));
	ret = ret ?: verite_forcestep(vdev, INSN_NOP);
	if (ret)
		return ret;

	VERITE_WR16(VERITE_INTR, VERITE_INTR_HALT | VERITE_INTR_FIFOERR);
	/* DMA pacing: request the next burst at 16 free entries (>= 3) */
	VERITE_WR8(VERITE_LOWWATERMARK, 15);

	/*
	 * DRAM refresh period (MemCtl bits 23:16, cycles = n*32+31).  The DDX
	 * programs a short period for display (~0x14) whose frequent refresh
	 * cycles steal enough memory bandwidth from the Fill/Pixel Engine to
	 * starve it under active scanout and wedge it (status 0x04).  The
	 * render-only native setup uses 0x33 and is rock stable; use the same
	 * engine-friendly period for GL.  Only the refresh field is changed;
	 * the memory type/size/speed/swizzle the DDX set is preserved.
	 */
	if (verite_mem_refresh) {
		u32 mc = VERITE_RD32(VERITE_MEMCTL);

		mc = (mc & ~0x00ff0000u) | ((verite_mem_refresh & 0xff) << 16);
		VERITE_WR32(VERITE_MEMCTL, mc);
		drm_info(&vdev->drm, "MemCtl refresh override: 0x%08x\n",
			 VERITE_RD32(VERITE_MEMCTL));
	}
	vdev->uc_entry = entry;
	verite_risc_continue(vdev);

	/* the module initialises the pixel engine, then waits for a command */
	ret = verite_poll8(vdev, VERITE_STATUS, VERITE_STATUS_INSTALL | VERITE_STATUS_HALTED,
			   VERITE_STATUS_INSTALL);
	if (ret) {
		drm_err(&vdev->drm, "microcode did not start, status 0x%02x\n",
			VERITE_RD8(VERITE_STATUS));
		return ret;
	}
	vdev->uc_running = true;
	atomic64_inc(&vdev->stats.ucode_loads);
	drm_dbg_driver(&vdev->drm, "microcode entered at 0x%lx\n", entry);

	/* display fetch was stopped by a lockup recovery to free the memory
	 * bus for the reset and this reload; restore it now
	 */
	if (vdev->crtc_blanked) {
		VERITE_WR32(VERITE_CRTCCTL, VERITE_RD32(VERITE_CRTCCTL) |
			    VERITE_CRTCCTL_VIDEOEN);
		vdev->crtc_blanked = false;
	}
	return 0;
}

/* Idle engines, the RISC held; the module is reloaded by the next start */
void verite_ucode_stop(struct verite_device *vdev)
{
	if (!vdev->uc_running)
		return;
	verite_risc_hold(vdev);
	vdev->uc_running = false;
}

void verite_ucode_fini(struct verite_device *vdev)
{
	verite_ucode_stop(vdev);
	release_firmware(vdev->fw);
	vdev->fw = NULL;
}
