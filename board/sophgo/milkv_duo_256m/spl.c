// SPDX-License-Identifier: GPL-2.0-only

#include <asm/global_data.h>
#include <asm/io.h>
#include <debug_uart.h>
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/libfdt.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <spl.h>

#include "ddr.h"

DECLARE_GLOBAL_DATA_PTR;

#define CV181X_ROM_GET_BOOT_SOURCE	0x04418020UL
#define CV181X_ROM_LOAD_IMAGE		0x04418060UL
#define CV181X_ROM_BOOT_SD		0xcea0
#define CV181X_PARAM1			((void __iomem *)0x0c039000UL)
#define CV181X_PARAM1_BL2_SIZE		0xd8
#define CV181X_PARAM1_NEXT_STAGE	0xe0
#define CV181X_PARAM1_SIZE		SZ_4K
#define CV181X_BL2_LIMIT		0x37000
#define CV181X_SECTOR_SIZE		512

/* JTAG can stage a FIT here after SPL initializes DDR. */
#define DUO256M_RAM_FIT		0x83000000UL
#define DUO256M_FIT_BUFFER		0x82000000UL
#define DUO256M_FIT_MAX_SIZE		SZ_2M

static ulong duo256m_rom_read(struct spl_load_info *load, ulong offset,
			     ulong size, void *buffer)
{
	int (*rom_read)(void *, u32, size_t, int) = (void *)CV181X_ROM_LOAD_IMAGE;

	if (offset > U32_MAX || size > U32_MAX - offset)
		return 0;

	return rom_read(buffer, offset, size, 0) < 0 ? 0 : size;
}

void *board_spl_fit_buffer_addr(ulong size, int sectors, int block_size)
{
	if (size > DUO256M_FIT_MAX_SIZE)
		return NULL;

	return (void *)DUO256M_FIT_BUFFER;
}

static int duo256m_load_fit(struct spl_image_info *image,
			   struct spl_boot_device *bootdev)
{
	struct spl_load_info load;
	u8 header[CV181X_SECTOR_SIZE] __aligned(CV181X_SECTOR_SIZE);
	u32 offset, size;

	/* BootROM keeps the Param1 block in TPU SRAM. */
	if (readl(CV181X_PARAM1) != 0x4c425643 ||
	    readl(CV181X_PARAM1 + 4) != 0x000a3130)
		return -EINVAL;

	size = readl(CV181X_PARAM1 + CV181X_PARAM1_BL2_SIZE);
	offset = readl(CV181X_PARAM1 + CV181X_PARAM1_NEXT_STAGE);
	if (!size || size > CV181X_BL2_LIMIT ||
	    (size & (CV181X_SECTOR_SIZE - 1)) ||
	    offset != CV181X_PARAM1_SIZE + size)
		return -EINVAL;

	spl_load_init(&load, duo256m_rom_read, NULL, CV181X_SECTOR_SIZE);
	if (!duo256m_rom_read(&load, offset, sizeof(header), header))
		return -EIO;
	if (fdt_check_header(header) || fdt_totalsize(header) > DUO256M_FIT_MAX_SIZE)
		return -EINVAL;

	return spl_load_simple_fit(image, &load, offset, header);
}
SPL_LOAD_IMAGE_METHOD("CV181x BootROM SD", 0, BOOT_DEVICE_BOARD,
		      duo256m_load_fit);

static bool duo256m_ram_boot(void)
{
	return gd->arch.firmware_fdt_addr == DUO256M_RAM_FIT;
}

static ulong duo256m_ram_read(struct spl_load_info *load, ulong offset,
			     ulong size, void *buffer)
{
	if (offset > DUO256M_FIT_MAX_SIZE || size > DUO256M_FIT_MAX_SIZE - offset)
		return 0;

	memcpy(buffer, (const void *)(DUO256M_RAM_FIT + offset), size);
	return size;
}

/* JTAG can break here and write the FIT once DDR is ready. */
static int duo256m_load_ram(struct spl_image_info *image,
			   struct spl_boot_device *bootdev)
{
	const void *fit = (const void *)DUO256M_RAM_FIT;
	struct spl_load_info load;

	if (fdt_check_header(fit) || fdt_totalsize(fit) > DUO256M_FIT_MAX_SIZE)
		return -EINVAL;

	spl_load_init(&load, duo256m_ram_read, NULL, 1);
	return spl_load_simple_fit(image, &load, 0, (void *)fit);
}
SPL_LOAD_IMAGE_METHOD("JTAG RAM FIT", 0, BOOT_DEVICE_RAM, duo256m_load_ram);

void spl_perform_board_fixups(struct spl_image_info *image)
{
	void *fdt = image->fdt_addr;
	const char *source = duo256m_ram_boot() ? "ram" : "sd";
	int chosen;

	if (!fdt)
		panic("Cannot pass Duo 256M boot source without a device tree\n");

	chosen = fdt_path_offset(fdt, "/chosen");
	if (chosen < 0 || fdt_setprop_string(fdt, chosen, "u-boot,boot-source", source))
		panic("Cannot record Duo 256M boot source in the device tree\n");
}

#define SG2002_CLK_BASE		((void __iomem *)0x03002000UL)
#define SG2002_CLK_SELECT	0x020
#define SG2002_CLK_BYPASS0	0x030
#define SG2002_CLK_BYPASS1	0x034
#define SG2002_CLK_VIDEO_AXI	0x0e4
#define SG2002_CLK_VIDEO_SRC	0x0ec
#define SG2002_CLK_C906		0x130
#define SG2002_CLK_MPLL		0x908

static void duo256m_init_clocks(void)
{
	/*
	 * BootROM configures the MPLL to 1 GHz and leaves C906 in bypass.
	 * Select a 1:1 CPU divider without reprogramming the PLL or its supply.
	 */
	if (readl(SG2002_CLK_BASE + SG2002_CLK_MPLL) == 0x05508101) {
		writel(0x00010309, SG2002_CLK_BASE + SG2002_CLK_C906);
		setbits_le32(SG2002_CLK_BASE + SG2002_CLK_SELECT, BIT(23));
		clrbits_le32(SG2002_CLK_BASE + SG2002_CLK_BYPASS1, BIT(6));
	}

	/*
	 * Use the SDK's CAM1PLL parent for video AXI. Divide DISPPLL by
	 * four for the video source to stay within the SDK's normal rate.
	 */
	writel(0x00030209, SG2002_CLK_BASE + SG2002_CLK_VIDEO_AXI);
	writel(0x00040009, SG2002_CLK_BASE + SG2002_CLK_VIDEO_SRC);
	clrbits_le32(SG2002_CLK_BASE + SG2002_CLK_BYPASS0, BIT(26) | BIT(27));
}

int spl_board_init_f(void)
{
	int ret;

	printascii("Duo 256M SPL entered SRAM\n");

	ret = duo256m_ddr_configure();
	if (ret) {
		printascii("Duo 256M DDR configuration failed\n");
		return ret;
	}

	printascii("Duo 256M DDR training and memory check passed\n");
	duo256m_init_clocks();
	return 0;
}

u32 spl_boot_device(void)
{
	u32 (*get_boot_source)(void) = (void *)CV181X_ROM_GET_BOOT_SOURCE;

	if (duo256m_ram_boot())
		return BOOT_DEVICE_RAM;

	return get_boot_source() == CV181X_ROM_BOOT_SD ?
		BOOT_DEVICE_BOARD : BOOT_DEVICE_NONE;
}
