// SPDX-License-Identifier: GPL-2.0-only

#include <asm/io.h>
#include <debug_uart.h>
#include <linux/errno.h>
#include <linux/libfdt.h>
#include <linux/sizes.h>
#include <spl.h>

#include "ddr.h"

#define CV181X_ROM_GET_BOOT_SOURCE	0x04418020UL
#define CV181X_ROM_LOAD_IMAGE		0x04418060UL
#define CV181X_ROM_BOOT_SD		0xcea0
#define CV181X_PARAM1			((void __iomem *)0x0c039000UL)
#define CV181X_PARAM1_BL2_SIZE		0xd8
#define CV181X_PARAM1_NEXT_STAGE	0xe0
#define CV181X_PARAM1_SIZE		SZ_4K
#define CV181X_BL2_LIMIT		0x37000
#define CV181X_SECTOR_SIZE		512

#define DUO256M_FIT_BUFFER		0x82000000UL
#define DUO256M_FIT_MAX_SIZE		SZ_2M

static ulong duo256m_rom_read(struct spl_load_info *load, ulong offset,
			     ulong size, void *buffer)
{
	int (*rom_read)(void *, u32, size_t, int) = (void *)CV181X_ROM_LOAD_IMAGE;

	if (offset > U32_MAX || size > U32_MAX - offset)
		return 0;

	return rom_read(buffer, offset, size, 0) ? 0 : size;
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
	u8 header[CV181X_SECTOR_SIZE] __aligned(32);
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

int spl_board_init_f(void)
{
	int ret;

	printascii("Duo 256M SPL entered SRAM\n");

	ret = duo256m_ddr_configure();
	if (ret) {
		printascii("Duo 256M DDR configuration failed\n");
		return ret;
	}

	printascii("Duo 256M DDR controller and PHY configured\n");

	/* PHY training must complete before the loader can access DRAM. */
	return -ENOSYS;
}

u32 spl_boot_device(void)
{
	u32 (*get_boot_source)(void) = (void *)CV181X_ROM_GET_BOOT_SOURCE;

	return get_boot_source() == CV181X_ROM_BOOT_SD ?
		BOOT_DEVICE_BOARD : BOOT_DEVICE_NONE;
}
