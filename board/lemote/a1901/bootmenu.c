// SPDX-License-Identifier: GPL-2.0+
#include <env.h>
#include <fs.h>
#include <linux_menu.h>
#include <lmb.h>
#include <linux/errno.h>
#include <malloc.h>
#include <asm/bootmips.h>
#include "initrd.h"

int board_boot_linux_menu(const struct linux_menu_file *kernel,
			  const struct linux_menu_file *initrd,
			  const char *cmdline)
{
	phys_addr_t addr = env_get_hex("kernel_addr_r", 0);
	const char *old = env_get("bootargs");
	char ramdisk[4 * sizeof(ulong) + 2] = "-";
	ulong limit = env_get_hex("ramdisk_limit", ULONG_MAX);
	ulong rd_addr;
	char *saved;
	loff_t got;
	int ret;

	if (!addr || kernel->size <= 0 || kernel->size > ULONG_MAX - addr)
		return -EINVAL;
	saved = old ? strdup(old) : NULL;
	if (old && !saved)
		return -ENOMEM;
	ret = lmb_alloc_mem(LMB_MEM_ALLOC_ADDR, 0, &addr, kernel->size,
			    LMB_NOOVERWRITE);
	if (ret)
		goto out;
	ret = fs_set_blk_dev_with_part(kernel->desc, kernel->part);
	if (ret)
		goto release;
	ret = fs_read(kernel->path, addr, 0, kernel->size, &got);
	if (ret || got != kernel->size) {
		ret = ret ? ret : -EIO;
		goto release;
	}
	if (initrd) {
		ret = a1901_load_initrd(initrd->desc, initrd->part, initrd->path,
					initrd->size, limit, &rd_addr);
		if (ret)
			goto release;
		snprintf(ramdisk, sizeof(ramdisk), "%lx:%llx", rd_addr,
			 (unsigned long long)initrd->size);
	}
	ret = env_set("bootargs", cmdline);
	if (!ret) {
		ret = mips_boot_elf(addr, kernel->size, ramdisk, "lefi");
		env_set("bootargs", saved);
	}
	if (initrd)
		a1901_discard_initrd();
release:
	lmb_free(addr, kernel->size, LMB_NOOVERWRITE);
out:
	free(saved);
	return ret;
}
