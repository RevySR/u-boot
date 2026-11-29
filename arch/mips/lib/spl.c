// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2020 Stefan Roese <sr@denx.de>
 */

#include <cpu_func.h>
#include <hang.h>
#include <linux/libfdt.h>
#include <log.h>
#include <spl.h>

void __noreturn jump_to_image(struct spl_image_info *spl_image)
{
	typedef void __noreturn (*image_entry_noargs_t)(void);
	image_entry_noargs_t image_entry =
		(image_entry_noargs_t)spl_image->entry_point;

	/* Flush cache before jumping to application */
	flush_cache((unsigned long)spl_image->load_addr, spl_image->size);

	debug("image entry point: 0x%lx\n", spl_image->entry_point);
	if (IS_ENABLED(CONFIG_TARGET_LEMOTE_A1901) && spl_image_fdt_addr(spl_image))
		flush_cache((ulong)spl_image_fdt_addr(spl_image),
			    fdt_totalsize(spl_image_fdt_addr(spl_image)));
	image_entry();
}

#if IS_ENABLED(CONFIG_SPL_MIPS_LOONGSON_DTB)
void __noreturn jump_to_image_linux(struct spl_image_info *spl_image)
{
	typedef void __noreturn (*linux_entry_t)(ulong argc, ulong argv,
						 void *fdt, ulong reserved);
	linux_entry_t entry = (linux_entry_t)spl_image->entry_point;
	void *fdt = spl_image->arg;

	if (!fdt || fdt_check_header(fdt)) {
		log_err("Falcon: missing or invalid Loongson64 DTB\n");
		hang();
	}
	flush_cache(spl_image->load_addr, spl_image->size);
	flush_cache((ulong)fdt, fdt_totalsize(fdt));
	entry(0, 0, fdt, 0);
}
#endif
