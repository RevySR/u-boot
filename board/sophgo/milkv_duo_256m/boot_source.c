// SPDX-License-Identifier: GPL-2.0-only

#include <asm/global_data.h>
#include <env.h>
#include <linux/libfdt.h>
#include <linux/string.h>

DECLARE_GLOBAL_DATA_PTR;

int board_late_init(void)
{
	const void *fdt = gd->fdt_blob;
	int chosen = fdt_path_offset(fdt, "/chosen");
	const char *source;
	int length;

	if (chosen < 0)
		return 0;

	source = fdt_getprop(fdt, chosen, "u-boot,boot-source", &length);
	if (source && length == sizeof("ram") && !memcmp(source, "ram", length)) {
		env_set("boot_source", "ram");
		/* Leave the console ready for a payload staged in DRAM. */
		env_set("boot_targets", "");
		env_set("bootdelay", "-1");
	} else if (source && length == sizeof("sd") &&
		   !memcmp(source, "sd", length)) {
		env_set("boot_source", "sd");
		env_set("boot_targets", "mmc0");
	}
	return 0;
}
