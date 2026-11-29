/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef __MIPS_LOONGSON_LEFI_H
#define __MIPS_LOONGSON_LEFI_H

struct loongson_lefi_args {
	unsigned long argc;
	unsigned long argv;
	unsigned long params;
};

int a1901_prepare_lefi(unsigned long rd_start, unsigned long rd_end,
		       struct loongson_lefi_args *args);
#endif
