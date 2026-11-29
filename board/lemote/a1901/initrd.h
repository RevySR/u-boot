/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef __A1901_INITRD_H
#define __A1901_INITRD_H

struct blk_desc;
int a1901_load_initrd(struct blk_desc *desc, int part, const char *name,
		      loff_t bytes, ulong phys_limit, ulong *addr);
void a1901_discard_initrd(void);

#endif
