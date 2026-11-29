/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef __ASM_MACH_LOONGSON64_IOREMAP_H
#define __ASM_MACH_LOONGSON64_IOREMAP_H

#include <asm/addrspace.h>
#include <linux/types.h>

static inline phys_addr_t fixup_bigphys_addr(phys_addr_t addr, phys_addr_t size)
{
	return addr;
}

static inline void __iomem *plat_ioremap(phys_addr_t addr, unsigned long size,
					 unsigned long flags)
{
	if (addr < 0x20000000)
		return NULL;
	return (void __iomem *)PHYS_TO_XKPHYS(K_CALG_UNCACHED, addr);
}

static inline int plat_iounmap(const volatile void __iomem *addr)
{
	return 0;
}

#define _page_cachable_default	_CACHE_CACHABLE_NONCOHERENT

#endif
