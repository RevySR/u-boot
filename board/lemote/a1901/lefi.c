// SPDX-License-Identifier: GPL-2.0+
/* Loongson64 Linux ELF handoff on Lemote A1901. */
#include <cpu_func.h>
#include <env.h>
#include <asm/addrspace.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/loongson-lefi.h>
#include <asm/mipsregs.h>
#include <dm/ofnode.h>
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <stdio.h>

#include "lefi_tables.h"
#include "ls7a.h"

DECLARE_GLOBAL_DATA_PTR;

/* The OS memory map starts at 2 MiB. Kexec uses 1 MiB and 0x108000. */
#define LEFI_BASE	CKSEG0ADDR(SZ_512K)
#define LEFI_SPACE	SZ_64K

extern const u8 a1901_lefi_restart[], a1901_lefi_poweroff[];
extern const u8 a1901_lefi_runtime_end[];

struct lefi_handoff {
	struct boot_params params;
	struct efi_memory_map_loongson memory;
	struct efi_cpuinfo_loongson cpu;
	struct system_loongson system;
	struct irq_source_routing_table irq;
	struct interface_info interface;
	struct board_devices board;
	struct loongson_special_attribute special;
	u32 argv[3];
	char arg0[6];
	char cmdline[4096];
	u8 callbacks[] __aligned(8);
};

static_assert(offsetof(struct boot_params, efi.smbios.lp) == 40);
static_assert(offsetof(struct boot_params, reset_system) == 112);
static_assert(offsetof(struct efi_memory_map_loongson, map) == 10);
static_assert(sizeof(struct mem_map) == 24);
static_assert(offsetof(struct efi_cpuinfo_loongson, nr_cpus) == 22);
static_assert(sizeof(struct lefi_handoff) < LEFI_SPACE);

static int describe_cpus(struct efi_cpuinfo_loongson *cpu)
{
	ofnode node, cpus = ofnode_path("/cpus");
	unsigned int mask = 0;
	u32 id;

	ofnode_for_each_subnode(node, cpus) {
		if (!ofnode_is_enabled(node) || !ofnode_name_eq(node, "cpu"))
			continue;
		if (ofnode_read_u32(node, "reg", &id) || id >= 4 ||
		    (mask & BIT(id)))
			return -EINVAL;
		mask |= BIT(id);
	}
	id = read_c0_ebase() & MIPS_EBASE_CPUNUM;
	if (id >= 4 || !(mask & BIT(id)) || !gd->cpu_clk)
		return -EINVAL;
	cpu->vers = 2;
	cpu->processor_id = read_c0_prid();
	cpu->cputype = Loongson_3A;
	cpu->total_node = 1;
	cpu->cpu_startup_core_id = id;
	cpu->nr_cpus = fls(mask);
	cpu->reserved_cores_mask = (u16)~mask;
	cpu->cpu_clock_freq = gd->cpu_clk;
	strlcpy(cpu->cpuname, "Loongson-3A R4 (Loongson-3A4000)",
		sizeof(cpu->cpuname));
	return 0;
}

static void add_range(struct efi_memory_map_loongson *mem, u32 type,
		      u64 start, u64 end)
{
	struct mem_map *entry;

	if (start >= end)
		return;
	entry = &mem->map[mem->nr_map++];
	entry->mem_type = type;
	entry->mem_start = start;
	entry->mem_size = (end - start) >> 20;
}

static int describe_memory(struct efi_memory_map_loongson *mem)
{
	u64 low = virt_to_phys((void *)(ulong)gd->dram[0].start);
	u64 high = virt_to_phys((void *)(ulong)gd->dram[1].start);
	u64 end = high + (gd->ram_size - gd->dram[0].size);
	u64 uma = a1901_uma_base();

	if (low != SZ_2M || high != 0x90000000 || end <= high + SZ_2M)
		return -EINVAL;
	mem->mem_freq = 400000000;
	add_range(mem, SYSTEM_RAM_LOW, low, low + gd->dram[0].size);
	/* Describe the same backing range that HT receive window 1 decodes. */
	if (uma < high || uma >= end) {
		add_range(mem, SYSTEM_RAM_HIGH, high + SZ_2M, end);
	} else {
		u64 size = min_t(u64, end - uma, LS7A_UMA_SIZE);

		add_range(mem, SYSTEM_RAM_HIGH, high + SZ_2M, uma);
		add_range(mem, VUMA_VIDEO_RAM, SZ_512M, SZ_512M + size);
		add_range(mem, UMA_VIDEO_RAM, uma, uma + size);
		add_range(mem, SYSTEM_RAM_HIGH, uma + size, end);
	}
	return 0;
}

static int set_cmdline(struct lefi_handoff *h, ulong start, ulong end)
{
	const char *cmdline = env_get("bootargs");
	int n;

	if (end < start)
		return -EINVAL;
	if (!cmdline)
		cmdline = "";
	if (end > start)
		n = snprintf(h->cmdline, sizeof(h->cmdline),
			     "%s rd_start=0x%lx rd_size=0x%lx",
			     cmdline, start, end - start);
	else
		n = snprintf(h->cmdline, sizeof(h->cmdline), "%s", cmdline);
	if (n < 0 || n >= sizeof(h->cmdline))
		return -ENOSPC;
	/* Linux sign-extends individual 32-bit argv pointers to CKSEG0. */
	strcpy(h->arg0, "linux");
	h->argv[0] = (u32)(ulong)h->arg0;
	h->argv[1] = (u32)(ulong)h->cmdline;
	return 0;
}

static int describe_uart(struct system_loongson *system)
{
	ofnode node = ofnode_path("serial0");
	struct uart_device *uart = &system->uarts[0];
	struct resource regs;
	u32 frequency;

	if (!ofnode_valid(node) || ofnode_read_resource(node, 0, &regs) ||
	    ofnode_read_u32(node, "clock-frequency", &frequency))
		return -EINVAL;
	system->nr_uarts = 1;
	uart->iotype = 2; /* UPIO_MEM */
	uart->uart_base = regs.start;
	uart->uartclk = frequency;
	uart->int_offset = 2;
	return 0;
}

int a1901_prepare_lefi(ulong rd_start, ulong rd_end,
		       struct loongson_lefi_args *args)
{
	struct lefi_handoff *h = (void *)LEFI_BASE;
	struct loongson_params *lp = &h->params.efi.smbios.lp;
	size_t runtime_size = a1901_lefi_runtime_end - a1901_lefi_restart;
	int ret;

	if (runtime_size > LEFI_SPACE - offsetof(struct lefi_handoff, callbacks))
		return -ENOSPC;
	memset(h, 0, sizeof(*h));
	ret = describe_cpus(&h->cpu);
	if (ret)
		return ret;
	ret = describe_memory(&h->memory);
	if (ret)
		return ret;
	ret = describe_uart(&h->system);
	if (ret)
		return ret;
	ret = set_cmdline(h, rd_start, rd_end);
	if (ret)
		return ret;

	lp->memory_offset = (ulong)&h->memory - (ulong)lp;
	lp->cpu_offset = (ulong)&h->cpu - (ulong)lp;
	lp->system_offset = (ulong)&h->system - (ulong)lp;
	lp->irq_offset = (ulong)&h->irq - (ulong)lp;
	lp->interface_offset = (ulong)&h->interface - (ulong)lp;
	lp->special_offset = (ulong)&h->special - (ulong)lp;
	lp->boarddev_table_offset = (ulong)&h->board - (ulong)lp;
	h->params.efi.smbios.vers = 1;

	h->irq.ht_int_bit = BIT(24);
	h->irq.ht_enable = 0xd17b;
	h->irq.pci_mem_start_addr = 0x40000000;
	h->irq.pci_mem_end_addr = 0x7fffffff;
	h->irq.pci_io_start_addr = 0x00000efdfc000000ULL;
	h->irq.dma_mask_bits = 64;
	h->interface.vers = 2;
	h->interface.size = SZ_8M / SZ_1K;
	h->interface.flag = 1;
	strcpy(h->board.name, "Lemote-A1901");
	strcpy(h->interface.description, "U-Boot-A1901");

	memcpy(h->callbacks, a1901_lefi_restart, runtime_size);
	h->params.reset_system.ResetCold = (ulong)h->callbacks;
	h->params.reset_system.ResetWarm = (ulong)h->callbacks;
	h->params.reset_system.Shutdown = (ulong)h->callbacks +
		(a1901_lefi_poweroff - a1901_lefi_restart);
	flush_cache((ulong)h, offsetof(struct lefi_handoff, callbacks) + runtime_size);
	args->argc = 2;
	args->argv = (ulong)h->argv;
	args->params = (ulong)&h->params;
	printf("LEFI: %u CPUs, %u MHz, %u memory ranges\n",
	       h->cpu.nr_cpus, h->cpu.cpu_clock_freq / 1000000, h->memory.nr_map);
	return 0;
}
