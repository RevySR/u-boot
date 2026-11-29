// SPDX-License-Identifier: GPL-2.0+

#include <asm/cache.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/mipsregs.h>
#include <asm/sections.h>
#include <hang.h>
#include <image.h>
#include <init.h>
#include <linux/libfdt.h>
#include <linux/sizes.h>
#include <spl.h>
#include <time.h>

#include "ls7a.h"

#define LS7A_HPET_MMIO		CKSEG1ADDR(LS7A_HPET_BASE)
#define LS7A_HPET_PERIOD	((void __iomem *)(LS7A_HPET_MMIO + 0x04))
#define LS7A_HPET_CONFIG	((void __iomem *)(LS7A_HPET_MMIO + 0x10))
#define LS7A_HPET_COUNTER	((void __iomem *)(LS7A_HPET_MMIO + 0xf0))
#define HPET_INTERVAL_FS	20000000000000ULL
#define FS_PER_NS		1000000
#define NS_PER_SECOND		1000000000
#define A1901_FDT_SPACE		SZ_64K
#define A1901_FIT_BUFFER	0xffffffff82800000UL
#define A1901_FIT_SPACE		0x380000

DECLARE_GLOBAL_DATA_PTR;

static u32 count_hz;

static void a1901_start_stable_counter(void)
{
	void __iomem *ctl = (void __iomem *)0x900000001fe00420UL;
	u32 val;

	/* Single-chip lm-a1901 start.S:1042,1066-1074. */
	val = readl(ctl + 4);
	writel(val | BIT(15), ctl + 4);
	val = readl(ctl);
	writel(val | BIT(21), ctl);
	val = readl(ctl);
	writel(val ^ BIT(21), ctl);
}

/* Calibrate the CP0 Count register against the LS7A HPET. */
static u32 a1901_count_frequency(void)
{
	u32 period = readl(LS7A_HPET_PERIOD);
	u32 config, ticks, first, start, elapsed;
	unsigned int tries;
	u64 rate;

	if (!period || period > 100000000)
		return 0;

	ticks = HPET_INTERVAL_FS / period;
	config = readl(LS7A_HPET_CONFIG);
	writel(config | BIT(0), LS7A_HPET_CONFIG);
	first = readl(LS7A_HPET_COUNTER);
	start = read_c0_count();
	for (tries = 0; tries < 1000000; tries++) {
		elapsed = readl(LS7A_HPET_COUNTER) - first;
		if (elapsed >= ticks)
			break;
	}
	rate = (u64)(read_c0_count() - start) * NS_PER_SECOND;
	writel(config, LS7A_HPET_CONFIG);
	if (tries == 1000000)
		return 0;

	rate /= (u64)elapsed * period / FS_PER_NS;
	return rate <= U32_MAX / 2 ? rate : 0;
}

ulong get_tbclk(void)
{
	return count_hz;
}

void __noreturn a1901_spl_init(ulong trained_bytes, ulong installed_bytes)
{
	int ret;

	memset(__bss_start, 0, __bss_end - __bss_start);
	gd->ram_size = trained_bytes;
	a1901_start_stable_counter();
	mips_cache_probe();

	if (spl_init())
		hang();
	preloader_console_init();
	ret = a1901_ls7a_init(installed_bytes);
	if (ret) {
		printf("A1901 SPL: LS7A initialization failed: %d\n", ret);
		hang();
	}
	if (!IS_ENABLED(CONFIG_A1901_SPL_INHERIT_PCIE)) {
		ret = a1901_pcie_init();
		if (ret) {
			printf("A1901 SPL: bridge initialization failed: %d\n", ret);
			hang();
		}
	} else {
		a1901_config_usb((void __iomem *)(LS7A_HT1_MEM_BASE | LS7A_CONFBUS_BASE));
	}

	if (IS_ENABLED(CONFIG_SPL_OS_BOOT))
		a1901_fixup_pci_lines();
	count_hz = a1901_count_frequency();
	if (gd->ram_size <= SZ_256M) {
		puts("A1901 SPL: DDR size unavailable\n");
		hang();
	}
	if (!count_hz) {
		puts("A1901 SPL: HPET clock calibration failed\n");
		hang();
	}


	board_init_r(NULL, 0);
}

u32 spl_boot_device(void)
{
	return BOOT_DEVICE_NOR;
}

int spl_start_uboot(void)
{
	return 0;
}

void *board_spl_fit_buffer_addr(ulong fit_size, int sectors, int bl_len)
{
	if (sectors <= 0 || bl_len <= 0 ||
	    (size_t)sectors > A1901_FIT_SPACE / (size_t)bl_len)
		return NULL;
	return (void *)A1901_FIT_BUFFER;
}

void spl_perform_board_fixups(struct spl_image_info *image)
{
	/* The first 256 MiB of the high DDR window aliases the low window. */
	fdt64_t memory[4] = {
		cpu_to_fdt64(SZ_2M), cpu_to_fdt64(0x0f000000 - SZ_2M),
		cpu_to_fdt64(0x90000000), cpu_to_fdt64(gd->ram_size - SZ_256M),
	};
	void *fdt = spl_image_fdt_addr(image);
	u64 uma = a1901_uma_base();
	u64 high_end = SZ_2G + gd->ram_size;
	int err, node;

	if (!fdt || image->os != (IS_ENABLED(CONFIG_SPL_OS_BOOT) ? IH_OS_LINUX : IH_OS_U_BOOT)) {
		puts("A1901 SPL: bootable FIT with board DTB required\n");
		hang();
	}

	err = fdt_open_into(fdt, fdt, A1901_FDT_SPACE);
	if (err)
		goto fail;
	if (uma >= 0x90000000 && uma < high_end) {
		err = fdt_add_mem_rsv(fdt, uma, min_t(u64, LS7A_UMA_SIZE, high_end - uma));
		if (err)
			goto fail;
	}
	node = fdt_path_offset(fdt, "/memory");
	err = node < 0 ? node : fdt_setprop(fdt, node, "reg", memory, sizeof(memory));
	if (err)
		goto fail;
	node = fdt_path_offset(fdt, "/cpu-clock");
	err = node < 0 ? node : fdt_setprop_u32(fdt, node, "clock-frequency", count_hz * 2);
	if (err)
		goto fail;
	err = fdt_pack(fdt);
	if (!err)
		return;
fail:
	printf("A1901 SPL: cannot populate DTB: %s\n", fdt_strerror(err));
	hang();
}
