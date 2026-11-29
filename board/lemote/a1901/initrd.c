// SPDX-License-Identifier: GPL-2.0+
/* Load MIPS64 Linux initrds outside the CKSEG0 kernel/decompressor window. */
#include <blk.h>
#include <command.h>
#include <part.h>
#include "initrd.h"
#include <cpu_func.h>
#include <env.h>
#include <fs.h>
#include <lmb.h>
#include <malloc.h>
#include <mapmem.h>
#include <memalign.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <linux/errno.h>
#include <linux/sizes.h>

DECLARE_GLOBAL_DATA_PTR;

static phys_addr_t rd_base;
static phys_size_t rd_len;

void a1901_discard_initrd(void)
{
	if (rd_len) {
		lmb_free(rd_base, rd_len, LMB_NONE);
		rd_len = 0;
	}
	env_set("ramdisk_addr_r", NULL);
	env_set("ramdisk_size", NULL);
}

/* The bounce buffer is in the low bank used by U-Boot's allocator. */
static int read_initrd(struct blk_desc *desc, int part, const char *file,
		       ulong addr, loff_t bytes)
{
	bool bounce = virt_to_phys((void *)addr) + bytes > (1ULL << 32);
	void *buf = NULL;
	loff_t off = 0;
	int ret = 0;

	if (bounce) {
		buf = memalign(ARCH_DMA_MINALIGN, SZ_1M);
		if (!buf)
			return -ENOMEM;
	}
	while (off < bytes) {
		loff_t want = bounce ? min_t(loff_t, SZ_1M, bytes - off) : bytes;
		loff_t got;
		ulong dst = bounce ? map_to_sysmem(buf) : addr;

		ret = fs_set_blk_dev_with_part(desc, part);
		if (ret)
			break;
		ret = fs_read(file, dst, off, want, &got);
		if (ret || got != want) {
			ret = ret ? ret : -EIO;
			break;
		}
		if (bounce)
			memcpy((void *)(addr + off), buf, want);
		off += want;
	}
	free(buf);
	return ret;
}

int a1901_load_initrd(struct blk_desc *desc, int part, const char *name,
		      loff_t bytes, ulong phys_limit, ulong *addr)
{
	phys_addr_t first, limit, dest;
	int ret;

	/* SPL has removed the low-bank alias from /memory/reg. */
	first = virt_to_phys((void *)(ulong)gd->dram[1].start);
	if (!gd->dram[1].size || gd->dram[1].size > U64_MAX - first)
		return -ENOMEM;
	limit = first + gd->dram[1].size;
	limit = min_t(phys_addr_t, limit, phys_limit);
	if (limit <= first || (u64)bytes > limit - first) {
		puts("Initrd does not fit the permitted high RAM window\n");
		return -ENOMEM;
	}

	a1901_discard_initrd();
	dest = gd->dram[1].start + (limit - first);
	ret = lmb_alloc_mem(LMB_MEM_ALLOC_MAX, SZ_64K, &dest, bytes, LMB_NONE);
	if (ret || dest < gd->dram[1].start) {
		if (!ret)
			lmb_free(dest, bytes, LMB_NONE);
		puts("No contiguous high RAM range for initrd\n");
		return -ENOMEM;
	}
	rd_base = dest;
	rd_len = bytes;
	ret = read_initrd(desc, part, name, (ulong)dest, bytes);
	if (ret) {
		a1901_discard_initrd();
		printf("Initrd read failed (%d)\n", ret);
		return ret;
	}
	flush_cache((ulong)dest, bytes);
	if (env_set_hex("ramdisk_addr_r", dest) || env_set_hex("ramdisk_size", bytes)) {
		a1901_discard_initrd();
		return -ENOMEM;
	}
	printf("Initrd: %llu bytes at physical [%llx, %llx)\n", (u64)bytes,
	       (u64)virt_to_phys((void *)(ulong)dest),
	       (u64)virt_to_phys((void *)(ulong)dest) + bytes);
	*addr = dest;
	return 0;
}

static int do_loadinitrd(struct cmd_tbl *cmdtp, int flag, int argc,
			 char *const argv[])
{
	struct disk_partition info;
	struct blk_desc *desc;
	ulong addr, limit = ULONG_MAX;
	loff_t bytes;
	int part;

	if ((argc != 4 && argc != 5) ||
	    (argc == 5 && strict_strtoul(argv[4], 16, &limit)))
		return CMD_RET_USAGE;
	part = part_get_info_by_dev_and_name_or_num(argv[1], argv[2], &desc,
						   &info, 1);
	if (part < 0 || fs_set_blk_dev_with_part(desc, part) ||
	    fs_size(argv[3], &bytes) || bytes <= 0) {
		printf("Cannot determine initrd size for %s\n", argv[3]);
		return CMD_RET_FAILURE;
	}

	return a1901_load_initrd(desc, part, argv[3], bytes, limit, &addr) ?
		CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(loadinitrd, 5, 0, do_loadinitrd,
	   "allocate high RAM and load a Linux initrd",
	   "interface dev[:part] file [exclusive-physical-limit]\n"
	   "    - set ramdisk_addr_r and ramdisk_size for bootm or bootmips");
