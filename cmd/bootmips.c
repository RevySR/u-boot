// SPDX-License-Identifier: GPL-2.0+
/* Boot a MIPS64EL Linux zboot ELF with an external initrd. */
#include <bootm.h>
#include <command.h>
#include <cpu_func.h>
#include <elf.h>
#include <image.h>
#include <irq_func.h>
#include <lmb.h>
#include <mapmem.h>
#include <asm/io.h>
#include <asm/bootmips.h>
#include <linux/errno.h>
#include <limits.h>

static int zboot_segment(const void *buf, size_t size, Elf64_Phdr *load,
			 ulong *entry)
{
	Elf64_Ehdr header;
	bool found = false;
	unsigned int i;

	if (size < sizeof(header))
		return -ENOEXEC;
	memcpy(&header, buf, sizeof(header));
	if (memcmp(header.e_ident, ELFMAG, SELFMAG) ||
	    header.e_ident[EI_CLASS] != ELFCLASS64 ||
	    header.e_ident[EI_DATA] != ELFDATA2LSB ||
	    header.e_ident[EI_VERSION] != EV_CURRENT ||
	    header.e_machine != EM_MIPS || header.e_type != ET_EXEC ||
	    header.e_version != EV_CURRENT || header.e_ehsize != sizeof(header) ||
	    header.e_phentsize != sizeof(*load) || header.e_phoff > size ||
	    header.e_phnum > (size - header.e_phoff) / sizeof(*load))
		return -ENOEXEC;

	for (i = 0; i < header.e_phnum; i++) {
		Elf64_Phdr ph;

		memcpy(&ph, buf + header.e_phoff + i * sizeof(ph), sizeof(ph));
		if (ph.p_type != PT_LOAD)
			continue;
		if (found || !ph.p_filesz || !(ph.p_flags & PF_X) ||
		    ph.p_filesz > ph.p_memsz || ph.p_offset > size ||
		    ph.p_filesz > size - ph.p_offset || ph.p_paddr != ph.p_vaddr ||
		    ph.p_memsz > ULONG_MAX - ph.p_paddr ||
		    header.e_entry < ph.p_paddr || header.e_entry - ph.p_paddr >= ph.p_filesz)
			return -ENOEXEC;
		*load = ph;
		found = true;
	}
	*entry = header.e_entry;
	return found ? 0 : -ENOEXEC;
}

int mips_boot_elf(ulong addr, ulong size, const char *ramdisk, const char *handoff)
{
	char image_addr[sizeof(ulong) * 2 + 1];
	struct bootm_info bmi;
	Elf64_Phdr load = {};
	phys_addr_t dest;
	ulong entry, iflag;
	void *buf, *out;
	int ret;

	if (!size || size > ULONG_MAX - addr)
		return -EINVAL;
	snprintf(image_addr, sizeof(image_addr), "%lx", addr);
	buf = map_sysmem(addr, size);
	ret = zboot_segment(buf, size, &load, &entry);
	if (ret) {
		puts("Expected an executable, single-segment MIPS64EL Linux ELF\n");
		goto unmap;
	}

	bootm_init(&bmi);
	bmi.addr_img = image_addr;
	bmi.conf_ramdisk = ramdisk;
	if (!IS_ENABLED(CONFIG_TARGET_LEMOTE_A1901) || strcmp(handoff, "lefi"))
		bmi.conf_fdt = handoff;
	bmi.cmd_name = "bootmips";
	ret = bootm_run_states(&bmi, BOOTM_STATE_START);
	if (ret)
		goto unmap;
	dest = load.p_paddr;
	ret = lmb_alloc_mem(LMB_MEM_ALLOC_ADDR, 0, &dest, load.p_memsz,
			    LMB_NOOVERWRITE);
	if (ret) {
		printf("Unavailable ELF load range at %llx\n", (u64)dest);
		goto unmap;
	}
	images.os.os = IH_OS_LINUX;
	images.os.arch = IH_ARCH_MIPS64;
	images.os.type = IH_TYPE_KERNEL;
	images.os.comp = IH_COMP_NONE;
	images.os.start = addr;
	images.os.end = addr + size;
	images.os.load = dest;
	images.os.image_start = addr + load.p_offset;
	images.os.image_len = load.p_filesz;
	images.ep = entry;
	ret = bootm_find_images(addr, bmi.conf_ramdisk, bmi.conf_fdt, dest, load.p_memsz);
	if (ret)
		goto release;
	out = map_sysmem(dest, load.p_memsz);
	iflag = bootm_disable_interrupts();
	memmove(out, buf + load.p_offset, load.p_filesz);
	memset(out + load.p_filesz, 0, load.p_memsz - load.p_filesz);
	flush_cache((ulong)out, load.p_memsz);
	unmap_sysmem(out);
	printf("Starting MIPS64EL Linux ELF at %lx\n", entry);
	ret = boot_run(&bmi, "bootmips", 0);
	if (iflag)
		enable_interrupts();
release:
	lmb_free(dest, load.p_memsz, LMB_NOOVERWRITE);
unmap:
	unmap_sysmem(buf);
	return ret;
}

static int do_bootmips(struct cmd_tbl *cmdtp, int flag, int argc,
		       char *const argv[])
{
	ulong addr, size;

	if (argc != 5 || strict_strtoul(argv[1], 16, &addr) ||
	    strict_strtoul(argv[2], 16, &size) || !size || size > ULONG_MAX - addr)
		return CMD_RET_USAGE;
	return mips_boot_elf(addr, size, argv[3], argv[4]) ?
		CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

U_BOOT_CMD(bootmips, 5, 0, do_bootmips,
	   "boot a single-segment MIPS64EL Linux zboot ELF",
	   "elfaddr elfsize initrdaddr:size fdtaddr"
#ifdef CONFIG_TARGET_LEMOTE_A1901
	   "|lefi"
#endif
	   );
