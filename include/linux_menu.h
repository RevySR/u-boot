/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef __LINUX_MENU_H
#define __LINUX_MENU_H

#include <linux/types.h>

struct blk_desc;
struct bootflow;
struct udevice;

#define LINUX_MENU_MAX_SIZE	(64 * 1024)
#define LINUX_MENU_MAX_ENTRIES	64
#define LINUX_MENU_PATH_LEN	256
#define LINUX_MENU_ARGS_LEN	2048

struct linux_menu_entry {
	char title[128];
	char kernel[LINUX_MENU_PATH_LEN];
	char initrd[LINUX_MENU_PATH_LEN];
	char args[LINUX_MENU_ARGS_LEN];
};

struct linux_menu_file {
	struct blk_desc *desc;
	int part;
	const char *path;
	loff_t size;
};

struct linux_menu_format {
	const char *config;
	/* Parse a writable, NUL-terminated file. A negative index means default. */
	int (*parse)(char *buf, int index, struct linux_menu_entry *entry);
	/* Optional device notation and late command-line expansion. */
	int (*resolve)(const char *name, struct linux_menu_file *file);
	int (*expand)(const char *args, char *buf, size_t size);
};

struct linux_menu_plat {
	/* Zero selects the file's default, otherwise the entry index plus one. */
	uint selection;
};

int linux_menu_index(const char *str);
int linux_menu_read(struct bootflow *bflow, const struct linux_menu_format *fmt);
int linux_menu_set(struct udevice *dev, const char *property, const char *value);
int linux_menu_boot(struct udevice *dev, struct bootflow *bflow);

/* The board loads these checked files and selects the kernel handoff ABI. */
int board_boot_linux_menu(const struct linux_menu_file *kernel,
			  const struct linux_menu_file *initrd,
			  const char *cmdline);

extern const struct linux_menu_format pmon_menu_format;
extern const struct linux_menu_format grub_menu_format;

#endif
