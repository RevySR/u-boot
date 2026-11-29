// SPDX-License-Identifier: GPL-2.0+
/* PMON boot.cfg menus, as consumed by the Loongson PMON monitor. */
#include <blk.h>
#include <bootflow.h>
#include <bootmeth.h>
#include <dm.h>
#include <env.h>
#include <fs.h>
#include <linux_menu.h>
#include <part.h>
#include <linux/ctype.h>
#include <linux/errno.h>
#include <linux/linux_string.h>

static int pmon_path(const char *root, char *path)
{
	char joined[LINUX_MENU_PATH_LEN];

	if (!*path || !*root || *path == '(' || !strncmp(path, "/dev/", 5))
		return 0;
	if (snprintf(joined, sizeof(joined), "%s/%s", root, path) >= sizeof(joined))
		return -ENAMETOOLONG;
	strcpy(path, joined);

	return 0;
}

static int pmon_parse(char *buf, int index, struct linux_menu_entry *entry)
{
	char root[LINUX_MENU_PATH_LEN] = {};
	int current = -1, selected = 0;
	char *line, *key, *val, *comment, *dst;
	size_t cap;
	int ret;
	char *src = buf, *out = buf;

	/* PMON ReadLine() joins a continuation before interpreting comments. */
	while (*src) {
		if (*src == '\\' && (src[1] == '\n' ||
				    (src[1] == '\r' && src[2] == '\n'))) {
			src += src[1] == '\r' ? 3 : 2;
			continue;
		}
		*out++ = *src++;
	}
	*out = '\0';
	while ((line = strsep(&buf, "\n"))) {
		comment = strchr(line, '#');
		if (comment)
			*comment = '\0';
		val = strim(line);
		if (!*val)
			continue;
		key = strsep(&val, " \t");
		val = val ? skip_spaces(val) : "";
		if (!strcasecmp(key, "title")) {
			if (!*val)
				return -EINVAL;
			if (++current >= LINUX_MENU_MAX_ENTRIES)
				return -E2BIG;
			if (current != (index < 0 ? selected : index))
				continue;
			if (strlcpy(entry->title, val, sizeof(entry->title)) >=
			    sizeof(entry->title))
				return -E2BIG;
			continue;
		}
		if (current < 0) {
			if (!strcasecmp(key, "default")) {
				selected = linux_menu_index(val);
				if (selected < 0)
					return selected;
			}
			continue;
		}
		if (current != (index < 0 ? selected : index))
			continue;
		if (!strcasecmp(key, "kernel")) {
			dst = entry->kernel;
			cap = sizeof(entry->kernel);
		} else if (!strcasecmp(key, "initrd")) {
			dst = entry->initrd;
			cap = sizeof(entry->initrd);
		} else if (!strcasecmp(key, "args")) {
			dst = entry->args;
			cap = sizeof(entry->args);
		} else if (!strcasecmp(key, "root")) {
			dst = root;
			cap = sizeof(root);
		} else {
			continue;
		}
		/* PMON keeps the first nonempty value of each entry property. */
		if (!*dst && strlcpy(dst, val, cap) >= cap)
			return -E2BIG;
	}
	if (!*entry->title)
		return -ENOENT;
	if (!*entry->kernel || !*entry->args)
		return -EINVAL;
	ret = pmon_path(root, entry->kernel);
	if (ret)
		return ret;
	return pmon_path(root, entry->initrd);
}

/* cmdparser.c expands the arguments to "g" after loading the initrd. */
static int pmon_expand(const char *src, char *out, size_t size)
{
	const char *start, *value;
	char name[128];
	size_t len;

	while (*src) {
		if (size <= 1)
			return -E2BIG;
		if (*src != '$' || src[1] == '$') {
			if (*src == '$')
				src++;
			*out++ = *src++;
			size--;
			continue;
		}
		src++;
		if (*src == '{') {
			start = ++src;
			src = strchr(start, '}');
			if (!src)
				return -EINVAL;
			len = src++ - start;
		} else {
			start = src;
			while (isalnum(*src))
				src++;
			len = src - start;
		}
		if (!len || len >= sizeof(name))
			return -EINVAL;
		memcpy(name, start, len);
		name[len] = '\0';
		value = env_get(name);
		if (!value) {
			printf("pmon: undefined variable %s\n", name);
			return -ENOENT;
		}
		len = strlen(value);
		if (len >= size)
			return -E2BIG;
		memcpy(out, value, len);
		out += len;
		size -= len;
	}
	if (!size)
		return -E2BIG;
	*out = '\0';
	return 0;
}

/* PMON numbers optical drives separately from direct-access disks. */
static int scsi_disk(unsigned int num, int type, struct blk_desc **descp)
{
	struct udevice *dev;
	int ret;

	for (ret = blk_first_device(UCLASS_SCSI, &dev); !ret;
	     ret = blk_next_device(&dev)) {
		struct blk_desc *desc = dev_get_uclass_plat(dev);

		if (desc->type == type && !num--) {
			*descp = desc;
			return 0;
		}
	}
	return ret;
}

static int pmon_resolve(const char *name, struct linux_menu_file *file)
{
	const char *comma, *digits;
	struct blk_desc *desc;
	enum uclass_id id;
	unsigned int num = 0;
	int ret;

	if (*name != '(')
		return !strncmp(name, "/dev/", 5) ? -EOPNOTSUPP : 0;
	name++;
	comma = strchr(name, ',');
	if (!comma || !isdigit(comma[1]) || strncmp(comma + 2, ")/", 2))
		return -EINVAL;
	digits = name;
	while (isalpha(*digits))
		digits++;
	if (digits == comma || digits > comma)
		return -EINVAL;
	if (digits - name == 3 && !strncmp(name, "usb", 3))
		id = UCLASS_USB;
	else if (digits - name == 2 && (!strncmp(name, "cd", 2) || !strncmp(name, "wd", 2)))
		id = UCLASS_SCSI;
	else
		return -EOPNOTSUPP;
	while (digits < comma) {
		if (!isdigit(*digits))
			return -EINVAL;
		num = 10 * num + *digits++ - '0';
		if (num > 255)
			return -ERANGE;
	}
	if (id == UCLASS_USB)
		ret = blk_get_desc(id, num, &desc);
	else
		ret = scsi_disk(num, *name == 'c' ? DEV_TYPE_CDROM :
				DEV_TYPE_HARDDISK, &desc);
	if (ret)
		return ret;
	file->desc = desc;
	file->path = comma + 3;
	/* PMON's ISO path names the whole device regardless of partition. */
	file->part = comma[1] - '0' + 1;
	if (!fs_set_blk_dev_with_part(desc, 0)) {
		if (fs_get_type() == FS_TYPE_ISO9660)
			file->part = 0;
		fs_close();
	}
	return 0;
}

const struct linux_menu_format pmon_menu_format = {
	.config = "/boot/boot.cfg",
	.parse = pmon_parse,
	.expand = pmon_expand,
	.resolve = pmon_resolve,
};

static int pmon_read(struct udevice *dev, struct bootflow *bflow)
{
	return linux_menu_read(bflow, &pmon_menu_format);
}

static int pmon_bind(struct udevice *dev)
{
	struct bootmeth_uc_plat *plat = dev_get_uclass_plat(dev);

	plat->desc = "PMON boot.cfg";
	return 0;
}

static const struct bootmeth_ops pmon_ops = {
	.read_bootflow = pmon_read,
	.boot = linux_menu_boot,
	.set_property = linux_menu_set,
};

static const struct udevice_id pmon_ids[] = {
	{ .compatible = "u-boot,pmon" },
	{ }
};

U_BOOT_DRIVER(bootmeth_pmon) = {
	.name = "bootmeth_pmon",
	.id = UCLASS_BOOTMETH,
	.of_match = pmon_ids,
	.ops = &pmon_ops,
	.bind = pmon_bind,
	.plat_auto = sizeof(struct linux_menu_plat),
};
