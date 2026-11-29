// SPDX-License-Identifier: GPL-2.0+
#include <blk.h>
#include <bootflow.h>
#include <bootmeth.h>
#include <dm.h>
#include <fs.h>
#include <linux_menu.h>
#include <malloc.h>
#include <linux/ctype.h>
#include <linux/errno.h>

struct linux_menu_flow {
	const struct linux_menu_format *format;
	char kernel[LINUX_MENU_PATH_LEN];
	char initrd[LINUX_MENU_PATH_LEN];
};

int linux_menu_index(const char *str)
{
	unsigned int val = 0;

	if (!*str)
		return -EINVAL;
	while (*str) {
		if (!isdigit(*str))
			return -EINVAL;
		val = val * 10 + *str++ - '0';
		if (val >= LINUX_MENU_MAX_ENTRIES)
			return -ERANGE;
	}

	return val;
}

int linux_menu_set(struct udevice *dev, const char *property, const char *value)
{
	struct linux_menu_plat *plat = dev_get_plat(dev);
	int index;

	if (strcmp(property, "entry"))
		return -ENOENT;
	if (!strcmp(value, "default")) {
		plat->selection = 0;
		return 0;
	}
	index = linux_menu_index(value);
	if (index < 0)
		return index;
	plat->selection = index + 1;

	return 0;
}

static int set_menu_entry(struct bootflow *bflow, const struct linux_menu_format *fmt,
			  const struct linux_menu_entry *entry)
{
	struct linux_menu_flow *flow;
	int ret;

	bflow->os_name = strdup(entry->title);
	if (!bflow->os_name)
		return -ENOMEM;
	ret = bootflow_cmdline_set(bflow, entry->args);
	if (ret)
		return ret;
	flow = malloc(sizeof(*flow));
	if (!flow)
		return -ENOMEM;
	flow->format = fmt;
	strcpy(flow->kernel, entry->kernel);
	strcpy(flow->initrd, entry->initrd);
	bflow->bootmeth_priv = flow;
	bflow->state = BOOTFLOWST_READY;

	return 0;
}

int linux_menu_read(struct bootflow *bflow, const struct linux_menu_format *fmt)
{
	struct linux_menu_plat *plat = dev_get_plat(bflow->method);
	struct linux_menu_entry *entry;
	struct blk_desc *desc;
	char *text;
	loff_t size;
	int ret;

	if (!bflow->blk)
		return -ENOTSUPP;
	desc = dev_get_uclass_plat(bflow->blk);
	ret = bootmeth_setup_fs(bflow, desc);
	if (ret)
		return ret;
	ret = fs_size(fmt->config, &size);
	if (ret)
		return ret;
	if (size <= 0 || size > LINUX_MENU_MAX_SIZE)
		return -EFBIG;
	bflow->state = BOOTFLOWST_FILE;
	bflow->fname = strdup(fmt->config);
	if (!bflow->fname)
		return -ENOMEM;
	ret = bootmeth_setup_fs(bflow, desc);
	if (ret)
		return ret;
	ret = fs_read_alloc(fmt->config, size, 0, (void **)&bflow->buf);
	if (ret)
		return ret;
	bflow->size = size;
	if (memchr(bflow->buf, '\0', size))
		return -EINVAL;
	/* Keep the source available to bootflow info while parsing a copy. */
	text = strdup(bflow->buf);
	if (!text)
		return -ENOMEM;
	entry = calloc(1, sizeof(*entry));
	if (!entry) {
		free(text);
		return -ENOMEM;
	}
	ret = fmt->parse(text, (int)plat->selection - 1, entry);
	if (!ret)
		ret = set_menu_entry(bflow, fmt, entry);
	free(entry);
	free(text);

	return ret;
}

static int menu_file(struct bootflow *bflow, const char *name,
		     struct linux_menu_file *file)
{
	const struct linux_menu_flow *flow = bflow->bootmeth_priv;
	int ret;

	file->desc = dev_get_uclass_plat(bflow->blk);
	file->part = bflow->part;
	file->path = name;
	if (flow->format->resolve) {
		ret = flow->format->resolve(name, file);
		if (ret)
			goto out;
	}
	ret = fs_set_blk_dev_with_part(file->desc, file->part);
	if (!ret)
		ret = fs_size(file->path, &file->size);
	if (!ret && file->size <= 0)
		ret = -ENOEXEC;
out:
	/* Only a method-wide error may disable the method during a scan. */
	if (ret == -ENOTSUPP)
		ret = -EOPNOTSUPP;
	if (ret)
		printf("%s: cannot load %s (err=%d)\n", bflow->method->name,
		       name, ret);

	return ret;
}

int linux_menu_boot(struct udevice *dev, struct bootflow *bflow)
{
	const struct linux_menu_flow *flow = bflow->bootmeth_priv;
	const char *cmdline = bflow->cmdline ?: "";
	struct linux_menu_file kernel, initrd;
	char *args = NULL;
	int ret;

	ret = menu_file(bflow, flow->kernel, &kernel);
	if (ret)
		return ret;
	if (*flow->initrd) {
		ret = menu_file(bflow, flow->initrd, &initrd);
		if (ret)
			return ret;
	}
	if (flow->format->expand) {
		args = malloc(LINUX_MENU_ARGS_LEN);
		if (!args)
			return -ENOMEM;
		ret = flow->format->expand(cmdline, args, LINUX_MENU_ARGS_LEN);
		if (ret)
			goto out;
		cmdline = args;
	}
	log_debug("Kernel command line: %s\n", cmdline);
	if (IS_ENABLED(CONFIG_HAVE_LINUX_MENU_BOOT))
		ret = board_boot_linux_menu(&kernel, *flow->initrd ? &initrd : NULL,
					    cmdline);
	else
		ret = -ENOSYS;
out:
	free(args);

	return ret;
}
