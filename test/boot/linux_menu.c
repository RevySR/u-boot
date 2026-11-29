// SPDX-License-Identifier: GPL-2.0+
#include <bootflow.h>
#include <bootstd.h>
#include <env.h>
#include <linux_menu.h>
#include <malloc.h>
#include <test/ut.h>
#include "bootstd_common.h"

static int parse(const struct linux_menu_format *fmt, const char *config,
		 int index, struct linux_menu_entry *entry)
{
	char *copy = strdup(config);
	int ret;

	if (!copy)
		return -ENOMEM;
	memset(entry, 0, sizeof(*entry));
	ret = fmt->parse(copy, index, entry);
	free(copy);
	return ret;
}

#if CONFIG_IS_ENABLED(BOOTMETH_PMON)
static int bootmeth_pmon_menu(struct unit_test_state *uts)
{
	static const char cfg[] =
		"default 1\nshowmenu 1\n"
		"title first\nkernel /one\nargs first\n"
		"title second\nroot (usb2,0)\n"
		"kernel two\nkernel ignored\ninitrd (usb3,1)/rd\n"
		"args root=\\\r\n$volid\nargs ignored\n";
	char buf[40];
	struct linux_menu_entry e;
	const char *old = env_get("volid");
	char *saved = old ? strdup(old) : NULL;

	ut_assertok(parse(&pmon_menu_format, cfg, -1, &e));
	ut_asserteq_str("second", e.title);
	ut_asserteq_str("(usb2,0)/two", e.kernel);
	ut_asserteq_str("(usb3,1)/rd", e.initrd);
	ut_asserteq_str("root=$volid", e.args);
	ut_assertok(env_set("volid", "TESTDISC"));
	ut_assertok(pmon_menu_format.expand(e.args, buf, sizeof(buf)));
	ut_asserteq_str("root=TESTDISC", buf);
	ut_assertok(pmon_menu_format.expand("$$volid", buf, sizeof(buf)));
	ut_asserteq_str("$volid", buf);
	ut_asserteq(-E2BIG, pmon_menu_format.expand("$volid", buf, 3));
	ut_assertok(env_set("volid", NULL));
	ut_asserteq(-ENOENT, pmon_menu_format.expand(e.args, buf, sizeof(buf)));
	if (saved)
		ut_assertok(env_set("volid", saved));
	free(saved);
	ut_assertok(parse(&pmon_menu_format, cfg, 0, &e));
	ut_asserteq_str("first", e.title);
	ut_asserteq(-ENOENT, parse(&pmon_menu_format, cfg, 2, &e));
	ut_asserteq(-EINVAL, parse(&pmon_menu_format, "default -1\n", -1, &e));
	ut_asserteq(-EINVAL, parse(&pmon_menu_format, "title bad\n", -1, &e));
	return 0;
}
BOOTSTD_TEST(bootmeth_pmon_menu, UTF_DM);
#endif

#if CONFIG_IS_ENABLED(BOOTMETH_GRUB)
static int grub_defaults(struct unit_test_state *uts)
{
	static const char menu[] =
		"set default=2\nset ident=desktop\n"
		"if [ x = y ]; then\nmenuentry hidden {\nlinux /hidden\n}\nfi\n"
		"menuentry first {\nlinux /first\n}\n"
		"menuentry 'Try Desktop' --class os --id $ident {\nlinux /desktop\n}\n"
		"set ident=other\n"
		"menuentry --id=rescue 'Rescue>shell' {\nlinux /rescue\n}\n"
		"menuentry desktop {\nlinux /later\n}\n"
		"menuentry '--- Tools ---' {\nlinux /tools\n}\n"
		"menuentry -- --id {\nlinux /dash-title\n}\n";
	static const struct {
		const char *value;
		int index;
		const char *kernel;
	} cases[] = {
		{ "1", -1, "/desktop" },
		{ "02", -1, "/rescue" },
		{ "0x2", -1, "/rescue" },
		{ "1>child", -1, "/desktop" },
		{ "desktop", -1, "/desktop" },
		{ "rescue", -1, "/rescue" },
		{ "Try Desktop", -1, "/desktop" },
		{ "--- Tools ---", -1, "/tools" },
		{ "--id", -1, "/dash-title" },
		{ "Rescue>>shell", -1, "/rescue" },
		{ "unknown", -1, "/first" },
		{ "saved", -1, "/first" },
		{ "99", -1, "/first" },
		{ "99999999999999999999999", -1, "/first" },
		{ "desktop", 2, "/rescue" },
	};
	struct linux_menu_entry entry;
	char cfg[sizeof(menu) + 64];

	for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
		snprintf(cfg, sizeof(cfg), "%sset default='%s'\n", menu,
			 cases[i].value);
		ut_assertok(parse(&grub_menu_format, cfg, cases[i].index, &entry));
		ut_asserteq_str(cases[i].kernel, entry.kernel);
	}
	return 0;
}

static int bootmeth_grub_menu(struct unit_test_state *uts)
{
	static const char cfg[] =
		"set label='TEST'\nif [ \"x$grub_cpu\" = x ]; then\n"
		"if [ \"$label\" != other ]; then\n"
		"menuentry 'first title' --id a {\ninsmod gzio\n"
		"linux /kernel root=LABEL=$root console=ttyS0 console=tty0\n"
		"initrd /full\n}\nfi\n"
		"menuentry second {\nlinux /other arg='$label' 'key=a b' 'say\"hi' $unset\n}\n"
		"else\nsource /unread.cfg\nfi\nset root=$label\n";
	struct linux_menu_entry e;

	ut_assertok(parse(&grub_menu_format, cfg, -1, &e));
	ut_asserteq_str("first title", e.title);
	ut_asserteq_str("/kernel", e.kernel);
	ut_asserteq_str("/full", e.initrd);
	ut_asserteq_str("root=LABEL=TEST console=ttyS0 console=tty0", e.args);
	ut_assertok(parse(&grub_menu_format, cfg, 1, &e));
	ut_asserteq_str("/other", e.kernel);
	ut_asserteq_str("arg=$label \"key=a b\" say\\\"hi", e.args);
	ut_asserteq(-ENOENT, parse(&grub_menu_format, cfg, 2, &e));
	ut_asserteq(-EINVAL, parse(&grub_menu_format, "else\n", -1, &e));
	ut_asserteq(-EINVAL, parse(&grub_menu_format, "menuentry 'bad {\n", -1, &e));
	ut_asserteq(-EINVAL, parse(&grub_menu_format, "if [ a = a ]; then\n", -1, &e));
	ut_asserteq(-EINVAL, parse(&grub_menu_format, "menuentry a {\nlinux /k\n", -1, &e));
	ut_asserteq(-ENOTSUPP, parse(&grub_menu_format, "source /other\n", -1, &e));
	ut_assertok(grub_defaults(uts));
	return 0;
}
BOOTSTD_TEST(bootmeth_grub_menu, UTF_DM);
#endif
