// SPDX-License-Identifier: GPL-2.0+
/* Read the declarative subset of GRUB menus intended for non-GRUB loaders. */
#include <bootflow.h>
#include <bootmeth.h>
#include <dm.h>
#include <hexdump.h>
#include <linux_menu.h>
#include <malloc.h>
#include <linux/ctype.h>
#include <linux/errno.h>
#include <linux/linux_string.h>

#define GRUB_MAX_VARS	32
#define GRUB_MAX_DEPTH	12
#define GRUB_WORD_LEN	512

struct grub_var {
	char name[48];
	char value[GRUB_WORD_LEN];
};

struct grub_condition {
	bool active;
	bool parent;
	bool seen_else;
};

struct grub_menu_item {
	char *title;
	char *id;
	char *body;
	char *end;
};

struct grub_parser {
	struct grub_var vars[GRUB_MAX_VARS];
	struct grub_menu_item items[LINUX_MENU_MAX_ENTRIES];
	struct grub_condition cond[GRUB_MAX_DEPTH];
	unsigned int nvars, depth, count;
	bool in_entry;
	struct linux_menu_entry *entry;
};

static const char *var_value(struct grub_parser *p, const char *name, size_t len)
{
	for (uint i = 0; i < p->nvars; i++)
		if (strlen(p->vars[i].name) == len &&
		    !memcmp(p->vars[i].name, name, len))
			return p->vars[i].value;
	return NULL;
}

static int set_var(struct grub_parser *p, char *assignment)
{
	char *value = strchr(assignment, '=');
	struct grub_var *v;
	uint i;

	if (!value || value == assignment)
		return -EINVAL;
	*value++ = '\0';
	if (!isalpha(*assignment) && *assignment != '_')
		return -EINVAL;
	for (const char *s = assignment; *s; s++)
		if (!isalnum(*s) && *s != '_')
			return -EINVAL;
	for (i = 0; i < p->nvars; i++)
		if (!strcmp(p->vars[i].name, assignment))
			break;
	if (i == GRUB_MAX_VARS)
		return -E2BIG;
	v = &p->vars[i];
	if (strlcpy(v->name, assignment, sizeof(v->name)) >= sizeof(v->name) ||
	    strlcpy(v->value, value, sizeof(v->value)) >= sizeof(v->value))
		return -E2BIG;
	if (i == p->nvars)
		p->nvars++;
	return 0;
}

/* Return one word, zero at end of line, or a negative errno. */
static int next_word(struct grub_parser *p, char **line, char *word, size_t cap)
{
	char *s;
	char quote = 0;
	bool quoted;
	size_t n;

again:
	s = skip_spaces(*line);
	n = 0;
	quoted = false;
	word[0] = '\0';
	if (!*s || *s == '#') {
		*line = s + strlen(s);
		return 0;
	}
	if (*s == ';') {
		word[0] = *s++;
		word[1] = '\0';
		*line = s;
		return 1;
	}
	while (*s && (quote || (!isspace(*s) && *s != ';'))) {
		char c = *s++;

		if (c == quote) {
			quote = 0;
			continue;
		}
		if (!quote && (c == '"' || c == '\'')) {
			quote = c;
			quoted = true;
			continue;
		}
		if (c == '$' && quote != '\'') {
			bool braced = *s == '{';
			const char *start, *value;
			size_t len;

			if (braced)
				s++;
			start = s;
			while (isalnum(*s) || *s == '_')
				s++;
			if (s == start || (braced && *s != '}'))
				return -EINVAL;
			value = var_value(p, start, s - start) ?: "";
			/* This reader does not perform unquoted field splitting. */
			if (!quote && strpbrk(value, " \t"))
				return -EOPNOTSUPP;
			if (braced)
				s++;
			len = strlen(value);
			if (len >= cap - n)
				return -E2BIG;
			memcpy(word + n, value, len);
			n += len;
			continue;
		}
		if (c == '\\' && quote != '\'') {
			if (!*s)
				return -EINVAL;
			c = *s++;
		}
		if (n + 1 >= cap)
			return -E2BIG;
		word[n++] = c;
	}
	if (quote)
		return -EINVAL;
	word[n] = '\0';
	*line = s;
	if (!n && !quoted)
		goto again;
	return 1;
}

static int expect(struct grub_parser *p, char **s, const char *wanted)
{
	char word[16];
	int ret = next_word(p, s, word, sizeof(word));

	if (ret < 0)
		return ret;
	return ret && !strcmp(word, wanted) ? 0 : -EINVAL;
}

static bool end_line(char *s)
{
	s = skip_spaces(s);
	return !*s || *s == '#';
}

static int condition(struct grub_parser *p, char *s, bool active)
{
	char left[GRUB_WORD_LEN], right[GRUB_WORD_LEN], op[4];
	struct grub_condition *cond;
	bool equal;

	if (p->depth == GRUB_MAX_DEPTH)
		return -E2BIG;
	cond = &p->cond[p->depth++];
	cond->parent = active;
	cond->seen_else = false;
	cond->active = false;
	if (!active)
		return 0;
	if (expect(p, &s, "[") || next_word(p, &s, left, sizeof(left)) != 1 ||
	    next_word(p, &s, op, sizeof(op)) != 1 ||
	    next_word(p, &s, right, sizeof(right)) != 1 || expect(p, &s, "]") ||
	    expect(p, &s, ";") || expect(p, &s, "then") || !end_line(s))
		return -EINVAL;
	equal = !strcmp(left, right);
	if (!strcmp(op, "=") || !strcmp(op, "=="))
		cond->active = equal;
	else if (!strcmp(op, "!="))
		cond->active = !equal;
	else
		return -ENOTSUPP;
	return 0;
}

static bool menu_option(const char *word, const char *option)
{
	size_t len = strlen(option);

	return !strncmp(word, option, len) && (!word[len] || word[len] == '=');
}

/* Store expanded names when GRUB defines the entry, not when it boots. */
static int menuentry(struct grub_parser *p, char *s)
{
	struct grub_menu_item *item;
	char word[GRUB_WORD_LEN];
	bool options = true;
	int ret;

	if (p->in_entry || p->count >= LINUX_MENU_MAX_ENTRIES)
		return -EINVAL;
	item = &p->items[p->count++];
	while ((ret = next_word(p, &s, word, sizeof(word))) == 1) {
		char *value;
		bool is_id;

		if (!strcmp(word, "{")) {
			if (!item->title || !end_line(s))
				return -EINVAL;
			p->in_entry = true;
			return 0;
		}
		if (options && !strcmp(word, "--")) {
			options = false;
			continue;
		}
		if (options && !strcmp(word, "--unrestricted"))
			continue;
		is_id = menu_option(word, "--id");
		if (!options || (!is_id && !menu_option(word, "--class") &&
				 !menu_option(word, "--users") &&
				 !menu_option(word, "--hotkey"))) {
			/* GRUB accepts unknown dash-prefixed words as positional arguments. */
			if (!item->title) {
				if (!*word)
					return -EINVAL;
				item->title = strdup(word);
				if (!item->title)
					return -ENOMEM;
			}
			continue;
		}
		value = strchr(word, '=');
		if (value)
			value++;
		if (!value) {
			ret = next_word(p, &s, word, sizeof(word));
			if (ret != 1 || *word == '-' || !strcmp(word, "{"))
				return ret < 0 ? ret : -EINVAL;
			value = word;
		}
		if (is_id) {
			free(item->id);
			item->id = strdup(value);
			if (!item->id)
				return -ENOMEM;
		}
	}
	return ret < 0 ? ret : -EINVAL;
}

/* Match GRUB's first path component. A doubled '>' denotes a literal '>'. */
static bool entry_matches(const char *name, const char *spec)
{
	while (*spec) {
		if (*spec == '>' && *++spec != '>')
			break;
		if (*name++ != *spec++)
			return false;
	}
	return !*name;
}

static unsigned int default_entry(struct grub_parser *p)
{
	const char *spec = var_value(p, "default", strlen("default"));
	unsigned int index = 0;
	const char *num;
	int digit, base = 10;

	if (!spec)
		return 0;
	/* get_entry_number() first tries grub_strtoul(spec, NULL, 0). */
	num = skip_spaces(spec);
	if (num[0] == '0') {
		if (num[1] == 'x') {
			base = 16;
			num += 2;
		} else if (num[1] >= '0' && num[1] <= '7') {
			base = 8;
		}
	}
	digit = hex_to_bin(*num);
	if (digit >= 0 && digit < base) {
		do {
			index = index * base + digit;
			if (index >= p->count)
				return 0;
			digit = hex_to_bin(*++num);
		} while (digit >= 0 && digit < base);
		return index;
	}
	for (unsigned int i = 0; i < p->count; i++) {
		struct grub_menu_item *item = &p->items[i];

		if (entry_matches(item->title, spec) ||
		    (item->id && entry_matches(item->id, spec)))
			return i;
	}
	return 0;
}

static int linux_line(struct grub_parser *p, char *s)
{
	struct linux_menu_entry *entry = p->entry;
	char word[GRUB_WORD_LEN];
	char *out = entry->args;
	char *end = out + sizeof(entry->args) - 1;
	int ret;

	if (next_word(p, &s, entry->kernel, sizeof(entry->kernel)) != 1 ||
	    entry->kernel[0] != '/')
		return -EINVAL;
	while ((ret = next_word(p, &s, word, sizeof(word))) > 0) {
		bool quote = !*word || strpbrk(word, " \t");
		size_t len = strlen(word) + 2 * quote + (out != entry->args);

		if (!strcmp(word, ";"))
			return -ENOTSUPP;
		for (const char *c = word; *c; c++)
			if (strchr("\\'\"", *c))
				len++;
		if (len > end - out)
			return -E2BIG;
		if (out != entry->args)
			*out++ = ' ';
		if (quote)
			*out++ = '"';
		for (const char *c = word; *c; c++) {
			if (strchr("\\'\"", *c))
				*out++ = '\\';
			*out++ = *c;
		}
		if (quote)
			*out++ = '"';
	}
	*out = '\0';
	return ret;
}

static int grub_line(struct grub_parser *p, char *s)
{
	struct grub_condition *c = p->depth ? &p->cond[p->depth - 1] : NULL;
	bool active = !c || c->active;
	char cmd[GRUB_WORD_LEN], *key;

	/* Decode active commands only; keep balanced conditionals when skipping. */
	s = strim(s);
	if (!*s || *s == '#')
		return 0;
	key = strsep(&s, " \t");

	if (!s)
		s = "";
	if (!strcmp(key, "if"))
		return condition(p, s, active);
	if (!strcmp(key, "else")) {
		if (!c || c->seen_else || !end_line(s))
			return -EINVAL;
		c->active = c->parent && !c->active;
		c->seen_else = true;
		return 0;
	}
	if (!strcmp(key, "fi")) {
		if (!c || !end_line(s))
			return -EINVAL;
		p->depth--;
		return 0;
	}
	if (!active)
		return 0;
	if (!strcmp(key, "menuentry"))
		return menuentry(p, s);
	if (!strcmp(key, "set")) {
		if (next_word(p, &s, cmd, sizeof(cmd)) != 1 || !end_line(s))
			return -EINVAL;
		return set_var(p, cmd);
	}
	if (!p->in_entry)
		return -ENOTSUPP;
	if (!strcmp(key, "linux"))
		return linux_line(p, s);
	if (!strcmp(key, "initrd")) {
		if (next_word(p, &s, p->entry->initrd, sizeof(p->entry->initrd)) != 1 ||
		    p->entry->initrd[0] != '/' || !end_line(s))
			return -EINVAL;
		return 0;
	}
	/* The flat menu may request GRUB's gzip module. No module is needed here. */
	if (!strcmp(key, "insmod") && !expect(p, &s, "gzio") && end_line(s))
		return 0;
	return -ENOTSUPP;
}

static int grub_parse(char *buf, int index, struct linux_menu_entry *entry)
{
	struct grub_parser *p = calloc(1, sizeof(*p));
	struct grub_menu_item *item;
	char *line, *next;
	int ret = 0;

	if (!p)
		return -ENOMEM;
	p->entry = entry;
	/* GRUB defines menu entries first, then evaluates the chosen body. */
	while (!ret && (line = strsep(&buf, "\n"))) {
		if (p->in_entry) {
			char *s = skip_spaces(line);

			if (*s == '}' && end_line(s + 1)) {
				p->items[p->count - 1].end = line;
				p->in_entry = false;
			}
			continue;
		}
		ret = grub_line(p, line);
		if (!ret && p->in_entry)
			p->items[p->count - 1].body = buf;
	}
	if (ret)
		goto out;
	if (p->in_entry || p->depth) {
		ret = -EINVAL;
		goto out;
	}
	if (index < 0)
		index = default_entry(p);
	if (index >= p->count) {
		ret = -ENOENT;
		goto out;
	}
	item = &p->items[index];
	if (strlcpy(entry->title, item->title, sizeof(entry->title)) >=
	    sizeof(entry->title)) {
		ret = -E2BIG;
		goto out;
	}
	p->in_entry = true;
	for (line = item->body; line < item->end && !ret; line = next) {
		next = line + strlen(line) + 1;
		ret = grub_line(p, line);
	}
	if (!ret && p->depth)
		ret = -EINVAL;
	if (!ret && !*entry->kernel)
		ret = -ENOENT;
out:
	for (unsigned int i = 0; i < p->count; i++) {
		free(p->items[i].id);
		free(p->items[i].title);
	}
	free(p);

	return ret;
}

const struct linux_menu_format grub_menu_format = {
	.config = "/boot/grub/grub.cfg",
	.parse = grub_parse,
};

static int grub_read(struct udevice *dev, struct bootflow *bflow)
{
	return linux_menu_read(bflow, &grub_menu_format);
}

static int grub_bind(struct udevice *dev)
{
	struct bootmeth_uc_plat *plat = dev_get_uclass_plat(dev);

	plat->desc = "GRUB flat menu";
	return 0;
}

static const struct bootmeth_ops grub_ops = {
	.read_bootflow = grub_read,
	.boot = linux_menu_boot,
	.set_property = linux_menu_set,
};

static const struct udevice_id grub_ids[] = {
	{ .compatible = "u-boot,grub" },
	{ }
};

U_BOOT_DRIVER(bootmeth_grub) = {
	.name = "bootmeth_grub",
	.id = UCLASS_BOOTMETH,
	.of_match = grub_ids,
	.ops = &grub_ops,
	.bind = grub_bind,
	.plat_auto = sizeof(struct linux_menu_plat),
};
