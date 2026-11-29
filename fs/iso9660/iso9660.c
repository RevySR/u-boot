// SPDX-License-Identifier: GPL-2.0+
/* ISO 9660 primary volumes (ECMA-119), with in-record Rock Ridge NM names. */
#include <blk.h>
#include <fs.h>
#include <iso9660.h>
#include <malloc.h>
#include <memalign.h>
#include <part.h>
#include <asm/cache.h>
#include <asm/unaligned.h>
#include <linux/ctype.h>
#include <linux/errno.h>

#define ISO_BLOCK 2048
#define ISO_PVD 16
#define ISO_DIRECTORY BIT(1)
#define ISO_MULTI_EXTENT BIT(7)

struct iso_node {
	u32 extent;
	u32 size;
	bool dir;
};

struct iso_volume {
	struct blk_desc *desc;
	lbaint_t first;
	u64 bytes;
	struct iso_node root;
};

static struct iso_volume vol;

struct iso_dir {
	struct fs_dir_stream stream;
	struct iso_node node;
	u32 pos;
	bool skip_multi;
	struct fs_dirent dent;
	u8 block[ISO_BLOCK] __aligned(ARCH_DMA_MINALIGN);
};

static int read_bytes(u64 pos, size_t count, void *buf)
{
	struct blk_desc *dev = vol.desc;
	ALLOC_CACHE_ALIGN_BUFFER(u8, bounce, ISO_BLOCK);

	if (pos > vol.bytes || count > vol.bytes - pos)
		return -EIO;

	while (count) {
		lbaint_t lba = vol.first + (pos >> dev->log2blksz);
		uint offset = pos & (dev->blksz - 1);
		size_t n;

		if (!offset && count >= dev->blksz && IS_ALIGNED((ulong)buf, ARCH_DMA_MINALIGN)) {
			ulong blocks = min_t(ulong, count >> dev->log2blksz,
					     (1UL << 20) >> dev->log2blksz);

			if (blk_dread(dev, lba, blocks, buf) != blocks)
				return -EIO;
			n = blocks << dev->log2blksz;
		} else {
			if (blk_dread(dev, lba, 1, bounce) != 1)
				return -EIO;
			n = min_t(size_t, count, dev->blksz - offset);
			memcpy(buf, bounce + offset, n);
		}
		buf += n;
		pos += n;
		count -= n;
	}
	return 0;
}

/* ISO directory records store both endian representations of each number. */
static int decode_node(const u8 *rec, struct iso_node *node)
{
	u32 start = get_unaligned_le32(rec + 2);
	u32 size = get_unaligned_le32(rec + 10);

	if (start > U32_MAX - rec[1])
		return -EINVAL;
	node->extent = start + rec[1]; /* extended attribute blocks */
	node->size = size;
	node->dir = !!(rec[25] & ISO_DIRECTORY);
	if ((u64)node->extent * ISO_BLOCK + size > vol.bytes)
		return -EIO;
	return 0;
}

int iso9660_probe(struct blk_desc *desc, struct disk_partition *part)
{
	ALLOC_CACHE_ALIGN_BUFFER(u8, buf, ISO_BLOCK);
	u64 limit;
	int ret;

	if (!desc || !desc->blksz || ISO_BLOCK % desc->blksz ||
	    part->start > desc->lba || part->size > desc->lba - part->start)
		return -EINVAL;
	vol.desc = desc;
	vol.first = part->start;
	vol.bytes = (u64)part->size * desc->blksz;
	for (unsigned int sector = ISO_PVD; sector < ISO_PVD + 64; sector++) {
		ret = read_bytes((u64)sector * ISO_BLOCK, ISO_BLOCK, buf);
		if (ret)
			return ret;
		if (memcmp(buf + 1, "CD001", 5) || buf[6] != 1 || buf[0] == 255)
			return -EINVAL;
		if (buf[0] != 1)
			continue;
		limit = (u64)get_unaligned_le32(buf + 80) * ISO_BLOCK;
		if (!limit || limit > vol.bytes || get_unaligned_le16(buf + 128) != ISO_BLOCK ||
		    buf[156] < 34 || !(buf[181] & ISO_DIRECTORY))
			return -EINVAL;
		vol.bytes = limit;
		return decode_node(buf + 156, &vol.root);
	}
	return -EINVAL;
}

static bool record_name(const u8 *rec, char *name, size_t capacity)
{
	uint idlen = rec[32], length = rec[0], n = 0;
	uint off = ALIGN(33 + idlen, 2);
	bool complete = false;

	if (!idlen || 33 + idlen > length || (idlen == 1 && rec[33] <= 1))
		return false;
	for (; off + 4 <= length; off += rec[off + 2]) {
		const u8 *su = rec + off;
		uint len = su[2];

		if (len < 4 || len > length - off)
			break;
		if (!memcmp(su, "SL", 2) || !memcmp(su, "RE", 2) ||
		    !memcmp(su, "CL", 2))
			return false;
		if (su[0] != 'N' || su[1] != 'M' || su[3] != 1 || len < 5)
			continue;
		if (complete || su[4] & ~1 || n + len - 5 >= capacity)
			return false;
		memcpy(name + n, su + 5, len - 5);
		n += len - 5;
		complete = !(su[4] & 1);
	}
	if (complete) {
		name[n] = 0;
		return n && !memchr(name, '/', n) && !memchr(name, 0, n);
	}
	/* ISO identifiers have a version suffix and may end in a period. */
	for (n = 0; n < idlen && rec[33 + n] != ';'; n++) {
		if (n + 1 >= capacity || !rec[33 + n] || rec[33 + n] == '/')
			return false;
		name[n] = tolower(rec[33 + n]);
	}
	if (n && name[n - 1] == '.')
		n--;
	name[n] = 0;
	return n != 0;
}

static int next_record(struct iso_dir *dir, struct iso_node *node)
{
	while (dir->pos < dir->node.size) {
		uint off = dir->pos % ISO_BLOCK;
		const u8 *rec = dir->block + off;
		uint len;
		int ret;

		if (!off) {
			ret = read_bytes((u64)dir->node.extent * ISO_BLOCK + dir->pos,
					 ISO_BLOCK, dir->block);
			if (ret)
				return ret;
		}
		len = rec[0];
		if (!len) {
			dir->pos += min_t(u32, ISO_BLOCK - off, dir->node.size - dir->pos);
			continue;
		}
		if (len < 34 || len > ISO_BLOCK - off || len > dir->node.size - dir->pos)
			return -EINVAL;
		dir->pos += len;
		if ((rec[25] & ISO_MULTI_EXTENT) || dir->skip_multi) {
			dir->skip_multi = !!(rec[25] & ISO_MULTI_EXTENT);
			continue;
		}
		if (rec[26] || rec[27] || !record_name(rec, dir->dent.name, sizeof(dir->dent.name)))
			continue;
		return decode_node(rec, node);
	}
	return -ENOENT;
}

static void rewind_dir(struct iso_dir *dir, const struct iso_node *node)
{
	dir->node = *node;
	dir->pos = 0;
	dir->skip_multi = false;
}

static int lookup(const char *path, struct iso_dir *dir, struct iso_node *node)
{
	*node = vol.root;
	while (*path) {
		const char *slash;
		size_t len;
		int ret;

		while (*path == '/')
			path++;
		if (!*path)
			break;
		if (!node->dir)
			return -ENOTDIR;
		slash = strchr(path, '/');
		len = slash ? (size_t)(slash - path) : strlen(path);
		if (len == 1 && path[0] == '.') {
			path++;
			continue;
		}
		rewind_dir(dir, node);
		do {
			ret = next_record(dir, node);
			if (ret)
				return ret;
		} while (strlen(dir->dent.name) != len || memcmp(dir->dent.name, path, len));
		path += len;
	}
	return 0;
}

int iso9660_opendir(const char *path, struct fs_dir_stream **dirsp)
{
	struct iso_dir *dir = memalign(ARCH_DMA_MINALIGN, sizeof(*dir));
	struct iso_node node;
	int ret;

	if (!dir)
		return -ENOMEM;
	ret = lookup(path, dir, &node);
	if (ret || !node.dir) {
		free(dir);
		return ret ? ret : -ENOTDIR;
	}
	rewind_dir(dir, &node);
	*dirsp = &dir->stream;
	return 0;
}

int iso9660_readdir(struct fs_dir_stream *dirs, struct fs_dirent **dentp)
{
	struct iso_dir *dir = (struct iso_dir *)dirs;
	struct iso_node node;
	int ret;

	memset(&dir->dent, 0, sizeof(dir->dent));
	ret = next_record(dir, &node);
	if (ret)
		return ret;
	dir->dent.type = node.dir ? FS_DT_DIR : FS_DT_REG;
	dir->dent.size = node.size;
	*dentp = &dir->dent;
	return 0;
}

void iso9660_closedir(struct fs_dir_stream *dirs)
{
	free(dirs);
}

static int find_node(const char *path, struct iso_node *node)
{
	struct iso_dir dir;

	return lookup(path, &dir, node);
}

int iso9660_size(const char *path, loff_t *len)
{
	struct iso_node node;
	int ret = find_node(path, &node);

	if (!ret)
		*len = node.size;
	return ret;
}

int iso9660_exists(const char *path)
{
	struct iso_node node;

	return !find_node(path, &node);
}

int iso9660_read(const char *path, void *buf, loff_t off, loff_t len, loff_t *actread)
{
	struct iso_node node;
	int ret;

	*actread = 0;
	ret = find_node(path, &node);
	if (ret)
		return ret;
	if (node.dir)
		return -EISDIR;
	if (off < 0 || len < 0 || off > node.size)
		return -EINVAL;
	if (!len || len > node.size - off)
		len = node.size - off;
	ret = read_bytes((u64)node.extent * ISO_BLOCK + off, len, buf);
	if (!ret)
		*actread = len;
	return ret;
}

void iso9660_close(void)
{
	vol.desc = NULL;
}
