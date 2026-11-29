/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef __FS_ISO9660_H
#define __FS_ISO9660_H

struct blk_desc;
struct disk_partition;
struct fs_dir_stream;
struct fs_dirent;

int iso9660_probe(struct blk_desc *desc, struct disk_partition *part);
int iso9660_opendir(const char *path, struct fs_dir_stream **dirsp);
int iso9660_readdir(struct fs_dir_stream *dirs, struct fs_dirent **dentp);
void iso9660_closedir(struct fs_dir_stream *dirs);
int iso9660_read(const char *path, void *buf, loff_t off, loff_t len, loff_t *actread);
int iso9660_size(const char *path, loff_t *len);
int iso9660_exists(const char *path);
void iso9660_close(void);

#endif
