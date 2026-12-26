/*
 * hm_m2v_cache.c: per-user shader cache ownership checks and /hakios/share/m2v-seed
 * seeding for HakiosMetalCA.m.
 *
 * SPDX-License-Identifier: MIT
 */

#include "hm_m2v_cache.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

/*
 * Whether DIR may hold this process's compiled stages: made 0700 when missing, and taken only when it is a directory
 * (not a link) of this process's user. The stages in it are machine code the GPU runs in the window server and loaded
 * without a second look at where they came from, so no one else may write there. A process shown the device compiles
 * its own stages (hm_shown(): iconservicesagent and the others of metal_procs=, as mobile), so the cache is per user:
 * one that finds the directory another user's goes on to the next. A directory of its own that an older build made open
 * to all (01777) is closed again; a stage someone else left in it is not this user's or root's, and the loader
 * (compiler.cpp: stageCacheLoad) passes over it and compiles the stage again.
 */
bool
hm_own_cache_dir(const char *dir)
{
	struct stat st;

	if (dir == NULL) {
		return false;
	}
	mkdir(dir, 0700);
	if (lstat(dir, &st) != 0 || !S_ISDIR(st.st_mode) || st.st_uid != geteuid()) {
		return false;
	}
	if ((st.st_mode & 07077) != 0 && chmod(dir, 0700) != 0) {
		return false;
	}
	return access(dir, W_OK | X_OK) == 0;
}

/*
 * Files opened O_RDWR / mmap(MAP_SHARED) / flock in-place MUST be copied into the writable per-process
 * cache dir; immutable cache blobs (Turnip disk_cache objects <xx>/<hash>, metal2vulkan g1/{linked,renders,
 * translations} entries, and pipelines-*) are read-only and updated via temp+rename / evicted via unlink, so
 * symlinks into /hakios/share/m2v-seed avoid synchronously copying ~36 MB / 2,618 files on every process launch.
 */
bool
hm_seed_needs_copy(const char *name)
{
	return name != NULL && (strcmp(name, "index") == 0 || strcmp(name, "state") == 0);
}

static bool
hm_seed_copy_file(int src_dirfd, const char *name, int dst_dirfd,
    uint64_t max_bytes, struct hm_seed_stats *stats)
{
	if (stats->bytes >= max_bytes) {
		return false;
	}
	uint64_t remaining = max_bytes - stats->bytes;
	int sfd = openat(src_dirfd, name, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
	if (sfd < 0) {
		return false;
	}
	struct stat st;
	if (fstat(sfd, &st) != 0 || !S_ISREG(st.st_mode) || st.st_size < 0 ||
	    (uint64_t)st.st_size > remaining) {
		close(sfd);
		return false;
	}
	char tmp_name[64];
	int tn = snprintf(tmp_name, sizeof(tmp_name), ".seed.%d.%u.tmp", (int)getpid(), stats->seq++);
	if (tn <= 0 || tn >= (int)sizeof(tmp_name)) {
		close(sfd);
		return false;
	}
	int dfd = openat(dst_dirfd, tmp_name, O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0600);
	if (dfd < 0) {
		close(sfd);
		return false;
	}
	char buf[16384];
	ssize_t nr;
	uint64_t copied = 0;
	bool ok = true;
	for (;;) {
		nr = read(sfd, buf, sizeof(buf));
		if (nr < 0) {
			if (errno == EINTR) {
				continue;
			}
			ok = false;
			break;
		}
		if (nr == 0) {
			break;
		}
		/* Enforce remaining byte budget strictly inside the copy loop (guards concurrent file growth). */
		if ((uint64_t)nr > remaining - copied) {
			ok = false;
			break;
		}
		ssize_t off = 0;
		while (off < nr) {
			ssize_t nw = write(dfd, buf + off, (size_t)(nr - off));
			if (nw < 0) {
				if (errno == EINTR) {
					continue;
				}
				ok = false;
				break;
			}
			off += nw;
		}
		if (!ok) {
			break;
		}
		copied += (uint64_t)nr;
	}
	close(sfd);
	if (close(dfd) != 0) {
		ok = false;
	}
	if (ok && renameat(dst_dirfd, tmp_name, dst_dirfd, name) == 0) {
		stats->files++;
		stats->copied++;
		stats->bytes += copied;
		return true;
	}
	unlinkat(dst_dirfd, tmp_name, 0);
	return false;
}

static void
hm_seed_m2v_dir(int src_dirfd, const char *src_dir_path, int dst_dirfd, int depth, struct hm_seed_stats *stats)
{
	static const unsigned kMaxFiles = 16384;
	static const uint64_t kMaxBytes = 256ULL << 20;
	DIR *dir = fdopendir(src_dirfd);
	struct dirent *de;

	if (dir == NULL) {
		close(src_dirfd);
		return;
	}
	int sfd_dir = dirfd(dir);
	while ((de = readdir(dir)) != NULL) {
		if (stats->files >= kMaxFiles || stats->bytes >= kMaxBytes) {
			break;
		}
		if (de->d_name[0] == '.' && (de->d_name[1] == 0 || (de->d_name[1] == '.' && de->d_name[2] == 0))) {
			continue;
		}
		struct stat st;
		if (fstatat(sfd_dir, de->d_name, &st, AT_SYMLINK_NOFOLLOW) != 0) {
			continue;
		}
		char src_path[1024];
		int sn = snprintf(src_path, sizeof(src_path), "%s/%s", src_dir_path, de->d_name);
		if (sn <= 0 || sn >= (int)sizeof(src_path)) {
			continue;
		}
		if (S_ISDIR(st.st_mode)) {
			if (depth < 3) {
				int child_src = openat(sfd_dir, de->d_name, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
				if (child_src < 0) {
					continue;
				}
				if (mkdirat(dst_dirfd, de->d_name, 0700) != 0 && errno != EEXIST) {
					close(child_src);
					continue;
				}
				int child_dst = openat(dst_dirfd, de->d_name, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
				if (child_dst < 0) {
					close(child_src);
					continue;
				}
				struct stat dst_st;
				if (fstat(child_dst, &dst_st) == 0 && S_ISDIR(dst_st.st_mode)) {
					hm_seed_m2v_dir(child_src, src_path, child_dst, depth + 1, stats);
				} else {
					close(child_src);
				}
				close(child_dst);
			}
			continue;
		}
		if (!S_ISREG(st.st_mode)) {
			continue;
		}
		struct stat dst_st;
		if (fstatat(dst_dirfd, de->d_name, &dst_st, AT_SYMLINK_NOFOLLOW) != 0) {
			if (!hm_seed_needs_copy(de->d_name) && symlinkat(src_path, dst_dirfd, de->d_name) == 0) {
				stats->files++;
				stats->symlinks++;
			} else {
				(void)hm_seed_copy_file(sfd_dir, de->d_name, dst_dirfd, kMaxBytes, stats);
			}
		}
		/* Zero-copy read-only bare fallback: metal2vulkan cache.rs reads bare pipelines-<hash> when a process
		 * lacks its own ~<tag> seed (e.g. WidgetRenderer_Default), avoiding a 10 s cold compile stall. */
		if (strncmp(de->d_name, "pipelines-", 10) == 0) {
			const char *tilde = strchr(de->d_name, '~');
			if (tilde != NULL && strcmp(tilde, "~backboardd") == 0) {
				size_t bare_len = (size_t)(tilde - de->d_name);
				char bare_name[256];
				int bn = snprintf(bare_name, sizeof(bare_name), "%.*s", (int)bare_len, de->d_name);
				if (bn > 0 && bn < (int)sizeof(bare_name) &&
				    fstatat(sfd_dir, bare_name, &dst_st, AT_SYMLINK_NOFOLLOW) != 0 &&
				    fstatat(dst_dirfd, bare_name, &dst_st, AT_SYMLINK_NOFOLLOW) != 0 &&
				    symlinkat(src_path, dst_dirfd, bare_name) == 0) {
					stats->files++;
					stats->symlinks++;
				}
			}
		}
	}
	closedir(dir);
}

void
hm_seed_m2v_cache(const char *seed_root, const char *dst_root, struct hm_seed_stats *out_stats)
{
	struct stat st;
	struct hm_seed_stats stats;

	memset(&stats, 0, sizeof(stats));

	if (out_stats != NULL) {
		*out_stats = stats;
	}
	if (seed_root == NULL || dst_root == NULL) {
		return;
	}
	int src_fd = open(seed_root, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
	if (src_fd < 0) {
		return;
	}
	if (fstat(src_fd, &st) != 0 || !S_ISDIR(st.st_mode)) {
		close(src_fd);
		return;
	}
	int dst_fd = open(dst_root, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
	if (dst_fd < 0) {
		close(src_fd);
		return;
	}
	if (fstat(dst_fd, &st) != 0 || !S_ISDIR(st.st_mode) || faccessat(dst_fd, ".", W_OK | X_OK, 0) != 0) {
		close(dst_fd);
		close(src_fd);
		return;
	}
	hm_seed_m2v_dir(src_fd, seed_root, dst_fd, 0, &stats);
	close(dst_fd);
	if (out_stats != NULL) {
		*out_stats = stats;
	}
}
