/*
 * Settings > General > iPhone Storage (libhakios-storage.dylib, put into spaceattributiond by the kernel: etc/inject.conf).
 *
 * The page waited for ever. spaceattributiond, which measures the applications and iOS for it, first asks whether
 * /private/var can tell which files are clones of each other; /private/var is the kernel's ramfs here, which cannot, and
 * the daemon then ends at once. launchd started it again every 10 seconds, for as long as the page waited. Past that, it asks APFS for things only APFS has: each volume's role and
 * the size APFS keeps for each folder. (That these are the questions was found by iDroid, github.com/tiann/iDroid, for its
 * own port. The requests below were read from iOS 27.0's daemon.)
 *
 * The answers are made here, in this one daemon, from what the file system does know:
 *   clone mapping     yes. No file of ours is a clone, so there is nothing to map.
 *   the role          system for /, data for /private/var.
 *   a folder's size   its files added up, a file with several names once.
 *   a volume's size   statfs. /private/preboot is a folder of the system's volume here, so it counts as nothing of its own;
 *                     /private/var/hardware and /private/xarts are not there, and count as nothing too.
 * Any other APFS request is refused as not supported, on every volume alike. Lines on /dev/console: "hakios-storage: ...".
 */
#include <errno.h>
#include <fcntl.h>
#include <fts.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/attr.h>
#include <sys/mount.h>
#include <sys/param.h>
#include <sys/stat.h>
#include <unistd.h>

extern int fsctl(const char *path, unsigned long request, void *data, unsigned int options);
extern int ffsctl(int fd, unsigned long request, void *data, unsigned int options);

#define GET_VOLUME_ROLE  0x40024a6cu      /* uint16_t */
#define DIR_STATS_OP     0xc1104a71u      /* struct dir_stats */
#define SPEC_TELEM_OP    0xc0f84a7eu      /* 248 bytes: an operation, and its answer's flags at 7 */
#define ROLE_SYSTEM      0x0001
#define ROLE_DATA        0x0040
#define DIR_STATS_GET    3
#define TELEM_HIERARCHY  2                /* are a folder's sizes kept for the folders in it too? */
#define CLONE_MAPPING    0x04000000u      /* VOL_CAP_FMT_CLONE_MAPPING */
#define RESERVED_SIZE    0x20000000u      /* ATTR_VOL_RESERVED_SIZE */

struct dir_stats {
	uint32_t op, pad;
	uint64_t flags;                   /* 4: exact; 16: perhaps not consistent */
	uint32_t counts, pad2;            /* what is counted: the daemon wants all of 0xb */
	uint64_t given;
	uint64_t key;
	uint64_t unknown[2];
	uint64_t files, bytes, clones, purgeable;      /* at 0x38, 0x40, 0x48, 0x50 */
	uint8_t rest[0x110 - 0x58];
};
_Static_assert(sizeof(struct dir_stats) == 0x110 && __builtin_offsetof(struct dir_stats, files) == 0x38 &&
    __builtin_offsetof(struct dir_stats, key) == 0x20, "APFSIOC_DIR_STATS_OP");

static void
say(const char *format, ...)
{
	static _Atomic int said;
	char line[240];
	int n = snprintf(line, sizeof(line), "hakios-storage: ");
	va_list ap;

	if (said++ > 60) {
		return;
	}
	va_start(ap, format);
	n += vsnprintf(line + n, sizeof(line) - (size_t)n, format, ap);
	va_end(ap);
	if (n > (int)sizeof(line) - 2) {
		n = sizeof(line) - 2;
	}
	line[n++] = '\n';
	int fd = open("/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK);
	if (fd >= 0) {
		write(fd, line, (size_t)n);
		close(fd);
	}
}

/* ---- a folder's size ---- */

struct names {          /* the files with several names seen so far; there are few */
	ino_t *inode;
	size_t count, room;
};

static int
seen_before(struct names *seen, ino_t inode)
{
	for (size_t i = 0; i < seen->count; i++) {
		if (seen->inode[i] == inode) {
			return 1;
		}
	}
	if (seen->count == seen->room) {
		size_t room = seen->room ? seen->room * 2 : 64;
		ino_t *more = realloc(seen->inode, room * sizeof(*more));

		if (more == NULL) {
			return 0;
		}
		seen->inode = more;
		seen->room = room;
	}
	seen->inode[seen->count++] = inode;
	return 0;
}

static int
folder_size(const char *path, struct dir_stats *out)
{
	char *paths[] = { (char *)path, NULL };
	struct names seen = { 0 };
	struct stat top;
	FTSENT *e;
	FTS *walk;

	if (lstat(path, &top) != 0) {
		return errno;
	}
	walk = fts_open(paths, FTS_PHYSICAL | FTS_XDEV | FTS_NOCHDIR, NULL);
	if (walk == NULL) {
		return errno;
	}
	out->flags = 4;
	out->counts = 0xb;
	out->key = top.st_ino;
	out->files = out->bytes = out->clones = out->purgeable = 0;
	while ((e = fts_read(walk)) != NULL) {
		switch (e->fts_info) {
		case FTS_DP:
			break;
		case FTS_DNR:
		case FTS_ERR:
		case FTS_NS:
			out->flags |= 16;
			break;
		default:
			if (e->fts_info != FTS_D && e->fts_statp->st_nlink > 1 && seen_before(&seen, e->fts_statp->st_ino)) {
				break;
			}
			out->files += e->fts_level > 0;
			out->bytes += (uint64_t)e->fts_statp->st_blocks * 512;
			break;
		}
	}
	fts_close(walk);
	free(seen.inode);
	return 0;
}

/* ---- APFS's own requests ---- */

/* A request answered here: 0, or an errno. -1: not one of ours, the file system is asked. */
static int
answer(const char *path, uint32_t request, void *data)
{
	struct statfs fs;

	if (data == NULL) {
		return -1;
	}
	switch (request) {
	case GET_VOLUME_ROLE:
		if (statfs(path, &fs) != 0) {
			return errno;
		}
		*(uint16_t *)data = strcmp(fs.f_mntonname, "/") == 0 ? ROLE_SYSTEM :
		    strcmp(fs.f_mntonname, "/private/var") == 0 ? ROLE_DATA : 0;
		return 0;
	case DIR_STATS_OP:
		return ((struct dir_stats *)data)->op == DIR_STATS_GET ? folder_size(path, data) : ENOTSUP;
	case SPEC_TELEM_OP:
		if (*(uint32_t *)data != TELEM_HIERARCHY) {
			return ENOTSUP;
		}
		((uint8_t *)data)[7] = 1;
		return 0;
	default:
		return ((request >> 8) & 0xff) == 'J' ? ENOTSUP : -1;   /* (APFS's group) */
	}
}

static int
our_fsctl(const char *path, unsigned long request, void *data, unsigned int options)
{
	int error = path != NULL ? answer(path, (uint32_t)request, data) : -1;

	if (error < 0) {
		return fsctl(path, request, data, options);
	}
	errno = error;
	return error == 0 ? 0 : -1;
}

static int
our_ffsctl(int fd, unsigned long request, void *data, unsigned int options)
{
	char path[MAXPATHLEN];
	int error = -1;

	if (((request >> 8) & 0xff) == 'J' && fcntl(fd, F_GETPATH, path) == 0) {
		error = answer(path, (uint32_t)request, data);
	}
	if (error < 0) {
		return ffsctl(fd, request, data, options);
	}
	errno = error;
	return error == 0 ? 0 : -1;
}

/* ---- a volume's attributes ---- */

/* iOS's volumes by name: the ones that are none here are there with nothing in them. */
static int
no_volume_here(const char *path)
{
	return strcmp(path, "/private/preboot") == 0 || strcmp(path, "/private/var/hardware") == 0 ||
	    strcmp(path, "/private/xarts") == 0;
}

static int
our_getattrlist(const char *path, void *list, void *buffer, size_t size, unsigned int options)
{
	struct attrlist *want = list;

	if (path == NULL || want == NULL || buffer == NULL || want->commonattr || want->dirattr || want->fileattr || want->forkattr) {
		return getattrlist(path, list, buffer, size, options);
	}
	if (want->volattr == (ATTR_VOL_INFO | ATTR_VOL_SIZE | ATTR_VOL_SPACEUSED | RESERVED_SIZE) && size >= 28) {
		struct __attribute__((packed)) { uint32_t length; uint64_t size, used, reserved; } out = { 28, 0, 0, 0 };
		struct statfs fs;

		if (!no_volume_here(path)) {
			if (statfs(path, &fs) != 0) {
				return -1;
			}
			uint64_t bsize = (uint64_t)fs.f_bsize;
			uint64_t used_blocks = fs.f_blocks > fs.f_bfree ? fs.f_blocks - fs.f_bfree : 0;

			out.size = (bsize != 0 && fs.f_blocks > UINT64_MAX / bsize) ? UINT64_MAX : fs.f_blocks * bsize;
			out.used = (bsize != 0 && used_blocks > UINT64_MAX / bsize) ? UINT64_MAX : used_blocks * bsize;
			say("%s: %llu MB, %llu MB used", path, (unsigned long long)out.size >> 20, (unsigned long long)out.used >> 20);
		}
		memcpy(buffer, &out, sizeof(out));
		return 0;
	}
	int r = getattrlist(path, list, buffer, size, options);
	if (r == 0 && (want->volattr & ~ATTR_VOL_INFO) == ATTR_VOL_CAPABILITIES && size >= 4 + sizeof(vol_capabilities_attr_t)) {
		vol_capabilities_attr_t have;

		memcpy(&have, (char *)buffer + 4, sizeof(have));
		have.capabilities[VOL_CAPABILITIES_FORMAT] |= CLONE_MAPPING;
		have.valid[VOL_CAPABILITIES_FORMAT] |= CLONE_MAPPING;
		memcpy((char *)buffer + 4, &have, sizeof(have));
	}
	return r;
}

#define INTERPOSE(ours, theirs) \
	__attribute__((used, section("__DATA,__interpose"))) static const struct { const void *a, *b; } \
	interpose_##theirs = { (const void *)(uintptr_t)&ours, (const void *)(uintptr_t)&theirs }
INTERPOSE(our_fsctl, fsctl);
INTERPOSE(our_ffsctl, ffsctl);
INTERPOSE(our_getattrlist, getattrlist);
