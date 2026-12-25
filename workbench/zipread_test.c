/*
 * Host unit tests for components/installer/zipread.h:
 *   - valid_entries: standard ZIP EOCD, CD iteration, stored extraction, and CRC-32 verification
 *   - zip64_entry: ZIP64 locator/EOCD and 0x0001 extra field parsing
 *   - truncated_headers: truncated EOCD/CD/local/ZIP64 extra headers and uint64 wraparound attacks
 *   - zip_slip_rejection: path traversal (../, leading /, backslash, embedded NUL) rejection
 *   - concurrent_temp_dirs: multi-threaded atomic mkdtemp() distinct 0700 extraction paths
 */
#include <assert.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "../components/installer/zipread.h"

/* Minimal growable buffer for building synthetic ZIP test fixtures */
struct zbuf {
	uint8_t *data;
	size_t len;
	size_t cap;
};

static void buf_reserve(struct zbuf *b, size_t add)
{
	if (b->len + add <= b->cap) return;
	size_t nc = b->cap ? b->cap * 2 : 512;
	while (nc < b->len + add) nc *= 2;
	uint8_t *nd = (uint8_t *)realloc(b->data, nc);
	assert(nd != NULL);
	b->data = nd;
	b->cap = nc;
}

static void buf_put(struct zbuf *b, const void *p, size_t n)
{
	buf_reserve(b, n);
	if (n > 0) memcpy(b->data + b->len, p, n);
	b->len += n;
}

static void buf_u16(struct zbuf *b, uint16_t v)
{
	uint8_t t[2] = { (uint8_t)v, (uint8_t)(v >> 8) };
	buf_put(b, t, 2);
}

static void buf_u32(struct zbuf *b, uint32_t v)
{
	uint8_t t[4] = { (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24) };
	buf_put(b, t, 4);
}

static void buf_u64(struct zbuf *b, uint64_t v)
{
	buf_u32(b, (uint32_t)v);
	buf_u32(b, (uint32_t)(v >> 32));
}

struct zip_spec {
	const char *name;
	size_t name_len;
	const uint8_t *body;
	size_t body_len;
	uint32_t crc_override;
	bool use_crc_override;
};

static void build_zip(struct zbuf *out, const struct zip_spec *specs, size_t count, bool zip64)
{
	uint64_t *local_offs = (uint64_t *)calloc(count ? count : 1, sizeof(uint64_t));
	uint32_t *crcs = (uint32_t *)calloc(count ? count : 1, sizeof(uint32_t));
	assert(local_offs != NULL && crcs != NULL);

	for (size_t i = 0; i < count; i++) {
		local_offs[i] = out->len;
		crcs[i] = specs[i].use_crc_override
		    ? specs[i].crc_override
		    : zr_crc32_update(0, specs[i].body, specs[i].body_len);
		buf_u32(out, 0x04034b50u);              /* local header sig */
		buf_u16(out, zip64 ? 45 : 20);          /* version needed */
		buf_u16(out, 0);                        /* flags */
		buf_u16(out, 0);                        /* method: stored */
		buf_u16(out, 0);                        /* mtime */
		buf_u16(out, 0);                        /* mdate */
		buf_u32(out, crcs[i]);
		buf_u32(out, (uint32_t)specs[i].body_len);
		buf_u32(out, (uint32_t)specs[i].body_len);
		buf_u16(out, (uint16_t)specs[i].name_len);
		buf_u16(out, 0);                        /* extra len */
		buf_put(out, specs[i].name, specs[i].name_len);
		buf_put(out, specs[i].body, specs[i].body_len);
	}

	uint64_t cd_off = out->len;
	for (size_t i = 0; i < count; i++) {
		buf_u32(out, 0x02014b50u);              /* CD header sig */
		buf_u16(out, 0x031eu);                  /* made by Unix */
		buf_u16(out, zip64 ? 45 : 20);
		buf_u16(out, 0);                        /* flags */
		buf_u16(out, 0);                        /* method: stored */
		buf_u16(out, 0);
		buf_u16(out, 0);
		buf_u32(out, crcs[i]);
		buf_u32(out, zip64 ? 0xffffffffu : (uint32_t)specs[i].body_len);
		buf_u32(out, zip64 ? 0xffffffffu : (uint32_t)specs[i].body_len);
		buf_u16(out, (uint16_t)specs[i].name_len);
		buf_u16(out, zip64 ? 28 : 0);           /* ZIP64 extra field: 4 + 3*8 */
		buf_u16(out, 0);                        /* comment len */
		buf_u16(out, 0);                        /* disk start */
		buf_u16(out, 0);                        /* internal attr */
		buf_u32(out, 0100644u << 16);           /* external attr */
		buf_u32(out, zip64 ? 0xffffffffu : (uint32_t)local_offs[i]);
		buf_put(out, specs[i].name, specs[i].name_len);
		if (zip64) {
			buf_u16(out, 0x0001u);
			buf_u16(out, 24);
			buf_u64(out, specs[i].body_len);
			buf_u64(out, specs[i].body_len);
			buf_u64(out, local_offs[i]);
		}
	}
	uint64_t cd_size = out->len - cd_off;

	if (zip64) {
		uint64_t z64_off = out->len;
		buf_u32(out, 0x06064b50u);              /* ZIP64 EOCD sig */
		buf_u64(out, 44);
		buf_u16(out, 45);
		buf_u16(out, 45);
		buf_u32(out, 0);
		buf_u32(out, 0);
		buf_u64(out, count);
		buf_u64(out, count);
		buf_u64(out, cd_size);
		buf_u64(out, cd_off);

		buf_u32(out, 0x07064b50u);              /* ZIP64 locator sig */
		buf_u32(out, 0);
		buf_u64(out, z64_off);
		buf_u32(out, 1);
	}

	buf_u32(out, 0x06054b50u);                  /* EOCD sig */
	buf_u16(out, 0);
	buf_u16(out, 0);
	buf_u16(out, zip64 ? 0xffffu : (uint16_t)count);
	buf_u16(out, zip64 ? 0xffffu : (uint16_t)count);
	buf_u32(out, zip64 ? 0xffffffffu : (uint32_t)cd_size);
	buf_u32(out, zip64 ? 0xffffffffu : (uint32_t)cd_off);
	buf_u16(out, 0);

	free(local_offs);
	free(crcs);
}

static void test_valid_entries(void)
{
	const char *plist = "<?xml version=\"1.0\"?><plist><dict><key>CFBundleIdentifier</key><string>com.demo.app</string></dict></plist>";
	const uint8_t icon[] = { 0x89, 'P', 'N', 'G', 0x0d, 0x0a, 0x1a, 0x0a, 0xde, 0xad, 0xbe, 0xef };
	const uint8_t bad_body[] = "corrupt-crc-payload";

	const struct zip_spec specs[] = {
		{ "Payload/Demo.app/Info.plist", strlen("Payload/Demo.app/Info.plist"), (const uint8_t *)plist, strlen(plist), 0, false },
		{ "Payload/Demo.app/AppIcon60x60@2x.png", strlen("Payload/Demo.app/AppIcon60x60@2x.png"), icon, sizeof(icon), 0, false },
		{ "Payload/Demo.app/empty.dat", strlen("Payload/Demo.app/empty.dat"), (const uint8_t *)"", 0, 0, false },
		{ "Payload/Demo.app/badcrc.bin", strlen("Payload/Demo.app/badcrc.bin"), bad_body, sizeof(bad_body) - 1, 0x12345678u, true },
	};

	struct zbuf z = { 0 };
	build_zip(&z, specs, 4, false);

	uint64_t cd = 0, count = 0;
	assert(zr_find_eocd(z.data, z.len, &cd, &count));
	assert(count == 4);

	uint64_t pos = cd;
	struct zr_entry e;
	uint8_t dst[256];

	/* Entry 0: Info.plist */
	assert(zr_iter_next(z.data, z.len, &pos, &e));
	assert(e.has_local && e.usize == strlen(plist));
	assert(zr_extract_stored(z.data, z.len, &e, dst, sizeof(dst)) == 0);
	assert(memcmp(dst, plist, strlen(plist)) == 0);

	/* Entry 1: icon PNG */
	assert(zr_iter_next(z.data, z.len, &pos, &e));
	assert(e.has_local && e.usize == sizeof(icon));
	assert(zr_extract_stored(z.data, z.len, &e, dst, sizeof(dst)) == 0);
	assert(memcmp(dst, icon, sizeof(icon)) == 0);

	/* Entry 2: zero-length file */
	assert(zr_iter_next(z.data, z.len, &pos, &e));
	assert(e.has_local && e.usize == 0);
	assert(zr_extract_stored(z.data, z.len, &e, dst, sizeof(dst)) == 0);

	/* Entry 3: CRC-32 mismatch must be rejected */
	assert(zr_iter_next(z.data, z.len, &pos, &e));
	assert(e.has_local);
	assert(zr_extract_stored(z.data, z.len, &e, dst, sizeof(dst)) == -1);

	/* Past last entry */
	assert(!zr_iter_next(z.data, z.len, &pos, &e));

	free(z.data);
}

static void test_zip64_entry(void)
{
	const uint8_t payload[] = "zip64-payload-verified";
	const struct zip_spec specs[] = {
		{ "Payload/Big.app/data.bin", strlen("Payload/Big.app/data.bin"), payload, sizeof(payload) - 1, 0, false },
	};

	struct zbuf z = { 0 };
	build_zip(&z, specs, 1, true);

	uint64_t cd = 0, count = 0;
	assert(zr_find_eocd(z.data, z.len, &cd, &count));
	assert(count == 1);

	uint64_t pos = cd;
	struct zr_entry e;
	uint8_t dst[64] = { 0 };
	assert(zr_iter_next(z.data, z.len, &pos, &e));
	assert(e.has_local && e.usize == sizeof(payload) - 1);
	assert(zr_extract_stored(z.data, z.len, &e, dst, sizeof(dst)) == 0);
	assert(memcmp(dst, payload, sizeof(payload) - 1) == 0);

	free(z.data);
}

static void test_truncated_headers(void)
{
	uint64_t cd = 0, count = 0;
	struct zr_entry e;

	/* Empty & undersized archives */
	uint8_t tiny[21] = { 0 };
	assert(!zr_find_eocd(NULL, 100, &cd, &count));
	assert(!zr_find_eocd(tiny, 0, &cd, &count));
	assert(!zr_find_eocd(tiny, sizeof(tiny), &cd, &count));

	/* Truncation sweep across a valid ZIP: must never read OOB under ASan */
	const uint8_t payload[] = "hello-ipa";
	const struct zip_spec specs[] = {
		{ "Payload/App.app/Info.plist", strlen("Payload/App.app/Info.plist"), payload, sizeof(payload) - 1, 0, false },
	};
	struct zbuf z = { 0 };
	build_zip(&z, specs, 1, true);
	for (size_t trunc = 0; trunc < z.len; trunc++) {
		if (zr_find_eocd(z.data, trunc, &cd, &count)) {
			uint64_t pos = cd;
			for (uint64_t i = 0; i < count && i < 16; i++) {
				if (!zr_iter_next(z.data, trunc, &pos, &e)) break;
				uint8_t dst[32];
				(void)zr_extract_stored(z.data, trunc, &e, dst, sizeof(dst));
			}
		}
	}
	free(z.data);

	/* Crafted ZIP64 extra field with truncated payload (4-byte 0x0001 field while sizes are 0xffffffff) */
	struct zbuf bad_z64 = { 0 };
	buf_u32(&bad_z64, 0x02014b50u);
	buf_u16(&bad_z64, 0x031eu);
	buf_u16(&bad_z64, 45);
	buf_u16(&bad_z64, 0);
	buf_u16(&bad_z64, 0);
	buf_u16(&bad_z64, 0);
	buf_u16(&bad_z64, 0);
	buf_u32(&bad_z64, 0);
	buf_u32(&bad_z64, 0xffffffffu);             /* csize sentinel */
	buf_u32(&bad_z64, 0xffffffffu);             /* usize sentinel */
	buf_u16(&bad_z64, 4);                       /* nlen */
	buf_u16(&bad_z64, 8);                       /* xlen: only 4 bytes of data after header! */
	buf_u16(&bad_z64, 0);
	buf_u16(&bad_z64, 0);
	buf_u16(&bad_z64, 0);
	buf_u32(&bad_z64, 0);
	buf_u32(&bad_z64, 0xffffffffu);             /* local sentinel */
	buf_put(&bad_z64, "test", 4);
	buf_u16(&bad_z64, 0x0001u);                 /* ZIP64 extra ID */
	buf_u16(&bad_z64, 4);                       /* truncated: needs 8+ bytes */
	buf_u32(&bad_z64, 0xdeadbeefu);
	uint64_t pos = 0;
	assert(!zr_iter_next(bad_z64.data, bad_z64.len, &pos, &e));
	free(bad_z64.data);

	/* Crafted ZIP64 EOCD locator with wraparound offset UINT64_MAX - 10 */
	struct zbuf wrap = { 0 };
	buf_u32(&wrap, 0x07064b50u);
	buf_u32(&wrap, 0);
	buf_u64(&wrap, UINT64_MAX - 10ULL);
	buf_u32(&wrap, 1);
	buf_u32(&wrap, 0x06054b50u);
	buf_u16(&wrap, 0);
	buf_u16(&wrap, 0);
	buf_u16(&wrap, 0xffffu);
	buf_u16(&wrap, 0xffffu);
	buf_u32(&wrap, 0xffffffffu);
	buf_u32(&wrap, 0xffffffffu);
	buf_u16(&wrap, 0);
	assert(!zr_find_eocd(wrap.data, wrap.len, &cd, &count));
	free(wrap.data);

	/* Crafted local_off wraparound in ZIP64 extra field (UINT64_MAX - 10) */
	struct zbuf lwrap = { 0 };
	buf_u32(&lwrap, 0x02014b50u);
	buf_u16(&lwrap, 0x031eu);
	buf_u16(&lwrap, 45);
	buf_u16(&lwrap, 0);
	buf_u16(&lwrap, 0);
	buf_u16(&lwrap, 0);
	buf_u16(&lwrap, 0);
	buf_u32(&lwrap, 0);
	buf_u32(&lwrap, 0);
	buf_u32(&lwrap, 0);
	buf_u16(&lwrap, 4);
	buf_u16(&lwrap, 12);
	buf_u16(&lwrap, 0);
	buf_u16(&lwrap, 0);
	buf_u16(&lwrap, 0);
	buf_u32(&lwrap, 0);
	buf_u32(&lwrap, 0xffffffffu);
	buf_put(&lwrap, "a.tx", 4);
	buf_u16(&lwrap, 0x0001u);
	buf_u16(&lwrap, 8);
	buf_u64(&lwrap, UINT64_MAX - 10ULL);
	pos = 0;
	assert(zr_iter_next(lwrap.data, lwrap.len, &pos, &e));
	assert(!e.has_local);
	uint8_t dst[8];
	assert(zr_extract_stored(lwrap.data, lwrap.len, &e, dst, sizeof(dst)) == -1);
	free(lwrap.data);
}

static void test_zip_slip_rejection(void)
{
	/* Direct zr_path_is_safe checks */
	assert(!zr_path_is_safe(NULL, 0));
	assert(!zr_path_is_safe("", 0));
	assert(!zr_path_is_safe("..", 2));
	assert(!zr_path_is_safe("../evil", 7));
	assert(!zr_path_is_safe("Payload/../../etc/passwd", 24));
	assert(!zr_path_is_safe("Payload/App.app/..", 18));
	assert(!zr_path_is_safe("/etc/passwd", 11));
	assert(!zr_path_is_safe("Payload\\..\\evil", 15));
	assert(!zr_path_is_safe("Payload/App.app/ok\0../evil", 26));

	/* Legitimate paths must pass */
	assert(zr_path_is_safe("Payload/App.app/Info.plist", 26));
	assert(zr_path_is_safe("Payload/App.app/a..b/file.txt", 29));
	assert(zr_path_is_safe("Payload/App.app/.hidden", 23));

	/* End-to-end: Zip Slip entries inside a real ZIP are rejected by zr_extract_stored */
	const uint8_t evil[] = "pwned";
	const char nul_name[] = "Payload/App.app/ok\0../evil";
	const struct zip_spec specs[] = {
		{ "../escape.txt", strlen("../escape.txt"), evil, sizeof(evil) - 1, 0, false },
		{ "/var/root/escape.txt", strlen("/var/root/escape.txt"), evil, sizeof(evil) - 1, 0, false },
		{ "Payload/App.app/../../../escape.txt", strlen("Payload/App.app/../../../escape.txt"), evil, sizeof(evil) - 1, 0, false },
		{ "Payload\\App.app\\evil.txt", strlen("Payload\\App.app\\evil.txt"), evil, sizeof(evil) - 1, 0, false },
		{ nul_name, sizeof(nul_name) - 1, evil, sizeof(evil) - 1, 0, false },
		{ "Payload/App.app/safe.txt", strlen("Payload/App.app/safe.txt"), evil, sizeof(evil) - 1, 0, false },
	};

	struct zbuf z = { 0 };
	build_zip(&z, specs, 6, false);

	uint64_t cd = 0, count = 0;
	assert(zr_find_eocd(z.data, z.len, &cd, &count));
	assert(count == 6);

	uint64_t pos = cd;
	struct zr_entry e;
	uint8_t dst[32];
	for (int i = 0; i < 5; i++) {
		assert(zr_iter_next(z.data, z.len, &pos, &e));
		assert(!zr_path_is_safe(e.name, e.name_len));
		assert(zr_extract_stored(z.data, z.len, &e, dst, sizeof(dst)) == -1);
	}
	/* 6th entry is safe and extracts cleanly */
	assert(zr_iter_next(z.data, z.len, &pos, &e));
	assert(zr_path_is_safe(e.name, e.name_len));
	assert(zr_extract_stored(z.data, z.len, &e, dst, sizeof(dst)) == 0);
	assert(memcmp(dst, evil, sizeof(evil) - 1) == 0);

	free(z.data);
}

#define NTHREADS 8

struct temp_worker_arg {
	const char *base;
	int id;
	char dir[256];
	int ok;
};

static void *temp_worker(void *arg)
{
	struct temp_worker_arg *a = (struct temp_worker_arg *)arg;
	if (zr_make_temp_dir(a->base, "zipread-test", a->dir, sizeof(a->dir)) != 0) {
		a->ok = 0;
		return NULL;
	}
	struct stat st;
	if (lstat(a->dir, &st) != 0 || !S_ISDIR(st.st_mode) || (st.st_mode & 0777) != 0700) {
		a->ok = 0;
		return NULL;
	}
	char fpath[320];
	snprintf(fpath, sizeof(fpath), "%s/payload.txt", a->dir);
	int fd = open(fpath, O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW, 0600);
	if (fd < 0) {
		a->ok = 0;
		return NULL;
	}
	char msg[64];
	int mlen = snprintf(msg, sizeof(msg), "worker-%d-data", a->id);
	ssize_t w = write(fd, msg, (size_t)mlen);
	close(fd);
	if (w != mlen) {
		a->ok = 0;
		return NULL;
	}
	char rbuf[64] = { 0 };
	fd = open(fpath, O_RDONLY | O_NOFOLLOW);
	if (fd < 0) {
		a->ok = 0;
		return NULL;
	}
	ssize_t r = read(fd, rbuf, sizeof(rbuf) - 1);
	close(fd);
	unlink(fpath);
	a->ok = (r == mlen && memcmp(rbuf, msg, (size_t)mlen) == 0) ? 1 : 0;
	return NULL;
}

static void test_concurrent_temp_dirs(void)
{
	char root[256];
	assert(zr_make_temp_dir("/tmp", "zipread-root", root, sizeof(root)) == 0);

	pthread_t th[NTHREADS];
	struct temp_worker_arg args[NTHREADS];
	memset(args, 0, sizeof(args));

	for (int i = 0; i < NTHREADS; i++) {
		args[i].base = root;
		args[i].id = i;
		assert(pthread_create(&th[i], NULL, temp_worker, &args[i]) == 0);
	}
	for (int i = 0; i < NTHREADS; i++) {
		assert(pthread_join(th[i], NULL) == 0);
		assert(args[i].ok == 1);
	}
	/* Verify all NTHREADS directories are strictly distinct */
	for (int i = 0; i < NTHREADS; i++) {
		for (int j = i + 1; j < NTHREADS; j++) {
			assert(strcmp(args[i].dir, args[j].dir) != 0);
		}
		assert(rmdir(args[i].dir) == 0);
	}
	assert(rmdir(root) == 0);
}

int main(int argc, char **argv)
{
	if (argc == 1) {
		printf("valid_entries\nzip64_entry\ntruncated_headers\nzip_slip_rejection\nconcurrent_temp_dirs\n");
		return 0;
	}
	if (strcmp(argv[1], "valid_entries") == 0) {
		test_valid_entries();
	} else if (strcmp(argv[1], "zip64_entry") == 0) {
		test_zip64_entry();
	} else if (strcmp(argv[1], "truncated_headers") == 0) {
		test_truncated_headers();
	} else if (strcmp(argv[1], "zip_slip_rejection") == 0) {
		test_zip_slip_rejection();
	} else if (strcmp(argv[1], "concurrent_temp_dirs") == 0) {
		test_concurrent_temp_dirs();
	} else {
		fprintf(stderr, "unknown scenario: %s\n", argv[1]);
		return 2;
	}
	return 0;
}
