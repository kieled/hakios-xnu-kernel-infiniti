/*
 * zipread.h (Enable Installer, 2026-11-21): reading single files out of an IPA (a zip) without unpacking it, for the
 * worker (installerd.m: the bundle id) and the SpringBoard picker (sb_installer.m: name, version, icon). Central
 * directory, ZIP64 too; stored or deflated entries. Shared as static functions: each side compiles its own copy.
 *
 * Pure-C core (usable from C host unit tests as well as Objective-C): overflow-safe EOCD/ZIP64/CD/local-header parsing,
 * Zip Slip / path-traversal validation, CRC-32 verification, and atomic mkdtemp() temp-dir creation.
 */
#ifndef HAKIOS_ZIPREAD_H
#define HAKIOS_ZIPREAD_H

#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#ifdef __OBJC__
#import <Foundation/Foundation.h>
#include <zlib.h>
#endif

static inline uint16_t zr_le16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static inline uint32_t zr_le32(const uint8_t *p) { return (uint32_t)zr_le16(p) | ((uint32_t)zr_le16(p + 2) << 16); }
static inline uint64_t zr_le64(const uint8_t *p) { return (uint64_t)zr_le32(p) | ((uint64_t)zr_le32(p + 4) << 32); }

/* IEEE 802.3 CRC-32 (matches zlib crc32; zero external library dependency for pure-C callers/tests). */
static inline uint32_t zr_crc32_update(uint32_t crc, const uint8_t *buf, size_t len)
{
	uint32_t c = ~crc;
	for (size_t i = 0; i < len; i++) {
		c ^= buf[i];
		for (int b = 0; b < 8; b++) {
			c = (c >> 1) ^ (0xedb88320u & (uint32_t)(-(int32_t)(c & 1u)));
		}
	}
	return ~c;
}

/*
 * Validate that a zip entry path or relative symlink target cannot escape its extraction root:
 * - non-empty, no embedded NUL, no backslash '\', no leading '/' (absolute path)
 * - no path component equal to ".." (prevents Zip Slip & chained relative symlink escapes)
 */
static inline bool zr_path_is_safe(const char *name, size_t len)
{
	if (name == NULL || len == 0 || name[0] == '/') return false;
	size_t seg_start = 0;
	for (size_t i = 0; i <= len; i++) {
		if (i < len) {
			unsigned char ch = (unsigned char)name[i];
			if (ch == '\0' || ch == '\\') return false;
		}
		if (i == len || name[i] == '/') {
			size_t seg_len = i - seg_start;
			if (seg_len == 2 && name[seg_start] == '.' && name[seg_start + 1] == '.') {
				return false;
			}
			seg_start = i + 1;
		}
	}
	return true;
}

/*
 * Atomically create an exclusive 0700 temporary directory under `base_dir` using mkdtemp().
 * Eliminates predictable-path /var/tmp race conditions and concurrent unpack collisions.
 */
static inline int zr_make_temp_dir(const char *base_dir, const char *prefix, char *out_buf, size_t out_cap)
{
	if (base_dir == NULL || prefix == NULL || out_buf == NULL || out_cap == 0) {
		errno = EINVAL;
		return -1;
	}
	int n = snprintf(out_buf, out_cap, "%s/%s-XXXXXX", base_dir, prefix);
	if (n <= 0 || (size_t)n >= out_cap) {
		errno = ENAMETOOLONG;
		return -1;
	}
	if (mkdtemp(out_buf) == NULL) {
		return -1;
	}
	(void)chmod(out_buf, 0700);
	return 0;
}

struct zr_entry {
	const char *name;
	uint16_t name_len;
	uint16_t made_by;
	uint16_t flags;
	uint16_t method;
	uint32_t crc;
	uint32_t ext_attr;
	uint64_t csize;
	uint64_t usize;
	uint64_t local_off;
	uint64_t data_off;
	bool has_local;
};

/* Locate EOCD (and ZIP64 EOCD if present) with overflow-safe bounds checks. Returns true on success. */
static inline bool zr_find_eocd(const uint8_t *z, size_t size, uint64_t *cd_off_out, uint64_t *count_out)
{
	if (z == NULL || size < 22 || cd_off_out == NULL || count_out == NULL) return false;
	size_t min_off = size > 22 + 65535 ? size - 22 - 65535 : 0;
	size_t eocd = 0;
	bool found = false;
	for (size_t i = size - 22; ; i--) {
		if (zr_le32(z + i) == 0x06054b50u) {
			uint16_t comment_len = zr_le16(z + i + 20);
			if (i + 22 + (size_t)comment_len == size) {
				eocd = i;
				found = true;
				break;
			}
			if (!found) {
				/* Keep first signature hit as fallback for archives with trailing padding */
				eocd = i;
				found = true;
			}
		}
		if (i == min_off) break;
	}
	if (!found) return false;

	uint64_t count = zr_le16(z + eocd + 10);
	uint64_t cd = zr_le32(z + eocd + 16);
	if ((cd == 0xffffffffu || count == 0xffffu) && eocd >= 20 && zr_le32(z + eocd - 20) == 0x07064b50u) {
		uint64_t z64 = zr_le64(z + eocd - 20 + 8);
		if (z64 <= (uint64_t)size && (uint64_t)size - z64 >= 56 && zr_le32(z + z64) == 0x06064b50u) {
			count = zr_le64(z + z64 + 32);
			cd = zr_le64(z + z64 + 48);
		}
	}
	if (cd > (uint64_t)size) return false;
	*cd_off_out = cd;
	*count_out = count;
	return true;
}

/*
 * Parse one Central Directory entry at `*pos_io` and advance `*pos_io` to the next entry.
 * Performs overflow-safe validation of CD record, ZIP64 extra field bounds, and Local File Header.
 * Returns true if the CD record is structurally valid; false on truncation/corruption.
 */
static inline bool zr_iter_next(const uint8_t *z, size_t size, uint64_t *pos_io, struct zr_entry *out)
{
	if (z == NULL || pos_io == NULL || out == NULL) return false;
	uint64_t p = *pos_io;
	if (p > (uint64_t)size || (uint64_t)size - p < 46) return false;
	if (zr_le32(z + p) != 0x02014b50u) return false;

	uint16_t made = zr_le16(z + p + 4);
	uint16_t flags = zr_le16(z + p + 8);
	uint16_t method = zr_le16(z + p + 10);
	uint32_t crc = zr_le32(z + p + 16);
	uint64_t csize = zr_le32(z + p + 20);
	uint64_t usize = zr_le32(z + p + 24);
	uint16_t nlen = zr_le16(z + p + 28);
	uint16_t xlen = zr_le16(z + p + 30);
	uint16_t clen = zr_le16(z + p + 32);
	uint32_t ext = zr_le32(z + p + 38);
	uint64_t local = zr_le32(z + p + 42);

	uint64_t var_len = (uint64_t)nlen + (uint64_t)xlen + (uint64_t)clen;
	if (var_len > (uint64_t)size - p - 46) return false;

	uint64_t xend = p + 46 + (uint64_t)nlen + (uint64_t)xlen;
	for (uint64_t x = p + 46 + (uint64_t)nlen; x <= xend && xend - x >= 4; ) {
		uint16_t id = zr_le16(z + x);
		uint16_t flen = zr_le16(z + x + 2);
		if ((uint64_t)flen > xend - (x + 4)) break;
		uint64_t fend = x + 4 + (uint64_t)flen;
		if (id == 0x0001u) {
			uint64_t q = x + 4;
			if (usize == 0xffffffffu) {
				if (fend - q < 8) return false;
				usize = zr_le64(z + q);
				q += 8;
			}
			if (csize == 0xffffffffu) {
				if (fend - q < 8) return false;
				csize = zr_le64(z + q);
				q += 8;
			}
			if (local == 0xffffffffu) {
				if (fend - q < 8) return false;
				local = zr_le64(z + q);
			}
		}
		x = fend;
	}

	memset(out, 0, sizeof(*out));
	out->name = (const char *)(z + p + 46);
	out->name_len = nlen;
	out->made_by = made;
	out->flags = flags;
	out->method = method;
	out->crc = crc;
	out->ext_attr = ext;
	out->csize = csize;
	out->usize = usize;
	out->local_off = local;

	if (local <= (uint64_t)size && (uint64_t)size - local >= 30 && zr_le32(z + local) == 0x04034b50u) {
		uint64_t lhdr = 30ULL + (uint64_t)zr_le16(z + local + 26) + (uint64_t)zr_le16(z + local + 28);
		if (lhdr <= (uint64_t)size - local) {
			uint64_t data_off = local + lhdr;
			if (csize <= (uint64_t)size - data_off) {
				out->data_off = data_off;
				out->has_local = true;
			}
		}
	}

	*pos_io = p + 46 + var_len;
	return true;
}

/* Extract a stored (method 0) entry into `out[0..out_cap]` with Zip Slip and CRC-32 checks. */
static inline int zr_extract_stored(const uint8_t *z, size_t size, const struct zr_entry *e, uint8_t *out, size_t out_cap)
{
	if (z == NULL || e == NULL || out == NULL) return -1;
	if (!zr_path_is_safe(e->name, e->name_len)) return -1;
	if (!e->has_local || (e->flags & 1u) != 0 || e->method != 0) return -1;
	if (e->csize != e->usize || e->usize > (uint64_t)out_cap) return -1;
	if (e->data_off > (uint64_t)size || e->csize > (uint64_t)size - e->data_off) return -1;
	const uint8_t *src = z + e->data_off;
	if (zr_crc32_update(0, src, (size_t)e->usize) != e->crc) return -1;
	if (e->usize > 0) memcpy(out, src, (size_t)e->usize);
	return 0;
}

#ifdef __OBJC__

/* the files of the zip at `path` that `want` takes (name, uncompressed size), at most `max` of them: name -> contents */
static NSDictionary *zip_read(NSString *path, BOOL (^want)(NSString *name, uint64_t size), NSUInteger max)
{
	NSMutableDictionary *out = [NSMutableDictionary dictionary];
	int fd = open(path.fileSystemRepresentation, O_RDONLY);
	if (fd < 0) return out;
	struct stat st;
	if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) || st.st_size < 22) { close(fd); return out; }
	size_t size = (size_t)st.st_size;
	const uint8_t *z = mmap(NULL, size, PROT_READ, MAP_PRIVATE, fd, 0);
	close(fd);
	if (z == MAP_FAILED) return out;

	uint64_t cd = 0, count = 0;
	if (zr_find_eocd(z, size, &cd, &count)) {
		uint64_t p = cd;
		for (uint64_t n = 0; n < count && out.count < max; n++) {
			struct zr_entry e;
			if (!zr_iter_next(z, size, &p, &e)) break;
			if (!zr_path_is_safe(e.name, e.name_len)) continue;
			if ((e.flags & 1u) != 0 || !e.has_local) continue;
			if (e.usize >= (64ULL << 20) || e.csize > (64ULL << 20)) continue;
			NSString *name = [[NSString alloc] initWithBytes:e.name length:e.name_len encoding:NSUTF8StringEncoding];
			if (name != nil && want(name, e.usize)) {
				NSMutableData *d = [NSMutableData dataWithLength:(NSUInteger)e.usize];
				BOOL ok = NO;
				if (e.method == 0 && e.csize == e.usize) {
					if (e.usize > 0) memcpy(d.mutableBytes, z + e.data_off, (size_t)e.usize);
					uLong got = crc32(0, d.bytes, (uInt)e.usize);
					ok = ((uint32_t)got == e.crc);
				} else if (e.method == 8) {
					z_stream s;
					memset(&s, 0, sizeof s);
					if (inflateInit2(&s, -15) == Z_OK) {
						s.next_in = (Bytef *)(z + e.data_off);
						s.avail_in = (uInt)e.csize;
						s.next_out = d.mutableBytes;
						s.avail_out = (uInt)e.usize;
						int r = inflate(&s, Z_FINISH);
						ok = (r == Z_STREAM_END) && s.total_out == e.usize;
						inflateEnd(&s);
						if (ok) {
							uLong got = crc32(0, d.bytes, (uInt)e.usize);
							ok = ((uint32_t)got == e.crc);
						}
					}
				}
				if (ok) out[name] = d;
			}
		}
	}
	munmap((void *)z, size);
	return out;
}

/* Payload/NAME.app/FILE (directly in the app bundle): FILE, else nil */
static NSString *zip_app_file(NSString *name)
{
	if (name.length == 0) return nil;
	const char *utf8 = name.UTF8String;
	if (utf8 == NULL || !zr_path_is_safe(utf8, strlen(utf8))) return nil;
	NSArray *parts = [name componentsSeparatedByString:@"/"];
	if (parts.count == 3 &&
	    [parts[0] isEqualToString:@"Payload"] &&
	    [parts[1] hasSuffix:@".app"] &&
	    [parts[1] length] > 4 &&
	    ![parts[1] hasPrefix:@"."] &&
	    [parts[2] length] > 0 &&
	    ![parts[2] isEqualToString:@"."]) {
		return parts[2];
	}
	return nil;
}

/* the app's Info.plist */
static NSDictionary *ipa_info(NSString *path)
{
	NSDictionary *f = zip_read(path, ^BOOL(NSString *n, uint64_t s) {
		(void)s;
		return [zip_app_file(n) isEqualToString:@"Info.plist"];
	}, 1);
	NSData *d = f.allValues.firstObject;
	id p = d ? [NSPropertyListSerialization propertyListWithData:d options:0 format:NULL error:nil] : nil;
	return [p isKindOfClass:[NSDictionary class]] ? p : nil;
}

#endif /* __OBJC__ */

#endif /* HAKIOS_ZIPREAD_H */
