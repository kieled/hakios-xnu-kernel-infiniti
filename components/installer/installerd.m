/*
 * installerd, built into the system (2026-11-24; was Enable Installer's helper on 16.5), /hakios/bin/installerd, 2.0 (2026-11-21).
 *
 *   installerd serve            the root daemon (launchd job com.ioshyper.installerd): socket SOCKET_PATH, SpringBoard
 *                               only; a request is one line "INSTALL /path/to/file.ipa", the answer the worker's lines
 *   installerd install FILE     the worker (run by the daemon, as root), lines on standard output:
 *                                 progress PERCENT TEXT / done BUNDLEID / error TEXT
 *
 * WITHOUT installd, as TrollStore installs: 1.5-1.8 handed the IPA to installd (LSApplicationWorkspace), whose signature
 * check crashes on this port -- SIGSEGV in Security under -[... performValidationWithError:] (InstalledContentLibrary's
 * verifier, set up with setAllowAdhocSigning:/setValidateResources:/setVerifyTrustCachePresence:), on an uninitialised
 * object, for a developer-signed and for an ad hoc-signed app alike. So the worker:
 *   1. reads the bundle id from Payload/NAME.app/Info.plist in the zip (its own reader),
 *   2. unpacks the IPA into a temporary folder (its own unzip since 11-26: iOS 27's /var/jb has no unzip/ldid/uicache),
 *   3. only if /var/jb/usr/bin/ldid is there: takes the provisioning profiles out and signs every Mach-O again ad hoc
 *      (deepest first, each keeping its entitlements); else the app keeps its own signatures (the kernel takes any),
 *   4. puts the .app into an app bundle container, /var/containers/Bundle/Application/UUID (the same one again when the
 *      app is already installed: an update),
 *   5. registers it as uicache -p / TrollStore do, built in since 11-26 (register_app: LaunchServices + the data, plug-in
 *      and group containers through MobileContainerManager),
 *   6. writes the bundle id into /var/mobile/Library/Preferences/com.ioshyper.installer.plist (Apps), which tells persist
 *      (jb-persist.sh) to keep that bundle on the computer and register it again after a reboot (/var is in memory).
 */
#include <fts.h>
#import <Foundation/Foundation.h>
#include <dlfcn.h>
#include <mach-o/dyld.h>
#include <signal.h>
/* (libproc.h is not in the iOS SDK; libSystem has both) */
extern int proc_listallpids(void *buffer, int buffersize);
extern int proc_name(int pid, void *buffer, uint32_t buffersize);
#include <objc/message.h>
#include <errno.h>
#include <fcntl.h>
#include <spawn.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>
#include <zlib.h>
#include "zipread.h"

static inline BOOL installerd_is_chinese(void)
{
	static dispatch_once_t once;
	static BOOL chinese;
	dispatch_once(&once, ^{
		NSArray *languages = nil;
		if (geteuid() == 0) {
			languages = [NSDictionary dictionaryWithContentsOfFile:
			    @"/var/mobile/Library/Preferences/.GlobalPreferences.plist"][@"AppleLanguages"];
		}
		if (![languages isKindOfClass:[NSArray class]] || languages.count == 0) {
			languages = NSLocale.preferredLanguages;
		}
		chinese = [[languages.firstObject description] hasPrefix:@"zh"];
	});
	return chinese;
}
#define HTEXTC(zh, en) (installerd_is_chinese() ? (zh) : (en))

extern char **environ;
int proc_pidpath(int pid, void *buffer, uint32_t buffersize);
#ifndef LOCAL_PEERPID
#define LOCAL_PEERPID 0x002
#endif

#define SOCKET_PATH "/var/run/com.ioshyper.installerd.sock"
#define SELF "/hakios/bin/installerd"
#define LIST @"/var/mobile/Library/Preferences/com.ioshyper.installer.plist"
#define APPS @"/var/containers/Bundle/Application"

static void say(const char *fmt, ...)
{
	char buf[800];
	va_list ap;
	va_start(ap, fmt);
	int n = snprintf(buf, sizeof buf, "installerd: ");
	n += vsnprintf(buf + n, sizeof buf - n - 2, fmt, ap);
	va_end(ap);
	if (n > (int)sizeof buf - 2) n = sizeof buf - 2;
	buf[n++] = '\n';
	int fd = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (fd >= 0) { write(fd, buf, n); close(fd); }
}

/* progress lines; a GET (download + decrypt + install) maps install()'s own 0-100 into its last part */
static int g_prog_base = 0, g_prog_span = 100;
static void prog(int pct, const char *text)
{
	printf("progress %d %s\n", g_prog_base + pct * g_prog_span / 100, text);
}

/* the IPA's Info.plist: ipa_info() of zipread.h (shared with the SpringBoard part) */

/* ---- helpers ---- */

/* run a program, wait; its standard output to `out` (a file) or to ours on standard error */
static int run(NSArray *args, NSString *out)
{
	posix_spawn_file_actions_t fa;
	posix_spawn_file_actions_init(&fa);
	if (out) posix_spawn_file_actions_addopen(&fa, 1, out.fileSystemRepresentation, O_WRONLY | O_CREAT | O_TRUNC, 0644);
	else posix_spawn_file_actions_adddup2(&fa, 2, 1);
	char *argv[args.count + 1];
	for (NSUInteger i = 0; i < args.count; i++) argv[i] = (char *)[args[i] fileSystemRepresentation];
	argv[args.count] = NULL;
	pid_t pid;
	int r = posix_spawn(&pid, argv[0], &fa, NULL, argv, environ);
	posix_spawn_file_actions_destroy(&fa);
	if (r != 0) {
		fprintf(stderr, "installerd: cannot start %s: %s\n", argv[0], strerror(r));
		return -1;
	}
	int st = 0;
	waitpid(pid, &st, 0);
	return WIFEXITED(st) ? WEXITSTATUS(st) : 128 + WTERMSIG(st);
}

static BOOL is_macho(NSString *path)
{
	int fd = open(path.fileSystemRepresentation, O_RDONLY);
	if (fd < 0) return NO;
	uint32_t m = 0;
	ssize_t n = read(fd, &m, 4);
	close(fd);
	return n == 4 && (m == 0xfeedfacf || m == 0xcffaedfe || m == 0xcafebabe || m == 0xbebafeca);
}

/* ---- built in (2026-11-26, iOS 27): no unzip, ldid or uicache in 27's /var/jb ("Could not unpack the IPA (unzip -1)":
   posix_spawn of /var/jb/usr/bin/unzip, ENOENT) ---- */

/* a zip entry's name or relative symlink target that stays strictly inside the extraction root */
static BOOL safe_name(NSString *n)
{
	if (n.length == 0) return NO;
	const char *u = n.UTF8String;
	return u != NULL && zr_path_is_safe(u, strlen(u));
}

/* unpack a small entry (e.g., symlink target <= 1024 bytes) directly into memory with CRC-32 verification (no temp file) */
static int unpack_to_buf(const uint8_t *in, uint64_t csize, uint64_t usize, uint16_t method, uint32_t want,
    uint8_t *out, size_t out_cap)
{
	if (usize > (uint64_t)out_cap || csize > (64ULL << 20)) return -1;
	if (method == 0) {
		if (csize != usize) return -1;
		if (usize > 0) memcpy(out, in, (size_t)usize);
		return (uint32_t)crc32(0, out, (uInt)usize) == want ? 0 : -1;
	}
	if (method != 8) return -1;
	z_stream s;
	memset(&s, 0, sizeof s);
	if (inflateInit2(&s, -15) != Z_OK) return -1;
	s.next_in = (Bytef *)in;
	s.avail_in = (uInt)csize;
	s.next_out = out;
	s.avail_out = (uInt)usize;
	int r = inflate(&s, Z_FINISH);
	uLong total = s.total_out;
	inflateEnd(&s);
	if (r != Z_STREAM_END || total != usize) return -1;
	return (uint32_t)crc32(0, out, (uInt)usize) == want ? 0 : -1;
}

static int write_all(int fd, const uint8_t *p, size_t n)
{
	while (n > 0) {
		ssize_t w = write(fd, p, n > (1u << 30) ? (1u << 30) : n);
		if (w <= 0) return -1;
		p += w;
		n -= (size_t)w;
	}
	return 0;
}

/* one entry's data (stored or deflated) to fd, streamed: 0 or -1. Runs on several threads at once, so the buffer is the
   call's own: a shared one mixed the entries' data, and apps were installed with damaged files (ldid then crashed on some).
   The data is checked against the zip's CRC-32 and strictly bounded by declared usize (capped at UNPACK_MAX_ENTRY_BYTES)
   inside the inflate loop so a zip bomb cannot write past usize or exhaust ramfs/disk. */
#define UNPACK_BUF              ((size_t)1 << 18)
#define UNPACK_MAX_ENTRY_BYTES  (2ULL << 30)
static int unpack_data(const uint8_t *in, uint64_t csize, uint64_t usize, uint16_t method, uint32_t want, int fd,
    uint64_t *written_out)
{
	if (written_out != NULL) *written_out = 0;
	if (usize > UNPACK_MAX_ENTRY_BYTES) return -1;
	uLong crc = crc32(0, NULL, 0);
	if (method == 0) {
		if (csize != usize) return -1;
		for (uint64_t at = 0; at < csize;) {
			uInt k = csize - at > (1u << 30) ? (1u << 30) : (uInt)(csize - at);
			crc = crc32(crc, in + at, k);
			at += k;
		}
		if ((uint32_t)crc != want) return -1;
		if (write_all(fd, in, (size_t)csize) != 0) return -1;
		if (written_out != NULL) *written_out = csize;
		return 0;
	}
	if (method != 8) return -1;
	uint8_t *out = malloc(UNPACK_BUF);
	if (out == NULL) return -1;
	z_stream s;
	memset(&s, 0, sizeof s);
	if (inflateInit2(&s, -15) != Z_OK) { free(out); return -1; }
	uint64_t left = csize;
	uint64_t total = 0;
	int r = Z_OK;
	while (r != Z_STREAM_END) {
		if (s.avail_in == 0 && left > 0) {
			uInt chunk = left > (1u << 30) ? (1u << 30) : (uInt)left;
			s.next_in = (Bytef *)in;
			s.avail_in = chunk;
			in += chunk;
			left -= chunk;
		}
		/* Allow at most min(UNPACK_BUF, remaining + 1) bytes so any 1-byte overshoot is caught BEFORE writing. */
		uint64_t remaining = usize - total;
		uInt want_out = remaining < (uint64_t)UNPACK_BUF ? (uInt)(remaining + 1u) : (uInt)UNPACK_BUF;
		s.next_out = out;
		s.avail_out = want_out;
		r = inflate(&s, Z_NO_FLUSH);
		if (r != Z_OK && r != Z_STREAM_END) break;
		uint64_t produced = (uint64_t)(want_out - s.avail_out);
		if (produced > remaining) { r = Z_DATA_ERROR; break; }
		if (produced > 0) {
			crc = crc32(crc, out, (uInt)produced);
			if (write_all(fd, out, (size_t)produced) != 0) { r = Z_ERRNO; break; }
			total += produced;
		}
		if (r == Z_OK && s.avail_in == 0 && left == 0 && s.avail_out != 0) { r = Z_DATA_ERROR; break; }  /* input ended early */
	}
	inflateEnd(&s);
	free(out);
	if (r == Z_STREAM_END && total == usize && (uint32_t)crc == want) {
		if (written_out != NULL) *written_out = total;
		return 0;
	}
	return -1;
}

/* the whole IPA into `dest` (central directory, ZIP64; stored or deflated; Unix modes; symbolic links made last, relative
   ones only, so no later entry is written through one): the number of files, or -1 with the reason on standard error */
static long zip_extract(NSString *path, NSString *dest)
{
	NSFileManager *fm = [NSFileManager defaultManager];
	int fd = open(path.fileSystemRepresentation, O_RDONLY);
	if (fd < 0) { fprintf(stderr, "installerd: unpack: cannot open the IPA: %s\n", strerror(errno)); return -1; }
	struct stat st;
	if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) || st.st_size < 22) { close(fd); fprintf(stderr, "installerd: unpack: not a zip\n"); return -1; }
	size_t size = (size_t)st.st_size;
	const uint8_t *z = mmap(NULL, size, PROT_READ, MAP_PRIVATE, fd, 0);
	close(fd);
	if (z == MAP_FAILED) { fprintf(stderr, "installerd: unpack: mmap: %s\n", strerror(errno)); return -1; }
	long files = 0;
	const char *why = NULL;
	NSMutableArray *links = [NSMutableArray array];
	NSMutableSet *dirs = [NSMutableSet set];
	typedef struct {
		uint64_t data, csize, usize;
		uint16_t method;
		uint32_t crc;
		mode_t mode;
		const char *outPath;
		const char *entryName;
	} unpack_job_t;
	size_t jobCap = 256, jobCnt = 0;
	unpack_job_t *jobs = malloc(jobCap * sizeof(*jobs));
	NSMutableArray<NSString *> *ownedStrings = [NSMutableArray array];
	if (jobs == NULL) why = "out of memory";
	uint64_t count = 0, cd = 0;
	if (why == NULL && !zr_find_eocd(z, size, &cd, &count)) why = "no zip directory";
	uint64_t p = cd;
	for (uint64_t n = 0; why == NULL && n < count; n++) {
		struct zr_entry ze;
		if (!zr_iter_next(z, size, &p, &ze)) { why = "broken zip directory"; break; }
		if (!zr_path_is_safe(ze.name, ze.name_len)) { why = "an entry with a name outside the IPA"; break; }
		NSString *name = [[NSString alloc] initWithBytes:ze.name length:ze.name_len encoding:NSUTF8StringEncoding];
		if (name == nil || !safe_name(name)) { why = "an entry with a name outside the IPA"; break; }
		if (ze.flags & 1u) { why = "encrypted entries"; break; }
		mode_t mode = (ze.made_by >> 8) == 3 ? (mode_t)(ze.ext_attr >> 16) : 0;
		NSString *out = [dest stringByAppendingPathComponent:name];
		if ([name hasSuffix:@"/"] || S_ISDIR(mode)) {
			if (![dirs containsObject:out]) {
				[dirs addObject:out];
				[fm createDirectoryAtPath:out withIntermediateDirectories:YES attributes:nil error:nil];
			}
			continue;
		}
		if (!ze.has_local) { why = "an entry past the end of the IPA"; break; }
		NSString *parent = out.stringByDeletingLastPathComponent;
		if (![dirs containsObject:parent]) {
			[dirs addObject:parent];
			[fm createDirectoryAtPath:parent withIntermediateDirectories:YES attributes:nil error:nil];
		}
		if (S_ISLNK(mode)) {
			if (ze.usize == 0 || ze.usize > 1024) { why = "a strange symbolic link"; break; }
			uint8_t target[1025] = { 0 };
			if (unpack_to_buf(z + ze.data_off, ze.csize, ze.usize, ze.method, ze.crc, target, 1024) != 0) {
				why = "a symbolic link that does not unpack";
				break;
			}
			if (!zr_path_is_safe((const char *)target, (size_t)ze.usize)) {
				why = "a symbolic link that points out of the app";
				break;
			}
			NSString *to = [[NSString alloc] initWithBytes:target length:(NSUInteger)ze.usize encoding:NSUTF8StringEncoding];
			if (to == nil || !safe_name(to)) { why = "a symbolic link that points out of the app"; break; }
			[links addObject:@[ out, to ]];
			continue;
		}
		if (jobCnt == jobCap) {
			jobCap *= 2;
			unpack_job_t *more = realloc(jobs, jobCap * sizeof(*jobs));
			if (more == NULL) { why = "out of memory"; break; }
			jobs = more;
		}
		[ownedStrings addObject:out];
		[ownedStrings addObject:name];
		jobs[jobCnt++] = (unpack_job_t){
			.data = ze.data_off, .csize = ze.csize, .usize = ze.usize, .method = ze.method, .crc = ze.crc, .mode = mode,
			.outPath = out.fileSystemRepresentation, .entryName = name.UTF8String,
		};
	}
	if (why == NULL && jobCnt > 0) {
		__block atomic_int failed = 0;
		__block _Atomic(const char *) errWhy = NULL;
		__block atomic_ullong sinceCommit = 0;
		__block atomic_long doneFiles = 0;
		dispatch_semaphore_t sem = dispatch_semaphore_create(4);
		dispatch_group_t grp = dispatch_group_create();
		dispatch_queue_t q = dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0);
		for (size_t i = 0; i < jobCnt; i++) {
			if (atomic_load(&failed)) break;
			dispatch_semaphore_wait(sem, DISPATCH_TIME_FOREVER);
			unpack_job_t jb = jobs[i];
			dispatch_group_async(grp, q, ^{
				@autoreleasepool {
					if (!atomic_load(&failed)) {
						int o = open(jb.outPath, O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW, 0644);
						if (o < 0) {
							fprintf(stderr, "installerd: unpack: %s: %s\n", jb.entryName, strerror(errno));
							const char *expected = NULL;
							atomic_compare_exchange_strong(&errWhy, &expected, "a file that cannot be written");
							atomic_store(&failed, 1);
						} else {
							uint64_t written = 0;
							int r = unpack_data(z + jb.data, jb.csize, jb.usize, jb.method, jb.crc, o, &written);
							mode_t perm = (jb.mode & 0111) ? 0755 : 0644;
							fchmod(o, perm);
							close(o);
							if (r != 0) {
								unlink(jb.outPath);
								fprintf(stderr, "installerd: unpack: %s (method %u) does not unpack\n", jb.entryName, jb.method);
								const char *expected = NULL;
								atomic_compare_exchange_strong(&errWhy, &expected, "an entry that does not unpack");
								atomic_store(&failed, 1);
							} else {
								if ((perm & 0111) == 0 && is_macho(@(jb.outPath))) chmod(jb.outPath, 0755);
								atomic_fetch_add(&doneFiles, 1);
								/* Keep 64 MB ramfs-flash commit pacing using verified written bytes (harmless no-op on RAM-only boots) */
								unsigned long long acc = atomic_fetch_add(&sinceCommit, (unsigned long long)written) + (unsigned long long)written;
								if (acc >= (64u << 20) && atomic_exchange(&sinceCommit, 0) >= (64u << 20)) {
									int one = 1;
									sysctlbyname("kern.ramfs_flash_commit", NULL, NULL, &one, sizeof(one));
								}
							}
						}
					}
				}
				dispatch_semaphore_signal(sem);
			});
		}
		dispatch_group_wait(grp, DISPATCH_TIME_FOREVER);
		if (atomic_load(&failed)) {
			const char *ew = atomic_load(&errWhy);
			why = ew ?: "unpack failed";
		}
		files = atomic_load(&doneFiles);
	}
	free(jobs);
	for (NSArray *l in links) {
		if (why == NULL && symlink([l[1] fileSystemRepresentation], [l[0] fileSystemRepresentation]) != 0) why = "a symbolic link that cannot be made";
	}
	munmap((void *)z, size);
	if (why != NULL) {
		fprintf(stderr, "installerd: unpack: %s\n", why);
		return -1;
	}
	return files;
}

/* the entitlements in a Mach-O's code signature (arm64 slice of a fat one), or nil */
static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }
static NSData *raw_entitlements_blob(NSString *path)
{
	NSData *d = [NSData dataWithContentsOfFile:path options:NSDataReadingMappedIfSafe error:nil];
	const uint8_t *b = d.bytes;
	size_t n = d.length;
	if (n < 32) return nil;
	uint64_t off = 0;
	if (be32(b) == 0xcafebabe) {
		uint32_t nfat = be32(b + 4);
		off = UINT64_MAX;
		for (uint32_t i = 0; i < nfat && 8 + (uint64_t)i * 20 + 20 <= n; i++) {
			const uint8_t *a = b + 8 + i * 20;
			if (be32(a) == 0x0100000c) { off = be32(a + 8); break; }       /* CPU_TYPE_ARM64 */
		}
		if (off == UINT64_MAX || off + 32 > n) return nil;
	}
	const uint8_t *m = b + off;
	if (zr_le32(m) != 0xfeedfacf) return nil;
	uint32_t ncmds = zr_le32(m + 16);
	uint64_t lc = off + 32;
	for (uint32_t i = 0; i < ncmds && lc <= n && n - lc >= 8; i++) {
		uint32_t cmd = zr_le32(b + lc), cmdsize = zr_le32(b + lc + 4);
		if (cmdsize < 8 || cmdsize > n - lc) return nil;
		if (cmd == 0x1d && cmdsize >= 16) {                                 /* LC_CODE_SIGNATURE */
			uint64_t sigoff = zr_le32(b + lc + 8), sigsize = zr_le32(b + lc + 12);
			if (sigoff > n - off) return nil;
			uint64_t sig = off + sigoff;
			if (sigsize < 12 || sigsize > n - sig || be32(b + sig) != 0xfade0cc0) return nil;
			uint32_t blobs = be32(b + sig + 8);
			for (uint32_t k = 0; k < blobs && (uint64_t)k * 8 + 20 <= sigsize; k++) {
				uint32_t type = be32(b + sig + 12 + k * 8), at = be32(b + sig + 12 + k * 8 + 4);
				if (type != 5 || at > sigsize || sigsize - at < 8) continue;  /* CSSLOT_ENTITLEMENTS */
				const uint8_t *e = b + sig + at;
				uint32_t len = be32(e + 4);
				if (be32(e) != 0xfade7171 || len < 8 || len > sigsize - at) return nil;
				return [NSData dataWithBytes:e + 8 length:len - 8];
			}
			return nil;
		}
		lc += cmdsize;
	}
	return nil;
}

static NSDictionary *entitlements_of(NSString *path)
{
	NSData *blob = raw_entitlements_blob(path);
	if (blob == nil || blob.length == 0) return nil;
	id plist = [NSPropertyListSerialization propertyListWithData:blob options:0 format:NULL error:nil];
	return [plist isKindOfClass:[NSDictionary class]] ? plist : nil;
}

/* ---- registration with LaunchServices, as uicache -p / TrollStore do (data, plug-in and group containers through
   MobileContainerManager; LSApplicationWorkspace registerApplicationDictionary:, entitlement
   com.apple.lsapplicationworkspace.rebuildappdatabases) ---- */
@interface NSObject (HakiosInstall)
+ (id)defaultWorkspace;
- (BOOL)registerApplicationDictionary:(NSDictionary *)dict;
+ (id)containerWithIdentifier:(NSString *)identifier createIfNecessary:(BOOL)create existed:(BOOL *)existed error:(NSError **)error;
- (NSURL *)url;
@end

static NSString *container_path(NSString *cls, NSString *identifier)
{
	Class c = NSClassFromString(cls);
	if (c == Nil || identifier.length == 0) return nil;
	NSError *e = nil;
	BOOL existed = NO;
	id container = [c containerWithIdentifier:identifier createIfNecessary:YES existed:&existed error:&e];
	if (container == nil) {
		fprintf(stderr, "installerd: %s %s: %s\n", cls.UTF8String, identifier.UTF8String, e.description.UTF8String);
		return nil;
	}
	return [container url].path;
}

static BOOL is_containerized(NSDictionary *ent)
{
	if ([ent[@"com.apple.private.security.no-container"] boolValue]) return NO;
	if ([ent[@"com.apple.private.security.no-sandbox"] boolValue]) return NO;
	id required = ent[@"com.apple.private.security.container-required"];
	if ([required isKindOfClass:[NSNumber class]] && ![required boolValue]) return NO;
	return YES;
}

/* the keys TrollStore gives LaunchServices for a bundle: app or plug-in */
static NSMutableDictionary *bundle_record(NSString *path, NSString *type, NSString *containerClass)
{
	NSDictionary *info = [NSDictionary dictionaryWithContentsOfFile:[path stringByAppendingPathComponent:@"Info.plist"]];
	NSString *bid = info[@"CFBundleIdentifier"], *exe = info[@"CFBundleExecutable"];
	if (![bid isKindOfClass:[NSString class]]) return nil;
	NSDictionary *ent = [exe isKindOfClass:[NSString class]] ? entitlements_of([path stringByAppendingPathComponent:exe]) : nil;
	if (ent == nil) ent = @{};
	BOOL contained = is_containerized(ent);
	NSMutableDictionary *d = [NSMutableDictionary dictionary];
	d[@"ApplicationType"] = type;
	d[@"CFBundleIdentifier"] = bid;
	d[@"CodeInfoIdentifier"] = bid;
	d[@"CompatibilityState"] = @0;
	d[@"Entitlements"] = ent;
	d[@"IsContainerized"] = @(contained);
	d[@"Path"] = path;
	d[@"SignerOrganization"] = @"Apple Inc.";
	d[@"SignatureVersion"] = @132352;
	d[@"SignerIdentity"] = @"Apple iPhone OS Application Signing";
	d[@"IsAdHocSigned"] = @YES;
	d[@"LSInstallType"] = @1;
	d[@"HasMIDBasedSINF"] = @0;
	d[@"MissingSINF"] = @0;
	d[@"FamilyID"] = @0;
	d[@"IsOnDemandInstallCapable"] = @0;
	NSString *container = container_path(containerClass, bid);
	if (container != nil) {
		d[@"Container"] = container;
		if (contained) {
			d[@"EnvironmentVariables"] = @{ @"CFFIXED_USER_HOME": container, @"HOME": container,
			    @"TMPDIR": [container stringByAppendingPathComponent:@"tmp"] };
		}
	}
	NSArray *groups = ent[@"com.apple.security.application-groups"];
	if ([groups isKindOfClass:[NSArray class]] && groups.count > 0) {
		NSMutableDictionary *gc = [NSMutableDictionary dictionary];
		for (NSString *g in groups) {
			NSString *gp = [g isKindOfClass:[NSString class]] ? container_path(@"MCMSharedDataContainer", g) : nil;
			if (gp != nil) gc[g] = gp;
		}
		d[@"GroupContainers"] = gc;
	}
	return d;
}

static int register_app_once(NSString *app, NSString *bid);

/*
 * 0 registered, else 1 with the reason on standard error. (2026-12-07) Refused, an app with ExtensionKit extensions
 * (Extensions/) is registered again without them -- the folder renamed Extensions.hakios-off -- after lsd has had a few
 * seconds to start again (it may have stopped itself on them): Fortnite's BackgroundInstaller.appex.
 */
static int register_app(NSString *app, NSString *bid)
{
	/*
	 * (16:20) not tried with them first: lsd stopped itself on Fortnite's in the middle of a registration, and its
	 * database's rebuild at the next boots hung on the same bundle -- the Apple logo for good, until the app was moved out
	 */
	NSFileManager *fm = [NSFileManager defaultManager];
	NSString *ext = [app stringByAppendingPathComponent:@"Extensions"];
	BOOL dir = NO;
	if ([fm fileExistsAtPath:ext isDirectory:&dir] && dir) {
		NSString *off = [app stringByAppendingPathComponent:@"Extensions.hakios-off"];
		[fm removeItemAtPath:off error:nil];
		NSError *err = nil;
		if (![fm moveItemAtPath:ext toPath:off error:&err]) {
			fprintf(stderr, "installerd: Extensions not moved aside: %s\n", err.localizedDescription.UTF8String);
			return 1;
		}
		fprintf(stderr, "installerd: %s: its ExtensionKit extensions (Extensions/) left out of the registration (Extensions.hakios-off)\n",
		    bid.UTF8String);
	}
	return register_app_once(app, bid);
}

static int register_app_once(NSString *app, NSString *bid)
{
	dlopen("/System/Library/PrivateFrameworks/MobileContainerManager.framework/MobileContainerManager", RTLD_NOW);
	dlopen("/System/Library/Frameworks/CoreServices.framework/CoreServices", RTLD_NOW);
	/* ("User": what installd registers an app in /var/containers/Bundle as -- Xcode's too; TrollStore's "System" was for
	   the old call) */
	NSMutableDictionary *d = bundle_record(app, @"User", @"MCMAppDataContainer");
	if (d == nil) { fprintf(stderr, "installerd: register: no bundle id in the app's Info.plist\n"); return 1; }
	d[@"IsDeletable"] = @YES;
	d[@"BundleContainer"] = app.stringByDeletingLastPathComponent;
	NSMutableDictionary *plugins = [NSMutableDictionary dictionary];
	/*
	 * (2026-12-07, Fortnite) and the ExtensionKit ones in Extensions/ (its BackgroundInstaller.appex): with only PlugIns/
	 * described, lsd met a bundle it had no record for and stopped itself (CFAutorelease of NULL, signal 5) -- every time
	 */
	for (NSString *sub in @[ @"PlugIns" ]) {
		NSString *pdir = [app stringByAppendingPathComponent:sub];
		for (NSString *n in [[NSFileManager defaultManager] contentsOfDirectoryAtPath:pdir error:nil]) {
			if (![n hasSuffix:@".appex"]) continue;
			NSMutableDictionary *pd = bundle_record([pdir stringByAppendingPathComponent:n], @"PluginKitPlugin", @"MCMPluginKitPluginDataContainer");
			if (pd == nil) continue;
			pd[@"PluginOwnerBundleID"] = bid;
			plugins[pd[@"CFBundleIdentifier"]] = pd;
		}
	}
	if (plugins.count > 0) d[@"_LSBundlePlugins"] = plugins;
	Class ws = NSClassFromString(@"LSApplicationWorkspace");
	id w = ws != Nil ? [ws defaultWorkspace] : nil;
	const char *container = d[@"Container"] != nil ? "made" : "NONE";
	/*
	 * (11-26) iOS 27 (24A437 0x186e6c7dc & 24B119 0x186d7fcb4): -[LSApplicationWorkspace registerApplicationDictionary:withObserverNotification:]
	 * (what registerApplicationDictionary:, uicache and TrollStore call) only logs and returns NO. Its successors take the same
	 * legacy dictionaries as an array, one per bundle -- the app's and each extension's -- and say why when they refuse:
	 *   - registerContainerizedApplicationWithInfoDictionaries:operationUUID:requestContext:saveObserver:registrationError:
	 *     (24B119 0x186d7d230, type encoding @56@0:8@16@24@32@40^@48 -- returns an ObjC object id, non-nil on success!)
	 *   - registerApplicationForRebuildWithInfoDictionaries:requestContext:registrationError:
	 *     (24B119 0x186d7f200, type encoding B40@0:8@16@24^@32 -- returns BOOL in w0!)
	 */
	[d removeObjectForKey:@"_LSBundlePlugins"];
	NSMutableArray *records = [NSMutableArray arrayWithObject:d];
	[records addObjectsFromArray:plugins.allValues];
	SEL contained = NSSelectorFromString(@"registerContainerizedApplicationWithInfoDictionaries:operationUUID:requestContext:saveObserver:registrationError:");
	SEL rebuild = NSSelectorFromString(@"registerApplicationForRebuildWithInfoDictionaries:requestContext:registrationError:");
	NSError *e1 = nil, *e2 = nil;
	if (w != nil && [w respondsToSelector:contained]) {
		id (*f)(id, SEL, id, id, id, id, NSError **) = (id (*)(id, SEL, id, id, id, id, NSError **))objc_msgSend;
		id res = f(w, contained, records, [NSUUID UUID], nil, nil, &e1);
		if (res != nil && e1 == nil) {
			fprintf(stderr, "installerd: registered with LaunchServices (as installd does; %lu plug-in(s), data container %s)\n",
			    (unsigned long)plugins.count, container);
			return 0;
		}
		fprintf(stderr, "installerd: register (containerized): %s\n", e1 != nil ? e1.description.UTF8String : "nil, no error");
	}
	if (w != nil && [w respondsToSelector:rebuild]) {
		BOOL (*f)(id, SEL, id, id, NSError **) = (BOOL (*)(id, SEL, id, id, NSError **))objc_msgSend;
		if (f(w, rebuild, records, nil, &e2) && e2 == nil) {
			fprintf(stderr, "installerd: registered with LaunchServices (rebuild call; %lu plug-in(s), data container %s)\n",
			    (unsigned long)plugins.count, container);
			return 0;
		}
		fprintf(stderr, "installerd: register (rebuild): %s\n", e2 != nil ? e2.description.UTF8String : "NO, no error");
	}
	if (w == nil) fprintf(stderr, "installerd: register: no LSApplicationWorkspace\n");
	fprintf(stderr, "installerd: register: LaunchServices said no (%lu plug-in(s), data container %s)\n",
	    (unsigned long)plugins.count, container);
	return 1;
}

/* (2026-11-28) the small image's own ldid first (/hakios/bin/ldid: 16.5's Procursus ldid, its libraries in /hakios/lib,
   root26-darwin.sh), then a prefix's. Not optional after all: dyld REFUSES an embedded framework with no signature at all
   ("missing code signature": Spotify's EeveeSwiftProtobuf, Stremio's MobileVLCKit -> exit reason dyld 1 at launch), even
   though the kernel takes any signature. */
static const char *ldid_path(void)
{
	static const char *const paths[] = { "/hakios/bin/ldid", "/var/jb/usr/bin/ldid" };
	for (unsigned i = 0; i < sizeof(paths) / sizeof(paths[0]); i++) {
		if (access(paths[i], X_OK) == 0)
			return paths[i];
	}
	return NULL;
}
#define LDID (ldid_path() ? ldid_path() : "/hakios/bin/ldid")

/* every Mach-O signed again ad hoc, the deepest first, each with the entitlements it had; profiles out.
   The number signed, or -1 if one failed. (11-26: only when ldid is there -- the kernel takes any signature, and none:
   kern_minimac.c miniamfi_vnode_check_signature -- else the app keeps its own.) */
static int fakesign(NSString *app, NSString *tmp)
{
	NSFileManager *fm = [NSFileManager defaultManager];
	NSMutableArray *machos = [NSMutableArray array];
	NSDirectoryEnumerator *en = [fm enumeratorAtPath:app];
	for (NSString *rel in en) {
		NSString *p = [app stringByAppendingPathComponent:rel];
		if ([rel.lastPathComponent isEqualToString:@"embedded.mobileprovision"]) {
			[fm removeItemAtPath:p error:nil];
			continue;
		}
		NSDictionary *a = en.fileAttributes;
		if ([a[NSFileType] isEqualToString:NSFileTypeRegular] && [a[NSFileSize] unsignedLongLongValue] > 4096 && is_macho(p))
			[machos addObject:p];
	}
	[machos sortUsingComparator:^NSComparisonResult(NSString *x, NSString *y) {
		NSUInteger a = x.pathComponents.count, b = y.pathComponents.count;
		return a > b ? NSOrderedAscending : a < b ? NSOrderedDescending : NSOrderedSame;
	}];
	NSUInteger total = machos.count;
	if (total == 0) {
		return 0;
	}
	__block atomic_int done = 0;
	__block atomic_int failed = 0;
	dispatch_semaphore_t sem = dispatch_semaphore_create(6);
	dispatch_group_t grp = dispatch_group_create();
	dispatch_queue_t q = dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0);
	dispatch_queue_t progQ = dispatch_queue_create("com.ioshyper.installerd.prog", DISPATCH_QUEUE_SERIAL);

	for (NSUInteger i = 0; i < total; i++) {
		if (atomic_load(&failed)) break;
		dispatch_semaphore_wait(sem, DISPATCH_TIME_FOREVER);
		NSString *p = machos[i];
		NSString *ent = [tmp stringByAppendingPathComponent:[NSString stringWithFormat:@"ent-%lu.plist", (unsigned long)i]];
		dispatch_group_async(grp, q, ^{
			@autoreleasepool {
				if (!atomic_load(&failed)) {
					/* Extract entitlements natively from Mach-O CS_SLOT_ENTITLEMENTS to avoid spawning ldid -e per binary */
					NSData *e = raw_entitlements_blob(p);
					BOOL has = e.length > 20 && [e writeToFile:ent atomically:NO];
					int r = run(@[ @(LDID), has ? [@"-S" stringByAppendingString:ent] : @"-S", p ], nil);
					if (has) unlink(ent.fileSystemRepresentation);
					if (r != 0) {
						fprintf(stderr, "installerd: ldid failed (%d) on %s\n", r, p.lastPathComponent.UTF8String);
						atomic_store(&failed, 1);
					} else {
						int d = atomic_fetch_add(&done, 1) + 1;
						dispatch_async(progQ, ^{
							int pct = 35 + (int)((long long)d * 35 / (long long)total);
							prog(pct, HTEXTC("正在签名", "Signing"));
						});
					}
				} else {
					unlink(ent.fileSystemRepresentation);
				}
			}
			dispatch_semaphore_signal(sem);
		});
	}
	dispatch_group_wait(grp, DISPATCH_TIME_FOREVER);
	dispatch_sync(progQ, ^{});
	if (atomic_load(&failed)) {
		return -1;
	}
	return atomic_load(&done);
}

/* the bundle container an installed copy of `bid` is in, or nil */
static NSString *container_of(NSString *bid)
{
	NSFileManager *fm = [NSFileManager defaultManager];
	for (NSString *c in [fm contentsOfDirectoryAtPath:APPS error:nil]) {
		NSString *dir = [APPS stringByAppendingPathComponent:c];
		for (NSString *n in [fm contentsOfDirectoryAtPath:dir error:nil]) {
			if (![n hasSuffix:@".app"]) continue;
			NSString *info = [[dir stringByAppendingPathComponent:n] stringByAppendingPathComponent:@"Info.plist"];
			if ([[NSDictionary dictionaryWithContentsOfFile:info][@"CFBundleIdentifier"] isEqualToString:bid]) return dir;
		}
	}
	return nil;
}

static void chown_tree(NSString *path, uid_t u, gid_t g)
{
	lchown(path.fileSystemRepresentation, u, g);
	NSDirectoryEnumerator *en = [[NSFileManager defaultManager] enumeratorAtPath:path];
	for (NSString *rel in en) lchown([path stringByAppendingPathComponent:rel].fileSystemRepresentation, u, g);
}

static void remember(NSString *bundle)
{
	NSFileManager *fm = [NSFileManager defaultManager];
	[fm createDirectoryAtPath:LIST.stringByDeletingLastPathComponent withIntermediateDirectories:YES attributes:nil error:nil];
	NSMutableDictionary *d = [NSMutableDictionary dictionaryWithContentsOfFile:LIST] ?: [NSMutableDictionary dictionary];
	NSMutableArray *apps = [NSMutableArray arrayWithArray:d[@"Apps"] ?: @[]];
	if (![apps containsObject:bundle]) [apps addObject:bundle];
	d[@"Apps"] = apps;
	[d writeToFile:LIST atomically:YES];      /* XML: persist reads it with grep */
	chown(LIST.fileSystemRepresentation, 501, 501);
}

/* (2026-11-28, owner's wish) the full names for apps whose own home-screen name (CFBundleDisplayName) is a short one:
   written into the installed copy's Info.plist before it is signed; the IPA itself and the picker's row are left as they are.
   Takes effect on (re)install. */
static void owner_name(NSString *app, NSString *bid)
{
	NSDictionary *names = @{
		@"com.robtop.geometryjump": @"Geometry Dash",   /* its own: "Geometry" */
		@"com.kiloo.subwaysurfers": @"Subway Surfers",  /* its own: "Subway Surf" */
	};
	NSString *want = names[bid];
	if (want == nil)
		return;
	NSString *plist = [app stringByAppendingPathComponent:@"Info.plist"];
	NSData *data = [NSData dataWithContentsOfFile:plist];
	NSPropertyListFormat format = NSPropertyListBinaryFormat_v1_0;
	id d = data ? [NSPropertyListSerialization propertyListWithData:data options:NSPropertyListMutableContainers format:&format
	    error:nil] : nil;
	if (![d isKindOfClass:[NSMutableDictionary class]]) {
		fprintf(stderr, "installerd: %s: Info.plist not read: name left as it is\n", bid.UTF8String);
		return;
	}
	((NSMutableDictionary *)d)[@"CFBundleDisplayName"] = want;
	NSData *out = [NSPropertyListSerialization dataWithPropertyList:d format:format options:0 error:nil];
	if (out != nil && [out writeToFile:plist atomically:YES])
		fprintf(stderr, "installerd: %s shown as \"%s\"\n", bid.UTF8String, want.UTF8String);
}

/* ---- the worker ---- */

static int install_unpacked(NSString *tmp, NSString *bidHint, int unpackErr)
{
	NSFileManager *fm = [NSFileManager defaultManager];
	NSString *payload = [tmp stringByAppendingPathComponent:@"Payload"];
	NSString *appName = nil;
	for (NSString *n in [fm contentsOfDirectoryAtPath:payload error:nil]) {
		if ([n hasSuffix:@".app"]) appName = n;
	}
	if (appName == nil) {
		printf("error Could not unpack the IPA%s\n", unpackErr < 0 ? "" : " (no Payload/*.app in it)");
		[fm removeItemAtPath:tmp error:nil];
		return 1;
	}
	NSString *app = [payload stringByAppendingPathComponent:appName];
	struct stat appSt;
	if (lstat(app.fileSystemRepresentation, &appSt) != 0 || !S_ISDIR(appSt.st_mode)) {
		printf("error Invalid app bundle in Payload\n");
		[fm removeItemAtPath:tmp error:nil];
		return 1;
	}
	NSString *bid = bidHint;
	if (![bid isKindOfClass:[NSString class]] || bid.length == 0) {
		NSDictionary *info = [NSDictionary dictionaryWithContentsOfFile:[app stringByAppendingPathComponent:@"Info.plist"]];
		bid = info[@"CFBundleIdentifier"];
	}
	if (![bid isKindOfClass:[NSString class]] || bid.length == 0) {
		printf("error This IPA has no Payload/*.app/Info.plist with a bundle identifier\n");
		[fm removeItemAtPath:tmp error:nil];
		return 1;
	}
	/* (11-28 ~23:15) owner_name() no longer called: the owner wanted the full names in the picker, not on the home screen
	   (sb_installer.m read_ipa does that now); kept for reference */
	(void)owner_name;

	if (access(LDID, X_OK) == 0) {
		prog(35, HTEXTC("正在签名", "Signing"));
		int signedCount = fakesign(app, tmp);
		fprintf(stderr, "installerd: %d Mach-O file(s) signed ad hoc in %s\n", signedCount, appName.UTF8String);
		if (signedCount <= 0) {
			printf("error Could not sign %s\n", appName.UTF8String);
			[fm removeItemAtPath:tmp error:nil];
			return 1;
		}
	} else {
		fprintf(stderr, "installerd: no %s: %s keeps its own signatures (the kernel takes any)\n", LDID, appName.UTF8String);
	}

	prog(70, HTEXTC("正在安装", "Installing"));
	NSString *container = container_of(bid);
	BOOL update = container != nil;
	if (container == nil) {
		container = [APPS stringByAppendingPathComponent:[NSUUID UUID].UUIDString];
	} else {
		for (NSString *n in [fm contentsOfDirectoryAtPath:container error:nil]) {
			if ([n hasSuffix:@".app"]) [fm removeItemAtPath:[container stringByAppendingPathComponent:n] error:nil];
		}
	}
	[fm createDirectoryAtPath:container withIntermediateDirectories:YES attributes:nil error:nil];
	NSString *dest = [container stringByAppendingPathComponent:appName];
	NSError *err = nil;
	if (![fm moveItemAtPath:app toPath:dest error:&err]) {
		printf("error Could not put the app in place: %s\n", err.localizedDescription.UTF8String);
		[fm removeItemAtPath:tmp error:nil];
		return 1;
	}
	[fm removeItemAtPath:tmp error:nil];
	/* the bundle container as installd leaves one: its metadata, owned by _installd (33), readable by all */
	NSDictionary *meta = @{ @"MCMMetadataIdentifier": bid, @"MCMMetadataContentClass": @1,
		@"MCMMetadataUUID": container.lastPathComponent, @"MCMMetadataSchemaVersion": @1, @"MCMMetadataVersion": @5 };
	[meta writeToFile:[container stringByAppendingPathComponent:@".com.apple.mobile_container_manager.metadata.plist"] atomically:YES];
	chown_tree(container, 33, 33);
	chmod(container.fileSystemRepresentation, 0755);

	prog(90, HTEXTC("正在注册", "Registering"));
	if (register_app(dest, bid) != 0) {
		printf("error The app is in place but iOS did not take it (LaunchServices)\n");
		return 1;
	}
	remember(bid);
	fprintf(stderr, "installerd: %s %s in %s\n", bid.UTF8String, update ? "updated" : "installed", container.UTF8String);
	printf("done %s\n", bid.UTF8String);
	return 0;
}

static int install(NSString *ipa)
{
	NSFileManager *fm = [NSFileManager defaultManager];
	struct stat ipaSt;
	if (ipa.length == 0 || ![ipa hasPrefix:@"/"] ||
	    [ipa rangeOfCharacterFromSet:[NSCharacterSet newlineCharacterSet]].location != NSNotFound ||
	    stat(ipa.fileSystemRepresentation, &ipaSt) != 0 || !S_ISREG(ipaSt.st_mode) ||
	    ![fm isReadableFileAtPath:ipa]) {
		printf("error Cannot read %s\n", ipa.UTF8String);
		return 1;
	}
	NSDictionary *info = ipa_info(ipa);
	NSString *bid = info[@"CFBundleIdentifier"];
	if (![bid isKindOfClass:[NSString class]] || bid.length == 0) {
		printf("error This IPA has no Payload/*.app/Info.plist with a bundle identifier\n");
		return 1;
	}
	fprintf(stderr, "installerd: %s %s\n", bid.UTF8String, [info[@"CFBundleShortVersionString"] description].UTF8String);

	prog(5, HTEXTC("正在解压", "Unpacking"));
	[fm createDirectoryAtPath:@"/var/tmp" withIntermediateDirectories:YES attributes:nil error:nil];
	char tmpBuf[256];
	if (zr_make_temp_dir("/var/tmp", "installerd", tmpBuf, sizeof(tmpBuf)) != 0) {
		printf("error Could not create temporary directory (%s)\n", strerror(errno));
		return 1;
	}
	NSString *tmp = [NSString stringWithUTF8String:tmpBuf];
	long r = zip_extract(ipa, tmp);
	fprintf(stderr, "installerd: unpacked: %ld file(s)\n", r);
	return install_unpacked(tmp, bid, r < 0 ? -1 : 0);
}

/* ---- the App Store pipeline (2026-12-01): GET = ipatool download -> unfairplay decrypt -> install() ----
 *
 * Apple-catalog apps come as FairPlay-encrypted IPAs personalized to the signed-in Apple ID. ipatool (iOS build, its own
 * keychain group) downloads one (acquiring the free license if needed); unfairplay decrypts it with a model recovered from
 * the owner's enrolled Mac (made once, from /var/hakios/enrollment.snapshot, on the first GET); install() then signs it ad
 * hoc and installs it as any IPA. The tools live on the system image (/usr/local/bin), next to sapd.
 * Never logged or echoed: the password (it arrives on the worker's standard input, not in a request line or argv here). */

#define STORE_TMP  @"/var/tmp/hakios-store"
#define MODEL_DIR  @"/var/hakios/unfairplay"
#define ENROLLMENT @"/var/hakios/enrollment.snapshot"

static NSString *tool(NSString *name)
{
	/* Prefer /hakios/bin so fast boot_b overrides take precedence over system27.apfs /usr/local/bin */
	for (NSString *dir in @[ @"/hakios/bin", @"/usr/local/bin", @"/var/hakios/bin" ]) {
		NSString *p = [dir stringByAppendingPathComponent:name];
		if (access(p.fileSystemRepresentation, X_OK) == 0) return p;
	}
	return nil;
}

static BOOL good_bundle_id(NSString *b)
{
	if (b.length == 0 || b.length > 200) return NO;
	if ([b hasPrefix:@"."] || [b hasPrefix:@"-"] || [b containsString:@".."]) return NO;
	NSCharacterSet *ok = [NSCharacterSet characterSetWithCharactersInString:
	    @"abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.-_"];
	return [b rangeOfCharacterFromSet:ok.invertedSet].location == NSNotFound;
}

/* the tools' environment: ours plus HOME (ipatool's state directory), TMPDIR (its download parts: where we can count them) */
static char **tool_env(NSString *tmpdir)
{
	NSMutableArray<NSString *> *e = [NSMutableArray array];
	BOOL home = NO;
	for (char **p = environ; *p != NULL; p++) {
		if (strncmp(*p, "TMPDIR=", 7) == 0 || strncmp(*p, "DYLD_INSERT_LIBRARIES=", 22) == 0) continue;
		if (strncmp(*p, "HOME=", 5) == 0) home = YES;
		[e addObject:@(*p)];
	}
	if (!home) [e addObject:@"HOME=/var/root"];
	if (tmpdir) [e addObject:[@"TMPDIR=" stringByAppendingString:tmpdir]];
	[e addObject:@"UNFAIRPLAY_MODEL_DIR=/var/hakios/unfairplay"];
	/* Go's File.Sync() is fcntl(F_FULLFSYNC), which this port's APFS refuses (ENOTTY): the shim turns it into fsync()
	   (components/store/fullfsync.c) */
	if (access("/hakios/lib/libhakios-fullfsync.dylib", R_OK) == 0)
		[e addObject:@"DYLD_INSERT_LIBRARIES=/hakios/lib/libhakios-fullfsync.dylib"];
	char **env = calloc(e.count + 1, sizeof(char *));
	for (NSUInteger i = 0; i < e.count; i++) env[i] = strdup(e[i].UTF8String);
	return env;
}

/* start ARGS with both output streams into the file OUT; INPUT (a secret, say) on its standard input through a pipe, or
   /dev/null; its pid, or -1 */
static pid_t start_to_file(NSArray<NSString *> *args, NSString *out, NSString *tmpdir, NSData *input)
{
	int in[2] = { -1, -1 };
	posix_spawn_file_actions_t fa;
	posix_spawn_file_actions_init(&fa);
	if (input != nil && pipe(in) == 0) {
		posix_spawn_file_actions_adddup2(&fa, in[0], 0);
		posix_spawn_file_actions_addclose(&fa, in[1]);
	} else {
		posix_spawn_file_actions_addopen(&fa, 0, "/dev/null", O_RDONLY, 0);
	}
	posix_spawn_file_actions_addopen(&fa, 1, out.fileSystemRepresentation, O_WRONLY | O_CREAT | O_TRUNC, 0600);
	posix_spawn_file_actions_adddup2(&fa, 1, 2);
	char *argv[args.count + 1];
	for (NSUInteger i = 0; i < args.count; i++) argv[i] = (char *)args[i].UTF8String;
	argv[args.count] = NULL;
	char **env = tool_env(tmpdir);
	pid_t pid;
	int r = posix_spawn(&pid, argv[0], &fa, NULL, argv, env);
	posix_spawn_file_actions_destroy(&fa);
	for (char **p = env; *p != NULL; p++) free(*p);
	free(env);
	if (in[0] >= 0) close(in[0]);
	if (in[1] >= 0) {
		if (r == 0) write_all(in[1], (const uint8_t *)input.bytes, input.length);
		close(in[1]);
	}
	return r == 0 ? pid : -1;
}

static int wait_status(int st) { return WIFEXITED(st) ? WEXITSTATUS(st) : 128 + WTERMSIG(st); }

/* run to the end, INPUT (or nothing) on its standard input; both its streams returned in *OUTPUT */
static int run_capture_in(NSArray<NSString *> *args, NSData *input, NSString **output)
{
	char outBuf[] = "/var/tmp/installerd-out-XXXXXX";
	int fd = mkstemp(outBuf);
	if (fd < 0) {
		if (output) *output = @"could not create temporary output file";
		return -1;
	}
	fchmod(fd, 0600);
	close(fd);
	NSString *out = [NSString stringWithUTF8String:outBuf];
	pid_t pid = start_to_file(args, out, nil, input);
	if (pid < 0) {
		unlink(outBuf);
		if (output) *output = @"could not start the tool";
		return -1;
	}
	int st = 0;
	while (waitpid(pid, &st, 0) < 0 && errno == EINTR) {}
	if (output) {
		/* (12-13) not only valid UTF-8: one stray byte made the whole answer "" -> "unknown error" */
		NSData *d = [NSData dataWithContentsOfFile:out] ?: [NSData data];
		*output = [[NSString alloc] initWithData:d encoding:NSUTF8StringEncoding] ?:
		    [[NSString alloc] initWithData:d encoding:NSISOLatin1StringEncoding] ?: @"";
	}
	unlink(outBuf);
	return wait_status(st);
}

static int run_capture(NSArray<NSString *> *args, NSString **output) { return run_capture_in(args, nil, output); }

/* ipatool --format json writes one JSON object per line: the first value of KEY in any of them */
static id json_field(NSString *output, NSString *key)
{
	for (NSString *line in [output componentsSeparatedByString:@"\n"]) {
		NSData *d = [line dataUsingEncoding:NSUTF8StringEncoding];
		id o = d.length ? [NSJSONSerialization JSONObjectWithData:d options:0 error:nil] : nil;
		if ([o isKindOfClass:[NSDictionary class]] && o[key] != nil && o[key] != [NSNull null]) return o[key];
	}
	return nil;
}

/* one line saying why a tool failed, for the store's alert */
static NSString *reason_of(NSString *output)
{
	id e = json_field(output, @"error") ?: json_field(output, @"message");
	NSString *s = [e isKindOfClass:[NSString class]] ? e : nil;
	if (s.length == 0) {
		for (NSString *line in [output componentsSeparatedByString:@"\n"]) {
			NSString *t = [line stringByTrimmingCharactersInSet:NSCharacterSet.whitespaceCharacterSet];
			if (t.length) s = t;
		}
	}
	s = [s stringByReplacingOccurrencesOfString:@"\n" withString:@" "] ?: @"";
	if (s.length == 0) s = @"unknown error";
	return s.length > 300 ? [s substringToIndex:300] : s;
}

static BOOL says_not_signed_in(NSString *o)
{
	NSString *l = o.lowercaseString;
	return [l containsString:@"not logged in"] || [l containsString:@"login required"] || [l containsString:@"auth login"] ||
	    [l containsString:@"failed to read account"] || [l containsString:@"failed to get account"] ||
	    [l containsString:@"item not found"] || [l containsString:@"password token"] || [l containsString:@"unauthorized"];
}

/* ACCOUNT: who ipatool is signed in as ("done EMAIL"), or "error needlogin" */
static int account(void)
{
	NSString *ipa = tool(@"ipatool");
	if (ipa == nil) {
		printf("error ipatool is not on this phone\n");
		return 1;
	}
	NSString *o = nil;
	int r = run_capture(@[ ipa, @"auth", @"info", @"--format", @"json", @"--non-interactive" ], &o);
	id email = json_field(o, @"email"), name = json_field(o, @"name");
	if (r == 0 && [email isKindOfClass:[NSString class]] && [email length] > 0) {
		if ([name isKindOfClass:[NSString class]] && [name length] > 0) {
			printf("name %s\n", [name UTF8String]);     /* (the store's avatar shows its initials) */
		}
		printf("done %s\n", [email UTF8String]);
		return 0;
	}
	fprintf(stderr, "installerd: account: %s\n", reason_of(o).UTF8String);
	printf("error needlogin\n");
	return 1;
}

/* LOGIN: standard input = "EMAIL\nPASSWORD\n[2FA CODE]\n". Answers "done EMAIL", "need2fa" (Apple sent a code to the
 * owner's devices: ask for it and send LOGIN again with it) or "error TEXT". */
static int login(void)
{
	NSString *ipa = tool(@"ipatool");
	if (ipa == nil) {
		printf("error ipatool is not on this phone\n");
		return 1;
	}
	NSData *in = [[NSFileHandle fileHandleWithStandardInput] readDataToEndOfFile];
	NSArray<NSString *> *f = [([[NSString alloc] initWithData:in encoding:NSUTF8StringEncoding] ?: @"") componentsSeparatedByString:@"\n"];
	NSString *email = f.count > 0 ? f[0] : @"", *pw = f.count > 1 ? f[1] : @"", *code = f.count > 2 ? f[2] : @"";
	code = [code stringByTrimmingCharactersInSet:NSCharacterSet.whitespaceCharacterSet];
	if (email.length == 0 || pw.length == 0 || [email hasPrefix:@"-"] || [code hasPrefix:@"-"]) {
		printf("error Both the Apple ID and its password are needed\n");
		return 1;
	}
	/* the password goes on ipatool's standard input (--password-stdin, our build): a command line is visible to every
	   process listing, and the boot's `ps -A` once put it into the console log */
	NSMutableArray<NSString *> *args = [@[ ipa, @"auth", @"login", @"--email", email, @"--password-stdin",
		@"--non-interactive", @"--format", @"json" ] mutableCopy];
	if (code.length > 0) [args addObjectsFromArray:@[ @"--auth-code", code ]];
	NSString *o = nil;
	int r = run_capture_in(args, [[pw stringByAppendingString:@"\n"] dataUsingEncoding:NSUTF8StringEncoding], &o);
	if (pw.length >= 3) o = [o stringByReplacingOccurrencesOfString:pw withString:@"***"];      /* (in case a tool ever echoes it) */
	pw = nil;
	[args removeAllObjects];
	id ok = json_field(o, @"success"), em = json_field(o, @"email");
	BOOL success = r == 0 && [ok respondsToSelector:@selector(boolValue)] && [ok boolValue];
	BOOL asks_code = [o.lowercaseString containsString:@"2fa code is required"] || [o.lowercaseString containsString:@"auth-code"];
	if (success && !asks_code) {
		printf("done %s\n", [em isKindOfClass:[NSString class]] ? [em UTF8String] : email.UTF8String);
		say("signed in to the App Store tools");
		return 0;
	}
	if (asks_code && code.length == 0) {
		printf("need2fa\n");
		return 0;
	}
	/* (12-13, "Couldn't Sign In: unknown error" = ipatool said nothing) what it said, for the next look: never the password
	   (replaced above), only root can read it */
	[[NSFileManager defaultManager] createDirectoryAtPath:@"/var/hakios" withIntermediateDirectories:YES
	    attributes:@{ NSFilePosixPermissions: @0700 } error:nil];
	NSString *trace = [NSString stringWithFormat:@"ipatool auth login: status %d\n%@\n", r, o ?: @""];
	[trace writeToFile:@"/var/hakios/ipatool-login.txt" atomically:YES encoding:NSUTF8StringEncoding error:nil];
	chmod("/var/hakios/ipatool-login.txt", 0600);
	NSString *words = [o stringByTrimmingCharactersInSet:NSCharacterSet.whitespaceAndNewlineCharacterSet];
	NSString *why;
	if (asks_code) {
		why = @"Apple did not accept that code";
	} else if (words.length == 0 && r > 128) {
		why = [NSString stringWithFormat:@"ipatool was stopped by the system (signal %d) before it said anything", r - 128];
	} else if (words.length == 0) {
		why = [NSString stringWithFormat:@"ipatool ended (status %d) without saying why", r];
	} else {
		why = [NSString stringWithFormat:@"%@ (ipatool status %d)", reason_of(o), r];
	}
	say("sign-in failed: %s", why.UTF8String);
	printf("error %s\n", why.UTF8String);
	return 1;
}

static int kick_appstored(void);

/* LOGOUT: revoke ipatool session, wipe cached credentials/decryption model/tmp, and restart appstored */
static int logout_account(void)
{
	NSFileManager *fm = NSFileManager.defaultManager;
	NSString *ipa = tool(@"ipatool");
	if (ipa != nil) {
		NSString *o = nil;
		(void)run_capture(@[ ipa, @"auth", @"revoke", @"--non-interactive", @"--format", @"json" ], &o);
	}
	for (NSString *p in @[
		@"/var/root/.ipatool",
		@"/var/mobile/.ipatool",
		MODEL_DIR,
		STORE_TMP,
		@"/var/mobile/Library/Preferences/com.apple.AppStore.plist"
	]) {
		[fm removeItemAtPath:p error:nil];
	}
	int k = kick_appstored();
	say("App Store account logged out and cache cleared (appstored=%d)", k);
	printf("done logged_out\n");
	return 0;
}

/* CLEARMODEL: wipe /var/hakios/unfairplay decryption model and temp staging */
static int clear_model(void)
{
	NSFileManager *fm = NSFileManager.defaultManager;
	[fm removeItemAtPath:MODEL_DIR error:nil];
	[fm removeItemAtPath:STORE_TMP error:nil];
	say("unfairplay decryption model cleared");
	printf("done cleared\n");
	return 0;
}

/* run a tool with periodic progress heartbeats so UI never looks frozen; when RESULT (may be nil) appears is said in the log */
static int run_with_progress(NSArray<NSString *> *args, NSString *logFile, NSString *tmpdir,
    int pStart, int pEnd, const char *label, NSString *result, NSString **output)
{
	NSDate *began = [NSDate date];
	pid_t pid = start_to_file(args, logFile, tmpdir, nil);
	if (pid < 0) {
		if (output) *output = @"could not start the tool";
		return -1;
	}
	int st = 0, cur = pStart, ticks = 0;
	printf("progress %d %s\n", cur, label);
	for (;;) {
		pid_t w = waitpid(pid, &st, WNOHANG);
		if (w == pid || (w < 0 && errno != EINTR)) break;
		usleep(500000);
		ticks++;
		if (result != nil && access(result.fileSystemRepresentation, F_OK) == 0) {
			say("get: unpacking began after %.1f s", -began.timeIntervalSinceNow);
			result = nil;
		}
		if (ticks % 4 == 0 && cur < pEnd) {
			cur++;
			printf("progress %d %s\n", cur, label);
		}
	}
	if (output) *output = [NSString stringWithContentsOfFile:logFile encoding:NSUTF8StringEncoding error:nil] ?: @"";
	return wait_status(st);
}

/* the decryption model: made once from the enrollment snapshot and an IPA of the same Apple ID */
static BOOL have_model(void)
{
	NSArray *items = [NSFileManager.defaultManager contentsOfDirectoryAtPath:MODEL_DIR error:nil];
	return items.count > 0;
}

/* GET BUNDLEID SIZE: download, decrypt, install. SIZE (bytes, from the catalog) only scales the download's progress. */
static int get_app(NSString *bid, long long size)
{
	NSFileManager *fm = NSFileManager.defaultManager;
	NSString *ipatool = tool(@"ipatool"), *ufp = tool(@"unfairplay");
	if (ipatool == nil || ufp == nil) {
		printf("error %s is not on this phone\n", ipatool == nil ? "ipatool" : "unfairplay");
		return 1;
	}
	if (!good_bundle_id(bid)) {
		printf("error Bad bundle identifier\n");
		return 1;
	}
	[fm createDirectoryAtPath:@"/var/tmp" withIntermediateDirectories:YES attributes:nil error:nil];
	char dirBuf[256];
	if (zr_make_temp_dir("/var/tmp", "hakios-store", dirBuf, sizeof(dirBuf)) != 0) {
		printf("error Could not create store staging directory (%s)\n", strerror(errno));
		return 1;
	}
	NSString *dir = [NSString stringWithUTF8String:dirBuf];
	NSString *log = [dir stringByAppendingPathComponent:@".ipatool.out"];

	/*
	 * 1. download (1-74 %; the parts of the ring are what each step takes for an app of 1 GB: 111, 30 and 8 s). The parts land in
	 * TMPDIR = dir, so what has arrived is the size of the folder. ipatool asks the store first, takes the file in parts, joins
	 * them (its folder of parts goes away) and writes the package once more with its licence: each said in the log with its time.
	 */
	NSDate *began = [NSDate date];
	BOOL first_said = NO, parts_seen = NO, parts_done = NO;
	long long received = 0;
	printf("progress 1 %s\n", HTEXTC("正在下载", "Downloading"));
	pid_t pid = start_to_file(@[ ipatool, @"download", @"--bundle-identifier", bid, @"--output", dir, @"--purchase",
		@"--non-interactive", @"--format", @"json" ], log, dir, nil);
	if (pid < 0) {
		printf("error %s\n", HTEXTC("无法启动下载工具 ipatool", "Could not start ipatool, the download tool"));
		return 1;
	}
	int st = 0, last = -1;
	for (;;) {
		pid_t w = waitpid(pid, &st, WNOHANG);
		if (w == pid || (w < 0 && errno != EINTR)) break;
		long long got = 0;
		BOOL parts_now = NO;
		NSDirectoryEnumerator *en = [fm enumeratorAtPath:dir];
		for (NSString *n in en) {
			if ([n hasPrefix:@".ipatool"]) continue;
			if ([n hasSuffix:@".ipatool-parts"]) parts_now = YES;
			got += [en.fileAttributes fileSize];
		}
		double after = -began.timeIntervalSinceNow;
		if (!first_said && got > 0) {
			first_said = YES;
			say("get: the store answered, first bytes after %.1f s", after);
		}
		if (parts_now) {
			parts_seen = YES;
			received = MAX(received, got);
		} else if (parts_seen && !parts_done) {
			parts_done = YES;
			say("get: received and joined after %.1f s (%lld MB)", after, received >> 20);
		}
		/* (no size from the catalog: it still moves, slower and slower) */
		int pct = size > 0 ? (int)MIN(74, 1 + got * 73 / size) : (int)(1 + 73 * got / (got + (400ll << 20)));
		if (pct > last) {       /* (never back: joining the parts and writing the package remove files) */
			printf("progress %d %s\n", pct, HTEXTC("正在下载", "Downloading"));
			last = pct;
		}
		usleep(400000);
	}
	NSString *o = [NSString stringWithContentsOfFile:log encoding:NSUTF8StringEncoding error:nil] ?: @"";
	id outPath = json_field(o, @"output");
	NSString *enc = [outPath isKindOfClass:[NSString class]] ? outPath : nil;
	if (wait_status(st) != 0 || enc == nil || ![fm fileExistsAtPath:enc]) {
		fprintf(stderr, "installerd: ipatool download %s: %s\n", bid.UTF8String, reason_of(o).UTF8String);
		printf("error %s\n", says_not_signed_in(o) ? "needlogin" : reason_of(o).UTF8String);
		[fm removeItemAtPath:dir error:nil];
		return 1;
	}
	say("downloaded %s (%lld bytes), using %s", enc.lastPathComponent.UTF8String,
	    [[fm attributesOfItemAtPath:enc error:nil] fileSize], ufp.UTF8String);

	/* 2. the decryption model, the first time (from the Mac's enrollment snapshot and this IPA) */
	if (!have_model()) {
		if (![fm fileExistsAtPath:ENROLLMENT]) {
			printf("error %s\n", HTEXTC("尚无解密模型：未找到 Mac 导出的 enrollment.snapshot 凭证文件",
			    "Cannot decrypt apps yet: enrollment.snapshot, made on a Mac, was not found"));
			[fm removeItemAtPath:dir error:nil];
			return 1;
		}
		[fm createDirectoryAtPath:MODEL_DIR withIntermediateDirectories:YES attributes:@{ NSFilePosixPermissions: @0700 } error:nil];
		chmod(MODEL_DIR.fileSystemRepresentation, 0700);
		NSString *slog = [dir stringByAppendingPathComponent:@".unfairplay-setup.out"];
		NSString *so = nil;
		int sr = run_with_progress(@[ ufp, @"setup", @"--enrollment", ENROLLMENT, @"--ipa", enc, @"--model-dir", MODEL_DIR ],
		    slog, dir, 74, 78, HTEXTC("正在准备解密", "Preparing to decrypt"), nil, &so);
		say("unfairplay setup: rc=%d %s", sr, reason_of(so).UTF8String);
		if (sr != 0 || !have_model()) {
			[fm removeItemAtPath:MODEL_DIR error:nil];
			printf("error %s%s\n", HTEXTC("解密环境初始化失败：", "Could not set up decryption: "), reason_of(so).UTF8String);
			[fm removeItemAtPath:dir error:nil];
			return 1;
		}
	}

	/* 3. decrypt & unpack directly (75-93 %), zero intermediate decrypted.ipa; fallback to --output if running old binary */
	NSString *unpackDir = [dir stringByAppendingPathComponent:@"unpacked"];
	NSString *report = [dir stringByAppendingPathComponent:@".unfairplay-report.json"];
	NSString *dlog = [dir stringByAppendingPathComponent:@".unfairplay-decrypt.out"];
	NSString *dout = nil;
	int dr = run_with_progress(@[ ufp, @"decrypt", @"--input", enc, @"--extract-dir", unpackDir, @"--report", report, @"--model", MODEL_DIR,
		@"--force" ], dlog, dir, 75, 93, HTEXTC("正在解密并展开", "Decrypting and unpacking"),
	    [unpackDir stringByAppendingPathComponent:@"Payload"], &dout);
	say("unfairplay decrypt(extract-dir): rc=%d %s", dr, reason_of(dout).UTF8String);
	if (dr == 0 && [fm fileExistsAtPath:[unpackDir stringByAppendingPathComponent:@"Payload"]]) {
		[fm removeItemAtPath:enc error:nil];
		g_prog_base = 94;
		g_prog_span = 6;
		int ir = install_unpacked(unpackDir, bid, 0);
		say("install %s (direct): rc=%d", bid.UTF8String, ir);
		[fm removeItemAtPath:dir error:nil];
		return ir;
	}
	if (dr != 0 && [dout containsString:@"unknown flag"]) {
		[fm removeItemAtPath:unpackDir error:nil];
		NSString *dec = [dir stringByAppendingPathComponent:@"decrypted.ipa"];
		dout = nil;
		dr = run_with_progress(@[ ufp, @"decrypt", @"--input", enc, @"--output", dec, @"--report", report, @"--model", MODEL_DIR,
			@"--force" ], dlog, dir, 75, 93, HTEXTC("正在解密", "Decrypting"), nil, &dout);
		say("unfairplay decrypt(fallback): rc=%d %s", dr, reason_of(dout).UTF8String);
		if (dr != 0 || ![fm fileExistsAtPath:dec]) {
			printf("error %s%s\n", HTEXTC("应用解密失败：", "Could not decrypt the app: "), reason_of(dout).UTF8String);
			[fm removeItemAtPath:dir error:nil];
			return 1;
		}
		[fm removeItemAtPath:enc error:nil];
		g_prog_base = 94;
		g_prog_span = 6;
		int ir = install(dec);
		say("install %s: rc=%d", bid.UTF8String, ir);
		[fm removeItemAtPath:dir error:nil];
		return ir;
	}
	printf("error %s%s\n", HTEXTC("应用解密失败：", "Could not decrypt the app: "), reason_of(dout).UTF8String);
	[fm removeItemAtPath:dir error:nil];
	return 1;
}

/* ---- the daemon ---- */

static BOOL from_springboard(int s)
{
	pid_t pid = 0;
	socklen_t len = sizeof(pid);
	if (getsockopt(s, SOL_LOCAL, LOCAL_PEERPID, &pid, &len) != 0 || pid <= 0) return NO;
	char path[1024] = { 0 };
	if (proc_pidpath(pid, path, sizeof(path)) <= 0) return NO;
	if (strcmp(path, "/System/Library/CoreServices/SpringBoard.app/SpringBoard") == 0) return YES;
	/* (2026-12-01) the App Store app too: our pages inside it (components/store/storepages.m) install what they offer */
	if (strcmp(path, "/Applications/AppStore.app/AppStore") == 0) return YES;
	say("refused a request from %s (pid %d)", path, pid);
	return NO;
}


/* (12-12) KICKSTORE: end appstored (SIGKILL, as its crash loop did until 12-07); launchd starts it again on demand and the
   App Store's queries reload after the reconnect ("Forcing query refresh following broker connection") -> Open */
static int kick_appstored(void)
{
	int mib[3] = { CTL_KERN, KERN_PROC, KERN_PROC_ALL };
	size_t len = 0;
	if (sysctl(mib, 3, NULL, &len, NULL, 0) != 0 || len == 0) return -1;
	len += 64 * sizeof(struct kinfo_proc);
	struct kinfo_proc *p = malloc(len);
	if (p == NULL || sysctl(mib, 3, p, &len, NULL, 0) != 0) { free(p); return -1; }
	int k = 0;
	for (size_t i = 0; i < len / sizeof *p; i++) {
		if (strcmp(p[i].kp_proc.p_comm, "appstored") == 0 && kill(p[i].kp_proc.p_pid, SIGKILL) == 0) k++;
	}
	free(p);
	return k;
}

static void serve_one(int s)
{
	struct timeval tv = { .tv_sec = 5, .tv_usec = 0 };
	setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
	char line[2048];
	ssize_t n = 0;
	while (n < (ssize_t)sizeof line - 1) {
		ssize_t r = read(s, line + n, 1);
		if (r <= 0 || line[n] == '\n') break;
		n++;
	}
	while (n > 0 && (line[n - 1] == '\r' || line[n - 1] == '\n')) n--;
	line[n] = 0;
	/*
	 * INSTALL /path.ipa        install a local IPA
	 * GET BUNDLEID SIZE        App Store: download (ipatool) + decrypt (unfairplay) + install
	 * ACCOUNT                  App Store: who the tools are signed in as
	 * LOGIN BASE64             App Store: sign in; BASE64 of "EMAIL\nPASSWORD\n[CODE]" -- handed to the worker on its
	 *                          standard input, never put in a command line or the log
	 */
	char *argv[6] = { "installerd", NULL, NULL, NULL, NULL, NULL };
	char bid[256] = "", size[32] = "0";
	NSData *secret = nil;
	if (strncmp(line, "INSTALL ", 8) == 0 && line[8] == '/') {
		argv[1] = "install";
		argv[2] = line + 8;
		say("install %s", line + 8);
	} else if (strncmp(line, "GET ", 4) == 0 && sscanf(line + 4, "%255s %31s", bid, size) >= 1 && good_bundle_id(@(bid))) {
		for (size_t i = 0; size[i] != '\0'; i++) {
			if (size[i] < '0' || size[i] > '9') { strlcpy(size, "0", sizeof(size)); break; }
		}
		argv[1] = "get";
		argv[2] = bid;
		argv[3] = size;
		say("get %s (%s bytes)", bid, size);
	} else if (strcmp(line, "KICKSTORE") == 0) {
		int k = kick_appstored();
		say("KICKSTORE: appstored ended (%d)", k);
		dprintf(s, "done %d\n", k);
		return;
	} else if (strcmp(line, "ACCOUNT") == 0) {
		argv[1] = "account";
	} else if (strcmp(line, "LOGOUT") == 0) {
		argv[1] = "logout";
		say("sign-out and cache clear requested");
	} else if (strcmp(line, "CLEARMODEL") == 0) {
		argv[1] = "clearmodel";
		say("clear decryption model requested");
	} else if (strncmp(line, "LOGIN ", 6) == 0) {
		argv[1] = "login";
		secret = [[NSData alloc] initWithBase64EncodedString:@(line + 6) options:NSDataBase64DecodingIgnoreUnknownCharacters];
		memset(line, 0, sizeof line);
		if (secret == nil) {
			dprintf(s, "error Bad sign-in request\n");
			return;
		}
		say("sign-in requested");
	} else {
		dprintf(s, "error Unknown request\n");
		return;
	}
	int in[2] = { -1, -1 };
	posix_spawn_file_actions_t fa;
	posix_spawn_file_actions_init(&fa);
	if (secret != nil && pipe(in) == 0) {
		posix_spawn_file_actions_adddup2(&fa, in[0], 0);
		posix_spawn_file_actions_addclose(&fa, in[1]);
	}
	posix_spawn_file_actions_adddup2(&fa, s, 1);
	posix_spawn_file_actions_adddup2(&fa, s, 2);
	pid_t pid;
	int r = posix_spawn(&pid, SELF, &fa, NULL, argv, environ);
	posix_spawn_file_actions_destroy(&fa);
	if (in[0] >= 0) close(in[0]);
	if (r != 0) {
		if (in[1] >= 0) close(in[1]);
		dprintf(s, "error Could not start the installer: %s\n", strerror(r));
		return;
	}
	if (in[1] >= 0) {
		write_all(in[1], (const uint8_t *)secret.bytes, secret.length);
		close(in[1]);
		secret = nil;
	}
	int st = 0;
	waitpid(pid, &st, 0);
	say("%s finished: %d", argv[1], WIFEXITED(st) ? WEXITSTATUS(st) : 128 + WTERMSIG(st));
}

/*
 * (2026-12-07, Fortnite: "The app is in place but iOS did not take it", twice -- lsd crashed in the first) every app in
 * APPS that LaunchServices does not know is registered again, with its layout written down first: what the reason was is
 * then in the log without the 2 GB download again. Run once a boot, a minute after serve starts (lsd up by then).
 */
static BOOL ls_knows(NSString *bid)
{
	Class rc = NSClassFromString(@"LSApplicationRecord");
	if (rc == Nil) return YES;      /* (cannot tell: leave it) */
	NSError *e = nil;
	/* (raw pointers: under ARC the alloc's object was released again after init had consumed it -- all186's SIGSEGV) */
	void *(*alloc_f)(Class, SEL) = (void *(*)(Class, SEL))objc_msgSend;
	void *(*init_f)(void *, SEL, id, BOOL, NSError **) = (void *(*)(void *, SEL, id, BOOL, NSError **))objc_msgSend;
	void *raw = alloc_f(rc, NSSelectorFromString(@"alloc"));
	void *rec = raw ? init_f(raw, NSSelectorFromString(@"initWithBundleIdentifier:allowPlaceholder:error:"), bid, NO, &e) : NULL;
	if (rec != NULL) CFRelease(rec);
	return rec != NULL;
}

static void layout_of(NSString *app, NSString *bid)
{
	NSFileManager *fm = [NSFileManager defaultManager];
	NSDictionary *info = [NSDictionary dictionaryWithContentsOfFile:[app stringByAppendingPathComponent:@"Info.plist"]];
	NSMutableString *top = [NSMutableString string];
	for (NSString *d in @[ @"PlugIns", @"Extensions", @"AppClips", @"Watch", @"Frameworks", @"SC_Info", @"_CodeSignature" ]) {
		NSArray *in = [fm contentsOfDirectoryAtPath:[app stringByAppendingPathComponent:d] error:nil];
		if (in != nil) [top appendFormat:@" %@=%lu%@", d, (unsigned long)in.count,
		    in.count > 0 && in.count <= 6 ? [NSString stringWithFormat:@"(%@)", [in componentsJoinedByString:@","]] : @""];
	}
	fprintf(stderr, "installerd: retry %s: %s; layout:%s\n", bid.UTF8String, app.lastPathComponent.UTF8String, top.UTF8String);
	fprintf(stderr, "installerd: retry %s: Info.plist %lu keys; MinimumOSVersion %s, UIDeviceFamily %s, UIRequiredDeviceCapabilities "
	    "%s, NSExtension %s, executable %s\n", bid.UTF8String, (unsigned long)info.count,
	    [[info[@"MinimumOSVersion"] description] UTF8String], [[[info[@"UIDeviceFamily"] description]
	    stringByReplacingOccurrencesOfString:@"\n" withString:@" "] UTF8String], [[[info[@"UIRequiredDeviceCapabilities"] description]
	    stringByReplacingOccurrencesOfString:@"\n" withString:@" "] UTF8String], info[@"NSExtension"] ? "yes" : "no",
	    [[info[@"CFBundleExecutable"] description] UTF8String]);
	NSString *exe = info[@"CFBundleExecutable"];
	NSDictionary *ent = [exe isKindOfClass:[NSString class]] ? entitlements_of([app stringByAppendingPathComponent:exe]) : nil;
	fprintf(stderr, "installerd: retry %s: entitlements: %s\n", bid.UTF8String,
	    ent ? [[ent.allKeys sortedArrayUsingSelector:@selector(compare:)] componentsJoinedByString:@" "].UTF8String : "(none read)");
}

static int reregister(void)
{
	NSFileManager *fm = [NSFileManager defaultManager];
	/* (the job's standard error goes nowhere: only say() reached the console) */
	int console = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (console >= 0) { dup2(console, 2); close(console); }
	alarm(600);     /* (a call into LaunchServices that never answers ends it, not the boot) */
	(void)ls_knows;
	dlopen("/System/Library/Frameworks/CoreServices.framework/CoreServices", RTLD_NOW);
	int tried = 0;
	/* (16:20) what quarantine() moved out goes back first; refused again, it goes out again (below) */
	NSString *q = @"/var/tmp/hakios-quarantine";
	NSMutableSet *back = [NSMutableSet set];
	for (NSString *c in [fm contentsOfDirectoryAtPath:q error:nil]) {
		NSError *e = nil;
		if ([fm moveItemAtPath:[q stringByAppendingPathComponent:c] toPath:[APPS stringByAppendingPathComponent:c] error:&e]) {
			[back addObject:c];
			fprintf(stderr, "installerd: retry: %s back from the quarantine\n", c.UTF8String);
		} else {
			fprintf(stderr, "installerd: retry: %s not back: %s\n", c.UTF8String, e.localizedDescription.UTF8String);
		}
	}
	for (NSString *c in [fm contentsOfDirectoryAtPath:APPS error:nil]) {
		NSString *dir = [APPS stringByAppendingPathComponent:c];
		for (NSString *n in [fm contentsOfDirectoryAtPath:dir error:nil]) {
			if (![n hasSuffix:@".app"]) continue;
			NSString *app = [dir stringByAppendingPathComponent:n];
			NSString *bid = [NSDictionary dictionaryWithContentsOfFile:[app stringByAppendingPathComponent:@"Info.plist"]][@"CFBundleIdentifier"];
			/* (all187: LSApplicationRecord blocked for good in this root job -- "Database was seeding; client will retry and
			   block" -- so: the apps this daemon never registered, as remember()'s list has them) */
			NSArray *known = [NSDictionary dictionaryWithContentsOfFile:LIST][@"Apps"];
			if (![bid isKindOfClass:[NSString class]] || [known containsObject:bid]) continue;
			@autoreleasepool {
				tried++;
				layout_of(app, bid);
				if (register_app(app, bid) == 0) {
					remember(bid);
					fprintf(stderr, "installerd: retry %s: REGISTERED now\n", bid.UTF8String);
				} else {
					fprintf(stderr, "installerd: retry %s: still refused (reason above)\n", bid.UTF8String);
					if ([back containsObject:c]) {
						[fm moveItemAtPath:dir toPath:[q stringByAppendingPathComponent:c] error:nil];
						fprintf(stderr, "installerd: retry %s: back into the quarantine\n", bid.UTF8String);
					}
				}
			}
		}
	}
	fprintf(stderr, "installerd: retry: %d app(s) LaunchServices did not know\n", tried);
	return 0;
}

/*
 * (2026-12-07 16:15) after Fortnite's refused registrations (lsd stopped itself in the middle of them) every boot stayed at the
 * Apple logo: SpringBoard up and idle, lsd idle after 10 s. Its bundle container is moved out of APPS -- nothing deleted --
 * into /var/tmp/hakios-quarantine, first thing, before SpringBoard asks LaunchServices for the apps.
 */
static void quarantine(void)
{
	NSFileManager *fm = [NSFileManager defaultManager];
	NSString *q = @"/var/tmp/hakios-quarantine";
	for (NSString *c in [fm contentsOfDirectoryAtPath:APPS error:nil]) {
		NSString *dir = [APPS stringByAppendingPathComponent:c];
		for (NSString *n in [fm contentsOfDirectoryAtPath:dir error:nil]) {
			if (![n hasSuffix:@".app"]) continue;
			NSString *bid = [NSDictionary dictionaryWithContentsOfFile:[[dir stringByAppendingPathComponent:n]
			    stringByAppendingPathComponent:@"Info.plist"]][@"CFBundleIdentifier"];
			if (![bid isEqual:@"com.epicgames.FortniteGame"]) continue;
			/* (registered -- remember()'s list -- it stays) */
			if ([[NSDictionary dictionaryWithContentsOfFile:LIST][@"Apps"] containsObject:bid]) continue;
			[fm createDirectoryAtPath:q withIntermediateDirectories:YES attributes:nil error:nil];
			NSError *e = nil;
			NSString *to = [q stringByAppendingPathComponent:c];
			BOOL ok = [fm moveItemAtPath:dir toPath:to error:&e];
			say("quarantine: %s (%s) %s%s", bid.UTF8String, c.UTF8String, ok ? "moved to " : "NOT moved: ",
			    ok ? to.UTF8String : e.localizedDescription.UTF8String);
		}
	}
}

/*
 * (2026-12-07 17:10) after an App Store GET whose registration stopped lsd (Fortnite), lsd's next start hung in
 * -[_LSInstallProgressService performJournalRecovery] -- the install-progress journal it kept for that install -- with every
 * client waiting for the database to finish seeding: the Apple logo for good. Its journal ("...LaunchServices.InstallJournal")
 * is looked for in /var's LaunchServices places, logged, emptied; if anything was in it, lsd is ended once (launchd starts it
 * again, without the entry).
 */
static void ls_journal(void)
{
	NSFileManager *fm = [NSFileManager defaultManager];
	NSMutableArray *roots = [NSMutableArray arrayWithArray:@[ @"/private/var/db/lsd", @"/private/var/mobile/Library/Caches",
	    @"/private/var/root/Library/Caches", @"/private/var/mobile/Library/Preferences/com.apple.MobileCoreServices",
	    @"/private/var/db" ]];
	for (NSString *c in [fm contentsOfDirectoryAtPath:@"/private/var/containers/Data/System" error:nil])
		[roots addObject:[NSString stringWithFormat:@"/private/var/containers/Data/System/%@/Library/Caches", c]];
	unsigned removed = 0;
	for (NSString *root in roots) {
		NSDirectoryEnumerator *en = [fm enumeratorAtPath:root];
		for (NSString *rel in en) {
			if (en.level > 3) { [en skipDescendants]; continue; }
			if ([rel.lastPathComponent rangeOfString:@"InstallJournal" options:NSCaseInsensitiveSearch].location == NSNotFound)
				continue;
			NSString *p = [root stringByAppendingPathComponent:rel];
			NSArray *in = [fm contentsOfDirectoryAtPath:p error:nil];
			say("LaunchServices journal: %s (%lu entries)", p.UTF8String, (unsigned long)in.count);
			if (in == nil) {
				removed += [fm removeItemAtPath:p error:nil] ? 1 : 0;
			} else {
				for (NSString *n in in) removed += [fm removeItemAtPath:[p stringByAppendingPathComponent:n] error:nil] ? 1 : 0;
			}
			[en skipDescendants];
		}
	}
	if (removed == 0) return;
	int pids[2048];
	int bytes = proc_listallpids(pids, sizeof(pids));
	for (int i = 0; i < bytes / (int)sizeof(int); i++) {
		char name[64] = "";
		if (pids[i] > 0 && proc_name(pids[i], name, sizeof(name)) > 0 && strcmp(name, "lsd") == 0) {
			say("LaunchServices journal: %u entries removed; lsd[%d] ended once, to start again without them", removed, pids[i]);
			kill(pids[i], SIGKILL);
		}
	}
}

/*
 * (2026-12-07 17:45) since Fortnite's GET, about every other boot stays at the Apple logo: lsd's journal recovery and its
 * database seeding wait on each other (lsd at ~10 s of CPU, then idle; SpringBoard idle; ~175 processes where a started
 * phone has ~270). A thread of this process looks 3 and 5 minutes after the start: still under 200 processes, lsd is ended
 * (launchd starts it again, and the boots that got through show the race can go either way). Twice at most.
 */
static int process_count(void)
{
	int pids[4096];
	int bytes = proc_listallpids(pids, sizeof(pids));
	return bytes > 0 ? bytes / (int)sizeof(int) : -1;
}


/*
 * (12-09) apps installed before the unzip fix: every file of a bundle container readable by all (an execute bit, if any,
 * for all), every folder r-x for all -- once per container (.hakios-perms-1). AC Mirage's ShaderData.bin was unreadable.
 */
static unsigned perms_readable(NSString *dir)
{
	unsigned fixed = 0;
	char *paths[] = { (char *)dir.fileSystemRepresentation, NULL };
	FTS *t = fts_open(paths, FTS_PHYSICAL | FTS_NOCHDIR, NULL);
	FTSENT *e;

	if (t == NULL) return 0;
	while ((e = fts_read(t)) != NULL) {
		if (e->fts_info != FTS_F && e->fts_info != FTS_D) continue;
		mode_t mode = e->fts_statp->st_mode & 07777;
		mode_t want = e->fts_info == FTS_D ? (mode | 0555) : (mode | 0444 | ((mode & 0111) ? 0111 : 0));
		if (want != mode && chmod(e->fts_accpath, want) == 0) fixed++;
	}
	fts_close(t);
	return fixed;
}

static void perms_fix(void)
{
	NSFileManager *fm = NSFileManager.defaultManager;
	unsigned fixed = 0, apps = 0;

	for (NSString *c in [fm contentsOfDirectoryAtPath:APPS error:nil]) {
		NSString *dir = [APPS stringByAppendingPathComponent:c];
		NSString *mark = [dir stringByAppendingPathComponent:@".hakios-perms-1"];
		BOOL isdir = NO;

		if (![fm fileExistsAtPath:dir isDirectory:&isdir] || !isdir || [fm fileExistsAtPath:mark]) continue;
		unsigned n = perms_readable(dir);
		if (n) fprintf(stderr, "installerd: perms: %u made readable in %s\n", n, c.UTF8String);
		fixed += n;
		apps++;
		int o = open(mark.fileSystemRepresentation, O_WRONLY | O_CREAT, 0644);
		if (o >= 0) close(o);
	}
	fprintf(stderr, "installerd: perms: %u containers looked at, %u files/folders made readable\n", apps, fixed);
}

static void lsd_watchdog(void)
{
	dispatch_async(dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
		const unsigned waits[] = { 180, 120 };
		for (unsigned k = 0; k < 2; k++) {
			sleep(waits[k]);
			int n = process_count();
			if (n < 0 || n >= 200) {
				say("lsd watchdog: %d processes after %u s: started normally", n, k == 0 ? 180 : 300);
				return;
			}
			int pids[4096];
			int bytes = proc_listallpids(pids, sizeof(pids));
			for (int i = 0; i < bytes / (int)sizeof(int); i++) {
				char name[64] = "";
				if (pids[i] > 0 && proc_name(pids[i], name, sizeof(name)) > 0 && strcmp(name, "lsd") == 0) {
					say("lsd watchdog: only %d processes after %u s (the start is stuck): lsd[%d] ended, to start again",
					    n, k == 0 ? 180 : 300, pids[i]);
					kill(pids[i], SIGKILL);
				}
			}
		}
	});
}

/*
 * (2026-12-07) metal2vulkan's cache /private/var/db/m2v is the window server's (mobile, var.skel): a root process that opened
 * a new metal2vulkan build first made that build's directory root's, and the window server had no GPU after (all197). What
 * in it is not mobile's is given back (no links followed); HakiosMetalCA.m no longer lets root in.
 */
static void m2v_owner(void)
{
	NSString *top = @"/private/var/db/m2v";
	unsigned fixed = 0;
	struct stat st;
	if (lstat(top.fileSystemRepresentation, &st) == 0 && S_ISDIR(st.st_mode) && st.st_uid != 501)
		fixed += lchown(top.fileSystemRepresentation, 501, 501) == 0;
	NSDirectoryEnumerator *en = [[NSFileManager defaultManager] enumeratorAtPath:top];
	for (NSString *rel in en) {
		NSString *p = [top stringByAppendingPathComponent:rel];
		if (lstat(p.fileSystemRepresentation, &st) == 0 && (st.st_uid != 501 || st.st_gid != 501))
			fixed += lchown(p.fileSystemRepresentation, 501, 501) == 0;
	}
	if (fixed) say("m2v cache: %u entries given back to mobile", fixed);
}

/*
 * (2026-12-07 20:40) owner: no stale files from the failed Fortnite installs. Deleted, once per boot, 60 s in (after SpringBoard):
 *  - /var/tmp/hakios-quarantine (only quarantine() fills it: Fortnite's bundle containers, never registered);
 *  - a Fortnite bundle container still in APPS that remember()'s list does not have (never registered);
 *  - Fortnite's data containers (metadata identifier com.epicgames.FortniteGame) when it is not registered;
 *  - /var/tmp/hakios-store, /var/tmp/installerd-<pid> and installerd-out-* of earlier runs (download/unpack leftovers).
 * Each with its size: "cleanup: ...".
 */
static unsigned long long du(NSString *path)
{
	unsigned long long n = 0;
	struct stat st;
	if (lstat(path.fileSystemRepresentation, &st) != 0) return 0;
	if (!S_ISDIR(st.st_mode)) return (unsigned long long)st.st_blocks * 512;
	NSDirectoryEnumerator *en = [[NSFileManager defaultManager] enumeratorAtPath:path];
	for (NSString *f in en) {
		if (lstat([path stringByAppendingPathComponent:f].fileSystemRepresentation, &st) == 0) n += (unsigned long long)st.st_blocks * 512;
	}
	return n;
}

static unsigned long long cleanup_one(NSString *path, const char *why)
{
	unsigned long long n = du(path);
	NSError *e = nil;
	BOOL ok = [[NSFileManager defaultManager] removeItemAtPath:path error:&e];
	say("cleanup: %s %s (%llu MB, %s)", ok ? "deleted" : "NOT deleted:", path.UTF8String, n >> 20,
	    ok ? why : e.localizedDescription.UTF8String);
	return ok ? n : 0;
}

static void cleanup_stale(void)
{
	NSFileManager *fm = [NSFileManager defaultManager];
	NSString *fort = @"com.epicgames.FortniteGame";
	BOOL registered = [[NSDictionary dictionaryWithContentsOfFile:LIST][@"Apps"] containsObject:fort];
	unsigned long long freed = 0;
	if ([fm fileExistsAtPath:@"/var/tmp/hakios-quarantine"])
		freed += cleanup_one(@"/var/tmp/hakios-quarantine", "Fortnite's never-registered bundle");
	if (!registered) {
		for (NSString *c in [fm contentsOfDirectoryAtPath:APPS error:nil]) {
			NSString *dir = [APPS stringByAppendingPathComponent:c];
			for (NSString *n in [fm contentsOfDirectoryAtPath:dir error:nil]) {
				if (![n hasSuffix:@".app"]) continue;
				NSString *bid = [NSDictionary dictionaryWithContentsOfFile:[[dir stringByAppendingPathComponent:n]
				    stringByAppendingPathComponent:@"Info.plist"]][@"CFBundleIdentifier"];
				if ([bid isEqual:fort]) freed += cleanup_one(dir, "Fortnite bundle, not registered");
			}
		}
		NSString *data = @"/var/mobile/Containers/Data/Application";
		for (NSString *c in [fm contentsOfDirectoryAtPath:data error:nil]) {
			NSString *dir = [data stringByAppendingPathComponent:c];
			NSDictionary *m = [NSDictionary dictionaryWithContentsOfFile:
			    [dir stringByAppendingPathComponent:@".com.apple.mobile_container_manager.metadata.plist"]];
			if ([m[@"MCMMetadataIdentifier"] isEqual:fort]) freed += cleanup_one(dir, "Fortnite data, not registered");
		}
	}
	if ([fm fileExistsAtPath:STORE_TMP]) freed += cleanup_one(STORE_TMP, "store download leftovers");
	NSString *mine = [NSString stringWithFormat:@"installerd-%d", getpid()];
	for (NSString *t in [fm contentsOfDirectoryAtPath:@"/var/tmp" error:nil]) {
		if ([t hasPrefix:@"installerd-link-"]) continue;
		if (([t hasPrefix:@"installerd-"] && ![t hasPrefix:mine]) || [t hasPrefix:@"hakios-store-"])
			freed += cleanup_one([@"/var/tmp" stringByAppendingPathComponent:t], "an earlier run's unpack/output");
	}
	NSDictionary *fs = [fm attributesOfFileSystemForPath:@"/var" error:nil];
	say("cleanup: %llu MB freed; /var now has %llu MB free", freed >> 20, [fs[NSFileSystemFreeSize] unsignedLongLongValue] >> 20);
}

/*
 * The apps that packages bring (Sileo: Filza ...). They land in the prefix's Applications folder and their package runs
 * "uicache -p", whose call only logs and answers NO on iOS 27 (register_app_once): the package was installed and its icon never
 * came. Each one is copied into a bundle container of its own, as an IPA's app is, with the owners and modes of its files (a
 * set-user-ID helper is of no use without), and registered from there. Again when the package's version of it changes. An app of
 * the system's own Applications (Sileo) has its icon already; one installed from an IPA is not touched. After the package is
 * removed the copy stays until it is deleted on the Home Screen.
 */
#define PREFIX_APPS @"/var/jb/Applications"
#define PREFIX_MARK @".hakios-from-prefix"
#define PREFIX_TRY  @"/var/hakios/prefix-app-trying"

/* what tells one version of an app from another: its Info.plist, and its program's size and time */
static NSString *prefix_stamp(NSString *app)
{
	NSData *plist = [NSData dataWithContentsOfFile:[app stringByAppendingPathComponent:@"Info.plist"]];
	if (plist == nil || plist.length > UINT32_MAX) return nil;
	NSDictionary *info = [NSPropertyListSerialization propertyListWithData:plist options:0 format:NULL error:nil];
	NSString *exe = [info isKindOfClass:[NSDictionary class]] ? info[@"CFBundleExecutable"] : nil;
	struct stat st;
	if (![exe isKindOfClass:[NSString class]] || !safe_name(exe) ||
	    stat([app stringByAppendingPathComponent:exe].fileSystemRepresentation, &st) != 0 || st.st_size == 0) return nil;
	return [NSString stringWithFormat:@"%@ %@ %lu %08lx %lld %ld", info[@"CFBundleIdentifier"], info[@"CFBundleVersion"],
	    (unsigned long)plist.length, (unsigned long)crc32(0, plist.bytes, (uInt)plist.length), (long long)st.st_size,
	    (long)st.st_mtimespec.tv_sec];
}

/* TO has FROM's owners and modes, itself and all in it (a copy has root's, and no set-user-ID bit) */
static BOOL same_owners(NSString *from, NSString *to)
{
	NSMutableArray *all = [NSMutableArray arrayWithObject:@""];
	[all addObjectsFromArray:[[NSFileManager defaultManager] subpathsOfDirectoryAtPath:from error:nil] ?: @[]];
	for (NSString *rel in all) {
		const char *a = [from stringByAppendingPathComponent:rel].fileSystemRepresentation;
		const char *b = [to stringByAppendingPathComponent:rel].fileSystemRepresentation;
		struct stat st;
		if (lstat(a, &st) != 0 || lchown(b, st.st_uid, st.st_gid) != 0) return NO;
		if (!S_ISLNK(st.st_mode) && chmod(b, st.st_mode & 07777) != 0) return NO;
	}
	return YES;
}

static void prefix_app(NSString *name)
{
	if (!safe_name(name) || [name containsString:@"/"]) return;
	NSFileManager *fm = [NSFileManager defaultManager];
	NSString *app = [PREFIX_APPS stringByAppendingPathComponent:name].stringByResolvingSymlinksInPath;
	struct stat appSt;
	if (stat(app.fileSystemRepresentation, &appSt) != 0 || !S_ISDIR(appSt.st_mode)) return;
	NSString *stamp = prefix_stamp(app);
	NSString *bid = [NSDictionary dictionaryWithContentsOfFile:[app stringByAppendingPathComponent:@"Info.plist"]][@"CFBundleIdentifier"];
	if (stamp == nil || ![bid isKindOfClass:[NSString class]] || !good_bundle_id(bid)) {
		say("package app %s: not whole, left alone", name.UTF8String);
		return;
	}
	NSString *container = container_of(bid);
	NSString *mark = [container stringByAppendingPathComponent:PREFIX_MARK];
	if (container != nil) {
		if (![fm fileExistsAtPath:mark]) return;        /* (an IPA's) */
		if ([[NSString stringWithContentsOfFile:mark encoding:NSUTF8StringEncoding error:nil] isEqualToString:stamp]) return;
	}
	/* a start that this app's registration stopped is not stopped by it again at once */
	if ([[NSString stringWithContentsOfFile:PREFIX_TRY encoding:NSUTF8StringEncoding error:nil] isEqualToString:stamp]) {
		say("package app %s: its last registration never ended: not tried this time", bid.UTF8String);
		[fm removeItemAtPath:PREFIX_TRY error:nil];
		return;
	}
	BOOL fresh = container == nil;
	if (fresh) container = [APPS stringByAppendingPathComponent:[NSUUID UUID].UUIDString];
	mark = [container stringByAppendingPathComponent:PREFIX_MARK];
	NSString *dest = [container stringByAppendingPathComponent:name], *made = [container stringByAppendingPathComponent:@".new"];
	NSError *e = nil;
	[fm createDirectoryAtPath:container withIntermediateDirectories:YES attributes:nil error:nil];
	[fm removeItemAtPath:made error:nil];
	if (![fm copyItemAtPath:app toPath:made error:&e] || !same_owners(app, made)) {
		say("package app %s: not copied: %s", bid.UTF8String, e != nil ? e.localizedDescription.UTF8String : strerror(errno));
		[fm removeItemAtPath:fresh ? container : made error:nil];
		return;
	}
	[fm removeItemAtPath:dest error:nil];
	if (![fm moveItemAtPath:made toPath:dest error:&e]) {
		say("package app %s: not put in place: %s", bid.UTF8String, e.localizedDescription.UTF8String);
		return;
	}
	NSDictionary *meta = @{ @"MCMMetadataIdentifier": bid, @"MCMMetadataContentClass": @1,
		@"MCMMetadataUUID": container.lastPathComponent, @"MCMMetadataSchemaVersion": @1, @"MCMMetadataVersion": @5 };
	NSString *mp = [container stringByAppendingPathComponent:@".com.apple.mobile_container_manager.metadata.plist"];
	[meta writeToFile:mp atomically:YES];
	chown(mp.fileSystemRepresentation, 33, 33);
	chown(container.fileSystemRepresentation, 33, 33);
	chmod(container.fileSystemRepresentation, 0755);
	[fm createDirectoryAtPath:PREFIX_TRY.stringByDeletingLastPathComponent withIntermediateDirectories:YES
	    attributes:@{ NSFilePosixPermissions: @0700 } error:nil];
	[stamp writeToFile:PREFIX_TRY atomically:YES encoding:NSUTF8StringEncoding error:nil];
	sync();
	int refused = register_app(dest, bid);
	[fm removeItemAtPath:PREFIX_TRY error:nil];
	if (refused) {
		say("package app %s: LaunchServices said no", bid.UTF8String);
		if (fresh) [fm removeItemAtPath:container error:nil];
		return;
	}
	[stamp writeToFile:mark atomically:YES encoding:NSUTF8StringEncoding error:nil];
	remember(bid);
	say("package app %s: %s, registered from %s", bid.UTF8String, fresh ? "new" : "updated", container.UTF8String);
}

/* "installerd prefix": a process of its own, so that a call that never answers ends with it */
static int prefix_apps(void)
{
	int console = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (console >= 0) { dup2(console, 2); close(console); }
	alarm(180);
	for (NSString *n in [[NSFileManager defaultManager] contentsOfDirectoryAtPath:PREFIX_APPS error:nil]) {
		if (![n hasSuffix:@".app"] || access([@"/Applications" stringByAppendingPathComponent:n].fileSystemRepresentation, F_OK) == 0)
			continue;
		@autoreleasepool { prefix_app(n); }
	}
	return 0;
}

/* a minute after the start (not at it: a child then once kept the start from ending), and 8 s after the folder last changed */
static void prefix_watch(void)
{
	static dispatch_source_t folder, later;
	dispatch_queue_t q = dispatch_queue_create("hakios.installerd.prefix", DISPATCH_QUEUE_SERIAL);
	later = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, q);
	dispatch_source_set_event_handler(later, ^{
		@autoreleasepool {
			if (folder == nil) {
				int fd = open(PREFIX_APPS.fileSystemRepresentation, O_EVTONLY);
				if (fd >= 0) {
					folder = dispatch_source_create(DISPATCH_SOURCE_TYPE_VNODE, (uintptr_t)fd, DISPATCH_VNODE_WRITE, q);
					dispatch_source_set_event_handler(folder, ^{
						dispatch_source_set_timer(later, dispatch_time(DISPATCH_TIME_NOW, 8 * NSEC_PER_SEC),
						    DISPATCH_TIME_FOREVER, NSEC_PER_SEC);
					});
					dispatch_resume(folder);
				}
			}
			run(@[ @SELF, @"prefix" ], nil);
		}
	});
	dispatch_source_set_timer(later, dispatch_time(DISPATCH_TIME_NOW, 60 * NSEC_PER_SEC), DISPATCH_TIME_FOREVER, NSEC_PER_SEC);
	dispatch_resume(later);
}

static int serve(void)
{
	signal(SIGPIPE, SIG_IGN);
	/* (20:40) pubg_probe() done (all201-203): the gap was 28 old-libstdc++ functions, now in /hakios/lib/libstdc++.6.dylib */
	dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 60 * NSEC_PER_SEC), dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
		@autoreleasepool { cleanup_stale(); }
	});
	m2v_owner();
	dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 45 * NSEC_PER_SEC), dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
		@autoreleasepool { perms_fix(); }
	});
	prefix_watch();
	lsd_watchdog();
	ls_journal();
	quarantine();
	/* (16:20) once a boot, 3 minutes in (lsd's database up): a quarantined app back and registered without Extensions/ */
	/*
	 * (16:35) in a thread of this process, not a forked child: every boot whose installerd forked at start (all185-189, 191)
	 * stayed at the Apple logo -- SpringBoard up and idle, ~175 processes -- and all190, the one without the fork, started
	 */
	/* (16:55) OFF: lsd stopped itself on Fortnite even without Extensions/ -- 3 minutes into every boot. Fortnite parked. */
	if ((0)) {
		dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 180 * NSEC_PER_SEC), dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
			@autoreleasepool { reregister(); }
		});
	}
	[[NSFileManager defaultManager] createDirectoryAtPath:@"/var/run" withIntermediateDirectories:YES attributes:nil error:nil];
	unlink(SOCKET_PATH);
	int ls = socket(AF_UNIX, SOCK_STREAM, 0);
	struct sockaddr_un a;
	memset(&a, 0, sizeof a);
	a.sun_family = AF_UNIX;
	strlcpy(a.sun_path, SOCKET_PATH, sizeof a.sun_path);
	if (ls < 0 || bind(ls, (struct sockaddr *)&a, sizeof a) != 0 || listen(ls, 4) != 0) {
		say("socket %s: %s", SOCKET_PATH, strerror(errno));
		return 1;
	}
	chmod(SOCKET_PATH, 0666);       /* SpringBoard runs as mobile; who may ask is checked per request */
	say("ready (%s)", SOCKET_PATH);
	for (;;) {
		int s = accept(ls, NULL, NULL);
		if (s < 0) {
			if (errno == EINTR) continue;
			sleep(1);
			continue;
		}
		if (from_springboard(s)) {
			@autoreleasepool { serve_one(s); }
		}
		close(s);
	}
}

int main(int argc, char **argv)
{
	@autoreleasepool {
		setvbuf(stdout, NULL, _IOLBF, 0);
		if (argc == 2 && strcmp(argv[1], "serve") == 0) return serve();
		if (argc == 3 && strcmp(argv[1], "install") == 0) return install([NSString stringWithUTF8String:argv[2]]);
		if (argc >= 3 && strcmp(argv[1], "get") == 0)
			return get_app(@(argv[2]), argc >= 4 ? atoll(argv[3]) : 0);
		if (argc == 2 && strcmp(argv[1], "reregister") == 0) return reregister();
		if (argc == 2 && strcmp(argv[1], "prefix") == 0) return prefix_apps();
		if (argc == 2 && strcmp(argv[1], "account") == 0) return account();
		if (argc == 2 && strcmp(argv[1], "login") == 0) return login();
		if (argc == 2 && strcmp(argv[1], "logout") == 0) return logout_account();
		if (argc == 2 && strcmp(argv[1], "clearmodel") == 0) return clear_model();
		fprintf(stderr, "usage: installerd serve | install FILE.ipa | get BUNDLEID [SIZE] | account | login | logout | clearmodel\n");
		return 2;
	}
}
