/*
 * The storage's driver itself (drivers/board/ufs.c), run as a host program: the one
 * place of the kernel from which a write can reach a phone's flash. It asks the loader, which stays on
 * core 0 with UEFI's driver, through a page of memory and a buffer. So the model here is that loader: a
 * thread that answers what the page asks, over a made-up disk, and that notes every request -- above all
 * every write, with whether it is one the port may make: into its own partition, past what the build
 * puts there. The loader on a phone refuses the others of its own accord (arch/arm64/boot/src/own_partition.c,
 * workbench/loader_own_partition_test.c); this test is that the kernel never asks for one.
 *
 *   ufs_driver_test SCENARIO      one scenario a process: the driver keeps its state in statics
 */
#include <unistd.h>

#include "fakekernel.h"

extern char log_text[];
void loader_log_putc(char c);

/* what the driver says, kept where logged() looks */
static void
ufs_test_said(const char *format, ...)
{
	char line[768];
	va_list arguments;

	va_start(arguments, format);
	vsnprintf(line, sizeof(line), format, arguments);
	va_end(arguments);
	for (const char *c = line; *c != 0; c++) {
		loader_log_putc(*c);
	}
}

static inline int buf_map_range(buf_t bp, caddr_t *io_addr) { return buf_map(bp, io_addr); }
static inline int buf_unmap_range(buf_t bp) { return buf_unmap(bp); }

/* (the kernel's printf takes %llu for a uint64_t, which on this host is an unsigned long of the same size) */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wformat"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wunused-variable"
#define printf ufs_test_said
#include "board/board.c"
#include "board/ufs.c"
#undef printf                           /* (the driver's is its own: what the test prints is the test's) */
#pragma GCC diagnostic pop

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

/* ---- the loader: its page, its buffer, the disk behind it ----------------------------------------- */

#define PAGE_PA         0x9f704080ull           /* (not at the start of its page, as the loader's is not) */
#define BUFFER_PA       0x9f800000ull
#define BUFFER          0x10000u                /* 64 KiB: sixteen of darwin's blocks a request */
#define MAP_PAGE        0x4000ul

/* the partitions, as the loader's table has them */
enum { BOOT, UNIT0, DARWIN, SUPER, PARTS };
/* the board's storage { } (workbench/devices/phone-video): darwin's place on its unit and where writing begins */
#define DARWIN_FIRST    25374720ull
#define DARWIN_BLOCKS   5242875ull
#define WRITE_FIRST     2042368ull

static _Alignas(16384) uint8_t page_memory[2 * MAP_PAGE + sizeof(struct loader_block)];
static struct loader_block *const page = (struct loader_block *)(void *)(page_memory + (PAGE_PA & (MAP_PAGE - 1)));
static _Alignas(16384) uint8_t buffer[BUFFER];
static unsigned mapped_elsewhere;

vm_offset_t
ml_io_map_unmappable(vm_offset_t phys, vm_size_t size __unused, unsigned int flags __unused)
{
	if (phys == (PAGE_PA & ~(MAP_PAGE - 1))) {
		return (vm_offset_t)page_memory;
	}
	if (phys == BUFFER_PA) {
		return (vm_offset_t)buffer;
	}
	mapped_elsewhere++;
	fprintf(stderr, "MODEL: %#lx mapped, which is neither the loader's page nor its buffer\n", (unsigned long)phys);
	return (vm_offset_t)buffer;
}

/* The disk: every byte of every partition is a function of where it is, until it is written. */
static uint8_t
made_up(uint32_t part, uint64_t offset)
{
	return (uint8_t)((offset >> 12) * 31 + (offset >> 9) * 7 + offset + part * 101);
}

#define KEPT            96                      /* blocks that were written, as they were written */
static struct { uint32_t part; uint64_t lba; uint8_t data[4096]; } kept[KEPT];
static unsigned kept_n;

static const uint8_t *
written(uint32_t part, uint64_t lba)
{
	for (unsigned i = kept_n; i-- > 0;) {
		if (kept[i].part == part && kept[i].lba == lba) {
			return kept[i].data;
		}
	}
	return NULL;
}

/* what was asked of the loader, in order */
#define ASKED           256
static struct { uint32_t op, part; uint64_t lba, count; } asked[ASKED];
static volatile unsigned asked_n;
static volatile unsigned writes_asked, wrong_writes, too_long;
static volatile int64_t answer_status;         /* what the loader answers instead of serving (0: it serves) */
static volatile bool silent;                   /* the loader has stopped answering */
static volatile bool list_in;                  /* this kernel's own transfer list is in the controller */
static unsigned flushes;

/* A write the port may make: into darwin, from the block past what the build puts there, inside the partition. */
static bool
allowed(uint32_t part, uint64_t lba, uint64_t count)
{
	return part == DARWIN && lba >= WRITE_FIRST && count <= DARWIN_BLOCKS && lba <= DARWIN_BLOCKS - count;
}

static void
serve(void)
{
	uint32_t op = page->ask.op, part = page->ask.part;
	uint64_t lba = page->ask.lba, count = page->ask.count, size;

	if (asked_n < ASKED) {
		asked[asked_n].op = op;
		asked[asked_n].part = part;
		asked[asked_n].lba = lba;
		asked[asked_n].count = count;
	}
	asked_n++;
	page->answer.status = 0;
	if (part >= PARTS || count == 0 || count > BUFFER / page->part[part].block_size) {
		too_long++;
		page->answer.status = (int64_t)0x8000000000000002ull;   /* (EFI_INVALID_PARAMETER) */
		return;
	}
	size = page->part[part].block_size;
	if (op == BLOCK_OP_WRITE) {
		writes_asked++;
		if (!allowed(part, lba, count)) {
			wrong_writes++;
			page->answer.status = (int64_t)0x8000000000000008ull;   /* (EFI_WRITE_PROTECTED: the loader's own refusal) */
			return;
		}
	}
	if (answer_status != 0) {
		page->answer.status = answer_status;
		return;
	}
	for (uint64_t i = 0; i < count; i++) {
		if (op == BLOCK_OP_WRITE) {
			if (kept_n < KEPT) {
				kept[kept_n].part = part;
				kept[kept_n].lba = lba + i;
				memcpy(kept[kept_n].data, buffer + i * size, size);
				kept_n++;
			}
		} else if (written(part, lba + i) != NULL) {
			memcpy(buffer + i * size, written(part, lba + i), size);
		} else {
			for (uint64_t b = 0; b < size; b++) {
				buffer[i * size + b] = made_up(part, (lba + i) * size + b);
			}
		}
	}
}

/* core 0: it looks at the page, serves what is asked and says so */
static void *
core0(void *unused __unused)
{
	for (;;) {
		uint32_t request;

		__sync_synchronize();
		request = page->ask.request;
		if (silent || request == page->answer.answered) {
			usleep(20);
			continue;
		}
		serve();
		__sync_synchronize();
		page->answer.answered = request;
		__sync_synchronize();
	}
	return NULL;
}

static void (*while_flushing)(void);           /* (what happens elsewhere meanwhile, once: a write's bytes leaving the cache) */
void
FlushPoC_DcacheRegion(vm_offset_t va __unused, size_t length __unused)
{
	void (*then)(void) = while_flushing;

	flushes++;
	while_flushing = NULL;
	if (then != NULL) {
		then();
	}
}
void loader_return(void) {}

/*
 * this kernel's own driver of the controller (board/ufshc.c) is not part of this: it is there, and not used -- but by
 * the scenarios of the way between the two, which say what its reads answer (darwin's bytes, from where its unit has
 * it) and whether its list goes back in
 */
static unsigned switched_out, switched_in, native_reads;
static unsigned probe_calls, asked_at_probe;
static uint32_t probe_last_op, probe_last_part;
static uint64_t probe_last_lba, probe_last_count;
static int native_error = EIO, switch_in_error = EIO;
bool
ufshc_probe(const struct ufshc_loader *loader __unused, bool only __unused)
{
	probe_calls++;
	asked_at_probe = asked_n;
	if (asked_n > 0) {
		unsigned last = asked_n - 1 < ASKED ? asked_n - 1 : ASKED - 1;

		probe_last_op = asked[last].op;
		probe_last_part = asked[last].part;
		probe_last_lba = asked[last].lba;
		probe_last_count = asked[last].count;
	}
	return false;
}
bool ufshc_available(void) { return false; }
void ufshc_set_luns(uint32_t mask __unused) {}
static void (*while_switching_in)(void);       /* (what happens elsewhere while the list goes in, with the mailbox held) */
int ufshc_switch_in(bool prove __unused) { switched_in++; if (while_switching_in != NULL) { while_switching_in(); } return switch_in_error; }
int ufshc_switch_out(const char *why __unused) { switched_out++; return 0; }
bool ufshc_list_in(void) { return list_in; }
#define DARWIN_ON_ITS_UNIT 0x100000ull         /* (where darwin begins on its unit, as a GPT would say) */
static unsigned ro_latched_calls, native_writes, native_syncs, windows_set_calls, writes_enable_calls;
static uint64_t native_write_bytes, stub_write_refused;
static bool stub_ro_latched, stub_writes_enabled, stub_native_write_ok, stub_readback_corrupt;
static struct ufshc_window stub_win[16];
static uint32_t stub_win_n;
#define STUB_WRITTEN_MAX 16
static uint8_t stub_written_buf[STUB_WRITTEN_MAX][4096];
static uint64_t stub_written_lba[STUB_WRITTEN_MAX];
static uint32_t stub_written_n;
static int (*stub_native_read_fn)(uint8_t lun, uint64_t offset, uint8_t *dst, uint64_t len);

int
ufshc_read(uint8_t lun, uint64_t offset, uint8_t *dst, uint64_t len)
{
	native_reads++;
	if (native_error != 0) {
		return native_error;
	}
	if (len == 4096) {
		for (uint32_t i = stub_written_n; i-- > 0;) {
			if (offset == stub_written_lba[i] * 4096) {
				memcpy(dst, stub_written_buf[i], 4096);
				if (stub_readback_corrupt) {
					dst[0] ^= 0xff;
				}
				return 0;
			}
		}
	}
	if (stub_native_read_fn != NULL) {
		return stub_native_read_fn(lun, offset, dst, len);
	}
	for (uint64_t i = 0; i < len; i++) {
		dst[i] = made_up(2, offset - DARWIN_ON_ITS_UNIT + i);  /* (darwin's, part 2) */
	}
	return 0;
}
void ufshc_report(const char *when __unused) {}
/* (the same read, its caller spinning a while before it sleeps: here there is no waiting either way) */
int ufshc_read_spin(uint8_t lun, uint64_t offset, uint8_t *dst, uint64_t len, uint32_t spin_us __unused) { return ufshc_read(lun, offset, dst, len); }
/* the data volume's writes (ufs_write=1 with the native driver): stubbed with window/RO tracking */
void ufshc_latch_ro(void) { ro_latched_calls++; stub_ro_latched = true; stub_writes_enabled = false; stub_win_n = 0; }
bool ufshc_ro_latched(void) { return stub_ro_latched; }
const char *
ufshc_windows_check(struct ufshc_window *w, uint32_t n)
{
	if (w == NULL || n == 0 || n > HC_WINDOWS_MAX) {
		return "bad window count";
	}
	for (uint32_t i = 0; i < n; i++) {
		for (uint32_t j = i + 1; j < n; j++) {
			if (w[j].lun < w[i].lun || (w[j].lun == w[i].lun && w[j].first < w[i].first)) {
				struct ufshc_window tmp = w[i];

				w[i] = w[j];
				w[j] = tmp;
			}
		}
	}
	for (uint32_t i = 0; i < n; i++) {
		if (w[i].lun >= 8 || w[i].blocks == 0 || w[i].first > 0xffffffffULL ||
		    w[i].blocks > 0x100000000ULL - w[i].first) {
			return "bad window";
		}
		if (i > 0 && w[i - 1].lun == w[i].lun && w[i - 1].first + w[i - 1].blocks > w[i].first) {
			return "overlapping windows";
		}
	}
	return NULL;
}
int
ufshc_windows_set(const struct ufshc_window *w, uint32_t n)
{
	windows_set_calls++;
	if (stub_ro_latched) {
		return EPERM;
	}
	if (w == NULL || n == 0 || n > 16) {
		return EINVAL;
	}
	memcpy(stub_win, w, n * sizeof(*w));
	stub_win_n = n;
	return 0;
}
void
ufshc_writes_enable(bool on)
{
	writes_enable_calls++;
	stub_writes_enabled = on && !stub_ro_latched && stub_win_n > 0;
}
bool ufshc_set_write_window(uint8_t lun __unused, uint64_t first __unused, uint64_t end __unused) { return false; }
bool ufshc_can_write(void) { return !stub_ro_latched && stub_writes_enabled && stub_win_n > 0; }
bool ufshc_write_selftest(void) { return true; }
void
ufshc_write_stats(uint64_t *writes, uint64_t *bytes, uint64_t *refused)
{
	if (writes != NULL) {
		*writes = native_writes;
	}
	if (bytes != NULL) {
		*bytes = native_write_bytes;
	}
	if (refused != NULL) {
		*refused = stub_write_refused;
	}
}
int
ufshc_dryrun_check(const struct ufshc_window *w, uint32_t n, uint8_t lun, uint64_t lba, uint64_t blocks)
{
	if (w == NULL || n == 0 || blocks == 0) {
		return EPERM;
	}
	for (uint32_t i = 0; i < n; i++) {
		if (w[i].lun == lun && lba >= w[i].first && lba - w[i].first < w[i].blocks &&
		    blocks <= w[i].blocks - (lba - w[i].first)) {
			return 0;
		}
	}
	return EPERM;
}
int
ufshc_write_check(const struct ufshc_window *w, uint32_t n, uint8_t lun, uint64_t lba, uint64_t blocks)
{
	if (stub_ro_latched) {
		return EPERM;
	}
	return ufshc_dryrun_check(w, n, lun, lba, blocks);
}
int
ufshc_write(uint8_t lun, uint64_t lba, const uint8_t *src, uint64_t blocks)
{
	if (stub_ro_latched) {
		stub_write_refused++;
		return EPERM;
	}
	if (!stub_native_write_ok || !stub_writes_enabled) {
		stub_write_refused++;
		return EROFS;
	}
	if (ufshc_write_check(stub_win, stub_win_n, lun, lba, blocks) != 0) {
		stub_write_refused++;
		return EPERM;
	}
	native_writes++;
	native_write_bytes += blocks * 4096;
	if (blocks == 1 && src != NULL && stub_written_n < STUB_WRITTEN_MAX) {
		memcpy(stub_written_buf[stub_written_n], src, 4096);
		stub_written_lba[stub_written_n] = lba;
		stub_written_n++;
	}
	return 0;
}
int
ufshc_sync(uint8_t lun __unused)
{
	if (stub_ro_latched) {
		return EPERM;
	}
	if (!stub_writes_enabled) {
		return EPERM;
	}
	native_syncs++;
	return 0;
}
int ufshc_flush(uint8_t lun) { return ufshc_sync(lun); }
/* Settings' disk0 (BoardMedia.cpp) and the data volume's last commit (fs/apfs/apfs_rw.c): neither is here */
static unsigned apfs_sync_calls;
int hakios_media_publish(const char *bsd_name __unused, uint64_t bytes __unused, uint32_t block_size __unused, int major __unused, int minor __unused) { return 0; }
void apfs_rw_sync_all(void) { apfs_sync_calls++; }

static void
partition(uint32_t index, const char *name, uint32_t block_size, uint64_t blocks, uint64_t start_lba, uint8_t flags)
{
	snprintf(page->part[index].name, sizeof(page->part[index].name), "%s", name);
	page->part[index].block_size = block_size;
	page->part[index].blocks = blocks;
	page->part[index].start_lba = start_lba;
	page->part[index].unit = 0;
	page->part[index].lun = 0xff;
	page->part[index].flags = flags;
}

/* The phone as the loader leaves it for a kernel: its page filled in, core 0 serving it. */
static void
loader(const char *arguments)
{
	static char line[160];
	pthread_t thread;

	board = "phone-video";
	fake_delay_divisor = 1000;              /* the driver gives a silent loader 20 s: tens of milliseconds here */
	memset(page, 0, sizeof(*page));
	page->magic = BLOCK_MAGIC;
	page->version = BLOCK_VERSION;
	page->size = sizeof(*page);
	page->parts = PARTS;
	page->buffer_size = BUFFER;
	page->buffer_pa = BUFFER_PA;
	partition(BOOT, "boot", 512, 64, 2048, 0);
	partition(UNIT0, "unit0", 4096, 30617600, 0, BLOCK_PART_UNIT);
	partition(DARWIN, "darwin", 4096, DARWIN_BLOCKS, DARWIN_FIRST, 0);
	partition(SUPER, "super", 4096, 32, 4096, 0);
	page->write_part_plus_one = DARWIN + 1;         /* what a loader started with ufs_write=1 offers */
	page->write_first = WRITE_FIRST;
	page->answer.answered = 40;                     /* (it has served a kernel before this one) */
	page->ask.request = 40;
	snprintf(line, sizeof(line), "ufs_shared_pa=%#llx %s", PAGE_PA, arguments);
	boot_args = line;
	pthread_create(&thread, NULL, core0, NULL);
}

/* the bytes are the disk's own, from that offset of the partition on */
static bool
is_disk(uint32_t part, uint64_t offset, const uint8_t *data, size_t size)
{
	for (size_t i = 0; i < size; i++) {
		if (data[i] != made_up(part, offset + i)) {
			return false;
		}
	}
	return true;
}

static uint64_t n(const char *name) { return get64(name); }
#define AT(block)       ((off_t)((block) * 4096ull))

/* ---- scenarios ------------------------------------------------------------------------------------ */

/* a device numbered one past the last partition (made by hand: the driver makes none) is no device: not opened,
 * no size, nothing asked of it, nothing read through the kernel's own driver */
static void
one_past_the_last(void)
{
	uint32_t size = 0, past;
	uint8_t data[512];

	loader("");
	hakios_ufs_init();
	past = ufs_parts;                       /* (the partitions and the unit the loader lists: the unit is no device) */

	CHECK(ufs_parts >= 3, "the loader's list: %u", ufs_parts);
	CHECK(ufs_open(makedev(ufs_cmajor, past), FREAD, 0, NULL) == ENXIO && ufs_open(makedev(ufs_bmajor, past), FREAD, 0, NULL) == ENXIO,
	    "not opened");
	CHECK(ufs_psize(makedev(ufs_bmajor, past)) == -1 && ufs_psize(makedev(ufs_bmajor, 0)) > 0, "no size");
	CHECK(ufs_ioctl(makedev(ufs_bmajor, past), DKIOCGETBLOCKSIZE, (caddr_t)&size, 0, NULL) == ENXIO, "nothing answered");
	CHECK(ufs_read_native(past, 0, data, sizeof(data)) == ENXIO, "nothing read through the kernel's own driver");
}

/* the partitions become devices, the whole units do not; a disk answers what a program asks of it */
static void
partitions_listed(void)
{
	uint8_t data[4096];
	size_t resid = 9;
	uint32_t size = 0, writable = 9;
	uint64_t count = 0;

	loader("");
	hakios_ufs_init();
	CHECK(logged("ufs: 3 partitions of the phone's storage as /dev/ufs_NAME and /dev/rufs_NAME, read only"), "said: %s", log_text);
	CHECK(fake_disk_open("ufs_boot", FREAD) == 0 && fake_disk_open("ufs_darwin", FREAD) == 0 && fake_disk_open("ufs_super", FREAD) == 0,
	    "the three partitions are block devices");
	CHECK(fake_dev_open("rufs_boot", FREAD) == 0 && fake_dev_open("rufs_darwin", FREAD) == 0, "and character devices");
	CHECK(fake_disk_open("ufs_unit0", FREAD) == -1 && fake_dev_open("rufs_unit0", FREAD) == -1, "a whole unit is no device");
	CHECK(fake_disk_read("ufs_boot", 3, data, 1024, &resid) == 0 && resid == 0 && is_disk(BOOT, 3 * 512, data, 1024), "sectors 3 and 4 of boot");
	CHECK(asked_n == 1 && asked[0].op == BLOCK_OP_READ && asked[0].part == BOOT && asked[0].lba == 3 && asked[0].count == 2,
	    "one request of the loader: blocks %llu, %llu of them", (unsigned long long)asked[0].lba, (unsigned long long)asked[0].count);
	/* what a program asks a disk: darwin is counted in its own blocks until it is told 512 */
	CHECK(fake_disk_ioctl("ufs_darwin", DKIOCGETBLOCKSIZE, &size) == 0 && size == 4096, "blocks of %u", size);
	CHECK(fake_disk_ioctl("ufs_darwin", DKIOCGETBLOCKCOUNT, &count) == 0 && count == DARWIN_BLOCKS, "%llu of them", (unsigned long long)count);
	size = 512;
	CHECK(fake_disk_ioctl("ufs_darwin", DKIOCSETBLOCKSIZE, &size) == 0, "counted in 512");
	CHECK(fake_disk_ioctl("ufs_darwin", DKIOCGETBLOCKCOUNT, &count) == 0 && count == DARWIN_BLOCKS * 8, "then %llu", (unsigned long long)count);
	CHECK(fake_disk_ioctl("ufs_darwin", DKIOCGETPHYSICALBLOCKSIZE, &size) == 0 && size == 4096, "the flash's own blocks stay 4096");
	CHECK(fake_disk_ioctl("ufs_darwin", DKIOCGETMAXBLOCKCOUNTREAD, &count) == 0 && count == BUFFER / 512, "a request is a bufferful at most");
	CHECK(fake_disk_read("ufs_darwin", 8 * 5 + 1, data, 512, &resid) == 0 && is_disk(DARWIN, 5 * 4096 + 512, data, 512), "and a sector is read as one");
	for (uint32_t wrong = 0; wrong < 4; wrong++) {
		static const uint32_t sizes[] = { 256, 8192, 1000, 0 };

		size = sizes[wrong];
		CHECK(fake_disk_ioctl("ufs_darwin", DKIOCSETBLOCKSIZE, &size) == EINVAL, "not counted in %u", size);
	}
	CHECK(fake_disk_ioctl("ufs_darwin", DKIOCISWRITABLE, &writable) == 0 && writable == 0, "the block device is not writable");
	CHECK(fake_disk_ioctl("ufs_darwin", 0x1234, &size) == ENOTTY, "nothing else is answered");
	CHECK(writes_asked == 0 && mapped_elsewhere == 0, "no write was asked for, nothing else was mapped");
}

/* a read is of bytes: from any offset, of any length, over as many of the loader's buffers as it takes */
static void
reads_any_alignment(void)
{
	static uint8_t data[3 * BUFFER];
	size_t done = 0, resid = 0;
	uint64_t end = 32 * 4096;

	loader("");
	hakios_ufs_init();
	CHECK(fake_dev_pread("rufs_darwin", data, 5000, AT(7) + 100, &done) == 0 && done == 5000 && is_disk(DARWIN, 7 * 4096 + 100, data, 5000),
	    "5000 bytes from the middle of block 7");
	CHECK(asked_n == 1 && asked[0].lba == 7 && asked[0].count == 2, "the two blocks that hold them: %llu, %llu",
	    (unsigned long long)asked[0].lba, (unsigned long long)asked[0].count);
	asked_n = 0;
	CHECK(fake_dev_pread("rufs_darwin", data, 2 * BUFFER + 4096, AT(100), &done) == 0 && done == 2 * BUFFER + 4096 &&
	    is_disk(DARWIN, 100 * 4096, data, 2 * BUFFER + 4096), "more than two buffers");
	CHECK(asked_n == 3 && asked[0].count == 16 && asked[1].lba == 116 && asked[1].count == 16 && asked[2].lba == 132 && asked[2].count == 1,
	    "in three requests, none longer than the buffer: %u", asked_n);
	CHECK(too_long == 0, "the loader was never asked for more than its buffer holds");
	/* super is 32 blocks: a read that reaches its end gets what there is */
	CHECK(fake_dev_pread("rufs_super", data, 8192, (off_t)end - 4096 - 10, &done) == 0 && done == 4106 &&
	    is_disk(SUPER, end - 4106, data, 4106), "up to the end: %zu bytes", done);
	CHECK(fake_dev_pread("rufs_super", data, 4096, (off_t)end, &done) == 0 && done == 0, "at the end: none");
	CHECK(fake_dev_pread("rufs_super", data, 4096, -4096, &done) == EINVAL, "before the start: refused");
	asked_n = 0;
	CHECK(fake_disk_read("ufs_super", 31, data, 8192, &resid) == 0 && resid == 4096 && is_disk(SUPER, 31 * 4096, data, 4096),
	    "a block request over the end is cut there: %zu left", resid);
	CHECK(fake_disk_read("ufs_super", 32, data, 4096, &resid) == 0 && resid == 4096, "at the end: nothing, and no error");
	CHECK(fake_disk_read("ufs_super", 33, data, 4096, &resid) == EINVAL, "past it: refused");
	CHECK(asked_n == 1, "and only the first of those three reached the loader: %u", asked_n);
	CHECK(n("ufs_errors") == 0 && n("ufs_requests") == 6, "counted: %llu requests", (unsigned long long)n("ufs_requests"));
}

/* without ufs_write=1 nothing of the storage takes a write, whoever asks and wherever */
static void
read_only_by_default(void)
{
	static uint8_t data[4096];
	size_t done = 9, resid = 0;

	loader("");
	hakios_ufs_init();
	CHECK(try_as_root("var_busy", 1) == 0, "(the writer has said it is the one)");
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(WRITE_FIRST), &done) == EROFS && done == 0, "darwin, where a write would go: refused");
	CHECK(fake_dev_pwrite("rufs_boot", data, 512, 0, &done) == EROFS, "boot: refused");
	CHECK(fake_dev_open("rufs_darwin", FREAD | FWRITE) == EROFS && fake_disk_open("ufs_darwin", FREAD | FWRITE) == EROFS, "not opened for writing");
	CHECK(fake_disk_write("ufs_darwin", WRITE_FIRST * 8, data, 4096, &resid) == EROFS, "the block device: refused");
	CHECK(asked_n == 0 && writes_asked == 0, "and the loader was asked nothing: %u", asked_n);
	CHECK(!logged("takes writes"), "nothing is said of writing: %s", log_text);
}

/* with it, the port's own partition takes whole blocks from the block past what the build puts there, and nothing else does */
static void
writes_only_past_the_build(void)
{
	static uint8_t data[3 * 4096], back[3 * 4096];
	size_t done = 9, resid = 0;

	loader("ufs_write=1");
	hakios_ufs_init();
	CHECK(logged("ufs: /dev/rufs_darwin takes writes, whole blocks from 2042368 on"), "said: %s", log_text);
	for (unsigned i = 0; i < sizeof(data); i++) {
		data[i] = (uint8_t)(i * 13 + 5);
	}
	CHECK(try_as_root("var_busy", 1) == 0, "the writer says it is the one");
	CHECK(fake_dev_open("rufs_darwin", FREAD | FWRITE) == 0, "darwin's character device opens for writing");
	/* the first block that may be written, and the two after it */
	CHECK(fake_dev_pwrite("rufs_darwin", data, sizeof(data), AT(WRITE_FIRST), &done) == 0 && done == sizeof(data), "three blocks from the first one allowed");
	CHECK(writes_asked == 1 && asked[0].op == BLOCK_OP_WRITE && asked[0].part == DARWIN && asked[0].lba == WRITE_FIRST && asked[0].count == 3,
	    "one write asked of the loader: blocks %llu, %llu of them", (unsigned long long)asked[0].lba, (unsigned long long)asked[0].count);
	CHECK(kept_n == 3 && memcmp(kept[0].data, data, 4096) == 0 && memcmp(kept[2].data, data + 8192, 4096) == 0, "with the writer's bytes");
	CHECK(flushes >= 1, "which left this core's cache before the loader was asked");
	CHECK(fake_dev_pread("rufs_darwin", back, sizeof(back), AT(WRITE_FIRST), &done) == 0 && memcmp(back, data, sizeof(data)) == 0, "and they read back");
	/* the last block of the partition */
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(DARWIN_BLOCKS - 1), &done) == 0 && done == 4096, "the last block");
	/* the block before the first one allowed is the build's: the Darwin volume and the cryptexes */
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(WRITE_FIRST - 1), &done) == EROFS && done == 0, "the block before: refused");
	CHECK(fake_dev_pwrite("rufs_darwin", data, 8192, AT(WRITE_FIRST - 1), &done) == EROFS && done == 0, "nor a write that begins there and goes on into what is allowed");
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, 0, &done) == EROFS, "the partition's first block: refused");
	/* past the partition's end */
	CHECK(fake_dev_pwrite("rufs_darwin", data, 8192, AT(DARWIN_BLOCKS - 1), &done) == EROFS && done == 0, "over the end: refused whole");
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(DARWIN_BLOCKS), &done) == EROFS, "at the end: refused");
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(DARWIN_BLOCKS + 100), &done) == EROFS, "past it: refused");
	/* whole blocks only: nothing is read before a write */
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(WRITE_FIRST) + 512, &done) == EINVAL, "from the middle of a block: refused");
	CHECK(fake_dev_pwrite("rufs_darwin", data, 1000, AT(WRITE_FIRST), &done) == EINVAL, "part of a block: refused");
	/* every other partition, and darwin's block device */
	CHECK(fake_dev_pwrite("rufs_super", data, 4096, 0, &done) == EROFS && fake_dev_pwrite("rufs_boot", data, 512, 0, &done) == EROFS, "another partition: refused");
	CHECK(fake_dev_open("rufs_super", FREAD | FWRITE) == EROFS, "which does not open for writing either");
	CHECK(fake_disk_write("ufs_darwin", WRITE_FIRST * 8, data, 4096, &resid) == EROFS && fake_disk_open("ufs_darwin", FWRITE) == EROFS,
	    "darwin's block device, where a file system would be: refused");
	CHECK(writes_asked == 2 && wrong_writes == 0, "of all that, the loader was asked for the two writes that are the port's: %u, %u of them wrong",
	    writes_asked, wrong_writes);
	CHECK(n("ufs_writes") == 2 && n("ufs_write_bytes") == 4 * 4096 && n("ufs_write_refused") >= 6 && n("ufs_write_errors") == 0,
	    "counted: %llu writes, %llu bytes, %llu refused here", (unsigned long long)n("ufs_writes"), (unsigned long long)n("ufs_write_bytes"),
	    (unsigned long long)n("ufs_write_refused"));
	CHECK(fake_dev_close("rufs_darwin") == 0, "closed");
}

/* a long write goes a bufferful at a time, and arrives whole */
static void
long_write(void)
{
	static uint8_t data[2 * BUFFER + 8192];
	size_t done = 0;
	bool same = true;

	loader("ufs_write=1");
	hakios_ufs_init();
	for (unsigned i = 0; i < sizeof(data); i++) {
		data[i] = (uint8_t)(i ^ (i >> 11));
	}
	CHECK(try_as_root("var_busy", 1) == 0, "(the writer has said it is the one)");
	CHECK(fake_dev_pwrite("rufs_darwin", data, sizeof(data), AT(WRITE_FIRST + 1000), &done) == 0 && done == sizeof(data), "34 blocks: %zu bytes went", done);
	CHECK(writes_asked == 3 && asked[0].count == 16 && asked[1].lba == WRITE_FIRST + 1016 && asked[1].count == 16 && asked[2].lba == WRITE_FIRST + 1032 &&
	    asked[2].count == 2, "in three requests, none longer than the buffer: %u", writes_asked);
	for (unsigned i = 0; i < 34; i++) {
		same = same && written(DARWIN, WRITE_FIRST + 1000 + i) != NULL && memcmp(written(DARWIN, WRITE_FIRST + 1000 + i), data + i * 4096, 4096) == 0;
	}
	CHECK(same && kept_n == 34, "every block has the writer's bytes: %u blocks", kept_n);
	CHECK(too_long == 0 && wrong_writes == 0, "and nothing else was asked for");
}

/* one writer at a time, and it says so first; a claim left by a process that is gone can be taken */
static void
writer_claims_first(void)
{
	static uint8_t data[4096];
	size_t done = 0;

	loader("ufs_write=1");
	hakios_ufs_init();
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(WRITE_FIRST), &done) == EPERM && writes_asked == 0, "without the claim: refused");
	CHECK(try_as_root("var_busy", 7) == EINVAL, "the claim is 1 or 0");
	fake_pid = 200;
	fake_other_pid = 200;
	CHECK(try_as_root("var_busy", 1) == 0 && get("var_busy") == 200, "another process takes it: held by %u", get("var_busy"));
	fake_pid = 100;                 /* this one, while the other is alive */
	CHECK(try_as_root("var_busy", 1) == EBUSY, "then it is not to be had");
	CHECK(try_as_root("var_busy", 0) == EPERM, "nor given back by one that does not hold it");
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(WRITE_FIRST), &done) == EPERM && writes_asked == 0, "and a write without it is refused");
	fake_other_pid = 0;             /* the holder was killed */
	CHECK(try_as_root("var_busy", 1) == 0 && get("var_busy") == 100, "left by a process that is gone, it is taken");
	CHECK(logged("var_store: the claim on the store was left by process 200, which is gone"), "and that is said: %s", log_text);
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(WRITE_FIRST), &done) == 0 && writes_asked == 1, "and its holder writes");
	CHECK(try_as_root("var_busy", 1) == 0 && get("var_busy") == 100, "taken again by its holder: still its own");
	CHECK(try_as_root("var_busy", 0) == 0 && get("var_busy") == 0, "given back");
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(WRITE_FIRST), &done) == EPERM && writes_asked == 1, "after which a write is refused again");
}

/*
 * ufs_write=1 is not enough: the loader has to offer the same partition from the same block, and that partition has to be the
 * port's own in everything the table says of it. Otherwise nothing takes a write.
 */
static void
partition_must_be_the_ports(void)
{
	static const char *const cases[] = {
		"the loader offers no partition to write into",         /* 0: a loader without ufs_write=1 */
		"the loader offers another partition",                  /* 1 */
		"the loader offers no partition to write into",         /* 2: from another block than the board's */
		"it does not begin where it did",                       /* 3 */
		"it is not the size it was",                            /* 4 */
		"its blocks are not 4096 bytes",                        /* 5 */
		"it is not on the first logical unit",                  /* 6 */
		"darwin is not among the partitions",                   /* 7 */
		"the loader offers no partition to write into",         /* 8: an offer past the table */
		"this board's file does not say which partition is the port's own",     /* 9 */
	};
	const char *which = getenv("UFS_CASE");
	unsigned i = which ? (unsigned)atoi(which) : 0;
	static uint8_t data[4096];
	size_t done = 0;

	loader("ufs_write=1");
	switch (i) {
	case 0: page->write_part_plus_one = 0; break;
	case 1: page->write_part_plus_one = SUPER + 1; break;
	case 2: page->write_first = WRITE_FIRST - 1; break;
	case 3: page->part[DARWIN].start_lba = DARWIN_FIRST + 8; break;
	case 4: page->part[DARWIN].blocks = DARWIN_BLOCKS + 1; break;
	case 5: page->part[DARWIN].block_size = 512; break;
	case 6: page->part[DARWIN].unit = 1; break;
	case 7: snprintf(page->part[DARWIN].name, sizeof(page->part[DARWIN].name), "darwin2"); break;
	case 8: page->write_part_plus_one = PARTS + 1; break;
	default: board = "phone-cmd"; break;            /* (a board with no storage { }) */
	}
	hakios_ufs_init();
	CHECK(logged(cases[i]), "case %u: said why: %s", i, log_text);
	CHECK(!logged("takes writes, whole blocks"), "case %u: and not that anything takes writes: %s", i, log_text);
	CHECK(try_as_root("var_busy", 1) == 0, "(the writer has said it is the one)");
	{
		int want_err = (i == 9) ? EPERM : EROFS;

		CHECK(fake_dev_pwrite(i == 7 ? "rufs_darwin2" : "rufs_darwin", data, 4096, AT(WRITE_FIRST), &done) == want_err && done == 0, "case %u: a write is refused", i);
		CHECK(fake_dev_pwrite("rufs_super", data, 4096, 0, &done) == want_err, "case %u: on the partition the loader named too", i);
	}
	CHECK(asked_n == 0, "case %u: the loader was asked nothing: %u", i, asked_n);
	CHECK(fake_dev_pread("rufs_super", data, 4096, 0, &done) == 0 && is_disk(SUPER, 0, data, 4096), "case %u: reading goes on as it did", i);
}

/* what the loader refuses or fails is an error to whoever asked, with what did not go */
static void
loader_fails(void)
{
	static uint8_t data[BUFFER + 4096];
	size_t done = 9;

	loader("ufs_write=1");
	hakios_ufs_init();
	CHECK(try_as_root("var_busy", 1) == 0, "(the writer has said it is the one)");
	answer_status = (int64_t)0x8000000000000007ull;         /* (EFI_DEVICE_ERROR) */
	CHECK(fake_dev_pread("rufs_super", data, 4096, 0, &done) == EIO && done == 0, "a read the loader fails: an error, no bytes");
	CHECK(logged("ufs: super: blocks 0..0: the loader's read failed (status 8000000000000007)"), "said: %s", log_text);
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(WRITE_FIRST), &done) == EIO && done == 0, "a write it fails: an error, nothing counted as written");
	CHECK(logged("the loader's write failed"), "said: %s", log_text);
	CHECK(n("ufs_errors") == 2 && n("ufs_write_errors") == 1 && n("ufs_writes") == 0, "counted: %llu errors, %llu of writing",
	    (unsigned long long)n("ufs_errors"), (unsigned long long)n("ufs_write_errors"));
	answer_status = 0;
	CHECK(fake_dev_pread("rufs_super", data, 4096, 0, &done) == 0 && done == 4096, "and the next request is asked as any other");
}

/* a loader that stops answering is given up on once, and asked nothing more */
static void
loader_goes_silent(void)
{
	static uint8_t data[4096];
	size_t done = 9;
	unsigned before;

	loader("ufs_write=1");
	hakios_ufs_init();
	CHECK(fake_dev_pread("rufs_super", data, 4096, 0, &done) == 0, "(a read while it answers)");
	silent = true;
	CHECK(fake_dev_pread("rufs_super", data, 4096, AT(1), &done) == EIO && done == 0, "no answer: an error in the end");
	CHECK(logged("ufs: no answer from the loader to request 42 in 20 s: the storage is off from now on"), "said: %s", log_text);
	before = page->ask.request;
	CHECK(try_as_root("var_busy", 1) == 0, "(the writer has said it is the one)");
	CHECK(fake_dev_pread("rufs_super", data, 4096, AT(2), &done) == EIO && fake_dev_pwrite("rufs_darwin", data, 4096, AT(WRITE_FIRST), &done) == EIO,
	    "after that every request is an error at once");
	CHECK(page->ask.request == before, "and nothing more is put into the page: %u, %u", page->ask.request, before);
}

/* while this kernel's own transfer list is in the controller, UEFI's driver must not be asked to ring: neither read nor write */
static void
not_while_the_list_is_in(void)
{
	static uint8_t data[4096];
	size_t done = 9;

	loader("ufs_write=1");
	hakios_ufs_init();
	CHECK(try_as_root("var_busy", 1) == 0, "(the writer has said it is the one)");
	list_in = true;
	CHECK(fake_dev_pread("rufs_super", data, 4096, 0, &done) == EIO && done == 0, "a read: an error");
	CHECK(logged("ufs: super: not asked of the loader while this kernel's own transfer list is in"), "said: %s", log_text);
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(WRITE_FIRST), &done) == EIO && done == 0, "a write: an error");
	CHECK(asked_n == 0, "and the loader was asked nothing: %u", asked_n);
	list_in = false;
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(WRITE_FIRST), &done) == 0 && writes_asked == 1, "with the list out, the write goes");
}

/* a page that is not the loader's, or that says things no request could be made with: no devices */
static void
page_not_usable(void)
{
	static const char *const cases[] = {
		"is not one this kernel knows", "is not one this kernel knows", "is not one this kernel knows", "is not one this kernel knows",
		"its buffer is not whole blocks of 4096 bytes", "its buffer is not whole blocks of 4096 bytes", "its buffer is not whole blocks of 4096 bytes",
		"a partition's block size is not a power of two", "a partition's block size is not a power of two", "a partition's block size is not a power of two",
		"a partition's size in bytes is more than 64 bits hold", "a partition's name has no end",
	};
	const char *which = getenv("UFS_CASE");
	unsigned i = which ? (unsigned)atoi(which) : 0;

	loader("ufs_write=1");
	switch (i) {
	case 0: page->magic ^= 1; break;
	case 1: page->version = BLOCK_VERSION + 1; break;
	case 2: page->size = sizeof(*page) - 128; break;
	case 3: page->parts = BLOCK_MAX_PARTS + 1; break;
	case 4: page->buffer_size = 0; break;
	case 5: page->buffer_size = 1000; break;
	case 6: page->buffer_pa = 0; break;
	case 7: page->part[BOOT].block_size = 0; break;
	case 8: page->part[SUPER].block_size = 3000; break;
	case 9: page->part[SUPER].block_size = 2 * BUFFER; break;
	case 10: page->part[SUPER].blocks = 1ull << 60; break;
	default: memset(page->part[BOOT].name, 'b', sizeof(page->part[BOOT].name)); break;
	}
	hakios_ufs_init();
	CHECK(logged(cases[i]), "case %u: said: %s", i, log_text);
	CHECK(fake_dev_open("rufs_darwin", FREAD) == -1 && fake_disk_open("ufs_super", FREAD) == -1 && fake_disk_open("ufs_boot", FREAD) == -1,
	    "case %u: no devices", i);
	CHECK(asked_n == 0, "case %u: the loader was asked nothing", i);
}

/* the smallest buffer a page may offer, one block: a read of three blocks is three requests */
static void
a_buffer_of_one_block(void)
{
	static uint8_t data[3 * 4096];
	size_t done = 0;

	loader("");
	page->buffer_size = 4096;
	page->part[BOOT].block_size = 4096;     /* (no partition's blocks may be larger than the buffer) */
	hakios_ufs_init();
	CHECK(fake_dev_pread("rufs_darwin", data, sizeof(data), AT(10), &done) == 0 && done == sizeof(data) &&
	    is_disk(DARWIN, 10 * 4096, data, sizeof(data)), "read: %s", log_text);
	CHECK(asked_n == 3 && asked[0].count == 1 && asked[1].lba == 11 && asked[2].lba == 12 && asked[2].count == 1,
	    "a block a request: %u requests", asked_n);
	CHECK(too_long == 0, "none longer than the buffer");
}

/* a partition as large as 64 bits of bytes hold, to the block: a page to use (one block more is not: page_not_usable) */
static void
the_largest_partition(void)
{
	static uint8_t data[4096];
	size_t done = 0;

	loader("");
	page->part[SUPER].blocks = UINT64_MAX / 4096;
	hakios_ufs_init();
	CHECK(!logged("more than 64 bits hold"), "used: %s", log_text);
	CHECK(fake_dev_pread("rufs_super", data, 4096, AT(1), &done) == 0 && done == 4096, "and read");
}

/* the run is ending: nothing more is asked of the loader */
static void
closing(void)
{
	static uint8_t data[4096];
	size_t done = 9;

	loader("ufs_write=1");
	hakios_ufs_init();
	CHECK(try_as_root("var_busy", 1) == 0, "(the writer has said it is the one)");
	CHECK(fake_dev_pread("rufs_super", data, 4096, 0, &done) == 0, "(a read before)");
	hakios_ufs_close();
	CHECK(fake_dev_pread("rufs_super", data, 4096, AT(1), &done) == EIO && fake_dev_pwrite("rufs_darwin", data, 4096, AT(WRITE_FIRST), &done) == EIO,
	    "after the close: errors");
	CHECK(asked_n == 1, "and the loader saw the one request from before: %u", asked_n);
}

/*
 * the run ends while a write is on its way: its bytes are going into the loader's buffer when the thread that hands the phone back
 * says nothing more is to be asked and finds nothing asked -- then the write must not be asked for after all, for the loader would
 * serve it once the kernel is gone (in the next run, from a buffer it has filled with its own reads by then)
 */
static volatile uint32_t request_at_close;

static void *
closer(void *unused __unused)
{
	hakios_ufs_close();
	request_at_close = page->ask.request;
	return NULL;
}

static void
the_run_ends_meanwhile(void)
{
	pthread_t thread;

	pthread_create(&thread, NULL, closer, NULL);
	pthread_join(thread, NULL);
}

static void
closing_while_a_write_is_on_its_way(void)
{
	static uint8_t data[4096];
	size_t done = 9;

	loader("ufs_write=1");
	hakios_ufs_init();
	CHECK(try_as_root("var_busy", 1) == 0, "(the writer has said it is the one)");
	while_flushing = the_run_ends_meanwhile;
	CHECK(fake_dev_pwrite("rufs_darwin", data, sizeof(data), AT(WRITE_FIRST), &done) == EIO && done == 0, "the write: an error, nothing written");
	usleep(20000);                          /* (time for a loader to see a request, were there one) */
	CHECK(page->ask.request == request_at_close && page->ask.request == 40 && asked_n == 0 && writes_asked == 0,
	    "nothing was asked after the close had found the loader done: request %u, %u at the close, %u asked", page->ask.request,
	    request_at_close, asked_n);
}

/* the data volume's saver is asked on the way out, and waited for no longer than said */
static void *
saver(void *unused __unused)
{
	while (get("var_save") != VAR_SAVE_WANTED) {
		usleep(200);
	}
	(void)try_as_root("var_save", VAR_SAVE_DONE);
	return NULL;
}

static void
saver_is_asked(void)
{
	pthread_t thread;

	loader("ufs_write=1 var_save_ms=400");
	hakios_ufs_init();
	/* the saver's 400 ms in real time: divided by loader()'s 1000 they were 8 ms, and a thread of the
	 * test scheduled later than that on a loaded machine (qemu-aarch64) read as one that does not
	 * answer. The wait ends when the saver answers, so only the part where it does not takes 400 ms. */
	fake_delay_divisor = 1;
	hakios_var_save_on_return();
	CHECK(!logged("var_store:"), "no saver registered: nothing is asked, nothing waited for: %s", log_text);
	CHECK(try_as_root("var_save", VAR_SAVE_DONE) == EINVAL, "done is an answer, not a thing to say unasked");
	CHECK(try_as_root("var_save", VAR_SAVE_IDLE) == 0 && get("var_save") == VAR_SAVE_IDLE, "a saver registers");
	pthread_create(&thread, NULL, saver, NULL);
	hakios_var_save_on_return();
	pthread_join(thread, NULL);
	CHECK(logged("var_store: the run is ending: the data volume is asked for") && logged("var_store: the saver has finished after"),
	    "asked, and its answer taken: %s", log_text);
	/* one that registered and then does not answer */
	CHECK(try_as_root("var_save", VAR_SAVE_NONE) == 0 && try_as_root("var_save", VAR_SAVE_IDLE) == 0, "(registered again)");
	hakios_var_save_on_return();
	CHECK(logged("var_store: the saver did not answer in 400 ms: the store keeps what it had"), "not waited for longer than said: %s", log_text);
}

/* the driver's own checks of a write, behind the character device's: whole blocks, of the one partition, or nothing */
static void
the_writes_own_checks(void)
{
	static uint8_t data[8192];

	loader("ufs_write=1");
	hakios_ufs_init();
	CHECK(ufs_write(DARWIN, AT(WRITE_FIRST) + 512, data, 4096) == EINVAL, "from the middle of a block: refused");
	CHECK(ufs_write(DARWIN, AT(WRITE_FIRST), data, 0) == EINVAL, "nothing at all: refused");
	CHECK(ufs_write(DARWIN, AT(WRITE_FIRST), data, 1000) == EINVAL, "part of a block: refused");
	CHECK(ufs_write(SUPER, AT(1), data, 4096) == EROFS && ufs_write(BOOT, 0, data, 512) == EROFS, "another partition: refused");
	CHECK(writes_asked == 0, "the loader was asked for none: %u", writes_asked);
	CHECK(ufs_write(DARWIN, AT(WRITE_FIRST), data, 4096) == 0 && writes_asked == 1, "a whole block of its own goes");
	ufs_write_restore();
}

/* a read from the start of a block that ends inside one goes through the bounce: not a byte past what was asked for */
static void
reads_short_of_a_block(void)
{
	uint8_t *data = malloc(5000);           /* (the sanitizers see a byte written past it) */

	loader("");
	hakios_ufs_init();
	CHECK(data != NULL && ufs_read(DARWIN, AT(7), data, 5000) == 0 && is_disk(DARWIN, 7 * 4096, data, 5000), "read");
	free(data);
}

/* a read that begins where the one before ended, in the same partition, is counted as following it */
static void
reads_that_follow(void)
{
	static uint8_t data[4096];

	loader("");
	hakios_ufs_init();
	CHECK(ufs_read(DARWIN, AT(10), data, 4096) == 0 && ufs_read(DARWIN, AT(11), data, 4096) == 0 && ufs_sequential == 1,
	    "the second follows the first: %llu", (unsigned long long)ufs_sequential);
	CHECK(ufs_read(SUPER, AT(12), data, 4096) == 0 && ufs_sequential == 1, "where it ended, in another partition: not");
	CHECK(ufs_read(SUPER, AT(20), data, 4096) == 0 && ufs_sequential == 1, "elsewhere in the same: not");
}

/* the driver's devices are its block and its character devices, and only once it is up */
static void
its_devices(void)
{
	loader("");
	CHECK(!hakios_ufs_dev(makedev(0, 2)), "none before it is up");
	hakios_ufs_init();
	CHECK(ufs_bmajor >= 0 && ufs_cmajor >= 0 && ufs_bmajor != ufs_cmajor, "both made: %d, %d", ufs_bmajor, ufs_cmajor);
	CHECK(hakios_ufs_dev(makedev(ufs_bmajor, 2)) && hakios_ufs_dev(makedev(ufs_cmajor, 2)), "the block and the character device");
	CHECK(!hakios_ufs_dev(makedev(ufs_bmajor + ufs_cmajor + 7, 2)), "not another driver's");
}

/* the report: the writing line when the store takes writes, none when it does not */
static void
the_report(void)
{
	loader("ufs_write=1");
	hakios_ufs_init();
	hakios_ufs_report("now");
	CHECK(logged("ufs: now: 0 requests") && logged("ufs: now: 0 writes into darwin, 0 bytes"), "said: %s", log_text);
}

static void
the_report_read_only(void)
{
	loader("");
	hakios_ufs_init();
	hakios_ufs_report("now");
	CHECK(logged("ufs: now: 0 requests") && !logged("writes into darwin"), "said: %s", log_text);
}

/* a loader that was not asked for the storage: nothing */
static void
off_without_the_loader(void)
{
	loader("");
	boot_args = "ufs_write=1";
	hakios_ufs_init();
	CHECK(log_text[0] == 0 && fake_dev_open("rufs_darwin", FREAD) == -1, "no devices, nothing said: %s", log_text);
	hakios_ufs_close();
	hakios_var_save_on_return();
	CHECK(log_text[0] == 0 && asked_n == 0, "nor on the way out: %s", log_text);
}

/* ---- the way between the loader and this kernel's own driver ------------------------------------------------ */

/* darwin through this kernel's own driver, from where its unit has it; a read of it that fails, and through the loader from
 * then on, the driver's list put out */
static void
through_its_own_driver(void)
{
	static uint8_t data[3 * 4096];
	size_t done = 0;

	loader("");
	hakios_ufs_init();
	ufs_lun[DARWIN] = 0;
	ufs_lun_offset[DARWIN] = DARWIN_ON_ITS_UNIT;
	ufs_native_on = true;
	native_error = 0;
	CHECK(fake_dev_pread("rufs_darwin", data, sizeof(data), AT(5) + 100, &done) == 0 && done == sizeof(data) &&
	    is_disk(DARWIN, 5 * 4096 + 100, data, sizeof(data)), "read through it: %s", log_text);
	CHECK(native_reads == 1 && asked_n == 0, "the loader asked nothing: %u reads, %u asked", native_reads, asked_n);
	native_error = EIO;
	memset(data, 0, sizeof(data));
	CHECK(fake_dev_pread("rufs_darwin", data, sizeof(data), AT(7), &done) == 0 && is_disk(DARWIN, 7 * 4096, data, sizeof(data)),
	    "a read that failed there, made through the loader: %s", log_text);
	CHECK(!ufs_native_on && ufs_native_fallbacks == 1 && switched_out == 1 && asked_n >= 1, "through the loader from now on, the "
	    "list out: %llu, %u", (unsigned long long)ufs_native_fallbacks, switched_out);
	CHECK(logged("ufs: darwin: bytes 28672..40959: this kernel's own read failed (5); through the loader from now on"), "said: %s",
	    log_text);
	native_reads = 0;
	CHECK(fake_dev_pread("rufs_darwin", data, 4096, AT(9), &done) == 0 && native_reads == 0, "and not tried again");
}

/* a partition its own driver does not know the unit of goes through the loader */
static void
a_unit_not_known(void)
{
	static uint8_t data[4096];
	size_t done = 0;

	loader("");
	hakios_ufs_init();
	ufs_native_on = true;
	native_error = 0;
	CHECK(fake_dev_pread("rufs_super", data, sizeof(data), AT(1), &done) == 0 && is_disk(SUPER, 4096, data, sizeof(data)),
	    "read: %s", log_text);
	CHECK(native_reads == 0 && asked_n == 1 && ufs_native_on, "through the loader, the driver still on");
}

/* a write has the driver's list out for its length: reads meanwhile through the loader, not a failure; closed, the list back */
static void
writing_has_its_list_out(void)
{
	static uint8_t data[4096], back[4096];
	size_t done = 0;

	loader("ufs_write=1");
	hakios_ufs_init();
	ufs_lun[DARWIN] = 0;
	ufs_lun_offset[DARWIN] = DARWIN_ON_ITS_UNIT;
	ufs_native_on = true;
	native_error = 0;
	switch_in_error = 0;
	memset(data, 0x3c, sizeof(data));
	CHECK(try_as_root("var_busy", 1) == 0 && fake_dev_open("rufs_darwin", FREAD | FWRITE) == 0, "(the writer, and its device)");
	CHECK(fake_dev_pwrite("rufs_darwin", data, sizeof(data), AT(WRITE_FIRST), &done) == 0, "written: %s", log_text);
	CHECK(switched_out == 1 && !ufs_native_on && ufs_write_busy, "the list out for the write: %u", switched_out);
	native_error = EIO;                     /* (its list out: a read there would fail) */
	CHECK(fake_dev_pread("rufs_darwin", back, sizeof(back), AT(3), &done) == 0 && is_disk(DARWIN, 3 * 4096, back, sizeof(back)),
	    "a read meanwhile, through the loader");
	CHECK(ufs_native_fallbacks == 0 && native_reads == 0, "not a failure: %llu", (unsigned long long)ufs_native_fallbacks);
	CHECK(fake_dev_pwrite("rufs_darwin", data, sizeof(data), AT(WRITE_FIRST + 1), &done) == 0 && switched_out == 1,
	    "a second write: the list stays out (%u)", switched_out);
	CHECK(fake_dev_close("rufs_darwin") == 0, "closed");
	CHECK(switched_in == 1 && ufs_native_on && !ufs_write_busy, "the list back in, reads through it again: %u", switched_in);
}

/*
 * a read that comes in while the writing is over and the list goes back in: it goes the loader's way (the list was out when it
 * looked), waits for the mailbox the switch holds, and finds the list in -- and then goes through the list, not an error
 */
static uint8_t reader_data[2 * 4096];
static volatile int reader_error = -1;
static volatile bool reader_started;

static void *
reader(void *unused __unused)
{
	size_t done = 0;

	reader_started = true;
	reader_error = fake_dev_pread("rufs_darwin", reader_data, sizeof(reader_data), AT(11), &done);
	if (reader_error == 0 && done != sizeof(reader_data)) {
		reader_error = -2;
	}
	return NULL;
}

static pthread_t reader_thread;

static void
a_reader_arrives(void)
{
	list_in = true;                         /* (the switch itself: the list is in from here on) */
	pthread_create(&reader_thread, NULL, reader, NULL);
	while (!reader_started) {
		usleep(100);
	}
	usleep(50000);                          /* (long enough for it to be waiting for the mailbox) */
}

static void
a_read_while_the_list_goes_back(void)
{
	static uint8_t data[4096];
	size_t done = 0;

	loader("ufs_write=1");
	hakios_ufs_init();
	ufs_lun[DARWIN] = 0;
	ufs_lun_offset[DARWIN] = DARWIN_ON_ITS_UNIT;
	ufs_native_on = true;
	native_error = 0;
	switch_in_error = 0;
	memset(data, 0x5a, sizeof(data));
	CHECK(try_as_root("var_busy", 1) == 0 && fake_dev_open("rufs_darwin", FREAD | FWRITE) == 0, "(the writer, and its device)");
	CHECK(fake_dev_pwrite("rufs_darwin", data, sizeof(data), AT(WRITE_FIRST), &done) == 0 && switched_out == 1 && !list_in, "written, the list out");
	while_switching_in = a_reader_arrives;
	CHECK(fake_dev_close("rufs_darwin") == 0 && switched_in == 1 && ufs_native_on, "closed: the list back in");
	pthread_join(reader_thread, NULL);
	CHECK(reader_error == 0 && is_disk(DARWIN, 11 * 4096, reader_data, sizeof(reader_data)),
	    "the read that came in meanwhile has its bytes, not an error: %d (%s)", reader_error, log_text);
	CHECK(ufs_native_fallbacks == 0, "and it is no failure of the list's: %llu", (unsigned long long)ufs_native_fallbacks);
}

/* which partitions ufs_check=1 takes for an image's: the name, or the name with its slot (_a, _b), and nothing else */
static void
reference_names(void)
{
	static const struct { const char *name; bool is; } names[] = {
		{ "tz", true }, { "tz_a", true }, { "tz_b", true }, { "tz_c", false }, { "tz_", false }, { "tz_ab", false }, { "tzz", false },
		{ "t", false }, { "xtz", false }, { "tz_A", false }, { "", false },
	};

	for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
		CHECK(ufs_is_reference(names[i].name, "tz") == names[i].is, "\"%s\": %s", names[i].name, names[i].is ? "tz's" : "not tz's");
	}
}

/* ---- requests that do not wait --------------------------------------------------------------------------- */

/* (darwin is counted in its own 4 KB blocks) a file system's read-ahead: the requests return at once and are served by the driver's threads, each with its own bytes */
static void
read_ahead_by_its_threads(void)
{
	static uint8_t data[8][3 * 4096];
	static struct buf requests[8];
	bool all = false;

	loader("");
	hakios_ufs_init();
	CHECK(logged("ufs: 4 threads serve the requests that do not wait"), "said: %s", log_text);
	for (unsigned i = 0; i < 8; i++) {
		CHECK(fake_disk_read_async("ufs_darwin", 20 + 7 * i, data[i], sizeof(data[i]), &requests[i]) == 0, "asked %u", i);
	}
	for (int waited = 0; !all && waited < 5000; waited++) {
		all = true;
		for (unsigned i = 0; i < 8; i++) {
			all &= requests[i].done;
		}
		usleep(1000);
	}
	CHECK(all, "all eight done");
	for (unsigned i = 0; i < 8; i++) {
		CHECK(requests[i].error == 0 && requests[i].resid == 0 && is_disk(DARWIN, (20 + 7 * i) * 4096ull, data[i], sizeof(data[i])),
		    "request %u: its bytes (error %d, resid %u)", i, requests[i].error, requests[i].resid);
	}
	CHECK(ufs_async == 8 && ufs_async_inline == 0 && ufs_queue_most >= 1, "eight through the queue: %llu", (unsigned long long)ufs_async);
	hakios_ufs_report("now");
	CHECK(logged("ufs: now: 8 requests that do not wait served by this driver's threads"), "reported: %s", log_text);
}

/* ufs_workers=0: each request served in the thread that asks, done when the call returns, as before */
static void
no_threads(void)
{
	static uint8_t data[4096];
	static struct buf request;

	loader("ufs_workers=0");
	hakios_ufs_init();
	CHECK(!logged("threads serve the requests"), "none started: %s", log_text);
	CHECK(fake_disk_read_async("ufs_darwin", 30, data, sizeof(data), &request) == 0 && request.done && request.error == 0 &&
	    is_disk(DARWIN, 30 * 4096, data, sizeof(data)), "done in the asker's thread");
	CHECK(ufs_async == 0, "none queued: %llu", (unsigned long long)ufs_async);
}

/* a request that waits is served in its own thread, whatever threads there are */
static void
a_request_that_waits(void)
{
	static uint8_t data[4096];
	size_t resid = 0;

	loader("");
	hakios_ufs_init();
	CHECK(fake_disk_read("ufs_darwin", 31, data, sizeof(data), &resid) == 0 && resid == 0 && is_disk(DARWIN, 31 * 4096, data,
	    sizeof(data)) && ufs_async == 0, "served at once, not queued");
}

/* ufs_ro=1 irreversibly blocks BLOCK_OP_WRITE even with ufs_write=1 on a board that has storage { } */
static void
ufs_ro_blocks_writes(void)
{
	static uint8_t data[4096];
	size_t done = 9;
	int req_err;

	loader("ufs_write=1 ufs_ro=1");
	hakios_ufs_init();
	CHECK(ufs_ro_latched && ro_latched_calls >= 1 && stub_ro_latched, "RO latch propagated to ufshc");
	CHECK(ufs_write_part == -1 && !ufs_var_native, "no write partition or native write window");
	CHECK(logged("read-only latch is set (ufs_ro=1)"), "logged RO refusal: %s", log_text);
	CHECK(try_as_root("var_busy", 1) == 0, "claim held");
	CHECK(fake_dev_open("rufs_darwin", FREAD | FWRITE) == EROFS, "cannot open for writing");
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(WRITE_FIRST), &done) == EPERM && done == 0, "ufs_cwrite returns EPERM");
	CHECK(ufs_write(DARWIN, AT(WRITE_FIRST), data, 4096) == EPERM, "ufs_write returns EPERM");
	lck_mtx_lock(&ufs_lock);
	req_err = ufs_request(BLOCK_OP_WRITE, DARWIN, WRITE_FIRST, 1, NULL, data);
	lck_mtx_unlock(&ufs_lock);
	CHECK(req_err == EPERM, "ufs_request(BLOCK_OP_WRITE) returns EPERM");
	CHECK(n("ufs_writes") == 0 && n("ufs_write_bytes") == 0 && writes_asked == 0,
	    "zero writes ever issued: ufs_writes=%llu, writes_asked=%u", (unsigned long long)n("ufs_writes"), writes_asked);
	CHECK(fake_dev_pread("rufs_darwin", data, 4096, AT(1), &done) == 0 && done == 4096 && is_disk(DARWIN, 4096, data, 4096),
	    "reads still work under ufs_ro=1");
}

/* board without storage { } defaults ufs_ro to 1 and cannot be weakened by ufs_ro=0 */
static void
ufs_ro_default_no_storage(void)
{
	static uint8_t data[4096];
	size_t done = 9;
	int req_err;

	loader("ufs_write=1 ufs_ro=0");
	board = "phone-cmd";                    /* no storage { } -> storage.blocks == 0 */
	hakios_ufs_init();
	CHECK(ufs_ro_latched && ro_latched_calls >= 1 && stub_ro_latched, "RO latch enforced despite ufs_ro=0");
	CHECK(ufs_write_part == -1, "no write partition");
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(WRITE_FIRST), &done) == EPERM && done == 0, "ufs_cwrite returns EPERM");
	lck_mtx_lock(&ufs_lock);
	req_err = ufs_request(BLOCK_OP_WRITE, DARWIN, WRITE_FIRST, 1, NULL, data);
	lck_mtx_unlock(&ufs_lock);
	CHECK(req_err == EPERM && n("ufs_writes") == 0 && writes_asked == 0, "ufs_request(BLOCK_OP_WRITE) blocked with ufs_writes==0");
}

/* ufs_native=1 primes UEFI slot 0 with a benign 1-block LUN-0 read before ufshc_probe(), with zero writes and RO preserved */
static void
ufs_native_primes_slot0(void)
{
	const char *which = getenv("UFS_CASE");
	unsigned i = which ? (unsigned)atoi(which) : 0;
	static uint8_t data[4096];
	size_t done = 9;
	int req_err;

	switch (i) {
	case 0:
		/* LUN 4 partition listed first, LUN 0 unit0 + partitions after: must prime LUN 0 (unit0), 1 block at LBA 0 */
		loader("ufs_native=1 ufs_ro=1");
		page->part[BOOT].unit = 4;
		hakios_ufs_init();
		CHECK(probe_calls == 1, "ufshc_probe called once: %u", probe_calls);
		CHECK(asked_at_probe == 1 && asked_n == 1, "one prime read before ufshc_probe: at_probe=%u total=%u",
		    asked_at_probe, asked_n);
		CHECK(probe_last_op == BLOCK_OP_READ && probe_last_part == UNIT0 && probe_last_lba == 0 && probe_last_count == 1,
		    "primed unit0 LBA 0 count 1 read: op=%u part=%u lba=%llu count=%llu",
		    probe_last_op, probe_last_part, (unsigned long long)probe_last_lba, (unsigned long long)probe_last_count);
		CHECK(page->part[probe_last_part].unit == 0 && page->part[probe_last_part].block_size == 4096,
		    "primed LUN 0 4KB entry: unit=%u bs=%u", page->part[probe_last_part].unit, page->part[probe_last_part].block_size);
		CHECK(logged("ufs: native: primed UEFI slot 0 via 1-block read of unit0 (unit 0, lba 0, 4096 B)"),
		    "logged prime success: %s", log_text);
		break;
	case 1:
		/* No unit0 on LUN 0, only a 4 KB LUN 0 partition (SUPER); others on LUN 4: falls back to LUN 0 partition */
		loader("ufs_native=1 ufs_ro=1");
		page->part[BOOT].unit = 4;
		page->part[UNIT0].unit = 4;
		page->part[DARWIN].unit = 4;
		page->part[SUPER].unit = 0;
		hakios_ufs_init();
		CHECK(probe_calls == 1 && asked_at_probe == 1 && asked_n == 1, "primed before probe: %u/%u/%u",
		    probe_calls, asked_at_probe, asked_n);
		CHECK(probe_last_op == BLOCK_OP_READ && probe_last_part == SUPER && probe_last_lba == 0 && probe_last_count == 1,
		    "primed LUN 0 partition super: op=%u part=%u lba=%llu count=%llu",
		    probe_last_op, probe_last_part, (unsigned long long)probe_last_lba, (unsigned long long)probe_last_count);
		CHECK(logged("ufs: native: primed UEFI slot 0 via 1-block read of super (unit 0, lba 0, 4096 B)"),
		    "logged partition prime: %s", log_text);
		break;
	case 2:
		/* No LUN 0 entries at all: skips cleanly without hanging or writing */
		loader("ufs_native=1 ufs_ro=1");
		for (uint32_t p = 0; p < PARTS; p++) {
			page->part[p].unit = 4;
		}
		hakios_ufs_init();
		CHECK(probe_calls == 1 && asked_at_probe == 0 && asked_n == 0, "skipped cleanly: probe=%u asked=%u",
		    probe_calls, asked_n);
		CHECK(logged("ufs: native: slot-0 prime skipped: no LUN 0 partition or unit"),
		    "logged skip: %s", log_text);
		break;
	case 3:
		/* ufs_native=2 (look only): does not prime */
		loader("ufs_native=2 ufs_ro=1");
		hakios_ufs_init();
		CHECK(probe_calls == 1 && asked_at_probe == 0 && asked_n == 0, "look-only did not prime: probe=%u asked=%u",
		    probe_calls, asked_n);
		break;
	default:
		/* Loader returns read error during prime: logs failure cleanly and still proceeds to ufshc_probe() */
		loader("ufs_native=1 ufs_ro=1");
		answer_status = (int64_t)0x8000000000000007ull;
		hakios_ufs_init();
		CHECK(probe_calls == 1 && asked_at_probe == 1 && asked_n == 1, "attempted prime then probed: %u/%u/%u",
		    probe_calls, asked_at_probe, asked_n);
		CHECK(logged("ufs: native: slot-0 prime failed on unit0"), "logged failure: %s", log_text);
		answer_status = 0;
		break;
	}
	/* In every case: ufs_ro_latched is preserved and zero writes ever occurred or can occur */
	CHECK(ufs_ro_latched && ro_latched_calls >= 1 && stub_ro_latched, "case %u: ufs_ro_latched preserved", i);
	CHECK(writes_asked == 0 && wrong_writes == 0 && n("ufs_writes") == 0 && n("ufs_write_bytes") == 0,
	    "case %u: zero writes: writes_asked=%u ufs_writes=%llu", i, writes_asked, (unsigned long long)n("ufs_writes"));
	CHECK(fake_dev_pwrite("rufs_darwin", data, 4096, AT(WRITE_FIRST), &done) == EPERM && done == 0,
	    "case %u: writes still blocked with EPERM", i);
	lck_mtx_lock(&ufs_lock);
	req_err = ufs_request(BLOCK_OP_WRITE, DARWIN, WRITE_FIRST, 1, NULL, data);
	lck_mtx_unlock(&ufs_lock);
	CHECK(req_err == EPERM && writes_asked == 0, "case %u: BLOCK_OP_WRITE still blocked", i);
}

/* ufs_nw=1 dry-run plans native pieces via ufshc_write_check(), writes 0 native bytes, and never seals windows */
static void
ufs_nw_dry_run_writes_zero_native_bytes(void)
{
	static uint8_t data[4096];
	size_t done = 0;

	loader("ufs_write=1 ufs_nw=1");
	hakios_ufs_init();
	/* Simulate native mapping active on LUN 0 and invoke ufs_nw_setup() */
	ufs_lun[DARWIN] = 0;
	ufs_lun_offset[DARWIN] = DARWIN_ON_ITS_UNIT;
	ufs_native_on = true;
	ufs_nw_setup();

	CHECK(ufs_nw == 1 && !ufs_nwr_on, "dry-run active, real native writes OFF");
	CHECK(windows_set_calls == 0 && !stub_writes_enabled, "dry-run never seals windows or enables native writes");
	CHECK(ufs_plan != NULL && ufs_plan_n == 1 && ufs_plan[0].lun == 0 &&
	    ufs_plan[0].first == DARWIN_ON_ITS_UNIT / 4096 + WRITE_FIRST &&
	    ufs_plan[0].blocks == DARWIN_BLOCKS - WRITE_FIRST,
	    "plan covers strictly [WRITE_FIRST, DARWIN_BLOCKS) on LUN 0 (RO system blocks excluded)");

	memset(data, 0x42, sizeof(data));
	CHECK(try_as_root("var_busy", 1) == 0 && fake_dev_open("rufs_darwin", FREAD | FWRITE) == 0, "claim & open");
	CHECK(fake_dev_pwrite("rufs_darwin", data, sizeof(data), AT(WRITE_FIRST), &done) == 0 && done == sizeof(data),
	    "write went through loader");
	CHECK(ufs_nw_planned == 1 && ufs_nw_pieces == 1 && ufs_nw_refused == 0,
	    "planned 1 piece, 0 refused: planned=%llu pieces=%llu refused=%llu",
	    (unsigned long long)ufs_nw_planned, (unsigned long long)ufs_nw_pieces, (unsigned long long)ufs_nw_refused);
	CHECK(native_writes == 0 && native_syncs == 0 && ufs_nw_native == 0,
	    "0 native bytes written in dry-run: writes=%u syncs=%u", native_writes, native_syncs);
	CHECK(fake_dev_close("rufs_darwin") == 0, "closed");
}

/* ufs_nwr=1 with ufs_ro=1 is unconditionally blocked */
static void
ufs_nwr_blocked_by_ufs_ro(void)
{
	static uint8_t data[4096];
	size_t done = 9;

	loader("ufs_write=1 ufs_nwr=1 ufs_ro=1");
	hakios_ufs_init();
	ufs_lun[DARWIN] = 0;
	ufs_lun_offset[DARWIN] = DARWIN_ON_ITS_UNIT;
	ufs_native_on = true;
	ufs_nw_setup();

	CHECK(ufs_ro_latched && stub_ro_latched, "RO latch active");
	CHECK(!ufs_nwr_on && ufs_nwr == 0 && windows_set_calls == 0 && !stub_writes_enabled,
	    "ufs_nwr=1 blocked by ufs_ro=1");
	CHECK(fake_dev_pwrite("rufs_darwin", data, sizeof(data), AT(WRITE_FIRST), &done) == EPERM && done == 0,
	    "write rejected with EPERM");
	CHECK(native_writes == 0 && writes_asked == 0, "zero writes issued");
}

/* ufs_nwr=1 performs native write + sync + readback verify, and disables native writes on readback mismatch */
static void
ufs_nwr_native_write_and_readback_mismatch(void)
{
	static uint8_t data[4096];
	size_t done = 0;

	loader("ufs_write=1 ufs_nwr=1");
	hakios_ufs_init();
	ufs_lun[DARWIN] = 0;
	ufs_lun_offset[DARWIN] = DARWIN_ON_ITS_UNIT;
	ufs_native_on = true;
	native_error = 0;
	stub_native_write_ok = true;
	ufs_nw_setup();

	CHECK(ufs_nwr_on && windows_set_calls == 1 && stub_writes_enabled, "native writes sealed & enabled");
	CHECK(try_as_root("var_busy", 1) == 0 && fake_dev_open("rufs_darwin", FREAD | FWRITE) == 0, "claim & open");

	/* First write succeeds natively with sync + clean readback */
	memset(data, 0x77, sizeof(data));
	CHECK(fake_dev_pwrite("rufs_darwin", data, sizeof(data), AT(WRITE_FIRST), &done) == 0 && done == sizeof(data),
	    "native write succeeded");
	CHECK(native_writes == 1 && native_syncs == 1 && ufs_nw_native == 1 && ufs_nw_bad == 0 && ufs_nwr_on,
	    "native write + sync + readback ok: writes=%u syncs=%u nw=%llu bad=%llu",
	    native_writes, native_syncs, (unsigned long long)ufs_nw_native, (unsigned long long)ufs_nw_bad);
	CHECK(writes_asked == 0, "loader mailbox not used while native writes succeed");

	/* Second write injects readback mismatch: must immediately disable native writes and call ufshc_writes_enable(false) */
	stub_readback_corrupt = true;
	memset(data, 0x88, sizeof(data));
	CHECK(fake_dev_pwrite("rufs_darwin", data, sizeof(data), AT(WRITE_FIRST + 1), &done) == 0 && done == sizeof(data),
	    "fallback to loader completed after readback mismatch");
	CHECK(!ufs_nwr_on && !stub_writes_enabled && ufs_nw_bad == 1,
	    "readback mismatch disabled native writes immediately: nwr_on=%u enabled=%u bad=%llu",
	    ufs_nwr_on, stub_writes_enabled, (unsigned long long)ufs_nw_bad);
	CHECK(logged("read back natively DIFFERENT") && logged("native writes OFF for the run"), "logged mismatch: %s", log_text);
	CHECK(writes_asked == 1, "fell back to loader for the mismatched write");
	CHECK(fake_dev_close("rufs_darwin") == 0, "closed");
}

/* var_store_guard shutdown handshake: SIGKILL shield active ONLY for saver PID during VAR_SAVE_WANTED */
static void *
shutdown_saver(void *unused __unused)
{
	usleep(10000);
	(void)try_as_root("var_save", VAR_SAVE_DONE);
	return NULL;
}

static void
var_saver_shielded_and_shutdown(void)
{
	pthread_t th;

	loader("ufs_write=1");
	hakios_ufs_init();
	fake_pid = 4242;
	CHECK(hakios_var_saver_shielded(4242) == 0, "not shielded before registering");
	CHECK(try_as_root("var_save", VAR_SAVE_IDLE) == 0, "saver registers as PID 4242");
	CHECK(hakios_var_saver_shielded(4242) == 0, "not shielded while IDLE");

	/* var_store_guard transitions VAR_SAVE_IDLE -> VAR_SAVE_WANTED */
	fake_pid = 5555;
	CHECK(try_as_root("var_save", VAR_SAVE_WANTED) == 0, "var_store_guard triggers VAR_SAVE_WANTED");
	CHECK(hakios_var_saver_shielded(4242) == 1, "saver PID 4242 shielded during VAR_SAVE_WANTED");
	CHECK(hakios_var_saver_shielded(5555) == 0, "other PID 5555 NOT shielded");
	CHECK(hakios_var_saver_shielded(0) == 0 && hakios_var_saver_shielded(-1) == 0, "invalid PIDs NOT shielded");

	/* reboot(2) hook calls apfs_rw_sync_all() and waits until saver writes VAR_SAVE_DONE */
	apfs_sync_calls = 0;
	pthread_create(&th, NULL, shutdown_saver, NULL);
	hakios_var_save_shutdown_wait();
	pthread_join(th, NULL);
	CHECK(apfs_sync_calls == 1, "apfs_rw_sync_all() called on shutdown wait");
	CHECK(get("var_save") == VAR_SAVE_DONE, "saver finished");
	CHECK(hakios_var_saver_shielded(4242) == 0, "shield released once VAR_SAVE_DONE");
}

/* ---- Native LUN 0 GPT fallback, magic guard, 64 MiB upper-half split, and M7.2A/M7.2B tests ---- */

static void
put_le32(uint8_t *p, uint32_t v)
{
	memcpy(p, &v, 4);
}

static void
put_le64(uint8_t *p, uint64_t v)
{
	memcpy(p, &v, 8);
}

static void
gpt_put_entry(uint8_t *arr, uint32_t idx, uint32_t esz, const char *name, uint64_t first_lba, uint64_t last_lba)
{
	uint8_t *e = arr + (uint64_t)idx * esz;

	memset(e, 0, esz);
	e[0] = 0x11;                    /* non-zero PartitionTypeGUID */
	e[16] = (uint8_t)(idx + 1);     /* UniquePartitionGUID */
	put_le64(e + 32, first_lba);
	put_le64(e + 40, last_lba);
	for (uint32_t i = 0; name[i] != '\0' && i < 36; i++) {
		e[56 + 2 * i] = (uint8_t)name[i];
		e[56 + 2 * i + 1] = 0;
	}
}

static void
gpt_build_header(uint8_t *hdr, uint32_t hsz, uint64_t part_lba, uint32_t num_entries, uint32_t entry_size)
{
	uint32_t crc;

	memset(hdr, 0, 4096);
	memcpy(hdr, "EFI PART", 8);
	put_le32(hdr + 8, 0x00010000u);
	put_le32(hdr + 12, hsz);
	put_le64(hdr + 24, 1);          /* MyLBA */
	put_le64(hdr + 72, part_lba);
	put_le32(hdr + 80, num_entries);
	put_le32(hdr + 84, entry_size);
	crc = crc32(0, hdr, hsz <= 4096 ? hsz : 92);
	put_le32(hdr + 16, crc);
}

static uint8_t sim_gpt_hdr[4096];
static uint8_t sim_gpt_arr[4096 * 4];
static uint8_t sim_lp_block[16384];
static uint64_t sim_lp_lun_lba;
static uint64_t sim_ext0_lba;
static bool sim_good_magic = true;

static int
sim_lun0_read(uint8_t lun, uint64_t offset, uint8_t *dst, uint64_t len)
{
	if (lun != 0 || offset % 4096 != 0 || len % 4096 != 0) {
		return EIO;
	}
	memset(dst, 0, (size_t)len);
	for (uint64_t at = 0; at < len; at += 4096) {
		uint64_t lba = (offset + at) / 4096;

		if (lba == 1) {
			memcpy(dst + at, sim_gpt_hdr, 4096);
		} else if (lba >= 2 && lba < 6) {
			memcpy(dst + at, sim_gpt_arr + (lba - 2) * 4096, 4096);
		} else if (sim_lp_lun_lba != 0 && lba >= sim_lp_lun_lba && lba < sim_lp_lun_lba + 4) {
			memcpy(dst + at, sim_lp_block + (lba - sim_lp_lun_lba) * 4096, 4096);
		} else if (sim_ext0_lba != 0 && lba == sim_ext0_lba) {
			if (sim_good_magic) {
				memcpy(dst + at, UFS_SCRATCH_MAGIC, UFS_SCRATCH_MAGIC_LEN);
			} else {
				memcpy(dst + at, "NOT-SCRATCH-DATA", 16);
			}
		} else {
			/* Deterministic non-zero plaintext pattern for other userdata LBAs */
			memcpy(dst + at, "PLAIN-USERDATA!!", 16);
			put_le64(dst + at + 16, lba);
		}
	}
	return 0;
}

/* ufs_gpt_find_lun0() parses valid GPT with real CRC32 and rejects bad signature / CRC / overflow / overlap */
static void
gpt_find_lun0_valid_and_rejects(void)
{
	uint64_t mlba = 0, mblks = 0, dlba = 0, dblks = 0;

	native_error = 0;
	stub_native_read_fn = sim_lun0_read;
	sim_lp_lun_lba = 0;
	sim_ext0_lba = 0;

	/* Valid GPT with decoy names ("metadata_a", "userdata_gsi") plus exact "metadata" and "userdata" */
	memset(sim_gpt_arr, 0, sizeof(sim_gpt_arr));
	gpt_put_entry(sim_gpt_arr, 0, 128, "boot_a", 100, 199);
	gpt_put_entry(sim_gpt_arr, 1, 128, "metadata_a", 200, 299);
	gpt_put_entry(sim_gpt_arr, 2, 128, "metadata", 1000, 17383);
	gpt_put_entry(sim_gpt_arr, 3, 128, "userdata_gsi", 20000, 30000);
	gpt_put_entry(sim_gpt_arr, 4, 128, "userdata", 5001964, 61848570);
	gpt_build_header(sim_gpt_hdr, 92, 2, 16, 128);

	CHECK(ufs_gpt_find_lun0(&mlba, &mblks, &dlba, &dblks), "valid GPT accepted: %s", log_text);
	CHECK(mlba == 1000 && mblks == 16384 && dlba == 5001964 && dblks == 56846607,
	    "exact LBAs: meta=%llu+%llu data=%llu+%llu",
	    (unsigned long long)mlba, (unsigned long long)mblks,
	    (unsigned long long)dlba, (unsigned long long)dblks);

	/* Bad signature */
	sim_gpt_hdr[0] = 'X';
	CHECK(!ufs_gpt_find_lun0(&mlba, &mblks, &dlba, &dblks), "bad signature rejected");
	gpt_build_header(sim_gpt_hdr, 92, 2, 16, 128);

	/* Bad header CRC32 */
	sim_gpt_hdr[16] ^= 0x01;
	CHECK(!ufs_gpt_find_lun0(&mlba, &mblks, &dlba, &dblks), "bad CRC32 rejected");

	/* Bad header_size (< 92) */
	gpt_build_header(sim_gpt_hdr, 64, 2, 16, 128);
	CHECK(!ufs_gpt_find_lun0(&mlba, &mblks, &dlba, &dblks), "header_size < 92 rejected");

	/* Too many entries (> 256) */
	gpt_build_header(sim_gpt_hdr, 92, 2, 257, 128);
	CHECK(!ufs_gpt_find_lun0(&mlba, &mblks, &dlba, &dblks), "num_entries > 256 rejected");

	/* Entry size too small (< 128) */
	gpt_build_header(sim_gpt_hdr, 92, 2, 16, 64);
	CHECK(!ufs_gpt_find_lun0(&mlba, &mblks, &dlba, &dblks), "entry_size < 128 rejected");

	/* Restore valid header, mutate partition ranges: start==0, end<start, 64-bit overflow, overlap */
	gpt_build_header(sim_gpt_hdr, 92, 2, 16, 128);
	gpt_put_entry(sim_gpt_arr, 2, 128, "metadata", 0, 100);
	CHECK(!ufs_gpt_find_lun0(&mlba, &mblks, &dlba, &dblks), "first_lba==0 rejected");

	gpt_put_entry(sim_gpt_arr, 2, 128, "metadata", 1000, 999);
	CHECK(!ufs_gpt_find_lun0(&mlba, &mblks, &dlba, &dblks), "last_lba < first_lba rejected");

	gpt_put_entry(sim_gpt_arr, 2, 128, "metadata", 1000, 17383);
	gpt_put_entry(sim_gpt_arr, 4, 128, "userdata", 5001964, (UINT64_MAX / 4096) + 10);
	CHECK(!ufs_gpt_find_lun0(&mlba, &mblks, &dlba, &dblks), "64-bit byte overflow rejected");

	gpt_put_entry(sim_gpt_arr, 4, 128, "userdata", 15000, 30000);
	CHECK(!ufs_gpt_find_lun0(&mlba, &mblks, &dlba, &dblks), "overlapping metadata/userdata rejected");

	stub_native_read_fn = NULL;
}

/* Magic guard rejects wrong size or missing/mismatched "HAKIOS-M72A-SCR0" magic */
static void
scratch_magic_and_size_guard(void)
{
	uint8_t blk[4096];
	const char *why = NULL;

	memset(blk, 0, sizeof(blk));
	memcpy(blk, UFS_SCRATCH_MAGIC, UFS_SCRATCH_MAGIC_LEN);
	CHECK(ufs_scratch_guard_check(UFS_SCRATCH_TOTAL_BYTES, blk, &why), "exact 128 MiB + magic accepted");

	CHECK(!ufs_scratch_guard_check(UFS_SCRATCH_TOTAL_BYTES - 4096, blk, &why), "128 MiB - 4 KiB rejected");
	CHECK(!ufs_scratch_guard_check(UFS_SCRATCH_TOTAL_BYTES + 4096, blk, &why), "128 MiB + 4 KiB rejected");
	CHECK(!ufs_scratch_guard_check(UFS_SCRATCH_SPLIT_BYTES, blk, &why), "64 MiB rejected");
	CHECK(!ufs_scratch_guard_check(0, blk, &why), "0 bytes rejected");

	blk[15] = '1';
	CHECK(!ufs_scratch_guard_check(UFS_SCRATCH_TOTAL_BYTES, blk, &why), "mismatched last magic byte rejected");
	memset(blk, 0, sizeof(blk));
	CHECK(!ufs_scratch_guard_check(UFS_SCRATCH_TOTAL_BYTES, blk, &why), "zeroed block rejected");
	CHECK(!ufs_scratch_guard_check(UFS_SCRATCH_TOTAL_BYTES, NULL, &why), "NULL block rejected");
}

/* Split at 64 MiB excludes lower half completely from ufshc_window (including lower half of a straddling extent) */
static void
dsu_split_64mib_excludes_lower_half(void)
{
	struct ufs_dsu_extent exts[4] = {
		{ 0ULL,           6000000ULL * 4096, 48ULL << 20 },   /* [0, 48 MiB): wholly lower */
		{ 48ULL << 20,    7000000ULL * 4096, 32ULL << 20 },   /* [48, 80 MiB): straddles 64 MiB! */
		{ 80ULL << 20,    6500000ULL * 4096, 32ULL << 20 },   /* [80, 112 MiB): upper (lower disk LBA) */
		{ 112ULL << 20,   8000000ULL * 4096, 16ULL << 20 },   /* [112, 128 MiB): upper */
	};
	struct ufshc_window *w = NULL;
	uint32_t n = 0, cap = 0;
	const char *why = NULL;
	uint64_t total_blks = 0;

	ufs_dsu_ext = exts;
	ufs_dsu_n = 4;
	ufs_dsu_bytes = UFS_SCRATCH_TOTAL_BYTES;
	ufs_dsu_lun = 0;
	ufs_dsu_native = true;
	ufs_dsu_unaligned = 0;

	CHECK(ufs_dsu_build_upper_windows(UFS_SCRATCH_SPLIT_BYTES, 5001964ULL, 56846607ULL, &w, &n, &cap, &why),
	    "upper-half windows built: %s", why ? why : "ok");
	CHECK(n == 3, "3 upper windows (ext[0] wholly excluded): got %u", n);
	for (uint32_t i = 0; i < n; i++) {
		total_blks += w[i].blocks;
	}
	CHECK(total_blks == 16384, "total upper blocks == 64 MiB (16384): got %llu", (unsigned long long)total_blks);
	/* Sorted by disk LBA: 6500000 (+8192), 7004096 (+4096), 8000000 (+4096) */
	CHECK(w[0].lun == 0 && w[0].first == 6500000 && w[0].blocks == 8192, "w[0] sorted disk LBA 6500000");
	CHECK(w[1].lun == 0 && w[1].first == 7004096 && w[1].blocks == 4096, "w[1] upper half of straddling ext[1]");
	CHECK(w[2].lun == 0 && w[2].first == 8000000 && w[2].blocks == 4096, "w[2] disk LBA 8000000");

	/* Lower half completely excluded */
	CHECK(ufshc_dryrun_check(w, n, 0, 6000000, 1) == EPERM, "ext[0] start refused");
	CHECK(ufshc_dryrun_check(w, n, 0, 6012287, 1) == EPERM, "ext[0] end refused");
	CHECK(ufshc_dryrun_check(w, n, 0, 7000000, 1) == EPERM, "straddling ext[1] lower start refused");
	CHECK(ufshc_dryrun_check(w, n, 0, 7004095, 1) == EPERM, "1 block before 64 MiB split refused");
	CHECK(ufshc_dryrun_check(w, n, 0, 6508192, 1) == EPERM, "inter-extent gap refused");
	/* Upper half accepted */
	CHECK(ufshc_dryrun_check(w, n, 0, 7004096, 1) == 0, "exact 64 MiB split accepted");
	CHECK(ufshc_dryrun_check(w, n, 0, 6500000, 8192) == 0, "whole w[0] accepted");
	CHECK(ufshc_dryrun_check(w, n, 0, 8004095, 1) == 0, "last block of 128 MiB accepted");

	kfree_data(w, cap * sizeof(*w));
	ufs_dsu_ext = NULL;
	ufs_dsu_n = 0;
}

static void
sim_build_dsu_lp(uint64_t userdata_lba)
{
	/* 4 extents summing to 128 MiB (262144 x 512B sectors), inside userdata */
	static const struct { uint64_t lba_off, blks; } ex[4] = {
		{ 100000, 12288 },      /* [0, 48 MiB) */
		{ 200000, 8192 },       /* [48, 80 MiB): straddles 64 MiB! */
		{ 250000, 8192 },       /* [80, 112 MiB) */
		{ 300000, 4096 },       /* [112, 128 MiB) */
	};
	uint8_t *p = sim_lp_block;
	uint8_t *h = p + 4096;
	uint8_t *t = h + 128;

	memset(sim_lp_block, 0, sizeof(sim_lp_block));
	put_le32(p, UFS_LP_GEOMETRY);
	put_le32(h, UFS_LP_HEADER);
	put_le32(h + 8, 128);
	put_le32(h + 44, 52 + 4 * 24);
	put_le32(h + 80, 0);            /* partitions offset */
	put_le32(h + 84, 1);            /* num partitions */
	put_le32(h + 88, 52);           /* partition entry size */
	put_le32(h + 92, 52);           /* extents offset */
	put_le32(h + 96, 4);            /* num extents */
	put_le32(h + 100, 24);          /* extent entry size */
	memcpy(t, "system_gsi", sizeof("system_gsi"));
	put_le32(t + 40, 0);
	put_le32(t + 44, 4);
	for (uint32_t i = 0; i < 4; i++) {
		uint8_t *e = t + 52 + i * 24;

		put_le64(e, ex[i].blks * 8);
		put_le32(e + 8, 0);
		put_le64(e + 12, ex[i].lba_off * 8);
		put_le32(e + 20, 0);
	}
	sim_ext0_lba = userdata_lba + ex[0].lba_off;
}

/* End-to-end M7.2A dry-run and M7.2B magic-guarded scratch test via native LUN 0 GPT fallback on !UFS_OWN board */
static void
native_gpt_dsu_dryrun_and_scratch_e2e(void)
{
	const char *which = getenv("UFS_CASE");
	unsigned c = which ? (unsigned)atoi(which) : 0;

	/* Small 512 KiB metadata partition (128 blocks) + 200 GiB userdata on LUN 0 */
	memset(sim_gpt_arr, 0, sizeof(sim_gpt_arr));
	gpt_put_entry(sim_gpt_arr, 0, 128, "metadata", 1000, 1127);
	gpt_put_entry(sim_gpt_arr, 1, 128, "userdata", 5001964, 61848570);
	gpt_build_header(sim_gpt_hdr, 92, 2, 16, 128);
	sim_lp_lun_lba = 1000 + 70;     /* crosses 64-block (256 KiB) chunk boundary! */
	sim_build_dsu_lp(5001964);
	sim_good_magic = (c != 2);

	if (c == 0) {
		loader("ufs_nw=1");
	} else if (c == 1 || c == 2) {
		loader("ufs_nwr=1 ufs_ro=0 ufs_scratch_test=1");
	} else {
		loader("ufs_nwr=1 ufs_scratch_test=1");
	}
	board = "phone-cmd";            /* !UFS_OWN (same as infiniti!) */
	native_error = 0;
	stub_native_read_fn = sim_lun0_read;
	stub_native_write_ok = true;
	hakios_ufs_init();
	/* Simulate native mapping active on LUN 0 and re-invoke ufs_nw_setup() */
	if (c == 1 || c == 2) {
		/* Undo the belt-and-suspenders RO latch from init (since ufshc_probe stub returns false) to test live run */
		stub_ro_latched = false;
	}
	ufs_native_on = true;
	ufs_nw_setup();

	if (c == 0) {
		/* M7.2A dry-run: zero writes, RO stayed latched, PASS logged */
		CHECK(ufs_ro_latched && stub_ro_latched, "M7.2A: RO latch stayed active");
		CHECK(native_writes == 0 && native_write_bytes == 0 && windows_set_calls <= 1, "M7.2A: zero writes");
		CHECK(logged("ufs: gpt: LUN 0 GPT valid"), "M7.2A: logged GPT discovery: %s", log_text);
		CHECK(logged("ufs: dsu dryrun: PASS"), "M7.2A: dry-run PASS: %s", log_text);
	} else if (c == 1) {
		/* M7.2B full scratch test: sealed upper 64 MiB, negative guards refused, 4 writes+syncs+readbacks, then RO latched */
		CHECK(windows_set_calls == 1, "M7.2B: windows sealed once: %u", windows_set_calls);
		CHECK(stub_write_refused >= 7, "M7.2B: all 7 negative guards refused: %llu", (unsigned long long)stub_write_refused);
		CHECK(native_writes == 4 && native_syncs == 4 && native_write_bytes == 4 * 4096,
		    "M7.2B: 4 writes + 4 syncs: w=%u s=%u b=%llu", native_writes, native_syncs, (unsigned long long)native_write_bytes);
		CHECK(ufs_ro_latched && stub_ro_latched && !ufshc_can_write(), "M7.2B: RO latched immediately after test");
		CHECK(logged("ufs: scratch test: negative guards PASS (7/7"), "M7.2B: neg guards PASS: %s", log_text);
		CHECK(logged("ufs: scratch test: PASS"), "M7.2B: overall PASS: %s", log_text);
	} else if (c == 2) {
		/* M7.2B wrong offset-0 magic: fails closed with 0 writes and RO latched */
		CHECK(windows_set_calls == 0 && native_writes == 0 && native_syncs == 0,
		    "M7.2B bad magic: 0 seals and 0 writes");
		CHECK(ufs_ro_latched && stub_ro_latched, "M7.2B bad magic: RO latched");
		CHECK(logged("does not match HAKIOS-M72A-SCR0 magic"), "M7.2B bad magic logged: %s", log_text);
	} else {
		/* M7.2B missing explicit ufs_ro=0: fails closed with 0 writes and RO latched */
		CHECK(windows_set_calls == 0 && native_writes == 0 && native_syncs == 0,
		    "M7.2B missing ufs_ro=0: 0 seals and 0 writes");
		CHECK(ufs_ro_latched && stub_ro_latched, "M7.2B missing ufs_ro=0: RO latched");
		CHECK(logged("explicit ufs_ro=0 required"), "M7.2B missing ufs_ro=0 logged: %s", log_text);
	}
	stub_native_read_fn = NULL;
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); unsigned cases; } scenarios[] = {
		{ "partitions_listed", partitions_listed, 1 }, { "reads_any_alignment", reads_any_alignment, 1 },
		{ "read_only_by_default", read_only_by_default, 1 }, { "writes_only_past_the_build", writes_only_past_the_build, 1 },
		{ "long_write", long_write, 1 }, { "writer_claims_first", writer_claims_first, 1 },
		{ "partition_must_be_the_ports", partition_must_be_the_ports, 10 }, { "loader_fails", loader_fails, 1 },
		{ "loader_goes_silent", loader_goes_silent, 1 }, { "not_while_the_list_is_in", not_while_the_list_is_in, 1 },
		{ "page_not_usable", page_not_usable, 12 }, { "closing", closing, 1 },
		{ "closing_while_a_write_is_on_its_way", closing_while_a_write_is_on_its_way, 1 }, { "a_buffer_of_one_block", a_buffer_of_one_block, 1 },
		{ "the_largest_partition", the_largest_partition, 1 }, { "saver_is_asked", saver_is_asked, 1 },
		{ "off_without_the_loader", off_without_the_loader, 1 }, { "through_its_own_driver", through_its_own_driver, 1 },
		{ "a_unit_not_known", a_unit_not_known, 1 }, { "writing_has_its_list_out", writing_has_its_list_out, 1 },
		{ "a_read_while_the_list_goes_back", a_read_while_the_list_goes_back, 1 },
		{ "read_ahead_by_its_threads", read_ahead_by_its_threads, 1 }, { "no_threads", no_threads, 1 },
		{ "a_request_that_waits", a_request_that_waits, 1 }, { "reference_names", reference_names, 1 }, { "the_writes_own_checks", the_writes_own_checks, 1 },
		{ "reads_short_of_a_block", reads_short_of_a_block, 1 }, { "reads_that_follow", reads_that_follow, 1 }, { "its_devices", its_devices, 1 },
		{ "the_report", the_report, 1 }, { "the_report_read_only", the_report_read_only, 1 }, { "one_past_the_last", one_past_the_last, 1 },
		{ "ufs_ro_blocks_writes", ufs_ro_blocks_writes, 1 }, { "ufs_ro_default_no_storage", ufs_ro_default_no_storage, 1 },
		{ "ufs_native_primes_slot0", ufs_native_primes_slot0, 5 },
		{ "ufs_nw_dry_run_writes_zero_native_bytes", ufs_nw_dry_run_writes_zero_native_bytes, 1 },
		{ "ufs_nwr_blocked_by_ufs_ro", ufs_nwr_blocked_by_ufs_ro, 1 },
		{ "ufs_nwr_native_write_and_readback_mismatch", ufs_nwr_native_write_and_readback_mismatch, 1 },
		{ "var_saver_shielded_and_shutdown", var_saver_shielded_and_shutdown, 1 },
		{ "gpt_find_lun0_valid_and_rejects", gpt_find_lun0_valid_and_rejects, 1 },
		{ "scratch_magic_and_size_guard", scratch_magic_and_size_guard, 1 },
		{ "dsu_split_64mib_excludes_lower_half", dsu_split_64mib_excludes_lower_half, 1 },
		{ "native_gpt_dsu_dryrun_and_scratch_e2e", native_gpt_dsu_dryrun_and_scratch_e2e, 4 },
	};

	if (argc < 2) {
		/* a scenario with several cases is listed once for each: NAME:N (the driver's state is a process's) */
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			for (unsigned c = 0; c < scenarios[i].cases; c++) {
				if (scenarios[i].cases == 1) {
					printf("%s\n", scenarios[i].name);
				} else {
					printf("%s:%u\n", scenarios[i].name, c);
				}
			}
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		size_t length = strlen(scenarios[i].name);

		if (strncmp(argv[1], scenarios[i].name, length) == 0 && (argv[1][length] == 0 || argv[1][length] == ':')) {
			if (argv[1][length] == ':') {
				setenv("UFS_CASE", argv[1] + length + 1, 1);
			}
			if (freopen("/dev/null", "w", stdout) == NULL) {
				return 2;
			}
			scenarios[i].run();
			/* whatever the scenario, the loader was never asked for a write that is not the port's */
			CHECK(wrong_writes == 0 && too_long == 0 && mapped_elsewhere == 0, "%u writes outside what the port may write, %u requests no loader could serve",
			    wrong_writes, too_long);
			fprintf(stderr, "%-30s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
