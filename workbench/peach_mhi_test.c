/*
 * Host workbench unit & end-to-end hardware-model tests for Peach v2 (WCN7861, 17cb:110e):
 *   - QMI TLV wire codec round-trip + malformed/truncated bounds safety (peach_wlfw.c)
 *   - QRTR HELLO + NEW_SERVER (0x45 v1 ins 1) + Peach P21 RESUME_TX fix (peach_wlfw.c)
 *   - Full mocked Peach v2 WLFW handshake (0x0057 -> 0x0022 MISSION -> MODE=4 OFF)
 *   - Out-of-order indications, optional skips, delayed memory split retry
 *   - Fault & timeout paths (missing blobs, QMI errors, FW_READY timeout, MHI dead)
 *   - Real peach_mhi.c apps_smmu Stage-1 init (bank-79 skip, SMR collision check,
 *     scattered 4 KiB >4 GiB PAs, 3-level walk verification, lock-free quiesce & free)
 *   - Real peach_mhi.c 32-vector EP MSI (MME=5), 0x3278 window caching + invalidation
 *     on 0x3008 SOC_GLOBAL_RESET, dynamic BHIEOFF, split-ELF amss20.bin validation
 *   - Full end-to-end peach_mhi_start() -> peach_wlfw_start() -> peach_wlfw_stop() ->
 *     peach_mhi_stop() -> peach_mhi_quiesce_nolock() -> peach_mhi_free_dma() over
 *     real SMMU + BHI + BHIe + MHI Command/Event/IPCR Ch 20/21 rings!
 *
 * Runs under ASan + UBSan via host-test.sh (one scenario per process).
 */
#include "fakekernel.h"
#include "board/peach.h"

/* Local prototype until Worker B's peach.h update is merged */
bool peach_mhi_force_wake(bool enable);

#define HAKIOS_MMIO_TEST 1

/* ---- test assertions & logging -------------------------------------------------------------------- */

static int failures;
extern char log_text[];

#define CHECK(c, ...) do { \
	if (!(c)) { \
		failures++; \
		fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #c); \
		fprintf(stderr, __VA_ARGS__); \
		fputc('\n', stderr); \
	} \
} while (0)

void
hakios_pcie_say(const char *fmt, ...)
{
	char line[512];
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(line, sizeof(line), fmt, ap);
	va_end(ap);
	for (size_t i = 0; line[i] != '\0'; i++) {
		loader_log_putc(line[i]);
	}
}

/* ---- scattered 36-bit PA <-> host VA mapper for real peach_mhi.c SMMU ----------------------------- */

#define PHYS_HT_SIZE    16384u
#define PHYS_HT_MASK    (PHYS_HT_SIZE - 1u)
#define PHYS_PA_BASE    0x800000000ULL  /* > 4 GiB, within 36-bit OAS (< 0x1000000000) */
#define PHYS_PA_STRIDE  0x17000ULL      /* non-contiguous 92 KiB stride per 4 KiB page */

struct phys_map_slot {
	uint64_t va;
	uint64_t pa;
	bool     used;
};

static struct phys_map_slot va_to_pa_ht[PHYS_HT_SIZE];
static struct phys_map_slot pa_to_va_ht[PHYS_HT_SIZE];
static uint32_t phys_next_seq;

static void
phys_map_reset(void)
{
	memset(va_to_pa_ht, 0, sizeof(va_to_pa_ht));
	memset(pa_to_va_ht, 0, sizeof(pa_to_va_ht));
	phys_next_seq = 1u;
}

static uint32_t
phys_hash64(uint64_t x)
{
	x ^= x >> 30;
	x *= 0xbf58476d1ce4e5b9ULL;
	x ^= x >> 27;
	x *= 0x94d049bb133111ebULL;
	x ^= x >> 31;
	return (uint32_t)x;
}

uint64_t
kvtophys(vm_offset_t va)
{
	uint64_t page_va = (uint64_t)va & ~0xfffULL;
	uint64_t off = (uint64_t)va & 0xfffULL;
	uint32_t idx;

	if (va == 0) {
		return 0ULL;
	}
	idx = phys_hash64(page_va) & PHYS_HT_MASK;
	for (uint32_t probe = 0u; probe < PHYS_HT_SIZE; probe++) {
		struct phys_map_slot *s = &va_to_pa_ht[(idx + probe) & PHYS_HT_MASK];

		if (s->used) {
			if (s->va == page_va) {
				return s->pa | off;
			}
			continue;
		}
		uint64_t new_pa = PHYS_PA_BASE + (uint64_t)phys_next_seq * PHYS_PA_STRIDE;
		phys_next_seq++;
		s->va = page_va;
		s->pa = new_pa;
		s->used = true;

		uint32_t ridx = phys_hash64(new_pa) & PHYS_HT_MASK;
		for (uint32_t rp = 0u; rp < PHYS_HT_SIZE; rp++) {
			struct phys_map_slot *rs = &pa_to_va_ht[(ridx + rp) & PHYS_HT_MASK];
			if (!rs->used) {
				rs->va = page_va;
				rs->pa = new_pa;
				rs->used = true;
				break;
			}
		}
		return new_pa | off;
	}
	return 0ULL;
}

static uint8_t *
phys_to_host_va(uint64_t pa)
{
	uint64_t page_pa = pa & ~0xfffULL;
	uint64_t off = pa & 0xfffULL;
	uint32_t idx = phys_hash64(page_pa) & PHYS_HT_MASK;

	for (uint32_t probe = 0u; probe < PHYS_HT_SIZE; probe++) {
		struct phys_map_slot *s = &pa_to_va_ht[(idx + probe) & PHYS_HT_MASK];
		if (!s->used) {
			return NULL;
		}
		if (s->pa == page_pa) {
			return (uint8_t *)(uintptr_t)(s->va + off);
		}
	}
	return NULL;
}

/* ---- shared kernel hooks for peach_mhi.c ---------------------------------------------------------- */

static LCK_GRP_DECLARE(test_smmu_grp, "test-smmu");
LCK_MTX_DECLARE(hakios_smmu_lock, &test_smmu_grp);

#ifndef VM_WIMG_IO
#define VM_WIMG_IO 2
#endif

static uint32_t io_map_count;
static uint32_t io_unmap_count;
static uint32_t permanent_map_count;

#define MAX_PERMANENT_IO_MAPS 64u
static struct {
	vm_offset_t base;
	vm_size_t size;
} permanent_io_maps[MAX_PERMANENT_IO_MAPS];

static void hw_record_unaligned_unmap(void);

vm_offset_t
ml_io_map(vm_offset_t phys_addr, vm_size_t size)
{
	io_map_count++;
	if (permanent_map_count < MAX_PERMANENT_IO_MAPS) {
		permanent_io_maps[permanent_map_count].base = phys_addr;
		permanent_io_maps[permanent_map_count].size = size;
	}
	permanent_map_count++;
	return phys_addr;
}

vm_offset_t
ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags __unused)
{
	uint8_t *host = phys_to_host_va((uint64_t)phys_addr);

	io_map_count++;
	if (size == 0u || (size & 0x3fffu) != 0u) {
		hw_record_unaligned_unmap();
	}
	return host != NULL ? (vm_offset_t)host : phys_addr;
}

void
ml_io_unmap(vm_offset_t addr, vm_size_t sz)
{
	uint32_t recorded = permanent_map_count < MAX_PERMANENT_IO_MAPS ?
	    permanent_map_count : MAX_PERMANENT_IO_MAPS;

	io_unmap_count++;
	if ((addr & 0x3fffu) != 0u || (sz & 0x3fffu) != 0u || sz == 0u) {
		hw_record_unaligned_unmap();
	}
	for (uint32_t i = 0; i < recorded; i++) {
		vm_offset_t pbase = permanent_io_maps[i].base;
		vm_size_t psize = permanent_io_maps[i].size;
		if (addr == pbase ||
		    (psize != 0u && sz != 0u && addr < pbase + psize && addr + sz > pbase)) {
			/* XNU 12377 panics in vm_map_delete() when unmapping a permanent ml_io_map() entry. */
			hw_record_unaligned_unmap();
			break;
		}
	}
}

/* Forward declarations for MMIO model & image table */
uint32_t hakios_test_rd(vm_offset_t address);
void hakios_test_wr(vm_offset_t address, uint32_t value);
const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

/* Cache-flush & TLBI order trace for verifying Fix 4 & Fix 6 */
#include "board/cache.h"

enum test_order_kind {
	ORDER_CACHE_FLUSH = 1,
	ORDER_TLBIASID    = 2,
	ORDER_TLBSYNC     = 3,
};

struct test_order_ev {
	enum test_order_kind kind;
	uintptr_t            start;
	uintptr_t            end;
	bool                 smmu_lock_held;
};

#define TEST_ORDER_LOG_CAP 64u
static struct test_order_ev test_order_log[TEST_ORDER_LOG_CAP];
static uint32_t test_order_count;

static void
test_order_reset(void)
{
	memset(test_order_log, 0, sizeof(test_order_log));
	test_order_count = 0u;
}

static void
test_order_push(enum test_order_kind kind, uintptr_t start, uintptr_t end, bool lock_held)
{
	if (test_order_count < TEST_ORDER_LOG_CAP) {
		test_order_log[test_order_count].kind = kind;
		test_order_log[test_order_count].start = start;
		test_order_log[test_order_count].end = end;
		test_order_log[test_order_count].smmu_lock_held = lock_held;
		test_order_count++;
	}
}

static inline void
test_tracked_cache_flush(uintptr_t start, uintptr_t end)
{
	test_order_push(ORDER_CACHE_FLUSH, start, end, false);
	hakios_cache_flush(start, end);
}

/* Controllable PCIe0 ASPM L1 mock hooks for real peach_mhi.c */
static uint32_t mock_aspm_mode;
static uint32_t mock_exit_l1_calls;
static uint32_t mock_allow_l1_calls;
static bool     mock_exit_l1_succeeds = true;
static void mock_pcie0_set_l0(void);

uint32_t
pcie0_aspm_mode(void)
{
	return mock_aspm_mode;
}

bool
pcie0_request_exit_l1(void)
{
	mock_exit_l1_calls++;
	if (mock_exit_l1_succeeds) {
		mock_pcie0_set_l0();
		return true;
	}
	return false;
}

void
pcie0_allow_l1(void)
{
	mock_allow_l1_calls++;
}

/* ---- include REAL drivers/board/peach_mhi.c with aliased public API ------------------------------- */

#define hakios_cache_flush       test_tracked_cache_flush
#define peach_mhi_start          real_peach_mhi_start
#define peach_mhi_dma_alloc      real_peach_mhi_dma_alloc
#define peach_mhi_dma_alloc_nc   real_peach_mhi_dma_alloc_nc
#define peach_mhi_dma_clean      real_peach_mhi_dma_clean
#define peach_mhi_dma_inval      real_peach_mhi_dma_inval
#define peach_mhi_bar0_rd32      real_peach_mhi_bar0_rd32
#define peach_mhi_bar0_wr32      real_peach_mhi_bar0_wr32
#define peach_mhi_chip_rd32      real_peach_mhi_chip_rd32
#define peach_mhi_chip_wr32      real_peach_mhi_chip_wr32
#define peach_mhi_ipcr_send      real_peach_mhi_ipcr_send
#define peach_mhi_ipcr_recv      real_peach_mhi_ipcr_recv
#define peach_mhi_check_alive    real_peach_mhi_check_alive
#define peach_mhi_poll_events    real_peach_mhi_poll_events
#define peach_mhi_force_wake     real_peach_mhi_force_wake
#define peach_mhi_force_wake_unpin     real_peach_mhi_force_wake_unpin
#define peach_mhi_wake_sync            real_peach_mhi_wake_sync
#define peach_mhi_wake_put             real_peach_mhi_wake_put
#define peach_mhi_wake_release_idle    real_peach_mhi_wake_release_idle
#define peach_mhi_get_pm_stats         real_peach_mhi_get_pm_stats
void real_peach_mhi_force_wake_unpin(void);
bool real_peach_mhi_wake_sync(void);
void real_peach_mhi_wake_put(void);
bool real_peach_mhi_wake_release_idle(uint64_t idle_threshold_us);
void real_peach_mhi_get_pm_stats(struct peach_mhi_pm_stats *out);
#define peach_mhi_stop                 real_peach_mhi_stop
#define peach_mhi_quiesce_ep_nolock    real_peach_mhi_quiesce_ep_nolock
#define peach_mhi_quiesce_smmu_nolock  real_peach_mhi_quiesce_smmu_nolock
#define peach_mhi_quiesce_nolock       real_peach_mhi_quiesce_nolock
#define peach_mhi_free_dma             real_peach_mhi_free_dma
#include "board/peach_mhi.c"
#undef hakios_cache_flush
#undef peach_mhi_start
#undef peach_mhi_dma_alloc
#undef peach_mhi_dma_alloc_nc
#undef peach_mhi_dma_clean
#undef peach_mhi_dma_inval
#undef peach_mhi_bar0_rd32
#undef peach_mhi_bar0_wr32
#undef peach_mhi_chip_rd32
#undef peach_mhi_chip_wr32
#undef peach_mhi_ipcr_send
#undef peach_mhi_ipcr_recv
#undef peach_mhi_check_alive
#undef peach_mhi_poll_events
#undef peach_mhi_force_wake
#undef peach_mhi_force_wake_unpin
#undef peach_mhi_wake_sync
#undef peach_mhi_wake_put
#undef peach_mhi_wake_release_idle
#undef peach_mhi_get_pm_stats
#undef peach_mhi_stop
#undef peach_mhi_quiesce_ep_nolock
#undef peach_mhi_quiesce_smmu_nolock
#undef peach_mhi_quiesce_nolock
#undef peach_mhi_free_dma

/* ---- mock DMA arena & firmware blobs -------------------------------------------------------------- */

static bool use_real_mhi;

#define MOCK_DMA_MAX_ALLOCS  64u
#define MOCK_DMA_IOVA_BASE   0x21000000u

struct mock_dma_rec {
	uint32_t iova;
	uint32_t size;
	uint32_t align;
	uint8_t *va;
	bool     cleaned;
};

static struct mock_dma_rec mock_dma[MOCK_DMA_MAX_ALLOCS];
static uint32_t mock_dma_count;
static uint32_t mock_dma_cursor = MOCK_DMA_IOVA_BASE;
static uint32_t mock_dma_max_single; /* 0 = unlimited; non-zero = fail sizes > max_single */

static void
mock_dma_reset(void)
{
	for (uint32_t i = 0u; i < mock_dma_count; i++) {
		free(mock_dma[i].va);
	}
	memset(mock_dma, 0, sizeof(mock_dma));
	mock_dma_count = 0u;
	mock_dma_cursor = MOCK_DMA_IOVA_BASE;
	mock_dma_max_single = 0u;
}

static uint8_t *
iova_to_host_va(uint32_t iova)
{
	uint64_t pa = peach_smmu_translate(iova);
	return (pa != 0ULL) ? phys_to_host_va(pa) : NULL;
}

static bool
dma_read_bytes(uint32_t iova, uint8_t *dst, uint32_t len)
{
	uint32_t off = 0u;

	while (off < len) {
		uint32_t cur = iova + off;
		uint32_t page_rem = 4096u - (cur & 0xfffu);
		uint32_t take = (len - off < page_rem) ? (len - off) : page_rem;
		uint8_t *p = iova_to_host_va(cur);

		if (p == NULL) {
			return false;
		}
		memcpy(dst + off, p, take);
		off += take;
	}
	return true;
}

static bool
dma_write_bytes(uint32_t iova, const uint8_t *src, uint32_t len)
{
	uint32_t off = 0u;

	while (off < len) {
		uint32_t cur = iova + off;
		uint32_t page_rem = 4096u - (cur & 0xfffu);
		uint32_t take = (len - off < page_rem) ? (len - off) : page_rem;
		uint8_t *p = iova_to_host_va(cur);

		if (p == NULL) {
			return false;
		}
		memcpy(p, src + off, take);
		off += take;
	}
	return true;
}

static uint8_t *
mock_dma_find_va(uint32_t iova, uint32_t size)
{
	for (uint32_t i = 0u; i < mock_dma_count; i++) {
		if (mock_dma[i].iova == iova && mock_dma[i].size >= size) {
			return mock_dma[i].va;
		}
	}
	return NULL;
}

static bool
mock_dma_was_cleaned(uint32_t iova)
{
	for (uint32_t i = 0u; i < mock_dma_count; i++) {
		if (mock_dma[i].iova == iova) {
			return mock_dma[i].cleaned;
		}
	}
	return false;
}

static bool
verify_dma_blob(uint32_t iova, const uint8_t *expected, uint32_t size)
{
	if (!use_real_mhi) {
		const uint8_t *va = mock_dma_find_va(iova, size);
		return va != NULL && memcmp(va, expected, size) == 0 && mock_dma_was_cleaned(iova);
	}
	uint8_t *tmp = (uint8_t *)malloc(size);
	if (tmp == NULL) {
		return false;
	}
	bool ok = dma_read_bytes(iova, tmp, size) && memcmp(tmp, expected, size) == 0;
	free(tmp);
	return ok;
}

/* Mock firmware files served via hakios_image_file("fw/peach", name, ...) */
#define MOCK_MAX_BLOBS 10u

struct mock_blob {
	char     name[64];
	uint8_t *data;
	uint32_t size;
};

static struct mock_blob mock_blobs[MOCK_MAX_BLOBS];
static uint32_t mock_blob_count;

static void
mock_blobs_reset(void)
{
	for (uint32_t i = 0u; i < mock_blob_count; i++) {
		free(mock_blobs[i].data);
	}
	memset(mock_blobs, 0, sizeof(mock_blobs));
	mock_blob_count = 0u;
}

static void
mock_blob_add(const char *name, uint32_t size, bool elf_magic, uint8_t seed)
{
	CHECK(mock_blob_count < MOCK_MAX_BLOBS, "blob table has space");
	struct mock_blob *b = &mock_blobs[mock_blob_count++];
	snprintf(b->name, sizeof(b->name), "%s", name);
	b->data = (uint8_t *)malloc(size);
	CHECK(b->data != NULL, "malloc blob %s", name);
	b->size = size;
	for (uint32_t i = 0u; i < size; i++) {
		b->data[i] = (uint8_t)((seed + i * 37u + (i >> 8)) & 0xffu);
	}
	if (elf_magic && size >= 4u) {
		b->data[0] = 0x7fu;
		b->data[1] = 'E';
		b->data[2] = 'L';
		b->data[3] = 'F';
	}
}

static void
mock_blob_add_split_amss(uint32_t total_size)
{
	mock_blob_add("amss20.bin", total_size, true, 0x77u);
	struct mock_blob *b = &mock_blobs[mock_blob_count - 1u];
	if (total_size >= PEACH_SBL_BYTES + 4u) {
		b->data[PEACH_SBL_BYTES + 0u] = 0x7fu;
		b->data[PEACH_SBL_BYTES + 1u] = 'E';
		b->data[PEACH_SBL_BYTES + 2u] = 'L';
		b->data[PEACH_SBL_BYTES + 3u] = 'F';
	}
}

static void
mock_blob_remove(const char *name)
{
	for (uint32_t i = 0u; i < mock_blob_count; i++) {
		if (strcmp(mock_blobs[i].name, name) == 0) {
			free(mock_blobs[i].data);
			mock_blobs[i] = mock_blobs[mock_blob_count - 1u];
			memset(&mock_blobs[mock_blob_count - 1u], 0, sizeof(mock_blobs[0]));
			mock_blob_count--;
			return;
		}
	}
}

static const struct mock_blob *
mock_blob_find(const char *name)
{
	for (uint32_t i = 0u; i < mock_blob_count; i++) {
		if (strcmp(mock_blobs[i].name, name) == 0) {
			return &mock_blobs[i];
		}
	}
	return NULL;
}

const uint8_t *
hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out)
{
	if (disk_out != NULL) {
		*disk_out = 0;
	}
	if (dir == NULL || strcmp(dir, "fw/peach") != 0 || name == NULL) {
		if (size != NULL) {
			*size = 0u;
		}
		return NULL;
	}
	const struct mock_blob *b = mock_blob_find(name);
	if (b == NULL) {
		if (size != NULL) {
			*size = 0u;
		}
		return NULL;
	}
	if (size != NULL) {
		*size = b->size;
	}
	return b->data;
}

/* ---- public peach_mhi_* dispatchers (mock for WLFW unit tests, real for MHI/E2E tests) ------------ */

bool
peach_mhi_start(const struct hakios_pcie_ep *ep)
{
	return real_peach_mhi_start(ep);
}

bool
peach_mhi_dma_alloc(uint32_t size, uint32_t align, uint32_t *iova_out, void **va_out)
{
	if (use_real_mhi) {
		return real_peach_mhi_dma_alloc(size, align, iova_out, va_out);
	}
	if (size == 0u || iova_out == NULL || va_out == NULL || mock_dma_count >= MOCK_DMA_MAX_ALLOCS) {
		return false;
	}
	if (mock_dma_max_single != 0u && size > mock_dma_max_single) {
		return false;
	}
	if (align < 4096u) {
		align = 4096u;
	}
	uint32_t aligned = (mock_dma_cursor + align - 1u) & ~(align - 1u);
	uint32_t rounded = (size + 4095u) & ~4095u;
	uint8_t *mem = (uint8_t *)calloc(1u, rounded);
	if (mem == NULL) {
		return false;
	}
	mock_dma[mock_dma_count].iova = aligned;
	mock_dma[mock_dma_count].size = rounded;
	mock_dma[mock_dma_count].align = align;
	mock_dma[mock_dma_count].va = mem;
	mock_dma[mock_dma_count].cleaned = false;
	mock_dma_count++;
	mock_dma_cursor = aligned + rounded;
	*iova_out = aligned;
	*va_out = mem;
	return true;
}

bool
peach_mhi_dma_alloc_nc(uint32_t size, uint32_t align, uint32_t *iova_out, void **va_out)
{
	if (use_real_mhi) {
		return real_peach_mhi_dma_alloc_nc(size, align, iova_out, va_out);
	}
	return peach_mhi_dma_alloc(size, align, iova_out, va_out);
}

uint32_t
peach_mhi_bar0_rd32(uint32_t off)
{
	return real_peach_mhi_bar0_rd32(off);
}

void
peach_mhi_bar0_wr32(uint32_t off, uint32_t val)
{
	real_peach_mhi_bar0_wr32(off, val);
}

uint32_t
peach_mhi_chip_rd32(uint32_t off)
{
	return real_peach_mhi_chip_rd32(off);
}

void
peach_mhi_chip_wr32(uint32_t off, uint32_t val)
{
	real_peach_mhi_chip_wr32(off, val);
}

void
peach_mhi_dma_clean(const void *va, size_t len)
{
	if (use_real_mhi) {
		real_peach_mhi_dma_clean(va, len);
		return;
	}
	(void)len;
	for (uint32_t i = 0u; i < mock_dma_count; i++) {
		if (mock_dma[i].va == va) {
			mock_dma[i].cleaned = true;
		}
	}
}

void
peach_mhi_dma_inval(void *va, size_t len)
{
	if (use_real_mhi) {
		real_peach_mhi_dma_inval(va, len);
		return;
	}
	(void)va;
	(void)len;
}

void
peach_mhi_stop(void)
{
	real_peach_mhi_stop();
}

void
peach_mhi_quiesce_ep_nolock(void)
{
	real_peach_mhi_quiesce_ep_nolock();
}

void
peach_mhi_quiesce_smmu_nolock(void)
{
	real_peach_mhi_quiesce_smmu_nolock();
}

void
peach_mhi_quiesce_nolock(void)
{
	real_peach_mhi_quiesce_nolock();
}

void
peach_mhi_free_dma(void)
{
	real_peach_mhi_free_dma();
}

/* ---- include REAL drivers/board/peach_wlfw.c under test ------------------------------------------- */

#include "board/peach_wlfw.c"

/* ---- Peach v2 QMI/QRTR firmware responder --------------------------------------------------------- */

#define MOCK_Q_CAP    64u
#define MOCK_PKT_MAX  8192u

struct mock_pkt {
	uint8_t  data[MOCK_PKT_MAX];
	uint32_t len;
};

struct mock_wlfw_sim {
	/* RX queue (device -> host) */
	struct mock_pkt rx_q[MOCK_Q_CAP];
	uint32_t rx_head;
	uint32_t rx_tail;

	/* Held DATA packets waiting for Peach P21 RESUME_TX */
	struct mock_pkt held_q[MOCK_Q_CAP];
	uint32_t held_head;
	uint32_t held_tail;

	/* Raw TX capture (used when !use_sim) */
	struct mock_pkt tx_cap[16];
	uint32_t tx_cap_count;

	/* Configuration toggles */
	bool     use_sim;
	bool     alive;
	bool     enable_p21_flow_ctrl;
	bool     refuse_phy_cap;
	bool     refuse_qdss;
	bool     omit_board_id;
	bool     early_indications;
	bool     delayed_mem_split;
	bool     suppress_fw_ready;
	uint16_t fail_qmi_msg_id;
	uint32_t fail_alive_after_recvs;
	uint32_t refuse_sends_left;

	/* Runtime state & assertions */
	uint32_t fw_node;
	uint32_t fw_port;
	uint32_t host_port;
	uint32_t fw_tx_in_flight;
	uint32_t recv_calls;
	uint32_t p21_resumes_valid;
	uint32_t p21_resumes_bad;

	/* Observed WLFW progression */
	uint16_t seq[64];
	uint32_t seq_count;
	bool     saw_hello;
	bool     saw_phy_cap;
	bool     saw_ind_reg;
	bool     saw_host_cap;
	uint32_t mem_req_rounds;
	uint32_t respond_region_count;
	uint32_t respond_empty_count;
	bool     saw_cap;
	uint32_t regdb_segs;
	uint32_t bdwlan_segs;
	uint32_t qdss_segs;
	uint8_t  bdwlan_bdf_type;
	bool     regdb_before_bdwlan;
	uint8_t  regdb_rx[65536];
	uint32_t regdb_rx_len;
	uint8_t  bdwlan_rx[262144];
	uint32_t bdwlan_rx_len;
	uint8_t  qdss_rx[32768];
	uint32_t qdss_rx_len;
	uint64_t m3_iova;
	uint32_t m3_size;
	uint64_t aux_iova;
	uint32_t aux_size;
	bool     saw_ini;
	bool     saw_cfg;
	uint32_t cfg_pipes;
	uint32_t cfg_svcs;
	bool     saw_mode_mission;
	bool     saw_mode_off;
};

static struct mock_wlfw_sim sim;

static void
sim_reset(void)
{
	memset(&sim, 0, sizeof(sim));
	sim.alive = true;
	sim.fw_node = 7u;
	sim.fw_port = 1u;
	sim.host_port = PEACH_QRTR_CLIENT_PORT;
}

static void
sim_record_stage(uint16_t msg_id)
{
	if (sim.seq_count == 0u || sim.seq[sim.seq_count - 1u] != msg_id) {
		if (sim.seq_count < 64u) {
			sim.seq[sim.seq_count++] = msg_id;
		}
	}
}

static void
sim_rx_push(const uint8_t *data, uint32_t len)
{
	uint32_t next = (sim.rx_tail + 1u) % MOCK_Q_CAP;
	CHECK(next != sim.rx_head && len <= MOCK_PKT_MAX, "mock RX queue overflow");
	memcpy(sim.rx_q[sim.rx_tail].data, data, len);
	sim.rx_q[sim.rx_tail].len = len;
	sim.rx_tail = next;
}

static void
sim_send_qrtr_ctrl(uint32_t cmd, uint32_t arg1, uint32_t arg2, uint32_t arg3, uint32_t arg4)
{
	uint8_t pkt[PEACH_QRTR_HDR_LEN + PEACH_QRTR_CTRL_LEN];

	memset(pkt, 0, sizeof(pkt));
	peach_wr_le32(pkt + 0u,  1u); /* QRTR v1 */
	peach_wr_le32(pkt + 4u,  cmd);
	peach_wr_le32(pkt + 8u,  sim.fw_node);
	peach_wr_le32(pkt + 12u, PEACH_QRTR_CTRL_PORT);
	peach_wr_le32(pkt + 16u, 0u);
	peach_wr_le32(pkt + 20u, PEACH_QRTR_CTRL_LEN);
	peach_wr_le32(pkt + 24u, PEACH_QRTR_LOCAL_NODE);
	peach_wr_le32(pkt + 28u, PEACH_QRTR_CTRL_PORT);
	peach_wr_le32(pkt + 32u, cmd);
	peach_wr_le32(pkt + 36u, arg1);
	peach_wr_le32(pkt + 40u, arg2);
	peach_wr_le32(pkt + 44u, arg3);
	peach_wr_le32(pkt + 48u, arg4);
	sim_rx_push(pkt, sizeof(pkt));
}

static void
sim_send_qmi_to_host(const uint8_t *qmi, uint32_t qmi_len)
{
	uint8_t pkt[MOCK_PKT_MAX];
	uint32_t total = PEACH_QRTR_HDR_LEN + ((qmi_len + 3u) & ~3u);
	uint32_t confirm = 0u;

	CHECK(total <= sizeof(pkt), "QMI packet fits");
	if (sim.enable_p21_flow_ctrl) {
		if (sim.fw_tx_in_flight >= 4u) {
			/* Firmware out of QRTR flow-control credits until host sends P21 RESUME_TX! */
			uint32_t next = (sim.held_tail + 1u) % MOCK_Q_CAP;
			CHECK(next != sim.held_head, "held queue overflow");
			memcpy(sim.held_q[sim.held_tail].data, qmi, qmi_len);
			sim.held_q[sim.held_tail].len = qmi_len;
			sim.held_tail = next;
			return;
		}
		sim.fw_tx_in_flight++;
		if (sim.fw_tx_in_flight == 4u) {
			confirm = 1u;
		}
	}

	memset(pkt, 0, total);
	peach_wr_le32(pkt + 0u,  1u); /* QRTR v1 */
	peach_wr_le32(pkt + 4u,  QRTR_DATA);
	peach_wr_le32(pkt + 8u,  sim.fw_node);
	peach_wr_le32(pkt + 12u, sim.fw_port);
	peach_wr_le32(pkt + 16u, confirm);
	peach_wr_le32(pkt + 20u, qmi_len);
	peach_wr_le32(pkt + 24u, PEACH_QRTR_LOCAL_NODE);
	peach_wr_le32(pkt + 28u, sim.host_port);
	memcpy(pkt + PEACH_QRTR_HDR_LEN, qmi, qmi_len);
	sim_rx_push(pkt, total);
}

static void
sim_flush_held_data(void)
{
	while (sim.held_head != sim.held_tail && sim.fw_tx_in_flight < 4u) {
		struct mock_pkt p = sim.held_q[sim.held_head];
		sim.held_head = (sim.held_head + 1u) % MOCK_Q_CAP;
		sim_send_qmi_to_host(p.data, p.len);
	}
}

static void
sim_put_result(struct peach_qmi_writer *w, uint16_t res, uint16_t err)
{
	peach_qmi_w_tlv_begin(w, PEACH_QMI_TLV_RESULT);
	peach_qmi_w_le(w, res, 2u);
	peach_qmi_w_le(w, err, 2u);
	peach_qmi_w_tlv_end(w);
}

static void
sim_send_empty_ind(uint16_t msg_id)
{
	uint8_t buf[32];
	struct peach_qmi_writer w;

	peach_qmi_w_begin(&w, buf, sizeof(buf), PEACH_QMI_FLAG_IND, 0u, msg_id);
	sim_send_qmi_to_host(buf, peach_qmi_w_end(&w));
}

static void
sim_send_request_mem_ind(bool split_round)
{
	uint8_t buf[256];
	struct peach_qmi_writer w;

	peach_qmi_w_begin(&w, buf, sizeof(buf), PEACH_QMI_FLAG_IND, 0u, WLFW_REQUEST_MEM_IND);
	peach_qmi_w_tlv_begin(&w, 0x01u);
	if (sim.delayed_mem_split && !split_round) {
		peach_qmi_w_le(&w, 1u, 1u);
		peach_qmi_w_le(&w, 4u * 1024u * 1024u, 4u);
		peach_qmi_w_le(&w, WLFW_MEM_HOST_DDR, 4u);
		peach_qmi_w_le(&w, 0u, 1u); /* cfg_cnt */
	} else if (sim.delayed_mem_split && split_round) {
		peach_qmi_w_le(&w, 2u, 1u);
		peach_qmi_w_le(&w, 1u * 1024u * 1024u, 4u);
		peach_qmi_w_le(&w, WLFW_MEM_HOST_DDR, 4u);
		peach_qmi_w_le(&w, 0u, 1u); /* cfg_cnt */
		peach_qmi_w_le(&w, 1u * 1024u * 1024u, 4u);
		peach_qmi_w_le(&w, WLFW_MEM_HOST_DDR, 4u);
		peach_qmi_w_le(&w, 0u, 1u); /* cfg_cnt */
	} else {
		/* Realistic Peach v2 multi-region request (types 1, 2[skip], 3, 4, 9, 11) */
		static const struct { uint32_t sz; uint32_t type; } segs[] = {
			{ 512u * 1024u, WLFW_MEM_HOST_DDR },
			{  64u * 1024u, WLFW_MEM_BDF },
			{ 256u * 1024u, WLFW_MEM_M3_DUMP },
			{ 128u * 1024u, WLFW_MEM_CALDB },
			{ 256u * 1024u, WLFW_MEM_PAGEABLE },
			{  64u * 1024u, WLFW_MEM_LPASS_SHARED },
		};
		peach_qmi_w_le(&w, (uint32_t)(sizeof(segs) / sizeof(segs[0])), 1u);
		for (uint32_t i = 0u; i < sizeof(segs) / sizeof(segs[0]); i++) {
			peach_qmi_w_le(&w, segs[i].sz, 4u);
			peach_qmi_w_le(&w, segs[i].type, 4u);
			if (i == 0u) {
				/* Include 1 sub-region cfg entry to test cfg_cnt skip logic */
				peach_qmi_w_le(&w, 1u, 1u);
				peach_qmi_w_le(&w, 0ULL, 8u);
				peach_qmi_w_le(&w, segs[i].sz, 4u);
				peach_qmi_w_le(&w, 0u, 1u);
			} else {
				peach_qmi_w_le(&w, 0u, 1u);
			}
		}
	}
	peach_qmi_w_tlv_end(&w);
	sim.mem_req_rounds++;
	sim_send_qmi_to_host(buf, peach_qmi_w_end(&w));
}

static void
sim_handle_host_qmi(const uint8_t *qmi, uint32_t qmi_len)
{
	struct peach_qmi_msg req;
	struct peach_qmi_writer rw;
	uint8_t rbuf[512];

	CHECK(peach_qmi_parse(qmi, qmi_len, &req), "firmware parsed host QMI len=%u", qmi_len);
	CHECK(req.flags == PEACH_QMI_FLAG_REQ, "host sent QMI REQ");
	sim_record_stage(req.msg_id);

	if (sim.fail_qmi_msg_id != 0u && req.msg_id == sim.fail_qmi_msg_id) {
		peach_qmi_w_begin(&rw, rbuf, sizeof(rbuf), PEACH_QMI_FLAG_RESP, req.txn_id, req.msg_id);
		sim_put_result(&rw, 1u, 0x0053u);
		sim_send_qmi_to_host(rbuf, peach_qmi_w_end(&rw));
		return;
	}

	switch (req.msg_id) {
	case WLFW_PHY_CAP_REQ:
		sim.saw_phy_cap = true;
		peach_qmi_w_begin(&rw, rbuf, sizeof(rbuf), PEACH_QMI_FLAG_RESP, req.txn_id, req.msg_id);
		if (sim.refuse_phy_cap) {
			sim_put_result(&rw, 1u, 0x0003u);
		} else {
			sim_put_result(&rw, 0u, 0u);
			peach_qmi_w_u8(&rw, 0x10u, 2u);
			peach_qmi_w_u32(&rw, 0x11u, 0x110eu);
			peach_qmi_w_u8(&rw, 0x12u, 1u);
		}
		sim_send_qmi_to_host(rbuf, peach_qmi_w_end(&rw));
		break;

	case WLFW_IND_REGISTER_REQ: {
		uint8_t v = 0u;
		uint32_t cid = 0u;
		CHECK(peach_qmi_read_u8(&req, 0x10u, &v) && v == 1u, "IND_REG fw_ready=1");
		CHECK(peach_qmi_read_u32(&req, 0x15u, &cid) && cid == WLFW_CLIENT_ID, "IND_REG client_id");
		CHECK(peach_qmi_read_u8(&req, 0x16u, &v) && v == 1u, "IND_REG request_mem=1");
		CHECK(peach_qmi_read_u8(&req, 0x17u, &v) && v == 1u, "IND_REG fw_mem_ready=1");
		CHECK(peach_qmi_read_u8(&req, 0x18u, &v) && v == 1u, "IND_REG fw_init_done=1");
		CHECK(peach_qmi_read_u8(&req, 0x1bu, &v) && v == 1u, "IND_REG cal_done=1");
		sim.saw_ind_reg = true;
		peach_qmi_w_begin(&rw, rbuf, sizeof(rbuf), PEACH_QMI_FLAG_RESP, req.txn_id, req.msg_id);
		sim_put_result(&rw, 0u, 0u);
		peach_qmi_w_u64(&rw, 0x10u, 0x1234ULL);
		sim_send_qmi_to_host(rbuf, peach_qmi_w_end(&rw));
		break;
	}

	case WLFW_HOST_CAP_REQ: {
		uint32_t num_clients = 0u;
		uint8_t nm_modem = 0u, bdf_sup = 0u, m3_sup = 0u, m3_cache = 0u, mem_cfg = 99u;
		uint64_t flist = 0u;
		CHECK(peach_qmi_read_u32(&req, 0x10u, &num_clients) && num_clients == 1u, "HOST_CAP num_clients=1");
		CHECK(peach_qmi_read_u8(&req, 0x13u, &nm_modem) && nm_modem == WLFW_HOST_CAP_NM_MODEM,
		    "HOST_CAP nm_modem is u8=0x0e");
		CHECK(peach_qmi_read_u8(&req, 0x14u, &bdf_sup) && bdf_sup == 1u, "HOST_CAP bdf_support=1");
		CHECK(peach_qmi_read_u8(&req, 0x16u, &m3_sup) && m3_sup == 1u, "HOST_CAP m3_support=1");
		CHECK(peach_qmi_read_u8(&req, 0x17u, &m3_cache) && m3_cache == 1u, "HOST_CAP m3_cache_support=1");
		CHECK(peach_qmi_read_u8(&req, 0x1cu, &mem_cfg) && mem_cfg == 0u, "HOST_CAP mem_cfg_mode is u8=0");
		CHECK(peach_qmi_read_u64(&req, 0x27u, &flist) && flist == WLFW_FEATURE_LIST, "HOST_CAP feature_list");
		sim.saw_host_cap = true;

		if (sim.early_indications) {
			sim_send_request_mem_ind(false);
		}
		peach_qmi_w_begin(&rw, rbuf, sizeof(rbuf), PEACH_QMI_FLAG_RESP, req.txn_id, req.msg_id);
		sim_put_result(&rw, 0u, 0u);
		sim_send_qmi_to_host(rbuf, peach_qmi_w_end(&rw));
		if (!sim.early_indications) {
			sim_send_request_mem_ind(false);
		}
		break;
	}

	case WLFW_RESPOND_MEM_REQ: {
		struct peach_qmi_cursor c;
		peach_qmi_cursor_init(&c, &req, 0x01u);
		CHECK(!c.bad, "RESPOND_MEM has TLV 0x01");
		uint32_t n = (uint32_t)peach_qmi_cursor_take(&c, 1u);
		if (n == 0u) {
			sim.respond_empty_count++;
			peach_qmi_w_begin(&rw, rbuf, sizeof(rbuf), PEACH_QMI_FLAG_RESP, req.txn_id, req.msg_id);
			sim_put_result(&rw, 1u, 0x0010u);
			sim_send_qmi_to_host(rbuf, peach_qmi_w_end(&rw));
			sim_send_request_mem_ind(true);
		} else {
			sim.respond_region_count = n;
			for (uint32_t i = 0u; i < n; i++) {
				uint64_t addr = peach_qmi_cursor_take(&c, 8u);
				uint32_t sz = (uint32_t)peach_qmi_cursor_take(&c, 4u);
				uint32_t tp = (uint32_t)peach_qmi_cursor_take(&c, 4u);
				uint8_t rest = (uint8_t)peach_qmi_cursor_take(&c, 1u);
				CHECK(!c.bad && rest == 0u, "RESPOND_MEM entry %u valid", i);
				if (tp == WLFW_MEM_BDF) {
					CHECK(addr == 0ULL, "BDF region skipped with iova=0");
				} else {
					CHECK(addr >= 0x20000000ULL && addr < 0x28000000ULL && sz > 0u,
					    "region %u (type=%u) has 32-bit IOVA 0x%llx",
					    i, tp, (unsigned long long)addr);
					if (use_real_mhi) {
						CHECK(peach_smmu_translate((uint32_t)addr) != 0ULL,
						    "region %u IOVA mapped in real SMMU", i);
					}
				}
			}
			peach_qmi_w_begin(&rw, rbuf, sizeof(rbuf), PEACH_QMI_FLAG_RESP, req.txn_id, req.msg_id);
			sim_put_result(&rw, 0u, 0u);
			sim_send_qmi_to_host(rbuf, peach_qmi_w_end(&rw));
			sim_send_empty_ind(WLFW_FW_MEM_READY_IND);
		}
		break;
	}

	case WLFW_CAP_REQ: {
		sim.saw_cap = true;
		peach_qmi_w_begin(&rw, rbuf, sizeof(rbuf), PEACH_QMI_FLAG_RESP, req.txn_id, req.msg_id);
		sim_put_result(&rw, 0u, 0u);
		peach_qmi_w_tlv_begin(&rw, 0x10u);
		peach_qmi_w_le(&rw, 0x110eu, 4u);
		peach_qmi_w_le(&rw, 0x4019u, 4u);
		peach_qmi_w_tlv_end(&rw);
		if (!sim.omit_board_id) {
			peach_qmi_w_u32(&rw, 0x11u, 0x0042u);
		}
		peach_qmi_w_u32(&rw, 0x12u, 0x2072u);
		peach_qmi_w_tlv_begin(&rw, 0x13u);
		peach_qmi_w_le(&rw, 0x10020030u, 4u);
		const char *ts = "2026-01-15";
		peach_qmi_w_le(&rw, (uint32_t)strlen(ts), 1u);
		peach_qmi_w_raw(&rw, (const uint8_t *)ts, (uint32_t)strlen(ts));
		peach_qmi_w_tlv_end(&rw);
		peach_qmi_w_str(&rw, 0x14u, "QC_IMAGE_PEACH_V2", 32u);
		peach_qmi_w_u8(&rw, 0x15u, 1u);
		static const uint8_t mac[6] = { 0x02, 0x78, 0x61, 0x11, 0x0e, 0x42 };
		peach_qmi_w_tlv_begin(&rw, 0x19u);
		peach_qmi_w_raw(&rw, mac, 6u);
		peach_qmi_w_tlv_end(&rw);
		sim_send_qmi_to_host(rbuf, peach_qmi_w_end(&rw));
		break;
	}

	case WLFW_BDF_DOWNLOAD_REQ: {
		uint8_t valid = 0u, end = 0u, bdf_type = 0xffu;
		uint32_t fid = 0u, rem = 0u, seg_id = 0u;
		CHECK(peach_qmi_read_u8(&req, 0x01u, &valid) && valid == 1u, "BDF valid=1");
		CHECK(peach_qmi_read_u32(&req, 0x10u, &fid), "BDF file_id present");
		CHECK(peach_qmi_read_u32(&req, 0x11u, &rem) && rem > 0u, "BDF total_size present");
		CHECK(peach_qmi_read_u32(&req, 0x12u, &seg_id), "BDF seg_id present");
		CHECK(peach_qmi_read_u8(&req, 0x14u, &end), "BDF end present");
		CHECK(peach_qmi_read_u8(&req, 0x15u, &bdf_type), "BDF bdf_type is u8");

		struct peach_qmi_cursor c;
		peach_qmi_cursor_init(&c, &req, 0x13u);
		uint32_t dlen = (uint32_t)peach_qmi_cursor_take(&c, 2u);
		CHECK(!c.bad && dlen > 0u && dlen <= WLFW_MAX_SEG_BYTES && dlen == c.len - c.pos,
		    "BDF chunk len=%u valid", dlen);
		const uint8_t *chunk = c.data + c.pos;

		if (bdf_type == WLFW_BDF_TYPE_REGDB) {
			CHECK(sim.bdwlan_segs == 0u, "regdb.bin MUST be downloaded BEFORE bdwlan.elf");
			CHECK(seg_id == sim.regdb_segs, "regdb seg_id monotonic");
			if (sim.regdb_rx_len + dlen <= sizeof(sim.regdb_rx)) {
				memcpy(sim.regdb_rx + sim.regdb_rx_len, chunk, dlen);
				sim.regdb_rx_len += dlen;
			}
			sim.regdb_segs++;
		} else {
			if (sim.bdwlan_segs == 0u) {
				sim.regdb_before_bdwlan = (sim.regdb_segs > 0u);
				sim.bdwlan_bdf_type = bdf_type;
			}
			CHECK(seg_id == sim.bdwlan_segs, "bdwlan seg_id monotonic");
			if (sim.bdwlan_rx_len + dlen <= sizeof(sim.bdwlan_rx)) {
				memcpy(sim.bdwlan_rx + sim.bdwlan_rx_len, chunk, dlen);
				sim.bdwlan_rx_len += dlen;
			}
			sim.bdwlan_segs++;
		}
		peach_qmi_w_begin(&rw, rbuf, sizeof(rbuf), PEACH_QMI_FLAG_RESP, req.txn_id, req.msg_id);
		sim_put_result(&rw, 0u, 0u);
		sim_send_qmi_to_host(rbuf, peach_qmi_w_end(&rw));
		break;
	}

	case WLFW_M3_INFO_REQ:
		CHECK(peach_qmi_read_u64(&req, 0x01u, &sim.m3_iova), "M3 addr TLV 0x01");
		CHECK(peach_qmi_read_u32(&req, 0x02u, &sim.m3_size), "M3 size TLV 0x02");
		peach_qmi_w_begin(&rw, rbuf, sizeof(rbuf), PEACH_QMI_FLAG_RESP, req.txn_id, req.msg_id);
		sim_put_result(&rw, 0u, 0u);
		sim_send_qmi_to_host(rbuf, peach_qmi_w_end(&rw));
		break;

	case WLFW_AUX_UC_INFO_REQ:
		CHECK(peach_qmi_read_u64(&req, 0x01u, &sim.aux_iova), "AUX addr TLV 0x01");
		CHECK(peach_qmi_read_u32(&req, 0x02u, &sim.aux_size), "AUX size TLV 0x02");
		if (sim.early_indications && !sim.suppress_fw_ready) {
			sim_send_empty_ind(WLFW_FW_READY_IND);
		}
		peach_qmi_w_begin(&rw, rbuf, sizeof(rbuf), PEACH_QMI_FLAG_RESP, req.txn_id, req.msg_id);
		sim_put_result(&rw, 0u, 0u);
		sim_send_qmi_to_host(rbuf, peach_qmi_w_end(&rw));
		if (!sim.early_indications && !sim.suppress_fw_ready) {
			sim_send_empty_ind(WLFW_CAL_DONE_IND);
			sim_send_empty_ind(WLFW_FW_READY_IND);
		}
		break;

	case WLFW_QDSS_DOWNLOAD_REQ: {
		struct peach_qmi_cursor c;
		peach_qmi_cursor_init(&c, &req, 0x12u);
		uint32_t dlen = (uint32_t)peach_qmi_cursor_take(&c, 2u);
		if (!c.bad && sim.qdss_rx_len + dlen <= sizeof(sim.qdss_rx)) {
			memcpy(sim.qdss_rx + sim.qdss_rx_len, c.data + c.pos, dlen);
			sim.qdss_rx_len += dlen;
		}
		sim.qdss_segs++;
		peach_qmi_w_begin(&rw, rbuf, sizeof(rbuf), PEACH_QMI_FLAG_RESP, req.txn_id, req.msg_id);
		sim_put_result(&rw, sim.refuse_qdss ? 1u : 0u, sim.refuse_qdss ? 0x0005u : 0u);
		sim_send_qmi_to_host(rbuf, peach_qmi_w_end(&rw));
		break;
	}

	case WLFW_WLAN_INI_REQ: {
		uint8_t en = 0u;
		CHECK(peach_qmi_read_u8(&req, 0x10u, &en) && en == 1u, "WLAN_INI enablefwlog=1");
		sim.saw_ini = true;
		peach_qmi_w_begin(&rw, rbuf, sizeof(rbuf), PEACH_QMI_FLAG_RESP, req.txn_id, req.msg_id);
		sim_put_result(&rw, 0u, 0u);
		sim_send_qmi_to_host(rbuf, peach_qmi_w_end(&rw));
		break;
	}

	case WLFW_WLAN_CFG_REQ: {
		uint32_t hsz = 0u;
		const uint8_t *hv = peach_qmi_find_tlv(&req, 0x10u, &hsz);
		CHECK(hv != NULL && hsz == 3u && memcmp(hv, "WIN", 3u) == 0, "WLAN_CFG host_version=='WIN'");

		struct peach_qmi_cursor pc;
		peach_qmi_cursor_init(&pc, &req, 0x11u);
		CHECK(!pc.bad, "WLAN_CFG has CE pipe TLV 0x11");
		sim.cfg_pipes = (uint32_t)peach_qmi_cursor_take(&pc, 1u);
		CHECK(sim.cfg_pipes == 9u, "WLAN_CFG has 9 CE pipes (got %u)", sim.cfg_pipes);
		for (uint32_t i = 0u; i < sim.cfg_pipes; i++) {
			uint32_t p = (uint32_t)peach_qmi_cursor_take(&pc, 4u);
			uint32_t d = (uint32_t)peach_qmi_cursor_take(&pc, 4u);
			uint32_t e = (uint32_t)peach_qmi_cursor_take(&pc, 4u);
			uint32_t b = (uint32_t)peach_qmi_cursor_take(&pc, 4u);
			uint32_t f = (uint32_t)peach_qmi_cursor_take(&pc, 4u);
			CHECK(!pc.bad && p == peach_ce_pipes[i].pipe && d == peach_ce_pipes[i].dir &&
			    e == peach_ce_pipes[i].entries && b == peach_ce_pipes[i].bytes_max &&
			    f == peach_ce_pipes[i].flags, "CE pipe[%u] matches Peach table", i);
		}

		struct peach_qmi_cursor sc;
		peach_qmi_cursor_init(&sc, &req, 0x12u);
		CHECK(!sc.bad, "WLAN_CFG has CE svc TLV 0x12");
		sim.cfg_svcs = (uint32_t)peach_qmi_cursor_take(&sc, 1u);
		CHECK(sim.cfg_svcs == 14u, "WLAN_CFG has 14 CE services (got %u)", sim.cfg_svcs);
		for (uint32_t i = 0u; i < sim.cfg_svcs; i++) {
			uint32_t s = (uint32_t)peach_qmi_cursor_take(&sc, 4u);
			uint32_t d = (uint32_t)peach_qmi_cursor_take(&sc, 4u);
			uint32_t p = (uint32_t)peach_qmi_cursor_take(&sc, 4u);
			CHECK(!sc.bad && s == peach_ce_svcs[i].service && d == peach_ce_svcs[i].dir &&
			    p == peach_ce_svcs[i].pipe, "CE svc[%u] matches Peach table", i);
		}
		sim.saw_cfg = true;
		peach_qmi_w_begin(&rw, rbuf, sizeof(rbuf), PEACH_QMI_FLAG_RESP, req.txn_id, req.msg_id);
		sim_put_result(&rw, 0u, 0u);
		sim_send_qmi_to_host(rbuf, peach_qmi_w_end(&rw));
		break;
	}

	case WLFW_WLAN_MODE_REQ: {
		uint32_t mode = 0xffu;
		uint8_t dbg = 0xffu;
		CHECK(peach_qmi_read_u32(&req, 0x01u, &mode), "WLAN_MODE mode present");
		CHECK(peach_qmi_read_u8(&req, 0x10u, &dbg) && dbg == 0u, "WLAN_MODE hw_debug=0");
		if (mode == WLFW_MODE_MISSION) {
			sim.saw_mode_mission = true;
		} else if (mode == WLFW_MODE_OFF) {
			sim.saw_mode_off = true;
		}
		peach_qmi_w_begin(&rw, rbuf, sizeof(rbuf), PEACH_QMI_FLAG_RESP, req.txn_id, req.msg_id);
		sim_put_result(&rw, 0u, 0u);
		sim_send_qmi_to_host(rbuf, peach_qmi_w_end(&rw));
		break;
	}

	default:
		CHECK(false, "unexpected QMI msg_id 0x%04x", req.msg_id);
		break;
	}
}

static void
sim_process_host_qrtr(const uint8_t *p, uint32_t len)
{
	CHECK(len >= PEACH_QRTR_HDR_LEN && (len & 3u) == 0u, "QRTR TX 4-byte padded (%u)", len);
	struct qrtr_header hdr = {0};
	uint32_t at = 0u;
	CHECK(qrtr_frame(p, len, &hdr, &at) == QRTR_FRAME_OK, "host TX valid QRTR frame");
	const uint8_t *payload = p + at;

	if (hdr.type == QRTR_HELLO) {
		sim.saw_hello = true;
		sim_send_qrtr_ctrl(QRTR_HELLO, 0u, 0u, 0u, 0u);
		sim_send_qrtr_ctrl(QRTR_NEW_SERVER, 0x0040u, 0x0101u, sim.fw_node, 99u);
		sim_send_qrtr_ctrl(QRTR_NEW_SERVER, PEACH_WLFW_SERVICE_ID, PEACH_WLFW_INSTANCE_WORD,
		    sim.fw_node, sim.fw_port);
		sim_send_qrtr_ctrl(QRTR_NEW_SERVER, 0u, 0u, 0u, 0u);
	} else if (hdr.type == QRTR_RESUME_TX) {
		uint32_t cmd = peach_rd_le32(payload + 0u);
		uint32_t rnode = peach_rd_le32(payload + 4u);
		uint32_t rport = peach_rd_le32(payload + 8u);
		if (cmd == QRTR_RESUME_TX &&
		    hdr.from_node == PEACH_QRTR_LOCAL_NODE &&
		    hdr.from_port == PEACH_QRTR_CLIENT_PORT &&
		    hdr.to_node == sim.fw_node &&
		    hdr.to_port == sim.fw_port &&
		    rnode == PEACH_QRTR_LOCAL_NODE &&
		    rport == PEACH_QRTR_CLIENT_PORT) {
			sim.p21_resumes_valid++;
			sim.fw_tx_in_flight = 0u;
			sim_flush_held_data();
		} else {
			sim.p21_resumes_bad++;
		}
	} else if (hdr.type == QRTR_DATA) {
		sim.host_port = hdr.from_port;
		sim_handle_host_qmi(payload, hdr.size);
	}
}

bool
peach_mhi_ipcr_send(const void *buf, uint32_t len, uint32_t timeout_ms)
{
	if (use_real_mhi) {
		return real_peach_mhi_ipcr_send(buf, len, timeout_ms);
	}
	const uint8_t *p = (const uint8_t *)buf;

	(void)timeout_ms;
	if (!sim.alive) {
		return false;
	}
	if (sim.refuse_sends_left > 0u) {
		sim.refuse_sends_left--;
		return false;
	}
	if (!sim.use_sim) {
		if (sim.tx_cap_count < 16u && len <= sizeof(sim.tx_cap[0].data)) {
			memcpy(sim.tx_cap[sim.tx_cap_count].data, p, len);
			sim.tx_cap[sim.tx_cap_count].len = len;
			sim.tx_cap_count++;
		}
		return true;
	}
	sim_process_host_qrtr(p, len);
	return true;
}

int
peach_mhi_ipcr_recv(void *buf, uint32_t cap, uint32_t timeout_ms)
{
	if (use_real_mhi) {
		return real_peach_mhi_ipcr_recv(buf, cap, timeout_ms);
	}
	(void)timeout_ms;
	sim.recv_calls++;
	if (sim.fail_alive_after_recvs != 0u && sim.recv_calls >= sim.fail_alive_after_recvs) {
		sim.alive = false;
	}
	if (!sim.alive) {
		return -1;
	}
	if (sim.rx_head == sim.rx_tail) {
		return 0;
	}
	struct mock_pkt *p = &sim.rx_q[sim.rx_head];
	uint32_t n = (p->len < cap) ? p->len : cap;
	memcpy(buf, p->data, n);
	sim.rx_head = (sim.rx_head + 1u) % MOCK_Q_CAP;
	return (int)n;
}

bool
peach_mhi_check_alive(void)
{
	if (use_real_mhi) {
		return real_peach_mhi_check_alive();
	}
	return sim.alive;
}

bool
peach_mhi_poll_events(void)
{
	if (use_real_mhi) {
		return real_peach_mhi_poll_events();
	}
	return sim.alive;
}

bool
peach_mhi_force_wake(bool enable)
{
	if (use_real_mhi) {
		return real_peach_mhi_force_wake(enable);
	}
	return enable ? sim.alive : true;
}

/* ---- Hardware MMIO model for real peach_mhi.c (apps_smmu + CFG0 + BAR0/BHI/BHIe/MHI rings) -------- */

#define HW_SMMU_BASE      0x15000000u
#define HW_SMMU_CB_RESUME 0x008u
#define HW_SMMU_FSR_SS    (1u << 30)
#define HW_DBI_DEBUG0     0x40000728u
#define HW_CFG0_BASE      0x40100000u
#define HW_BAR0_BASE   0x40300000u
#define HW_BAR0_SIZE   0x00100000u /* 1 MiB */
#define HW_MSI_CAP     0x50u
#define HW_BHIOFF      0x100u
#define HW_BHIEOFF     0x320u      /* intentionally != hardcoded 0x360 */
#define HW_CHDBOFF     0x400u
#define HW_ERDBOFF     0x800u

enum hw_smmu_op {
	HW_OP_NONE = 0,
	HW_OP_SMR,
	HW_OP_S2CR,
	HW_OP_SCTLR_OFF,
	HW_OP_TLBIASID,
	HW_OP_TLBSYNC,
	HW_OP_FSR,
	HW_OP_TTBR0_LO,
	HW_OP_TTBR0_HI,
	HW_OP_CBA2R,
	HW_OP_CBAR,
};

struct hw_cb_regs {
	uint32_t sctlr;
	uint32_t resume;
	uint32_t resume_writes;
	uint32_t tcr2;
	uint32_t ttbr0_lo;
	uint32_t ttbr0_hi;
	uint32_t ttbr1_lo;
	uint32_t ttbr1_hi;
	uint32_t tcr;
	uint32_t mair0;
	uint32_t mair1;
	uint32_t fsr;
	uint32_t fsr_last_write;
	bool     fsr_wrote_non_all;
	uint32_t far_lo;
	uint32_t far_hi;
	uint32_t fsynr0;
	uint32_t tlbi_count;
	uint32_t tlbi_last_asid;
	uint32_t tlbsync_count;
	bool     tlbi_last_lock_held;
	bool     tlbi_after_sctlr_off;
};

struct hw_model {
	/* apps_smmu (128 SMRs, 81 CBs, 4 KiB pages, 36-bit OAS) */
	uint32_t smr[128];
	uint32_t s2cr[128];
	uint32_t cbar[81];
	uint32_t cba2r[81];
	struct hw_cb_regs cb[81];
	uint32_t smmu_touched_bank79;
	uint32_t smmu_global_tlbi_count;
	uint32_t smmu_cb_tlbi_count;
	uint32_t sgfsr;
	uint32_t sgfsr_writes;
	bool     smmu_fail_smr_write;
	bool     smmu_wrote_stage2_cbar;
	enum hw_smmu_op smmu_ops[32];
	uint32_t smmu_op_count;

	/* EP PCI CFG0 */
	uint32_t pci_cmd;
	uint32_t msi_head;
	uint32_t msi_addr_lo;
	uint32_t msi_addr_hi;
	uint32_t msi_data;
	uint32_t msi_mask;

	/* BAR0 0x3278 window + chip reset registers */
	uint32_t win_reg;
	uint32_t win_writes;
	bool     win_mismatch_once;
	uint32_t bad_window_access;
	uint32_t parf_ltssm;
	uint32_t gcc_hot_reset;
	uint32_t pcie_int_clear;
	uint32_t qfprom_pwr_ctrl;
	uint32_t q6_cookie;
	uint32_t wlaon_warm_sw;
	uint32_t wlaon_rst_cause;
	uint32_t soc_global_reset;
	uint32_t soc_reset_pulses;

	/* Link-drop fault injection triggers & guards */
	bool     drop_link_on_soc_reset;
	bool     drop_link_on_mhi_reset;
	bool     drop_link_on_bhi_db;
	uint32_t bar0_access_while_link_down;
	uint32_t cfg0_access_while_link_down;

	/* MHI + BHI + BHIe registers */
	uint32_t mhi_cfg;
	uint32_t mhi_ctrl;
	uint32_t mhi_status;
	uint64_t ccabap;
	uint64_t ecabap;
	uint64_t crcbap;
	uint32_t bhi_imgaddr_lo;
	uint32_t bhi_imgaddr_hi;
	uint32_t bhi_imgsize;
	uint32_t bhi_intvec;
	uint32_t bhi_execenv;
	uint32_t bhi_status;
	uint32_t bhi_errcode;
	uint32_t bhi_errdbg1;
	uint32_t bhi_errdbg2;
	uint32_t bhi_errdbg3;
	uint32_t bhie_txvecaddr_lo;
	uint32_t bhie_txvecaddr_hi;
	uint32_t bhie_txvecsize;
	uint32_t bhie_txvecdb;
	uint32_t bhie_txvecstatus;
	uint32_t bhie_rxvecaddr_lo;
	uint32_t bhie_rxvecaddr_hi;
	uint32_t bhie_rxvecsize;
	uint32_t bhie_rxvecdb;
	uint32_t bhie_rxvecstatus;
	uint32_t bhie_rxvec_clears;
	uint32_t bhie_rxvec_arms;

	/* Doorbell latches & ring pointers */
	uint32_t db_hi_latch;
	bool     dev_wake;
	uint32_t dev_wake_asserts;
	uint32_t dev_wake_deasserts;
	bool     sbl_verified;
	bool     amss_verified;
	uint32_t bhie_segs_verified;
	uint32_t cmd_starts_ok;
	uint32_t cr_db_rings;
	uint32_t cr_db_drop_count;
	bool     cr_db_suppress_all;
	bool     soc_wake_held_at_first_cmd_start;
	uint32_t dev_wake_asserts_at_last_cr_db;
	uint64_t cr_dev_rp;
	uint64_t ch20_dev_rp;
	uint64_t ch21_dev_rp;
	uint64_t ch21_host_wp;
	uint64_t er_dev_wp[2];
	uint32_t ipcr_tx_pkts;
	uint32_t ipcr_rx_pkts;
	uint32_t unaligned_unmap_count;
	uint32_t dbi_debug0;
	uint32_t dbi_debug1;
	uint32_t dbi_link_sta;
	uint32_t parf_pm_stts;
	uint32_t dbi_debug0_recover_after_reads;
	uint32_t soc_wake_reg;
	uint32_t soc_wake_writes_1;
	uint32_t soc_wake_writes_0;
	uint32_t soc_wake_ack_polls;
	uint32_t soc_wake_ack_delay_polls;
	uint32_t soc_wake_ack_val;
	bool     soc_wake_force_val;
	uint32_t bar0_reads;
	uint32_t bar0_writes;
	uint32_t cfg0_reads;
	uint32_t cfg0_writes;
};

static struct hw_model hw;

void
hakios_pcie_diag_read(uint32_t *dbg0_out, uint32_t *dbg1_out,
    uint32_t *link_sta_out, uint32_t *pm_stts_out)
{
	if (dbg0_out != NULL) {
		*dbg0_out = hw.dbi_debug0;
	}
	if (dbg1_out != NULL) {
		*dbg1_out = hw.dbi_debug1;
	}
	if (link_sta_out != NULL) {
		*link_sta_out = hw.dbi_link_sta;
	}
	if (pm_stts_out != NULL) {
		*pm_stts_out = hw.parf_pm_stts;
	}
}

static void
hw_record_smmu_op(enum hw_smmu_op op)
{
	if (hw.smmu_op_count < sizeof(hw.smmu_ops) / sizeof(hw.smmu_ops[0])) {
		hw.smmu_ops[hw.smmu_op_count++] = op;
	}
}

static bool
hw_smmu_lock_is_held(void)
{
	if (lck_mtx_try_lock(&hakios_smmu_lock)) {
		lck_mtx_unlock(&hakios_smmu_lock);
		return false;
	}
	return true;
}

static void
hw_record_unaligned_unmap(void)
{
	hw.unaligned_unmap_count++;
}

static void
mock_pcie0_set_l0(void)
{
	hw.dbi_debug0 = 0x11u;
}

static void
hw_reset(void)
{
	memset(&hw, 0, sizeof(hw));
	mock_aspm_mode = 0u;
	mock_exit_l1_calls = 0u;
	mock_allow_l1_calls = 0u;
	mock_exit_l1_succeeds = true;
	io_map_count = 0u;
	io_unmap_count = 0u;
	hw.dbi_debug0 = 0x11u; /* L0 */
	hw.dbi_debug1 = (1u << 4); /* XMLH_LINK_UP */
	hw.dbi_link_sta = 0x0022u; /* Gen2 x2 */
	hw.parf_pm_stts = (1u << 20);
	hw.soc_wake_ack_val = PCIE_SOC_WAKE_ACK_VAL;
	hw.pci_cmd = PEACH_PCI_CMD_MEM | PEACH_PCI_CMD_BME;
	hw.msi_head = 0x018a7005u; /* ID=5, next=0x70, MMC=5(32 vec), 64-bit, per-vec mask */
	hw.msi_mask = 0xffffffffu;
	hw.qfprom_pwr_ctrl = PEACH_CHIP_QFPROM_VDD4BLOW;
	hw.q6_cookie = 0xc001cafeu;
	hw.wlaon_warm_sw = 1u;
	hw.wlaon_rst_cause = 3u;
	hw.mhi_cfg = 0x04081080u; /* NHWER=4, NER=8, NHWCH=0x10, NCH=0x80 */
	hw.bhi_execenv = MHI_EE_PBL;
	for (uint32_t i = 0u; i < 81u; i++) {
		hw.cbar[i] = 0u; /* Stage-2 fault default; quiesce must NOT write Stage-2 back! */
	}
}

static struct hakios_pcie_ep
hw_make_ep(bool qdss)
{
	struct hakios_pcie_ep ep;

	memset(&ep, 0, sizeof(ep));
	ep.bar0 = (volatile uint8_t *)(uintptr_t)HW_BAR0_BASE;
	ep.bar0_phys = HW_BAR0_BASE;
	ep.bar0_size = HW_BAR0_SIZE;
	ep.cfg0 = (volatile uint8_t *)(uintptr_t)HW_CFG0_BASE;
	ep.msi_cap = HW_MSI_CAP;
	ep.smmu_phys = HW_SMMU_BASE;
	ep.sid = 0x1401u;
	ep.bhioff = HW_BHIOFF;
	ep.bhieoff = HW_BHIEOFF;
	ep.gen = 3u;
	ep.width = 2u;
	ep.qdss = qdss;
	ep.dbi_debug0 = (volatile uint32_t *)(uintptr_t)HW_DBI_DEBUG0;
	ep.rddm_mode = 1u;
	return ep;
}

static void
hw_post_event(uint32_t ring, uint64_t ptr, uint32_t w0, uint32_t w1)
{
	uint8_t ctx[MHI_CTX_STRIDE];
	uint32_t ctx_iova = (uint32_t)(hw.ecabap + (uint64_t)ring * MHI_CTX_STRIDE);

	CHECK(dma_read_bytes(ctx_iova, ctx, sizeof(ctx)), "device read ER[%u] ctx", ring);
	uint64_t base = le64_get(ctx + 12);
	uint64_t length = le64_get(ctx + 20);
	uint64_t rp = le64_get(ctx + 28);
	if (hw.er_dev_wp[ring] < base || hw.er_dev_wp[ring] >= base + length) {
		hw.er_dev_wp[ring] = rp;
	}

	uint8_t elem[MHI_ELEM_SIZE];
	le64_put(elem + 0, ptr);
	le32_put(elem + 8, w0);
	le32_put(elem + 12, w1);
	CHECK(dma_write_bytes((uint32_t)hw.er_dev_wp[ring], elem, sizeof(elem)),
	    "device wrote ER[%u] elem", ring);

	hw.er_dev_wp[ring] += MHI_ELEM_SIZE;
	if (hw.er_dev_wp[ring] >= base + length) {
		hw.er_dev_wp[ring] = base;
	}
	le64_put(ctx + 28, hw.er_dev_wp[ring]);
	CHECK(dma_write_bytes(ctx_iova + 28u, ctx + 28, 8u), "device updated ER[%u] RP", ring);
}

static void
hw_deliver_dl_packets(void)
{
	uint8_t ctx[MHI_CTX_STRIDE];
	uint32_t ctx_iova = (uint32_t)(hw.ccabap + (uint64_t)MHI_CHAN_IPCR_IN * MHI_CTX_STRIDE);

	if (sim.rx_head == sim.rx_tail || hw.ch21_host_wp == 0ULL) {
		return;
	}
	if (!dma_read_bytes(ctx_iova, ctx, sizeof(ctx))) {
		return;
	}
	uint64_t base = le64_get(ctx + 12);
	uint64_t length = le64_get(ctx + 20);
	if (length == 0ULL) {
		return;
	}
	if (hw.ch21_dev_rp < base || hw.ch21_dev_rp >= base + length) {
		hw.ch21_dev_rp = le64_get(ctx + 28);
	}

	while (sim.rx_head != sim.rx_tail && hw.ch21_dev_rp != hw.ch21_host_wp) {
		uint8_t tre[MHI_ELEM_SIZE];
		CHECK(dma_read_bytes((uint32_t)hw.ch21_dev_rp, tre, sizeof(tre)), "device read ch21 TRE");
		uint64_t buf_iova = le64_get(tre + 0);
		uint32_t cap = le32_get(tre + 8) & 0xffffu;

		struct mock_pkt *p = &sim.rx_q[sim.rx_head];
		uint32_t send_len = (p->len < cap) ? p->len : cap;
		CHECK(dma_write_bytes((uint32_t)buf_iova, p->data, send_len), "device DMA-wrote DL RX pkt");
		sim.rx_head = (sim.rx_head + 1u) % MOCK_Q_CAP;

		uint64_t done_tre = hw.ch21_dev_rp;
		hw.ch21_dev_rp += MHI_ELEM_SIZE;
		if (hw.ch21_dev_rp >= base + length) {
			hw.ch21_dev_rp = base;
		}
		hw.ipcr_rx_pkts++;
		hw_post_event(1u, done_tre,
		    ((uint32_t)MHI_EV_CODE_EOT << 24) | (send_len & 0xffffu),
		    ((uint32_t)MHI_CHAN_IPCR_IN << 24) | ((uint32_t)MHI_EV_TYPE_TX_EVENT << 16));
	}
}

static void
hw_handle_bhi_doorbell(uint32_t seq)
{
	const struct mock_blob *amss = mock_blob_find("amss20.bin");
	CHECK(amss != NULL && hw.bhi_imgsize == PEACH_SBL_BYTES && hw.bhi_imgaddr_hi == 0u,
	    "BHI SBL params valid (size=%u)", hw.bhi_imgsize);
	/* Verify MSI was already enabled before BHI doorbell */
	CHECK((hw.msi_head & ((uint32_t)PEACH_MSI_CTL_EN << 16)) != 0u,
	    "EP MSI enabled BEFORE BHI doorbell");
	if (amss != NULL && hw.bhi_imgsize == PEACH_SBL_BYTES) {
		uint8_t *got = (uint8_t *)malloc(hw.bhi_imgsize);
		CHECK(got != NULL && dma_read_bytes(hw.bhi_imgaddr_lo, got, hw.bhi_imgsize) &&
		    memcmp(got, amss->data, hw.bhi_imgsize) == 0,
		    "BHI SBL 512 KiB DMA bytes match amss20.bin[0..512KiB)");
		free(got);
		hw.sbl_verified = true;
	}
	/* Simulate device writing MSI doorbell sink word */
	uint8_t msi_word[4];
	le32_put(msi_word, 0x00000001u);
	CHECK(dma_write_bytes(hw.msi_addr_lo, msi_word, 4u), "device wrote MSI sink at 0x%x", hw.msi_addr_lo);

	hw.bhi_status = ((uint32_t)MHI_XFER_SUCCESS << 30) | (seq & MHI_SEQ_MASK);
	hw.mhi_status |= MHI_STATUS_READY;
}

static void
hw_handle_bhie_doorbell(uint32_t seq)
{
	const struct mock_blob *amss = mock_blob_find("amss20.bin");
	CHECK(amss != NULL && hw.bhie_txvecaddr_hi == 0u && hw.bhie_txvecsize > 0u &&
	    (hw.bhie_txvecsize % 16u) == 0u, "BHIe vec table valid (%u B)", hw.bhie_txvecsize);
	uint32_t nsegs = hw.bhie_txvecsize / 16u;
	uint8_t vec_buf[512];
	CHECK(hw.bhie_txvecsize <= sizeof(vec_buf) &&
	    dma_read_bytes(hw.bhie_txvecaddr_lo, vec_buf, hw.bhie_txvecsize),
	    "device read BHIe vector table through SMMU");

	uint32_t off = PEACH_SBL_BYTES;
	bool all_ok = (amss != NULL);
	for (uint32_t i = 0u; i < nsegs && all_ok; i++) {
		uint64_t seg_iova = le64_get(vec_buf + i * 16u);
		uint64_t seg_len = le64_get(vec_buf + i * 16u + 8u);
		uint8_t *got = (uint8_t *)malloc((size_t)seg_len);
		if (got == NULL || off + seg_len > amss->size ||
		    !dma_read_bytes((uint32_t)seg_iova, got, (uint32_t)seg_len) ||
		    memcmp(got, amss->data + off, (size_t)seg_len) != 0) {
			all_ok = false;
		}
		free(got);
		off += (uint32_t)seg_len;
	}
	CHECK(all_ok && amss != NULL && off == amss->size,
	    "BHIe %u segments (%u B) DMA-verified byte-for-byte", nsegs, off - PEACH_SBL_BYTES);
	hw.bhie_segs_verified = nsegs;
	hw.amss_verified = all_ok;
	hw.bhie_txvecstatus = ((uint32_t)MHI_XFER_SUCCESS << 30) | (seq & MHI_SEQ_MASK);
	hw.bhi_execenv = MHI_EE_AMSS;
	hw.mhi_status = ((uint32_t)MHI_STATE_M0 << MHI_STATUS_STATE_SHIFT) | MHI_STATUS_READY;
}

static void
hw_handle_cr_doorbell(uint64_t wp)
{
	if (hw.cr_db_rings == 0u) {
		hw.soc_wake_held_at_first_cmd_start = (hw.soc_wake_reg == 1u);
	}
	hw.cr_db_rings++;
	hw.dev_wake_asserts_at_last_cr_db = hw.dev_wake_asserts;
	if (hw.cr_db_suppress_all) {
		return;
	}
	if (hw.cr_db_drop_count > 0u) {
		hw.cr_db_drop_count--;
		return;
	}
	uint8_t ctx[MHI_CTX_STRIDE];
	CHECK(dma_read_bytes((uint32_t)hw.crcbap, ctx, sizeof(ctx)), "device read CR ctx");
	uint64_t base = le64_get(ctx + 12);
	uint64_t length = le64_get(ctx + 20);
	if (hw.cr_dev_rp < base || hw.cr_dev_rp >= base + length) {
		hw.cr_dev_rp = le64_get(ctx + 28);
	}
	while (hw.cr_dev_rp != wp) {
		uint8_t ce[MHI_ELEM_SIZE];
		CHECK(dma_read_bytes((uint32_t)hw.cr_dev_rp, ce, sizeof(ce)), "device read CR elem");
		uint32_t w1 = le32_get(ce + 12);
		uint32_t cmd = (w1 >> 16) & 0xffu;
		uint32_t ch = (w1 >> 24) & 0xffu;
		CHECK(cmd == MHI_CMD_START_CHAN && (ch == MHI_CHAN_IPCR_OUT || ch == MHI_CHAN_IPCR_IN),
		    "CR CMD_START valid (cmd=%u ch=%u)", cmd, ch);
		hw.cmd_starts_ok++;
		uint64_t done_cmd = hw.cr_dev_rp;
		hw.cr_dev_rp += MHI_ELEM_SIZE;
		if (hw.cr_dev_rp >= base + length) {
			hw.cr_dev_rp = base;
		}
		hw_post_event(0u, done_cmd,
		    (uint32_t)MHI_EV_CODE_SUCCESS << 24,
		    (uint32_t)MHI_EV_TYPE_CMD_COMPLETION << 16);
	}
}

static void
hw_handle_ch20_doorbell(uint64_t wp)
{
	uint8_t ctx[MHI_CTX_STRIDE];
	uint32_t ctx_iova = (uint32_t)(hw.ccabap + (uint64_t)MHI_CHAN_IPCR_OUT * MHI_CTX_STRIDE);
	CHECK(dma_read_bytes(ctx_iova, ctx, sizeof(ctx)), "device read ch20 ctx");
	uint64_t base = le64_get(ctx + 12);
	uint64_t length = le64_get(ctx + 20);
	if (hw.ch20_dev_rp < base || hw.ch20_dev_rp >= base + length) {
		hw.ch20_dev_rp = le64_get(ctx + 28);
	}
	while (hw.ch20_dev_rp != wp) {
		uint8_t tre[MHI_ELEM_SIZE];
		uint8_t pkt[MOCK_PKT_MAX];
		CHECK(dma_read_bytes((uint32_t)hw.ch20_dev_rp, tre, sizeof(tre)), "device read ch20 TRE");
		uint64_t buf_iova = le64_get(tre + 0);
		uint32_t len = le32_get(tre + 8) & 0xffffu;
		CHECK(len <= sizeof(pkt) && dma_read_bytes((uint32_t)buf_iova, pkt, len),
		    "device DMA-read ch20 TX pkt (%u B)", len);

		uint64_t done_tre = hw.ch20_dev_rp;
		hw.ch20_dev_rp += MHI_ELEM_SIZE;
		if (hw.ch20_dev_rp >= base + length) {
			hw.ch20_dev_rp = base;
		}
		hw.ipcr_tx_pkts++;
		hw_post_event(1u, done_tre,
		    ((uint32_t)MHI_EV_CODE_EOT << 24) | (len & 0xffffu),
		    ((uint32_t)MHI_CHAN_IPCR_OUT << 24) | ((uint32_t)MHI_EV_TYPE_TX_EVENT << 16));

		if (sim.use_sim) {
			sim_process_host_qrtr(pkt, len);
			hw_deliver_dl_packets();
		}
	}
}

uint32_t
hakios_test_rd(vm_offset_t address)
{
	/* 1. apps_smmu */
	if (address >= HW_SMMU_BASE && address < HW_SMMU_BASE + 0x200000u) {
		uint32_t off = (uint32_t)(address - HW_SMMU_BASE);
		if (off < 0x1000u) {
			if (off == SMMU_SCR0) return 0u;
			if (off == SMMU_IDR0) return (1u << 30) | 128u;
			if (off == SMMU_IDR1) return (6u << 28) | 81u; /* 4 KiB pages, 128 global pages, 81 CBs */
			if (off == SMMU_IDR2) return (1u << 12) | (1u << 4) | 1u; /* 4K PTFS, 36-bit OAS */
			if (off == SMMU_SGFSR) return hw.sgfsr;
			if (off == PEACH_SMMU_STLBGSTATUS) return 0u;
			if (off >= 0x800u && off < 0xa00u) return hw.smr[(off - 0x800u) / 4u];
			if (off >= 0xc00u && off < 0xe00u) return hw.s2cr[(off - 0xc00u) / 4u];
			return 0u;
		}
		if (off >= 0x1000u && off < 0x2000u) {
			uint32_t goff = off - 0x1000u;
			if (goff < 81u * 4u) return hw.cbar[goff / 4u];
			if (goff >= 0x800u && goff < 0x800u + 81u * 4u) return hw.cba2r[(goff - 0x800u) / 4u];
			return 0u;
		}
		uint32_t page = off / 0x1000u;
		uint32_t coff = off & 0xfffu;
		if (page >= 128u && page < 128u + 81u) {
			uint32_t cb = page - 128u;
			if (cb == PEACH_SMMU_TZ_BANK) {
				hw.smmu_touched_bank79++;
				return 0xffffffffu;
			}
			switch (coff) {
			case SMMU_CB_SCTLR:     return hw.cb[cb].sctlr;
			case SMMU_CB_TCR2:      return hw.cb[cb].tcr2;
			case SMMU_CB_TTBR0:     return hw.cb[cb].ttbr0_lo;
			case SMMU_CB_TTBR0 + 4: return hw.cb[cb].ttbr0_hi;
			case SMMU_CB_TTBR1:     return hw.cb[cb].ttbr1_lo;
			case SMMU_CB_TTBR1 + 4: return hw.cb[cb].ttbr1_hi;
			case SMMU_CB_TCR:       return hw.cb[cb].tcr;
			case SMMU_CB_MAIR0:     return hw.cb[cb].mair0;
			case SMMU_CB_MAIR1:     return hw.cb[cb].mair1;
			case SMMU_CB_FSR:       return hw.cb[cb].fsr;
			case SMMU_CB_FAR:       return hw.cb[cb].far_lo;
			case SMMU_CB_FAR + 4:   return hw.cb[cb].far_hi;
			case SMMU_CB_FSYNR0:    return hw.cb[cb].fsynr0;
			case SMMU_CB_TLBSTATUS: return 0u;
			default:                return 0u;
			}
		}
		return 0u;
	}

	/* 0. Local SoC DBI_PORT_DEBUG0 */
	if (address == HW_DBI_DEBUG0) {
		if (hw.dbi_debug0_recover_after_reads > 0u) {
			hw.dbi_debug0_recover_after_reads--;
			if (hw.dbi_debug0_recover_after_reads == 0u) {
				hw.dbi_debug0 = 0x11u;
			}
		}
		return hw.dbi_debug0;
	}

	/* 2. EP PCI CFG0 */
	if (address >= HW_CFG0_BASE && address < HW_CFG0_BASE + 0x1000u) {
		uint32_t off = (uint32_t)(address - HW_CFG0_BASE);
		if ((hw.dbi_debug0 & 0x3fu) != 0x11u) {
			hw.cfg0_access_while_link_down++;
		}
		hw.cfg0_writes++;
		hw.cfg0_reads++;
		if (off == PEACH_PCI_COMMAND)    return hw.pci_cmd;
		if (off == HW_MSI_CAP)           return hw.msi_head;
		if (off == HW_MSI_CAP + 0x04u)   return hw.msi_addr_lo;
		if (off == HW_MSI_CAP + 0x08u)   return hw.msi_addr_hi;
		if (off == HW_MSI_CAP + 0x0cu)   return hw.msi_data;
		if (off == HW_MSI_CAP + 0x10u)   return hw.msi_mask;
		return 0u;
	}

	/* 3. WCN7861 BAR0 */
	if (address >= HW_BAR0_BASE && address < HW_BAR0_BASE + HW_BAR0_SIZE) {
		uint32_t off = (uint32_t)(address - HW_BAR0_BASE);
		if ((hw.dbi_debug0 & 0x3fu) != 0x11u) {
			hw.bar0_access_while_link_down++;
		}
		hw.bar0_writes++;
		hw.bar0_reads++;
		if (off >= PEACH_WINDOW_START) {
			if ((hw.win_reg & PEACH_WINDOW_ENABLE) == 0u) {
				hw.bad_window_access++;
				return 0xffffffffu;
			}
			uint32_t chip_off = ((hw.win_reg & PEACH_WINDOW_MASK) << PEACH_WINDOW_SHIFT) |
			    (off & PEACH_WINDOW_OFFSET);
			switch (chip_off) {
			case PEACH_CHIP_PARF_LTSSM:      return hw.parf_ltssm;
			case PEACH_CHIP_GCC_HOT_RESET:   return hw.gcc_hot_reset;
			case PEACH_CHIP_PCIE_INT_CLEAR:  return hw.pcie_int_clear;
			case PEACH_CHIP_QFPROM_PWR_CTRL: return hw.qfprom_pwr_ctrl;
			case PEACH_CHIP_Q6_COOKIE:       return hw.q6_cookie;
			case PEACH_CHIP_WLAON_WARM_SW:   return hw.wlaon_warm_sw;
			case PEACH_CHIP_WLAON_RST_CAUSE: {
				uint32_t v = hw.wlaon_rst_cause;
				hw.wlaon_rst_cause = 0u;
				return v;
			}
			case PEACH_CHIP_TCSR_SOC_HW_VER: return 0x40190200u;
			case PCIE_SOC_WAKE_ACK_CHIP_REG:
				hw.soc_wake_ack_polls++;
				if (hw.soc_wake_force_val) {
					return hw.soc_wake_ack_val;
				}
				if (hw.soc_wake_reg == 0u) {
					return 0u;
				}
				if (hw.soc_wake_ack_polls < hw.soc_wake_ack_delay_polls) {
					return 0u;
				}
				return hw.soc_wake_ack_val;
			default:                         return 0u;
			}
		}
		if (off == PCIE_SOC_WAKE_PCIE_LOCAL_REG)    return hw.soc_wake_reg;
		if (off == PEACH_WINDOW_REG) {
			if (hw.win_mismatch_once) {
				hw.win_mismatch_once = false;
				return 0u;
			}
			return hw.win_reg;
		}
		if (off == PEACH_SOC_GLOBAL_RESET)          return hw.soc_global_reset;
		if (off == MHI_REG_VER)                     return 0x01000000u;
		if (off == MHI_REG_CFG)                     return hw.mhi_cfg;
		if (off == MHI_REG_CHDBOFF)                 return HW_CHDBOFF;
		if (off == MHI_REG_ERDBOFF)                 return HW_ERDBOFF;
		if (off == MHI_REG_BHIOFF)                  return HW_BHIOFF;
		if (off == MHI_REG_BHIEOFF)                 return HW_BHIEOFF;
		if (off == MHI_REG_CTRL)                    return hw.mhi_ctrl;
		if (off == MHI_REG_STATUS)                  return hw.mhi_status;
		if (off == HW_BHIOFF + BHI_OFF_EXECENV)     return hw.bhi_execenv;
		if (off == HW_BHIOFF + BHI_OFF_STATUS)      return hw.bhi_status;
		if (off == HW_BHIOFF + BHI_OFF_ERRCODE)     return hw.bhi_errcode;
		if (off == HW_BHIOFF + BHI_OFF_ERRDBG1)     return hw.bhi_errdbg1;
		if (off == HW_BHIOFF + BHI_OFF_ERRDBG2)     return hw.bhi_errdbg2;
		if (off == HW_BHIOFF + BHI_OFF_ERRDBG3)     return hw.bhi_errdbg3;
		if (off == HW_BHIEOFF + BHIE_OFF_TXVECSTATUS)  return hw.bhie_txvecstatus;
		if (off == HW_BHIEOFF + BHIE_OFF_RXVECADDR_LO) return hw.bhie_rxvecaddr_lo;
		if (off == HW_BHIEOFF + BHIE_OFF_RXVECADDR_HI) return hw.bhie_rxvecaddr_hi;
		if (off == HW_BHIEOFF + BHIE_OFF_RXVECSIZE)    return hw.bhie_rxvecsize;
		if (off == HW_BHIEOFF + BHIE_OFF_RXVECDB)      return hw.bhie_rxvecdb;
		if (off == HW_BHIEOFF + BHIE_OFF_RXVECSTATUS)  return hw.bhie_rxvecstatus;
		return 0u;
	}
	return 0xffffffffu;
}

void
hakios_test_wr(vm_offset_t address, uint32_t value)
{
	/* 1. apps_smmu */
	if (address >= HW_SMMU_BASE && address < HW_SMMU_BASE + 0x200000u) {
		uint32_t off = (uint32_t)(address - HW_SMMU_BASE);
		if (off < 0x1000u) {
			if (off == SMMU_SGFSR) { hw.sgfsr_writes++; hw.sgfsr &= ~value; return; }
			if (off == PEACH_SMMU_TLBIALLNSNH) { hw.smmu_global_tlbi_count++; return; }
			if (off >= 0x800u && off < 0xa00u) {
				hw_record_smmu_op(HW_OP_SMR);
				if (!hw.smmu_fail_smr_write) {
					hw.smr[(off - 0x800u) / 4u] = value;
				}
				return;
			}
			if (off >= 0xc00u && off < 0xe00u) {
				hw_record_smmu_op(HW_OP_S2CR);
				hw.s2cr[(off - 0xc00u) / 4u] = value;
				return;
			}
			return;
		}
		if (off >= 0x1000u && off < 0x2000u) {
			uint32_t goff = off - 0x1000u;
			if (goff < 81u * 4u) {
				hw_record_smmu_op(HW_OP_CBAR);
				if (((value >> 16) & 3u) == 0u) {
					hw.smmu_wrote_stage2_cbar = true;
				}
				hw.cbar[goff / 4u] = value;
				return;
			}
			if (goff >= 0x800u && goff < 0x800u + 81u * 4u) {
				hw_record_smmu_op(HW_OP_CBA2R);
				hw.cba2r[(goff - 0x800u) / 4u] = value;
				return;
			}
			return;
		}
		uint32_t page = off / 0x1000u;
		uint32_t coff = off & 0xfffu;
		if (page >= 128u && page < 128u + 81u) {
			uint32_t cb = page - 128u;
			if (cb == PEACH_SMMU_TZ_BANK) {
				hw.smmu_touched_bank79++;
				return;
			}
			switch (coff) {
			case SMMU_CB_SCTLR:
				hw.cb[cb].sctlr = value;
				if (value == 0u) {
					hw_record_smmu_op(HW_OP_SCTLR_OFF);
				}
				break;
			case HW_SMMU_CB_RESUME:
				hw.cb[cb].resume = value;
				hw.cb[cb].resume_writes++;
				break;
			case SMMU_CB_TCR2:     hw.cb[cb].tcr2 = value; break;
			case SMMU_CB_TTBR0:
				hw.cb[cb].ttbr0_lo = value;
				hw_record_smmu_op(HW_OP_TTBR0_LO);
				break;
			case SMMU_CB_TTBR0 + 4:
				hw.cb[cb].ttbr0_hi = value;
				hw_record_smmu_op(HW_OP_TTBR0_HI);
				break;
			case SMMU_CB_TTBR1:    hw.cb[cb].ttbr1_lo = value; break;
			case SMMU_CB_TTBR1 + 4: hw.cb[cb].ttbr1_hi = value; break;
			case SMMU_CB_TCR:      hw.cb[cb].tcr = value; break;
			case SMMU_CB_MAIR0:    hw.cb[cb].mair0 = value; break;
			case SMMU_CB_MAIR1:    hw.cb[cb].mair1 = value; break;
			case SMMU_CB_FSR:
				hw.cb[cb].fsr_last_write = value;
				if (value != SMMU_FSR_ALL) {
					hw.cb[cb].fsr_wrote_non_all = true;
				}
				hw.cb[cb].fsr &= ~value;
				hw_record_smmu_op(HW_OP_FSR);
				break;
			case SMMU_CB_TLBIASID: {
				bool held = hw_smmu_lock_is_held();
				hw.smmu_cb_tlbi_count++;
				hw.cb[cb].tlbi_count++;
				hw.cb[cb].tlbi_last_asid = value;
				hw.cb[cb].tlbi_last_lock_held = held;
				if ((hw.cb[cb].sctlr & 1u) == 0u) {
					hw.cb[cb].tlbi_after_sctlr_off = true;
				}
				hw_record_smmu_op(HW_OP_TLBIASID);
				test_order_push(ORDER_TLBIASID, cb, value, held);
				break;
			}
			case SMMU_CB_TLBSYNC: {
				bool held = hw_smmu_lock_is_held();
				hw.cb[cb].tlbsync_count++;
				hw_record_smmu_op(HW_OP_TLBSYNC);
				test_order_push(ORDER_TLBSYNC, cb, value, held);
				break;
			}
			default: break;
			}
		}
		return;
	}

	/* 2. EP PCI CFG0 */
	if (address >= HW_CFG0_BASE && address < HW_CFG0_BASE + 0x1000u) {
		uint32_t off = (uint32_t)(address - HW_CFG0_BASE);
		if ((hw.dbi_debug0 & 0x3fu) != 0x11u) {
			hw.cfg0_access_while_link_down++;
		}
		hw.cfg0_writes++;
		if (off == PEACH_PCI_COMMAND)    { hw.pci_cmd = value & 0xffffu; return; }
		if (off == HW_MSI_CAP)           { hw.msi_head = (hw.msi_head & 0xffffu) | (value & 0xffff0000u); return; }
		if (off == HW_MSI_CAP + 0x04u)   { hw.msi_addr_lo = value; return; }
		if (off == HW_MSI_CAP + 0x08u)   { hw.msi_addr_hi = value; return; }
		if (off == HW_MSI_CAP + 0x0cu)   { hw.msi_data = value & 0xffffu; return; }
		if (off == HW_MSI_CAP + 0x10u)   { hw.msi_mask = value; return; }
		return;
	}

	/* 3. WCN7861 BAR0 */
	if (address >= HW_BAR0_BASE && address < HW_BAR0_BASE + HW_BAR0_SIZE) {
		uint32_t off = (uint32_t)(address - HW_BAR0_BASE);
		if ((hw.dbi_debug0 & 0x3fu) != 0x11u) {
			hw.bar0_access_while_link_down++;
		}
		hw.bar0_writes++;
		if (off >= PEACH_WINDOW_START) {
			if ((hw.win_reg & PEACH_WINDOW_ENABLE) == 0u) {
				hw.bad_window_access++;
				return;
			}
			uint32_t chip_off = ((hw.win_reg & PEACH_WINDOW_MASK) << PEACH_WINDOW_SHIFT) |
			    (off & PEACH_WINDOW_OFFSET);
			switch (chip_off) {
			case PEACH_CHIP_PARF_LTSSM:      hw.parf_ltssm = value; break;
			case PEACH_CHIP_GCC_HOT_RESET:   hw.gcc_hot_reset = value; break;
			case PEACH_CHIP_PCIE_INT_CLEAR:  hw.pcie_int_clear = value; break;
			case PEACH_CHIP_QFPROM_PWR_CTRL: hw.qfprom_pwr_ctrl = value; break;
			case PEACH_CHIP_WLAON_WARM_SW:   hw.wlaon_warm_sw = value; break;
			default: break;
			}
			return;
		}
		if (off == PCIE_SOC_WAKE_PCIE_LOCAL_REG) {
			hw.soc_wake_reg = value;
			hw.soc_wake_ack_polls = 0u;
			if (value != 0u) {
				hw.soc_wake_writes_1++;
			} else {
				hw.soc_wake_writes_0++;
			}
			return;
		}
		if (off == PEACH_WINDOW_REG) {
			hw.win_reg = value;
			hw.win_writes++;
			return;
		}
		if (off == PEACH_SOC_GLOBAL_RESET) {
			if ((value & PEACH_SOC_GLOBAL_RESET_BIT) != 0u &&
			    (hw.soc_global_reset & PEACH_SOC_GLOBAL_RESET_BIT) == 0u) {
				/* Real WCN7861 clears BAR0 0x3278 window register on SOC_GLOBAL_RESET! */
				hw.win_reg = 0u;
				hw.soc_reset_pulses++;
				hw.bhi_execenv = MHI_EE_PBL;
				hw.mhi_status = 0u;
			} else if ((value & PEACH_SOC_GLOBAL_RESET_BIT) == 0u &&
			    (hw.soc_global_reset & PEACH_SOC_GLOBAL_RESET_BIT) != 0u &&
			    hw.drop_link_on_soc_reset) {
				hw.dbi_debug0 = 0x00u; /* simulate link drop right after SOC_GLOBAL_RESET deassert */
			}
			hw.soc_global_reset = value;
			return;
		}
		if (off == MHI_REG_CFG)          { hw.mhi_cfg = value; return; }
		if (off == MHI_REG_CCABAP_LO)    { hw.ccabap = (hw.ccabap & ~0xffffffffULL) | value; return; }
		if (off == MHI_REG_CCABAP_LO + 4){ hw.ccabap = (hw.ccabap & 0xffffffffULL) | ((uint64_t)value << 32); return; }
		if (off == MHI_REG_ECABAP_LO)    { hw.ecabap = (hw.ecabap & ~0xffffffffULL) | value; return; }
		if (off == MHI_REG_ECABAP_LO + 4){ hw.ecabap = (hw.ecabap & 0xffffffffULL) | ((uint64_t)value << 32); return; }
		if (off == MHI_REG_CRCBAP_LO)    { hw.crcbap = (hw.crcbap & ~0xffffffffULL) | value; return; }
		if (off == MHI_REG_CRCBAP_LO + 4){ hw.crcbap = (hw.crcbap & 0xffffffffULL) | ((uint64_t)value << 32); return; }
		if (off == MHI_REG_CTRL) {
			hw.mhi_ctrl = value & ~MHI_CTRL_RESET; /* RESET self-clears */
			if ((value & MHI_CTRL_RESET) != 0u) {
				hw.mhi_status = 0u;
				if (hw.drop_link_on_mhi_reset) {
					hw.dbi_debug0 = 0x00u;
				}
			} else if (((value >> MHI_CTRL_STATE_SHIFT) & 0xffu) == MHI_STATE_M0 &&
			    (hw.mhi_status & MHI_STATUS_READY) != 0u) {
				hw.bhi_execenv = MHI_EE_SBL;
			}
			return;
		}
		if (off == HW_BHIOFF + BHI_OFF_IMGADDR_LO)  { hw.bhi_imgaddr_lo = value; return; }
		if (off == HW_BHIOFF + BHI_OFF_IMGADDR_HI)  { hw.bhi_imgaddr_hi = value; return; }
		if (off == HW_BHIOFF + BHI_OFF_IMGSIZE)     { hw.bhi_imgsize = value; return; }
		if (off == HW_BHIOFF + BHI_OFF_INTVEC)      { hw.bhi_intvec = value; return; }
		if (off == HW_BHIOFF + BHI_OFF_STATUS)      { hw.bhi_status = value; return; }
		if (off == HW_BHIOFF + BHI_OFF_IMGTXDB) {
			if (hw.drop_link_on_bhi_db) {
				hw.dbi_debug0 = 0x00u;
				return;
			}
			hw_handle_bhi_doorbell(value);
			return;
		}

		if (off == HW_BHIEOFF + BHIE_OFF_TXVECADDR_LO) { hw.bhie_txvecaddr_lo = value; return; }
		if (off == HW_BHIEOFF + BHIE_OFF_TXVECADDR_HI) { hw.bhie_txvecaddr_hi = value; return; }
		if (off == HW_BHIEOFF + BHIE_OFF_TXVECSIZE)    { hw.bhie_txvecsize = value; return; }
		if (off == HW_BHIEOFF + BHIE_OFF_TXVECSTATUS)  { hw.bhie_txvecstatus = value; return; }
		if (off == HW_BHIEOFF + BHIE_OFF_TXVECDB) {
			hw.bhie_txvecdb = value;
			if (value != 0u) {
				hw_handle_bhie_doorbell(value);
			}
			return;
		}
		if (off >= HW_BHIEOFF + BHIE_OFF_RXVECADDR_LO &&
		    off <= HW_BHIEOFF + BHIE_OFF_RXVECSTATUS) {
			if (value == 0u) {
				hw.bhie_rxvec_clears++;
			}
			if (off == HW_BHIEOFF + BHIE_OFF_RXVECADDR_LO) { hw.bhie_rxvecaddr_lo = value; return; }
			if (off == HW_BHIEOFF + BHIE_OFF_RXVECADDR_HI) { hw.bhie_rxvecaddr_hi = value; return; }
			if (off == HW_BHIEOFF + BHIE_OFF_RXVECSIZE)    { hw.bhie_rxvecsize = value; return; }
			if (off == HW_BHIEOFF + BHIE_OFF_RXVECSTATUS)  { hw.bhie_rxvecstatus = value; return; }
			if (off == HW_BHIEOFF + BHIE_OFF_RXVECDB) {
				hw.bhie_rxvecdb = value;
				if ((value & MHI_SEQ_MASK) != 0u) {
					hw.bhie_rxvec_arms++;
				}
				return;
			}
			return;
		}

		/* Doorbells: HIGH word latched, LOW word triggers */
		if (off == MHI_REG_CRDB_LO + 4u) { hw.db_hi_latch = value; return; }
		if (off == MHI_REG_CRDB_LO) {
			uint64_t wp = ((uint64_t)hw.db_hi_latch << 32) | value;
			hw_handle_cr_doorbell(wp);
			return;
		}
		if (off == HW_CHDBOFF + 8u * MHI_CHAN_DEV_WAKE + 4u) { hw.db_hi_latch = value; return; }
		if (off == HW_CHDBOFF + 8u * MHI_CHAN_DEV_WAKE) {
			hw.dev_wake = (value != 0u);
			if (hw.dev_wake) {
				hw.dev_wake_asserts++;
			} else {
				hw.dev_wake_deasserts++;
			}
			return;
		}
		if (off == HW_CHDBOFF + 8u * MHI_CHAN_IPCR_OUT + 4u) { hw.db_hi_latch = value; return; }
		if (off == HW_CHDBOFF + 8u * MHI_CHAN_IPCR_OUT) {
			uint64_t wp = ((uint64_t)hw.db_hi_latch << 32) | value;
			hw_handle_ch20_doorbell(wp);
			return;
		}
		if (off == HW_CHDBOFF + 8u * MHI_CHAN_IPCR_IN + 4u) { hw.db_hi_latch = value; return; }
		if (off == HW_CHDBOFF + 8u * MHI_CHAN_IPCR_IN) {
			hw.ch21_host_wp = ((uint64_t)hw.db_hi_latch << 32) | value;
			hw_deliver_dl_packets();
			return;
		}
	}
}

/* ---- scenario 1: QMI TLV codec round-trip & malformed bounds safety ------------------------------- */

static void
test_qmi_tlv_roundtrip(void)
{
	uint8_t buf[128];
	struct peach_qmi_writer w;
	struct peach_qmi_msg m;
	const uint8_t raw[5] = { 0x11, 0x22, 0x33, 0x44, 0x55 };

	peach_qmi_w_begin(&w, buf, sizeof(buf), PEACH_QMI_FLAG_REQ, 0x1234u, 0x0034u);
	peach_qmi_w_u8(&w, 0x10u, 0x5au);
	peach_qmi_w_u32(&w, 0x11u, 0xdeadbeefu);
	peach_qmi_w_u64(&w, 0x12u, 0x0123456789abcdefULL);
	peach_qmi_w_str(&w, 0x13u, "WIN", 16u);
	peach_qmi_w_bytes_u16(&w, 0x14u, raw, sizeof(raw));
	uint32_t len = peach_qmi_w_end(&w);
	CHECK(len > PEACH_QMI_HDR_LEN && len == w.len, "encoded length valid (%u)", len);
	CHECK(buf[0] == PEACH_QMI_FLAG_REQ && peach_rd_le16(buf + 1) == 0x1234u &&
	    peach_rd_le16(buf + 3) == 0x0034u && peach_rd_le16(buf + 5) == len - PEACH_QMI_HDR_LEN,
	    "7-byte QMI header exact");

	CHECK(peach_qmi_parse(buf, len, &m), "qmi_parse ok");
	CHECK(m.flags == PEACH_QMI_FLAG_REQ && m.txn_id == 0x1234u && m.msg_id == 0x0034u, "header decoded");

	uint8_t u8 = 0u;
	uint32_t u32 = 0u, sz = 0u;
	uint64_t u64 = 0u;
	CHECK(peach_qmi_read_u8(&m, 0x10u, &u8) && u8 == 0x5au, "u8 round-trip");
	CHECK(peach_qmi_read_u32(&m, 0x11u, &u32) && u32 == 0xdeadbeefu, "u32 round-trip");
	CHECK(peach_qmi_read_u64(&m, 0x12u, &u64) && u64 == 0x0123456789abcdefULL, "u64 round-trip");
	const uint8_t *sp = peach_qmi_find_tlv(&m, 0x13u, &sz);
	CHECK(sp != NULL && sz == 3u && memcmp(sp, "WIN", 3u) == 0, "string TLV has no count/NUL");

	CHECK(!peach_qmi_read_u32(&m, 0x10u, &u32), "u32 on 1-byte TLV rejected");
	CHECK(!peach_qmi_read_u8(&m, 0x7fu, &u8), "absent tag rejected");

	struct peach_qmi_cursor c;
	peach_qmi_cursor_init(&c, &m, 0x14u);
	CHECK(!c.bad && peach_qmi_cursor_take(&c, 2u) == 5u, "counted bytes length=5");
	for (uint32_t i = 0u; i < 5u; i++) {
		CHECK(peach_qmi_cursor_take(&c, 1u) == raw[i], "byte[%u] matches", i);
	}
	CHECK(!c.bad, "cursor ok at exact end");
	(void)peach_qmi_cursor_take(&c, 1u);
	CHECK(c.bad, "cursor past end sets bad=true");

	uint8_t rbuf[32];
	struct peach_qmi_writer rw;
	peach_qmi_w_begin(&rw, rbuf, sizeof(rbuf), PEACH_QMI_FLAG_RESP, 9u, 0x0024u);
	sim_put_result(&rw, 1u, 0x0053u);
	uint32_t rlen = peach_qmi_w_end(&rw);
	struct peach_qmi_msg rm;
	uint16_t res = 0u, err = 0u;
	CHECK(peach_qmi_parse(rbuf, rlen, &rm), "result response parses");
	CHECK(peach_qmi_read_result(&rm, &res, &err) && res == 1u && err == 0x53u, "result=1 err=0x53");

	uint8_t tiny[12];
	peach_qmi_w_begin(&w, tiny, sizeof(tiny), PEACH_QMI_FLAG_REQ, 1u, 2u);
	peach_qmi_w_u64(&w, 0x10u, 0u);
	CHECK(w.overflow && peach_qmi_w_end(&w) == 0u, "overflow refuses whole message");

	peach_qmi_w_begin(&w, buf, sizeof(buf), PEACH_QMI_FLAG_REQ, 1u, 2u);
	peach_qmi_w_tlv_begin(&w, 0x10u);
	CHECK(peach_qmi_w_end(&w) == 0u, "unclosed TLV refused");

	peach_qmi_w_begin(&w, tiny, 4u, PEACH_QMI_FLAG_REQ, 1u, 2u);
	CHECK(w.overflow && peach_qmi_w_end(&w) == 0u, "buffer < 7 bytes refused");

	uint8_t lying_len[16] = { PEACH_QMI_FLAG_RESP, 1, 0, 0x24, 0, 0xff, 0x00 };
	CHECK(!peach_qmi_parse(lying_len, sizeof(lying_len), &rm), "tlv_len > pkt_len rejected");

	uint8_t trunc_tlv[12] = { PEACH_QMI_FLAG_RESP, 1, 0, 0x24, 0, 5, 0, 0x02, 0x04, 0x00, 0x00, 0x00 };
	CHECK(!peach_qmi_parse(trunc_tlv, sizeof(trunc_tlv), &rm), "truncated TLV payload rejected");

	uint8_t trailing_junk[9] = { PEACH_QMI_FLAG_RESP, 1, 0, 0x24, 0, 2, 0, 0x02, 0x00 };
	CHECK(!peach_qmi_parse(trailing_junk, sizeof(trailing_junk), &rm), "trailing 2-byte stub rejected");
}

/* ---- scenario 2: QRTR HELLO + NEW_SERVER + Peach P21 RESUME_TX ------------------------------------ */

static void
test_qrtr_hello_and_p21_resume_tx(void)
{
	memset(&peach_wlfw, 0, sizeof(peach_wlfw));
	peach_wlfw.remote_node = PEACH_QRTR_NODE_BCAST;
	sim.use_sim = false;

	CHECK(wlfw_qrtr_send_hello(), "HELLO sent");
	CHECK(sim.tx_cap_count == 1u && sim.tx_cap[0].len == 52u, "HELLO is 52 bytes");
	const uint8_t *h = sim.tx_cap[0].data;
	CHECK(peach_rd_le32(h + 0u) == 1u && peach_rd_le32(h + 4u) == QRTR_HELLO, "HELLO ver=1 type=2");
	CHECK(peach_rd_le32(h + 8u) == 1u && peach_rd_le32(h + 12u) == PEACH_QRTR_CTRL_PORT, "HELLO src=1:0xfffffffe");
	CHECK(peach_rd_le32(h + 20u) == 20u && peach_rd_le32(h + 24u) == 0xffffffffu &&
	    peach_rd_le32(h + 28u) == PEACH_QRTR_CTRL_PORT, "HELLO dst=0xffffffff:0xfffffffe");
	CHECK(peach_rd_le32(h + 32u) == QRTR_HELLO, "HELLO ctrl cmd=2");

	sim_send_qrtr_ctrl(QRTR_HELLO, 0u, 0u, 0u, 0u);
	sim_send_qrtr_ctrl(QRTR_NEW_SERVER, 0x45u, 0x0101u, 7u, 1u);
	CHECK(wlfw_poll_until(false, 0u, 0u, &peach_wlfw.wlfw_exact, 500u, NULL), "discovered WLFW");
	CHECK(peach_wlfw.wlfw_found && peach_wlfw.wlfw_node == 7u && peach_wlfw.wlfw_port == 1u &&
	    peach_wlfw.remote_node == 7u, "recorded WLFW 7:1");

	uint8_t data_pkt[PEACH_QRTR_HDR_LEN + 8u];
	memset(data_pkt, 0, sizeof(data_pkt));
	peach_wr_le32(data_pkt + 0u,  1u);
	peach_wr_le32(data_pkt + 4u,  QRTR_DATA);
	peach_wr_le32(data_pkt + 8u,  7u);
	peach_wr_le32(data_pkt + 12u, 1u);
	peach_wr_le32(data_pkt + 16u, 1u); /* confirm_rx = 1 */
	peach_wr_le32(data_pkt + 20u, 7u);
	peach_wr_le32(data_pkt + 24u, 1u);
	peach_wr_le32(data_pkt + 28u, PEACH_QRTR_CLIENT_PORT);
	data_pkt[32] = PEACH_QMI_FLAG_IND;
	peach_wr_le16(data_pkt + 35u, WLFW_FW_MEM_READY_IND);
	sim_rx_push(data_pkt, sizeof(data_pkt));

	sim.tx_cap_count = 0u;
	CHECK(wlfw_poll_until(false, 0u, 0u, &peach_wlfw.got_mem_ready_ind, 500u, NULL), "received DATA + IND");
	CHECK(peach_wlfw.rx_confirms == 1u && peach_wlfw.resumes_sent == 1u && !peach_wlfw.resume_owed,
	    "confirm_rx triggered 1 RESUME_TX");
	CHECK(sim.tx_cap_count == 1u && sim.tx_cap[0].len == 52u, "captured 52-byte RESUME_TX");
	const uint8_t *r = sim.tx_cap[0].data;
	CHECK(peach_rd_le32(r + 0u) == 1u && peach_rd_le32(r + 4u) == QRTR_RESUME_TX, "RESUME_TX type=7");
	CHECK(peach_rd_le32(r + 8u) == 1u && peach_rd_le32(r + 12u) == PEACH_QRTR_CLIENT_PORT,
	    "P21 src = 1:0x4001 (our client port, NOT 0xfffffffe!)");
	CHECK(peach_rd_le32(r + 20u) == 20u && peach_rd_le32(r + 24u) == 7u && peach_rd_le32(r + 28u) == 1u,
	    "P21 dst = sender 7:1");
	CHECK(peach_rd_le32(r + 32u) == QRTR_RESUME_TX &&
	    peach_rd_le32(r + 36u) == 1u && peach_rd_le32(r + 40u) == PEACH_QRTR_CLIENT_PORT,
	    "P21 payload = {RESUME_TX(7), local_node(1), our_port(0x4001)}");

	sim.tx_cap_count = 0u;
	sim.refuse_sends_left = 1u;
	peach_wlfw.got_fw_ready_ind = false;
	peach_wr_le16(data_pkt + 35u, WLFW_FW_READY_IND);
	sim_rx_push(data_pkt, sizeof(data_pkt));
	CHECK(wlfw_poll_until(false, 0u, 0u, &peach_wlfw.got_fw_ready_ind, 500u, NULL), "IND received despite TX refuse");
	CHECK(peach_wlfw.resume_owed && sim.tx_cap_count == 0u, "RESUME_TX marked owed");
	wlfw_qrtr_flush_resume();
	CHECK(!peach_wlfw.resume_owed && sim.tx_cap_count == 1u && peach_wlfw.resumes_sent == 2u,
	    "owed RESUME_TX retried and cleared");

	sim.tx_cap_count = 0u;
	peach_wlfw.got_fw_init_done_ind = false;
	uint8_t v2[16u + 7u];
	memset(v2, 0, sizeof(v2));
	v2[0] = 3u;
	v2[1] = QRTR_DATA;
	v2[2] = 1u;
	peach_wr_le32(v2 + 4u, 7u);
	peach_wr_le16(v2 + 8u, 7u);
	peach_wr_le16(v2 + 10u, 1u);
	peach_wr_le16(v2 + 12u, 1u);
	peach_wr_le16(v2 + 14u, PEACH_QRTR_CLIENT_PORT);
	v2[16] = PEACH_QMI_FLAG_IND;
	peach_wr_le16(v2 + 19u, WLFW_FW_INIT_DONE_IND);
	sim_rx_push(v2, sizeof(v2));
	CHECK(wlfw_poll_until(false, 0u, 0u, &peach_wlfw.got_fw_init_done_ind, 500u, NULL), "v2 IND parsed");
	CHECK(sim.tx_cap_count == 1u && peach_wlfw.resumes_sent == 3u, "v2 confirm_rx sent RESUME_TX");

	sim_send_qrtr_ctrl(QRTR_DEL_SERVER, 0x45u, 0x0101u, 7u, 1u);
	(void)wlfw_poll_until(false, 0u, 0u, NULL, 50u, NULL);
	CHECK(!peach_wlfw.wlfw_found, "DEL_SERVER cleared wlfw_found");
}

/* ---- scenario 3..9: mocked WLFW state machine, OOO, split retry, fault/timeout paths -------------- */

static void
install_default_peach_blobs(bool bdwlan_elf)
{
	mock_blob_add("regdb.bin",                24278u,  false, 0x11u);
	mock_blob_add("bdwlan.elf",              125328u, bdwlan_elf, 0x22u);
	mock_blob_add("phy_ucode20.elf",         290816u,  true,  0x33u);
	mock_blob_add("aux_ucode20.elf",          61440u,  true,  0x44u);
	mock_blob_add("qdss_trace_config_v2.cfg",  6245u,  false, 0x55u);
}

static void
verify_happy_wlfw_assertions(void)
{
	static const uint16_t expected_seq[] = {
		WLFW_PHY_CAP_REQ, WLFW_IND_REGISTER_REQ, WLFW_HOST_CAP_REQ, WLFW_RESPOND_MEM_REQ,
		WLFW_CAP_REQ, WLFW_BDF_DOWNLOAD_REQ, WLFW_M3_INFO_REQ, WLFW_AUX_UC_INFO_REQ,
		WLFW_QDSS_DOWNLOAD_REQ, WLFW_WLAN_INI_REQ, WLFW_WLAN_CFG_REQ, WLFW_WLAN_MODE_REQ,
	};
	CHECK(sim.seq_count == sizeof(expected_seq) / sizeof(expected_seq[0]),
	    "exact 12-stage QMI sequence (got %u)", sim.seq_count);
	for (uint32_t i = 0u; i < sim.seq_count && i < sizeof(expected_seq) / sizeof(expected_seq[0]); i++) {
		CHECK(sim.seq[i] == expected_seq[i], "stage[%u] = 0x%04x (expected 0x%04x)",
		    i, sim.seq[i], expected_seq[i]);
	}
	CHECK(sim.p21_resumes_valid >= 5u && sim.p21_resumes_bad == 0u,
	    "P21 RESUME_TX valid=%u bad=%u", sim.p21_resumes_valid, sim.p21_resumes_bad);
	CHECK(sim.mem_req_rounds == 1u && sim.respond_region_count == 6u, "6 memory regions answered");
	CHECK(sim.regdb_before_bdwlan, "regdb.bin downloaded BEFORE bdwlan.elf");
	CHECK(sim.regdb_segs == 4u && sim.bdwlan_segs == 21u && sim.bdwlan_bdf_type == WLFW_BDF_TYPE_ELF,
	    "regdb=%u segs, bdwlan=%u segs (type=%u)", sim.regdb_segs, sim.bdwlan_segs, sim.bdwlan_bdf_type);

	const struct mock_blob *b_reg = mock_blob_find("regdb.bin");
	const struct mock_blob *b_bdf = mock_blob_find("bdwlan.elf");
	const struct mock_blob *b_m3  = mock_blob_find("phy_ucode20.elf");
	const struct mock_blob *b_aux = mock_blob_find("aux_ucode20.elf");
	const struct mock_blob *b_qds = mock_blob_find("qdss_trace_config_v2.cfg");
	CHECK(sim.regdb_rx_len == b_reg->size && memcmp(sim.regdb_rx, b_reg->data, b_reg->size) == 0,
	    "regdb.bin byte-for-byte match");
	CHECK(sim.bdwlan_rx_len == b_bdf->size && memcmp(sim.bdwlan_rx, b_bdf->data, b_bdf->size) == 0,
	    "bdwlan.elf byte-for-byte match");
	CHECK(sim.qdss_segs == 2u && sim.qdss_rx_len == b_qds->size &&
	    memcmp(sim.qdss_rx, b_qds->data, b_qds->size) == 0, "qdss byte-for-byte match");

	CHECK(sim.m3_size == b_m3->size && (sim.m3_iova & (512u * 1024u - 1u)) == 0u,
	    "M3 iova=0x%llx 512 KiB aligned", (unsigned long long)sim.m3_iova);
	CHECK(verify_dma_blob((uint32_t)sim.m3_iova, b_m3->data, b_m3->size), "M3 DMA contents verified");
	CHECK(sim.aux_size == b_aux->size && (sim.aux_iova & (64u * 1024u - 1u)) == 0u,
	    "AUX iova=0x%llx 64 KiB aligned", (unsigned long long)sim.aux_iova);
	CHECK(verify_dma_blob((uint32_t)sim.aux_iova, b_aux->data, b_aux->size), "AUX DMA contents verified");

	CHECK(sim.saw_ini && sim.saw_cfg && sim.cfg_pipes == 9u && sim.cfg_svcs == 14u && sim.saw_mode_mission,
	    "INI + CFG(9/14) + MODE=0 verified");
	CHECK(logged("MAC 02:78:61:11:0e:42"), "MAC address logged");
	CHECK(logged("pcie: WCN7861 WLFW MISSION MODE UP (FW_READY + INI + CFG + MODE=0)"),
	    "MISSION MODE PASS banner logged");
}

static void
test_wlfw_full_happy_path(void)
{
	struct hakios_pcie_ep ep;

	memset(&ep, 0, sizeof(ep));
	ep.qdss = true;
	sim.use_sim = true;
	sim.enable_p21_flow_ctrl = true;
	install_default_peach_blobs(true);

	CHECK(peach_wlfw_start(&ep), "peach_wlfw_start succeeded\n%s", log_text);
	verify_happy_wlfw_assertions();
	CHECK(!sim.saw_mode_off, "MODE=4 not sent before stop");
	peach_wlfw_stop();
	CHECK(sim.saw_mode_off, "peach_wlfw_stop() sent WLAN_MODE_REQ(mode=4 OFF)");
	CHECK(!peach_wlfw.in_mission && !peach_wlfw.wlfw_found, "state cleared after stop");
}

static void
test_wlfw_ooo_and_optional(void)
{
	struct hakios_pcie_ep ep;

	memset(&ep, 0, sizeof(ep));
	ep.qdss = true;
	sim.use_sim = true;
	sim.refuse_phy_cap = true;
	sim.refuse_qdss = true;
	sim.omit_board_id = true;
	sim.early_indications = true;
	install_default_peach_blobs(false);

	CHECK(peach_wlfw_start(&ep), "succeeded with early INDs, refused PHY_CAP & QDSS\n%s", log_text);
	CHECK(peach_wlfw.board_id == WLFW_BOARD_ID_DEFAULT, "missing board_id defaulted to 0xff");
	CHECK(sim.bdwlan_bdf_type == WLFW_BDF_TYPE_BIN, "non-ELF bdwlan auto-detected as BIN (0)");
	CHECK(sim.saw_mode_mission, "reached MISSION mode");
	peach_wlfw_stop();
	CHECK(sim.saw_mode_off, "clean stop sent MODE=4");
}

static void
test_wlfw_delayed_mem_split(void)
{
	struct hakios_pcie_ep ep;

	memset(&ep, 0, sizeof(ep));
	sim.use_sim = true;
	sim.delayed_mem_split = true;
	mock_dma_max_single = 2u * 1024u * 1024u;
	install_default_peach_blobs(true);

	CHECK(peach_wlfw_start(&ep), "delayed split-chunk memory retry succeeded\n%s", log_text);
	CHECK(sim.mem_req_rounds == 2u && sim.respond_empty_count == 1u && sim.respond_region_count == 2u,
	    "rounds=%u empty=%u final_regions=%u",
	    sim.mem_req_rounds, sim.respond_empty_count, sim.respond_region_count);
	peach_wlfw_stop();
}

static void
test_wlfw_fault_missing_blob(void)
{
	static const char *const required[] = {
		"regdb.bin", "bdwlan.elf", "phy_ucode20.elf", "aux_ucode20.elf"
	};
	struct hakios_pcie_ep ep;
	memset(&ep, 0, sizeof(ep));

	for (uint32_t i = 0u; i < sizeof(required) / sizeof(required[0]); i++) {
		sim_reset();
		mock_dma_reset();
		mock_blobs_reset();
		sim.use_sim = true;
		install_default_peach_blobs(true);
		mock_blob_remove(required[i]);
		CHECK(!peach_wlfw_start(&ep), "missing %s must fail cleanly", required[i]);
		CHECK(!sim.saw_mode_mission, "never reached mission without %s", required[i]);
	}
}

static void
test_wlfw_fault_qmi_error(void)
{
	struct hakios_pcie_ep ep;
	memset(&ep, 0, sizeof(ep));
	sim.use_sim = true;
	sim.fail_qmi_msg_id = WLFW_HOST_CAP_REQ;
	install_default_peach_blobs(true);

	CHECK(!peach_wlfw_start(&ep), "QMI error on HOST_CAP_REQ fails");
	CHECK(logged("HOST_CAP_REQ failed (result=1 err=0x53)"), "QMI error code logged");
}

static void
test_wlfw_fault_fw_ready_timeout(void)
{
	struct hakios_pcie_ep ep;
	memset(&ep, 0, sizeof(ep));
	sim.use_sim = true;
	sim.suppress_fw_ready = true;
	install_default_peach_blobs(true);

	CHECK(!peach_wlfw_start(&ep), "missing FW_READY_IND times out cleanly");
	CHECK(logged("FW_READY_IND (0x0038) timeout"), "FW_READY timeout logged");
	CHECK(!sim.saw_ini && !sim.saw_mode_mission, "stopped before INI/MODE");
}

static void
test_wlfw_fault_mhi_dead(void)
{
	struct hakios_pcie_ep ep;
	memset(&ep, 0, sizeof(ep));
	sim.use_sim = true;
	sim.fail_alive_after_recvs = 5u;
	install_default_peach_blobs(true);

	CHECK(!peach_wlfw_start(&ep), "MHI link dead aborts handshake");
	CHECK(!sim.saw_mode_mission, "aborted before mission mode");
}

/* ---- scenario 10: REAL peach_mhi.c SMMU bank-79 skip, collision check, scattered 4 KiB PTEs ------- */

static void
test_mhi_smmu_bank79_and_ptes(void)
{
	struct hakios_pcie_ep ep = hw_make_ep(false);
	use_real_mhi = true;

	/* 1. Direct unit check of peach_smmu_pick_free_cb() */
	bool used[81];
	memset(used, 1, sizeof(used));
	used[79] = false;
	used[80] = false;
	CHECK(peach_smmu_pick_free_cb(used, 81u) == 80u, "pick_free_cb skips bank 79 -> picks 80");
	used[80] = true;
	CHECK(peach_smmu_pick_free_cb(used, 81u) == ~0u, "pick_free_cb returns ~0u when only 79 free");

	/* 2. SMR collision check: existing SMR[3] matching SID 0x1401 must be refused */
	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;
	hw.smr[3] = (1u << 31) | 0x1401u;
	CHECK(!peach_smmu_init(&ep), "SMMU refuses duplicate SID 0x1401");
	real_peach_mhi_free_dma();
	CHECK(hw.unaligned_unmap_count == 0u, "zero unaligned ml_io_unmap calls on SMR collision (got %u)",
	    hw.unaligned_unmap_count);

	/* 3. Only bank 79 free (CB[0..78] & CB[80] active) -> must refuse without touching bank 79! */
	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;
	for (uint32_t cb = 0u; cb < 81u; cb++) {
		if (cb != 79u) {
			hw.cb[cb].sctlr = 1u;
		}
	}
	CHECK(!peach_smmu_init(&ep), "SMMU refuses when only bank 79 is free");
	CHECK(hw.smmu_touched_bank79 == 0u, "bank 79 NEVER touched (count=%u)", hw.smmu_touched_bank79);
	real_peach_mhi_free_dma();
	CHECK(hw.unaligned_unmap_count == 0u, "zero unaligned ml_io_unmap calls on no-CB failure (got %u)",
	    hw.unaligned_unmap_count);

	/* 4. CB[0..78] active, CB[79] & CB[80] inactive -> skips 79, programs CB 80 + scattered PTEs */
	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;
	hw.smr[0] = (1u << 31) | 0x0500u; /* occupied SMR[0] */
	hw.s2cr[0] = 5u;
	for (uint32_t cb = 0u; cb < 79u; cb++) {
		hw.cb[cb].sctlr = 1u;
	}
	CHECK(peach_smmu_init(&ep), "SMMU init succeeded on CB 80");
	CHECK(hw.smmu_touched_bank79 == 0u, "bank 79 NEVER touched");
	CHECK(g_peach.smmu_smr_idx == 1u && g_peach.smmu_cb == 80u,
	    "chose SMR[1] and CB 80 (got SMR[%u] CB %u)", g_peach.smmu_smr_idx, g_peach.smmu_cb);
	CHECK(hw.smr[1] == ((1u << 31) | 0x1401u) && hw.s2cr[1] == 80u, "SMR/S2CR bound to SID 0x1401 -> CB 80");
	CHECK(hw.cba2r[80] == SMMU_CBA2R_64_BIT && hw.cbar[80] == SMMU_CBAR_STAGE_1, "CBA2R/CBAR Stage-1 64-bit");
	CHECK(hw.cb[80].sctlr == PEACH_SMMU_SCTLR_ON, "CB[80] SCTLR enabled");
	CHECK(hw.cb[80].fsr_last_write == SMMU_FSR_ALL && !hw.cb[80].fsr_wrote_non_all,
	    "peach_smmu_init wrote SMMU_FSR_ALL (%#x), never 0xffffffff (got %#x)",
	    SMMU_FSR_ALL, hw.cb[80].fsr_last_write);
	CHECK((PEACH_SMMU_SCTLR_ON & (1u << 7)) == 0u, "PEACH_SMMU_SCTLR_ON has CFCFG (bit 7) == 0");
	CHECK((PEACH_SMMU_SCTLR_ON & (1u << 5)) != 0u && (PEACH_SMMU_SCTLR_ON & (1u << 8)) != 0u,
	    "PEACH_SMMU_SCTLR_ON has CFRE (bit 5) == 1 and HUPCF (bit 8) == 1");
	CHECK(PEACH_PT_ALLOC_BYTES == 16384u && PEACH_PT_ALLOC_BYTES == PAGE_SIZE,
	    "PEACH_PT_ALLOC_BYTES matches 16 KiB kernel page size (%u)", PEACH_PT_ALLOC_BYTES);
	CHECK(hw.smmu_global_tlbi_count == 0u,
	    "peach_smmu_init NEVER blasts global TLBIALLNSNH (got %u)", hw.smmu_global_tlbi_count);

	/* Allocate scattered buffers and verify every 4 KiB page via peach_smmu_translate() */
	uint32_t iova1 = 0u, iova2 = 0u, iova3 = 0u;
	void *va1 = NULL, *va2 = NULL, *va3 = NULL;
	CHECK(real_peach_mhi_dma_alloc(4096u, 4096u, &iova1, &va1), "alloc 4 KiB");
	CHECK(real_peach_mhi_dma_alloc(61440u, 65536u, &iova2, &va2), "alloc 60 KiB");
	CHECK(real_peach_mhi_dma_alloc(290816u, 524288u, &iova3, &va3), "alloc 284 KiB");
	CHECK((iova1 & 0xfffu) == 0u && (iova2 & 0xffffu) == 0u && (iova3 & 0x7ffffu) == 0u,
	    "power-of-two IOVA alignment: 0x%x / 0x%x / 0x%x", iova1, iova2, iova3);

	for (uint32_t off = 0u; off < 290816u; off += 4096u) {
		uint64_t expected_pa = kvtophys((vm_offset_t)((uint8_t *)va3 + off));
		uint64_t walked_pa = peach_smmu_translate(iova3 + off);
		CHECK(walked_pa == expected_pa && walked_pa >= PHYS_PA_BASE && (walked_pa >> 36) == 0ULL,
		    "page off=%u: walked 0x%llx == kvtophys 0x%llx",
		    off, (unsigned long long)walked_pa, (unsigned long long)expected_pa);
	}
	CHECK(peach_smmu_translate(0x27ffe000u) == 0ULL, "unmapped IOVA returns 0");

	/* Lock-free quiesce (twice for idempotency) + free_dma: verify TTBR0 zeroed, CB-local TLBI & read-only SGFSR */
	hw.sgfsr = 0x80000002u;
	uint32_t cb80_tlbi_before = hw.cb[80].tlbi_count;
	real_peach_mhi_quiesce_nolock();
	real_peach_mhi_quiesce_nolock();
	CHECK(!g_peach.smmu_active && hw.smr[1] == 0u && hw.cb[80].sctlr == 0u, "quiesce disconnected SMMU");
	CHECK(hw.smmu_global_tlbi_count == 0u && hw.cb[80].tlbi_count == cb80_tlbi_before + 1u &&
	    hw.cb[80].tlbi_last_asid == 80u,
	    "quiesce used CB-local TLBI only (global=%u cb80_tlbi=%u->%u asid=%u)",
	    hw.smmu_global_tlbi_count, cb80_tlbi_before, hw.cb[80].tlbi_count, hw.cb[80].tlbi_last_asid);
	CHECK(hw.cb[80].resume_writes == 0u, "quiesce NEVER writes CB_RESUME (+0x008)");
	CHECK(hw.cb[80].ttbr0_lo == 0u && hw.cb[80].ttbr0_hi == 0u,
	    "quiesce zeroed CB TTBR0 (lo=%#x hi=%#x)", hw.cb[80].ttbr0_lo, hw.cb[80].ttbr0_hi);
	CHECK(hw.sgfsr_writes == 0u && hw.sgfsr == 0x80000002u,
	    "quiesce keeps GR0 SMMU_SGFSR strictly read-only (writes=%u val=%#x)",
	    hw.sgfsr_writes, hw.sgfsr);
	CHECK(!hw.smmu_wrote_stage2_cbar, "quiesce NEVER wrote Stage-2 CBAR");
	real_peach_mhi_free_dma();
	CHECK(g_peach.alloc_count == 0u && !g_peach.smmu_mapped, "free_dma cleaned up");
	CHECK(hw.unaligned_unmap_count == 0u, "zero unaligned ml_io_unmap calls (got %u)",
	    hw.unaligned_unmap_count);

	/* 5. peach_smmu_init() partial-init failure restores CBA2R/CBAR cleanly without Stage-2 write */
	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;
	hw.cba2r[0] = 0x00000002u;
	hw.cbar[0] = (1u << 16) | 0x00000055u; /* non-Stage-2 prior CBAR */
	hw.smmu_fail_smr_write = true;
	CHECK(!peach_smmu_init(&ep), "SMMU init fails on SMR readback mismatch");
	CHECK(hw.cba2r[0] == 0x00000002u && hw.cbar[0] == ((1u << 16) | 0x00000055u),
	    "SMMU init failure restored CBA2R (%#x) and CBAR (%#x)", hw.cba2r[0], hw.cbar[0]);
	CHECK(hw.cb[0].ttbr0_lo == 0u && hw.cb[0].ttbr0_hi == 0u && hw.cb[0].sctlr == 0u,
	    "SMMU init failure cleared TTBR0 and SCTLR");
	CHECK(!hw.smmu_wrote_stage2_cbar, "SMMU init failure NEVER wrote Stage-2 CBAR");
	real_peach_mhi_free_dma();
}

/* ---- scenario 11: REAL peach_mhi.c MSI, 0x3278 window + 0x3008 reset, split-ELF check ------------- */

static void
test_mhi_msi_window_reset_and_split_elf(void)
{
	struct hakios_pcie_ep ep = hw_make_ep(false);
	use_real_mhi = true;
	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;

	/* 1. Real 32-vector EP MSI setup */
	CHECK(peach_msi_setup(&ep, 0x20000000u), "peach_msi_setup succeeded");
	uint16_t ctl = (uint16_t)(hw.msi_head >> 16);
	CHECK((ctl & PEACH_MSI_CTL_EN) != 0u && ((ctl >> 4) & 7u) == 5u, "MSI enabled with MME=5 (32 vecs)");
	CHECK(hw.msi_addr_lo == 0x20000040u && hw.msi_addr_hi == 0u &&
	    hw.msi_data == PEACH_MSI_DATA_BASE && hw.msi_mask == 0u,
	    "MSI addr=0x%x:%x data=%#x mask=%u", hw.msi_addr_hi, hw.msi_addr_lo, hw.msi_data, hw.msi_mask);
	CHECK((hw.pci_cmd & (PEACH_PCI_CMD_INTX_DIS | PEACH_PCI_CMD_BME | PEACH_PCI_CMD_MEM)) ==
	    (PEACH_PCI_CMD_INTX_DIS | PEACH_PCI_CMD_BME | PEACH_PCI_CMD_MEM),
	    "INTx disabled, MEM+BME preserved");

	/* 2. Real unconditional 0x3278 window programming + readback retry/log-once + 0x3008 reset */
	peach_window_invalidate();
	uint32_t o1 = peach_window_select(PEACH_CHIP_GCC_HOT_RESET);
	uint32_t o2 = peach_window_select(PEACH_CHIP_PARF_LTSSM); /* same 512 KiB window 0x3c */
	CHECK(hw.win_writes == 2u && o1 == (0x80000u + (PEACH_CHIP_GCC_HOT_RESET & 0x7ffffu)) &&
	    o2 == (0x80000u + (PEACH_CHIP_PARF_LTSSM & 0x7ffffu)),
	    "0x3278 written unconditionally on every select (writes=%u)", hw.win_writes);

	/* Mismatch readback retries once and logs once */
	hw.win_mismatch_once = true;
	(void)peach_window_select(PEACH_CHIP_PARF_LTSSM);
	CHECK(hw.win_writes == 4u && g_peach.win_warned,
	    "0x3278 mismatch retried once and set win_warned (writes=%u warned=%d)",
	    hw.win_writes, g_peach.win_warned);
	CHECK(strstr(log_text, "BAR0 0x3278 window readback mismatch") != NULL,
	    "0x3278 mismatch logged");
	{
		size_t log_len_before = strlen(log_text);
		hw.win_mismatch_once = true;
		(void)peach_window_select(PEACH_CHIP_PARF_LTSSM);
		CHECK(hw.win_writes == 6u && strlen(log_text) == log_len_before,
		    "second 0x3278 mismatch retried without duplicate log (writes=%u)", hw.win_writes);
	}

	uint32_t writes_before_reset = hw.win_writes;
	CHECK(peach_chip_reset(&ep), "peach_chip_reset succeeded");
	CHECK(hw.parf_ltssm == PEACH_CHIP_PARF_LTSSM_VAL, "PARF LTSSM=0x111");
	CHECK((hw.gcc_hot_reset & PEACH_CHIP_GCC_HOT_BIT) != 0u, "0x110e GCC hot reset bit 4 set");
	CHECK((hw.qfprom_pwr_ctrl & PEACH_CHIP_QFPROM_VDD4BLOW) == 0u, "QFPROM VDD4BLOW cleared");
	CHECK(hw.bhie_rxvec_clears >= 6u, "dynamic BHIEOFF (0x320) RXVEC registers cleared");
	CHECK(hw.wlaon_warm_sw == 0u && hw.wlaon_rst_cause == 0u, "WLAON warm SW cleared & rst cause read");
	CHECK(hw.soc_reset_pulses == 1u && hw.bad_window_access == 0u && hw.win_writes > writes_before_reset,
	    "0x3008 reset re-programmed window cleanly (bad=%u)",
	    hw.bad_window_access);

	/* 3. Real split-ELF amss20.bin validation */
	uint32_t sbl_b = 0u, amss_off = 0u, amss_b = 0u, nsegs = 0u;
	uint8_t *good = (uint8_t *)calloc(1u, 7475264u);
	CHECK(good != NULL, "alloc test amss20");
	good[0] = 0x7fu; good[1] = 'E'; good[2] = 'L'; good[3] = 'F';
	good[PEACH_SBL_BYTES + 0u] = 0x7fu;
	good[PEACH_SBL_BYTES + 1u] = 'E';
	good[PEACH_SBL_BYTES + 2u] = 'L';
	good[PEACH_SBL_BYTES + 3u] = 'F';
	CHECK(peach_split_elf_check(good, 7475264u, &sbl_b, &amss_off, &amss_b, &nsegs),
	    "valid 7,475,264 B split-ELF accepted");
	CHECK(sbl_b == 524288u && amss_off == 524288u && amss_b == 6950976u && nsegs == 14u,
	    "split-ELF geometry: SBL=%u AMSS=%u segs=%u", sbl_b, amss_b, nsegs);

	/* Reject bad images */
	CHECK(!peach_split_elf_check(good, 524288u, &sbl_b, &amss_off, &amss_b, &nsegs),
	    "truncated (no AMSS tail) rejected");
	good[0] = 0u;
	CHECK(!peach_split_elf_check(good, 7475264u, &sbl_b, &amss_off, &amss_b, &nsegs),
	    "bad SBL ELF magic rejected");
	good[0] = 0x7fu;
	good[PEACH_SBL_BYTES] = 0u;
	CHECK(!peach_split_elf_check(good, 7475264u, &sbl_b, &amss_off, &amss_b, &nsegs),
	    "bad AMSS ELF magic at +512 KiB rejected");
	free(good);
}

/* ---- scenario 12: FULL END-TO-END real peach_mhi.c + real peach_wlfw.c over MHI rings ------------- */

static void
test_mhi_and_wlfw_full_e2e(void)
{
	struct hakios_pcie_ep ep = hw_make_ep(true);

	fake_delay_divisor = 10u;
	use_real_mhi = true;
	hw_reset();
	sim.use_sim = true;
	sim.enable_p21_flow_ctrl = true;

	/* Install real-size split-ELF amss20.bin (7,475,264 B) + all WLFW blobs */
	mock_blob_add_split_amss(7475264u);
	install_default_peach_blobs(true);

	/* 1. Full MHI bring-up: SMMU -> 32-vec MSI -> chip reset -> BHI SBL -> M0 -> BHIe 14-seg AMSS -> IPCR */
	CHECK(peach_mhi_start(&ep), "real peach_mhi_start() succeeded\n%s", log_text);
	CHECK((hw.mhi_cfg & 0xffffu) == 0x1080u && (hw.mhi_cfg >> 16) == 2u,
	    "MHICFG preserved NHWCH/NCH=0x1080 and set NER=2 NHWER=0 (got %#x)", hw.mhi_cfg);
	CHECK(hw.smmu_touched_bank79 == 0u && hw.bad_window_access == 0u,
	    "zero bank-79 touches & zero bad window accesses");
	CHECK(hw.sbl_verified && hw.amss_verified && hw.bhie_segs_verified == 14u,
	    "BHI SBL + BHIe 14-seg AMSS verified through real SMMU");
	CHECK(g_peach.rddm_armed && hw.bhie_rxvec_arms == 1u &&
	    hw.bhie_rxvecaddr_hi == 0u && hw.bhie_rxvecaddr_lo == g_peach.rddm_vec_iova &&
	    hw.bhie_rxvecsize == PEACH_RDDM_NUM_SEGS * (uint32_t)sizeof(struct mhi_bhie_vec),
	    "BHIe RXVEC RDDM armed before BHI SBL (arms=%u vec=%#x size=%u)",
	    hw.bhie_rxvec_arms, hw.bhie_rxvecaddr_lo, hw.bhie_rxvecsize);
	CHECK(hw.dev_wake && hw.dev_wake_asserts == 1u && hw.cmd_starts_ok == 2u,
	    "DEV_WAKE asserted & ch 20/21 CMD_START completed");
	CHECK(!hw.soc_wake_held_at_first_cmd_start && hw.soc_wake_reg == 0u &&
	    hw.soc_wake_writes_1 == 0u && !g_peach.soc_wake_held && !g_peach.soc_wake_acked,
	    "peach_mhi_start() defers PCIE_SOC_WAKE until post-FW_READY_IND (at_cmd=%d reg=%u w1=%u held=%d acked=%d)",
	    hw.soc_wake_held_at_first_cmd_start, hw.soc_wake_reg, hw.soc_wake_writes_1,
	    g_peach.soc_wake_held, g_peach.soc_wake_acked);
	CHECK(peach_mhi_force_wake(true) && hw.soc_wake_reg == 1u &&
	    hw.soc_wake_writes_1 == 1u && g_peach.soc_wake_held && g_peach.soc_wake_acked,
	    "explicit peach_mhi_force_wake(true) asserts & acks PCIE_SOC_WAKE");
	CHECK(peach_mhi_force_wake(true) && hw.soc_wake_writes_1 == 1u,
	    "subsequent peach_mhi_force_wake(true) is idempotent");
	CHECK(peach_mhi_check_alive(), "MHI reports alive");

	/* Verify exported peach_mhi_poll_events() handles MHI_STATE_M1: writes M2 & toggles DEV_WAKE 0 -> 1 */
	{
		uint32_t wake_asserts_before = hw.dev_wake_asserts;
		uint32_t wake_deasserts_before = hw.dev_wake_deasserts;

		hw_post_event(0u, 0ULL, ((uint32_t)MHI_STATE_M1 << 24),
		    ((uint32_t)MHI_EV_TYPE_STATE_CHANGE << 16));
		CHECK(peach_mhi_poll_events(), "peach_mhi_poll_events() consumed M1 and returned alive");
		CHECK(((hw.mhi_ctrl >> MHI_CTRL_STATE_SHIFT) & 0xffu) == MHI_STATE_M2,
		    "M1 event wrote M2 to MHICTRL (got %#x)", hw.mhi_ctrl);
		CHECK(hw.dev_wake && hw.dev_wake_deasserts == wake_deasserts_before + 1u &&
		    hw.dev_wake_asserts == wake_asserts_before + 1u,
		    "M1 event toggled DEV_WAKE 0->1 (deasserts=%u asserts=%u on=%d)",
		    hw.dev_wake_deasserts, hw.dev_wake_asserts, hw.dev_wake);
	}

	/* 2. Full WLFW handshake over REAL MHI IPCR Ch 20/21 rings + REAL SMMU DMA! */
	CHECK(peach_wlfw_start(&ep), "real peach_wlfw_start() over real MHI IPCR succeeded\n%s", log_text);
	verify_happy_wlfw_assertions();
	CHECK(hw.ipcr_tx_pkts >= 40u && hw.ipcr_rx_pkts >= 40u,
	    "real MHI IPCR rings carried tx=%u rx=%u packets", hw.ipcr_tx_pkts, hw.ipcr_rx_pkts);

	/* 3. Clean teardown: WLFW MODE=4 OFF -> MHI DEV_WAKE=0 -> lock-free quiesce -> free DMA */
	peach_wlfw_stop();
	CHECK(sim.saw_mode_off, "peach_wlfw_stop() sent MODE=4 over real MHI IPCR");
	peach_mhi_stop();
	CHECK(!hw.dev_wake && hw.dev_wake_deasserts == 2u, "peach_mhi_stop() deasserted DEV_WAKE");
	CHECK(hw.soc_wake_reg == 0u && !g_peach.soc_wake_held && hw.soc_wake_writes_0 == 1u,
	    "peach_mhi_stop() released PCIE_SOC_WAKE (reg=%u held=%d w0=%u)",
	    hw.soc_wake_reg, g_peach.soc_wake_held, hw.soc_wake_writes_0);
	/* Verify split quiesce: EP quiesce leaves SMMU active until post-PERST# SMMU quiesce */
	peach_mhi_quiesce_ep_nolock();
	CHECK((hw.msi_head & ((uint32_t)PEACH_MSI_CTL_EN << 16)) == 0u, "quiesce_ep disabled EP MSI");
	CHECK((hw.pci_cmd & PEACH_PCI_CMD_BME) == 0u, "quiesce_ep disabled Bus Master Enable");
	CHECK(g_peach.smmu_active, "quiesce_ep kept SMMU active until post-PERST#");
	peach_mhi_quiesce_smmu_nolock();
	peach_mhi_quiesce_smmu_nolock(); /* idempotent */
	CHECK(!g_peach.smmu_active && !hw.smmu_wrote_stage2_cbar, "quiesce_smmu tore down SMMU cleanly");
	CHECK(hw.smmu_global_tlbi_count == 0u,
	    "full E2E bring-up + teardown NEVER wrote global TLBIALLNSNH (got %u)", hw.smmu_global_tlbi_count);
	peach_mhi_free_dma();
	CHECK(g_peach.alloc_count == 0u && !g_peach.smmu_mapped, "free_dma released all DMA & page tables");
	CHECK(hw.unaligned_unmap_count == 0u, "zero unaligned ml_io_unmap calls (got %u)",
	    hw.unaligned_unmap_count);
}

/* ---- scenario 13: BHIe RXVEC RDDM cross-segment header + SFR + fallback decode -------------------- */

static void
test_rddm_decode(void)
{
	struct hakios_pcie_ep ep = hw_make_ep(false);
	uint8_t *seg0 = (uint8_t *)calloc(1u, PEACH_RDDM_SEG_BYTES);
	uint8_t *seg1 = (uint8_t *)calloc(1u, PEACH_RDDM_SEG_BYTES);
	struct peach_rddm_info info;
	const uint32_t hdr_size = 8u + 2u * 64u; /* 136 B */
	const uint64_t dump_size = (uint64_t)PEACH_RDDM_SEG_BYTES - hdr_size - 16u;
	const char *sfr_msg = "wlan_fw.c:42 Assertion test_sfr failed\r\n";
	const char *expected_sfr = "wlan_fw.c:42 Assertion test_sfr failed";
	uint32_t sfr_len = (uint32_t)strlen(sfr_msg);

	CHECK(seg0 != NULL && seg1 != NULL, "alloc synthetic 2-segment RDDM buffers");
	use_real_mhi = true;
	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;
	g_peach.rddm_segs[0] = seg0;
	g_peach.rddm_segs[1] = seg1;
	g_peach.rddm_num_segs = 2u;

	/* 1. Standard (version, header_size) header with Q6-DUMP.bin + cross-segment Q6-SFR.bin */
	le32_put(seg0 + 0, 1u);
	le32_put(seg0 + 4, hdr_size);

	/* Entry 0: Q6-DUMP.bin filling segment 0 up to (512 KiB - 16) */
	le64_put(seg0 + 8u + 0u, 0x10000000ULL);
	le64_put(seg0 + 8u + 8u, 0x10000000ULL);
	le64_put(seg0 + 8u + 16u, dump_size);
	memcpy(seg0 + 8u + 24u, "Q6 RAM dump", 11u);
	memcpy(seg0 + 8u + 44u, "Q6-DUMP.bin", 11u);

	/* Entry 1: Q6-SFR.bin starting 16 B before end of seg0 and spanning into seg1 */
	le64_put(seg0 + 8u + 64u + 0u, 0x20000000ULL);
	le64_put(seg0 + 8u + 64u + 8u, 0x20000000ULL);
	le64_put(seg0 + 8u + 64u + 16u, (uint64_t)sfr_len + 1u);
	memcpy(seg0 + 8u + 64u + 24u, "Subsystem Failure", 17u);
	memcpy(seg0 + 8u + 64u + 44u, "Q6-SFR.bin", 10u);

	/* Write SFR message across seg0[512K-16..512K) -> seg1[0..) */
	memcpy(seg0 + PEACH_RDDM_SEG_BYTES - 16u, sfr_msg, 16u);
	memcpy(seg1, sfr_msg + 16u, sfr_len - 16u);

	peach_rddm_decode_buf(&info);
	CHECK(info.segs_nonzero == 2u, "both segments reported non-zero (got %u)", info.segs_nonzero);
	CHECK(info.header_valid && info.header_version == 1u && info.header_size == hdr_size &&
	    info.num_files == 2u, "RDDM header parsed (valid=%d ver=%u size=%u files=%u)",
	    info.header_valid, info.header_version, info.header_size, info.num_files);
	CHECK(info.sfr_found && strcmp(info.sfr, expected_sfr) == 0,
	    "cross-segment Q6-SFR.bin extracted (found=%d got=\"%s\")", info.sfr_found, info.sfr);
	CHECK(strstr(log_text, "RDDM file[0]: \"Q6-DUMP.bin\"") != NULL &&
	    strstr(log_text, "RDDM file[1]: \"Q6-SFR.bin\"") != NULL &&
	    strstr(log_text, "RDDM SFR: \"wlan_fw.c:42 Assertion test_sfr failed\"") != NULL,
	    "RDDM log lines emitted\n%s", log_text);

	/* 2. Swapped (header_size, version) header layout */
	le32_put(seg0 + 0, hdr_size);
	le32_put(seg0 + 4, 2u);
	peach_rddm_decode_buf(&info);
	CHECK(info.header_valid && info.header_version == 2u && info.num_files == 2u &&
	    info.sfr_found && strcmp(info.sfr, expected_sfr) == 0,
	    "swapped (header_size, version) layout parsed cleanly (ver=%u sfr=\"%s\")",
	    info.header_version, info.sfr);

	/* 3. Unrecognized header -> fallback printable ASCII keyword scan */
	memset(seg0, 0, PEACH_RDDM_SEG_BYTES);
	memset(seg1, 0, PEACH_RDDM_SEG_BYTES);
	le32_put(seg0 + 0, 0xdeadbeefu);
	le32_put(seg0 + 4, 0x12345678u);
	memcpy(seg0 + 128u, "pcie_drv.c:99 fatal xo clk fail", 31u);
	peach_rddm_decode_buf(&info);
	CHECK(!info.header_valid && !info.sfr_found && info.fallback_strings == 1u,
	    "fallback ASCII scan matched keyword (hdr=%d sfr=%d strs=%u)",
	    info.header_valid, info.sfr_found, info.fallback_strings);
	CHECK(strstr(log_text, "RDDM str: \"pcie_drv.c:99 fatal xo clk fail\"") != NULL,
	    "fallback RDDM str logged");

	/* 4. peach_dump_bhi_error() collects RDDM ONCE on EE=3 [RDDM] */
	g_peach.rddm_armed = true;
	g_peach.rddm_dumped = false;
	g_peach.rddm_seq = 0x13572469u;
	hw.bhi_execenv = MHI_EE_RDDM;
	hw.mhi_status = MHI_STATUS_SYS_ERR;
	hw.bhie_rxvecstatus = ((uint32_t)MHI_XFER_SUCCESS << 30) | g_peach.rddm_seq;
	peach_dump_bhi_error("TEST_RDDM");
	CHECK(g_peach.rddm_dumped, "peach_dump_bhi_error() collected RDDM on EE=3");
	CHECK(strstr(log_text, "RDDM collected (rxst=") != NULL &&
	    strstr(log_text, "link_ok=1") != NULL, "RDDM collected summary logged with link_ok=1");

	/* Ensure second error dump does not recurse or re-collect */
	hw.bhie_rxvecstatus = 0u; /* would stall if re-entered */
	peach_dump_bhi_error("TEST_RDDM_AGAIN");
	CHECK(g_peach.rddm_dumped, "rddm_dumped guard prevented duplicate collection");

	/* 5. rddm_mode=0 skips RXVEC arming & BAR0 writes */
	{
		uint32_t clears_before = hw.bhie_rxvec_clears;
		uint32_t arms_before = hw.bhie_rxvec_arms;
		g_peach.ep.rddm_mode = 0u;
		g_peach.rddm_armed = false;
		peach_rddm_setup();
		CHECK(!g_peach.rddm_armed && hw.bhie_rxvec_clears == clears_before &&
		    hw.bhie_rxvec_arms == arms_before,
		    "rddm_mode=0 skipped RXVEC setup without touching BAR0");
		CHECK(strstr(log_text, "RDDM disabled (pcie_rddm=0)") != NULL,
		    "rddm_mode=0 logged disable message");
		g_peach.ep.rddm_mode = 1u;
	}

	/* 6. Link drop (dbi_debug0 != 0x11): passive RDDM decode with ZERO BAR0 reads, and quiesce_ep skips CFG0/BAR0 */
	{
		uint32_t bar0_before, cfg0_before;
		g_peach.rddm_armed = true;
		g_peach.rddm_dumped = false;
		hw.dbi_debug0 = 0x00u; /* Detect.Quiet (link down) */
		bar0_before = hw.bar0_reads;
		cfg0_before = hw.cfg0_reads;
		peach_dump_bhi_error("TEST_LINK_DOWN");
		CHECK(hw.bar0_reads == bar0_before, "link-down dump performed ZERO BAR0 reads (got %u)",
		    hw.bar0_reads - bar0_before);
		CHECK(g_peach.rddm_dumped, "link-down dump still passively decoded RDDM segments");
		CHECK(strstr(log_text, "skipping BAR0 reads") != NULL &&
		    strstr(log_text, "link_ok=0") != NULL,
		    "link-down dump logged BAR0 skip & link_ok=0");

		g_peach.ep_quiesced = false;
		g_peach.msi_enabled = true;
		peach_mhi_quiesce_ep_nolock();
		CHECK(hw.bar0_reads == bar0_before && hw.cfg0_reads == cfg0_before,
		    "quiesce_ep skipped CFG0/BAR0 when link not L0");
		hw.dbi_debug0 = 0x11u;
	}

	/* 7. Multi-segment fallback scan (>512 KiB), deduplication, expanded keywords, 24-line cap */
	{
		uint8_t *seg2 = (uint8_t *)calloc(1u, PEACH_RDDM_SEG_BYTES);
		CHECK(seg2 != NULL, "alloc synthetic seg2 for multi-segment RDDM scan");
		memset(seg0, 0, PEACH_RDDM_SEG_BYTES);
		memset(seg1, 0, PEACH_RDDM_SEG_BYTES);
		g_peach.rddm_segs[2] = seg2;
		g_peach.rddm_num_segs = 3u;

		/* Put 26 distinct low-priority WLAN/DP strings + duplicates in seg0, leave seg1 all-zero,
		 * and put high-signal assert/err_fatal/crash strings in seg2 (past 1 MiB). */
		uint32_t off = 64u;
		for (uint32_t i = 0u; i < 26u; i++) {
			char s[64];
			int n = snprintf(s, sizeof(s), "wmi_peer_vdev_key_htt_tcl_tqm_wbm_reo_hal_dp_line_%02u", i);
			memcpy(seg0 + off, s, (size_t)n + 1u);
			off += (uint32_t)n + 16u;
		}
		/* Duplicate of entry 0 in seg0 */
		memcpy(seg0 + off, "wmi_peer_vdev_key_htt_tcl_tqm_wbm_reo_hal_dp_line_00", 53u);

		/* High-signal crash/assert strings in seg2 (>1 MiB offset) + duplicate */
		memcpy(seg2 + 128u, "wlan_dp_tx.c:412 ASSERT peer_vdev_key failed", 45u);
		memcpy(seg2 + 256u, "wlan_dp_tx.c:412 ASSERT peer_vdev_key failed", 45u);
		memcpy(seg2 + 512u, "ERR_FATAL: tqm_cmd_ring_crash panic line 88", 44u);

		peach_rddm_decode_buf(&info);
		CHECK(info.segs_nonzero == 2u, "seg0 + seg2 non-zero while seg1 zero (got %u)",
		    info.segs_nonzero);
		CHECK(!info.sfr_found && info.fallback_strings == 24u,
		    "fallback cap is 24 unique lines across all segments (got %u)",
		    info.fallback_strings);
		CHECK(strstr(log_text, "RDDM str: \"wlan_dp_tx.c:412 ASSERT peer_vdev_key failed\"") != NULL &&
		    strstr(log_text, "RDDM str: \"ERR_FATAL: tqm_cmd_ring_crash panic line 88\"") != NULL,
		    "high-signal assert/err_fatal strings in seg2 decoded past 512 KiB");

		/* Verify duplicate assert string was emitted only once */
		const char *first_hit = strstr(log_text, "RDDM str: \"wlan_dp_tx.c:412 ASSERT peer_vdev_key failed\"");
		CHECK(first_hit != NULL &&
		    strstr(first_hit + 1, "RDDM str: \"wlan_dp_tx.c:412 ASSERT peer_vdev_key failed\"") == NULL,
		    "duplicate RDDM fallback string skipped");

		/* 8. RXVECDB re-arm at ~1500ms with rddm_mode=1 (not gated on >=2), g_peach.dead=true,
		 *    seg[0] all-zero, and full cache invalidation of all 3 armed segments */
		memset(seg0, 0, PEACH_RDDM_SEG_BYTES);
		memset(seg1, 0, PEACH_RDDM_SEG_BYTES);
		memset(seg2, 0, PEACH_RDDM_SEG_BYTES);
		memcpy(seg2 + 64u, "hal_reo.c:210 fatal crash after rearm", 38u);
		fake_delay_divisor = 100u;
		g_peach.ep.rddm_mode = 1u;
		g_peach.dead = true;
		g_peach.rddm_armed = true;
		g_peach.rddm_dumped = false;
		g_peach.rddm_seq = 0x13572469u;
		hw.dbi_debug0 = 0x11u;
		hw.bhi_execenv = MHI_EE_RDDM;
		hw.bhie_rxvecstatus = 0u; /* stays in-progress -> hits 1500ms re-arm */
		uint32_t arms_before = hw.bhie_rxvec_arms;
		test_order_reset();

		peach_rddm_collect_and_decode();

		CHECK(hw.bhie_rxvec_arms == arms_before + 1u,
		    "RXVECDB re-armed at 1500ms with rddm_mode=1 and dead=true (arms=%u)",
		    hw.bhie_rxvec_arms - arms_before);
		CHECK(strstr(log_text, "RDDM str: \"hal_reo.c:210 fatal crash after rearm\"") != NULL,
		    "seg2 decoded after dead=true collect_and_decode");

		bool inv_seg0 = false, inv_seg1 = false, inv_seg2 = false;
		for (uint32_t i = 0u; i < test_order_count; i++) {
			if (test_order_log[i].kind != ORDER_CACHE_FLUSH) {
				continue;
			}
			if (test_order_log[i].start == (uintptr_t)seg0 &&
			    test_order_log[i].end == (uintptr_t)seg0 + PEACH_RDDM_SEG_BYTES) {
				inv_seg0 = true;
			}
			if (test_order_log[i].start == (uintptr_t)seg1 &&
			    test_order_log[i].end == (uintptr_t)seg1 + PEACH_RDDM_SEG_BYTES) {
				inv_seg1 = true;
			}
			if (test_order_log[i].start == (uintptr_t)seg2 &&
			    test_order_log[i].end == (uintptr_t)seg2 + PEACH_RDDM_SEG_BYTES) {
				inv_seg2 = true;
			}
		}
		CHECK(inv_seg0 && inv_seg1 && inv_seg2,
		    "cache invalidation covered all 3 armed RDDM segments (%d/%d/%d)",
		    inv_seg0, inv_seg1, inv_seg2);

		g_peach.rddm_segs[2] = NULL;
		g_peach.rddm_num_segs = 0u;
		free(seg2);
	}

	g_peach.rddm_segs[0] = NULL;
	g_peach.rddm_segs[1] = NULL;
	g_peach.rddm_num_segs = 0u;
	free(seg0);
	free(seg1);
}

static void
test_m3_3_exports(void)
{
	struct hakios_pcie_ep ep = hw_make_ep(false);
	uint8_t mac[6];
	uint32_t iova = 0u;
	void *va = NULL;

	/* 1. Verify 256 MiB IOVA window & 512 DMA allocs bump */
	CHECK(PEACH_IOVA_SIZE == 0x10000000u, "PEACH_IOVA_SIZE bumped to 256 MiB");
	CHECK(PEACH_L3_SLOTS == 128u, "PEACH_L3_SLOTS bumped to 128");
	CHECK(PEACH_MAX_DMA_ALLOCS == 512u, "PEACH_MAX_DMA_ALLOCS bumped to 512");

	/* 2. Verify NULL-bar0 guards on exported BAR0/chip accessors */
	use_real_mhi = true;
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep.bar0 = NULL;
	CHECK(peach_mhi_bar0_rd32(0x100u) == 0xffffffffu, "bar0_rd32 guards NULL bar0");
	CHECK(peach_mhi_chip_rd32(0x1b80000u) == 0xffffffffu, "chip_rd32 guards NULL bar0");
	peach_mhi_bar0_wr32(0x100u, 0x12345678u);
	peach_mhi_chip_wr32(0x1b80000u, 0xdeadbeefu);

	/* 3. Verify live BAR0/chip accessors with valid bar0, plus link-down & dead guards */
	g_peach.ep = ep;
	CHECK(peach_smmu_init(&ep), "peach_smmu_init succeeded for m3_3_exports");
	peach_mhi_bar0_wr32(PEACH_WINDOW_REG, PEACH_WINDOW_ENABLE | 0x05u);
	CHECK(peach_mhi_bar0_rd32(PEACH_WINDOW_REG) == (PEACH_WINDOW_ENABLE | 0x05u), "bar0_wr32/rd32 roundtrip");
	peach_mhi_chip_wr32(PEACH_CHIP_PARF_LTSSM, 0x00000111u);
	CHECK(peach_mhi_chip_rd32(PEACH_CHIP_PARF_LTSSM) == 0x00000111u, "chip_wr32/rd32 roundtrip via BAR0 window");

	/* Link-down guard: ZERO BAR0 reads/writes when link is not L0 */
	{
		uint32_t r_before, w_before;
		hw.dbi_debug0 = 0x00u; /* link down */
		r_before = hw.bar0_reads;
		w_before = hw.bar0_writes;
		CHECK(peach_mhi_bar0_rd32(PEACH_WINDOW_REG) == 0xffffffffu, "bar0_rd32 returns 0xffffffff when link down");
		CHECK(peach_mhi_chip_rd32(PEACH_CHIP_PARF_LTSSM) == 0xffffffffu, "chip_rd32 returns 0xffffffff when link down");
		peach_mhi_bar0_wr32(PEACH_WINDOW_REG, 0x12345678u);
		peach_mhi_chip_wr32(PEACH_CHIP_PARF_LTSSM, 0xdeadbeefu);
		CHECK(hw.bar0_reads == r_before && hw.bar0_writes == w_before,
		    "link-down MMIO guard performed ZERO BAR0 accesses (rd=%u wr=%u)",
		    hw.bar0_reads - r_before, hw.bar0_writes - w_before);
		g_peach.started = true;
		CHECK(!peach_mhi_poll_events(), "peach_mhi_poll_events() returns false when link down");
		CHECK(hw.bar0_reads == r_before && hw.bar0_writes == w_before,
		    "peach_mhi_poll_events() performed ZERO BAR0 accesses when link down");
		hw.dbi_debug0 = 0x11u;
	}

	/* Dead guard: ZERO BAR0 reads/writes when g_peach.dead is set */
	{
		uint32_t r_before, w_before;
		g_peach.dead = true;
		r_before = hw.bar0_reads;
		w_before = hw.bar0_writes;
		CHECK(peach_mhi_bar0_rd32(PEACH_WINDOW_REG) == 0xffffffffu, "bar0_rd32 returns 0xffffffff when dead");
		CHECK(peach_mhi_chip_rd32(PEACH_CHIP_PARF_LTSSM) == 0xffffffffu, "chip_rd32 returns 0xffffffff when dead");
		peach_mhi_bar0_wr32(PEACH_WINDOW_REG, 0x12345678u);
		peach_mhi_chip_wr32(PEACH_CHIP_PARF_LTSSM, 0xdeadbeefu);
		CHECK(!peach_mhi_poll_events(), "peach_mhi_poll_events() returns false when dead");
		CHECK(hw.bar0_reads == r_before && hw.bar0_writes == w_before,
		    "dead MMIO guard performed ZERO BAR0 accesses (rd=%u wr=%u)",
		    hw.bar0_reads - r_before, hw.bar0_writes - w_before);
		g_peach.dead = false;
		g_peach.dead_logged = false;
	}

	/* Not-started guard on peach_mhi_poll_events() */
	g_peach.started = false;
	CHECK(!peach_mhi_poll_events(), "peach_mhi_poll_events() returns false when not started");
	g_peach.started = true;
	hw.mhi_status = ((uint32_t)MHI_STATE_M0 << MHI_STATUS_STATE_SHIFT) | MHI_STATUS_READY;
	hw.bhi_execenv = MHI_EE_AMSS;
	CHECK(peach_mhi_poll_events(), "peach_mhi_poll_events() returns true when started, L0, and alive");
	g_peach.started = false;

	/* 4. Verify exported peach_mhi_dma_alloc_nc + peach_is_nc_va scanning allocs[] */
	CHECK(peach_mhi_dma_alloc_nc(16384u, 4096u, &iova, &va) && va != NULL,
	    "exported peach_mhi_dma_alloc_nc(16 KiB) succeeded");
	CHECK(peach_is_nc_va((const uint8_t *)va), "peach_is_nc_va matches start of NC alloc");
	CHECK(peach_is_nc_va((const uint8_t *)va + 8192u), "peach_is_nc_va matches middle of NC alloc");
	CHECK(peach_is_nc_va((const uint8_t *)va + 16383u), "peach_is_nc_va matches last byte of NC alloc");
	CHECK(!peach_is_nc_va((const uint8_t *)va + 16384u), "peach_is_nc_va rejects byte past NC alloc");
	real_peach_mhi_free_dma();
	use_real_mhi = false;

	/* 5. Verify peach_wlfw_get_mac() validation rules */
	memset(&peach_wlfw, 0, sizeof(peach_wlfw));
	CHECK(!peach_wlfw_get_mac(NULL), "get_mac rejects NULL");
	CHECK(!peach_wlfw_get_mac(mac), "get_mac rejects unset have_mac");

	peach_wlfw.have_mac = true;
	memset(peach_wlfw.mac_addr, 0, 6u);
	CHECK(!peach_wlfw_get_mac(mac), "get_mac rejects all-zero MAC");

	peach_wlfw.mac_addr[0] = 0x01u; /* multicast */
	peach_wlfw.mac_addr[5] = 0x99u;
	CHECK(!peach_wlfw_get_mac(mac), "get_mac rejects multicast MAC");

	peach_wlfw.mac_addr[0] = 0x02u; /* unicast */
	peach_wlfw.mac_addr[1] = 0x11u;
	peach_wlfw.mac_addr[2] = 0x22u;
	peach_wlfw.mac_addr[3] = 0x33u;
	peach_wlfw.mac_addr[4] = 0x44u;
	peach_wlfw.mac_addr[5] = 0x55u;
	memset(mac, 0, sizeof(mac));
	CHECK(peach_wlfw_get_mac(mac) && memcmp(mac, peach_wlfw.mac_addr, 6u) == 0,
	    "get_mac returns valid unicast MAC");
}

/* ---- scenario 15: shared-SMMU CB6 safety, sound.c teardown order, no SGFSR/RESUME writes ---------- */

static void
test_mhi_smmu_safety_and_quiesce_cb6(void)
{
	struct hakios_pcie_ep ep = hw_make_ep(false);
	uint32_t cb6_tlbi_before, cb6_tlbsync_before;
	size_t log_len_before;

	/* 1. Verify ARM SMMUv2 SCTLR bit layout for PEACH_SMMU_SCTLR_ON (0x1127) */
	CHECK(PEACH_SMMU_SCTLR_ON == 0x00001127u, "PEACH_SMMU_SCTLR_ON == 0x1127");
	CHECK((PEACH_SMMU_SCTLR_ON & (1u << 7)) == 0u,
	    "PEACH_SMMU_SCTLR_ON CFCFG (bit 7) MUST be 0 (Terminate/Abort, NEVER stall)");
	CHECK((PEACH_SMMU_SCTLR_ON & (1u << 0)) != 0u &&
	    (PEACH_SMMU_SCTLR_ON & (1u << 1)) != 0u &&
	    (PEACH_SMMU_SCTLR_ON & (1u << 2)) != 0u &&
	    (PEACH_SMMU_SCTLR_ON & (1u << 5)) != 0u &&
	    (PEACH_SMMU_SCTLR_ON & (1u << 8)) != 0u &&
	    (PEACH_SMMU_SCTLR_ON & (1u << 12)) != 0u,
	    "PEACH_SMMU_SCTLR_ON has M|TRE|AFE|CFRE|HUPCF|ASIDPNE set");
	CHECK(PEACH_PT_ALLOC_BYTES == 16384u, "PEACH_PT_ALLOC_BYTES == 16384u");

	/* 2. Simulate shared apps_smmu with UEFI Core 0 masters occupying SMR[0..6] & CB0..CB5 */
	use_real_mhi = true;
	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;
	for (uint32_t i = 0u; i < 7u; i++) {
		hw.smr[i] = (1u << 31) | (0x0400u + i);
		hw.s2cr[i] = i < 6u ? i : 0u;
	}
	for (uint32_t cb = 0u; cb < 6u; cb++) {
		hw.cb[cb].sctlr = 1u;
	}

	CHECK(peach_smmu_init(&ep), "peach_smmu_init succeeded on shared apps_smmu");
	CHECK(g_peach.smmu_smr_idx == 7u && g_peach.smmu_cb == 6u,
	    "allocated SMR[7] and CB6 (got SMR[%u] CB %u)", g_peach.smmu_smr_idx, g_peach.smmu_cb);
	CHECK((hw.cb[6].sctlr & (1u << 7)) == 0u && hw.cb[6].sctlr == PEACH_SMMU_SCTLR_ON,
	    "CB6 SCTLR programmed without CFCFG stall bit (%#x)", hw.cb[6].sctlr);
	CHECK(hw.cb[6].fsr_last_write == SMMU_FSR_ALL && !hw.cb[6].fsr_wrote_non_all,
	    "peach_smmu_init wrote SMMU_FSR_ALL (%#x), not 0xffffffff (last=%#x)",
	    SMMU_FSR_ALL, hw.cb[6].fsr_last_write);
	CHECK(hw.smmu_global_tlbi_count == 0u,
	    "peach_smmu_init NEVER wrote global TLBIALLNSNH (count=%u)", hw.smmu_global_tlbi_count);
	for (uint32_t cb = 0u; cb < 6u; cb++) {
		CHECK(hw.cb[cb].tlbi_count == 0u && hw.cb[cb].tlbsync_count == 0u && hw.cb[cb].sctlr == 1u,
		    "shared UEFI CB%u untouched by init", cb);
	}

	/* 3. Inject CB6 fault bits + SGFSR before quiesce: verify sound.c order, silent quiesce, no RESUME/SGFSR writes */
	hw.cb[6].fsr = HW_SMMU_FSR_SS | (1u << 1); /* SS (bit 30) | TF (bit 1) */
	hw.cb[6].far_lo = 0x20042000u;
	hw.cb[6].far_hi = 0u;
	hw.cb[6].fsynr0 = 0x00000010u;
	hw.sgfsr = 0x80000002u;
	cb6_tlbi_before = hw.cb[6].tlbi_count;
	cb6_tlbsync_before = hw.cb[6].tlbsync_count;
	hw.cb[6].tlbi_after_sctlr_off = false;
	hw.smmu_op_count = 0u;
	log_len_before = strlen(log_text);

	real_peach_mhi_quiesce_smmu_nolock();

	CHECK(strlen(log_text) == log_len_before,
	    "quiesce_smmu_nolock emitted ZERO log output (IRQ-off safe)");
	CHECK(hw.cb[6].resume_writes == 0u,
	    "quiesce NEVER writes untested SMMU_CB_RESUME (+0x008) (writes=%u)", hw.cb[6].resume_writes);
	CHECK(hw.sgfsr_writes == 0u && hw.sgfsr == 0x80000002u,
	    "quiesce NEVER writes GR0 SMMU_SGFSR (writes=%u val=%#x)", hw.sgfsr_writes, hw.sgfsr);
	CHECK(hw.cb[6].fsr == 0u && hw.cb[6].fsr_last_write == SMMU_FSR_ALL && !hw.cb[6].fsr_wrote_non_all,
	    "CB6 FSR cleared via SMMU_FSR_ALL only (fsr=%#x last=%#x)",
	    hw.cb[6].fsr, hw.cb[6].fsr_last_write);
	CHECK(hw.smmu_global_tlbi_count == 0u,
	    "quiesce NEVER wrote global TLBIALLNSNH (count=%u)", hw.smmu_global_tlbi_count);
	CHECK(hw.cb[6].tlbi_count == cb6_tlbi_before + 1u &&
	    hw.cb[6].tlbsync_count == cb6_tlbsync_before + 1u &&
	    hw.cb[6].tlbi_last_asid == 6u && hw.cb[6].tlbi_after_sctlr_off &&
	    !hw.cb[6].tlbi_last_lock_held,
	    "quiesce ran lock-free CB6-local TLBIASID(asid=%u)+TLBSYNC AFTER SCTLR=0",
	    hw.cb[6].tlbi_last_asid);
	CHECK(hw.smr[7] == 0u && hw.cb[6].sctlr == 0u && !g_peach.smmu_active &&
	    hw.cb[6].ttbr0_lo == 0u && hw.cb[6].ttbr0_hi == 0u && !hw.smmu_wrote_stage2_cbar,
	    "SMR[7] restored, CB6 disabled, TTBR0 zeroed, Stage-2 CBAR never written");

	/* Verify exact sound.c SM8850 teardown register write order (Stage-2 old_cbar=0 skipped) */
	{
		static const enum hw_smmu_op expected_ops[] = {
			HW_OP_SMR,
			HW_OP_S2CR,
			HW_OP_SCTLR_OFF,
			HW_OP_TLBIASID,
			HW_OP_TLBSYNC,
			HW_OP_FSR,
			HW_OP_TTBR0_LO,
			HW_OP_TTBR0_HI,
			HW_OP_CBA2R,
		};
		CHECK(hw.smmu_op_count == sizeof(expected_ops) / sizeof(expected_ops[0]),
		    "quiesce op count=%u (expected %zu)",
		    hw.smmu_op_count, sizeof(expected_ops) / sizeof(expected_ops[0]));
		for (uint32_t i = 0u; i < hw.smmu_op_count && i < sizeof(expected_ops) / sizeof(expected_ops[0]); i++) {
			CHECK(hw.smmu_ops[i] == expected_ops[i],
			    "quiesce op[%u]=%d (expected %d)", i, (int)hw.smmu_ops[i], (int)expected_ops[i]);
		}
	}

	for (uint32_t cb = 0u; cb < 6u; cb++) {
		CHECK(hw.cb[cb].tlbi_count == 0u && hw.cb[cb].tlbsync_count == 0u &&
		    hw.cb[cb].resume_writes == 0u && hw.cb[cb].sctlr == 1u,
		    "shared UEFI CB%u completely untouched by CB6 quiesce", cb);
	}
	real_peach_mhi_free_dma();

	/* 4. Non-Stage-2 old_cbar IS restored last (after CBA2R) */
	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;
	hw.cba2r[0] = 0x00000003u;
	hw.cbar[0] = (1u << 16) | 0x00000077u;
	CHECK(peach_smmu_init(&ep), "peach_smmu_init succeeded with non-Stage-2 old_cbar");
	hw.smmu_op_count = 0u;
	real_peach_mhi_quiesce_smmu_nolock();
	CHECK(hw.cba2r[0] == 0x00000003u && hw.cbar[0] == ((1u << 16) | 0x00000077u),
	    "non-Stage-2 old_cbar restored (%#x)", hw.cbar[0]);
	CHECK(hw.smmu_op_count == 10u && hw.smmu_ops[8] == HW_OP_CBA2R && hw.smmu_ops[9] == HW_OP_CBAR,
	    "non-Stage-2 CBAR restored right after CBA2R (count=%u)", hw.smmu_op_count);
	real_peach_mhi_free_dma();
	CHECK(hw.unaligned_unmap_count == 0u, "zero unaligned ml_io_unmap calls");
	CHECK(io_map_count == io_unmap_count && io_map_count > 0u,
	    "every ml_io_map_unmappable matched by ml_io_unmap (maps=%u unmaps=%u)",
	    io_map_count, io_unmap_count);
}

/* ---- scenario 16: cache-flush order, locked map_range TLBI, and PCIe L0 link-drop guards ---------- */

static void
test_mhi_cache_order_tlbi_lock_and_link_guards(void)
{
	struct hakios_pcie_ep ep = hw_make_ep(false);
	uint32_t iova = 0u;
	void *va = NULL;

	use_real_mhi = true;
	fake_delay_divisor = 10u;

	/* 1. Verify cache-flush order & hakios_smmu_lock around TLBI in peach_mhi_dma_alloc() */
	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;
	CHECK(peach_smmu_init(&ep), "SMMU init for cache-order test");

	test_order_reset();
	CHECK(real_peach_mhi_dma_alloc(8192u, 4096u, &iova, &va) && va != NULL,
	    "peach_mhi_dma_alloc(8 KiB) succeeded");

	{
		uint32_t l2_idx = (iova >> 21) & 0x1ffu;
		uint32_t slot = l2_idx - PEACH_L2_BASE_IDX;
		uintptr_t buf_va = (uintptr_t)va;
		uintptr_t l3_va = (uintptr_t)g_peach.pt_l3_va[slot];
		uintptr_t l2_va = (uintptr_t)g_peach.pt_l2_va;

		CHECK(test_order_count == 5u,
		    "expected 5 ordered events (buf_flush, l3_flush, l2_flush, tlbiasid, tlbsync), got %u",
		    test_order_count);
		if (test_order_count >= 5u) {
			CHECK(test_order_log[0].kind == ORDER_CACHE_FLUSH &&
			    test_order_log[0].start == buf_va && test_order_log[0].end == buf_va + 8192u,
			    "event[0] flushed zeroed DMA buffer BEFORE PTEs published");
			CHECK(test_order_log[1].kind == ORDER_CACHE_FLUSH &&
			    test_order_log[1].start == l3_va && test_order_log[1].end == l3_va + 4096u,
			    "event[1] flushed leaf L3 table BEFORE parent L2 table");
			CHECK(test_order_log[2].kind == ORDER_CACHE_FLUSH &&
			    test_order_log[2].start == l2_va && test_order_log[2].end == l2_va + 4096u,
			    "event[2] flushed parent L2 table AFTER leaf L3 table");
			CHECK(test_order_log[3].kind == ORDER_TLBIASID && test_order_log[3].smmu_lock_held,
			    "event[3] TLBIASID ran AFTER flushes with hakios_smmu_lock held");
			CHECK(test_order_log[4].kind == ORDER_TLBSYNC && test_order_log[4].smmu_lock_held,
			    "event[4] TLBSYNC ran with hakios_smmu_lock held");
		}
		CHECK(!hw_smmu_lock_is_held(), "hakios_smmu_lock released after peach_mhi_dma_alloc()");
	}
	real_peach_mhi_quiesce_smmu_nolock();
	real_peach_mhi_free_dma();

	/* 2. Link-down guard in peach_msi_setup(): ZERO CFG0 accesses */
	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;
	hw.dbi_debug0 = 0x00u;
	CHECK(!peach_msi_setup(&ep, 0x20000000u), "peach_msi_setup fails cleanly when link down");
	CHECK(hw.cfg0_access_while_link_down == 0u,
	    "peach_msi_setup performed ZERO CFG0 accesses when link down (got %u)",
	    hw.cfg0_access_while_link_down);

	/* 3. Link-down guard in peach_chip_reset(): at entry, after SOC_GLOBAL_RESET, and after MHICTRL_RESET */
	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;
	hw.dbi_debug0 = 0x00u;
	CHECK(!peach_chip_reset(&ep), "peach_chip_reset fails cleanly when link down at entry");
	CHECK(hw.bar0_access_while_link_down == 0u,
	    "peach_chip_reset performed ZERO BAR0 accesses when link down at entry (got %u)",
	    hw.bar0_access_while_link_down);

	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;
	hw.drop_link_on_soc_reset = true;
	CHECK(!peach_chip_reset(&ep), "peach_chip_reset fails cleanly when link drops after SOC_GLOBAL_RESET");
	CHECK(hw.bar0_access_while_link_down == 0u,
	    "ZERO BAR0 accesses after SOC_GLOBAL_RESET link drop (got %u)",
	    hw.bar0_access_while_link_down);

	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;
	hw.drop_link_on_mhi_reset = true;
	CHECK(!peach_chip_reset(&ep), "peach_chip_reset fails cleanly when link drops during MHICTRL_RESET");
	CHECK(hw.bar0_access_while_link_down == 0u,
	    "ZERO BAR0 accesses after MHICTRL_RESET link drop (got %u)",
	    hw.bar0_access_while_link_down);

	/* 4. Link-down guard in peach_mhi_start() BHI SBL poll loop */
	hw_reset();
	mock_blobs_reset();
	mock_blob_add_split_amss(7475264u);
	hw.drop_link_on_bhi_db = true;
	CHECK(!real_peach_mhi_start(&ep), "peach_mhi_start fails cleanly when link drops during BHI SBL");
	CHECK(hw.bar0_access_while_link_down == 0u && hw.cfg0_access_while_link_down == 0u,
	    "ZERO BAR0/CFG0 accesses after BHI SBL link drop (bar0=%u cfg0=%u)",
	    hw.bar0_access_while_link_down, hw.cfg0_access_while_link_down);
	real_peach_mhi_quiesce_nolock();
	real_peach_mhi_free_dma();

	/* 5. Link-down guards in peach_ipcr_start_channel() and doorbell writes */
	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;
	g_peach.chdb_off = HW_CHDBOFF;
	g_peach.erdb_off = HW_ERDBOFF;
	g_peach.ipcr_ready = true;
	g_peach.started = true;
	hw.dbi_debug0 = 0x00u;
	CHECK(!peach_ipcr_start_channel(&g_peach.ch_out), "peach_ipcr_start_channel fails cleanly when link down");
	CHECK(g_peach.dead, "peach_ipcr_start_channel marked dead on link down");
	g_peach.dead = false;
	CHECK(!mhi_doorbell64(MHI_REG_CRDB_LO, 0x20004000ULL), "mhi_doorbell64 returns false when link down");
	CHECK(g_peach.dead, "mhi_doorbell64 marked dead on link down");
	g_peach.dead = false;
	CHECK(!peach_mhi_dev_wake(true), "peach_mhi_dev_wake returns false when link down");
	peach_ring_all_doorbells();
	CHECK(g_peach.dead, "peach_ring_all_doorbells marked dead on link down");
	g_peach.dead = false;
	{
		uint8_t dummy[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
		CHECK(!real_peach_mhi_ipcr_send(dummy, sizeof(dummy), 10u),
		    "peach_mhi_ipcr_send fails cleanly when link down");
	}
	CHECK(hw.bar0_access_while_link_down == 0u && hw.cfg0_access_while_link_down == 0u,
	    "ZERO BAR0/CFG0 accesses on link-down CMD_START & doorbells (bar0=%u cfg0=%u)",
	    hw.bar0_access_while_link_down, hw.cfg0_access_while_link_down);
}

/* ---- scenario 17: 2-layer PCIE_SOC_WAKE (peach_mhi_force_wake) ------------------------------------ */

static void
test_mhi_force_wake(void)
{
	struct hakios_pcie_ep ep = hw_make_ep(false);
	uint32_t r_before, w_before;
	size_t log_len_before;

	use_real_mhi = true;
	fake_delay_divisor = 10u;
	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;
	g_peach.chdb_off = HW_CHDBOFF;
	g_peach.erdb_off = HW_ERDBOFF;

	/* 1. Precondition rejections: not started, dead, link down -> ZERO BAR0 accesses */
	r_before = hw.bar0_reads;
	w_before = hw.bar0_writes;
	CHECK(!peach_mhi_force_wake(true), "force_wake(true) fails when not started");
	g_peach.started = true;
	g_peach.dead = true;
	CHECK(!peach_mhi_force_wake(true), "force_wake(true) fails when dead");
	g_peach.dead = false;
	hw.dbi_debug0 = 0x00u; /* Detect.Quiet */
	CHECK(!peach_mhi_force_wake(true), "force_wake(true) fails when link down");
	CHECK(hw.bar0_reads == r_before && hw.bar0_writes == w_before,
	    "precondition rejections performed ZERO BAR0 accesses (r=%u w=%u)",
	    hw.bar0_reads - r_before, hw.bar0_writes - w_before);
	hw.dbi_debug0 = 0x11u;

	/* 2. Enable when dev_wake_on == false: asserts DEV_WAKE, writes 1 to 0x3004, polls 0x01e04040 == 2 */
	hw.soc_wake_ack_delay_polls = 3u;
	CHECK(peach_mhi_force_wake(true), "force_wake(true) succeeded after 3 polls");
	CHECK(hw.dev_wake && hw.dev_wake_asserts == 1u && g_peach.dev_wake_on,
	    "force_wake(true) asserted MHI DEV_WAKE doorbell");
	CHECK(hw.soc_wake_reg == 1u && hw.soc_wake_writes_1 == 1u && hw.soc_wake_ack_polls == 3u,
	    "force_wake(true) wrote 1 to 0x3004 and polled 0x01e04040 3 times (reg=%u w1=%u polls=%u)",
	    hw.soc_wake_reg, hw.soc_wake_writes_1, hw.soc_wake_ack_polls);
	CHECK(g_peach.soc_wake_held && g_peach.soc_wake_acked, "soc_wake_held & soc_wake_acked set");
	CHECK(strstr(log_text, "peach_mhi: soc_wake on ok val=0x2 polls=3") != NULL,
	    "soc_wake ok log emitted:\n%s", log_text);

	/* 3. Idempotent second force_wake(true) performs ZERO extra writes to 0x3004 */
	w_before = hw.bar0_writes;
	CHECK(peach_mhi_force_wake(true), "second force_wake(true) is idempotent");
	CHECK(hw.soc_wake_writes_1 == 1u && hw.bar0_writes == w_before,
	    "idempotent force_wake(true) did zero extra BAR0 writes");

	/* 4. Release via force_wake(false) writes 0 to 0x3004; second false is a no-op */
	CHECK(peach_mhi_force_wake(false), "force_wake(false) returned true");
	CHECK(hw.soc_wake_reg == 0u && hw.soc_wake_writes_0 == 1u && !g_peach.soc_wake_held,
	    "force_wake(false) wrote 0 to 0x3004 and cleared soc_wake_held");
	w_before = hw.bar0_writes;
	CHECK(peach_mhi_force_wake(false), "second force_wake(false) returned true");
	CHECK(hw.soc_wake_writes_0 == 1u && hw.bar0_writes == w_before,
	    "second force_wake(false) was a no-op");

	/* 5. Timeout: 0x01e04040 stuck at 0x1 -> returns false, logs exact val, keeps held for stop() cleanup */
	hw.soc_wake_force_val = true;
	hw.soc_wake_ack_val = 1u;
	CHECK(!peach_mhi_force_wake(true), "force_wake(true) returns false on timeout (val=1)");
	CHECK(g_peach.soc_wake_held && !g_peach.soc_wake_acked && hw.soc_wake_reg == 1u,
	    "timeout kept soc_wake_held=true so teardown clears 0x3004");
	CHECK(strstr(log_text, "peach_mhi: soc_wake on timeout val=0x1 polls=20") != NULL,
	    "soc_wake timeout log emitted:\n%s", log_text);
	real_peach_mhi_stop();
	CHECK(hw.soc_wake_reg == 0u && !g_peach.soc_wake_held && hw.soc_wake_writes_0 == 2u,
	    "peach_mhi_stop() released held soc_wake (reg=%u held=%d w0=%u)",
	    hw.soc_wake_reg, g_peach.soc_wake_held, hw.soc_wake_writes_0);

	/* 6. IRQ-off quiesce_ep_nolock releases held soc_wake with ZERO log output */
	hw.soc_wake_force_val = false;
	hw.soc_wake_ack_val = PCIE_SOC_WAKE_ACK_VAL;
	hw.soc_wake_ack_delay_polls = 0u;
	g_peach.started = true;
	g_peach.ep_quiesced = false;
	CHECK(peach_mhi_force_wake(true), "re-acquired soc_wake before quiesce");
	log_len_before = strlen(log_text);
	real_peach_mhi_quiesce_ep_nolock();
	CHECK(hw.soc_wake_reg == 0u && !g_peach.soc_wake_held && hw.soc_wake_writes_0 == 3u,
	    "quiesce_ep_nolock cleared BAR0+0x3004 (reg=%u held=%d w0=%u)",
	    hw.soc_wake_reg, g_peach.soc_wake_held, hw.soc_wake_writes_0);
	CHECK(strlen(log_text) == log_len_before,
	    "quiesce_ep_nolock emitted ZERO log lines (IRQ-off safe)");
}

/* ---- scenario 18: transient LTSSM recovery vs genuine link-down & diagnostic dump ----------------- */

static void
test_mhi_transient_ltssm_and_diag(void)
{
	struct hakios_pcie_ep ep = hw_make_ep(false);
	uint32_t r_before, w_before;
	size_t log_len_before;

	use_real_mhi = true;
	fake_delay_divisor = 10u;

	/* 1. Transient LTSSM states (Cfg 0x08 S_CFG_LINKWD_ACEPT, Recovery 0x0d, L1 0x14, L1_EXIT 0x1b) returning to L0: NOT killed! */
	hw_reset();
	memset(&g_peach, 0, sizeof(g_peach));
	g_peach.ep = ep;
	g_peach.chdb_off = HW_CHDBOFF;
	g_peach.erdb_off = HW_ERDBOFF;
	g_peach.started = true;
	hw.mhi_status = ((uint32_t)MHI_STATE_M0 << MHI_STATUS_STATE_SHIFT) | MHI_STATUS_READY;
	hw.bhi_execenv = MHI_EE_AMSS;

	{
		static const uint32_t transient_states[] = { 0x08u, 0x0du, 0x14u, 0x1bu };
		for (uint32_t i = 0u; i < 4u; i++) {
			hw.dbi_debug0 = transient_states[i];
			hw.dbi_debug0_recover_after_reads = 3u;
			CHECK(peach_mhi_poll_events(),
			    "poll_events survived transient LTSSM %#x", transient_states[i]);
			CHECK(!g_peach.dead, "g_peach.dead remained false after transient %#x", transient_states[i]);

			hw.dbi_debug0 = transient_states[i];
			hw.dbi_debug0_recover_after_reads = 3u;
			CHECK(peach_mhi_check_alive(),
			    "check_alive survived transient LTSSM %#x", transient_states[i]);
			CHECK(!g_peach.dead, "g_peach.dead remained false in check_alive for %#x", transient_states[i]);
		}

		/* Explicitly verify st=0x08 (S_CFG_LINKWD_ACEPT) recovery in mhi_doorbell64 and BAR0/chip/state accessors */
		hw.dbi_debug0 = 0x08u;
		hw.dbi_debug0_recover_after_reads = 3u;
		CHECK(mhi_doorbell64(HW_CHDBOFF + 8u * MHI_CHAN_DEV_WAKE, 1ULL),
		    "mhi_doorbell64 survived transient LTSSM st=0x08 (S_CFG_LINKWD_ACEPT)");
		CHECK(!g_peach.dead && hw.dev_wake,
		    "mhi_doorbell64 kept device alive and latched doorbell after st=0x08 recovery");

		hw.dbi_debug0 = 0x08u;
		hw.dbi_debug0_recover_after_reads = 3u;
		peach_mhi_chip_wr32(PEACH_CHIP_PARF_LTSSM, 0x00000111u);
		hw.dbi_debug0 = 0x08u;
		hw.dbi_debug0_recover_after_reads = 3u;
		CHECK(peach_mhi_chip_rd32(PEACH_CHIP_PARF_LTSSM) == 0x00000111u,
		    "peach_mhi_chip_wr32/rd32 survived transient st=0x08");

		hw.dbi_debug0 = 0x08u;
		hw.dbi_debug0_recover_after_reads = 3u;
		CHECK(peach_mhi_exec_env() == MHI_EE_AMSS, "peach_mhi_exec_env survived transient st=0x08");

		hw.dbi_debug0 = 0x08u;
		hw.dbi_debug0_recover_after_reads = 3u;
		CHECK(peach_mhi_state() == MHI_STATE_M0, "peach_mhi_state survived transient st=0x08");

		CHECK(hw.bar0_access_while_link_down == 0u,
		    "transient st=0x08 waits performed ZERO BAR0 accesses while non-L0 (got %u)",
		    hw.bar0_access_while_link_down);
	}

	/* 2. CB_FSR = 0x400 (read-only FORMAT=AArch64 bit only, SGFSR=0): ZERO SMMU fault log! */
	CHECK(peach_smmu_init(&ep), "SMMU init for diagnostic fault dump test");
	g_peach.started = true;
	hw.cb[g_peach.smmu_cb].fsr = 0x400u; /* FORMAT=AArch64 only, no fault bits in SMMU_FSR_ALL */
	hw.sgfsr = 0u;
	log_len_before = strlen(log_text);
	CHECK(peach_smmu_dump_faults("TEST_FSR_FORMAT_ONLY") == 0x400u,
	    "peach_smmu_dump_faults returns raw FSR=0x400");
	CHECK(strlen(log_text) == log_len_before,
	    "CB_FSR=0x400 (FORMAT=AArch64) produced ZERO fault log (got: %s)", log_text + log_len_before);

	/* 3. Stuck L1 (0x14 never returns to L0): fails, sets dead, logs full diag + SMMU fault ONCE, 0 BAR0 */
	hw.cb[g_peach.smmu_cb].fsr = 0x400u | (1u << 1); /* FORMAT=AArch64 | Translation Fault */
	hw.cb[g_peach.smmu_cb].far_lo = 0x20012340u;
	hw.cb[g_peach.smmu_cb].far_hi = 0u;
	hw.cb[g_peach.smmu_cb].fsynr0 = 0x00000010u;
	hw.dbi_debug0 = 0x14u;
	hw.dbi_debug1 = 0x00000010u;
	hw.dbi_link_sta = 0x0022u;
	hw.parf_pm_stts = 0x00100001u;
	r_before = hw.bar0_reads;
	w_before = hw.bar0_writes;

	CHECK(!peach_mhi_poll_events(), "poll_events fails when stuck in L1 (0x14)");
	CHECK(g_peach.dead && g_peach.dead_logged, "stuck L1 set g_peach.dead & dead_logged");
	CHECK(hw.bar0_reads == r_before && hw.bar0_writes == w_before,
	    "stuck L1 link-down did ZERO BAR0 accesses (r=%u w=%u)",
	    hw.bar0_reads - r_before, hw.bar0_writes - w_before);
	CHECK(strstr(log_text, "peach_mhi: DEAD (poll_events_not_l0): LTSSM dbg0=0x14 (st=0x14) dbg1=0x10 LINK_STA=0x22 PARF_PM_STTS=0x100001") != NULL &&
	    strstr(log_text, "L0=0") != NULL &&
	    strstr(log_text, "SMMU FAULT") != NULL,
	    "full PCIe + SMMU diagnostic logged on stuck L1:\n%s", log_text);

	/* Subsequent check_alive() agrees (false) and does NOT double-log */
	log_len_before = strlen(log_text);
	CHECK(!peach_mhi_check_alive(), "check_alive agrees dead after poll_events failure");
	CHECK(strlen(log_text) == log_len_before, "subsequent check_alive emitted ZERO duplicate dead logs");

	/* 3. Genuine hard link-down (0x00 DETECT_QUIET): fails immediately, zero BAR0, both agree */
	g_peach.dead = false;
	g_peach.dead_logged = false;
	hw.cb[g_peach.smmu_cb].fsr = 0u;
	hw.dbi_debug0 = 0x00u;
	hw.dbi_debug1 = 0x00000000u;
	r_before = hw.bar0_reads;
	w_before = hw.bar0_writes;
	CHECK(!peach_mhi_check_alive(), "check_alive fails immediately on hard link-down (0x00)");
	CHECK(g_peach.dead && !peach_mhi_poll_events(), "poll_events agrees dead on hard link-down");
	CHECK(hw.bar0_reads == r_before && hw.bar0_writes == w_before,
	    "hard link-down did ZERO BAR0 accesses");
	CHECK(strstr(log_text, "peach_mhi: DEAD (check_alive_not_l0): LTSSM dbg0=0 (st=0)") != NULL,
	    "hard link-down diagnostic logged:\n%s", log_text);

	/* 4. L0 + MHISTATUS == 0xffffffff: marks dead and logs real MHISTATUS/EE/L0=1 */
	g_peach.dead = false;
	g_peach.dead_logged = false;
	hw.dbi_debug0 = 0x11u;
	hw.dbi_debug1 = (1u << 4);
	hw.mhi_status = 0xffffffffu;
	hw.bhi_execenv = MHI_EE_AMSS;
	CHECK(!peach_mhi_poll_events(), "poll_events fails on MHISTATUS=0xffffffff");
	CHECK(g_peach.dead && !peach_mhi_check_alive(), "check_alive agrees dead on MHISTATUS=0xffffffff");
	CHECK(strstr(log_text, "DEAD (check_alive_bar0_ff)") != NULL &&
	    strstr(log_text, "MHISTATUS=0xffffffff") != NULL &&
	    strstr(log_text, "L0=1") != NULL,
	    "MHISTATUS=0xffffffff diagnostic logged:\n%s", log_text);

	/* 5. L0 + post-join EE=0x3 [RDDM] (MHISTATUS=0x201, L0=1): marks dead, dumps BHI error regs,
	 *    and collects/decodes armed RDDM RAM dump without recursion/re-entrancy */
	{
		uint8_t *rddm_s0 = (uint8_t *)calloc(1u, PEACH_RDDM_SEG_BYTES);
		uint8_t *rddm_s1 = (uint8_t *)calloc(1u, PEACH_RDDM_SEG_BYTES);
		CHECK(rddm_s0 != NULL && rddm_s1 != NULL, "alloc synthetic RDDM segs for check_alive_sys_err");
		memcpy(rddm_s1 + 256u, "dp_tx_tcl.c:777 ASSERT key_idx < max_keys", 42u);

		g_peach.dead = false;
		g_peach.dead_logged = false;
		g_peach.rddm_segs[0] = rddm_s0;
		g_peach.rddm_segs[1] = rddm_s1;
		g_peach.rddm_num_segs = 2u;
		g_peach.rddm_seq = 0x13572469u;
		g_peach.rddm_armed = true;
		g_peach.rddm_dumped = false;

		hw.mhi_status = ((uint32_t)MHI_STATE_M0 << MHI_STATUS_STATE_SHIFT) | MHI_STATUS_READY; /* 0x201 */
		hw.bhi_execenv = MHI_EE_RDDM;
		hw.bhi_status = 0xc0000001u;
		hw.bhi_errcode = 0xdead0003u;
		hw.bhi_errdbg1 = 0x11112222u;
		hw.bhi_errdbg2 = 0x33334444u;
		hw.bhi_errdbg3 = 0x55556666u;
		hw.bhie_rxvecstatus = ((uint32_t)MHI_XFER_SUCCESS << 30) | g_peach.rddm_seq;

		CHECK(!peach_mhi_check_alive(), "check_alive fails on post-join EE=0x3 [RDDM]");
		CHECK(g_peach.dead && g_peach.rddm_dumped,
		    "check_alive_sys_err marked dead and collected armed RDDM");
		CHECK(strstr(log_text, "DEAD (check_alive_sys_err)") != NULL &&
		    strstr(log_text, "MHISTATUS=0x201 EE=0x3 [RDDM] L0=1") != NULL,
		    "SYS_ERR/RDDM diagnostic logged:\n%s", log_text);
		CHECK(strstr(log_text, "DEAD (check_alive_sys_err) BHI: STATUS=0xc0000001 ERRCODE=0xdead0003 DBG=0x11112222/0x33334444/0x55556666") != NULL,
		    "BHI error registers logged on DEAD RDDM:\n%s", log_text);
		CHECK(strstr(log_text, "RDDM collected (rxst=") != NULL &&
		    strstr(log_text, "RDDM str: \"dp_tx_tcl.c:777 ASSERT key_idx < max_keys\"") != NULL,
		    "RDDM collected and decoded firmware assert string from seg1:\n%s", log_text);

		/* Subsequent poll_events / check_alive must agree dead and NOT double-log or re-collect */
		log_len_before = strlen(log_text);
		hw.bhie_rxvecstatus = 0u; /* would stall if re-collected */
		CHECK(!peach_mhi_poll_events(), "poll_events agrees dead on SYS_ERR/RDDM");
		CHECK(!peach_mhi_check_alive(), "check_alive agrees dead on SYS_ERR/RDDM");
		CHECK(strlen(log_text) == log_len_before,
		    "subsequent calls emitted ZERO duplicate DEAD/RDDM logs");

		g_peach.rddm_segs[0] = NULL;
		g_peach.rddm_segs[1] = NULL;
		g_peach.rddm_num_segs = 0u;
		g_peach.rddm_armed = false;
		free(rddm_s0);
		free(rddm_s1);
	}

	real_peach_mhi_quiesce_smmu_nolock();
	real_peach_mhi_free_dma();
}

/* ---- scenario 19: pre-CMD_START SOC_WAKE best-effort, CMD_START 5s retry + MHICTRL, mismatch log -- */

static void
test_mhi_cmd_start_retry_timeout_and_mismatch(void)
{
	struct hakios_pcie_ep ep = hw_make_ep(true);
	uint32_t dev_wake_before;
	const char *first_hit;

	use_real_mhi = true;
	fake_delay_divisor = 1000u;
	hw_reset();
	mock_blob_add_split_amss(7475264u);

	/* 1. peach_mhi_start() does NOT prematurely assert/poll SOC_WAKE before FW_READY_IND (no 10 ms timeout) */
	hw.soc_wake_force_val = true;
	hw.soc_wake_ack_val = 0u;
	CHECK(peach_mhi_start(&ep), "peach_mhi_start() succeeds cleanly without premature soc_wake");
	CHECK(!hw.soc_wake_held_at_first_cmd_start && hw.soc_wake_reg == 0u &&
	    hw.soc_wake_writes_1 == 0u && hw.soc_wake_ack_polls == 0u &&
	    !g_peach.soc_wake_held && !g_peach.soc_wake_acked,
	    "peach_mhi_start() skipped premature 0x3004 write & 0x01e04040 polling");
	CHECK(strstr(log_text, "soc_wake on timeout") == NULL,
	    "no premature soc_wake timeout logged during peach_mhi_start():\n%s", log_text);

	/* Explicit force_wake(true) while 0x01e04040==1 times out cleanly, then retries & succeeds once ==2 */
	hw.soc_wake_ack_val = 1u;
	CHECK(!peach_mhi_force_wake(true) && g_peach.soc_wake_held && !g_peach.soc_wake_acked,
	    "peach_mhi_force_wake(true) reports timeout when 0x01e04040!=2");
	hw.soc_wake_force_val = false;
	hw.soc_wake_ack_val = PCIE_SOC_WAKE_ACK_VAL;
	CHECK(peach_mhi_force_wake(true) && g_peach.soc_wake_acked,
	    "later peach_mhi_force_wake(true) re-polls and succeeds once 0x01e04040==2");

	/* 2. Delayed CMD_START completing on ms==2500 retry (> old 2000ms timeout) + DEV_WAKE re-assert */
	hw.cr_db_rings = 0u;
	hw.cr_db_drop_count = 3u; /* drop initial + ms=250 + ms=1000; complete on ms=2500 */
	dev_wake_before = hw.dev_wake_asserts;
	CHECK(peach_ipcr_start_channel(&g_peach.ch_out),
	    "CMD_START ch 20 succeeded on ms==2500 retry (past old 2000ms limit)");
	CHECK(hw.cr_db_rings == 4u, "CMD_START rang CRDB 4 times (initial + 250 + 1000 + 2500, got %u)",
	    hw.cr_db_rings);
	CHECK(hw.dev_wake_asserts == dev_wake_before + 3u &&
	    hw.dev_wake_asserts_at_last_cr_db == dev_wake_before + 3u,
	    "CMD_START re-asserted DEV_WAKE before each retry CRDB (before=%u now=%u at_cr=%u)",
	    dev_wake_before, hw.dev_wake_asserts, hw.dev_wake_asserts_at_last_cr_db);

	/* 3. Unexpected/mismatched MHI_EV_TYPE_CMD_COMPLETION logged ONCE instead of silently dropped */
	g_peach.cmd_pending_iova = (uint64_t)g_peach.cmd.iova + 32ULL;
	g_peach.cmd_done = false;
	g_peach.cmd_mismatch_logged = false;
	hw_post_event(0u, (uint64_t)g_peach.cmd.iova + 64ULL,
	    (uint32_t)MHI_EV_CODE_SUCCESS << 24,
	    ((uint32_t)MHI_CHAN_IPCR_OUT << 24) | ((uint32_t)MHI_EV_TYPE_CMD_COMPLETION << 16));
	hw_post_event(0u, (uint64_t)g_peach.cmd.iova + 80ULL,
	    (uint32_t)MHI_EV_CODE_SUCCESS << 24,
	    ((uint32_t)MHI_CHAN_IPCR_IN << 24) | ((uint32_t)MHI_EV_TYPE_CMD_COMPLETION << 16));
	CHECK(peach_poll_event_ring(0u) == 2u, "ER[0] consumed both mismatched CMD_COMPLETION events");
	CHECK(!g_peach.cmd_done && g_peach.cmd_mismatch_logged,
	    "mismatched CMD_COMPLETION did not mark cmd_done and set cmd_mismatch_logged");
	first_hit = strstr(log_text, "unexpected CMD_COMPLETION");
	CHECK(first_hit != NULL && strstr(first_hit + 1, "unexpected CMD_COMPLETION") == NULL,
	    "mismatched CMD_COMPLETION logged exactly once:\n%s", log_text);

	/* 4. Full 5000ms CMD_START timeout logs MHICTRL alongside MHISTATUS */
	hw.cr_db_rings = 0u;
	hw.cr_db_suppress_all = true;
	hw.mhi_ctrl = ((uint32_t)MHI_STATE_M0 << MHI_CTRL_STATE_SHIFT);
	dev_wake_before = hw.dev_wake_asserts;
	CHECK(!peach_ipcr_start_channel(&g_peach.ch_out),
	    "CMD_START ch 20 times out when CRDB is completely suppressed");
	CHECK(hw.cr_db_rings == 4u && hw.dev_wake_asserts == dev_wake_before + 3u,
	    "5000ms timeout performed all 3 retry ticks (rings=%u wake_delta=%u)",
	    hw.cr_db_rings, hw.dev_wake_asserts - dev_wake_before);
	CHECK(strstr(log_text, "CMD_START ch 20 timed out (MHISTATUS=0x201 MHICTRL=0x200 ") != NULL,
	    "timeout diagnostic printed MHISTATUS and MHICTRL:\n%s", log_text);

	hw.cr_db_suppress_all = false;
	peach_mhi_stop();
	peach_mhi_quiesce_nolock();
	peach_mhi_free_dma();
}

/* ---- scenario 20: PCIe0 ASPM L1 LTSSM recognition + refcounted MHI wake + zero-MMIO idle poll ----- */
static void
test_mhi_aspm_l1_wake_idle_zero_mmio(void)
{
	struct hakios_pcie_ep ep;
	struct peach_mhi_pm_stats stats;
	uint32_t rd_before, wr_before;

	use_real_mhi = true;
	fake_delay_divisor = 100u;
	hw_reset();
	mock_blob_add_split_amss(7475264u);
	ep = hw_make_ep(true);
	CHECK(real_peach_mhi_start(&ep), "real_peach_mhi_start ok");
	CHECK(real_peach_mhi_force_wake(true), "initial boot-time force_wake(true) ok");

	/* Enable ASPM L1 mode */
	mock_aspm_mode = 1u;

	/* 1. While pinned by force_wake, idle release refuses */
	g_peach.last_activity_us = 0ULL;
	CHECK(!real_peach_mhi_wake_release_idle(300000ULL), "idle release refuses while force_wake_pinned");

	/* 2. Unpin force_wake; still refuses while active (< 300ms) or while wake_refcnt > 0 */
	real_peach_mhi_force_wake_unpin();
	CHECK(!real_peach_mhi_wake_release_idle(300000ULL), "idle release refuses before 300 ms hysteresis");
	CHECK(real_peach_mhi_wake_sync(), "wake_sync increments refcnt");
	g_peach.last_activity_us = 0ULL;
	CHECK(!real_peach_mhi_wake_release_idle(300000ULL), "idle release refuses while wake_refcnt > 0");
	real_peach_mhi_wake_put();

	/* 3. After >= 300 ms idle with wake_refcnt == 0 -> clears SOC_WAKE, clears DEV_WAKE, allows L1 */
	g_peach.last_activity_us = 0ULL;
	CHECK(real_peach_mhi_wake_release_idle(300000ULL), "idle release succeeded after hysteresis");
	CHECK(hw.soc_wake_reg == 0u && !g_peach.dev_wake_on && !g_peach.wake_held && mock_allow_l1_calls == 1u,
	    "idle release cleared SOC_WAKE=%u DEV_WAKE=%d wake_held=%d allow_l1=%u",
	    hw.soc_wake_reg, g_peach.dev_wake_on, g_peach.wake_held, mock_allow_l1_calls);

	/* 4. Zero-MMIO idle poll fast path in all 3 healthy L1 states (0x14, 0x15, 0x1b) */
	static const uint32_t l1_states[3] = { 0x14u, 0x15u, 0x1bu };
	for (unsigned i = 0; i < 3u; i++) {
		hw.dbi_debug0 = l1_states[i];
		rd_before = hw.bar0_reads;
		wr_before = hw.bar0_writes;
		CHECK(real_peach_mhi_poll_events(), "poll_events ok in L1 state %#x", l1_states[i]);
		CHECK(real_peach_mhi_check_alive(), "check_alive ok in L1 state %#x", l1_states[i]);
		CHECK(hw.bar0_reads == rd_before && hw.bar0_writes == wr_before && !g_peach.dead,
		    "zero EP BAR0 MMIO while sleeping in L1 state %#x (rd=%u->%u wr=%u->%u dead=%d)",
		    l1_states[i], rd_before, hw.bar0_reads, wr_before, hw.bar0_writes, g_peach.dead);
	}
	real_peach_mhi_get_pm_stats(&stats);
	CHECK(stats.zero_mmio_polls == 3u && stats.l1_samples >= 6u && stats.idle_releases == 1u,
	    "zero-MMIO counters recorded (zero_mmio=%llu l1_samples=%llu idle_rel=%llu)",
	    (unsigned long long)stats.zero_mmio_polls, (unsigned long long)stats.l1_samples,
	    (unsigned long long)stats.idle_releases);

	/* 5. Runtime MMIO (chip_rd32) while sleeping in L1 (0x1b) -> triggers L1 exit + refcounted wake */
	hw.dbi_debug0 = 0x1bu;
	uint32_t exit_before = mock_exit_l1_calls;
	uint32_t cookie = real_peach_mhi_chip_rd32(PEACH_CHIP_Q6_COOKIE);
	CHECK(cookie == hw.q6_cookie && mock_exit_l1_calls > exit_before &&
	    hw.dbi_debug0 == 0x11u && hw.soc_wake_reg == 1u && g_peach.wake_held && g_peach.wake_refcnt == 0,
	    "chip_rd32 woke L1->L0 + M2->M0 and balanced refcnt (cookie=%#x exits=%u ref=%d)",
	    cookie, mock_exit_l1_calls, g_peach.wake_refcnt);

	/* 6. Release back to L1, inject host-DRAM ER[0] event -> poll_events wakes L1 and consumes event */
	g_peach.last_activity_us = 0ULL;
	CHECK(real_peach_mhi_wake_release_idle(300000ULL), "second idle release ok");
	hw.dbi_debug0 = 0x14u;
	{
		/* Push one benign EE_CHANGE -> AMSS event directly into host-DRAM ER[0] */
		uint8_t *ctx = peach_event_ctx(0u);
		uint64_t base = le64_get(ctx + 12);
		uint64_t length = le64_get(ctx + 20);
		uint64_t rp = le64_get(ctx + 28);
		uint8_t *elem = g_peach.er_va[0] + (uint32_t)(rp - base);
		uint64_t next_rp = rp + MHI_ELEM_SIZE;
		if (next_rp >= base + length) {
			next_rp = base;
		}
		peach_elem_write(elem, 0ULL, (MHI_EE_AMSS << 24), (MHI_EV_TYPE_EE_CHANGE << 16));
		le64_put(ctx + 28, next_rp);
	}
	exit_before = mock_exit_l1_calls;
	CHECK(real_peach_mhi_poll_events(), "poll_events woke on DRAM ER[0] pending event");
	CHECK(mock_exit_l1_calls > exit_before && hw.dbi_debug0 == 0x11u && g_peach.wake_held,
	    "DRAM ER[0] event triggered L1 exit + MHI wake");

	/* 7. Healthy L1 that fails to exit within 5 ms MUST NEVER mark device dead */
	g_peach.last_activity_us = 0ULL;
	CHECK(real_peach_mhi_wake_release_idle(300000ULL), "third idle release ok");
	hw.dbi_debug0 = 0x14u;
	mock_exit_l1_succeeds = false;
	CHECK(!real_peach_mhi_wake_sync() && !g_peach.dead && g_peach.wake_refcnt == 0,
	    "failed L1 exit in healthy L1 does NOT mark dead and rolls back refcnt (dead=%d ref=%d)",
	    g_peach.dead, g_peach.wake_refcnt);
	mock_exit_l1_succeeds = true;

	/* 7b. SOC_WAKE ACK timeout in wake_sync rolls back BAR0+0x3004 and DEV_WAKE (no leaked wake) */
	hw.soc_wake_force_val = true;
	hw.soc_wake_ack_val = 1u;
	CHECK(!real_peach_mhi_wake_sync() && !g_peach.wake_held && !g_peach.soc_wake_held &&
	    hw.soc_wake_reg == 0u && !g_peach.dev_wake_on,
	    "wake_sync SOC_WAKE ACK timeout rolled back HW wake cleanly (held=%d soc=%u dev=%d)",
	    g_peach.wake_held, hw.soc_wake_reg, g_peach.dev_wake_on);
	hw.soc_wake_force_val = false;
	hw.soc_wake_ack_val = PCIE_SOC_WAKE_ACK_VAL;

	/* 7c. Failed idle release (non-L0 link) preserves wake_held and does NOT call pcie0_allow_l1 */
	CHECK(real_peach_mhi_wake_sync(), "re-wake before failed-idle-release test ok");
	real_peach_mhi_wake_put();
	g_peach.last_activity_us = 0ULL;
	hw.dbi_debug0 = 0x14u;
	mock_exit_l1_succeeds = false;
	uint32_t allow_fail_before = mock_allow_l1_calls;
	CHECK(!real_peach_mhi_wake_release_idle(300000ULL) && g_peach.wake_held &&
	    g_peach.soc_wake_held && mock_allow_l1_calls == allow_fail_before,
	    "failed idle release preserved wake_held and skipped pcie0_allow_l1");
	mock_exit_l1_succeeds = true;
	CHECK(real_peach_mhi_wake_release_idle(300000ULL) && !g_peach.wake_held &&
	    !g_peach.soc_wake_held && !g_peach.dev_wake_on && mock_allow_l1_calls == allow_fail_before + 1u,
	    "subsequent idle release succeeded once L1 exit recovered");

	/* 8. Stop while sleeping in L1 wakes link to L0 cleanly and does NOT re-allow L1 */
	hw.dbi_debug0 = 0x15u;
	uint32_t allow_before = mock_allow_l1_calls;
	real_peach_mhi_stop();
	CHECK(hw.dbi_debug0 == 0x11u && mock_allow_l1_calls == allow_before && !g_peach.wake_held &&
	    hw.soc_wake_reg == 0u && !g_peach.dev_wake_on,
	    "peach_mhi_stop() woke link to L0, cleared wakes, and did not re-allow L1");

	real_peach_mhi_quiesce_nolock();
	real_peach_mhi_free_dma();
}

/* ---- scenario dispatcher -------------------------------------------------------------------------- */

static const struct {
	const char *name;
	void (*fn)(void);
} scenarios[] = {
	{ "qmi_tlv_roundtrip",                   test_qmi_tlv_roundtrip },
	{ "qrtr_hello_and_p21_resume_tx",        test_qrtr_hello_and_p21_resume_tx },
	{ "wlfw_full_peach_v2_happy_path",       test_wlfw_full_happy_path },
	{ "wlfw_out_of_order_and_optional",      test_wlfw_ooo_and_optional },
	{ "wlfw_delayed_mem_split_retry",        test_wlfw_delayed_mem_split },
	{ "wlfw_fault_missing_blob",             test_wlfw_fault_missing_blob },
	{ "wlfw_fault_qmi_error",                test_wlfw_fault_qmi_error },
	{ "wlfw_fault_fw_ready_timeout",         test_wlfw_fault_fw_ready_timeout },
	{ "wlfw_fault_mhi_dead",                 test_wlfw_fault_mhi_dead },
	{ "mhi_smmu_bank79_and_scattered_ptes",  test_mhi_smmu_bank79_and_ptes },
	{ "mhi_msi_window_reset_and_split_elf",  test_mhi_msi_window_reset_and_split_elf },
	{ "mhi_full_bhi_bhie_ipcr_and_wlfw_e2e", test_mhi_and_wlfw_full_e2e },
	{ "rddm_decode",                         test_rddm_decode },
	{ "m3_3_exports",                        test_m3_3_exports },
	{ "mhi_smmu_safety_and_quiesce_cb6",     test_mhi_smmu_safety_and_quiesce_cb6 },
	{ "mhi_cache_order_tlbi_lock_and_link_guards", test_mhi_cache_order_tlbi_lock_and_link_guards },
	{ "mhi_force_wake",                            test_mhi_force_wake },
	{ "mhi_transient_ltssm_and_diag",              test_mhi_transient_ltssm_and_diag },
	{ "mhi_cmd_start_retry_timeout_and_mismatch",  test_mhi_cmd_start_retry_timeout_and_mismatch },
	{ "mhi_aspm_l1_wake_idle_zero_mmio",           test_mhi_aspm_l1_wake_idle_zero_mmio },
};

int
main(int argc, char **argv)
{
	if (argc < 2) {
		for (uint32_t i = 0u; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}

	for (uint32_t i = 0u; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			use_real_mhi = false;
			fake_delay_divisor = 1u;
			phys_map_reset();
			hw_reset();
			sim_reset();
			mock_dma_reset();
			mock_blobs_reset();
			scenarios[i].fn();
			sim_reset();
			mock_dma_reset();
			mock_blobs_reset();
			phys_map_reset();
			fprintf(stderr, "%-38s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "unknown scenario: %s\n", argv[1]);
	return 2;
}
