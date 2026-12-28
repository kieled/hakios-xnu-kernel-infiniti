/*
 * The GPU's driver (drivers/board/adreno.c), compiled as it is, its pieces called one at a time
 * against a model of the registers they touch: the clock controllers' (a power switch that follows
 * its collapse bit, the frequency counter counting what is selected onto it), the SMMU's, the
 * GMU's message queues in memory of the test's, and the display interface's counters. The steps
 * as a whole, the GMU's firmware and the 3D core are not modelled; what is tested is the way back
 * (a panic's quiesce, the stop at the end of a run, the next kernel's stop of what an earlier one
 * left running) and the parts that read what the GPU block or a file hands them.
 *
 *   adreno_driver_test SCENARIO      one scenario a process: the driver keeps its state in statics
 */
#include <unistd.h>

#include "fakekernel.h"

extern char log_text[];

/* ---- the registers: every address a word, 0 until written; what writing some of them does ----------- */

#define REGS            8192
static struct {
	vm_offset_t address;
	uint32_t value;
	bool used;
} regs[REGS];

static uint32_t *
reg(vm_offset_t address)
{
	unsigned at = (unsigned)(address >> 2) % REGS;

	while (regs[at].used && regs[at].address != address) {
		at = (at + 1) % REGS;
	}
	if (!regs[at].used) {
		regs[at].used = true;
		regs[at].address = address;
		regs[at].value = 0;
	}
	return &regs[at].value;
}

/* every write, in order */
#define WRITES          8192
static struct {
	vm_offset_t address;
	uint32_t value;
} writes[WRITES];
static unsigned write_count;

/* the first write of `value` to `address` from write number `from` on; -1: none */
static int
written(vm_offset_t address, uint32_t value, unsigned from)
{
	for (unsigned i = from; i < write_count && i < WRITES; i++) {
		if (writes[i].address == address && writes[i].value == value) {
			return (int)i;
		}
	}
	return -1;
}

static unsigned
writes_to(vm_offset_t from, vm_offset_t to)
{
	unsigned n = 0;

	for (unsigned i = 0; i < write_count && i < WRITES; i++) {
		n += writes[i].address >= from && writes[i].address < to;
	}
	return n;
}

/* where the model's blocks are: the test's phone's SoC file, as blocks_of_board() takes them */
#define GCC             0x00100000ul
#define GPUCC           0x03d90000ul
#define GMU             0x03d6a000ul
#define SMMU            0x03da0000ul
#define DISPCC          0x0af00000ul
#define INTF            0x0ae36000ul

/* Gen8 (SM8850) synthetic block bases for offline unit tests */
#define G8_GPU          0x03d00000ul
#define G8_GMU          0x03d37000ul
#define G8_RSCC         0x03d50000ul
#define G8_GPUCC        0x03d90000ul
#define G8_CX_MISC      0x03d9e000ul
#define G8_SMMU         0x03da0000ul
#define G8_QFPROM       0x221c8000ul
#define G8_ZAP_PHYS     0x9959a000ul
#define G8_ZAP_SIZE     0x2000u

static bool clock_runs[256];            /* which of the GPU clock controller's debug selections has a running clock */
static bool frames_run;                 /* the display interface's frame counter moves between any two reads */
static unsigned frame_reads;
static bool gen8_model_active;          /* enables Gen8 register side-effects in hakios_test_{rd,wr} */
static bool gen8_oob_auto_ack;
static bool gen8_auto_gmu_boot;         /* when true, writing cm3_sysreset=0 sets cm3_fw_init_result=0x100 */
static bool gen8_rscc_sleep_fail;       /* when true, RSCC sleep request never sets G8_RSCC_ASLEEP */
static bool gen8_auto_rptr;             /* when true, writes to G8_CP_RB_WPTR advance G8_CP_RB_RPTR */
static bool gen8_fail_thread_start;
static bool gen8_fail_clear_pseudo_ring_run;
static bool gen8_thread_start_hook_active;
static bool gen8_preempt_on_at_thread_start;
static void (*gen8_hfi_doorbell_hook)(void);
static unsigned gen8_fence_drop_reads;  /* how many times G8_GMU_AHB_FENCE_STATUS reads dropped bits before clearing */
static uint32_t gen8_fence_drop_mask;   /* dropped bitmask returned while gen8_fence_drop_reads > 0 (0 defaults to 1) */
static unsigned gen8_fence_ctrl_busy_reads; /* how many times G8_GMU_AO_AHB_FENCE_CTRL reads non-zero before opening */
static unsigned gen8_pwr_state_trans_reads; /* optional RPMH_POWER_STATE transition countdown to ACTIVE(0) after wake */
static unsigned test_rbbm_irq_reads;
static uint8_t test_zap_buf[G8_ZAP_SIZE];
static bool test_zap_mapped;
static unsigned test_zap_mapped_at_scm;
static vm_size_t test_zap_mapped_size;

uint32_t
hakios_test_rd(vm_offset_t address)
{
	if (address == INTF + 0xac) {           /* INTF_FRAME_COUNT */
		frame_reads++;
		if (frames_run && frame_reads < 100000) {
			(*reg(address))++;
		}
	}
	if (gen8_model_active && address == G8_GMU + (0x23b13u * 4u - (G8_GMU - G8_GPU))) {
		if (gen8_fence_drop_reads > 0) {
			gen8_fence_drop_reads--;
			return gen8_fence_drop_mask != 0u ? gen8_fence_drop_mask : 1u;
		}
		return 0u;
	}
	if (gen8_model_active && address == G8_GMU + (0x1f7e9u * 4u - (G8_GMU - G8_GPU)) &&
	    gen8_pwr_state_trans_reads > 0) {
		gen8_pwr_state_trans_reads--;
		if (gen8_pwr_state_trans_reads == 0) {
			*reg(address) = 0u;
		} else {
			*reg(address) = 2u;
		}
		if (gen8_model_active && address == G8_GPU + 4u * 0x006au) {
		test_rbbm_irq_reads++;
	}
	return *reg(address);
	}
	if (gen8_model_active && address == G8_GMU + (0x23b10u * 4u - (G8_GMU - G8_GPU))) {
		if (gen8_fence_ctrl_busy_reads > 0) {
			gen8_fence_ctrl_busy_reads--;
			return 1u;
		}
		if (gen8_model_active && address == G8_GPU + 4u * 0x006au) {
		test_rbbm_irq_reads++;
	}
	return *reg(address);
	}
	if (gen8_model_active && address == G8_GPU + 4u * 0x006au) {
		test_rbbm_irq_reads++;
	}
	return *reg(address);
}

void
hakios_test_wr(vm_offset_t address, uint32_t value)
{
	if (write_count < WRITES) {
		writes[write_count].address = address;
		writes[write_count].value = value;
	}
	write_count++;
	/* a power switch (CX, GX): on while its collapse bit is clear, at once */
	if (address == GPUCC + 0x106c || address == GPUCC + 0x100c ||
	    (gen8_model_active && address == G8_GPUCC + 0x9080)) {
		value = value & 1 ? value & ~(1u << 31) : value | 1u << 31;
	}
	if (gen8_model_active) {
		/* SM8850 gpu_cc_pll0: OPMODE=1 locks PLL immediately */
		if (address == G8_GPUCC + 0x0004 && (value & 1u)) {
			*reg(G8_GPUCC + 0x0000) |= (1u << 31);
		}
		/* Gen8 OOB_BOOT_SLUMBER auto-ACK, HFI doorbell hook, and INTR_CLR */
		if (address == G8_GMU + (0x1f994u * 4u - (G8_GMU - G8_GPU))) {
			if ((value & 1u) && gen8_hfi_doorbell_hook != NULL) {
				gen8_hfi_doorbell_hook();
			}
			if (gen8_oob_auto_ack) {
				if (value & (1u << 30)) {
					*reg(G8_GMU + (0x1f992u * 4u - (G8_GMU - G8_GPU))) |= (1u << 31);
				}
				if (value & (1u << 28)) {
					*reg(G8_GMU + (0x1f992u * 4u - (G8_GMU - G8_GPU))) |= (1u << 30);
				}
			}
		}
		if (address == G8_GMU + (0x1f991u * 4u - (G8_GMU - G8_GPU))) {
			*reg(G8_GMU + (0x1f992u * 4u - (G8_GMU - G8_GPU))) &= ~value;
		}
		/* Gen8 ARM SMMUv2 CB_FSR (+0x58) is write-1-to-clear (W1C) */
		if (address >= G8_SMMU + 0x20000ul && address < G8_SMMU + 0x40000ul && (address & 0xfffu) == 0x58u) {
			*reg(address) &= ~value;
			return;
		}
		/* Gen8 CM3 reset release -> firmware init complete when gen8_auto_gmu_boot is set */
		if (gen8_auto_gmu_boot && address == G8_GMU + (0x1f800u * 4u - (G8_GMU - G8_GPU)) && value == 0u) {
			*reg(G8_GMU + (0x1f81cu * 4u - (G8_GMU - G8_GPU))) = 0x100u;
		}
		/* Gen8 RSCC sleep request sets bit 30 in G8_RSCC + 0x10 unless gen8_rscc_sleep_fail is set */
		if (address == G8_GMU + (0x23b07u * 4u - (G8_GMU - G8_GPU))) {
			if (value == 1u) {
				if (!gen8_rscc_sleep_fail) {
					*reg(G8_RSCC + 0x10) |= (1u << 30);
				}
			} else if (value == 2u) {
				*reg(G8_GMU + (0x23b08u * 4u - (G8_GMU - G8_GPU))) |= 2u;
				*reg(G8_RSCC + 0x404) = 0;
			}
		}
		if (gen8_auto_rptr && address == G8_GPU + 4u * 0x807u) {
			*reg(G8_GPU + 4u * 0x806u) = value;
		}
		/* Gen8 RBBM_INT_CLEAR_CMD (0x0061) clears bits in RBBM_INT_0_STATUS (0x006a) */
		if (address == G8_GPU + 4u * 0x0061u) {
			*reg(G8_GPU + 4u * 0x006au) &= ~value;
		}
	}
	/* the frequency counter: started, it is done at once with a count of the ticks it ran for, 10 a tick of a clock that runs */
	if (address == GCC + 0x62038 && (value & 1u << 20)) {
		uint32_t select = *reg(GPUCC + 0x1568) & 0xff;

		*reg(GCC + 0x6203c) = 1u << 25 | (clock_runs[select] ? (value & 0xfffff) * 10 : 0);
	}
	*reg(address) = value;
}

/* ---- what the driver has of the kernel and the rest of the system --------------------------------------- */

typedef uint32_t ppnum_t;
#define PAGE_SHIFT 14
boolean_t pmap_valid_page(ppnum_t pn __unused) { return TRUE; }

vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size __unused) { return phys; }
static unsigned scm_calls;
vm_offset_t
ml_io_map_wcomb(vm_offset_t phys, vm_size_t size)
{
	if (phys == G8_ZAP_PHYS) {
		test_zap_mapped = true;
		test_zap_mapped_at_scm = scm_calls;
		test_zap_mapped_size = size;
		return (vm_offset_t)test_zap_buf;
	}
	return phys;
}
uint64_t kvtophys(vm_offset_t va) { return va; }
void loader_return(void) {}
void MiniIOMobileFramebufferShow(const uint8_t *pixels __unused, uint32_t width __unused, uint32_t height __unused,
    uint32_t row_bytes __unused) {}
void HakiosGPUStart(void) {}
void HakiosGPUStop(void) {}
/* what the GPU's user clients hold, from BoardGPU.cpp (for the log at a fault): none here */
int hakios_gpu_memory_report(char *out, size_t room) { if (room > 0) { out[0] = 0; } return 0; }
static uint32_t test_thermal_step_val, test_thermal_step_of;
uint32_t
hakios_thermal_step(uint32_t *of)
{
	if (of != NULL) {
		*of = test_thermal_step_of;
	}
	return test_thermal_step_val;
}
void hakios_tl(const char *format, ...) __printflike(1, 2);
void hakios_tl(const char *format __unused, ...) {}

/* the small image's files: none, unless a scenario puts one there */
static const uint8_t *image_data;
static uint64_t image_size;

const uint8_t *
hakios_image_file(const char *dir __unused, const char *name __unused, uint64_t *size, int *disk_out)
{
	*disk_out = 1;
	*size = image_size;
	return image_data;
}

/* allocations of the kernel's memory, of which the one numbered fail_allocation (from 1) is refused */
static unsigned allocations, fail_allocation;

int
kmem_alloc(void *map, vm_offset_t *address, vm_size_t size, int flags, int tag)
{
	if (++allocations == fail_allocation) {
		return KERN_FAILURE;
	}
	return kmem_alloc_contig(map, address, size, PAGE_MASK, 0, 0, flags, tag);
}

/* TrustZone: refuses by default unless a scenario installs an SCM handler */
#include "board/scm.h"
#define SCM_LOG_MAX 32
static struct {
	uint64_t function, arguments, a0, a1, a2, a3;
	bool zap_mapped_before;
} scm_log[SCM_LOG_MAX];
static int (*test_scm_hook)(uint64_t function, uint64_t arguments, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3,
    uint64_t *answer);

static int
test_scm_call4(uint64_t function, uint64_t arguments, uint64_t first, uint64_t second, uint64_t third, uint64_t fourth,
    uint64_t *answer)
{
	if (scm_calls < SCM_LOG_MAX) {
		scm_log[scm_calls].function = function;
		scm_log[scm_calls].arguments = arguments;
		scm_log[scm_calls].a0 = first;
		scm_log[scm_calls].a1 = second;
		scm_log[scm_calls].a2 = third;
		scm_log[scm_calls].a3 = fourth;
		scm_log[scm_calls].zap_mapped_before = test_zap_mapped;
	}
	scm_calls++;
	if (test_scm_hook != NULL) {
		return test_scm_hook(function, arguments, first, second, third, fourth, answer);
	}
	*answer = ~0ull;
	return -1;
}

static int
test_scm_call(uint64_t function, uint64_t arguments, uint64_t first, uint64_t second, uint64_t third, uint64_t *answer)
{
	return test_scm_call4(function, arguments, first, second, third, 0, answer);
}
#define hakios_scm_call test_scm_call
#define hakios_scm_call4 test_scm_call4

/*
 * Memory as the SMMU sees it: what this processor's cache held of a 4K page when it was last written
 * out (to_memory()). A page never written out holds, for the SMMU, whatever it held before.
 */
#include "board/cache.h"
#define SNAPSHOTS       64
static struct {
	vm_offset_t address;
	uint8_t bytes[4096];
} snapshots[SNAPSHOTS];
static unsigned snapshot_count;

static void
test_cache_flush(uintptr_t start, uintptr_t end)
{
	for (uintptr_t page = (start + 4095) & ~(uintptr_t)4095; page + 4096 <= end; page += 4096) {
		unsigned i;

		for (i = 0; i < snapshot_count && snapshots[i].address != page; i++) {
		}
		if (i == SNAPSHOTS) {
			continue;
		}
		snapshot_count += i == snapshot_count;
		snapshots[i].address = page;
		memcpy(snapshots[i].bytes, (const void *)page, 4096);
	}
}
#define hakios_cache_flush test_cache_flush

static bool
in_memory(const void *table)
{
	for (unsigned i = 0; i < snapshot_count; i++) {
		if (snapshots[i].address == (vm_offset_t)table) {
			return memcmp(snapshots[i].bytes, table, 4096) == 0;
		}
	}
	return false;
}

static bool (*gen8_preempt_flag_reader)(void);

/* GICv3 SPI mock for Gen8 kgsl_3d0_irq (INTID 332) testing */
static bool test_gic_attach_fail;
static bool test_gic_attached;
static bool test_gic_masked = true;
static uint32_t test_gic_intid;
static unsigned test_gic_attaches, test_gic_detaches, test_gic_masks, test_gic_unmasks;
static void (*test_gic_handler)(void *, uint32_t);
static void *test_gic_ctx;

#ifndef KERN_NAME_EXISTS
#define KERN_NAME_EXISTS 13
#endif

kern_return_t
gic_v3_spi_attach(uint32_t intid, bool edge __unused, void (*handler)(void *, uint32_t), void *context)
{
	if (test_gic_attach_fail) {
		return KERN_FAILURE;
	}
	if (test_gic_attached && test_gic_intid == intid) {
		return KERN_NAME_EXISTS;
	}
	test_gic_attached = true;
	test_gic_intid = intid;
	test_gic_handler = handler;
	test_gic_ctx = context;
	test_gic_attaches++;
	return KERN_SUCCESS;
}

void
gic_v3_spi_mask(uint32_t intid __unused)
{
	test_gic_masked = true;
	test_gic_masks++;
}

void
gic_v3_spi_unmask(uint32_t intid __unused)
{
	test_gic_masked = false;
	test_gic_unmasks++;
}

void
gic_v3_spi_detach(uint32_t intid __unused)
{
	test_gic_attached = false;
	test_gic_handler = NULL;
	test_gic_detaches++;
}

uint64_t
gic_v3_spi_count(uint32_t intid __unused)
{
	return 0;
}

static kern_return_t
test_adreno_thread_start(thread_continue_t fn, void *arg, thread_t *thread)
{
	if (gen8_thread_start_hook_active && gen8_preempt_flag_reader != NULL) {
		gen8_preempt_on_at_thread_start = gen8_preempt_flag_reader();
	}
	if (gen8_fail_thread_start) {
		if (gen8_fail_clear_pseudo_ring_run) {
			/* Trigger CP HW fault (G8_CP_HW_FAULT_STATUS_PIPE = 0x8b3) on rollback clear-pseudo-regs ring_run() */
			*reg(G8_GPU + 4u * 0x08b3u) = 1u;
		}
		*thread = NULL;
		return KERN_FAILURE;
	}
	return kernel_thread_start(fn, arg, thread);
}

#pragma GCC diagnostic ignored "-Wformat"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#define KERNEL 1
#define HAKIOS_MMIO_TEST 1
#define kernel_thread_start test_adreno_thread_start
#include "board/board.c"
#include "board/adreno.c"
#include "board/adreno_gen8.c"
#include "board/adreno_gov.c"
#undef kernel_thread_start

static bool
read_gen8_preempt_on(void)
{
	return os_atomic_load(&gen8_preempt_on, acquire);
}

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

/* the test's phone with a GPU: its blocks where its SoC file has them, nothing said aloud waited for */
static void
phone(void)
{
	board = "phone-video";
	fake_delay_divisor = 100;
	adreno_gpu_profile = adreno_profile_for_board();
	CHECK(adreno_gpu_profile != NULL && blocks_of_board(), "the test's phone has a GPU and says where its blocks are");
	CHECK(adreno_gcc.phys == GCC && adreno_gpucc.phys == GPUCC && adreno_gmu.phys == GMU && adreno_smmu.phys == SMMU,
	    "the model is where the phone's SoC file puts the blocks");
	pause_ms = 0;
	*reg(GCC + GCC_GPU_CFG_AHB_CBCR) = CBCR_ENABLE;         /* (step 3: the clock controller's registers answer) */
	*reg(SMMU + SMMU_IDR0) = 16;                            /* 16 stream match registers */
	*reg(SMMU + SMMU_IDR1) = 3u << 28 | 7;                  /* 16 pages of 4K before the contexts, 7 contexts */
}

/* ---- scenarios ---------------------------------------------------------------------------------- */

/*
 * A panic's quiesce with the core's second stream sent through context 0 (adreno_stream1=1, the
 * default): that stream is sent to fault too, before context 0 stops translating
 */
static void
quiesce_second_stream(void)
{
	phone();
	adreno_need(&adreno_smmu);
	adreno_smmu_page = 0x1000;
	adreno_smmu_pages = 16;
	adreno_core_space_is_on = adreno_second_stream_is_on = true;
	*reg(SMMU + SMMU_SMR(CORE_MATCH)) = SMMU_SMR_VALID | SMMU_STREAM_MASK << 16 | CORE_STREAM;
	*reg(SMMU + SMMU_SMR(SECOND_MATCH)) = SMMU_SMR_VALID | SMMU_STREAM_MASK << 16 | 1;
	*reg(SMMU + SMMU_S2CR(SECOND_MATCH)) = adreno_core_space.context;
	*reg(SMMU + adreno_smmu_context(&adreno_core_space) + SMMU_CB_SCTLR) = SMMU_SCTLR_ON | adreno_core_space.control;
	hakios_adreno_quiesce();

	int smr = written(SMMU + SMMU_SMR(SECOND_MATCH), 0, 0), s2cr = written(SMMU + SMMU_S2CR(SECOND_MATCH), SMMU_S2CR_FAULT, 0);
	int sctlr = written(SMMU + adreno_smmu_context(&adreno_core_space) + SMMU_CB_SCTLR, 0, 0);

	CHECK(*reg(SMMU + SMMU_SMR(SECOND_MATCH)) == 0 && *reg(SMMU + SMMU_S2CR(SECOND_MATCH)) == SMMU_S2CR_FAULT,
	    "the second stream matches nothing and faults: smr %#x, s2cr %#x", *reg(SMMU + SMMU_SMR(SECOND_MATCH)),
	    *reg(SMMU + SMMU_S2CR(SECOND_MATCH)));
	CHECK(sctlr >= 0 && smr >= 0 && s2cr >= 0 && smr < sctlr && s2cr < sctlr,
	    "before context 0's translation is off (writes %d, %d; sctlr %d)", smr, s2cr, sctlr);
	CHECK(*reg(SMMU + SMMU_SMR(CORE_MATCH)) == 0 && *reg(SMMU + SMMU_S2CR(CORE_MATCH)) == SMMU_S2CR_FAULT,
	    "and the core's own stream as before");
}

/* every table the SMMU can reach from the root is in memory as it is here, or is marked to go there with the next commit */
static unsigned
tables_not_in_memory(const struct gpu_space *space)
{
	unsigned missing = 0;

	for (uint32_t i = 0; i < space->table_count; i++) {
		const uint64_t *table = space->tables[i].table;
		bool reachable = table == space->root;

		for (uint32_t j = 0; j < space->table_count && !reachable; j++) {
			if (j != i && space->tables[j].table != NULL) {
				for (unsigned e = 0; e < 512; e++) {
					if ((space->tables[j].table[e] & 1) && (space->tables[j].table[e] & PTE_ADDRESS) == space->tables[i].phys) {
						reachable = true;
					}
				}
			}
		}
		if (reachable && !space->tables[i].changed && !in_memory(table)) {
			fprintf(stderr, "table %u (%p) is reached and neither in memory nor marked changed\n", i, (const void *)table);
			missing++;
		}
	}
	return missing;
}

/*
 * A mapping whose table at the last level cannot be made, after the one above it has been made and
 * linked into the root: that table, empty here, is not empty in memory until it is written out
 */
static void
map_fails_between_levels(void)
{
	static struct gpu_space space = { .name = "the test's", .context = 0 };

	phone();
	/* a page of the kernel's holds four tables: the root and two below it for the first page mapped, one more for the next */
	CHECK(space_map(&space, 0x01000000, 0x80000000, PTE_CORE), "the first page is mapped");
	CHECK(space.table_count == 3 && allocations == 1, "with three tables of one page (%u, %u)", space.table_count, allocations);
	space_commit(&space);
	CHECK(tables_not_in_memory(&space) == 0, "all three in memory");
	fail_allocation = 2;
	CHECK(!space_map(&space, 0x40000000, 0x80001000, PTE_CORE), "a page a gigabyte on is not, there being no memory");
	CHECK(space.table_count == 4, "a table below the root was made before (%u)", space.table_count);
	CHECK(tables_not_in_memory(&space) == 0, "what the SMMU can reach is in memory or goes there with the next commit");
	space_commit(&space);
	CHECK(tables_not_in_memory(&space) == 0 && in_memory(space.tables[3].table), "and after that commit, in memory");
}

/* hakios_gpu_unmap() of addresses nothing was mapped at: no tables are made for them */
static void
unmap_makes_no_tables(void)
{
	phone();
	CHECK(hakios_gpu_map(0x01000000, 0x80000000, false), "a page is mapped");
	CHECK(adreno_core_space.table_count == 3, "with three tables (%u)", adreno_core_space.table_count);
	hakios_gpu_unmap(0x40000000, 0x10000);
	CHECK(adreno_core_space.table_count == 3, "an unmap where nothing was mapped makes none (%u tables)", adreno_core_space.table_count);
	CHECK(adreno_core_space.root[1] == 0, "nor an entry in the root for them: %#llx", (unsigned long long)adreno_core_space.root[1]);
	hakios_gpu_unmap(0x01200000, 0x1000);
	CHECK(adreno_core_space.table_count == 3, "nor where the level above has a table and the level below none (%u)",
	    adreno_core_space.table_count);
	hakios_gpu_unmap(0x01000000, 0x1000);
	CHECK(adreno_core_space.table_count == 3 && adreno_core_space.tables[2].table[0] == 0, "the page mapped is unmapped (%#llx)",
	    (unsigned long long)adreno_core_space.tables[2].table[0]);
	allocations = 0;
	fail_allocation = 0;
	hakios_gpu_unmap(0x7f00000000ull, 0x4000);
	CHECK(allocations == 0, "and no memory was asked for (%u)", allocations);
}

/*
 * The next kernel's step 4 finds CX on with the GMU's clocks running: the register bus's clock reads
 * 0 in its control register, as on the phone, but measures running. The whole of the stop is done
 */
static void
stale_stop_measures_ahb(void)
{
	phone();
	adreno_step = adreno_newest_step = 4;
	*reg(GPUCC + GPUCC_CX_GDSCR) = GDSC_POWER_ON;
	*reg(GPUCC + GPUCC_CX_GMU_CBCR) = CBCR_ENABLE;
	*reg(GPUCC + GPUCC_HUB_AON_CBCR) = CBCR_ENABLE;
	*reg(GPUCC + GPUCC_AHB_CBCR) = 0;
	clock_runs[GPUCC_DEBUG_AHB] = true;
	*reg(SMMU + SMMU_SMR(0)) = SMMU_SMR_VALID | SMMU_STREAM_MASK << 16;
	*reg(SMMU + SMMU_SMR(1)) = SMMU_SMR_VALID | SMMU_STREAM_MASK << 16 | GMU_STREAM;
	*reg(SMMU + SMMU_SMR(2)) = SMMU_SMR_VALID | SMMU_STREAM_MASK << 16 | 1;
	CHECK(step_cx_power(), "step 4 goes on");
	CHECK(written(GMU + GMU_CM3_SYSRESET, 1, 0) >= 0, "the GMU's processor is put into reset: %s", log_text);
	for (uint32_t match = 0; match < 3; match++) {
		CHECK(written(SMMU + SMMU_SMR(match), 0, 0) >= 0 && written(SMMU + SMMU_S2CR(match), SMMU_S2CR_FAULT, 0) >= 0,
		    "stream table entry %u is taken away", match);
	}
	CHECK(!logged("the GMU's clocks are off"), "the clocks are not said to be off: %s", log_text);
	CHECK(*reg(GPUCC + GPUCC_CX_GDSCR) & GDSC_POWER_ON, "CX is on again for the steps");
}

/* ... and one whose register bus has no clock by measurement either: CX alone is switched off, nothing of the GMU touched */
static void
stale_stop_without_ahb(void)
{
	phone();
	adreno_step = adreno_newest_step = 4;
	*reg(GPUCC + GPUCC_CX_GDSCR) = GDSC_POWER_ON;
	*reg(GPUCC + GPUCC_CX_GMU_CBCR) = CBCR_ENABLE;
	*reg(GPUCC + GPUCC_HUB_AON_CBCR) = CBCR_ENABLE;
	CHECK(step_cx_power(), "step 4 goes on");
	CHECK(logged("the GMU's clocks are off"), "said: %s", log_text);
	CHECK(writes_to(GMU, GPUCC) == 0 && writes_to(SMMU, SMMU + 0x20000) == 0, "the GMU and the SMMU are not written");
	CHECK(written(GPUCC + GPUCC_CX_GDSCR, GDSC_POWER_ON | GDSC_SW_COLLAPSE, 0) >= 0, "CX is switched off first");
}

/*
 * The steps from 4 on (adreno_skip=0xe: the earlier ones read what the model does not have), on a phone whose GPU bus
 * clock does not come on: step 5 fails, after CX and the memory interconnect's clock were switched on by the run
 */
static void
steps_from_4(const char *arguments)
{
	phone();
	boot_args = arguments;
	*reg(GPUCC + GPUCC_CX_GDSCR) = GDSC_SW_COLLAPSE;
	*reg(GCC + GCC_GPU_SNOC_DVM_GFX_CBCR) = CBCR_OFF;      /* (stays off, and step 5 must have it) */
	hakios_adreno_init();
}

/* a step fails after CX was switched on (here 5; the same for 6 to 13): CX goes off again, and the clocks step 5 voted for */
static void
stop_after_cx(void)
{
	steps_from_4("adreno=5 adreno_skip=0xe adreno_watch=0 adreno_pause=0");
	CHECK(logged("step 5: FAILED") && written(GPUCC + GPUCC_CX_GDSCR, 0, 0) >= 0, "CX was switched on, and step 5 failed: %s",
	    log_text);
	CHECK(!(*reg(GPUCC + GPUCC_CX_GDSCR) & GDSC_POWER_ON), "CX is off at the end: %#x", *reg(GPUCC + GPUCC_CX_GDSCR));
	CHECK(!(*reg(GCC + GCC_GPU_MEMNOC_GFX_CBCR) & CBCR_ENABLE), "and the bus clock step 5 turned on");
}

/* a run that stops where adreno=N asked, before step 13, nothing failed: CX stays on, for the next kernel's adreno_only=N+1 */
static void
stop_as_asked_keeps_cx(void)
{
	steps_from_4("adreno=4 adreno_skip=0xe adreno_watch=0 adreno_pause=0");
	CHECK(logged("step 4: done") && !logged("FAILED"), "step 4 done: %s", log_text);
	CHECK(*reg(GPUCC + GPUCC_CX_GDSCR) & GDSC_POWER_ON, "CX is on at the end: %#x", *reg(GPUCC + GPUCC_CX_GDSCR));
}

/* ... and one that found CX on and could not switch it off: it is not switched off at the end either (it was not ours) */
static void
stop_with_cx_not_ours(void)
{
	phone();
	adreno_step = adreno_newest_step = 4;
	*reg(GPUCC + GPUCC_CX_GDSCR) = 0;
	*reg(GPUCC + GPUCC_CX_HW_CTRL) = GDSC_POWER_ON;         /* (on by the other register, which a collapse does not change here) */
	CHECK(step_cx_power(), "step 4 goes on with CX as it is");
	write_count = 0;
	gpu_block_stop();
	CHECK(writes_to(GPUCC, GPUCC + 0x9000) == 0, "nothing of the GPU's clock controller is written at the end");
}

/* the GMU's message queues, in memory of the test's */
static void
queues(void)
{
	phone();
	adreno_step = adreno_newest_step = 17;
	adreno_hfi = calloc(1, HFI_QUEUE_AT(HFI_QUEUES));
	for (unsigned i = 0; i < HFI_QUEUES; i++) {
		adreno_hfi->queue[i].words = HFI_QUEUE_WORDS;
	}
}

static void
answer(uint32_t *words, unsigned count)
{
	volatile uint32_t *data = (volatile uint32_t *)((vm_offset_t)adreno_hfi + HFI_QUEUE_AT(1));

	for (unsigned i = 0; i < count; i++) {
		data[adreno_hfi->queue[1].write % HFI_QUEUE_WORDS] = words[i];
		adreno_hfi->queue[1].write = (adreno_hfi->queue[1].write + 1) % HFI_QUEUE_WORDS;
	}
	adreno_hfi->queue[1].write = (adreno_hfi->queue[1].write + 3) / 4 * 4 % HFI_QUEUE_WORDS;
}

/* an answer of two words has no verdict: it is not a yes; one of three with a 0 in its third is */
static void
short_answer(void)
{
	uint32_t verdict = 0, two[2] = { HFI_ANSWER << 16 | 2 << 8 | HFI_PERF_TABLE, 5u << 20 },
	         three[3] = { HFI_ANSWER << 16 | 3 << 8 | HFI_PERF_TABLE, 6u << 20, 0 };
	bool answered;

	queues();
	answer(two, 2);
	answered = hfi_receive(1, 5, &verdict);
	CHECK(!(answered && verdict == 0), "an answer of two words is not taken for a yes (answered %d, verdict %#x)", answered,
	    verdict);
	CHECK(adreno_hfi->queue[1].read == adreno_hfi->queue[1].write, "it is read past");
	verdict = ~0u;
	answer(three, 3);
	CHECK(hfi_receive(1, 6, &verdict) && verdict == 0, "one of three words with a 0 is (verdict %#x)", verdict);
}

/* the GMU's report of an error: its text goes into the log without what is not a printable character */
static void
error_text(void)
{
	volatile uint32_t *data;
	uint32_t ignored = 0, message[8] = { HFI_ERROR | 8 << 8, 7u << 16 | 3 };

	queues();
	memcpy(&message[2], "\x1b[2Jbad\n\xff\x7fok", 13);
	data = (volatile uint32_t *)((vm_offset_t)adreno_hfi + HFI_QUEUE_AT(2));
	for (unsigned i = 0; i < 8; i++) {
		data[i] = message[i];
	}
	adreno_hfi->queue[2].write = 8;
	hfi_receive(2, ~0u, &ignored);
	CHECK(logged("THE GMU REPORTS AN ERROR: 7, 3, \"?[2Jbad???ok\""), "said, filtered: %s", log_text);
	CHECK(strchr(log_text, 0x1b) == NULL && strchr(log_text, 0x7f) == NULL && strchr(log_text, (char)0xff) == NULL,
	    "no escape, DEL or byte above 0x7e in the log");
}

/* a zap shader's header file of three bytes: refused, and no byte past its end is read (the sanitizers say so) */
static void
zap_header_short(void)
{
	uint8_t *file = malloc(3);
	uint64_t phys = 0;

	phone();
	memcpy(file, "\177EL", 3);
	image_data = file;
	image_size = 3;
	CHECK(!zap_header(&phys), "refused");
	CHECK(logged("that is not such a header"), "and said: %s", log_text);
	free(file);
}

/* display_probe=1 on an interface whose frame counter never holds still between two reads: it gives up, and does not hang */
static void
display_probe_bounded(void)
{
	phone();
	CHECK(display_layout_known(), "the test's phone has a display");
	*reg(GCC + GCC_DISP_AHB_CBCR) = CBCR_ENABLE;
	*reg(DISPCC + DISPCC_MDSS_CORE_GDSCR) = GDSC_POWER_ON;
	*reg(DISPCC + DISPCC_MDSS_AHB_CBCR) = CBCR_ENABLE;
	frames_run = true;
	display_probe();
	CHECK(frame_reads < 1000, "the frame counter was read %u times", frame_reads);
	CHECK(logged("the interface's counters"), "and the probe got to its end: %s", log_text);
}

/* ---- Gen8 (SM8850 / Adreno 840v2) synthetic harness and unit scenarios ----------------------------- */

static union {
	struct cmd_db_header header;
	uint8_t bytes[0x20000];
} gen8_cmd_db;

static void
gen8_cmd_db_build(uint32_t sh0_unit)
{
	static const uint16_t gfx_lvls[20] = {
		0x000, 0x032, 0x033, 0x034, 0x036, 0x038, 0x03c, 0x040, 0x04c, 0x050,
		0x080, 0x090, 0x0c0, 0x0e0, 0x100, 0x180, 0x1a0, 0x1b0, 0x1c0, 0x1c4,
	};
	static const uint16_t gmxc_lvls[18] = {
		0x000, 0x010, 0x032, 0x034, 0x038, 0x03c, 0x040, 0x050, 0x080, 0x090,
		0x0c0, 0x0e0, 0x100, 0x180, 0x1a0, 0x1b0, 0x1c0, 0x1c4,
	};
	static const uint16_t cx_lvls[13] = {
		0x000, 0x010, 0x038, 0x040, 0x080, 0x0c0, 0x100, 0x140, 0x180, 0x1a0, 0x1b0, 0x1c0, 0x1e0,
	};
	static const uint16_t mx_lvls[13] = {
		0x000, 0x010, 0x038, 0x040, 0x080, 0x0c0, 0x100, 0x140, 0x180, 0x1a0, 0x1c0, 0x1c4, 0x1c8,
	};
	uint8_t sh0_aux[8] = { (uint8_t)(sh0_unit), (uint8_t)(sh0_unit >> 8), (uint8_t)(sh0_unit >> 16),
	    (uint8_t)(sh0_unit >> 24), 64, 0, 1, 0 };
	uint8_t mc0_aux[8] = { 0x20, 0xdf, 0x50, 0x00, 16, 0, 0, 0 };
	uint8_t acv_aux[8] = { 1, 0, 0, 0, 0, 0, 13, 0 };
	uint8_t cn0_aux[8] = { 0xe0, 0x22, 0x02, 0x00, 4, 0, 5, 0 };
	struct {
		const char *name;
		uint32_t addr;
		const void *data;
		uint16_t len;
	} arcs[4] = {
		{ "gfx.lvl", 0x30050, gfx_lvls, sizeof(gfx_lvls) },
		{ "gmxc.lvl", 0x300d0, gmxc_lvls, sizeof(gmxc_lvls) },
		{ "cx.lvl", 0x30000, cx_lvls, sizeof(cx_lvls) },
		{ "mx.lvl", 0x30010, mx_lvls, sizeof(mx_lvls) },
	}, bcms[4] = {
		{ "SH0", 0x50004, sh0_aux, 8 },
		{ "MC0", 0x50000, mc0_aux, 8 },
		{ "ACV", 0x50068, acv_aux, 8 },
		{ "CN0", 0x50030, cn0_aux, 8 },
	};
	unsigned hdr_at = 0, dat_at = 0x800;

	memset(&gen8_cmd_db, 0, sizeof(gen8_cmd_db));
	gen8_cmd_db.header.magic[0] = 0xdb;
	gen8_cmd_db.header.magic[1] = 0x30;
	gen8_cmd_db.header.magic[2] = 0x03;
	gen8_cmd_db.header.magic[3] = 0x0c;

	/* Slave 0: ARC */
	gen8_cmd_db.header.slave[0].id = CMD_DB_ARC;
	gen8_cmd_db.header.slave[0].header_offset = (uint16_t)hdr_at;
	gen8_cmd_db.header.slave[0].data_offset = (uint16_t)dat_at;
	gen8_cmd_db.header.slave[0].count = 4;
	{
		struct cmd_db_entry *e = (struct cmd_db_entry *)(gen8_cmd_db.header.data + hdr_at);
		unsigned off = 0;

		for (unsigned i = 0; i < 4; i++) {
			memcpy(e[i].id, arcs[i].name, strlen(arcs[i].name));
			e[i].address = arcs[i].addr;
			e[i].length = arcs[i].len;
			e[i].offset = (uint16_t)off;
			memcpy(gen8_cmd_db.header.data + dat_at + off, arcs[i].data, arcs[i].len);
			off += arcs[i].len;
		}
		hdr_at += 4 * sizeof(struct cmd_db_entry);
		dat_at += off;
	}
	/* Slave 1: BCM */
	gen8_cmd_db.header.slave[1].id = CMD_DB_BCM;
	gen8_cmd_db.header.slave[1].header_offset = (uint16_t)hdr_at;
	gen8_cmd_db.header.slave[1].data_offset = (uint16_t)dat_at;
	gen8_cmd_db.header.slave[1].count = 4;
	{
		struct cmd_db_entry *e = (struct cmd_db_entry *)(gen8_cmd_db.header.data + hdr_at);
		unsigned off = 0;

		for (unsigned i = 0; i < 4; i++) {
			memcpy(e[i].id, bcms[i].name, strlen(bcms[i].name));
			e[i].address = bcms[i].addr;
			e[i].length = bcms[i].len;
			e[i].offset = (uint16_t)off;
			memcpy(gen8_cmd_db.header.data + dat_at + off, bcms[i].data, bcms[i].len);
			off += bcms[i].len;
		}
	}
	cmd_db = &gen8_cmd_db.header;
}

static struct adreno_board_profile gen8_test_profile;

static void
phone_gen8(void)
{
	static const uint32_t bin1_khz[18] = {
		160000, 191000, 222000, 282000, 342000, 382000, 422000, 461000, 500000,
		578000, 646000, 726000, 826000, 902000, 1000000, 1050000, 1100000, 1200000,
	};
	static const uint32_t bin1_lvl[18] = {
		0x32, 0x33, 0x34, 0x36, 0x38, 0x3c, 0x40, 0x4c, 0x50,
		0x80, 0x90, 0xc0, 0xe0, 0x100, 0x180, 0x1a0, 0x1b0, 0x1c0,
	};

	board = "phone-video";          /* provides non-NULL hakios_board() with cmd_db_size = 0x20000 */
	fake_delay_divisor = 100;
	pause_ms = 0;
	gen8_model_active = true;
	gen8_smmu_unsafe = false;
	memset(&gen8_test_profile, 0, sizeof(gen8_test_profile));
	gen8_test_profile.board = "infiniti-test";
	gen8_test_profile.model = "Adreno 840v2";
	gen8_test_profile.firmware_directory = "fw";
	gen8_test_profile.chip_id = 0x44050a01u;
	gen8_test_profile.gmem_bytes = 0x01200000u;
	gen8_test_profile.hang_cycles = 0x00cfffffu;
	gen8_test_profile.speed_fuse = 0x142u;
	gen8_test_profile.cpr_fuse = 0x9dcu;
	gen8_test_profile.highest_bank_bit = 16u;
	gen8_test_profile.zap_memory = G8_ZAP_PHYS;
	gen8_test_profile.zap_size = G8_ZAP_SIZE;
	gen8_test_profile.zap_must_authenticate = true;
	gen8_test_profile.is_gen8 = true;
	gen8_test_profile.speed_count = 19u;
	gen8_test_profile.default_speed = 3u;
	gen8_test_profile.speeds[0].khz = 0;
	gen8_test_profile.speeds[0].level = 0;
	for (unsigned i = 0; i < 18u; i++) {
		gen8_test_profile.speeds[i + 1u].khz = bin1_khz[i];
		gen8_test_profile.speeds[i + 1u].level = bin1_lvl[i];
	}
	adreno_gpu_profile = &gen8_test_profile;

	adreno_gcc.phys = GCC;         adreno_gcc.size = 0x80000;     adreno_gcc.base = GCC;
	adreno_gpu.phys = G8_GPU;      adreno_gpu.size = 0x40000;     adreno_gpu.base = G8_GPU;
	adreno_gbif.phys = G8_GPU + 4u * 0x3c00u; adreno_gbif.size = 0x1000; adreno_gbif.base = adreno_gbif.phys;
	adreno_gmu.phys = G8_GMU;      adreno_gmu.size = 0x68000;     adreno_gmu.base = G8_GMU;
	adreno_rscc.phys = G8_RSCC;    adreno_rscc.size = 0x10000;    adreno_rscc.base = G8_RSCC;
	adreno_gpucc.phys = G8_GPUCC;  adreno_gpucc.size = 0xa000;    adreno_gpucc.base = G8_GPUCC;
	adreno_cx_misc.phys = G8_CX_MISC; adreno_cx_misc.size = 0x2000; adreno_cx_misc.base = G8_CX_MISC;
	adreno_smmu.phys = G8_SMMU;    adreno_smmu.size = 0x40000;    adreno_smmu.base = G8_SMMU;
	adreno_qfprom.phys = G8_QFPROM; adreno_qfprom.size = 0x1000;  adreno_qfprom.base = G8_QFPROM;
	pdc.phys = 0;           pdc.base = 0;

	*reg(GCC + G8_GCC_GPU_CFG_AHB_CBCR) = CBCR_ENABLE;
	*reg(GCC + G8_GCC_QMIP_GPU_AHB_CBCR) = CBCR_ENABLE;
	*reg(G8_GPUCC + G8_GPUCC_CX_GDSCR) = GDSC_POWER_ON;
	*reg(G8_GPUCC + G8_GPUCC_CX_GMU_CBCR) = CBCR_ENABLE;
	*reg(G8_GPUCC + G8_GPUCC_HUB_CX_INT_CBCR) = CBCR_ENABLE;
	/* Real SM8850 silicon: hub_aon (0x93ec) and ahb (0x90bc) read back 0x08000000 (CBCR_ENABLE=0, CBCR_OFF=0) when on. */
	*reg(G8_GPUCC + G8_GPUCC_HUB_AON_CBCR) = 0x08000000u;
	*reg(G8_GPUCC + G8_GPUCC_AHB_CBCR) = 0x08000000u;
	*reg(G8_GPUCC + G8_GPUCC_SMMU_VOTE_CBCR) = CBCR_ENABLE;
	*reg(G8_SMMU + SMMU_IDR0) = 0x4c017e18u;        /* 24 SMRs (live SM8850 silicon) */
	*reg(G8_SMMU + SMMU_IDR1) = 0x40000015u;        /* 32 4K pages before contexts, 21 contexts (live SM8850 silicon) */
	*reg(G8_SMMU + SMMU_IDR2) = 0x00005511u;        /* IAS=1, OAS=1 (36-bit), UBS=5 (live SM8850 silicon) */
	*reg(G8_CX_MISC + G8_CX_MISC_SLICE_ENABLE) = 0x7u;
	gen8_cmd_db_build(0x0050df20u);
}

/* 1. Checked unified word -> gmu byte offset translation and OOB rejection */
static void
gen8_gmu_offset_bounds(void)
{
	uint32_t off = 0xdeadbeefu;

	phone_gen8();
	CHECK(g8_gmu_off(0x0dc00u, &off) && off == 0u, "start of gmu window: %#x", off);
	CHECK(g8_gmu_off(G8_GMU_ITCM_WORD, &off) && off == 0x36000u, "ITCM word 0x1b400 -> %#x", off);
	CHECK(g8_gmu_off(G8_GMU_CM3_SYSRESET_W, &off) && off == 0x47000u, "CM3_SYSRESET -> %#x", off);
	CHECK(g8_gmu_off(G8_GMU_AHB_FENCE_STATUS_W, &off) && off == 0x57c4cu, "AHB_FENCE_STATUS -> %#x", off);
	CHECK(g8_gmu_off(0x27bffu, &off) && off == 0x67ffcu, "last valid word -> %#x", off);
	CHECK(!g8_gmu_off(0x0dbffu, &off), "word before gmu window rejected");
	CHECK(!g8_gmu_off(0x27c00u, &off), "word past end of gmu window rejected");
	CHECK(!g8_gmu_off(0x3fffffffu, &off), "high word rejected without overflow");
	CHECK(!g8_gmu_off(0xffffffffu, &off), "max u32 word rejected without overflow");
}

/* 2. Gen8 PERF_TABLE v1 packing across all 18 Bin 1 levels (>16 ARC entries) and CPR rev 0 promotion */
static void
gen8_perf_table_v1_and_cpr_rev0(void)
{
	uint32_t buf[128];
	unsigned words = 0;

	phone_gen8();
	gen8_cpr_rev = 1u;
	CHECK(gen8_build_perf_table(buf, 128, &words), "perf table builds with cpr_rev=1");
	CHECK(words == 5u + 19u * 3u + 2u + 5u * 2u, "exact dword count (%u)", words);
	CHECK(buf[2] == 1u && buf[3] == 19u && buf[4] == 3u, "v1 header: ver=%u num_gx=%u stride=%u", buf[2], buf[3], buf[4]);
	CHECK(buf[5] == 0u && buf[6] == 0xffffffffu && buf[7] == 0u, "GX[0] off entry");
	/* Level 1 (0x32): gfx=1, gmxc=2, mx=2 (rounds up 0x32 -> 0x38) */
	CHECK(buf[8] == ((0x32u << 16) | (2u << 8) | 1u), "GX[1] vote0=%#x", buf[8]);
	CHECK(buf[9] == (0xffffc000u | (2u << 8) | 0xffu), "GX[1] vote1=%#x", buf[9]);
	CHECK(buf[10] == 160000u, "GX[1] freq=%u", buf[10]);
	/* Level 16 (0x1a0 -> gfx index 16, gmxc index 14): proves >16 ARC table expansion works! */
	CHECK(buf[5 + 16 * 3] == ((0x1a0u << 16) | (14u << 8) | 16u), "GX[16] vote0=%#x", buf[5 + 16 * 3]);
	/* Level 18 (0x1c0 -> gfx index 18, gmxc index 16, mx index 10) */
	CHECK(buf[5 + 18 * 3] == ((0x1c0u << 16) | (16u << 8) | 18u), "GX[18] vote0=%#x", buf[5 + 18 * 3]);
	CHECK(buf[5 + 18 * 3 + 1] == (0xffffc000u | (10u << 8) | 0xffu), "GX[18] vote1=%#x", buf[5 + 18 * 3 + 1]);
	CHECK(buf[5 + 18 * 3 + 2] == 1200000u, "GX[18] freq=%u", buf[5 + 18 * 3 + 2]);
	/* CX section: 5 entries, stride 2 */
	CHECK(buf[62] == 5u && buf[63] == 2u, "CX header: num=%u stride=%u", buf[62], buf[63]);
	CHECK(buf[66] == ((0x38u << 16) | (2u << 8) | 2u) && buf[67] == 475000u, "CX[1]=%#x/%u", buf[66], buf[67]);

	/* Now test cpr_rev == 0: vlvl 0x32 and 0x33 must be promoted to 0x34 (gfx=3, gmxc=3) */
	gen8_cpr_rev = 0u;
	CHECK(gen8_build_perf_table(buf, 128, &words), "perf table builds with cpr_rev=0");
	CHECK(buf[8] == ((0x34u << 16) | (3u << 8) | 3u), "cpr_rev=0 promoted GX[1] (0x32->0x34): %#x", buf[8]);
	CHECK(buf[11] == ((0x34u << 16) | (3u << 8) | 3u), "cpr_rev=0 promoted GX[2] (0x33->0x34): %#x", buf[11]);
	CHECK(buf[14] == ((0x34u << 16) | (3u << 8) | 3u), "GX[3] stays 0x34: %#x", buf[14]);
}

/* 3. Gen8 640-byte BW table BCM packing, ACV threshold, and unit==0 fail-closed */
static void
gen8_bw_table_bcm_and_acv(void)
{
	struct hfi_bw_table bw;

	phone_gen8();
	CHECK(sizeof(bw) == 640u, "sizeof(hfi_bw_table) == 640");
	CHECK(gen8_build_bw_table(&bw), "BW table builds");
	CHECK(bw.levels == 12u && bw.ddr_commands == 3u && bw.cnoc_commands == 1u, "counts");
	CHECK(bw.ddr_wait == 0x7u && bw.cnoc_wait == 0x1u, "wait masks: ddr %#x cnoc %#x", bw.ddr_wait, bw.cnoc_wait);
	CHECK(bw.ddr_address[0] == 0x50004u && bw.ddr_address[1] == 0x50000u && bw.ddr_address[2] == 0x50068u &&
	    bw.cnoc_address[0] == 0x50030u, "BCM addresses");
	/* ACV fixed votes: lvl 0 -> 0x40000000, lvls 1..5 -> 0x60000000, lvls 6..11 -> 0x60000004 */
	CHECK(bw.ddr_data[0][2] == 0x40000000u, "ACV[0]=%#x", bw.ddr_data[0][2]);
	CHECK(bw.ddr_data[1][2] == 0x60000000u && bw.ddr_data[5][2] == 0x60000000u, "ACV[1,5]=%#x,%#x",
	    bw.ddr_data[1][2], bw.ddr_data[5][2]);
	CHECK(bw.ddr_data[6][2] == 0x60000004u && bw.ddr_data[11][2] == 0x60000004u, "ACV[6,11]=%#x,%#x",
	    bw.ddr_data[6][2], bw.ddr_data[11][2]);
	/* SH0/MC0 level 1 nonzero valid+commit vote and level 0 zero vote */
	CHECK(bw.ddr_data[0][0] == 0x40000000u && (bw.ddr_data[1][0] & 0x60000000u) == 0x60000000u &&
	    (bw.ddr_data[1][0] & 0x3fffu) > 0u, "SH0[0]=%#x SH0[1]=%#x", bw.ddr_data[0][0], bw.ddr_data[1][0]);
	CHECK((bw.cnoc_data[1][0] & 0x60000000u) == 0x60000000u && (bw.cnoc_data[1][0] & 0x3fffu) >= 1u,
	    "CN0[1]=%#x", bw.cnoc_data[1][0]);

	/* OPP frequency -> DDR bus index curve (phone.dts qcom,gpu-pwrlevels-1) */
	CHECK(gen8_bw_idx_for_khz(160000u) == 1u && gen8_bw_idx_for_khz(222000u) == 1u, "low OPPs -> DDR idx 1");
	CHECK(gen8_bw_idx_for_khz(282000u) == 2u && gen8_bw_idx_for_khz(382000u) == 2u, "282..382 MHz -> DDR idx 2");
	CHECK(gen8_bw_idx_for_khz(422000u) == 3u && gen8_bw_idx_for_khz(578000u) == 3u, "422..578 MHz -> DDR idx 3");
	CHECK(gen8_bw_idx_for_khz(646000u) == 5u && gen8_bw_idx_for_khz(726000u) == 5u, "646..726 MHz -> DDR idx 5");
	CHECK(gen8_bw_idx_for_khz(826000u) == 7u && gen8_bw_idx_for_khz(902000u) == 7u, "826..902 MHz -> DDR idx 7");
	CHECK(gen8_bw_idx_for_khz(1000000u) == 9u && gen8_bw_idx_for_khz(1050000u) == 9u, "1000..1050 MHz -> DDR idx 9");
	CHECK(gen8_bw_idx_for_khz(1100000u) == 11u && gen8_bw_idx_for_khz(1200000u) == 11u, "1100..1200 MHz -> DDR idx 11");

	/* BCM with unit == 0 must fail cleanly (no division by zero) */
	gen8_cmd_db_build(0u);
	CHECK(!gen8_build_bw_table(&bw), "SH0 unit==0 rejected cleanly");
}

/* 4. Gen8 GMU firmware parser: unaligned metadata blocks, ICACHE/TCM load, overlap & truncation checks */
static void
gen8_gmu_fw_parser_unaligned_and_overlap(void)
{
	uint8_t fw[1024];
	size_t pos = 0;
	struct gmu_firmware_block b;
	uint32_t itcm_words[2] = { 0x11223344u, 0x55667788u };
	uint32_t icache_words[2] = { 0xaabbccddu, 0xeeff0011u };
	uint32_t dtcm_words[2] = { 0x13579bdfu, 0x2468ace0u };

	phone_gen8();
	adreno_step = adreno_newest_step = 13;
	memset(fw, 0, sizeof(fw));
	/* Block 0: unaligned 1-byte metadata tag (shifts all subsequent headers to odd offsets!) */
	b = (struct gmu_firmware_block){ 0, 1, 2, 0 };
	memcpy(fw + pos, &b, sizeof(b)); pos += sizeof(b);
	fw[pos++] = 0xaa;
	/* Block 1: unaligned 2-byte metadata tag */
	b = (struct gmu_firmware_block){ 0, 2, 3, 0 };
	memcpy(fw + pos, &b, sizeof(b)); pos += sizeof(b);
	fw[pos++] = 0xbb; fw[pos++] = 0xcc;
	/* Block 2: ITCM prealloc (ignored for DDR) */
	b = (struct gmu_firmware_block){ 0x00000000u, 0, GMU_FIRMWARE_NEEDS, 0x100 };
	memcpy(fw + pos, &b, sizeof(b)); pos += sizeof(b);
	/* Block 3: ICACHE prealloc at 0x00004000 */
	b = (struct gmu_firmware_block){ 0x00004000u, 0, GMU_FIRMWARE_NEEDS, 0x2000 };
	memcpy(fw + pos, &b, sizeof(b)); pos += sizeof(b);
	/* Block 4: Uncacheable prealloc at 0x60000000 */
	b = (struct gmu_firmware_block){ 0x60000000u, 0, GMU_FIRMWARE_NEEDS_KEPT, 0x1000 };
	memcpy(fw + pos, &b, sizeof(b)); pos += sizeof(b);
	/* Block 5: DATA -> ITCM 0x00000000 */
	b = (struct gmu_firmware_block){ 0x00000000u, sizeof(itcm_words), GMU_DATA_TYPE_GEN8, GMU_DATA_TYPE_GEN8 };
	memcpy(fw + pos, &b, sizeof(b)); pos += sizeof(b);
	memcpy(fw + pos, itcm_words, sizeof(itcm_words)); pos += sizeof(itcm_words);
	/* Block 6: DATA -> ICACHE DDR 0x00004000 */
	b = (struct gmu_firmware_block){ 0x00004000u, sizeof(icache_words), GMU_DATA_TYPE_GEN8, GMU_DATA_TYPE_GEN8 };
	memcpy(fw + pos, &b, sizeof(b)); pos += sizeof(b);
	memcpy(fw + pos, icache_words, sizeof(icache_words)); pos += sizeof(icache_words);
	/* Block 7: DATA -> DTCM 0x10007f98 */
	b = (struct gmu_firmware_block){ 0x10007f98u, sizeof(dtcm_words), GMU_DATA_TYPE_GEN8, GMU_DATA_TYPE_GEN8 };
	memcpy(fw + pos, &b, sizeof(b)); pos += sizeof(b);
	memcpy(fw + pos, dtcm_words, sizeof(dtcm_words)); pos += sizeof(dtcm_words);

	image_data = fw;
	image_size = pos;
	CHECK(step_gmu_space(), "step_gmu_space succeeds on unaligned Gen8 GMU firmware");
	CHECK(adreno_gmu_block_count == 2u && adreno_gmu_blocks[0].address == 0x4000u && adreno_gmu_blocks[1].address == 0x60000000u,
	    "preallocs mapped (%u blocks)", adreno_gmu_block_count);
	CHECK(adreno_gmu_hfi.address == GMU_HFI_ADDRESS_GEN8 && adreno_gmu_log.address == GMU_LOG_ADDRESS_GEN8 &&
	    adreno_gmu_vrb.address == GMU_VRB_ADDRESS_GEN8, "HFI/log/VRB mapped at Gen8 IOVAs");
	/* Verify Gen8 ACTLR=0x32b and TCR2 OAS=1 (from IDR2=0x5511 bits [7:4]) written on CB1 */
	CHECK(*reg(G8_SMMU + adreno_smmu_context(&adreno_gmu_space) + SMMU_CB_ACTLR) == SMMU_ACTLR_QSMMU500_GPU, "CB1 ACTLR=0x32b");
	CHECK(*reg(G8_SMMU + adreno_smmu_context(&adreno_gmu_space) + SMMU_CB_TCR2) == SMMU_TCR2_PA(1u), "CB1 TCR2 OAS=1");
	CHECK(*reg(G8_SMMU + SMMU_SMR(GMU_MATCH)) == (SMMU_SMR_VALID | GMU_STREAM), "CB1 SMR mask=0");

	adreno_step = adreno_newest_step = 14;
	CHECK(step_gmu_firmware(), "step_gmu_firmware loads and verifies ITCM/DTCM/ICACHE");
	CHECK(g8_gmu_rd(G8_GMU_ITCM_WORD) == itcm_words[0] && g8_gmu_rd(G8_GMU_ITCM_WORD + 1u) == itcm_words[1],
	    "ITCM MMIO words written");
	CHECK(g8_gmu_rd(G8_GMU_DTCM_WORD + (0x3f98u >> 2)) == dtcm_words[0], "DTCM MMIO word written");
	CHECK(memcmp((const void *)adreno_gmu_blocks[0].memory, icache_words, sizeof(icache_words)) == 0, "ICACHE DDR written");

	/* Negative: prealloc overlapping HFI (0x60004000) must be rejected */
	b = (struct gmu_firmware_block){ 0x60003000u, 0, GMU_FIRMWARE_NEEDS_KEPT, 0x2000 };
	memcpy(fw, &b, sizeof(b));
	image_size = sizeof(b);
	CHECK(!step_gmu_space(), "prealloc overlapping HFI 0x60004000 rejected");

	/* Negative: truncated block payload rejected */
	b = (struct gmu_firmware_block){ 0x00004000u, 0x100, GMU_DATA_TYPE_GEN8, GMU_DATA_TYPE_GEN8 };
	memcpy(fw, &b, sizeof(b));
	image_size = sizeof(b) + 4u;
	CHECK(!step_gmu_space(), "truncated GMU firmware rejected");
}

/* 5. Gen8 unified ELF32 MBN zap loader: exact SCM ordering and fail-closed before touching carveout */
static uint64_t fail_scm_fn;
static bool test_zap_cold_boot;
static bool test_zap_second_shutdown_fail;
static unsigned test_zap_shutdown_calls;
static int
gen8_zap_scm_hook(uint64_t function, uint64_t arguments __unused, uint64_t a0 __unused, uint64_t a1 __unused,
    uint64_t a2 __unused, uint64_t a3 __unused, uint64_t *answer)
{
	if (test_zap_cold_boot && function == (SCM_64 | SCM_SIP | SCM_PAS_SHUTDOWN)) {
		test_zap_shutdown_calls++;
		if (test_zap_shutdown_calls == 1u) {
			*answer = 0;
			return G8_TZ_PIL_NOT_INITIALIZED;
		}
		if (test_zap_second_shutdown_fail) {
			*answer = 0;
			return -1;
		}
		*answer = 0;
		return 0;
	}
	if (fail_scm_fn != 0 && function == fail_scm_fn) {
		*answer = 0xdead0001ull;
		return -1;
	}
	*answer = 0;
	return 0;
}

static void
build_synthetic_mbn(uint8_t *mbn, size_t total_sz)
{
	struct elf32_phdr_qcom ph[3];
	uint32_t phoff = 52u;
	uint16_t phentsize = 32u, phnum = 3u;

	memset(mbn, 0, total_sz);
	memcpy(mbn, "\177ELF\1\1\1", 7);
	memcpy(mbn + 28, &phoff, 4);
	memcpy(mbn + 42, &phentsize, 2);
	memcpy(mbn + 44, &phnum, 2);
	memset(ph, 0, sizeof(ph));
	/* PHDR[0]: ELF header + 3 PHDRs (52 + 96 = 148 = 0x94) */
	ph[0].type = 0; ph[0].offset = 0; ph[0].filesz = 0x94u; ph[0].flags = 0x07000000u;
	/* PHDR[1]: PT_LOAD code at offset 0x400, paddr 0x1000, size 0x100 */
	ph[1].type = 1; ph[1].offset = 0x400u; ph[1].vaddr = 0x1000u; ph[1].paddr = 0x1000u;
	ph[1].filesz = 0x100u; ph[1].memsz = 0x100u; ph[1].flags = 0x08000007u;
	/* PHDR[2]: hash segment at offset 0x600, size 0x80 */
	ph[2].type = 0; ph[2].offset = 0x600u; ph[2].filesz = 0x80u; ph[2].memsz = 0x80u; ph[2].flags = 0x02000000u;
	memcpy(mbn + phoff, ph, sizeof(ph));
	for (unsigned i = 0; i < 0x100u; i++) {
		mbn[0x400u + i] = (uint8_t)(0xa0u + (i & 0x1fu));
	}
	for (unsigned i = 0; i < 0x80u; i++) {
		mbn[0x600u + i] = (uint8_t)(0x50u + (i & 0x0fu));
	}
}

static void
gen8_zap_mbn_order_and_fail_closed(void)
{
	uint8_t mbn[0x800];

	phone_gen8();
	build_synthetic_mbn(mbn, sizeof(mbn));
	image_data = mbn;
	image_size = sizeof(mbn);
	adreno_core_is_on = true;
	adreno_step = adreno_newest_step = 19;
	test_scm_hook = gen8_zap_scm_hook;

	/* Step 19 on Gen8: failed PAS_SHUTDOWN(13) MUST fail closed and keep zap_is_loaded=true so step 20 cannot touch TSB */
	memset(test_zap_buf, 0xee, sizeof(test_zap_buf));
	test_zap_mapped = false;
	test_zap_cold_boot = false;
	test_zap_second_shutdown_fail = false;
	test_zap_shutdown_calls = 0;
	scm_calls = 0;
	fail_scm_fn = SCM_64 | SCM_SIP | SCM_PAS_SHUTDOWN;
	CHECK(!step_zap_load(), "step 19 fails closed when PAS_SHUTDOWN(13) fails");
	CHECK(adreno_zap_is_loaded && scm_calls == 1u, "zap_is_loaded remains conservatively true after PAS_SHUTDOWN failure");
	adreno_core_space_is_on = true;
	adreno_step = adreno_newest_step = 20;
	write_count = 0;
	CHECK(!step_core_start(), "step 20 refuses TSB writes after step 19 PAS_SHUTDOWN failure");
	CHECK(written(G8_GPU + GPU_WORD(G8_RBBM_SECVID_TSB_CNTL), 0u, 0) < 0, "TSB untouched after PAS_SHUTDOWN failure");
	adreno_core_space_is_on = false;
	adreno_step = adreno_newest_step = 19;

	/* Step 19 on Gen8 cold boot (-0x300048): probes PAS_INIT_IMAGE(13) + requires confirmed PAS_SHUTDOWN(13) == 0 */
	memset(test_zap_buf, 0xee, sizeof(test_zap_buf));
	test_zap_mapped = false;
	test_zap_cold_boot = true;
	test_zap_second_shutdown_fail = false;
	test_zap_shutdown_calls = 0;
	scm_calls = 0;
	fail_scm_fn = 0;
	CHECK(step_zap_load(), "step 19 succeeds on cold boot (-0x300048) after PAS_INIT_IMAGE + PAS_SHUTDOWN confirm");
	CHECK(!adreno_zap_is_loaded && !test_zap_mapped && scm_calls == 3u &&
	    scm_log[0].function == (SCM_64 | SCM_SIP | SCM_PAS_SHUTDOWN) &&
	    scm_log[1].function == (SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE) &&
	    scm_log[2].function == (SCM_64 | SCM_SIP | SCM_PAS_SHUTDOWN),
	    "cold boot ran PAS_SHUTDOWN -> PAS_INIT_IMAGE -> PAS_SHUTDOWN without mapping carveout (calls=%u)", scm_calls);

	/* Cold boot (-0x300048) where follow-up PAS_SHUTDOWN(13) STILL fails -> MUST fail closed and block TSB */
	test_zap_cold_boot = true;
	test_zap_second_shutdown_fail = true;
	test_zap_shutdown_calls = 0;
	scm_calls = 0;
	fail_scm_fn = 0;
	CHECK(!step_zap_load(), "step 19 fails closed if cold-boot follow-up PAS_SHUTDOWN(13) fails");
	CHECK(adreno_zap_is_loaded, "zap_is_loaded set true when cold-boot follow-up PAS_SHUTDOWN fails");

	/* Cold boot (-0x300048) where PAS_INIT_IMAGE(13) fails -> MUST fail closed and block TSB */
	test_zap_cold_boot = true;
	test_zap_second_shutdown_fail = false;
	test_zap_shutdown_calls = 0;
	scm_calls = 0;
	fail_scm_fn = SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE;
	CHECK(!step_zap_load(), "step 19 fails closed if cold-boot PAS_INIT_IMAGE(13) probe fails");
	CHECK(adreno_zap_is_loaded && scm_calls == 2u, "stopped immediately after PAS_INIT_IMAGE failure (calls=%u)", scm_calls);
	test_zap_cold_boot = false;
	test_zap_second_shutdown_fail = false;
	test_zap_shutdown_calls = 0;

	/* Step 19 on Gen8 warm boot: unloads stale zap + verifies MBN, deferring PAS_AUTH_AND_RESET until step 21 */
	memset(test_zap_buf, 0xee, sizeof(test_zap_buf));
	test_zap_mapped = false;
	scm_calls = 0;
	fail_scm_fn = 0;
	CHECK(step_zap_load(), "step 19 verifies MBN and defers auth on Gen8");
	CHECK(!adreno_zap_is_loaded && !test_zap_mapped && scm_calls == 1u &&
	    scm_log[0].function == (SCM_64 | SCM_SIP | SCM_PAS_SHUTDOWN) && scm_log[0].a0 == PAS_GPU,
	    "step 19 only called PAS_SHUTDOWN(13) without authenticating or mapping carveout (calls=%u)", scm_calls);

	/* First: fail PAS_MEM_SETUP in gen8_zap_load_now -> must fail closed AND NEVER map or touch carveout */
	memset(test_zap_buf, 0xee, sizeof(test_zap_buf));
	test_zap_mapped = false;
	scm_calls = 0;
	fail_scm_fn = SCM_64 | SCM_SIP | SCM_PAS_MEM_SETUP;
	CHECK(!gen8_zap_load_now(), "PAS_MEM_SETUP failure fails closed when zap_must_authenticate=true");
	CHECK(!test_zap_mapped && test_zap_buf[0] == 0xee, "carveout NOT mapped or touched before PAS_MEM_SETUP succeeds");

	/* Second: all SCM calls succeed -> verify strict order and payload copy */
	memset(test_zap_buf, 0xee, sizeof(test_zap_buf));
	test_zap_mapped = false;
	scm_calls = 0;
	fail_scm_fn = 0;
	CHECK(gen8_zap_load_now(), "valid unified MBN zap loads cleanly");
	CHECK(scm_calls == 4u, "4 SCM calls made (%u)", scm_calls);
	CHECK(scm_log[0].function == (SCM_64 | SCM_SIP | SCM_PAS_SHUTDOWN) && scm_log[0].a0 == PAS_GPU, "1: PAS_SHUTDOWN(13)");
	CHECK(scm_log[1].function == (SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE) && scm_log[1].a0 == PAS_GPU &&
	    !scm_log[1].zap_mapped_before, "2: PAS_INIT_IMAGE(13) before carveout");
	CHECK(scm_log[2].function == (SCM_64 | SCM_SIP | SCM_PAS_MEM_SETUP) && scm_log[2].a0 == PAS_GPU &&
	    scm_log[2].a1 == G8_ZAP_PHYS && scm_log[2].a2 == 0x1000u && !scm_log[2].zap_mapped_before,
	    "3: PAS_MEM_SETUP(13, 0x9959a000, 0x1000) before carveout");
	CHECK(scm_log[3].function == (SCM_64 | SCM_SIP | SCM_PAS_AUTH_AND_RESET) && scm_log[3].a0 == PAS_GPU &&
	    scm_log[3].zap_mapped_before && test_zap_mapped_at_scm == 3u && test_zap_mapped_size == 0x1000u,
	    "4: carveout mapped with setup_size=0x1000 between PAS_MEM_SETUP and PAS_AUTH_AND_RESET (size=%#lx)",
	    (unsigned long)test_zap_mapped_size);
	CHECK(memcmp(test_zap_buf, mbn + 0x400u, 0x100u) == 0 && test_zap_buf[0x100u] == 0u,
	    "PT_LOAD copied to carveout+0 and remainder zeroed");
	/* Verify reconstructed metadata = PHDR[0] || PHDR[2] at scm_log[1].a1 */
	CHECK(memcmp((const void *)(uintptr_t)scm_log[1].a1, mbn, 0x94u) == 0 &&
	    memcmp((const uint8_t *)(uintptr_t)scm_log[1].a1 + 0x94u, mbn + 0x600u, 0x80u) == 0,
	    "metadata is PHDR[0] || hash segment");

	/* Third: PT_LOAD hash segment with paddr < min_paddr MUST be skipped (never wrap/write OOB!) */
	{
		struct elf32_phdr_qcom ph2;

		memcpy(&ph2, mbn + 52u + 2u * 32u, sizeof(ph2));
		ph2.type = 1u;          /* PT_LOAD, but flags[26:24] == 2 -> Qualcomm hash segment */
		ph2.paddr = 0u;         /* < min_paddr (0x1000); unfiltered copy would underflow dst! */
		memcpy(mbn + 52u + 2u * 32u, &ph2, sizeof(ph2));
		memset(test_zap_buf, 0xee, sizeof(test_zap_buf));
		test_zap_mapped = false;
		scm_calls = 0;
		CHECK(gen8_zap_load_now(), "PT_LOAD hash segment skipped safely without OOB write");
		CHECK(memcmp(test_zap_buf, mbn + 0x400u, 0x100u) == 0 && test_zap_buf[0x100u] == 0u,
		    "only non-hash PT_LOAD copied into carveout");
	}
	/* Fourth: step_core_start MUST refuse to write RBBM_SECVID_TSB_* if zap is already authenticated */
	adreno_core_space_is_on = true;
	adreno_step = adreno_newest_step = 20;
	write_count = 0;
	CHECK(!step_core_start(), "step_core_start fails closed when zap_is_loaded is true");
	CHECK(written(G8_GPU + GPU_WORD(G8_RBBM_SECVID_TSB_CNTL), 0u, 0) < 0,
	    "RBBM_SECVID_TSB_CNTL NOT touched while zap is loaded");
}

/* Mock GMU doorbell hook: consumes Q0 request and enqueues bit-19-flipped ACK in Q1 WITHOUT asserting INTR_INFO bit 0. */
static void
gen8_mock_hfi_ack_without_irq(void)
{
	volatile struct hfi_queue *q0 = &adreno_hfi->queue[0];
	volatile uint32_t *d0 = (volatile uint32_t *)((vm_offset_t)adreno_hfi + HFI_QUEUE_AT(0));

	while (q0->read != q0->write) {
		uint32_t at = q0->read % HFI_QUEUE_WORDS;
		uint32_t hdr = d0[at];
		uint32_t words = (hdr >> 8) & 0xffu;
		uint32_t ack[3] = { (HFI_ANSWER << 16) | (3u << 8) | (hdr & 0xffu), hdr ^ (1u << 19), 0 };

		q0->read = (at + ((words + 3u) / 4u) * 4u) % HFI_QUEUE_WORDS;
		answer(ack, 3);
	}
}

/* 6. Gen8 HFI bit-19-tolerant ACK matching, Q1 direct polling with bit 0 masked, and top-bit OOB set/ack/clear */
static void
gen8_hfi_ack_bit19_and_oob_topbits(void)
{
	uint32_t sent_hdr = (HFI_PERF_TABLE_GEN8 & 0xffu) | (10u << 8) | (0u << 16) | (7u << 20);
	uint32_t ack_bit19[3] = { (HFI_ANSWER << 16) | (3u << 8) | HFI_PERF_TABLE_GEN8, sent_hdr ^ (1u << 19), 0 };
	uint32_t ack_wrong_id[3] = { (HFI_ANSWER << 16) | (3u << 8) | HFI_START, sent_hdr ^ 1u, 0 };
	uint32_t verdict = ~0u;

	phone_gen8();
	adreno_step = adreno_newest_step = 17;
	adreno_hfi = calloc(1, HFI_QUEUE_AT(HFI_QUEUES));
	for (unsigned i = 0; i < HFI_QUEUES; i++) {
		adreno_hfi->queue[i].words = HFI_QUEUE_WORDS;
	}
	answer(ack_wrong_id, 3);
	CHECK(!adreno_hfi_receive_match(1, 7, sent_hdr, true, &verdict), "mismatched msg_id rejected");
	answer(ack_bit19, 3);
	CHECK(adreno_hfi_receive_match(1, 7, sent_hdr, true, &verdict) && verdict == 0,
	    "ACK with bit 19 flipped accepted with verdict 0");

	/* End-to-end hfi_send() + step_core_power() with INTR_INFO bit 0 = 0 (masked by 0xffff7ff9) and adreno_speed=18 */
	*reg(G8_GMU + (G8_GMU_GMU2HOST_INTR_INFO_W * 4u - (G8_GMU - G8_GPU))) = 0;
	*reg(G8_GMU + (G8_GMU_PWR_CLK_STATUS_W * 4u - (G8_GMU - G8_GPU))) = 0;
	gen8_hfi_doorbell_hook = gen8_mock_hfi_ack_without_irq;
	gen8_oob_auto_ack = true;
	adreno_gmu_talks = true;
	boot_args = "adreno_speed=18";
	CHECK(step_core_power(), "Gen8 step_core_power succeeds via Q1 direct polling with MSGQ IRQ bit 0 masked");
	CHECK(adreno_core_khz == 1200000u && gen8_active_perf_idx == 18u && gen8_active_bw_vote == 0xffff000bu,
	    "1200 MHz OPP selected DDR bus idx 11 (khz=%u idx=%u bw=%#x)", adreno_core_khz, gen8_active_perf_idx,
	    gen8_active_bw_vote);
	gen8_hfi_doorbell_hook = NULL;
	boot_args = "";

	/* OOB top-bit set/ack/clear verification */
	gen8_oob_auto_ack = true;
	write_count = 0;
	CHECK(g8_oob_set(G8_OOB_BOOT_SLUMBER), "OOB_BOOT_SLUMBER granted");
	CHECK(written(G8_GMU + (G8_GMU_HOST2GMU_INTR_SET_W * 4u - (G8_GMU - G8_GPU)), 1u << 30, 0) >= 0,
	    "OOB_BOOT_SLUMBER wrote bit 30 to 0x1f994");
	CHECK(written(G8_GMU + (G8_GMU_GMU2HOST_INTR_CLR_W * 4u - (G8_GMU - G8_GPU)), 1u << 31, 0) >= 0,
	    "OOB_BOOT_SLUMBER cleared ACK bit 31 on 0x1f991");
	g8_oob_clear(G8_OOB_BOOT_SLUMBER);
	CHECK(written(G8_GMU + (G8_GMU_HOST2GMU_INTR_SET_W * 4u - (G8_GMU - G8_GPU)), 1u << 31, 0) >= 0,
	    "OOB_BOOT_SLUMBER clear wrote bit 31 to 0x1f994");
	CHECK(g8_oob_set_bit(G8_OOB_GPU_SET) == (1u << 28) && g8_oob_clr_bit(G8_OOB_GPU_SET) == (1u << 29) &&
	    g8_oob_ack_bit(G8_OOB_GPU_SET) == (1u << 30), "OOB_GPU_SET bits 28/29/30");
	free((void *)(uintptr_t)adreno_hfi);
}

/* 7. Gen8 pwrup_reglist patching (73/48/57 counts) and fenced WPTR retry */
static void
gen8_pwrup_reglist_and_fenced_wptr(void)
{
	uint8_t page[4096];
	uint32_t *words = (uint32_t *)page;

	phone_gen8();
	gen8_first_slice = 0;
	adreno_core_pwrup.memory = (vm_offset_t)page;
	adreno_core_pwrup.size = sizeof(page);
	*reg(G8_GPU + GPU_WORD(0x440)) = 0x12345678u;
	*reg(G8_GPU + GPU_WORD(0xae6b)) = 0x87654321u;
	*reg(G8_GPU + GPU_WORD(0x8600)) = 0xdeadbeefu;

	CHECK(gen8_patch_pwrup_reglist(), "gen8_patch_pwrup_reglist succeeds");
	CHECK(page[0x0c] == 73u && page[0x0d] == 48u, "ifpc=%u dyn=%u", page[0x0c], page[0x0d]);
	CHECK((uint16_t)(page[0x0e] | ((uint16_t)page[0x0f] << 8)) == 57u, "ext_count=%u (expected 57)",
	    (unsigned)(page[0x0e] | ((unsigned)page[0x0f] << 8)));
	CHECK(words[4] == 0x440u && words[5] == 0x12345678u, "first ifpc entry");
	CHECK(words[4 + 73 * 2] == 0xae6bu && words[4 + 73 * 2 + 1] == 0x87654321u, "first dyn entry");
	CHECK(words[4 + (73 + 48) * 2] == (1u << 12) && words[4 + (73 + 48) * 2 + 1] == 0x8600u &&
	    words[4 + (73 + 48) * 2 + 2] == 0xdeadbeefu, "first ext triple");
	CHECK(*reg(G8_GPU + GPU_WORD(G8_CP_APERTURE_CNTL_HOST)) == 0u, "default aperture restored");
	/* Ensure pipes 3, 4, 5 were never selected in ext list */
	for (unsigned i = 0; i < 57u; i++) {
		uint32_t p = words[4 + (73 + 48) * 2 + i * 3] >> 12;

		CHECK(p != 3u && p != 4u && p != 5u, "disabled pipe %u skipped", p);
	}

	/* Fenced WPTR write: retries while bit 0 is set without host write to AHB_FENCE_STATUS_CLR (msm_kgsl.ko:gen8_fenced_write) */
	gen8_fence_drop_reads = 3;
	gen8_fence_drop_mask = 0;
	write_count = 0;
	CHECK(g8_fenced_write(G8_CP_RB_WPTR, 10u, 1u), "g8_fenced_write succeeds after 3 retries");
	{
		unsigned wptr_writes = 0, clr_writes = 0;
		const vm_offset_t wptr_addr = G8_GPU + GPU_WORD(G8_CP_RB_WPTR);
		const vm_offset_t clr_addr = G8_GMU + (G8_GMU_AHB_FENCE_STATUS_CLR_W * 4u - (G8_GMU - G8_GPU));

		for (unsigned i = 0; i < write_count; i++) {
			if (writes[i].address == wptr_addr && writes[i].value == 10u) {
				wptr_writes++;
			} else if (writes[i].address == clr_addr) {
				clr_writes++;
			}
		}
		CHECK(wptr_writes == 4u && clr_writes == 0u && *reg(wptr_addr) == 10u,
		    "retried 4 WPTR writes (%u) with 0 host AHB_FENCE_STATUS_CLR writes (%u)", wptr_writes, clr_writes);
	}

	/* Gen8 single-ring hakios_gpu_submit emits the full BR/BV concurrent-binning wrapper */
	uint32_t rb_words[RING_WORDS];
	uint8_t scratch_page[4096];
	uint64_t ib_addr = 0x10000000ull;
	uint32_t ib_words = 16u;
	uint32_t fence;

	bzero(rb_words, sizeof(rb_words));
	bzero(scratch_page, sizeof(scratch_page));
	adreno_core_ring.memory = (vm_offset_t)rb_words;
	adreno_core_ring.size = sizeof(rb_words);
	adreno_core_scratch.memory = (vm_offset_t)scratch_page;
	adreno_core_scratch.size = sizeof(scratch_page);
	adreno_ring_at = adreno_ring_sent = 0;
	adreno_gpu_kept = true;
	adreno_gpu_gx_lost = false;
	*reg(G8_GMU + (G8_GMU_PWR_CLK_STATUS_W * 4u - (G8_GMU - G8_GPU))) = 0;
	*reg(G8_GPU + GPU_WORD(G8_CP_RB_RPTR)) = 0;
	fence = hakios_gpu_submit(&ib_addr, &ib_words, 1u);
	CHECK(fence == 1u && adreno_ring_at == 50u, "Gen8 hakios_gpu_submit (gpu_exact=1) returned fence=%u ring_at=%u (expected 50)",
	    fence, adreno_ring_at);
	/* 0..1: CP_THREAD_CONTROL(SYNC_THREADS | THREAD_BR) */
	CHECK(((rb_words[0] >> 16) & 0x7fu) == CP_THREAD_CONTROL && rb_words[1] == (G8_SYNC_THREADS | G8_THREAD_BR),
	    "Gen8 submit starts with SYNC_THREADS | THREAD_BR (%#x %#x)", rb_words[0], rb_words[1]);
	/* 2..5: ring_time(fence, 0) using G8_CP_ALWAYS_ON_COUNTER */
	CHECK(((rb_words[2] >> 16) & 0x7fu) == CP_REG_TO_MEM && (rb_words[3] & 0x3ffffu) == G8_CP_ALWAYS_ON_COUNTER,
	    "Gen8 ring_time(0) reads G8_CP_ALWAYS_ON_COUNTER (%#x %#x)", rb_words[2], rb_words[3]);
	/* 6..9: CP_THREAD_CONTROL(THREAD_BOTH), CP_SET_MARKER(IFPC_OFF) */
	CHECK(((rb_words[6] >> 16) & 0x7fu) == CP_THREAD_CONTROL && rb_words[7] == G8_THREAD_BOTH,
	    "Gen8 submit switches to THREAD_BOTH before IB1 (%#x %#x)", rb_words[6], rb_words[7]);
	CHECK(((rb_words[8] >> 16) & 0x7fu) == CP_SET_MARKER && rb_words[9] == G8_MARKER_IFPC_OFF,
	    "Gen8 submit emits IFPC_OFF before IB1 (%#x %#x)", rb_words[8], rb_words[9]);
	/* 10..13: CP_INDIRECT_BUFFER */
	CHECK(((rb_words[10] >> 16) & 0x7fu) == CP_INDIRECT_BUFFER && rb_words[11] == 0x10000000u &&
	    rb_words[12] == 0u && rb_words[13] == 16u, "Gen8 IB1 packet encoded");
	/* 14..15: G8_CP_SCRATCH_GLOBAL_REG(2) = fence */
	CHECK(((rb_words[14] >> 8) & 0x3ffffu) == G8_CP_SCRATCH_GLOBAL_REG(2) && rb_words[15] == fence,
	    "Gen8 submit writes G8_CP_SCRATCH_GLOBAL_REG(2)");
	/* 16..21: THREAD_BR + INV_DEPTH + INV_COLOR */
	CHECK(((rb_words[16] >> 16) & 0x7fu) == CP_THREAD_CONTROL && rb_words[17] == G8_THREAD_BR &&
	    rb_words[19] == EVENT_INVALIDATE_DEPTH && rb_words[21] == EVENT_INVALIDATE_COLOR,
	    "Gen8 submit invalidates CCU depth/color on THREAD_BR after IB1");
	/* 22..28: THREAD_BV + CACHE_CLEAN_TS -> G8_BV_FENCE_AT */
	CHECK(((rb_words[22] >> 16) & 0x7fu) == CP_THREAD_CONTROL && rb_words[23] == G8_THREAD_BV &&
	    ((rb_words[24] >> 16) & 0x7fu) == CP_EVENT_WRITE && rb_words[25] == G8_EVENT_CACHE_CLEAN_TS &&
	    rb_words[26] == CORE_SCRATCH_ADDRESS + G8_BV_FENCE_AT && rb_words[27] == 0u && rb_words[28] == fence,
	    "Gen8 submit emits BV CACHE_CLEAN_TS to G8_BV_FENCE_AT (%#x %#x)", rb_words[25], rb_words[26]);
	/* 29..35: THREAD_BR + CP_WAIT_TIMESTAMP(G8_BV_FENCE_AT) */
	CHECK(((rb_words[29] >> 16) & 0x7fu) == CP_THREAD_CONTROL && rb_words[30] == G8_THREAD_BR &&
	    ((rb_words[31] >> 16) & 0x7fu) == CP_WAIT_TIMESTAMP && rb_words[32] == 0u &&
	    rb_words[33] == CORE_SCRATCH_ADDRESS + G8_BV_FENCE_AT && rb_words[34] == 0u && rb_words[35] == fence,
	    "Gen8 submit waits on BV timestamp from THREAD_BR (%#x %#x)", rb_words[31], rb_words[33]);
	/* 36: CP_WAIT_FOR_IDLE (when gpu_exact=1) */
	CHECK(((rb_words[36] >> 16) & 0x7fu) == CP_WAIT_FOR_IDLE,
	    "Gen8 submit emits CP_WAIT_FOR_IDLE when gpu_exact=1 (%#x)", rb_words[36]);
	/* 37..40: ring_time(fence, 1) */
	CHECK(((rb_words[37] >> 16) & 0x7fu) == CP_REG_TO_MEM && (rb_words[38] & 0x3ffffu) == G8_CP_ALWAYS_ON_COUNTER,
	    "Gen8 ring_time(1) reads G8_CP_ALWAYS_ON_COUNTER");
	/* 41..45: BR CACHE_CLEAN_TS -> GPU_FENCE_AT */
	CHECK(((rb_words[41] >> 16) & 0x7fu) == CP_EVENT_WRITE && rb_words[42] == G8_EVENT_CACHE_CLEAN_TS &&
	    rb_words[43] == CORE_SCRATCH_ADDRESS + GPU_FENCE_AT && rb_words[44] == 0u && rb_words[45] == fence,
	    "Gen8 submit emits BR CACHE_CLEAN_TS to GPU_FENCE_AT (%#x %#x)", rb_words[42], rb_words[43]);
	/* 46..49: THREAD_BOTH + IFPC_ON */
	CHECK(((rb_words[46] >> 16) & 0x7fu) == CP_THREAD_CONTROL && rb_words[47] == G8_THREAD_BOTH &&
	    ((rb_words[48] >> 16) & 0x7fu) == CP_SET_MARKER && rb_words[49] == G8_MARKER_IFPC_ON,
	    "Gen8 submit ends with THREAD_BOTH + IFPC_ON (%#x %#x)", rb_words[47], rb_words[49]);

	/* Also check gpu_exact=0 omits CP_WAIT_FOR_IDLE (49 words) */
	{
		uint32_t before = adreno_ring_at;

		adreno_gpu_exact = 0;
		fence = hakios_gpu_submit(&ib_addr, &ib_words, 1u);
		adreno_gpu_exact = 1;
		CHECK(fence == 2u && (adreno_ring_at - before) == 49u &&
		    ((rb_words[before + 36u] >> 16) & 0x7fu) == CP_REG_TO_MEM,
		    "Gen8 hakios_gpu_submit (gpu_exact=0) emitted 49 words without WFI (got %u)", adreno_ring_at - before);
	}

	/* Verify hakios_gpu_parameter Gen8 HAS_PRR (0x15) and AQE (0x17) return 0 */
	{
		uint64_t pval = 99;

		CHECK(hakios_gpu_parameter(0x15, &pval) && pval == 0u, "Gen8 HAS_PRR (0x15) returns 0");
		pval = 99;
		CHECK(hakios_gpu_parameter(0x17, &pval) && pval == 0u, "Gen8 AQE (0x17) returns 0");
	}

	/* Verify hakios_gpu_ib() and hakios_gpu_report() switch to PIPE_BR/PIPE_BV and restore default aperture */
	{
		uint64_t ib[2] = { 0, 0 };

		*reg(G8_GPU + GPU_WORD(G8_CP_IB1_BASE)) = 0x26560000u;
		*reg(G8_GPU + GPU_WORD(G8_CP_IB1_BASE) + 4u) = 0u;
		*reg(G8_GPU + GPU_WORD(G8_CP_IB1_REM_SIZE)) = 1811u;
		*reg(G8_GPU + GPU_WORD(G8_CP_IB2_BASE)) = 0x26570000u;
		*reg(G8_GPU + GPU_WORD(G8_CP_IB2_BASE) + 4u) = 0u;
		*reg(G8_GPU + GPU_WORD(G8_CP_IB2_REM_SIZE)) = 64u;
		write_count = 0;
		hakios_gpu_ib(ib);
		CHECK(ib[0] == 0x26560000ull && ib[1] == 0x26570000ull,
		    "Gen8 hakios_gpu_ib reads IB1/IB2 (%#llx %#llx)", (unsigned long long)ib[0], (unsigned long long)ib[1]);
		CHECK(written(G8_GPU + GPU_WORD(G8_CP_APERTURE_CNTL_HOST), 1u << 12, 0) >= 0 &&
		    *reg(G8_GPU + GPU_WORD(G8_CP_APERTURE_CNTL_HOST)) == 0u,
		    "Gen8 hakios_gpu_ib switched to PIPE_BR and restored default aperture");

		write_count = 0;
		hakios_gpu_report("test stall");
		{
			int br_w = written(G8_GPU + GPU_WORD(G8_CP_APERTURE_CNTL_HOST), 1u << 12, 0);
			int bv_w = written(G8_GPU + GPU_WORD(G8_CP_APERTURE_CNTL_HOST), 2u << 12, 0);

			CHECK(br_w >= 0 && bv_w >= 0 && br_w < bv_w &&
			    *reg(G8_GPU + GPU_WORD(G8_CP_APERTURE_CNTL_HOST)) == 0u,
			    "Gen8 hakios_gpu_report inspected PIPE_BR (%d) and PIPE_BV (%d) and restored default aperture",
			    br_w, bv_w);
		}
	}

	/* Dropped fenced WPTR write must return 0 and roll back ring_at, ring_sent, and gpu_fence */
	{
		uint32_t prev_at = adreno_ring_at, prev_sent = adreno_ring_sent, prev_fence = adreno_gpu_fence;

		gen8_fence_drop_reads = 250u;
		CHECK(hakios_gpu_submit(&ib_addr, &ib_words, 1u) == 0u, "fenced WPTR timeout returns 0 (failure)");
		CHECK(adreno_ring_at == prev_at && adreno_ring_sent == prev_sent && adreno_gpu_fence == prev_fence,
		    "failed submit rolled back state (at %u/%u sent %u/%u fence %u/%u)", adreno_ring_at, prev_at, adreno_ring_sent,
		    prev_sent, adreno_gpu_fence, prev_fence);
		gen8_fence_drop_reads = 0u;
	}
	adreno_core_ring.memory = 0;
	adreno_core_scratch.memory = 0;
	adreno_gpu_kept = false;
}

/* 8. Gen8 power-off fail-closed safety, confirmed shutdown, VA limit, and ZERO touches to SC7280 debug muxes */
static void
gen8_quiesce_and_power_off_no_debug_mux(void)
{
	uint64_t val = 0;

	phone_gen8();
	gpu_va = 1;
	CHECK(hakios_gpu_parameter(0x0f, &val) && val == 0xd0000000ull, "Gen8 VA_SIZE reserves TSB [0xf0000000, 4GB): %#llx",
	    (unsigned long long)val);
	adreno_gpu_kept = true;
	adreno_core_is_on = true;
	adreno_core_khz = 222000u;
	CHECK(hakios_gpu_parameter(0x04, &val) && val == 1200000000ull,
	    "Gen8 MAX_FREQ reports top OPP 1.2 GHz despite active core_khz=222 MHz (got %llu)",
	    (unsigned long long)val);
	write_count = 0;
	CHECK(hakios_adreno_core_mhz() == 222u, "core_mhz returns cached core_khz without touching debug muxes");
	CHECK(writes_to(GCC + 0x62000, GCC + 0x62040) == 0 && writes_to(G8_GPUCC + 0x1568, G8_GPUCC + 0x156c) == 0,
	    "zero SC7280 debug mux writes");

	/* Case A: GBIF halt fails -> MUST leave SMMU contexts, GPUCC clocks, AND CX power intact (no unsafe collapse!) */
	adreno_smmu_page = 0x1000;
	adreno_smmu_pages = 16;
	adreno_gmu_runs = true;
	adreno_rsc_awake = true;
	adreno_gmu_space_is_on = true;
	adreno_core_space_is_on = true;
	adreno_second_stream_is_on = true;
	adreno_cx_ours = true;
	for (uint32_t i = 0; i < G8_RSCC_TCS_COUNT; i++) {
		*reg(G8_RSCC + G8_RSCC_TCS_STATUS(i)) = 1;
	}
	*reg(adreno_gbif.phys + GBIF_HALT_ACK) = 0;    /* GBIF halt fails */
	*reg(G8_SMMU + SMMU_SMR(SECOND_MATCH)) = SMMU_SMR_VALID | 1u;
	*reg(G8_SMMU + SMMU_S2CR(SECOND_MATCH)) = 0u;
	*reg(G8_SMMU + adreno_smmu_context(&adreno_core_space) + SMMU_CB_SCTLR) = SMMU_SCTLR_ON;
	write_count = 0;
	gpu_block_stop();
	CHECK((*reg(G8_RSCC + 0x10) & G8_RSCC_ASLEEP) != 0, "RSCC sleep polled bit 30");
	CHECK(adreno_core_space_is_on && adreno_gmu_space_is_on && adreno_second_stream_is_on &&
	    *reg(G8_SMMU + SMMU_SMR(SECOND_MATCH)) == (SMMU_SMR_VALID | 1u) &&
	    *reg(G8_SMMU + adreno_smmu_context(&adreno_core_space) + SMMU_CB_SCTLR) == SMMU_SCTLR_ON,
	    "GBIF halt failure kept SMMU contexts and stream 1 intact");
	CHECK((*reg(G8_GPUCC + G8_GPUCC_CX_GDSCR) & GDSC_POWER_ON) != 0 &&
	    (*reg(G8_GPUCC + G8_GPUCC_CX_GMU_CBCR) & CBCR_ENABLE) != 0,
	    "unconfirmed shutdown kept GPUCC clocks and CX powered");
	CHECK(writes_to(GCC + 0x62000, GCC + 0x62040) == 0 && writes_to(G8_GPUCC + 0x1568, G8_GPUCC + 0x156c) == 0 &&
	    writes_to(G8_GPUCC + 0x100c, G8_GPUCC + 0x1010) == 0,
	    "zero writes to SC7280 debug muxes or A660 GX_GDSCR");

	/* Subsequent loader_return quiesce MUST honor gen8_smmu_unsafe and NOT tear down preserved SMMU contexts */
	write_count = 0;
	hakios_adreno_quiesce();
	CHECK(writes_to(G8_SMMU, G8_SMMU + 0x40000) == 0 && adreno_core_space_is_on && adreno_gmu_space_is_on && adreno_second_stream_is_on,
	    "hakios_adreno_quiesce preserved SMMU contexts after failed gpu_block_stop GBIF halt");

	/* Case B: Confirmed shutdown (RSCC asleep + GBIF halt ACK == 3) -> disables SMMU (incl. stream 1) and collapses CX */
	*reg(adreno_gbif.phys + GBIF_HALT_ACK) = 3u;
	adreno_rsc_awake = true;
	write_count = 0;
	gpu_block_stop();
	CHECK(!adreno_core_space_is_on && !adreno_gmu_space_is_on && !adreno_second_stream_is_on &&
	    *reg(G8_SMMU + SMMU_SMR(SECOND_MATCH)) == 0u &&
	    *reg(G8_SMMU + SMMU_S2CR(SECOND_MATCH)) == SMMU_S2CR_FAULT &&
	    *reg(G8_SMMU + adreno_smmu_context(&adreno_core_space) + SMMU_CB_SCTLR) == 0,
	    "confirmed shutdown disabled SMMU contexts and stream 1");
	CHECK(!(*reg(G8_GPUCC + G8_GPUCC_CX_GDSCR) & GDSC_POWER_ON), "confirmed shutdown collapsed CX via 0x9080");
	CHECK(writes_to(GCC + 0x62000, GCC + 0x62040) == 0 && writes_to(G8_GPUCC + 0x1568, G8_GPUCC + 0x156c) == 0 &&
	    writes_to(G8_GPUCC + 0x100c, G8_GPUCC + 0x1010) == 0,
	    "zero writes to SC7280 debug muxes or A660 GX_GDSCR");

	/* Case C: Unexpected GX power loss before shutdown -> skips RBBM access (no GX hang) and marks gpu_gx_lost */
	*reg(G8_GPUCC + G8_GPUCC_CX_GDSCR) = GDSC_POWER_ON;
	*reg(G8_GPUCC + G8_GPUCC_SMMU_VOTE_CBCR) = CBCR_ENABLE;
	*reg(G8_GMU + (G8_GMU_PWR_CLK_STATUS_W * 4u - (G8_GMU - G8_GPU))) = 0x3u;       /* GX off! */
	*reg(G8_GPU + GPU_WORD(G8_RBBM_STATUS)) = 0x80000001u;                          /* would appear busy if read */
	*reg(G8_GPU + GPU_WORD(G8_RBBM_GBIF_HALT_ACK)) = 0u;
	*reg(adreno_gbif.phys + GBIF_HALT_ACK) = 3u;
	adreno_core_runs = true;
	adreno_core_is_on = true;
	adreno_core_stuck = true;
	adreno_gpu_gx_lost = false;
	adreno_gmu_runs = true;
	adreno_rsc_awake = true;
	adreno_cx_ours = true;
	write_count = 0;
	gpu_block_stop();
	CHECK(adreno_gpu_gx_lost, "gen8_gmu_power_off detected unexpected GX loss via g8_gx_is_on()");
	CHECK(writes_to(G8_GPU, G8_GPU + GPU_WORD(0x3c00)) == 0, "GX RBBM registers NOT written when GX is off");
	adreno_core_stuck = false;

	/* Case D: Direct panic hakios_adreno_quiesce() checks SMMU vote clock AND GBIF halt before touching SMMU */
	*reg(G8_GPUCC + G8_GPUCC_CX_GDSCR) = GDSC_POWER_ON;
	adreno_cx_off = false;
	gen8_smmu_unsafe = false;
	adreno_core_space_is_on = true;
	adreno_second_stream_is_on = true;
	adreno_gmu_space_is_on = true;
	/* D1: SMMU vote clock off -> zero SMMU writes */
	*reg(G8_GPUCC + G8_GPUCC_SMMU_VOTE_CBCR) = CBCR_OFF;
	*reg(adreno_gbif.phys + GBIF_HALT_ACK) = 3u;
	write_count = 0;
	hakios_adreno_quiesce();
	CHECK(writes_to(G8_SMMU, G8_SMMU + 0x40000) == 0 && adreno_core_space_is_on && adreno_second_stream_is_on,
	    "panic quiesce skipped SMMU when SMMU vote clock is off");
	/* D2: SMMU vote clock ON, core_runs=true with GX ON, but RBBM GBIF halt fails -> must NOT lift halt or touch SMMU */
	*reg(G8_GPUCC + G8_GPUCC_SMMU_VOTE_CBCR) = CBCR_ENABLE;
	*reg(G8_GMU + (G8_GMU_PWR_CLK_STATUS_W * 4u - (G8_GMU - G8_GPU))) = 0u;
	*reg(G8_GPU + GPU_WORD(G8_RBBM_GBIF_HALT_ACK)) = 0u;
	*reg(adreno_gbif.phys + GBIF_HALT_ACK) = 3u;
	adreno_core_runs = true;
	write_count = 0;
	hakios_adreno_quiesce();
	CHECK(writes_to(G8_SMMU, G8_SMMU + 0x40000) == 0 && adreno_core_space_is_on &&
	    written(adreno_gbif.phys + GBIF_HALT, 0u, 0) < 0,
	    "panic quiesce kept GBIF halted and skipped SMMU when core_bus_halt(true) failed");
	/* D3: SMMU vote clock ON and CX GBIF halts cleanly -> Stream 1 disabled before CB0 */
	*reg(G8_SMMU + SMMU_SMR(SECOND_MATCH)) = SMMU_SMR_VALID | 1u;
	*reg(G8_SMMU + adreno_smmu_context(&adreno_core_space) + SMMU_CB_SCTLR) = SMMU_SCTLR_ON;
	write_count = 0;
	hakios_adreno_quiesce();
	{
		int s1_w = written(G8_SMMU + SMMU_SMR(SECOND_MATCH), 0u, 0);
		int cb0_w = written(G8_SMMU + adreno_smmu_context(&adreno_core_space) + SMMU_CB_SCTLR, 0u, 0);

		CHECK(!adreno_core_space_is_on && !adreno_second_stream_is_on && !adreno_gmu_space_is_on && s1_w >= 0 && cb0_w >= 0 && s1_w < cb0_w,
		    "panic quiesce faulted Stream 1 (%d) before disabling CB0 (%d)", s1_w, cb0_w);
	}
}

/* 9. Gen8 stale_stop() safety: RSCC timeout, GBIF halt failure, SMMU vote clock off, and full safe teardown */
static void
gen8_stale_stop_safety(void)
{
	phone_gen8();
	adreno_step = adreno_newest_step = 4;

	/* Case 1: Active GMU (cm3_sysreset=0) and RSCC sleep times out -> must NOT touch SMMU or collapse CX */
	*reg(G8_GPUCC + G8_GPUCC_CX_GDSCR) = GDSC_POWER_ON;
	*reg(G8_GMU + (G8_GMU_CM3_SYSRESET_W * 4u - (G8_GMU - G8_GPU))) = 0u;
	*reg(G8_GMU + (G8_GMU_CM3_FW_INIT_RESULT_W * 4u - (G8_GMU - G8_GPU))) = GMU_STARTED;
	*reg(G8_RSCC + G8_RSCC_STATUS0_DRV0) = 0;
	*reg(adreno_gbif.phys + GBIF_HALT_ACK) = 3u;
	gen8_rscc_sleep_fail = true;
	write_count = 0;
	CHECK(!step_cx_power(), "Gen8 stale_stop fails closed when RSCC sleep times out");
	CHECK(writes_to(G8_SMMU, G8_SMMU + 0x40000) == 0 && (*reg(G8_GPUCC + G8_GPUCC_CX_GDSCR) & GDSC_POWER_ON) != 0,
	    "RSCC timeout left SMMU untouched and CX powered");
	gen8_rscc_sleep_fail = false;

	/* Case 1b: Cold-reset GMU (cm3_sysreset=1, fw_init=0) -> skips RSCC sleep handshake cleanly even if RSCC stays 0 */
	*reg(G8_GPUCC + G8_GPUCC_CX_GDSCR) = GDSC_POWER_ON;
	*reg(G8_GMU + (G8_GMU_CM3_SYSRESET_W * 4u - (G8_GMU - G8_GPU))) = 1u;
	*reg(G8_GMU + (G8_GMU_CM3_FW_INIT_RESULT_W * 4u - (G8_GMU - G8_GPU))) = 0u;
	*reg(G8_RSCC + G8_RSCC_STATUS0_DRV0) = 0;
	*reg(adreno_gbif.phys + GBIF_HALT_ACK) = 3u;
	gen8_rscc_sleep_fail = true;
	write_count = 0;
	CHECK(step_cx_power(), "Gen8 stale_stop handles cold-reset RSCC (never booted GMU) cleanly");
	CHECK(written(G8_GMU + (G8_GMU_RSCC_CONTROL_REQ_W * 4u - (G8_GMU - G8_GPU)), 1u, 0) < 0,
	    "cold-reset RSCC did not issue rscc_control_req=1");
	gen8_rscc_sleep_fail = false;

	/* Case 2: Active GMU sleeps RSCC, but GBIF halt fails -> must NOT touch SMMU or collapse CX */
	*reg(G8_GPUCC + G8_GPUCC_CX_GDSCR) = GDSC_POWER_ON;
	*reg(G8_GMU + (G8_GMU_CM3_SYSRESET_W * 4u - (G8_GMU - G8_GPU))) = 0u;
	*reg(G8_GMU + (G8_GMU_CM3_FW_INIT_RESULT_W * 4u - (G8_GMU - G8_GPU))) = GMU_STARTED;
	*reg(G8_RSCC + G8_RSCC_STATUS0_DRV0) = 0;
	*reg(adreno_gbif.phys + GBIF_HALT_ACK) = 0;
	write_count = 0;
	CHECK(!step_cx_power(), "Gen8 stale_stop fails closed when GBIF halt fails");
	CHECK(writes_to(G8_SMMU, G8_SMMU + 0x40000) == 0 && (*reg(G8_GPUCC + G8_GPUCC_CX_GDSCR) & GDSC_POWER_ON) != 0,
	    "GBIF halt failure left SMMU untouched and CX powered");

	/* Case 3: RSCC sleeps + GBIF halts, but SMMU vote clock is off -> skips SMMU MMIO safely and collapses/re-enables CX */
	*reg(G8_GMU + (G8_GMU_CM3_SYSRESET_W * 4u - (G8_GMU - G8_GPU))) = 0u;
	*reg(G8_GMU + (G8_GMU_CM3_FW_INIT_RESULT_W * 4u - (G8_GMU - G8_GPU))) = GMU_STARTED;
	*reg(G8_RSCC + G8_RSCC_STATUS0_DRV0) = 0;
	*reg(adreno_gbif.phys + GBIF_HALT_ACK) = 3u;
	*reg(G8_GPUCC + G8_GPUCC_SMMU_VOTE_CBCR) = 0;
	write_count = 0;
	CHECK(step_cx_power(), "Gen8 stale_stop succeeds with SMMU vote clock off");
	CHECK(writes_to(G8_SMMU, G8_SMMU + 0x40000) == 0, "SMMU vote clock off skipped SMMU register writes");
	CHECK(written(G8_GPUCC + G8_GPUCC_CX_GDSCR, GDSC_POWER_ON | GDSC_SW_COLLAPSE, 0) >= 0, "CX collapsed cleanly");

	/* Case 4: RSCC sleeps + GBIF halts + SMMU vote clock ON -> halts GBIF, removes ALL SMRs (incl. SMR2->CB0) BEFORE disabling CB0, and leaves unused CB2 untouched */
	*reg(G8_GPUCC + G8_GPUCC_CX_GDSCR) = GDSC_POWER_ON;
	*reg(G8_GMU + (G8_GMU_CM3_SYSRESET_W * 4u - (G8_GMU - G8_GPU))) = 0u;
	*reg(G8_GMU + (G8_GMU_CM3_FW_INIT_RESULT_W * 4u - (G8_GMU - G8_GPU))) = GMU_STARTED;
	*reg(G8_RSCC + G8_RSCC_STATUS0_DRV0) = 0;
	*reg(G8_GPUCC + G8_GPUCC_SMMU_VOTE_CBCR) = CBCR_ENABLE;
	*reg(G8_SMMU + SMMU_SMR(0)) = SMMU_SMR_VALID | 0u;
	*reg(G8_SMMU + SMMU_S2CR(0)) = 0u;
	*reg(G8_SMMU + SMMU_SMR(1)) = SMMU_SMR_VALID | 5u;
	*reg(G8_SMMU + SMMU_S2CR(1)) = 1u;
	*reg(G8_SMMU + SMMU_SMR(2)) = SMMU_SMR_VALID | 1u;
	*reg(G8_SMMU + SMMU_S2CR(2)) = 0u;      /* Stream 1 shares CB0 */
	*reg(G8_SMMU + (32u + 0u) * 0x1000u + SMMU_CB_SCTLR) = SMMU_SCTLR_ON;
	*reg(G8_SMMU + (32u + 1u) * 0x1000u + SMMU_CB_SCTLR) = SMMU_SCTLR_ON;
	*reg(G8_SMMU + (32u + 2u) * 0x1000u + SMMU_CB_SCTLR) = SMMU_SCTLR_ON;   /* unused CB2 */
	write_count = 0;
	CHECK(step_cx_power(), "Gen8 stale_stop succeeds with SMMU vote clock on");
	{
		int gbif_w = written(adreno_gbif.phys + GBIF_HALT, 2u, 0);
		int smr0_w = written(G8_SMMU + SMMU_SMR(0), 0u, 0);
		int smr2_w = written(G8_SMMU + SMMU_SMR(2), 0u, 0);
		int cb0_w = written(G8_SMMU + (32u + 0u) * 0x1000u + SMMU_CB_SCTLR, 0u, 0);
		int cb2_w = written(G8_SMMU + (32u + 2u) * 0x1000u + SMMU_CB_SCTLR, 0u, 0);

		CHECK(gbif_w >= 0 && smr0_w >= 0 && gbif_w < smr0_w, "GBIF halt (%d) preceded SMMU teardown (%d)", gbif_w,
		    smr0_w);
		CHECK(smr2_w >= 0 && cb0_w >= 0 && smr2_w < cb0_w, "SMR2 cleared (%d) before CB0 SCTLR disabled (%d)",
		    smr2_w, cb0_w);
		CHECK(cb2_w < 0 && *reg(G8_SMMU + (32u + 2u) * 0x1000u + SMMU_CB_SCTLR) == SMMU_SCTLR_ON,
		    "unused CB2 was not unnecessarily disabled");
	}

	/* Case 5: SMMU vote clock off during initialization -> cx_ready(), smmu_layout(), and step_smmu() all fail closed */
	*reg(G8_GPUCC + G8_GPUCC_CX_GDSCR) = GDSC_POWER_ON;
	*reg(G8_GPUCC + G8_GPUCC_SMMU_VOTE_CBCR) = CBCR_OFF;
	adreno_step = adreno_newest_step = 8;
	CHECK(!cx_ready(), "Gen8 cx_ready() rejects SMMU vote clock off");
	CHECK(!adreno_smmu_layout(), "Gen8 smmu_layout() refuses SMMU MMIO when SMMU vote clock is off");
	CHECK(!step_smmu(), "Gen8 step_smmu() fails closed when SMMU vote clock is off");
}

/* 10. A660 HFI_PERF_TABLE bounds guard: >16 GPU entries rejected cleanly without array overflow */
static void
a660_speed_limit_no_overflow(void)
{
	static struct adreno_board_profile over;

	phone();
	over = *adreno_gpu_profile;
	over.is_gen8 = false;
	over.speed_count = 17u;         /* OFF + 16 speeds exceeds struct hfi_perf_table.gpu[16] */
	adreno_gpu_profile = &over;
	*reg(GPUCC + GPUCC_CX_GDSCR) = GDSC_POWER_ON;
	*reg(GPUCC + GPUCC_CX_GMU_CBCR) = CBCR_ENABLE;
	*reg(GPUCC + GPUCC_HUB_AON_CBCR) = CBCR_ENABLE;
	clock_runs[GPUCC_DEBUG_AHB] = true;
	adreno_gmu_talks = true;
	adreno_step = adreno_newest_step = 17;
	CHECK(!step_core_power(), "A660 step_core_power rejects speed_count=17 without overflowing perf.gpu[16]");
}

/* 11. Gen8 QFPROM reads use 32-bit aligned MMIO words (never ldrb) and decode real SM8850 fuse words */
static void
gen8_fuses_aligned_read(void)
{
	phone_gen8();
	/* Real silicon values observed on OnePlus 15 (infiniti): 0x221c8140=0x07e00000, 0x221c89dc=0x08e49060 */
	*reg(G8_QFPROM + 0x140u) = 0x07e00000u;
	*reg(G8_QFPROM + 0x9dcu) = 0x08e49060u;
	adreno_step = adreno_newest_step = 2;
	CHECK(step_fuses(), "step_fuses succeeds on aligned 32-bit QFPROM words");
	CHECK(adreno_speed_bin == 0xfcu, "speed_bin decodes to Bin 1 (0xfc), got %#x", adreno_speed_bin);
	CHECK(gen8_cpr_rev == 1u, "cpr_rev decodes to 1, got %u", gen8_cpr_rev);

	/* Cross-word boundary offset (offset & 3 == 3) still performs two aligned 32-bit reads */
	*reg(G8_QFPROM + 0x200u) = 0x12000000u;
	*reg(G8_QFPROM + 0x204u) = 0x00000034u;
	uint32_t cross = 0;
	CHECK(g8_qfprom_u16("cross", 0x203u, &cross) && cross == 0x3412u, "cross-word read=%#x", cross);
	CHECK(!g8_qfprom_u16("oob", 0xffcu, &cross) || cross == 0u, "in-bounds 0xffc valid");
	CHECK(!g8_qfprom_u16("oob_cross", 0xfffu, &cross), "out-of-bounds cross-word rejected");
}

/* 12. Gen8 TZ SCM calling conventions (standard SMC for gpu_init_regs & set_smmu_aperture, fast SMC for wait_safe) */
static int gen8_scm_override_ret;
static uint64_t gen8_scm_override_fn;
static int
gen8_scm_conv_hook(uint64_t function, uint64_t arguments __unused, uint64_t a0 __unused, uint64_t a1 __unused,
    uint64_t a2 __unused, uint64_t a3 __unused, uint64_t *answer)
{
	if (gen8_scm_override_fn != 0 && function == gen8_scm_override_fn) {
		*answer = 0;
		return gen8_scm_override_ret;
	}
	*answer = 0;
	return 0;
}

static void
gen8_scm_conventions_and_core_space(void)
{
	uint8_t fake_sqe[64];
	uint8_t fake_hfi_buf[4096];

	phone_gen8();
	memset(fake_sqe, 0x11, sizeof(fake_sqe));
	memset(fake_hfi_buf, 0, sizeof(fake_hfi_buf));
	test_scm_hook = gen8_scm_conv_hook;
	gen8_auto_gmu_boot = true;
	adreno_smmu_page = 0x1000;
	adreno_smmu_pages = 32;

	/* Part A: step_gmu_start calls standard SMC 0x42002801 gpu_init_regs(0x0f) BEFORE releasing cm3_sysreset */
	adreno_gmu_space_is_on = true;
	adreno_gmu_hfi.memory = (vm_offset_t)fake_hfi_buf;
	adreno_gmu_hfi.size = sizeof(fake_hfi_buf);
	adreno_step = adreno_newest_step = 15;

	/* A1: non-EOPNOTSUPP error (-1) must fail closed and leave cm3_sysreset == 1 */
	*reg(G8_GMU + (G8_GMU_CM3_SYSRESET_W * 4u - (G8_GMU - G8_GPU))) = 1u;
	*reg(G8_GMU + (G8_GMU_CM3_FW_INIT_RESULT_W * 4u - (G8_GMU - G8_GPU))) = 0u;
	scm_calls = 0;
	gen8_scm_override_fn = SCM_64 | SCM_SIP | SCM_GPU_INIT_REGS;
	gen8_scm_override_ret = -1;
	CHECK(!step_gmu_start(), "step_gmu_start fails closed when gpu_init_regs returns -1");
	CHECK(scm_calls == 1u && scm_log[0].function == (SCM_64 | SCM_SIP | SCM_GPU_INIT_REGS) &&
	    (scm_log[0].function & SCM_FAST) == 0 && scm_log[0].arguments == SCM_ONE_VALUE && scm_log[0].a0 == 0x0fu,
	    "gpu_init_regs used standard SMC 0x42002801 with a0=0x0f (got fn=%#llx a0=%#llx)",
	    (unsigned long long)scm_log[0].function, (unsigned long long)scm_log[0].a0);
	CHECK(g8_gmu_rd(G8_GMU_CM3_SYSRESET_W) == 1u, "cm3_sysreset stayed asserted on gpu_init_regs failure");

	/* A2: QCOM_SCM_EOPNOTSUPP (-4) is tolerated just like msm_kgsl.ko gen8_scm_gpu_init_cx_regs */
	scm_calls = 0;
	gen8_scm_override_ret = -4;
	CHECK(step_gmu_start(), "step_gmu_start tolerates -4 (QCOM_SCM_EOPNOTSUPP) and boots GMU");
	CHECK(g8_gmu_rd(G8_GMU_CM3_SYSRESET_W) == 0u && g8_gmu_rd(G8_GMU_CM3_FW_INIT_RESULT_W) == GMU_STARTED,
	    "GMU released from reset and reported started");

	/* A3: normal 0 return succeeds */
	*reg(G8_GMU + (G8_GMU_CM3_SYSRESET_W * 4u - (G8_GMU - G8_GPU))) = 1u;
	*reg(G8_GMU + (G8_GMU_CM3_FW_INIT_RESULT_W * 4u - (G8_GMU - G8_GPU))) = 0u;
	scm_calls = 0;
	gen8_scm_override_fn = 0;
	CHECK(step_gmu_start(), "step_gmu_start succeeds when gpu_init_regs returns 0");

	/* Part B: step_core_space calls fast wait_safe(2,0) + standard 32-bit-arg set_smmu_aperture(CB0) and enables CB0 */
	adreno_core_is_on = true;
	image_data = fake_sqe;
	image_size = sizeof(fake_sqe);
	adreno_step = adreno_newest_step = 18;

	/* B1: set_smmu_aperture failure must fail closed without enabling CB0 */
	scm_calls = 0;
	gen8_scm_override_fn = SCM_64 | SCM_SIP | SCM_SET_SMMU_APERTURE;
	gen8_scm_override_ret = -1;
	CHECK(!step_core_space(), "step_core_space fails closed when set_smmu_aperture fails");
	CHECK(scm_calls == 2u, "2 SCM calls made (%u)", scm_calls);
	CHECK(scm_log[0].function == (SCM_FAST | SCM_64 | SCM_SIP | SCM_QSMMU500_WAIT_SAFE) &&
	    scm_log[0].arguments == SCM_TWO_VALUES && scm_log[0].a0 == 2u && scm_log[0].a1 == 0u,
	    "1: fast SMC qsmmu500_wait_safe_toggle(2, 0)");
	CHECK(scm_log[1].function == (SCM_64 | SCM_SIP | SCM_SET_SMMU_APERTURE) &&
	    (scm_log[1].function & SCM_FAST) == 0 && scm_log[1].arguments == SCM_FOUR_VALUES &&
	    scm_log[1].a0 == 0xffff0000u && scm_log[1].a1 == 0xffffffffu &&
	    scm_log[1].a2 == 0xffffffffu && scm_log[1].a3 == 0xffffffffu,
	    "2: standard SMC set_smmu_aperture(0xffff0000, 0xffffffff, 0xffffffff, 0xffffffff) (fn=%#llx a0=%#llx a1=%#llx)",
	    (unsigned long long)scm_log[1].function, (unsigned long long)scm_log[1].a0, (unsigned long long)scm_log[1].a1);
	CHECK(!adreno_core_space_is_on, "CB0 not enabled after set_smmu_aperture failure");

	/* B2: set_smmu_aperture succeeds -> CB0 enabled with SMR(0)=0x80000000, Stream 1 mapped, ACTLR=0x32b, HUPCF */
	scm_calls = 0;
	gen8_scm_override_fn = 0;
	CHECK(step_core_space(), "step_core_space succeeds when set_smmu_aperture returns 0");
	CHECK(adreno_core_space_is_on && adreno_second_stream_is_on, "CB0 and Stream 1 (gfx3d_lpac) marked on");
	CHECK(*reg(G8_SMMU + SMMU_SMR(CORE_MATCH)) == (SMMU_SMR_VALID | CORE_STREAM), "CB0 SMR(0)=0x80000000");
	CHECK(*reg(G8_SMMU + SMMU_SMR(SECOND_MATCH)) == (SMMU_SMR_VALID | 1u) &&
	    *reg(G8_SMMU + SMMU_S2CR(SECOND_MATCH)) == adreno_core_space.context,
	    "Stream 1 (gfx3d_lpac) mapped to CB0 (SMR=%#x S2CR=%#x)",
	    *reg(G8_SMMU + SMMU_SMR(SECOND_MATCH)), *reg(G8_SMMU + SMMU_S2CR(SECOND_MATCH)));
	CHECK(*reg(G8_SMMU + adreno_smmu_context(&adreno_core_space) + SMMU_CB_ACTLR) == SMMU_ACTLR_QSMMU500_GPU, "CB0 ACTLR=0x32b");
	CHECK((*reg(G8_SMMU + adreno_smmu_context(&adreno_core_space) + SMMU_CB_SCTLR) & (SMMU_SCTLR_ON | SMMU_SCTLR_SERVE_AFTER_FAULT)) ==
	    (SMMU_SCTLR_ON | SMMU_SCTLR_SERVE_AFTER_FAULT), "CB0 SCTLR enabled with HUPCF");
	adreno_gmu_hfi.memory = 0;
	gen8_auto_gmu_boot = false;
	test_scm_hook = NULL;
}

/* 13. Gen8 LLCC setup saves prior GBIF_SCACHE_CNTL0/1 and teardown restores exact original values */
static void
gen8_llcc_restores_saved_gbif(void)
{
	phone_gen8();
	boot_args = "gpu_llcc=1";
	g8_llcc_or.base = g8_llcc_or.phys;
	g8_llcc_and.base = g8_llcc_and.phys;
	*reg(g8_llcc_and.phys + LLCC_TRP_STATUSn(9u)) = LLCC_STATUS_ACT_COMPLETE;
	*reg(g8_llcc_and.phys + LLCC_TRP_STATUSn(11u)) = LLCC_STATUS_ACT_COMPLETE;
	*reg(adreno_gbif.phys + GBIF_SCACHE_CNTL0) = 0x12345678u;
	*reg(adreno_gbif.phys + GBIF_SCACHE_CNTL1) = 0x9abcdef0u;

	gen8_llcc_setup();
	CHECK(gen8_llcc_active && gen8_scache_saved, "LLCC activated and prior GBIF config saved");
	CHECK(*reg(adreno_gbif.phys + GBIF_SCACHE_CNTL0) != 0x12345678u && *reg(adreno_gbif.phys + GBIF_SCACHE_CNTL1) != 0x9abcdef0u,
	    "GBIF_SCACHE_CNTL0/1 updated for SCID 9 (%#x/%#x)",
	    *reg(adreno_gbif.phys + GBIF_SCACHE_CNTL0), *reg(adreno_gbif.phys + GBIF_SCACHE_CNTL1));

	gen8_llcc_teardown();
	CHECK(!gen8_llcc_active && !gen8_scache_saved, "LLCC torn down");
	CHECK(*reg(adreno_gbif.phys + GBIF_SCACHE_CNTL0) == 0x12345678u && *reg(adreno_gbif.phys + GBIF_SCACHE_CNTL1) == 0x9abcdef0u,
	    "GBIF_SCACHE_CNTL0/1 restored to exact prior values (%#x/%#x)",
	    *reg(adreno_gbif.phys + GBIF_SCACHE_CNTL0), *reg(adreno_gbif.phys + GBIF_SCACHE_CNTL1));
}

/* 14. Gen8 preemption setup: rollback on partial allocation / ring_run / thread-start failure, and no poller startup race */
static void
gen8_preempt_setup_rollback_and_race(void)
{
	phone_gen8();
	adreno_smmu_page = 0x1000;
	adreno_smmu_pages = 32;
	adreno_core_space_is_on = true;
	gpu8_preempt_arg = 1;
	gen8_preempt_flag_reader = read_gen8_preempt_on;
	CHECK(adreno_block_new(&adreno_core_space, &adreno_core_ring, CORE_RING_ADDRESS, CORE_RING_SIZE, adreno_pte_core()), "allocate ring 0");
	CHECK(adreno_block_new(&adreno_core_space, &adreno_core_scratch, CORE_SCRATCH_ADDRESS, 0x1000u, adreno_pte_core()), "allocate scratch");

	/* Case A: partial block_new failure frees all already-allocated preemption blocks */
	allocations = 0;
	fail_allocation = 3;
	gen8_preempt_setup();
	fail_allocation = 0;
	CHECK(!os_atomic_load(&gen8_preempt_on, acquire), "preemption off after partial alloc failure");
	CHECK(adreno_core_ring1.memory == 0 && g8_core_smmu_info.memory == 0 && g8_core_postamble.memory == 0 &&
	    g8_core_record[0].memory == 0 && g8_core_record[1].memory == 0,
	    "all preemption blocks freed and zeroed after partial alloc failure");

	/* Case B: ring_run failure restores context-switch HW regs and frees all 5 GPU blocks */
	*reg(G8_GPU + GPU_WORD(G8_CP_CONTEXT_SWITCH_SMMU_INFO)) = 0xdeadbeefu;
	*reg(G8_GPU + GPU_WORD(G8_CP_CONTEXT_SWITCH_SMMU_INFO) + 4u) = 0x11223344u;
	*reg(G8_GPU + GPU_WORD(G8_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE)) = 0u;
	gen8_fence_drop_reads = 200u;           /* forces g8_fenced_write/ring_run to fail immediately */
	gen8_preempt_setup();
	gen8_fence_drop_reads = 0;
	CHECK(!os_atomic_load(&gen8_preempt_on, acquire), "preemption off after ring_run failure");
	CHECK(*reg(G8_GPU + GPU_WORD(G8_CP_CONTEXT_SWITCH_SMMU_INFO)) == 0xdeadbeefu &&
	    *reg(G8_GPU + GPU_WORD(G8_CP_CONTEXT_SWITCH_SMMU_INFO) + 4u) == 0x11223344u &&
	    *reg(G8_GPU + GPU_WORD(G8_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE)) == 0u,
	    "context-switch registers restored after ring_run failure");
	CHECK(adreno_core_ring1.memory == 0 && g8_core_smmu_info.memory == 0 && g8_core_postamble.memory == 0 &&
	    g8_core_record[0].memory == 0 && g8_core_record[1].memory == 0,
	    "all 5 preemption blocks freed after ring_run failure");

	/* Case C: kernel_thread_start failure restores HW regs, clears pseudo regs, and frees blocks */
	gen8_auto_rptr = true;
	gen8_fail_thread_start = true;
	gen8_thread_start_hook_active = true;
	gen8_preempt_on_at_thread_start = false;
	gen8_preempt_setup();
	gen8_fail_thread_start = false;
	CHECK(gen8_preempt_on_at_thread_start, "gen8_preempt_on published BEFORE kernel_thread_start (no startup race)");
	CHECK(!os_atomic_load(&gen8_preempt_on, acquire) && os_atomic_load(&g8_preempt_running, acquire) == 0u,
	    "preemption cleared after kernel_thread_start failure");
	CHECK(*reg(G8_GPU + GPU_WORD(G8_CP_CONTEXT_SWITCH_SMMU_INFO)) == 0xdeadbeefu &&
	    *reg(G8_GPU + GPU_WORD(G8_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE)) == 0u,
	    "context-switch registers restored after kernel_thread_start failure");
	CHECK(adreno_core_ring1.memory == 0 && g8_core_smmu_info.memory == 0 && g8_core_postamble.memory == 0 &&
	    g8_core_record[0].memory == 0 && g8_core_record[1].memory == 0,
	    "all 5 preemption blocks freed after kernel_thread_start failure");

	/* Case C2: if kernel_thread_start fails AND clear-pseudo-regs ring_run fails, buffers stay pinned (no SMMU UAF) */
	gen8_auto_rptr = true;
	gen8_fail_thread_start = true;
	gen8_fail_clear_pseudo_ring_run = true;
	gen8_thread_start_hook_active = true;
	gen8_preempt_on_at_thread_start = false;
	*reg(G8_GPU + GPU_WORD(G8_CP_CONTEXT_SWITCH_SMMU_INFO)) = 0xdeadbeefu;
	*reg(G8_GPU + GPU_WORD(G8_CP_CONTEXT_SWITCH_SMMU_INFO) + 4u) = 0x11223344u;
	*reg(G8_GPU + GPU_WORD(G8_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE)) = 0u;
	gen8_preempt_setup();
	gen8_fail_clear_pseudo_ring_run = false;
	gen8_fail_thread_start = false;
	*reg(G8_GPU + GPU_WORD(G8_CP_HW_FAULT_STATUS_PIPE)) = 0u;
	CHECK(!os_atomic_load(&gen8_preempt_on, acquire), "preemption off when clear-pseudo-regs fails");
	CHECK(adreno_core_ring1.memory != 0 && g8_core_smmu_info.memory != 0 && g8_core_postamble.memory != 0 &&
	    g8_core_record[0].memory != 0 && g8_core_record[1].memory != 0,
	    "preemption blocks stay pinned when clear-pseudo-regs ring_run fails");
	adreno_block_free(&adreno_core_space, &g8_core_record[1]);
	adreno_block_free(&adreno_core_space, &g8_core_record[0]);
	adreno_block_free(&adreno_core_space, &g8_core_postamble);
	adreno_block_free(&adreno_core_space, &g8_core_smmu_info);
	adreno_block_free(&adreno_core_space, &adreno_core_ring1);

	/* Case C3: simulate CP stall/fault during a8xx_preempt_start AFTER ring_send() publishes WPTR */
	*reg(G8_GPU + GPU_WORD(G8_CP_HW_FAULT_STATUS_PIPE)) = 1u;
	gen8_preempt_setup();
	*reg(G8_GPU + GPU_WORD(G8_CP_HW_FAULT_STATUS_PIPE)) = 0u;
	CHECK(!os_atomic_load(&gen8_preempt_on, acquire), "preemption off after post-WPTR CP fault");
	CHECK(adreno_core_ring1.memory != 0 && g8_core_smmu_info.memory != 0 && g8_core_postamble.memory != 0 &&
	    g8_core_record[0].memory != 0 && g8_core_record[1].memory != 0,
	    "preemption blocks remain pinned when a8xx_preempt_start fails after WPTR publish");
	/* Clean up the pinned test blocks before Case D */
	adreno_block_free(&adreno_core_space, &g8_core_record[1]);
	adreno_block_free(&adreno_core_space, &g8_core_record[0]);
	adreno_block_free(&adreno_core_space, &g8_core_postamble);
	adreno_block_free(&adreno_core_space, &g8_core_smmu_info);
	adreno_block_free(&adreno_core_space, &adreno_core_ring1);

	/* Case D: successful setup keeps poller running until gen8_preempt_stop() */
	gen8_preempt_on_at_thread_start = false;
	gen8_preempt_setup();
	CHECK(gen8_preempt_on_at_thread_start && os_atomic_load(&gen8_preempt_on, acquire),
	    "gen8_preempt_on active before and after thread start");
	usleep(10000);
	CHECK(os_atomic_load(&g8_preempt_running, acquire) == 1u, "poller thread stayed alive (did not exit early)");
	CHECK(gen8_preempt_stop(), "gen8_preempt_stop confirmed poller exit");
	CHECK(os_atomic_load(&g8_preempt_running, acquire) == 0u && !os_atomic_load(&gen8_preempt_on, acquire),
	    "gen8_preempt_stop stopped poller cleanly");

	/* Case E: stuck preemption worker causes gen8_preempt_stop() to return false and hakios_gpu_stop() to skip gpu_block_stop() */
	os_atomic_store(&g8_preempt_running, 1u, release);
	os_atomic_store(&gen8_preempt_on, true, release);
	gen8_preempt_halted = false;
	adreno_gpu_kept = true;
	adreno_cx_off = false;
	hakios_gpu_stop();
	CHECK(!adreno_cx_off, "hakios_gpu_stop skipped gpu_block_stop when gen8_preempt_stop timed out");
	CHECK(os_atomic_load(&gen8_preempt_on, acquire) && gen8_preempt_halted,
	    "gen8_preempt_stop signaled halt and preserved preemption state on timeout");
	os_atomic_store(&g8_preempt_running, 0u, release);
	CHECK(gen8_preempt_stop() && !os_atomic_load(&gen8_preempt_on, acquire),
	    "gen8_preempt_stop succeeds once preemption worker exits");
	gen8_auto_rptr = false;
	gen8_thread_start_hook_active = false;
}

/* 15. Gen8 GPU governor: 120 Hz thermal floor (idx 10 = 578 MHz, narrowed ~50% start), EWMA ramp, and boost */
static void
gen8_gpu_gov_thermal_decoupling_and_ramp(void)
{
	const uint32_t min_idx = 1u;    /* 160 MHz */
	const uint32_t max_idx = 15u;   /* 1000 MHz */
	const uint32_t th_of = 20u;
	uint32_t down_ticks = 0, high_ticks = 0;

	phone_gen8();

	/* Mild thermal steps 0..4 (< ~25% of 20) leave GPU unthrottled at max_idx (1000 MHz) */
	for (uint32_t s = 0; s < GPU_GOV_THERMAL_START; s++) {
		uint32_t cap = gpu_gov_compute_cap(min_idx, max_idx, s, th_of, 0u);

		CHECK(cap == max_idx, "th_s=%u/%u leaves GPU unthrottled (cap=%u expected %u)", s, th_of, cap, max_idx);
	}
	/* Step 5 begins scaling down smoothly from max_idx, staying >= GPU_GOV_THERMAL_FLOOR_IDX (10 = 578 MHz) through step 17 */
	{
		uint32_t cap5 = gpu_gov_compute_cap(min_idx, max_idx, GPU_GOV_THERMAL_START, th_of, 0u);

		CHECK(cap5 < max_idx && cap5 >= GPU_GOV_THERMAL_FLOOR_IDX,
		    "th_s=%u/%u begins throttling cleanly (cap=%u)", GPU_GOV_THERMAL_START, th_of, cap5);
		for (uint32_t s = GPU_GOV_THERMAL_START; s < GPU_GOV_THERMAL_CRIT; s++) {
			uint32_t cap = gpu_gov_compute_cap(min_idx, max_idx, s, th_of, 0u);

			CHECK(cap >= GPU_GOV_THERMAL_FLOOR_IDX && cap <= max_idx,
			    "th_s=%u/%u honors active floor idx %u (got %u)", s, th_of, GPU_GOV_THERMAL_FLOOR_IDX, cap);
		}
	}
	/* Critical thermal (>= 18) lifts the active floor down toward min_idx (160 MHz at 20/20) */
	{
		uint32_t cap18 = gpu_gov_compute_cap(min_idx, max_idx, 18u, th_of, 0u);
		uint32_t cap20 = gpu_gov_compute_cap(min_idx, max_idx, 20u, th_of, 0u);

		CHECK(cap18 < GPU_GOV_THERMAL_FLOOR_IDX && cap18 > min_idx,
		    "th_s=18/%u lifts active floor (cap=%u)", th_of, cap18);
		CHECK(cap20 == min_idx, "th_s=20/%u reaches min_idx=%u (got %u)", th_of, min_idx, cap20);
	}
	/* Thermal guard / LPM still caps cleanly, and floor never exceeds max_idx when max_idx < floor */
	CHECK(gpu_gov_compute_cap(min_idx, max_idx, 0u, th_of, 9u) == min_idx, "th_g=9 caps to min_idx");
	CHECK(gpu_gov_compute_cap(min_idx, 5u, 15u, th_of, 0u) <= 5u, "floor never exceeds max_idx=5");

	/* Narrowed SCMI ceiling (th_of < 20): start at ~50% so minor CPU steps do not clamp GPU.
	 * Case A: th_of = 11 -> start=6, crit=10 */
	{
		const uint32_t narrow_of = 11u;

		for (uint32_t s = 0; s < 6u; s++) {
			uint32_t cap = gpu_gov_compute_cap(min_idx, max_idx, s, narrow_of, 0u);

			CHECK(cap == max_idx, "th_s=%u/%u leaves GPU unthrottled (cap=%u expected %u)", s, narrow_of, cap, max_idx);
		}
		uint32_t cap6 = gpu_gov_compute_cap(min_idx, max_idx, 6u, narrow_of, 0u);
		CHECK(cap6 < max_idx && cap6 >= GPU_GOV_THERMAL_FLOOR_IDX,
		    "th_s=6/%u begins scaling cleanly at proportional ~50%% start=6 (cap=%u)", narrow_of, cap6);
		for (uint32_t s = 6u; s < 10u; s++) {
			uint32_t cap = gpu_gov_compute_cap(min_idx, max_idx, s, narrow_of, 0u);

			CHECK(cap >= GPU_GOV_THERMAL_FLOOR_IDX && cap <= max_idx,
			    "th_s=%u/%u honors active floor idx %u (got %u)", s, narrow_of, GPU_GOV_THERMAL_FLOOR_IDX, cap);
		}
		uint32_t cap10 = gpu_gov_compute_cap(min_idx, max_idx, 10u, narrow_of, 0u);
		uint32_t cap11 = gpu_gov_compute_cap(min_idx, max_idx, 11u, narrow_of, 0u);
		CHECK(cap10 < GPU_GOV_THERMAL_FLOOR_IDX && cap10 > min_idx,
		    "th_s=10/%u lifts active floor at proportional crit=10 (cap=%u)", narrow_of, cap10);
		CHECK(cap11 == min_idx, "th_s=11/%u reaches min_idx=%u (got %u)", narrow_of, min_idx, cap11);
	}

	/* Case B: live M7.5 SM8850 narrowed ceiling th_of = 7 (scmi_max=17 / scmi_prime_max=15):
	 * start = 4 (~50%), crit = 6 (~90%). Step 2 -> full max_idx, step 4 -> >= 578 MHz floor, step 7 crit -> min_idx. */
	{
		const uint32_t m75_of = 7u;

		for (uint32_t s = 0; s < 4u; s++) {
			uint32_t cap = gpu_gov_compute_cap(min_idx, max_idx, s, m75_of, 0u);

			CHECK(cap == max_idx, "th_s=%u/7 leaves GPU unthrottled at max_idx=%u (got %u)", s, max_idx, cap);
		}
		uint32_t cap4 = gpu_gov_compute_cap(min_idx, max_idx, 4u, m75_of, 0u);
		uint32_t cap5 = gpu_gov_compute_cap(min_idx, max_idx, 5u, m75_of, 0u);
		uint32_t cap6 = gpu_gov_compute_cap(min_idx, max_idx, 6u, m75_of, 0u);
		uint32_t cap7 = gpu_gov_compute_cap(min_idx, max_idx, 7u, m75_of, 0u);

		CHECK(cap4 < max_idx && cap4 >= GPU_GOV_THERMAL_FLOOR_IDX,
		    "th_s=4/7 scales down while staying >= 578 MHz floor idx 10 (got %u)", cap4);
		CHECK(cap5 >= GPU_GOV_THERMAL_FLOOR_IDX && cap5 <= cap4,
		    "th_s=5/7 stays >= 578 MHz floor idx 10 (got %u)", cap5);
		CHECK(cap6 < GPU_GOV_THERMAL_FLOOR_IDX && cap6 > min_idx,
		    "th_s=6/7 (crit) lifts floor below idx 10 (got %u)", cap6);
		CHECK(cap7 == min_idx, "th_s=7/7 (crit max) reaches min_idx=%u (got %u)", min_idx, cap7);
	}

	/* Everyday efficiency constants: 16 ms poll, boost ~580 MHz (idx 10 = 578 MHz on SM8850 Bin 1 / 120 ms),
	 * wake ~425 MHz (idx 7 = 422 MHz), down hyst 4 (~64 ms), idle 250 ms, thermal start 5 (~25% of 20),
	 * floor ~580 MHz (idx 10 = 578 MHz), and 726 MHz -> bw_idx 5 */
	const uint32_t wake_idx = gpu_gov_idx_for_khz(adreno_gpu_profile, GPU_GOV_WAKE_KHZ, GPU_GOV_WAKE_IDX);
	const uint32_t boost_idx = gpu_gov_idx_for_khz(adreno_gpu_profile, GPU_GOV_BOOST_KHZ, GPU_GOV_BOOST_IDX);
	const uint32_t floor_idx = gpu_gov_idx_for_khz(adreno_gpu_profile, GPU_GOV_THERMAL_FLOOR_KHZ, GPU_GOV_THERMAL_FLOOR_IDX);

	CHECK(GPU_GOV_MS == 16u && GPU_GOV_IDLE_MS == 250u,
	    "GPU_GOV_MS=16, GPU_GOV_IDLE_MS=250 (got %u / %u)", GPU_GOV_MS, GPU_GOV_IDLE_MS);
	CHECK(boost_idx == 10u && GPU_GOV_BOOST_KHZ == 580000u && GPU_GOV_BOOST_MS == 120u,
	    "SM8850 Bin 1 boost resolves to idx 10 (578 MHz) / 120 ms (got %u / %u / %u)",
	    boost_idx, GPU_GOV_BOOST_KHZ, GPU_GOV_BOOST_MS);
	CHECK(wake_idx == 7u && floor_idx == 10u && GPU_GOV_WAKE_KHZ == 425000u &&
	    GPU_GOV_THERMAL_FLOOR_KHZ == 580000u && GPU_GOV_DOWN_HYST == 4u && GPU_GOV_THERMAL_START == 5u,
	    "SM8850 Bin 1 wake=7 (422 MHz), floor=10 (578 MHz), DOWN_HYST=4, TH_START=5 (got %u / %u / %u / %u)",
	    wake_idx, floor_idx, GPU_GOV_DOWN_HYST, GPU_GOV_THERMAL_START);
	CHECK(gen8_bw_idx_for_khz(726000u) == 5u && gen8_bw_idx_for_khz(578000u) == 3u &&
	    gen8_bw_idx_for_khz(422000u) == 3u && gen8_bw_idx_for_khz(382000u) == 2u,
	    "gen8_bw_idx_for_khz matches SM8850 operating points (726=%u 578=%u 422=%u 382=%u)",
	    gen8_bw_idx_for_khz(726000u), gen8_bw_idx_for_khz(578000u),
	    gen8_bw_idx_for_khz(422000u), gen8_bw_idx_for_khz(382000u));
	CHECK(gpu_gov_compute_target(min_idx, max_idx, 9u, wake_idx, boost_idx, 0u, 0u, 0u, false, true, false, false, &down_ticks, &high_ticks) == min_idx,
	    "idle without boost drops to min_idx");
	CHECK(gpu_gov_compute_target(min_idx, max_idx, min_idx, wake_idx, boost_idx, 0u, 0u, 0u, false, true, true, false, &down_ticks, &high_ticks) == boost_idx,
	    "active boost raises target from idle to boost_idx (578 MHz)");
	CHECK(gpu_gov_compute_target(min_idx, 8u, min_idx, wake_idx, boost_idx, 0u, 0u, 0u, false, true, true, false, &down_ticks, &high_ticks) == 8u,
	    "active boost respects thermal cap when cap < boost_idx");
	CHECK(gpu_gov_compute_target(min_idx, max_idx, min_idx, wake_idx, boost_idx, 0u, 0u, 1u, true, false, false, true, &down_ticks, &high_ticks) == wake_idx,
	    "wake from idle_sleep starts at wake_idx (idx 7 = 422 MHz)");
	CHECK(gpu_gov_compute_target(min_idx, 6u, min_idx, wake_idx, boost_idx, 0u, 0u, 1u, true, false, false, true, &down_ticks, &high_ticks) == 6u,
	    "wake from idle_sleep respects thermal cap when cap < wake_idx");

	/* Proportional ramp: raw>=85 (+4 tick 1, cap tick 2), eff>=70 (+2), eff>=50 (+1), 25<=ewma<50 (hold) */
	high_ticks = 0; down_ticks = 0;
	CHECK(gpu_gov_compute_target(min_idx, max_idx, 5u, wake_idx, boost_idx, 85u, 40u, 1u, true, false, false, false, &down_ticks, &high_ticks) == 9u && high_ticks == 1u,
	    "raw_busy=85 tick 1 ramps by +4 (5 -> 9)");
	CHECK(gpu_gov_compute_target(min_idx, max_idx, 9u, wake_idx, boost_idx, 90u, 58u, 1u, true, false, false, false, &down_ticks, &high_ticks) == max_idx,
	    "sustained raw_busy>=85 tick 2 jumps directly to cap");
	CHECK(gpu_gov_compute_target(min_idx, max_idx, 5u, wake_idx, boost_idx, 70u, 45u, 1u, false, false, false, false, &down_ticks, &high_ticks) == 7u && high_ticks == 0u,
	    "eff_busy=70 ramps by +2 (5 -> 7)");
	CHECK(gpu_gov_compute_target(min_idx, max_idx, 5u, wake_idx, boost_idx, 40u, 52u, 1u, false, false, false, false, &down_ticks, &high_ticks) == 6u,
	    "eff_busy=52 (via ewma) ramps by +1 (5 -> 6)");
	CHECK(gpu_gov_compute_target(min_idx, max_idx, 7u, wake_idx, boost_idx, 30u, 30u, 1u, true, false, false, false, &down_ticks, &high_ticks) == 7u && down_ticks == 0u,
	    "25<=ewma<50 holds without ramping or stepping down");

	/* Step-down hysteresis: ewma<25 increments down_ticks EVEN WHEN active_now==true (no fake 60% slam!) */
	down_ticks = 0; high_ticks = 0;
	for (uint32_t t = 1u; t < GPU_GOV_DOWN_HYST; t++) {
		CHECK(gpu_gov_compute_target(min_idx, max_idx, 9u, wake_idx, boost_idx, 15u, 15u, 1u, true, false, false, false, &down_ticks, &high_ticks) == 9u &&
		    down_ticks == t, "tick %u/%u low busy with active_now=true holds and increments down_ticks", t, GPU_GOV_DOWN_HYST);
	}
	CHECK(gpu_gov_compute_target(min_idx, max_idx, 9u, wake_idx, boost_idx, 15u, 15u, 1u, true, false, false, false, &down_ticks, &high_ticks) == 8u && down_ticks == 0u,
	    "tick %u (GPU_GOV_DOWN_HYST) with 10<=ewma<25 steps down -1 (9 -> 8)", GPU_GOV_DOWN_HYST);

	/* ewma < 10 steps down -2 after GPU_GOV_DOWN_HYST ticks */
	down_ticks = 0;
	for (uint32_t t = 1u; t < GPU_GOV_DOWN_HYST; t++) {
		CHECK(gpu_gov_compute_target(min_idx, max_idx, 9u, wake_idx, boost_idx, 5u, 5u, 1u, true, false, false, false, &down_ticks, &high_ticks) == 9u &&
		    down_ticks == t, "very-low busy tick %u/%u holds", t, GPU_GOV_DOWN_HYST);
	}
	CHECK(gpu_gov_compute_target(min_idx, max_idx, 9u, wake_idx, boost_idx, 5u, 5u, 1u, true, false, false, false, &down_ticks, &high_ticks) == 7u && down_ticks == 0u,
	    "very-low busy tick %u (ewma<10) steps down -2 (9 -> 7)", GPU_GOV_DOWN_HYST);

	/* Alternate synthetic Gen8 OPP table (different count & frequencies) resolves by kHz, not hardcoded SM8850 indices */
	{
		static const uint32_t alt_khz[8] = {
			200000u, 310000u, 380000u, 420000u, 520000u, 610000u, 760000u, 920000u,
		};
		struct adreno_board_profile alt = gen8_test_profile;
		const struct adreno_board_profile *saved = adreno_gpu_profile;

		alt.speed_count = 9u;           /* off + 8 OPPs (indices 1..8) */
		alt.default_speed = 1u;
		memset(alt.speeds, 0, sizeof(alt.speeds));
		for (unsigned i = 0; i < 8u; i++) {
			alt.speeds[i + 1u].khz = alt_khz[i];
			alt.speeds[i + 1u].level = 0x40u + i * 0x10u;
		}
		uint32_t alt_boost = gpu_gov_idx_for_khz(&alt, GPU_GOV_BOOST_KHZ, GPU_GOV_BOOST_IDX);
		uint32_t alt_wake = gpu_gov_idx_for_khz(&alt, GPU_GOV_WAKE_KHZ, GPU_GOV_WAKE_IDX);
		uint32_t alt_floor = gpu_gov_idx_for_khz(&alt, GPU_GOV_THERMAL_FLOOR_KHZ, GPU_GOV_THERMAL_FLOOR_IDX);

		CHECK(alt_boost == 5u && alt_wake == 4u && alt_floor == 5u,
		    "synthetic 8-OPP table resolves boost=5 (520 MHz), wake=4 (420 MHz), floor=5 (520 MHz): got %u/%u/%u",
		    alt_boost, alt_wake, alt_floor);
		adreno_gpu_profile = &alt;
		CHECK(gpu_gov_compute_cap(1u, 8u, 15u, 20u, 0u) == 5u,
		    "synthetic Gen8 thermal cap honors frequency-resolved floor idx 5 (520 MHz), got %u",
		    gpu_gov_compute_cap(1u, 8u, 15u, 20u, 0u));
		CHECK(gpu_gov_compute_target(1u, 8u, 1u, alt_wake, alt_boost, 0u, 0u, 1u, true, false, false, true, &down_ticks, &high_ticks) == 4u,
		    "synthetic Gen8 wake targets idx 4 (420 MHz)");
		CHECK(gpu_gov_compute_target(1u, 8u, 1u, alt_wake, alt_boost, 0u, 0u, 0u, false, true, true, false, &down_ticks, &high_ticks) == 5u,
		    "synthetic Gen8 boost targets idx 5 (520 MHz)");

		/* Edge cases: all non-zero OPPs exceed target_khz -> idx 1; all-zero speeds -> clamped fallback; NULL -> fallback */
		struct adreno_board_profile high = alt;
		high.speed_count = 4u;
		high.speeds[1].khz = 600000u;
		high.speeds[2].khz = 700000u;
		high.speeds[3].khz = 900000u;
		CHECK(gpu_gov_idx_for_khz(&high, GPU_GOV_THERMAL_FLOOR_KHZ, GPU_GOV_THERMAL_FLOOR_IDX) == 1u,
		    "all OPPs above target_khz return idx 1");
		struct adreno_board_profile zeroed = alt;
		zeroed.speed_count = 6u;        /* valid indices 1..5 */
		memset(zeroed.speeds, 0, sizeof(zeroed.speeds));
		CHECK(gpu_gov_idx_for_khz(&zeroed, GPU_GOV_BOOST_KHZ, GPU_GOV_BOOST_IDX) == 5u &&
		    gpu_gov_idx_for_khz(&zeroed, GPU_GOV_BOOST_KHZ, 0u) == 1u,
		    "all-zero speeds clamp fallback to [1, speed_count-1]");
		CHECK(gpu_gov_idx_for_khz(NULL, GPU_GOV_BOOST_KHZ, GPU_GOV_BOOST_IDX) == GPU_GOV_BOOST_IDX,
		    "NULL profile returns fallback_idx");
		adreno_gpu_profile = saved;
	}
}

/* 16. Gen8 GPU governor thread: zero-wakeup indefinite idle sleep, hakios_gpu_boost wakeup, and clean quiesce */
static void
gen8_gpu_gov_boost_idle_sleep_and_teardown(void)
{
	phone_gen8();
	fake_delay_divisor = 1;
	adreno_hfi = calloc(1, HFI_QUEUE_AT(HFI_QUEUES));
	for (unsigned i = 0; i < HFI_QUEUES; i++) {
		adreno_hfi->queue[i].words = HFI_QUEUE_WORDS;
	}
	gen8_hfi_doorbell_hook = gen8_mock_hfi_ack_without_irq;
	adreno_gpu_profile = &gen8_test_profile;
	gen8_test_profile.default_speed = 1u;   /* 160 MHz */
	gpu_gov = 1u;
	gpu_gov_max_idx = 15u;                  /* 1000 MHz */
	adreno_gpu_kept = true;
	adreno_gpu_gx_lost = false;
	adreno_gmu_talks = true;
	adreno_core_is_on = true;
	gen8_active_perf_idx = 1u;
	adreno_core_khz = adreno_gpu_profile->speeds[1].khz;
	os_atomic_store(&adreno_gpu_committed_fence, 0u, release);
	os_atomic_store(&adreno_gpu_last_submit_at, 0ull, release);
	os_atomic_store(&gpu_boost_at, 0ull, release);
	os_atomic_store(&adreno_gpu_submit_seq, 0u, release);
	test_thermal_step_val = 4u;             /* mild thermal step 4/20 (< GPU_GOV_THERMAL_START=5) */
	test_thermal_step_of = 20u;

	gpu_gov_start();
	CHECK(os_atomic_load(&gpu_gov_running, acquire) == 1u, "gpu_gov thread started");

	/* Wait up to 300 ms for idle governor to enter indefinite sleep at min_idx (160 MHz) */
	for (unsigned i = 0; i < 60 && os_atomic_load(&gpu_gov_sleeping, acquire) == 0u; i++) {
		usleep(5000);
	}
	CHECK(os_atomic_load(&gpu_gov_sleeping, acquire) == 1u && gen8_active_perf_idx == 1u,
	    "idle governor entered indefinite sleep at min_idx=1 (sleeping=%u idx=%u)",
	    os_atomic_load(&gpu_gov_sleeping, acquire), gen8_active_perf_idx);

	/* Trigger touch/animation boost -> must wake immediately and vote idx 10 (578 MHz) despite thermal 4/20 */
	hakios_gpu_boost();
	for (unsigned i = 0; i < 60 && gen8_active_perf_idx != GPU_GOV_BOOST_IDX; i++) {
		usleep(5000);
	}
	CHECK(gen8_active_perf_idx == GPU_GOV_BOOST_IDX && adreno_core_khz == 578000u,
	    "hakios_gpu_boost woke sleeping governor to 578 MHz (idx=%u khz=%u)", gen8_active_perf_idx, adreno_core_khz);

	/* Wait for boost (120 ms) to expire -> returns to min_idx (160 MHz) and re-enters indefinite sleep */
	for (unsigned i = 0; i < 160 && os_atomic_load(&gpu_gov_sleeping, acquire) == 0u; i++) {
		usleep(5000);
	}
	CHECK(os_atomic_load(&gpu_gov_sleeping, acquire) == 1u && gen8_active_perf_idx == 1u && adreno_core_khz == 160000u,
	    "governor returned to 160 MHz and re-entered indefinite sleep after boost expired (sleeping=%u idx=%u khz=%u)",
	    os_atomic_load(&gpu_gov_sleeping, acquire), gen8_active_perf_idx, adreno_core_khz);

	/* Quiescing while indefinitely sleeping must wake and terminate cleanly without hanging */
	CHECK(gpu_gov_quiesce() && os_atomic_load(&gpu_gov_running, acquire) == 0u &&
	    os_atomic_load(&gpu_gov_sleeping, acquire) == 0u,
	    "gpu_gov_quiesce cleanly woke and stopped indefinitely sleeping governor");

	/* Panic quiesce sets gpu_gov_stop */
	os_atomic_store(&gpu_gov_stop, 0u, release);
	adreno_cx_off = true;
	hakios_adreno_quiesce();
	CHECK(os_atomic_load(&gpu_gov_stop, acquire) == 1u, "hakios_adreno_quiesce sets gpu_gov_stop");

	gen8_hfi_doorbell_hook = NULL;
	test_thermal_step_val = 0u;
	test_thermal_step_of = 0u;
	adreno_gpu_kept = false;
	free((void *)adreno_hfi);
	adreno_hfi = NULL;
}

/* 17. M2 Priority 3 defaults: extended 30s kept-buffer TTL, opt-in gpu8_preempt=0 & gpu_ifpc=0 defaults */
static void
gen8_gpu_kept_ttl_and_preempt_defaults(void)
{
	CHECK(hakios_gpu_kept_seconds == 30u,
	    "hakios_gpu_kept_seconds default is 30s (got %u)", hakios_gpu_kept_seconds);
	CHECK(gpu8_preempt_arg == 0u,
	    "gpu8_preempt_arg remains 0 by default for live A/B testing (got %u)", gpu8_preempt_arg);
	CHECK(gpu_ifpc == 0u,
	    "gpu_ifpc remains 0 by default until A/B bench verified (got %u)", gpu_ifpc);
	CHECK(hakios_gpu_fair_ms == 30u,
	    "hakios_gpu_fair_ms default is 30ms (got %u)", hakios_gpu_fair_ms);
}

/* 18. SPACE_TABLES=2064 + TLBI-ordered L3 table reclaim (retire on live==0, recycle ONLY after TLBSYNC) */
static void
space_tables_reclaim_tlbi_order(void)
{
	const uint64_t va0 = 0x10000000ull;     /* 2 MiB region A */
	const uint64_t va1 = 0x10200000ull;     /* 2 MiB region B */
	const uint64_t va2 = 0x10400000ull;     /* 2 MiB region C */
	uint32_t context, count_after_va0, count_after_va1, count_after_va2;
	int16_t retired_idx;
	uint64_t *l2;

	CHECK(SPACE_TABLES == 2064u, "SPACE_TABLES raised to 2064 (got %u)", (unsigned)SPACE_TABLES);
	phone_gen8();
	adreno_smmu_page = 0x1000;
	adreno_smmu_pages = 16;
	adreno_core_space.table_count = 0;
	adreno_core_space.root = NULL;
	adreno_core_space.last_entry = NULL;
	adreno_core_space.last_table = NULL;
	adreno_core_space.last_changed = 0;
	adreno_core_space.free_head = -1;
	adreno_core_space.retire_head = -1;
	adreno_core_space.lists_inited = true;
	adreno_gpu_kept = true;
	context = adreno_smmu_context(&adreno_core_space);

	/* Map 2 pages in region A -> creates L1, L2, L3 (3 tables), L3 live == 2 */
	CHECK(hakios_gpu_map(va0, 0x80000000ull, false), "map va0 page 0");
	CHECK(hakios_gpu_map(va0 + 4096ull, 0x80001000ull, false), "map va0 page 1");
	hakios_gpu_mapped();
	count_after_va0 = adreno_core_space.table_count;
	CHECK(count_after_va0 == 3u, "L1+L2+L3 created (table_count=%u)", count_after_va0);
	CHECK(adreno_core_space.tables[2].live == 2u, "L3 live count == 2 (got %u)", adreno_core_space.tables[2].live);
	CHECK(adreno_core_space.retire_head == -1 && adreno_core_space.free_head == -1, "no retired/free tables yet");

	/* Unmap 1 page -> L3 still live (1), L2 PTE still set, not retired */
	*reg(G8_SMMU + context + SMMU_CB_TLBSTATUS) = 0u;
	CHECK(hakios_gpu_unmap(va0, 4096ull), "unmap 1st page succeeds");
	CHECK(adreno_core_space.tables[2].live == 1u && adreno_core_space.retire_head == -1 && adreno_core_space.free_head == -1,
	    "L3 stays live with 1 remaining PTE (live=%u retire=%d free=%d)",
	    adreno_core_space.tables[2].live, adreno_core_space.retire_head, adreno_core_space.free_head);

	/* Simulate TLBSYNC failure while unmapping last page of va0 -> retired but NEVER zeroed/recycled! */
	*reg(G8_SMMU + context + SMMU_CB_TLBSTATUS) = 1u;
	CHECK(!hakios_gpu_unmap(va0 + 4096ull, 4096ull), "hakios_gpu_unmap fails when TLBSTATUS stays busy");
	l2 = adreno_core_space.tables[1].table;
	CHECK(l2[(va0 >> 21) & 0x1ff] == 0ull, "parent L2 PTE cleared when L3 reached live==0");
	retired_idx = adreno_core_space.retire_head;
	CHECK(retired_idx == 2 && adreno_core_space.free_head == -1,
	    "empty L3 stays in retire_head=%d and NOT in free_head=%d after failed TLBSYNC",
	    retired_idx, adreno_core_space.free_head);

	/* Mapping va1 while va0's L3 is only retired (not freed) must NOT reuse table 2 */
	CHECK(hakios_gpu_map(va1, 0x80002000ull, false), "map va1 page 0");
	hakios_gpu_mapped();
	count_after_va1 = adreno_core_space.table_count;
	CHECK(count_after_va1 == count_after_va0 + 1u && adreno_core_space.retire_head == 2 && adreno_core_space.free_head == -1,
	    "retired L3 was NOT reused before TLBSYNC (count %u -> %u, retire=%d, free=%d)",
	    count_after_va0, count_after_va1, adreno_core_space.retire_head, adreno_core_space.free_head);

	/* Now TLBSYNC succeeds on unmapping va1 -> drains BOTH retired L3 tables (3 and 2) onto free_head */
	*reg(G8_SMMU + context + SMMU_CB_TLBSTATUS) = 0u;
	CHECK(hakios_gpu_unmap(va1, 4096ull), "unmap va1 succeeds once TLBSYNC completes");
	CHECK(adreno_core_space.retire_head == -1 && adreno_core_space.free_head >= 0,
	    "retire_head drained (%d) into free_head (%d) after successful TLBSYNC",
	    adreno_core_space.retire_head, adreno_core_space.free_head);
	CHECK(in_memory(adreno_core_space.tables[2].table) && in_memory(adreno_core_space.tables[3].table),
	    "reclaimed L3 tables flushed to memory");

	/* Mapping va2 pops from free_head WITHOUT incrementing table_count */
	CHECK(hakios_gpu_map(va2, 0x80003000ull, false), "map va2 page 0");
	hakios_gpu_mapped();
	count_after_va2 = adreno_core_space.table_count;
	CHECK(count_after_va2 == count_after_va1,
	    "new L3 recycled from free_head without growing table_count (%u == %u)", count_after_va2, count_after_va1);
	CHECK(hakios_gpu_unmap(va2, 4096ull), "cleanup va2");
	adreno_gpu_kept = false;
}

/*
 * Batched SMMU unmap (hakios_gpu_unmap_defer + hakios_gpu_unmap_flush):
 * - empty batch issues 0 TLBIASID / 0 TLBSYNC MMIO writes;
 * - single BO issues 1 TLBIASID + 1 TLBSYNC and reclaims its L3 table;
 * - N BOs (16 distinct 2 MiB L3 regions) issue 0 TLBI writes during defer and EXACTLY 1 TLBIASID + 1 TLBSYNC on flush;
 * - TLBSYNC timeout retains retired L3 tables until a subsequent flush succeeds.
 */
static unsigned
count_writes_exact(vm_offset_t addr, unsigned from)
{
	unsigned n = 0;

	for (unsigned i = from; i < write_count && i < WRITES; i++) {
		if (writes[i].address == addr) {
			n++;
		}
	}
	return n;
}

static void
space_unmap_batched_tlbi(void)
{
	uint32_t context;
	vm_offset_t tlbi_addr, tlbsync_addr;
	unsigned mark;

	phone_gen8();
	adreno_smmu_page = 0x1000u;
	adreno_smmu_pages = 16u;
	adreno_core_space.table_count = 0;
	adreno_core_space.root = NULL;
	adreno_core_space.last_entry = NULL;
	adreno_core_space.last_table = NULL;
	adreno_core_space.last_changed = 0;
	adreno_core_space.free_head = -1;
	adreno_core_space.retire_head = -1;
	adreno_core_space.lists_inited = true;
	gpu_unmap_pending = false;
	adreno_gpu_kept = true;
	context = adreno_smmu_context(&adreno_core_space);
	tlbi_addr = G8_SMMU + context + SMMU_CB_TLBIASID;
	tlbsync_addr = G8_SMMU + context + SMMU_CB_TLBSYNC;
	*reg(G8_SMMU + context + SMMU_CB_TLBSTATUS) = 0u;

	/* 1. Empty batch -> 0 MMIO writes */
	mark = write_count;
	CHECK(hakios_gpu_unmap_flush(), "empty batch flush succeeds");
	CHECK(count_writes_exact(tlbi_addr, mark) == 0u && count_writes_exact(tlbsync_addr, mark) == 0u,
	    "empty batch issued 0 TLBIASID and 0 TLBSYNC writes");

	/* 2. Zero-size defer -> still empty batch */
	mark = write_count;
	hakios_gpu_unmap_defer(0x60000000ull, 0ull);
	CHECK(hakios_gpu_unmap_flush(), "zero-size defer flush succeeds");
	CHECK(count_writes_exact(tlbi_addr, mark) == 0u && count_writes_exact(tlbsync_addr, mark) == 0u,
	    "zero-size defer issued 0 TLBIASID and 0 TLBSYNC writes");

	/* 3. Single BO defer + flush -> 1 TLBIASID + 1 TLBSYNC */
	CHECK(hakios_gpu_map(0x60000000ull, 0x81000000ull, false), "map single BO");
	hakios_gpu_mapped();
	mark = write_count;
	hakios_gpu_unmap_defer(0x60000000ull, 4096ull);
	CHECK(count_writes_exact(tlbi_addr, mark) == 0u && count_writes_exact(tlbsync_addr, mark) == 0u,
	    "single defer issued 0 TLBI writes before flush");
	CHECK(hakios_gpu_unmap_flush(), "single BO flush succeeds");
	CHECK(count_writes_exact(tlbi_addr, mark) == 1u && count_writes_exact(tlbsync_addr, mark) == 1u,
	    "single BO flush issued exactly 1 TLBIASID and 1 TLBSYNC");
	CHECK(adreno_core_space.retire_head == -1 && adreno_core_space.free_head >= 0,
	    "single BO L3 reclaimed onto free_head");

	/* 4. 16 BOs across 16 distinct 2 MiB L3 regions -> 0 TLBI during defer, 1 TLBIASID + 1 TLBSYNC on flush */
	for (unsigned i = 0; i < 16u; i++) {
		uint64_t va = 0x62000000ull + (uint64_t)i * 0x200000ull;
		CHECK(hakios_gpu_map(va, 0x82000000ull + (uint64_t)i * 4096ull, false), "map batch BO %u", i);
	}
	hakios_gpu_mapped();
	mark = write_count;
	for (unsigned i = 0; i < 16u; i++) {
		uint64_t va = 0x62000000ull + (uint64_t)i * 0x200000ull;
		hakios_gpu_unmap_defer(va, 4096ull);
	}
	CHECK(count_writes_exact(tlbi_addr, mark) == 0u && count_writes_exact(tlbsync_addr, mark) == 0u,
	    "16x defer issued 0 TLBI writes before flush");
	CHECK(adreno_core_space.retire_head >= 0, "16 empty L3 tables queued in retire_head before flush");
	CHECK(hakios_gpu_unmap_flush(), "16-BO batch flush succeeds");
	CHECK(count_writes_exact(tlbi_addr, mark) == 1u && count_writes_exact(tlbsync_addr, mark) == 1u,
	    "16-BO batch flush issued exactly 1 TLBIASID and 1 TLBSYNC (got %u/%u)",
	    count_writes_exact(tlbi_addr, mark), count_writes_exact(tlbsync_addr, mark));
	CHECK(adreno_core_space.retire_head == -1 && adreno_core_space.free_head >= 0,
	    "all 16 retired L3 tables reclaimed after single batched flush");

	/* 5. TLBSYNC timeout in batched flush preserves retired L3 tables until retry succeeds */
	for (unsigned i = 0; i < 4u; i++) {
		uint64_t va = 0x66000000ull + (uint64_t)i * 0x200000ull;
		CHECK(hakios_gpu_map(va, 0x84000000ull + (uint64_t)i * 4096ull, false), "map timeout BO %u", i);
	}
	hakios_gpu_mapped();
	*reg(G8_SMMU + context + SMMU_CB_TLBSTATUS) = 1u;
	for (unsigned i = 0; i < 4u; i++) {
		uint64_t va = 0x66000000ull + (uint64_t)i * 0x200000ull;
		hakios_gpu_unmap_defer(va, 4096ull);
	}
	CHECK(!hakios_gpu_unmap_flush(), "batched flush fails when TLBSTATUS stays busy");
	CHECK(adreno_core_space.retire_head >= 0 && gpu_unmap_pending,
	    "retired tables and pending flag preserved after TLBSYNC timeout");
	*reg(G8_SMMU + context + SMMU_CB_TLBSTATUS) = 0u;
	mark = write_count;
	CHECK(hakios_gpu_unmap_flush(), "retry batched flush succeeds once TLBSTATUS clears");
	CHECK(count_writes_exact(tlbi_addr, mark) == 1u && count_writes_exact(tlbsync_addr, mark) == 1u,
	    "retry flush issued 1 TLBIASID and 1 TLBSYNC");
	CHECK(adreno_core_space.retire_head == -1 && !gpu_unmap_pending,
	    "retry flush drained all retired L3 tables");

	/* 6. Sysctl default checks for Sprint 3.4b pressure thresholds */
	CHECK(hakios_gpu_trim_low == 12u && hakios_gpu_spare_resume == 16u,
	    "GPU trim thresholds defaulted to 12/16 (got %u/%u)",
	    hakios_gpu_trim_low, hakios_gpu_spare_resume);
	adreno_gpu_kept = false;
}

static uint32_t ifpc_ack_words = 4u;
static uint32_t ifpc_ack_w2 = 0u;
static uint32_t ifpc_ack_w3 = 0u;
static uint32_t ifpc_last_req[4];

static void
gen8_mock_ifpc_hfi_ack(void)
{
	volatile uint32_t *q0 = (volatile uint32_t *)((vm_offset_t)adreno_hfi + HFI_QUEUE_AT(0));
	volatile uint32_t *q1 = (volatile uint32_t *)((vm_offset_t)adreno_hfi + HFI_QUEUE_AT(1));
	uint32_t r = adreno_hfi->queue[0].read % HFI_QUEUE_WORDS;
	uint32_t hdr = q0[r], words = (hdr >> 8) & 0xffu;
	uint32_t w = adreno_hfi->queue[1].write % HFI_QUEUE_WORDS;

	for (uint32_t i = 0; i < 4u && i < words; i++) {
		ifpc_last_req[i] = q0[(r + i) % HFI_QUEUE_WORDS];
	}
	adreno_hfi->queue[0].read = (r + ((words + 3u) / 4u) * 4u) % HFI_QUEUE_WORDS;
	q1[w] = (HFI_ANSWER << 16) | (ifpc_ack_words << 8) | 128u;
	q1[(w + 1u) % HFI_QUEUE_WORDS] = hdr;
	q1[(w + 2u) % HFI_QUEUE_WORDS] = ifpc_ack_w2;
	q1[(w + 3u) % HFI_QUEUE_WORDS] = ifpc_ack_w3;
	adreno_hfi->queue[1].write = (w + 4u) % HFI_QUEUE_WORDS;
}

/* 19. Gen8 IFPC: g8_fenced_write sticky clear + fence poll, gx_on GMU health, HFI_FEATURE_CTRL v5 ACK, power_off */
static void
gen8_ifpc_fenced_write_and_gx_on(void)
{
	const vm_offset_t clr_addr = G8_GMU + (G8_GMU_AHB_FENCE_STATUS_CLR_W * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t keepalive_addr = G8_GMU + (G8_GMU_GMU_PWR_COL_KEEPALIVE * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t preempt_ka_addr = G8_GMU + (G8_GMU_PWR_COL_PREEMPT_KEEPALIVE * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t fw_init_addr = G8_GMU + (G8_GMU_CM3_FW_INIT_RESULT_W * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t gmu_intr_addr = G8_GMU + (G8_GMU_GMU2HOST_INTR_INFO_W * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t pwr_state_addr = G8_GMU + (G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t pwr_clk_addr = G8_GMU + (G8_GMU_PWR_CLK_STATUS_W * 4u - (G8_GMU - G8_GPU));

	phone_gen8();
	fake_delay_divisor = 1000;

	/* 1. g8_fenced_write retries while AHB_FENCE_STATUS bit is set, without host write to AHB_FENCE_STATUS_CLR */
	gen8_fence_drop_reads = 2u;
	gen8_fence_drop_mask = 0u;
	write_count = 0;
	CHECK(g8_fenced_write(G8_CP_RB_WPTR, 42u, G8_AHB_FENCE_WRITEDROPPED0),
	    "g8_fenced_write recovers once GMU clears AHB_FENCE_STATUS");
	CHECK(written(clr_addr, G8_AHB_FENCE_WRITEDROPPED0, 0) < 0,
	    "g8_fenced_write must NOT write G8_GMU_AHB_FENCE_STATUS_CLR from host (matches msm_kgsl.ko:0x4ff94)");
	CHECK(*reg(G8_GPU + GPU_WORD(G8_CP_RB_WPTR)) == 42u, "retried WPTR write landed");

	/* 2. gx_on() under gpu_ifpc=1 checks GMU health instead of failing on PWR_CLK_STATUS & 3 */
	gpu_ifpc = 1u;
	adreno_gpu_gx_lost = false;
	*reg(pwr_clk_addr) = 3u;                /* GX collapsed in IFPC! */
	*reg(pwr_state_addr) = G8_GMU_PWR_STATE_IFPC;
	*reg(gmu_intr_addr) = 0u;
	*reg(fw_init_addr) = 0xbabefaceu;
	CHECK(gx_on("ifpc babeface") && !adreno_gpu_gx_lost, "gx_on accepts IFPC state with 0xbabeface");

	*reg(fw_init_addr) = GMU_STARTED;
	*reg(pwr_state_addr) = G8_GMU_PWR_STATE_ACTIVE;
	CHECK(gx_on("ifpc started active") && !adreno_gpu_gx_lost, "gx_on accepts active state with GMU_STARTED");

	*reg(gmu_intr_addr) = (1u << 15);       /* GMU watchdog bite in G8_GMU2HOST_FAULT_MASK */
	CHECK(!gx_on("ifpc fault") && adreno_gpu_gx_lost, "gx_on fails closed on GMU2HOST fault bit");

	adreno_gpu_gx_lost = false;
	*reg(gmu_intr_addr) = 0u;
	*reg(pwr_state_addr) = G8_GMU_PWR_STATE_SLUMBER; /* 0xf: SLUMBER is unhealthy while GPU is kept */
	CHECK(!gx_on("ifpc slumber pwr_state") && adreno_gpu_gx_lost, "gx_on fails closed on SLUMBER RPMH_POWER_STATE");

	adreno_gpu_gx_lost = false;
	*reg(pwr_state_addr) = 0xdeadbeefu;     /* corrupt register read */
	CHECK(!gx_on("ifpc corrupt pwr_state") && adreno_gpu_gx_lost, "gx_on fails closed on corrupt RPMH_POWER_STATE");

	adreno_gpu_gx_lost = false;
	*reg(pwr_state_addr) = G8_GMU_PWR_STATE_IFPC;
	*reg(fw_init_addr) = GMU_FAILED;
	CHECK(!gx_on("ifpc fw failed") && adreno_gpu_gx_lost, "gx_on fails closed on CM3_FW_INIT_RESULT failure");
	adreno_gpu_gx_lost = false;

	/* 3. HFI_FEATURE_CTRL (id=11, feature=9, data=0x1680) v5 4-dword ACK validation */
	adreno_hfi = calloc(1, HFI_QUEUE_AT(HFI_QUEUES));
	for (unsigned i = 0; i < HFI_QUEUES; i++) {
		adreno_hfi->queue[i].words = HFI_QUEUE_WORDS;
	}
	gen8_hfi_doorbell_hook = gen8_mock_ifpc_hfi_ack;
	*reg(fw_init_addr) = GMU_STARTED;

	ifpc_ack_words = 4u; ifpc_ack_w2 = 0u; ifpc_ack_w3 = 0u;
	CHECK(gen8_hfi_send_ifpc_ctrl(true, HFI_IFPC_HYST_DEFAULT), "valid 4-dword v5 ACK accepted");
	CHECK((ifpc_last_req[0] & 0xffu) == HFI_FEATURE_CTRL && ((ifpc_last_req[0] >> 8) & 0xffu) == 4u &&
	    ifpc_last_req[1] == HFI_FEATURE_IFPC && ifpc_last_req[2] == 1u &&
	    ifpc_last_req[3] == HFI_IFPC_HYST_DEFAULT,
	    "HFI_FEATURE_CTRL payload matches (hdr=%#x feat=%u en=%u data=%#x)",
	    ifpc_last_req[0], ifpc_last_req[1], ifpc_last_req[2], ifpc_last_req[3]);

	ifpc_ack_words = 3u; ifpc_ack_w2 = 0u; ifpc_ack_w3 = 0u;
	CHECK(!gen8_hfi_send_ifpc_ctrl(true, HFI_IFPC_HYST_DEFAULT), "short 3-dword ACK rejected");

	ifpc_ack_words = 4u; ifpc_ack_w2 = 0u; ifpc_ack_w3 = 1u;
	CHECK(!gen8_hfi_send_ifpc_ctrl(true, HFI_IFPC_HYST_DEFAULT), "nonzero words[3] v5 ACK rejected");

	/* 4. gen8_gmu_power_off skips RBBM_STATUS poll on RPMH_POWER_STATE==3 and clears both keepalives */
	ifpc_ack_words = 4u; ifpc_ack_w2 = 0u; ifpc_ack_w3 = 0u;
	*reg(pwr_state_addr) = G8_GMU_PWR_STATE_IFPC;
	*reg(pwr_clk_addr) = 3u;
	*reg(G8_GPU + GPU_WORD(G8_RBBM_STATUS)) = 0x80000000u;  /* would look busy if erroneously polled */
	*reg(keepalive_addr) = 1u;
	*reg(preempt_ka_addr) = 1u;
	adreno_core_runs = true;
	adreno_core_is_on = true;
	adreno_gmu_runs = true;
	adreno_gmu_talks = true;
	adreno_gpu_gx_lost = false;
	gen8_boot_slumber_held = false;
	adreno_rsc_awake = false;
	adreno_cx_ours = false;
	adreno_gmu_space_is_on = adreno_core_space_is_on = adreno_second_space_is_on = adreno_second_stream_is_on = false;
	write_count = 0;
	gen8_gmu_power_off();
	CHECK(!adreno_gpu_gx_lost, "gen8_gmu_power_off skipped RBBM poll when RPMH_POWER_STATE==3 (no false gpu_gx_lost)");
	CHECK(*reg(keepalive_addr) == 0u && *reg(preempt_ka_addr) == 0u,
	    "gen8_gmu_power_off cleared both GX and preempt keepalives before HFI_PREPARE_SLUMBER");
	{
		int ka_w = written(keepalive_addr, 0u, 0);
		int pka_w = written(preempt_ka_addr, 0u, 0);
		int doorbell_w = written(G8_GMU + (G8_GMU_HOST2GMU_INTR_SET_W * 4u - (G8_GMU - G8_GPU)), 1u, 0);

		CHECK(ka_w >= 0 && pka_w >= 0 && doorbell_w >= 0 && ka_w < doorbell_w && pka_w < doorbell_w,
		    "both keepalives cleared BEFORE HFI_PREPARE_SLUMBER doorbell (%d, %d < %d)", ka_w, pka_w, doorbell_w);
	}

	gen8_hfi_doorbell_hook = NULL;
	gpu_ifpc = 0u;
	free((void *)adreno_hfi);
	adreno_hfi = NULL;
}

/* 20. Gen8 IFPC XOCLK register offsets (0x1fca0..0x1fcab), 0x1fc41/0x1f7e9 aliases, and POWER_OFF_CYCLES (0x03) setup */
static void
gen8_ifpc_xoclk_regs_and_counter_setup(void)
{
	const vm_offset_t sel0_addr = G8_GMU + (G8_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_0 * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t sel1_addr = G8_GMU + (G8_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_1 * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t en_addr = G8_GMU + (G8_GMU_CX_GMU_POWER_COUNTER_ENABLE * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t xoclk4_l_addr = G8_GMU + (G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_4_L * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t xoclk4_h_addr = G8_GMU + (G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_4_H * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t legacy4_l_addr = G8_GMU + (0x1f84cu * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t legacy4_h_addr = G8_GMU + (0x1f84du * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t rpmh_pwr_addr = G8_GMU + (G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE * 4u - (G8_GMU - G8_GPU));

	/* 1. Exact Gen8 GMU register offsets verified against ColorOS msm_kgsl.ko & Mesa a6xx_gmu.xml / a8xx_perfcntrs.xml */
	CHECK(G8_GMU_CX_GMU_POWER_COUNTER_ENABLE == 0x1fc10u, "POWER_COUNTER_ENABLE == 0x1fc10");
	CHECK(G8_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_0 == 0x1fc40u, "SELECT_XOCLK_0 == 0x1fc40");
	CHECK(G8_GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_1 == 0x1fc41u, "SELECT_XOCLK_1 == 0x1fc41");
	CHECK(G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_0_L == 0x1fca0u && G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_0_H == 0x1fca1u,
	    "XOCLK_0_L/H == 0x1fca0/0x1fca1");
	CHECK(G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_1_L == 0x1fca2u && G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_1_H == 0x1fca3u,
	    "XOCLK_1_L/H == 0x1fca2/0x1fca3");
	CHECK(G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_2_L == 0x1fca4u && G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_2_H == 0x1fca5u,
	    "XOCLK_2_L/H == 0x1fca4/0x1fca5");
	CHECK(G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_3_L == 0x1fca6u && G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_3_H == 0x1fca7u,
	    "XOCLK_3_L/H == 0x1fca6/0x1fca7");
	CHECK(G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_4_L == 0x1fca8u && G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_4_H == 0x1fca9u,
	    "XOCLK_4_L/H == 0x1fca8/0x1fca9");
	CHECK(G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_5_L == 0x1fcaau && G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_5_H == 0x1fcabu,
	    "XOCLK_5_L/H == 0x1fcaa/0x1fcab");
	CHECK(G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE == 0x1f7e9u, "RPMH_POWER_STATE == 0x1f7e9");
	CHECK(G8_GMU_CX_FAL_INTF_W == 0x1f7ecu && G8_GMU_CX_FALNEXT_INTF_W == 0x1f7edu,
	    "CX_FAL_INTF == 0x1f7ec, CX_FALNEXT_INTF == 0x1f7ed");
	CHECK(G8_GMU_XOCLK_POWER_OFF_CYCLES == 0x03u && G8_GMU_XOCLK_POWER_ON_SWITCHING_CYCLES == 0x04u,
	    "POWER_OFF_CYCLES == 0x03, POWER_ON_SWITCHING_CYCLES == 0x04");

	/* 2. step_core_start() with gpu_ifpc=1 must preserve SELECT_XOCLK_1=0x03 (NOT clobber with 0x04) */
	phone_gen8();
	fake_delay_divisor = 1000;
	gpu_ifpc = 1u;
	adreno_core_is_on = true;
	adreno_core_space_is_on = true;
	adreno_zap_is_loaded = false;
	adreno_gmu_talks = false;
	*reg(sel0_addr) = 0x19171300u;
	*reg(sel1_addr) = G8_GMU_XOCLK_POWER_OFF_CYCLES;
	*reg(en_addr) = 0u;
	*reg(rpmh_pwr_addr) = G8_GMU_PWR_STATE_ACTIVE;
	{
		void *ring_mem = calloc(1, CORE_RING_SIZE);
		void *scratch_mem = calloc(1, 4096);
		static uint32_t fake_sqe[16];

		memset(fake_sqe, 0, sizeof(fake_sqe));
		fake_sqe[0] = 0x08020001u;
		image_data = (const uint8_t *)fake_sqe;
		image_size = sizeof(fake_sqe);
		adreno_core_ring.memory = (vm_offset_t)ring_mem;
		adreno_core_scratch.memory = (vm_offset_t)scratch_mem;
		boot_args = "adreno_blind=1";
		adreno_step = adreno_newest_step = 20;
		write_count = 0;
		(void)step_core_start();
		CHECK(*reg(sel1_addr) == G8_GMU_XOCLK_POWER_OFF_CYCLES,
		    "step_core_start with gpu_ifpc=1 preserves SELECT_XOCLK_1=0x03 (got %#x)", *reg(sel1_addr));
		CHECK(written(sel1_addr, G8_GMU_XOCLK_POWER_ON_SWITCHING_CYCLES, 0) < 0,
		    "step_core_start with gpu_ifpc=1 must NOT write 0x04 to SELECT_XOCLK_1");
		CHECK(*reg(sel0_addr) == 0x19171320u,
		    "step_core_start sets XOCLK_0=0x20 preserving upper bytes (got %#x)", *reg(sel0_addr));
		CHECK(*reg(en_addr) == 1u, "step_core_start enables POWER_COUNTER_ENABLE=1");

		/* With gpu_ifpc=0, SELECT_XOCLK_1 gets KGSL default 0x04 (POWER_ON_SWITCHING_CYCLES) */
		gpu_ifpc = 0u;
		*reg(sel1_addr) = 0u;
		write_count = 0;
		(void)step_core_start();
		CHECK(*reg(sel1_addr) == G8_GMU_XOCLK_POWER_ON_SWITCHING_CYCLES,
		    "step_core_start with gpu_ifpc=0 sets SELECT_XOCLK_1=0x04 (got %#x)", *reg(sel1_addr));
		boot_args = NULL;
		adreno_core_ring.memory = 0;
		adreno_core_scratch.memory = 0;
		free(ring_mem);
		free(scratch_mem);
	}

	/* 3. XOCLK_4 counter read hits Gen8 0x1fca8/0x1fca9 (not dead legacy 0x1f84c/0x1f84d) */
	{
		uint64_t expected_cycles = 19200ull * 1234ull;
		uint32_t lo, hi;
		uint64_t ifpc_ms;

		*reg(legacy4_l_addr) = 0u;
		*reg(legacy4_h_addr) = 0u;
		*reg(xoclk4_l_addr) = (uint32_t)expected_cycles;
		*reg(xoclk4_h_addr) = (uint32_t)(expected_cycles >> 32);
		lo = g8_gmu_rd(G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_4_L);
		hi = g8_gmu_rd(G8_GMU_CX_GMU_POWER_COUNTER_XOCLK_4_H);
		ifpc_ms = (((uint64_t)hi << 32) | lo) / 19200ull;
		CHECK(ifpc_ms == 1234ull, "XOCLK_4 read from 0x1fca8/0x1fca9 yields 1234 ms (got %llu)",
		    (unsigned long long)ifpc_ms);
	}
}

/* 21. Gen8 IFPC HFI init order: HFI_FEATURE_CTRL(IFPC) strictly BEFORE HFI_CORE_FW_START (msm_kgsl.ko:gen8_hfi_start) */
static struct {
	uint32_t id;
	uint32_t words;
	uint32_t w1, w2, w3;
	bool after_oob_boot_slumber;
} ifpc_order_log[16];
static unsigned ifpc_order_count;

static void
gen8_mock_record_hfi_order(void)
{
	volatile uint32_t *q0 = (volatile uint32_t *)((vm_offset_t)adreno_hfi + HFI_QUEUE_AT(0));
	volatile uint32_t *q1 = (volatile uint32_t *)((vm_offset_t)adreno_hfi + HFI_QUEUE_AT(1));
	uint32_t r = adreno_hfi->queue[0].read % HFI_QUEUE_WORDS;
	uint32_t hdr = q0[r], id = hdr & 0xffu, words = (hdr >> 8) & 0xffu;
	uint32_t w = adreno_hfi->queue[1].write % HFI_QUEUE_WORDS;
	const vm_offset_t intr_set_addr = G8_GMU + (G8_GMU_HOST2GMU_INTR_SET_W * 4u - (G8_GMU - G8_GPU));

	if (ifpc_order_count < 16u) {
		ifpc_order_log[ifpc_order_count].id = id;
		ifpc_order_log[ifpc_order_count].words = words;
		ifpc_order_log[ifpc_order_count].w1 = words > 1u ? q0[(r + 1u) % HFI_QUEUE_WORDS] : 0u;
		ifpc_order_log[ifpc_order_count].w2 = words > 2u ? q0[(r + 2u) % HFI_QUEUE_WORDS] : 0u;
		ifpc_order_log[ifpc_order_count].w3 = words > 3u ? q0[(r + 3u) % HFI_QUEUE_WORDS] : 0u;
		ifpc_order_log[ifpc_order_count].after_oob_boot_slumber =
		    written(intr_set_addr, 1u << 30, 0) >= 0;
		ifpc_order_count++;
	}
	adreno_hfi->queue[0].read = (r + ((words + 3u) / 4u) * 4u) % HFI_QUEUE_WORDS;
	if (id == HFI_FEATURE_CTRL) {
		/* Gen8 v5 4-dword ACK for HFI_FEATURE_CTRL (gen8_hfi_send_generic_req_v5) */
		q1[w] = (HFI_ANSWER << 16) | (4u << 8) | 128u;
		q1[(w + 1u) % HFI_QUEUE_WORDS] = hdr;
		q1[(w + 2u) % HFI_QUEUE_WORDS] = 0u;
		q1[(w + 3u) % HFI_QUEUE_WORDS] = 0u;
		adreno_hfi->queue[1].write = (w + 4u) % HFI_QUEUE_WORDS;
	} else {
		q1[w] = (HFI_ANSWER << 16) | (3u << 8) | 128u;
		q1[(w + 1u) % HFI_QUEUE_WORDS] = hdr;
		q1[(w + 2u) % HFI_QUEUE_WORDS] = 0u;
		q1[(w + 3u) % HFI_QUEUE_WORDS] = 0xfafafafa;
		adreno_hfi->queue[1].write = (w + 4u) % HFI_QUEUE_WORDS;
	}
}

static void
gen8_ifpc_hfi_order(void)
{
	const vm_offset_t intr_info_addr = G8_GMU + (G8_GMU_GMU2HOST_INTR_INFO_W * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t pwr_clk_addr = G8_GMU + (G8_GMU_PWR_CLK_STATUS_W * 4u - (G8_GMU - G8_GPU));
	int idx_perf = -1, idx_bw = -1, idx_ifpc = -1, idx_core_fw = -1, idx_vote = -1, idx_start = -1;

	phone_gen8();
	adreno_step = adreno_newest_step = 17;
	adreno_hfi = calloc(1, HFI_QUEUE_AT(HFI_QUEUES));
	for (unsigned i = 0; i < HFI_QUEUES; i++) {
		adreno_hfi->queue[i].words = HFI_QUEUE_WORDS;
	}
	*reg(intr_info_addr) = 0u;
	*reg(pwr_clk_addr) = 0u;
	gen8_hfi_doorbell_hook = gen8_mock_record_hfi_order;
	gen8_oob_auto_ack = true;
	adreno_gmu_talks = true;

	/* Case A: gpu_ifpc=1 -> HFI_FEATURE_CTRL(IFPC) MUST precede HFI_CORE_FW_START and OOB_BOOT_SLUMBER */
	ifpc_order_count = 0;
	write_count = 0;
	boot_args = "gpu_ifpc=1";
	CHECK(step_core_power(), "Gen8 step_core_power succeeds with gpu_ifpc=1");
	CHECK(gpu_ifpc == 1u, "gpu_ifpc parsed as 1");
	CHECK(ifpc_order_count == 6u, "expected 6 HFI messages with gpu_ifpc=1 (got %u)", ifpc_order_count);
	for (unsigned i = 0; i < ifpc_order_count; i++) {
		switch (ifpc_order_log[i].id) {
		case HFI_PERF_TABLE_GEN8: idx_perf = (int)i; break;
		case HFI_BW_TABLE:        idx_bw = (int)i; break;
		case HFI_FEATURE_CTRL:    idx_ifpc = (int)i; break;
		case HFI_CORE_FW_START:   idx_core_fw = (int)i; break;
		case HFI_GX_BW_PERF_VOTE: idx_vote = (int)i; break;
		case HFI_START:           idx_start = (int)i; break;
		default: break;
		}
	}
	CHECK(idx_perf == 0 && idx_bw == 1 && idx_ifpc == 2 && idx_core_fw == 3 && idx_vote == 4 && idx_start == 5,
	    "exact msm_kgsl.ko order: PERF(%d) -> BW(%d) -> IFPC(%d) -> CORE_FW(%d) -> VOTE(%d) -> START(%d)",
	    idx_perf, idx_bw, idx_ifpc, idx_core_fw, idx_vote, idx_start);
	CHECK(idx_ifpc >= 0 && idx_core_fw >= 0 && idx_ifpc < idx_core_fw,
	    "HFI_FEATURE_CTRL(IFPC) queued strictly BEFORE HFI_CORE_FW_START (%d < %d)", idx_ifpc, idx_core_fw);
	CHECK(idx_ifpc >= 0 && ifpc_order_log[idx_ifpc].words == 4u &&
	    ifpc_order_log[idx_ifpc].w1 == HFI_FEATURE_IFPC &&
	    ifpc_order_log[idx_ifpc].w2 == 1u &&
	    ifpc_order_log[idx_ifpc].w3 == HFI_IFPC_HYST_DEFAULT &&
	    !ifpc_order_log[idx_ifpc].after_oob_boot_slumber,
	    "IFPC payload matches (feature=9, enable=1, hyst=0x1680) and precedes OOB_BOOT_SLUMBER");
	CHECK(idx_start >= 0 && ifpc_order_log[idx_start].after_oob_boot_slumber,
	    "HFI_START sent strictly AFTER OOB_BOOT_SLUMBER");

	/* Case B: gpu_ifpc=0 -> no HFI_FEATURE_CTRL sent; 5-message sequence preserved */
	ifpc_order_count = 0;
	write_count = 0;
	boot_args = "gpu_ifpc=0";
	CHECK(step_core_power(), "Gen8 step_core_power succeeds with gpu_ifpc=0");
	CHECK(gpu_ifpc == 0u && ifpc_order_count == 5u &&
	    ifpc_order_log[0].id == HFI_PERF_TABLE_GEN8 &&
	    ifpc_order_log[1].id == HFI_BW_TABLE &&
	    ifpc_order_log[2].id == HFI_CORE_FW_START &&
	    ifpc_order_log[3].id == HFI_GX_BW_PERF_VOTE &&
	    ifpc_order_log[4].id == HFI_START,
	    "gpu_ifpc=0 omits HFI_FEATURE_CTRL and preserves 5-message sequence (count=%u)", ifpc_order_count);

	/* Case C: gen8_preempt_setup() does NOT emit CP_SET_PROTECTED_MODE(0) on ring 0 */
	gen8_hfi_doorbell_hook = NULL;
	boot_args = "";
	adreno_smmu_page = 0x1000;
	adreno_smmu_pages = 32;
	adreno_core_space_is_on = true;
	gpu8_preempt_arg = 1;
	gen8_auto_rptr = true;
	CHECK(adreno_block_new(&adreno_core_space, &adreno_core_ring, CORE_RING_ADDRESS, CORE_RING_SIZE, adreno_pte_core()), "alloc ring 0");
	CHECK(adreno_block_new(&adreno_core_space, &adreno_core_scratch, CORE_SCRATCH_ADDRESS, 0x1000u, adreno_pte_core()), "alloc scratch");
	adreno_ring_at = 0;
	adreno_ring_sent = 0;
	gen8_preempt_setup();
	CHECK(os_atomic_load(&gen8_preempt_on, acquire), "gen8_preempt_setup succeeded");
	{
		const uint32_t *rb = (const uint32_t *)adreno_core_ring.memory;
		bool saw_prot_off = false, saw_pseudo = false;

		for (uint32_t i = 0; i < adreno_ring_at; i++) {
			if ((rb[i] >> 28) == 7u) {
				uint32_t op = (rb[i] >> 16) & 0x7fu;

				if (op == CP_SET_PROTECTED_MODE) {
					saw_prot_off = true;
				}
				if (op == CP_SET_PSEUDO_REG) {
					saw_pseudo = true;
				}
			}
		}
		CHECK(saw_pseudo && !saw_prot_off,
		    "gen8_preempt_setup emits CP_SET_PSEUDO_REG without CP_SET_PROTECTED_MODE(0) (pseudo=%u prot=%u)",
		    saw_pseudo ? 1u : 0u, saw_prot_off ? 1u : 0u);
	}
	CHECK(gen8_preempt_stop(), "gen8_preempt_stop cleaned up poller");
	gen8_auto_rptr = false;
	free((void *)(uintptr_t)adreno_hfi);
}

/*
 * 22. Regression test for t65.log submission-517 false-trip:
 *     fw_init=0x100, gmu2host=0, rpmh_pwr_state=0x2, pwr_clk=0, cx_busy=0x71000000, fence=0.
 *     Verifies transitional RPMH_POWER_STATE values (0..6) pass gx_on(), fenced WPTR submission
 *     and IFPC wake succeed without OOB_GPU_SET or host AHB_FENCE_STATUS_CLR writes, and Gen8
 *     preemption wakes GX from IFPC via range-1 fenced writes (0x8c3/0x8c0, WRITEDROPPED1) +
 *     g8_wait_for_active_transition().
 */
static void
gen8_ifpc_sub517_transitional_pwr_state_and_wake(void)
{
	const vm_offset_t fw_init_addr = G8_GMU + (G8_GMU_CM3_FW_INIT_RESULT_W * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t gmu_intr_addr = G8_GMU + (G8_GMU_GMU2HOST_INTR_INFO_W * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t pwr_state_addr = G8_GMU + (G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t pwr_clk_addr = G8_GMU + (G8_GMU_PWR_CLK_STATUS_W * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t cx_busy_addr = G8_GMU + (G8_GMU_AO_CX_BUSY_STATUS_W * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t clr_addr = G8_GMU + (G8_GMU_AHB_FENCE_STATUS_CLR_W * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t intr_set_addr = G8_GMU + (G8_GMU_HOST2GMU_INTR_SET_W * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t preempt_ka_addr = G8_GMU + (G8_GMU_PWR_COL_PREEMPT_KEEPALIVE * 4u - (G8_GMU - G8_GPU));
	const vm_offset_t wptr_addr = G8_GPU + GPU_WORD(G8_CP_RB_WPTR);
	const vm_offset_t restore_lo_addr = G8_GPU + GPU_WORD(G8_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_ADDR);
	const vm_offset_t ctx_cntl_addr = G8_GPU + GPU_WORD(G8_CP_CONTEXT_SWITCH_CNTL);
	void *ring0_mem = calloc(1, CORE_RING_SIZE);
	void *ring1_mem = calloc(1, CORE_RING_SIZE);
	void *scratch_mem = calloc(1, 0x1000u);
	void *rec0_mem = calloc(1, PREEMPT_RECORD_SIZE);
	void *rec1_mem = calloc(1, PREEMPT_RECORD_SIZE);
	uint64_t ib_addr = 0x10000000ull;
	uint32_t ib_words = 16u;

	phone_gen8();
	fake_delay_divisor = 1000;
	gpu_ifpc = 1u;
	adreno_gpu_kept = true;
	adreno_gpu_gx_lost = false;
	os_atomic_store(&gen8_preempt_on, false, release);

	adreno_core_ring.memory = (vm_offset_t)ring0_mem;
	adreno_core_ring.size = CORE_RING_SIZE;
	adreno_core_scratch.memory = (vm_offset_t)scratch_mem;
	adreno_core_scratch.size = 0x1000u;
	adreno_ring_at = 0;
	adreno_ring_sent = 0;
	adreno_gpu_fence = 516u;

	/* 1. Exact submission-517 register snapshot from logs/darwin/wave5a_final/t65.log line 4061 */
	*reg(fw_init_addr) = 0x100u;
	*reg(gmu_intr_addr) = 0u;
	*reg(pwr_state_addr) = 0x2u;
	*reg(pwr_clk_addr) = 0u;
	*reg(cx_busy_addr) = 0x71000000u;
	gen8_fence_drop_reads = 0u;
	gen8_fence_drop_mask = 0u;
	gen8_pwr_state_trans_reads = 0u;

	CHECK(gx_on("a submission") && !adreno_gpu_gx_lost,
	    "exact sub-517 snapshot (fw_init=0x100 gmu2host=0 rpmh_pwr_state=0x2 pwr_clk=0 cx_busy=0x71000000 fence=0) passes gx_on");

	/* All healthy active/transitional/IFPC/MINBW states 0..6 pass; 7, 0xf (SLUMBER), and corrupt values fail closed */
	for (uint32_t st = 0u; st <= G8_GMU_PWR_STATE_MINBW; st++) {
		*reg(pwr_state_addr) = st;
		CHECK(gx_on("ifpc valid state") && !adreno_gpu_gx_lost, "rpmh_pwr_state %#x accepted under IFPC", st);
	}
	{
		const uint32_t bad_states[] = { 7u, G8_GMU_PWR_STATE_SLUMBER, 0x10u, 0xdeadbeefu, 0xffffffffu };

		for (unsigned i = 0; i < sizeof(bad_states) / sizeof(bad_states[0]); i++) {
			adreno_gpu_gx_lost = false;
			*reg(pwr_state_addr) = bad_states[i];
			CHECK(!gx_on("ifpc invalid state") && adreno_gpu_gx_lost,
			    "rpmh_pwr_state %#x rejected under IFPC", bad_states[i]);
		}
		adreno_gpu_gx_lost = false;
	}

	/* 2. Single-ring hakios_gpu_submit() at submission 517 under exact snapshot succeeds cleanly */
	*reg(pwr_state_addr) = 0x2u;
	write_count = 0;
	{
		uint32_t ticket = hakios_gpu_submit(&ib_addr, &ib_words, 1u);

		CHECK(ticket == 517u && !adreno_gpu_gx_lost, "submission 517 succeeds under rpmh_pwr_state=0x2 (ticket=%u)", ticket);
		CHECK(*reg(wptr_addr) == adreno_ring_at && adreno_ring_at > 0u, "submission 517 WPTR landed (%u)", *reg(wptr_addr));
		CHECK(written(clr_addr, G8_AHB_FENCE_WRITEDROPPED0, 0) < 0, "no host AHB_FENCE_STATUS_CLR write");
		CHECK(written(intr_set_addr, 1u << 28, 0) < 0, "no OOB_GPU_SET issued on submission");
	}

	/* 3. Submission 518 when GX is collapsed in IFPC (pwr_state=3, pwr_clk=3): fenced WPTR retries wake GX cleanly */
	*reg(pwr_state_addr) = G8_GMU_PWR_STATE_IFPC;
	*reg(pwr_clk_addr) = 3u;
	gen8_fence_drop_reads = 3u;
	gen8_fence_drop_mask = G8_AHB_FENCE_WRITEDROPPED0;
	write_count = 0;
	{
		uint32_t ticket = hakios_gpu_submit(&ib_addr, &ib_words, 1u);
		unsigned wptr_writes = 0u, clr_writes = 0u;

		for (unsigned i = 0; i < write_count; i++) {
			if (writes[i].address == wptr_addr && writes[i].value == adreno_ring_at) {
				wptr_writes++;
			} else if (writes[i].address == clr_addr) {
				clr_writes++;
			}
		}
		CHECK(ticket == 518u && !adreno_gpu_gx_lost, "submission 518 wakes GX from IFPC via fenced WPTR (ticket=%u)", ticket);
		CHECK(wptr_writes == 4u && clr_writes == 0u,
		    "fenced WPTR retried 4 times (%u) with 0 host AHB_FENCE_STATUS_CLR writes (%u)", wptr_writes, clr_writes);
		CHECK(written(intr_set_addr, 1u << 28, 0) < 0, "no OOB_GPU_SET issued on IFPC wake");
	}

	/* 4. Gen8 2-ring preemption trigger wakes GX from IFPC via range-1 fenced writes (0x8c3/0x8c0, WRITEDROPPED1) */
	adreno_core_ring1.memory = (vm_offset_t)ring1_mem;
	adreno_core_ring1.size = CORE_RING_SIZE;
	g8_core_record[0].memory = (vm_offset_t)rec0_mem;
	g8_core_record[0].size = PREEMPT_RECORD_SIZE;
	g8_core_record[1].memory = (vm_offset_t)rec1_mem;
	g8_core_record[1].size = PREEMPT_RECORD_SIZE;
	*g8_ring_ats[1] = 0u;
	g8_last_ticket[0] = 0u;
	g8_last_ticket[1] = 0u;
	g8_cur_ring = 0u;
	g8_preempt_state = G8_PREEMPT_NONE;
	gen8_preempt_halted = false;
	os_atomic_store(&gen8_preempt_on, true, release);
	*reg(pwr_state_addr) = G8_GMU_PWR_STATE_IFPC;
	*reg(pwr_clk_addr) = 3u;
	*reg(preempt_ka_addr) = 0u;
	gen8_fence_drop_reads = 2u;
	gen8_fence_drop_mask = G8_AHB_FENCE_WRITEDROPPED1;
	gen8_pwr_state_trans_reads = 2u;        /* transitions 3 -> 2 -> 0 during g8_wait_for_active_transition() */
	g8_submit_ring = 1u;
	write_count = 0;
	{
		uint32_t ticket = hakios_gpu_submit(&ib_addr, &ib_words, 1u);
		unsigned restore_writes = 0u;

		for (unsigned i = 0; i < write_count; i++) {
			if (writes[i].address == restore_lo_addr && writes[i].value == CORE_RECORD_ADDRESS(1)) {
				restore_writes++;
			}
		}
		CHECK(ticket == 519u && !adreno_gpu_gx_lost, "ring-1 submission triggers preemption under IFPC (ticket=%u)", ticket);
		CHECK(g8_preempt_state == G8_PREEMPT_TRIGGERED && g8_next_ring == 1u,
		    "preemption entered TRIGGERED state targeting ring 1 (state=%d next=%u)", g8_preempt_state, g8_next_ring);
		CHECK(*reg(preempt_ka_addr) == 1u, "PWR_COL_PREEMPT_KEEPALIVE asserted");
		CHECK(restore_writes == 3u, "0x8c3 fenced write retried 3 times under WRITEDROPPED1 (got %u)", restore_writes);
		CHECK(gen8_pwr_state_trans_reads == 0u && *reg(pwr_state_addr) == G8_GMU_PWR_STATE_ACTIVE,
		    "g8_wait_for_active_transition waited through transitional state 2 to ACTIVE(0)");
		CHECK((*reg(ctx_cntl_addr) & G8_SWITCH_STOP) != 0u, "CP_CONTEXT_SWITCH_CNTL (0x8c0) triggered");
	}

	os_atomic_store(&gen8_preempt_on, false, release);
	g8_preempt_state = G8_PREEMPT_NONE;
	gpu_ifpc = 0u;
	adreno_gpu_kept = false;
	gen8_fence_drop_reads = 0u;
	gen8_fence_drop_mask = 0u;
	gen8_pwr_state_trans_reads = 0u;
	adreno_core_ring.memory = adreno_core_ring1.memory = adreno_core_scratch.memory = 0;
	g8_core_record[0].memory = g8_core_record[1].memory = 0;
	free(ring0_mem);
	free(ring1_mem);
	free(scratch_mem);
	free(rec0_mem);
	free(rec1_mem);
}

/*
 * 23. Gen8 kgsl_3d0_irq (GIC SPI 300 / INTID 332):
 *     - gpu_irq=0 opt-out leaves IRQ unarmed and falls back to polling
 *     - gpu_irq=1 (default) attaches INTID 332, unmasks only CACHE_FLUSH_TS | RB_DONE_TS,
 *       emits G8_EVENT_CACHE_CLEAN_TS_IRQ in submit(), acks & wakes waiters from ISR,
 *       falls back cleanly on timeout if IRQ missed, disarms on unexpected non-fence bit
 *       (storm guard), and masks cleanly in hakios_adreno_quiesce() & hakios_gpu_stop().
 */
static void
irq_fire_thread(void *arg, wait_result_t wr __unused)
{
	uint32_t target_fence = *(uint32_t *)arg;

	usleep(3000);
	*(volatile uint32_t *)(adreno_core_scratch.memory + GPU_FENCE_AT) = target_fence;
	*reg(G8_GPU + GPU_WORD(G8_RBBM_INT_0_STATUS)) = G8_RBBM_INT_CACHE_FLUSH_TS;
	if (test_gic_handler != NULL) {
		test_gic_handler(test_gic_ctx, G8_GPU_IRQ_INTID);
	}
}

static void
gen8_gpu_irq_wake_fallback_and_quiesce(void)
{
	void *ring_mem = calloc(1, CORE_RING_SIZE);
	void *scratch_mem = calloc(1, 0x1000u);
	uint64_t ib_addr = 0x10000000ull;
	uint32_t ib_words = 8u;
	uint64_t irqs = 0, wakes = 0, fallbacks = 0;

	phone_gen8();
	adreno_gpu_kept = true;
	adreno_gpu_gx_lost = false;
	os_atomic_store(&gen8_preempt_on, false, release);
	adreno_core_ring.memory = (vm_offset_t)ring_mem;
	adreno_core_ring.size = CORE_RING_SIZE;
	adreno_core_scratch.memory = (vm_offset_t)scratch_mem;
	adreno_core_scratch.size = 0x1000u;
	adreno_ring_at = 0;
	adreno_ring_sent = 0;
	adreno_gpu_fence = 10u;
	*(volatile uint32_t *)(adreno_core_scratch.memory + GPU_FENCE_AT) = 10u;
	*reg(G8_GMU + (G8_GMU_CM3_FW_INIT_RESULT_W * 4u - (G8_GMU - G8_GPU))) = 0x100u;
	*reg(G8_GMU + (G8_GMU_PWR_CLK_STATUS_W * 4u - (G8_GMU - G8_GPU))) = 0u;
	*reg(G8_GMU + (G8_GPU_GMU_CX_GMU_RPMH_POWER_STATE * 4u - (G8_GMU - G8_GPU))) = 0u;

	/* 1. gpu_irq=0 opt-out keeps polling mode */
	boot_args = "gpu_irq=0";
	adreno_gpu_irq_setup();
	CHECK(gpu_irq == 0u && os_atomic_load(&adreno_gpu_irq_armed, acquire) == 0u && !test_gic_attached,
	    "gpu_irq=0 keeps IRQ unarmed");
	CHECK(hakios_gpu_wait_fence(10u, 1000u), "already-done fence returns immediately");
	CHECK(!hakios_gpu_wait_fence(11u, 1500u), "unretired fence times out cleanly in polling mode");

	/* 2. gpu_irq=1 (default) arms INTID 332 and emits G8_EVENT_CACHE_CLEAN_TS_IRQ */
	boot_args = "";
	*reg(G8_GPU + GPU_WORD(G8_RBBM_INT_0_STATUS)) = G8_RBBM_INT_FENCE_MASK;
	adreno_gpu_irq_setup();
	CHECK(gpu_irq == 1u && os_atomic_load(&adreno_gpu_irq_armed, acquire) == 1u &&
	    test_gic_attached && test_gic_intid == G8_GPU_IRQ_INTID && !test_gic_masked,
	    "gpu_irq=1 attaches and unmasks INTID %u (got %u)", G8_GPU_IRQ_INTID, test_gic_intid);
	CHECK(*reg(G8_GPU + GPU_WORD(G8_RBBM_INT_0_MASK_W)) == G8_RBBM_INT_FENCE_MASK &&
	    *reg(G8_GPU + GPU_WORD(G8_RBBM_INT_0_STATUS)) == 0u,
	    "RBBM_INT_0_MASK set to fence bits and stale status cleared");

	{
		uint32_t ticket = hakios_gpu_submit(&ib_addr, &ib_words, 1u);
		const uint32_t *rb = (const uint32_t *)ring_mem;
		bool found_irq_ev = false;

		for (uint32_t i = 0; i < adreno_ring_at; i++) {
			if (rb[i] == G8_EVENT_CACHE_CLEAN_TS_IRQ) {
				found_irq_ev = true;
			}
		}
		CHECK(ticket == 11u && hakios_gpu_committed() == 11u && found_irq_ev,
		    "submit emitted G8_EVENT_CACHE_CLEAN_TS_IRQ and updated hakios_gpu_committed()");

		/* 3. Background ISR completes fence 11 and wakes hakios_gpu_wait_fence() */
		thread_t thr = NULL;
		uint32_t wake_fence = 11u;
		CHECK(kernel_thread_start(irq_fire_thread, &wake_fence, &thr) == KERN_SUCCESS, "start mock ISR thread");
		CHECK(hakios_gpu_wait_fence(11u, 100000u), "hakios_gpu_wait_fence woke on hardware IRQ");
		if (thr != NULL) {
			thread_deallocate(thr);
		}
		hakios_gpu_irq_stats(&irqs, &wakes, &fallbacks);
		CHECK(irqs >= 1u && wakes >= 1u && *reg(G8_GPU + GPU_WORD(G8_RBBM_INT_0_STATUS)) == 0u,
		    "ISR acked status and recorded irq=%llu wake=%llu", irqs, wakes);
	}

	/* 4. Missed IRQ falls back cleanly via bounded 16 ms safety poll */
	CHECK(!hakios_gpu_wait_fence(12u, 3000u), "missed IRQ times out cleanly");
	hakios_gpu_irq_stats(&irqs, &wakes, &fallbacks);
	CHECK(fallbacks >= 1u, "missed IRQ incremented fallback_polls (%llu)", fallbacks);

	/* 5. Spurious status=0 does NOT disarm IRQ; unexpected non-fence bit DOES disarm (storm guard) */
	*reg(G8_GPU + GPU_WORD(G8_RBBM_INT_0_STATUS)) = 0u;
	test_gic_handler(test_gic_ctx, G8_GPU_IRQ_INTID);
	CHECK(os_atomic_load(&adreno_gpu_irq_armed, acquire) == 1u && !test_gic_masked,
	    "benign status=0 does not disarm gpu_irq");
	*reg(G8_GPU + GPU_WORD(G8_RBBM_INT_0_STATUS)) = (1u << 10);
	test_gic_handler(test_gic_ctx, G8_GPU_IRQ_INTID);
	CHECK(os_atomic_load(&adreno_gpu_irq_armed, acquire) == 0u && test_gic_masked &&
	    *reg(G8_GPU + GPU_WORD(G8_RBBM_INT_0_MASK_W)) == 0u,
	    "unexpected RBBM bit triggers storm guard (masks RBBM + GIC SPI and disarms)");

	/* 6. Re-arm and verify panic quiesce masks GIC SPI WITHOUT detaching, then clean stop detaches cleanly */
	adreno_gpu_irq_setup();
	CHECK(os_atomic_load(&adreno_gpu_irq_armed, acquire) == 1u && !test_gic_masked && test_gic_attached,
	    "re-armed before quiesce");
	{
		unsigned detaches_before = test_gic_detaches;

		adreno_gpu_irq_teardown(true);
		CHECK(os_atomic_load(&adreno_gpu_irq_armed, acquire) == 0u && test_gic_masked &&
		    test_gic_attached && test_gic_detaches == detaches_before &&
		    *reg(G8_GPU + GPU_WORD(G8_RBBM_INT_0_MASK_W)) == 0u,
		    "panic quiesce teardown masks GIC SPI without detaching and zeroes RBBM_INT_0_MASK");
	}
	/* Fix 3: setup MUST be rejected after teardown/quiesce with zero RBBM writes and no unmask */
	{
		const vm_offset_t rbbm_lo = G8_GPU + GPU_WORD(G8_RBBM_INT_CLEAR_CMD_W);
		const vm_offset_t rbbm_hi = G8_GPU + GPU_WORD(G8_RBBM_INT_0_STATUS) + 4u;
		unsigned unmasks_before = test_gic_unmasks;
		unsigned attaches_before = test_gic_attaches;

		write_count = 0;
		test_rbbm_irq_reads = 0;
		adreno_gpu_irq_setup();
		CHECK(os_atomic_load(&adreno_gpu_irq_armed, acquire) == 0u &&
		    os_atomic_load(&adreno_gpu_irq_quiesced, acquire) == 1u &&
		    test_gic_masked && test_gic_unmasks == unmasks_before &&
		    test_gic_attaches == attaches_before &&
		    test_rbbm_irq_reads == 0u && writes_to(rbbm_lo, rbbm_hi) == 0u,
		    "setup rejected after panic teardown with zero RBBM writes/unmask");

		/* ISR arriving while quiesced masks cleanly with zero RBBM MMIO */
		test_gic_masked = false;
		*reg(G8_GPU + GPU_WORD(G8_RBBM_INT_0_STATUS)) = G8_RBBM_INT_CACHE_FLUSH_TS;
		write_count = 0;
		test_rbbm_irq_reads = 0;
		test_gic_handler(test_gic_ctx, G8_GPU_IRQ_INTID);
		CHECK(test_gic_masked && os_atomic_load(&adreno_gpu_irq_armed, acquire) == 0u &&
		    test_rbbm_irq_reads == 0u && writes_to(rbbm_lo, rbbm_hi) == 0u,
		    "ISR under quiesced latch masks GIC cleanly with zero RBBM MMIO");
	}
	/* Clean re-init clears adreno_gpu_irq_quiesced before setup; clean stop (leaving == false) detaches SPI */
	os_atomic_store(&adreno_gpu_irq_quiesced, 0u, release);
	adreno_gpu_irq_setup();
	{
		unsigned detaches_before = test_gic_detaches;
		unsigned attaches_before = test_gic_attaches;

		adreno_gpu_irq_teardown(false);
		CHECK(os_atomic_load(&adreno_gpu_irq_armed, acquire) == 0u && test_gic_masked &&
		    !test_gic_attached && test_gic_detaches == detaches_before + 1u &&
		    os_atomic_load(&adreno_gpu_irq_attached, acquire) == 0u &&
		    os_atomic_load(&adreno_gpu_irq_quiesced, acquire) == 1u,
		    "clean stop teardown masks AND detaches GIC SPI cleanly and sets quiesced latch");

		/* Setup while quiesced after clean stop is also rejected with zero RBBM writes/attach/unmask */
		const vm_offset_t rbbm_lo = G8_GPU + GPU_WORD(G8_RBBM_INT_CLEAR_CMD_W);
		const vm_offset_t rbbm_hi = G8_GPU + GPU_WORD(G8_RBBM_INT_0_STATUS) + 4u;
		unsigned unmasks_before = test_gic_unmasks;
		write_count = 0;
		adreno_gpu_irq_setup();
		CHECK(os_atomic_load(&adreno_gpu_irq_armed, acquire) == 0u && !test_gic_attached &&
		    test_gic_attaches == attaches_before && test_gic_unmasks == unmasks_before &&
		    writes_to(rbbm_lo, rbbm_hi) == 0u,
		    "setup rejected after clean teardown with zero RBBM writes/attach/unmask");

		/* Clean start clears quiesced latch -> re-attach succeeds without KERN_NAME_EXISTS */
		os_atomic_store(&adreno_gpu_irq_quiesced, 0u, release);
		adreno_gpu_irq_setup();
		CHECK(os_atomic_load(&adreno_gpu_irq_armed, acquire) == 1u && !test_gic_masked &&
		    test_gic_attached && test_gic_attaches == attaches_before + 1u,
		    "re-attach after clean start succeeds without KERN_NAME_EXISTS");
	}

	/* 7. Astra 6.3 #1: ISR and teardown MUST skip ALL RBBM MMIO when adreno_cx_off or AHB_FENCE_CTRL != 0 */
	{
		const vm_offset_t fence_ctrl_addr = G8_GMU + (G8_GMU_AO_AHB_FENCE_CTRL_W * 4u - (G8_GMU - G8_GPU));
		const vm_offset_t rbbm_lo = G8_GPU + GPU_WORD(G8_RBBM_INT_CLEAR_CMD_W);
		const vm_offset_t rbbm_hi = G8_GPU + GPU_WORD(G8_RBBM_INT_0_STATUS) + 4u;
		uint32_t seq_before;

		/* 7a. ISR under adreno_cx_off: zero RBBM reads/writes, masks GIC, disarms, bumps seq */
		adreno_cx_off = true;
		*reg(G8_GPU + GPU_WORD(G8_RBBM_INT_0_STATUS)) = G8_RBBM_INT_CACHE_FLUSH_TS;
		test_rbbm_irq_reads = 0;
		write_count = 0;
		seq_before = os_atomic_load(&adreno_gpu_irq_seq, acquire);
		test_gic_handler(test_gic_ctx, G8_GPU_IRQ_INTID);
		CHECK(test_rbbm_irq_reads == 0u && writes_to(rbbm_lo, rbbm_hi) == 0u &&
		    test_gic_masked && os_atomic_load(&adreno_gpu_irq_armed, acquire) == 0u &&
		    os_atomic_load(&adreno_gpu_irq_seq, acquire) == seq_before + 1u,
		    "ISR skips RBBM MMIO and masks/disarms cleanly when adreno_cx_off=true");
		adreno_cx_off = false;

		/* 7b. ISR under AHB_FENCE_CTRL != 0 (GX fenced in IFPC): zero RBBM reads/writes, masks/disarms */
		adreno_gpu_irq_setup();
		*reg(fence_ctrl_addr) = 1u;
		*reg(G8_GPU + GPU_WORD(G8_RBBM_INT_0_STATUS)) = G8_RBBM_INT_CACHE_FLUSH_TS;
		test_rbbm_irq_reads = 0;
		write_count = 0;
		seq_before = os_atomic_load(&adreno_gpu_irq_seq, acquire);
		test_gic_handler(test_gic_ctx, G8_GPU_IRQ_INTID);
		CHECK(test_rbbm_irq_reads == 0u && writes_to(rbbm_lo, rbbm_hi) == 0u &&
		    test_gic_masked && os_atomic_load(&adreno_gpu_irq_armed, acquire) == 0u &&
		    os_atomic_load(&adreno_gpu_irq_seq, acquire) == seq_before + 1u,
		    "ISR skips RBBM MMIO and masks/disarms cleanly when AHB_FENCE_CTRL != 0");
		*reg(fence_ctrl_addr) = 0u;

		/* 7c. Teardown/quiesce under adreno_cx_off skips RBBM MMIO completely */
		adreno_gpu_irq_setup();
		adreno_cx_off = true;
		test_rbbm_irq_reads = 0;
		write_count = 0;
		hakios_adreno_quiesce();
		CHECK(test_rbbm_irq_reads == 0u && writes_to(rbbm_lo, rbbm_hi) == 0u &&
		    test_gic_masked && os_atomic_load(&adreno_gpu_irq_armed, acquire) == 0u,
		    "hakios_adreno_quiesce skips RBBM MMIO when adreno_cx_off=true");
		adreno_cx_off = false;
		os_atomic_store(&gpu_gov_stop, 0u, release);
		os_atomic_store(&adreno_gpu_irq_quiesced, 0u, release);

		/* 7d. Teardown under AHB_FENCE_CTRL != 0 skips RBBM MMIO completely */
		adreno_gpu_irq_setup();
		*reg(fence_ctrl_addr) = 1u;
		test_rbbm_irq_reads = 0;
		write_count = 0;
		adreno_gpu_irq_teardown(false);
		CHECK(test_rbbm_irq_reads == 0u && writes_to(rbbm_lo, rbbm_hi) == 0u &&
		    test_gic_masked && !test_gic_attached && os_atomic_load(&adreno_gpu_irq_armed, acquire) == 0u,
		    "adreno_gpu_irq_teardown skips RBBM MMIO when AHB_FENCE_CTRL != 0");
		*reg(fence_ctrl_addr) = 0u;
	}

	/* 8. Fix 4: hakios_gpu_wait_fence timeout_us overflow clamping & deadline saturation under ASan+UBSan */
	{
		os_atomic_store(&adreno_gpu_irq_quiesced, 0u, release);
		adreno_gpu_irq_setup();
		CHECK(os_atomic_load(&adreno_gpu_irq_armed, acquire) == 1u, "re-armed for timeout overflow tests");

		/* 8a. UINT64_MAX must NOT wrap timeout_us * 1000 to a tiny deadline or fail early; wakes cleanly on IRQ */
		thread_t thr1 = NULL;
		uint32_t wake_fence1 = 13u;
		CHECK(kernel_thread_start(irq_fire_thread, &wake_fence1, &thr1) == KERN_SUCCESS,
		    "start mock ISR thread for UINT64_MAX timeout");
		CHECK(hakios_gpu_wait_fence(13u, UINT64_MAX),
		    "hakios_gpu_wait_fence(UINT64_MAX) did not wrap/timeout prematurely");
		if (thr1 != NULL) {
			thread_deallocate(thr1);
		}

		/* 8b. UINT64_MAX / 1000 + 1 (just past uint64_t * NSEC_PER_USEC wrap boundary) must NOT wrap to tiny value */
		thread_t thr2 = NULL;
		uint32_t wake_fence2 = 14u;
		CHECK(kernel_thread_start(irq_fire_thread, &wake_fence2, &thr2) == KERN_SUCCESS,
		    "start mock ISR thread for UINT64_MAX/1000+1 timeout");
		CHECK(hakios_gpu_wait_fence(14u, (UINT64_MAX / NSEC_PER_USEC) + 1ull),
		    "hakios_gpu_wait_fence(UINT64_MAX/1000+1) did not wrap/timeout prematurely");
		if (thr2 != NULL) {
			thread_deallocate(thr2);
		}
		adreno_gpu_irq_teardown(false);
	}

	adreno_gpu_kept = false;
	adreno_core_ring.memory = adreno_core_scratch.memory = 0;
	free(ring_mem);
	free(scratch_mem);
}

/*
 * 24. Frame-time-aware GPU governor (Wave 2 Item 6):
 *     - Light frames (<= 4.2 ms) stay in high-efficiency <= 500 MHz band (vlvl <= 0x50) even with boost/moderate load
 *     - Heavy Liquid Glass / App Library blur frames (> 5.0 ms) ramp within 1 frame up toward 902 MHz (idx 14, bw_idx=7)
 *     - Smooth step-down once frame times fall <= 3.5 ms
 *     - gpu_gov_note_frame_us() tracks peak frame_us and wakes governor immediately on > 5.0 ms
 */
static void
gen8_gpu_gov_frame_time_aware(void)
{
	const uint32_t min_idx = 1u, cap = 14u; /* 160..902 MHz */
	uint32_t wake_idx, boost_idx, eff_idx;
	uint32_t down_ticks = 0, high_ticks = 0;

	phone_gen8();
	wake_idx = gpu_gov_idx_for_khz(adreno_gpu_profile, GPU_GOV_WAKE_KHZ, GPU_GOV_WAKE_IDX);
	boost_idx = gpu_gov_idx_for_khz(adreno_gpu_profile, GPU_GOV_BOOST_KHZ, GPU_GOV_BOOST_IDX);
	eff_idx = gpu_gov_idx_for_khz(adreno_gpu_profile, GPU_GOV_EFF_BAND_KHZ, GPU_GOV_EFF_BAND_IDX);
	CHECK(eff_idx == 9u && boost_idx == 10u, "SM8850 Bin1 eff_idx=%u (500 MHz) boost_idx=%u (578 MHz)", eff_idx, boost_idx);

	/* 1. Light frame (<= 4.2 ms) under moderate load + touch boost stays <= eff_idx (500 MHz) */
	CHECK(gpu_gov_compute_target_ft(min_idx, cap, eff_idx, wake_idx, boost_idx, eff_idx,
	    55u, 55u, 3200u, 1u, true, false, true, false, &down_ticks, &high_ticks) == eff_idx,
	    "light 3.2 ms frame at 55%% busy + boost stays in <=500 MHz efficiency band");

	/* 2. Moderate heavy blur frame (5.8..6.2 ms, <= 6.5 ms) steps smoothly from 726 MHz floor (idx 12) -> 902 MHz (idx 14) */
	uint32_t t1 = gpu_gov_compute_target_ft(min_idx, cap, eff_idx, wake_idx, boost_idx, eff_idx,
	    55u, 45u, 5800u, 1u, true, false, false, false, &down_ticks, &high_ticks);
	CHECK(t1 == 12u && high_ticks == 0u, "first moderate heavy 5.8 ms frame steps to 726 MHz floor idx 12 (got %u)", t1);
	uint32_t t2 = gpu_gov_compute_target_ft(min_idx, cap, t1, wake_idx, boost_idx, eff_idx,
	    60u, 55u, 6200u, 1u, true, false, false, false, &down_ticks, &high_ticks);
	CHECK(t2 == cap, "second moderate heavy frame steps +2 to 902 MHz cap (%u)", t2);

	/* 3. Extreme frame (>= 7.8 ms) from eff_idx jumps to >= 902 MHz on tick 1 (reaching cap=14 immediately) */
	high_ticks = 0;
	CHECK(gpu_gov_compute_target_ft(min_idx, cap, eff_idx, wake_idx, boost_idx, eff_idx,
	    40u, 40u, 8200u, 1u, true, false, false, false, &down_ticks, &high_ticks) == cap,
	    "extreme >=7.8 ms frame reaches 902 MHz cap on tick 1");

	/* 4. Once frame times drop <= 3.5 ms at moderate load, step down smoothly after hysteresis */
	down_ticks = 0;
	high_ticks = 0;
	for (unsigned i = 0; i < GPU_GOV_DOWN_HYST - 1u; i++) {
		CHECK(gpu_gov_compute_target_ft(min_idx, cap, 13u, wake_idx, boost_idx, eff_idx,
		    35u, 35u, 2800u, 1u, true, false, false, false, &down_ticks, &high_ticks) == 13u,
		    "light frame holds during hysteresis tick %u", i + 1u);
	}
	CHECK(gpu_gov_compute_target_ft(min_idx, cap, 13u, wake_idx, boost_idx, eff_idx,
	    35u, 35u, 2800u, 1u, true, false, false, false, &down_ticks, &high_ticks) == 12u,
	    "light <=3.5 ms frame steps down smoothly after hysteresis");

	/* 5. gpu_gov_note_frame_us() tracks peak and increments gpu_gov_kick on heavy frame */
	gpu_gov_reset_frame_bucket();
	os_atomic_store(&adreno_gpu_peak_frame_us, 0u, release);
	os_atomic_store(&gpu_gov_running, 1u, release);
	gen8_active_perf_idx = eff_idx;
	gpu_gov_max_idx = cap;
	uint32_t kicks_before = os_atomic_load(&gpu_gov_kick, acquire);
	gpu_gov_note_frame_us_at(2400u, 10000ull);
	CHECK(os_atomic_load(&gpu_gov_kick, acquire) == kicks_before &&
	    os_atomic_load(&adreno_gpu_peak_frame_us, acquire) == 2400u,
	    "light frame does not spuriously kick governor");
	gpu_gov_note_frame_us_at(6100u, 20000ull);
	CHECK(os_atomic_load(&gpu_gov_kick, acquire) == kicks_before + 1u &&
	    os_atomic_load(&adreno_gpu_peak_frame_us, acquire) == 6100u,
	    "heavy >5.0 ms single submission updates peak and kicks governor immediately");

	/* 6. Multi-submit App Library blur frame (3 x 2.0 ms within 7 ms window = 6.0 ms -> triggers heavy burst!) */
	gpu_gov_reset_frame_bucket();
	os_atomic_store(&adreno_gpu_peak_frame_us, 0u, release);
	kicks_before = os_atomic_load(&gpu_gov_kick, acquire);
	gpu_gov_note_frame_us_at(2000u, 100000ull);
	gpu_gov_note_frame_us_at(2000u, 102000ull);
	CHECK(os_atomic_load(&gpu_gov_kick, acquire) == kicks_before &&
	    os_atomic_load(&adreno_gpu_peak_frame_us, acquire) == 4000u,
	    "2 x 2.0 ms (= 4.0 ms <= 4.2 ms) stays below heavy threshold (peak=%u)",
	    os_atomic_load(&adreno_gpu_peak_frame_us, acquire));
	gpu_gov_note_frame_us_at(2000u, 104000ull);
	{
		uint32_t acc_peak = os_atomic_load(&adreno_gpu_peak_frame_us, acquire);
		uint32_t acc_target;

		high_ticks = 0;
		down_ticks = 0;
		acc_target = gpu_gov_compute_target_ft(min_idx, cap, eff_idx, wake_idx, boost_idx, eff_idx,
		    50u, 45u, acc_peak, 3u, true, false, false, false, &down_ticks, &high_ticks);
		CHECK(acc_peak == 6000u && os_atomic_load(&gpu_gov_kick, acquire) == kicks_before + 1u &&
		    acc_target >= 11u,
		    "3 x 2.0 ms within 7 ms window accumulated to %u us, kicked gov, and ramped to idx %u",
		    acc_peak, acc_target);
	}

	/* 7. Consecutive light 120 Hz frames (2.0 ms every 8.33 ms) start fresh buckets and stay <= 500 MHz */
	gpu_gov_reset_frame_bucket();
	os_atomic_store(&adreno_gpu_peak_frame_us, 0u, release);
	kicks_before = os_atomic_load(&gpu_gov_kick, acquire);
	gpu_gov_note_frame_us_at(2000u, 200000ull);
	gpu_gov_note_frame_us_at(2000u, 208333ull);
	gpu_gov_note_frame_us_at(2000u, 216666ull);
	{
		uint32_t light_peak = os_atomic_load(&adreno_gpu_peak_frame_us, acquire);
		uint32_t light_target = gpu_gov_compute_target_ft(min_idx, cap, eff_idx, wake_idx, boost_idx, eff_idx,
		    55u, 55u, light_peak, 1u, true, false, true, false, &down_ticks, &high_ticks);

		CHECK(light_peak == 2000u && os_atomic_load(&gpu_gov_kick, acquire) == kicks_before &&
		    light_target == eff_idx,
		    "consecutive light 120 Hz frames stayed at peak=%u us, zero kicks, target=%u (<=500 MHz)",
		    light_peak, light_target);
	}

	/* 8. Real-time hakios_gpu_drain_times() drains retired scratch timestamps immediately into gpu_gov */
	{
		uint8_t scratch_page[4096];
		volatile uint64_t *times = (volatile uint64_t *)(scratch_page + GPU_TIMES_AT);

		bzero(scratch_page, sizeof(scratch_page));
		adreno_core_scratch.memory = (vm_offset_t)scratch_page;
		adreno_core_scratch.size = sizeof(scratch_page);
		adreno_gpu_kept = true;
		os_atomic_store(&gen8_preempt_on, false, release);
		gpu_timed = 0;
		gpu_gov_reset_frame_bucket();
		os_atomic_store(&adreno_gpu_peak_frame_us, 0u, release);
		kicks_before = os_atomic_load(&gpu_gov_kick, acquire);

		/* Three retired 2.0 ms submissions (38,400 ticks each at 19.2 MHz) back-to-back within 6 ms */
		const uint64_t t0 = 19200000ull; /* 1.000 s */
		times[2 * 1 + 0] = t0;
		times[2 * 1 + 1] = t0 + 38400ull;
		times[2 * 2 + 0] = t0 + 38400ull;
		times[2 * 2 + 1] = t0 + 76800ull;
		times[2 * 3 + 0] = t0 + 76800ull;
		times[2 * 3 + 1] = t0 + 115200ull;
		*(volatile uint32_t *)(scratch_page + GPU_FENCE_AT) = 3u;

		uint32_t drained = hakios_gpu_drain_times();
		CHECK(drained == 3u && os_atomic_load(&adreno_gpu_peak_frame_us, acquire) == 6000u &&
		    os_atomic_load(&gpu_gov_kick, acquire) == kicks_before + 1u,
		    "hakios_gpu_drain_times drained %u submits -> peak=%u us and kicked gov immediately",
		    drained, os_atomic_load(&adreno_gpu_peak_frame_us, acquire));
		adreno_gpu_kept = false;
		adreno_core_scratch.memory = 0;
	}
	/* 9. Wave 2.1: 10 fps idle frame (dsub=1, raw_busy=8, ewma_busy=8, frame_us=6000) must NOT ramp to 902 MHz
	 *    and must step down smoothly toward min_idx; active 120 Hz heavy blur (dsub=2, raw_busy=45, frame_us=6000)
	 *    MUST burst immediately toward 902 MHz!
	 */
	down_ticks = 0;
	high_ticks = 0;
	for (unsigned i = 0; i < GPU_GOV_DOWN_HYST - 1u; i++) {
		uint32_t idle_t = gpu_gov_compute_target_ft(min_idx, cap, 12u, wake_idx, boost_idx, eff_idx,
		    8u, 8u, 6000u, 1u, false, false, false, false, &down_ticks, &high_ticks);
		CHECK(idle_t == 12u && high_ticks == 0u,
		    "10 fps idle 6 ms frame does NOT ramp on tick %u (got idx %u)", i + 1u, idle_t);
	}
	{
		uint32_t idle_step = gpu_gov_compute_target_ft(min_idx, cap, 12u, wake_idx, boost_idx, eff_idx,
		    8u, 8u, 6000u, 1u, false, false, false, false, &down_ticks, &high_ticks);
		CHECK(idle_step < 12u && high_ticks == 0u,
		    "10 fps idle 6 ms frame steps down smoothly toward min_idx (12 -> %u)", idle_step);
	}
	down_ticks = 0;
	high_ticks = 0;
	{
		uint32_t active_t1 = gpu_gov_compute_target_ft(min_idx, cap, eff_idx, wake_idx, boost_idx, eff_idx,
		    45u, 35u, 6000u, 2u, true, false, false, false, &down_ticks, &high_ticks);
		uint32_t active_t2 = gpu_gov_compute_target_ft(min_idx, cap, active_t1, wake_idx, boost_idx, eff_idx,
		    50u, 45u, 6000u, 2u, true, false, false, false, &down_ticks, &high_ticks);
		CHECK(active_t1 == 12u && active_t2 == cap,
		    "active 120 Hz moderate heavy blur (dsub=2, raw=45, frame=6000 us) ramps smoothly (%u -> %u)",
		    active_t1, active_t2);
	}

	/* 10. Wave 3 Phase 3B stepped ramp at 1200 MHz cap (idx 18, bw_idx 11):
	 *     - Light frames (<= 4.2 ms) stay strictly <= 500 MHz even under high busy/boost
	 *     - Moderate heavy (5.0..6.5 ms) steps smoothly 726 -> 902 -> 1050 MHz, capped < 1200 MHz
	 *     - Sustained heavy (> 6.5 ms) hits 902 -> 1050 -> 1200 MHz over 3 consecutive ticks
	 *     - Extreme (>= 7.8 ms) hits 902 -> 1200 MHz in 2 consecutive ticks
	 *     - Idle drops straight to 160 MHz floor
	 */
	{
		const uint32_t cap1200 = (uint32_t)(adreno_gpu_profile->speed_count - 1u);
		uint64_t ages_val = 0;

		CHECK(cap1200 == 18u && adreno_gpu_profile->speeds[cap1200].khz == 1200000u &&
		    gen8_bw_idx_for_khz(adreno_gpu_profile->speeds[cap1200].khz) == 11u,
		    "SM8850 Bin1 top OPP is idx 18 (1200 MHz, bw_idx 11), got idx=%u khz=%u bw=%u",
		    cap1200, adreno_gpu_profile->speeds[cap1200].khz,
		    gen8_bw_idx_for_khz(adreno_gpu_profile->speeds[cap1200].khz));

		/* Light <=4.2 ms frame stays strictly <=500 MHz even at 85% busy + boost or when already >eff_idx */
		down_ticks = 0;
		high_ticks = 0;
		CHECK(gpu_gov_compute_target_ft(min_idx, cap1200, eff_idx, wake_idx, boost_idx, eff_idx,
		    55u, 55u, 3800u, 1u, true, false, true, false, &down_ticks, &high_ticks) == eff_idx,
		    "light 3.8 ms frame stays in <=500 MHz band even with 1200 MHz cap");
		CHECK(gpu_gov_compute_target_ft(min_idx, cap1200, eff_idx, wake_idx, boost_idx, eff_idx,
		    90u, 75u, 4000u, 1u, true, false, true, false, &down_ticks, &high_ticks) == eff_idx,
		    "light 4.0 ms frame at 90%% busy stays strictly <=500 MHz band");
		CHECK(gpu_gov_compute_target_ft(min_idx, cap1200, 14u, wake_idx, boost_idx, eff_idx,
		    90u, 80u, 3900u, 1u, true, false, false, false, &down_ticks, &high_ticks) == eff_idx,
		    "light 3.9 ms frame from 902 MHz at 90%% busy clamps down to <=500 MHz band");
		CHECK(gpu_gov_compute_target_ft(min_idx, cap1200, 14u, wake_idx, boost_idx, eff_idx,
		    75u, 75u, 3900u, 1u, true, false, false, false, &down_ticks, &high_ticks) == eff_idx,
		    "light 3.9 ms frame from 902 MHz at 75%% busy clamps down to <=500 MHz band");
		CHECK(gpu_gov_compute_target_ft(min_idx, cap1200, 14u, wake_idx, boost_idx, eff_idx,
		    55u, 55u, 3900u, 1u, true, false, false, false, &down_ticks, &high_ticks) == eff_idx,
		    "light 3.9 ms frame from 902 MHz at 55%% busy clamps down to <=500 MHz band");

		/* Idle still drops to 160 MHz (min_idx) */
		CHECK(gpu_gov_compute_target_ft(min_idx, cap1200, cap1200, wake_idx, boost_idx, eff_idx,
		    0u, 0u, 0u, 0u, false, true, false, false, &down_ticks, &high_ticks) == min_idx,
		    "idle drops from 1200 MHz straight to 160 MHz floor");

		/* Moderate heavy (5.8..6.2 ms <= 6.5 ms): 726 (12) -> 902 (14) -> 1050 (16), NEVER 1200 MHz */
		down_ticks = 0;
		high_ticks = 0;
		uint32_t m1 = gpu_gov_compute_target_ft(min_idx, cap1200, eff_idx, wake_idx, boost_idx, eff_idx,
		    55u, 45u, 5800u, 2u, true, false, false, false, &down_ticks, &high_ticks);
		uint32_t m2 = gpu_gov_compute_target_ft(min_idx, cap1200, m1, wake_idx, boost_idx, eff_idx,
		    60u, 55u, 6200u, 2u, true, false, false, false, &down_ticks, &high_ticks);
		uint32_t m3 = gpu_gov_compute_target_ft(min_idx, cap1200, m2, wake_idx, boost_idx, eff_idx,
		    65u, 60u, 6400u, 2u, true, false, false, false, &down_ticks, &high_ticks);
		uint32_t m4 = gpu_gov_compute_target_ft(min_idx, cap1200, m3, wake_idx, boost_idx, eff_idx,
		    70u, 65u, 6500u, 2u, true, false, false, false, &down_ticks, &high_ticks);
		CHECK(m1 == 12u && m2 == 14u && m3 == 16u && m4 == 16u && high_ticks == 0u,
		    "moderate heavy 5.8-6.5 ms steps 12->14->16->16 (capped <1200 MHz): got %u->%u->%u->%u ht=%u",
		    m1, m2, m3, m4, high_ticks);

		/* Sustained heavy (> 6.5 ms, < 7.8 ms): 902 (14) -> 1050 (16) -> 1200 (18) in 3 ticks */
		down_ticks = 0;
		high_ticks = 0;
		uint32_t s1 = gpu_gov_compute_target_ft(min_idx, cap1200, eff_idx, wake_idx, boost_idx, eff_idx,
		    55u, 45u, 6800u, 2u, true, false, false, false, &down_ticks, &high_ticks);
		uint32_t s2 = gpu_gov_compute_target_ft(min_idx, cap1200, s1, wake_idx, boost_idx, eff_idx,
		    65u, 55u, 7100u, 2u, true, false, false, false, &down_ticks, &high_ticks);
		uint32_t s3 = gpu_gov_compute_target_ft(min_idx, cap1200, s2, wake_idx, boost_idx, eff_idx,
		    70u, 65u, 7200u, 2u, true, false, false, false, &down_ticks, &high_ticks);
		CHECK(s1 == 14u && s2 == 16u && s3 == cap1200 && high_ticks == 3u,
		    "sustained >6.5 ms heavy steps 14->16->18 (1200 MHz on tick 3): got %u->%u->%u ht=%u",
		    s1, s2, s3, high_ticks);

		/* Extreme (>= 7.8 ms): 902 (14) on tick 1 -> 1200 (18) on tick 2 */
		down_ticks = 0;
		high_ticks = 0;
		uint32_t e1 = gpu_gov_compute_target_ft(min_idx, cap1200, eff_idx, wake_idx, boost_idx, eff_idx,
		    45u, 40u, 7800u, 2u, true, false, false, false, &down_ticks, &high_ticks);
		uint32_t e2 = gpu_gov_compute_target_ft(min_idx, cap1200, e1, wake_idx, boost_idx, eff_idx,
		    50u, 45u, 8100u, 2u, true, false, false, false, &down_ticks, &high_ticks);
		CHECK(e1 == 14u && e2 == cap1200 && high_ticks == 2u,
		    "extreme >=7.8 ms heavy steps 14->18 (1200 MHz on tick 2): got %u->%u ht=%u",
		    e1, e2, high_ticks);

		/* HAKIOS_PARAM_ACTIVITY_AGES selector returns weak fallback (~0ull) in standalone test */
		CHECK(hakios_gpu_parameter(0x484b0001u, &ages_val) && ages_val == ~0ull,
		    "HAKIOS_PARAM_ACTIVITY_AGES returns ~0ull in standalone test (got %#llx)",
		    (unsigned long long)ages_val);
	}
	os_atomic_store(&gpu_gov_running, 0u, release);
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "quiesce_second_stream", quiesce_second_stream }, { "map_fails_between_levels", map_fails_between_levels },
		{ "unmap_makes_no_tables", unmap_makes_no_tables }, { "stale_stop_measures_ahb", stale_stop_measures_ahb },
		{ "stale_stop_without_ahb", stale_stop_without_ahb }, { "stop_after_cx", stop_after_cx },
		{ "stop_as_asked_keeps_cx", stop_as_asked_keeps_cx },
		{ "stop_with_cx_not_ours", stop_with_cx_not_ours }, { "short_answer", short_answer }, { "error_text", error_text },
		{ "zap_header_short", zap_header_short }, { "display_probe_bounded", display_probe_bounded },
		{ "gen8_gmu_offset_bounds", gen8_gmu_offset_bounds },
		{ "gen8_perf_table_v1_and_cpr_rev0", gen8_perf_table_v1_and_cpr_rev0 },
		{ "gen8_bw_table_bcm_and_acv", gen8_bw_table_bcm_and_acv },
		{ "gen8_gmu_fw_parser_unaligned_and_overlap", gen8_gmu_fw_parser_unaligned_and_overlap },
		{ "gen8_zap_mbn_order_and_fail_closed", gen8_zap_mbn_order_and_fail_closed },
		{ "gen8_hfi_ack_bit19_and_oob_topbits", gen8_hfi_ack_bit19_and_oob_topbits },
		{ "gen8_pwrup_reglist_and_fenced_wptr", gen8_pwrup_reglist_and_fenced_wptr },
		{ "gen8_quiesce_and_power_off_no_debug_mux", gen8_quiesce_and_power_off_no_debug_mux },
		{ "gen8_stale_stop_safety", gen8_stale_stop_safety },
		{ "a660_speed_limit_no_overflow", a660_speed_limit_no_overflow },
		{ "gen8_fuses_aligned_read", gen8_fuses_aligned_read },
		{ "gen8_scm_conventions_and_core_space", gen8_scm_conventions_and_core_space },
		{ "gen8_llcc_restores_saved_gbif", gen8_llcc_restores_saved_gbif },
		{ "gen8_preempt_setup_rollback_and_race", gen8_preempt_setup_rollback_and_race },
		{ "gen8_gpu_gov_thermal_decoupling_and_ramp", gen8_gpu_gov_thermal_decoupling_and_ramp },
		{ "gen8_gpu_gov_boost_idle_sleep_and_teardown", gen8_gpu_gov_boost_idle_sleep_and_teardown },
		{ "gen8_gpu_kept_ttl_and_preempt_defaults", gen8_gpu_kept_ttl_and_preempt_defaults },
		{ "space_tables_reclaim_tlbi_order", space_tables_reclaim_tlbi_order },
		{ "space_unmap_batched_tlbi", space_unmap_batched_tlbi },
		{ "gen8_ifpc_fenced_write_and_gx_on", gen8_ifpc_fenced_write_and_gx_on },
		{ "gen8_ifpc_xoclk_regs_and_counter_setup", gen8_ifpc_xoclk_regs_and_counter_setup },
		{ "gen8_ifpc_hfi_order", gen8_ifpc_hfi_order },
		{ "gen8_ifpc_sub517_transitional_pwr_state_and_wake", gen8_ifpc_sub517_transitional_pwr_state_and_wake },
		{ "gen8_gpu_irq_wake_fallback_and_quiesce", gen8_gpu_irq_wake_fallback_and_quiesce },
		{ "gen8_gpu_gov_frame_time_aware", gen8_gpu_gov_frame_time_aware },
	};

	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			if (freopen("/dev/null", "w", stdout) == NULL) {
				return 2;
			}
			scenarios[i].run();
			fprintf(stderr, "%-24s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
