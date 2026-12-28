/*
 * The CPU frequency driver itself (drivers/board/cpufreq.c), run as a host program
 * against a model of the frequency block, EPSS's or the OSM's (board/cpufreq_hw.h): a frequency table, a
 * "row wanted" register and an enable bit for each group of cores, where the board's SoC file says they are
 * and laid out as it says. What is tested: every group that has a core of the
 * kernel's is asked for the top row of its own table, a group without one is left alone, and nothing
 * is written on a board that does not list the feature or without the boot argument.
 *
 *   cpufreq_driver_test SCENARIO     one scenario a process: the driver looks its board up once
 */
#include <unistd.h>

#include "fakekernel.h"

extern char log_text[];

/* ---- the hardware's model ----------------------------------------------------------------------- */

#define GROUPS          4
#define ROWS            40

static struct {
	uint32_t base[GROUPS], size;    /* where the test put each group's block: from the board the driver reads */
	uint32_t table_at, row_size, perf_at;   /* the layout: EPSS's 0x100, 4, 0x320; the OSM's 0x110, 32, 0x920 */
	uint32_t table[GROUPS][ROWS];   /* [31:30] the clock source, [7:0] the multiple of 19.2 MHz */
	uint32_t wanted[GROUPS];
	uint32_t enable[GROUPS];        /* [0]: the hardware is in charge of the group's clock */
	unsigned writes[GROUPS], elsewhere;
} epss;

/* the group whose block ADDRESS is in, and where in it; GROUPS for none */
static unsigned
group_at(vm_offset_t address, uint32_t *offset)
{
	for (unsigned g = 0; g < GROUPS; g++) {
		if (epss.size != 0 && epss.base[g] != 0 && address >= epss.base[g] && address < epss.base[g] + epss.size) {
			*offset = (uint32_t)(address - epss.base[g]);
			return g;
		}
	}
	return GROUPS;
}

/* a group's table: 300 MHz from the fixed source, then the multiples given, then the last repeated to the end */
static void
table(unsigned group, unsigned count, const uint8_t *multiples)
{
	epss.table[group][0] = 0;
	for (unsigned row = 1; row < ROWS; row++) {
		epss.table[group][row] = 1u << 30 | multiples[row - 1 < count ? row - 1 : count - 1];
	}
}

uint32_t
hakios_test_rd(vm_offset_t address)
{
	uint32_t offset = 0;
	unsigned group = group_at(address, &offset);

	if (group < GROUPS) {
		if (offset >= epss.table_at && offset < epss.table_at + epss.row_size * ROWS && (offset - epss.table_at) % epss.row_size == 0) {
			return epss.table[group][(offset - epss.table_at) / epss.row_size];
		}
		if (offset == epss.perf_at) {
			return epss.wanted[group];
		}
		if (offset == 0) {
			return epss.enable[group];
		}
	}
	epss.elsewhere++;
	fprintf(stderr, "MODEL: a read at %#lx, where nothing of the frequency block is\n", (unsigned long)address);
	return 0;
}

void
hakios_test_wr(vm_offset_t address, uint32_t value)
{
	uint32_t offset = 0;
	unsigned group = group_at(address, &offset);

	if (group < GROUPS && offset == epss.perf_at) {
		epss.wanted[group] = value;
		epss.writes[group]++;
		return;
	}
	epss.elsewhere++;
	fprintf(stderr, "MODEL: a write of %#x at %#lx, which is not a group's row register\n", value, (unsigned long)address);
}

vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size __unused) { return phys; }

/* the driver's neighbours, which its start calls (bsd/dev/board/ddr.c, board/bench.c, scmi_perf.c, thermal.c) */
static unsigned load_meters, memory_votes, benchmarks;
static bool vote_with_cpufreq;
static bool fake_gpu_heavy;

bool hakios_gpu_heavy_active(void) { return fake_gpu_heavy; }
void hakios_cpuload_start(void) { load_meters++; }
void hakios_ddr_init(bool with_cpufreq) { memory_votes++; vote_with_cpufreq = with_cpufreq; }
void hakios_membench(void) { benchmarks++; }
void hakios_cpufreq_init(void);

static unsigned fake_scmi_domains;
static uint32_t fake_scmi_min[4], fake_scmi_found[4], fake_scmi_top[4], fake_scmi_khz[4], fake_scmi_level[4];
static unsigned fake_scmi_sets[4];
static int fake_scmi_fail_next;
static uint32_t fake_thermal_step;

int
hakios_scmi_perf_gov_domain(unsigned domain, uint32_t *min_level, uint32_t *found, uint32_t *top,
    uint32_t *sustained_khz)
{
	if (domain >= fake_scmi_domains || fake_scmi_top[domain] <= fake_scmi_found[domain]) {
		return 0;
	}
	if (min_level) *min_level = fake_scmi_min[domain];
	if (found) *found = fake_scmi_found[domain];
	if (top) *top = fake_scmi_top[domain];
	if (sustained_khz) *sustained_khz = fake_scmi_khz[domain];
	return 1;
}

int
hakios_scmi_perf_gov_set(unsigned domain, uint32_t level)
{
	if (domain >= fake_scmi_domains) {
		return -1;
	}
	if (fake_scmi_fail_next > 0) {
		fake_scmi_fail_next--;
		return -1;
	}
	fake_scmi_level[domain] = level;
	fake_scmi_sets[domain]++;
	return 0;
}

uint32_t
hakios_thermal_step(uint32_t *of)
{
	if (of) {
		*of = 16;
	}
	return fake_thermal_step;
}

static uint8_t fake_ddr_tier = 2;
static unsigned fake_ddr_calls, fake_ddr_high_calls, fake_ddr_mid_calls, fake_ddr_idle_calls, fake_ddr_sleep_calls;
static int fake_ddr_fail_next;
bool
hakios_ddr_set_tier(uint8_t tier)
{
	fake_ddr_calls++;
	if (fake_ddr_fail_next > 0) {
		fake_ddr_fail_next--;
		return false;
	}
	fake_ddr_tier = tier;
	if (tier == 3u) {
		fake_ddr_sleep_calls++;
	} else if (tier >= 2u) {
		fake_ddr_high_calls++;
	} else if (tier == 1u) {
		fake_ddr_mid_calls++;
	} else {
		fake_ddr_idle_calls++;
	}
	return true;
}

bool
hakios_ddr_set_active(bool active)
{
	return hakios_ddr_set_tier(active ? 2u : 0u);
}

static uint64_t fake_tb_total, fake_deep_total, fake_cluster_total;
static int64_t fake_deep_status, fake_cluster_status;
uint64_t hakios_tb_emulated_total(void) { return fake_tb_total; }
uint64_t psci_smp_deep_idle_total(void) { return fake_deep_total; }
int64_t psci_smp_deep_idle_status(void) { return fake_deep_status; }
uint64_t psci_smp_cluster_idle_total(void) { return fake_cluster_total; }
int64_t psci_smp_cluster_idle_status(void) { return fake_cluster_status; }

static volatile bool fake_backlight_off;
bool hakios_backlight_is_off(void) { return fake_backlight_off; }

static pthread_mutex_t fake_prime_lock = PTHREAD_MUTEX_INITIALIZER;
static volatile bool fake_prime_quiesced;
static volatile uint32_t fake_prime_reasons;
static volatile bool fake_prime_parked;
static volatile unsigned fake_prime_votes;
static volatile unsigned fake_prime_lock_takes;
static volatile unsigned fake_prime_quiesce_calls;
#include "board/thermal_core.h"

extern void sched_perfcontrol_update_recommended_cores(uint32_t recommended_cores);

bool
hakios_prime_park_vote(uint32_t reason, bool want_park)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	uint32_t small = 0, all = 0, park_mask = 0, reasons;
	bool should_park, res;

	if (__atomic_load_n(&fake_prime_quiesced, __ATOMIC_ACQUIRE)) {
		return false;
	}
	pthread_mutex_lock(&fake_prime_lock);
	__atomic_fetch_add(&fake_prime_lock_takes, 1u, __ATOMIC_RELAXED);
	if (__atomic_load_n(&fake_prime_quiesced, __ATOMIC_ACQUIRE)) {
		pthread_mutex_unlock(&fake_prime_lock);
		return false;
	}
	__atomic_fetch_add(&fake_prime_votes, 1u, __ATOMIC_RELAXED);
	reasons = __atomic_load_n(&fake_prime_reasons, __ATOMIC_RELAXED);
	if (want_park) {
		reasons |= reason;
	} else {
		reasons &= ~reason;
	}
	__atomic_store_n(&fake_prime_reasons, reasons, __ATOMIC_RELEASE);
	if (topology != NULL) {
		for (unsigned i = 0; i < topology->num_cpus && i < 32; i++) {
			uint32_t bit = 1u << i;
			all |= bit;
			small |= topology->cpus[i].l2_access_penalty != 0 ? bit : 0;
		}
		park_mask = th_prime_park_mask(all, small);
	}
	should_park = park_mask != 0u && reasons != 0u;
	if (should_park != __atomic_load_n(&fake_prime_parked, __ATOMIC_RELAXED)) {
		sched_perfcontrol_update_recommended_cores(should_park ? park_mask : all);
		__atomic_store_n(&fake_prime_parked, should_park, __ATOMIC_RELEASE);
	}
	res = __atomic_load_n(&fake_prime_parked, __ATOMIC_RELAXED);
	pthread_mutex_unlock(&fake_prime_lock);
	return res;
}

void
hakios_prime_park_quiesce(void)
{
	__atomic_fetch_add(&fake_prime_quiesce_calls, 1u, __ATOMIC_RELAXED);
	__atomic_store_n(&fake_prime_quiesced, true, __ATOMIC_RELEASE);
	__atomic_store_n(&fake_prime_reasons, 0u, __ATOMIC_RELEASE);
	if (__atomic_exchange_n(&fake_prime_parked, false, __ATOMIC_ACQ_REL)) {
		const ml_topology_info_t *topology = ml_get_topology_info();
		uint32_t all = 0u;

		if (topology != NULL) {
			for (unsigned i = 0; i < topology->num_cpus && i < 32; i++) {
				all |= 1u << i;
			}
		}
		if (all != 0u) {
			sched_perfcontrol_update_recommended_cores(all);
		}
	}
}

uint32_t
hakios_prime_park_reasons(void)
{
	if (__atomic_load_n(&fake_prime_quiesced, __ATOMIC_ACQUIRE)) {
		return 0u;
	}
	return __atomic_load_n(&fake_prime_reasons, __ATOMIC_ACQUIRE);
}

#pragma GCC diagnostic ignored "-Wformat"
#define KERNEL 1
#define HAKIOS_MMIO_TEST 1
/* the kernel's log beside the console (board/input.c): what the parking of the small cores says there is not looked at */
void hakios_tl(const char *format, ...) __printflike(1, 2);
void hakios_tl(const char *format __unused, ...) {}

/*
 * (cpu_gov=0 in every scenario that raises the clocks: the governor board/cpufreq.c starts after them looks at the
 * cores' load in a thread of its own, and here, where no core is ever busy, would take the rows down while a
 * scenario reads them. What is checked is what the driver sets at its start.)
 */
#include "board/board.c"
#include "board/cpufreq.c"

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

static unsigned
all_writes(void)
{
	return epss.writes[0] + epss.writes[1] + epss.writes[2] + epss.writes[3];
}

/* a phone: the block where its SoC file has it, each group left at a low row by the boot loader */
static void
phone(const char *name, unsigned cores)
{
	static const uint8_t small[] = { 30, 40, 53, 65, 78, 89, 94 };         /* ... 1804 MHz */
	static const uint8_t big[] = { 37, 49, 63, 80, 94, 104, 114, 125 };    /* ... 2400 MHz */
	static const uint8_t prime[] = { 44, 62, 85, 109, 125, 141 };          /* ... 2707 MHz */
	const struct hakios_board *b;

	board = name;
	fake_cores = cores;
	fake_delay_divisor = 20;
	b = hakios_board();
	/* (the model's layout and places from the board, but written out here: not the driver's own arithmetic) */
	epss.table_at = 0x100, epss.row_size = 4, epss.perf_at = 0x320;
	if (b != NULL && b->cpufreq.block == HAKIOS_CPUFREQ_OSM) {
		epss.table_at = 0x110, epss.row_size = 32, epss.perf_at = 0x920;
	}
	if (b != NULL) {
		epss.size = b->cpufreq.epss_domain_size;
		for (unsigned g = 0; g < GROUPS && b->cpufreq.domain_cores[g] != 0; g++) {
			epss.base[g] = b->cpufreq.domains[g] ? b->cpufreq.domains[g] : b->cpufreq.epss + g * epss.size;
		}
	}
	for (unsigned g = 0; g < GROUPS; g++) {
		epss.enable[g] = 1;
	}
	table(0, sizeof(small), small);
	table(1, sizeof(big), big);
	table(2, sizeof(prime), prime);
	table(3, sizeof(small), small);
	epss.wanted[0] = 2;
	epss.wanted[1] = 1;
	epss.wanted[2] = 1;
	epss.wanted[3] = 3;
}

/* ---- scenarios ---------------------------------------------------------------------------------- */

/* cpufreq=1 on a phone with all eight cores: each of its three groups at the top of its own table */
static void
every_group(void)
{
	phone("phone-cmd", 8);
	boot_args = "cpufreq=1 cpu_gov=0";
	hakios_cpufreq_init();
	CHECK(epss.wanted[0] == 7 && epss.wanted[1] == 8 && epss.wanted[2] == 6, "rows %u %u %u", epss.wanted[0], epss.wanted[1],
	    epss.wanted[2]);
	CHECK(epss.writes[0] == 1 && epss.writes[1] == 1 && epss.writes[2] == 1 && epss.writes[3] == 0, "one write a group");
	CHECK(logged("cpufreq: group 0 (4 of our cores): row 2 -> 7 of the frequency table, 1804 MHz"), "the small cores: %s", log_text);
	CHECK(logged("cpufreq: group 1 (3 of our cores): row 1 -> 8 of the frequency table, 2400 MHz"), "the big cores");
	CHECK(logged("cpufreq: group 2 (1 of our cores): row 1 -> 6 of the frequency table, 2707 MHz"), "the biggest");
	CHECK(logged("cpufreq: on core 0 a loop ran at"), "the loop's speed before and after is said");
	CHECK(load_meters == 1 && memory_votes == 1 && vote_with_cpufreq && benchmarks == 1, "the neighbours are started: %u %u %u",
	    load_meters, memory_votes, benchmarks);
	CHECK(epss.elsewhere == 0, "%u accesses where nothing of the block is", epss.elsewhere);
}

/* cpus=1: the kernel has one core, and only that core's group is raised */
static void
one_core(void)
{
	phone("phone-cmd", 1);
	boot_args = "cpufreq=1 cpu_gov=0";
	hakios_cpufreq_init();
	CHECK(epss.wanted[0] == 7 && epss.writes[0] == 1, "the first group: row %u", epss.wanted[0]);
	CHECK(epss.wanted[1] == 1 && epss.wanted[2] == 1 && epss.writes[1] + epss.writes[2] == 0, "the groups without a core of ours "
	    "are as the boot loader left them (%u %u)", epss.wanted[1], epss.wanted[2]);
	CHECK(logged("group 0 (1 of our cores)") && !logged("group 1") && !logged("group 2"), "said for that group only");
	CHECK(epss.elsewhere == 0, "%u accesses where nothing of the block is", epss.elsewhere);
}

/* five cores: the four small ones and one big one */
static void
some_cores(void)
{
	phone("phone-cmd", 5);
	boot_args = "cpufreq=1 cpu_gov=0";
	hakios_cpufreq_init();
	CHECK(epss.wanted[0] == 7 && epss.wanted[1] == 8 && epss.wanted[2] == 1, "rows %u %u %u", epss.wanted[0], epss.wanted[1],
	    epss.wanted[2]);
	CHECK(logged("group 1 (1 of our cores)"), "the big group with the one core the kernel has of it");
}

/* a chip of before EPSS with two groups, six and two cores: the OSM's layout, its blocks elsewhere and not one size apart */
static void
another_soc(void)
{
	phone("phone-keys", 8);
	boot_args = "cpufreq=1 cpu_gov=0";
	hakios_cpufreq_init();
	CHECK(epss.base[0] == 0x05591000 && epss.base[1] == 0x05593800 && epss.size == 0x1400 && epss.perf_at == 0x920,
	    "the blocks are where that SoC file has them: %#x %#x, %#x", epss.base[0], epss.base[1], epss.size);
	CHECK(epss.wanted[0] == 7 && epss.wanted[1] == 8, "rows %u %u", epss.wanted[0], epss.wanted[1]);
	CHECK(epss.writes[2] + epss.writes[3] == 0, "it has no third group");
	CHECK(logged("group 0 (6 of our cores)") && logged("group 1 (2 of our cores)"), "six and two: %s", log_text);
	CHECK(epss.elsewhere == 0, "%u accesses where nothing of the block is", epss.elsewhere);
}

/* each group's rows' core counts said, and rows of count 1 (Linux's turbo rows) named as such; nothing else changes */
static void
core_counts_said(void)
{
	phone("phone-cmd", 8);
	for (unsigned row = 0; row < ROWS; row++) {
		epss.table[1][row] |= (row >= 6 ? 1u : 3u) << 16;      /* the big group's last rows: one core at a time */
		epss.table[0][row] |= 4u << 16;
	}
	boot_args = "cpufreq=1 cpu_gov=0";
	hakios_cpufreq_init();
	CHECK(logged("cpufreq: group 0: the rows' core counts 44444444\n"), "the small group: %s", log_text);
	CHECK(logged("cpufreq: group 1: the rows' core counts 333333111 (1: a row Linux leaves out as turbo)"), "the big one");
	CHECK(epss.wanted[0] == 7 && epss.wanted[1] == 8, "still the top rows: %u %u", epss.wanted[0], epss.wanted[1]);
}

/* a group whose hardware is not in charge of its clock (its enable bit clear) is left alone and said, as Linux leaves it */
static void
not_in_charge(void)
{
	phone("phone-cmd", 8);
	epss.enable[1] = 0;
	boot_args = "cpufreq=1 cpu_gov=0 park_small=0";
	hakios_cpufreq_init();
	CHECK(epss.wanted[1] == 1 && epss.writes[1] == 0, "the big group untouched: row %u, %u writes", epss.wanted[1], epss.writes[1]);
	CHECK(logged("cpufreq: group 1 (3 of our cores): the hardware is not in charge of its clock: left alone"), "said: %s", log_text);
	CHECK(epss.wanted[0] == 7 && epss.wanted[2] == 6, "the others raised: %u %u", epss.wanted[0], epss.wanted[2]);
	boot_args = "";
	gov_start();
	CHECK(gov[1].base == 0 && gov[0].base != 0, "and not governed");
	CHECK(epss.elsewhere == 0, "%u accesses where nothing of the block is", epss.elsewhere);
}

/* a table of one row above the fixed source, one that never repeats, and one of the fixed source alone: the top is still found */
static void
odd_tables(void)
{
	static const uint8_t one[] = { 50 };
	uint8_t rising[ROWS - 1];

	phone("phone-cmd", 8);
	table(0, sizeof(one), one);
	for (unsigned i = 0; i < ROWS - 1; i++) {
		rising[i] = (uint8_t)(20 + i);
	}
	table(1, sizeof(rising), rising);
	for (unsigned row = 0; row < ROWS; row++) {
		epss.table[2][row] = 0;         /* the third group has the fixed 300 MHz and nothing above it */
	}
	boot_args = "cpufreq=1 cpu_gov=0";
	hakios_cpufreq_init();
	CHECK(epss.wanted[0] == 1, "a table of one row: row %u", epss.wanted[0]);
	CHECK(logged("row 2 -> 1 of the frequency table, 960 MHz"), "... which is 50 x 19.2 MHz");
	CHECK(epss.wanted[1] == ROWS - 1, "a table that fills every row: row %u", epss.wanted[1]);
	CHECK(epss.wanted[2] == 0 && logged("-> 0 of the frequency table, 300 MHz"), "a table of the fixed source alone: row %u, said as 300 MHz: %s",
	    epss.wanted[2], log_text);
	CHECK(epss.elsewhere == 0, "the table is not read past its end (%u)", epss.elsewhere);
}

/* without the boot argument nothing is written; the memory vote is told that the cores are not raised */
static void
off_by_default(void)
{
	phone("phone-cmd", 8);
	boot_args = "";
	hakios_cpufreq_init();
	CHECK(all_writes() == 0 && !logged("cpufreq:"), "nothing written, nothing said: %s", log_text);
	CHECK(memory_votes == 1 && !vote_with_cpufreq && benchmarks == 0, "the memory is not asked for more either");
	boot_args = "cpufreq=0";
	hakios_cpufreq_init();
	CHECK(all_writes() == 0, "cpufreq=0 is off");
}

/* a board that does not list the feature: said, and nothing touched */
static void
not_listed(void)
{
	phone("qemu-virt", 8);
	for (unsigned g = 0; g < 3; g++) {
		epss.base[g] = 0x18591000 + g * 0x1000;
	}
	epss.size = 0x1000;
	boot_args = "cpufreq=1 cpu_gov=0";
	hakios_cpufreq_init();
	CHECK(logged("cpufreq: disabled: this board's board.dts lists no \"cpufreq-epss\""), "said: %s", log_text);
	CHECK(all_writes() == 0 && epss.elsewhere == 0, "nothing read or written");
}

/* a machine nobody described */
static void
unknown_board(void)
{
	phone("nobody-described-this", 8);
	boot_args = "cpufreq=1 cpu_gov=0";
	hakios_cpufreq_init();
	CHECK(logged("cpufreq: disabled"), "said: %s", log_text);
	CHECK(all_writes() == 0 && epss.elsewhere == 0, "nothing read or written");
}

/*
 * The governor (gov_start, gov_look), called here look by look rather than from its thread: the phone's eight
 * cores raised with cpu_gov=0, then the governor started on them as cpufreq=1 starts it. BUSY gives the share
 * of the last look of every core of the big group (cores 4 to 6), the others idle.
 */
static uint32_t busy_of[32];

static void
governed(void)
{
	phone("phone-cmd", 8);
	/* (park_small=0 as well: no thread that parks and looks, which would look too, between this test's looks, once
	 * gov_start() has put the governor on) */
	boot_args = "cpufreq=1 cpu_gov=0 park_small=0";
	hakios_cpufreq_init();
	boot_args = "";
	gov_start();
}

static void
look(uint32_t big_busy)
{
	for (unsigned i = 4; i < 7; i++) {
		busy_of[i] = big_busy;
	}
	gov_look(busy_of);
}

/* each group the kernel has all of is governed, said with its table */
static void
governor_starts(void)
{
	governed();
	CHECK(gov_on && gov[0].base != 0 && gov[1].base != 0 && gov[2].base != 0 && gov[3].base == 0, "the three groups");
	CHECK(gov[1].rows == 9 && gov[1].top == 8 && gov[1].row == 8 && gov[1].cores == 0x70, "the big group: %u rows, at %u, cores %#x",
	    gov[1].rows, gov[1].row, gov[1].cores);
	CHECK(gov[1].khz[0] == 300000 && gov[1].khz[8] == 2400000, "its table: %u to %u kHz", gov[1].khz[0], gov[1].khz[8]);
}

/* a row register that reads past the table (a domain not enabled, a value with other bits): the governor's row is the top, and its
 * looks are counted inside the table -- the row was an index into khz[] and looks_at[] as it was read */
static void
governor_row_past_the_table(void)
{
	phone("phone-cmd", 8);
	boot_args = "cpufreq=1 cpu_gov=0 park_small=0";
	hakios_cpufreq_init();
	boot_args = "";
	epss.wanted[1] = 0x80000037;            /* (what the register says, whatever the kernel wrote) */
	gov_start();
	CHECK(gov[1].row == gov[1].top, "the big group taken at its top row, not at %u", gov[1].row);
	look(5);
	CHECK(gov[1].row <= gov[1].top && gov[1].looks_at[gov[1].row] == 1, "a look counted at row %u", gov[1].row);
}

/* down only after four looks that want it, and then to the most any of them wanted */
static void
governor_goes_down_slowly(void)
{
	governed();
	look(10);                               /* 2400 MHz * 10% * 1.25 = 300 MHz: row 0 */
	look(27);                               /* 810 MHz: row 2 (940.8) */
	look(23);                               /* 690 MHz: row 1 (710.4) */
	CHECK(epss.wanted[1] == 8, "three looks: still at the top: %u", epss.wanted[1]);
	look(10);
	CHECK(epss.wanted[1] == 2, "the fourth: the most of the four, row 2: %u", epss.wanted[1]);
	CHECK(epss.wanted[0] == 0 && epss.wanted[2] == 0, "the idle groups after the same four looks: rows %u %u", epss.wanted[0],
	    epss.wanted[2]);
	look(10);
	look(10);
	look(10);
	CHECK(epss.wanted[1] == 2, "three more: %u", epss.wanted[1]);
	look(10);
	CHECK(epss.wanted[1] == 0, "and four: row 0: %u", epss.wanted[1]);
}

/* up at once: to the row that covers the load, or to the top from 90% */
static void
governor_goes_up_at_once(void)
{
	governed();
	for (int i = 0; i < 8; i++) {
		look(0);
	}
	CHECK(epss.wanted[1] == 0, "idle: row 0: %u", epss.wanted[1]);
	look(89);                               /* 300 MHz * 89% * 1.25 = 333.75 MHz: row 1 */
	CHECK(epss.wanted[1] == 1, "busy: the row that covers it, at once: %u", epss.wanted[1]);
	look(0);
	look(0);
	look(0);
	look(50);                               /* 710.4 MHz * 50% * 1.25 = 444 MHz, row 1 again: the looks down start again */
	look(0);
	look(0);
	look(0);
	CHECK(epss.wanted[1] == 1, "not down: a look at its row came between: %u", epss.wanted[1]);
	look(90);
	CHECK(epss.wanted[1] == 8, "90%%: the top: %u", epss.wanted[1]);
}

/* at the run's end the governed groups at their top rows, and no other written */
static void
governor_quiesced(void)
{
	governed();
	for (int i = 0; i < 8; i++) {
		look(0);
	}
	CHECK(epss.wanted[0] == 0 && epss.wanted[1] == 0 && epss.wanted[2] == 0, "low: %u %u %u", epss.wanted[0], epss.wanted[1],
	    epss.wanted[2]);
	hakios_cpufreq_quiesce();
	CHECK(epss.wanted[0] == 7 && epss.wanted[1] == 8 && epss.wanted[2] == 6 && !gov_on, "at the tops again: %u %u %u",
	    epss.wanted[0], epss.wanted[1], epss.wanted[2]);
	CHECK(epss.writes[3] == 0 && epss.elsewhere == 0, "the fourth group and nothing else: %u, %u", epss.writes[3], epss.elsewhere);
}

/* a group with a core the kernel has not got (the loader's) is not governed */
static void
governor_leaves_a_shared_group(void)
{
	phone("phone-cmd", 5);
	boot_args = "cpufreq=1 cpu_gov=0";
	hakios_cpufreq_init();
	boot_args = "";
	gov_start();
	CHECK(gov[0].base != 0 && gov[1].base == 0 && gov[2].base == 0, "only the small group, all of whose cores are ours");
	look(0);
}

/* thermal=2 holds the rows back itself, and cpu_gov=0 asks for none: no governor */
static void
governor_not_with_thermal(void)
{
	phone("phone-cmd", 8);
	boot_args = "cpufreq=1 cpu_gov=0";
	hakios_cpufreq_init();
	boot_args = "thermal=2";
	gov_start();
	CHECK(!gov_on && gov[1].base == 0, "a group governed");
}

/*
 * The small cores parked (park_small, on by default): the eight-core phone with cores 0 to 3 small, each core
 * as busy as fake_busy_pct says, and the parking thread looking every 0.4 ms (fake_delay_divisor 20). Without
 * cpufreq=1: parking touches no clock.
 */
#define WAIT_FOR(cond, ms) do { for (int waited_ = 0; !(cond) && waited_ < (ms); waited_ += 5) usleep(5000); } while (0)

static uint32_t
recommended(void)
{
	return *(volatile uint32_t *)&fake_recommended_cores;
}

static void
big_cores_busy(unsigned pct)
{
	for (unsigned i = 4; i < 8; i++) {
		fake_busy_pct[i] = pct;
	}
}

static void
parking_phone(const char *arguments, unsigned small)
{
	phone("phone-cmd", 8);
	fake_small_cores = small;
	fake_idle_kept = true;
	big_cores_busy(10);
	boot_args = arguments;
	hakios_cpufreq_init();
}

/* parked from the start, given back when the least busy big core is busy, parked again once all are calm */
static void
small_cores_parked(void)
{
	parking_phone("", 0x0f);
	WAIT_FOR(recommended() == 0xf0, 1000);
	CHECK(recommended() == 0xf0, "the big ones only: %#x", recommended());
	big_cores_busy(95);
	WAIT_FOR(recommended() == 0xff, 1000);
	CHECK(recommended() == 0xff, "busy: every core: %#x", recommended());
	big_cores_busy(70);                     /* between calm (60) and busy (85): kept as it is */
	usleep(200000);
	CHECK(recommended() == 0xff, "not calm yet: %#x", recommended());
	big_cores_busy(30);
	WAIT_FOR(recommended() == 0xf0, 1000);
	CHECK(recommended() == 0xf0, "calm: parked again: %#x", recommended());
	CHECK(all_writes() == 0 && epss.elsewhere == 0, "no clock touched: %u", all_writes());
}

/* one big core idle is enough to keep them parked: it is the least busy that counts */
static void
small_cores_kept_parked(void)
{
	parking_phone("", 0x0f);
	WAIT_FOR(recommended() == 0xf0, 1000);
	big_cores_busy(95);
	fake_busy_pct[7] = 20;
	usleep(200000);
	CHECK(recommended() == 0xf0, "a big core has room: still parked: %#x", recommended());
}

/* park_small=0: never parked */
static void
small_cores_not_parked(void)
{
	parking_phone("park_small=0", 0x0f);
	usleep(200000);
	CHECK(recommended() == ~0u, "the scheduler never told: %#x", recommended());
}

/* a phone whose cores are all alike: nothing to park */
static void
nothing_to_park(void)
{
	parking_phone("", 0);
	usleep(200000);
	CHECK(recommended() == ~0u, "the scheduler never told: %#x", recommended());
}

/* Adaptive load-gated Prime parking under bootcpu=2 (Perf 0..3 = 0x0f, Prime 4..5 = 0x30):
 * parks after 16 calm ticks, light touch stays parked, unparks on Perf >= 75% or total >= 130%, screen-off immediate park + wake reset */
static void
prime_idle_parking_bootcpu2(void)
{
	board = "phone-cmd";
	fake_cores = 6;
	fake_small_cores = 0x0fu;
	fake_idle_kept = true;
	fake_delay_divisor = 16;
	for (unsigned i = 0; i < 8; i++) {
		fake_busy_pct[i] = 0;
	}
	boot_args = "park_small=0 park_prime_idle=1 cpu_gov=0";
	hakios_cpufreq_init();
	/* After 16 calm ticks (~128 ms / 16), both Prime cores park -> mask 0x0f */
	WAIT_FOR(recommended() == 0x0fu, 1500);
	CHECK(recommended() == 0x0fu && (hakios_prime_park_reasons() & HAKIOS_PRIME_PARK_IDLE),
	    "bootcpu=2 idle parks both Prime cores: rec=%#x reasons=%#x",
	    recommended(), hakios_prime_park_reasons());
	/* Light touch hint MUST NOT unpark Prime cores while Perf load is low */
	fake_busy_pct[0] = 40;
	hakios_cpufreq_hint();
	usleep(40000);
	CHECK(recommended() == 0x0fu && (hakios_prime_park_reasons() & HAKIOS_PRIME_PARK_IDLE),
	    "light touch keeps Prime parked: rec=%#x reasons=%#x", recommended(), hakios_prime_park_reasons());
	/* Perf core >= 75% immediately unparks Prime */
	fake_busy_pct[0] = 78;
	WAIT_FOR(recommended() == 0x3fu, 1000);
	CHECK(recommended() == 0x3fu && hakios_prime_park_reasons() == 0u,
	    "Perf core >= 75%% unparks Prime: rec=%#x reasons=%#x", recommended(), hakios_prime_park_reasons());
	/* Drop back to calm -> re-parks after 16 calm ticks even with frame_moving active */
	fake_busy_pct[0] = 0;
	hakios_cpufreq_frame_hint(16u);
	WAIT_FOR(recommended() == 0x0fu, 1500);
	CHECK(recommended() == 0x0fu, "re-parks once calm again: rec=%#x", recommended());
	/* Aggregate total_busy >= 130% across Perf cores immediately unparks Prime */
	fake_busy_pct[0] = 50; fake_busy_pct[1] = 45; fake_busy_pct[2] = 40;
	WAIT_FOR(recommended() == 0x3fu, 1000);
	CHECK(recommended() == 0x3fu, "aggregate total_busy >= 130%% unparks Prime: rec=%#x", recommended());
	fake_busy_pct[0] = fake_busy_pct[1] = fake_busy_pct[2] = 0;
	/* Screen-off immediately parks via SCREEN_OFF and clears IDLE; wake immediately unparks */
	fake_backlight_off = true;
	hakios_cpufreq_backlight_changed(true);
	WAIT_FOR(recommended() == 0x0fu && (hakios_prime_park_reasons() & HAKIOS_PRIME_PARK_SCREEN_OFF), 1000);
	CHECK(recommended() == 0x0fu && hakios_prime_park_reasons() == HAKIOS_PRIME_PARK_SCREEN_OFF,
	    "screen-off parks via SCREEN_OFF alone (IDLE cleared): rec=%#x reasons=%#x",
	    recommended(), hakios_prime_park_reasons());
	fake_backlight_off = false;
	hakios_cpufreq_backlight_changed(false);
	WAIT_FOR(recommended() == 0x3fu, 1000);
	CHECK(recommended() == 0x3fu && hakios_prime_park_reasons() == 0u,
	    "screen wake immediately unparks Prime: rec=%#x reasons=%#x", recommended(), hakios_prime_park_reasons());
}

/* Adaptive idle Prime parking under bootcpu=6 (Prime 0..1, Perf 2..5 = 0x3c):
 * NEVER omits logical boot CPU 0 (mask 0x3d keeps CPU 0 + Perf, parks secondary Prime CPU 1) */
static void
prime_idle_parking_bootcpu6_safe(void)
{
	board = "phone-cmd";
	fake_cores = 6;
	fake_small_cores = 0x3cu;
	fake_idle_kept = true;
	fake_delay_divisor = 16;
	for (unsigned i = 0; i < 8; i++) {
		fake_busy_pct[i] = 0;
	}
	boot_args = "park_small=0 park_prime_idle=1 cpu_gov=0";
	hakios_cpufreq_init();
	WAIT_FOR(recommended() == 0x3du, 1500);
	CHECK(recommended() == 0x3du && (recommended() & 1u) != 0u,
	    "bootcpu=6 parks only secondary Prime CPU 1, keeping CPU 0: rec=%#x", recommended());
}

/* hakios_cpufreq_quiesce() must clear prime_idle_parked, retract HAKIOS_PRIME_PARK_IDLE, restore all CPUs,
 * and stop park_thread from re-voting idle parking afterward */
static void
prime_idle_parking_quiesce(void)
{
	board = "phone-cmd";
	fake_cores = 6;
	fake_small_cores = 0x0fu;
	fake_idle_kept = true;
	fake_delay_divisor = 16;
	for (unsigned i = 0; i < 8; i++) {
		fake_busy_pct[i] = 0;
	}
	boot_args = "park_small=0 park_prime_idle=1 cpu_gov=0";
	hakios_cpufreq_init();
	WAIT_FOR(recommended() == 0x0fu && (hakios_prime_park_reasons() & HAKIOS_PRIME_PARK_IDLE) != 0u, 1500);
	CHECK(recommended() == 0x0fu && os_atomic_load(&prime_idle_parked, acquire) != 0u,
	    "idle parked before quiesce: rec=%#x parked=%u", recommended(),
	    os_atomic_load(&prime_idle_parked, acquire));

	/* Hold fake_prime_lock across hakios_cpufreq_quiesce() and subsequent hakios_prime_park_vote():
	 * hakios_cpufreq_quiesce() must call lock-free hakios_prime_park_quiesce() (never taking fake_prime_lock),
	 * and subsequent hakios_prime_park_vote() calls must short-circuit before touching fake_prime_lock. */
	pthread_mutex_lock(&fake_prime_lock);
	unsigned lock_takes_before = __atomic_load_n(&fake_prime_lock_takes, __ATOMIC_ACQUIRE);
	hakios_cpufreq_quiesce();
	CHECK(__atomic_load_n(&fake_prime_quiesce_calls, __ATOMIC_ACQUIRE) == 1u,
	    "quiesce called lock-free hakios_prime_park_quiesce once (%u)",
	    __atomic_load_n(&fake_prime_quiesce_calls, __ATOMIC_ACQUIRE));
	CHECK(os_atomic_load(&cpufreq_quiesced, acquire) != 0u &&
	    os_atomic_load(&prime_idle_parked, acquire) == 0u,
	    "quiesce set cpufreq_quiesced and cleared prime_idle_parked");
	CHECK(recommended() == 0x3fu && hakios_prime_park_reasons() == 0u,
	    "quiesce cleared prime park state and restored all CPUs: rec=%#x reasons=%#x",
	    recommended(), hakios_prime_park_reasons());
	CHECK(!hakios_prime_park_vote(HAKIOS_PRIME_PARK_IDLE, true) &&
	    !hakios_prime_park_vote(HAKIOS_PRIME_PARK_SCREEN_OFF, true),
	    "subsequent votes return false without taking fake_prime_lock");
	CHECK(__atomic_load_n(&fake_prime_lock_takes, __ATOMIC_ACQUIRE) == lock_takes_before,
	    "zero fake_prime_lock takes during quiesce or late votes (%u vs %u)",
	    __atomic_load_n(&fake_prime_lock_takes, __ATOMIC_ACQUIRE), lock_takes_before);
	pthread_mutex_unlock(&fake_prime_lock);

	/* Let park_thread spin many calm ticks after quiesce -> must NEVER re-park or take prime lock */
	usleep(250000);
	CHECK(recommended() == 0x3fu && hakios_prime_park_reasons() == 0u &&
	    os_atomic_load(&prime_idle_parked, acquire) == 0u &&
	    __atomic_load_n(&fake_prime_lock_takes, __ATOMIC_ACQUIRE) == lock_takes_before,
	    "park_thread does not re-park or take prime lock after quiesce: rec=%#x reasons=%#x parked=%u locks=%u",
	    recommended(), hakios_prime_park_reasons(), os_atomic_load(&prime_idle_parked, acquire),
	    __atomic_load_n(&fake_prime_lock_takes, __ATOMIC_ACQUIRE));
}

/* SCMI-only board (no EPSS): governor scales idle cluster down to min, boosts on load, and obeys thermal=2 cap */
static void
scmi_governor_scales_and_caps(void)
{
	uint32_t busy[32] = { 0 };

	board = "phone-scmi";
	fake_cores = 4;
	fake_delay_divisor = 20;
	fake_scmi_domains = 2;
	fake_scmi_min[0] = 0; fake_scmi_found[0] = 11; fake_scmi_top[0] = 27; fake_scmi_khz[0] = 3628800; fake_scmi_level[0] = 27;
	fake_scmi_min[1] = 0; fake_scmi_found[1] = 8;  fake_scmi_top[1] = 8;  fake_scmi_khz[1] = 4396800; fake_scmi_level[1] = 8;
	boot_args = "thermal=2 cpu_gov=0 park_small=0";
	hakios_cpufreq_init();
	boot_args = "thermal=2";
	gov_start_scmi();
	CHECK(gov_on && hakios_cpufreq_scmi_gov_domain(0) && !hakios_cpufreq_scmi_gov_domain(1),
	    "SCMI governor active per-domain (0 governed, 1 ungoverned) even with thermal=2");
	CHECK(gov[0].scmi && !gov[1].scmi, "only responsive domain 0 governed");
	/* Idle looks step down to firmware min level 0 (below boot found=11) */
	for (int i = 0; i < 6; i++) {
		gov_look(busy);
	}
	CHECK(fake_scmi_level[0] == 0, "idle drops to min level 0, got %u", fake_scmi_level[0]);
	/* Non-UI (moving == 0) >=90% busy ticks from L0 ramp smoothly (+4/tick) and reach cap on 4th tick */
	busy[0] = 95;
	gov_look(busy);
	CHECK(fake_scmi_level[0] == 4, "1st non-UI busy tick from L0 steps +4 to 4, got %u", fake_scmi_level[0]);
	gov_look(busy);
	CHECK(fake_scmi_level[0] == 8, "2nd non-UI busy tick steps +4 to 8 (no snap to 27), got %u", fake_scmi_level[0]);
	gov_look(busy);
	CHECK(fake_scmi_level[0] == 12, "3rd non-UI busy tick steps +4 to 12, got %u", fake_scmi_level[0]);
	gov_look(busy);
	CHECK(fake_scmi_level[0] == 27, "4th consecutive non-UI busy tick reaches top 27, got %u", fake_scmi_level[0]);
	/* UI-moving (moving != 0) >=90% busy ticks stay responsive: 2 ticks from L0 -> 14 -> 27 */
	busy[0] = 0;
	for (int i = 0; i < 6; i++) {
		gov_look(busy);
	}
	CHECK(fake_scmi_level[0] == 0, "returned to L0 before UI ramp check, got %u", fake_scmi_level[0]);
	gov_hint_pct = 0;
	nanoseconds_to_absolutetime(GOV_HINT_MS * NSEC_PER_MSEC, &gov_hint_span);
	hakios_cpufreq_hint();
	busy[0] = 95;
	gov_look(busy);
	CHECK(fake_scmi_level[0] == 14, "1st UI-moving busy tick from L0 steps halfway to 14, got %u", fake_scmi_level[0]);
	gov_look(busy);
	CHECK(fake_scmi_level[0] == 27, "2nd UI-moving busy tick snaps to top 27, got %u", fake_scmi_level[0]);
	gov_hint_pct = GOV_HINT_PCT;
	os_atomic_store(&gov_hint_at, 0, relaxed);
	/* Thermal step 5 caps ceiling to th_row(27, 11, 5) == 22 immediately */
	fake_thermal_step = 5;
	gov_look(busy);
	CHECK(fake_scmi_level[0] == 22, "thermal step 5 caps to 22, got %u", fake_scmi_level[0]);
	/* Timed-out boost marks row unknown so subsequent corrective write to same row is NOT suppressed */
	fake_thermal_step = 0;
	fake_scmi_fail_next = 1;
	unsigned sets_before = fake_scmi_sets[0];
	gov_look(busy);                         /* fails to set 27; g->row remains 22, scmi_unknown becomes true */
	CHECK(gov[0].row == 22 && gov[0].scmi_unknown, "failed boost keeps row 22 and marks scmi_unknown");
	fake_thermal_step = 5;
	gov_look(busy);                         /* cap == 22 == g->row, must still rewrite hardware because scmi_unknown */
	CHECK(fake_scmi_sets[0] == sets_before + 1 && fake_scmi_level[0] == 22 && !gov[0].scmi_unknown,
	    "corrective thermal write issued despite cached row match");
	CHECK(all_writes() == 0 && epss.elsewhere == 0, "no EPSS writes on SCMI board");
	hakios_cpufreq_quiesce();
	CHECK(!hakios_cpufreq_scmi_gov_domain(0), "quiesce clears governed domain mask");
}

/* Per-cluster UI hint gating (touch vs frame hints, g0 load-gating, g1 50% light floor) + 3-tier DDR leaky decay */
static void
scmi_prime_hint_and_ddr_scaling(void)
{
	uint32_t busy[32] = { 0 };

	board = "phone-scmi";
	fake_cores = 4;
	fake_delay_divisor = 20;
	fake_scmi_domains = 2;
	fake_scmi_min[0] = 0; fake_scmi_found[0] = 11; fake_scmi_top[0] = 27; fake_scmi_khz[0] = 3628800; fake_scmi_level[0] = 27;
	fake_scmi_min[1] = 0; fake_scmi_found[1] = 8;  fake_scmi_top[1] = 32; fake_scmi_khz[1] = 4396800; fake_scmi_level[1] = 32;
	boot_args = "thermal=2 cpu_gov=0 park_small=0";
	hakios_cpufreq_init();
	boot_args = "thermal=2";
	gov_start_scmi();
	/* Configure domain 0 (E-cluster 0..19 -> hint L14 at gov_hint_pct=75, light L9) and domain 1 (Prime 0..19) */
	gov[0].cores = 0x3;
	gov[1].cores = 0xc;
	gov[1].scmi = true;
	gov[1].scmi_thermal_on = true;
	gov[1].scmi_min = 0;
	gov[1].scmi_found = 8;
	gov[1].top = 32;
	gov[1].rows = 33;
	for (uint32_t r = 0; r <= 32; r++) {
		gov[1].khz[r] = 732800u + (uint32_t)((uint64_t)(4396800u - 732800u) * r / 32u);
	}
	gov_hint_row(1, &gov[1]);
	gov[1].row = 32;
	gov_scmi_mask |= 1u << 1;

	CHECK(GOV_HINT_MS == 200 && GOV_FRAME_HINT_MS == 64,
	    "hint spans: touch=%d frame=%d", GOV_HINT_MS, GOV_FRAME_HINT_MS);
	CHECK(gov[1].hint_row <= 26, "Prime hint_row capped <= sustained L26 (got %u)", gov[1].hint_row);
	CHECK(DDR_IDLE_LOOKS == 8u && DDR_HIGH_TOTAL_BUSY == 180u &&
	    DDR_HIGH_TOUCH_BUSY == 120u && DDR_HIGH_FLING_BUSY == 110u &&
	    DDR_HIGH_SINGLE_BUSY == 90u && DDR_HIGH_SINGLE_TICKS == 3u &&
	    DDR_MID_TOTAL_BUSY == 60u && DDR_MID_TOUCH_BUSY == 35u && DDR_MID_FRAME_BUSY == 45u,
	    "DDR 3-tier tuning: looks=%u hi_tot=%u hi_touch=%u hi_fling=%u hi_one=%u/%u mid=%u/%u/%u",
	    DDR_IDLE_LOOKS, DDR_HIGH_TOTAL_BUSY, DDR_HIGH_TOUCH_BUSY, DDR_HIGH_FLING_BUSY,
	    DDR_HIGH_SINGLE_BUSY, DDR_HIGH_SINGLE_TICKS, DDR_MID_TOTAL_BUSY, DDR_MID_TOUCH_BUSY, DDR_MID_FRAME_BUSY);
	CHECK(park_sleep_ms(0u) == PARK_MS && park_sleep_ms(15u) == PARK_MS &&
	    park_sleep_ms(16u) == PARK_IDLE_MS && park_sleep_ms(31u) == PARK_IDLE_MS &&
	    park_sleep_ms(32u) == PARK_DEEP_IDLE_MS && park_sleep_ms(100u) == PARK_DEEP_IDLE_MS &&
	    PARK_DEEP_IDLE_MS == 50,
	    "3-tier governor poll backoff: 8 -> 32 -> 50 ms");

	/* 1. Single-core 4 ms burst (50% busy, total=50 < 60) lets DDR drop to tier 0 (4096) after 8 ticks */
	busy[0] = 50;
	for (unsigned i = 0; i < DDR_IDLE_LOOKS - 1; i++) {
		gov_look(busy);
	}
	CHECK(fake_ddr_tier == 2u && fake_ddr_idle_calls == 0 && ddr_to_idle == 0 && ddr_lo_looks == 0,
	    "DDR still tier 2 after 7 below-threshold looks (tier=%u)", fake_ddr_tier);
	gov_look(busy);
	CHECK(fake_ddr_tier == 0u && fake_ddr_idle_calls == 1 && ddr_to_idle == 1 && ddr_lo_looks == 1,
	    "DDR drops to idle (tier 0) after 8 looks at single-core 50%% busy (tier=%u to_idle=%u lo=%u)",
	    fake_ddr_tier, ddr_to_idle, ddr_lo_looks);

	/* 2. Single-core 1-tick & 2-tick 95% bursts stay at tier 1 (mid); 3rd consecutive >=90% tick raises DDR to tier 2 */
	busy[0] = 95;
	gov_look(busy);
	CHECK(fake_ddr_tier == 1u && fake_ddr_mid_calls == 1 && fake_ddr_high_calls == 0,
	    "1-tick single-core 95%% burst raises DDR only to tier 1 (mid), not 16383 (tier=%u hi=%u mid=%u)",
	    fake_ddr_tier, fake_ddr_high_calls, fake_ddr_mid_calls);
	gov_look(busy);
	CHECK(fake_ddr_tier == 1u && fake_ddr_high_calls == 0,
	    "2-tick single-core 95%% burst stays at tier 1 (needs 3 ticks >=90%%), got tier=%u hi=%u",
	    fake_ddr_tier, fake_ddr_high_calls);
	gov_look(busy);
	CHECK(fake_ddr_tier == 2u && fake_ddr_high_calls == 1,
	    "3rd consecutive >=90%% tick raises DDR to tier 2 (tier=%u hi=%u)", fake_ddr_tier, fake_ddr_high_calls);

	/* 3. Leaky decay: periodic 1-tick tier-2 spike every 5 ticks does NOT pin DDR at tier 2 forever */
	memset(busy, 0, sizeof(busy));
	for (unsigned cycle = 0; cycle < 10; cycle++) {
		/* 4 idle ticks */
		busy[0] = 0; busy[1] = 0;
		for (int t = 0; t < 4; t++) {
			gov_look(busy);
		}
		if (fake_ddr_tier == 0u) {
			break;
		}
		/* 1 transient high-busy spike (total=180): peels back only 2 ticks instead of resetting to 0 */
		busy[0] = 90; busy[1] = 90;
		gov_look(busy);
	}
	CHECK(fake_ddr_tier == 0u,
	    "leaky decay lets DDR drop to tier 0 despite periodic 1-tick spikes (tier=%u)", fake_ddr_tier);

	/* Settle both clusters cleanly to L0 */
	memset(busy, 0, sizeof(busy));
	for (int i = 0; i < 6; i++) {
		gov_look(busy);
	}
	CHECK(fake_scmi_level[0] == 0 && fake_scmi_level[1] == 0 && fake_ddr_tier == 0u,
	    "both clusters idle at L0 and DDR tier 0: %u %u tier=%u",
	    fake_scmi_level[0], fake_scmi_level[1], fake_ddr_tier);

	/* 4. Non-touch frame_moving: slow gap (>= 45 ms) is ignored */
	hakios_cpufreq_frame_hint(45u);
	gov_look(busy);
	CHECK(fake_scmi_level[0] == 0 && fake_scmi_level[1] == 0 && fake_ddr_tier == 0u,
	    "slow frame hint (45 ms) ignored: g0=%u g1=%u ddr=%u",
	    fake_scmi_level[0], fake_scmi_level[1], fake_ddr_tier);

	/* 5. Non-touch frame_moving with idle/low load (total=20 < 45): NO CPU floor on g0 or g1; DDR stays tier 0 */
	busy[0] = 10;
	busy[2] = 10;
	hakios_cpufreq_frame_hint(16u);
	gov_look(busy);
	CHECK(fake_scmi_level[0] == 0 && fake_scmi_level[1] == 0,
	    "idle non-touch frame_moving (<15%%) leaves g0 and g1 at L0: g0=%u g1=%u",
	    fake_scmi_level[0], fake_scmi_level[1]);
	CHECK(fake_ddr_tier == 0u,
	    "light non-touch frame_moving (total=20 < 45) keeps DDR at tier 0: tier=%u", fake_ddr_tier);

	/* 6. Non-touch frame_moving: 20%/25% (total=45) -> g0 50% light floor (L13), g1 (<65%) stays L0, DDR hits tier 1;
	 *    g1 >=65% gets 50% light floor (L16); frame_moving && total_busy >= 110 holds DDR tier 2 (inertial fling) */
	busy[0] = 20;
	busy[2] = 25;
	hakios_cpufreq_frame_hint(16u);
	gov_look(busy);
	CHECK(fake_scmi_level[0] == 13 && fake_scmi_level[0] < gov[0].hint_row,
	    "non-touch frame_moving 20%% caps g0 at 50%% (L13 < hint_row %u), got %u",
	    gov[0].hint_row, fake_scmi_level[0]);
	CHECK(fake_scmi_level[1] == 0,
	    "non-touch frame_moving 25%% (<65%%) leaves Prime g1 cool at L0, got %u",
	    fake_scmi_level[1]);
	CHECK(fake_ddr_tier == 1u,
	    "non-touch frame_moving with total_busy=45 (>=45) raises DDR to tier 1 (8192): tier=%u", fake_ddr_tier);
	busy[0] = 35;
	busy[2] = 65;
	hakios_cpufreq_frame_hint(16u);
	gov_look(busy);
	CHECK(fake_scmi_level[0] == gov[0].hint_row,
	    "non-touch frame_moving >=35%% hits g0 hint_row %u, got %u", gov[0].hint_row, fake_scmi_level[0]);
	CHECK(fake_scmi_level[1] == 16 && fake_scmi_level[1] < gov[1].hint_row,
	    "non-touch frame_moving >=65%% gives Prime g1 50%% light floor (L16 < hint_row %u), got %u",
	    gov[1].hint_row, fake_scmi_level[1]);
	CHECK(fake_ddr_tier == 1u, "non-touch frame_moving total=100 (<110) stays DDR tier 1, got %u", fake_ddr_tier);
	/* Inertial fling DDR Tier 2 hold: frame_moving && total_busy >= 110 */
	busy[0] = 55; busy[1] = 55; busy[2] = 0;
	hakios_cpufreq_frame_hint(16u);
	gov_look(busy);
	CHECK(fake_ddr_tier == 2u, "inertial fling frame_moving && total_busy >= 110 holds DDR tier 2: tier=%u", fake_ddr_tier);

	/* Clear frame hint and settle back to L0 + DDR tier 0, then verify heavy GPU fling hold */
	os_atomic_store(&gov_frame_hint_at, 0, relaxed);
	memset(busy, 0, sizeof(busy));
	for (unsigned i = 0; i < DDR_IDLE_LOOKS; i++) {
		gov_look(busy);
	}
	CHECK(fake_scmi_level[0] == 0 && fake_scmi_level[1] == 0 && fake_ddr_tier == 0u,
	    "settled to L0 and DDR tier 0 before heavy GPU fling test");
	fake_gpu_heavy = true;
	busy[0] = 40;
	hakios_cpufreq_frame_hint(16u);
	gov_look(busy);
	CHECK(fake_ddr_tier == 2u, "inertial fling frame_moving && heavy GPU holds DDR tier 2: tier=%u", fake_ddr_tier);
	fake_gpu_heavy = false;

	/* Clear frame hint and settle back to L0 + DDR tier 0 */
	os_atomic_store(&gov_frame_hint_at, 0, relaxed);
	memset(busy, 0, sizeof(busy));
	for (unsigned i = 0; i < DDR_IDLE_LOOKS; i++) {
		gov_look(busy);
	}
	CHECK(fake_scmi_level[0] == 0 && fake_scmi_level[1] == 0 && fake_ddr_tier == 0u,
	    "settled to L0 and DDR tier 0 before touch tests");

	/* 7. Perf-first touch boost: idle load -> g0 50% (L13), g1 L0, DDR tier 0; parked Prime skips touch boost completely */
	hakios_cpufreq_hint();
	CHECK(hakios_cpufreq_touch_recent(500u), "touch_recent reports true right after touch hint");
	CHECK(hakios_hint_age_ms(&gov_hint_at) < 500u, "touch_age_ms reports recent touch");
	gov_look(busy);
	CHECK(fake_scmi_level[0] == 13, "touch_moving with idle g0 (<20%%) uses 50%% floor (L13), got %u",
	    fake_scmi_level[0]);
	CHECK(fake_scmi_level[1] == 0, "Prime stays idle L0 when most < 40%%: %u", fake_scmi_level[1]);
	CHECK(fake_ddr_tier == 0u, "idle touch_moving (total_busy=0 < 35) stays at DDR tier 0: got %u", fake_ddr_tier);

	/* 8. Perf-first touch boost: g0=20%, g1=35% (<40%) -> g0 hits hint_row, g1 stays L0, DDR tier 1;
	 *    while prime_idle_parked=1, even g1=70% gets NO touch hint floor; when unparked, g1=45% gets 50% light (L16) */
	busy[0] = 20;
	busy[2] = 35;
	hakios_cpufreq_hint();
	gov_look(busy);
	CHECK(fake_scmi_level[0] == gov[0].hint_row,
	    "touch_moving g0 >=20%% hits full hint_row %u, got %u", gov[0].hint_row, fake_scmi_level[0]);
	CHECK(fake_scmi_level[1] == 0,
	    "Prime stays cool at L0 during touch_moving when most=35%% (<40%%), got %u", fake_scmi_level[1]);
	CHECK(fake_ddr_tier == 1u, "touch_moving with total_busy=55 (>=35, <120) hits DDR tier 1, got %u", fake_ddr_tier);
	os_atomic_store(&prime_idle_parked, 1u, relaxed);
	busy[2] = 70;
	hakios_cpufreq_hint();
	gov_look(busy);
	CHECK(fake_scmi_level[1] < 16,
	    "parked Prime does NOT get touch hint floor boost (got %u)", fake_scmi_level[1]);
	os_atomic_store(&prime_idle_parked, 0u, relaxed);
	busy[2] = 45;
	hakios_cpufreq_hint();
	gov_look(busy);
	CHECK(fake_scmi_level[1] == 16 && fake_scmi_level[1] < gov[1].hint_row,
	    "unparked Prime light tier (45%%) is 50%% (L16 < hint_row %u), got %u", gov[1].hint_row, fake_scmi_level[1]);
	CHECK(fake_ddr_tier == 1u, "touch_moving with total_busy=65 (<120) stays DDR tier 1, got %u", fake_ddr_tier);

	/* 9. Prime >=65% during touch_moving: targets sustained-capped hint_row (<= L26); touch_moving && total_busy >= 120 hits DDR tier 2 */
	busy[0] = 55;
	busy[2] = 65;
	hakios_cpufreq_hint();
	gov_look(busy);
	CHECK(fake_scmi_level[1] == gov[1].hint_row && fake_scmi_level[1] <= 26,
	    "Prime at 65%% during touch hint capped at sustained hint_row %u (got %u)",
	    gov[1].hint_row, fake_scmi_level[1]);
	CHECK(fake_ddr_tier == 2u, "touch_moving && total_busy >= 120 raises DDR to tier 2 (16383), got %u", fake_ddr_tier);

	/* 10. Aggregate total_busy >= 180 immediately raises DDR to tier 2 even without touch */
	os_atomic_store(&gov_hint_at, 0, relaxed);
	memset(busy, 0, sizeof(busy));
	for (unsigned i = 0; i < DDR_IDLE_LOOKS; i++) {
		gov_look(busy);
	}
	CHECK(fake_ddr_tier == 0u, "DDR settled to tier 0 before aggregate busy test");
	busy[0] = 60; busy[1] = 60; busy[2] = 60; /* total_busy = 180, any_busy = 60 (< 90) */
	gov_look(busy);
	CHECK(fake_ddr_tier == 2u, "aggregate total_busy >= 180 raises DDR immediately to tier 2, got %u",
	    fake_ddr_tier);

	/* 11. bootcpu=6 topology (gov[0] E-cluster 0x3c, gov[1] Prime 0x03): non-UI burst ramps smoothly on both clusters */
	gov[0].cores = 0x3cu;
	gov[1].cores = 0x03u;
	os_atomic_store(&gov_hint_at, 0, relaxed);
	os_atomic_store(&gov_frame_hint_at, 0, relaxed);
	memset(busy, 0, sizeof(busy));
	for (int i = 0; i < 6; i++) {
		gov_look(busy);
	}
	CHECK(fake_scmi_level[0] == 0 && fake_scmi_level[1] == 0, "bootcpu=6 both clusters idle at L0");
	busy[0] = 95;   /* Prime cpu 0 (0x03) */
	busy[2] = 95;   /* E-cluster cpu 2 (0x3c) */
	gov_look(busy);
	CHECK(fake_scmi_level[0] == 4 && fake_scmi_level[1] == 4,
	    "bootcpu=6 1st non-UI busy tick steps both clusters +4: E=%u P=%u", fake_scmi_level[0], fake_scmi_level[1]);
	/* 12. DDR vote failure must not advance cached ddr_tier, so the next tick retries cleanly */
	os_atomic_store(&gov_hint_at, 0, relaxed);
	os_atomic_store(&gov_frame_hint_at, 0, relaxed);
	memset(busy, 0, sizeof(busy));
	for (unsigned i = 0; i < DDR_IDLE_LOOKS; i++) {
		gov_look(busy);
	}
	CHECK(fake_ddr_tier == 0u && ddr_tier == 0u, "DDR settled to tier 0 before retry test");

	/* Fail raise 0 -> 2 once (touch_moving && total_busy >= 120), then confirm next tick retries and succeeds */
	fake_ddr_fail_next = 1;
	unsigned calls_before = fake_ddr_calls;
	busy[0] = 75; busy[1] = 45;
	hakios_cpufreq_hint();
	gov_look(busy);
	CHECK(fake_ddr_calls == calls_before + 1u && fake_ddr_tier == 0u && ddr_tier == 0u,
	    "failed DDR raise leaves cached ddr_tier at 0 (tier=%u cached=%u)", fake_ddr_tier, ddr_tier);
	gov_look(busy);
	CHECK(fake_ddr_calls == calls_before + 2u && fake_ddr_tier == 2u && ddr_tier == 2u,
	    "subsequent tick retried DDR raise to tier 2 (tier=%u cached=%u)", fake_ddr_tier, ddr_tier);

	/* Fail drop 2 -> 0 once after DDR_IDLE_LOOKS idle ticks, then confirm very next idle tick retries */
	os_atomic_store(&gov_hint_at, 0, relaxed);
	memset(busy, 0, sizeof(busy));
	for (unsigned i = 0; i < DDR_IDLE_LOOKS - 1u; i++) {
		gov_look(busy);
	}
	fake_ddr_fail_next = 1;
	calls_before = fake_ddr_calls;
	gov_look(busy);
	CHECK(fake_ddr_calls == calls_before + 1u && fake_ddr_tier == 2u && ddr_tier == 2u,
	    "failed DDR drop leaves cached ddr_tier at 2 (tier=%u cached=%u)", fake_ddr_tier, ddr_tier);
	gov_look(busy);
	CHECK(fake_ddr_calls == calls_before + 2u && fake_ddr_tier == 0u && ddr_tier == 0u,
	    "very next idle tick retried DDR drop to tier 0 (tier=%u cached=%u)", fake_ddr_tier, ddr_tier);

	/* 13. Screen-off DDR_TIER_SLEEP (tier 3): drops from tier 0 -> tier 3 after DDR_IDLE_LOOKS when dark,
	 *     and restores immediately to tier 0 (or higher) on screen wake! */
	fake_backlight_off = true;
	for (unsigned i = 0; i < DDR_IDLE_LOOKS - 1u; i++) {
		gov_look(busy);
	}
	CHECK(fake_ddr_tier == 0u && ddr_tier == 0u,
	    "DDR holds tier 0 during screen-off hysteresis before DDR_TIER_SLEEP (tier=%u)", fake_ddr_tier);
	gov_look(busy);
	CHECK(fake_ddr_tier == 3u && ddr_tier == 3u && fake_ddr_sleep_calls >= 1u,
	    "screen-off quiet CPU transitions DDR to DDR_TIER_SLEEP (tier=%u cached=%u sleep_calls=%u)",
	    fake_ddr_tier, ddr_tier, fake_ddr_sleep_calls);

	/* Screen wake: immediate restore from DDR_TIER_SLEEP -> DDR_TIER_IDLE (rank 1 > rank 0) on first look */
	fake_backlight_off = false;
	hakios_cpufreq_backlight_changed(false);
	gov_look(busy);
	CHECK(fake_ddr_tier == 0u && ddr_tier == 0u,
	    "screen-on immediately restores DDR from SLEEP to IDLE (tier=%u cached=%u)", fake_ddr_tier, ddr_tier);
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "every_group", every_group }, { "one_core", one_core }, { "some_cores", some_cores }, { "another_soc", another_soc },
		{ "not_in_charge", not_in_charge }, { "core_counts_said", core_counts_said }, { "odd_tables", odd_tables }, { "off_by_default", off_by_default }, { "not_listed", not_listed },
		{ "unknown_board", unknown_board }, { "governor_starts", governor_starts }, { "governor_row_past_the_table", governor_row_past_the_table },
		{ "governor_goes_down_slowly", governor_goes_down_slowly }, { "governor_goes_up_at_once", governor_goes_up_at_once },
		{ "governor_quiesced", governor_quiesced }, { "governor_leaves_a_shared_group", governor_leaves_a_shared_group },
		{ "governor_not_with_thermal", governor_not_with_thermal }, { "scmi_governor_scales_and_caps", scmi_governor_scales_and_caps },
		{ "scmi_prime_hint_and_ddr_scaling", scmi_prime_hint_and_ddr_scaling },
		{ "small_cores_parked", small_cores_parked },
		{ "small_cores_kept_parked", small_cores_kept_parked }, { "small_cores_not_parked", small_cores_not_parked },
		{ "nothing_to_park", nothing_to_park },
		{ "prime_idle_parking_bootcpu2", prime_idle_parking_bootcpu2 },
		{ "prime_idle_parking_bootcpu6_safe", prime_idle_parking_bootcpu6_safe },
		{ "prime_idle_parking_quiesce", prime_idle_parking_quiesce },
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
			fprintf(stderr, "%-20s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
