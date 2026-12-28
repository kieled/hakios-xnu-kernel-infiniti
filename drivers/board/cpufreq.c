/*
 * The clock speed of the processor cores the kernel runs on: the feature "cpufreq-epss", on every Snapdragon since
 * the SDM845.
 *
 *   cpufreq=1      every group of cores that has a core of ours is asked for the top row of its table
 *
 * The boot loader leaves each group of cores at a modest frequency and expects the operating
 * system to ask for more. That is one register write: the hardware (EPSS on the SM8350 and every
 * chip after it, the OSM's firmware on the SDM845 to the SM8250) has a table of frequencies per
 * group and switches the clock source and the supply voltage by itself when told which row is
 * wanted. There is no reason for us ever to want less than the
 * top row, for every group that has a core of ours in it (one core, unless boot-arg cpus=N
 * says more).
 *
 * Register layouts: board/cpufreq_hw.h (Linux drivers/cpufreq/qcom-cpufreq-hw.c, both of its variants). A group
 * whose hardware is not in charge of its clock (the block's enable bit clear) is left alone, as Linux leaves it.
 */
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>  /* xnu-12377: the KMA flags and kmem_alloc moved to the internal header */

#include "kernel.h"
#include "board.h"
#include "cpufreq_hw.h"
#include "thermal_core.h"
#include "kconfig.h"
#include "log.h"
#include "mmio.h"
#include "time.h"

extern void hakios_tl(const char *format, ...) __printflike(1, 2);   /* the kernel's log beside the console (input.c) */
extern int hakios_scmi_perf_gov_domain(unsigned domain, uint32_t *min_level, uint32_t *found, uint32_t *top,
    uint32_t *sustained_khz);
extern int hakios_scmi_perf_gov_set(unsigned domain, uint32_t level);
extern uint32_t hakios_thermal_step(uint32_t *of);

#if !defined(FAKEKERNEL_H)
/* Weak fallbacks for non-DDR / non-PSCI / non-tb24 configs; overridden by strong definitions when linked */
bool hakios_ddr_set_active(bool active);
__attribute__((weak)) bool
hakios_ddr_set_active(bool active __unused)
{
	return false;
}

bool hakios_ddr_set_tier(uint8_t tier);
__attribute__((weak)) bool
hakios_ddr_set_tier(uint8_t tier)
{
	return hakios_ddr_set_active(tier != 0u);
}

uint64_t hakios_tb_emulated_total(void);
__attribute__((weak)) uint64_t
hakios_tb_emulated_total(void)
{
	return 0;
}

uint64_t psci_smp_deep_idle_total(void);
__attribute__((weak)) uint64_t
psci_smp_deep_idle_total(void)
{
	return 0;
}

int64_t psci_smp_deep_idle_status(void);
__attribute__((weak)) int64_t
psci_smp_deep_idle_status(void)
{
	return 0;
}

uint64_t psci_smp_cluster_idle_total(void);
__attribute__((weak)) uint64_t
psci_smp_cluster_idle_total(void)
{
	return 0;
}

int64_t psci_smp_cluster_idle_status(void);
__attribute__((weak)) int64_t
psci_smp_cluster_idle_status(void)
{
	return 0;
}
#else
extern bool hakios_ddr_set_active(bool active);
extern bool hakios_ddr_set_tier(uint8_t tier);
extern uint64_t hakios_tb_emulated_total(void);
extern uint64_t psci_smp_deep_idle_total(void);
extern int64_t psci_smp_deep_idle_status(void);
extern uint64_t psci_smp_cluster_idle_total(void);
extern int64_t psci_smp_cluster_idle_status(void);
#endif

/* (the loader's log as well: this runs early, and the kernel's own log of a run keeps only its end) */
#define tell hakios_say

/*
 * Where the block is, which layout it has and which cores each of its groups ("domains") has is the board's
 * data (board/board.h; soc.dtsi, cpufreq { }): on the two phones this was written for, three EPSS groups of
 * 0x1000 at 0x18591000 -- four small cores, three big, one biggest.
 */
#define CPUFREQ_GROUPS          HAKIOS_CPU_GROUPS

static const struct cpufreq_hw_layout *layout = &cpufreq_hw_layouts[HAKIOS_CPUFREQ_EPSS];  /* (the board's, at the start) */

/* a group's block mapped, or 0 when the hardware is not in charge of the group's clock (Linux refuses such a group too) */
static vm_offset_t
domain_map(uint32_t domain)
{
	const struct hakios_board *board = hakios_board();
	vm_offset_t base = ml_io_map(cpufreq_hw_domain(board, domain), cpufreq_hw_map_size(board));

	return (rd(base + layout->enable) & 1) ? base : 0;
}

/*
 * the top row of a group's table (it ends by repeating its last row), and its frequency; and, for the log, each row's core
 * count as one digit (CPUFREQ_HW_CORE_COUNT: rows of count 1 are the ones Linux keeps out as turbo), "4441" for four rows
 */
static uint32_t
table_top(vm_offset_t base, uint32_t *top_khz, char counts[CPUFREQ_HW_ROWS + 1])
{
	uint32_t top = 0;

	*top_khz = 0;
	counts[0] = 0;
	for (uint32_t row = 0; row < CPUFREQ_HW_ROWS; row++) {
		uint32_t entry = rd(base + cpufreq_hw_row(layout, row));
		uint32_t khz = cpufreq_hw_khz(entry);

		if (row > 0 && khz <= *top_khz) {
			break;
		}
		top = row;
		*top_khz = khz;
		counts[row] = (char)('0' + CPUFREQ_HW_CORE_COUNT(entry));
		counts[row + 1] = 0;
	}
	return top;
}

/* How fast a simple loop runs, in thousands of iterations per millisecond. */
static uint32_t
loop_speed(void)
{
	volatile uint64_t sink = 0;
	uint64_t start = mach_absolute_time(), nanos;

	for (uint32_t i = 0; i < 2000000; i++) {
		sink += i;
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - start, &nanos);
	return nanos ? (uint32_t)(2000000ULL * 1000 / nanos) : 0;
}

/*
 * The group of the core with that number in its MPIDR (the device tree's "reg": the number is the second
 * field), by the board's data; -1 for a core the board's groups do not reach.
 */
static int
domain_of(uint32_t phys_id)
{
	return hakios_board_cpu_group_of((phys_id >> 8) & 0xff);
}

static void
raise_domain(uint32_t domain, uint32_t cores)
{
	uint32_t top = 0, top_khz = 0, was;
	char counts[CPUFREQ_HW_ROWS + 1];
	bool turbo = false;
	vm_offset_t base;

	base = domain_map(domain);
	if (base == 0) {
		tell("cpufreq: group %u (%u of our cores): the hardware is not in charge of its clock: left alone\n", domain, cores);
		return;
	}
	top = table_top(base, &top_khz, counts);
	was = rd(base + layout->perf_state);
	wr(base + layout->perf_state, top);
	sleep_ms(20);
	tell("cpufreq: group %u (%u of our cores): row %u -> %u of the frequency table, %u MHz\n", domain, cores, was, top,
	    top_khz / 1000);
	/* (only looked at: whether the top rows are ones Linux would leave out, which a phone's log is to tell) */
	for (unsigned i = 0; counts[i] != 0; i++) {
		turbo |= counts[i] == '0' + CPUFREQ_HW_TURBO;
	}
	tell("cpufreq: group %u: the rows' core counts %s%s\n", domain, counts, turbo ? " (1: a row Linux leaves out as turbo)" : "");
}

/*
 * The L3 cache's clock, for a look (boot-arg l3=1: raised to its top row; l3_probe=1: its table, the block's words that
 * are not 0, and a load chasing through 2 MB -- past L2, inside L3 -- before and after). Its EPSS block, the device
 * tree's epss_l3_cpu ("qcom,lahaina-epss-l3-cpu", reg 0x18590000 0x4000), sits just before the cores' groups and has
 * their layout: the table at +0x100 (300-1516 MHz here), the row wanted at +0x320 (upstream Linux's sc7280/sm8250
 * epss-l3), which the boot loader leaves at row 0. Raising it changed nothing measured: the chase 7.28 ns against 7.21
 * after, SpringBoard's turn after a tap on an icon 188-193 ms against 190-230 (logs/182753-run.log in hakios-sm7325;
 * a first look, 8.11 against 6.83, did not come again). So it is left where the boot loader put it.
 */
#define L3_EPSS                 0x18590000
#define L3_CHASE_BYTES          (2u << 20)
#define L3_CHASE_STEPS          (1u << 20)

static uint64_t
l3_chase_ns(vm_offset_t buffer)
{
	uint64_t began, t = 0;
	volatile uint64_t *at = (volatile uint64_t *)buffer;

	for (uint32_t i = 0; i < L3_CHASE_STEPS / 8; i++) {
		at = (volatile uint64_t *)(uintptr_t)*at;       /* (warm) */
	}
	began = mach_absolute_time();
	for (uint32_t i = 0; i < L3_CHASE_STEPS; i++) {
		at = (volatile uint64_t *)(uintptr_t)*at;
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - began, &t);
	(void)at;
	return t * 100 / L3_CHASE_STEPS;        /* hundredths of a ns a load */
}

static void
l3_raise(void)
{
	const struct cpufreq_hw_layout *l3 = &cpufreq_hw_layouts[HAKIOS_CPUFREQ_EPSS];  /* (EPSS's, on either kind of chip) */
	uint32_t enabled = 0, probe = 0, top = 0, top_khz = 0, was, lines = L3_CHASE_BYTES / 64, seed = 12345;
	vm_offset_t base, buffer = 0;
	char line[600];
	int used = 0;

	PE_parse_boot_argn("l3", &enabled, sizeof(enabled));
	PE_parse_boot_argn("l3_probe", &probe, sizeof(probe));
	if (enabled == 0 && probe == 0) {
		return;
	}
	if (hakios_board()->cpufreq.epss != L3_EPSS + 0x1000) {
		tell("l3: not this SoC's layout (the cores' EPSS at %#x): left alone\n", hakios_board()->cpufreq.epss);
		return;
	}
	base = ml_io_map(L3_EPSS, 0x1000);
	for (uint32_t row = 0; row < CPUFREQ_HW_ROWS; row++) {
		uint32_t khz = cpufreq_hw_khz(*(volatile uint32_t *)(base + cpufreq_hw_row(l3, row)));

		if (row > 0 && khz <= top_khz) {
			break;
		}
		top = row;
		top_khz = khz;
		used += snprintf(line + used, sizeof(line) - (size_t)used, " %u:%u", row, khz / 1000);
	}
	if (probe) {
		tell("l3: frequency table (row:MHz)%s\n", line);
		used = 0;
		for (uint32_t off = 0; off < 0x400 && used < (int)sizeof(line) - 24; off += 4) {
			uint32_t w;

			if (off >= 0x100 && off < 0x300) {
				continue;
			}
			w = *(volatile uint32_t *)(base + off);
			if (w != 0) {
				used += snprintf(line + used, sizeof(line) - (size_t)used, " %x=%x", off, w);
			}
		}
		tell("l3: words not 0:%s\n", line);
		if (kmem_alloc(kernel_map, &buffer, L3_CHASE_BYTES, KMA_KOBJECT | KMA_DATA, VM_KERN_MEMORY_DIAG) == KERN_SUCCESS) {
			/* a random cycle through every 64-byte line: each load waits for the one before */
			static uint32_t perm[L3_CHASE_BYTES / 64];

			for (uint32_t i = 0; i < lines; i++) perm[i] = i;
			for (uint32_t i = lines - 1; i > 0; i--) {
				uint32_t j, t;

				seed = seed * 1103515245u + 12345u;
				j = (seed >> 8) % (i + 1);
				t = perm[i]; perm[i] = perm[j]; perm[j] = t;
			}
			for (uint32_t i = 0; i < lines; i++) {
				*(uint64_t *)(buffer + 64ull * perm[i]) = buffer + 64ull * perm[(i + 1) % lines];
			}
			tell("l3: a load through 2 MB: %llu/100 ns\n", l3_chase_ns(buffer));
		}
	}
	was = *(volatile uint32_t *)(base + l3->perf_state);
	if (enabled != 0) {
		*(volatile uint32_t *)(base + l3->perf_state) = top;
		delay_for_interval(20, NSEC_PER_MSEC);
		tell("l3: row %u -> %u of its frequency table, %u MHz\n", was, top, top_khz / 1000);
	}
	if (buffer != 0) {
		if (enabled != 0) {
			tell("l3: a load through 2 MB now: %llu/100 ns\n", l3_chase_ns(buffer));
		}
		kmem_free(kernel_map, buffer, L3_CHASE_BYTES);
	}
}

/*
 * The system cache (LLCC: between the cores' L3 and the memory, shared with the GPU and the rest; Linux
 * drivers/soc/qcom/llcc-qcom.c with sc7280's table, the device tree's "qcom,sc7280-llcc" at 0x9200000, 0x9280000
 * and the broadcast block at 0x9600000). Nothing here programmed it: whether the processors' slice is in use is
 * whatever the boot loader left. Boot-arg llcc=1: a look (the block's version, its banks, each slice's attributes
 * and state); llcc=2: the processors' slice (1) and the one of the SMMU's table walks (13) programmed as Linux does
 * and activated, the GPU's two (11, 12) programmed only (activating those is the GPU's own business), and a load
 * chasing through 1-6 MB before and after. The slices activated here are taken back on the way to the loader.
 * What it found here (logs/194716-run.log in hakios-sm7325): version 2.0, two banks, no slice programmed or active.
 * With the processors' slice on, the kernel's chase through 3 MB took 20.7 ns a load against 25.8 (1-2 MB and 4-6 MB
 * the same), but nothing else measured moved: SpringBoard's turn after a tap on an icon 180-190 ms against 196-197,
 * the gap before the opening animation 225-233 ms against 192-242. So it is left off, as the L3's clock is.
 */
#define LLCC_BANK0              0x09200000
#define LLCC_BCAST              0x09600000
#define LLCC_SIZE               0x58000
#define LLCC_HW_INFO            0x30000         /* (broadcast) the version: 0xMMmmpp00 */
#define LLCC_STATUS0            0x3000c         /* (a bank) [31:28] the number of banks */
#define LLCC_ACT_CTRL(n)        ((n) * 0x1000)  /* [0] trigger, [2:1] opcode: 1 activate, 2 deactivate */
#define LLCC_ACT_STATUS(n)      (4 + (n) * 0x1000)      /* [0] active, [1] inactive */
#define LLCC_ATTR0(n)           (0x21000 + 8 * (n))     /* [15:0] reserved ways, [31:16] bonus ways */
#define LLCC_ATTR1(n)           (0x21004 + 8 * (n))     /* [1:0] mode, [2] probe target, [3] fixed, [6:4] priority, [31:16] lines a bank */
#define LLCC_DIS_CAP_ALLOC      0x21f00
#define LLCC_PCB_ACT            0x21f04         /* a bit a slice: kept through a power collapse */
#define LLCC_WRSC_EN            0x21f20
#define LLCC_WRSC_CACHEABLE_EN  0x21f2c
#define LLCC_CHASE_MAX          (6u << 20)

static const struct llcc_slice {
	uint8_t id, priority, fixed, retain, activate;
	uint16_t kb;
} llcc_slices[] = {
	{ 1, 1, 0, 1, 1, 768 },         /* CPUSS: the processors */
	{ 11, 1, 1, 1, 0, 256 },        /* GPUHTW: the GPU's SMMU table walks */
	{ 12, 1, 0, 1, 0, 512 },        /* GPU */
	{ 13, 1, 1, 0, 1, 256 },        /* MMUHWT: the system SMMU's table walks */
};
static vm_offset_t llcc_bcast;
static bool llcc_activated;

static void
llcc_chain(vm_offset_t buffer, uint32_t *perm, uint32_t bytes)
{
	uint32_t lines = bytes / 64, seed = 12345;

	for (uint32_t i = 0; i < lines; i++) perm[i] = i;
	for (uint32_t i = lines - 1; i > 0; i--) {
		uint32_t j, t;

		seed = seed * 1103515245u + 12345u;
		j = (seed >> 8) % (i + 1);
		t = perm[i]; perm[i] = perm[j]; perm[j] = t;
	}
	for (uint32_t i = 0; i < lines; i++) {
		*(uint64_t *)(buffer + 64ull * perm[i]) = buffer + 64ull * perm[(i + 1) % lines];
	}
}

static void
llcc_chase_all(vm_offset_t buffer, uint32_t *perm, const char *when)
{
	static const uint32_t sizes[] = { 1u << 20, 2u << 20, 3u << 20, 4u << 20, 6u << 20 };
	char line[200];
	int used = 0;

	for (unsigned i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
		llcc_chain(buffer, perm, sizes[i]);
		used += snprintf(line + used, sizeof(line) - (size_t)used, " %u KB %llu/100 ns,", sizes[i] >> 10,
		    l3_chase_ns(buffer));
	}
	tell("llcc: a load chasing through%s %s\n", line, when);
}

static bool
llcc_act(uint32_t id, bool activate)
{
	volatile uint32_t *ctrl = (volatile uint32_t *)(llcc_bcast + LLCC_ACT_CTRL(id));
	volatile uint32_t *status = (volatile uint32_t *)(llcc_bcast + LLCC_ACT_STATUS(id));
	uint32_t opcode = activate ? 1u << 1 : 2u << 1, waiting_for = activate ? 2u : 1u;

	*ctrl = opcode | 1;             /* the trigger up, then down (Linux: llcc_update_act_ctrl()) */
	*ctrl = opcode;
	for (int i = 0; i < 2000; i++) {        /* (reads only, no delay: this runs with interrupts off as well) */
		if ((*status & waiting_for) == 0) {
			return true;
		}
	}
	return false;
}

static void
llcc_setup(void)
{
	uint32_t mode = 0, version, banks;
	vm_offset_t bank0, buffer = 0;
	uint32_t *perm = NULL;

	PE_parse_boot_argn("llcc", &mode, sizeof(mode));
	if (mode == 0) {
		return;
	}
	/* (an SM8250's OSM is where an SM7325's EPSS is, and its slices are not these) */
	if (hakios_board()->cpufreq.epss != L3_EPSS + 0x1000 || hakios_board()->cpufreq.block != HAKIOS_CPUFREQ_EPSS) {
		tell("llcc: not this SoC (the cores' %s at %#x): left alone\n", layout->name, hakios_board()->cpufreq.epss);
		return;
	}
	llcc_bcast = ml_io_map(LLCC_BCAST, LLCC_SIZE);
	bank0 = ml_io_map(LLCC_BANK0, LLCC_SIZE);
	version = *(volatile uint32_t *)(llcc_bcast + LLCC_HW_INFO);
	banks = *(volatile uint32_t *)(bank0 + LLCC_STATUS0) >> 28;
	tell("llcc: version %#x, %u banks; kept through power collapse %#x, writes' slices %#x/%#x, no capacity %#x\n",
	    version, banks, *(volatile uint32_t *)(llcc_bcast + LLCC_PCB_ACT), *(volatile uint32_t *)(llcc_bcast + LLCC_WRSC_EN),
	    *(volatile uint32_t *)(llcc_bcast + LLCC_WRSC_CACHEABLE_EN), *(volatile uint32_t *)(llcc_bcast + LLCC_DIS_CAP_ALLOC));
	for (uint32_t id = 0; id < 32; id++) {
		uint32_t a0 = *(volatile uint32_t *)(llcc_bcast + LLCC_ATTR0(id)), a1 = *(volatile uint32_t *)(llcc_bcast + LLCC_ATTR1(id));
		uint32_t st = *(volatile uint32_t *)(llcc_bcast + LLCC_ACT_STATUS(id));

		if (a0 != 0 || a1 != 0 || (st & 1) != 0) {
			tell("llcc: slice %2u: %s, ways %#x+%#x, priority %u%s, %u KB\n", id, st & 1 ? "ACTIVE" : st & 2 ? "inactive" : "state 0",
			    a0 & 0xffff, a0 >> 16, (a1 >> 4) & 7, a1 & 8 ? " fixed" : "", (a1 >> 16) * 64 * (banks ? banks : 1) / 1024);
		}
	}
	if (mode != 2) {
		return;
	}
	if (version >= 0x04010000 || banks == 0 || banks > 4) {
		tell("llcc: not the block this was written for: left alone\n");
		return;
	}
	if (kmem_alloc(kernel_map, &buffer, LLCC_CHASE_MAX, KMA_KOBJECT | KMA_DATA, VM_KERN_MEMORY_DIAG) != KERN_SUCCESS ||
	    kmem_alloc(kernel_map, (vm_offset_t *)&perm, LLCC_CHASE_MAX / 64 * sizeof(uint32_t), KMA_KOBJECT | KMA_DATA,
	    VM_KERN_MEMORY_DIAG) != KERN_SUCCESS) {
		if (buffer != 0) {
			kmem_free(kernel_map, buffer, LLCC_CHASE_MAX);
		}
		buffer = 0;
	}
	if (buffer != 0) {
		llcc_chase_all(buffer, perm, "before");
	}
	for (unsigned i = 0; i < sizeof(llcc_slices) / sizeof(llcc_slices[0]); i++) {
		const struct llcc_slice *s = &llcc_slices[i];
		uint32_t lines = s->kb * 1024u / banks / 64, bit = 1u << s->id;

		*(volatile uint32_t *)(llcc_bcast + LLCC_ATTR1(s->id)) = (uint32_t)s->fixed << 3 | (uint32_t)s->priority << 4 | lines << 16;
		*(volatile uint32_t *)(llcc_bcast + LLCC_ATTR0(s->id)) = 0x3fu << 16;
		*(volatile uint32_t *)(llcc_bcast + LLCC_DIS_CAP_ALLOC) &= ~bit;
		*(volatile uint32_t *)(llcc_bcast + LLCC_PCB_ACT) = (*(volatile uint32_t *)(llcc_bcast + LLCC_PCB_ACT) & ~bit) |
		    (s->retain ? bit : 0);
		if (version >= 0x02000000) {
			*(volatile uint32_t *)(llcc_bcast + LLCC_WRSC_EN) &= ~bit;
		}
		if (version >= 0x02010000) {
			*(volatile uint32_t *)(llcc_bcast + LLCC_WRSC_CACHEABLE_EN) &= ~bit;
		}
		if (s->activate) {
			bool done = llcc_act(s->id, true);

			llcc_activated = llcc_activated || done;
			tell("llcc: slice %u (%u KB) activated: %s, state %#x\n", s->id, s->kb, done ? "yes" : "NO",
			    *(volatile uint32_t *)(llcc_bcast + LLCC_ACT_STATUS(s->id)));
		}
	}
	if (buffer != 0) {
		llcc_chase_all(buffer, perm, "after");
		kmem_free(kernel_map, buffer, LLCC_CHASE_MAX);
		kmem_free(kernel_map, (vm_offset_t)perm, LLCC_CHASE_MAX / 64 * sizeof(uint32_t));
	}
}

/* On the way back to the loader (interrupts off): the slices activated above, deactivated. */
static void
llcc_quiesce(void)
{
	if (!llcc_activated) {
		return;
	}
	llcc_activated = false;
	for (unsigned i = 0; i < sizeof(llcc_slices) / sizeof(llcc_slices[0]); i++) {
		if (llcc_slices[i].activate) {
			(void)llcc_act(llcc_slices[i].id, false);
		}
	}
	tell("llcc: the slices activated at boot deactivated for the loader\n");
}

/*
 * The small cores parked while the big ones have room (boot-arg park_small=0: not). The scheduler of this kernel
 * (Clutch, on a configuration without SMT) treats every core alike, so the window server's and SpringBoard's threads
 * landed on the Cortex-A55s as often as anywhere, some two and a half times slower than on a Cortex-A78 -- the 16.5
 * kernel made each small core the SMT sibling of a big one, which Clutch refuses ("The clutch scheduler does not
 * support CONFIG_SCHED_SMT"). Measured on the phone (rc.jobs.fps, the 0.7 s after each gesture): with the three small
 * cores, 47.8 frames a second on the home screen's pages and 19 gaps of 50 ms or more; with cpus=4, the big ones alone,
 * 51.5 and 6 (logs/110921-run.log, logs/112454-run.log). The small cores are not taken away, though: they are left out
 * of the scheduler's recommended cores (as Apple's performance controller does with cores it wants idle) while the big
 * ones have time to spare, and recommended again as soon as every big core was busy for most of PARK_MS -- a build or
 * a burst of compiles gets all seven, a gesture the four. The scheduler's own failsafe gives every core back to a
 * real-time thread that would otherwise wait.
 */
#define PARK_MS                 8               /* how often the big cores' load is looked at while active */
#define PARK_IDLE_MS            32              /* relaxed cadence when calm at floor and DDR idle (~31 Hz vs 115 Hz) */
#define PARK_DEEP_IDLE_MS       50              /* deep-calm cadence after sustained idle (20 Hz; instant wakeup on hints) */
#define PARK_IDLE_CALM_LOOKS    16              /* consecutive calm 8 ms looks (~128 ms) before relaxing to PARK_IDLE_MS */
#define PARK_DEEP_IDLE_CALM_LOOKS 32            /* consecutive calm looks before relaxing to PARK_DEEP_IDLE_MS */
#define PARK_BUSY               85              /* % busy of the least busy big core: every big core is taken */
#define PARK_CALM               60              /* % busy of the least busy big core under which the small ones go again */
#define PARK_CALM_TIMES         8               /* ... that many looks in a row (64 ms) */
extern void sched_perfcontrol_update_recommended_cores(uint32_t recommended_cores);
extern bool ml_cpu_idle_time(int cpu_id, uint64_t *idle);    /* osfmk/arm64/machine_routines.c (patches/0002) */

static struct {
	uint32_t looks, unparked, parks;        /* since the last line in the log */
} park_stat;
static struct {
	uint32_t parks, unparked, parked_looks; /* adaptive idle Prime parking since last tl: k */
} prime_stat;
static bool park_wanted;
/*
 * Adaptive idle Prime-core parking (boot-arg park_prime_idle=1, default 0; requires park_small=0).
 * When Prime cores are quiet (<15% max busy), aggregate load <120%, and neither touch nor frame hints
 * are active for >= 32 consecutive ticks (~256 ms), votes HAKIOS_PRIME_PARK_IDLE through thermal.c's
 * unified hakios_prime_park_vote() owner (keeping logical CPU 0 always recommended). Unparks
 * immediately on touch input, total_busy >= 140%, or any Perf core >= 85%.
 */
static bool prime_idle_wanted;
static uint32_t cpufreq_quiesced;
static uint32_t prime_idle_parked;

/*
 * The speed of each group of cores by its load (boot-arg cpu_gov=0: every group at its top row all along, as
 * before). With cpufreq=1 every group was raised to its top row and kept there: idle cores too stood at the top
 * row's voltage, and the SoC ran at 81-86 C on rc.jobs.fps (its thermal lines, logs/140658-run.log), where its
 * own limits hardware held the big cores to 2131 of 2400 MHz and the prime to 2208. Now, at every look (PARK_MS),
 * each group the kernel has all of is set to the lowest row of its table that covers what its busiest core did
 * at the speed it had, with GOV_HEADROOM_PCT to spare: up at once, to the top at once from GOV_UP_BUSY, and down
 * only after GOV_DOWN_LOOKS looks wanted it, to the most any of them wanted. A group with a core the kernel has
 * not got -- the small one, whose core 0 is the loader's, serving the flash while the kernel runs -- stays at
 * its top row. Not with thermal=2, which holds the rows back itself. At the run's end every group is put back
 * at its top row (hakios_ddr_quiesce, on every way back).
 */
#define GOV_HEADROOM_PCT        125
#define GOV_UP_BUSY             90
#define GOV_DOWN_LOOKS          4
#define GOV_ROWS                40
/*
 * And while the interface moves -- a finger on the screen, or a frame shown (hakios_cpufreq_hint(): the touch driver's
 * samples, the display's swaps) in the last GOV_HINT_MS -- no governed group below GOV_HINT_PCT of its top speed. By
 * load alone a frame's work came in bursts of a few milliseconds every 8.3, half the look busy or less, and the governor
 * held the big cores at 691-806 MHz between gestures and well into each: on the home screen's pages a frame in six
 * came 26 ms or more after the one before, the cores' rows at the bottom in the thermal lines of those seconds
 * (tour warm2, 25.11). Up at the next look (PARK_MS) after the hint, down as before once the hints stop.
 */
#define GOV_HINT_MS             200
#define GOV_FRAME_HINT_MS       64
/*
 * The top speed itself: the Control Center opened and closed for 120 s, the floor changed every 10 s in the same boot
 * (sysctl, tour govab, 27.11): at 100 % 62.1 frames a second and 11 seconds of 41 under 55; at 80 % 59.9 and 19 of 52 --
 * SpringBoard's main thread works the whole of each frame of the opening (19-20 ms of every 20) and goes as fast as its
 * core. The panel's thermal limits (LMh) still have the last word on a hot phone.
 */
#define GOV_HINT_PCT            100
/* (boot-arg gov_hint_pct=N and sysctl kern.hakios.gov_hint_pct: another floor while the interface moves, 0 to 100 -- for
 * an A/B in one boot, the governor taking a change at its next look) */
static uint32_t gov_hint_pct = GOV_HINT_PCT;
SYSCTL_DECL(_kern_hakios);
SYSCTL_UINT(_kern_hakios, OID_AUTO, gov_hint_pct, CTLFLAG_RW | CTLFLAG_LOCKED, &gov_hint_pct, 0,
    "the governed groups' floor while the interface moves, in % of their top speed");
static uint64_t gov_hint_at;            /* mach_absolute_time() of the last touch hint */
static uint64_t gov_hint_span;          /* GOV_HINT_MS in absolute time */
static uint64_t gov_frame_hint_at;      /* mach_absolute_time() of the last high-rate frame hint */
static uint64_t gov_frame_hint_span;    /* GOV_FRAME_HINT_MS in absolute time */

static uint32_t
hakios_hint_age_ms(const uint64_t *slot)
{
	const uint64_t at = os_atomic_load(slot, relaxed);
	const uint64_t now = mach_absolute_time();
	uint64_t ns = 0;

	if (at == 0 || now < at) {
		return 0xffffffffu;
	}
	absolutetime_to_nanoseconds(now - at, &ns);
	ns /= NSEC_PER_MSEC;
	return ns > 0xffffffffULL ? 0xffffffffu : (uint32_t)ns;
}

static int
sysctl_touch_age_ms SYSCTL_HANDLER_ARGS
{
	(void)oidp, (void)arg1, (void)arg2;
	uint32_t ms = hakios_hint_age_ms(&gov_hint_at);

	return SYSCTL_OUT(req, &ms, sizeof(ms));
}

static int
sysctl_frame_age_ms SYSCTL_HANDLER_ARGS
{
	(void)oidp, (void)arg1, (void)arg2;
	uint32_t ms = hakios_hint_age_ms(&gov_frame_hint_at);

	return SYSCTL_OUT(req, &ms, sizeof(ms));
}

uint64_t hakios_cpufreq_activity_ages(void);
uint64_t
hakios_cpufreq_activity_ages(void)
{
	uint32_t touch_ms = hakios_hint_age_ms(&gov_hint_at);
	uint32_t frame_ms = hakios_hint_age_ms(&gov_frame_hint_at);

	return ((uint64_t)touch_ms << 32) | (uint64_t)frame_ms;
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, touch_age_ms, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_touch_age_ms, "IU", "milliseconds since last touch input hint (UINT32_MAX if none)");
SYSCTL_PROC(_kern_hakios, OID_AUTO, frame_age_ms, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
    sysctl_frame_age_ms, "IU", "milliseconds since last high-rate frame swap hint (UINT32_MAX if none)");

bool hakios_gpu_heavy_active(void);
#if !defined(FAKEKERNEL_H)
__attribute__((weak)) bool
hakios_gpu_heavy_active(void)
{
	return false;
}
#endif
static uint32_t gov_hinted;             /* looks under a hint since the last line in the log */
static struct gov_group {
	vm_offset_t base;               /* 0: not EPSS-governed */
	bool scmi;                      /* governed via SCMI performance domain instead of EPSS */
	bool scmi_thermal_on;           /* cooperate with thermal=2 ceiling via hakios_thermal_step() */
	bool scmi_unknown;              /* last SCMI set failed/timed out: force rewrite even if row == g->row */
	uint32_t scmi_min;              /* lowest SCMI level (idle floor) */
	uint32_t scmi_found;            /* boot SCMI level (thermal=2 floor) */
	uint32_t rows, khz[GOV_ROWS], top, row, down_looks, down_most, up_looks;
	uint32_t cores;                 /* the kernel's cores in it, by cpu number */
	uint32_t hint_row;              /* the lowest row while the interface moves (gov_hint_pct) */
	uint32_t hint_pct;              /* ...for that floor */
	uint64_t looks_at[GOV_ROWS];    /* (for the log: how many looks at each row) */
} gov[CPUFREQ_GROUPS];
static bool gov_on;
static uint32_t gov_scmi_mask;

/* Dynamic 4-tier DDR bandwidth scaling hysteresis: ~64 ms idle (8 * 8 ms) with leaky decay */
#define DDR_TIER_IDLE           0u
#define DDR_TIER_MID            1u
#define DDR_TIER_HIGH           2u
#define DDR_TIER_SLEEP          3u      /* screen-off quiet floor (ddr_sleep=512); ranks below DDR_TIER_IDLE */
#define DDR_IDLE_LOOKS          8u

static inline uint32_t
ddr_tier_rank(uint8_t tier)
{
	if (tier == DDR_TIER_SLEEP) {
		return 0u;
	}
	return (uint32_t)tier + 1u;
}
#define DDR_HIGH_TOTAL_BUSY     180u    /* >= 1.8 cores aggregate -> tier 2 (16383) */
#define DDR_HIGH_TOUCH_BUSY     120u    /* touch_moving && >= 1.2 cores aggregate -> tier 2 */
#define DDR_HIGH_FLING_BUSY     110u    /* frame_moving && (>= 1.1 cores || heavy GPU) -> hold tier 2 during inertial flings */
#define DDR_HIGH_SINGLE_BUSY    90u     /* >= 90% single core for >= 3 consecutive ticks -> tier 2 */
#define DDR_HIGH_SINGLE_TICKS   3u
#define DDR_MID_TOTAL_BUSY      60u     /* >= 0.6 cores aggregate -> tier 1 (8192) */
#define DDR_MID_TOUCH_BUSY      35u     /* touch_moving && >= 0.35 cores -> tier 1 */
#define DDR_MID_FRAME_BUSY      45u     /* frame_moving && >= 0.45 cores -> tier 1 */
static uint8_t ddr_tier = DDR_TIER_HIGH;
static uint32_t ddr_idle_looks;
static uint32_t ddr_active_streak;
static uint32_t ddr_high_busy_streak;
static uint32_t ddr_to_active, ddr_to_idle, ddr_lo_looks;

bool
hakios_cpufreq_scmi_gov_domain(unsigned domain)
{
	return domain < CPUFREQ_GROUPS && (gov_scmi_mask & (1u << domain)) != 0;
}

/* the lowest row of G at gov_hint_pct of its top speed or more (SCMI Prime d>0 capped <= sustained ~80%) */
static void
gov_hint_row(uint32_t d, struct gov_group *g)
{
	const uint32_t raw_pct = MIN(gov_hint_pct, 100u);
	const uint32_t pct = (g->scmi && d > 0) ? MIN(raw_pct, 80u) : raw_pct;
	const uint32_t start = g->scmi ? g->scmi_min : 0u;

	for (g->hint_row = start; g->hint_row < g->top && g->khz[g->hint_row] < g->khz[g->top] / 100 * pct; g->hint_row++) {
	}
	g->hint_pct = raw_pct;
}

static void
gov_set(uint32_t d, struct gov_group *g, uint32_t row)
{
	if (row != g->row || (g->scmi && g->scmi_unknown)) {
		if (g->scmi) {
			if (hakios_scmi_perf_gov_set(d, row) == 0) {
				g->row = row;
				g->scmi_unknown = false;
			} else {
				/* Hardware may still have applied a timed-out vote: force retry on next look. */
				g->scmi_unknown = true;
			}
		} else {
			wr(g->base + layout->perf_state, row);
			g->row = row;
		}
	}
}

/* the groups the kernel has every core of: their tables, and the governor on (cpufreq=1 has raised them) */
static void
gov_start(void)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	const struct hakios_board *board = hakios_board();
	uint32_t on = 1, thermal = 1, had[CPUFREQ_GROUPS] = { 0 };

	PE_parse_boot_argn("cpu_gov", &on, sizeof(on));
	PE_parse_boot_argn("thermal", &thermal, sizeof(thermal));
	if (!on || thermal >= 2) {
		printf("cpufreq: every group at its top row (%s)\n", !on ? "cpu_gov=0" : "thermal=2 holds them back itself");
		return;
	}
	nanoseconds_to_absolutetime(GOV_HINT_MS * NSEC_PER_MSEC, &gov_hint_span);
	nanoseconds_to_absolutetime(GOV_FRAME_HINT_MS * NSEC_PER_MSEC, &gov_frame_hint_span);
	for (unsigned int i = 0; i < topology->num_cpus && i < 32; i++) {
		int d = domain_of(topology->cpus[i].phys_id);

		if (d >= 0) {
			gov[d].cores |= 1u << i;
			had[d]++;
		}
	}
	for (uint32_t d = 0; d < CPUFREQ_GROUPS; d++) {
		struct gov_group *g = &gov[d];
		uint32_t top_khz = 0;

		if (had[d] == 0 || had[d] != board->cpufreq.domain_cores[d]) {
			continue;               /* (none of ours, or a core of the loader's in it) */
		}
		g->base = domain_map(d);
		if (g->base == 0) {
			continue;               /* (not the hardware's: raise_domain() has said so) */
		}
		for (uint32_t row = 0; row < GOV_ROWS && row < CPUFREQ_HW_ROWS; row++) {
			uint32_t khz = cpufreq_hw_khz(rd(g->base + cpufreq_hw_row(layout, row)));

			if (row > 0 && khz <= top_khz) {
				break;
			}
			g->khz[row] = top_khz = khz;
			g->rows = row + 1;
		}
		g->top = g->rows - 1;
		PE_parse_boot_argn("gov_hint_pct", &gov_hint_pct, sizeof(gov_hint_pct));
		gov_hint_row(d, g);
		/* (an index into khz[] and looks_at[]: never past the table, whatever the register reads; Linux bounds it too) */
		g->row = MIN(rd(g->base + layout->perf_state), g->top);
		gov_on = true;
		printf("cpufreq: group %u (cores %#x) by its load: %u rows, %u to %u MHz; %u MHz at least while the interface moves\n", d,
		    g->cores, g->rows, g->khz[0] / 1000, g->khz[g->top] / 1000, g->khz[g->hint_row] / 1000);
	}
}

/*
 * Dynamic load governor for SCMI-controlled SoCs (without EPSS, e.g. SM8850 with scmi_perf=2): scales each
 * responsive SCMI cluster from its firmware min level (idle) up to its top level (active / UI hint), cooperating
 * with thermal=2 by clamping its ceiling to th_row(top, found, hakios_thermal_step()). Disabled by cpu_gov=0.
 */
static void
gov_start_scmi(void)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	uint32_t on = 1, thermal = 1;

	PE_parse_boot_argn("cpu_gov", &on, sizeof(on));
	PE_parse_boot_argn("thermal", &thermal, sizeof(thermal));
	if (!on) {
		tell("cpufreq: SCMI governor disabled (cpu_gov=0)\n");
		return;
	}
	nanoseconds_to_absolutetime(GOV_HINT_MS * NSEC_PER_MSEC, &gov_hint_span);
	nanoseconds_to_absolutetime(GOV_FRAME_HINT_MS * NSEC_PER_MSEC, &gov_frame_hint_span);
	PE_parse_boot_argn("gov_hint_pct", &gov_hint_pct, sizeof(gov_hint_pct));
	for (unsigned int i = 0; i < topology->num_cpus && i < 32; i++) {
		uint32_t cluster = (topology->cpus[i].phys_id >> 16) & 0xffu;

		if (cluster < CPUFREQ_GROUPS) {
			gov[cluster].cores |= 1u << i;
		}
	}
	for (uint32_t d = 0; d < CPUFREQ_GROUPS; d++) {
		struct gov_group *g = &gov[d];
		uint32_t min_lvl = 0, found = 0, top = 0, sust_khz = 0;

		if (g->cores == 0) {
			continue;
		}
		if (!hakios_scmi_perf_gov_domain(d, &min_lvl, &found, &top, &sust_khz)) {
			continue;
		}
		if (top <= min_lvl || top >= GOV_ROWS) {
			continue;
		}
		uint32_t max_khz = sust_khz ? sust_khz : 3000000u;
		uint32_t min_khz = max_khz / 6u;

		g->scmi = true;
		g->scmi_thermal_on = (thermal >= 2);
		g->scmi_min = min_lvl;
		g->scmi_found = found;
		g->rows = top + 1;
		g->top = top;
		for (uint32_t r = 0; r <= top; r++) {
			if (r <= min_lvl) {
				g->khz[r] = min_khz;
			} else {
				g->khz[r] = min_khz + (uint32_t)((uint64_t)(max_khz - min_khz) * (r - min_lvl) / (top - min_lvl));
			}
		}
		gov_hint_row(d, g);
		g->row = top;
		gov_on = true;
		gov_scmi_mask |= 1u << d;
		tell("cpufreq: SCMI domain %u (cores %#x) by its load: levels %u..%u (~%u to %u MHz; hint level %u%s)\n",
		    d, g->cores, min_lvl, top, g->khz[min_lvl] / 1000, g->khz[top] / 1000, g->hint_row,
		    g->scmi_thermal_on ? ", thermal-capped" : "");
	}
}

static int park_wake;
static uint32_t park_sleeping_idle;

/* Active touch input hint (input.c): sets touch_moving for GOV_HINT_MS (200 ms). Any context but an interrupt's; cheap. */
void
hakios_cpufreq_hint(void)
{
	os_atomic_store(&gov_hint_at, mach_absolute_time(), relaxed);
	if (os_atomic_load(&park_sleeping_idle, relaxed) != 0) {
		thread_wakeup((event_t)&park_wake);
	}
}

/* High-rate display swap hint (MiniIOMobileFramebuffer.cpp): sets frame_moving for GOV_FRAME_HINT_MS (64 ms). */
void hakios_cpufreq_frame_hint(uint32_t gap_ms);
void
hakios_cpufreq_frame_hint(uint32_t gap_ms)
{
	if (gap_ms >= 45u) {
		return;
	}
	os_atomic_store(&gov_frame_hint_at, mach_absolute_time(), relaxed);
	if (os_atomic_load(&park_sleeping_idle, relaxed) != 0) {
		thread_wakeup((event_t)&park_wake);
	}
}

/* Wake park_thread immediately on display dark/on transitions so idle Prime and DDR_TIER_SLEEP update cleanly. */
void hakios_cpufreq_backlight_changed(bool off);
void
hakios_cpufreq_backlight_changed(bool off __unused)
{
	thread_wakeup((event_t)&park_wake);
}

/* True if a touch hint arrived within window_ms (used by display swap gating). */
bool hakios_cpufreq_touch_recent(uint32_t window_ms);
bool
hakios_cpufreq_touch_recent(uint32_t window_ms)
{
	const uint64_t hint = os_atomic_load(&gov_hint_at, relaxed);
	const uint64_t now = mach_absolute_time();
	uint64_t span = 0;

	if (hint == 0 || now < hint) {
		return false;
	}
	nanoseconds_to_absolutetime((uint64_t)window_ms * NSEC_PER_MSEC, &span);
	return (now - hint) < span;
}

/* a look: BUSY the share of the last look each core was busy, in percent */
static void
gov_look(const uint32_t *busy)
{
	const uint64_t now = mach_absolute_time();
	const uint64_t touch_hint = os_atomic_load(&gov_hint_at, relaxed);
	const uint64_t frame_hint = os_atomic_load(&gov_frame_hint_at, relaxed);
	const bool touch_moving = touch_hint != 0 && now >= touch_hint && (now - touch_hint) < gov_hint_span;
	const bool frame_moving = frame_hint != 0 && now >= frame_hint && (now - frame_hint) < gov_frame_hint_span;
	const bool moving = touch_moving || frame_moving;
	uint32_t any_busy = 0, total_busy = 0;

	for (unsigned int i = 0; i < 32; i++) {
		total_busy += busy[i];
		any_busy = MAX(any_busy, busy[i]);
	}
	gov_hinted += moving;
	for (uint32_t d = 0; d < CPUFREQ_GROUPS; d++) {
		struct gov_group *g = &gov[d];
		uint32_t most = 0, want, need, floor_lvl, cap;

		if (g->base == 0 && !g->scmi) {
			continue;
		}
		floor_lvl = g->scmi ? g->scmi_min : 0u;
		cap = g->top;
		if (g->scmi && g->scmi_thermal_on) {
			uint32_t th_floor = g->scmi_found < g->top ? g->scmi_found : g->scmi_min;

			cap = th_row(g->top, th_floor, hakios_thermal_step(NULL));
		}
		for (unsigned int i = 0; i < 32; i++) {
			if ((g->cores >> i) & 1) {
				most = MAX(most, busy[i]);
			}
		}
		/* what the busiest core did, at the speed it had, with room to spare */
		need = (uint32_t)((uint64_t)g->khz[g->row] * most * GOV_HEADROOM_PCT / 10000);
		for (want = floor_lvl; want < cap && g->khz[want] < need; want++) {
		}
		/*
		 * High-load (>= GOV_UP_BUSY) ramp:
		 *   - SCMI without UI movement (moving == 0): ramp smoothly in bounded steps (at most +4 rows
		 *     or halfway toward cap per 8 ms tick) and require 4 consecutive busy ticks (~32 ms)
		 *     before hitting full cap, so brief non-UI bursts don't snap L0 -> L27 (3628 MHz) and
		 *     spike SoC temperature before the 1 Hz thermal limiter reacts.
		 *   - UI movement (moving != 0) or EPSS: responsive ramp — 1st tick from floor_lvl steps
		 *     halfway up, 2nd consecutive tick (or any tick above floor_lvl) jumps to cap.
		 */
		if (most >= GOV_UP_BUSY) {
			if (g->up_looks < 4u) {
				g->up_looks++;
			}
			if (g->scmi && !moving && g->up_looks < 4u) {
				if (g->row < cap) {
					uint32_t step = MIN(4u, (cap - g->row + 1u) / 2u);
					uint32_t target = g->row + (step ? step : 1u);

					want = MIN(target, cap);
				} else {
					want = cap;
				}
			} else if (g->row <= floor_lvl && g->up_looks < 2u) {
				uint32_t mid = floor_lvl + (cap - floor_lvl + 1) / 2;

				if (want < mid) {
					want = mid;
				}
			} else {
				want = cap;
			}
		} else {
			g->up_looks = 0;
		}
		if (g->hint_pct != MIN(gov_hint_pct, 100u)) {
			gov_hint_row(d, g);
		}
		if (moving) {
			uint32_t light = floor_lvl + (g->top - floor_lvl) * 50u / 100u;

			if (light > g->hint_row) {
				light = g->hint_row;
			}
			if (g->scmi && d > 0) {
				/*
				 * Perf-first touch hint: keep Prime cluster (2.47x dynamic power) at floor while
				 * parked or lightly loaded, boosting only when Prime is active and under genuine load.
				 */
				if (os_atomic_load(&prime_idle_parked, relaxed) == 0u) {
					if (touch_moving) {
						if (most >= 65u) {
							if (want < g->hint_row) {
								want = g->hint_row;
							}
						} else if (most >= 40u) {
							if (want < light) {
								want = light;
							}
						}
					} else if (most >= 65u) {
						if (want < light) {
							want = light;
						}
					}
				}
			} else if (g->scmi) {
				/* Cluster 0 (g0): load-gated floor so idle/light frames don't pin L14 */
				if (touch_moving) {
					if (most >= 20u) {
						if (want < g->hint_row) {
							want = g->hint_row;
						}
					} else if (want < light) {
						want = light;
					}
				} else {
					/* Non-touch frame_moving: no floor <15%, 50% light floor 15..34%, full hint_row >=35% */
					if (most >= 35u) {
						if (want < g->hint_row) {
							want = g->hint_row;
						}
					} else if (most >= 15u) {
						if (want < light) {
							want = light;
						}
					}
				}
			} else {
				uint32_t epss_floor = touch_moving ? g->hint_row : light;

				if (want < epss_floor) {
					want = epss_floor;
				}
			}
		}
		if (want > cap) {
			want = cap;
		}
		if (g->row > cap) {
			/* thermal ceiling lowered below current level: drop immediately */
			gov_set(d, g, cap);
			g->down_looks = 0;
			g->down_most = 0;
		} else if (want >= g->row) {
			gov_set(d, g, want);
			g->down_looks = 0;
			g->down_most = 0;
		} else {
			g->down_most = MAX(g->down_most, want);
			if (++g->down_looks >= GOV_DOWN_LOOKS) {
				gov_set(d, g, g->down_most);
				g->down_looks = 0;
				g->down_most = 0;
			}
		}
		g->looks_at[g->row]++;
	}
	/*
	 * Dynamic 4-tier DDR bandwidth scaling:
	 *   tier 2 (16383): total_busy >= 180 || (touch_moving && total_busy >= 120) ||
	 *                   (frame_moving && (total_busy >= 110 || heavy GPU)) || (any_busy >= 90 for >= 3 ticks)
	 *   tier 1 (8192):  total_busy >= 60 || (touch_moving && total_busy >= 35) || (frame_moving && total_busy >= 45)
	 *   tier 0 (2048):  screen on and quiet for DDR_IDLE_LOOKS (8 ticks = 64 ms) with leaky decay
	 *   tier 3 (512):   screen off (hakios_backlight_is_off()) and CPU quiet for DDR_IDLE_LOOKS; restored immediately on wake
	 */
	if (any_busy >= DDR_HIGH_SINGLE_BUSY) {
		if (ddr_high_busy_streak < DDR_HIGH_SINGLE_TICKS) {
			ddr_high_busy_streak++;
		}
	} else {
		ddr_high_busy_streak = 0;
	}
	uint8_t want_tier = DDR_TIER_IDLE;
	if (total_busy >= DDR_HIGH_TOTAL_BUSY ||
	    (touch_moving && total_busy >= DDR_HIGH_TOUCH_BUSY) ||
	    (frame_moving && (total_busy >= DDR_HIGH_FLING_BUSY || hakios_gpu_heavy_active())) ||
	    ddr_high_busy_streak >= DDR_HIGH_SINGLE_TICKS) {
		want_tier = DDR_TIER_HIGH;
	} else if (total_busy >= DDR_MID_TOTAL_BUSY ||
	    (touch_moving && total_busy >= DDR_MID_TOUCH_BUSY) ||
	    (frame_moving && total_busy >= DDR_MID_FRAME_BUSY)) {
		want_tier = DDR_TIER_MID;
	} else if (hakios_backlight_is_off()) {
		want_tier = DDR_TIER_SLEEP;
	}
	const uint32_t want_rank = ddr_tier_rank(want_tier);
	const uint32_t cur_rank = ddr_tier_rank(ddr_tier);
	if (want_rank > cur_rank) {
		ddr_idle_looks = 0;
		ddr_active_streak = 0;
		if (hakios_ddr_set_tier(want_tier)) {
			ddr_tier = want_tier;
			ddr_to_active++;
		}
	} else if (want_rank == cur_rank) {
		if (cur_rank > ddr_tier_rank(DDR_TIER_IDLE)) {
			if (touch_moving) {
				ddr_idle_looks = 0;
				ddr_active_streak = 2u;
			} else if (++ddr_active_streak >= 2u) {
				ddr_idle_looks = 0;
			} else {
				/* Leaky decay: transient 1-tick spike only peels back 2 ticks instead of resetting to 0 */
				ddr_idle_looks = ddr_idle_looks > 2u ? ddr_idle_looks - 2u : 0u;
			}
		} else {
			ddr_idle_looks = 0;
			ddr_active_streak = 0;
		}
	} else {
		ddr_active_streak = 0;
		if (++ddr_idle_looks >= DDR_IDLE_LOOKS) {
			if (hakios_ddr_set_tier(want_tier)) {
				ddr_tier = want_tier;
				ddr_idle_looks = 0;
				ddr_to_idle++;
			} else {
				ddr_idle_looks = DDR_IDLE_LOOKS - 1u;
			}
		}
	}
	if (ddr_tier == DDR_TIER_IDLE || ddr_tier == DDR_TIER_SLEEP) {
		ddr_lo_looks++;
	}
}

/* (every way back to the loader, interrupts off: each governed group at its top row again) */
static void
gov_quiesce(void)
{
	for (uint32_t d = 0; d < CPUFREQ_GROUPS; d++) {
		if (gov[d].base != 0) {
			wr(gov[d].base + layout->perf_state, gov[d].top);
		}
	}
	gov_on = false;
	gov_scmi_mask = 0;
}

static uint32_t
park_sleep_ms(uint32_t idle_calm)
{
	if (idle_calm >= PARK_DEEP_IDLE_CALM_LOOKS) {
		return PARK_DEEP_IDLE_MS;
	}
	if (idle_calm >= PARK_IDLE_CALM_LOOKS) {
		return PARK_IDLE_MS;
	}
	return PARK_MS;
}

static void
park_thread(void *arg __unused, wait_result_t wr __unused)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	uint64_t idle_before[MAX_CPUS] = { 0 }, then = mach_absolute_time(), said = then, ten;
	uint32_t big = 0, small = 0, all = 0, calm = 0, idle_calm = 0;
	struct prime_idle_state prime_idle = { 0 };
	bool last_screen_off = false;
	bool parked;

	for (unsigned int i = 0; i < topology->num_cpus && i < MAX_CPUS && i < 32; i++) {
		uint32_t bit = 1u << i;

		all |= bit;
		if (topology->cpus[i].l2_access_penalty == 0) {
			big |= bit;
		} else {
			small |= bit;
		}
	}
	const bool parking = park_wanted && big != all && big != 0;
	const uint32_t prime_park_mask = th_prime_park_mask(all, small);
	const bool prime_parking = prime_idle_wanted && !parking && prime_park_mask != 0u;

	if (!parking && !prime_parking && !gov_on) {
		return;
	}
	nanoseconds_to_absolutetime(10 * NSEC_PER_SEC, &ten);
	nanoseconds_to_absolutetime(GOV_HINT_MS * NSEC_PER_MSEC, &gov_hint_span);
	nanoseconds_to_absolutetime(GOV_FRAME_HINT_MS * NSEC_PER_MSEC, &gov_frame_hint_span);
	parked = parking;
	if (parking) {
		sched_perfcontrol_update_recommended_cores(big);
		park_stat.parks++;
		printf("cpufreq: small cores %#x parked while the big ones (%#x) have room (park_small=0: not)\n", all & ~big, big);
	} else if (prime_parking) {
		tell("cpufreq: adaptive idle prime parking on (park_prime_idle=1: park mask %#x, prime %#x)\n",
		    prime_park_mask, all & ~prime_park_mask);
	}
	for (;;) {
		uint64_t now, least = 100;
		uint32_t busy_of[32] = { 0 };
		uint32_t any_busy = 0, total_busy = 0, prime_max_busy = 0, perf_max_busy = 0;
		bool at_floor = true;

		if (idle_calm >= PARK_IDLE_CALM_LOOKS) {
			os_atomic_store(&park_sleeping_idle, 1u, relaxed);
			assert_wait_timeout((event_t)&park_wake, THREAD_UNINT, park_sleep_ms(idle_calm), NSEC_PER_MSEC);
			thread_block(THREAD_CONTINUE_NULL);
			os_atomic_store(&park_sleeping_idle, 0u, relaxed);
		} else {
			delay_for_interval(PARK_MS, NSEC_PER_MSEC);
		}
		now = mach_absolute_time();
		for (unsigned int i = 0; i < topology->num_cpus && i < MAX_CPUS && i < 32; i++) {
			uint64_t idle = 0, busy;

			if (!ml_cpu_idle_time((int)i, &idle)) {
				continue;
			}
			busy = (now - then) > (idle - idle_before[i]) ? (now - then) - (idle - idle_before[i]) : 0;
			idle_before[i] = idle;
			busy_of[i] = (uint32_t)MIN(100, 100 * busy / (now - then));
			total_busy += busy_of[i];
			any_busy = MAX(any_busy, busy_of[i]);
			if ((big >> i) & 1u) {
				least = MIN(least, 100 * busy / (now - then));
				prime_max_busy = MAX(prime_max_busy, busy_of[i]);
			} else {
				perf_max_busy = MAX(perf_max_busy, busy_of[i]);
			}
		}
		then = now;
		park_stat.looks++;
		if (gov_on) {
			gov_look(busy_of);
			for (uint32_t d = 0; d < CPUFREQ_GROUPS; d++) {
				if (gov[d].base == 0 && !gov[d].scmi) {
					continue;
				}
				uint32_t floor_lvl = gov[d].scmi ? gov[d].scmi_min : 0u;
				if (gov[d].row > floor_lvl) {
					at_floor = false;
				}
			}
		}
		{
			const uint64_t touch_hint = os_atomic_load(&gov_hint_at, relaxed);
			const uint64_t frame_hint = os_atomic_load(&gov_frame_hint_at, relaxed);
			const bool touch_moving = touch_hint != 0 && now >= touch_hint && (now - touch_hint) < gov_hint_span;
			const bool frame_moving = frame_hint != 0 && now >= frame_hint && (now - frame_hint) < gov_frame_hint_span;
			const bool moving = touch_moving || frame_moving;
			const bool screen_off = hakios_backlight_is_off();
			const bool quiesced = os_atomic_load(&cpufreq_quiesced, acquire) != 0u;

			if (!quiesced && !parking && screen_off != last_screen_off) {
				last_screen_off = screen_off;
				(void)hakios_prime_park_vote(HAKIOS_PRIME_PARK_SCREEN_OFF, screen_off);
			}
			if (prime_parking && !quiesced) {
				bool want_idle_park = prime_idle_step(&prime_idle, prime_max_busy, perf_max_busy,
				    total_busy, touch_moving, frame_moving, screen_off);
				bool was_parked = os_atomic_load(&prime_idle_parked, acquire) != 0u;

				if (want_idle_park != was_parked && os_atomic_load(&cpufreq_quiesced, acquire) == 0u) {
					os_atomic_store(&prime_idle_parked, want_idle_park ? 1u : 0u, release);
					(void)hakios_prime_park_vote(HAKIOS_PRIME_PARK_IDLE, want_idle_park);
					if (want_idle_park) {
						prime_stat.parks++;
					} else {
						prime_stat.unparked++;
					}
				}
				if (os_atomic_load(&prime_idle_parked, acquire) != 0u) {
					prime_stat.parked_looks++;
				}
			}
			if (!moving && any_busy < 10u && at_floor &&
			    (ddr_tier == DDR_TIER_IDLE || ddr_tier == DDR_TIER_SLEEP) &&
			    (!screen_off || ddr_tier == DDR_TIER_SLEEP) &&
			    (!parking || parked) &&
			    (!prime_parking || os_atomic_load(&prime_idle_parked, acquire) != 0u || screen_off)) {
				if (idle_calm < PARK_DEEP_IDLE_CALM_LOOKS) {
					idle_calm++;
				}
			} else {
				idle_calm = 0;
			}
		}
		if (!parking) {
			/* (no parking: the governor alone) */
		} else if (parked && least >= PARK_BUSY) {
			sched_perfcontrol_update_recommended_cores(all);
			parked = false;
			calm = 0;
			park_stat.unparked++;
		} else if (!parked) {
			calm = least < PARK_CALM ? calm + 1 : 0;
			if (calm >= PARK_CALM_TIMES) {
				sched_perfcontrol_update_recommended_cores(big);
				parked = true;
				park_stat.parks++;
			}
		}
		if (now - said >= ten) {
			char rows[256] = "";
			size_t at = 0;

			/* (and how many looks each governed group spent at each row, its top last: "g1 0:12 7:30 ...") */
			for (uint32_t d = 0; gov_on && d < CPUFREQ_GROUPS; d++) {
				if (gov[d].base == 0 && !gov[d].scmi) {
					continue;
				}
				if (at + 16 < sizeof(rows)) {
					int n = snprintf(rows + at, sizeof(rows) - at, " g%u", d);
					if (n > 0) {
						at += MIN((size_t)n, sizeof(rows) - 1 - at);
					}
				}
				for (uint32_t r = 0; r < gov[d].rows; r++) {
					if (gov[d].looks_at[r] != 0 && at + 12 < sizeof(rows)) {
						int n = snprintf(rows + at, sizeof(rows) - at, " %u:%llu", r, gov[d].looks_at[r]);
						if (n > 0) {
							at += MIN((size_t)n, sizeof(rows) - 1 - at);
						}
					}
				}
				memset(gov[d].looks_at, 0, sizeof(gov[d].looks_at));
			}
			/* (and how often programs read the timer themselves: each one a trap to the EL0 vector's 24 MHz answer, locore.s) */
			static uint64_t tb_said, deep_said, cl_said;
			static bool deep_err_said, cl_err_said;
			uint64_t tb_now = hakios_tb_emulated_total(), deep_now = psci_smp_deep_idle_total(),
			    cl_now = psci_smp_cluster_idle_total(), tb_ns;
			int64_t deep_err = psci_smp_deep_idle_status(), cl_err = psci_smp_cluster_idle_status();
			char deep_buf[64];

			if (deep_err != 0 && !deep_err_said) {
				deep_err_said = true;
				tell("psci: deep idle disabled at runtime after PSCI_CPU_SUSPEND returned %lld\n", (long long)deep_err);
			}
			if (cl_err != 0 && !cl_err_said) {
				cl_err_said = true;
				tell("psci: cluster deep idle disabled at runtime after PSCI_CPU_SUSPEND returned %lld\n", (long long)cl_err);
			}
			absolutetime_to_nanoseconds(now - said, &tb_ns);
			if (deep_err != 0) {
				snprintf(deep_buf, sizeof(deep_buf), "deep OFF(%lld)", (long long)deep_err);
			} else {
				uint64_t deep_rate = tb_ns >= 1000000 ? (deep_now - deep_said) * 1000ull / (tb_ns / 1000000ull) : 0ull;
				if (cl_err != 0) {
					snprintf(deep_buf, sizeof(deep_buf), "deep %llu/s cl OFF(%lld)", deep_rate, (long long)cl_err);
				} else if (cl_now > 0) {
					uint64_t cl_rate = tb_ns >= 1000000 ? (cl_now - cl_said) * 1000ull / (tb_ns / 1000000ull) : 0ull;
					snprintf(deep_buf, sizeof(deep_buf), "deep %llu/s cl %llu/s", deep_rate, cl_rate);
				} else {
					snprintf(deep_buf, sizeof(deep_buf), "deep %llu/s", deep_rate);
				}
			}
			static const char * const ddr_tier_names[4] = { "lo", "mid", "hi", "sleep" };
			char prime_buf[64] = "";
			uint32_t prime_reasons = !parking ? hakios_prime_park_reasons() : 0u;

			if (prime_parking || prime_reasons != 0u) {
				snprintf(prime_buf, sizeof(prime_buf), "; prime %s %u/%u idle %u r%#x",
				    prime_reasons != 0u ? "parked" : "active",
				    prime_stat.parks, prime_stat.unparked, prime_stat.parked_looks, prime_reasons);
			}
			hakios_tl("tl: k %u looks (%u while the interface moved), %u times the small cores taken, %u times parked again, %s now;%s; "
			    "timer reads trapped: %llu/s; %s; ddr %s %u/%u idle %u%s\n",
			    park_stat.looks, gov_hinted, park_stat.unparked, park_stat.parks, !parking ? "never parked" : parked ? "parked" : "taken",
			    rows, tb_ns >= 1000000 ? (tb_now - tb_said) * 1000ull / (tb_ns / 1000000ull) : 0ull, deep_buf,
			    ddr_tier <= DDR_TIER_SLEEP ? ddr_tier_names[ddr_tier] : "hi", ddr_to_active, ddr_to_idle, ddr_lo_looks, prime_buf);
			tb_said = tb_now;
			deep_said = deep_now;
			cl_said = cl_now;
			gov_hinted = 0;
			ddr_to_active = 0;
			ddr_to_idle = 0;
			ddr_lo_looks = 0;
			memset(&park_stat, 0, sizeof(park_stat));
			memset(&prime_stat, 0, sizeof(prime_stat));
			said = now;
		}
	}
}

static void
park_start(void)
{
	uint32_t on = 1, prime_idle_on = 0;
	thread_t thread;

	PE_parse_boot_argn("park_small", &on, sizeof(on));
	PE_parse_boot_argn("park_prime_idle", &prime_idle_on, sizeof(prime_idle_on));
	park_wanted = on != 0;
	prime_idle_wanted = !park_wanted && prime_idle_on != 0;
	if (park_wanted || prime_idle_wanted || gov_on) {
		if (kernel_thread_start(park_thread, NULL, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
		} else if (gov_on) {
			tell("cpufreq: could not start governor thread; leaving frequency scaling to thermal/boot\n");
			gov_on = false;
			gov_scmi_mask = 0;
			for (uint32_t d = 0; d < CPUFREQ_GROUPS; d++) {
				gov[d].scmi = false;
			}
		}
	}
}

/* every group back at its top row and the cache slices as the boot loader left them, for the loader (hakios_ddr_quiesce) */
void
hakios_cpufreq_quiesce(void)
{
	os_atomic_store(&cpufreq_quiesced, 1u, seq_cst);
	os_atomic_store(&prime_idle_parked, 0u, release);
	hakios_prime_park_quiesce();
	if (gov_on) {
		gov_quiesce();
	}
	llcc_quiesce();
}

void
hakios_cpufreq_init(void)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	uint32_t enabled = 0, cores[CPUFREQ_GROUPS] = { 0 }, before, here;

	os_atomic_store(&cpufreq_quiesced, 0u, release);
	os_atomic_store(&prime_idle_parked, 0u, release);
	hakios_cpuload_start();
	PE_parse_boot_argn("cpufreq", &enabled, sizeof(enabled));
	if (CONFIG_QCOM_DDR_VOTE) {
		hakios_ddr_init(enabled != 0);  /* (the memory first, as before: bsd/dev/board/ddr.c) */
	}
	if (!hakios_board_has(HAKIOS_HAS_CPUFREQ_EPSS)) {
		if (hakios_board_has(HAKIOS_HAS_CPUFREQ_SCMI)) {
			gov_start_scmi();
		} else if (enabled) {
			tell("cpufreq: disabled: this board's board.dts lists no \"cpufreq-epss\"\n");
		}
		park_start();
		return;
	}
	if (!enabled) {
		park_start();           /* (the small cores parked all the same: no clocks are touched for that) */
		return;
	}
	layout = cpufreq_hw_layout(hakios_board());
	for (unsigned int i = 0; i < topology->num_cpus; i++) {
		int domain = domain_of(topology->cpus[i].phys_id);

		if (domain >= 0) {
			cores[domain]++;
		}
	}
	/* (whichever core this thread happens to be on, and stays on or not: it only goes to the log) */
	here = (uint32_t)(__builtin_arm_rsr64("MPIDR_EL1") >> 8) & 0xff;
	before = loop_speed();
	for (uint32_t domain = 0; domain < CPUFREQ_GROUPS; domain++) {
		if (cores[domain] != 0) {
			raise_domain(domain, cores[domain]);
		}
	}
	tell("cpufreq: on core %u a loop ran at %u, now at %u\n", here, before, loop_speed());
	hakios_membench();                      /* (after the cores' clocks: bsd/dev/board/bench.c) */
	l3_raise();
	llcc_setup();
	/* the groups by their load from here on (cpu_gov), and the small cores parked (park_small): one thread looks */
	gov_start();
	park_start();
}
