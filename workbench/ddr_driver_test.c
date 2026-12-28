/*
 * The memory bandwidth vote itself (drivers/board/ddr.c), run as a host program against
 * a model of the application processor's RPMh sequencer and a command database built here. This
 * driver writes to RPMh, which every part of the SoC depends on: what is tested first is what it
 * sends, to which resources, and that the command slots are left as they were found, also when RPMh
 * does not answer.
 *
 *   ddr_driver_test SCENARIO      one scenario a process: the driver keeps its state in statics
 */
#include <unistd.h>

#include "fakekernel.h"

#define KERNEL 1
#include "cmd_db_image.h"
#include "rsc_model.h"

extern char log_text[];

static uint32_t sequencer_at;           /* the sequencer's own address: its version is read there (RSC_DRV_ID) */
uint32_t hakios_test_rd(vm_offset_t address) { return sequencer_at != 0 && address == sequencer_at ? 0x00020000 : rsc_model_rd(address); }
void hakios_test_wr(vm_offset_t address, uint32_t value) { rsc_model_wr(address, value); }

/* ---- the kernel around the driver ---------------------------------------------------------------- */

static unsigned database_maps, locks, trylocks, trylock_acquired, unlocks;
static bool trylock_busy;
static uint32_t database_at, database_size;

vm_offset_t
ml_io_map_wcomb(vm_offset_t phys, vm_size_t size)
{
	if (phys != database_at || size != database_size) {
		rsc.elsewhere++;
		fprintf(stderr, "MODEL: %#lx bytes mapped at %#lx, which is not the command database\n", (unsigned long)size, (unsigned long)phys);
	}
	database_maps++;
	return (vm_offset_t)&image;
}

vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size __unused) { return phys; }
void hakios_rpmh_lock(void) { locks++; }
bool hakios_rpmh_trylock(void) {
	trylocks++;
	if (trylock_busy) {
		return false;
	}
	trylock_acquired++;
	return true;
}
void hakios_rpmh_unlock(void) { unlocks++; }
/* the CPU frequency driver's own quiet (board/cpufreq.c), asked for before DDR's */
static unsigned cpufreq_quiesced;
void hakios_cpufreq_quiesce(void);
void hakios_cpufreq_quiesce(void) { cpufreq_quiesced++; }
void hakios_ddr_init(bool with_cpufreq);
void hakios_ddr_quiesce(void);

#pragma GCC diagnostic ignored "-Wformat"
#define HAKIOS_MMIO_TEST 1
#include "board/board.c"
#include "board/ddr.c"

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

#define VOTE(n)         (1u << 30 | 1u << 29 | (uint32_t)(n) << 14 | (uint32_t)(n))
#define KEEP_ON         (1u << 30 | 1u << 29 | 8u)      /* ACV: the memory kept on for this processor */

static const struct { uint32_t unit; uint16_t width; uint8_t vcd, reserved; } mc0 = { 1000, 14, 0, 0 };
/* (an aux of four bytes, shorter than a bus clock manager's: not read as one) */
static const uint8_t cn0_short[4] = { 0x11, 0x22, 0x33, 0x44 };

/* which of the three the database lacks, where a phone is asked for without all of them */
static const char *left_out = "SH0";

/* a phone: the sequencer and the database where its SoC file has them; the slots as a boot loader leaves them */
static void
phone(const char *name, bool with_sh0)
{
	static const struct resource rails[] = { { "cx.lvl", 0x30000, NULL, 0 }, { "MC0", 0x3ffff, NULL, 0 } };
	static const struct resource buses[] = {
		{ "MC0", 0x50000, &mc0, sizeof(mc0) }, { "SH0", 0x50004, NULL, 0 }, { "ACV", 0x50008, NULL, 0 }, { "CN0", 0x5000c, cn0_short, sizeof(cn0_short) },
	};
	static struct resource without[3];
	unsigned kept = 0;
	const struct hakios_board *b;

	board = name;
	fake_delay_divisor = 20;
	empty();
	slave(0, CMD_DB_ARC, rails, 2);         /* (a rail that happens to be named as a bus clock manager is: not it) */
	if (with_sh0) {
		slave(1, CMD_DB_BCM, buses, 4);
	} else {
		for (unsigned i = 0; i < 4; i++) {
			if (strcmp(buses[i].name, left_out) != 0 && strcmp(buses[i].name, "CN0") != 0) {
				without[kept++] = buses[i];
			}
		}
		slave(1, CMD_DB_BCM, without, kept);
	}
	b = hakios_board();
	if (b != NULL) {
		rsc.base = b->rpmh.rsc + b->rpmh.tcs_offset;
		sequencer_at = b->rpmh.rsc;     /* (a version 2 sequencer, as the model's slot set is laid out) */
		database_at = b->rpmh.cmd_db;
		database_size = b->rpmh.cmd_db_size;
	}
	rsc.irq_enable = 0x6;                   /* (other slot sets' interrupts, which are not ours to change) */
	rsc.control = 0;
}

static void
as_found(void)
{
	CHECK(rsc.irq_enable == 0x6 && rsc.wait == 0 && rsc.enabled == 0 && (rsc.control & (1u << 24 | 1u << 16)) == 0 &&
	    rsc.irq_status == 0, "the slot set is not as it was found: interrupts %#x, wait %#x, commands %#x, control %#x, status %#x",
	    rsc.irq_enable, rsc.wait, rsc.enabled, rsc.control, rsc.irq_status);
	CHECK(rsc.elsewhere == 0, "%u accesses where nothing of the sequencer or the database is", rsc.elsewhere);
	CHECK(rsc.changed_while_sent == 0, "%u writes to the commands while the slot set was triggered", rsc.changed_while_sent);
	CHECK(canary_whole(), "something behind the command database was written");
}

/* ---- scenarios ---------------------------------------------------------------------------------- */

/* with the cores' clocks raised: the most there is, on the memory's two bus clock managers, and the memory kept on */
static void
the_most(void)
{
	phone("phone-cmd", true);
	boot_args = "";
	hakios_ddr_init(true);
	CHECK(rsc.triggers == 1 && rsc.sends == 3, "one request of three commands: %u, %u", rsc.triggers, rsc.sends);
	CHECK(rsc.sent[0].address == 0x50000 && rsc.sent[0].data == VOTE(0x3fff), "MC0: %#x <- %#x", rsc.sent[0].address, rsc.sent[0].data);
	CHECK(rsc.sent[1].address == 0x50004 && rsc.sent[1].data == VOTE(0x3fff), "SH0: %#x <- %#x", rsc.sent[1].address, rsc.sent[1].data);
	CHECK(rsc.sent[2].address == 0x50008 && rsc.sent[2].data == KEEP_ON, "ACV: %#x <- %#x", rsc.sent[2].address, rsc.sent[2].data);
	CHECK(rsc.sent[0].message == 0x10108, "a write of four bytes that is answered: %#x", rsc.sent[0].message);
	CHECK(logged("ddr: memory bandwidth vote 16383 on MC0 (0x50000) and SH0 (0x50004)\n"), "said: %s", log_text);
	CHECK(locks == 1 && unlocks == 1, "the slot set is taken and given back (%u, %u)", locks, unlocks);
	as_found();
}

/* on the way back to the loader: a vote from the middle is left, on the two; then nothing more */
static void
given_back(void)
{
	phone("phone-cmd", true);
	boot_args = "";
	hakios_ddr_init(true);
	hakios_ddr_quiesce();
	CHECK(rsc.triggers == 2 && rsc.sends == 5, "a second request, of two commands: %u, %u", rsc.triggers, rsc.sends);
	CHECK(rsc.sent[3].address == 0x50000 && rsc.sent[3].data == VOTE(1024) && rsc.sent[4].address == 0x50004 &&
	    rsc.sent[4].data == VOTE(1024), "1024 on MC0 and SH0: %#x <- %#x, %#x <- %#x", rsc.sent[3].address, rsc.sent[3].data,
	    rsc.sent[4].address, rsc.sent[4].data);
	CHECK(logged("ddr: memory bandwidth vote 1024 for the loader: done"), "said: %s", log_text);
	CHECK(locks == 1, "nothing is waited for on the way out: the others are stopped (%u)", locks);
	hakios_ddr_quiesce();
	CHECK(rsc.triggers == 2, "once: a second way out sends nothing");
	as_found();
}

/* ddr_vote=N and ddr_rest=N; ddr_rest=0 is "no request", which is not a vote of nothing */
static void
other_votes(void)
{
	phone("phone-cmd", true);
	boot_args = "ddr_vote=5000 ddr_rest=0";
	hakios_ddr_init(true);
	CHECK(rsc.sent[0].data == VOTE(5000) && rsc.sent[1].data == VOTE(5000) && rsc.sent[2].data == KEEP_ON, "5000: %#x", rsc.sent[0].data);
	hakios_ddr_quiesce();
	CHECK(rsc.sent[3].data == 1u << 30 && rsc.sent[4].data == 1u << 30, "no request: commit alone (%#x)", rsc.sent[3].data);
	as_found();
}

/* what is left for the loader is no more than the fourteen bits either: asked for more, it is the most */
static void
rest_too_much(void)
{
	phone("phone-cmd", true);
	boot_args = "ddr_rest=99999";
	hakios_ddr_init(true);
	hakios_ddr_quiesce();
	CHECK(rsc.sent[3].data == VOTE(0x3fff) && rsc.sent[4].data == VOTE(0x3fff), "the most there is: %#x", rsc.sent[3].data);
	as_found();
}

/* a vote that does not fit the fourteen bits is not sent as something else */
static void
too_much(void)
{
	phone("phone-cmd", true);
	boot_args = "ddr_vote=16384";
	hakios_ddr_init(true);
	CHECK(rsc.writes == 0 && logged("ddr: no vote"), "refused: %s", log_text);
	boot_args = "ddr_vote=0";
	hakios_ddr_init(true);
	CHECK(rsc.writes == 0, "a vote of nothing is not sent either");
	hakios_ddr_quiesce();
	CHECK(rsc.writes == 0, "... and nothing is given back that was not taken");
}

/* without the cores' clocks raised nobody wants more memory; ddr=0 is off */
static void
not_asked(void)
{
	phone("phone-cmd", true);
	boot_args = "";
	hakios_ddr_init(false);
	CHECK(rsc.writes == 0 && database_maps == 0 && !logged("ddr:"), "nothing: %s", log_text);
	boot_args = "ddr=0";
	hakios_ddr_init(true);
	CHECK(rsc.writes == 0 && !logged("ddr:"), "ddr=0: nothing");
	as_found();
}

/* ddr=1: what the database has for the memory and what the slots hold, and not one write */
static void
look_only(void)
{
	phone("phone-cmd", true);
	boot_args = "ddr=1";
	rsc.address[2] = 0x50000;               /* (as a boot loader leaves a vote of its own in a slot) */
	rsc.data[2] = VOTE(2000);
	rsc.address[3] = 0x50004;               /* (and one whose vote is 0: a command all the same) */
	rsc.data[3] = 0;
	rsc.enabled = 0x4;
	hakios_ddr_init(true);
	CHECK(logged("ddr: BCM MC0      at 0x50000: unit 1000, width 14, vcd 0 (aux 8 bytes)"), "the memory's bus clock manager: %s", log_text);
	CHECK(logged("ddr: BCM CN0      at 0x5000c: unit 0, width 0, vcd 0 (aux 4 bytes)"), "every bus clock manager is shown, one whose aux "
	    "is too short for what it says as nothing: %s", log_text);
	CHECK(logged("ddr: slot set 0 (active) command 3: message 0, address 0x50004, data 0"), "a command whose vote is 0 is one: %s", log_text);
	CHECK(!logged("cx.lvl") && !logged("0x3ffff"), "and only those: a rail is not one, whatever its name");
	CHECK(logged("ddr: slot set 0 (active) command 2 (on): message 0, address 0x50000,") && logged("<- a BCM"), "what the slots hold");
	CHECK(!logged(": message 0, address 0, data 0"), "and not the empty commands: %s", log_text);
	CHECK(rsc.writes == 0 && rsc.triggers == 0, "a look writes nothing (%u)", rsc.writes);
	CHECK(rsc.elsewhere == 0 && canary_whole(), "nothing touched elsewhere");
}

/* RPMh does not answer: said, the slots cleaned up, and nothing given back later that was never taken */
static void
no_answer(void)
{
	phone("phone-cmd", true);
	boot_args = "";
	rsc.deaf = true;
	hakios_ddr_init(true);
	CHECK(logged("ddr: RPMh: no answer to the request") && logged("SH0 (0x50004): FAILED, or perhaps not"), "said: %s", log_text);
	CHECK(locks == 1 && unlocks == 1, "the slot set is given back all the same");
	as_found();
	hakios_ddr_quiesce();
	/* (the request was triggered: it may be in force, and is given back like one that was answered) */
	CHECK(rsc.triggers == 2, "the vote for the loader is sent on the way out all the same: %u triggers", rsc.triggers);
}

/* the slot set is somebody's and stays so: nothing is written into it */
static void
slots_busy(void)
{
	phone("phone-cmd", true);
	boot_args = "";
	rsc.busy = true;
	hakios_ddr_init(true);
	CHECK(logged("ddr: RPMh: the command slots stay busy"), "said: %s", log_text);
	CHECK(rsc.writes == 0 && rsc.triggers == 0, "not one write into a slot set that is in use (%u)", rsc.writes);
	CHECK(unlocks == 1, "the lock is given back");
}

/* a database without one of the three: no vote on the others alone */
static void
one_missing(void)
{
	phone("phone-cmd", false);
	boot_args = "";
	hakios_ddr_init(true);
	CHECK(logged("ddr: no vote (MC0 0x50000, SH0 0, ACV 0x50008, vote 16383)"), "said, with which: %s", log_text);
	CHECK(rsc.writes == 0, "nothing sent");
	/* ... and so for each of the other two */
	left_out = "MC0";
	phone("phone-cmd", false);
	hakios_ddr_init(true);
	CHECK(logged("ddr: no vote (MC0 0, SH0 0x50004, ACV 0x50008, vote 16383)") && rsc.writes == 0, "without MC0: %s", log_text);
	left_out = "ACV";
	phone("phone-cmd", false);
	hakios_ddr_init(true);
	CHECK(logged("ddr: no vote (MC0 0x50000, SH0 0x50004, ACV 0, vote 16383)") && rsc.writes == 0, "without ACV: %s", log_text);
	hakios_ddr_quiesce();
	CHECK(rsc.writes == 0, "and nothing is given back where nothing was asked for");
}

/* what is where the database should be is not one */
static void
no_database(void)
{
	phone("phone-cmd", true);
	DB->magic[0] = 0;
	boot_args = "";
	hakios_ddr_init(true);
	CHECK(logged("ddr: no vote (MC0 0, SH0 0, ACV 0,") && rsc.writes == 0, "no vote: %s", log_text);
	boot_args = "ddr=1";
	hakios_ddr_init(true);
	CHECK(logged("ddr: no command database"), "a look says so");
}

/* a chip with its sequencer and database elsewhere and its slot sets further in */
static void
another_soc(void)
{
	phone("phone-keys", true);
	boot_args = "";
	hakios_ddr_init(true);
	CHECK(rsc.base == 0x07220000 + 0x1c00 && database_at == 0x90860000 && database_size == 0x2000, "that SoC file's: %#x, %#x, %#x",
	    rsc.base, database_at, database_size);
	CHECK(rsc.triggers == 1 && rsc.sends == 3 && rsc.sent[0].address == 0x50000, "voted there: %u commands", rsc.sends);
	as_found();
}

/* a board without the feature: said if asked for, and nothing touched */
static void
not_listed(void)
{
	phone("qemu-virt", true);
	rsc.base = 0;
	boot_args = "";
	hakios_ddr_init(true);
	CHECK(logged("ddr: no RPMh vote on this board (its board.dts lists no \"ddr-rpmh\")"), "said: %s", log_text);
	CHECK(rsc.writes == 0 && rsc.elsewhere == 0 && database_maps == 0, "nothing mapped, read or written");
}

/* ... and where nothing asked for the vote (no ddr=, the CPU's clocks left alone), not a word: every boot of the emulator is this */
static void
not_listed_not_asked(void)
{
	phone("qemu-virt", true);
	rsc.base = 0;
	boot_args = "";
	hakios_ddr_init(false);
	boot_args = "ddr=0";
	hakios_ddr_init(true);
	CHECK(!logged("ddr:"), "nothing is said: %s", log_text);
	boot_args = "ddr=1";
	hakios_ddr_init(false);
	CHECK(logged("ddr: no RPMh vote on this board"), "a look that was asked for is answered: %s", log_text);
	CHECK(rsc.writes == 0 && rsc.elsewhere == 0 && database_maps == 0, "nothing mapped, read or written");
}

/* explicit ddr=2 votes even without cpufreq=1 (e.g. SCMI-perf platforms) */
static void
explicit_without_cpufreq(void)
{
	phone("phone-cmd", true);
	boot_args = "ddr=2";
	hakios_ddr_init(false);
	CHECK(rsc.triggers == 1 && rsc.sends == 3, "explicit ddr=2 without cpufreq: %u, %u", rsc.triggers, rsc.sends);
	CHECK(rsc.sent[0].address == 0x50000 && rsc.sent[0].data == VOTE(0x3fff), "MC0 voted");
	hakios_ddr_quiesce();
	CHECK(rsc.triggers == 2 && rsc.sends == 5, "quiesced cleanly");
	as_found();
}

/* 3-tier dynamic DDR scaling (tier 0=4096, tier 1=8192, tier 2=16383) + backward-compat set_active + ddr_idle=0 pin */
static void
three_tier_scaling(void)
{
	phone("phone-cmd", true);
	boot_args = "";
	hakios_ddr_init(true);
	CHECK(rsc.triggers == 1 && rsc.sends == 3, "initial boot vote: %u, %u", rsc.triggers, rsc.sends);

	/* Redundant tier 2 is a no-op */
	CHECK(hakios_ddr_set_tier(2u), "redundant tier 2 returns true");
	CHECK(rsc.triggers == 1, "redundant tier 2 sends nothing (%u)", rsc.triggers);

	/* Tier 1 -> DDR_MID (8192) on MC0 & SH0 */
	CHECK(hakios_ddr_set_tier(1u), "tier 1 returns true");
	CHECK(rsc.triggers == 2 && rsc.sends == 5 &&
	    rsc.sent[3].address == 0x50000 && rsc.sent[3].data == VOTE(8192) &&
	    rsc.sent[4].address == 0x50004 && rsc.sent[4].data == VOTE(8192),
	    "tier 1 sends 8192 on MC0/SH0: %#x %#x", rsc.sent[3].data, rsc.sent[4].data);
	CHECK(hakios_ddr_set_tier(1u), "redundant tier 1 returns true");
	CHECK(rsc.triggers == 2, "redundant tier 1 sends nothing");

	/* Tier 0 -> DDR_IDLE (2048) on MC0 & SH0 */
	rsc.sends = 0;
	CHECK(hakios_ddr_set_tier(0u), "tier 0 returns true");
	CHECK(rsc.triggers == 3 && rsc.sends == 2 &&
	    rsc.sent[0].data == VOTE(2048) && rsc.sent[1].data == VOTE(2048),
	    "tier 0 sends 2048 on MC0/SH0: %#x %#x", rsc.sent[0].data, rsc.sent[1].data);

	/* Tier 3 -> DDR_SLEEP (512) on MC0 & SH0 when screen is off */
	rsc.sends = 0;
	CHECK(hakios_ddr_set_tier(3u), "tier 3 (DDR_TIER_SLEEP) returns true");
	CHECK(rsc.triggers == 4 && rsc.sends == 2 &&
	    rsc.sent[0].data == VOTE(512) && rsc.sent[1].data == VOTE(512),
	    "tier 3 sends 512 on MC0/SH0: %#x %#x", rsc.sent[0].data, rsc.sent[1].data);
	CHECK(hakios_ddr_set_tier(3u), "redundant tier 3 returns true");
	CHECK(rsc.triggers == 4, "redundant tier 3 sends nothing");

	/* Failed RPMh vote returns false, keeps ddr_tier unchanged, and allows retry on recovery */
	rsc.busy = true;
	CHECK(!hakios_ddr_set_tier(2u), "busy RPMh returns false on tier 2 vote");
	CHECK(rsc.triggers == 4 && ddr_tier == 3u, "failed vote left triggers=%u and ddr_tier=%u", rsc.triggers, ddr_tier);
	rsc.busy = false;

	/* Tier 2 -> DDR_HIGH (16383) succeeds on retry */
	rsc.sends = 0;
	CHECK(hakios_ddr_set_tier(2u), "retry tier 2 returns true");
	CHECK(rsc.triggers == 5 && rsc.sends == 2 &&
	    rsc.sent[0].data == VOTE(0x3fff) && rsc.sent[1].data == VOTE(0x3fff),
	    "tier 2 restores 16383: %#x %#x", rsc.sent[0].data, rsc.sent[1].data);

	/* Backward-compat hakios_ddr_set_active(false/true) maps to tier 0 (2048) and tier 2 (16383) */
	rsc.sends = 0;
	CHECK(hakios_ddr_set_active(false), "set_active(false) returns true");
	CHECK(rsc.triggers == 6 && rsc.sends == 2 &&
	    rsc.sent[0].data == VOTE(2048) && rsc.sent[1].data == VOTE(2048),
	    "set_active(false) sends 2048");
	rsc.sends = 0;
	CHECK(hakios_ddr_set_active(true), "set_active(true) returns true");
	CHECK(rsc.triggers == 7 && rsc.sends == 2 &&
	    rsc.sent[0].data == VOTE(0x3fff) && rsc.sent[1].data == VOTE(0x3fff),
	    "set_active(true) sends 16383");

	/* Quiesce restores DDR_REST (1024) and disables further tier votes */
	rsc.sends = 0;
	hakios_ddr_quiesce();
	CHECK(rsc.sends == 2 && rsc.sent[0].data == VOTE(1024) && rsc.sent[1].data == VOTE(1024),
	    "quiesce restores DDR_REST (1024): %#x %#x", rsc.sent[0].data, rsc.sent[1].data);
	unsigned trigs = rsc.triggers;
	CHECK(!hakios_ddr_set_tier(1u), "tier vote after quiesce returns false");
	CHECK(!hakios_ddr_set_tier(3u), "sleep tier vote after quiesce returns false");
	CHECK(rsc.triggers == trigs, "no tier votes after quiesce");
	CHECK(locks + trylock_acquired == unlocks, "RPMh locks balanced (%u+%u, %u)", locks, trylock_acquired, unlocks);
	as_found();
}

/* Boot-arg ddr_sleep=N: default 512, clamped <= ddr_idle_vote, ddr_sleep=0 disables */
static void
ddr_sleep_boot_arg(void)
{
	/* Case 1: ddr_sleep=0 disables sleep down-scaling (tier 3 pins to ddr_idle_vote=2048) */
	phone("phone-cmd", true);
	boot_args = "ddr_sleep=0";
	hakios_ddr_init(true);
	CHECK(hakios_ddr_set_tier(0u), "tier 0 returns true");
	rsc.sends = 0;
	unsigned trigs = rsc.triggers;
	CHECK(hakios_ddr_set_tier(3u), "tier 3 with ddr_sleep=0 returns true");
	CHECK(rsc.triggers == trigs && rsc.sends == 0,
	    "ddr_sleep=0 pins tier 3 to ddr_idle_vote without extra RPMh vote (trigs %u vs %u)", rsc.triggers, trigs);
	hakios_ddr_quiesce();

	/* Case 2: ddr_sleep clamped <= ddr_idle_vote (ddr_idle=256 ddr_sleep=512 -> 256) */
	phone("phone-cmd", true);
	boot_args = "ddr_idle=256 ddr_sleep=512";
	hakios_ddr_init(true);
	rsc.sends = 0;
	CHECK(hakios_ddr_set_tier(3u), "tier 3 clamped to ddr_idle_vote=256");
	CHECK(rsc.sends == 2 && rsc.sent[0].data == VOTE(256) && rsc.sent[1].data == VOTE(256),
	    "ddr_sleep clamped <= ddr_idle (256): %#x %#x", rsc.sent[0].data, rsc.sent[1].data);
	hakios_ddr_quiesce();

	/* Case 3: explicit ddr_sleep=384 votes 384 and quiesce still restores DDR_REST (1024) */
	phone("phone-cmd", true);
	boot_args = "ddr_sleep=384";
	hakios_ddr_init(true);
	rsc.sends = 0;
	CHECK(hakios_ddr_set_tier(3u), "tier 3 with ddr_sleep=384 returns true");
	CHECK(rsc.sends == 2 && rsc.sent[0].data == VOTE(384) && rsc.sent[1].data == VOTE(384),
	    "ddr_sleep=384 voted 384: %#x %#x", rsc.sent[0].data, rsc.sent[1].data);
	rsc.sends = 0;
	hakios_ddr_quiesce();
	CHECK(rsc.sends == 2 && rsc.sent[0].data == VOTE(1024) && rsc.sent[1].data == VOTE(1024),
	    "quiesce from sleep tier restores DDR_REST (1024)");
	as_found();
}

/* Boot-arg ddr_idle=N overrides the tier-0 idle vote cleanly */
static void
ddr_idle_boot_arg(void)
{
	phone("phone-cmd", true);
	boot_args = "ddr_idle=4096";
	hakios_ddr_init(true);
	rsc.sends = 0;
	CHECK(hakios_ddr_set_tier(0u), "tier 0 with ddr_idle=4096 returns true");
	CHECK(rsc.sends == 2 && rsc.sent[0].data == VOTE(4096) && rsc.sent[1].data == VOTE(4096),
	    "ddr_idle=4096 voted 4096: %#x %#x", rsc.sent[0].data, rsc.sent[1].data);
	hakios_ddr_quiesce();
	as_found();
}

/* Quiesce sets ddr_quiesced first, blocks set_tier() strictly, and never deadlocks if RPMh lock is busy on panic */
static void
quiesce_blocks_set_tier(void)
{
	phone("phone-cmd", true);
	hakios_ddr_init(true);
	CHECK(hakios_ddr_set_tier(1u), "tier 1 works before quiesce");

	/* Simulate panic path where another halted CPU holds hakios_rsc_lock: trylock fails boundedly without deadlock OR unlocked RPMh write */
	trylock_busy = true;
	trylocks = 0;
	unsigned trigs_before = rsc.triggers;
	hakios_ddr_quiesce();
	trylock_busy = false;
	CHECK(ddr_quiesced == 1u, "ddr_quiesced set by hakios_ddr_quiesce()");
	CHECK(trylocks == 500u, "bounded trylock attempted 500 times without deadlock (got %u)", trylocks);
	CHECK(rsc.triggers == trigs_before, "ZERO unlocked RPMh writes when trylock fails (trigs %u->%u)",
	    trigs_before, rsc.triggers);
	CHECK(logged("skipped on quiesce (RPMh lock held)"), "logged skipped quiesce when RPMh lock held: %s", log_text);
	CHECK(locks + trylock_acquired == unlocks, "RPMh locks balanced (%u+%u, %u)", locks, trylock_acquired, unlocks);

	/* Post-quiesce hakios_ddr_set_tier() is a strict no-op (zero locks, zero RPMh writes) */
	unsigned locks_before = locks;
	unsigned trigs_after = rsc.triggers;
	CHECK(!hakios_ddr_set_tier(2u), "set_tier(2) rejected after quiesce");
	CHECK(!hakios_ddr_set_tier(0u), "set_tier(0) rejected after quiesce");
	CHECK(locks == locks_before && rsc.triggers == trigs_after,
	    "zero locks or RPMh writes after quiesce (locks %u->%u, trigs %u->%u)",
	    locks_before, locks, trigs_after, rsc.triggers);
	as_found();
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "not_listed_not_asked", not_listed_not_asked }, { "the_most", the_most }, { "given_back", given_back }, { "other_votes", other_votes }, { "rest_too_much", rest_too_much }, { "too_much", too_much },
		{ "not_asked", not_asked }, { "explicit_without_cpufreq", explicit_without_cpufreq }, { "three_tier_scaling", three_tier_scaling }, { "ddr_idle_boot_arg", ddr_idle_boot_arg }, { "ddr_sleep_boot_arg", ddr_sleep_boot_arg }, { "quiesce_blocks_set_tier", quiesce_blocks_set_tier }, { "look_only", look_only }, { "no_answer", no_answer }, { "slots_busy", slots_busy },
		{ "one_missing", one_missing }, { "no_database", no_database }, { "another_soc", another_soc }, { "not_listed", not_listed },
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
