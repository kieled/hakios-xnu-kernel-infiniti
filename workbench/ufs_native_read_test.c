/*
 * How the kernel's own UFS driver reads (drivers/board/ufshc.c, ufshc_read()), against a model of the
 * controller: its registers memory of the test's own, and a thread that, when slot 0's doorbell bit is
 * set, does what the command in the slot says -- a READ(10) of a unit of made-up bytes, into the buffers
 * its PRD table names -- answers in the slot's response, and clears the bit, at once or a while later.
 * One slot only: the registers are memory here, and a doorbell written with one slot's bit would read as
 * every other slot done. What is tested: the bytes asked for and no others, a bufferful a command, the
 * doorbell rung only while this kernel's list is the one in and running, an answer that is not good taken
 * as an error, and a slow controller waited for by the poller.
 *
 *   ufs_native_read_test SCENARIO
 */
#include <stdarg.h>
#include <unistd.h>

#include "fakekernel.h"

/* what the driver says, kept where logged() looks */
void loader_log_putc(char c);

static void
said(const char *format, ...)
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

#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wformat"
#define printf said
#define HAKIOS_MMIO_TEST 1
#include "board/ufshc.c"
#undef printf

vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size __unused) { return phys_addr; }
vm_offset_t ml_io_map_unmappable(vm_offset_t p, vm_size_t s __unused, unsigned int f __unused) { return p; }
uint64_t kvtophys(vm_offset_t va) { return va; }
boolean_t pmap_valid_address(uint64_t addr __unused) { return TRUE; }
void FlushPoC_DcacheRegion(vm_offset_t va __unused, size_t length __unused) { }
boolean_t ml_set_interrupts_enabled(boolean_t enable __unused) { return FALSE; }
unsigned int cpu_broadcast_xcall(uint32_t *s __unused, boolean_t x __unused, void (*f)(void *) __unused, void *p __unused) { return 0; }

extern char log_text[];
static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

/* ---- the controller ------------------------------------------------------------------------------------- */

#define LIST_PA         0x8a000000u
#define BUFFER          (16 * BLOCK)            /* a slot's buffer: sixteen blocks a command */
#define MOST            8                       /* slots this test gives the driver at most */

static volatile uint32_t registers[UFSHC_SIZE / 4];
static uint32_t utrd[MOST][8], ucd[MOST][(UCD_PRDT + 16 * 8) / 4];
static uint8_t data[MOST][BUFFER];
static volatile uint32_t take_back;
static volatile unsigned commands, delay_us, doorbells;
static volatile bool backwards;                 /* the commands waiting done the last rung first */
static volatile bool held;                      /* the controller does nothing (another's command in a slot, say) */
static volatile bool run_sticks;                /* the list does not stop when told to */
static volatile bool list_ignored;              /* the controller keeps the list it has, whatever is written */
static volatile uint8_t ocs_given;              /* the OCS the controller gives a command (0: success) */
static volatile unsigned clears;                /* writes to UTRLCLR */
static volatile uint8_t answer_status;          /* the SCSI status the unit answers with (0: good) */
static volatile uint32_t residual_given;         /* bytes the unit says it did not move (its response's residual, underflow) */
static volatile bool in_hibern8;                 /* simulated M-PHY Hibern8 link state */
static volatile bool tur_wakes_hibern8 = true;   /* HW auto-exits Hibern8 on doorbell while AHIT != 0 */
static volatile bool ahit_mismatch;              /* inject UFSHC_AHIT readback mismatch */
static volatile unsigned uic_dme_get_count;      /* DME_GET(MPHY_TX_FSM_STATE) commands issued */
static volatile unsigned uic_h8_exit_count;      /* DME_HIBERNATE_EXIT commands issued */
static volatile bool h8_exit_before_uefi_utrlba; /* DME_HIBERNATE_EXIT ran before UEFI UTRLBA restore */
static volatile unsigned ah8_tur_while_ahit_nonzero;
static volatile uint32_t is_cleared_mask;        /* union of IS bits cleared via RW1C writes */
static struct { uint8_t lun, slot; uint32_t lba, blocks; } asked[64];

#define REG(r)          registers[(r) / 4]
#define UEFI_LO         0x9b000000u
#define UEFI_UCD_PA     0x9b100000ull

/* the registers as the controller has them: a write to the doorbell rings the slots whose bits are set in it, and no others */
uint32_t
hakios_test_rd(vm_offset_t address)
{
	return __atomic_load_n(&registers[(address - hc) / 4], __ATOMIC_ACQUIRE);
}

void
hakios_test_wr(vm_offset_t address, uint32_t value)
{
	switch (address - hc) {
	case UFSHC_UTRLDBR:
		doorbells++;
		if ((value & (1u << SLOT_PROOF)) != 0 && __atomic_load_n(&REG(UFSHC_AHIT), __ATOMIC_ACQUIRE) != 0) {
			ah8_tur_while_ahit_nonzero++;
			if (__atomic_load_n(&in_hibern8, __ATOMIC_ACQUIRE) && tur_wakes_hibern8) {
				__atomic_store_n(&in_hibern8, false, __ATOMIC_RELEASE);
				__atomic_or_fetch(&REG(UFSHC_IS), IS_UHXS, __ATOMIC_RELEASE);
			}
		}
		__atomic_or_fetch(&REG(UFSHC_UTRLDBR), value, __ATOMIC_RELEASE);
		return;
	case UFSHC_UTRLCLR:                     /* a slot whose bit is written 0 is cleared */
		clears++;
		__atomic_and_fetch(&REG(UFSHC_UTRLDBR), value, __ATOMIC_RELEASE);
		return;
	case UFSHC_UTRLCNR:                     /* written with ones: those notifications taken */
		__atomic_and_fetch(&REG(UFSHC_UTRLCNR), ~value, __ATOMIC_RELEASE);
		return;
	case UFSHC_IS:                          /* RW1C: clear only bits written as 1 */
		__atomic_or_fetch(&is_cleared_mask, value, __ATOMIC_RELEASE);
		__atomic_and_fetch(&REG(UFSHC_IS), ~value, __ATOMIC_RELEASE);
		return;
	case UFSHC_AHIT:
		if (ahit_mismatch && value != 0) {
			__atomic_store_n(&REG(UFSHC_AHIT), value ^ 1u, __ATOMIC_RELEASE);
			return;
		}
		break;
	case UFSHC_UICCMD:
		__atomic_store_n(&REG(UFSHC_UICCMD), value, __ATOMIC_RELEASE);
		if (value == UIC_DME_GET && __atomic_load_n(&REG(UFSHC_UICCMDARG1), __ATOMIC_ACQUIRE) == UIC_MPHY_TX_FSM_STATE_L0) {
			uic_dme_get_count++;
			__atomic_store_n(&REG(UFSHC_UICCMDARG2), 0u, __ATOMIC_RELEASE);
			__atomic_store_n(&REG(UFSHC_UICCMDARG3), __atomic_load_n(&in_hibern8, __ATOMIC_ACQUIRE) ? MPHY_TX_FSM_HIBERN8 : 2u,
			    __ATOMIC_RELEASE);
			__atomic_or_fetch(&REG(UFSHC_IS), IS_UCCS, __ATOMIC_RELEASE);
		} else if (value == UIC_DME_HIBERNATE_EXIT) {
			uint32_t cur_lo = __atomic_load_n(&REG(UFSHC_UTRLBA), __ATOMIC_ACQUIRE);

			uic_h8_exit_count++;
			if (cur_lo != UEFI_LO) {
				h8_exit_before_uefi_utrlba = true;
			}
			__atomic_store_n(&in_hibern8, false, __ATOMIC_RELEASE);
			__atomic_store_n(&REG(UFSHC_UICCMDARG2), 0u, __ATOMIC_RELEASE);
			__atomic_store_n(&REG(UFSHC_HCS),
			    (__atomic_load_n(&REG(UFSHC_HCS), __ATOMIC_ACQUIRE) & ~HCS_UPMCRS_MASK) |
			    (HCS_UPMCRS_PWR_LOCAL << HCS_UPMCRS_SHIFT), __ATOMIC_RELEASE);
			__atomic_or_fetch(&REG(UFSHC_IS), IS_UCCS | IS_UHXS, __ATOMIC_RELEASE);
		}
		return;
	case UFSHC_UTRLRSR:
		if (value == 0 && run_sticks) {
			return;
		}
		break;
	case UFSHC_UTRLBA:
	case UFSHC_UTRLBAU:
		if (list_ignored) {
			return;
		}
		break;
	}
	__atomic_store_n(&registers[(address - hc) / 4], value, __ATOMIC_RELEASE);
}

/* the made-up bytes of a unit, by their place in it */
static uint8_t
made_up(uint8_t lun, uint64_t at)
{
	return (uint8_t)(at * 7 + at / BLOCK + lun * 31);
}

/* the command in a slot done: its READ(10) into the buffers its PRD table names, its answer in its response */
static void
do_slot(unsigned slot)
{
	const uint8_t *u = (const uint8_t *)ucd[slot];
	uint8_t *r = (uint8_t *)ucd[slot] + UCD_RESPONSE;
	uint32_t lba = (uint32_t)u[18] << 24 | u[19] << 16 | u[20] << 8 | u[21], blocks = (uint32_t)u[23] << 8 | u[24];
	uint32_t entries = utrd[slot][7] & 0xffff;
	uint64_t at = (uint64_t)lba * BLOCK;

	if (commands < 64) {
		asked[commands].lun = u[2];
		asked[commands].slot = (uint8_t)slot;
		asked[commands].lba = lba;
		asked[commands].blocks = blocks;
	}
	commands++;
	for (uint32_t n = 0; n < entries; n++) {
		const uint32_t *prd = ucd[slot] + (UCD_PRDT + 16 * n) / 4;
		uint8_t *to = (uint8_t *)(uintptr_t)((uint64_t)prd[1] << 32 | prd[0]);

		for (uint32_t i = 0; i <= prd[3]; i++) {
			to[i] = made_up(u[2], at++);
		}
	}
	memset(r, 0, 64);
	r[0] = UPIU_RESPONSE;
	r[3] = u[3];
	r[7] = answer_status;
	if (residual_given != 0) {
		r[1] = 0x20;                    /* (underflow) */
		r[12] = (uint8_t)(residual_given >> 24);
		r[13] = (uint8_t)(residual_given >> 16);
		r[14] = (uint8_t)(residual_given >> 8);
		r[15] = (uint8_t)residual_given;
	}
	utrd[slot][2] = ocs_given;
}

static void *
controller(void *unused __unused)
{
	for (;;) {
		uint32_t db;
		unsigned slot;

		/* (held looked at before the doorbell and after it: a scenario holds the controller before it rings for it, and
		 * lets go once the doorbell is as it wants it) */
		if (__atomic_load_n(&held, __ATOMIC_ACQUIRE) || (db = __atomic_load_n(&REG(UFSHC_UTRLDBR), __ATOMIC_ACQUIRE)) == 0 ||
		    __atomic_load_n(&held, __ATOMIC_ACQUIRE)) {
			usleep(5);
			continue;
		}
		if (delay_us != 0) {
			usleep(delay_us);       /* (more may be rung meanwhile) */
			db = __atomic_load_n(&REG(UFSHC_UTRLDBR), __ATOMIC_ACQUIRE);
		}
		slot = backwards ? 31 - (unsigned)__builtin_clz(db) : (unsigned)__builtin_ctz(db);
		do_slot(slot);
		__atomic_and_fetch(&REG(UFSHC_UTRLDBR), ~(1u << slot), __ATOMIC_RELEASE);
	}
	return NULL;
}

/* the driver as switch_in leaves it, its list in and running, with SLOTS slots; the controller and the poller started */
static bool threads_started;

/* the controller held: from here on it does nothing, whatever is rung */
static void
hold(void)
{
	__atomic_store_n(&held, true, __ATOMIC_SEQ_CST);
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
}

/* ... and let go of: what the scenario set in the registers before is what the controller sees after */
static void
let_go(void)
{
	__atomic_store_n(&held, false, __ATOMIC_RELEASE);
}

static void
in_with(unsigned slots)
{
	pthread_t thread;
	thread_t poller;

	hc = (vm_offset_t)registers;
	REG(UFSHC_UTRLBA) = LIST_PA;
	REG(UFSHC_UTRLBAU) = 0;
	REG(UFSHC_UTRLRSR) = 1;
	hc_list_lo = LIST_PA;
	hc_list_hi = 0;
	hc_loader.take_back = &take_back;
	for (unsigned i = 0; i < slots; i++) {
		hc_slots[i] = (struct hc_slot){ .number = i, .utrd = utrd[i], .ucd = ucd[i], .ucd_pa = (uint64_t)(uintptr_t)ucd[i],
			                        .data = data[i], .data_pa = (uint64_t)(uintptr_t)data[i] };
	}
	hc_free = slots == 32 ? ~0u : (1u << slots) - 1;
	hc_slot_buffer = BUFFER;
	ufshc_set_luns(1u << 0 | 1u << 3);
	hc_usable = hc_in = hc_proven = true;
	if (!threads_started) {                 /* (once a process, however many times a scenario sets the driver up) */
		threads_started = true;
		pthread_create(&thread, NULL, controller, NULL);
		if (kernel_thread_start(hc_poller, NULL, &poller) == KERN_SUCCESS) {
			thread_deallocate(poller);
		}
	}
}

static void
in(void)
{
	in_with(1);
}

/* ---- the switches: UEFI's list and this kernel's ---------------------------------------------------------- */

static uint32_t uefi_list[8], uefi_ucd[256];
static uint32_t list_in, switched_in, switched_out, cnr_at_switch;

/* the controller as UEFI leaves it, its own list in and running, its slot 0 holding a read; this kernel's list not in */
static void
uefi_has_it(void)
{
	struct hc_cmd c;

	in_with(2);
	hc_in = false;
	REG(UFSHC_CAP) = CAP_AUTOH8 | CAP_64AS | (SLOTS - 1);
	REG(UFSHC_AHIT) = 0;
	REG(UFSHC_UTRLBA) = UEFI_LO;
	REG(UFSHC_UTRLBAU) = 0;
	REG(UFSHC_UTRLRSR) = 1;
	REG(UFSHC_HCS) = HCS_DP | HCS_UTRLRDY | HCS_UCRDY | (HCS_UPMCRS_PWR_LOCAL << HCS_UPMCRS_SHIFT);
	REG(UFSHC_UTRLCNR) = 0x1;
	hc_make_read(&c, 0, 0, 1000, 8);
	memcpy(uefi_ucd, c.upiu, sizeof(c.upiu));
	uefi_list[0] = c.dw0;
	uefi_list[4] = (uint32_t)UEFI_UCD_PA;
	uefi_list[5] = (uint32_t)(UEFI_UCD_PA >> 32);
	hc_uefi_list = uefi_list;
	hc_uefi_map_pa = UEFI_UCD_PA;
	hc_uefi_map_size = sizeof(uefi_ucd);
	hc_uefi_map_va = (vm_offset_t)uefi_ucd;
	hc_loader.uefi_lo = UEFI_LO;
	hc_loader.uefi_hi = 0;
	hc_loader.list_in = &list_in;
	hc_loader.switched_in = &switched_in;
	hc_loader.switched_out = &switched_out;
	hc_loader.cnr_at_switch = &cnr_at_switch;
}

static bool
is_unit(uint8_t lun, uint64_t at, const uint8_t *bytes, uint64_t length)
{
	for (uint64_t i = 0; i < length; i++) {
		if (bytes[i] != made_up(lun, at + i)) {
			return false;
		}
	}
	return true;
}

/* ---- scenarios ------------------------------------------------------------------------------------------ */

/* part of a block, then two more: one command for the three blocks that hold them, the bytes asked for and no others */
static void
a_read(void)
{
	static uint8_t out[10002];

	in();
	memset(out, 0x5a, sizeof(out));
	int error = ufshc_read(3, 5 * BLOCK + 100, out + 1, 10000);

	CHECK(error == 0, "read: %d: %s", error, log_text);
	CHECK(is_unit(3, 5 * BLOCK + 100, out + 1, 10000), "the bytes of unit 3 from there");
	CHECK(out[0] == 0x5a && out[10001] == 0x5a, "and nothing either side");
	CHECK(commands == 1 && asked[0].lun == 3 && asked[0].lba == 5 && asked[0].blocks == 3, "one command: unit %u, block %u, %u blocks",
	    asked[0].lun, asked[0].lba, asked[0].blocks);
	CHECK(hc_requests == 1 && hc_bytes == 3 * BLOCK && hc_errors == 0, "counted: %llu, %llu bytes", (unsigned long long)hc_requests,
	    (unsigned long long)hc_bytes);
	CHECK(hc_free == 1 && hc_in_flight == 0, "the slot free again");
}

/* more than a bufferful: a command a bufferful, one after another, all of it there */
static void
a_long_read(void)
{
	static uint8_t out[40 * BLOCK];

	in();
	CHECK(ufshc_read(0, 7 * BLOCK, out, sizeof(out)) == 0, "read: %s", log_text);
	CHECK(is_unit(0, 7 * BLOCK, out, sizeof(out)), "all of it");
	CHECK(commands == 3 && asked[0].lba == 7 && asked[0].blocks == 16 && asked[1].lba == 23 && asked[1].blocks == 16 &&
	    asked[2].lba == 39 && asked[2].blocks == 8, "16, 16 and 8 blocks: %u commands", commands);
	CHECK(hc_most_in_flight == 1, "one in flight at a time with one slot: %llu", (unsigned long long)hc_most_in_flight);
}

/* the doorbell only while this kernel's list is the one in and running and the loader does not take it back */
static void
rung_only_while_in(void)
{
	static uint8_t out[BLOCK];
	static const char *const ways[] = { "another list's address", "another list's high half", "the list not running",
		                            "the loader taking it back", "a doorbell bit set already" };

	in();
	hold();
	for (unsigned i = 0; i < sizeof(ways) / sizeof(ways[0]); i++) {
		REG(UFSHC_UTRLBA) = i == 0 ? LIST_PA + 0x1000 : LIST_PA;
		REG(UFSHC_UTRLBAU) = i == 1 ? 1 : 0;
		REG(UFSHC_UTRLRSR) = i == 2 ? 0 : 1;
		take_back = i == 3;
		hc_slots[0].number = i == 4 ? 1 : 0;    /* (its bit, 2, set below: as if another kernel's command were there) */
		REG(UFSHC_UTRLDBR) = i == 4 ? 2 : 0;
		CHECK(ufshc_read(0, 0, out, sizeof(out)) == ENXIO && commands == 0, "%s: not rung (%u commands)", ways[i], commands);
		CHECK(hc_free == 1 && hc_in_flight == 0, "%s: the slot free again", ways[i]);
	}
	hc_slots[0].number = 0;
	REG(UFSHC_UTRLDBR) = 0;
	let_go();
	REG(UFSHC_UTRLBA) = LIST_PA;
	REG(UFSHC_UTRLBAU) = 0;
	REG(UFSHC_UTRLRSR) = 1;
	take_back = 0;
	CHECK(ufshc_read(0, 0, out, sizeof(out)) == 0 && commands == 1, "and rung when all is as it should be");
	hc_in = false;
	CHECK(ufshc_read(0, 0, out, sizeof(out)) == ENXIO && commands == 1, "nor once the list is out");
}

/* several slots: as many reads in flight as there are slots, done in whatever order, the bytes in theirs */
static void
reads_in_flight(void)
{
	static uint8_t out[10 * BUFFER + 100];
	bool used[MOST] = { false };
	unsigned slots_used = 0;

	in_with(4);
	backwards = true;                       /* (the last rung done first) */
	delay_us = 2000;
	CHECK(ufshc_read(0, 3 * BLOCK + 100, out, sizeof(out)) == 0, "read: %s", log_text);
	CHECK(is_unit(0, 3 * BLOCK + 100, out, sizeof(out)), "all of it, in its order");
	CHECK(commands == 11, "a bufferful a command: %u", commands);
	for (unsigned i = 0; i < commands && i < 64; i++) {
		slots_used += !used[asked[i].slot];
		used[asked[i].slot] = true;
	}
	CHECK(hc_most_in_flight == 4 && slots_used == 4, "four in flight at once, through the four slots: %llu, %u",
	    (unsigned long long)hc_most_in_flight, slots_used);
	CHECK(asked[0].lba > asked[3].lba || asked[1].lba > asked[2].lba, "and done out of order: %u %u %u %u", asked[0].lba,
	    asked[1].lba, asked[2].lba, asked[3].lba);
	CHECK(doorbells == commands, "each slot rung once, by its own bit: %u doorbells", doorbells);
	CHECK(hc_free == 0xf && hc_in_flight == 0 && hc_waiting == 0, "all free again: %#x", hc_free);
}

/* two readers at once, with fewer slots than both would take: each gets its own bytes */
static void *
reader(void *lun)
{
	static uint8_t out[2][6 * BUFFER];
	uintptr_t n = (uintptr_t)lun;

	return ufshc_read((uint8_t)(n ? 3 : 0), n * BUFFER + 512, out[n ? 1 : 0], sizeof(out[0])) == 0 &&
	       is_unit((uint8_t)(n ? 3 : 0), n * BUFFER + 512, out[n ? 1 : 0], sizeof(out[0])) ? (void *)1 : NULL;
}

static void
two_readers(void)
{
	pthread_t a, b;
	void *ok_a, *ok_b;

	in_with(3);
	delay_us = 500;
	pthread_create(&a, NULL, reader, (void *)0);
	pthread_create(&b, NULL, reader, (void *)1);
	pthread_join(a, &ok_a);
	pthread_join(b, &ok_b);
	CHECK(ok_a != NULL && ok_b != NULL, "both read what they asked for: %s", log_text);
	CHECK(hc_most_in_flight <= 3 && hc_free == 0x7 && hc_in_flight == 0, "never more than the slots: %llu",
	    (unsigned long long)hc_most_in_flight);
}

/* an answer that is not good: an error, counted, and nothing copied */
static void
a_bad_answer(void)
{
	static uint8_t out[BLOCK];

	in();
	answer_status = 0x02;                   /* CHECK CONDITION */
	memset(out, 0x5a, sizeof(out));
	CHECK(ufshc_read(0, 0, out, sizeof(out)) == EIO, "an error");
	CHECK(hc_errors == 1 && hc_requests == 0 && out[0] == 0x5a && out[BLOCK - 1] == 0x5a, "counted, nothing copied");
	CHECK(logged("ufs: native: slot 0 (LUN 0, blocks 0..0)"), "said: %s", log_text);
	CHECK(hc_free == 1, "the slot free again");
}

/* a controller slower than the spin: the waiter sleeps, the poller sees the slot done and wakes it */
static void
a_slow_controller(void)
{
	static uint8_t out[3 * BLOCK];

	in();
	delay_us = 3000;
	CHECK(ufshc_read(0, BLOCK, out, sizeof(out)) == 0 && is_unit(0, BLOCK, out, sizeof(out)), "read: %s", log_text);
	CHECK(hc_sleeps >= 1 && hc_poller_rounds >= 1, "slept, and the poller looked: %llu, %llu", (unsigned long long)hc_sleeps,
	    (unsigned long long)hc_poller_rounds);
	CHECK(hc_waiting == 0 && hc_done == 0, "nobody left waiting: %#x, %#x", hc_waiting, hc_done);
}

/* nothing at all before the driver is usable, or once it is off */
static void
not_usable(void)
{
	static uint8_t out[BLOCK];

	in();
	hc_usable = false;
	CHECK(ufshc_read(0, 0, out, sizeof(out)) == ENXIO, "not usable");
	hc_usable = true;
	hc_dead = true;
	CHECK(ufshc_read(0, 0, out, sizeof(out)) == ENXIO, "off");
	hc_dead = false;
	hc_closed = true;
	CHECK(ufshc_read(0, 0, out, sizeof(out)) == ENXIO && commands == 0, "closed: nothing rung");
}

/* this kernel's list in and out again: the registers, and what the loader is told */
static void
switched_in_and_out(void)
{
	static uint8_t out[BLOCK];

	uefi_has_it();
	CHECK(ufshc_switch_in(false) == 0, "in: %s", log_text);
	CHECK(REG(UFSHC_UTRLBA) == LIST_PA && REG(UFSHC_UTRLBAU) == 0 && REG(UFSHC_UTRLRSR) == 1 && hc_in, "this kernel's list, running");
	CHECK(list_in == 1 && switched_in == 1 && cnr_at_switch == 0x1, "the loader told: %u, %u, %#x", list_in, switched_in, cnr_at_switch);
	CHECK(logged("transfer list switched from UEFI's 00000000:9b000000 to this kernel's 00000000:8a000000"), "said: %s", log_text);
	CHECK(ufshc_switch_in(false) == 0 && switched_in == 1, "in again: nothing more");
	CHECK(ufshc_read(0, 0, out, sizeof(out)) == 0, "read through it");
	REG(UFSHC_UTRLCNR) = 0x7;               /* (the notifications this kernel's reads left, beside UEFI's own) */
	CHECK(ufshc_switch_out("the test") == 0, "out: %s", log_text);
	CHECK(REG(UFSHC_UTRLBA) == UEFI_LO && REG(UFSHC_UTRLRSR) == 1 && !hc_in, "UEFI's list, running");
	CHECK(REG(UFSHC_UTRLCNR) == 0x1, "only this kernel's notifications taken: %#x", REG(UFSHC_UTRLCNR));
	CHECK(list_in == 0 && switched_out == 1 && clears == 0, "the loader told: %u, %u", list_in, switched_out);
	CHECK(logged("ufs: native: the test: transfer list back to UEFI's") && logged("at the switch 00000001, as it was)\n"),
	    "said whole, to its end: %s", log_text);
	CHECK(ufshc_read(0, 0, out, sizeof(out)) == ENXIO, "and no read through it once it is out");
}

/* not put in, and the controller as it was, when anything is not as UEFI leaves it */
static void
not_put_in(void)
{
	static const char *const ways[] = { "the loader has taken the controller back", "UEFI's slot 0 does not hold a read",
		                            "the controller's list is not UEFI's", "a request in flight", "the list is not running, or not ready",
		                            "the list is not running, or not ready" };

	for (unsigned i = 0; i < sizeof(ways) / sizeof(ways[0]); i++) {
		uefi_has_it();
		hold();
		take_back = i == 0;
		uefi_ucd[4] = i == 1 ? 0 : uefi_ucd[4];
		if (i == 1) {
			((uint8_t *)uefi_ucd)[16] = 0x2a;   /* (a WRITE(10) in UEFI's slot 0) */
		}
		REG(UFSHC_UTRLBA) = i == 2 ? UEFI_LO + 0x1000 : UEFI_LO;
		REG(UFSHC_UTRLDBR) = i == 3 ? 1 : 0;
		REG(UFSHC_UTRLRSR) = i == 4 ? 0 : 1;
		REG(UFSHC_HCS) = i == 5 ? 0 : HCS_UTRLRDY;
		CHECK(ufshc_switch_in(false) == EIO && !hc_in && list_in == 0 && switched_in == 0, "%s: not in", ways[i]);
		CHECK(logged(ways[i]), "%s: said: %s", ways[i], log_text);
		CHECK(REG(UFSHC_UTRLBA) == (i == 2 ? UEFI_LO + 0x1000 : UEFI_LO), "%s: the list as it was", ways[i]);
		take_back = 0;
		REG(UFSHC_UTRLDBR) = 0;
		let_go();
	}
}

/* a list that does not stop is left running, UEFI's; a controller that keeps its list is given UEFI's back */
static void
the_controller_refuses(void)
{
	uefi_has_it();
	run_sticks = true;
	CHECK(ufshc_switch_in(false) == EIO && logged("the list did not stop") && REG(UFSHC_UTRLBA) == UEFI_LO && REG(UFSHC_UTRLRSR) == 1,
	    "not stopped: %s", log_text);
	run_sticks = false;
	REG(UFSHC_UTRLBA) = 0x12340000u;        /* (a list the controller keeps, whatever is written) */
	REG(UFSHC_UTRLRSR) = 1;
	hc_loader.uefi_lo = 0x12340000u;
	uefi_list[0] = uefi_list[0];
	list_ignored = true;
	CHECK(ufshc_switch_in(false) == EIO && logged("the controller did not take this list") && logged("undoing") && !hc_in,
	    "not taken: %s", log_text);
}

/* proved: this list's slot 0 runs TEST UNIT READY before anything is read; a proof that fails puts UEFI's list back for good */
static void
proved(void)
{
	uefi_has_it();
	CHECK(ufshc_switch_in(true) == 0 && logged("proof: TEST UNIT READY in this list's slot 0 came back here"), "proved: %s", log_text);
	CHECK(commands == 1 && asked[0].slot == 0, "one command, in slot 0: %u", commands);
	CHECK(ufshc_switch_out("the test") == 0, "out");
	ocs_given = 0x0f;
	CHECK(ufshc_switch_in(true) != 0 && logged("proof FAILED") && logged("after the failed proof: transfer list back to UEFI's"),
	    "not proved: %s", log_text);
	CHECK(hc_dead && !hc_in && REG(UFSHC_UTRLBA) == UEFI_LO && list_in == 0, "UEFI's list, and this path off");
	ocs_given = 0;
	CHECK(ufshc_switch_in(false) == ENXIO, "for good");
}

/* a request that does not finish when the list goes out: this kernel's slots cleared, said, UEFI's list back */
static void
stuck_when_going_out(void)
{
	uefi_has_it();
	CHECK(ufshc_switch_in(false) == 0, "in");
	hold();
	REG(UFSHC_UTRLDBR) = 2;                 /* (slot 1 rung, and never done) */
	CHECK(ufshc_switch_out("the test") == 0, "out: %s", log_text);
	CHECK(clears == 1 && REG(UFSHC_UTRLDBR) == 0 && logged("did not clear in 1 s: this kernel's slots cleared"), "cleared: %s",
	    log_text);
	CHECK(REG(UFSHC_UTRLBA) == UEFI_LO && list_in == 0, "UEFI's list back");
}

/* a list that does not go back (the controller keeps this kernel's): it counts as in for good -- UEFI's driver is not to
 * be asked for anything, nor is this one -- and the loader's page says it is still in */
static void
lost_when_going_out(void)
{
	static uint8_t out[BLOCK];

	uefi_has_it();
	CHECK(ufshc_switch_in(false) == 0, "in");
	list_ignored = true;
	CHECK(ufshc_switch_out("the test") == EIO && logged("NOT BACK TO"), "not back: %s", log_text);
	CHECK(ufshc_list_in() && !hc_in && hc_dead, "counted as in, and off");
	CHECK(list_in == 1 && switched_out == 0, "the loader's page: still in (%u)", list_in);
	CHECK(logged("this kernel's list may still be in the controller: nothing more is asked of UEFI's driver"), "said: %s", log_text);
	list_ignored = false;
	CHECK(ufshc_switch_in(false) == ENXIO && ufshc_read(0, 0, out, sizeof(out)) == ENXIO, "nothing more, either way");
}

/* the unit says it moved fewer bytes than were asked for (a good status all the same): an error, nothing copied */
static void
a_short_read(void)
{
	static uint8_t out[2 * BLOCK];

	in();
	residual_given = BLOCK;
	memset(out, 0x5a, sizeof(out));
	CHECK(ufshc_read(0, 0, out, sizeof(out)) == EIO, "an error");
	CHECK(out[0] == 0x5a && out[sizeof(out) - 1] == 0x5a && hc_errors == 1, "nothing copied, counted");
	CHECK(logged("the device moved fewer bytes than asked for (flags 20, residual 4096): not taken"), "said: %s", log_text);
	residual_given = 0;
	CHECK(ufshc_read(0, 0, out, sizeof(out)) == 0 && is_unit(0, 0, out, sizeof(out)), "a whole one taken");
}

/* slots cleared when the list went out are not used again (the device may yet finish their commands, and an answer with
 * their tag would be taken for a new command's); the proof's slot among them, the list is not put in again */
static void
cleared_slots_retired(void)
{
	static uint8_t out[BLOCK];

	uefi_has_it();
	CHECK(ufshc_switch_in(false) == 0, "in");
	hold();
	REG(UFSHC_UTRLDBR) = 2;                 /* (slot 1 rung, and never done) */
	CHECK(ufshc_switch_out("the test") == 0 && clears == 1, "out, cleared");
	let_go();
	CHECK(hc_retired == 2 && (hc_free & 2) == 0, "slot 1 retired: %#x, free %#x", hc_retired, hc_free);
	CHECK(ufshc_switch_in(false) == 0 && ufshc_read(0, 0, out, sizeof(out)) == 0, "in again, and a read");
	CHECK(commands == 1 && asked[0].slot == 0, "in another slot than 1: %u", asked[0].slot);
	hold();
	REG(UFSHC_UTRLDBR) = 1;                 /* (now slot 0, the proof's, rung and never done) */
	CHECK(ufshc_switch_out("the test") == 0, "out, cleared again");
	let_go();
	CHECK(ufshc_switch_in(true) == EIO && logged("the proof's slot was cleared once"), "not put in again: %s", log_text);
}

/* no read is rung before the proof has come back */
static void
no_read_before_the_proof(void)
{
	static uint8_t out[BLOCK];

	in_with(2);
	hc_free = 2;                            /* (a read's slot, 1: slot 0 is the proof's own) */
	hc_proven = false;
	CHECK(ufshc_read(0, 0, out, sizeof(out)) == ENXIO && commands == 0, "not rung");
	hc_proven = true;
	CHECK(ufshc_read(0, 0, out, sizeof(out)) == 0 && commands == 1, "rung once proven");
}

/* ufs_ah8=5000 encodes 0x0832, programs UFSHC_AHIT with readback verification, and recovers cleanly on mismatch */
static void
ah8_encode_and_program(void)
{
	static uint8_t out[BLOCK];

	CHECK(hc_ahit_encode(0) == 0, "0 disables AH8");
	CHECK(hc_ahit_encode(999) == 0, "below 1000 us rejected");
	CHECK(hc_ahit_encode(1000) == 0x080au, "1000 us -> TS=2, AH8ITV=10 (0x080a): %#x", hc_ahit_encode(1000));
	CHECK(hc_ahit_encode(5000) == 0x0832u, "5000 us -> TS=2, AH8ITV=50 (0x0832): %#x", hc_ahit_encode(5000));
	CHECK(hc_ahit_encode(102300) == 0x0bffu, "102300 us -> TS=2, AH8ITV=1023 (0x0bff): %#x", hc_ahit_encode(102300));
	CHECK(hc_ahit_encode(102301) == 0x0c67u, "102301 us -> TS=3, AH8ITV=103 (0x0c67): %#x", hc_ahit_encode(102301));
	CHECK(hc_ahit_encode(150000) == 0x0c96u, "150000 us -> TS=3, AH8ITV=150 (0x0c96): %#x", hc_ahit_encode(150000));
	CHECK(hc_ahit_encode(100000000) == 0x17e8u, "100000000 us -> TS=5, AH8ITV=1000 (0x17e8): %#x", hc_ahit_encode(100000000));
	CHECK(hc_ahit_encode(100000001) == 0, "above 100000000 us rejected");

	boot_args = "ufs_ah8=5000";
	uefi_has_it();
	CHECK(ufshc_switch_in(true) == 0, "switch_in with ufs_ah8=5000: %s", log_text);
	CHECK(REG(UFSHC_AHIT) == 0x0832u && hc_ahit_active, "AHIT programmed to 0x0832: %#x", REG(UFSHC_AHIT));
	CHECK(logged("auto-hibernate enabled: ufs_ah8=5000 us -> AHIT 00000832"), "logged: %s", log_text);
	CHECK(ufshc_read(0, 0, out, sizeof(out)) == 0 && is_unit(0, 0, out, sizeof(out)), "RO read succeeds under AH8");
	CHECK(ufshc_switch_out("done") == 0 && REG(UFSHC_AHIT) == 0 && !hc_ahit_active, "AHIT restored to 0 on switch_out");

	/* Readback mismatch restores baseline 0 without aborting RO reads */
	ahit_mismatch = true;
	CHECK(ufshc_switch_in(true) == 0, "switch_in survives AHIT readback mismatch");
	CHECK(REG(UFSHC_AHIT) == 0 && !hc_ahit_active, "mismatch restores baseline 0: %#x", REG(UFSHC_AHIT));
	CHECK(logged("auto-hibernate failed: AHIT wrote 00000832, read back 00000833; restored baseline 00000000"),
	    "mismatch logged: %s", log_text);
	CHECK(ufshc_read(0, 0, out, sizeof(out)) == 0, "RO reads still work after AHIT mismatch");
	ahit_mismatch = false;
	CHECK(ufshc_switch_out("done2") == 0, "clean switch_out");
}

/* CAP.AUTOH8 (bit 23) == 0 skips AHIT programming without failing RO reads */
static void
ah8_cap_autoh8_zero_skips(void)
{
	static uint8_t out[BLOCK];

	boot_args = "ufs_ah8=5000";
	uefi_has_it();
	REG(UFSHC_CAP) &= ~CAP_AUTOH8;
	CHECK(ufshc_switch_in(true) == 0, "switch_in succeeds with CAP.AUTOH8=0");
	CHECK(REG(UFSHC_AHIT) == 0 && !hc_ahit_active, "AHIT left untouched: %#x", REG(UFSHC_AHIT));
	CHECK(logged("auto-hibernate skipped (CAP.AUTOH8 (bit 23) clear"), "logged skip: %s", log_text);
	CHECK(ufshc_read(0, 0, out, sizeof(out)) == 0 && is_unit(0, 0, out, sizeof(out)), "RO read still succeeds");
	CHECK(ufshc_switch_out("done") == 0 && uic_dme_get_count == 0 && uic_h8_exit_count == 0, "no UIC commands when AH8 inactive");
}

/* Quiesce with AH8 active: submits slot-0 TUR while AHIT != 0 -> clears AHIT=0 -> DME_GET confirms link awake */
static void
ah8_quiesce_tur_wake(void)
{
	boot_args = "ufs_ah8=5000";
	uefi_has_it();
	CHECK(ufshc_switch_in(true) == 0 && REG(UFSHC_AHIT) == 0x0832u, "AH8 active");
	in_hibern8 = true;
	tur_wakes_hibern8 = true;
	REG(UFSHC_IS) = IS_UHES;                /* benign unrelated status bit: must not be cleared */
	is_cleared_mask = 0;
	ah8_tur_while_ahit_nonzero = 0;
	CHECK(ufshc_switch_out("ah8 quiesce") == 0, "switch_out: %s", log_text);
	CHECK(ah8_tur_while_ahit_nonzero == 1, "slot-0 TUR rung while AHIT != 0: %u", ah8_tur_while_ahit_nonzero);
	CHECK(REG(UFSHC_AHIT) == 0 && !hc_ahit_active, "AHIT restored to 0");
	CHECK(uic_dme_get_count == 1 && uic_h8_exit_count == 0, "DME_GET verified awake without needing DME_HIBERNATE_EXIT (%u, %u)",
	    uic_dme_get_count, uic_h8_exit_count);
	CHECK(!in_hibern8, "link exited Hibern8 via TUR");
	CHECK((is_cleared_mask & ~IS_HIBERN8_EXIT) == 0 && (REG(UFSHC_IS) & IS_UHES) != 0,
	    "only UCCS/UHXS bits touched in IS (cleared=%#x, IS=%#x)", is_cleared_mask, REG(UFSHC_IS));
	CHECK(REG(UFSHC_UTRLBA) == UEFI_LO && REG(UFSHC_UTRLRSR) == 1, "UEFI list restored and running");
}

/* Simulated stuck Hibern8 after TUR: triggers DME_HIBERNATE_EXIT (0x18) BEFORE restoring UEFI UTRLBA */
static void
ah8_quiesce_stuck_hibern8_exit(void)
{
	boot_args = "ufs_ah8=5000";
	uefi_has_it();
	CHECK(ufshc_switch_in(true) == 0 && REG(UFSHC_AHIT) == 0x0832u, "AH8 active");
	in_hibern8 = true;
	tur_wakes_hibern8 = false;              /* link stays stuck in Hibern8 even after TUR */
	REG(UFSHC_IS) = IS_UHES;
	is_cleared_mask = 0;
	ah8_tur_while_ahit_nonzero = 0;
	CHECK(ufshc_switch_out("ah8 stuck") == 0, "switch_out: %s", log_text);
	CHECK(ah8_tur_while_ahit_nonzero == 1, "slot-0 TUR attempted first while AHIT != 0");
	CHECK(REG(UFSHC_AHIT) == 0 && !hc_ahit_active, "AHIT cleared to 0");
	CHECK(uic_h8_exit_count == 1 && uic_dme_get_count == 2, "DME_HIBERNATE_EXIT ran + DME_GET before/after (%u, %u)",
	    uic_h8_exit_count, uic_dme_get_count);
	CHECK(h8_exit_before_uefi_utrlba, "DME_HIBERNATE_EXIT ran strictly BEFORE UEFI UTRLBA restore");
	CHECK(!in_hibern8, "link woke out of Hibern8");
	CHECK(is_cleared_mask == IS_HIBERN8_EXIT && (REG(UFSHC_IS) & IS_UHES) != 0,
	    "cleared only 0x420 in IS (cleared=%#x, IS=%#x)", is_cleared_mask, REG(UFSHC_IS));
	CHECK(logged("DME_HIBERNATE_EXIT ok"), "logged Hibern8 exit: %s", log_text);
	CHECK(REG(UFSHC_UTRLBA) == UEFI_LO && REG(UFSHC_UTRLRSR) == 1, "UEFI list restored after Hibern8 exit");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "a_read", a_read }, { "a_long_read", a_long_read }, { "rung_only_while_in", rung_only_while_in },
		{ "a_bad_answer", a_bad_answer }, { "switched_in_and_out", switched_in_and_out }, { "not_put_in", not_put_in },
		{ "the_controller_refuses", the_controller_refuses }, { "proved", proved }, { "stuck_when_going_out", stuck_when_going_out }, { "reads_in_flight", reads_in_flight }, { "two_readers", two_readers }, { "a_slow_controller", a_slow_controller }, { "not_usable", not_usable },
		{ "lost_when_going_out", lost_when_going_out }, { "a_short_read", a_short_read },
		{ "cleared_slots_retired", cleared_slots_retired }, { "no_read_before_the_proof", no_read_before_the_proof },
		{ "ah8_encode_and_program", ah8_encode_and_program }, { "ah8_cap_autoh8_zero_skips", ah8_cap_autoh8_zero_skips },
		{ "ah8_quiesce_tur_wake", ah8_quiesce_tur_wake }, { "ah8_quiesce_stuck_hibern8_exit", ah8_quiesce_stuck_hibern8_exit },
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
