/*
 * Which pins the sound driver (drivers/board/sound.c) sets up for the speakers' TDM
 * interface, which it watches to see the interface's clock run, and how it gives the audio DSP its view of
 * the buffers through the apps SMMU. The driver is compiled as it is into a host program; of the hardware
 * the pin controller's registers and the SMMU's are modelled. What is tested: the four pins it sets up are
 * the board's speaker { } sound-pins, with the board's function; the bit clock and frame sync it watches
 * are the first two of them -- on a board whose pins are not the first phone's, too; a free match register
 * and context of the SMMU are found and set up with page tables of the buffers, and put back as found;
 * what the boot chain set up for somebody else is left alone, and so is what somebody took after it was put back;
 * once the amplifiers are given up on, none of what Darwin plays goes to the DSP; a period whose write could not
 * be sent is written again; and the amplifiers are neither stopped in the middle of the sound by a write that
 * comes as the watcher looks, nor turned up by Darwin turning its volume down.
 *
 *   sound_driver_test SCENARIO
 */
#include <unistd.h>

#include "fakekernel.h"

extern char log_text[];

/* ---- the pin controller: what was written where, and two pins that toggle ---------------------------- */

#define TLMM_SIZE       0x100000u
static uint32_t pin_regs[TLMM_SIZE / 4];
static vm_offset_t tlmm_at;             /* where the driver mapped it (the fake maps a block at its address) */
static unsigned toggling[2] = { ~0u, ~0u }, reads[2];
static unsigned written_cfg[256], written_io[256];

/* ---- the apps SMMU (the made-up SoC's smmu { } apps): a megabyte of registers, 128 pages of 4K each half ---- */

#define SMMU_AT         0x16000000u
#define SMMU_BYTES      0x100000u
#define CONTEXT_AT(n)   (SMMU_AT + (128u + (n)) * 0x1000u)
static uint32_t smmu_regs[SMMU_BYTES / 4];
static unsigned smmu_writes, tlb_looks;
static bool tlb_stuck;                  /* a context's TLB sync that never ends */
static bool smr_deaf;                   /* the match registers keep none of what is written */

static uint32_t *
smmu(uint32_t address)
{
	return &smmu_regs[(address - SMMU_AT) / 4];
}

uint32_t
hakios_test_rd(vm_offset_t address)
{
	uint32_t offset = (uint32_t)(address - tlmm_at);

	if (address >= SMMU_AT && address < SMMU_AT + SMMU_BYTES) {
		if (address >= CONTEXT_AT(0) && (address & 0xfff) == 0x7f4) {        /* (SMMU_CB_TLBSTATUS) */
			tlb_looks++;
			return tlb_stuck;
		}
		return *smmu((uint32_t)address);
	}
	for (unsigned i = 0; i < 2; i++) {
		if (toggling[i] != ~0u && offset == 0x1000u * toggling[i] + 4) {
			return reads[i]++ & 1;          /* a pin that changes at every read */
		}
	}
	return offset < TLMM_SIZE ? pin_regs[offset / 4] : 0;
}

void
hakios_test_wr(vm_offset_t address, uint32_t value)
{
	uint32_t offset = (uint32_t)(address - tlmm_at);

	if (address >= SMMU_AT && address < SMMU_AT + SMMU_BYTES) {
		smmu_writes++;
		if (address >= CONTEXT_AT(0) && (address & 0xfff) == 0x58) {       /* (a context's FSR: what is written is cleared) */
			*smmu((uint32_t)address) &= ~value;
		} else if (smr_deaf && address >= SMMU_AT + 0x800 && address < SMMU_AT + 0xc00) {
			/* (kept nothing) */
		} else {
			*smmu((uint32_t)address) = value;
		}
		return;
	}
	if (offset < TLMM_SIZE) {
		pin_regs[offset / 4] = value;
		if (offset % 0x1000 == 0) {
			written_cfg[offset / 0x1000]++;
		} else if (offset % 0x1000 == 4) {
			written_io[offset / 0x1000]++;
		}
	}
}

vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size __unused) { return phys; }

/* memory the driver asks for: pages of the host's, at the addresses they have here */
uint64_t kvtophys(vm_offset_t va) { return va; }

int
kmem_alloc(void *map __unused, vm_offset_t *address, vm_size_t size, int flags __unused, int tag __unused)
{
	void *memory = NULL;

	if (posix_memalign(&memory, 4096, size) != 0) {
		return 1;
	}
	memset(memory, 0, size);
	*address = (vm_offset_t)memory;
	return 0;
}

void kmem_free(void *map __unused, vm_offset_t address __unused, vm_size_t size __unused) { }
struct fake_lock hakios_smmu_lock = { PTHREAD_MUTEX_INITIALIZER };

#pragma GCC diagnostic ignored "-Wformat"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#define KERNEL 1
#define HAKIOS_MMIO_TEST 1
#include "board/board.c"
#define get sound_get
#include "board/sound.c"
#undef get
#undef printf

static struct hakios_board override_board;

/* (the audio DSP's driver, the amplifiers', the guard's and Darwin's audio device: these scenarios reach none of them) */
/* the audio DSP: answers as a scenario puts them (none put: "done"), and what it was asked */
enum dsp_answer { DSP_RESULT, DSP_SILENT, DSP_OWN_ANSWER, DSP_ANOTHER_RESULT };
static struct { enum dsp_answer how; uint32_t status; } dsp_script[16];
static unsigned dsp_put, dsp_asked;
static struct { uint8_t service; uint16_t port; uint32_t opcode; } dsp_heard[16];

static void
dsp_will(enum dsp_answer how, uint32_t status)
{
	dsp_script[dsp_put].how = how;
	dsp_script[dsp_put].status = status;
	dsp_put++;
}

/* a period's write (not waited for): sent, unless a scenario says the link takes none now; both counted */
static volatile bool writes_refused;
static volatile unsigned writes_tried, writes_sent;

bool
hakios_adsp_apr(uint8_t service, uint16_t port, uint32_t token __unused, uint32_t opcode, const void *payload __unused,
    uint32_t length __unused, uint32_t wait_ms __unused, struct hakios_apr_answer *answer)
{
	unsigned n;

	if (opcode == ASM_DATA_CMD_WRITE_V2) {
		writes_tried++;
		writes_sent += !writes_refused;
		return !writes_refused;
	}
	n = dsp_asked++ % 16;

	dsp_heard[n].service = service;
	dsp_heard[n].port = port;
	dsp_heard[n].opcode = opcode;
	memset(answer, 0, sizeof(*answer));
	switch (dsp_script[n].how) {
	case DSP_SILENT:
		return false;
	case DSP_OWN_ANSWER:
		answer->opcode = opcode + 1;
		answer->length = 4;
		return true;
	case DSP_RESULT:
	case DSP_ANOTHER_RESULT:
		answer->opcode = APR_BASIC_RSP_RESULT;
		answer->length = 8;
		answer->words[0] = dsp_script[n].how == DSP_ANOTHER_RESULT ? opcode + 1 : opcode;
		answer->words[1] = dsp_script[n].status;
		return true;
	}
	return false;
}
void hakios_adsp_apr_events(hakios_apr_events_t handler __unused) { }

/* GPR transport stub: records sent commands and replies with BASIC_RSP or MAP_MEM_RSP */
static struct {
	uint32_t src_port, dst_port, token, opcode, length;
	uint8_t payload[512];
} gpr_heard[32];
static unsigned gpr_asked;
static hakios_gpr_events_t gpr_event_cb;
static bool gpr_reject_generic_container;
static uint32_t gpr_fail_opcode;
static bool audio_cancel_state;

void
hakios_adsp_audio_cancel(bool cancel)
{
	audio_cancel_state = cancel;
}

bool
hakios_adsp_gpr_ready(void)
{
	return true;
}

void
hakios_adsp_gpr_events(hakios_gpr_events_t handler)
{
	gpr_event_cb = handler;
}

static uint32_t
read_le32_stub(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

bool
hakios_adsp_gpr(uint32_t src_port, uint32_t dst_port, uint32_t token, uint32_t opcode, const void *payload,
    uint32_t length, uint32_t wait_ms, struct hakios_gpr_answer *answer)
{
	unsigned n = gpr_asked++ % 32;

	gpr_heard[n].src_port = src_port;
	gpr_heard[n].dst_port = dst_port;
	gpr_heard[n].token = token;
	gpr_heard[n].opcode = opcode;
	gpr_heard[n].length = length;
	if (payload != NULL && length > 0) {
		memcpy(gpr_heard[n].payload, payload, length < sizeof(gpr_heard[n].payload) ? length : sizeof(gpr_heard[n].payload));
	}
	if (wait_ms == 0 || answer == NULL) {
		return true;
	}
	memset(answer, 0, sizeof(*answer));
	answer->token = token;
	if (gpr_fail_opcode != 0 && opcode == gpr_fail_opcode) {
		answer->opcode = GPR_BASIC_RSP_RESULT;
		answer->length = 8;
		answer->copied = 8;
		answer->words[0] = opcode;
		answer->words[1] = 1u;  /* AR_EFAILED */
		return true;
	}
	if (opcode == APM_CMD_GRAPH_OPEN && payload != NULL && length >= 16u + 64u + 144u) {
		const uint8_t *c = (const uint8_t *)payload + 16 + 64;
		uint32_t cap0 = read_le32_stub(c + 40), cap1 = read_le32_stub(c + 100);
		bool ok_generic = (cap0 == AR_CONTAINER_TYPE_GENERIC && cap1 == AR_CONTAINER_TYPE_GENERIC);
		bool ok_legacy = (cap0 == 1u && cap1 == 3u);

		answer->opcode = GPR_BASIC_RSP_RESULT;
		answer->length = 8;
		answer->copied = 8;
		answer->words[0] = opcode;
		if (gpr_reject_generic_container) {
			answer->words[1] = ok_legacy ? 0u : 1u;
		} else {
			answer->words[1] = ok_generic ? 0u : 1u;
		}
		return true;
	}
	if (opcode == APM_CMD_SHARED_MEM_MAP_REGIONS) {
		answer->opcode = APM_CMD_RSP_SHARED_MEM_MAP_REGIONS;
		answer->length = 4;
		answer->copied = 4;
		answer->words[0] = 0x12345678u; /* mem_map_handle */
	} else if (opcode == PRM_CMD_REQUEST_HW_RSC || opcode == PRM_CMD_RELEASE_HW_RSC) {
		answer->opcode = opcode == PRM_CMD_REQUEST_HW_RSC ? PRM_CMD_RSP_REQUEST_HW_RSC : PRM_CMD_RSP_RELEASE_HW_RSC;
		answer->length = 8;
		answer->copied = 8;
		answer->words[0] = (payload != NULL && length >= 24) ? ((const uint32_t *)payload)[5] : 0;
		answer->words[1] = 0;
	} else {
		answer->opcode = GPR_BASIC_RSP_RESULT;
		answer->length = 8;
		answer->copied = 8;
		answer->words[0] = opcode;
		answer->words[1] = 0;
	}
	return true;
}

const uint8_t *hakios_adsp_fw_file(const char *name __unused, uint64_t *size __unused) { return NULL; }
void hakios_adsp_fw_free(const uint8_t *data __unused, uint64_t size __unused) { }
/*
 * the amplifiers never start, unless a scenario says they play (then they start, take any volume and stay healthy); a
 * start can be held until a scenario lets it go on, the stops are counted, and the least level under Android's asked for kept
 */
static volatile bool start_held, in_guard, speakers_play;
static volatile unsigned speaker_stops;
static volatile uint32_t least_asked = UINT32_MAX;
static volatile uint32_t guard_attenuation, guard_monitor;
static volatile uint32_t guard_monitor_at_start, guard_monitor_at_vol;
static volatile uint32_t tfa_stub_digital_below;
static bool guard_holds;
static uint32_t
tfa_stub_split(uint32_t level_below)
{
	uint32_t eff = level_below < 144u ? 144u : level_below;

	return eff > 28u ? eff - 28u : 0u;
}
bool hakios_speaker_prepare(const uint8_t *acf __unused, uint64_t size __unused) { return false; }
bool hakios_speaker_tfa9865_prepare(const uint8_t *cnt __unused, uint64_t size __unused) { return false; }
bool
hakios_speaker_start(void)
{
	guard_monitor_at_start = guard_monitor;
	for (int ms = 0; start_held && !in_guard && ms < 5000; ms++) {
		usleep(1000);
	}
	return speakers_play;
}
bool hakios_speaker_tfa9865_start(void) { return hakios_speaker_start(); }
bool
hakios_speaker_volume(uint32_t level_below, uint32_t step_ms __unused)
{
	guard_monitor_at_vol = guard_monitor;
	if (level_below < least_asked) {
		least_asked = level_below;
	}
	return speakers_play;
}
bool
hakios_speaker_tfa9865_volume(uint32_t level_below, uint32_t step_ms)
{
	bool ok = hakios_speaker_volume(level_below, step_ms);

	if (ok) {
		tfa_stub_digital_below = tfa_stub_split(level_below);
	}
	return ok;
}
bool hakios_speaker_healthy(void) { return speakers_play; }
bool hakios_speaker_tfa9865_healthy(void) { return speakers_play; }
void hakios_speaker_stop(void) { speaker_stops++; }
void hakios_speaker_tfa9865_stop(void) { speaker_stops++; }
void hakios_speaker_tfa9865_release(void) { tfa_stub_digital_below = 0; }
void hakios_speaker_quiesce(void) { }
void hakios_speaker_tfa9865_quiesce(void) { }
uint32_t hakios_speaker_monitor(bool tell __unused) { return 0; }
uint32_t hakios_speaker_tfa9865_monitor(bool tell __unused) { return 0; }
uint32_t hakios_speaker_tfa9865_digital_below(void) { return tfa_stub_digital_below; }
uint32_t hakios_speaker_tfa9865_digital_for(uint32_t level_below) { return tfa_stub_split(level_below); }
void hakios_guard_configure(bool hpf __unused, uint32_t gain __unused) { }
/* the level the guard was last told; a period in the guard can be held there until the guard is told it is silent */
void hakios_guard_attenuation(uint32_t below) { guard_attenuation = below; }
void hakios_guard_monitor(uint32_t below) { guard_monitor = below; }
void
hakios_guard_process(int16_t *frames __unused, uint32_t count __unused)
{
	in_guard = true;
	for (int ms = 0; guard_holds && guard_attenuation != HAKIOS_GUARD_SILENT && ms < 5000; ms++) {
		usleep(1000);
	}
}
/* the guard's report: as many blocks as a scenario says it has worked on since it was last taken */
static uint32_t guard_blocks;
void hakios_guard_take_report(struct hakios_guard_report *report) { memset(report, 0, sizeof(*report)); report->blocks = guard_blocks; guard_blocks = 0; }
int hakios_guard_decibels(uint64_t ratio __unused) { return 0; }
void hakios_audio_set_sink(const char *name __unused, hakios_audio_sink_t sink __unused) { }
/* the volume Darwin has set (HAKIOS_AUDIO_SET_VOLUME): none, unless a scenario sets one */
static volatile uint32_t darwin_below, darwin_generation;
bool
hakios_audio_volume(uint32_t *level_below, bool *muted, uint32_t *generation)
{
	uint32_t gen = __atomic_load_n(&darwin_generation, __ATOMIC_ACQUIRE);

	*level_below = darwin_below;
	*muted = false;
	*generation = gen;
	return gen != 0;
}
/* what is played, fed to a recording (board/audio.c) while a scenario says one is fed */
static bool recording;
static unsigned recorded_calls, recorded_frames;
bool hakios_audio_recording_fed(void) { return recording; }
void hakios_audio_record_fed(const int16_t *frames __unused, uint32_t count) { recorded_calls++; recorded_frames += count; }

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)
#define WAIT_FOR(cond, ms) do { for (int waited = 0; !(cond) && waited < (ms); waited += 5) usleep(5000); } while (0)

static void
start(void)
{
	tlmm.phys = hakios_board()->pins.tlmm;
	tlmm_at = tlmm.phys;
}

/* ---- scenarios ---------------------------------------------------------------------------------------- */

/* the four pins set up are the board's, each with the board's function, and no other pin is touched */
static void
the_boards_pins(void)
{
	const unsigned *wanted = (const unsigned[]){ 120, 121, 122, 123 };

	start();
	pins_on();
	for (unsigned pin = 0; pin < 256; pin++) {
		bool ours = pin >= wanted[0] && pin <= wanted[3];

		CHECK(written_cfg[pin] == (ours ? 1u : 0u) && written_io[pin] == (ours ? 1u : 0u), "pin %u: %u, %u", pin,
		    written_cfg[pin], written_io[pin]);
	}
	for (unsigned i = 0; i < 4; i++) {
		CHECK((pin_regs[0x1000 * wanted[i] / 4] >> 2 & 0xf) == 3, "pin %u's function: %#x", wanted[i], pin_regs[0x1000 * wanted[i] / 4]);
	}
	CHECK(logged("gpio120 (bit clock)") && logged("gpio121 (frame sync)"), "named by the board's numbers: %s", log_text);
}

/* the clock the driver watches is at the board's bit clock and frame sync pins: seen to run there ... */
static void
the_clock_watched_at_the_boards_pins(void)
{
	start();
	pins_on();
	toggling[0] = 120;
	toggling[1] = 121;
	CHECK(tdm_clock_runs(), "the clock runs at the board's pins: %s", log_text);
	CHECK(!logged("gpio97") && !logged("gpio100"), "not the first phone's pins: %s", log_text);
}

/* ... and not taken for running when only the first phone's pins toggle */
static void
not_at_the_first_phones(void)
{
	start();
	pins_on();
	toggling[0] = 97;
	toggling[1] = 100;
	CHECK(!tdm_clock_runs(), "the board's pins are still: %s", log_text);
}

/* ... nor when the bit clock runs and the frame sync does not */
static void
no_frames(void)
{
	start();
	pins_on();
	toggling[0] = 120;
	CHECK(!tdm_clock_runs(), "a bit clock without frames is no interface running: %s", log_text);
}

/* ---- the SMMU: the DSP's view of the buffers ---------------------------------------------------------------- */

#define AUDIO           0x1801u         /* the made-up SoC's audio-stream */

/* an SMMU of 16 match registers and 8 contexts, of which the boot chain has used two of each for other streams */
static void
an_smmu(void)
{
	start();
	apps_smmu.phys = hakios_board()->smmu.apps;
	*smmu(SMMU_AT + SMMU_IDR0) = 16;
	*smmu(SMMU_AT + SMMU_IDR1) = 6u << 28 | 8;
	*smmu(SMMU_AT + SMMU_SMR(0)) = 1u << 31 | 0x0100;
	*smmu(SMMU_AT + SMMU_S2CR(0)) = 0;
	*smmu(SMMU_AT + SMMU_SMR(1)) = 1u << 31 | 0x0200;
	*smmu(SMMU_AT + SMMU_S2CR(1)) = 1;
	*smmu(SMMU_AT + SMMU_SMR(2)) = 0x0333;          /* (not valid: free, whatever it says) */
	*smmu(SMMU_AT + SMMU_S2CR(2)) = 0x0444;
}

static bool
memory(uintptr_t *at, uint64_t *dsp, uint32_t *bytes)
{
	return hakios_audio_dsp_memory(at, dsp, bytes);
}

/* nothing set up for the stream: the first free match register and the first unused context are ours, with
 * page tables that put our buffers at the DSP's addresses; given back, all is as it was */
static void
smmu_set_up(void)
{
	uintptr_t at = 0;
	uint64_t dsp = 0, ttbr, *root, *second, *third;
	uint32_t bytes = 0;

	an_smmu();
	CHECK(memory(&at, &dsp, &bytes), "given: %s", log_text);
	CHECK(*smmu(SMMU_AT + SMMU_SMR(2)) == (1u << 31 | AUDIO) && *smmu(SMMU_AT + SMMU_S2CR(2)) == 2,
	    "match register 2 sends the stream to context 2: %#x %#x", *smmu(SMMU_AT + SMMU_SMR(2)), *smmu(SMMU_AT + SMMU_S2CR(2)));
	CHECK((*smmu(CONTEXT_AT(2) + SMMU_CB_SCTLR) & 1) && *smmu(CONTEXT_AT(2) + SMMU_CB_TCR) == SMMU_TCR_39_BITS,
	    "context 2 on, of 39 bits: %#x", *smmu(CONTEXT_AT(2) + SMMU_CB_SCTLR));
	ttbr = (uint64_t)*smmu(CONTEXT_AT(2) + SMMU_CB_TTBR0 + 4) << 32 | *smmu(CONTEXT_AT(2) + SMMU_CB_TTBR0);
	CHECK(ttbr >> 48 == 2, "its tables tagged with its number: %#llx", (unsigned long long)ttbr);
	root = (uint64_t *)(uintptr_t)(ttbr & PTE_ADDRESS);
	second = (uint64_t *)(uintptr_t)(root[0] & PTE_ADDRESS);
	third = (uint64_t *)(uintptr_t)(second[0x80] & PTE_ADDRESS);
	CHECK((root[0] & 3) == 3 && (second[0x80] & 3) == 3, "0x10000000 through the root's first and the second's 128th");
	for (unsigned page = 0; page < SHARED_BYTES / 4096; page++) {
		CHECK(third[page] == ((uint64_t)(buffer + 4096 * page) | AUDIO_PTE), "page %u", page);
	}
	CHECK(third[SHARED_BYTES / 4096] == 0, "and no page past the buffers");
	CHECK(buffer != 0 && at == buffer + BUFFER_BYTES && dsp == (AUDIO_ADDRESSES | 1ull << 32) + BUFFER_BYTES && bytes == MIC_BYTES,
	    "the microphones' part, as the DSP sees it: %#llx", (unsigned long long)dsp);
	hakios_audio_dsp_memory_put();
	CHECK(*smmu(SMMU_AT + SMMU_SMR(2)) == 0x0333 && *smmu(SMMU_AT + SMMU_S2CR(2)) == 0x0444 &&
	    *smmu(CONTEXT_AT(2) + SMMU_CB_SCTLR) == 0, "put back as found");
	CHECK(logged("the SMMU has refused the DSP nothing"), "and nothing was refused: %s", log_text);
	/* a second user after the last has left (a recording after the sound): the same tables, not new ones every time */
	CHECK(memory(&at, &dsp, &bytes), "given again");
	CHECK(((uint64_t)*smmu(CONTEXT_AT(2) + SMMU_CB_TTBR0 + 4) << 32 | *smmu(CONTEXT_AT(2) + SMMU_CB_TTBR0)) == ttbr,
	    "the same tables: %#x", *smmu(CONTEXT_AT(2) + SMMU_CB_TTBR0));
	hakios_audio_dsp_memory_put();
}

/* the boot chain lets the stream through untranslated already (a match register whose mask covers it): used as it is */
static void
smmu_let_through(void)
{
	uintptr_t at = 0;
	uint64_t dsp = 0;
	uint32_t bytes = 0;

	an_smmu();
	*smmu(SMMU_AT + SMMU_SMR(1)) = 1u << 31 | 0x1u << 16 | 0x1800;       /* 0x1800 and 0x1801 ... */
	*smmu(SMMU_AT + SMMU_S2CR(1)) = 1u << 16;                               /* ... let through */
	smmu_writes = 0;
	CHECK(memory(&at, &dsp, &bytes), "given: %s", log_text);
	CHECK(dsp == ((uint64_t)buffer | 1ull << 32) + BUFFER_BYTES, "at its own address: %#llx", (unsigned long long)dsp);
	CHECK(smmu_writes == 0, "nothing written: %u", smmu_writes);
}

/* the SMMU's state that is somebody else's: left alone, and no memory for the DSP */
static void
smmu_left_alone(void)
{
	const char *which = getenv("SOUND_CASE");
	unsigned i = which ? (unsigned)atoi(which) : 0;
	uintptr_t at;
	uint64_t dsp;
	uint32_t bytes;
	static const char *const said[] = {
		"does not let it through untranslated", "numbers its streams with 16 bits", "not a megabyte",
		"no match register or no context left", "no match register or no context left", "IS SWITCHED ON",
		"does not finish forgetting old translations", "DID NOT TAKE WHAT WAS WRITTEN",
	};

	an_smmu();
	switch (i) {
	case 0: *smmu(SMMU_AT + SMMU_SMR(0)) = 1u << 31 | AUDIO; break;         /* translated, through somebody's context */
	case 1: *smmu(SMMU_AT + SMMU_SCR0) = 1u << 3; break;
	case 2: *smmu(SMMU_AT + SMMU_IDR1) = 7u << 28 | 8; break;
	case 3: for (unsigned n = 2; n < 16; n++) { *smmu(SMMU_AT + SMMU_SMR(n)) = 1u << 31 | n; } break;
	case 4: *smmu(SMMU_AT + SMMU_IDR1) = 6u << 28 | 2; break;                /* two contexts, both used */
	case 5: *smmu(CONTEXT_AT(2) + SMMU_CB_SCTLR) = 1; break;
	case 6: tlb_stuck = true; break;
	default: smr_deaf = true; break;
	}
	smmu_writes = 0;
	CHECK(!memory(&at, &dsp, &bytes), "case %u: none: %s", i, log_text);
	CHECK(logged(said[i]), "case %u: said: %s", i, log_text);
	CHECK(i >= 6 ? *smmu(SMMU_AT + SMMU_SMR(2)) == 0x0333 : smmu_writes == 0, "case %u: nothing of it changed (%u written)", i,
	    smmu_writes);
	CHECK(i != 6 || tlb_looks == 101, "a hundred milliseconds of looks, then given up: %u", tlb_looks);
	CHECK(i != 7 || (*smmu(SMMU_AT + SMMU_S2CR(2)) == 0x0444 && *smmu(CONTEXT_AT(2) + SMMU_CB_SCTLR) == 0),
	    "what was written put back, not left programmed with nobody using it: s2cr %#x, sctlr %#x",
	    *smmu(SMMU_AT + SMMU_S2CR(2)), *smmu(CONTEXT_AT(2) + SMMU_CB_SCTLR));
}

/* what the SMMU refused the DSP while it was on is said when it is put back */
static void
smmu_faults_said(void)
{
	uintptr_t at;
	uint64_t dsp;
	uint32_t bytes;

	an_smmu();
	CHECK(memory(&at, &dsp, &bytes), "given");
	*smmu(CONTEXT_AT(2) + SMMU_CB_FSR) = 1u << 1;
	*smmu(CONTEXT_AT(2) + SMMU_CB_FAR) = 0x10008000;
	hakios_audio_dsp_memory_put();
	CHECK(logged("THE SMMU HAS REFUSED A REQUEST: context 2: status 0x2, address 0x10008000"), "said: %s", log_text);
}

/* ---- the DSP's events about the stream -------------------------------------------------------------------- */

/* a write's "done" gives its period back, with an error if its status says one; a refused write too; underflows
 * counted; and what is not the stream's, or not about a write of ours, is somebody else's */
static void
the_streams_events(void)
{
	const uint32_t ok[4] = { 0x1000, 0, 3840, 0 }, failed[4] = { 0x1000, 0, 3840, 2 };

	CHECK(!events(APR_SVC_AFE, 0, ASM_DATA_EVENT_WRITE_DONE_V2, WRITE_TOKEN | 1, ok, 16), "another service's: not taken");
	CHECK(!events(APR_SVC_ASM, 0, ASM_DATA_EVENT_WRITE_DONE_V2, 1, ok, 16), "a write's done without our token: not taken");
	CHECK(written_done == 0 && returned == 0, "nothing counted");
	CHECK(events(APR_SVC_ASM, 0, ASM_DATA_EVENT_WRITE_DONE_V2, WRITE_TOKEN | 3, ok, 16), "period 3 done");
	CHECK(written_done == 1 && returned == 1u << 3 && write_errors == 0, "given back, no error: %#x", returned);
	CHECK(events(APR_SVC_ASM, 0, ASM_DATA_EVENT_WRITE_DONE_V2, WRITE_TOKEN | 5, failed, 16), "period 5 done, badly");
	CHECK(written_done == 2 && returned == (1u << 3 | 1u << 5) && write_errors == 1, "given back, an error: %u", write_errors);
	CHECK(events(APR_SVC_ASM, 0, ASM_DATA_EVENT_WRITE_DONE_V2, WRITE_TOKEN | 6, failed, 12), "a short one");
	CHECK(write_errors == 1 && (returned & 1u << 6), "its status, not there, is no error: %u", write_errors);
	CHECK(events(APR_SVC_ASM, 0, APR_BASIC_RSP_RESULT, WRITE_TOKEN | 7, failed, 8) && write_errors == 2 && (returned & 1u << 7),
	    "a write refused outright: an error, and its period back");
	CHECK(!events(APR_SVC_ASM, 0, APR_BASIC_RSP_RESULT, 7, failed, 8) && write_errors == 2, "a command's answer is not ours");
	CHECK(events(APR_SVC_ASM, 0, ASM_SESSION_EVENT_RX_UNDERFLOW, 0, ok, 0) && underflows == 1, "an underflow");
	CHECK(!events(APR_SVC_ASM, 0, 0x12345, WRITE_TOKEN, ok, 16) && underflows == 1 && written_done == 4, "anything else: not taken");
}

/* ---- the DSP's answers to the driver's commands ------------------------------------------------------- */

/* done, refused by name, not answered, answered for another command; its own answer when one is waited for */
static void
the_dsps_answers(void)
{
	dsp_will(DSP_RESULT, 0);
	CHECK(command("a command", APR_SVC_ASM, 0x12, 0x100, NULL, 0, 0, NULL) && dsp_heard[0].service == APR_SVC_ASM &&
	    dsp_heard[0].port == 0x12, "done, to the service and port asked");
	CHECK(logged("sound: a command: done"), "said: %s", log_text);
	dsp_will(DSP_RESULT, 13);
	CHECK(!command("a refused one", APR_SVC_AFE, 0, 0x101, NULL, 0, 0, NULL) && logged("a refused one: REFUSED: aborted"),
	    "refused by name: %s", log_text);
	dsp_will(DSP_SILENT, 0);
	CHECK(!command("unanswered", APR_SVC_AFE, 0, 0x102, NULL, 0, 0, NULL) && logged("unanswered (opcode 0x102 to service 4, port 0): NO ANSWER"),
	    "no answer: %s", log_text);
	dsp_will(DSP_ANOTHER_RESULT, 0);
	CHECK(!command("for another", APR_SVC_AFE, 0, 0x103, NULL, 0, 0, NULL) && logged("for another: an answer not expected"),
	    "a result for another command: %s", log_text);
	dsp_will(DSP_OWN_ANSWER, 0);
	CHECK(command("asked", APR_SVC_ADM, 0, 0x200, NULL, 0, 0x201, NULL), "its own answer, waited for");
	dsp_will(DSP_RESULT, 0);
	CHECK(!command("asked again", APR_SVC_ADM, 0, 0x200, NULL, 0, 0x201, NULL), "a good result is not the answer waited for");
	dsp_will(DSP_OWN_ANSWER, 0);
	CHECK(!command("not waited for", APR_SVC_ADM, 0, 0x200, NULL, 0, 0, NULL), "nor an answer to a command that waits for none");
	dsp_will(DSP_OWN_ANSWER, 0);
	CHECK(!command("another's", APR_SVC_ADM, 0, 0x200, NULL, 0, 0x300, NULL), "nor another command's answer");
}

/* sound=0, or none: the DSP's coming up starts nothing and says nothing */
static void
said_off(void)
{
	boot_args = getenv("SOUND_CASE")[0] == '0' ? "sound=0" : "";
	hakios_sound_dsp_up();
	CHECK(!logged("sound:") && level == 0, "nothing said or kept: %s", log_text);
	CHECK(tlmm.phys == 0 && apps_smmu.phys == 0, "nothing looked for: the pins at %#llx, the SMMU at %#llx",
	    (unsigned long long)tlmm.phys, (unsigned long long)apps_smmu.phys);
}

/* a board whose board.dts lists no amplifiers: what the DSP would be told is not for it */
static void
no_amplifiers(void)
{
	board = "phone-cmd";
	boot_args = "sound=1";
	hakios_sound_dsp_up();
	CHECK(logged("sound: disabled: this board's board.dts lists no \"speaker-aw88261\"") && level == 0, "said: %s", log_text);
}

/*
 * What Darwin writes, through the ring to the periods the DSP plays: each frame's left and right in their
 * places and in order, its loudest sample kept, silence (no more than 8) not taken for sound, no more taken
 * than there is room for, and the indices running on past 2^32.
 */
static void
darwins_frames_through_the_ring(void)
{
	static int16_t periods[4096 * 2 / 2] __attribute__((aligned(4096)));
	const int16_t frames[] = { 100, -200, 300, 5, -5, 7, 30000, -31000 }, quiet[] = { 8, -8, 0, 3 };
	const int16_t *samples = periods;
	bool in_order = true;

	buffer = (vm_offset_t)periods;
	CHECK(darwin_sink(frames, 4) == 4 && ring_head == 4, "four frames taken: head %u", ring_head);
	CHECK(darwin_peak == 31000, "the loudest sample kept: %u", darwin_peak);
	CHECK(last_sound_us != 0, "sound heard");
	period_fill_darwin(0);
	for (unsigned i = 0; i < 8; i++) {
		in_order &= samples[i] == frames[i];
	}
	CHECK(in_order, "the period has them as written: %d %d %d %d", samples[0], samples[1], samples[2], samples[3]);
	CHECK(samples[8] == 0 && samples[2 * PERIOD_FRAMES - 1] == 0, "the rest of the period silence");
	CHECK(ring_tail == 4 && fed_frames == 4 && silent_frames == PERIOD_FRAMES - 4, "tail %u, fed %llu, silent %llu",
	    ring_tail, (unsigned long long)fed_frames, (unsigned long long)silent_frames);

	last_sound_us = 0;
	darwin_peak = 0;
	CHECK(darwin_sink(quiet, 2) == 2 && last_sound_us == 0, "8 and less is silence, not sound");
	darwin_peak = 200;
	CHECK(darwin_sink(frames + 2, 1) == 1 && darwin_peak == 300, "a louder left alone raises the peak: %u", darwin_peak);

	ring_tail = ring_head = 0u - 2;         /* (two frames before the indices wrap) */
	CHECK(darwin_sink(frames, 4) == 4 && ring_head == 2, "taken across the wrap: head %u", ring_head);
	period_fill_darwin(1);
	in_order = true;
	for (unsigned i = 0; i < 8; i++) {
		in_order &= periods[4096 / 2 + i] == frames[i];      /* (a period every 4096 bytes) */
	}
	CHECK(in_order && ring_tail == 2, "and given out in order across it");

	ring_head = ring_tail + RING_FRAMES - 2;
	CHECK(darwin_sink(frames, 4) == 2 && ring_head == ring_tail + RING_FRAMES, "no more than the room: head %u", ring_head);
}

/* the tone the first level plays: the same sample on the left and on the right, every frame; silence all zeros */
static void
the_tone_in_both_channels(void)
{
	static int16_t periods[4096 * 2 / 2] __attribute__((aligned(4096)));
	bool both = true, silent = true;

	buffer = (vm_offset_t)periods;
	tone_at = 0;
	memset(periods, 0x55, sizeof(periods));
	period_fill(0, false, false);
	period_fill(1, true, false);
	for (unsigned f = 0; f < PERIOD_FRAMES; f++) {
		both &= periods[2 * f] == tone[f % 48] && periods[2 * f + 1] == tone[f % 48];
		silent &= periods[4096 / 2 + 2 * f] == 0 && periods[4096 / 2 + 2 * f + 1] == 0;
	}
	CHECK(both, "the tone in both channels: %d %d, %d %d", periods[2], periods[3], periods[4], periods[5]);
	CHECK(silent, "silence in both");
}

/* sound in one channel is sound */
static void
sound_in_one_channel(void)
{
	const int16_t right_only[] = { 0, 100 }, left_only[] = { -100, 0 };

	last_sound_us = 0;
	CHECK(darwin_sink(right_only, 1) == 1 && last_sound_us != 0, "the right alone");
	last_sound_us = 0;
	CHECK(darwin_sink(left_only, 1) == 1 && last_sound_us != 0, "the left alone");
}

/* tenths of a dB as the log says them */
static void
decibels_as_text(void)
{
	char t[16];

	CHECK(strcmp(db_text(t, 0), "0.0") == 0 && strcmp(db_text(t, -57), "-5.7") == 0 && strcmp(db_text(t, 31), "3.1") == 0 &&
	    strcmp(db_text(t, -3), "-0.3") == 0, "%s", db_text(t, 0));
}

/* the guard's line: said when it has worked on something, and not when quiet or when it has not */
static void
the_guards_line(void)
{
	guard_blocks = 5;
	guard_say(", 5 s", true);
	CHECK(!logged("sound: the guard"), "not when quiet: %s", log_text);
	guard_blocks = 5;
	guard_say(", 5 s", false);
	CHECK(logged("sound: the guard, 5 s: peaks in 0, out 0") && logged("of 5 periods"), "said: %s", log_text);
	guard_say(" until the amplifiers stopped", false);
	CHECK(!logged("until the amplifiers stopped"), "not for nothing: %s", log_text);
}

/* a recording fed what is played: Darwin's frames when there are any, not a period of silence */
static void
recording_fed_what_is_played(void)
{
	static int16_t periods[4096 * 2 / 2] __attribute__((aligned(4096)));
	const int16_t frames[] = { 100, -200, 300, 5 };

	buffer = (vm_offset_t)periods;
	recording = true;
	period_fill_darwin(0);
	CHECK(recorded_calls == 0, "nothing for an empty ring: %u", recorded_calls);
	CHECK(darwin_sink(frames, 2) == 2, "taken");
	period_fill_darwin(1);
	CHECK(recorded_calls == 1 && recorded_frames == 2, "Darwin's two frames: %u calls, %u frames", recorded_calls, recorded_frames);
	recording = false;
	CHECK(darwin_sink(frames, 2) == 2, "taken");
	period_fill_darwin(0);
	CHECK(recorded_calls == 1, "and none without a recording: %u", recorded_calls);
}

/* the watcher of sound=4 (what starts and stops the amplifiers), on a thread of its own as on the sound's */
static void *
watcher(void *unused __unused)
{
	watch();
	return NULL;
}

static bool
all_silence(const int16_t *samples)
{
	for (unsigned i = 0; i < 2 * PERIOD_FRAMES; i++) {
		if (samples[i] != 0) {
			return false;
		}
	}
	return true;
}

/*
 * The amplifiers do not start when Darwin plays, and are given up on: from then on none of what Darwin writes
 * goes to the DSP -- silence in its place, Darwin's frames taken from the ring all the same -- and the
 * amplifiers' stop is tried again (a power-down that did not read back is retried there).
 */
static void
given_up_darwin_not_fed(void)
{
	static int16_t periods[4096 * 2 / 2] __attribute__((aligned(4096)));
	const int16_t frames[] = { 1000, -1000, 2000, -2000, 3000, -3000 };
	pthread_t thread;

	buffer = (vm_offset_t)periods;
	CHECK(darwin_sink(frames, 3) == 3 && last_sound_us != 0, "Darwin plays");
	pthread_create(&thread, NULL, watcher, NULL);
	WAIT_FOR(logged("THE AMPLIFIERS DID NOT START") && guard_attenuation == HAKIOS_GUARD_SILENT, 5000);
	CHECK(logged("THE AMPLIFIERS DID NOT START") && guard_attenuation == HAKIOS_GUARD_SILENT, "given up on: %s", log_text);
	CHECK(darwin_sink(frames, 3) == 3, "Darwin goes on playing");
	memset(periods, 0x55, sizeof(periods));
	period_fill_darwin(0);
	CHECK(all_silence(periods), "the DSP is given silence, not Darwin's sound: %d %d %d", periods[0], periods[1], periods[2]);
	CHECK(ring_tail == ring_head, "Darwin's frames taken from the ring all the same: tail %u, head %u", ring_tail, ring_head);
	CHECK(fed_frames == 0, "none fed: %llu", (unsigned long long)fed_frames);
	WAIT_FOR(speaker_stops >= 2, 2000);
	CHECK(speaker_stops >= 2, "the amplifiers' power-down tried again while given up on: %u stops", speaker_stops);
	stopping = true;
	pthread_join(thread, NULL);
}

/*
 * Given up on while a period of Darwin's is in the guard: that period may have gone through it as silent -- held back
 * by nothing -- and is not sent as it is, but as silence.
 */
static void
given_up_while_a_period_is_guarded(void)
{
	static int16_t periods[4096 * 2 / 2] __attribute__((aligned(4096)));
	const int16_t frames[] = { 1000, -1000, 2000, -2000, 3000, -3000 };
	pthread_t thread;

	buffer = (vm_offset_t)periods;
	start_held = true;                      /* (the start goes on, and fails, once the period is in the guard) */
	guard_holds = true;                     /* (... which it leaves once it is told the amplifiers are given up on) */
	CHECK(darwin_sink(frames, 3) == 3 && last_sound_us != 0, "Darwin plays");
	pthread_create(&thread, NULL, watcher, NULL);
	memset(periods, 0x55, sizeof(periods));
	period_fill_darwin(0);
	CHECK(guard_attenuation == HAKIOS_GUARD_SILENT, "(the guard was told the amplifiers were given up on while it had the period)");
	CHECK(all_silence(periods), "that period is silence: %d %d %d", periods[0], periods[1], periods[2]);
	CHECK(fed_frames == 0, "none fed: %llu", (unsigned long long)fed_frames);
	stopping = true;
	pthread_join(thread, NULL);
}

/*
 * The match register and the context, put back when the last user left, are taken by somebody else before the next
 * user comes (the Wi-Fi's start, board/wifi.c, finds them free): that one looks again, takes the next free ones, and
 * leaves the Wi-Fi's alone -- its match register, its context's registers, through a mapping of the right context.
 */
static void
smmu_taken_meanwhile(void)
{
	uintptr_t at;
	uint64_t dsp;
	uint32_t bytes;

	an_smmu();
	CHECK(memory(&at, &dsp, &bytes) && *smmu(SMMU_AT + SMMU_SMR(2)) == (1u << 31 | AUDIO), "given, through match register 2");
	hakios_audio_dsp_memory_put();
	CHECK(*smmu(SMMU_AT + SMMU_SMR(2)) == 0x0333 && *smmu(CONTEXT_AT(2) + SMMU_CB_SCTLR) == 0, "put back as found");
	/* the Wi-Fi's start: its stream through match register 2 and context 2, on, with its own tables */
	*smmu(SMMU_AT + SMMU_SMR(2)) = 1u << 31 | 0x0c80;
	*smmu(SMMU_AT + SMMU_S2CR(2)) = 2;
	*smmu(CONTEXT_AT(2) + SMMU_CB_TTBR0) = 0xabc000;
	*smmu(CONTEXT_AT(2) + SMMU_CB_SCTLR) = SMMU_SCTLR_ON;
	CHECK(memory(&at, &dsp, &bytes), "given again: %s", log_text);
	CHECK(*smmu(SMMU_AT + SMMU_SMR(2)) == (1u << 31 | 0x0c80) && *smmu(SMMU_AT + SMMU_S2CR(2)) == 2,
	    "the Wi-Fi's match register left alone: %#x %#x", *smmu(SMMU_AT + SMMU_SMR(2)), *smmu(SMMU_AT + SMMU_S2CR(2)));
	CHECK(*smmu(CONTEXT_AT(2) + SMMU_CB_TTBR0) == 0xabc000 && *smmu(CONTEXT_AT(2) + SMMU_CB_SCTLR) == SMMU_SCTLR_ON,
	    "the Wi-Fi's context left alone: ttbr0 %#x", *smmu(CONTEXT_AT(2) + SMMU_CB_TTBR0));
	CHECK(*smmu(SMMU_AT + SMMU_SMR(3)) == (1u << 31 | AUDIO) && *smmu(SMMU_AT + SMMU_S2CR(3)) == 3 &&
	    (*smmu(CONTEXT_AT(3) + SMMU_CB_SCTLR) & 1), "the next free ones taken: match register 3, context 3: %#x %#x %#x",
	    *smmu(SMMU_AT + SMMU_SMR(3)), *smmu(SMMU_AT + SMMU_S2CR(3)), *smmu(CONTEXT_AT(3) + SMMU_CB_SCTLR));
	hakios_audio_dsp_memory_put();
	CHECK(*smmu(SMMU_AT + SMMU_SMR(3)) == 0 && *smmu(CONTEXT_AT(3) + SMMU_CB_SCTLR) == 0 &&
	    *smmu(SMMU_AT + SMMU_SMR(2)) == (1u << 31 | 0x0c80) && *smmu(CONTEXT_AT(2) + SMMU_CB_SCTLR) == SMMU_SCTLR_ON,
	    "and those put back as found, the Wi-Fi's still as it has them");
}

/*
 * The writes of Darwin's periods cannot be sent for a while (the link finds no room at the DSP): the DSP never gives
 * those periods back, and they are written again once the link takes them -- not lost for good, which after eight
 * would leave nothing queued at the DSP and the stream silent until the run ends.
 */
static void
a_write_not_sent_is_tried_again(void)
{
	static int16_t periods[PERIODS * 4096 / 2] __attribute__((aligned(4096)));
	thread_t thread;

	buffer = (vm_offset_t)periods;
	writes_refused = true;
	feeder_runs = true;
	CHECK(kernel_thread_start(feeder_thread, NULL, &thread) == KERN_SUCCESS, "the feeder");
	thread_deallocate(thread);
	WAIT_FOR(writes_tried >= PERIODS, 2000);
	CHECK(writes_tried >= PERIODS && writes_sent == 0, "none sent: %u tried", writes_tried);
	writes_refused = false;
	WAIT_FOR(writes_sent >= PERIODS, 2000);
	usleep(50000);
	CHECK(writes_sent == PERIODS, "every period written again once the link takes them, and once: %u", writes_sent);
	stopping = true;
	WAIT_FOR(!feeder_runs, 2000);
	CHECK(!feeder_runs, "the feeder stops");
}

/* the watcher of sound=4 on a thread of its own, the amplifiers playing as asked, Darwin playing */
static void
playing(pthread_t *thread)
{
	static int16_t periods[4096 * 2 / 2] __attribute__((aligned(4096)));
	const int16_t frames[] = { 1000, -1000, 2000, -2000, 3000, -3000 };

	buffer = (vm_offset_t)periods;
	speakers_play = true;
	CHECK(darwin_sink(frames, 3) == 3 && last_sound_us != 0, "Darwin plays");
	pthread_create(thread, NULL, watcher, NULL);
	WAIT_FOR(logged("the amplifiers are up"), 5000);
	CHECK(logged("the amplifiers are up"), "started: %s", log_text);
}

/*
 * A write that comes between the watcher's look at the clock and its look at when the latest sound came is, to the
 * watcher, sound from after its now: not three seconds of silence, and the amplifiers are not stopped in the middle
 * of the sound. (Here a fifth of a second after, so that the watcher sees it at more than one look; the race itself
 * makes it a few microseconds.)
 */
static void
a_write_as_the_watcher_looks(void)
{
	pthread_t thread;

	playing(&thread);
	last_sound_us = now_us() + 200000;
	usleep(100000);
	CHECK(!logged("three seconds of silence") && speaker_stops == 0, "the amplifiers were stopped: %u stops, %s", speaker_stops,
	    log_text);
	stopping = true;
	pthread_join(thread, NULL);
}

/*
 * sound_below past 32 bits' end as a negative number reads (sound_below=-8: 0xfffffff8), and Darwin's own volume 2 dB
 * under the loudest: the amplifiers are asked for no level nearer Android's than the lowest, not for a sum that
 * wrapped to 1 dB under it.
 */
static void
far_under_and_darwin_under_that(void)
{
	pthread_t thread;

	boot_args = "sound=4 sound_below=-8";
	hakios_sound_dsp_up();
	/* (no configuration file for the amplifiers here: the level ends there, and is taken down) */
	WAIT_FOR(logged("STOPPED SHORT"), 5000);
	CHECK(logged("STOPPED SHORT"), "the level ended: %s", log_text);
	stopping = false;
	darwin_below = 16;
	darwin_generation = 1;
	playing(&thread);
	WAIT_FOR(logged("Darwin sets the volume"), 2000);
	CHECK(least_asked >= 90 * 8, "the amplifiers asked for %u eighths of a dB under Android's level", least_asked);
	stopping = true;
	pthread_join(thread, NULL);
}

static uint32_t
get_le32_test(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void
pins_preserve_egpio(void)
{
	start();
	/* Pre-set EGPIO (bit 11) on all four sound pins as found from boot chain */
	for (unsigned i = 0; i < 4; i++) {
		unsigned pin = hakios_board()->speaker.sound_pin[i];
		pin_regs[(0x1000u * pin) / 4] = (1u << 11) | 0x3u;
		pin_regs[(0x1000u * pin + 4) / 4] = 0u;
	}
	pins_on();
	for (unsigned i = 0; i < 4; i++) {
		unsigned pin = hakios_board()->speaker.sound_pin[i];
		uint32_t cfg = pin_regs[(0x1000u * pin) / 4];

		CHECK((cfg & (1u << 11)) != 0, "pin %u kept EGPIO bit 11: %#x", pin, cfg);
		CHECK(((cfg >> 2) & 0xfu) == hakios_board()->speaker.sound_function, "pin %u function set: %#x", pin, cfg);
	}
	pins_off();
	for (unsigned i = 0; i < 4; i++) {
		unsigned pin = hakios_board()->speaker.sound_pin[i];
		CHECK(pin_regs[(0x1000u * pin) / 4] == ((1u << 11) | 0x3u), "pin %u restored: %#x", pin,
		    pin_regs[(0x1000u * pin) / 4]);
	}
}

static void
smmu_dual_stream(void)
{
	uintptr_t at = 0;
	uint64_t dsp = 0;
	uint32_t bytes = 0;

	override_board = *hakios_board();
	override_board.smmu.audio_stream[0] = 0x1001;
	override_board.smmu.audio_stream[1] = 0x80;
	override_board.smmu.audio_stream_alt[0] = 0x1041;
	override_board.smmu.audio_stream_alt[1] = 0x20;
	found = &override_board;
	an_smmu();
	CHECK(memory(&at, &dsp, &bytes), "dual-stream memory() succeeded: %s", log_text);
	CHECK(*smmu(SMMU_AT + SMMU_SMR(2)) == (1u << 31 | (0x80u << 16) | 0x1001u) && *smmu(SMMU_AT + SMMU_S2CR(2)) == 2,
	    "primary SMR 2 -> CB 2: %#x %#x", *smmu(SMMU_AT + SMMU_SMR(2)), *smmu(SMMU_AT + SMMU_S2CR(2)));
	CHECK(*smmu(SMMU_AT + SMMU_SMR(3)) == (1u << 31 | (0x20u << 16) | 0x1041u) && *smmu(SMMU_AT + SMMU_S2CR(3)) == 2,
	    "alt SMR 3 -> same CB 2: %#x %#x", *smmu(SMMU_AT + SMMU_SMR(3)), *smmu(SMMU_AT + SMMU_S2CR(3)));
	hakios_audio_dsp_memory_put();
	CHECK(*smmu(SMMU_AT + SMMU_SMR(2)) == 0x0333 && *smmu(SMMU_AT + SMMU_S2CR(2)) == 0x0444 &&
	    *smmu(SMMU_AT + SMMU_SMR(3)) == 0 && *smmu(SMMU_AT + SMMU_S2CR(3)) == 0,
	    "both primary and alt SMRs restored: %#x %#x", *smmu(SMMU_AT + SMMU_SMR(2)), *smmu(SMMU_AT + SMMU_SMR(3)));
}

static void
gpr_graph_and_stream(void)
{
	override_board = *hakios_board();
	override_board.adsp.no_apr = true;
	override_board.speaker.i2s_sd_line = 2;         /* I2S_SD1 */
	found = &override_board;
	CHECK(use_gpr(), "no_apr board selects GPR");

	CHECK(gpr_port_on(), "PRM core + MI2S clock on");
	buffer_address = AUDIO_ADDRESSES | (1ull << 32);
	CHECK(gpr_stream_on(), "APM map + graph open + cfg + prepare + start");
	CHECK(map_handle == 0x12345678u, "map_handle captured: %#x", map_handle);

	/* Find APM_CMD_GRAPH_OPEN and the three SET_CFG commands and verify exact offsets/fields */
	unsigned open_idx = ~0u, set_cfg_idx[3] = { ~0u, ~0u, ~0u }, set_cfg_count = 0;
	for (unsigned i = 0; i < gpr_asked && i < 32; i++) {
		if (gpr_heard[i].opcode == APM_CMD_GRAPH_OPEN && open_idx == ~0u) {
			open_idx = i;
		}
		if (gpr_heard[i].opcode == APM_CMD_SET_CFG) {
			if (set_cfg_count < 3) {
				set_cfg_idx[set_cfg_count] = i;
			}
			set_cfg_count++;
		}
	}
	CHECK(open_idx < 32, "APM_CMD_GRAPH_OPEN was sent");
	CHECK(set_cfg_count == 3, "all 3 SET_CFG commands sent: %u", set_cfg_count);
	if (open_idx < 32) {
		CHECK(gpr_heard[open_idx].length == 16u + 432u, "graph open length 448: %u", gpr_heard[open_idx].length);
		const uint8_t *b = gpr_heard[open_idx].payload;
		CHECK(get_le32_test(b + 12) == 432u, "apm_cmd_header payload_size == 432: %u", get_le32_test(b + 12));
		const uint8_t *c = b + 16 + 64;
		CHECK(get_le32_test(c + 4) == APM_PARAM_ID_CONTAINER_CONFIG && get_le32_test(c + 8) == 128u,
		    "CONTAINER_CONFIG param_size == 128: %u", get_le32_test(c + 8));
		CHECK(get_le32_test(c + 40) == AR_CONTAINER_TYPE_GENERIC && get_le32_test(c + 100) == AR_CONTAINER_TYPE_GENERIC,
		    "both containers use AR_CONTAINER_TYPE_GENERIC (0x0b001001): %#x %#x",
		    get_le32_test(c + 40), get_le32_test(c + 100));
		CHECK(get_le32_test(c + 20) == AR_CONT_STREAM_ID && get_le32_test(c + 76) == 2u,
		    "container 0 intact (id=%#x domain=%u)", get_le32_test(c + 20), get_le32_test(c + 76));
		CHECK(get_le32_test(c + 80) == AR_CONT_DEV_ID && get_le32_test(c + 136) == 2u,
		    "container 1 aligned at +80 (id=%#x domain=%u)", get_le32_test(c + 80), get_le32_test(c + 136));
		const uint8_t *ml = b + 16 + 64 + 144;
		CHECK(get_le32_test(ml + 4) == APM_PARAM_ID_MODULE_LIST, "MODULE_LIST at +144: %#x", get_le32_test(ml + 4));
		const uint8_t *mp = ml + 72;
		CHECK(get_le32_test(mp + 4) == APM_PARAM_ID_MODULE_PROP, "MODULE_PROP at +72: %#x", get_le32_test(mp + 4));
		const uint8_t *mc = mp + 96;
		CHECK(get_le32_test(mc + 4) == APM_PARAM_ID_MODULE_CONN, "MODULE_CONN at +96: %#x", get_le32_test(mc + 4));
	}
	if (set_cfg_count == 3) {
		const uint8_t *i2s = gpr_heard[set_cfg_idx[0]].payload + 16;
		const uint8_t *pcm = gpr_heard[set_cfg_idx[1]].payload + 16;
		const uint8_t *shm = gpr_heard[set_cfg_idx[2]].payload + 16;

		/* I2S_INTF_CFG: param_size=12, sd_line=2 (SD1), ws_src=1; HW_EP_MF_CFG: param_size=12, 24-bit */
		CHECK(get_le32_test(i2s + 8) == 12u && (i2s[24] | ((uint16_t)i2s[25] << 8)) == 2u &&
		    (i2s[26] | ((uint16_t)i2s[27] << 8)) == 1u,
		    "I2S_INTF_CFG param_size=12 sd_line=2 ws_src=1");
		CHECK(get_le32_test(i2s + 32 + 8) == 12u && (i2s[32 + 20] | ((uint16_t)i2s[32 + 21] << 8)) == 24u,
		    "HW_EP_MF_CFG param_size=12 bit_width=24");
		CHECK(get_le32_test(i2s + 64 + 8) == 4u && get_le32_test(i2s + 64 + 16) == 1u,
		    "HW_EP_FRAME_SIZE_FACTOR param_size=4 factor=1");
		/* PCM_CNV: param_size=30, payload_size=18, 24-bit Q27 unpacked deinterleaved (3) */
		CHECK(get_le32_test(pcm + 8) == 30u && get_le32_test(pcm + 24) == 18u &&
		    (pcm[28] | ((uint16_t)pcm[29] << 8)) == 24u && (pcm[32] | ((uint16_t)pcm[33] << 8)) == 32u &&
		    (pcm[34] | ((uint16_t)pcm[35] << 8)) == 27u &&
		    (pcm[38] | ((uint16_t)pcm[39] << 8)) == AR_PCM_DEINTERLEAVED_UNPACKED,
		    "PCM_OUTPUT_FORMAT_CFG 24-bit Q27 deinterleaved unpacked");
		/* WR_SHMEM media format: param_size=30, payload_size=18 */
		CHECK(get_le32_test(shm + 8) == 30u && get_le32_test(shm + 24) == 18u,
		    "WR_SHMEM PARAM_ID_MEDIA_FORMAT param_size=30 payload_size=18");
	}

	/* Verify WRITE_V2 layout (timestamps 0, flags 0) and disjoint 0x40000000 token namespace */
	unsigned write_idx = gpr_asked;
	CHECK(period_write(0), "data write V2 sent");
	CHECK((gpr_heard[write_idx % 32].token & GPR_WRITE_TOKEN_MASK) == GPR_WRITE_TOKEN_TAG,
	    "write token in disjoint 0x40000000 namespace: %#x", gpr_heard[write_idx % 32].token);
	const uint8_t *wp = gpr_heard[write_idx % 32].payload;
	CHECK(gpr_heard[write_idx % 32].length == 44u &&
	    get_le32_test(wp + 16) == 0u && get_le32_test(wp + 20) == 0u &&
	    get_le32_test(wp + 24) == AR_WR_SHMEM_FLAGS_NONE,
	    "WRITE_V2 timestamp=0 flags=0 (%#x %#x %#x)",
	    get_le32_test(wp + 16), get_le32_test(wp + 20), get_le32_test(wp + 24));

	/* Full 32-byte V2 DONE validation: reject wrong src_port, accept genuine once, ignore duplicate */
	uint32_t tok0 = gpr_heard[write_idx % 32].token;
	uint32_t done_payload[8] = {
		(uint32_t)buffer_address, (uint32_t)(buffer_address >> 32), map_handle, 0u,
		0u, 0u, 0u, 0u
	};
	written_done = 0;
	write_errors = 0;
	returned = 0;
	CHECK(!gpr_events(GPR_APM_MODULE_IID, GPR_HOST_DATA_PORT, AR_DATA_RSP_WR_SHMEM_BUFFER_DONE_V2,
	    tok0, done_payload, sizeof(done_payload)), "wrong src_port rejected");
	CHECK(gpr_events(AR_MOD_WR_SHMEM_IID, GPR_HOST_DATA_PORT, AR_DATA_RSP_WR_SHMEM_BUFFER_DONE_V2,
	    tok0, done_payload, sizeof(done_payload)), "GPR 32B V2 DONE accepted");
	CHECK(written_done == 1 && write_errors == 0 && (returned & 1u) != 0, "GPR buffer done counted");
	CHECK(gpr_events(AR_MOD_WR_SHMEM_IID, GPR_HOST_DATA_PORT, AR_DATA_RSP_WR_SHMEM_BUFFER_DONE_V2,
	    tok0, done_payload, sizeof(done_payload)), "duplicate DONE consumed");
	CHECK(written_done == 1, "duplicate DONE did not double-increment written_done (%u)", written_done);

	/* Bad address/status in V2 DONE increments write_errors */
	CHECK(period_write(1), "period 1 written");
	uint32_t tok1 = gpr_heard[(gpr_asked - 1) % 32].token;
	uint32_t bad_done[8] = { 0xdeadbeefu, 0u, map_handle, 1u, 0, 0, 0, 0 };
	CHECK(gpr_events(AR_MOD_WR_SHMEM_IID, GPR_HOST_DATA_PORT, AR_DATA_RSP_WR_SHMEM_BUFFER_DONE_V2,
	    tok1, bad_done, sizeof(bad_done)), "bad V2 DONE consumed");
	CHECK(write_errors == 1, "bad V2 DONE counted as write error (%u)", write_errors);

	CHECK(gpr_stream_off(), "clean stream teardown");
	gpr_port_off();
	CHECK(!gpr_graph_started && !gpr_graph_open && !mapped && !prm_core_on && !prm_clk_on, "clean teardown");
}

static void
gpr_fallback_teardown_and_smmu(void)
{
	/* 1. Legacy container fallback (1/3) when DSP refuses 0x0B001001 */
	override_board = *hakios_board();
	override_board.adsp.no_apr = true;
	override_board.smmu.apps = SMMU_AT;
	override_board.smmu.audio_stream[0] = 0x1001;
	override_board.smmu.audio_stream[1] = 0x0080;
	found = &override_board;
	apps_smmu.phys = SMMU_AT;
	gpr_reject_generic_container = true;
	gpr_asked = 0;
	buffer_address = AUDIO_ADDRESSES | (1ull << 32);
	CHECK(gpr_stream_on(), "fallback to legacy container IDs succeeded");
	gpr_reject_generic_container = false;

	/* 2. Teardown error retains gpr_graph_started/mapped flags (must not unmap SMMU prematurely) */
	gpr_fail_opcode = APM_CMD_GRAPH_STOP;
	CHECK(!gpr_stream_off(), "STOP failure reported by gpr_stream_off");
	CHECK(gpr_graph_started && gpr_graph_open && mapped, "flags retained when STOP failed");
	gpr_fail_opcode = 0;
	CHECK(gpr_stream_off(), "retry teardown succeeds once DSP responds");
	CHECK(!gpr_graph_started && !gpr_graph_open && !mapped, "flags cleared on clean teardown");

	/* 3. Partial bypass SMR overlap must be rejected in space_find() */
	memset(smmu_regs, 0, sizeof(smmu_regs));
	*smmu(SMMU_AT + SMMU_IDR0) = 16;
	*smmu(SMMU_AT + SMMU_IDR1) = 6u << 28 | 8u; /* 128 pages of 4K, 8 contexts */
	/* Bypass SMR covering 0x1001 with mask 0 (does NOT cover 0x1081 from audio_stream_mask=0x80) */
	*smmu(SMMU_AT + SMMU_SMR(0)) = (1u << 31) | 0x1001u;
	*smmu(SMMU_AT + SMMU_S2CR(0)) = 1u << 16; /* bypass */
	memset(&space, 0, sizeof(space));
	CHECK(!space_find(), "partial bypass SMR overlap rejected");

	/* 4. Full SMMU context state restored even on TLB sync failure + quiesce_dsp_off restores SMMU */
	*smmu(SMMU_AT + SMMU_SMR(0)) = 0;
	*smmu(SMMU_AT + SMMU_S2CR(0)) = 0;
	*smmu(SMMU_AT + 0x1000 + SMMU_CBA2R(0)) = 0x1234u;
	*smmu(SMMU_AT + 0x1000 + SMMU_CBAR(0)) = 0x15678u; /* Stage-1 CBAR restored */
	*smmu(CONTEXT_AT(0) + SMMU_CB_TTBR0) = 0xaaaa0000u;
	*smmu(CONTEXT_AT(0) + SMMU_CB_MAIR0) = 0xbbu;
	tlb_stuck = true;
	CHECK(space_find(), "free context 0 found");
	CHECK(!space_on(), "space_on fails on stuck TLB sync");
	CHECK(*smmu(SMMU_AT + 0x1000 + SMMU_CBA2R(0)) == 0x1234u &&
	    *smmu(SMMU_AT + 0x1000 + SMMU_CBAR(0)) == 0x15678u &&
	    *smmu(CONTEXT_AT(0) + SMMU_CB_TTBR0) == 0xaaaa0000u &&
	    *smmu(CONTEXT_AT(0) + SMMU_CB_MAIR0) == 0xbbu,
	    "context registers restored on TLB sync timeout (%#x %#x %#x %#x)",
	    *smmu(SMMU_AT + 0x1000 + SMMU_CBA2R(0)), *smmu(SMMU_AT + 0x1000 + SMMU_CBAR(0)),
	    *smmu(CONTEXT_AT(0) + SMMU_CB_TTBR0), *smmu(CONTEXT_AT(0) + SMMU_CB_MAIR0));
	tlb_stuck = false;
	/* Also verify Stage-2 (TYPE == 0) CBAR is NOT written back (stays Stage-1) */
	*smmu(SMMU_AT + 0x1000 + SMMU_CBAR(0)) = 0;
	CHECK(space_find() && space_on(), "space_on succeeds once TLB sync works");
	hakios_sound_quiesce_dsp_off();
	CHECK(!space.on && !space.ctx_dirty && *smmu(SMMU_AT + SMMU_SMR(0)) == 0 &&
	    *smmu(SMMU_AT + 0x1000 + SMMU_CBAR(0)) == SMMU_CBAR_STAGE_1 &&
	    *smmu(CONTEXT_AT(0) + SMMU_CB_TTBR0) == 0xaaaa0000u,
	    "hakios_sound_quiesce_dsp_off restored SMR/context without writing Stage-2 CBAR");
}

/*
 * TFA9865/66 startup and live volume attenuation safety: guard.monitor must already carry the
 * residual digital attenuation before speaker_start() runs (so queued Darwin periods never enter
 * the DSP unattenuated), must update on volume changes while stopped, and must tighten before
 * speaker_volume() when turning volume down while playing.
 */
static void
tfa_startup_and_volume_guard(void)
{
	static int16_t periods[4096 * 2 / 2] __attribute__((aligned(4096)));
	const int16_t frames[] = { 1000, -1000, 2000, -2000 };
	pthread_t thread;

	override_board = *hakios_board();
	override_board.features &= ~HAKIOS_HAS_SPEAKER_AW88261;
	override_board.features |= HAKIOS_HAS_SPEAKER_TFA9865;
	found = &override_board;

	buffer = (vm_offset_t)periods;
	below = 240u;                           /* -30 dB -> 212 eighths digital residual */
	speakers_play = true;
	tfa_stub_digital_below = 116u;          /* armed by prepare() before start() */
	pthread_create(&thread, NULL, watcher, NULL);

	/* Before any audio plays, watcher must arm guard_monitor to digital_for(240) = 212 */
	WAIT_FOR(guard_monitor == 212u, 2000);
	CHECK(guard_monitor == 212u, "initial guard_monitor armed before audio: %u", guard_monitor);

	/* Darwin changes volume while amps are still stopped: guard_monitor must follow immediately */
	darwin_below = 40u;                     /* 240 + 40 = 280 -> 252 eighths digital residual */
	__atomic_store_n(&darwin_generation, 1u, __ATOMIC_RELEASE);
	WAIT_FOR(guard_monitor == 252u, 2000);
	CHECK(guard_monitor == 252u && guard_attenuation == 280u,
	    "stopped volume change updated guard_monitor=%u att=%u", guard_monitor, guard_attenuation);

	/* Darwin plays: speaker_start() must observe guard_monitor already armed at 252 */
	CHECK(darwin_sink(frames, 2) == 2 && last_sound_us != 0, "Darwin plays");
	WAIT_FOR(logged("the amplifiers are up"), 2000);
	CHECK(guard_monitor_at_start == 252u, "guard_monitor already 252 at speaker_start(): %u", guard_monitor_at_start);

	/* Turning volume DOWN while playing: guard_monitor must tighten BEFORE speaker_volume() */
	darwin_below = 80u;                     /* 240 + 80 = 320 -> 292 eighths digital residual */
	__atomic_store_n(&darwin_generation, 2u, __ATOMIC_RELEASE);
	WAIT_FOR(guard_monitor == 292u && tfa_stub_digital_below == 292u, 2000);
	CHECK(guard_monitor_at_vol == 292u, "turning down raised guard_monitor BEFORE speaker_volume(): %u", guard_monitor_at_vol);

	/* Turning volume UP while playing: speaker_volume() runs BEFORE guard_monitor decreases */
	darwin_below = 0u;                      /* 240 + 0 = 240 -> 212 eighths digital residual */
	__atomic_store_n(&darwin_generation, 3u, __ATOMIC_RELEASE);
	WAIT_FOR(guard_monitor == 212u && tfa_stub_digital_below == 212u, 2000);
	CHECK(guard_monitor_at_vol == 292u, "turning up kept tighter guard_monitor during speaker_volume(): %u", guard_monitor_at_vol);

	stopping = true;
	pthread_join(thread, NULL);
}

/*
 * Silent idle GPR/APR feeder pause (sound_idle_pause=1 default) and clean resume:
 * - When quiet for > QUIET_BEFORE_OFF_US and amps/guard are off, feeder parks returned periods
 *   instead of sending continuous silent 20 ms writes at 50 Hz.
 * - Pure silence writes from Darwin while paused are dropped without filling ring[] or waking DSP.
 * - First non-silent write immediately wakes feeder_thread, which queues RESUME_LEAD_PERIODS (4)
 *   silent lead-in periods first (preserving real frames in ring[]) and then feeds real audio.
 * - sound_idle_pause=0 disables pausing and restores continuous silent feeding.
 */
static void
silent_idle_pause_and_resume(void)
{
	static int16_t periods[PERIODS * 4096 / 2] __attribute__((aligned(4096)));
	const int16_t quiet[4] = { 0, 0, 4, -4 };
	const int16_t loud[4] = { 1200, -1200, 1500, -1500 };
	thread_t thread;

	buffer = (vm_offset_t)periods;
	CHECK(WATCH_IDLE_WAIT_MS == 250u && sound_idle_pause == 1u,
	    "WATCH_IDLE_WAIT_MS=%u sound_idle_pause=%u", WATCH_IDLE_WAIT_MS, sound_idle_pause);

	/* Pure helper checks */
	guard_on = false;
	last_sound_us = 0;
	CHECK(feeder_should_pause(now_us()), "pauses when silent and guard_on=false");
	guard_on = true;
	CHECK(!feeder_should_pause(now_us()), "never pauses while guard_on=true");
	guard_on = false;
	last_sound_us = now_us();
	CHECK(!feeder_should_pause(last_sound_us), "never pauses with recent sound");
	sound_idle_pause = 0u;
	CHECK(!feeder_should_pause(last_sound_us + QUIET_BEFORE_OFF_US + 1000000ull),
	    "sound_idle_pause=0 disables silent pause");
	sound_idle_pause = 1u;

	/* Start feeder while silent: initial PERIODS are sent, then once DSP returns them they stay parked */
	last_sound_us = 0;
	writes_sent = 0;
	feeder_runs = true;
	CHECK(kernel_thread_start(feeder_thread, NULL, &thread) == KERN_SUCCESS, "feeder started");
	thread_deallocate(thread);
	WAIT_FOR(writes_sent == PERIODS, 2000);
	CHECK(writes_sent == PERIODS, "initial %u periods primed (sent=%u)", PERIODS, writes_sent);

	/* Simulate DSP returning all PERIODS buffers -> feeder must park them and enter feeder_paused */
	__atomic_or_fetch(&returned, (1u << PERIODS) - 1u, __ATOMIC_ACQ_REL);
	thread_wakeup((event_t)&returned);
	WAIT_FOR(__atomic_load_n(&feeder_paused, __ATOMIC_ACQUIRE), 2000);
	CHECK(__atomic_load_n(&feeder_paused, __ATOMIC_ACQUIRE), "feeder entered paused state on sustained silence");
	usleep(50000);
	CHECK(writes_sent == PERIODS, "zero extra silent writes while paused (sent=%u)", writes_sent);

	/* Pure silence from Darwin while paused must NOT fill ring[] or wake the feeder */
	CHECK(darwin_sink(quiet, 2) == 2 && ring_head == ring_tail &&
	    __atomic_load_n(&feeder_paused, __ATOMIC_ACQUIRE),
	    "silent darwin_sink write dropped cleanly while paused");

	/* First non-silent Darwin write wakes feeder immediately: queues 4 silent lead-in periods + 1 audio period */
	fed_frames = 0;
	CHECK(darwin_sink(loud, 2) == 2 && ring_head - ring_tail == 2u, "loud frames buffered in ring");
	WAIT_FOR(!__atomic_load_n(&feeder_paused, __ATOMIC_ACQUIRE) && writes_sent >= PERIODS + RESUME_LEAD_PERIODS, 2000);
	CHECK(!__atomic_load_n(&feeder_paused, __ATOMIC_ACQUIRE), "feeder exited paused state on non-silent audio");
	/* Lead-in silent periods must NOT have consumed our 2 real frames yet (until ring reaches PERIOD_FRAMES or DSP returns a lead-in period) */
	CHECK(writes_sent == PERIODS + RESUME_LEAD_PERIODS && fed_frames == 0u && ring_head - ring_tail == 2u,
	    "queued %u silent lead-in periods preserving real audio frames (sent=%u fed=%llu ring=%u)",
	    RESUME_LEAD_PERIODS, writes_sent, (unsigned long long)fed_frames, ring_head - ring_tail);

	/* Returning one lead-in period lets feeder drain the buffered real audio frames */
	__atomic_or_fetch(&returned, 1u, __ATOMIC_ACQ_REL);
	thread_wakeup((event_t)&returned);
	WAIT_FOR(fed_frames == 2u, 2000);
	CHECK(fed_frames == 2u && writes_sent == PERIODS + RESUME_LEAD_PERIODS + 1u,
	    "real audio frames drained on next period after lead-in (fed=%llu sent=%u)",
	    (unsigned long long)fed_frames, writes_sent);

	stopping = true;
	thread_wakeup((event_t)&returned);
	WAIT_FOR(!feeder_runs, 2000);
	CHECK(!feeder_runs, "feeder stopped cleanly");
}

/*
 * Pause-entry race regression: a non-silent darwin_sink() write arriving concurrently while
 * feeder_thread is entering pause MUST bump sound_seq before publishing ring_head so pause-entry
 * drain aborts without advancing ring_tail, preserving 100% of real audio frames.
 */
static void
pause_entry_race_preserves_audio(void)
{
	static int16_t periods[PERIODS * 4096 / 2] __attribute__((aligned(4096)));
	const int16_t quiet[8] = { 0, 0, 2, -2, 0, 0, 4, -4 };
	const int16_t loud[8] = { 1200, -1200, 1500, -1500, 1800, -1800, 2100, -2100 };
	thread_t thread;

	buffer = (vm_offset_t)periods;
	guard_on = false;
	sound_idle_pause = 1u;
	__atomic_store_n(&last_sound_us, 0ull, __ATOMIC_RELEASE);
	__atomic_store_n(&sound_seq, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&ring_head, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&ring_tail, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&feeder_paused, false, __ATOMIC_RELEASE);

	/* 1. Deterministic pause-entry race: non-silent write arrives between seq0 snapshot and drain check */
	CHECK(darwin_sink(quiet, 4) == 4 && __atomic_load_n(&sound_seq, __ATOMIC_ACQUIRE) == 0u,
	    "silent write does not advance sound_seq");
	uint32_t seq0 = __atomic_load_n(&sound_seq, __ATOMIC_ACQUIRE);
	CHECK(feeder_should_pause(now_us()), "feeder eligible to pause before concurrent non-silent write");
	CHECK(darwin_sink(loud, 4) == 4, "concurrent non-silent write enters ring");
	CHECK(__atomic_load_n(&sound_seq, __ATOMIC_ACQUIRE) == seq0 + 1u,
	    "non-silent write incremented sound_seq (%u -> %u)", seq0, __atomic_load_n(&sound_seq, __ATOMIC_ACQUIRE));
	CHECK(!feeder_try_enter_pause(seq0), "pause entry aborts when non-silent write raced");
	CHECK(!__atomic_load_n(&feeder_paused, __ATOMIC_ACQUIRE) &&
	    __atomic_load_n(&ring_tail, __ATOMIC_ACQUIRE) == 0u &&
	    __atomic_load_n(&ring_head, __ATOMIC_ACQUIRE) == 8u,
	    "zero frames discarded on concurrent non-silent write (paused=%u tail=%u head=%u)",
	    __atomic_load_n(&feeder_paused, __ATOMIC_ACQUIRE),
	    __atomic_load_n(&ring_tail, __ATOMIC_ACQUIRE),
	    __atomic_load_n(&ring_head, __ATOMIC_ACQUIRE));

	/* Even if last_sound_us were stale/0 (clock skew), sound_seq mismatch still prevents draining real frames */
	__atomic_store_n(&last_sound_us, 0ull, __ATOMIC_RELEASE);
	CHECK(!feeder_try_enter_pause(seq0), "sound_seq mismatch alone aborts pause-entry drain");
	CHECK(!__atomic_load_n(&feeder_paused, __ATOMIC_ACQUIRE) &&
	    __atomic_load_n(&ring_tail, __ATOMIC_ACQUIRE) == 0u,
	    "ring_tail still untouched under stale last_sound_us");

	/* 2. Pure silent write (sound_seq unchanged) DOES drain cleanly when entering pause */
	__atomic_store_n(&ring_tail, __atomic_load_n(&ring_head, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
	uint32_t seq_quiet = __atomic_load_n(&sound_seq, __ATOMIC_ACQUIRE);
	CHECK(darwin_sink(quiet, 4) == 4 && __atomic_load_n(&sound_seq, __ATOMIC_ACQUIRE) == seq_quiet,
	    "silent frames queued without bumping sound_seq");
	CHECK(feeder_try_enter_pause(seq_quiet), "pure silence enters pause cleanly");
	CHECK(__atomic_load_n(&feeder_paused, __ATOMIC_ACQUIRE) &&
	    __atomic_load_n(&ring_tail, __ATOMIC_ACQUIRE) == __atomic_load_n(&ring_head, __ATOMIC_ACQUIRE),
	    "silent frames drained on clean pause entry");

	/* 3. Concurrent multi-threaded pause-entry cycles with feeder_thread: zero real audio frames lost */
	__atomic_store_n(&feeder_paused, false, __ATOMIC_RELEASE);
	__atomic_store_n(&ring_head, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&ring_tail, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&last_sound_us, 0ull, __ATOMIC_RELEASE);
	fed_frames = 0;
	writes_sent = 0;
	stopping = false;
	feeder_runs = true;
	CHECK(kernel_thread_start(feeder_thread, NULL, &thread) == KERN_SUCCESS, "feeder started for race stress");
	thread_deallocate(thread);
	WAIT_FOR(writes_sent == PERIODS, 2000);

	uint64_t total_loud = 0;
	for (unsigned iter = 0; iter < 25; iter++) {
		/* Force feeder toward pause entry, then race a non-silent darwin_sink() write against it */
		__atomic_store_n(&last_sound_us, 0ull, __ATOMIC_RELEASE);
		__atomic_or_fetch(&returned, (1u << PERIODS) - 1u, __ATOMIC_ACQ_REL);
		thread_wakeup((event_t)&returned);
		if (iter % 2 == 0) {
			usleep(200);
		}
		uint32_t wrote = darwin_sink(loud, 4);
		CHECK(wrote == 4u, "iter %u wrote 4 loud frames", iter);
		total_loud += wrote;

		/* Wait until feeder is active and return a period to drain the newly written loud frames */
		WAIT_FOR(!__atomic_load_n(&feeder_paused, __ATOMIC_ACQUIRE), 1000);
		__atomic_or_fetch(&returned, 1u, __ATOMIC_ACQ_REL);
		thread_wakeup((event_t)&returned);
		WAIT_FOR(fed_frames >= total_loud, 1000);
		CHECK(fed_frames == total_loud,
		    "iter %u: zero loud frames discarded (fed=%llu expected=%llu)",
		    iter, (unsigned long long)fed_frames, (unsigned long long)total_loud);
	}

	stopping = true;
	thread_wakeup((event_t)&returned);
	WAIT_FOR(!feeder_runs, 2000);
	CHECK(!feeder_runs, "feeder stopped cleanly after race stress");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); unsigned cases; } scenarios[] = {
		{ "the_boards_pins", the_boards_pins, 1 }, { "the_clock_watched_at_the_boards_pins", the_clock_watched_at_the_boards_pins, 1 },
		{ "not_at_the_first_phones", not_at_the_first_phones, 1 }, { "no_frames", no_frames, 1 },
		{ "smmu_set_up", smmu_set_up, 1 }, { "smmu_let_through", smmu_let_through, 1 },
		{ "smmu_left_alone", smmu_left_alone, 8 }, { "smmu_faults_said", smmu_faults_said, 1 },
		{ "the_streams_events", the_streams_events, 1 }, { "the_dsps_answers", the_dsps_answers, 1 },
		{ "darwins_frames_through_the_ring", darwins_frames_through_the_ring, 1 }, { "said_off", said_off, 2 },
		{ "no_amplifiers", no_amplifiers, 1 }, { "the_tone_in_both_channels", the_tone_in_both_channels, 1 },
		{ "sound_in_one_channel", sound_in_one_channel, 1 }, { "decibels_as_text", decibels_as_text, 1 },
		{ "the_guards_line", the_guards_line, 1 }, { "recording_fed_what_is_played", recording_fed_what_is_played, 1 },
		{ "given_up_darwin_not_fed", given_up_darwin_not_fed, 1 },
		{ "given_up_while_a_period_is_guarded", given_up_while_a_period_is_guarded, 1 },
		{ "smmu_taken_meanwhile", smmu_taken_meanwhile, 1 }, { "a_write_not_sent_is_tried_again", a_write_not_sent_is_tried_again, 1 },
		{ "a_write_as_the_watcher_looks", a_write_as_the_watcher_looks, 1 },
		{ "far_under_and_darwin_under_that", far_under_and_darwin_under_that, 1 },
		{ "pins_preserve_egpio", pins_preserve_egpio, 1 },
		{ "smmu_dual_stream", smmu_dual_stream, 1 },
		{ "gpr_graph_and_stream", gpr_graph_and_stream, 1 },
		{ "gpr_fallback_teardown_and_smmu", gpr_fallback_teardown_and_smmu, 1 },
		{ "tfa_startup_and_volume_guard", tfa_startup_and_volume_guard, 1 },
		{ "silent_idle_pause_and_resume", silent_idle_pause_and_resume, 1 },
		{ "pause_entry_race_preserves_audio", pause_entry_race_preserves_audio, 1 },
	};
	char name[64];
	const char *colon;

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
	snprintf(name, sizeof(name), "%s", argv[1]);
	if ((colon = strchr(argv[1], ':')) != NULL) {
		name[colon - argv[1]] = 0;
		setenv("SOUND_CASE", colon + 1, 1);
	}
	board = "phone-keys";
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(name, scenarios[i].name) == 0) {
			if (freopen("/dev/null", "w", stdout) == NULL) {
				return 2;
			}
			scenarios[i].run();
			fprintf(stderr, "%-36s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
