/*
 * Host unit tests for drivers/board/mic_wcd9395.c (SM8850 SoundWire v2.0.2 + WCD9395).
 *
 * Covers:
 *   (a) mode0_off: mic=0 / omitted performs zero MMIO or GPR activity.
 *   (b) mode1_ro_probe: mic=1 requests PRM votes on disjoint host port 0x2012, performs strictly
 *       read-only inspection (ZERO MMIO writes), verifies 0x02020000 version + WCD9395 dev ID
 *       0x000e01170223, and releases all PRM votes cleanly when sound=0.
 *   (c) mode1_preserves_lpass_when_sound_active: mic=1 with sound=4 releases tx_core_clk,
 *       va_core_clk, and HW_CORE=2 (DCODEC), while NEVER releasing HW_CORE=1 (LPASS).
 *   (d) mode2_swr_v2_scp_id_with_reset: mic=2 configures LPI TLMM pins 0,1,2,14 with bit-11 slew,
 *       enables va-macro fs-gen, pulses TLMM GPIO 161 reset (when slave not already attached),
 *       enumerates WCD9395 on swr2, reads SCP ID (0x0050..0x0055) via v2.0.2 FIFO
 *       (0x5024/0x5040/0x5050), and cleanly restores all hardware state.
 *   (e) mode2_skips_reset_when_already_attached: mic=2 skips TLMM GPIO 161 reset pulse when
 *       slave 0x000e01170223 is already attached, still reads SCP ID via v2.0.2 FIFO.
 *   (f) mode2_refuses_legacy_hw_version: mic=2 refuses and aborts with zero MMIO writes when
 *       SWRM_COMP_HW_VERSION < 0x02000000.
 *   (g) quiesce_cleanliness: non-sleeping hakios_mic_wcd9395_quiesce() restores swr2/va-macro/LPI
 *       pins with zero GPR traffic and zero touches to swr3/swr4/TFA9866/MI2S GPIOs.
 *   (h) mode3_capture_selftest: mic=3 configures WCD9395 analog bias + MICBIAS1 (2.7 V) + AMIC1 +
 *       ADC1, swr2 v2.0.2 DP Master Port 2 bank0/bank1 + broadcast bank switch, va-macro DEC0
 *       (unmute @ 200 ms, HPF settle @ 300 ms), and AudioReach GPR capture graph on disjoint
 *       ports/IIDs/tokens, computes non-zero RMS/peak/DC from 56-byte RD_DONE_V2 completions,
 *       and cleanly tears everything down in reverse order.
 *   (i) mode4_darwin_dev_ring: mic=4 registers /dev/hakios-mic, starts capture on open, returns 0
 *       before RING_KEEP priming, delivers exact PCM frames via fake_dev_pread once primed,
 *       handles ring overflow by skipping to RING_KEEP, tears down on close, and cleans up
 *       devfs + ring on hakios_mic_wcd9395_dsp_down() with zero leaks.
 *   (j) mode4_quiesce_while_active: hakios_mic_wcd9395_quiesce() during active mic=4 capture
 *       sends zero GPR packets and cleanly restores VA DEC0, swr2, va-macro fs-gen, and LPI pins.
 *
 *   mic_wcd9395_test SCENARIO
 */
#include "fakekernel.h"
#include <unistd.h>

extern char log_text[];

/* ---- mock MMIO memory + strict safety tracker ----------------------------------------------------- */

#define MMIO_MAX 8192
static struct { uint64_t addr; uint32_t val; } mmio_cells[MMIO_MAX];
static unsigned mmio_cell_count;

struct mmio_op {
	uint64_t addr;
	uint32_t val;
	bool is_write;
};
static struct mmio_op mmio_log[MMIO_MAX];
static unsigned mmio_log_count;
static unsigned mmio_read_count;
static unsigned mmio_write_count;
static bool forbidden_touched;

static const uint32_t TLMM_BASE   = 0x0f100000u;
static const uint32_t WAKEUP_ADDR = 0x0f1a4008u;
static const uint32_t LPI_BASE    = 0x07760000u;
static const uint32_t VA_BASE     = 0x07660000u;
static const uint32_t TX_BASE     = 0x06ae0000u;
static const uint32_t SWR2_BASE   = 0x07630000u;
static const uint32_t SWR3_BASE   = 0x06ab0000u;
static const uint32_t SWR4_BASE   = 0x06ca0000u;

static bool
addr_is_forbidden(uint64_t addr)
{
	/* swr3 (haptics) and swr4 (Bluetooth) */
	if ((addr >= SWR3_BASE && addr < SWR3_BASE + 0x10000u) ||
	    (addr >= SWR4_BASE && addr < SWR4_BASE + 0x10000u)) {
		return true;
	}
	/* TFA9866 / PRI MI2S TLMM GPIOs: 2, 80, 83, 122..125, 160 */
	if (addr >= TLMM_BASE && addr < TLMM_BASE + 0x100000u) {
		uint32_t pin = (uint32_t)((addr - TLMM_BASE) / 0x1000u);
		if (pin == 2u || pin == 80u || pin == 83u ||
		    (pin >= 122u && pin <= 125u) || pin == 160u) {
			return true;
		}
	}
	return false;
}

static uint32_t *
mmio_cell(uint64_t addr)
{
	for (unsigned i = 0; i < mmio_cell_count; i++) {
		if (mmio_cells[i].addr == addr) {
			return &mmio_cells[i].val;
		}
	}
	if (mmio_cell_count >= MMIO_MAX) {
		abort();
	}
	mmio_cells[mmio_cell_count].addr = addr;
	mmio_cells[mmio_cell_count].val = 0;
	return &mmio_cells[mmio_cell_count++].val;
}

/* ---- mock SWR v2.0.2 controller ------------------------------------------------------------------- */

static struct {
	bool modelled;
	bool link_on_enable;
	uint8_t attach_dev;
	bool legacy_v1_touched;
	bool v2_fifo_used;
	bool va_swr_reset_seen;
	bool hpf1_held_at_bank_switch;
	bool wrote_3581;
	uint32_t rd_fifo_word;
	bool rd_fifo_ready;
	uint8_t slave_regs[16][0x4000];
	uint8_t ever_written[16][0x4000];
	unsigned v2_rd_cmds;
	unsigned v2_rd_fifos;
	unsigned v2_wr_cmds;
	unsigned bank_switches;
} swr2_model;

static bool
swr2_va_clk_ready(void)
{
	uint32_t swr_ctl = *mmio_cell(VA_BASE + 0x008u);

	return (swr_ctl & 0x3u) == 0x1u; /* SWR_CLK_EN=1, SWR_RESET=0 */
}

static bool
swr2_off_is_legacy_v1_only(uint32_t off, bool is_write)
{
	/* Legacy v1.3 IRQ regs (0x0200..0x0230), v1.3 per-EE FIFO regs (0x0300,0x0304,0x030c,0x0318),
	 * v1.x MCP_BUS_CTRL (0x1044), and invalid v2 offsets (0x5028 write, 0x5030).
	 * Note: 0x0308 (CMD_FIFO_CMD) and 0x0314 (CMD_FIFO_CFG) are shared across v1.x and v2.0.2. */
	if (off >= 0x0200u && off <= 0x0230u) {
		return true;
	}
	if (off == 0x0300u || off == 0x0304u || off == 0x030cu || off == 0x0318u || off == 0x1044u) {
		return true;
	}
	if ((off == 0x5028u && is_write) || off == 0x5030u) {
		return true;
	}
	return false;
}

static bool
swr2_model_rd(uint64_t addr, uint32_t *out)
{
	uint32_t off;

	if (!swr2_model.modelled || addr < SWR2_BASE || addr >= SWR2_BASE + 0x10000u) {
		return false;
	}
	off = (uint32_t)(addr - SWR2_BASE);
	if (swr2_off_is_legacy_v1_only(off, false)) {
		swr2_model.legacy_v1_touched = true;
	}
	switch (off) {
	case 0x5050u: /* SWRM_V2_CMD_FIFO_STATUS */
		swr2_model.v2_fifo_used = true;
		*out = swr2_model.rd_fifo_ready ? (1u << 16) : 0u;
		return true;
	case 0x5040u: /* SWRM_V2_CMD_FIFO_RD_FIFO */
		swr2_model.v2_fifo_used = true;
		swr2_model.v2_rd_fifos++;
		*out = swr2_model.rd_fifo_word;
		swr2_model.rd_fifo_ready = false;
		return true;
	default:
		return false;
	}
}

static void
swr2_maybe_link_up(void)
{
	if (swr2_model.link_on_enable &&
	    swr2_va_clk_ready() &&
	    *mmio_cell(SWR2_BASE + 0x0018u) == 1u && /* LINK_MANAGER_EE == CPU1 */
	    *mmio_cell(SWR2_BASE + 0x0004u) == 3u && /* COMP_CFG == enable + pulse */
	    *mmio_cell(SWR2_BASE + 0x5060u) == 1u) { /* V2_CLK_CTRL == CLK_START */
		*mmio_cell(SWR2_BASE + 0x5064u) = 1u; /* V2_LINK_STATUS = up */
		if (swr2_model.attach_dev != 0) {
			uint8_t d = swr2_model.attach_dev;
			*mmio_cell(SWR2_BASE + 0x0530u + 8u * d) = 0x01170223u;
			*mmio_cell(SWR2_BASE + 0x0534u + 8u * d) = 0x0000000eu;
			*mmio_cell(SWR2_BASE + 0x1090u) = 1u << (2u * d);
		}
	}
}

static void
swr2_model_wr(uint64_t addr, uint32_t val)
{
	uint32_t off;

	if (!swr2_model.modelled) {
		return;
	}
	if (addr == VA_BASE + 0x008u) {
		if ((val & 0x2u) != 0) {
			swr2_model.va_swr_reset_seen = true;
		}
		return;
	}
	if (addr < SWR2_BASE || addr >= SWR2_BASE + 0x10000u) {
		return;
	}
	off = (uint32_t)(addr - SWR2_BASE);
	if (swr2_off_is_legacy_v1_only(off, true)) {
		swr2_model.legacy_v1_touched = true;
	}
	switch (off) {
	case 0x101cu: /* SWRM_MCP_FRAME_CTRL_BANK0 */
	case 0x105cu: /* SWRM_MCP_FRAME_CTRL_BANK1 */
		/* Model live SM8850 silicon: without VA_SWR_CONTROL clk enabled & reset clear,
		 * SWR core-domain writes do not latch and read back 0. */
		*mmio_cell(addr) = swr2_va_clk_ready() ? (val & 0x00ff07ffu) : 0u;
		break;
	case 0x0004u: /* COMP_CFG */
		if (val == 0u) {
			*mmio_cell(SWR2_BASE + 0x5064u) = 0u;
		} else {
			swr2_maybe_link_up();
		}
		break;
	case 0x5060u: /* SWRM_V2_CLK_CTRL */
		if (val == 0u) {
			*mmio_cell(SWR2_BASE + 0x5064u) = 0u;
		} else {
			swr2_maybe_link_up();
		}
		break;
	case 0x5020u: /* SWRM_V2_CMD_FIFO_WR_CMD */
	{
		uint16_t reg = (uint16_t)(val & 0xffffu);
		uint8_t dev = (uint8_t)((val >> 20) & 0xfu);
		uint8_t byte = (uint8_t)((val >> 24) & 0xffu);

		swr2_model.v2_fifo_used = true;
		swr2_model.v2_wr_cmds++;
		if (dev == 0xfu) {
			if (reg < 0x4000u) {
				for (unsigned d = 1u; d <= 11u; d++) {
					swr2_model.slave_regs[d][reg] = byte;
					swr2_model.ever_written[d][reg] |= byte;
				}
			}
			if (reg == 0x0060u || reg == 0x0070u) {
				uint32_t new_bank = (reg == 0x0070u) ? 1u : 0u;
				if (swr2_model.bank_switches == 0u && swr2_model.attach_dev != 0u) {
					swr2_model.hpf1_held_at_bank_switch =
					    (swr2_model.slave_regs[swr2_model.attach_dev][0x300fu] & 0x40u) != 0u;
				}
				*mmio_cell(SWR2_BASE + 0x104cu) =
				    (*mmio_cell(SWR2_BASE + 0x104cu) & ~1u) | new_bank;
				swr2_model.bank_switches++;
			}
		} else if (reg < 0x4000u) {
			swr2_model.slave_regs[dev][reg] = byte;
			swr2_model.ever_written[dev][reg] |= byte;
			if (reg == 0x3581u) {
				swr2_model.wrote_3581 = true;
			}
		}
		break;
	}
	case 0x5024u: /* SWRM_V2_CMD_FIFO_RD_CMD */
	{
		uint16_t reg = (uint16_t)(val & 0xffffu);
		uint8_t id = (uint8_t)((val >> 16) & 0xfu);
		uint8_t dev = (uint8_t)((val >> 20) & 0xfu);
		uint8_t byte = (reg < 0x4000u) ? swr2_model.slave_regs[dev][reg] : 0u;

		swr2_model.v2_fifo_used = true;
		swr2_model.v2_rd_cmds++;
		swr2_model.rd_fifo_word = ((uint32_t)id << 8) | byte;
		swr2_model.rd_fifo_ready = true;
		break;
	}
	default:
		break;
	}
}

uint32_t
hakios_test_rd(vm_offset_t address)
{
	uint32_t val;

	if (addr_is_forbidden(address)) {
		forbidden_touched = true;
	}
	val = swr2_model_rd(address, &val) ? val : *mmio_cell(address);
	mmio_read_count++;
	if (mmio_log_count < MMIO_MAX) {
		mmio_log[mmio_log_count++] = (struct mmio_op){ address, val, false };
	}
	return val;
}

void
hakios_test_wr(vm_offset_t address, uint32_t value)
{
	if (addr_is_forbidden(address)) {
		forbidden_touched = true;
	}
	*mmio_cell(address) = value;
	swr2_model_wr(address, value);
	mmio_write_count++;
	if (mmio_log_count < MMIO_MAX) {
		mmio_log[mmio_log_count++] = (struct mmio_op){ address, value, true };
	}
}

vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size __unused) { return phys; }

/* ---- include driver under test -------------------------------------------------------------------- */

#pragma GCC diagnostic ignored "-Wformat"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#define KERNEL 1
#define HAKIOS_MMIO_TEST 1
#include "board/board.c"
#include "board/mic_wcd9395.c"
#undef printf

/* ---- mock ADSP GPR + PRM + APM + shared DMA responder --------------------------------------------- */

struct gpr_call {
	uint32_t src_port, dst_port, opcode;
	uint32_t param_id, arg0, arg1, arg2;
};

#define GPR_LOG_MAX 256
static struct gpr_call gpr_log[GPR_LOG_MAX];
static unsigned gpr_log_count;
static bool mock_gpr_ready = true;
static bool registered_mic_hooks;

static uint8_t mock_dsp_mem[65536];
static const uint64_t MOCK_DSP_IOVA = 0x180000000ull;
static bool mock_mem_busy;
static unsigned mock_mem_gets, mock_mem_puts;
static hakios_gpr_events_t mock_gpr_ev2;
static bool mock_recording_mic;
static unsigned mock_rec_frames;

static uint32_t mock_map_handle = 0x55aa1234u;
static bool mock_mapped;
static unsigned mock_map_count, mock_unmap_count;
static unsigned mock_graph_open_count, mock_set_cfg_count;
static unsigned mock_prepare_count, mock_start_count, mock_stop_count, mock_close_count;
static unsigned mock_rd_cmds;
static bool mock_saw_disjoint_graph;
static bool mock_saw_va_tx0_cfg;
static bool mock_saw_pcm_cnv_cfg;
static bool mock_rd_ramp_mode;
static uint32_t mock_sample_seq;
static unsigned mock_rd_pace_us;

static const int16_t mock_sine_48[48] = {
	0, 1044, 2070, 3061, 3999, 4869, 5656, 6347, 6928, 7391, 7727, 7931,
	8000, 7931, 7727, 7391, 6928, 6347, 5656, 4869, 3999, 3061, 2070, 1044,
	0, -1044, -2070, -3061, -3999, -4869, -5656, -6347, -6928, -7391, -7727, -7931,
	-8000, -7931, -7727, -7391, -6928, -6347, -5656, -4869, -3999, -3061, -2070, -1044,
};

bool
hakios_audio_dsp_memory(uintptr_t *memory, uint64_t *dsp_address, uint32_t *bytes)
{
	if (mock_mem_busy) {
		return false;
	}
	mock_mem_busy = true;
	mock_mem_gets++;
	*memory = (uintptr_t)mock_dsp_mem;
	*dsp_address = MOCK_DSP_IOVA;
	*bytes = sizeof(mock_dsp_mem);
	return true;
}

void
hakios_audio_dsp_memory_put(void)
{
	if (mock_mem_busy) {
		mock_mem_busy = false;
		mock_mem_puts++;
	}
}

void
hakios_adsp_gpr_events_second(hakios_gpr_events_t handler)
{
	mock_gpr_ev2 = handler;
}

bool
hakios_audio_recording_mic(void)
{
	return mock_recording_mic;
}

void
hakios_audio_record_fed(const int16_t *frames __unused, uint32_t count)
{
	mock_rec_frames += count;
}

bool
hakios_adsp_gpr_ready(void)
{
	return mock_gpr_ready;
}

bool
hakios_adsp_gpr(uint32_t src_port, uint32_t dest_port, uint32_t token, uint32_t opcode,
    const void *payload, uint32_t length, uint32_t wait_ms __unused, struct hakios_gpr_answer *answer)
{
	const uint32_t *w = (const uint32_t *)payload;

	/* Asynchronous RD_SHMEM_BUFFER_V2 data read */
	if (opcode == 0x0400100bu) {
		uint64_t addr = (uint64_t)w[0] | ((uint64_t)w[1] << 32);
		uint32_t handle = w[2];
		uint32_t bytes = w[3];
		uint64_t off = (addr >= MOCK_DSP_IOVA) ? (addr - MOCK_DSP_IOVA) : sizeof(mock_dsp_mem);

		mock_rd_cmds++;
		if (mock_rd_pace_us > 0u && mock_rd_cmds > 8u) {
			usleep(mock_rd_pace_us);
		}
		if (off + bytes <= sizeof(mock_dsp_mem) && handle == mock_map_handle && mock_gpr_ev2 != NULL) {
			int16_t *dst = (int16_t *)(mock_dsp_mem + off);
			uint32_t frames = bytes / 2u;
			uint32_t rsp[14];

			for (uint32_t i = 0; i < frames; i++) {
				if (mock_rd_ramp_mode) {
					dst[i] = (int16_t)((int32_t)((mock_sample_seq++ % 20000u) + 1u));
				} else {
					/* 1 kHz sine + small +42 DC offset */
					dst[i] = (int16_t)(mock_sine_48[mock_sample_seq++ % 48u] + 42);
				}
			}
			memset(rsp, 0, sizeof(rsp));
			rsp[0] = 0u; /* status = ok */
			rsp[1] = (uint32_t)addr;
			rsp[2] = (uint32_t)(addr >> 32);
			rsp[3] = handle;
			rsp[4] = bytes;
			rsp[5] = mock_rd_cmds * 20000u; /* timestamp lsw (no offset word in SPF V2!) */
			rsp[8] = frames;
			(void)mock_gpr_ev2(dest_port, src_port, 0x05001005u, token, rsp, sizeof(rsp));
		}
		return true;
	}

	{
		uint32_t param_id = (length >= 32u) ? w[5] : 0u;
		uint32_t arg0 = (length >= 36u) ? w[8] : 0u;
		uint32_t arg1 = (length >= 40u) ? w[9] : 0u;
		uint32_t arg2 = (length >= 44u) ? w[10] : 0u;

		if (gpr_log_count < GPR_LOG_MAX) {
			gpr_log[gpr_log_count++] = (struct gpr_call){
				src_port, dest_port, opcode, param_id, arg0, arg1, arg2
			};
		}

		if (opcode == 0x0100100cu) { /* SHARED_MEM_MAP_REGIONS */
			mock_map_count++;
			mock_mapped = true;
		} else if (opcode == 0x0100100du) { /* SHARED_MEM_UNMAP_REGIONS */
			mock_unmap_count++;
			mock_mapped = false;
		} else if (opcode == 0x01001000u) { /* GRAPH_OPEN */
			mock_graph_open_count++;
			if (length >= 448u && w[9] == 0x4003u) {
				mock_saw_disjoint_graph = true;
			}
		} else if (opcode == 0x01001006u) { /* SET_CFG */
			mock_set_cfg_count++;
			if (length >= 16u + 112u && w[4] == 0x6021u && w[19] == 0x08001063u &&
			    w[22] == 3u && w[23] == 1u && w[24] == 1u) {
				mock_saw_va_tx0_cfg = true;
			}
			if (length >= 16u + 48u && w[4] == 0x6022u && w[5] == 0x08001008u) {
				mock_saw_pcm_cnv_cfg = true;
			}
		} else if (opcode == 0x01001001u) {
			mock_prepare_count++;
		} else if (opcode == 0x01001002u) {
			mock_start_count++;
		} else if (opcode == 0x01001003u) {
			mock_stop_count++;
		} else if (opcode == 0x01001004u) {
			mock_close_count++;
		}

		if (answer != NULL) {
			memset(answer, 0, sizeof(*answer));
			answer->src_port = dest_port;
			answer->dest_port = src_port;
			if (opcode == 0x0100100fu) {
				answer->opcode = 0x02001002u;
				answer->length = 8u;
				answer->copied = 8u;
				answer->words[0] = param_id;
				answer->words[1] = 0u;
			} else if (opcode == 0x01001010u) {
				answer->opcode = 0x02001003u;
				answer->length = 8u;
				answer->copied = 8u;
				answer->words[0] = param_id;
				answer->words[1] = 0u;
			} else if (opcode == 0x0100100cu) {
				answer->opcode = 0x02001001u;
				answer->length = 4u;
				answer->copied = 4u;
				answer->words[0] = mock_map_handle;
			} else {
				answer->opcode = 0x02001005u;
				answer->length = 8u;
				answer->copied = 8u;
				answer->words[0] = opcode;
				answer->words[1] = 0u;
			}
		}
	}
	return true;
}

void
hakios_adsp_register_mic(void (*up)(void) __unused, void (*down)(void) __unused, void (*q)(void) __unused)
{
	registered_mic_hooks = (up != NULL && down != NULL && q != NULL);
}

/* ---- test helpers --------------------------------------------------------------------------------- */

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; \
	fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

static unsigned
writes_to(uint64_t addr)
{
	unsigned n = 0;

	for (unsigned i = 0; i < mmio_log_count; i++) {
		if (mmio_log[i].is_write && mmio_log[i].addr == addr) {
			n++;
		}
	}
	return n;
}

static bool
wrote_value(uint64_t addr, uint32_t mask, uint32_t expected)
{
	for (unsigned i = 0; i < mmio_log_count; i++) {
		if (mmio_log[i].is_write && mmio_log[i].addr == addr &&
		    (mmio_log[i].val & mask) == (expected & mask)) {
			return true;
		}
	}
	return false;
}

static int
find_write_idx(uint64_t addr, uint32_t mask, uint32_t expected, unsigned start_idx)
{
	for (unsigned i = start_idx; i < mmio_log_count; i++) {
		if (mmio_log[i].is_write && mmio_log[i].addr == addr &&
		    (mmio_log[i].val & mask) == (expected & mask)) {
			return (int)i;
		}
	}
	return -1;
}

static void
wait_driver_done(void)
{
	for (unsigned i = 0; i < 500 && mic_running; i++) {
		usleep(1000);
	}
}

static struct hakios_board mic_board;

static void
setup_infiniti(const char *args)
{
	board = "phone-keys";
	boot_args = args;
	hakios_board_init();
	mic_board = *hakios_board();
	mic_board.features |= HAKIOS_HAS_MIC_WCD9395;
	mic_board.pins.tlmm = TLMM_BASE;
	mic_board.lpass.va_macro = VA_BASE;
	mic_board.lpass.tx_macro = TX_BASE;
	mic_board.lpass.rx_macro = 0x06ac0000u;
	mic_board.lpass.swr2 = SWR2_BASE;
	mic_board.lpass.swr1 = 0x06ad0000u;
	mic_board.lpass.lpi_tlmm = LPI_BASE;
	mic_board.lpass.wakeup_reg = WAKEUP_ADDR;
	mic_board.mic.wired = true;
	mic_board.mic.codec_reset = 161u;
	found = &mic_board;
	hakios_mic_wcd9395_init();
	CHECK(registered_mic_hooks, "hakios_mic_wcd9395_init must register ADSP mic hooks");
	/* Default pre-existing register state */
	*mmio_cell(TLMM_BASE + 0x1000u * 161u) = 0x00000243u;
	*mmio_cell(TLMM_BASE + 0x1000u * 161u + 4u) = 0x00000003u;
	*mmio_cell(WAKEUP_ADDR) = 0x00000001u;
	*mmio_cell(LPI_BASE + 0x1000u * 0u) = 0x00000000u;
	*mmio_cell(LPI_BASE + 0x1000u * 1u) = 0x00000000u;
	*mmio_cell(LPI_BASE + 0x1000u * 2u) = 0x00000000u;
	*mmio_cell(LPI_BASE + 0x1000u * 14u) = 0x00000000u;
	*mmio_cell(VA_BASE + 0x000u) = 0x00000000u;
	*mmio_cell(VA_BASE + 0x004u) = 0x00000000u;
	*mmio_cell(VA_BASE + 0x008u) = 0x00000000u;
	*mmio_cell(VA_BASE + 0x080u) = 0x00000000u;
	*mmio_cell(SWR2_BASE + 0x0000u) = 0x02020000u; /* SWR v2.0.2 */
	*mmio_cell(SWR2_BASE + 0x0014u) = 0x00020000u; /* Live SM8850 idle COMP_STATUS (bit 17) */
	*mmio_cell(SWR2_BASE + 0x0100u) = 0x00002000u; /* WR FIFO depth = 8 */
}

/* ---- scenarios ------------------------------------------------------------------------------------ */

static void
mode0_off(void)
{
	setup_infiniti("mic=0");
	hakios_mic_wcd9395_dsp_up();
	wait_driver_done();
	CHECK(mmio_read_count == 0, "mode 0 must perform zero MMIO reads (got %u)", mmio_read_count);
	CHECK(mmio_write_count == 0, "mode 0 must perform zero MMIO writes (got %u)", mmio_write_count);
	CHECK(gpr_log_count == 0, "mode 0 must send zero GPR commands (got %u)", gpr_log_count);
	CHECK(!forbidden_touched, "forbidden peripheral touched");
}

static void
mode1_ro_probe(void)
{
	setup_infiniti("mic=1");
	/* Pre-populate swr2 with WCD9395 TX slave on dev 1 */
	*mmio_cell(SWR2_BASE + 0x0014u) = 0x1u;
	*mmio_cell(SWR2_BASE + 0x1090u) = 1u << 2;
	*mmio_cell(SWR2_BASE + 0x0530u + 8u * 1u) = 0x01170223u;
	*mmio_cell(SWR2_BASE + 0x0534u + 8u * 1u) = 0x0000000eu;

	hakios_mic_wcd9395_dsp_up();
	wait_driver_done();

	/* Zero writes anywhere in RO mode */
	CHECK(mmio_write_count == 0, "mode 1 RO probe must perform ZERO MMIO writes (got %u)", mmio_write_count);
	CHECK(mmio_read_count > 0, "mode 1 RO probe must read MMIO registers");
	CHECK(!forbidden_touched, "forbidden peripheral touched");

	/* 4 PRM requests + 4 PRM releases on disjoint host port 0x2012 */
	CHECK(gpr_log_count == 8u, "expected 8 PRM calls (4 req + 4 rel), got %u", gpr_log_count);
	for (unsigned i = 0; i < gpr_log_count; i++) {
		CHECK(gpr_log[i].src_port == 0x2012u, "GPR src_port must be disjoint 0x2012 (got %#x)", gpr_log[i].src_port);
		CHECK(gpr_log[i].dst_port == 2u, "GPR dst_port must be PRM 2 (got %#x)", gpr_log[i].dst_port);
		CHECK(gpr_log[i].arg1 != 0x30du, "SM8850 must NEVER vote non-existent tx_npl_clk 0x30d");
	}
	if (gpr_log_count == 8u) {
		/* Requests */
		CHECK(gpr_log[0].opcode == 0x0100100fu && gpr_log[0].param_id == 0x08001032u && gpr_log[0].arg0 == 1u, "req HW_CORE=1");
		CHECK(gpr_log[1].opcode == 0x0100100fu && gpr_log[1].param_id == 0x08001032u && gpr_log[1].arg0 == 2u, "req HW_CORE=2");
		CHECK(gpr_log[2].opcode == 0x0100100fu && gpr_log[2].param_id == 0x0800102cu && gpr_log[2].arg1 == 0x307u && gpr_log[2].arg2 == 19200000u, "req va_core_clk 0x307");
		CHECK(gpr_log[3].opcode == 0x0100100fu && gpr_log[3].param_id == 0x0800102cu && gpr_log[3].arg1 == 0x30cu && gpr_log[3].arg2 == 19200000u, "req tx_core_clk 0x30c");
		/* Reverse-order releases */
		CHECK(gpr_log[4].opcode == 0x01001010u && gpr_log[4].arg1 == 0x30cu, "rel tx_core_clk");
		CHECK(gpr_log[5].opcode == 0x01001010u && gpr_log[5].arg1 == 0x307u, "rel va_core_clk");
		CHECK(gpr_log[6].opcode == 0x01001010u && gpr_log[6].arg0 == 2u, "rel HW_CORE=2");
		CHECK(gpr_log[7].opcode == 0x01001010u && gpr_log[7].arg0 == 1u, "rel HW_CORE=1");
	}
	CHECK(logged("COMP_HW_VERSION=0x2020000"), "logged COMP_HW_VERSION=0x2020000: %s", log_text);
	CHECK(logged("ID=0x000e01170223 status=1 (WCD9395-TX)"), "logged WCD9395 dev ID: %s", log_text);
}

static void
mode1_preserves_lpass_when_sound_active(void)
{
	setup_infiniti("mic=1 sound=4");
	hakios_mic_wcd9395_dsp_up();
	wait_driver_done();

	CHECK(mmio_write_count == 0, "mode 1 RO must perform zero writes");
	/* 4 requests + only 3 releases (HW_CORE=1 preserved because sound=4 is active!) */
	CHECK(gpr_log_count == 7u, "expected 7 PRM calls (HW_CORE=1 preserved), got %u", gpr_log_count);
	for (unsigned i = 4; i < gpr_log_count; i++) {
		CHECK(!(gpr_log[i].opcode == 0x01001010u && gpr_log[i].param_id == 0x08001032u && gpr_log[i].arg0 == 1u),
		    "must NEVER release HW_CORE=1 while sound=4 is active");
	}
	CHECK(logged("preserving PRM HW_CORE=1 (LPASS) because sound is active"), "logged preservation: %s", log_text);
}

static void
mode2_swr_v2_scp_id_with_reset(void)
{
	const uint8_t scp_bytes[6] = { 0x23, 0x02, 0x17, 0x01, 0x0e, 0x00 };

	setup_infiniti("mic=2");
	swr2_model.modelled = true;
	swr2_model.link_on_enable = true;
	swr2_model.attach_dev = 2u;
	for (unsigned i = 0; i < 6u; i++) {
		swr2_model.slave_regs[2][0x0050u + i] = scp_bytes[i];
	}
	swr2_model.slave_regs[2][0x3401u] = 0x0eu;
	swr2_model.slave_regs[2][0x3402u] = 0x01u;

	hakios_mic_wcd9395_dsp_up();
	wait_driver_done();

	CHECK(!forbidden_touched, "forbidden peripheral touched");
	CHECK(!swr2_model.legacy_v1_touched, "must NEVER touch legacy SWR v1.x or bogus v2 offsets");
	CHECK(swr2_model.v2_fifo_used, "must use SWR v2.0.2 CMD FIFO (0x5024/0x5040/0x5050)");
	CHECK(swr2_model.v2_rd_cmds >= 6u && swr2_model.v2_rd_fifos >= 6u,
	    "expected >=6 v2 FIFO reads, got cmds=%u fifos=%u", swr2_model.v2_rd_cmds, swr2_model.v2_rd_fifos);
	/* LPI TLMM pins 0, 1, 2, 14 configured with bit 11 slew = 1 */
	CHECK(wrote_value(LPI_BASE + 0x1000u * 0u, LPI_CFG_MASK, LPI_CFG_CLK), "LPI pin 0 CLK with bit 11 slew");
	CHECK(wrote_value(LPI_BASE + 0x1000u * 1u, LPI_CFG_MASK, LPI_CFG_DATA), "LPI pin 1 DATA0 with bit 11 slew + bus-hold");
	CHECK(wrote_value(LPI_BASE + 0x1000u * 2u, LPI_CFG_MASK, LPI_CFG_DATA), "LPI pin 2 DATA1 with bit 11 slew + bus-hold");
	CHECK(wrote_value(LPI_BASE + 0x1000u * 14u, LPI_CFG_MASK, LPI_CFG_DATA), "LPI pin 14 DATA2 with bit 11 slew + bus-hold");
	/* VA macro fs-gen + SWR clock/reset writes */
	CHECK(wrote_value(VA_BASE + 0x000u, 0x1u, 0x1u), "VA_MCLK_CONTROL enabled");
	CHECK(wrote_value(VA_BASE + 0x004u, 0x3u, 0x3u), "VA_FS_CNT_CONTROL reset");
	CHECK(wrote_value(VA_BASE + 0x004u, 0x3u, 0x1u), "VA_FS_CNT_CONTROL run");
	CHECK(wrote_value(VA_BASE + 0x080u, 0x2u, 0x2u), "VA_TOP_CFG0 enabled");
	CHECK(swr2_model.va_swr_reset_seen, "VA_SWR_CONTROL (+0x008) must pulse SWR_RESET");
	CHECK(wrote_value(VA_BASE + 0x008u, 0x3u, 0x1u), "VA_SWR_CONTROL (+0x008) enabled with SWR_CLK_EN=1, SWR_RESET=0");
	/* TX macro must remain read-only */
	CHECK(writes_to(TX_BASE + 0x000u) == 0u && writes_to(TX_BASE + 0x008u) == 0u, "tx-macro must stay read-only");
	/* SWRM v2.0.2 exact EE1 init sequence */
	CHECK(wrote_value(SWR2_BASE + 0x101cu, 0x00ff07ffu, 0x002f0008u), "MCP_FRAME_CTRL_BANK0 latched 0x2f0008");
	CHECK(wrote_value(SWR2_BASE + 0x0018u, 0xfu, 0x1u), "LINK_MANAGER_EE set to CPU1 (1)");
	CHECK(wrote_value(SWR2_BASE + 0x0314u, 0xffffffffu, 0x80000003u), "CMD_FIFO_CFG (0x0314) enabled continue-on-ignore");
	CHECK(wrote_value(SWR2_BASE + 0x5004u, 0xffffffffu, 0x1dfdfdu), "V2_INTERRUPT_CPU_EN (0x5004) enabled");
	CHECK(wrote_value(SWR2_BASE + 0x5008u, 0xffffffffu, 0xffffffffu), "V2_INTERRUPT_CLEAR (0x5008) cleared");
	CHECK(wrote_value(SWR2_BASE + 0x5060u, 0x1u, 0x1u), "V2_CLK_CTRL (0x5060) started");
	/* Guarded reset pulse on TLMM GPIO 161 (slave was NOT initially attached) */
	CHECK(writes_to(TLMM_BASE + 0x1000u * 161u + 4u) >= 2u, "TLMM GPIO 161 reset should be pulsed");
	CHECK(writes_to(WAKEUP_ADDR) == 0u, "wakeup reg 0x0f1a4008 must remain read-only");
	/* SCP ID logged */
	CHECK(logged("WCD9395 SCP ID (0x0050..0x0055) = 23 02 17 01 0e 00"), "SCP ID logged: %s", log_text);
	CHECK(logged("stage M2.2 (SWR v2.0.2 enum + SCP ID) complete"), "M2.2 complete: %s", log_text);
	/* Clean restoration on teardown */
	CHECK(*mmio_cell(LPI_BASE + 0x1000u * 0u) == 0u && *mmio_cell(LPI_BASE + 0x1000u * 14u) == 0u,
	    "LPI pins restored after teardown");
	CHECK(*mmio_cell(VA_BASE + 0x000u) == 0u && *mmio_cell(VA_BASE + 0x008u) == 0u && *mmio_cell(VA_BASE + 0x080u) == 0u,
	    "va-macro (including VA_SWR_CONTROL) restored after teardown");
	CHECK(*mmio_cell(SWR2_BASE + 0x0004u) == 0u && *mmio_cell(SWR2_BASE + 0x5060u) == 0u &&
	    *mmio_cell(SWR2_BASE + 0x5004u) == 0u, "swr2 v2 COMP_CFG/CLK_CTRL/IRQ_EN stopped after teardown");
	CHECK(*mmio_cell(TLMM_BASE + 0x1000u * 161u) == 0x243u && *mmio_cell(TLMM_BASE + 0x1000u * 161u + 4u) == 0x3u,
	    "TLMM GPIO 161 restored after teardown");
}

static void
mode2_skips_reset_when_already_attached(void)
{
	setup_infiniti("mic=2");
	swr2_model.modelled = true;
	/* Pre-attached WCD9395 TX slave on dev 1 with v2 link already up */
	*mmio_cell(SWR2_BASE + 0x5064u) = 0x1u;
	*mmio_cell(SWR2_BASE + 0x1090u) = 1u << 2;
	*mmio_cell(SWR2_BASE + 0x0530u + 8u * 1u) = 0x01170223u;
	*mmio_cell(SWR2_BASE + 0x0534u + 8u * 1u) = 0x0000000eu;
	swr2_model.slave_regs[1][0x0050u] = 0x23u;
	swr2_model.slave_regs[1][0x0051u] = 0x02u;
	swr2_model.slave_regs[1][0x0052u] = 0x17u;
	swr2_model.slave_regs[1][0x0053u] = 0x01u;
	swr2_model.slave_regs[1][0x0054u] = 0x0eu;
	swr2_model.slave_regs[1][0x0055u] = 0x00u;

	hakios_mic_wcd9395_dsp_up();
	wait_driver_done();

	CHECK(writes_to(TLMM_BASE + 0x1000u * 161u) == 0u && writes_to(TLMM_BASE + 0x1000u * 161u + 4u) == 0u,
	    "TLMM GPIO 161 must NOT be pulsed when WCD9395 is already attached");
	CHECK(logged("already attached as dev 1 (status=1); skipping gpio161 reset"), "logged skip: %s", log_text);
	CHECK(logged("WCD9395 SCP ID (0x0050..0x0055) = 23 02 17 01 0e 00"), "SCP ID read: %s", log_text);
	CHECK(!forbidden_touched, "forbidden peripheral touched");
}

static void
mode2_refuses_legacy_hw_version(void)
{
	setup_infiniti("mic=2");
	*mmio_cell(SWR2_BASE + 0x0000u) = 0x01070000u; /* Legacy SWR v1.7 < 0x02000000 */
	swr2_model.modelled = true;

	hakios_mic_wcd9395_dsp_up();
	wait_driver_done();

	CHECK(mmio_write_count == 0u, "must perform ZERO MMIO writes when HW version < 0x02000000 (got %u)", mmio_write_count);
	CHECK(logged("REFUSING SWR v2.0.2 writes: swr2 COMP_HW_VERSION=0x1070000"), "logged refusal: %s", log_text);
	CHECK(gpr_log_count == 8u, "all 4 PRM votes must still be cleanly released on refusal (got %u)", gpr_log_count);
	CHECK(!forbidden_touched, "forbidden peripheral touched");
}

static void
quiesce_cleanliness(void)
{
	setup_infiniti("mic=2");
	CHECK(blocks_from_board(), "blocks_from_board");
	swr2_model.modelled = true;
	swr2_model.link_on_enable = true;
	CHECK(lpi_pins_configure(), "lpi_pins_configure");
	CHECK(va_fsgen_on(), "va_fsgen_on");
	CHECK(swr2_master_start(), "swr2_master_start");

	unsigned gpr_before = gpr_log_count;
	hakios_mic_wcd9395_quiesce();

	CHECK(gpr_log_count == gpr_before, "quiesce must send ZERO GPR calls (no sleeping)");
	CHECK(*mmio_cell(SWR2_BASE + 0x0004u) == 0u && *mmio_cell(SWR2_BASE + 0x5060u) == 0u &&
	    *mmio_cell(SWR2_BASE + 0x5004u) == 0u, "quiesce stops swr2 v2 COMP_CFG/CLK_CTRL/IRQ_EN");
	CHECK(*mmio_cell(VA_BASE + 0x000u) == 0u && *mmio_cell(VA_BASE + 0x008u) == 0u &&
	    *mmio_cell(VA_BASE + 0x080u) == 0u, "quiesce restores va-macro (including VA_SWR_CONTROL)");
	CHECK(*mmio_cell(LPI_BASE + 0x1000u * 0u) == 0u && *mmio_cell(LPI_BASE + 0x1000u * 14u) == 0u,
	    "quiesce restores LPI TLMM pins");
	CHECK(!swr2_model.legacy_v1_touched, "quiesce must not touch legacy v1 registers");
	CHECK(!forbidden_touched, "forbidden peripheral touched");
}

static void
mode3_capture_selftest(void)
{
	const uint8_t scp_bytes[6] = { 0x23, 0x02, 0x17, 0x01, 0x0e, 0x00 };

	setup_infiniti("mic=3 mic_secs=1");
	swr2_model.modelled = true;
	swr2_model.link_on_enable = true;
	swr2_model.attach_dev = 1u;
	for (unsigned i = 0; i < 6u; i++) {
		swr2_model.slave_regs[1][0x0050u + i] = scp_bytes[i];
	}
	/* Model OnePlus 15 WCD9395 rev 2.0 (0x3402 == 0x01 -> skip 0x3581) */
	swr2_model.slave_regs[1][0x3401u] = 0x00u;
	swr2_model.slave_regs[1][0x3402u] = 0x01u;
	swr2_model.slave_regs[1][0x3403u] = 0x0eu;
	swr2_model.slave_regs[1][0x3404u] = 0x01u;
	/* Pre-populate VA DEC0 defaults to verify full restore after teardown */
	*mmio_cell(VA_BASE + 0x0d0u) = 0x11u;
	*mmio_cell(VA_BASE + 0x100u) = 0x00u;
	*mmio_cell(VA_BASE + 0x104u) = 0x00u;
	*mmio_cell(VA_BASE + 0x400u) = 0x00u;
	*mmio_cell(VA_BASE + 0x404u) = 0x00u;
	*mmio_cell(VA_BASE + 0x40cu) = 0x05u;
	*mmio_cell(VA_BASE + 0x418u) = 0x00u;

	mock_rd_pace_us = 15000u; /* ~15 ms per period after burst -> ~1.3 s total (settle + 1 s emit) */
	mock_recording_mic = true;

	hakios_mic_wcd9395_dsp_up();
	for (unsigned i = 0; i < 4000u && mic_running; i++) {
		usleep(1000);
	}

	CHECK(!mic_running, "mic=3 worker must finish cleanly");
	CHECK(!forbidden_touched, "forbidden peripheral touched");
	CHECK(!swr2_model.legacy_v1_touched, "must NEVER touch legacy SWR v1.x registers");
	CHECK(swr2_model.v2_wr_cmds > 15u, "expected WCD9395 SWR v2 write commands (got %u)", swr2_model.v2_wr_cmds);
	CHECK(swr2_model.bank_switches >= 2u, "expected SWR2 bank switch on bring-up and teardown (got %u)",
	    swr2_model.bank_switches);

	/* WCD9395 MICBIAS1 (2.7 V = 0x22) + AMIC1 + ADC1 (ADC_NORMAL 4.8 MHz PDM) + 0x30ce init */
	CHECK((swr2_model.ever_written[1][0x30ceu] & 0x12u) == 0x12u,
	    "WCD9395 0x30ce init must set bits 4 and 1 (0x12), got 0x%02x", swr2_model.ever_written[1][0x30ceu]);
	CHECK(!swr2_model.wrote_3581, "WCD9395 rev 2.0 (0x3402==1) must skip 0x3581");
	CHECK((swr2_model.ever_written[1][0x3127u] & 0x07u) == 1u,
	    "WCD9395 TX_NEW_CH12_MUX must select CH1_AMIC1 (1), got 0x%02x", swr2_model.ever_written[1][0x3127u]);
	CHECK((swr2_model.ever_written[1][0x3022u] & 0x7fu) == (0x40u | 0x22u),
	    "WCD9395 ANA_MICB1 must have enabled 2.7 V (0x22 | 0x40), got 0x%02x", swr2_model.ever_written[1][0x3022u]);
	CHECK((swr2_model.ever_written[1][0x300eu] & 0x1fu) == 6u,
	    "WCD9395 ADC1 default gain=6 (+9 dB), got 0x%02x", swr2_model.ever_written[1][0x300eu]);
	CHECK((swr2_model.ever_written[1][0x3410u] & 0x0fu) == 3u,
	    "WCD9395 ADC1 default ADC_NORMAL mode (3 = 4.8 MHz PDM), got 0x%02x", swr2_model.ever_written[1][0x3410u]);
	CHECK(swr2_model.hpf1_held_at_bank_switch,
	    "WCD9395 ANA_TX_CH2 HPF1_INIT (0x40) must remain held across swr2 bank switch");
	CHECK((swr2_model.slave_regs[1][0x300fu] & 0x40u) == 0u,
	    "WCD9395 ANA_TX_CH2 HPF1_INIT must be released during settle/teardown");
	CHECK((swr2_model.slave_regs[1][0x3127u] & 0x07u) == 0u,
	    "WCD9395 TX_NEW_CH12_MUX must be disabled on teardown (got 0x%02x)", swr2_model.slave_regs[1][0x3127u]);
	CHECK((swr2_model.slave_regs[1][0x3022u] & 0xc0u) == 0u,
	    "WCD9395 ANA_MICB1 must be disabled on teardown (got 0x%02x)", swr2_model.slave_regs[1][0x3022u]);
	CHECK((swr2_model.slave_regs[1][0x3001u] & 0xc0u) == 0u,
	    "WCD9395 ANA_BIAS must be disabled on teardown (got 0x%02x)", swr2_model.slave_regs[1][0x3001u]);

	/* 4.8 MHz PDM swr2 framing: master_si=3, slave_si=1 (div2=1) */
	CHECK(wrote_value(SWR2_BASE + 0x1264u, 0xffffffffu, (0x01u << 24) | 3u),
	    "swr2 Master Port 2 bank 1 DP_PORT_CTRL programmed for 4.8 MHz PDM (ch_mask=0x01, master_si=3)");
	CHECK(wrote_value(SWR2_BASE + 0x1268u, 0xffffffffu, 1u),
	    "swr2 Master Port 2 bank 1 DP_PORT_CTRL_2 lane 1");
	CHECK(swr2_model.slave_regs[1][0x0132u] == 1u,
	    "WCD9395 DP1_SAMPLE_CONTROL_1 bank 1 must be slave_si=1 for 4.8 MHz PDM (got %u)",
	    swr2_model.slave_regs[1][0x0132u]);

	/* VA DEC0: ADC_DEFAULT (0), +12 dB digital gain (0x0c), HPF/SEC2 ordering strictly BEFORE unmute */
	CHECK(wrote_value(VA_BASE + 0x100u, 0x0fu, 1u), "VA_ADC_MUX0_CFG0 = SWR_MIC0 (1, Master Port 2 ch0)");
	CHECK(wrote_value(VA_BASE + 0x404u, 0xe6u, (2u << 5) | (0u << 1)),
	    "VA_TX0_PATH_CFG0 = SWR + 150 Hz fast-settle HPF + ADC_DEFAULT (0x40)");
	CHECK(wrote_value(VA_BASE + 0x40cu, 0xffu, 12u),
	    "VA_TX0_VOL_CTL = +12 dB default digital gain (0x0c)");
	{
		int idx_mute_on = find_write_idx(VA_BASE + 0x400u, 0x3fu, 0x34u, 0u);
		int idx_sec2_pulse1 = find_write_idx(VA_BASE + 0x418u, 0x03u, 0x02u, idx_mute_on >= 0 ? (unsigned)idx_mute_on : 0u);
		int idx_sec2_open1 = find_write_idx(VA_BASE + 0x418u, 0x03u, 0x01u, idx_sec2_pulse1 >= 0 ? (unsigned)idx_sec2_pulse1 : 0u);
		int idx_unmute = find_write_idx(VA_BASE + 0x400u, 0x3fu, 0x24u, idx_sec2_open1 >= 0 ? (unsigned)idx_sec2_open1 : 0u);

		CHECK(idx_mute_on >= 0, "VA_TX0_PATH_CTL enabled muted 48 kHz");
		CHECK(idx_sec2_pulse1 > idx_mute_on, "VA_TX0_PATH_SEC2 0x02 pulse after muted enable");
		CHECK(idx_sec2_open1 > idx_sec2_pulse1, "VA_TX0_PATH_SEC2 immediately opened (0x01) while muted");
		CHECK(idx_unmute > idx_sec2_open1, "VA_TX0_PATH_CTL unmute happens strictly AFTER SEC2 open");
	}
	CHECK(logged("HPF1_INIT released (80 ms)"), "HPF1_INIT release logged: %s", log_text);
	CHECK(logged("va-macro DEC0 HPF settled -> 150 Hz (160 ms, still muted)"), "DEC0 HPF settled logged: %s", log_text);
	CHECK(logged("va-macro DEC0 unmuted (220 ms)"), "DEC0 unmuted logged: %s", log_text);
	CHECK(logged("applying 960-sample fade-in"), "960-sample fade-in logged: %s", log_text);
	CHECK(*mmio_cell(VA_BASE + 0x0d0u) == 0x11u && *mmio_cell(VA_BASE + 0x400u) == 0u &&
	    *mmio_cell(VA_BASE + 0x404u) == 0x00u && *mmio_cell(VA_BASE + 0x40cu) == 0x05u,
	    "VA DEC0 registers restored on teardown");

	/* AudioReach GPR capture graph lifecycle & disjoint ports/IIDs */
	CHECK(mock_saw_disjoint_graph, "GRAPH_OPEN used disjoint SG 0x4003");
	CHECK(mock_saw_va_tx0_cfg, "CODEC_DMA_SOURCE configured LPAIF_VA (3), VA_TX0 (1), ch_mask=1");
	CHECK(mock_saw_pcm_cnv_cfg, "PCM_CNV configured 16-bit mono LE");
	CHECK(mock_map_count == 1u && mock_unmap_count == 1u && !mock_mapped,
	    "APM shmem map/unmap balanced (%u/%u)", mock_map_count, mock_unmap_count);
	CHECK(mock_graph_open_count == 1u && mock_prepare_count == 1u && mock_start_count == 1u &&
	    mock_stop_count == 1u && mock_close_count == 1u,
	    "APM graph lifecycle balanced (open=%u prep=%u start=%u stop=%u close=%u)",
	    mock_graph_open_count, mock_prepare_count, mock_start_count, mock_stop_count, mock_close_count);
	CHECK(mock_mem_gets == 1u && mock_mem_puts == 1u && !mock_mem_busy,
	    "shared DSP DMA memory acquired and returned cleanly");
	CHECK(mock_gpr_ev2 == NULL, "second GPR event handler unregistered on teardown");
	CHECK(mock_rec_frames >= 48000u, "rec_sound_mic tap fed >= 48000 frames (got %u)", mock_rec_frames);
	for (unsigned i = 0; i < gpr_log_count; i++) {
		CHECK(gpr_log[i].src_port == 0x2011u || gpr_log[i].src_port == 0x2012u,
		    "control GPR port must be disjoint 0x2011/0x2012 (got 0x%x)", gpr_log[i].src_port);
	}
	CHECK(logged("first RD_DONE_V2 (56 B)"), "logged 56-byte SPF V2 RD_DONE: %s", log_text);
	CHECK(logged("second 1:"), "logged per-second PCM/RMS stats: %s", log_text);
	CHECK(logged("t=1s samples[0..11]: 42 1086 2112 3103 4041 4911 5698 6389 6970 7433 7769 7973"),
	    "logged t=1s 12-sample diagnostic dump: %s", log_text);
	CHECK(logged("dc 40") || logged("dc 41") || logged("dc 42"),
	    "logged expected +40..42 DC offset (960-sample fade-in on period 0): %s", log_text);
	CHECK(logged("peak 8042"), "logged expected 8042 peak (8000 + 42): %s", log_text);
	CHECK(logged("summary:"), "logged overall PCM/RMS/DC summary: %s", log_text);
	CHECK(logged("stage M2.3 (AMIC1 + AudioReach capture self-test) complete"), "M2.3 complete: %s", log_text);
}

static void
mode3_options_and_rev1_init(void)
{
	const uint8_t scp_bytes[6] = { 0x23, 0x02, 0x17, 0x01, 0x0e, 0x00 };

	/* Test pre-2.0 silicon (0x3402 == 0x00 -> writes 0x3581=0x05), ADC_LP fallback (master_si=7, slave_si=3),
	 * digital gain clamp (99 -> 24 = 0x18), analog gain override (10), and 75 Hz HPF switch while STILL MUTED. */
	setup_infiniti("mic=3 mic_secs=1 mic_gain=10 mic_dig_gain=99 mic_adc_mode=5 mic_hpf=1");
	swr2_model.modelled = true;
	swr2_model.link_on_enable = true;
	swr2_model.attach_dev = 1u;
	for (unsigned i = 0; i < 6u; i++) {
		swr2_model.slave_regs[1][0x0050u + i] = scp_bytes[i];
	}
	swr2_model.slave_regs[1][0x3402u] = 0x00u; /* pre-2.0 -> 0x3581 = 0x05 must be written */
	mock_rd_pace_us = 15000u;

	hakios_mic_wcd9395_dsp_up();
	for (unsigned i = 0; i < 4000u && mic_running; i++) {
		usleep(1000);
	}

	CHECK(!mic_running, "worker finished cleanly");
	CHECK(swr2_model.wrote_3581 && swr2_model.slave_regs[1][0x3581u] == 0x05u,
	    "pre-2.0 WCD9395 must write 0x3581 = 0x05");
	CHECK((swr2_model.ever_written[1][0x300eu] & 0x1fu) == 10u, "mic_gain=10 applied");
	CHECK((swr2_model.ever_written[1][0x3410u] & 0x0fu) == 5u, "mic_adc_mode=5 (ADC_LP) applied");
	CHECK(wrote_value(SWR2_BASE + 0x1264u, 0xffffffffu, (0x01u << 24) | 7u),
	    "ADC_LP uses master_si=7");
	CHECK(swr2_model.slave_regs[1][0x0132u] == 3u, "ADC_LP uses slave_si=3");
	CHECK(wrote_value(VA_BASE + 0x404u, 0xe6u, (2u << 5) | (1u << 1)),
	    "ADC_LP uses VA_TX0_PATH_CFG0 ADC_LOW_PWR (0x42)");
	CHECK(wrote_value(VA_BASE + 0x40cu, 0xffu, 24u),
	    "mic_dig_gain=99 clamped safely to +24 dB (0x18)");
	{
		int idx_sec2_open1 = find_write_idx(VA_BASE + 0x418u, 0x03u, 0x01u, 0u);
		int idx_hpf_75 = find_write_idx(VA_BASE + 0x404u, 0x60u, (1u << 5), idx_sec2_open1 >= 0 ? (unsigned)idx_sec2_open1 : 0u);
		int idx_sec2_open2 = find_write_idx(VA_BASE + 0x418u, 0x03u, 0x01u, idx_hpf_75 >= 0 ? (unsigned)idx_hpf_75 : 0u);
		int idx_unmute = find_write_idx(VA_BASE + 0x400u, 0x3fu, 0x24u, idx_sec2_open2 >= 0 ? (unsigned)idx_sec2_open2 : 0u);

		CHECK(idx_hpf_75 > idx_sec2_open1, "mic_hpf=1 switches VA_TX0_PATH_CFG0 to 75 Hz");
		CHECK(idx_sec2_open2 > idx_hpf_75, "VA_TX0_PATH_SEC2 re-opened after 75 Hz switch");
		CHECK(idx_unmute > idx_sec2_open2, "unmute strictly after 75 Hz switch & SEC2 open");
	}
	CHECK(logged("HPF settled -> 75 Hz (160 ms, still muted)"), "mic_hpf=1 switched to 75 Hz: %s", log_text);
	CHECK(!forbidden_touched, "forbidden peripheral touched");
}

static void
mode4_darwin_dev_ring(void)
{
	const uint8_t scp_bytes[6] = { 0x23, 0x02, 0x17, 0x01, 0x0e, 0x00 };
	int16_t buf[960], buf2[960];
	size_t got = 0;

	setup_infiniti("mic=4");
	swr2_model.modelled = true;
	swr2_model.link_on_enable = true;
	swr2_model.attach_dev = 1u;
	for (unsigned i = 0; i < 6u; i++) {
		swr2_model.slave_regs[1][0x0050u + i] = scp_bytes[i];
	}
	swr2_model.slave_regs[1][0x3402u] = 0x01u;
	mock_rd_ramp_mode = true;
	mock_rd_pace_us = 2000u; /* fast 2 ms pacing for ring test */

	hakios_mic_wcd9395_dsp_up();
	/* Wait for /dev/hakios-mic node creation */
	for (unsigned i = 0; i < 500u && mic_devfs_node == NULL; i++) {
		usleep(1000);
	}
	CHECK(mic_devfs_node != NULL, "/dev/hakios-mic created");
	CHECK(mock_graph_open_count == 0u, "capture must stay idle until /dev/hakios-mic is opened");

	/* Read before open/prime returns 0 bytes */
	CHECK(fake_dev_pread("hakios-mic", buf, sizeof(buf), 0, &got) == 0 && got == 0u,
	    "unprimed /dev/hakios-mic read returns 0 bytes (got %zu)", got);

	/* Open /dev/hakios-mic: starts capture path, discards settle periods, then fills ring with fade-in */
	CHECK(fake_dev_open("hakios-mic", FREAD) == 0, "open /dev/hakios-mic");
	for (unsigned i = 0; i < 1500u && __atomic_load_n(&ring_written, __ATOMIC_ACQUIRE) < 2880u; i++) {
		usleep(1000);
	}
	CHECK(__atomic_load_n(&ring_written, __ATOMIC_ACQUIRE) >= 2880u, "ring filled past RING_KEEP after settle");

	/* First 960 emitted frames have the 20 ms linear software fade-in applied (monotonic from near-0 to full scale) */
	memset(buf, 0, sizeof(buf));
	CHECK(fake_dev_pread("hakios-mic", buf, sizeof(buf), 0, &got) == 0 && got == sizeof(buf),
	    "first primed read delivered 1920 bytes (got %zu)", got);
	CHECK(buf[0] >= 0 && buf[0] < buf[480] && buf[480] < buf[959],
	    "first 960 samples ramp smoothly via 20 ms linear fade-in (%d -> %d -> %d)",
	    buf[0], buf[480], buf[959]);

	/* Second 960 emitted frames are unattenuated bit-exact PCM (ramp +1/sample) */
	memset(buf2, 0, sizeof(buf2));
	CHECK(fake_dev_pread("hakios-mic", buf2, sizeof(buf2), 0, &got) == 0 && got == sizeof(buf2),
	    "second primed read delivered 1920 bytes (got %zu)", got);
	CHECK(buf2[0] > 0 && buf2[1] == buf2[0] + 1 && buf2[959] == buf2[0] + 959,
	    "post-fade PCM samples intact (%d, %d, ..., %d)", buf2[0], buf2[1], buf2[959]);

	/* Let ring overflow past RING_MOST (4800 frames) and verify reader skips oldest to RING_KEEP */
	{
		uint64_t target = __atomic_load_n(&ring_written, __ATOMIC_ACQUIRE) + 5760u;
		for (unsigned i = 0; i < 1000u && __atomic_load_n(&ring_written, __ATOMIC_ACQUIRE) < target; i++) {
			usleep(1000);
		}
		CHECK(fake_dev_pread("hakios-mic", buf, sizeof(buf), 0, &got) == 0 && got == sizeof(buf),
		    "post-overflow read delivered 1920 bytes (got %zu)", got);
		CHECK(ring_skipped > 0u, "overflow skipped stale frames (ring_skipped=%llu)",
		    (unsigned long long)ring_skipped);
	}

	/* Close /dev/hakios-mic -> stops capture and tears down hardware cleanly */
	CHECK(fake_dev_close("hakios-mic") == 0, "close /dev/hakios-mic");
	for (unsigned i = 0; i < 1000u && mock_close_count == 0u; i++) {
		usleep(1000);
	}
	CHECK(mock_start_count == 1u && mock_stop_count == 1u && mock_close_count == 1u &&
	    mock_unmap_count == 1u && !mock_mem_busy,
	    "closing /dev/hakios-mic cleanly tears down capture graph and DMA");

	/* Shutdown via hakios_mic_wcd9395_dsp_down() removes /dev/hakios-mic and frees ring (ASan verified) */
	hakios_mic_wcd9395_dsp_down();
	CHECK(!mic_running, "mic=4 worker exited on dsp_down");
	CHECK(mic_devfs_node == NULL && mic_cdev_major < 0 && mic_ring == NULL,
	    "devfs node, cdevsw, and ring buffer freed on dsp_down");
	CHECK(fake_dev_open("hakios-mic", FREAD) == -1, "/dev/hakios-mic unreachable after dsp_down");
	CHECK(!forbidden_touched, "forbidden peripheral touched");
}

static void
mode4_quiesce_while_active(void)
{
	const uint8_t scp_bytes[6] = { 0x23, 0x02, 0x17, 0x01, 0x0e, 0x00 };

	setup_infiniti("mic=4");
	swr2_model.modelled = true;
	swr2_model.link_on_enable = true;
	swr2_model.attach_dev = 1u;
	for (unsigned i = 0; i < 6u; i++) {
		swr2_model.slave_regs[1][0x0050u + i] = scp_bytes[i];
	}
	*mmio_cell(VA_BASE + 0x400u) = 0x00u;
	*mmio_cell(VA_BASE + 0x404u) = 0x40u;
	mock_rd_pace_us = 10000u;

	hakios_mic_wcd9395_dsp_up();
	for (unsigned i = 0; i < 500u && mic_devfs_node == NULL; i++) {
		usleep(1000);
	}
	CHECK(fake_dev_open("hakios-mic", FREAD) == 0, "open /dev/hakios-mic");
	for (unsigned i = 0; i < 1000u && !mic_graph_started; i++) {
		usleep(1000);
	}
	CHECK(mic_graph_started && va_dec0_taken, "capture active before quiesce");

	/* Stop worker thread from issuing new GPRs by simulating panic-path freeze, then call quiesce */
	mock_gpr_ready = false;
	unsigned gpr_before = gpr_log_count;
	hakios_mic_wcd9395_quiesce();
	CHECK(gpr_log_count == gpr_before, "quiesce during active capture must send ZERO GPR packets");
	CHECK(*mmio_cell(VA_BASE + 0x400u) == 0x00u && *mmio_cell(VA_BASE + 0x404u) == 0x40u,
	    "quiesce restores VA DEC0 registers");
	CHECK(*mmio_cell(SWR2_BASE + 0x0004u) == 0u && *mmio_cell(SWR2_BASE + 0x5060u) == 0u,
	    "quiesce stops swr2 v2 master");
	CHECK(*mmio_cell(LPI_BASE + 0x1000u * 0u) == 0u && *mmio_cell(LPI_BASE + 0x1000u * 14u) == 0u,
	    "quiesce restores LPI TLMM pins");

	/* Clean up thread & ring before exit so ASan sees zero leaks */
	hakios_mic_wcd9395_dsp_down();
	CHECK(!forbidden_touched, "forbidden peripheral touched");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "mode0_off", mode0_off },
		{ "mode1_ro_probe", mode1_ro_probe },
		{ "mode1_preserves_lpass_when_sound_active", mode1_preserves_lpass_when_sound_active },
		{ "mode2_swr_v2_scp_id_with_reset", mode2_swr_v2_scp_id_with_reset },
		{ "mode2_skips_reset_when_already_attached", mode2_skips_reset_when_already_attached },
		{ "mode2_refuses_legacy_hw_version", mode2_refuses_legacy_hw_version },
		{ "quiesce_cleanliness", quiesce_cleanliness },
		{ "mode3_capture_selftest", mode3_capture_selftest },
		{ "mode3_options_and_rev1_init", mode3_options_and_rev1_init },
		{ "mode4_darwin_dev_ring", mode4_darwin_dev_ring },
		{ "mode4_quiesce_while_active", mode4_quiesce_while_active },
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
			fprintf(stderr, "%-42s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
