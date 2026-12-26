/*
 * Qualcomm Bluetooth on a QUP GENI UART: power, the UART, H4 identification and, a level further, the controller
 * handed to Darwin (board/bt_host.c: bluetoothd's service, nodes, Skywalk channel and kernel control), H4
 * packets either way through the UART. Before it is handed over it is given the firmware bluetooth { } names, the
 * phone's own patch and configuration (board/bt_qca.h); without them it runs what its ROM has.
 * Wiring and resource names come from bluetooth { } and the SoC file. Register layouts and HCI
 * framing: Linux drivers/tty/serial/qcom_geni_serial.c, drivers/soc/qcom/qcom-geni-se.c,
 * drivers/pinctrl/qcom/pinctrl-spmi-gpio.c and drivers/bluetooth/btqca.{c,h}.
 * Inspect before powering; refuse a non-UART SE, a busy engine, or an unsupported PMIC arbiter.
 * Coexistence busy hook (hakios_bt_uart_busy) credited to melvincarroz/ios-hyper; 100 ms BT_EN discharge
 * window credited to pkr110 bring-up notes.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <pexpert/device_tree.h>
#include <pexpert/pexpert.h>
#include <sys/board/bt.h>
#include <sys/board/input.h>
#include <sys/errno.h>
#include <sys/sysctl.h>

#include "kernel.h"
#include "board.h"
#include "mmio.h"
#include "time.h"
#include "log.h"
#include "cmd_db.h"
#include "spmi.h"
#include "bt_hci.h"
#include "bt_qca.h"
#include "qcom_cc.h"

extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *context, uint32_t intid), void *context);
extern void gic_v3_spi_detach(uint32_t intid);
extern void gic_v3_spi_mask(uint32_t intid);
extern void gic_v3_spi_unmask(uint32_t intid);

static vm_offset_t se, gcc, tlmm, wrapper, db, rsc_base, enable_read, enable_write;
static bool returning, enable_changed, uart_changed, pins_changed, rcg_changed, io_macro_saved, clk_sel_saved;
static bool dfs, irq_attached, kicked;
static volatile bool bringing_up;               /* true while BT_EN pulse + firmware download is active (Wi-Fi coex hook) */
static volatile bool wifi_may_start;            /* boot-arg bt_wifi_early=1: release Wi-Fi once BT_EN + Peri + GETVER pass */
static uint32_t bt_baud_now;                    /* kern.hakios.bt_baud: 0 until handed to Darwin, else active UART baud */
SYSCTL_DECL(_kern_hakios);
SYSCTL_UINT(_kern_hakios, OID_AUTO, bt_baud, CTLFLAG_RD | CTLFLAG_LOCKED, &bt_baud_now, 0,
    "the Bluetooth controller's line: 0 not up yet, else its speed in baud");
static LCK_GRP_DECLARE(bt_uart_lck_grp, "board-bt-uart");
static LCK_MTX_DECLARE(bt_uart_tx_lock, &bt_uart_lck_grp);

/*
 * Wi-Fi coexistence hook (melvincarroz/ios-hyper): board/pcie.c polls this before powering the Wi-Fi half of the
 * shared WCN7861 chip so BT_EN's pulse and Peri/BT firmware download finish cleanly first.
 */
bool hakios_bt_uart_busy(void);
bool
hakios_bt_uart_busy(void)
{
	return __atomic_load_n(&bringing_up, __ATOMIC_ACQUIRE) &&
	    !__atomic_load_n(&wifi_may_start, __ATOMIC_ACQUIRE);
}
static uint32_t rail[8], rf_clock, saved_rcg[5], saved_pins[5], saved_io_macro, saved_clk_sel;
static uint32_t tx_depth_words = 16, s_irq_seen;
static uint32_t source_hz = 7372800u, clock_select, active_sampling = 16, active_baud = 115200u, uart_intid;
static int rx_event;
static uint8_t saved_enable[6];                 /* regs 0x40, 0x41, 0x42, 0x44, 0x45, 0x46 before enable_power_source */
static void
gcc_lock(void)
{
	if (!returning) {
		hakios_gcc_lock();
	}
}

static void
gcc_unlock(void)
{
	if (!returning) {
		hakios_gcc_unlock();
	}
}

static struct hakios_cc gcc_cc = { .name = "gcc", .vote_lock = gcc_lock, .vote_unlock = gcc_unlock };
static struct hakios_cc_journal gcc_votes;      /* the votes clocks_on() added: dropped at cleanup */
static unsigned rails_added;
static bool rf_added;
#define W (&hakios_board()->bluetooth)
#define HAKIOS_TLMM tlmm
#include "tlmm.h"

/* RPMh's shared polling helper must spin, never sleep, when the other cores have been stopped. */
static void
bt_wait_us(uint32_t us)
{
	if (returning) {
		spin_us(us);
	} else {
		sleep_us(us);
	}
}
#define sleep_us bt_wait_us
#include "rpmh.h"
#undef sleep_us

#define SE(r) (se + (r))
#define RCG(r) (gcc + W->clock_source + (r))
#define VOTE (gcc + W->vote_register)
#define START (1u << 27)
#define M_DONE 1u
#define M_ERRORS 0x3300002eu  /* command failure, overrun, illegal command, command abort */
#define M_CANCELLED (1u << 4)
#define M_ABORTED (1u << 5)
#define S_ERRORS 0x3300002eu

static bool
rpmh_write(const uint32_t *address, const uint32_t *data, unsigned count)
{
	const char *problem;

	if (!returning) {
		hakios_rpmh_lock();
	}
	problem = hakios_rpmh_send_rsc(rsc_base, hakios_board()->rpmh.tcs_offset, address, data, count);
	if (!returning) {
		hakios_rpmh_unlock();
	}
	if (problem) {
		hakios_say("bt-uart: RPMh: %s\n", problem);
	}
	return problem == NULL;
}

static bool
pmic_write(uint8_t reg, uint8_t value)
{
	const char *problem = NULL;

	for (int tries = 0; tries < 5; tries++) {
		if (!returning) {
			hakios_spmi_lock();
		}
		problem = hakios_spmi_write(enable_write, reg, value);
		if (!returning) {
			hakios_spmi_unlock();
		}
		if (problem == NULL || strcmp(problem, SPMI_SAYS_DROPPED) != 0) {
			break;
		}
	}
	if (problem) {
		hakios_say("bt-uart: enable GPIO write %#x: %s\n", reg, problem);
	}
	return problem == NULL;
}

/* Every resource is resolved and type-checked before the first regulator vote. */
static bool
resources(void)
{
	const struct cmd_db_header *header = (const struct cmd_db_header *)db;

	if (!hakios_cmd_db_valid(header)) {
		hakios_say("bt-uart: invalid command database\n");
		return false;
	}
	for (unsigned i = 0; i <= W->supply_count; i++) {
		const char *name = i == W->supply_count ? W->rf_clock : W->supplies[i];
		uint32_t address = hakios_cmd_db_address(header, hakios_board()->rpmh.cmd_db_size, name);

		hakios_say("bt-uart: resource %s at %#x\n", name, address);
		if (!address || ((address >> 16) & 15) != 4) {
			hakios_say("bt-uart: resource is not VRM; stopping\n");
			return false;
		}
		if (i == W->supply_count) {
			rf_clock = address;
		} else {
			rail[i] = address;
		}
	}
	return true;
}

/* The engine's three clocks running (the halt registers bluetooth { } names: bit 31 is set while a clock is off) */
static bool
engine_clocked(void)
{
	for (unsigned i = 0; i < 3; i++) {
		if (rd(gcc + W->clocks[i]) & (1u << 31)) {
			return false;
		}
	}
	return true;
}

static bool engine_looked_at;

/* The engine's own registers, read only while it is clocked (a read of a block whose clock is off can hang the bus):
 * a UART's, at rest */
static bool
engine_ready(void)
{
	uint32_t revision = rd(SE(0x68));

	engine_looked_at = true;
	hakios_say("bt-uart: GENI_FW_REVISION_RO %#x (protocol %u), QUP HW version %#x\n",
	    revision, (revision >> 8) & 0xff, rd(wrapper + 4));
	if (((revision >> 8) & 0xff) != 2) {
		hakios_say("bt-uart: SE protocol is not UART (2); stopping\n");
		return false;
	}
	if ((rd(SE(0x40)) & 0x1001) || (rd(SE(0x64)) & 1) || (rd(SE(0x800)) & 0xfffffff)) {
		hakios_say("bt-uart: SE busy, TX FIFO not empty or FIFO interface disabled; stopping\n");
		return false;
	}
	return true;
}

static bool
inspect(void)
{
	struct hakios_spmi arb = { 0 };         /* (all of it set by hakios_spmi_map*; a compiler that cannot see so is told) */
	bool mapped = W->enable_bus_set ? hakios_spmi_map_bus(&arb, W->enable_bus) : hakios_spmi_map(&arb);
	static const uint8_t regs[] = { 0x05, 0x40, 0x41, 0x42, 0x44, 0x45, 0x46 };

	hakios_say("bt-uart: GCC votes %#x, halt %#x %#x %#x; RCG cmd %#x cfg %#x\n", rd(VOTE),
	    rd(gcc + W->clocks[0]), rd(gcc + W->clocks[1]), rd(gcc + W->clocks[2]), rd(RCG(0)), rd(RCG(4)));
	for (unsigned i = 0; i < 5; i++) {
		unsigned pin = i == 4 ? W->sw_ctrl : W->uart_pins[i];

		saved_pins[i] = rd(GPIO_CFG(pin));
		hakios_say("bt-uart: gpio%u cfg %#x level %u\n", pin, saved_pins[i], gpio_get(pin));
	}
	if (!engine_clocked()) {
		hakios_say("bt-uart: the serial engine's clocks are off: its registers are read once they are on, not before\n");
	} else if (!engine_ready()) {
		return false;
	}
	if (!mapped) {
		hakios_say("bt-uart: unsupported SPMI arbiter version %#x; stopping\n", arb.version);
		return false;
	}
	for (unsigned n = 0; n < arb.channels; n++) {
		if (SPMI_ID_OF(hakios_spmi_channel_map(&arb, n)) == W->enable_ppid &&
		    hakios_spmi_channel_owner(&arb, n) == arb.system) {
			enable_read = hakios_spmi_observer(&arb, n);
			enable_write = hakios_spmi_map_write(&arb, n);
			break;
		}
	}
	if (!enable_read || !enable_write) {
		hakios_say("bt-uart: no owned enable GPIO channel for PPID %#x\n", W->enable_ppid);
		return false;
	}
	for (unsigned i = 0; i < sizeof(regs); i++) {
		uint8_t value = 0;
		const char *problem = NULL;

		for (int tries = 0; tries < 5; tries++) {
			hakios_spmi_lock();
			problem = hakios_spmi_read(enable_read, regs[i], &value, 1);
			hakios_spmi_unlock();
			if (problem == NULL || strcmp(problem, SPMI_SAYS_DROPPED) != 0) {
				break;
			}
		}
		if (problem) {
			hakios_say("bt-uart: enable GPIO read: %s\n", problem);
			return false;
		}
		hakios_say("bt-uart: enable GPIO reg %#x = %#x\n", regs[i], value);
		if (i > 0) {
			saved_enable[i - 1] = value;
		}
		/* Linux pinctrl-spmi-gpio: LV/MV GPIO subtypes 0x10..0x15 (PMIC5/PMIC7/PMH01xx). */
		if (i == 0 && (value < 0x10 || value > 0x15)) {
			hakios_say("bt-uart: enable GPIO is not LV/MV; stopping\n");
			return false;
		}
	}
	return resources();
}

static bool
supplies_on(void)
{
	for (unsigned i = 0; i < W->supply_count; i++) {
		uint32_t address[] = { rail[i], rail[i] + 4, rail[i] + 8 };
		uint32_t value[] = { W->supply_mv[i], 1, 7 };

		hakios_say("bt-uart: supply %s %u mV on\n", W->supplies[i], W->supply_mv[i]);
		/* Remember even an unacknowledged request: it may have reached the resource. */
		rails_added = i + 1;
		if (!rpmh_write(address, value, W->supplies[i][0] == 'L' ? 3 : 2)) {
			return false;
		}
	}
	uint32_t address = rf_clock + 4, value = 1;

	rf_added = true;
	hakios_say("bt-uart: RF clock %s on\n", W->rf_clock);
	if (!rpmh_write(&address, &value, 1)) {
		return false;
	}
	/* Controller power/reset timing: hold BT_EN low while the UART is initialized. */
	sleep_ms(5);
	enable_changed = true;
	hakios_say("bt-uart: BT_EN low (holding controller in reset during UART setup)\n");
	if (W->enable_power_source_set &&
	    (!pmic_write(0x41, W->enable_power_source) || !pmic_write(0x42, 0x05))) {
		return false;
	}
	if (!pmic_write(0x44, 0) || !pmic_write(0x40, 1) || !pmic_write(0x46, 0x80)) {
		return false;
	}
	pins_changed = true;
	gpio_configure(W->sw_ctrl, 0, PULL_NONE, 2, false);
	return true;
}

static bool
release_reset(unsigned low_ms)
{
	/* Match Linux hci_qca / btpower: hold BT_EN low (100 ms discharge window on Peri ROM / retry),
	 * then assert high and wait for sw-ctrl. */
	if (low_ms > 0) {
		sleep_ms(low_ms);
	}
	hakios_say("bt-uart: sw-ctrl before BT_EN high: %u\n", gpio_get(W->sw_ctrl));
	if (!pmic_write(0x44, 0x80)) {
		return false;
	}
	hakios_say("bt-uart: BT_EN high\n");
	for (unsigned i = 0; i < 200 && !gpio_get(W->sw_ctrl); i++) {
		sleep_ms(1);
	}
	hakios_say("bt-uart: sw-ctrl %s after wait (200 ms maximum)\n", gpio_get(W->sw_ctrl) ? "high" : "low");
	sleep_ms(W->peri_rom ? 50 : 100);
	return true;
}

static bool
wait_clear(vm_offset_t address, uint32_t mask, unsigned tries)
{
	for (unsigned i = 0; i < tries; i++) {
		if (!(rd(address) & mask)) {
			return true;
		}
		bt_wait_us(10);
	}
	return false;
}

static uint32_t
rcg_rate(uint32_t cfg, uint32_t m, uint32_t not_n_minus_m)
{
	/* gcc_parent_map_0: 0 = 19.2 MHz TCXO, 1 = 600 MHz GPLL0_OUT_MAIN, 6 = 300 MHz GPLL0_OUT_EVEN */
	static const uint32_t parent[8] = { 19200000u, 600000000u, 0, 0, 0, 0, 300000000u, 0 };
	uint64_t hz = parent[(cfg >> 8) & 7u];
	uint32_t divider = cfg & 0x1fu, mode = (cfg >> 12) & 3u;

	if (divider) {
		hz = (hz * 2) / (divider + 1);
	}
	if (mode) {
		uint32_t n = (~not_n_minus_m & 0xffffu) + (m & 0xffffu);

		if (n) {
			hz = (hz * (m & 0xffffu)) / n;
		}
	}
	return (uint32_t)hz;
}

static bool
preset_for(uint32_t rate, unsigned sampling)
{
	uint32_t want = rate * sampling, best = 0, level = 0;

	if (W->clock_source > 0xfff44u) {
		hakios_say("bt-uart: clock_source %#x out of GCC window for DFSR table\n", W->clock_source);
		return false;
	}
	for (uint32_t l = 0; l < 8; l++) {
		uint32_t hz = rcg_rate(rd(RCG(0x1cu + 4u * l)), rd(RCG(0x5cu + 4u * l)), rd(RCG(0x9cu + 4u * l)));

		if (hz >= want && hz % want == 0 && (best == 0 || hz < best)) {
			best = hz;
			level = l;
		}
	}
	if (best == 0) {
		hakios_say("bt-uart: no DFSR preset rate is a multiple of %u Hz\n", want);
		return false;
	}
	source_hz = best;
	clock_select = level;
	return true;
}

static bool
rcg_program_rate(uint32_t rate, unsigned sampling)
{
	uint32_t src = 6, m, n, hz;

	/* Verified against Linux gcc-kaanapali.c ftbl_gcc_qupv3_wrap3_s5_clk_src (GPLL0_OUT_EVEN 300 MHz / MAIN 600 MHz). */
	switch (rate * sampling) {
	case 115200u * 16u:
	case 115200u * 32u:
		src = 6; m = 384u; n = 15625u; hz = 7372800u;
		break;
	case 3000000u * 16u:
		src = 6; m = 4u; n = 25u; hz = 48000000u;
		break;
	case 3200000u * 16u:
		src = 6; m = 64u; n = 375u; hz = 51200000u;
		break;
	case 3200000u * 32u:
		src = 6; m = 128u; n = 375u; hz = 102400000u;
		break;
	case 4000000u * 16u:
		src = 6; m = 16u; n = 75u; hz = 64000000u;
		break;
	case 8000000u * 16u:
		src = 1; m = 16u; n = 75u; hz = 128000000u;
		break;
	default:
		hakios_say("bt-uart: unsupported RCG rate %u (sampling %u)\n", rate, sampling);
		return false;
	}
	if (!wait_clear(RCG(0), 1, 500)) {
		hakios_say("bt-uart: RCG already busy\n");
		return false;
	}
	if (!rcg_changed) {
		for (unsigned i = 0; i < 5; i++) {
			saved_rcg[i] = rd(RCG(4 * i));
		}
		rcg_changed = true;
	}
	wr(RCG(8), m);
	wr(RCG(12), (~(n - m)) & 0xffffu);
	wr(RCG(16), (~n) & 0xffffu);
	wr(RCG(4), 1u | (src << 8) | (2u << 12));
	wr(RCG(0), rd(RCG(0)) | 1u);
	if (!wait_clear(RCG(0), 1, 500)) {
		hakios_say("bt-uart: RCG update timed out\n");
		return false;
	}
	source_hz = hz;
	clock_select = 0;
	return true;
}

static bool
clocks_on(void)
{
	uint32_t mask = 0;

	for (unsigned i = 0; i < 5; i++) {
		mask |= 1u << W->votes[i];
	}
	gcc_cc.base = gcc;
	(void)hakios_cc_votes_on(&gcc_votes, &gcc_cc, W->vote_register, mask, "qup");
	for (unsigned i = 0; i < 3; i++) {
		if (!wait_clear(gcc + W->clocks[i], 1u << 31, 1000)) {
			hakios_say("bt-uart: GCC clock %u stays off\n", i);
			return false;
		}
	}
	if (W->clock_source > 0xfff44u) {
		hakios_say("bt-uart: clock_source %#x out of GCC window\n", W->clock_source);
		return false;
	}
	dfs = (rd(RCG(0x14)) & 1u) != 0;
	if (dfs) {
		for (uint32_t l = 0; l < 8; l++) {
			uint32_t c = rd(RCG(0x1cu + 4u * l)), m = rd(RCG(0x5cu + 4u * l)), n = rd(RCG(0x9cu + 4u * l));

			hakios_say("bt-uart: DFSR preset %u: %u Hz (cfg %#x m %#x n %#x)\n", l, rcg_rate(c, m, n), c, m, n);
		}
		if (!preset_for(115200u, 16u)) {
			return false;
		}
		hakios_say("bt-uart: GCC clocks on, DFSR preset %u (%u Hz)\n", clock_select, source_hz);
		return true;
	}
	if (!rcg_program_rate(115200u, 16u)) {
		return false;
	}
	hakios_say("bt-uart: GCC clocks on, SE source 7372800 Hz\n");
	return true;
}

static bool
uart_init(unsigned sampling, bool flow)
{
	uint32_t qup_ver = rd(wrapper + 4);
	uint32_t depth_mask = (qup_ver >> 28) > 3 || ((qup_ver >> 28) == 3 && ((qup_ver >> 16) & 0xfff) >= 10) ? 0xff : 0x3f;
	uint32_t depth = (rd(SE(0xe24)) >> 16) & depth_mask;
	unsigned div;

	if (depth < 4 || ((rd(SE(0xe24)) >> 24) & 0x3f) != 32) {
		hakios_say("bt-uart: unsupported TX FIFO geometry %#x\n", rd(SE(0xe24)));
		return false;
	}
	uint32_t rx_depth = (rd(SE(0xe28)) >> 16) & depth_mask;

	if (rx_depth < 4) {
		hakios_say("bt-uart: unsupported RX FIFO geometry %#x\n", rd(SE(0xe28)));
		return false;
	}
	if (dfs && !preset_for(115200u, sampling)) {
		return false;
	}
	div = source_hz / (115200u * sampling);
	active_sampling = sampling;
	active_baud = 115200u;
	tx_depth_words = depth;
	pins_changed = true;
	/* Peri ROM (WCN786x on QUPv3 4.x) uses board-matching pulls (CTS none, RTS down, TX up, RX none);
	 * legacy boards keep PULL_NONE on all four UART pins. */
	static const uint32_t peri_pulls[4] = { PULL_NONE, PULL_DOWN, PULL_UP, PULL_NONE };
	for (unsigned i = 0; i < 4; i++) {
		gpio_configure(W->uart_pins[i], W->uart_function, W->peri_rom ? peri_pulls[i] : PULL_NONE, 2, false);
	}
	uart_changed = true;
	if (!clk_sel_saved) {
		saved_clk_sel = rd(SE(0x7c));
		clk_sel_saved = true;
	}
	wr(SE(0xe18), 0);                 /* GSI events off, FIFO mode */
	wr(SE(0x618), 0xffffffff);
	wr(SE(0x648), 0xffffffff);
	wr(SE(0xc44), 0xffffffff);
	wr(SE(0xd44), 0xffffffff);
	wr(SE(0x28), rd(SE(0x28)) | 0x7f);
	wr(SE(0xe30), rd(SE(0xe30)) | 0xf);
	wr(SE(0x24), 0x7f);
	wr(SE(0x20), 1);
	wr(SE(0x258), rd(SE(0x258)) & ~1u);
	wr(SE(0x810), rx_depth - 3);
	wr(SE(0x814), rx_depth - 2);
	wr(SE(0x80c), 0);                 /* TX watermark */
	wr(SE(0xe1c), 0xf);
	wr(SE(0x614), 0x7fc0007f);
	wr(SE(0x644), 0x7fc0007f);
	/* QUPv3 3.x+ / Peri HS-UART requires SE_UART_IO_MACRO_CTRL (0x240) = 0x431c. */
	if (W->peri_rom || (qup_ver >> 28) >= 3) {
		if (!io_macro_saved) {
			saved_io_macro = rd(SE(0x240));
			io_macro_saved = true;
		}
		wr(SE(0x240), 0x431c);
	}
	wr(SE(0x22c), 0);
	wr(SE(0x25c), flow ? 0 : 2);      /* UART_CTS_MASK clear: hardware flow control; set: CTS ignored */
	wr(SE(0x268), 8);
	wr(SE(0x26c), 0);
	wr(SE(0x280), 0);
	wr(SE(0x28c), 8);
	wr(SE(0x294), 160);
	wr(SE(0x2a4), 0);
	wr(SE(0x2a8), 0);
	wr(SE(0x2ac), 0);
	/* Linux geni_se_config_packing(8, 4, false, true, true): start bits 0,8,16,24; direction=0 (LSB-first), length=7, stop on entry 3. */
	wr(SE(0x260), 0x0004380e);
	wr(SE(0x264), 0x000c3e0e);
	wr(SE(0x284), 0x0004380e);
	wr(SE(0x288), 0x000c3e0e);
	wr(SE(0x254), 0);
	wr(SE(0x7c), clock_select & 7u);
	wr(SE(0x48), (div << 4) | 1);
	wr(SE(0x4c), (div << 4) | 1);
	wr(SE(0x630), START);             /* UART_START_READ, once for both commands */
	hakios_say("bt-uart: UART 115200 8N1, %s, sampling %u divider %u, FIFOs %u/%u, RX started\n",
	    flow ? "CTS/RTS" : "no flow control", sampling, div, depth, rx_depth);
	return true;
}

static bool
uart_set_baud(uint32_t rate)
{
	uint32_t div;

	if (!(dfs ? preset_for(rate, active_sampling) : rcg_program_rate(rate, active_sampling))) {
		return false;
	}
	div = source_hz / (rate * active_sampling);
	if (div == 0) {
		hakios_say("bt-uart: invalid divider for %u baud (source %u Hz, sampling %u)\n", rate, source_hz, active_sampling);
		return false;
	}
	wr(SE(0x7c), clock_select & 7u);
	wr(SE(0x48), (div << 4) | 1u);
	wr(SE(0x4c), (div << 4) | 1u);
	active_baud = rate;
	hakios_say("bt-uart: UART switched to %u baud (source %u Hz, %s %u, divider %u)\n",
	    rate, source_hz, dfs ? "DFSR preset" : "RCG", clock_select, div);
	return true;
}

/*
 * A transmit that went wrong part way (the FIFO stayed full, an error, no done): the engine's command cancelled, or
 * aborted when it will not cancel, and its interrupts taken, so that the next command starts on an engine at rest --
 * not on one still busy with this one, whose words would go out as the rest of it. false.
 */
static bool
transmit_failed(void)
{
	wr(SE(0x604), 1u << 2);                 /* M_GENI_CMD_CTRL: cancel */
	for (unsigned i = 0; i < 100 && !(rd(SE(0x610)) & M_CANCELLED); i++) {
		sleep_us(10);
	}
	if (!(rd(SE(0x610)) & M_CANCELLED)) {
		wr(SE(0x604), 1u << 1);         /* abort */
		for (unsigned i = 0; i < 100 && !(rd(SE(0x610)) & M_ABORTED); i++) {
			sleep_us(10);
		}
	}
	wr(SE(0x618), 0xffffffff);
	return false;
}

static bool
transmit_unlocked(const uint8_t *bytes, unsigned length)
{
	uint32_t depth = tx_depth_words;  /* (at least four words: uart_init() refused fewer) */

	if (__atomic_load_n(&returning, __ATOMIC_ACQUIRE)) {
		return false;
	}
	wr(SE(0x618), 0xffffffff);
	wr(SE(0x270), length);
	wr(SE(0x600), START);
	/* A word at a time, each once the FIFO has room for it: a packet of Darwin's is longer than the FIFO. */
	for (unsigned i = 0; i < length; i += 4) {
		uint32_t word = 0;

		if (__atomic_load_n(&returning, __ATOMIC_ACQUIRE)) {
			return transmit_failed();
		}
		for (unsigned j = 0; j < 4 && i + j < length; j++) {
			word |= (uint32_t)bytes[i + j] << (8 * j);
		}
		for (unsigned tries = 0; (rd(SE(0x800)) & 0xfffffff) >= depth; tries++) {
			if (__atomic_load_n(&returning, __ATOMIC_ACQUIRE)) {
				return transmit_failed();
			}
			if (tries >= 1000) {
				hakios_say("bt-uart: TX FIFO stays full\n");
				return transmit_failed();
			}
			sleep_us(100);
		}
		wr(SE(0x700), word);
	}
	/* (at 115200 baud a byte takes 87 us: the longest packet's last word leaves in about 90 ms) */
	for (unsigned i = 0; i < 1000 + length; i++) {
		uint32_t status = rd(SE(0x610));

		if (status & M_ERRORS) {
			hakios_say("bt-uart: TX error %#x\n", status);
			return transmit_failed();
		}
		if (status & M_DONE) {
			wr(SE(0x618), status);
			return true;
		}
		if (__atomic_load_n(&returning, __ATOMIC_ACQUIRE)) {
			return transmit_failed();
		}
		sleep_us(100);
	}
	hakios_say("bt-uart: TX timed out\n");
	return transmit_failed();
}

static bool
transmit(const uint8_t *bytes, unsigned length)
{
	bool ok;

	if (__atomic_load_n(&returning, __ATOMIC_ACQUIRE)) {
		return false;
	}
	lck_mtx_lock(&bt_uart_tx_lock);
	if (__atomic_load_n(&returning, __ATOMIC_ACQUIRE)) {
		lck_mtx_unlock(&bt_uart_tx_lock);
		return false;
	}
	ok = transmit_unlocked(bytes, length);
	lck_mtx_unlock(&bt_uart_tx_lock);
	return ok;
}

/* Keep unused bytes of a FIFO word, including when two H4 events share that word. */
static uint32_t rx_word;
static unsigned rx_left;

static void
uart_interrupt(__unused void *context, uint32_t intid)
{
	gic_v3_spi_mask(intid);
	thread_wakeup((event_t)&rx_event);
}

static void
uart_kick(void)
{
	__atomic_store_n(&kicked, true, __ATOMIC_RELEASE);
	thread_wakeup((event_t)&rx_event);
}

static bool
rx_waiting(void)
{
	return (rd(SE(0x804)) & 0x1ffffffu) != 0;
}

static void
rx_wait(uint64_t deadline, bool first)
{
	uint64_t now = now_us(), rem;
	uint32_t wait_us;

	if (__atomic_load_n(&returning, __ATOMIC_ACQUIRE)) {
		return;
	}
	if (!irq_attached) {
		bt_wait_us(100);
		return;
	}
	if (now >= deadline) {
		return;
	}
	rem = deadline - now;
	wait_us = rem > 0xffffffffu ? 0xffffffffu : (uint32_t)rem;
	/* Only clear S_IRQ (RX); M_IRQ_EN is 0 under GIC IRQ so M_DONE never asserts the SPI line. */
	wr(SE(0x648), 0xffffffffu);
	assert_wait_timeout((event_t)&rx_event, THREAD_UNINT, wait_us, NSEC_PER_USEC);
	gic_v3_spi_unmask(uart_intid);
	if (__atomic_load_n(&returning, __ATOMIC_ACQUIRE) || rx_waiting() ||
	    (first && __atomic_load_n(&kicked, __ATOMIC_ACQUIRE))) {
		clear_wait(current_thread(), THREAD_AWAKENED);
		gic_v3_spi_mask(uart_intid);
		return;
	}
	thread_block(THREAD_CONTINUE_NULL);
	gic_v3_spi_mask(uart_intid);
}

/*
 * A byte from the controller: one the FIFO's last word still holds whatever the time, else one that comes before
 * DEADLINE. (The deadline is the wait's measure: a count of tries was, and gave up after half a second whatever the
 * deadline said. The tries left are a backstop for a clock that does not move.)
 */
static bool
receive_byte_ex(uint8_t *byte, uint64_t deadline, bool first)
{
	static unsigned said;

	for (unsigned tries = 0; tries < 1000000; tries++) {
		uint32_t irq;

		if (__atomic_load_n(&returning, __ATOMIC_ACQUIRE)) {
			return false;
		}
		if (rx_left) {
			*byte = (uint8_t)rx_word;
			rx_word >>= 8;
			rx_left--;
			return true;
		}
		irq = rd(SE(0x640));

		if (irq) {
			s_irq_seen |= irq;
			wr(SE(0x648), irq);
			if (irq & S_ERRORS) {
				hakios_say("bt-uart: RX error %#x\n", irq);
				return false;
			}
		}
		if (!rx_left) {
			uint32_t status = rd(SE(0x804)), words = status & 0x1ffffff;

			if (words) {
				rx_left = 4;
				if (words == 1 && (status & (1u << 31))) {
					unsigned valid = (status >> 28) & 7;

					if (valid > 4) {
						/* (taken out all the same: left in the FIFO, it would stop every read after it) */
						(void)rd(SE(0x780));
						rx_left = 0;
						if (said++ < 4) {
							hakios_say("bt-uart: the RX FIFO's last word said to hold %u bytes of 4: thrown away\n",
							    valid);
						}
						continue;
					}
					rx_left = valid ? valid : 4;
				}
				rx_word = rd(SE(0x780));
				continue;
			}
		}
		if (first && __atomic_load_n(&kicked, __ATOMIC_ACQUIRE)) {
			return false;
		}
		if (now_us() >= deadline) {
			return false;
		}
		rx_wait(deadline, first);
	}
	return false;
}

static bool
receive_byte(uint8_t *byte, uint64_t deadline)
{
	return receive_byte_ex(byte, deadline, false);
}

/* What the engine and its lines say, for a log read afterwards. */
static void
uart_state(const char *when)
{
	hakios_say("bt-uart: %s: M_IRQ %#x S_IRQ %#x (seen %#x) TX FIFO %#x RX FIFO %#x status %#x IOS %#x; RCG cfg %#x m %#x n %#x d %#x; "
	    "lines CTS %u RFR %u TX %u RX %u\n", when, rd(SE(0x610)), rd(SE(0x640)), s_irq_seen, rd(SE(0x800)), rd(SE(0x804)),
	    rd(SE(0x40)), rd(SE(0x908)), rd(RCG(4)), rd(RCG(8)), rd(RCG(12)), rd(RCG(16)), gpio_get(W->uart_pins[0]),
	    gpio_get(W->uart_pins[1]), gpio_get(W->uart_pins[2]), gpio_get(W->uart_pins[3]));
}

/* Stop the read command and empty the receive FIFO, so the next configuration starts clean. */
static void
uart_stop_rx(void)
{
	if (!W->peri_rom) {
		wr(SE(0x634), 1u << 2);         /* S_CMD_CTRL: cancel */
		bt_wait_us(2000);
	} else if (rd(SE(0x40)) & (1u << 12)) {
		wr(SE(0x634), 1u << 2);         /* S_CMD_CTRL: cancel */
		for (unsigned i = 0; i < 1000 && !(rd(SE(0x640)) & (1u << 4)); i++) {
			bt_wait_us(10);
		}
		if (rd(SE(0x40)) & (1u << 12)) {
			wr(SE(0x634), 1u << 1); /* S_CMD_CTRL: abort */
			for (unsigned i = 0; i < 1000 && !(rd(SE(0x640)) & (1u << 5)); i++) {
				bt_wait_us(10);
			}
		}
	}
	for (unsigned i = 0; i < 256 && (rd(SE(0x804)) & 0x1ffffff); i++) {
		(void)rd(SE(0x780));
	}
	wr(SE(0x648), 0xffffffff);
	rx_word = 0;
	rx_left = 0;
	s_irq_seen = 0;
}

static bool receive_byte(uint8_t *byte, uint64_t deadline);

/* The engine's own loopback (TX to RX, RFR to CTS): whether sending and receiving work at all. */
static void
uart_loopback(void)
{
	static const uint8_t probe[] = { 0x55, 0xa5, 0x0f, 0xf0, 0x3c };
	uint8_t back[sizeof(probe)];
	uint64_t deadline;
	unsigned got = 0;

	wr(SE(0x22c), 3);
	bt_wait_us(1000);
	if (W->peri_rom) {
		/* Flush any break/low RX line noise accumulated while BT_EN was held low. */
		uart_stop_rx();
		wr(SE(0x630), START);
	}
	/* At high baud (e.g. 8 Mbps), enabling loopback while RX was low can clock in a break byte;
	 * drain any stale RX FIFO words and clear sticky S_IRQ before probing. */
	for (unsigned i = 0; i < 64 && (rd(SE(0x804)) & 0x1ffffffu); i++) {
		(void)rd(SE(0x780));
	}
	wr(SE(0x648), 0xffffffffu);
	rx_word = 0;
	rx_left = 0;
	if (transmit(probe, sizeof(probe))) {
		deadline = now_us() + 100000;
		while (got < sizeof(probe) && receive_byte(&back[got], deadline)) {
			got++;
		}
	}
	wr(SE(0x22c), 0);
	/* (said, and nothing more: the controller may answer whatever the engine's own loop gave back) */
	hakios_say("bt-uart: loopback: %u of %u bytes back%s\n", got, (unsigned)sizeof(probe),
	    got == sizeof(probe) && !memcmp(back, probe, sizeof(probe)) ? ", the same" : "");
	uart_stop_rx();
	wr(SE(0x630), START);
}

static uint32_t
little32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static bool
version_event(const uint8_t *event, unsigned length)
{
	unsigned offset;

	/* btqca EDL response: command response 0, patch/app version response 0x19/2.
	 * WCN3991+ (including WCN6750/WCN7850/WCN786x) return Command Complete (0x0e)
	 * with [6]=cresp(0), [7]=rtype(0x19), [8]=extra(0x0c), [9..20]=qca_btsoc_version
	 * (btqca.c: rlen + 1, edl->data + 1). */
	if (length >= 5 && event[1] == 0xff && event[3] == 0 && (event[4] == 2 || event[4] == 0x19)) {
		offset = (event[4] == 0x19 && length >= 18) ? 6 : 5;
	} else if (length >= 7 && event[1] == 0x0e && event[4] == 0 && event[5] == 0xfc && event[6] == 0) {
		/* Command-complete response: WCN3991+ has rtype (0x19) + 1 byte before version. */
		offset = (length >= 21 && event[7] == 0x19) ? 9 : 7;
	} else {
		return false;
	}
	if (length < offset + 12) {
		hakios_say("bt-uart: version response too short (%u bytes)\n", length);
		return false;
	}
	const uint8_t *p = event + offset;

	hakios_say("bt-uart: product id %#x, patch version %#x, ROM version %#x, SoC id %#x\n",
	    little32(p), p[4] | p[5] << 8, p[6] | p[7] << 8, little32(p + 8));
	return true;
}

/* Qualcomm in-band sleep single-byte indicators between packets (hci_qca.c). */
#define IBS_SLEEP_IND           0xfeu
#define IBS_WAKE_IND            0xfdu
#define IBS_WAKE_ACK            0xfcu
static unsigned ibs_sleeps, ibs_wakes, qca_log_packets;
/*
 * Once a runtime packet (or runtime IBS WAKE_ACK) has gone out in part, the controller takes what comes next
 * for the rest of it: its framing is lost, and nothing more is sent to it until a restart.
 */
static bool tx_lost;

static bool
in_band_sleep(uint8_t byte, bool runtime)
{
	static const uint8_t ack = IBS_WAKE_ACK;

	switch (byte) {
	case IBS_SLEEP_IND:
		if (ibs_sleeps++ < 3 || ibs_sleeps % 1000 == 0) {
			hakios_say("bt-uart: controller SLEEP_IND (%u so far, %u WAKE_INDs answered)\n", ibs_sleeps, ibs_wakes);
		}
		return true;
	case IBS_WAKE_IND:
		ibs_wakes++;
		if (runtime) {
			if (!__atomic_load_n(&tx_lost, __ATOMIC_ACQUIRE) && !transmit(&ack, 1)) {
				__atomic_store_n(&tx_lost, true, __ATOMIC_RELEASE);
				hakios_say("bt-uart: IBS WAKE_ACK failed: the controller is out of step and is sent nothing more\n");
			}
		} else {
			(void)transmit(&ack, 1);
		}
		return true;
	case IBS_WAKE_ACK:
		return true;
	default:
		return false;
	}
}

/* One H4 event from the controller by DEADLINE, into EVENT (258 bytes), logged when SAID: its length; 0 when none
 * came in time; -1 when what came is not an event. Transparently handles IBS bytes and QCA debug log ACL (0x2edc). */
static int
receive_event(uint8_t *event, uint64_t deadline, bool said)
{
	for (unsigned skipped = 0; skipped < 64; skipped++) {
		uint8_t b = 0;
		unsigned length = 3, ibs = 0;

		for (;;) {
			if (ibs >= 64 || (ibs > 0 && now_us() >= deadline) || !receive_byte(&b, deadline)) {
				return 0;
			}
			if (!in_band_sleep(b, false)) {
				break;
			}
			ibs++;
		}

		if (b == BT_H4_ACL) {
			uint8_t hdr[4];

			if (!receive_byte(&hdr[0], deadline) || !receive_byte(&hdr[1], deadline)) {
				hakios_say("bt-uart: unexpected H4 packet type %#x\n", b);
				return -1;
			}
			if (hdr[0] == 0xdcu && hdr[1] == 0x2eu) {
				if (!receive_byte(&hdr[2], deadline) || !receive_byte(&hdr[3], deadline)) {
					return 0;
				}
				unsigned dlen = (unsigned)hdr[2] | ((unsigned)hdr[3] << 8);
				uint8_t trash;

				for (unsigned i = 0; i < dlen; i++) {
					if (!receive_byte(&trash, deadline)) {
						return 0;
					}
				}
				qca_log_packets++;
				continue;
			}
			hakios_say("bt-uart: unexpected H4 packet type %#x\n", b);
			return -1;
		}
		if (b != BT_H4_EVENT) {
			hakios_say("bt-uart: unexpected H4 packet type %#x\n", b);
			return -1;
		}
		event[0] = b;
		for (unsigned i = 1; i < length; i++) {
			if (!receive_byte(&event[i], deadline)) {
				return 0;
			}
			if (i == 2) {
				length += event[2];
			}
		}
		/* Log bounded chunks so neither log's line buffer can truncate an event. */
		for (unsigned i = 0; said && i < length; i += 16) {
			char line[16 * 3 + 1];
			unsigned at = 0;

			for (unsigned j = i; j < length && j < i + 16; j++) {
				at += (unsigned)snprintf(line + at, sizeof(line) - at, "%02x ", event[j]);
			}
			hakios_say("bt-uart: H4 event +%u: %s\n", i, line);
		}
		return (int)length;
	}
	return 0;
}

static bool
wait_event(bool version, unsigned timeout_ms)
{
	uint8_t event[258];
	uint64_t deadline = now_us() + (uint64_t)timeout_ms * 1000ull;
	static const uint8_t reset[] = { 4, 0x0e, 4, 1, 3, 0x0c, 0 };

	/* A peer flooding unrelated events cannot extend the deadline or the event budget. */
	for (unsigned n = 0; n < 32; n++) {
		int length = receive_event(event, deadline, true);

		if (length < 0) {
			return false;
		}
		if (length == 0) {
			break;
		}
		if (version ? version_event(event, (unsigned)length) : ((unsigned)length == sizeof(reset) && !memcmp(event, reset, sizeof(reset)))) {
			return true;
		}
	}
	hakios_say("bt-uart: %s response timed out (%u ms/event budget)\n", version ? "getver" : "reset", timeout_ms);
	return false;
}

/*
 * WCN786x ("Ganges"/"Brahma") Peri handshake: IBS wakeup (0xFD -> 0xFC) followed by
 * Peri HCI commands framed as [0x31, 0x00, opcode_lo, opcode_hi, len, ...] and Peri HCI
 * events framed as [0x34, 0x00, evt_code, param_len, payload...].
 */
static bool
peri_wakeup(void)
{
	static const uint8_t wake_ind = 0xfd;
	static const uint8_t wake_ack = 0xfc;

	for (unsigned attempt = 0; attempt < 8; attempt++) {
		uint64_t deadline = now_us() + 25000;
		uint8_t b = 0;

		if (!transmit(&wake_ind, 1)) {
			return false;
		}
		for (unsigned n = 0; n < 64 && now_us() < deadline && receive_byte(&b, deadline); n++) {
			if (b == 0xfc) {
				hakios_say("bt-uart: Peri WAKE_ACK (0xfc) on attempt %u\n", attempt);
				return true;
			}
			if (b == 0xfd) {
				hakios_say("bt-uart: Peri WAKE_IND (0xfd) from SoC on attempt %u; sending WAKE_ACK\n", attempt);
				(void)transmit(&wake_ack, 1);
				return true;
			}
			hakios_say("bt-uart: Peri wakeup rx byte %#x (attempt %u)\n", b, attempt);
		}
	}
	hakios_say("bt-uart: Peri wakeup (0xfd) got no 0xfc reply\n");
	return false;
}

/* Read one Peri (0x34) or H4 (0x04) event by DEADLINE; returns length, 0 on timeout, -1 on framing error. */
static int
peri_receive_event(uint8_t *evt, unsigned room, uint64_t deadline, bool said)
{
	for (unsigned tries = 0; tries < 32; tries++) {
		uint8_t b = 0;
		unsigned length;

		if ((tries > 0 && now_us() >= deadline) || !receive_byte(&b, deadline)) {
			return 0;
		}
		if (in_band_sleep(b, false)) {
			continue;
		}
		evt[0] = b;
		if (b == BT_QCA_PERI_EVT_PKT) {
			length = 4;
			for (unsigned i = 1; i < length; i++) {
				if (!receive_byte(&evt[i], deadline)) {
					hakios_say("bt-uart: Peri event truncated after %u of %u bytes\n", i, length);
					return -1;
				}
				if (i == 3) {
					length = 4u + evt[3];
					if (length > room) {
						hakios_say("bt-uart: Peri event too long (%u bytes)\n", length);
						return -1;
					}
				}
			}
			for (unsigned i = 0; said && i < length; i += 16) {
				char line[16 * 3 + 1];
				unsigned at = 0;

				for (unsigned j = i; j < length && j < i + 16; j++) {
					at += (unsigned)snprintf(line + at, sizeof(line) - at, "%02x ", evt[j]);
				}
				hakios_say("bt-uart: Peri event +%u: %s\n", i, line);
			}
			return (int)length;
		}
		if (b == BT_H4_EVENT) {
			length = 3;
			for (unsigned i = 1; i < length; i++) {
				if (!receive_byte(&evt[i], deadline)) {
					return -1;
				}
				if (i == 2) {
					length = 3u + evt[2];
					if (length > room) {
						return -1;
					}
				}
			}
			for (unsigned i = 0; said && i < length; i += 16) {
				char line[16 * 3 + 1];
				unsigned at = 0;

				for (unsigned j = i; j < length && j < i + 16; j++) {
					at += (unsigned)snprintf(line + at, sizeof(line) - at, "%02x ", evt[j]);
				}
				hakios_say("bt-uart: H4 event (during Peri) +%u: %s\n", i, line);
			}
			return (int)length;
		}
		hakios_say("bt-uart: unexpected Peri rx byte %#x\n", b);
	}
	return 0;
}

static bool
peri_wait_cc(uint16_t opcode, uint8_t subop, uint8_t *status, unsigned timeout_ms, bool said)
{
	uint8_t evt[260];
	uint64_t deadline = now_us() + (uint64_t)timeout_ms * 1000ull;

	for (unsigned n = 0; n < 32; n++) {
		int len = peri_receive_event(evt, sizeof(evt), deadline, said);

		if (len <= 0) {
			break;
		}
		if (bt_qca_peri_cc(evt, (unsigned)len, opcode, subop, status)) {
			return true;
		}
	}
	hakios_say("bt-uart: Peri CC timeout for opcode %#x subop %#x (%u ms)\n", opcode, subop, timeout_ms);
	return false;
}

static bool
peri_wait_async(uint8_t kind, uint8_t *b6, uint8_t *b7, unsigned timeout_ms)
{
	uint8_t evt[260];
	uint64_t deadline = now_us() + (uint64_t)timeout_ms * 1000ull;

	for (unsigned n = 0; n < 32; n++) {
		int len = peri_receive_event(evt, sizeof(evt), deadline, true);

		if (len <= 0) {
			break;
		}
		if (bt_qca_peri_async(evt, (unsigned)len, kind, b6, b7)) {
			return true;
		}
	}
	hakios_say("bt-uart: Peri async event %#x timed out (%u ms)\n", kind, timeout_ms);
	return false;
}

static bool
peri_getver(void)
{
	/* PeriPatchVerReq (opcode 0xfff0, len 2, subop 0x05 = GETVER, subsys 0x00 = Peri). */
	static const uint8_t cmd[] = { 0x31, 0x00, 0xf0, 0xff, 0x02, 0x05, 0x00 };
	uint8_t evt[260];
	uint64_t deadline;

	hakios_say("bt-uart: sending Peri GETVER (31 00 f0 ff 02 05 00)\n");
	if (!transmit(cmd, sizeof(cmd))) {
		return false;
	}
	deadline = now_us() + 300000;
	for (unsigned tries = 0; tries < 16; tries++) {
		int len = peri_receive_event(evt, sizeof(evt), deadline, true);
		struct bt_qca_version v = { 0 };

		if (len <= 0) {
			break;
		}
		if (bt_qca_peri_getver_answer(evt, (unsigned)len, &v)) {
			hakios_say("bt-uart: Peri product id %#x, patch version %#x, ROM version %#x, SoC id %#x\n",
			    v.product, v.patch, v.rom, v.soc_id);
			return true;
		}
		if (evt[0] == BT_H4_EVENT && version_event(evt, (unsigned)len)) {
			return true;
		}
	}
	hakios_say("bt-uart: Peri GETVER timed out (300 ms budget)\n");
	return false;
}

/* ---- the firmware: the patch to the controller's ROM and its configuration (board/bt_qca.h) ------------------- */

extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);     /* board/image.c */

static uint8_t nvm_buf[16384];

/* Read /chosen mac-address-bluetooth0 (MSB-first) if populated by the loader. */
static bool
darwin_address(uint8_t address[6])
{
	DTEntry chosen;
	const void *value;
	unsigned int size;

	if (SecureDTLookupEntry(NULL, "/chosen", &chosen) != kSuccess ||
	    SecureDTGetProperty(chosen, "mac-address-bluetooth0", &value, &size) != kSuccess || size < 6) {
		return false;
	}
	memcpy(address, value, 6);
	return (address[0] | address[1] | address[2] | address[3] | address[4] | address[5]) != 0;
}

/* The controller's answer to segment NUMBER: true when it took it. Other events before it are passed over (at most
 * 16, within 2 s: a segment of the patch is written into the controller's RAM before it answers). */
static bool
wait_segment(uint32_t number)
{
	uint8_t event[258];
	uint64_t deadline = now_us() + 2000000;

	for (unsigned n = 0; n < 16; n++) {
		int length = receive_event(event, deadline, false), answer;

		if (length <= 0) {
			break;
		}
		if ((answer = bt_qca_segment_answer(event, (unsigned)length)) != 0) {
			if (answer < 0) {
				hakios_say("bt-uart: segment %u refused (status %#x)\n", number, event[1] == 0xff ? event[5] : event[6]);
			}
			return answer > 0;
		}
	}
	hakios_say("bt-uart: segment %u: no answer within 2 s\n", number);
	return false;
}

static bool
download_bytes(const char *directory, const char *name, const uint8_t *data, uint64_t size)
{
	static uint8_t command[BT_QCA_COMMAND_MOST];
	struct bt_qca_file f;
	uint32_t count;

	f = bt_qca_identify(data, size > 0xffffffffu ? 0 : (uint32_t)size);
	if (f.kind == BT_QCA_NOT_ONE) {
		hakios_say("bt-uart: /%s/%s (%llu bytes) is neither a TLV file nor an ELF one\n", directory, name, (unsigned long long)size);
		return false;
	}
	count = bt_qca_segments((uint32_t)size);
	hakios_say("bt-uart: sending /%s/%s: %s, %llu bytes in %u segments (download mode %u, product %#x, ROM build %#x, "
	    "patch %#x)\n", directory, name, f.kind == BT_QCA_PATCH ? "a TLV patch" : f.kind == BT_QCA_NVM ? "a TLV configuration" :
	    "an ELF patch", (unsigned long long)size, count, f.mode, f.product, f.rom_build, f.patch_version);
	for (uint32_t i = 0; i < count; i++) {
		unsigned n = bt_qca_segment(command, sizeof(command), data, (uint32_t)size, i);

		if (n == 0 || !transmit(command, n)) {
			hakios_say("bt-uart: segment %u of /%s/%s not sent\n", i, directory, name);
			return false;
		}
		if (bt_qca_answered(f.mode, (uint32_t)size, i) && !wait_segment(i)) {
			return false;
		}
	}
	hakios_say("bt-uart: /%s/%s taken\n", directory, name);
	return true;
}

/* The file NAME of the board's firmware directory sent to the controller, in segments: true when all were taken */
static bool
download(const char *name)
{
	const char *directory = W->firmware != NULL ? W->firmware : "fw";
	uint64_t size = 0;
	const uint8_t *data = hakios_image_file(directory, name, &size, NULL);

	if (data == NULL) {
		hakios_say("bt-uart: no /%s/%s in the RAM disks: the controller's firmware is taken from the phone's own "
		    "vendor/firmware (bluetooth { } names it)\n", directory, name);
		return false;
	}
	return download_bytes(directory, name, data, size);
}

static bool
download_bt_nvm(const char *name, uint8_t baud_code)
{
	const char *directory = W->firmware != NULL ? W->firmware : "fw";
	uint64_t size = 0;
	const uint8_t *data = hakios_image_file(directory, name, &size, NULL);
	uint8_t address[6];
	char said[256];
	int changed;

	if (data == NULL || size > sizeof(nvm_buf)) {
		hakios_say("bt-uart: no /%s/%s in the RAM disks (or > %u bytes)\n", directory, name, (unsigned)sizeof(nvm_buf));
		return false;
	}
	memcpy(nvm_buf, data, (size_t)size);
	changed = bt_qca_nvm_fit(nvm_buf, (uint32_t)size, baud_code, darwin_address(address) ? address : NULL, said, sizeof(said));
	if (changed < 0) {
		hakios_say("bt-uart: /%s/%s is not a valid Qualcomm NVM\n", directory, name);
		return false;
	}
	hakios_say("bt-uart: /%s/%s patched (%d tags): %s\n", directory, name, changed, said);
	return download_bytes(directory, name, nvm_buf, size);
}

/* Download a Peri TLV rampatch or NVM using Peri framing (0x31 00 f0 ff ... 06 00). */
static bool
peri_download(const char *name, bool is_nvm, uint8_t baud_code)
{
	const char *directory = W->firmware != NULL ? W->firmware : "fw";
	static uint8_t command[BT_QCA_PERI_COMMAND_MOST];
	uint64_t size = 0;
	const uint8_t *data = hakios_image_file(directory, name, &size, NULL);
	struct bt_qca_file f;
	uint32_t count;

	if (data == NULL) {
		hakios_say("bt-uart: no /%s/%s in the RAM disks\n", directory, name);
		return false;
	}
	if (is_nvm) {
		char said[256];
		int changed;

		if (size > sizeof(nvm_buf)) {
			hakios_say("bt-uart: /%s/%s (%llu bytes) exceeds %u byte NVM buffer\n",
			    directory, name, (unsigned long long)size, (unsigned)sizeof(nvm_buf));
			return false;
		}
		memcpy(nvm_buf, data, (size_t)size);
		changed = bt_qca_nvm_fit(nvm_buf, (uint32_t)size, baud_code, NULL, said, sizeof(said));
		if (changed < 0) {
			hakios_say("bt-uart: /%s/%s is not a valid Qualcomm Peri NVM\n", directory, name);
			return false;
		}
		hakios_say("bt-uart: /%s/%s patched (%d tags): %s\n", directory, name, changed, said);
		data = nvm_buf;
	}
	f = bt_qca_identify(data, size > 0xffffffffu ? 0 : (uint32_t)size);
	if (f.kind == BT_QCA_NOT_ONE) {
		hakios_say("bt-uart: /%s/%s (%llu bytes) is not a valid Peri TLV\n", directory, name, (unsigned long long)size);
		return false;
	}
	count = bt_qca_segments((uint32_t)size);
	hakios_say("bt-uart: sending Peri /%s/%s: %s, %llu bytes in %u segments (download mode %u, product %#x, ROM build %#x, "
	    "patch %#x)\n", directory, name, f.kind == BT_QCA_PATCH ? "a TLV patch" : "a TLV configuration",
	    (unsigned long long)size, count, f.mode, f.product, f.rom_build, f.patch_version);
	for (uint32_t i = 0; i < count; i++) {
		unsigned n = bt_qca_peri_segment(command, sizeof(command), data, (uint32_t)size, i);

		if (n == 0 || !transmit(command, n)) {
			hakios_say("bt-uart: Peri segment %u of /%s/%s not sent\n", i, directory, name);
			return false;
		}
		if (bt_qca_answered(f.mode, (uint32_t)size, i)) {
			uint8_t status = 0xff;

			if (!peri_wait_cc(BT_QCA_PERI_OP_PATCH, BT_QCA_PERI_SUB_TLV, &status, 2000, false) ||
			    status != BT_QCA_PERI_STATUS_OK) {
				hakios_say("bt-uart: Peri segment %u refused (status %#x)\n", i, status);
				return false;
			}
		}
	}
	hakios_say("bt-uart: Peri /%s/%s taken\n", directory, name);
	return true;
}

static bool
peri_set_baud(uint32_t target_baud, uint8_t baud_code)
{
	uint8_t cmd[16];
	uint8_t params[2] = { BT_QCA_PERI_SUB_BAUD, baud_code };
	uint8_t status = 0xff;
	unsigned n;

	if (target_baud == active_baud) {
		return true;
	}
	n = bt_qca_peri_command(cmd, sizeof(cmd), BT_QCA_PERI_OP_CTRL, params, sizeof(params));
	hakios_say("bt-uart: switching Peri UART baud %u -> %u (code %#x)\n", active_baud, target_baud, baud_code);
	wr(SE(0x2ac), (1u << 31) | (1u << 1));          /* manual RFR not-ready during baud change */
	if (n == 0 || !transmit(cmd, n)) {
		wr(SE(0x2ac), 0);
		return false;
	}
	sleep_ms(20);                                   /* QTI HAL SetPeriBaudRateReq delay */
	if (!uart_set_baud(target_baud)) {
		wr(SE(0x2ac), 0);
		return false;
	}
	uart_stop_rx();
	wr(SE(0x630), START);
	wr(SE(0x2ac), 0);
	if (!peri_wait_cc(BT_QCA_PERI_OP_CTRL, BT_QCA_PERI_SUB_BAUD, &status, 500, true) ||
	    status != BT_QCA_PERI_STATUS_BAUD_OK) {
		hakios_say("bt-uart: Peri baud switch rejected (status %#x, expected 0x1)\n", status);
		return false;
	}
	hakios_say("bt-uart: Peri baud %u confirmed\n", target_baud);
	return true;
}

static bool
wait_hci_cc(uint16_t opcode, uint8_t event[258], unsigned *len_out, unsigned timeout_ms, bool said)
{
	uint64_t deadline = now_us() + (uint64_t)timeout_ms * 1000ull;

	for (unsigned n = 0; n < 32; n++) {
		int len = receive_event(event, deadline, said);

		if (len <= 0) {
			break;
		}
		if (len >= 7 && event[1] == 0x0e && event[4] == (uint8_t)opcode && event[5] == (uint8_t)(opcode >> 8)) {
			if (len_out != NULL) {
				*len_out = (unsigned)len;
			}
			return true;
		}
	}
	return false;
}

/*
 * Full WCN786x Peri -> BT firmware bring-up:
 *   Peri baud switch -> Arbitrate(0) -> Peri rampatch + NVM -> PeriReset (+ async) ->
 *   IBS wakeup -> ActivateSS(BT) (+ async) -> BT EDL GETVER -> BT rampatch + NVM ->
 *   disable QCA logging -> HCI_Reset -> Read Local Version & BD_ADDR.
 */
static bool
peri_firmware(uint32_t target_baud, bool wifi_early)
{
	static const uint8_t bt_getver[] = { 1, 0x00, 0xfc, 1, BT_QCA_VERSION_REQUEST };
	static const uint8_t log_off[] = { 1, (uint8_t)BT_QCA_LOGGING_OPCODE, (uint8_t)(BT_QCA_LOGGING_OPCODE >> 8), 2, 0x14, 0x00 };
	static const uint8_t hci_reset[] = { 1, 0x03, 0x0c, 0 };
	static const uint8_t read_ver[] = { 1, 0x01, 0x10, 0 };
	static const uint8_t read_bd[] = { 1, 0x09, 0x10, 0 };
	uint8_t cmd[16], evt[258];
	uint8_t baud_code = BT_QCA_BAUD_115200, status = 0xff, b6 = 0, b7 = 0;
	bool need_peri_patch = false;
	unsigned n, len = 0;

	if (!bt_qca_baud_code(target_baud, &baud_code)) {
		hakios_say("bt-uart: bt_baud=%u unsupported; staying at 115200\n", target_baud);
		target_baud = 115200u;
		baud_code = BT_QCA_BAUD_115200;
	}
	if (!peri_set_baud(target_baud, baud_code)) {
		return false;
	}
	/* Arbitrate(ss=0): determine whether Peri needs patching. */
	for (unsigned attempt = 0; attempt < 5; attempt++) {
		uint8_t arb_p[3] = { BT_QCA_PERI_SUB_ARB, 0x00, 0x00 };

		n = bt_qca_peri_command(cmd, sizeof(cmd), BT_QCA_PERI_OP_PATCH, arb_p, sizeof(arb_p));
		status = 0xff;
		if (n == 0 || !transmit(cmd, n) ||
		    !peri_wait_cc(BT_QCA_PERI_OP_PATCH, BT_QCA_PERI_SUB_ARB, &status, 1000, true)) {
			return false;
		}
		if (status == BT_QCA_PERI_STATUS_OK) {
			need_peri_patch = true;
			break;
		}
		if (status == BT_QCA_PERI_STATUS_DONE) {
			hakios_say("bt-uart: Peri already patched (status 0x17)\n");
			need_peri_patch = false;
			break;
		}
		if (status == BT_QCA_PERI_STATUS_BUSY && attempt + 1 < 5) {
			hakios_say("bt-uart: Peri arbitrate busy (0x0b); retrying\n");
			sleep_ms(50);
			continue;
		}
		hakios_say("bt-uart: Peri arbitrate failed (status %#x)\n", status);
		return false;
	}
	if (need_peri_patch) {
		uint8_t rst_p[1] = { BT_QCA_PERI_SUB_RESET };

		if (!peri_download(W->peri_rampatch, false, baud_code)) {
			return false;
		}
		if (W->peri_nvm != NULL && !peri_download(W->peri_nvm, true, baud_code)) {
			return false;
		}
		n = bt_qca_peri_command(cmd, sizeof(cmd), BT_QCA_PERI_OP_CTRL, rst_p, sizeof(rst_p));
		status = 0xff;
		hakios_say("bt-uart: sending PeriReset\n");
		if (n == 0 || !transmit(cmd, n) ||
		    !peri_wait_cc(BT_QCA_PERI_OP_CTRL, BT_QCA_PERI_SUB_RESET, &status, 1000, true) ||
		    status != BT_QCA_PERI_STATUS_OK) {
			hakios_say("bt-uart: PeriReset failed (status %#x)\n", status);
			return false;
		}
		if (!peri_wait_async(BT_QCA_PERI_EVT_PATCH, &b6, &b7, 2000) ||
		    b6 != BT_QCA_PERI_STATUS_OK || b7 != 0x00u) {
			hakios_say("bt-uart: PeriReset async patch notify failed (status %#x subsys %#x)\n", b6, b7);
			return false;
		}
		hakios_say("bt-uart: PeriReset complete (subsys %#x)\n", b7);
		if (!peri_wakeup()) {
			return false;
		}
	}
	/* ActivateSS(ss=1 BT, action=1 activate). */
	{
		uint8_t act_p[3] = { BT_QCA_PERI_SUB_ACT, 0x01, 0x01 };

		n = bt_qca_peri_command(cmd, sizeof(cmd), BT_QCA_PERI_OP_CTRL, act_p, sizeof(act_p));
		status = 0xff;
		hakios_say("bt-uart: sending ActivateSS(BT)\n");
		if (n == 0 || !transmit(cmd, n) ||
		    !peri_wait_cc(BT_QCA_PERI_OP_CTRL, BT_QCA_PERI_SUB_ACT, &status, 1000, true)) {
			return false;
		}
		if (status == BT_QCA_PERI_STATUS_DONE) {
			hakios_say("bt-uart: BT subsystem already active (0x17)\n");
		} else if (status == BT_QCA_PERI_STATUS_OK) {
			if (!peri_wait_async(BT_QCA_PERI_EVT_ACT, &b6, &b7, 2000) ||
			    b6 != 0x01u || b7 != 0x01u) {
				hakios_say("bt-uart: ActivateSS(BT) async failed (subsys %#x state %#x)\n", b6, b7);
				return false;
			}
			hakios_say("bt-uart: ActivateSS(BT) async complete (subsys %#x state %#x)\n", b6, b7);
		} else {
			hakios_say("bt-uart: ActivateSS(BT) failed (status %#x)\n", status);
			return false;
		}
	}
	/* BT subsystem is now active on standard H4 at active_baud. */
	hakios_say("bt-uart: sending BT EDL_PATCH_GETVER\n");
	if (!transmit(bt_getver, sizeof(bt_getver)) || !wait_event(true, 1000)) {
		return false;
	}
	/*
	 * bt_wifi_early=1 (melvincarroz/ios-hyper f227861d): BT_EN has pulsed, Peri is patched/active,
	 * and the BT controller answers EDL_PATCH_GETVER. The rampatch/NVM download that follows is
	 * Bluetooth's alone, so release Wi-Fi bring-up without waiting for it.
	 */
	if (wifi_early) {
		__atomic_store_n(&wifi_may_start, true, __ATOMIC_RELEASE);
		hakios_say("bt-uart: bt_wifi_early=1: the Wi-Fi half may start\n");
	}
	if (!download(W->rampatch)) {
		return false;
	}
	sleep_ms(10);
	if (W->nvm != NULL && !download_bt_nvm(W->nvm, baud_code)) {
		return false;
	}
	if (!transmit(log_off, sizeof(log_off)) || !wait_hci_cc(BT_QCA_LOGGING_OPCODE, evt, &len, 500, false)) {
		hakios_say("bt-uart: QCA logging disable unanswered (continuing)\n");
	}
	if (qca_log_packets) {
		hakios_say("bt-uart: skipped %u QCA debug log ACL packets during bring-up\n", qca_log_packets);
	}
	hakios_say("bt-uart: sending HCI_Reset after the firmware\n");
	if (!transmit(hci_reset, sizeof(hci_reset)) || !wait_event(false, 2000)) {
		return false;
	}
	if (transmit(read_ver, sizeof(read_ver)) && wait_hci_cc(0x1001u, evt, &len, 500, false) &&
	    len >= 15 && evt[6] == 0) {
		hakios_say("bt-uart: local version: HCI %u rev %#x, LMP %u subver %#x, mfr %#x\n",
		    evt[7], evt[8] | (evt[9] << 8), evt[10], evt[13] | (evt[14] << 8), evt[11] | (evt[12] << 8));
	}
	if (transmit(read_bd, sizeof(read_bd)) && wait_hci_cc(0x1009u, evt, &len, 500, false) &&
	    len >= 13 && evt[6] == 0) {
		hakios_say("bt-uart: BD_ADDR %02x:%02x:%02x:%02x:%02x:%02x\n",
		    evt[12], evt[11], evt[10], evt[9], evt[8], evt[7]);
	}
	return true;
}

/* The patch, then the configuration, then HCI_Reset, after which the controller runs what it was given */
static bool
firmware(void)
{
	static const uint8_t reset[] = { 1, 3, 0x0c, 0 };

	if (!download(W->rampatch) || (W->nvm != NULL && !download(W->nvm))) {
		return false;
	}
	hakios_say("bt-uart: sending HCI_Reset after the firmware\n");
	return transmit(reset, sizeof(reset)) && wait_event(false, 500);
}

/* Shared rollback: locks and sleeping are bypassed only at loader return. */
static void
bt_cleanup(void)
{
	__atomic_store_n(&bt_baud_now, 0u, __ATOMIC_RELEASE);
	if (irq_attached) {
		gic_v3_spi_mask(uart_intid);
		gic_v3_spi_detach(uart_intid);
		irq_attached = false;
	}
	if (enable_changed) {
		(void)pmic_write(0x44, 0);
		if (W->enable_power_source_set) {
			(void)pmic_write(0x40, saved_enable[0]);
			(void)pmic_write(0x41, saved_enable[1]);
			(void)pmic_write(0x42, saved_enable[2]);
			(void)pmic_write(0x46, saved_enable[5]);
		}
		enable_changed = false;
		hakios_say("bt-uart: BT_EN low at quiesce\n");
	}
	if (uart_changed) {
		wr(SE(0x604), 2);            /* abort M and S commands; bounded acknowledgement wait */
		wr(SE(0x634), 2);
		if (!wait_clear(SE(0x40), 0x1001, 1000)) {
			hakios_say("bt-uart: UART abort timed out at cleanup\n");
		}
		wr(SE(0x614), 0);
		wr(SE(0x644), 0);
		wr(SE(0xe1c), 0);
		if (io_macro_saved) {
			wr(SE(0x240), saved_io_macro);
			io_macro_saved = false;
		}
		if (clk_sel_saved) {
			wr(SE(0x7c), saved_clk_sel);
			clk_sel_saved = false;
		}
		wr(SE(0x48), 0);
		wr(SE(0x4c), 0);
		uart_changed = false;
	}
	if (rcg_changed) {
		for (unsigned i = 1; i < 5; i++) {
			wr(RCG(4 * i), saved_rcg[i]);
		}
		wr(RCG(0), saved_rcg[0] | 1);
		if (!wait_clear(RCG(0), 1, 500)) {
			hakios_say("bt-uart: RCG restore timed out at cleanup\n");
		}
		rcg_changed = false;
	}
	if (pins_changed) {
		for (unsigned i = 0; i < 5; i++) {
			wr(GPIO_CFG(i == 4 ? W->sw_ctrl : W->uart_pins[i]), saved_pins[i]);
		}
		pins_changed = false;
	}
	if (gcc_votes.count != 0) {
		hakios_say("bt-uart: dropping GCC votes %#x\n", gcc_votes.entry[0].bit);
		(void)hakios_cc_undo(&gcc_votes);
	}
	if (rf_added) {
		uint32_t address = rf_clock + 4, zero = 0;

		hakios_say("bt-uart: RF clock vote off\n");
		(void)rpmh_write(&address, &zero, 1);
		rf_added = false;
	}
	while (rails_added) {
		unsigned idx = --rails_added;

		if (W->supply_keep_on & (1u << idx)) {
			hakios_say("bt-uart: supply %s shared; leaving enable vote on\n", W->supplies[idx]);
			continue;
		}
		uint32_t address = rail[idx] + 4, zero = 0;

		hakios_say("bt-uart: supply %s enable vote off\n", W->supplies[idx]);
		(void)rpmh_write(&address, &zero, 1);
	}
}

/* ---- bt=2: the controller, once it has answered, Darwin's (board/bt_host.c carries the packets) ------------- */

static int
controller_send(const uint8_t *h4, unsigned length)
{
	if (__atomic_load_n(&tx_lost, __ATOMIC_ACQUIRE)) {
		return EIO;
	}
	if (!transmit(h4, length)) {
		__atomic_store_n(&tx_lost, true, __ATOMIC_RELEASE);
		hakios_say("bt-uart: a packet of %u bytes went out in part, or not at all: the controller is out of step with "
		    "what would follow, and is sent nothing more\n", length);
		return EIO;
	}
	return 0;
}

/*
 * Out of step with the controller: what is left of the FIFO's word and what comes until the line has been quiet for
 * 5 ms is thrown away, so that the next byte read is, as like as not, the start of a packet -- for 50 ms at most: a
 * controller that does not pause (a scan's reports back to back) would otherwise keep bluetoothd's packets waiting for
 * seconds, and the next look tries again. -1.
 */
static int
out_of_step(void)
{
	unsigned dropped = rx_left;
	uint64_t until = now_us() + 50000;
	uint8_t byte;

	rx_left = 0;
	while (dropped < 65536 && now_us() < until && receive_byte(&byte, now_us() + 5000 < until ? now_us() + 5000 : until)) {
		dropped++;
	}
	hakios_say("bt-uart: %u more bytes thrown away to be in step again\n", dropped);
	return -1;
}

/* A whole H4 packet from the controller: its type within WAIT_MS, the rest within 200 ms of it; -1: out of step */
static int
controller_receive(uint8_t *h4, unsigned room, unsigned wait_ms)
{
	uint64_t deadline = now_us() + wait_ms * 1000ull;
	unsigned have = 0, length = 0, header, ibs = 0;

	if (room < 5 || __atomic_load_n(&returning, __ATOMIC_ACQUIRE)) {
		return 0;
	}
	for (;;) {
		if (ibs >= 64 || (ibs > 0 && (now_us() >= deadline || __atomic_load_n(&kicked, __ATOMIC_ACQUIRE))) ||
		    !receive_byte_ex(&h4[0], deadline, true)) {
			__atomic_store_n(&kicked, false, __ATOMIC_RELEASE);
			return 0;
		}
		if (!in_band_sleep(h4[0], true)) {
			break;
		}
		ibs++;
	}
	have = 1;
	/* (what a controller sends: ACL 2, SCO 3, an event 4, ISO 5; its header has the length) */
	header = h4[0] == BT_H4_EVENT ? 3 : h4[0] == BT_H4_SCO ? 4 : h4[0] == BT_H4_ACL || h4[0] == BT_H4_ISO ? 5 : 0;
	if (header == 0) {
		hakios_say("bt-uart: a byte %#x from the controller where a packet was to begin: out of step\n", h4[0]);
		return out_of_step();
	}
	deadline = now_us() + 200000;
	while (have < header || have < (length = bt_h4_length(h4, have))) {
		if (length > room) {
			hakios_say("bt-uart: a packet of %u bytes from the controller, room for %u: out of step\n", length, room);
			return out_of_step();
		}
		if (!receive_byte(&h4[have], deadline)) {
			hakios_say("bt-uart: a packet from the controller cut short after %u bytes\n", have);
			return out_of_step();
		}
		have++;
	}
	return (int)have;
}

static const struct board_bt_controller qualcomm_uart_poll = {
	.name = "the Qualcomm controller on the UART", .send = controller_send, .receive = controller_receive,
};

static const struct board_bt_controller qualcomm_uart_irq = {
	.name = "the Qualcomm controller on the UART", .send = controller_send, .receive = controller_receive, .kick = uart_kick,
};

void
hakios_bt_uart_quiesce(void)
{
	bool lock_tx;

	if (!se) {
		return;
	}
	__atomic_store_n(&returning, true, __ATOMIC_RELEASE);
	__atomic_store_n(&tx_lost, true, __ATOMIC_RELEASE);
	lock_tx = ml_get_interrupts_enabled();
	if (lock_tx) {
		uart_kick();
	}
	hakios_bt_host_quiesce();
	if (lock_tx) {
		bool held = false;

		for (unsigned i = 0; i < 2000; i++) {
			if (lck_mtx_try_lock(&bt_uart_tx_lock)) {
				held = true;
				break;
			}
			delay_for_interval(1, NSEC_PER_MSEC);
		}
		if (!held) {
			hakios_say("bt-uart: TX lock still held after 2000 ms at quiesce; skipping UART cleanup to avoid MMIO race\n");
			return;
		}
		bt_cleanup();
		lck_mtx_unlock(&bt_uart_tx_lock);
	} else {
		bt_cleanup();
	}
	__atomic_store_n(&returning, false, __ATOMIC_RELEASE);
}

static void
bt_thread(__unused void *arg, __unused wait_result_t result)
{
	const struct hakios_board *b = hakios_board();
	int mode = 0, fw = 1;
	uint32_t target_baud = W->peri_rom ? 3200000u : 115200u, wifi_early = 0;
	static const uint8_t reset[] = { 1, 3, 0x0c, 0 };
	static const uint8_t getver[] = { 1, 0, 0xfc, 1, 0x19 };

	__atomic_store_n(&wifi_may_start, false, __ATOMIC_RELEASE);
	__atomic_store_n(&bt_baud_now, 0u, __ATOMIC_RELEASE);
	PE_parse_boot_argn("bt", &mode, sizeof(mode));
	/* bt_fw=0: at bt=2, the controller handed over as its ROM runs, without the firmware bluetooth { } names */
	PE_parse_boot_argn("bt_fw", &fw, sizeof(fw));
	/* bt_baud=N: UART speed after Peri GETVER on peri-rom boards (default 3200000; 8000000 supported; 115200 stays at ROM speed) */
	PE_parse_boot_argn("bt_baud", &target_baud, sizeof(target_baud));
	/* bt_wifi_early=1: release Wi-Fi bring-up once BT_EN + Peri patch + BT EDL_PATCH_GETVER succeed (default 0) */
	PE_parse_boot_argn("bt_wifi_early", &wifi_early, sizeof(wifi_early));
	se = ml_io_map(W->serial_engine, 0x4000);
	wrapper = ml_io_map(W->wrapper, 0x1000);
	gcc = ml_io_map(b->clocks.gcc, 0x100000);
	tlmm = ml_io_map(b->pins.tlmm, TLMM_SIZE);
	db = ml_io_map_wcomb(b->rpmh.cmd_db, b->rpmh.cmd_db_size);
	rsc_base = ml_io_map(b->rpmh.rsc, 0x10000);
	if (!se || !wrapper || !gcc || !tlmm || !db || !rsc_base) {
		hakios_say("bt-uart: mapping failed\n");
		if (mode != -1) {
			board_bt_set_state(-1);
		}
		goto done;
	}
	if (!inspect() || mode == -1) {
		if (mode != -1) {
			board_bt_set_state(-1);
		}
		goto done;
	}
	if (!supplies_on() || (!W->peri_rom && !release_reset(10)) || !clocks_on() || (!engine_looked_at && !engine_ready())) {
		goto failed;
	}
	if (W->peri_rom) {
		/* WCN786x ("Ganges"/"Brahma"): set up the UART and verify internal loopback while BT_EN is still
		 * low so TX idles high before the controller comes out of reset, then run the Peri ROM handshake.
		 * Retry once with a clean 100 ms BT_EN low discharge window if the first Peri handshake gets no reply. */
		uint32_t qup_ver = rd(wrapper + 4);
		unsigned primary_sampling = qup_ver >= 0x20050000 ? 16 : 32;
		bool got_version = false, got_reset = false, peri_awake = false;

		hakios_say("bt-uart: QUP HW version %#x (Peri ROM, primary sampling %u)\n", qup_ver, primary_sampling);
		if (!uart_init(primary_sampling, true)) {
			goto failed;
		}
		uart_state("before reset");
		uart_loopback();
		for (unsigned attempt = 0; attempt < 2 && !got_version; attempt++) {
			if (attempt > 0) {
				hakios_say("bt-uart: Peri ROM no reply (attempt %u); pulsing BT_EN low for 100 ms discharge\n", attempt);
				if (!pmic_write(0x44, 0)) {
					goto failed;
				}
			}
			if (!release_reset(attempt > 0 ? 100 : 20)) {
				goto failed;
			}
			uart_state("after reset (pre-flush)");
			uart_stop_rx();
			wr(SE(0x630), START);

			s_irq_seen = 0;
			peri_awake = peri_wakeup();
			uart_state(peri_awake ? "after peri wakeup" : "peri wakeup no reply");
			got_version = peri_getver();
			uart_state(got_version ? "peri getver answered" : "peri getver no answer");
		}

		if (!got_version) {
			s_irq_seen = 0;
			hakios_say("bt-uart: sending Qualcomm EDL_PATCH_GETVER (CTS/RTS)\n");
			got_version = transmit(getver, sizeof(getver)) && wait_event(true, 250);
			uart_state(got_version ? "getver answered" : "getver no answer");
		}
		if (!got_version) {
			s_irq_seen = 0;
			hakios_say("bt-uart: sending HCI_Reset (CTS/RTS)\n");
			got_reset = transmit(reset, sizeof(reset)) && wait_event(false, 250);
			uart_state(got_reset ? "reset answered" : "reset no answer");
		}
		if (!got_version && !got_reset) {
			goto failed;
		}
		if (!got_version) {
			hakios_say("bt-uart: sending Qualcomm EDL_PATCH_GETVER\n");
			if (!transmit(getver, sizeof(getver)) || !wait_event(true, 300)) {
				goto failed;
			}
		}
	} else {
		/* Standard H4 ROM: oversampling (16 from QUP 2.5, 32 before) and CTS depend on the board;
		 * try each configuration in turn after internal loopback, then query EDL_PATCH_GETVER. */
		static const struct { unsigned sampling; bool flow; } ways[] = { { 16, true }, { 16, false }, { 32, true }, { 32, false } };
		bool answered = false;

		hakios_say("bt-uart: QUP HW version %#x\n", rd(wrapper + 4));
		for (unsigned w = 0; w < sizeof(ways) / sizeof(ways[0]) && !answered; w++) {
			if (w > 0) {
				uart_stop_rx();
			}
			if (!uart_init(ways[w].sampling, ways[w].flow)) {
				goto failed;
			}
			uart_state("after setup");
			uart_loopback();
			hakios_say("bt-uart: sending HCI_Reset\n");
			answered = transmit(reset, sizeof(reset)) && wait_event(false, 500);
			uart_state(answered ? "answered" : "no answer");
		}
		if (!answered) {
			goto failed;
		}
		hakios_say("bt-uart: sending Qualcomm EDL_PATCH_GETVER\n");
		if (!transmit(getver, sizeof(getver)) || !wait_event(true, 500)) {
			goto failed;
		}
		if (wifi_early != 0) {
			__atomic_store_n(&wifi_may_start, true, __ATOMIC_RELEASE);
			hakios_say("bt-uart: bt_wifi_early=1: the Wi-Fi half may start\n");
		}
	}
	if (mode == 2 && W->peri_rom) {
		if (!fw || W->peri_rampatch == NULL || W->rampatch == NULL) {
			hakios_say("bt-uart: Peri ROM requires firmware and BT subsystem activation for bt=2%s\n",
			    !fw ? " (bt_fw=0 unsupported)" : " (missing peri-rampatch or rampatch)");
			goto failed;
		}
		if (!peri_firmware(target_baud, wifi_early != 0)) {
			hakios_say("bt-uart: the firmware was not taken\n");
			goto failed;
		}
		hakios_say("bt-uart: identification complete; the firmware taken\n");
	} else if (mode == 2 && W->rampatch != NULL && fw) {
		if (!firmware()) {
			hakios_say("bt-uart: the firmware was not taken\n");
			goto failed;
		}
		hakios_say("bt-uart: identification complete; the firmware taken\n");
	} else {
		hakios_say("bt-uart: identification complete; no firmware downloaded%s\n", mode != 2 ? "" : W->rampatch == NULL ?
		    " (bluetooth { } names none: the controller runs its ROM)" : " (bt_fw=0)");
	}
	if (mode == 2) {
		const struct board_bt_controller *ctrl = &qualcomm_uart_poll;
		int error;

		if (W->interrupt != 0) {
			uart_intid = 32u + W->interrupt;
			wr(SE(0x810), 2);
			/* Mask all M-engine IRQs from asserting the level-triggered GIC SPI: TX polls raw M_IRQ_STATUS
			 * (SE 0x610) directly, so leaving M_DONE/etc. enabled in M_IRQ_EN causes an IRQ storm under split I/O. */
			wr(SE(0x614), 0u);
			wr(SE(0x618), 0xffffffffu);
			wr(SE(0x648), 0xffffffffu);
			if (gic_v3_spi_attach(uart_intid, false, uart_interrupt, NULL) == KERN_SUCCESS) {
				gic_v3_spi_mask(uart_intid);
				irq_attached = true;
				ctrl = &qualcomm_uart_irq;
				hakios_say("bt-uart: attached GIC SPI %u (INTID %u) for RX\n", W->interrupt, uart_intid);
			} else {
				hakios_say("bt-uart: GIC SPI %u attach failed; falling back to polling\n", W->interrupt);
			}
		}
		__atomic_store_n(&bt_baud_now, active_baud, __ATOMIC_RELEASE);
		error = board_bt_start(ctrl);
		if (error != 0) {
			__atomic_store_n(&bt_baud_now, 0u, __ATOMIC_RELEASE);
			hakios_say("bt-uart: not handed to Darwin (%d)\n", error);
			goto failed;
		}
		hakios_say("bt-uart: the controller is Darwin's from here on\n");
		board_bt_set_state(2);
	} else if (mode == 1) {
		board_bt_set_state(3);
	}
	goto done;
 failed:
	hakios_say("bt-uart: bring-up stopped; powering down\n");
	bt_cleanup();
	board_bt_set_state(-1);
 done:
	__atomic_store_n(&bringing_up, false, __ATOMIC_RELEASE);
	hakios_say("bt-uart: done\n");
	thread_terminate(current_thread());
}

void
hakios_bt_uart_init(void)
{
	int mode = 0;
	thread_t thread;

	/* boot-arg bt=-1: read and log only; bt=1: power, UART and HCI identification; bt=2: then the controller
	 * Darwin's (bluetoothd's); bt=0/absent: off. */
	if (!PE_parse_boot_argn("bt", &mode, sizeof(mode)) || (mode != -1 && mode != 1 && mode != 2)) {
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_BLUETOOTH_WCN_UART)) {
		hakios_say("bt-uart: board.dts lists no \"bluetooth-wcn-uart\" feature\n");
		return;
	}
	const struct hakios_board *b = hakios_board();

	if (!W->serial_engine || !W->wrapper || !W->supply_count || W->supply_count > 8 || !W->rf_clock ||
	    W->clock_source > 0xfff44u || (W->clock_source & 3u) != 0 ||
	    !b->clocks.gcc || !b->pins.tlmm || !b->rpmh.rsc || !b->rpmh.cmd_db || !b->spmi.channels) {
		hakios_say("bt-uart: incomplete bluetooth { }, clocks { }, pins { }, rpmh { } or spmi { }\n");
		return;
	}
	if (mode == 1 || mode == 2) {
		__atomic_store_n(&bringing_up, true, __ATOMIC_RELEASE);
		board_bt_set_state(1);
	}
	if (kernel_thread_start(bt_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else if (mode == 1 || mode == 2) {
		__atomic_store_n(&bringing_up, false, __ATOMIC_RELEASE);
		board_bt_set_state(-1);
	}
}
