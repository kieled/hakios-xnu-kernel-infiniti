/*
 * A Synaptics TouchComm (TCM v1) touch screen on SPI (e.g. S3910 on OnePlus 15 / infiniti).
 * Protocol facts: Synaptics TCM v1 (synaptics_tcm_core.{c,h}, synaptics_tcm_touch.c) and this
 * repository's board/synaptics_report.h. GENI/RPMh/SPMI transport follows board/fts.c and
 * board/bt_uart.c.
 *
 * Only with touchscreen=1 on a board that lists "touch-synaptics"; which serial engine, clocks,
 * pins and supplies is the board file's touch { }.
 * touchscreen=-1 only looks: the clocks', pins', RPMh command database entry's and PMIC GPIO's
 * state as the firmware left them, in the log, with nothing powered, configured or sent.
 * No firmware flashing or bootloader write commands; the chip must run its installed application
 * firmware.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/systm.h>

static vm_offset_t tlmm, gcc, se, rsc, cmd_db;
static vm_offset_t avdd_read, avdd_write;

static bool leaving, busy, in_transfer;

#define HAKIOS_MMIO_SYNC
#include "kernel.h"
#include "board.h"
#include "mmio.h"
#include "time.h"

/* On the way out every wait spins: interrupts are off and the other cores stopped. */
static void
synaptics_wait_us(uint32_t us)
{
	if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		spin_us(us);
	} else {
		sleep_us(us);
	}
}
#define sleep_us synaptics_wait_us

#include "log.h"
#define printf hakios_say

static char sleep_event;
static void
synaptics_sleep_ms(uint32_t ms)
{
	if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		spin_us(ms * 1000u);
		return;
	}
	assert_wait_timeout((event_t)&sleep_event, THREAD_UNINT, ms, NSEC_PER_MSEC);
	thread_block(THREAD_CONTINUE_NULL);
}

/* ---- pins (TLMM) ------------------------------------------------------------------------------- */

#define TLMM_PHYS               (hakios_board()->pins.tlmm)
#define HAKIOS_TLMM             tlmm
#include "tlmm.h"

#define WIRED                   (&hakios_board()->touch)
#define PIN_DATA0               ((unsigned)WIRED->data_in)
#define PIN_DATA1               ((unsigned)WIRED->data_out)
#define PIN_CLK                 ((unsigned)WIRED->clock)
#define PIN_CS                  ((unsigned)WIRED->chip_select)
#define PIN_INT                 ((unsigned)WIRED->interrupt)
#define PIN_RESET               ((unsigned)WIRED->reset)
#define PIN_FUNCTION_SPI        1

/* ---- supplies (RPMh VRM + optional PMIC GPIO over SPMI) ---------------------------------------- */

#define CMD_DB_PHYS             (hakios_board()->rpmh.cmd_db)
#define CMD_DB_SIZE             (hakios_board()->rpmh.cmd_db_size)
#define RSC_PHYS                (hakios_board()->rpmh.rsc)
#define RSC_SIZE                0x10000UL
#include "rpmh.h"
#include "cmd_db.h"
#include "spmi.h"

#define VRM_VOLTAGE             0
#define VRM_ENABLE              4
#define VRM_MODE                8
#define VRM_MODE_LDO_HPM        7

static uint32_t
rpmh_address(const char *name)
{
	const struct cmd_db_header *db = (const struct cmd_db_header *)cmd_db;

	if (db == NULL || !hakios_cmd_db_valid(db)) {
		printf("synaptics: command database unavailable\n");
		return 0;
	}
	return hakios_cmd_db_address(db, CMD_DB_SIZE, name);
}

static bool
rpmh_write(const uint32_t *address, const uint32_t *data, unsigned count)
{
	const char *problem;
	bool locking = !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST);

	if (locking) {
		hakios_rpmh_lock();
	}
	problem = hakios_rpmh_send_rsc(rsc, hakios_board()->rpmh.tcs_offset, address, data, count);
	if (locking) {
		hakios_rpmh_unlock();
	}
	if (problem != NULL) {
		printf("synaptics: RPMh: %s\n", problem);
	}
	return problem == NULL;
}

static uint32_t io_supply_at, analog_supply_at;

static bool
supply_on(const char *name, uint32_t millivolts, uint32_t *asked)
{
	uint32_t base = rpmh_address(name);
	uint32_t address[3] = { base + VRM_VOLTAGE, base + VRM_ENABLE, base + VRM_MODE };
	uint32_t data[3] = { millivolts, 1, VRM_MODE_LDO_HPM };

	if (base == 0 || ((base >> 16) & 0xf) != 4) {
		printf("synaptics: no RPMh VRM regulator %s (address %#x)\n", name, base);
		return false;
	}
	printf("synaptics: regulator %s at %#x: %u mV\n", name, base, millivolts);
	*asked = base;
	return rpmh_write(address, data, 3);
}

static void
supply_off(const char *name, uint32_t *asked)
{
	uint32_t address = *asked + VRM_ENABLE, off = 0;

	if (*asked == 0) {
		return;
	}
	*asked = 0;
	printf("synaptics: regulator %s: vote withdrawn\n", name);
	(void)rpmh_write(&address, &off, 1);
}

static bool
pmic_read(vm_offset_t ch, uint8_t reg, uint8_t *val)
{
	const char *problem = NULL;
	bool locking = !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST);

	for (int tries = 0; tries < 5; tries++) {
		if (locking) {
			hakios_spmi_lock();
		}
		problem = hakios_spmi_read(ch, reg, val, 1);
		if (locking) {
			hakios_spmi_unlock();
		}
		if (problem == NULL || strcmp(problem, SPMI_SAYS_DROPPED) != 0) {
			break;
		}
	}
	if (problem != NULL) {
		printf("synaptics: SPMI read %#x: %s\n", reg, problem);
	}
	return problem == NULL;
}

static bool
pmic_write(vm_offset_t ch, uint8_t reg, uint8_t val)
{
	const char *problem = NULL;
	bool locking = !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST);

	for (int tries = 0; tries < 5; tries++) {
		if (locking) {
			hakios_spmi_lock();
		}
		problem = hakios_spmi_write(ch, reg, val);
		if (locking) {
			hakios_spmi_unlock();
		}
		if (problem == NULL || strcmp(problem, SPMI_SAYS_DROPPED) != 0) {
			break;
		}
	}
	if (problem != NULL) {
		printf("synaptics: SPMI write %#x=%#x: %s\n", reg, val, problem);
	}
	return problem == NULL;
}

static const uint8_t avdd_regs[] = { 0x40, 0x41, 0x42, 0x44, 0x45, 0x46 };
static uint8_t avdd_saved[sizeof(avdd_regs)];
static bool avdd_changed;
static uint32_t analog_pin_cfg, analog_pin_io;
static bool analog_pin_saved;

static bool
avdd_map_spmi(bool want_write)
{
	struct hakios_spmi arb = { 0 };

	if (WIRED->analog_enable_ppid == 0) {
		return true;
	}
	if (!hakios_spmi_map(&arb)) {
		printf("synaptics: SPMI arbiter unavailable (version %#x)\n", arb.version);
		return false;
	}
	for (unsigned n = 0; n < arb.channels; n++) {
		if (SPMI_ID_OF(hakios_spmi_channel_map(&arb, n)) == WIRED->analog_enable_ppid) {
			uint32_t owner = hakios_spmi_channel_owner(&arb, n);

			avdd_read = hakios_spmi_observer(&arb, n);
			if (owner == arb.system) {
				avdd_write = hakios_spmi_map_write(&arb, n);
			}
			printf("synaptics: AVDD PMIC GPIO PPID %#x is channel %u (owner EE %u, ours %u)\n",
			    WIRED->analog_enable_ppid, n, owner, arb.system);
			if (want_write && avdd_write == 0) {
				printf("synaptics: AVDD PMIC GPIO PPID %#x is not writable by this EE\n",
				    WIRED->analog_enable_ppid);
				return false;
			}
			return avdd_read != 0;
		}
	}
	printf("synaptics: no SPMI channel for AVDD PPID %#x\n", WIRED->analog_enable_ppid);
	return false;
}

static bool
avdd_on(void)
{
	if (WIRED->analog_enable_ppid != 0) {
		uint8_t subtype = 0;

		if (!avdd_map_spmi(true)) {
			return false;
		}
		if (!pmic_read(avdd_read, 0x05, &subtype)) {
			return false;
		}
		if (subtype < 0x10 || subtype > 0x15) {
			printf("synaptics: AVDD PPID %#x subtype %#x is not LV/MV GPIO\n",
			    WIRED->analog_enable_ppid, subtype);
			return false;
		}
		for (unsigned i = 0; i < sizeof(avdd_regs); i++) {
			if (!pmic_read(avdd_read, avdd_regs[i], &avdd_saved[i])) {
				return false;
			}
		}
		avdd_changed = true;
		/* Match ts_gpio_avdd_on-state: VIN1 (power-source=1), pull-down 10uA, CMOS med drive, output-only high, enabled. */
		if (!pmic_write(avdd_write, 0x41, 0x01) ||
		    !pmic_write(avdd_write, 0x42, 0x04) ||
		    !pmic_write(avdd_write, 0x45, 0x02) ||
		    !pmic_write(avdd_write, 0x40, 0x01) ||
		    !pmic_write(avdd_write, 0x44, 0x80) ||
		    !pmic_write(avdd_write, 0x46, 0x80)) {
			return false;
		}
		{
			uint8_t r40 = 0, r41 = 0, r42 = 0, r44 = 0, r45 = 0, r46 = 0;
			synaptics_wait_us(500);
			(void)pmic_read(avdd_read, 0x40, &r40);
			(void)pmic_read(avdd_read, 0x41, &r41);
			(void)pmic_read(avdd_read, 0x42, &r42);
			(void)pmic_read(avdd_read, 0x44, &r44);
			(void)pmic_read(avdd_read, 0x45, &r45);
			(void)pmic_read(avdd_read, 0x46, &r46);
			printf("synaptics: AVDD PMIC GPIO %#x driven high (40=%02x 41=%02x 42=%02x 44=%02x 45=%02x 46=%02x)\n",
			    WIRED->analog_enable_ppid, r40, r41, r42, r44, r45, r46);
		}
		return true;
	}
	if (WIRED->analog_supply != NULL) {
		return supply_on(WIRED->analog_supply, 3000, &analog_supply_at);
	}
	if (WIRED->analog_enable >= 0) {
		gpio_output((unsigned)WIRED->analog_enable, true, PULL_NONE, 2);
		printf("synaptics: AVDD TLMM gpio%d driven high\n", WIRED->analog_enable);
	}
	return true;
}

static void
avdd_off(void)
{
	if (avdd_changed && avdd_write != 0) {
		/* Drive low first, then restore original PMIC GPIO configuration. */
		(void)pmic_write(avdd_write, 0x44, 0x00);
		for (unsigned i = 0; i < sizeof(avdd_regs); i++) {
			(void)pmic_write(avdd_write, avdd_regs[i], avdd_saved[i]);
		}
		avdd_changed = false;
	}
	if (WIRED->analog_supply != NULL) {
		supply_off(WIRED->analog_supply, &analog_supply_at);
	}
	if (analog_pin_saved && WIRED->analog_enable >= 0) {
		wr(GPIO_IO((unsigned)WIRED->analog_enable), analog_pin_io & 2);
		wr(GPIO_CFG((unsigned)WIRED->analog_enable), analog_pin_cfg);
		analog_pin_saved = false;
	}
}

/* ---- clocks (GCC) ------------------------------------------------------------------------------ */

#define GCC_PHYS                (hakios_board()->clocks.gcc)
#define GCC_SIZE                0x100000UL
#define GCC_VOTE                (gcc + WIRED->vote_register)
#define VOTE_QUP_CORE_2X        (1u << WIRED->vote[0])
#define VOTE_QUP_CORE           (1u << WIRED->vote[1])
#define VOTE_QUP_M_AHB          (1u << WIRED->vote[2])
#define VOTE_QUP_S_AHB          (1u << WIRED->vote[3])
#define VOTE_SE                 (1u << WIRED->vote[4])
#define GCC_QUP_M_AHB_CBCR      (gcc + WIRED->m_ahb_clock)
#define GCC_QUP_S_AHB_CBCR      (gcc + WIRED->s_ahb_clock)
#define GCC_SE_CBCR             (gcc + WIRED->se_clock)
#define GCC_SE_RCG_OFF          (WIRED->clock_source != 0 ? WIRED->clock_source : WIRED->se_clock + 0x04)
#define GCC_SE_CMD              (gcc + GCC_SE_RCG_OFF)
#define GCC_SE_CFG              (gcc + GCC_SE_RCG_OFF + 0x04)
#define GCC_SE_DFSR             (gcc + GCC_SE_RCG_OFF + 0x14)
#define GCC_SE_PERF_CFG(l)      (gcc + GCC_SE_RCG_OFF + 0x1c + 4 * (l))
#define GCC_SE_PERF_M(l)        (gcc + GCC_SE_RCG_OFF + 0x5c + 4 * (l))
#define GCC_SE_PERF_N(l)        (gcc + GCC_SE_RCG_OFF + 0x9c + 4 * (l))
#define CLOCK_OFF               (1u << 31)
#define XO_HZ                   19200000

#include "qcom_cc.h"

static void
synaptics_gcc_lock(void)
{
	if (!__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		hakios_gcc_lock();
	}
}

static void
synaptics_gcc_unlock(void)
{
	if (!__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		hakios_gcc_unlock();
	}
}

static uint32_t se_source_hz, se_clock_select;
static struct hakios_cc gcc_cc = { .name = "gcc", .vote_lock = synaptics_gcc_lock, .vote_unlock = synaptics_gcc_unlock };
static struct hakios_cc_journal gcc_journal;

#define GENI_SPI_NAME           "synaptics"
#include "geni_spi.h"

static bool
clocks_on(uint32_t target_hz)
{
	static const struct hakios_cc_rcg xo = { .source = 0, .halves = 2 };
	const uint32_t wrapper_votes = VOTE_QUP_CORE_2X | VOTE_QUP_CORE | VOTE_QUP_M_AHB | VOTE_QUP_S_AHB;

	gcc_cc.base = gcc;
	(void)hakios_cc_votes_on(&gcc_journal, &gcc_cc, WIRED->vote_register, wrapper_votes, "qup wrapper");
	if (rd(GCC_SE_DFSR) & 1) {
		se_source_hz = 0;
		se_clock_select = 0;
		for (uint32_t level = 0; level < 8; level++) {
			uint32_t hz = rcg_rate(rd(GCC_SE_PERF_CFG(level)), rd(GCC_SE_PERF_M(level)),
			    rd(GCC_SE_PERF_N(level)));

			if (hz >= target_hz && (se_source_hz == 0 || hz < se_source_hz)) {
				se_source_hz = hz;
				se_clock_select = level;
			}
		}
		if (se_source_hz == 0) {
			/* Fall back to the highest preset rate if all presets are below target_hz. */
			for (uint32_t level = 0; level < 8; level++) {
				uint32_t hz = rcg_rate(rd(GCC_SE_PERF_CFG(level)), rd(GCC_SE_PERF_M(level)),
				    rd(GCC_SE_PERF_N(level)));

				if (hz > se_source_hz) {
					se_source_hz = hz;
					se_clock_select = level;
				}
			}
		}
		if (se_source_hz == 0) {
			printf("synaptics: no usable DFS preset clock rate\n");
			return false;
		}
	} else {
		if (!hakios_cc_rcg_set(&gcc_journal, &gcc_cc, GCC_SE_RCG_OFF, &xo, 8, "se")) {
			printf("synaptics: SE RCG update failed (cmd %#x)\n", rd(GCC_SE_CMD));
			return false;
		}
		se_source_hz = XO_HZ;
		se_clock_select = 0;
	}
	(void)hakios_cc_votes_on(&gcc_journal, &gcc_cc, WIRED->vote_register, VOTE_SE, "se");
	const uint32_t votes = wrapper_votes | VOTE_SE;
	if ((rd(GCC_VOTE) & votes) != votes) {
		printf("synaptics: GCC clock votes not accepted (%#x)\n", rd(GCC_VOTE));
		return false;
	}
	for (int i = 0; i < 1000; i++) {
		if (hakios_cc_cbcr_ready(rd(GCC_QUP_M_AHB_CBCR)) &&
		    hakios_cc_cbcr_ready(rd(GCC_QUP_S_AHB_CBCR)) && !(rd(GCC_SE_CBCR) & CLOCK_OFF)) {
			return true;
		}
		synaptics_wait_us(10);
	}
	printf("synaptics: clocks stay off: %#x %#x %#x\n", rd(GCC_QUP_M_AHB_CBCR),
	    rd(GCC_QUP_S_AHB_CBCR), rd(GCC_SE_CBCR));
	return false;
}

/* ---- SPI transport (GENI + GPIO SPI mode-0 fallback) ------------------------------------------- */

#define SE_PHYS                 ((vm_offset_t)WIRED->serial_engine)
#define SE_SIZE                 0x4000UL

static void
bitbang_init(void)
{
	gpio_output(PIN_CS, true, PULL_NONE, 4);
	gpio_output(PIN_CLK, false, PULL_NONE, 4);
	gpio_output(PIN_DATA1, false, PULL_NONE, 4);
	gpio_configure(PIN_DATA0, 0, PULL_NONE, 4, false);
}

static bool
bitbang_transfer(const uint8_t *tx, uint8_t *rx, uint32_t length)
{
	gpio_set(PIN_CS, false);
	synaptics_wait_us(10);
	for (uint32_t i = 0; i < length; i++) {
		uint8_t out = tx ? tx[i] : 0, in = 0;

		for (int bit = 7; bit >= 0; bit--) {
			gpio_set(PIN_DATA1, (out >> bit) & 1);
			synaptics_wait_us(1);
			gpio_set(PIN_CLK, true);
			synaptics_wait_us(1);
			in = (uint8_t)((in << 1) | gpio_get(PIN_DATA0));
			gpio_set(PIN_CLK, false);
		}
		if (rx) {
			rx[i] = in;
		}
	}
	synaptics_wait_us(5);
	gpio_set(PIN_CS, true);
	return true;
}

static bool (*spi_transfer)(const uint8_t *, uint8_t *, uint32_t) = geni_transfer;

static bool
tcm_spi_xfer(const uint8_t *tx, uint8_t *rx, uint32_t len)
{
	bool ok;

	if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		return false;
	}
	__atomic_store_n(&in_transfer, true, __ATOMIC_SEQ_CST);
	ok = spi_transfer(tx, rx, len);
	__atomic_store_n(&in_transfer, false, __ATOMIC_SEQ_CST);
	return ok;
}

/* ---- Synaptics TCM v1 protocol ----------------------------------------------------------------- */

#include "synaptics_report.h"

#define TCM_MARKER                      0xa5
#define TCM_PADDING                     0x5a

#define TCM_CMD_IDENTIFY                0x02
#define TCM_CMD_ENABLE_REPORT           0x05
#define TCM_CMD_DISABLE_REPORT          0x06
#define TCM_CMD_RUN_APP_FW              0x14
#define TCM_CMD_GET_APP_INFO            0x20
#define TCM_CMD_SET_TOUCH_REPORT_CONFIG 0x26

#define TCM_STATUS_IDLE                 0x00
#define TCM_STATUS_OK                   0x01
#define TCM_STATUS_BUSY                 0x02
#define TCM_STATUS_CONTINUED_READ       0x03

#define TCM_REPORT_IDENTIFY             0x10
#define TCM_REPORT_TOUCH                0x11

#define TCM_TOUCH_END                   0x00
#define TCM_TOUCH_FOREACH_OBJECT        0x02
#define TCM_TOUCH_FOREACH_END           0x03
#define TCM_TOUCH_OBJECT_N_INDEX        0x06
#define TCM_TOUCH_OBJECT_N_CLASS        0x07
#define TCM_TOUCH_OBJECT_N_X            0x08
#define TCM_TOUCH_OBJECT_N_Y            0x09

#define TCM_BUF_MAX                     512
#define TCM_TOUCH_BYTES                 (SYNAPTICS_CONTACTS * SYNAPTICS_CONTACT_BYTES)

static uint8_t tcm_tx[TCM_BUF_MAX], tcm_rx[TCM_BUF_MAX], tcm_cont[TCM_BUF_MAX];
static uint32_t flip, spi_hz = 10000000, trace;
static uint32_t panel_x, panel_y;
static struct { bool down; uint32_t x, y; } contact[SYNAPTICS_CONTACTS];
static struct { uint32_t polls, reports, bad, spi_fail, positions; } seen;

/*
 * Read one TCM v1 message. `prefill' bytes are read in the first SPI transfer (at least 4: marker,
 * code, length[2]). Any remaining payload bytes (+ trailing 0x5a padding) are fetched via continued
 * reads ({ 0xa5, 0x03, data..., 0x5a }).
 */
static bool
tcm_read_msg(uint8_t *code_out, uint8_t *payload, uint32_t max_payload, uint32_t *len_out, uint32_t prefill)
{
	if (prefill < 4) {
		prefill = 4;
	}
	if (prefill > TCM_BUF_MAX) {
		prefill = TCM_BUF_MAX;
	}
	memset(tcm_tx, 0xff, prefill);
	memset(tcm_rx, 0, prefill);
	if (!tcm_spi_xfer(tcm_tx, tcm_rx, prefill)) {
		seen.spi_fail++;
		return false;
	}
	if (tcm_rx[0] != TCM_MARKER) {
		return false;
	}
	uint8_t code = tcm_rx[1];
	uint32_t length = (uint32_t)tcm_rx[2] | ((uint32_t)tcm_rx[3] << 8);

	*code_out = code;
	*len_out = 0;

	if (code == TCM_STATUS_IDLE || code == TCM_STATUS_BUSY || code == TCM_STATUS_CONTINUED_READ) {
		return true;
	}
	if (length > max_payload) {
		/* Drain nothing past our buffer; report the unexpected size. */
		*len_out = length;
		return false;
	}
	uint32_t total = 4 + length + 1;
	uint32_t have = prefill > 4 ? prefill - 4 : 0;
	if (have > length) {
		have = length;
	}
	if (have > 0 && payload != NULL) {
		memcpy(payload, tcm_rx + 4, have);
	}
	if (total > prefill) {
		uint32_t remain = total - prefill;

		if (remain == 1) {
			/* Only the trailing padding byte remained; nothing to clock out. */
		} else {
			if (remain + 2 > TCM_BUF_MAX) {
				return false;
			}
			synaptics_wait_us(50);
			memset(tcm_tx, 0xff, remain + 2);
			memset(tcm_cont, 0, remain + 2);
			if (!tcm_spi_xfer(tcm_tx, tcm_cont, remain + 2)) {
				seen.spi_fail++;
				return false;
			}
			if (tcm_cont[0] != TCM_MARKER || tcm_cont[1] != TCM_STATUS_CONTINUED_READ) {
				return false;
			}
			uint32_t copy = length - have;
			if (copy > 0 && payload != NULL) {
				memcpy(payload + have, tcm_cont + 2, copy);
			}
		}
	}
	*len_out = length;
	return true;
}

/* Send a TCM v1 command and wait up to `timeout_ms' for its response (skipping async reports). */
static bool
tcm_command(uint8_t cmd, const uint8_t *cmd_data, uint32_t cmd_len,
    uint8_t *resp_code, uint8_t *resp_buf, uint32_t resp_max, uint32_t *resp_len, uint32_t timeout_ms)
{
	if (3 + cmd_len > TCM_BUF_MAX) {
		return false;
	}
	tcm_tx[0] = cmd;
	tcm_tx[1] = (uint8_t)(cmd_len & 0xff);
	tcm_tx[2] = (uint8_t)((cmd_len >> 8) & 0xff);
	if (cmd_len > 0 && cmd_data != NULL) {
		memcpy(tcm_tx + 3, cmd_data, cmd_len);
	}
	if (!tcm_spi_xfer(tcm_tx, tcm_rx, 3 + cmd_len)) {
		seen.spi_fail++;
		return false;
	}
	for (uint32_t elapsed = 0; elapsed < timeout_ms && !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST); elapsed += 2) {
		synaptics_sleep_ms(2);
		uint8_t code = 0;
		uint32_t len = 0;

		if (!tcm_read_msg(&code, resp_buf, resp_max, &len, 4)) {
			continue;
		}
		if (code == TCM_STATUS_IDLE || code == TCM_STATUS_BUSY || code == TCM_STATUS_CONTINUED_READ) {
			continue;
		}
		/* Async reports have code >= 0x10; command responses are 0x01..0x0f (or 0xff). */
		if (code >= 0x10 && code != 0xff) {
			continue;
		}
		*resp_code = code;
		*resp_len = len;
		return true;
	}
	return false;
}

static void
synaptics_reset(void)
{
	gpio_set(PIN_RESET, false);
	synaptics_sleep_ms(10);
	uint32_t irq_lo = gpio_get(PIN_INT);
	gpio_set(PIN_RESET, true);
	synaptics_sleep_ms(30);
	uint32_t irq_30 = gpio_get(PIN_INT);
	synaptics_sleep_ms(70);
	printf("synaptics: after reset: reset=%u irq_lo=%u irq_30=%u irq_100=%u miso=%u\n",
	    gpio_get(PIN_RESET), irq_lo, irq_30, gpio_get(PIN_INT), gpio_get(PIN_DATA0));
}

static bool
synaptics_probe(void)
{
	uint8_t buf[256];
	uint8_t code = 0;
	uint32_t len = 0;
	bool got_id = false;

	/* Match ColorOS syna_tcm_detect_device(): write 1-byte 0x07, then read 4 bytes with 0xff MOSI. */
	tcm_tx[0] = 0x07;
	tcm_rx[0] = 0;
	(void)tcm_spi_xfer(tcm_tx, tcm_rx, 1);
	synaptics_wait_us(100);

	/* First drain any boot REPORT_IDENTIFY already queued after reset. */
	for (unsigned attempt = 0; attempt < 5; attempt++) {
		if (tcm_read_msg(&code, buf, sizeof(buf), &len, 4)) {
			if (code == TCM_REPORT_IDENTIFY && len >= 24) {
				got_id = true;
				break;
			}
			if (code == TCM_STATUS_IDLE) {
				break;
			}
		} else if (attempt == 0) {
			printf("synaptics: raw initial SPI bytes: %02x %02x %02x %02x\n",
			    tcm_rx[0], tcm_rx[1], tcm_rx[2], tcm_rx[3]);
		}
		synaptics_sleep_ms(10);
	}

	if (!got_id) {
		for (unsigned attempt = 0; attempt < 5; attempt++) {
			if (tcm_command(TCM_CMD_IDENTIFY, NULL, 0, &code, buf, sizeof(buf), &len, 200) &&
			    code == TCM_STATUS_OK && len >= 24) {
				got_id = true;
				break;
			}
			synaptics_sleep_ms(20);
		}
	}
	if (!got_id) {
		printf("synaptics: CMD_IDENTIFY failed (last rx %02x %02x %02x %02x, code %#x len %u)\n",
		    tcm_rx[0], tcm_rx[1], tcm_rx[2], tcm_rx[3], code, len);
		return false;
	}

	uint8_t ver = buf[0], mode = buf[1];
	char part[17];
	for (unsigned i = 0; i < 16; i++) {
		uint8_t c = buf[2 + i];
		part[i] = (c >= 0x20 && c < 0x7f) ? (char)c : '\0';
	}
	part[16] = '\0';
	uint32_t build_id = (uint32_t)buf[18] | ((uint32_t)buf[19] << 8) |
	    ((uint32_t)buf[20] << 16) | ((uint32_t)buf[21] << 24);
	uint32_t max_wr = (uint32_t)buf[22] | ((uint32_t)buf[23] << 8);
	printf("synaptics: TCM v%u mode %#x part \"%s\" build %u max_write %u\n",
	    ver, mode, part, build_id, max_wr);

	if (mode != 0x01) {
		printf("synaptics: mode %#x is not application firmware (0x01); requesting RUN_APP_FW\n", mode);
		if (!tcm_command(TCM_CMD_RUN_APP_FW, NULL, 0, &code, buf, sizeof(buf), &len, 500) ||
		    code != TCM_STATUS_OK) {
			printf("synaptics: RUN_APP_FW failed (code %#x); no firmware is flashed\n", code);
			return false;
		}
		synaptics_sleep_ms(100);
		if (!tcm_command(TCM_CMD_IDENTIFY, NULL, 0, &code, buf, sizeof(buf), &len, 200) ||
		    code != TCM_STATUS_OK || len < 24 || buf[1] != 0x01) {
			printf("synaptics: still not in application mode (mode %#x)\n", len >= 2 ? buf[1] : 0xff);
			return false;
		}
	}

	/* Query application info for firmware coordinate bounds. */
	if (tcm_command(TCM_CMD_GET_APP_INFO, NULL, 0, &code, buf, sizeof(buf), &len, 200) &&
	    code == TCM_STATUS_OK && len >= 38) {
		uint32_t fw_max_x = (uint32_t)buf[32] | ((uint32_t)buf[33] << 8);
		uint32_t fw_max_y = (uint32_t)buf[34] | ((uint32_t)buf[35] << 8);
		uint32_t fw_objs = (uint32_t)buf[36] | ((uint32_t)buf[37] << 8);
		printf("synaptics: app_info: max_x=%u max_y=%u max_objects=%u (board %ux%u)\n",
		    fw_max_x, fw_max_y, fw_objs, panel_x, panel_y);
		if (fw_max_x >= 100 && fw_max_y >= 100) {
			panel_x = fw_max_x;
			panel_y = fw_max_y;
		}
	} else {
		printf("synaptics: GET_APP_INFO unavailable (code %#x len %u), using board %ux%u\n",
		    code, len, panel_x, panel_y);
	}

	/* Configure the exact 10x5-byte report format parsed by board/synaptics_report.h. */
	static const uint8_t report_cfg[] = {
		TCM_TOUCH_FOREACH_OBJECT,
		TCM_TOUCH_OBJECT_N_INDEX, 4,
		TCM_TOUCH_OBJECT_N_CLASS, 4,
		TCM_TOUCH_OBJECT_N_X, 16,
		TCM_TOUCH_OBJECT_N_Y, 16,
		TCM_TOUCH_FOREACH_END,
		TCM_TOUCH_END,
	};
	if (!tcm_command(TCM_CMD_SET_TOUCH_REPORT_CONFIG, report_cfg, sizeof(report_cfg),
	    &code, buf, sizeof(buf), &len, 200) || code != TCM_STATUS_OK) {
		printf("synaptics: SET_TOUCH_REPORT_CONFIG failed (code %#x)\n", code);
		return false;
	}

	uint8_t touch_report_id = TCM_REPORT_TOUCH;
	if (!tcm_command(TCM_CMD_ENABLE_REPORT, &touch_report_id, 1,
	    &code, buf, sizeof(buf), &len, 200) || code != TCM_STATUS_OK) {
		printf("synaptics: ENABLE_REPORT(0x11) failed (code %#x)\n", code);
		return false;
	}
	printf("synaptics: touch report configured (10x5 bytes) and enabled\n");
	return true;
}

static void
synaptics_dispatch(const struct synaptics_contact parsed[SYNAPTICS_CONTACTS])
{
	for (uint32_t id = 0; id < SYNAPTICS_CONTACTS; id++) {
		if (!parsed[id].active) {
			if (contact[id].down) {
				hakios_touch_post(HAKIOS_TOUCH_UP, id, contact[id].x, contact[id].y);
				contact[id].down = false;
			}
			continue;
		}
		uint32_t x = parsed[id].x;
		uint32_t y = parsed[id].y;
		if (flip & 1) { x = 65535 - x; }
		if (flip & 2) { y = 65535 - y; }
		if (!contact[id].down) {
			if (trace && seen.positions < 40) {
				printf("synaptics: finger %u DOWN at %u,%u\n", id, x, y);
			}
			hakios_touch_post(HAKIOS_TOUCH_DOWN, id, x, y);
		} else if (contact[id].x != x || contact[id].y != y) {
			hakios_touch_post(HAKIOS_TOUCH_MOVE, id, x, y);
		}
		contact[id].down = true;
		contact[id].x = x;
		contact[id].y = y;
		seen.positions++;
	}
}

static void
synaptics_release(void)
{
	struct synaptics_contact empty[SYNAPTICS_CONTACTS] = { 0 };
	synaptics_dispatch(empty);
}

/* ---- lifecycle & quiesce ----------------------------------------------------------------------- */

#define PINS                    6
static unsigned pin_number[PINS];
static uint32_t pin_found_cfg[PINS], pin_found_io[PINS];
static bool pins_found;

static void
pins_record(void)
{
	const unsigned pins[PINS] = { PIN_DATA0, PIN_DATA1, PIN_CLK, PIN_CS, PIN_INT, PIN_RESET };

	for (unsigned i = 0; i < PINS; i++) {
		pin_number[i] = pins[i];
		pin_found_cfg[i] = rd(GPIO_CFG(pins[i]));
		pin_found_io[i] = rd(GPIO_IO(pins[i]));
	}
	if (WIRED->analog_enable_ppid == 0 && WIRED->analog_supply == NULL && WIRED->analog_enable >= 0) {
		analog_pin_cfg = rd(GPIO_CFG((unsigned)WIRED->analog_enable));
		analog_pin_io = rd(GPIO_IO((unsigned)WIRED->analog_enable));
		analog_pin_saved = true;
	}
	__atomic_store_n(&pins_found, true, __ATOMIC_SEQ_CST);
}

static void
synaptics_power_off(void)
{
	uint32_t dropped = 0;

	for (unsigned i = 0; i < gcc_journal.count; i++) {
		dropped |= gcc_journal.entry[i].kind == CC_KIND_VOTE ? gcc_journal.entry[i].bit : 0;
	}
	if (!__atomic_load_n(&pins_found, __ATOMIC_SEQ_CST)) {
		return;
	}
	gpio_output(PIN_RESET, false, PULL_UP, 8);
	avdd_off();
	supply_off(WIRED->io_supply, &io_supply_at);
	(void)hakios_cc_undo(&gcc_journal);
	for (unsigned i = 0; i < PINS; i++) {
		if (pin_number[i] != PIN_RESET) {
			wr(GPIO_IO(pin_number[i]), pin_found_io[i] & 2);
		}
		wr(GPIO_CFG(pin_number[i]), pin_found_cfg[i]);
	}
	__atomic_store_n(&pins_found, false, __ATOMIC_SEQ_CST);
	printf("synaptics: powered off: in reset, clock votes %#x dropped, pins as found\n", dropped);
}

static bool
synaptics_bring_up(void)
{
	printf("synaptics: SE %#x, reset gpio%u, IRQ gpio%u, IO %s, AVDD ppid %#x\n",
	    WIRED->serial_engine, PIN_RESET, PIN_INT, WIRED->io_supply, WIRED->analog_enable_ppid);
	pins_record();
	gpio_output(PIN_RESET, false, PULL_NONE, 8);
	gpio_configure(PIN_INT, 0, PULL_UP, 8, false);
	synaptics_sleep_ms(5);
	/* Match ColorOS syna_hw_power_on order: AVDD -> 10ms -> VDDI -> 10ms -> RESET. */
	if (!avdd_on()) {
		return false;
	}
	synaptics_sleep_ms(10);
	if (!supply_on(WIRED->io_supply, 1800, &io_supply_at)) {
		return false;
	}
	synaptics_sleep_ms(15);

	const char *problem = "SPI clocks unavailable";
	if (clocks_on(spi_hz)) {
		printf("synaptics: GENI fw %#x, if_disable %#x, hw_param0 %#x\n",
		    rd(GENI_FW_REVISION_RO), rd(GENI_IF_DISABLE_RO), rd(SE_HW_PARAM_0));
		problem = geni_spi_init(spi_hz);
		if (problem == NULL) {
			/* Match android.dts hbp_spi@0 spi-cs-setup = <50 0>: CS_CLK_DLY is bits [19:10]. */
			wr(SPI_DELAY_COUNTERS, 50u << 10);
		}
	}
	if (problem == NULL) {
		gpio_configure(PIN_DATA0, PIN_FUNCTION_SPI, PULL_NONE, 4, false);
		gpio_configure(PIN_DATA1, PIN_FUNCTION_SPI, PULL_NONE, 4, false);
		gpio_configure(PIN_CLK, PIN_FUNCTION_SPI, PULL_NONE, 4, false);
		gpio_configure(PIN_CS, PIN_FUNCTION_SPI, PULL_NONE, 4, false);
		spi_transfer = geni_transfer;
		uint32_t divider = (rd(GENI_SER_M_CLK_CFG) >> 4) & 0xfff;
		printf("synaptics: GENI SPI source %u Hz, select %u, divider %u, actual %u Hz (pins %#x %#x %#x %#x)\n",
		    se_source_hz, se_clock_select, divider, divider ? se_source_hz / divider : 0,
		    rd(GPIO_CFG(PIN_DATA0)), rd(GPIO_CFG(PIN_DATA1)), rd(GPIO_CFG(PIN_CLK)), rd(GPIO_CFG(PIN_CS)));
		synaptics_reset();
		if (synaptics_probe()) {
			return true;
		}
		printf("synaptics: GENI SPI probe failed; trying GPIO SPI mode 0\n");
	} else {
		printf("synaptics: %s; trying GPIO SPI mode 0\n", problem);
	}

	spi_transfer = bitbang_transfer;
	bitbang_init();
	synaptics_reset();
	if (synaptics_probe()) {
		printf("synaptics: GPIO SPI ready: MISO gpio%u, MOSI gpio%u, CLK gpio%u, CS gpio%u\n",
		    PIN_DATA0, PIN_DATA1, PIN_CLK, PIN_CS);
		return true;
	}
	gpio_set(PIN_CS, true);
	return false;
}

static bool looking_only;
static uint32_t look_mask = 0xf;

/* Read-only inspection (touchscreen=-1): touches zero hardware state. */
static void
synaptics_look(void)
{
	if ((look_mask & 1) && cmd_db != 0) {
		const struct cmd_db_header *db = (const struct cmd_db_header *)cmd_db;
		uint32_t addr = rpmh_address(WIRED->io_supply);

		printf("synaptics: cmd_db \"%s\" -> %#x\n", WIRED->io_supply, addr);
		if (addr == 0 && hakios_cmd_db_valid(db)) {
			/* List candidate LDO/VRM names so mismatches are visible in one run. */
			for (unsigned s = 0; s < CMD_DB_SLAVES; s++) {
				if (db->slave[s].id != CMD_DB_VRM) {
					continue;
				}
				const struct cmd_db_entry *e;
				unsigned printed = 0;
				for (unsigned i = 0; (e = hakios_cmd_db_entry(db, CMD_DB_SIZE, s, i)) != NULL; i++) {
					char n[9];
					memcpy(n, e->id, 8);
					n[8] = '\0';
					if ((n[0] == 'L' || n[0] == 'l') && (printed < 24 || strnstr(n, "4", 8) != NULL)) {
						printf("synaptics: cmd_db VRM \"%s\" = %#x\n", n, e->address);
						printed++;
					}
				}
			}
		}
	}
	if ((look_mask & 2) && WIRED->analog_enable_ppid != 0 && avdd_map_spmi(false)) {
		uint8_t sub = 0, vals[sizeof(avdd_regs)] = { 0 };
		(void)pmic_read(avdd_read, 0x05, &sub);
		for (unsigned i = 0; i < sizeof(avdd_regs); i++) {
			(void)pmic_read(avdd_read, avdd_regs[i], &vals[i]);
		}
		printf("synaptics: AVDD PPID %#x subtype %#x regs 40..46 = %02x %02x %02x %02x %02x %02x\n",
		    WIRED->analog_enable_ppid, sub, vals[0], vals[1], vals[2], vals[3], vals[4], vals[5]);
	}
	if ((look_mask & 4) && tlmm != 0) {
		printf("synaptics: pins cs/clk/miso/mosi cfg %#x %#x %#x %#x, reset %#x/%u, int %#x/%u\n",
		    rd(GPIO_CFG(PIN_CS)), rd(GPIO_CFG(PIN_CLK)), rd(GPIO_CFG(PIN_DATA0)), rd(GPIO_CFG(PIN_DATA1)),
		    rd(GPIO_CFG(PIN_RESET)), rd(GPIO_IO(PIN_RESET)), rd(GPIO_CFG(PIN_INT)), rd(GPIO_IO(PIN_INT)));
	}
	if ((look_mask & 8) && gcc != 0) {
		printf("synaptics: as found (touchscreen=-1: looking only): votes %#x, clocks %#x %#x %#x, "
		    "rcg(%#x) cmd %#x cfg %#x dfs %#x\n",
		    rd(GCC_VOTE), rd(GCC_QUP_M_AHB_CBCR), rd(GCC_QUP_S_AHB_CBCR), rd(GCC_SE_CBCR),
		    GCC_SE_RCG_OFF, rd(GCC_SE_CMD), rd(GCC_SE_CFG), rd(GCC_SE_DFSR));
	}
	printf("synaptics: touchscreen=-1 (mask %#x): nothing powered, configured or sent\n", look_mask);
}

static bool
synaptics_begin(void)
{
	__atomic_store_n(&busy, true, __ATOMIC_SEQ_CST);
	if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		__atomic_store_n(&busy, false, __ATOMIC_SEQ_CST);
		return false;
	}
	return true;
}

static void
synaptics_done(void)
{
	__atomic_store_n(&busy, false, __ATOMIC_SEQ_CST);
}

#define SYNAPTICS_LIFT_US               250000
#define SYNAPTICS_TROUBLE_FORGOTTEN_US  (60 * 1000000ull)
#define SYNAPTICS_ACTIVE_PERIOD_US      4152u           /* ~240.8 Hz (2x 120.42 Hz panel) fixed-deadline cadence during/after touch */
#define SYNAPTICS_IDLE_PERIOD_US        20000u          /* 50 Hz warm-idle GPIO158 polling (1..5 s without touch) */
#define SYNAPTICS_DEEP_IDLE_PERIOD_US   50000u          /* 20 Hz deep-idle GPIO158 polling (>= 5 s without touch) */
#define SYNAPTICS_RECENT_TOUCH_US       1000000ull      /* stay at 240.8 Hz for 1000 ms after last touch activity */
#define SYNAPTICS_DEEP_IDLE_US          5000000ull      /* drop to 20 Hz after 5 s without touch activity */
#define SYNAPTICS_MAX_DRAIN_PER_TICK    4u              /* bounded multi-report drain while PIN_INT remains low */
#define SYNAPTICS_ACTIVE_SAFETY_US      500000ull       /* infrequent safety SPI poll while finger down w/o IRQ */
#define SYNAPTICS_IDLE_SAFETY_US        2000000ull      /* infrequent safety SPI poll when idle (0.5 Hz) */
#define SYNAPTICS_STATS_PERIOD_US       (60 * 1000000ull)

static struct { unsigned failures, resets; uint64_t last_good_us, last_failure_us; } trouble;
static uint64_t last_touch_us, last_spi_poll_us, last_stats_us;

static void
synaptics_heard(uint64_t now)
{
	trouble.failures = 0;
	trouble.last_good_us = now;
	if (trouble.resets != 0 && now - trouble.last_failure_us >= SYNAPTICS_TROUBLE_FORGOTTEN_US) {
		trouble.resets = 0;
	}
}

static bool
synaptics_poll_once(bool *touched_or_active, bool *drained_report)
{
	uint8_t payload[256];
	uint8_t code = 0;
	uint32_t len = 0;
	bool pending = !gpio_get(PIN_INT), active = false;
	uint64_t now = now_us();

	*drained_report = false;
	for (unsigned id = 0; id < SYNAPTICS_CONTACTS; id++) {
		active |= contact[id].down;
	}
	if (pending || active) {
		*touched_or_active = true;
	}
	if (pending) {
		last_touch_us = now;
	}
	if (!pending) {
		uint64_t safety_us = active ? SYNAPTICS_ACTIVE_SAFETY_US : SYNAPTICS_IDLE_SAFETY_US;

		if (now - last_spi_poll_us < safety_us) {
			return true;
		}
	}
	last_spi_poll_us = now;
	seen.polls++;
	bool read_ok = tcm_read_msg(&code, payload, sizeof(payload), &len, 4 + TCM_TOUCH_BYTES + 1);
	now = now_us();

	if (read_ok && code == TCM_STATUS_IDLE) {
		if (active && now - trouble.last_good_us >= SYNAPTICS_LIFT_US) {
			synaptics_release();
		}
		return true;
	}
	if (read_ok && code == TCM_REPORT_TOUCH) {
		struct synaptics_contact parsed[SYNAPTICS_CONTACTS];

		if (synaptics_parse_contacts(payload, len, panel_x, panel_y, parsed)) {
			synaptics_heard(now);
			last_touch_us = now;
			*touched_or_active = true;
			*drained_report = true;
			seen.reports++;
			synaptics_dispatch(parsed);
			return true;
		}
		seen.bad++;
		if (seen.bad <= 4) {
			printf("synaptics: invalid touch report len=%u: %02x %02x %02x %02x %02x\n",
			    len, payload[0], payload[1], payload[2], payload[3], payload[4]);
		}
	} else if (read_ok && (code == TCM_STATUS_BUSY || code >= 0x10)) {
		/* Non-touch async report (status, etc.): harmless. */
		if (code >= 0x10) {
			*drained_report = true;
		}
		return true;
	} else {
		seen.bad++;
		trouble.last_failure_us = now;
		if (seen.bad <= 4) {
			printf("synaptics: bad read: ok=%u code=%#x len=%u raw=%02x %02x %02x %02x\n",
			    read_ok, code, len, tcm_rx[0], tcm_rx[1], tcm_rx[2], tcm_rx[3]);
		}
		if (active && now - trouble.last_good_us >= SYNAPTICS_LIFT_US) {
			printf("synaptics: nothing believable for %u ms with finger down: lifted\n",
			    (unsigned)((now - trouble.last_good_us) / 1000));
			synaptics_release();
		}
		if (++trouble.failures >= 125) {
			synaptics_release();
			printf("synaptics: %u consecutive errors (spi_fail %u); recovery %u/3\n",
			    trouble.failures, seen.spi_fail, trouble.resets);
			if (trouble.resets++ >= 3) {
				return false;
			}
			synaptics_reset();
			if (!synaptics_probe()) {
				return false;
			}
			trouble.failures = 0;
		}
	}
	return true;
}

static bool
synaptics_poll(bool *touched_or_active)
{
	for (unsigned n = 0; n < SYNAPTICS_MAX_DRAIN_PER_TICK; n++) {
		bool drained = false;

		if (!synaptics_poll_once(touched_or_active, &drained)) {
			return false;
		}
		if (!drained || gpio_get(PIN_INT) || __atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
			break;
		}
	}
	return true;
}

static void
synaptics_thread(__unused void *parameter, __unused wait_result_t result)
{
	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	gcc = ml_io_map(GCC_PHYS, GCC_SIZE);
	cmd_db = ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);
	if (looking_only) {
		if (tlmm && gcc) {
			synaptics_look();
		}
		thread_terminate(current_thread());
		return;
	}
	se = ml_io_map(SE_PHYS, SE_SIZE);
	rsc = ml_io_map(RSC_PHYS, RSC_SIZE);
	if (!synaptics_begin()) {
		thread_terminate(current_thread());
		return;
	}
	if (!tlmm || !gcc || !se || !rsc || !cmd_db || !synaptics_bring_up()) {
		printf("synaptics: touchscreen unavailable\n");
		synaptics_power_off();
		synaptics_done();
		thread_terminate(current_thread());
		return;
	}
	synaptics_done();
	printf("synaptics: touchscreen ready, %ux%u, %u contacts; polling 240.8 Hz active / 50 Hz warm-idle / 20 Hz deep-idle\n",
	    panel_x, panel_y, SYNAPTICS_CONTACTS);

	uint64_t active_period_abs, idle_period_abs, deep_idle_period_abs;
	nanoseconds_to_absolutetime((uint64_t)SYNAPTICS_ACTIVE_PERIOD_US * NSEC_PER_USEC, &active_period_abs);
	nanoseconds_to_absolutetime((uint64_t)SYNAPTICS_IDLE_PERIOD_US * NSEC_PER_USEC, &idle_period_abs);
	nanoseconds_to_absolutetime((uint64_t)SYNAPTICS_DEEP_IDLE_PERIOD_US * NSEC_PER_USEC, &deep_idle_period_abs);

	uint64_t start_us = now_us();
	trouble.last_good_us = start_us;
	last_touch_us = start_us;
	last_spi_poll_us = start_us;
	last_stats_us = start_us;

	bool fast_mode = true;
	uint64_t next_deadline = mach_absolute_time();

	while (synaptics_begin()) {
		bool touched_or_active = false;

		if (!synaptics_poll(&touched_or_active)) {
			synaptics_release();
			printf("synaptics: stopped after repeated controller errors\n");
			synaptics_power_off();
			synaptics_done();
			break;
		}
		uint64_t now = now_us();
		if (now - last_stats_us >= SYNAPTICS_STATS_PERIOD_US) {
			last_stats_us = now;
			printf("synaptics: polls %u, reports %u, bad %u, spi_fail %u, positions %u, IRQ %s\n",
			    seen.polls, seen.reports, seen.bad, seen.spi_fail, seen.positions,
			    gpio_get(PIN_INT) ? "high" : "low");
		}
		bool want_fast = touched_or_active || (now - last_touch_us < SYNAPTICS_RECENT_TOUCH_US);
		bool deep_idle = !want_fast && (now - last_touch_us >= SYNAPTICS_DEEP_IDLE_US);
		synaptics_done();

		if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
			break;
		}
		if (want_fast) {
			uint64_t cur = mach_absolute_time();

			if (!fast_mode || next_deadline + active_period_abs <= cur) {
				next_deadline = cur + active_period_abs;
			} else {
				next_deadline += active_period_abs;
			}
			fast_mode = true;
			clock_delay_until(next_deadline);
		} else {
			fast_mode = false;
			next_deadline = mach_absolute_time() + (deep_idle ? deep_idle_period_abs : idle_period_abs);
			clock_delay_until(next_deadline);
		}
	}
	thread_terminate(current_thread());
}

void
hakios_synaptics_init(void)
{
	int32_t enabled = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("touchscreen", &enabled, sizeof(enabled)) || !enabled) {
		return;
	}
	looking_only = enabled == -1;
	if (hakios_board()->pins.tlmm == 0 || hakios_board()->clocks.gcc == 0 || hakios_board()->rpmh.cmd_db == 0) {
		printf("synaptics: disabled: SoC file missing pins/clocks/rpmh\n");
		return;
	}
	if (WIRED->serial_engine == 0 || WIRED->io_supply == NULL) {
		printf("synaptics: disabled: board file missing touch { }\n");
		return;
	}
	panel_x = WIRED->max_x != 0 ? WIRED->max_x : 12719;
	panel_y = WIRED->max_y != 0 ? WIRED->max_y : 27719;
	/* touch_flip=MASK: invert reported axes (bit 0 flips X, bit 1 flips Y; default 0) */
	PE_parse_boot_argn("touch_flip", &flip, sizeof(flip));
	/* touch_trace=1: log the first 40 decoded touch positions to the kernel log */
	PE_parse_boot_argn("touch_trace", &trace, sizeof(trace));
	/* touch_look_mask=MASK: subsystems inspected by touchscreen=-1 (bit 0 cmd-db, 1 AVDD SPMI, 2 TLMM, 3 GCC; default 0xf) */
	PE_parse_boot_argn("touch_look_mask", &look_mask, sizeof(look_mask));
	/* synaptics_spi_hz=HZ: GENI SPI clock frequency in Hz (1..20 MHz, default 10000000) */
	PE_parse_boot_argn("synaptics_spi_hz", &spi_hz, sizeof(spi_hz));
	if (spi_hz < 1000000 || spi_hz > 20000000) {
		printf("synaptics: invalid synaptics_spi_hz=%u (allowed 1..20 MHz)\n", spi_hz);
		return;
	}
	if (kernel_thread_start(synaptics_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		printf("synaptics: cannot start touchscreen thread\n");
	}
}

void
hakios_synaptics_quiesce(void)
{
	__atomic_store_n(&leaving, true, __ATOMIC_SEQ_CST);
	for (unsigned i = 0; i < 100 && __atomic_load_n(&busy, __ATOMIC_SEQ_CST); i++) {
		spin_us(1000);
	}
	if (!__atomic_load_n(&pins_found, __ATOMIC_SEQ_CST)) {
		return;
	}
	if (__atomic_load_n(&in_transfer, __ATOMIC_SEQ_CST)) {
		if (spi_transfer == geni_transfer) {
			printf("synaptics: at the run's end: transfer cut off: cancelling GENI\n");
			geni_recover();
		} else {
			printf("synaptics: at the run's end: transfer cut off: raising CS\n");
			gpio_set(PIN_CS, true);
		}
	}
	synaptics_power_off();
}
