/*
 * The backlight driver itself (drivers/board/backlight.c),
 * run as a host program: the kernel's interfaces are workbench/fakekernel, the registers a model of the
 * hardware's (a Qualcomm DSI controller 2.5 and the display's clocks, as Linux's SDE driver and the phones'
 * device trees describe them). workbench/run.sh builds it for the host and for aarch64, the second run
 * under qemu-aarch64 (so the driver's arm64 code runs, its barriers included).
 *
 *   backlight_driver_test SCENARIO      one scenario a process: the driver keeps its state in statics
 */
#include <pthread.h>
#include <time.h>
#include <unistd.h>

#include "fakekernel.h"

extern char log_text[];

/* ---- the hardware's model ----------------------------------------------------------------------- */

#define DSI_BASE        0x0ae94000u
#define GCC_BASE        0x00100000u
#define DISPCC_BASE     0x0af00000u
#define DPU13_MDP_BASE  0x09800000u
#define DPU13_CTL0_BASE (DPU13_MDP_BASE + 0x20000u)
#define DPU13_DSPP0     (DPU13_MDP_BASE + 0x106000u)
#define DPU13_DSPP1     (DPU13_MDP_BASE + 0x10e000u)

struct dsi_model {
	uint32_t version, ctrl, status, dma_ctrl, length, tpg, int_enables, int_status;
	uint32_t fifo[16];
	unsigned fifo_n;
	bool deaf;                      /* never says a command was sent */
	unsigned deaf_for;              /* ... or not for so many commands, from the next on */
	bool erring;                    /* every command ends with the error bit (INT_CTRL bit 24) set */
	unsigned reads_since_clear;     /* (video mode: a frame ends a few reads after VIDEO_DONE was cleared) */
	unsigned busy_reads;            /* (command mode: so many reads of STATUS busy after a command) */
	/* what the panel was sent */
	uint32_t sent[4096];
	unsigned sent_n;
	struct { uint8_t type; uint32_t value; } events[4096];
	unsigned events_n;
	uint8_t short0[64];
	unsigned short0_n;
	uint8_t adfr_page;                      /* current BOE AD296 vendor page (0x00 normal, 0x2d ADFR) */
	uint8_t adfr_codes[64];                 /* 0x83 min-fps codes written on page 0x2d */
	unsigned adfr_n;
	unsigned errors;                /* something done out of the protocol */
	char error[160];
	unsigned accesses;
	unsigned writes;                /* writes into the controller's registers */
	bool cmd_mode_during_send;
	bool to_be_emptied, reset_asked;        /* the FIFO after a command: reset before the next */
} m;

struct clock_model {
	uint32_t gcc_disp_ahb, gdsc, ahb;
	uint32_t gdsc_offset, ahb_offset;
	bool ahb_stuck;                         /* the display registers' clock does not come on when asked */
	unsigned clk_seq, gcc_off_seq, ahb_off_seq;
} c;

struct dpu13_colour_model {
	bool active;
	uint32_t ctl_flush, dspp_flush[2];
	uint32_t pcc[2][16];
} dpu13;

static void
model_error(const char *what)
{
	m.errors++;
	snprintf(m.error, sizeof(m.error), "%s", what);
	fprintf(stderr, "MODEL: %s\n", what);
}

/* the command in the FIFO, read as the controller would, then what the panel does with it */
static void
model_trigger(void)
{
	uint8_t b[64];
	unsigned type;

	if ((m.ctrl & 1) == 0) {
		model_error("triggered with the controller off");
	}
	if ((m.ctrl & 4) == 0) {
		model_error("triggered without the command engine");
	}
	if (m.tpg != ((1u << 1) | (1u << 2) | (3u << 16))) {
		model_error("triggered without the TPG DMA FIFO selected");
	}
	if ((m.dma_ctrl & (1u << 28)) == 0 || (m.dma_ctrl & (3u << 30)) != 0) {
		model_error("triggered without embedded mode, or broadcast");
	}
	if (m.dma_ctrl & (1u << 26)) {
		model_error("triggered in low power mode: a panel takes its brightness at high speed");
	}
	/* a command goes between two frames: after one's end (video), not while one is on its way (command) */
	if ((m.ctrl & 2) && !(m.int_status & 0x10000)) {
		model_error("triggered in the middle of a frame (video mode)");
	}
	if (!(m.ctrl & 2) && m.busy_reads != 0) {
		model_error("triggered while a frame is on its way to the panel (command mode)");
	}
	if (m.to_be_emptied) {
		model_error("the FIFO was not emptied after the command before");
	}
	m.to_be_emptied = true;
	if (m.fifo_n == 0 || (m.fifo_n & 1) != 0 || m.length == 0 || m.length > m.fifo_n * 4 || (m.length & 3) != 0) {
		model_error("FIFO words and length do not agree");
	}
	m.cmd_mode_during_send = (m.ctrl & 4) != 0;
	for (unsigned i = 0; i < m.fifo_n && i < 16; i++) {
		memcpy(b + 4 * i, &m.fifo[i], 4);
	}
	type = b[2] & 0x3f;
	if ((b[3] & 0x80) == 0) {
		model_error("not marked the last command");
	}
	if (type == 0x39) {
		unsigned wc = b[0] | b[1] << 8;

		if ((b[3] & 0x40) == 0) {
			model_error("long write missing LONG flag");
		} else if (wc == 4 && b[4] == 0xff && b[5] == 0x5a && b[6] == 0xa5 &&
		    (b[7] == 0x2d || b[7] == 0x00)) {
			m.adfr_page = b[7];
			m.events[m.events_n++ % 4096] = (typeof(m.events[0])){ 0xff, b[7] };
		} else if (wc == 3 && b[4] == 0x83 && b[6] == 0x00) {
			if (m.adfr_page != 0x2d) {
				model_error("ADFR 0x83 min-fps written outside page 0x2d");
			}
			m.adfr_codes[m.adfr_n++ % 64] = b[5];
			m.events[m.events_n++ % 4096] = (typeof(m.events[0])){ 0x83, b[5] };
		} else if (wc == 3 && b[4] == 0x51) {
			if (m.adfr_page != 0x00) {
				model_error("brightness 0x51 written while panel on non-zero vendor page");
			}
			uint32_t raw = (uint32_t)b[5] << 8 | b[6];     /* the panels here: MSB first (0: dark) */
			m.sent[m.sent_n++ % 4096] = raw;
			m.events[m.events_n++ % 4096] = (typeof(m.events[0])){ 0x51, raw };
		} else {
			model_error("long write that is not 0x51 or BOE AD296 ADFR");
		}
	} else if (type == 0x15) {
		if (b[0] != 0x51) {
			model_error("short write that is not 0x51");
		}
		m.sent[m.sent_n++ % 4096] = b[1];
		m.events[m.events_n++ % 4096] = (typeof(m.events[0])){ 0x51, b[1] };
	} else if (type == 0x05) {
		if (b[1] != 0x00) {
			model_error("short0 write with non-zero second byte");
		}
		if (b[0] == 0x10) {
			model_error("DCS 0x10 sleep-in is forbidden");
		}
		if (b[0] != 0x28 && b[0] != 0x29) {
			model_error("unexpected DCS short0 command");
		}
		m.short0[m.short0_n++ % 64] = b[0];
		m.events[m.events_n++ % 4096] = (typeof(m.events[0])){ b[0], b[0] };
	} else {
		model_error("neither a DCS short nor a long write");
	}
	m.fifo_n = 0;
	if (m.deaf_for != 0) {
		m.deaf_for--;
	} else if (!m.deaf) {
		m.int_status |= 1;              /* CMD_MODE_DMA_DONE */
	}
	if (m.erring) {
		m.int_status |= 0x1000000;      /* DSI_ERROR */
	}
	m.busy_reads = 3;
}

uint32_t
hakios_test_rd(vm_offset_t a)
{
	if (a >= DSI_BASE && a < DSI_BASE + 0x400) {
		m.accesses++;
		switch (a - DSI_BASE) {
		case 0x000: return m.version;
		case 0x004: return m.ctrl;
		case 0x008:
			if (m.busy_reads) {
				m.busy_reads--;
				return m.status | 4;
			}
			return m.status;
		case 0x03c: return m.dma_ctrl;
		case 0x110:
			if ((m.ctrl & 2) && !(m.int_status & 0x10000) && ++m.reads_since_clear > 3) {
				m.int_status |= 0x10000;        /* the frame ends */
			}
			return m.int_status | m.int_enables;
		default: return 0;
		}
	}
	if (a == GCC_BASE + 0x27004) {
		return c.gcc_disp_ahb;
	}
	if (a == DISPCC_BASE + c.gdsc_offset) {
		return c.gdsc;
	}
	if (a == DISPCC_BASE + c.ahb_offset) {
		return c.ahb;
	}
	if (dpu13.active) {
		if (a == DPU13_CTL0_BASE + 0x18u) { return dpu13.ctl_flush; }
		if (a == DPU13_CTL0_BASE + 0x13cu) { return dpu13.dspp_flush[0]; }
		if (a == DPU13_CTL0_BASE + 0x140u) { return dpu13.dspp_flush[1]; }
		if (a >= DPU13_DSPP0 + 0x1700u && a < DPU13_DSPP0 + 0x1740u) {
			return dpu13.pcc[0][(a - (DPU13_DSPP0 + 0x1700u)) / 4u];
		}
		if (a >= DPU13_DSPP1 + 0x1700u && a < DPU13_DSPP1 + 0x1740u) {
			return dpu13.pcc[1][(a - (DPU13_DSPP1 + 0x1700u)) / 4u];
		}
	}
	model_error("read of a register the driver has no business with");
	return 0;
}

void
hakios_test_wr(vm_offset_t a, uint32_t v)
{
	const uint32_t status_bits = 0x1u | 0x100u | 0x400u | 0x1000u | 0x4000u | 0x10000u | 0x100000u | 0x1000000u |
	    0x10000000u | 0x40000000u;

	if (a >= DSI_BASE && a < DSI_BASE + 0x400) {
		m.accesses++;
		m.writes++;
		switch (a - DSI_BASE) {
		case 0x004:
			m.ctrl = v;
			return;
		case 0x03c:
			m.dma_ctrl = v;
			return;
		case 0x04c:
			m.length = v;
			return;
		case 0x090:
			if (v == 1) {
				model_trigger();
			}
			return;
		case 0x110:
			m.int_status &= ~(v & status_bits);     /* written 1: cleared */
			m.int_enables = v & ~status_bits;
			if (v & 0x10000) {
				m.reads_since_clear = 0;
			}
			return;
		case 0x15c:
			m.tpg = v;
			return;
		case 0x17c:
			if (m.tpg == 0) {
				model_error("FIFO written with the TPG off");
			}
			if (m.fifo_n < 16) {
				m.fifo[m.fifo_n++] = v;
			}
			return;
		case 0x1ec:
			if (v == 0) {
				m.fifo_n = 0;
				m.to_be_emptied = m.to_be_emptied && !m.reset_asked;
			}
			m.reset_asked = v == 1;
			return;
		default:
			model_error("write to a DSI register the driver has no business with");
			return;
		}
	}
	if (a == GCC_BASE + 0x27004) {
		c.clk_seq++;
		if ((c.gcc_disp_ahb & 1u) && !(v & 1u)) {
			c.gcc_off_seq = c.clk_seq;
		}
		c.gcc_disp_ahb = v;
		return;
	}
	if (a == DISPCC_BASE + c.ahb_offset) {
		c.clk_seq++;
		if ((c.ahb & 1u) && !(v & 1u)) {
			c.ahb_off_seq = c.clk_seq;
		}
		c.ahb = v & 1 && !c.ahb_stuck ? v & ~0x80000000u : v | 0x80000000u;     /* on when asked */
		return;
	}
	if (dpu13.active) {
		if (a == DPU13_CTL0_BASE + 0x18u) { dpu13.ctl_flush = v; return; }
		if (a == DPU13_CTL0_BASE + 0x13cu) { dpu13.dspp_flush[0] = v; return; }
		if (a == DPU13_CTL0_BASE + 0x140u) { dpu13.dspp_flush[1] = v; return; }
		if (a >= DPU13_DSPP0 + 0x1700u && a < DPU13_DSPP0 + 0x1740u) {
			dpu13.pcc[0][(a - (DPU13_DSPP0 + 0x1700u)) / 4u] = v;
			return;
		}
		if (a >= DPU13_DSPP1 + 0x1700u && a < DPU13_DSPP1 + 0x1740u) {
			dpu13.pcc[1][(a - (DPU13_DSPP1 + 0x1700u)) / 4u] = v;
			return;
		}
	}
	model_error("write to a register the driver has no business with");
}

vm_offset_t
ml_io_map(vm_offset_t phys, vm_size_t size __unused)
{
	return phys;            /* (an address of the model's: hakios_test_rd/wr tell them apart) */
}

/* ---- the driver, and the board table it reads (arch/arm64/boot/dts/, through tools/boards.py) -------------- */

static volatile uint32_t thermal_bl_changed_calls;
static volatile bool thermal_bl_last_off;
void
hakios_thermal_backlight_changed(bool off)
{
	__atomic_store_n(&thermal_bl_last_off, off, __ATOMIC_RELEASE);
	__atomic_fetch_add(&thermal_bl_changed_calls, 1u, __ATOMIC_ACQ_REL);
}

#include "board/board.c"
#define HAKIOS_MMIO_TEST 1
#define HAKIOS_BACKLIGHT_TEST_NOTIFY 1
#include "board/backlight.c"

/* ---- the scenarios ------------------------------------------------------------------------------ */

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; printf("FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	printf(__VA_ARGS__); printf("\n"); } } while (0)

/* wait (up to `ms`) until `cond` holds */
#define WAIT_FOR(cond, ms) do { for (int waited_ = 0; !(cond) && waited_ < (ms); waited_ += 5) usleep(5000); } while (0)

/*
 * Wait until the driver has stopped talking to the controller (no access for a tenth of a second): a
 * command is noted by the model the moment it is triggered, and the driver still has the FIFO to empty
 * and the controller's setup to put back after that.
 */
static void
settle(void)
{
	for (int tries = 0; tries < 40; tries++) {
		unsigned before = m.accesses;

		usleep(100000);
		if (m.accesses == before) {
			return;
		}
	}
}

static uint32_t
last_sent(void)
{
	return m.sent_n ? m.sent[(m.sent_n - 1) % 4096] : 0;
}

static void
phone(const char *name, bool video)
{
	board = name;
	m.version = 0x20050000;
	m.ctrl = video ? 0x1f3 : 0x1f5;         /* on, lanes, video or command */
	c.gcc_disp_ahb = 0x8000000b & ~1u;      /* (as the firmware leaves it: asked off) */
	c.gdsc = 0x80000000;
	c.ahb = 0x80000000;                     /* off */
	c.gdsc_offset = strcmp(name, "phone-cmd") == 0 ? 0x3000 : 0x1004;
	c.ahb_offset = strcmp(name, "phone-cmd") == 0 ? 0x2080 : 0x1050;
}

static void
command_panel(void)
{
	uint32_t ctrl0;

	phone("phone-cmd", false);
	ctrl0 = m.ctrl;
	boot_args = "backlight=2 bl_level=500";
	hakios_backlight_init();
	CHECK(strcmp(get_string("backend"), "dcs") == 0, "%s", get_string("backend"));
	CHECK(logged("version 2.5"), "the controller's version logged");
	CHECK(logged(": 1 to 2047, 2 bytes MSB first, command mode"), "the profile said: %s", log_text);
	CHECK(c.gcc_disp_ahb & 1, "the clock controller's bus clock asked for");
	CHECK(!(c.ahb & 0x80000000u), "the display registers' clock running");
	WAIT_FOR(m.sent_n >= 1, 1000);
	CHECK(m.sent_n >= 1 && last_sent() == bl_level_to_raw(500, 1, 2047), "boot level sent: %u", last_sent());
	set("level", 1000);
	WAIT_FOR(last_sent() == 2047, 2000);
	CHECK(last_sent() == 2047, "full: %u", last_sent());
	WAIT_FOR(get("raw") == 2047, 1000);     /* (the driver notes it once the controller says it was sent) */
	CHECK(get("shown") == 1000, "shown %u", get("shown"));
	CHECK(get("raw") == 2047, "raw %u", get("raw"));
	set("level", 0);
	WAIT_FOR(last_sent() == 1, 2000);
	CHECK(last_sent() == 1, "lowest: %u", last_sent());
	settle();
	/* the ramp went down in steps, not in one jump, and never out of the panel's range */
	CHECK(m.sent_n >= 4, "%u commands", m.sent_n);
	for (unsigned i = 0; i < m.sent_n; i++) {
		CHECK(m.sent[i] >= 1 && m.sent[i] <= 2047, "command %u: %u", i, m.sent[i]);
	}
	CHECK(m.ctrl == ctrl0, "the controller's setup as it was: %#x", m.ctrl);
	CHECK(m.tpg == 0 && m.fifo_n == 0, "the TPG off and the FIFO empty after");
	CHECK(m.errors == 0, "%s", m.error);
	hakios_backlight_quiesce();
	CHECK(last_sent() == 0x133, "left at the init level for the loader: %u", last_sent());
}

/* what the firmware left in the controller's setup for commands is put aside for a command and put back */
static void
setup_put_back(void)
{
	const uint32_t left = (3u << 30) | (1u << 26) | 0x55;   /* broadcast to both controllers, low power, and more */

	phone("phone-cmd", false);
	m.dma_ctrl = left;
	boot_args = "backlight=2 bl_level=500";
	hakios_backlight_init();
	WAIT_FOR(m.sent_n >= 1, 1000);
	set("level", 900);
	WAIT_FOR(last_sent() == bl_level_to_raw(900, 1, 2047), 3000);
	settle();
	CHECK(last_sent() == bl_level_to_raw(900, 1, 2047) && m.sent_n >= 2, "commands were sent: %u, the last %u", m.sent_n, last_sent());
	CHECK(m.errors == 0, "each to this controller alone, at high speed: %s", m.error);
	CHECK(m.dma_ctrl == left, "and the setup is as the firmware left it: %#x", m.dma_ctrl);
	/* a send cut off half way (the other cores stopped as it ran) leaves its own setup and words in the FIFO: the run's
	 * end's send does not take that setup for the firmware's, and starts from an empty FIFO */
	m.dma_ctrl = (left & ~((3u << 30) | (1u << 26))) | (1u << 28);
	m.tpg = 1;
	hakios_backlight_quiesce();
	CHECK(m.dma_ctrl == left, "at the run's end, the firmware's setup put back, not a cut-off send's: %#x", m.dma_ctrl);
	CHECK(m.errors == 0, "%s", m.error);
}

/* a controller without the command FIFO (before 2.2), and one the firmware did not leave running: not touched */
/* the first version that has the command FIFO, 2.2, is used; 2.1 is not */
static void
controller_2_2(void)
{
	phone("phone-cmd", false);
	m.version = 0x20020000;
	boot_args = "backlight=2 bl_level=500";
	hakios_backlight_init();
	WAIT_FOR(m.sent_n >= 1, 1000);
	CHECK(m.sent_n >= 1 && !logged("not a DSI controller of 2.2"), "2.2: the level sent: %s", log_text);
}

static void
controller_2_1(void)
{
	phone("phone-cmd", false);
	m.version = 0x20010000;
	boot_args = "backlight=2 bl_level=500";
	hakios_backlight_init();
	usleep(200000);
	CHECK(logged("not a DSI controller of 2.2 or later") && m.sent_n == 0, "2.1: not touched: %s", log_text);
}

static void
controller_not_usable(void)
{
	phone("phone-cmd", false);
	m.version = 0x10030000;
	boot_args = "backlight=2 bl_level=500";
	hakios_backlight_init();
	usleep(300000);
	CHECK(logged("not a DSI controller of 2.2 or later"), "an old controller is said to be one: %s", log_text);
	CHECK(m.sent_n == 0 && m.writes == 0 && m.errors == 0, "and nothing is written into it: %u commands, %u writes", m.sent_n, m.writes);
	set("level", 1000);
	usleep(300000);
	CHECK(m.sent_n == 0 && m.writes == 0, "nor later, when a level is asked for");
}

static void
controller_off(void)
{
	phone("phone-cmd", false);
	m.ctrl &= ~1u;
	boot_args = "backlight=2 bl_level=500";
	hakios_backlight_init();
	usleep(300000);
	CHECK(logged("the controller is off (the firmware did not leave the panel lit through it)"), "said: %s", log_text);
	CHECK(m.sent_n == 0 && m.writes == 0 && m.errors == 0, "nothing is written into it: %u commands, %u writes", m.sent_n, m.writes);
}

/* a board file that says command mode on a phone whose controller runs a video panel: the controller is believed */
static void
panel_of_the_other_mode(void)
{
	uint32_t ctrl0;

	phone("phone-cmd", true);
	ctrl0 = m.ctrl;
	boot_args = "backlight=2 bl_level=500";
	hakios_backlight_init();
	CHECK(logged("the controller runs a video-mode panel, the profile says command mode: going by the controller"), "said: %s", log_text);
	WAIT_FOR(m.sent_n >= 1, 1000);
	set("level", 1000);
	WAIT_FOR(last_sent() == 2047, 3000);
	settle();
	CHECK(last_sent() == 2047, "the level is sent: %u", last_sent());
	CHECK(m.errors == 0, "as to a video panel, between two frames: %s", m.error);
	CHECK(m.cmd_mode_during_send && m.ctrl == ctrl0, "with the command engine on for the command only: %#x", m.ctrl);
}

static void
video_panel(void)
{
	phone("phone-video", true);
	boot_args = "backlight=2 bl_level=1000";
	hakios_backlight_init();
	WAIT_FOR(last_sent() == 2047, 2000);
	settle();
	CHECK(last_sent() == 2047, "the top without the high-brightness range: %u", last_sent());
	CHECK(m.cmd_mode_during_send, "the command engine on for the command");
	CHECK(!(m.ctrl & 4), "... and off again: %#x", m.ctrl);
	CHECK(m.errors == 0, "%s", m.error);
}

static void
look_only(void)
{
	phone("phone-cmd", false);
	c.gcc_disp_ahb |= 1;                    /* (the firmware's splash on the panel: the display's clocks running) */
	c.ahb &= ~0x80000000u;
	boot_args = "backlight=1";
	hakios_backlight_init();
	usleep(200000);
	CHECK(strcmp(get_string("backend"), "none") == 0, "%s", get_string("backend"));
	CHECK(logged("looking only") && logged("version 2.5"), "said what it found");
	CHECK(m.sent_n == 0 && m.fifo_n == 0 && m.tpg == 0, "nothing sent");
	CHECK(m.errors == 0, "%s", m.error);
}

/* backlight=1 with the display's clocks off (the panel dark): no clock turned on, no register behind them read, and said */
static void
look_only_clocks_off(void)
{
	uint32_t gcc_found, ahb_found;

	phone("phone-cmd", false);
	gcc_found = c.gcc_disp_ahb, ahb_found = c.ahb;
	boot_args = "backlight=1";
	hakios_backlight_init();
	usleep(200000);
	CHECK(c.gcc_disp_ahb == gcc_found, "GCC's display bus clock as found: %#x, not %#x", c.gcc_disp_ahb, gcc_found);
	CHECK(m.accesses == 0, "nothing of the DSI controller read: %u accesses", m.accesses);
	CHECK(logged("backlight=1 turns none on"), "said: %s", log_text);
	c.gcc_disp_ahb |= 1;                    /* the bus clock on, the display registers' off: that one stays off too */
	gcc_found = c.gcc_disp_ahb;
	log_text[0] = 0;
	hakios_backlight_init();
	usleep(200000);
	CHECK(c.gcc_disp_ahb == gcc_found && c.ahb == ahb_found, "the display registers' clock as found: %#x", c.ahb);
	CHECK(m.accesses == 0, "and nothing behind it read: %u accesses", m.accesses);
}

static void
off_by_default(void)
{
	phone("phone-cmd", false);
	boot_args = "";
	hakios_backlight_init();
	usleep(100000);
	CHECK(strcmp(get_string("backend"), "none") == 0, "%s", get_string("backend"));
	CHECK(m.accesses == 0, "%u accesses to the DSI controller", m.accesses);
	CHECK(!hakios_backlight_soft(), "no software light either");
}

static void
display_unpowered(void)
{
	phone("phone-cmd", false);
	c.gdsc = 0;
	boot_args = "backlight=2";
	hakios_backlight_init();
	usleep(100000);
	CHECK(m.accesses == 0, "%u accesses to an unpowered block", m.accesses);
	CHECK(strcmp(get_string("backend"), "none") == 0, "%s", get_string("backend"));
	CHECK(!(c.gcc_disp_ahb & 1), "GCC's display bus clock, turned on to look, put back off: %#x", c.gcc_disp_ahb);
}

/*
 * The display registers' clock does not come on: nothing behind it read, and both clocks turned on to reach it put
 * back as found -- GCC's display bus clock was left on
 */
static void
display_clock_stays_off(void)
{
	uint32_t gcc_found, ahb_found;

	phone("phone-cmd", false);
	c.ahb_stuck = true;
	gcc_found = c.gcc_disp_ahb, ahb_found = c.ahb;
	boot_args = "backlight=2";
	hakios_backlight_init();
	usleep(100000);
	CHECK(m.accesses == 0, "%u accesses behind a clock that is off", m.accesses);
	CHECK(strcmp(get_string("backend"), "none") == 0, "%s", get_string("backend"));
	CHECK(c.ahb == ahb_found, "the display registers' clock as found: %#x, not %#x", c.ahb, ahb_found);
	CHECK(c.gcc_disp_ahb == gcc_found, "GCC's display bus clock as found: %#x, not %#x", c.gcc_disp_ahb, gcc_found);
}

static void
deaf_controller(void)
{
	phone("phone-cmd", false);
	m.deaf = true;
	boot_args = "backlight=2";
	hakios_backlight_init();
	WAIT_FOR(logged("no more commands this run"), 2000);
	CHECK(logged("NOT SENT"), "a command the controller did not send is said");
	set("level", 100);
	settle();
	CHECK(m.sent_n == 3, "tried three times, and nothing more is sent: %u", m.sent_n);
	CHECK(m.tpg == 0, "the TPG off even so");
}

/* one command the controller did not say it sent: tried again, and the backend goes on */
static void
one_command_lost(void)
{
	phone("phone-cmd", false);
	m.deaf_for = 1;
	boot_args = "backlight=2 bl_level=500";
	hakios_backlight_init();
	EVENTUALLY(get("raw") == bl_level_to_raw(500, 1, 2047), 2000, "the boot level, at the second try: raw %u, %u sent",
	    get("raw"), m.sent_n);
	CHECK(logged("NOT SENT") && !logged("no more commands"), "the lost one said, and no more: %s", log_text);
	set("level", 900);
	EVENTUALLY(get("raw") == bl_level_to_raw(900, 1, 2047), 2000, "and a new level is sent: raw %u", get("raw"));
	settle();
	CHECK(m.errors == 0, "%s", m.error);
}

/*
 * The display switched on in a moment its registers cannot be reached (the display block powered down):
 * nothing could be sent then, and the panel is lit once it can be, without the slider moving.
 */
static void
lit_again_after_a_failed_send(void)
{
	uint32_t lit = bl_level_to_raw(500, 1, 2047);

	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=500";
	hakios_backlight_init();
	WAIT_FOR(last_sent() == lit, 1000);
	set("power", 0);
	EVENTUALLY(last_sent() == 0 && get("raw") == 0, 1000, "dark: %u", last_sent());
	settle();
	c.gdsc = 0;
	set("power", 1);
	usleep(200000);
	CHECK(last_sent() == 0, "nothing could be sent meanwhile: %u", last_sent());
	c.gdsc = 0x80000000;
	EVENTUALLY(last_sent() == lit && get("raw") == lit, 2000, "lit again once it can be: %u, raw %u", last_sent(), get("raw"));
	settle();
	CHECK(m.errors == 0, "%s", m.error);
}

/* the same switching off: the panel taken for dark only once it was told so, and told once it can be */
static void
dark_once_told(void)
{
	uint32_t lit = bl_level_to_raw(500, 1, 2047);

	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=500";
	hakios_backlight_init();
	EVENTUALLY(last_sent() == lit && get("raw") == lit, 1000, "lit: %u", last_sent());
	settle();
	c.gdsc = 0;
	set("power", 0);
	usleep(200000);
	CHECK(last_sent() == lit && get("raw") == lit, "nothing could be sent meanwhile: %u, raw %u", last_sent(), get("raw"));
	c.gdsc = 0x80000000;
	EVENTUALLY(last_sent() == 0 && get("raw") == 0, 2000, "dark once it can be: %u, raw %u", last_sent(), get("raw"));
	settle();
	CHECK(m.errors == 0, "%s", m.error);
}

/* a controller that stopped answering (the backend stopped for the run) is tried once more at the run's end */
static void
quiesce_after_broken(void)
{
	phone("phone-cmd", false);
	m.deaf = true;
	boot_args = "backlight=2";
	hakios_backlight_init();
	WAIT_FOR(logged("no more commands this run"), 2000);
	settle();
	CHECK(last_sent() != 0x133, "(not at the loader's level already: %u)", last_sent());
	m.deaf = false;                         /* (it answers again) */
	hakios_backlight_quiesce();
	CHECK(last_sent() == 0x133 && logged("the panel back at 307"), "the loader gets a lit panel: %u", last_sent());
	CHECK(m.tpg == 0 && m.errors == 0, "%s", m.error);
}

static unsigned
times_logged(const char *text)
{
	unsigned n = 0;

	for (const char *at = strstr(log_text, text); at != NULL; at = strstr(at + 1, text)) {
		n++;
	}
	return n;
}

/*
 * The controller's error bit: one the firmware left set is not this driver's commands' error, and one
 * every command ends with is said once, not for every command (and again after a command without it).
 */
static void
controller_error(void)
{
	phone("phone-cmd", false);
	m.int_status = 0x1000000;               /* (latched before the kernel ran) */
	boot_args = "backlight=2 bl_level=500";
	hakios_backlight_init();
	EVENTUALLY(get("raw") == bl_level_to_raw(500, 1, 2047), 1000, "lit: %u", get("raw"));
	set("level", 900);
	EVENTUALLY(get("raw") == bl_level_to_raw(900, 1, 2047), 2000, "sent: %u", get("raw"));
	settle();
	CHECK(!logged("reports an error"), "the firmware's error not taken for a command's: %s", log_text);
	m.erring = true;
	set("level", 300);
	EVENTUALLY(get("raw") == bl_level_to_raw(300, 1, 2047), 2000, "sent: %u", get("raw"));
	settle();
	CHECK(times_logged("reports an error") == 1, "said once for %u commands: %s", m.sent_n, log_text);
	m.erring = false;
	set("level", 600);
	EVENTUALLY(get("raw") == bl_level_to_raw(600, 1, 2047), 2000, "sent: %u", get("raw"));
	settle();
	m.erring = true;
	set("level", 700);
	EVENTUALLY(get("raw") == bl_level_to_raw(700, 1, 2047), 2000, "sent: %u", get("raw"));
	settle();
	CHECK(times_logged("reports an error") == 2, "said again after commands without it: %s", log_text);
	CHECK(m.errors == 0, "%s", m.error);
}

/* bl_backend=soft: the light made in software, whatever the board's panel takes */
static void
backend_from_boot_arg(void)
{
	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_backend=soft";
	hakios_backlight_init();
	usleep(100000);
	CHECK(strcmp(get_string("backend"), "soft") == 0 && hakios_backlight_soft(), "%s", get_string("backend"));
	CHECK(m.accesses == 0, "and the DSI controller is left alone: %u accesses", m.accesses);
}

/* a DCS profile that cannot be right -- three bytes a level, or no range -- is refused, and nothing sent */
static void
incomplete_profile(void)
{
	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_bytes=3";
	hakios_backlight_init();
	usleep(100000);
	CHECK(logged("no complete DCS profile") && strcmp(get_string("backend"), "none") == 0, "refused: %s", log_text);
	CHECK(m.sent_n == 0, "nothing sent: %u", m.sent_n);
}

/* a DSI controller said to be at 0 (bl_dsi=0) is none: refused, and nothing touched */
static void
no_controller(void)
{
	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_dsi=0";
	hakios_backlight_init();
	usleep(100000);
	CHECK(logged("no complete DCS profile") && strcmp(get_string("backend"), "none") == 0, "refused: %s", log_text);
	CHECK(m.sent_n == 0 && m.accesses == 0, "nothing sent or touched: %u, %u", m.sent_n, m.accesses);
}

static void
no_range(void)
{
	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_min=100 bl_max=100";
	hakios_backlight_init();
	usleep(100000);
	CHECK(logged("no complete DCS profile") && strcmp(get_string("backend"), "none") == 0, "refused: %s", log_text);
}

/* a lowest number of 0 (the slider's lowest a black panel) is refused */
static void
lowest_is_dark(void)
{
	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_min=0";
	hakios_backlight_init();
	usleep(100000);
	CHECK(logged("no complete DCS profile") && strcmp(get_string("backend"), "none") == 0, "refused: %s", log_text);
	CHECK(m.sent_n == 0, "nothing sent: %u", m.sent_n);
}

/* one byte a level on a panel whose highest number does not fit in one: refused */
static void
one_byte_too_few(void)
{
	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_bytes=1";
	hakios_backlight_init();
	usleep(100000);
	CHECK(logged("no complete DCS profile") && strcmp(get_string("backend"), "none") == 0, "refused: %s", log_text);
	CHECK(m.sent_n == 0, "nothing sent: %u", m.sent_n);
}

/* bl_le=1: the two bytes of a level least significant first */
static void
least_significant_first(void)
{
	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_le=1 bl_level=1000";
	hakios_backlight_init();
	WAIT_FOR(m.sent_n >= 1, 1000);
	CHECK(m.sent_n >= 1 && last_sent() == ((2047 & 0xff) << 8 | 2047 >> 8), "2047 sent as ff 07: %#x", last_sent());
}

static int redraws;
static void redraw(void) { __atomic_fetch_add(&redraws, 1, __ATOMIC_RELAXED); }

static void
soft_unknown_board(void)
{
	board = "some-new-phone";
	boot_args = "backlight=2 bl_level=1000";
	CHECK(hakios_backlight_soft(), "a board not in the table: the light in software");
	hakios_backlight_set_redraw(redraw);
	hakios_backlight_init();
	usleep(100000);
	CHECK(hakios_backlight_dim() == 256, "full: %u", hakios_backlight_dim());
	set("level", 0);
	WAIT_FOR(hakios_backlight_dim() == 24, 2000);
	CHECK(hakios_backlight_dim() == 24, "the floor: %u", hakios_backlight_dim());
	CHECK(redraws > 0, "the display driver asked to show it again");
	CHECK(m.accesses == 0, "no hardware");
}

/*
 * A level that is asked for in the moment between the thread's last look and its sleep: the wake-up finds
 * nobody asleep. The thread must not then sleep on what it read before.
 */
static void
ask_for_300(void)
{
	set("level", 300);
}

static void
display_on(void)
{
	set("power", 1);
}

static void
asked_just_before_it_sleeps(void)
{
	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=500";
	hakios_backlight_init();
	WAIT_FOR(m.sent_n >= 1 && get("shown") == 500, 1000);
	settle();
	fake_before_wait = ask_for_300;         /* the next time the thread has nothing to do and goes to sleep for good */
	set("level", 600);
	EVENTUALLY(fake_before_wait == NULL, 5000, "the thread came to sleep once 600 was shown");
	EVENTUALLY(get("shown") == 300 && last_sent() == bl_level_to_raw(300, 1, 2047), 5000, "and what was asked for in that moment is shown: %u",
	    get("shown"));
	/* the same moment with the display switched off: switched on again just before the thread sleeps, it is lit */
	settle();
	fake_before_wait = display_on;
	set("power", 0);
	EVENTUALLY(fake_before_wait == NULL, 5000, "the thread went dark and came to sleep");
	EVENTUALLY(last_sent() == bl_level_to_raw(300, 1, 2047) && get("shown") == 300, 5000, "and the display that was switched on in that moment is lit: %u",
	    last_sent());
	settle();
	CHECK(m.errors == 0, "%s", m.error);
}

static void
automatic_brightness(void)
{
	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=500";
	hakios_backlight_init();
	WAIT_FOR(m.sent_n >= 1, 1000);
	set("lux", 0);
	set("auto", 1);
	WAIT_FOR(get("shown") == 60, 8000);
	CHECK(get("shown") == 60, "dark room: %u", get("shown"));
	set("lux", 30000000);                   /* sunlight */
	usleep(150000);
	CHECK(get("shown") > 60 && get("shown") < 1000, "brightening, not jumping: %u", get("shown"));
	WAIT_FOR(get("shown") == 1000, 4000);
	CHECK(get("shown") == 1000, "sun: %u", get("shown"));
	set("lux", 27000000);                   /* a cloud: within the hysteresis */
	usleep(300000);
	CHECK(get("shown") == 1000, "a flicker is not followed: %u", get("shown"));
	set("lux", 300000);                     /* an office */
	WAIT_FOR(get("shown") == 530, 10000);
	CHECK(get("shown") == 530, "office: %u", get("shown"));
	set("level", 730);                      /* the user wants it brighter */
	WAIT_FOR(get("shown") == 730, 4000);
	CHECK(get("offset") == 200, "offset %d", (int)get("offset"));
	CHECK(get("shown") == 730, "office, brighter: %u", get("shown"));
	set("lux", 0);
	WAIT_FOR(get("shown") == 260, 15000);
	CHECK(get("shown") == 260, "dark, the user's preference kept: %u", get("shown"));
	set("auto", 0);
	WAIT_FOR(get("shown") == 730 && get("offset") == 0, 2000);
	CHECK(get("shown") == 730 && get("offset") == 0, "by hand again: %u", get("shown"));
	CHECK(m.errors == 0, "%s", m.error);
}

static void
display_power(void)
{
	uint32_t lit;

	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=600";
	hakios_backlight_init();
	lit = bl_level_to_raw(600, 1, 2047);
	WAIT_FOR(last_sent() == lit, 1000);
	set("power", 0);                        /* the side button */
	WAIT_FOR(last_sent() == 0, 1000);
	CHECK(last_sent() == 0 && get("shown") == 0, "dark: %u", last_sent());
	set("level", 900);                      /* (moved while dark: kept for later, nothing sent) */
	usleep(200000);
	CHECK(last_sent() == 0, "still dark: %u", last_sent());
	set("power", 1);
	WAIT_FOR(last_sent() == bl_level_to_raw(900, 1, 2047), 2000);
	CHECK(last_sent() == bl_level_to_raw(900, 1, 2047), "lit again at the new level: %u", last_sent());
	set("power", 2);                        /* the idle timer's dimming */
	WAIT_FOR(last_sent() == bl_level_to_raw(150, 1, 2047), 2000);    /* (shown moves first, the command follows) */
	CHECK(get("shown") == 150 && last_sent() == bl_level_to_raw(150, 1, 2047), "dimmed: %u", last_sent());
	set("power", 1);
	WAIT_FOR(get("shown") == 900, 2000);
	CHECK(get("shown") == 900, "back: %u", get("shown"));
	set("power", 0);
	WAIT_FOR(last_sent() == 0, 1000);
	hakios_backlight_quiesce();
	CHECK(last_sent() == 0x133, "the loader gets a lit panel even after dark: %u", last_sent());
	CHECK(m.errors == 0, "%s", m.error);
}

static void
soft_power(void)
{
	board = "qemu-virt";
	boot_args = "backlight=2 bl_level=1000";
	hakios_backlight_set_redraw(redraw);
	hakios_backlight_init();
	usleep(100000);
	set("power", 0);
	WAIT_FOR(hakios_backlight_dim() == 0, 1000);
	CHECK(hakios_backlight_dim() == 0, "black: %u", hakios_backlight_dim());
	set("power", 1);
	WAIT_FOR(hakios_backlight_dim() == 256, 1000);
	CHECK(hakios_backlight_dim() == 256, "lit: %u", hakios_backlight_dim());
	CHECK(m.accesses == 0, "no hardware");
}

/* the thermal limiter's cap: the panel no brighter than it while the phone is hot, back when it is lifted */
static void
held_by_the_thermal_cap(void)
{
	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=1000";
	hakios_backlight_init();
	WAIT_FOR(get("shown") == 1000, 2000);
	hakios_backlight_set_cap(600);
	/* (shown moves first, the command follows: both waited for) */
	WAIT_FOR(get("shown") == 600 && last_sent() == bl_level_to_raw(600, 1, 2047), 3000);
	CHECK(get("cap") == 600 && get("shown") == 600, "held at the cap: cap %u, shown %u", get("cap"), get("shown"));
	CHECK(last_sent() == bl_level_to_raw(600, 1, 2047), "and sent: %u", last_sent());
	hakios_backlight_set_cap(5000);         /* (more than the most: the most) */
	WAIT_FOR(get("shown") == 1000 && last_sent() == 2047, 3000);
	CHECK(get("cap") == 1000 && get("shown") == 1000, "lifted: cap %u, shown %u", get("cap"), get("shown"));
	CHECK(m.errors == 0, "%s", m.error);
}

/* bl_auto=1: automatic brightness from the start, and said */
static void
automatic_from_boot_arg(void)
{
	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=500 bl_auto=1";
	hakios_backlight_init();
	CHECK(get("auto") == 1 && logged(", automatic"), "auto %u: %s", get("auto"), log_text);
}

/* the soft backend on a board whose DCS profile has a level to restore: nothing is sent at the run's end */
static void
soft_quiesce(void)
{
	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_backend=soft";
	hakios_backlight_init();
	usleep(100000);
	hakios_backlight_quiesce();
	CHECK(m.sent_n == 0 && m.accesses == 0 && !logged("at the run's end"), "%u sent, %u accesses", m.sent_n, m.accesses);
}

/* DPU 13 colour matrix: serialized CTL_FLUSH preserves pipe bits, quiesce restores only clocks we enabled (even when backlight=0), and l10r unpack matches BGR10A2Unorm. */
static void
colour_ctl_flush_and_quiesce_clocks(void)
{
	static struct hakios_board dpu13_board;
	const int64_t one = 1ll << 32;
	const int64_t warm[9] = { one, 0, 0, 0, (one * 3) / 4, 0, 0, 0, one / 2 };
	const int64_t warmer[9] = { one, 0, 0, 0, (one * 2) / 3, 0, 0, 0, one / 3 };

	phone("phone-cmd", false);
	boot_args = "";                         /* backlight=0: dcs_start does not run */
	dpu13_board = *hakios_board();
	dpu13_board.display.dpu_version = 13;
	dpu13_board.display.ctl0 = DPU13_CTL0_BASE;
	found = &dpu13_board;
	looked = true;
	dpu13.active = true;
	dpu13.ctl_flush = 0x00000040u;          /* pre-existing pipe flush bit */

	hakios_backlight_init();
	CHECK(hakios_display_colour(warm), "DPU 13 colour matrix applied with backlight=0");
	CHECK(dpu13.ctl_flush == (0x00000040u | DD_FLUSH_DSPP | DD_FLUSH_CTL),
	    "CTL_FLUSH preserved pipe bit and ORed DSPP+CTL: %#x", dpu13.ctl_flush);
	hakios_display_ctl_flush_or((volatile uint32_t *)(DPU13_CTL0_BASE + 0x18u), 0x80000000u);
	CHECK(dpu13.ctl_flush == (0x80000040u | DD_FLUSH_DSPP | DD_FLUSH_CTL),
	    "hakios_display_ctl_flush_or preserved existing bits: %#x", dpu13.ctl_flush);
	CHECK((c.gcc_disp_ahb & 1u) != 0 && !(c.ahb & 0x80000000u), "both clocks turned on");

	/* Quiesce restores both clocks we turned on, DISPCC before GCC */
	hakios_backlight_quiesce();
	CHECK((c.ahb & 1u) == 0 && (c.gcc_disp_ahb & 1u) == 0,
	    "quiesce cleared both clocks we enabled (gcc=%#x ahb=%#x)", c.gcc_disp_ahb, c.ahb);
	CHECK(c.ahb_off_seq > 0 && c.gcc_off_seq > c.ahb_off_seq,
	    "DISPCC AHB disabled (%u) before GCC AHB (%u)", c.ahb_off_seq, c.gcc_off_seq);

	/* Second pass: GCC already on, only DISPCC off -> quiesce disables only DISPCC */
	c.gcc_disp_ahb |= 1u;
	c.ahb = 0x80000000u;
	c.gcc_off_seq = c.ahb_off_seq = 0;
	dpu13.ctl_flush = 0;
	CHECK(hakios_display_colour(warmer), "second colour matrix applied");
	hakios_backlight_quiesce();
	CHECK((c.ahb & 1u) == 0 && (c.gcc_disp_ahb & 1u) != 0 && c.gcc_off_seq == 0 && c.ahb_off_seq > 0,
	    "quiesce restored only DISPCC clock we turned on (gcc=%#x ahb=%#x)", c.gcc_disp_ahb, c.ahb);
	CHECK(m.errors == 0, "no model errors: %s", m.error);

	/* Verify shared 'l10r' (BGR10A2Unorm) -> BGRA8 unpack used by MiniIOMobileFramebuffer */
	CHECK(hakios_unpack_l10r_bgra8(0x00000000u) == 0x00000000u, "l10r black/transparent");
	CHECK(hakios_unpack_l10r_bgra8(0xffffffffu) == 0xffffffffu, "l10r white/opaque");
	CHECK(hakios_unpack_l10r_bgra8((3u << 30) | (1023u << 20)) == 0xffff0000u, "l10r pure red");
	CHECK(hakios_unpack_l10r_bgra8((3u << 30) | (1023u << 10)) == 0xff00ff00u, "l10r pure green");
	CHECK(hakios_unpack_l10r_bgra8((3u << 30) | 1023u) == 0xff0000ffu, "l10r pure blue");
	CHECK(hakios_unpack_l10r_bgra8((1u << 30) | (512u << 20) | (512u << 10) | 512u) == 0x55808080u,
	    "l10r mid-grey alpha=1/3: %#x", hakios_unpack_l10r_bgra8((1u << 30) | (512u << 20) | (512u << 10) | 512u));
}

static unsigned auto_sleeps;
static void
note_auto_sleep(void)
{
	__atomic_fetch_add(&auto_sleeps, 1, __ATOMIC_RELAXED);
}

/* Auto-brightness sleeps indefinitely once settled (no 20 Hz spin), and same-value sysctl writes skip bl_poke(). */
static void
auto_sleeps_and_dedups_writes(void)
{
	uint32_t pokes_before;

	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=500 bl_auto=1";
	fake_before_wait = note_auto_sleep;
	hakios_backlight_init();
	EVENTUALLY(auto_sleeps >= 1, 5000, "auto-brightness thread entered indefinite sleep once settled");
	settle();
	/* Same-value sysctl writes must NOT increment pokes */
	pokes_before = pokes;
	set("auto", 1);
	set("power", 1);
	set("lux", 300000);
	CHECK(pokes == pokes_before, "redundant sysctl writes skipped bl_poke (%u vs %u)", pokes, pokes_before);
	/* New ALS reading wakes bl_thread from indefinite sleep and moves panel */
	hakios_als_report(0, "test-als");
	EVENTUALLY(get("shown") == 60, 8000, "ALS report woke settled auto thread to 60 (got %u)", get("shown"));
	CHECK(m.errors == 0, "%s", m.error);
}

/* Lock-free hakios_backlight_is_off(): false before init, false when lit/dimmed, true once apply_dark()
 * succeeds at power=0, immediately false on power=1 wake and on quiesce(). */
static void
backlight_is_off_accessor(void)
{
	uint32_t lit = bl_level_to_raw(500, 1, 2047);

	CHECK(!hakios_backlight_is_off(), "false before backlight init");
	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=500";
	hakios_backlight_init();
	EVENTUALLY(get("raw") == lit, 2000, "panel lit: raw=%u", get("raw"));
	CHECK(!hakios_backlight_is_off(), "false when display power=1");
	set("power", 2);
	EVENTUALLY(get("shown") == 150, 2000, "dimmed to 150: shown=%u", get("shown"));
	CHECK(!hakios_backlight_is_off(), "false when display power=2 (dimmed)");
	/* If display GDSC is off so apply_dark() fails, hakios_backlight_is_off() stays false until sent */
	c.gdsc = 0;
	set("power", 0);
	usleep(150000);
	CHECK(!hakios_backlight_is_off(), "still false while apply_dark() could not reach panel");
	c.gdsc = 0x80000000;
	EVENTUALLY(hakios_backlight_is_off() && get("raw") == 0, 2000,
	    "true once apply_dark() succeeds: off=%u raw=%u", hakios_backlight_is_off(), get("raw"));
	/* Wake via power=1 clears hakios_backlight_is_off() synchronously */
	set("power", 1);
	CHECK(!hakios_backlight_is_off(), "immediately false on power=1 wake");
	EVENTUALLY(get("raw") == lit, 2000, "panel restored: raw=%u", get("raw"));
	/* Quiesce also clears hakios_backlight_is_off() */
	set("power", 0);
	EVENTUALLY(hakios_backlight_is_off(), 2000, "dark again before quiesce");
	hakios_backlight_quiesce();
	CHECK(!hakios_backlight_is_off(), "false after hakios_backlight_quiesce()");
	CHECK(m.errors == 0, "%s", m.error);
}

/* Default bl_dcs_off=0: dark, wake, and quiesce NEVER emit DCS 0x28 or 0x29. */
static void
dcs_off_default_never_emits(void)
{
	uint32_t lit = bl_level_to_raw(500, 1, 2047);

	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=500";
	hakios_backlight_init();
	EVENTUALLY(get("raw") == lit, 2000, "lit: raw=%u", get("raw"));
	set("power", 0);
	EVENTUALLY(hakios_backlight_is_off() && get("raw") == 0, 2000, "dark");
	set("power", 1);
	EVENTUALLY(get("raw") == lit, 2000, "awake");
	set("power", 0);
	EVENTUALLY(hakios_backlight_is_off(), 2000, "dark before quiesce");
	hakios_backlight_quiesce();
	CHECK(m.short0_n == 0, "default bl_dcs_off=0 must never emit 0x28/0x29 (got %u)", m.short0_n);
	CHECK(last_sent() == 0x133, "quiesce restored brightness: %u", last_sent());
	CHECK(m.errors == 0, "%s", m.error);
}

/* Opt-in bl_dcs_off=1 on command-mode panel: exact 0x51(0) -> 0x28 -> 0x29 -> 0x51(raw), and quiesce sends 0x29 before 0x51(restore). */
static void
dcs_off_sequence_and_quiesce(void)
{
	uint32_t lit = bl_level_to_raw(500, 1, 2047);
	unsigned ev_before;

	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=500 bl_dcs_off=1";
	hakios_backlight_init();
	EVENTUALLY(get("raw") == lit, 2000, "lit: raw=%u", get("raw"));
	CHECK(m.short0_n == 0, "no 0x28/0x29 while lit");

	/* Enter dark -> 0x51(0) then 0x28 */
	ev_before = m.events_n;
	set("power", 0);
	EVENTUALLY(hakios_backlight_is_off() && m.short0_n == 1, 2000, "entered dark + 0x28: short0=%u", m.short0_n);
	settle();
	CHECK(m.short0[0] == 0x28, "first short0 is 0x28 (got %#x)", m.short0[0]);
	CHECK(m.events_n >= ev_before + 2 &&
	    m.events[ev_before].type == 0x51 && m.events[ev_before].value == 0 &&
	    m.events[ev_before + 1].type == 0x28,
	    "dark emitted 0x51(0) then 0x28");

	/* Wake -> 0x29 strictly BEFORE 0x51(lit) */
	ev_before = m.events_n;
	set("power", 1);
	EVENTUALLY(get("raw") == lit && m.short0_n == 2, 2000, "woke + 0x29 + brightness: raw=%u short0=%u",
	    get("raw"), m.short0_n);
	settle();
	CHECK(m.short0[1] == 0x29, "second short0 is 0x29 (got %#x)", m.short0[1]);
	CHECK(m.events_n >= ev_before + 2 &&
	    m.events[ev_before].type == 0x29 &&
	    m.events[ev_before + 1].type == 0x51 && m.events[ev_before + 1].value == lit,
	    "wake emitted 0x29 BEFORE 0x51(%u)", lit);

	/* Dark again + quiesce -> unconditionally sends 0x29 BEFORE 0x51(0x133) */
	set("power", 0);
	EVENTUALLY(hakios_backlight_is_off() && m.short0_n == 3, 2000, "dark again before quiesce");
	settle();
	ev_before = m.events_n;
	hakios_backlight_quiesce();
	CHECK(m.short0_n == 4 && m.short0[3] == 0x29, "quiesce emitted 0x29 (short0_n=%u)", m.short0_n);
	CHECK(m.events_n == ev_before + 2 &&
	    m.events[ev_before].type == 0x29 &&
	    m.events[ev_before + 1].type == 0x51 && m.events[ev_before + 1].value == 0x133,
	    "quiesce emitted 0x29 strictly BEFORE 0x51(0x133)");
	CHECK(m.errors == 0, "%s", m.error);
}

/* bl_dcs_off=1 on a video-mode panel must NOT emit 0x28/0x29. */
static void
dcs_off_video_mode_ignored(void)
{
	uint32_t lit = bl_level_to_raw(500, 8, 2047);

	phone("phone-video", true);
	boot_args = "backlight=2 bl_level=500 bl_dcs_off=1";
	hakios_backlight_init();
	EVENTUALLY(get("raw") == lit, 2000, "video lit");
	set("power", 0);
	EVENTUALLY(hakios_backlight_is_off() && get("raw") == 0, 2000, "video dark");
	set("power", 1);
	EVENTUALLY(get("raw") == lit, 2000, "video awake");
	hakios_backlight_quiesce();
	CHECK(m.short0_n == 0, "video mode never emits 0x28/0x29 (got %u)", m.short0_n);
	CHECK(m.errors == 0, "%s", m.error);
}

/* While display is dark under bl_dcs_off=1, pending DD_FLUSH_DSPP does NOT latch colour `stuck'. */
static void
dcs_off_colour_no_stuck_latch(void)
{
	static struct hakios_board dpu13_board;
	const int64_t one = 1ll << 32;
	const int64_t warm[9] = { one, 0, 0, 0, (one * 3) / 4, 0, 0, 0, one / 2 };
	const int64_t warmer[9] = { one, 0, 0, 0, (one * 2) / 3, 0, 0, 0, one / 3 };

	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=500 bl_dcs_off=1";
	dpu13_board = *hakios_board();
	dpu13_board.display.dpu_version = 13;
	dpu13_board.display.ctl0 = DPU13_CTL0_BASE;
	found = &dpu13_board;
	looked = true;
	dpu13.active = true;
	dpu13.ctl_flush = 0;

	hakios_backlight_init();
	EVENTUALLY(get("raw") == bl_level_to_raw(500, 1, 2047), 2000, "lit");
	CHECK(hakios_display_colour(warm), "initial colour matrix applied");
	/* Leave DD_FLUSH_DSPP set while entering dark (simulating paused TE under 0x28) */
	CHECK((dpu13.ctl_flush & DD_FLUSH_DSPP) != 0, "DSPP flush bit pending");
	set("power", 0);
	EVENTUALLY(hakios_backlight_is_off() && m.short0_n == 1, 2000, "dark + 0x28");
	usleep(150000);                         /* > 100 ms stuck window */
	CHECK(!hakios_display_colour(warmer), "colour skipped while dark");
	CHECK(!logged("left alone from here on"), "colour must NOT latch stuck while dark: %s", log_text);

	/* Wake panel (0x29), clear flush as TE resumes, and verify colour still works */
	set("power", 1);
	EVENTUALLY(get("raw") == bl_level_to_raw(500, 1, 2047) && m.short0_n == 2, 2000, "woke + 0x29");
	dpu13.ctl_flush = 0;
	CHECK(hakios_display_colour(warmer), "colour matrix succeeds after wake from 0x28");
	CHECK(!logged("left alone from here on"), "still not stuck after wake");
	CHECK(m.errors == 0, "%s", m.error);
}

/* Astra #2: if DCS 0x29 wake fails (or controller is already broken), mark broken=true, leave dcs_panel_off=true,
 * and NEVER fall through to apply brightness or report the panel lit. */
static void
dcs_off_wake_failure_keeps_state_consistent(void)
{
	uint32_t lit = bl_level_to_raw(500, 1, 2047);
	unsigned sent_before;

	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=500 bl_dcs_off=1";
	hakios_backlight_init();
	EVENTUALLY(get("raw") == lit, 2000, "lit: raw=%u", get("raw"));

	/* Enter dark -> 0x51(0) + 0x28 */
	set("power", 0);
	EVENTUALLY(hakios_backlight_is_off() && m.short0_n == 1 &&
	    __atomic_load_n(&dcs_panel_off, __ATOMIC_ACQUIRE), 2000, "dark + 0x28");
	settle();

	/* Make controller deaf so DCS 0x29 wake fails */
	m.deaf = true;
	sent_before = m.sent_n;
	set("power", 1);
	EVENTUALLY(broken, 2000, "failed 0x29 wake marked backend broken");
	settle();
	CHECK(__atomic_load_n(&dcs_panel_off, __ATOMIC_ACQUIRE),
	    "dcs_panel_off must stay true when DCS 0x29 wake fails");
	CHECK(hakios_backlight_is_off(),
	    "panel must remain reported off when DCS 0x29 wake fails");
	CHECK(m.sent_n == sent_before && get("raw") == 0 && get("shown") == 0,
	    "must NOT fall through to apply brightness (sent %u vs %u, raw=%u shown=%u)",
	    m.sent_n, sent_before, get("raw"), get("shown"));

	/* Subsequent slider poke while broken + dcs_panel_off=true still does not apply brightness */
	set("level", 800);
	usleep(150000);
	CHECK(m.sent_n == sent_before && __atomic_load_n(&dcs_panel_off, __ATOMIC_ACQUIRE) && get("raw") == 0,
	    "poke while broken leaves dcs_panel_off=true and sends no brightness");

	/* Quiesce with controller answering again still sends 0x29 + raw_restore and clears dcs_panel_off */
	m.deaf = false;
	hakios_backlight_quiesce();
	CHECK(!__atomic_load_n(&dcs_panel_off, __ATOMIC_ACQUIRE) && !hakios_backlight_is_off(),
	    "quiesce restored panel on (dcs_panel_off=%u off=%u)",
	    __atomic_load_n(&dcs_panel_off, __ATOMIC_ACQUIRE), hakios_backlight_is_off());
	CHECK(last_sent() == 0x133, "quiesce restored loader brightness: %u", last_sent());
	CHECK(m.errors == 0, "%s", m.error);
}

/* Astra #3 + loader_return fix: hakios_backlight_quiesce() sets bl_quiescing, drains dcs_in_flight without a mutex,
 * rejects subsequent runtime DCS sends, and does NOT call hakios_thermal_backlight_changed() (prime_park_lock). */
static void
quiesce_drains_and_skips_thermal_notify(void)
{
	uint32_t lit = bl_level_to_raw(500, 1, 2047);
	uint32_t notify_before;

	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=500 bl_dcs_off=1";
	hakios_backlight_init();
	EVENTUALLY(get("raw") == lit, 2000, "lit: raw=%u", get("raw"));

	/* Enter dark -> triggers bl_set_off(true) -> increments thermal_bl_changed_calls */
	set("power", 0);
	EVENTUALLY(hakios_backlight_is_off() && m.short0_n == 1, 2000, "dark + 0x28");
	settle();
	notify_before = __atomic_load_n(&thermal_bl_changed_calls, __ATOMIC_ACQUIRE);
	CHECK(notify_before >= 1u && __atomic_load_n(&thermal_bl_last_off, __ATOMIC_ACQUIRE),
	    "entering dark notified thermal (calls=%u)", notify_before);

	/* Quiesce must NOT invoke thermal callback (would take _prime_park_lock with preemption disabled) */
	hakios_backlight_quiesce();
	CHECK(__atomic_load_n(&bl_quiescing, __ATOMIC_ACQUIRE), "bl_quiescing latched by quiesce");
	CHECK(__atomic_load_n(&dcs_in_flight, __ATOMIC_ACQUIRE) == 0u, "dcs_in_flight drained to 0");
	CHECK(!hakios_backlight_is_off(), "bl_off cleared by quiesce");
	CHECK(__atomic_load_n(&thermal_bl_changed_calls, __ATOMIC_ACQUIRE) == notify_before,
	    "quiesce must NOT call hakios_thermal_backlight_changed (before=%u after=%u)",
	    notify_before, __atomic_load_n(&thermal_bl_changed_calls, __ATOMIC_ACQUIRE));
	CHECK(!dcs_send(1000) && !dcs_send_short0(DCS_SET_DISPLAY_OFF),
	    "runtime DCS sends bail cleanly once bl_quiescing is set");
	CHECK(last_sent() == 0x133 && m.short0_n == 2 && m.short0[1] == 0x29,
	    "quiesce still sent 0x29 + raw_restore (last=%u short0_n=%u)", last_sent(), m.short0_n);
	CHECK(m.errors == 0, "%s", m.error);
}

static void
ltpo_vrr_dcs_and_quiesce(void)
{
	uint32_t lit = bl_level_to_raw(500, 1, 2047);

	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=500 ltpo_vrr=1";
	hakios_backlight_init();
	EVENTUALLY(get("raw") == lit, 2000, "lit: raw=%u", get("raw"));
	CHECK(hakios_ltpo_vrr_mode() == 1u && get("vrr_mode") == 1u && get("vrr_fps") == 120u,
	    "ltpo_vrr=1 active (mode=%u fps=%u)", get("vrr_mode"), get("vrr_fps"));
	CHECK(hakios_panel_set_min_fps(30u) && get("vrr_fps") == 30u && get("vrr_t30") == 1u,
	    "30 Hz ADFR sent (fps=%u t30=%u)", get("vrr_fps"), get("vrr_t30"));
	CHECK(hakios_panel_set_min_fps(10u) && get("vrr_fps") == 10u && get("vrr_t10") == 1u,
	    "10 Hz ADFR sent (fps=%u t10=%u)", get("vrr_fps"), get("vrr_t10"));
	CHECK(m.adfr_n == 2u && m.adfr_codes[0] == 0x03u && m.adfr_codes[1] == 0x0bu && m.adfr_page == 0x00u,
	    "ADFR codes 0x03, 0x0b written on page 0x2d and returned to page 0x00");
	/* Quiesce must restore 120 Hz (0x00) and leave panel on page 0x00 before brightness restore. */
	hakios_backlight_quiesce();
	CHECK(m.adfr_n == 3u && m.adfr_codes[2] == 0x00u && m.adfr_page == 0x00u && get("vrr_fps") == 120u,
	    "quiesce restored 120 Hz ADFR (n=%u last=%#x fps=%u)", m.adfr_n, m.adfr_codes[2], get("vrr_fps"));
	CHECK(m.errors == 0, "%s", m.error);
}

static void
ltpo_vrr_probe_only(void)
{
	uint32_t lit = bl_level_to_raw(500, 1, 2047);

	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=500 ltpo_vrr=2";
	hakios_backlight_init();
	EVENTUALLY(get("raw") == lit, 2000, "lit: raw=%u", get("raw"));
	CHECK(hakios_ltpo_vrr_mode() == 2u && get("vrr_mode") == 2u && get("vrr_fps") == 120u,
	    "ltpo_vrr=2 probe mode active (mode=%u fps=%u)", get("vrr_mode"), get("vrr_fps"));
	hakios_ltpo_vrr_set_autorefresh_stat(0x80000001u);
	CHECK(get("vrr_autorefresh") == 0x80000001u, "autorefresh sysctl published (%#x)", get("vrr_autorefresh"));
	hakios_backlight_quiesce();
	CHECK(m.adfr_n == 0u, "probe-only mode emits zero ADFR DCS commands (got %u)", m.adfr_n);
	CHECK(m.errors == 0, "%s", m.error);
}

static void
dsi_busy_aborts_without_trigger(void)
{
	uint32_t lit = bl_level_to_raw(500, 1, 2047);

	phone("phone-cmd", false);
	boot_args = "backlight=2 bl_level=500 ltpo_vrr=1";
	hakios_backlight_init();
	EVENTUALLY(get("raw") == lit, 2000, "lit: raw=%u", get("raw"));
	/* Simulate stuck DSI command-mode busy (CMD_ENGINE | CMD_DMA | CMD_MDP): abort without triggering DMA. */
	m.status = 0x7u;
	CHECK(!hakios_panel_set_min_fps(30u), "ADFR send aborts when DSI_STATUS stays busy");
	CHECK(m.adfr_n == 0u, "zero ADFR commands triggered while DSI busy (got %u)", m.adfr_n);
	CHECK(strstr(log_text, "bus busy >20 ms") != NULL, "logged bus busy abort");
	m.status = 0u;
	CHECK(hakios_panel_set_min_fps(30u), "ADFR send recovers once DSI bus clears");
	CHECK(m.adfr_n == 1u && m.adfr_codes[0] == 0x03u, "30 Hz code sent after recovery");
	hakios_backlight_quiesce();
	CHECK(m.errors == 0, "%s", m.error);
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "command_panel", command_panel }, { "setup_put_back", setup_put_back }, { "controller_not_usable", controller_not_usable },
		{ "controller_2_2", controller_2_2 }, { "controller_2_1", controller_2_1 },
		{ "controller_off", controller_off }, { "panel_of_the_other_mode", panel_of_the_other_mode }, { "video_panel", video_panel }, { "look_only", look_only }, { "look_only_clocks_off", look_only_clocks_off },
		{ "off_by_default", off_by_default }, { "display_unpowered", display_unpowered },
		{ "deaf_controller", deaf_controller }, { "one_command_lost", one_command_lost },
		{ "lit_again_after_a_failed_send", lit_again_after_a_failed_send }, { "dark_once_told", dark_once_told },
		{ "quiesce_after_broken", quiesce_after_broken }, { "controller_error", controller_error },
		{ "soft_unknown_board", soft_unknown_board }, { "asked_just_before_it_sleeps", asked_just_before_it_sleeps }, { "automatic", automatic_brightness },
		{ "display_power", display_power }, { "soft_power", soft_power }, { "display_clock_stays_off", display_clock_stays_off },
		{ "backend_from_boot_arg", backend_from_boot_arg }, { "incomplete_profile", incomplete_profile }, { "no_controller", no_controller },
		{ "no_range", no_range }, { "lowest_is_dark", lowest_is_dark }, { "one_byte_too_few", one_byte_too_few },
		{ "least_significant_first", least_significant_first }, { "held_by_the_thermal_cap", held_by_the_thermal_cap },
		{ "automatic_from_boot_arg", automatic_from_boot_arg }, { "soft_quiesce", soft_quiesce },
		{ "colour_ctl_flush_and_quiesce_clocks", colour_ctl_flush_and_quiesce_clocks },
		{ "auto_sleeps_and_dedups_writes", auto_sleeps_and_dedups_writes },
		{ "backlight_is_off_accessor", backlight_is_off_accessor },
		{ "dcs_off_default_never_emits", dcs_off_default_never_emits },
		{ "dcs_off_sequence_and_quiesce", dcs_off_sequence_and_quiesce },
		{ "dcs_off_video_mode_ignored", dcs_off_video_mode_ignored },
		{ "dcs_off_colour_no_stuck_latch", dcs_off_colour_no_stuck_latch },
		{ "dcs_off_wake_failure_keeps_state_consistent", dcs_off_wake_failure_keeps_state_consistent },
		{ "quiesce_drains_and_skips_thermal_notify", quiesce_drains_and_skips_thermal_notify },
		{ "ltpo_vrr_dcs_and_quiesce", ltpo_vrr_dcs_and_quiesce },
		{ "ltpo_vrr_probe_only", ltpo_vrr_probe_only },
		{ "dsi_busy_aborts_without_trigger", dsi_busy_aborts_without_trigger },
	};

	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].run();
			printf("%-20s %s\n", argv[1], failures ? "FAILED" : "ok");
			if (failures && !getenv("BL_VERBOSE")) {
				fputs(log_text, stdout);
			}
			return failures != 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
