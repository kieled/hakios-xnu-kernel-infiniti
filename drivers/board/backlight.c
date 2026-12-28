/*
 * The panel's light, for any device: one driver; what differs between devices is the board's data
 * (board/board.h, from arch/arm64/boot/dts/NAME/board.dts), and the arithmetic is board/backlight_core.h
 * (tested on the host: workbench/backlight_test.c, and the driver itself: workbench/backlight_driver_test.c).
 *
 * What Darwin sees: the sysctls hw.backlight.* (any user may write the first four; the injected library
 * components/brightness/inject_brightness.c is who does, for the slider of Control Center and Settings and
 * for the switch of automatic brightness):
 *
 *   level      0 to 1000: the slider (Darwin's DisplayBrightness times 1000). Written while the brightness
 *              is automatic, it moves the automatic curve by the difference, as on an iPhone
 *   auto       0 or 1: automatic brightness (Darwin's DisplayBrightnessAuto)
 *   power      the display: 1 on, 0 off (the panel dark), 2 dimmed (at most level 150); written by
 *              components/brightness/inject_backlight.c from Darwin's display modes (the side button, the idle timer)
 *   lux        the ambient light in thousandths of a lux. Written: a reading of the "virtual" sensor
 *              (QEMU, tests, or user space with a sensor of its own); read: the light in use
 *   cap        the most it may show while the phone is hot (bsd/dev/board/thermal.c), 1000 otherwise
 *   shown      what is on the panel now, 0 to 1000 (it moves towards the level, see bl_step())
 *   raw        the last number the panel was given (backend dcs)
 *   offset     the user's move of the automatic curve
 *   backend    "dcs", "soft" or "none"; als: where the light readings come from
 *
 * A driver of a real light sensor reports with hakios_als_report(millilux, name).
 *
 * The backends:
 *
 *   dcs    MIPI DCS set_display_brightness (0x51) to a DSI panel, through a Qualcomm DSI controller
 *          (2.2 or later: SM7325, SM7350, SM8x50 ...) in its command FIFO -- the controller's "test
 *          pattern" store, which Linux's display driver uses where it may not use memory. The
 *          controller is the one the firmware set the panel going with; nothing of its setup is
 *          changed, only a command added. Every read and write is behind the same checks of clocks as
 *          the display scan (bsd/dev/board/adreno.c): the display block's power switch and the bus
 *          clock of its registers. A command that could not be sent is tried again a moment later;
 *          three in a row the controller does not report sent within 20 ms stop this backend for the
 *          run (but for one last try at the run's end, to leave the panel lit for the loader).
 *   soft   no panel to tell: the display driver (MiniIOMobileFramebuffer.cpp) darkens every pixel on
 *          its way to the panel, from a copy in memory, so a new level is shown at once even when no
 *          new frame comes. Works anywhere (QEMU); costs a copy of each frame.
 *   none   nothing (the default where nothing is known and backlight=0).
 *
 * Boot-args (each overrides the profile of the board, so another device can be tried without a new
 * kernel):
 *
 *   backlight=0        off (default): nothing touched, no sysctls answer anything but "none"
 *   backlight=1        the profile's backend, read only: the DSI controller's version and state logged
 *   backlight=2        the profile's backend in use
 *   bl_backend=dcs|soft|none
 *   bl_dsi=ADDRESS     the DSI controller's registers (physical)
 *   bl_min= bl_max=    the panel's numbers for the lowest and the highest brightness
 *   bl_bytes=1|2       how many bytes the panel's 0x51 takes; bl_le=1: least significant first
 *   bl_level=N         the level at boot (default 600)
 *   bl_auto=1          automatic brightness from the start
 *   bl_floor=N         backend soft: what is kept of a pixel at level 0, of 256 (default 24)
 *   bl_dcs_off=1       opt-in command-mode DCS 0x28 display-off on dark and 0x29 display-on on wake/quiesce (default 0)
 *
 * Adding a device: backlight { } in its arch/arm64/boot/dts/NAME/board.dts -- the panel's
 * qcom,mdss-dsi-bl-min-level / -max-level, qcom,mdss-dsi-bl-inverted-dbv (MSB first), the panel's mode --
 * and in its SoC's file the DSI controller (mdss_dsi0 "dsi_ctrl") and the display clock controller's
 * offsets (Linux dispcc-*.c). `tools/boards.py new --dts` reads most of it from the device tree. Until
 * then the boot-args above do the same, and a board not described at all gets backend soft.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

#include "kernel.h"
#include "backlight_core.h"
#include "colour_core.h"
#include "board.h"
#include "cache.h"
#include "log.h"

#define say hakios_say

/* ---- what differs between devices ----------------------------------------------------------------- */

enum bl_backend { BL_NONE, BL_DCS, BL_SOFT };
static const char *const bl_backend_names[] = { "none", "dcs", "soft" };

/*
 * What is used: the board's values (board/board.h: arch/arm64/boot/dts/NAME/board.dts backlight { }, and its SoC's
 * clocks { } and display { }) with the boot-args over them.
 */
struct bl_profile {
	const char *board;              /* /chosen darwin-board */
	enum bl_backend backend;
	/* backend dcs */
	uint32_t dsi;                   /* the DSI controller's registers (dt: mdss_dsi0 "dsi_ctrl") */
	uint32_t raw_min, raw_max;      /* the panel's numbers: qcom,mdss-dsi-bl-min-level, -max-level (without HBM) */
	uint32_t raw_restore;           /* what the panel is left at for the loader (qcom,mdss-brightness-init-level) */
	uint8_t bytes;                  /* 0x51 takes 1 or 2 bytes */
	bool little_endian;             /* (2 bytes) least significant first: no qcom,mdss-dsi-bl-inverted-dbv */
	bool video_mode;                /* a video-mode panel: commands go between frames */
	/* the clocks the DSI controller's registers need (the same chain as the display scan) */
	uint32_t gcc, gcc_disp_ahb_cbcr;
	uint32_t dispcc, dispcc_core_gdscr, dispcc_ahb_cbcr;
};

/* the profile in use: the board's, with the boot-args over it */
static struct bl_profile profile;
static uint32_t mode;                   /* backlight=: 0 off, 1 look only, 2 in use */
static bool chosen;
/* (the display driver asks, from its own thread, while the drivers are started: the second to ask waits for the first's answer) */
static LCK_GRP_DECLARE(bl_lock_group, "backlight");
static LCK_MTX_DECLARE(bl_choose_lock, &bl_lock_group);

static void
bl_choose(void)
{
	const struct hakios_board *board = hakios_board();
	char backend[8];
	uint32_t value;

	lck_mtx_lock(&bl_choose_lock);
	if (chosen) {
		lck_mtx_unlock(&bl_choose_lock);
		return;
	}
	bzero(&profile, sizeof(profile));
	if (board == NULL) {
		profile.backend = BL_SOFT;      /* a board the table has not got: only what is safe anywhere */
		profile.board = "unknown";
	} else {
		profile.board = board->name;
		profile.backend = board->backlight.type == HAKIOS_BACKLIGHT_DCS ? BL_DCS :
		    board->backlight.type == HAKIOS_BACKLIGHT_SOFT ? BL_SOFT : BL_NONE;
		profile.dsi = board->backlight.dsi;
		profile.raw_min = board->backlight.raw_min;
		profile.raw_max = board->backlight.raw_max;
		profile.raw_restore = board->backlight.raw_restore;
		profile.bytes = board->backlight.bytes;
		profile.little_endian = board->backlight.lsb_first != 0;
		profile.video_mode = board->backlight.video_mode != 0;
		profile.gcc = board->clocks.gcc;
		profile.gcc_disp_ahb_cbcr = board->clocks.gcc_disp_ahb_cbcr;
		profile.dispcc = board->clocks.dispcc;
		profile.dispcc_core_gdscr = board->clocks.dispcc_mdss_gdscr;
		profile.dispcc_ahb_cbcr = board->clocks.dispcc_mdss_ahb_cbcr;
	}
	if (!PE_parse_boot_argn("backlight", &mode, sizeof(mode))) {
		mode = 0;
	}
	mode = mode > 2 ? 2 : mode;
	if (PE_parse_boot_argn("bl_backend", backend, sizeof(backend))) {
		profile.backend = strcmp(backend, "dcs") == 0 ? BL_DCS : strcmp(backend, "soft") == 0 ? BL_SOFT : BL_NONE;
	}
	if (PE_parse_boot_argn("bl_dsi", &value, sizeof(value))) {
		profile.dsi = value;
	}
	if (PE_parse_boot_argn("bl_min", &value, sizeof(value))) {
		profile.raw_min = value;
	}
	if (PE_parse_boot_argn("bl_max", &value, sizeof(value))) {
		profile.raw_max = value;
	}
	if (PE_parse_boot_argn("bl_bytes", &value, sizeof(value))) {
		profile.bytes = (uint8_t)value;
	}
	if (PE_parse_boot_argn("bl_le", &value, sizeof(value))) {
		profile.little_endian = value != 0;
	}
	if (mode == 0) {
		profile.backend = BL_NONE;
	}
	/*
	 * A lowest number of 0 would make the slider's lowest a black panel (Darwin's lowest brightness is dim,
	 * not dark: dark is the display off); one byte holds no more than 255.
	 */
	if (profile.backend == BL_DCS && (profile.dsi == 0 || profile.dispcc == 0 || profile.gcc == 0 ||
	    profile.raw_min == 0 || profile.raw_max <= profile.raw_min || (profile.bytes != 1 && profile.bytes != 2) ||
	    (profile.bytes == 1 && profile.raw_max > 0xff))) {
		say("backlight: %s: no complete DCS profile (DSI %#x, %u to %u, %u bytes): nothing done\n", profile.board,
		    profile.dsi, profile.raw_min, profile.raw_max, profile.bytes);
		profile.backend = BL_NONE;
	}
	chosen = true;                  /* (last: whoever finds it set finds the profile filled) */
	lck_mtx_unlock(&bl_choose_lock);
}

/* ---- state ------------------------------------------------------------------------------------- */

static volatile uint32_t user_level = 600;      /* the slider */
static volatile uint32_t automatic;             /* automatic brightness */
static volatile uint32_t power = 1;             /* the display: 0 off, 1 on, 2 dimmed (hw.backlight.power) */
static volatile uint32_t bl_off;                /* 1 while apply_dark() is active and power == 0 */
static volatile uint32_t thermal_cap = BL_LEVEL_MAX;    /* the most the panel may show while the phone is hot */
static volatile int32_t auto_offset;            /* the user's move of the curve */
static volatile uint32_t ambient_mlx = 300000;  /* the light around, thousandths of a lux (an office until told) */
static const char *ambient_source = "virtual";
static volatile uint32_t shown_level;           /* on the panel now, 0 to 1000 */
static volatile uint32_t shown_raw;
static volatile uint32_t soft_dim = 256;        /* backend soft: what the display driver keeps of a pixel */
static uint32_t soft_floor = 24;
static bool broken;                             /* backend dcs: something went wrong, nothing more is written */
static uint32_t unsent;                         /* backend dcs: commands not sent in time, one after another */
static bool error_said;                         /* backend dcs: the controller's error said, for the commands since */
static volatile uint32_t dcs_off_enabled;       /* boot-arg bl_dcs_off=1: send HS-mode DCS 0x28/0x29 on command-mode dark/wake (default 0) */
static volatile bool dcs_panel_off;             /* true while panel was sent DCS 0x28 and not yet restored with 0x29 */
static volatile bool bl_quiescing;              /* set by hakios_backlight_quiesce() to drain runtime DCS sends */
static volatile uint32_t dcs_in_flight;         /* runtime DCS sends currently touching DSI registers/FIFO */
static volatile uint64_t dcs_wake_us;           /* timestamp of last DCS 0x29 display-on completion (colour flush grace window) */
static LCK_GRP_DECLARE(dcs_lck_grp, "backlight-dcs");
static LCK_MTX_DECLARE(dcs_lock, &dcs_lck_grp);

/* BOE AD296 LTPO VRR state & telemetry (boot-arg ltpo_vrr=0/1/2, default 0) */
static volatile uint32_t ltpo_vrr_mode;         /* 0: off, 1: active 120/30/10 Hz VRR, 2: read-only TE/AUTOREFRESH probe */
static volatile uint32_t vrr_current_fps = 120u;
static volatile uint32_t vrr_trans_120;
static volatile uint32_t vrr_trans_30;
static volatile uint32_t vrr_trans_10;
static volatile uint32_t vrr_autorefresh_reg;
static volatile bool vrr_ever_changed;
#if !defined(FAKEKERNEL_H)
static bool dcs_te_checked;                     /* one-time INTF_FRAME_COUNT TE check after first DCS 0x28 */
#endif
static int poke;                                /* the thread's wait channel */
static void (*soft_redraw)(void);

static volatile uint32_t pokes;                 /* how many times it was poked: what a turn of the thread read may be older */

static void
bl_poke(void)
{
	pokes++;
	thread_wakeup(&poke);
}

#if !defined(FAKEKERNEL_H)
void hakios_thermal_backlight_changed(bool off);
__attribute__((weak)) void
hakios_thermal_backlight_changed(bool off __unused)
{
}

void hakios_cpufreq_backlight_changed(bool off);
__attribute__((weak)) void
hakios_cpufreq_backlight_changed(bool off __unused)
{
}

void hakios_synaptics_backlight_changed(bool off);
__attribute__((weak)) void
hakios_synaptics_backlight_changed(bool off __unused)
{
}

void hakios_display_backlight_changed(bool off);
__attribute__((weak)) void
hakios_display_backlight_changed(bool off __unused)
{
}

void hakios_ssc_backlight_changed(bool off);
__attribute__((weak)) void
hakios_ssc_backlight_changed(bool off __unused)
{
}

bool hakios_display_scan(uint32_t *frame, uint32_t *line);
__attribute__((weak)) bool
hakios_display_scan(uint32_t *frame __unused, uint32_t *line __unused)
{
	return false;
}
#endif

static void
bl_set_off(bool off)
{
	uint32_t next = off ? 1u : 0u;
	uint32_t prev = __atomic_exchange_n(&bl_off, next, __ATOMIC_ACQ_REL);

	if (prev != next) {
#if !defined(FAKEKERNEL_H)
		hakios_thermal_backlight_changed(off);
		hakios_cpufreq_backlight_changed(off);
		hakios_synaptics_backlight_changed(off);
		hakios_display_backlight_changed(off);
		hakios_ssc_backlight_changed(off);
#elif defined(HAKIOS_BACKLIGHT_TEST_NOTIFY)
		hakios_thermal_backlight_changed(off);
#endif
	}
}

/* ---- backend dcs: a Qualcomm DSI controller (dsi_ctrl_reg.h, dsi_ctrl_hw_cmn.c of Linux's SDE driver) --- */

#define DSI_HW_VERSION                  0x000
#define DSI_CTRL                        0x004
#define   DSI_CTRL_ENABLE               (1u << 0)
#define   DSI_CTRL_VIDEO_MODE           (1u << 1)
#define   DSI_CTRL_CMD_MODE             (1u << 2)
#define DSI_STATUS                      0x008
#define   DSI_STATUS_CMD_ENGINE_BUSY    (1u << 0)
#define   DSI_STATUS_CMD_DMA_BUSY       (1u << 1)
#define   DSI_STATUS_CMD_MDP_BUSY       (1u << 2)
#define   DSI_STATUS_CMD_BUSY_MASK      (DSI_STATUS_CMD_ENGINE_BUSY | DSI_STATUS_CMD_DMA_BUSY | DSI_STATUS_CMD_MDP_BUSY)
#define DSI_COMMAND_MODE_DMA_CTRL       0x03c
#define   DMA_CTRL_EMBEDDED             (1u << 28)
#define   DMA_CTRL_LOW_POWER            (1u << 26)
#define   DMA_CTRL_BROADCAST            (3u << 30)
#define DSI_DMA_CMD_LENGTH              0x04c
#define DSI_CMD_MODE_DMA_SW_TRIGGER     0x090
#define DSI_INT_CTRL                    0x110
#define   INT_CMD_DMA_DONE              (1u << 0)
#define   INT_VIDEO_DONE                (1u << 16)
#define   INT_ERROR                     (1u << 24)
/* the status bits of INT_CTRL (written 1: cleared); the others enable interrupts and are kept as they are */
#define   INT_STATUS_BITS               (0x1u | 0x100u | 0x400u | 0x1000u | 0x4000u | 0x10000u | 0x100000u | \
	                                 0x1000000u | 0x10000000u | 0x40000000u)
#define DSI_TEST_PATTERN_GEN_CTRL       0x15c
#define   TPG_CMD_DMA_FIFO              ((1u << 1) | (1u << 2) | (3u << 16))   /* TPG on, its DMA FIFO, our pattern */
#define DSI_TEST_PATTERN_GEN_CMD_DMA_INIT_VAL 0x17c
#define DSI_TPG_DMA_FIFO_RESET          0x1ec
#define DSI_SIZE                        0x400

#define CBCR_ENABLE                     (1u << 0)
#define CBCR_OFF                        (1u << 31)
#define GDSC_POWER_ON                   (1u << 31)

static vm_offset_t dsi, gcc, dispcc;

/* (each write has reached the controller before the next line runs: a command follows its payload) */
#define HAKIOS_MMIO_SYNC
#include "mmio.h"
#include "time.h"

/*
 * May the DSI controller's registers be touched now? The display block powered, the bus clock of its
 * registers running. With MAY_ENABLE (level 2, and every command) a clock the firmware left off is
 * turned on, as the display scan does (the same two writes, and only those), and GCC's put back as it
 * was found when the display block turns out to be powered down after all. Without it (level 1, which
 * only looks) nothing is written: a clock that is off is an answer, and no register behind it is read.
 * Every command looks again: whoever else might take the clock away.
 */
static bool
dsi_reachable(bool may_enable)
{
	uint32_t clock, found;

	if (gcc == 0 || dispcc == 0 || dsi == 0) {
		return false;
	}
	found = rd(gcc + profile.gcc_disp_ahb_cbcr);
	if (!(found & CBCR_ENABLE)) {
		if (!may_enable) {
			return false;
		}
		wr(gcc + profile.gcc_disp_ahb_cbcr, found | CBCR_ENABLE);
		delay(10000);
		if (!(rd(gcc + profile.gcc_disp_ahb_cbcr) & CBCR_ENABLE)) {
			wr(gcc + profile.gcc_disp_ahb_cbcr, found);
			return false;
		}
	}
	/* (read through the clock just made sure of: the display clock controller's registers need it) */
	if (!(rd(dispcc + profile.dispcc_core_gdscr) & GDSC_POWER_ON)) {
		if (!(found & CBCR_ENABLE)) {
			wr(gcc + profile.gcc_disp_ahb_cbcr, found);
		}
		return false;
	}
	clock = rd(dispcc + profile.dispcc_ahb_cbcr);
	if (clock & CBCR_OFF) {
		if (!may_enable) {
			return false;
		}
		wr(dispcc + profile.dispcc_ahb_cbcr, clock | CBCR_ENABLE);
		delay(10000);
		if (rd(dispcc + profile.dispcc_ahb_cbcr) & CBCR_OFF) {
			/* (both back as found: this one while GCC's still lets its register be written) */
			wr(dispcc + profile.dispcc_ahb_cbcr, clock);
			if (!(found & CBCR_ENABLE)) {
				wr(gcc + profile.gcc_disp_ahb_cbcr, found);
			}
			return false;
		}
	}
	return true;
}

static bool
dcs_start(void)
{
	uint32_t version, control;

	gcc = ml_io_map(profile.gcc, 0x80000);
	dispcc = ml_io_map(profile.dispcc, 0x20000);
	dsi = ml_io_map(profile.dsi, DSI_SIZE);
	if (!dsi_reachable(mode >= 2)) {
		say("backlight: dcs: the display block is off or its registers have no clock%s: nothing done\n",
		    mode >= 2 ? "" : " (backlight=1 turns none on)");
		return false;
	}
	version = rd(dsi + DSI_HW_VERSION);
	control = rd(dsi + DSI_CTRL);
	say("backlight: dcs: DSI controller at %#x: version %u.%u (%#x), ctrl %#x (%s%s%s), status %#x, dma ctrl %#x, int %#x\n",
	    profile.dsi, version >> 28, version >> 16 & 0xfff, version, control, control & DSI_CTRL_ENABLE ? "on" : "OFF",
	    control & DSI_CTRL_VIDEO_MODE ? ", video" : "", control & DSI_CTRL_CMD_MODE ? ", command" : "", rd(dsi + DSI_STATUS),
	    rd(dsi + DSI_COMMAND_MODE_DMA_CTRL), rd(dsi + DSI_INT_CTRL));
	if (version >> 28 != 2 || (version >> 16 & 0xfff) < 2) {
		say("backlight: dcs: not a DSI controller of 2.2 or later (no command FIFO): nothing done\n");
		return false;
	}
	if (!(control & DSI_CTRL_ENABLE)) {
		say("backlight: dcs: the controller is off (the firmware did not leave the panel lit through it): nothing done\n");
		return false;
	}
	if (((control & DSI_CTRL_VIDEO_MODE) != 0) != profile.video_mode) {
		say("backlight: dcs: the controller runs a %s-mode panel, the profile says %s mode: going by the controller\n",
		    control & DSI_CTRL_VIDEO_MODE ? "video" : "command", profile.video_mode ? "video" : "command");
		profile.video_mode = (control & DSI_CTRL_VIDEO_MODE) != 0;
	}
	return true;
}

/* commands not sent in time, one after another, that stop the backend for the run */
#define DCS_UNSENT_MAX                  3

/* wait until `bit` of INT_CTRL is set, at most `us` microseconds */
static bool
int_wait(uint32_t bit, uint64_t us)
{
	uint64_t until = now_us() + us;

	while (!(rd(dsi + DSI_INT_CTRL) & bit)) {
		if (now_us() > until) {
			return false;
		}
		delay(20);
	}
	return true;
}

static void
int_clear(uint32_t bits)
{
	wr(dsi + DSI_INT_CTRL, (rd(dsi + DSI_INT_CTRL) & ~INT_STATUS_BITS) | bits);
}

/*
 * The DMA control and command mode as the firmware left them, taken once: a send cut off half way (the other cores stopped
 * at the run's end while this one was in dcs_send()) leaves them changed, and the next send -- the run's end's own -- is not
 * to take that for what was found and put it back so.
 */
static bool found_known, found_cmd_mode;
static uint32_t found_dma_control;

static bool
dcs_send_words(const uint32_t words[4], unsigned n, uint32_t length, const char *what, uint32_t value, bool for_quiesce,
    bool wait_window)
{
	uint32_t control, dma_control;
	bool sent, error, ok = false;
	uint64_t began = now_us();

	if (!for_quiesce) {
		if (__atomic_load_n(&bl_quiescing, __ATOMIC_ACQUIRE)) {
			return false;
		}
		__atomic_fetch_add(&dcs_in_flight, 1u, __ATOMIC_SEQ_CST);
		if (__atomic_load_n(&bl_quiescing, __ATOMIC_SEQ_CST)) {
			__atomic_fetch_sub(&dcs_in_flight, 1u, __ATOMIC_RELEASE);
			return false;
		}
	}
	/* (`broken' is the caller's to look at: the run's end tries once more even so) */
	if (n == 0 || !dsi_reachable(true)) {
		goto out;
	}
	control = rd(dsi + DSI_CTRL);
	if (!(control & DSI_CTRL_ENABLE)) {
		say("backlight: dcs: the controller has been switched off: no more commands this run\n");
		broken = true;
		goto out;
	}
	if (profile.video_mode) {
		/* between two frames: the end of one, then the command in the blanking after it */
		int_clear(INT_VIDEO_DONE);
		(void)int_wait(INT_VIDEO_DONE, 40000);
	} else {
		/*
		 * Command-mode panel: never trigger CMD_MODE_DMA while MDP/DMA/engine is busy,
		 * nor right before a 120 Hz TE pulse starts the next MDP frame transfer (which
		 * wedges DSI_STATUS at 0x8007 on SM8850 DSI 2.10). When wait_window is set on
		 * real hardware and the bus looks idle on entry, probe for 2.2 ms (> 1.93 ms
		 * 120 Hz blanking): if MDP starts a frame we catch its 1->0 falling edge at
		 * t=0 of the fresh blanking window; if it stays idle for 2.2 ms the bus is quiet.
		 */
#if !defined(FAKEKERNEL_H)
		if (wait_window && (rd(dsi + DSI_STATUS) & DSI_STATUS_CMD_BUSY_MASK) == 0u) {
			uint64_t probe_until = now_us() + 2200u;

			while ((rd(dsi + DSI_STATUS) & DSI_STATUS_CMD_BUSY_MASK) == 0u && now_us() < probe_until) {
				delay(20);
			}
		}
#else
		(void)wait_window;
#endif
		uint64_t until = now_us() + 20000u;

		while ((rd(dsi + DSI_STATUS) & DSI_STATUS_CMD_BUSY_MASK) != 0u && now_us() < until) {
			delay(10);
		}
		if ((rd(dsi + DSI_STATUS) & DSI_STATUS_CMD_BUSY_MASK) != 0u) {
			broken = broken || ++unsent >= DCS_UNSENT_MAX;
			say("backlight: dcs: %s %u bus busy >20 ms (int %#x, status %#x)%s\n", what, value,
			    rd(dsi + DSI_INT_CTRL), rd(dsi + DSI_STATUS), broken ? ": no more commands this run" : "");
			goto out;
		}
	}
	if (!found_known) {
		found_dma_control = rd(dsi + DSI_COMMAND_MODE_DMA_CTRL);
		found_cmd_mode = (control & DSI_CTRL_CMD_MODE) != 0;
		found_known = true;
	}
	if (!found_cmd_mode) {
		wr(dsi + DSI_CTRL, control | DSI_CTRL_CMD_MODE);       /* (Linux's driver does the same for a video panel) */
	}
	/*
	 * The error bit too: it stays set until it is cleared, and one the firmware left (or a command of
	 * long ago) would otherwise be taken for this command's.
	 */
	int_clear(INT_CMD_DMA_DONE | INT_ERROR);
	/* (an empty FIFO to begin with: a send cut off half way may have left words of its own in it) */
	wr(dsi + DSI_TEST_PATTERN_GEN_CTRL, 0);
	wr(dsi + DSI_TPG_DMA_FIFO_RESET, 1);
	delay(1);
	wr(dsi + DSI_TPG_DMA_FIFO_RESET, 0);
	/* the command into the FIFO, then the length, embedded mode, high speed, this controller alone, and go */
	wr(dsi + DSI_TEST_PATTERN_GEN_CTRL, TPG_CMD_DMA_FIFO);
	for (unsigned i = 0; i < n; i++) {
		wr(dsi + DSI_TEST_PATTERN_GEN_CMD_DMA_INIT_VAL, words[i]);
	}
	dma_control = found_dma_control;
	wr(dsi + DSI_COMMAND_MODE_DMA_CTRL, (dma_control & ~(DMA_CTRL_BROADCAST | DMA_CTRL_LOW_POWER)) | DMA_CTRL_EMBEDDED);
	wr(dsi + DSI_DMA_CMD_LENGTH, length);
	wr(dsi + DSI_CMD_MODE_DMA_SW_TRIGGER, 1);
	sent = int_wait(INT_CMD_DMA_DONE, 20000);
	/* the FIFO emptied and the pattern generator off, as after every command of Linux's */
	wr(dsi + DSI_TEST_PATTERN_GEN_CTRL, 0);
	wr(dsi + DSI_TPG_DMA_FIFO_RESET, 1);
	delay(1);
	wr(dsi + DSI_TPG_DMA_FIFO_RESET, 0);
	wr(dsi + DSI_COMMAND_MODE_DMA_CTRL, dma_control);
	if (!found_cmd_mode) {
		wr(dsi + DSI_CTRL, rd(dsi + DSI_CTRL) & ~DSI_CTRL_CMD_MODE);
	}
	int_clear(INT_CMD_DMA_DONE);
	if (!sent) {
		/* (one may be lost to a moment's trouble; more in a row and the controller is not listening) */
		broken = broken || ++unsent >= DCS_UNSENT_MAX;
		say("backlight: dcs: %s %u NOT SENT in 20 ms (int %#x, status %#x)%s\n", what, value,
		    rd(dsi + DSI_INT_CTRL), rd(dsi + DSI_STATUS), broken ? ": no more commands this run" : "");
		goto out;
	}
	unsent = 0;
	/* said once, not again for every command after it while the controller keeps saying it */
	error = (rd(dsi + DSI_INT_CTRL) & INT_ERROR) != 0;
	if (error && !error_said) {
		say("backlight: dcs: the controller reports an error after %s %u (int %#x)\n", what, value,
		    rd(dsi + DSI_INT_CTRL));
	}
	error_said = error;
	(void)began;
	ok = true;
out:
	if (!for_quiesce) {
		__atomic_fetch_sub(&dcs_in_flight, 1u, __ATOMIC_RELEASE);
	}
	return ok;
}

static bool
dcs_send_mode(uint32_t raw, bool for_quiesce)
{
	uint32_t words[4], length = 0;
	unsigned n = bl_dcs_brightness_words(raw, profile.bytes, profile.little_endian, 0, words, &length);
	bool ok;

	if (!for_quiesce) {
		lck_mtx_lock(&dcs_lock);
	}
	ok = dcs_send_words(words, n, length, "brightness", raw, for_quiesce, true);
	if (!for_quiesce) {
		lck_mtx_unlock(&dcs_lock);
	}
	return ok;
}

static bool
dcs_send(uint32_t raw)
{
	return dcs_send_mode(raw, false);
}

/*
 * Send HS-mode zero-parameter MIPI DCS display-off (0x28) or display-on (0x29).
 * Strictly refuses any other command (in particular, NEVER sends 0x10 sleep-in).
 */
static bool
dcs_send_short0_mode(uint8_t cmd, bool for_quiesce)
{
	uint32_t words[4], length = 0;
	unsigned n;
	bool ok;

	if (cmd != DCS_SET_DISPLAY_OFF && cmd != DCS_SET_DISPLAY_ON) {
		return false;
	}
	n = bl_dcs_short0_words(cmd, 0, words, &length);
	if (!for_quiesce) {
		lck_mtx_lock(&dcs_lock);
	}
	ok = dcs_send_words(words, n, length, cmd == DCS_SET_DISPLAY_OFF ? "DCS 0x28" : "DCS 0x29", cmd, for_quiesce, true);
	if (!for_quiesce) {
		lck_mtx_unlock(&dcs_lock);
	}
	return ok;
}

static bool
dcs_send_short0(uint8_t cmd)
{
	return dcs_send_short0_mode(cmd, false);
}

/* BOE AD296 ADFR min-FPS commands (page 0x2d reg 0x83) are strictly panel-specific to infiniti (and host test board). */
static bool
bl_adfr_panel_supported(void)
{
	if (profile.backend != BL_DCS || profile.video_mode || dsi == 0 || profile.board == NULL) {
		return false;
	}
#if defined(FAKEKERNEL_H)
	return strcmp(profile.board, "infiniti") == 0 || strcmp(profile.board, "phone-cmd") == 0;
#else
	return strcmp(profile.board, "infiniti") == 0;
#endif
}

/*
 * Send BOE AD296 ADFR min-FPS HS-mode DCS sequence (page 0x2d -> 83 xx 00 -> page 0x00).
 * Caller holds dcs_lock when !for_quiesce so no brightness 0x51 write can interleave on page 0x2d.
 */
static bool
panel_set_min_fps_locked(uint32_t fps, bool for_quiesce)
{
	static const uint8_t page_2d[4] = { 0xffu, 0x5au, 0xa5u, 0x2du };
	static const uint8_t page_00[4] = { 0xffu, 0x5au, 0xa5u, 0x00u };
	uint8_t min_fps_cmd[3] = { 0x83u, 0x00u, 0x00u };
	uint8_t code = 0u;
	uint32_t w0[4], w1[4], w2[4];
	uint32_t l0 = 0, l1 = 0, l2 = 0;
	unsigned n0, n1, n2;

	if (!bl_adfr_panel_supported() || !bl_adfr_min_fps_code(fps, &code)) {
		return false;
	}
	if (!for_quiesce && (broken || __atomic_load_n(&bl_quiescing, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&dcs_panel_off, __ATOMIC_ACQUIRE))) {
		return false;
	}
	min_fps_cmd[1] = code;
	n0 = bl_dcs_long_words(page_2d, sizeof(page_2d), 0, w0, &l0);
	n1 = bl_dcs_long_words(min_fps_cmd, sizeof(min_fps_cmd), 0, w1, &l1);
	n2 = bl_dcs_long_words(page_00, sizeof(page_00), 0, w2, &l2);
	if (n0 == 0 || n1 == 0 || n2 == 0) {
		return false;
	}
	if (!dcs_send_words(w0, n0, l0, "ADFR page 0x2d", 0x2du, for_quiesce, true)) {
		/* If page 0x2d timed out after being triggered, still attempt page 0x00 resync when bus is not dead. */
		if (!broken && (rd(dsi + DSI_STATUS) & DSI_STATUS_CMD_BUSY_MASK) == 0u) {
			(void)dcs_send_words(w2, n2, l2, "ADFR page 0x00", 0x00u, for_quiesce, true);
		}
		return false;
	}
	bool ok_fps = dcs_send_words(w1, n1, l1, "ADFR min_fps", fps, for_quiesce, false);
	/* Always return panel to page 0x00 even if the 0x83 write timed out; re-sync window if ok_fps failed. */
	bool ok_p0 = dcs_send_words(w2, n2, l2, "ADFR page 0x00", 0x00u, for_quiesce, !ok_fps);
	if (ok_fps && ok_p0) {
		__atomic_store_n(&vrr_current_fps, fps, __ATOMIC_RELEASE);
		__atomic_store_n(&vrr_ever_changed, true, __ATOMIC_RELEASE);
		if (!for_quiesce) {
			if (fps == 120u) {
				__atomic_fetch_add(&vrr_trans_120, 1u, __ATOMIC_RELAXED);
			} else if (fps == 30u) {
				__atomic_fetch_add(&vrr_trans_30, 1u, __ATOMIC_RELAXED);
			} else if (fps == 10u) {
				__atomic_fetch_add(&vrr_trans_10, 1u, __ATOMIC_RELAXED);
			}
		}
		return true;
	}
	return false;
}

uint32_t hakios_ltpo_vrr_mode(void);
uint32_t
hakios_ltpo_vrr_mode(void)
{
	uint32_t vmode = __atomic_load_n(&ltpo_vrr_mode, __ATOMIC_ACQUIRE);

	if (vmode == 1u && (mode < 2u || !bl_adfr_panel_supported())) {
		return 0u;
	}
	return vmode;
}

void hakios_ltpo_vrr_set_autorefresh_stat(uint32_t reg_val);
void
hakios_ltpo_vrr_set_autorefresh_stat(uint32_t reg_val)
{
	__atomic_store_n(&vrr_autorefresh_reg, reg_val, __ATOMIC_RELEASE);
}

bool hakios_panel_set_min_fps(uint32_t fps);
bool
hakios_panel_set_min_fps(uint32_t fps)
{
	bool ok;

	if (__atomic_load_n(&bl_quiescing, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&dcs_panel_off, __ATOMIC_ACQUIRE) ||
	    profile.backend != BL_DCS || profile.video_mode || dsi == 0 || broken) {
		return false;
	}
	lck_mtx_lock(&dcs_lock);
	ok = panel_set_min_fps_locked(fps, false);
	lck_mtx_unlock(&dcs_lock);
	return ok;
}

/* ---- the light, followed ------------------------------------------------------------------------- */

/* the light at `level': false when the panel could not be told (then it is to be tried again) */
static bool
apply(uint32_t level)
{
	shown_level = level;
	switch (profile.backend) {
	case BL_DCS: {
		uint32_t raw = bl_level_to_raw(level, profile.raw_min, profile.raw_max);

		if (raw == shown_raw) {
			break;
		}
		if (broken || !dcs_send(raw)) {
			return false;
		}
		shown_raw = raw;
		break;
	}
	case BL_SOFT: {
		uint32_t dim = bl_level_to_dim(level, soft_floor);

		if (dim != soft_dim) {
			soft_dim = dim;
			if (soft_redraw != NULL) {
				soft_redraw();
			}
		}
		break;
	}
	default:
		break;
	}
	return true;
}

/*
 * The display off: the panel dark (a DSI panel at brightness 0, plus optional HS-mode DCS 0x28 display-off
 * on command-mode panels when bl_dcs_off=1 — NEVER 0x10 sleep-in; the software light: every pixel black).
 * False, as apply()'s, when the panel could not be told.
 */
static bool
apply_dark(void)
{
	shown_level = 0;
	switch (profile.backend) {
	case BL_DCS:
		if (shown_raw != 0) {
			if (broken || !dcs_send(0)) {
				return false;
			}
			shown_raw = 0;
		}
		if (__atomic_load_n(&dcs_off_enabled, __ATOMIC_ACQUIRE) != 0u && !profile.video_mode &&
		    !__atomic_load_n(&dcs_panel_off, __ATOMIC_ACQUIRE)) {
			if (broken) {
				return false;
			}
			/* Mark panel off before sending 0x28 so a panic mid-send still triggers 0x29 in quiesce(). */
			__atomic_store_n(&dcs_panel_off, true, __ATOMIC_RELEASE);
			if (!dcs_send_short0(DCS_SET_DISPLAY_OFF)) {
				__atomic_store_n(&dcs_panel_off, false, __ATOMIC_RELEASE);
				return false;
			}
			delay_for_interval(20, NSEC_PER_MSEC);
#if !defined(FAKEKERNEL_H)
			if (!dcs_te_checked) {
				uint32_t f0 = 0, l0 = 0, f1 = 0, l1 = 0;

				dcs_te_checked = true;
				if (hakios_display_scan(&f0, &l0)) {
					delay_for_interval(50, NSEC_PER_MSEC);
					if (hakios_display_scan(&f1, &l1)) {
						say("backlight: dcs: TE check under 0x28: frame %u -> %u (%s)\n",
						    f0, f1, f1 != f0 ? "TE alive" : "TE stalled");
					}
				}
			}
#endif
		}
		break;
	case BL_SOFT:
		if (soft_dim != 0) {
			soft_dim = 0;
			if (soft_redraw != NULL) {
				soft_redraw();
			}
		}
		break;
	default:
		break;
	}
	return true;
}

/* dimmed (the idle timer's first step, or Darwin's dimmed display mode): at most this */
#define BL_DIMMED_MAX   150

#define TICK_MS         50

static void
bl_thread(__unused void *argument, __unused wait_result_t result)
{
	uint32_t now = user_level << 10;        /* in 1024ths of a level */
	uint32_t reference_mlx = ambient_mlx, target = automatic ? bl_auto_target(ambient_mlx, auto_offset) : user_level;
	bool dark = false;
	bool behind = !apply(user_level);       /* the panel not told what `now' is: to be tried again */

	for (;;) {
		/*
		 * What the sysctls and the other drivers set, each read once a turn: one that changes in the
		 * middle of a turn is not seen as two different things in it (the change pokes the thread,
		 * and the next turn sees it).
		 */
		uint32_t seen = pokes, on = __atomic_load_n(&power, __ATOMIC_ACQUIRE), cap = thermal_cap, lux = ambient_mlx, goal, want;
		bool by_hand = automatic == 0;

		want = by_hand ? user_level : bl_auto_target(lux, auto_offset);
		if (on == 0) {
			/* dark once the panel was told; until then tried again every tick (no use once broken) */
			if (!dark) {
				dark = apply_dark();
			}
			if (dark && __atomic_load_n(&power, __ATOMIC_ACQUIRE) == 0u) {
				bl_set_off(true);
			}
			behind = true;                  /* lit again at once, where it was, when it is switched on */
			if (dark || broken) {
				assert_wait(&poke, THREAD_UNINT);
			} else {
				assert_wait_timeout(&poke, THREAD_UNINT, TICK_MS, NSEC_PER_MSEC);
			}
			if (pokes != seen) {
				clear_wait(current_thread(), THREAD_AWAKENED);  /* (as at the loop's end: poked since `power' was read) */
				continue;
			}
			thread_block(THREAD_CONTINUE_NULL);
			continue;
		}
		dark = false;
		if (__atomic_load_n(&dcs_panel_off, __ATOMIC_ACQUIRE)) {
			if (profile.backend == BL_DCS && !profile.video_mode) {
				if (broken || !dcs_send_short0(DCS_SET_DISPLAY_ON)) {
					broken = true;
					__atomic_store_n(&dcs_off_enabled, 0u, __ATOMIC_RELEASE);
					/* Keep dcs_panel_off true and do not fall through to apply brightness or report the panel lit. */
					assert_wait(&poke, THREAD_UNINT);
					if (pokes != seen) {
						clear_wait(current_thread(), THREAD_AWAKENED);
						continue;
					}
					thread_block(THREAD_CONTINUE_NULL);
					continue;
				}
				delay_for_interval(20, NSEC_PER_MSEC);
				__atomic_store_n(&dcs_wake_us, now_us(), __ATOMIC_RELEASE);
				__atomic_store_n(&dcs_panel_off, false, __ATOMIC_RELEASE);
			} else {
				__atomic_store_n(&dcs_panel_off, false, __ATOMIC_RELEASE);
			}
		}
		bl_set_off(false);

		if (by_hand) {
			target = want;
		} else if (bl_lux_moved(lux, reference_mlx) || (want > target ? want - target : target - want) > 20) {
			/* a real change of the light (not a flicker), or the user's own move of the curve */
			reference_mlx = lux;
			target = want;
		}
		goal = on == 2 && target > BL_DIMMED_MAX ? BL_DIMMED_MAX : target;
		goal = goal > cap ? cap : goal;
		if (now != goal << 10) {
			/* by hand: there in a fifth of a second; automatic: bl_step()'s pace */
			now = by_hand ? (now < goal << 10 ? now + ((goal << 10) - now + 3) / 4 :
			    now - (now - (goal << 10) + 3) / 4) : bl_step(now, goal << 10);
			behind = true;
		}
		if (behind) {
			behind = !apply((now + 512) >> 10);
		}
		/* asleep until poked only with nothing more to do: a send that failed is tried again at the next tick */
		if (now == goal << 10 && (!behind || broken)) {
			assert_wait(&poke, THREAD_UNINT);
		} else {
			assert_wait_timeout(&poke, THREAD_UNINT, TICK_MS, NSEC_PER_MSEC);
		}
		/*
		 * A poke that came after this turn read what it acted on and before the wait above was
		 * declared has woken nobody: without this look the thread would sleep on what it no longer
		 * knows to be true -- for good, where it waits without a time.
		 */
		if (pokes != seen) {
			clear_wait(current_thread(), THREAD_AWAKENED);
			continue;
		}
		thread_block(THREAD_CONTINUE_NULL);
	}
}

/* ---- for other parts of the kernel -------------------------------------------------------------- */

/* the display driver: is the light made in software (then it keeps a copy of the frame to darken) */
bool
hakios_backlight_soft(void)
{
	bl_choose();
	return profile.backend == BL_SOFT;
}

/* ... how much of a pixel to keep (256: all), and whom to tell when that changes */
uint32_t
hakios_backlight_dim(void)
{
	return soft_dim;
}

void
hakios_backlight_set_redraw(void (*redraw)(void))
{
	soft_redraw = redraw;
}

/* lock-free accessor: true iff the panel backlight is currently dark (hw.backlight.power == 0 / apply_dark active, or DCS 0x28 still off) */
bool
hakios_backlight_is_off(void)
{
	return __atomic_load_n(&dcs_panel_off, __ATOMIC_ACQUIRE) ||
	    (__atomic_load_n(&bl_off, __ATOMIC_ACQUIRE) != 0u &&
	    __atomic_load_n(&power, __ATOMIC_ACQUIRE) == 0u);
}

/* the thermal limiter (bsd/dev/board/thermal.c): the most the panel may show, 0 to 1000 */
void
hakios_backlight_set_cap(uint32_t level)
{
	level = level > BL_LEVEL_MAX ? BL_LEVEL_MAX : level;
	if (level != thermal_cap) {
		thermal_cap = level;
		bl_poke();
	}
}

/* a light sensor's reading */
void
hakios_als_report(uint32_t millilux, const char *source)
{
	ambient_mlx = millilux;
	ambient_source = source;
	if (automatic) {
		bl_poke();
	}
}

/* ---- sysctl hw.backlight ------------------------------------------------------------------------ */

SYSCTL_NODE(_hw, OID_AUTO, backlight, CTLFLAG_RW | CTLFLAG_LOCKED, 0, "the panel's light");

static int
sysctl_level SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg2)
	uint32_t old = *(volatile uint32_t *)arg1, value = old;
	int changed = 0;
	int error = sysctl_io_number(req, value, sizeof(value), &value, &changed);

	if (error != 0 || !changed) {
		return error;
	}
	if (arg1 == &user_level) {
		value = value > BL_LEVEL_MAX ? BL_LEVEL_MAX : value;
		if (automatic) {
			/* by hand while automatic: the curve moves by the difference */
			int32_t next_offset = (int32_t)value - (int32_t)bl_auto_level(ambient_mlx);

			if (value == old && next_offset == auto_offset) {
				return 0;
			}
			user_level = value;
			auto_offset = next_offset;
		} else {
			if (value == old) {
				return 0;
			}
			user_level = value;
		}
	} else if (arg1 == &automatic) {
		value = value != 0;
		if (value == old) {
			return 0;
		}
		auto_offset = 0;
		automatic = value;
	} else if (arg1 == &power) {
		value = value > 2 ? 1 : value;
		if (value == old) {
			return 0;
		}
		__atomic_store_n(&power, value, __ATOMIC_RELEASE);
		if (value != 0u && !__atomic_load_n(&dcs_panel_off, __ATOMIC_ACQUIRE)) {
			bl_set_off(false);
		}
	} else if (arg1 == &ambient_mlx) {
		ambient_source = "virtual";
		if (value == old) {
			return 0;
		}
		ambient_mlx = value;
	}
	bl_poke();
	return 0;
}

SYSCTL_PROC(_hw_backlight, OID_AUTO, level, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    __DEVOLATILE(void *, &user_level), 0, sysctl_level, "IU", "the slider, 0 to 1000");
SYSCTL_PROC(_hw_backlight, OID_AUTO, auto, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    __DEVOLATILE(void *, &automatic), 0, sysctl_level, "IU", "automatic brightness");
SYSCTL_PROC(_hw_backlight, OID_AUTO, power, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    __DEVOLATILE(void *, &power), 0, sysctl_level, "IU", "the display: 0 off, 1 on, 2 dimmed");
SYSCTL_PROC(_hw_backlight, OID_AUTO, lux, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    __DEVOLATILE(void *, &ambient_mlx), 0, sysctl_level, "IU", "ambient light, thousandths of a lux");
SYSCTL_UINT(_hw_backlight, OID_AUTO, shown, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(uint32_t *, &shown_level), 0,
    "on the panel now, 0 to 1000");
SYSCTL_UINT(_hw_backlight, OID_AUTO, raw, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(uint32_t *, &shown_raw), 0,
    "the panel's number");
SYSCTL_UINT(_hw_backlight, OID_AUTO, cap, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(uint32_t *, &thermal_cap), 0,
    "the most the panel may show while the phone is hot");
SYSCTL_INT(_hw_backlight, OID_AUTO, offset, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(int32_t *, &auto_offset), 0,
    "the user's move of the automatic curve");
SYSCTL_UINT(_hw_backlight, OID_AUTO, vrr_mode, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(uint32_t *, &ltpo_vrr_mode), 0,
    "BOE AD296 LTPO VRR mode (0 off, 1 active, 2 probe-only)");
SYSCTL_UINT(_hw_backlight, OID_AUTO, vrr_fps, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(uint32_t *, &vrr_current_fps), 0,
    "BOE AD296 LTPO VRR current min refresh rate in Hz");
SYSCTL_UINT(_hw_backlight, OID_AUTO, vrr_t120, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(uint32_t *, &vrr_trans_120), 0,
    "LTPO VRR transitions to 120 Hz");
SYSCTL_UINT(_hw_backlight, OID_AUTO, vrr_t30, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(uint32_t *, &vrr_trans_30), 0,
    "LTPO VRR transitions to 30 Hz");
SYSCTL_UINT(_hw_backlight, OID_AUTO, vrr_t10, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(uint32_t *, &vrr_trans_10), 0,
    "LTPO VRR transitions to 10 Hz");
SYSCTL_UINT(_hw_backlight, OID_AUTO, vrr_autorefresh, CTLFLAG_RD | CTLFLAG_LOCKED, __DEVOLATILE(uint32_t *, &vrr_autorefresh_reg), 0,
    "last observed or written INTF_TEAR_AUTOREFRESH_CONFIG value");

static int
sysctl_names SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	const char *name = arg2 == 0 ? bl_backend_names[profile.backend] : ambient_source;

	return SYSCTL_OUT(req, name, strlen(name) + 1);
}

SYSCTL_PROC(_hw_backlight, OID_AUTO, backend, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_names, "A",
    "dcs, soft or none");
SYSCTL_PROC(_hw_backlight, OID_AUTO, als, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 1, sysctl_names, "A",
    "where the light readings come from");

/* ---- start and end ------------------------------------------------------------------------------- */

void
hakios_backlight_init(void)
{
	thread_t thread;
	uint32_t value;

	bl_choose();
	if (PE_parse_boot_argn("bl_level", &value, sizeof(value))) {
		user_level = value > BL_LEVEL_MAX ? BL_LEVEL_MAX : value;
	}
	if (PE_parse_boot_argn("bl_auto", &value, sizeof(value))) {
		automatic = value != 0;
	}
	if (PE_parse_boot_argn("bl_floor", &value, sizeof(value))) {
		soft_floor = value > 256 ? 256 : value;
	}
	if (PE_parse_boot_argn("bl_dcs_off", &value, sizeof(value))) {
		__atomic_store_n(&dcs_off_enabled, value != 0 ? 1u : 0u, __ATOMIC_RELEASE);
	}
	/* boot-arg ltpo_vrr=0/1/2: opt-in BOE AD296 LTPO VRR (0=off, 1=active 120/30/10 Hz, 2=probe-only TE/autorefresh log) */
	if (PE_parse_boot_argn("ltpo_vrr", &value, sizeof(value))) {
		__atomic_store_n(&ltpo_vrr_mode, value > 2u ? 2u : value, __ATOMIC_RELEASE);
	}
	say("backlight: board %s, backend %s%s, level %u%s%s%s\n", profile.board, bl_backend_names[profile.backend],
	    mode == 1 ? " (backlight=1: looking only)" : "", user_level, automatic ? ", automatic" : "",
	    __atomic_load_n(&dcs_off_enabled, __ATOMIC_ACQUIRE) ? ", dcs_off=1" : "",
	    __atomic_load_n(&ltpo_vrr_mode, __ATOMIC_ACQUIRE) == 1u ? ", ltpo_vrr=1" :
	    __atomic_load_n(&ltpo_vrr_mode, __ATOMIC_ACQUIRE) == 2u ? ", ltpo_vrr=2" : "");
	if (profile.backend == BL_DCS) {
		if (!dcs_start() || mode < 2) {
			profile.backend = BL_NONE;
			if (__atomic_load_n(&ltpo_vrr_mode, __ATOMIC_ACQUIRE) == 1u) {
				__atomic_store_n(&ltpo_vrr_mode, 0u, __ATOMIC_RELEASE);
			}
			return;
		}
		say("backlight: dcs: the panel's brightness is ours: %u to %u, %u byte%s%s, %s mode\n", profile.raw_min,
		    profile.raw_max, profile.bytes, profile.bytes == 1 ? "" : "s", profile.bytes == 2 ?
		    (profile.little_endian ? " LSB first" : " MSB first") : "", profile.video_mode ? "video" : "command");
	}
	if (__atomic_load_n(&ltpo_vrr_mode, __ATOMIC_ACQUIRE) == 1u && !bl_adfr_panel_supported()) {
		__atomic_store_n(&ltpo_vrr_mode, 0u, __ATOMIC_RELEASE);
	}
	if (profile.backend == BL_NONE) {
		return;
	}
	if (kernel_thread_start(bl_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "backlight");
		thread_deallocate(thread);
	}
}

/*
 * At the run's end (and on a panic's way out): the panel left lit for the loader and whatever comes next (also when it was dark).
 * Tried also when the backend stopped for the run: a dark panel is worse than one more command the controller may not
 * send, and a send has its own limits of time.
 */
static vm_offset_t colour_gcc, colour_dispcc;
static uint32_t colour_gcc_cbcr_off, colour_dispcc_cbcr_off;
static bool colour_gcc_cbcr_ours, colour_dispcc_cbcr_ours;

void
hakios_backlight_quiesce(void)
{
	/*
	 * Called from loader_return() with preemption disabled: never call bl_set_off()
	 * (which notifies thermal -> lck_mtx_lock(&prime_park_lock)). Drain any in-flight
	 * runtime DCS send boundedly without a mutex before sending quiesce DCS commands.
	 */
	__atomic_store_n(&bl_off, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&bl_quiescing, true, __ATOMIC_SEQ_CST);
	for (uint32_t waited = 0; waited < 20000u &&
	    __atomic_load_n(&dcs_in_flight, __ATOMIC_SEQ_CST) != 0u; waited += 100u) {
		delay(100);
	}
	if (profile.backend == BL_DCS && !profile.video_mode &&
	    __atomic_load_n(&dcs_panel_off, __ATOMIC_ACQUIRE)) {
		if (dcs_send_short0_mode(DCS_SET_DISPLAY_ON, true)) {
			delay(20000);
			__atomic_store_n(&dcs_panel_off, false, __ATOMIC_RELEASE);
			say("backlight: at the run's end: panel display on (DCS 0x29)\n");
		}
	}
	if (profile.backend == BL_DCS && !profile.video_mode &&
	    (__atomic_load_n(&vrr_ever_changed, __ATOMIC_ACQUIRE) ||
	     __atomic_load_n(&vrr_current_fps, __ATOMIC_ACQUIRE) != 120u)) {
		if (panel_set_min_fps_locked(120u, true)) {
			say("backlight: at the run's end: panel LTPO VRR restored to 120 Hz (t120=%u t30=%u t10=%u)\n",
			    __atomic_load_n(&vrr_trans_120, __ATOMIC_RELAXED),
			    __atomic_load_n(&vrr_trans_30, __ATOMIC_RELAXED),
			    __atomic_load_n(&vrr_trans_10, __ATOMIC_RELAXED));
		}
	}
	if (profile.backend == BL_DCS && profile.raw_restore != 0) {
		if (dcs_send_mode(profile.raw_restore, true)) {
			say("backlight: at the run's end: the panel back at %u\n", profile.raw_restore);
		}
	}
	if (colour_dispcc_cbcr_ours && colour_dispcc != 0) {
		wr(colour_dispcc + colour_dispcc_cbcr_off, rd(colour_dispcc + colour_dispcc_cbcr_off) & ~CBCR_ENABLE);
		colour_dispcc_cbcr_ours = false;
	}
	if (colour_gcc_cbcr_ours && colour_gcc != 0) {
		wr(colour_gcc + colour_gcc_cbcr_off, rd(colour_gcc + colour_gcc_cbcr_off) & ~CBCR_ENABLE);
		colour_gcc_cbcr_ours = false;
	}
}

/*
 * ---- Night Shift and True Tone (DPU 13 DSPP 0/1 PCC) --------------------------------------------
 * Ported from melvincarroz/ios-hyper (drivers/board/backlight.c), generalized for SM8850 DPU 13
 * boards via hakios_board()->display (ctl0, dpu_version >= 13).
 *
 * iOS gives the display a colour matrix (MiniIOMobileFramebuffer.cpp, IOMobileFramebufferSetMatrix).
 * The display multiplies every pixel by it on its way to the panel, after the two mixers: the PCC
 * of DSPP 0 and 1 (SM8850 phone.dts: qcom,sde-ctl-off = <0x20000>, qcom,sde-dspp-off = <0x106000
 * 0x10e000>, qcom,sde-dspp-pcc = <0x1700 0x60000>; Linux dpu_13_0_kaanapali.h, dpu_hw_dspp.c,
 * dpu_hw_ctl.c), so it costs the processors and the GPU nothing, and screenshots do not have it.
 * The arithmetic is board/colour_core.h's. Nothing is written until iOS asks for a non-neutral
 * colour matrix.
 *
 * Boot-arg display_colour=0: disable hardware PCC (Night Shift / True Tone matrices ignored).
 */
#define DD_CTL0_OFF             0x20000u        /* ctl0 offset from mdss_mdp@0x09800000 */
#define DD_DSPP0_OFF            0x106000u       /* DSPP 0 offset from mdss_mdp@0x09800000 */
#define DD_DSPP1_OFF            0x10e000u       /* DSPP 1 offset from mdss_mdp@0x09800000 */
#define DD_PCC                  0x1700u         /* in each DSPP: +0x00 = 0 off / 1 on */
/*
 * Column by column: what red gives to red, green and blue, then green, then blue (Qualcomm SDE:
 * +0x10, +0x1c and +0x28 for the input channel, 4 bytes per output channel).
 */
#define DD_PCC_FROM_TO(in, out) (0x10u + 12u * (in) + 4u * (out))
#define DD_CTL_FLUSH            0x18u
#define DD_CTL_DSPP_FLUSH(n)    (0x13cu + 4u * (n))
#define DD_DSPP_PCC             (1u << 4)
#define DD_FLUSH_DSPP           (1u << 29)      /* CTL_FLUSH: DSPP sub-block flush pending */
#define DD_FLUSH_CTL            (1u << 17)      /* CTL_FLUSH: active CTL trigger */

static LCK_MTX_DECLARE(colour_lock, &bl_lock_group);
static LCK_SPIN_DECLARE(ctl_flush_lock, &bl_lock_group);

void
hakios_display_ctl_flush_or(volatile uint32_t *ctl_flush_reg, uint32_t bits)
{
	bool lock = ml_get_interrupts_enabled();

	if (lock) {
		lck_spin_lock(&ctl_flush_lock);
	}
	wr((vm_offset_t)ctl_flush_reg, rd((vm_offset_t)ctl_flush_reg) | bits);
	if (lock) {
		lck_spin_unlock(&ctl_flush_lock);
	}
}

/*
 * Check display block power and AHB clock before touching DPU 13 DSPP/CTL registers.
 * Works even when backlight=0 (dcs_start() did not run) by lazily mapping GCC/DISPCC from board->clocks.
 */
static bool
colour_clocks_reachable(const struct hakios_board *board)
{
	static vm_offset_t c_gcc, c_dispcc;
	vm_offset_t g = gcc != 0 ? gcc : c_gcc;
	vm_offset_t d = dispcc != 0 ? dispcc : c_dispcc;
	uint32_t gcc_cbcr = board->clocks.gcc_disp_ahb_cbcr;
	uint32_t gdscr = board->clocks.dispcc_mdss_gdscr;
	uint32_t ahb_cbcr = board->clocks.dispcc_mdss_ahb_cbcr;
	uint32_t found, clock;
	bool enabled_gcc = false, enabled_dispcc = false;

	if (board->clocks.gcc == 0 || board->clocks.dispcc == 0 || gcc_cbcr == 0 || gdscr == 0 || ahb_cbcr == 0) {
		return false;
	}
	if (g == 0) {
		c_gcc = ml_io_map(board->clocks.gcc, 0x80000);
		g = c_gcc;
	}
	if (d == 0) {
		c_dispcc = ml_io_map(board->clocks.dispcc, 0x20000);
		d = c_dispcc;
	}
	if (g == 0 || d == 0) {
		return false;
	}
	found = rd(g + gcc_cbcr);
	if (!(found & CBCR_ENABLE)) {
		wr(g + gcc_cbcr, found | CBCR_ENABLE);
		delay(10000);
		if (!(rd(g + gcc_cbcr) & CBCR_ENABLE)) {
			wr(g + gcc_cbcr, found);
			return false;
		}
		enabled_gcc = true;
	}
	if (!(rd(d + gdscr) & GDSC_POWER_ON)) {
		if (enabled_gcc) {
			wr(g + gcc_cbcr, found);
		}
		return false;
	}
	clock = rd(d + ahb_cbcr);
	if (clock & CBCR_OFF) {
		wr(d + ahb_cbcr, clock | CBCR_ENABLE);
		delay(10000);
		if (rd(d + ahb_cbcr) & CBCR_OFF) {
			wr(d + ahb_cbcr, clock);
			if (enabled_gcc) {
				wr(g + gcc_cbcr, found);
			}
			return false;
		}
		enabled_dispcc = true;
	}
	if (enabled_gcc) {
		colour_gcc = g;
		colour_gcc_cbcr_off = gcc_cbcr;
		colour_gcc_cbcr_ours = true;
	}
	if (enabled_dispcc) {
		colour_dispcc = d;
		colour_dispcc_cbcr_off = ahb_cbcr;
		colour_dispcc_cbcr_ours = true;
	}
	return true;
}

bool hakios_display_colour(const int64_t matrix[9]);
bool
hakios_display_colour(const int64_t matrix[9])
{
	static uint32_t on = ~0u;
	static bool shown, stuck;
	static uint32_t set[9], asked, changed;
	static uint64_t last;
	static vm_offset_t ctl0, dspp[2];
	const struct hakios_board *board = hakios_board();
	uint32_t pcc[9];
	bool neutral;

	lck_mtx_lock(&colour_lock);
	if (on == ~0u) {
		on = 1;
		(void)PE_parse_boot_argn("display_colour", &on, sizeof(on));
		if (board == NULL || board->display.dpu_version < 13 || board->display.ctl0 < DD_CTL0_OFF) {
			on = 0;
		}
	}
	asked++;
	if (!colour_matrix(matrix, pcc, &neutral)) {
		if (asked <= 8) {
			say("colour: not a matrix for this display:");
			for (unsigned i = 0; i < 9; i++) {
				say(" %llx", (unsigned long long)matrix[i]);
			}
			say("\n");
		}
		goto no;
	}
	if (!on || stuck || (neutral && !shown)) {
		goto no;
	}
	if (hakios_backlight_is_off() || __atomic_load_n(&dcs_panel_off, __ATOMIC_ACQUIRE)) {
		/* Do not touch DSPP/CTL or latch `stuck' while the display is intentionally dark/off. */
		goto no;
	}
	if (neutral == !shown && (neutral || memcmp(pcc, set, sizeof(set)) == 0)) {
		lck_mtx_unlock(&colour_lock);
		return true;
	}
	if (!colour_clocks_reachable(board)) {
		goto no;
	}
	if (ctl0 == 0) {
		uint32_t mdp_base = board->display.ctl0 - DD_CTL0_OFF;

		ctl0 = ml_io_map(board->display.ctl0, 0x1000);
		dspp[0] = ml_io_map(mdp_base + DD_DSPP0_OFF, 0x2000);
		dspp[1] = ml_io_map(mdp_base + DD_DSPP1_OFF, 0x2000);
		if (ctl0 == 0 || dspp[0] == 0 || dspp[1] == 0) {
			ctl0 = 0;
			goto no;
		}
	}
	/* (the one before never taken, a tenth of a second and more after it: no more of them this run, the pictures go first) */
	{
		uint64_t now = now_us();
		uint64_t wake = __atomic_load_n(&dcs_wake_us, __ATOMIC_ACQUIRE);
		uint64_t ref = wake > last ? wake : last;

		if (changed != 0 && (rd(ctl0 + DD_CTL_FLUSH) & DD_FLUSH_DSPP) != 0 && now > ref && now - ref > 100000) {
			stuck = true;
			say("colour: the display did not take change %u (flush %#x): left alone from here on\n", changed,
			    rd(ctl0 + DD_CTL_FLUSH));
			goto no;
		}
	}
	if (changed == 0) {
		say("colour: the mixers' colour blocks as they were: %#x and %#x (0: off), first numbers %#x and %#x\n",
		    rd(dspp[0] + DD_PCC), rd(dspp[1] + DD_PCC), rd(dspp[0] + DD_PCC + 0x10), rd(dspp[1] + DD_PCC + 0x10));
	}
	for (unsigned half = 0; half < 2; half++) {
		vm_offset_t block = dspp[half] + DD_PCC;

		for (unsigned i = 0; i < 9 && !neutral; i++) {
			wr(block + DD_PCC_FROM_TO(i % 3, i / 3), pcc[i]);
		}
		wr(block, neutral ? 0u : 1u);
	}
	hakios_barrier();
	/* taken at the start of the next frame the display sends the panel; preserve any pending pipe flush bits */
	wr(ctl0 + DD_CTL_DSPP_FLUSH(0), DD_DSPP_PCC);
	wr(ctl0 + DD_CTL_DSPP_FLUSH(1), DD_DSPP_PCC);
	hakios_display_ctl_flush_or((volatile uint32_t *)(ctl0 + DD_CTL_FLUSH), DD_FLUSH_DSPP | DD_FLUSH_CTL);
	last = now_us();
	shown = !neutral;
	memcpy(set, pcc, sizeof(set));
	changed++;
	if (changed <= 4 || (changed & 63) == 0 || neutral) {
		say("colour: change %u (asked %u times): %s; of 32768: red %u %u %u, green %u %u %u, blue %u %u %u\n", changed, asked,
		    neutral ? "off" : "on", pcc[0], pcc[1], pcc[2], pcc[3], pcc[4], pcc[5], pcc[6], pcc[7], pcc[8]);
	}
	lck_mtx_unlock(&colour_lock);
	return true;
no:
	lck_mtx_unlock(&colour_lock);
	return false;
}
