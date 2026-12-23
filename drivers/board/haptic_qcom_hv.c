/*
 * Qualcomm PMIC High-Voltage Haptics (HAP530_HV rev 5.x, "qcom,hv-haptics") over SPMI.
 *
 * Register layout, HAP530_HV workarounds, and playback sequences follow Qualcomm's
 * drivers/input/misc/qcom-hv-haptics.c (OnePlus SM8850 kernel, PMIH010x@7:
 * HAP_CFG 0x501 @ 0xf000, HAP_PTN 0x501 @ 0xf100, HAP_HBST 0x101 @ 0xf200, hw_type 5).
 *
 * Nothing here is done unless a boot-arg asks for it:
 *
 *   haptic=1   Read-only inspection: locate SPMI channels and ownership, dump HAP_CFG,
 *              HAP_PTN, HAP_HBST, and optional SDAM nominal impedance. Zero PMIC writes.
 *   haptic=2   Configure the HAP530_HV module and play ONE short safe effect (default:
 *              4-cycle FIFO tap [0x7f, 0x7f, 0x7f, 0x7f] at T_LRA = ~30.8 ms, or
 *              haptic_mode=1 for a short DIRECT_PLAY pulse), then stop cleanly and restore.
 *   haptic=3   Configure only (no playback): verify registers read back cleanly.
 *   haptic=4   Same as haptic=2 (one short effect played, matching board/haptic.c).
 *   haptic=5   Configure and serve Darwin's /dev/hakios-haptic (AHSFirmwareReadyNotifier):
 *              short taps via FIFO (2-cycle click, ~15.4 ms) and continuous vibrations
 *              via DIRECT_PLAY (capped at HAPTIC_MAX_MS = 1000 ms, matching board/haptic.c).
 *
 * Optional debug/tuning boot-args:
 *   haptic_mode=0|1   0 (default): FIFO tap; 1: DIRECT_PLAY sine pulse (haptic=2/4).
 *   haptic_vmax=N     Override drive VMAX in mV for haptic=2/4 (clamped to board max).
 *   haptic_ms=N       Override DIRECT_PLAY duration in ms in DIRECT_PLAY mode (10..250 ms, default 60).
 *   haptic_effect=N   For haptic=2/4 FIFO mode: 1=4 samples (~31 ms, effect_0), 2=2 samples (~15 ms, effect_2),
 *                     3=3 samples (~23 ms, effect_3), 4=6 samples (~46 ms, effect_1).
 *   haptic_pattern=1  For haptic=2/4: play a distinct multi-pulse on/off rhythm
 *                     (3 FIFO knocks, 2 DIRECT_PLAY buzzes, 3 FIFO knocks; ~2 s total).
 *   haptic_tap_gain=N Fixed tap scale 1..128 for haptic=5 (0 = follow Darwin loudness).
 *   haptic_settle=N   Frames at 48 kHz to inspect before a tap starts in haptic=5 (default 256).
 *
 * PMIC write safety (matching board/torch.c):
 *   - Every write goes through an explicit allowlist for HAP_CFG and HAP_PTN only.
 *   - HAP_HBST and SDAM are strictly read-only.
 *   - Channel ID in the arbiter's map is re-checked before every transfer.
 *   - Any write failure, unexpected readback, or hardware fault (SC / HPWR_RDY) stops
 *     playback immediately and disables all further writes for the run.
 *   - hakios_haptic_qcom_hv_quiesce() stops SPMI_PLAY, waits for HPWR_DISABLED (spinning),
 *     clears SWR_IGNORE, and restores VMAX_HDRM on exit or panic.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/board/audio.h>
#include <sys/board/input.h>

#include "kernel.h"
#include "board.h"
#include "log.h"

extern void HakiosHapticsReady(void);           /* drivers/iokit/BoardHaptics.cpp */
extern void HakiosHapticsGone(void);

static uint32_t level;
static bool broken, leaving, active_hw, playing_now;
static uint32_t tap_gain;

HAKIOS_DEFINE_SAY(!leaving && ml_get_interrupts_enabled())

#include "mmio.h"
#include "time.h"
#include "spmi.h"

#define wait_ms(ms)             hakios_wait_ms((ms), leaving)

static void
wait_us(unsigned us)
{
	uint64_t end = now_us() + us;

	while (now_us() < end) {
	}
}

/* ---- SPMI peripherals ------------------------------------------------------------------------------ */

struct hv_periph {
	const char *    name;
	uint16_t        id;             /* slave << 8 | peripheral */
	uint16_t        channel;
	bool            found, writable;
	vm_offset_t     write;          /* mapped write channel (only cfg and ptn) */
};

static struct hakios_spmi arb;          /* bus of cfg/ptn/hbst (bus 1 on infiniti) */
static struct hakios_spmi arb_sdam;     /* bus 0 for optional hap_cfg_sdam (read-only) */
static bool arb_mapped, arb_sdam_mapped;

static struct hv_periph p_cfg  = { .name = "HAP_CFG" };
static struct hv_periph p_ptn  = { .name = "HAP_PTN" };
static struct hv_periph p_hbst = { .name = "HAP_HBST" };
static struct hv_periph p_sdam = { .name = "HAP_SDAM" };

static void
spmi_lock(unsigned bus)
{
	if (!leaving) {
		hakios_spmi_lock_bus(bus);
	}
}

static void
spmi_unlock(unsigned bus)
{
	if (!leaving) {
		hakios_spmi_unlock_bus(bus);
	}
}

static const char *
spmi_read_bus(const struct hakios_spmi *bus, const struct hv_periph *p, uint8_t reg, uint8_t *bytes, uint32_t count)
{
	const char *problem = NULL;

	if (!p->found) {
		return "no channel";
	}
	for (int tries = 0; tries < 3; tries++) {
		spmi_lock(bus->bus);
		problem = hakios_spmi_read(hakios_spmi_observer(bus, p->channel), reg, bytes, count);
		spmi_unlock(bus->bus);
		if (problem == NULL || strcmp(problem, SPMI_SAYS_DROPPED) != 0) {
			break;
		}
	}
	return problem;
}

static bool
get_reg(const struct hv_periph *p, uint8_t reg, uint8_t *val)
{
	const struct hakios_spmi *bus = (p == &p_sdam) ? &arb_sdam : &arb;
	const char *problem = spmi_read_bus(bus, p, reg, val, 1);

	if (problem != NULL) {
		say("haptic: %s read 0x%02x failed: %s\n", p->name, reg, problem);
		return false;
	}
	return true;
}

static bool
get_bytes(const struct hv_periph *p, uint8_t reg, uint8_t *buf, uint32_t count)
{
	const struct hakios_spmi *bus = (p == &p_sdam) ? &arb_sdam : &arb;
	const char *problem = spmi_read_bus(bus, p, reg, buf, count);

	if (problem != NULL) {
		say("haptic: %s read 0x%02x (%uB) failed: %s\n", p->name, reg, count, problem);
		return false;
	}
	return true;
}

/* ---- Register definitions (qcom-hv-haptics.c, HAP530_HV) ------------------------------------------- */

/* HAP_CFG (0xf000) */
#define HAP_CFG_REVISION1               0x00
#define HAP_CFG_REVISION2               0x01
#define HAP_CFG_PERPH_TYPE              0x04
#define HAP_CFG_PERPH_SUBTYPE           0x05
#define HAP_CFG_STATUS_DATA_MSB         0x09
#define  AUTO_RES_CAL_DONE_BIT          (1u << 5)
#define  CAL_TLRA_CL_MSB_MASK           0x1fu
#define  FIFO_EMPTY_FLAG_BIT            (1u << 6)
#define  FIFO_FULL_FLAG_BIT             (1u << 5)
#define  FIFO_FILL_MSB_MASK_V5          0x1fu
#define HAP_CFG_STATUS_DATA_LSB         0x0a
#define HAP_CFG_HPWR_INTF               0x0b
#define  HPWR_INTF_STATUS_MASK          0x03u
#define  HPWR_DISABLED                  0x00u
#define  HPWR_READY                     0x03u
#define HAP_CFG_FAULT_STATUS            0x0c
#define  FAULT_SC_BIT                   (1u << 2)
#define  FAULT_AUTO_RES_ERR_BIT         (1u << 1)
#define  FAULT_HPWR_RDY_BIT             (1u << 0)
#define HAP_CFG_HW_CONFIG               0x0d
#define  HV_HAP_DRIVER_BIT              (1u << 1)
#define HAP_CFG_INT_RT_STS              0x10
#define  INT_FIFO_EMPTY_BIT             (1u << 1)

#define HAP_CFG_EN_CTL                  0x46
#define  HAPTICS_EN_BIT                 (1u << 7)
#define HAP_CFG_VMAX                    0x48
#define  VMAX_HV_STEP_MV                50u
#define  VMAX_MV_STEP_MV                32u
#define HAP_CFG_DRV_WF_SEL              0x49
#define  DRV_WF_FMT_BIT                 (1u << 4)
#define  DRV_WF_SEL_MASK                0x03u
#define  WF_SINE                        1u
#define HAP_CFG_AUTO_SHUTDOWN_CFG       0x4a
#define  EN_WFHOLD_FIFO_BIT             (1u << 2)
#define HAP_CFG_TRIG_PRIORITY           0x4b
#define  SWR_IGNORE_BIT                 (1u << 4)
#define HAP_CFG_SPMI_PLAY               0x4c
#define  PLAY_EN_BIT                    (1u << 7)
#define  BRAKE_EN_BIT                   (1u << 3)
#define  PAT_SRC_FIFO                   0u
#define  PAT_SRC_DIRECT_PLAY            1u
#define HAP_CFG_BRAKE_MODE_CFG          0x50
#define  BRAKE_MODE_OL                  0u
#define HAP_CFG_TLRA_OL_HIGH            0x5c
#define HAP_CFG_TLRA_OL_LOW             0x5d
#define  TLRA_STEP_US                   5u
#define HAP_CFG_DRV_DUTY_CFG            0x60
#define HAP_CFG_AUTORES_CFG             0x63
#define  AUTORES_EN_BIT                 (1u << 7)
#define HAP_CFG_FAULT_CLR               0x66
#define  FAULT_CLR_ALL_V5               0x17u   /* SC | AUTO_RES_ERR | HPWR_RDY | ZX_TO */
#define HAP_CFG_VMAX_HDRM               0x67
#define  VMAX_HDRM_STEP_MV              50u
#define  VMAX_HDRM_DEFAULT_MV           1500u
#define HAP_CFG_ZX_SYNC_CFG             0x6f
#define  EN_PDN_ZX_TO_FAULT_BIT         (1u << 2)
#define HAP_CFG_MOD_STATUS_SEL          0x70
#define HAP_CFG_MOD_STATUS_XT           0x71
#define HAP_CFG_CAL_EN                  0x72
#define  CAL_RC_CLK_MASK                0x0cu
#define  CAL_RC_CLK_SHIFT               2u
#define  CAL_RC_CLK_AUTO                1u

/* HAP_PTN (0xf100) */
#define HAP_PTN_REVISION1               0x00
#define HAP_PTN_REVISION2               0x01
#define HAP_PTN_PERPH_TYPE              0x04
#define HAP_PTN_PERPH_SUBTYPE           0x05
#define HAP_PTN_FIFO_READY_STS          0x08
#define HAP_PTN_FIFO_DIN_0              0x20    /* 4-byte burst FIFO write */
#define HAP_PTN_FIFO_PLAY_RATE          0x24
#define  FIFO_PLAY_RATE_MASK            0x0fu
#define  S_PERIOD_T_LRA                 0u
#define HAP_PTN_DIRECT_PLAY             0x26
#define HAP_PTN_FIFO_EMPTY_CFG          0x2a
#define HAP_PTN_FIFO_DIN_1B             0x2c    /* 1-byte FIFO write */
#define HAP_PTN_MEM_OP_ACCESS           0x2d
#define  MEM_FLUSH_RELOAD_BIT           (1u << 0)
#define HAP_PTN_CL_VDRIVE_CTL           0x4a
#define  EN_CL_VDRIVE_BIT               (1u << 7)
#define HAP_PTN_BRAKE_AMP_0             0x70
#define HAP_PTN_MMAP_FIFO               0xa0
#define  MMAP_FIFO_EXIST_BIT            (1u << 7)
#define  HAP530_MMAP_FIFO_LEN_MASK      0x7fu
#define  HAP530_MMAP_FIFO_LEN_LSB       64u

/* HAP_HBST (0xf200, read-only) */
#define HAP_HBST_REVISION1              0x00
#define HAP_HBST_REVISION2              0x01
#define HAP_HBST_STATUS2                0x09    /* logged in OnePlus haptics_enable_play */
#define HAP_HBST_STATUS4                0x0b
#define HAP_HBST_HW_CTRL_FOLLOW         0x41
#define HAP_HBST_VREG_EN                0x46
#define HAP_HBST_CLAMP                  0x70
#define  CLAMP_5V_BIT                   (1u << 0)

/* SDAM (0x09d on bus 0, read-only) */
#define HAP_SDAM_NOMINAL_OHM            0x75    /* 250 mOhm per LSB */
#define HAP_SDAM_DETECTED_OHM           0x76
#define HAP_SDAM_AUTO_BRAKE_DONE        0x7e

/* Status selector values for HAP_CFG_MOD_STATUS_XT/SEL */
#define STS_CAL_TLRA_CL                 0x0000u
#define STS_LAST_GOOD_TLRA_CL           0x0003u
#define STS_HAP_DRV                     0x0005u
#define STS_FIFO_REAL_TIME              0x8005u

#define HAPTIC_MAX_MS                   1000u
#define VMAX_SETTLE_TRIES               10u

/* Strict write allowlists */
static const uint8_t cfg_writable[] = {
	HAP_CFG_EN_CTL, HAP_CFG_VMAX, HAP_CFG_DRV_WF_SEL, HAP_CFG_AUTO_SHUTDOWN_CFG,
	HAP_CFG_TRIG_PRIORITY, HAP_CFG_SPMI_PLAY, HAP_CFG_BRAKE_MODE_CFG,
	HAP_CFG_TLRA_OL_HIGH, HAP_CFG_TLRA_OL_LOW, HAP_CFG_DRV_DUTY_CFG,
	HAP_CFG_AUTORES_CFG, HAP_CFG_FAULT_CLR, HAP_CFG_VMAX_HDRM,
	HAP_CFG_ZX_SYNC_CFG, HAP_CFG_MOD_STATUS_SEL, HAP_CFG_MOD_STATUS_XT, HAP_CFG_CAL_EN,
};

static const uint8_t ptn_writable[] = {
	HAP_PTN_FIFO_DIN_0, HAP_PTN_FIFO_PLAY_RATE, HAP_PTN_DIRECT_PLAY,
	HAP_PTN_FIFO_EMPTY_CFG, HAP_PTN_FIFO_DIN_1B, HAP_PTN_MEM_OP_ACCESS,
	HAP_PTN_CL_VDRIVE_CTL, HAP_PTN_MMAP_FIFO,
};

static uint16_t cfg_rev, ptn_rev, hbst_rev;
static uint32_t nominal_ohm = 9;        /* default 9 ohm (0816 LRA), updated from SDAM if present */
static uint32_t active_t_lra_us;
static uint32_t max_vmax_mv = 3600;
static uint32_t last_vmax_mv = UINT32_MAX;
static bool is_hv_driver = true;
static bool clamp_at_5v;

static const uint8_t cfg_saved_regs[] = {
	HAP_CFG_DRV_WF_SEL, HAP_CFG_BRAKE_MODE_CFG, HAP_CFG_AUTO_SHUTDOWN_CFG,
	HAP_CFG_AUTORES_CFG, HAP_CFG_DRV_DUTY_CFG, HAP_CFG_CAL_EN,
	HAP_CFG_TLRA_OL_HIGH, HAP_CFG_TLRA_OL_LOW, HAP_CFG_VMAX,
	HAP_CFG_VMAX_HDRM, HAP_CFG_TRIG_PRIORITY, HAP_CFG_ZX_SYNC_CFG,
};
static const uint8_t ptn_saved_regs[] = {
	HAP_PTN_CL_VDRIVE_CTL, HAP_PTN_FIFO_PLAY_RATE,
	HAP_PTN_FIFO_EMPTY_CFG, HAP_PTN_DIRECT_PLAY,
};
static uint8_t cfg_saved_vals[sizeof(cfg_saved_regs)];
static uint8_t ptn_saved_vals[sizeof(ptn_saved_regs)];
static uint8_t saved_en_ctl, saved_mmap_fifo;
static bool hw_saved, mmap_fifo_changed;

static void
give_up(const char *why)
{
	if (!broken) {
		broken = true;
		say("haptic: %s: stopping playback and disabling further PMIC writes for this run\n", why);
	}
	/* Best-effort immediate stop of SPMI_PLAY (single safe write of 0x00) */
	if (p_cfg.writable && p_cfg.write != 0 &&
	    SPMI_ID_OF(hakios_spmi_channel_map(&arb, p_cfg.channel)) == p_cfg.id) {
		spmi_lock(arb.bus);
		(void)hakios_spmi_write(p_cfg.write, HAP_CFG_SPMI_PLAY, 0x00);
		spmi_unlock(arb.bus);
		playing_now = false;
	}
}

static bool
reg_allowed(const struct hv_periph *p, uint8_t reg)
{
	const uint8_t *list;
	size_t n;

	if (p == &p_cfg) {
		list = cfg_writable;
		n = sizeof(cfg_writable);
	} else if (p == &p_ptn) {
		list = ptn_writable;
		n = sizeof(ptn_writable);
	} else {
		return false;
	}
	for (size_t i = 0; i < n; i++) {
		if (list[i] == reg) {
			return true;
		}
	}
	return false;
}

static const char *
send_bytes_raw(const struct hv_periph *p, uint8_t reg, const uint8_t *buf, uint32_t count)
{
	const char *problem = NULL;

	if (!p->writable || p->write == 0 || p->id == 0) {
		return "peripheral not writable";
	}
	if (SPMI_ID_OF(hakios_spmi_channel_map(&arb, p->channel)) != p->id) {
		return "arbiter channel map changed";
	}
	for (int tries = 0; tries < 3; tries++) {
		spmi_lock(arb.bus);
		if (count == 1) {
			problem = hakios_spmi_write(p->write, reg, buf[0]);
		} else {
			problem = hakios_spmi_write_bytes(p->write, reg, buf, count);
		}
		spmi_unlock(arb.bus);
		if (problem == NULL || strcmp(problem, SPMI_SAYS_DROPPED) != 0) {
			break;
		}
	}
	return problem;
}

static bool
put_reg_nocheck(const struct hv_periph *p, uint8_t reg, uint8_t val)
{
	const char *problem;

	if (broken || !reg_allowed(p, reg)) {
		if (!broken) {
			say("haptic: refused write to %s 0x%02x\n", p->name, reg);
			give_up("disallowed register write");
		}
		return false;
	}
	problem = send_bytes_raw(p, reg, &val, 1);
	if (problem != NULL) {
		say("haptic: %s 0x%02x <- 0x%02x failed: %s\n", p->name, reg, val, problem);
		give_up("SPMI write failed");
		return false;
	}
	return true;
}

static bool
put_reg(const struct hv_periph *p, uint8_t reg, uint8_t val)
{
	uint8_t back = 0xff;

	if (!put_reg_nocheck(p, reg, val)) {
		return false;
	}
	if (!get_reg(p, reg, &back)) {
		give_up("readback failed");
		return false;
	}
	if (back != val) {
		say("haptic: %s 0x%02x <- 0x%02x, reads back 0x%02x\n", p->name, reg, val, back);
		give_up("register did not read back as written");
		return false;
	}
	return true;
}

static bool
put_bits(const struct hv_periph *p, uint8_t reg, uint8_t mask, uint8_t val)
{
	uint8_t cur = 0, next;

	if (!get_reg(p, reg, &cur)) {
		give_up("masked write read failed");
		return false;
	}
	next = (uint8_t)((cur & ~mask) | (val & mask));
	return next == cur || put_reg(p, reg, next);
}

static bool
put_fifo4(const uint8_t data[4])
{
	const char *problem;

	if (broken) {
		return false;
	}
	problem = send_bytes_raw(&p_ptn, HAP_PTN_FIFO_DIN_0, data, 4);
	if (problem != NULL) {
		say("haptic: HAP_PTN FIFO_DIN 4B write failed: %s\n", problem);
		give_up("FIFO write failed");
		return false;
	}
	return true;
}

/* ---- Channel discovery and read-only inspection ---------------------------------------------------- */

static void
find_periph(const struct hakios_spmi *bus, struct hv_periph *p, bool map_write)
{
	bool ours = false;
	int ch;

	if (p->id == 0) {
		return;
	}
	ch = hakios_spmi_find(bus, p->id, &ours);
	if (ch < 0) {
		say("haptic: %s (PPID 0x%03x): no SPMI channel found\n", p->name, p->id);
		return;
	}
	p->found = true;
	p->channel = (uint16_t)ch;
	p->writable = ours;
	if (map_write && ours) {
		p->write = hakios_spmi_map_write(bus, p->channel);
	}
	say("haptic: %s (PPID 0x%03x): bus %u ch %u (global %u), owner EE %u%s\n",
	    p->name, p->id,
	    bus == &arb_sdam ? 0u : (hakios_board()->haptic_hv.spmi_bus_set ? hakios_board()->haptic_hv.spmi_bus : hakios_board()->spmi.bus),
	    p->channel, bus->first + p->channel, hakios_spmi_channel_owner(bus, p->channel),
	    ours ? " (writable)" : " (read-only)");
}

static void
dump_range(const struct hv_periph *p, uint8_t start, uint8_t end_excl)
{
	uint8_t r[8];
	char line[160];

	for (unsigned base = start; base < end_excl; base += 0x10) {
		int n = snprintf(line, sizeof(line), "haptic: %s 0x%02x:", p->name, base);

		for (unsigned off = 0; off < 0x10; off += 8) {
			if (!get_bytes(p, (uint8_t)(base + off), r, 8)) {
				n += snprintf(line + n, sizeof(line) - (size_t)n, " (err)");
				continue;
			}
			for (unsigned j = 0; j < 8; j++) {
				n += snprintf(line + n, sizeof(line) - (size_t)n, " %02x", r[j]);
			}
		}
		say("%s\n", line);
	}
}

/* 100% read-only inspection (zero writes to any PMIC peripheral) */
static bool
inspect_readonly(void)
{
	uint8_t b[8] = { 0 };
	uint8_t hpwr = 0, fault = 0, hwcfg = 0, en = 0, vmax = 0, hdrm = 0, wf = 0, spmi_play = 0;
	uint8_t tlra[2] = { 0 }, duty = 0, autores = 0, cal_en = 0, zx = 0, mmap_fifo = 0, cl_vdrv = 0;
	uint8_t hbst_st2 = 0, hbst_st4 = 0, hbst_fol = 0, hbst_en = 0, hbst_cl = 0;

	if (!p_cfg.found || !p_ptn.found) {
		say("haptic: missing HAP_CFG or HAP_PTN channel\n");
		return false;
	}
	if (!get_bytes(&p_cfg, HAP_CFG_REVISION1, b, 6)) {
		return false;
	}
	cfg_rev = (uint16_t)(b[1] << 8 | b[0]);
	say("haptic: HAP_CFG rev 0x%04x, type 0x%02x, subtype 0x%02x\n", cfg_rev, b[4], b[5]);

	if (!get_bytes(&p_ptn, HAP_PTN_REVISION1, b, 6)) {
		return false;
	}
	ptn_rev = (uint16_t)(b[1] << 8 | b[0]);
	say("haptic: HAP_PTN rev 0x%04x, type 0x%02x, subtype 0x%02x\n", ptn_rev, b[4], b[5]);

	if (p_hbst.found && get_bytes(&p_hbst, HAP_HBST_REVISION1, b, 6)) {
		hbst_rev = (uint16_t)(b[1] << 8 | b[0]);
		(void)get_reg(&p_hbst, HAP_HBST_STATUS2, &hbst_st2);
		(void)get_reg(&p_hbst, HAP_HBST_STATUS4, &hbst_st4);
		(void)get_reg(&p_hbst, HAP_HBST_HW_CTRL_FOLLOW, &hbst_fol);
		(void)get_reg(&p_hbst, HAP_HBST_VREG_EN, &hbst_en);
		(void)get_reg(&p_hbst, HAP_HBST_CLAMP, &hbst_cl);
		clamp_at_5v = (hbst_cl & CLAMP_5V_BIT) != 0;
		say("haptic: HAP_HBST rev 0x%04x (type 0x%02x sub 0x%02x): st2=0x%02x st4=0x%02x follow=0x%02x vreg_en=0x%02x clamp=0x%02x\n",
		    hbst_rev, b[4], b[5], hbst_st2, hbst_st4, hbst_fol, hbst_en, hbst_cl);
	}

	if (p_sdam.found) {
		uint8_t s_nom = 0, s_det = 0, s_brk = 0;

		if (get_reg(&p_sdam, HAP_SDAM_NOMINAL_OHM, &s_nom) &&
		    get_reg(&p_sdam, HAP_SDAM_DETECTED_OHM, &s_det) &&
		    get_reg(&p_sdam, HAP_SDAM_AUTO_BRAKE_DONE, &s_brk)) {
			uint32_t mohm = (uint32_t)s_nom * 250u;
			if (mohm >= 1000u) {
				nominal_ohm = mohm / 1000u;
			}
			say("haptic: SDAM 0x%03x: nominal_ohm=%u (%u mOhm, raw 0x%02x), detected_raw=0x%02x, auto_brake_done=0x%02x\n",
			    p_sdam.id, nominal_ohm, mohm, s_nom, s_det, s_brk);
		}
	}

	(void)get_reg(&p_cfg, HAP_CFG_HPWR_INTF, &hpwr);
	(void)get_reg(&p_cfg, HAP_CFG_FAULT_STATUS, &fault);
	(void)get_reg(&p_cfg, HAP_CFG_HW_CONFIG, &hwcfg);
	(void)get_reg(&p_cfg, HAP_CFG_EN_CTL, &en);
	(void)get_reg(&p_cfg, HAP_CFG_VMAX, &vmax);
	(void)get_reg(&p_cfg, HAP_CFG_VMAX_HDRM, &hdrm);
	(void)get_reg(&p_cfg, HAP_CFG_DRV_WF_SEL, &wf);
	(void)get_reg(&p_cfg, HAP_CFG_SPMI_PLAY, &spmi_play);
	(void)get_bytes(&p_cfg, HAP_CFG_TLRA_OL_HIGH, tlra, 2);
	(void)get_reg(&p_cfg, HAP_CFG_DRV_DUTY_CFG, &duty);
	(void)get_reg(&p_cfg, HAP_CFG_AUTORES_CFG, &autores);
	(void)get_reg(&p_cfg, HAP_CFG_CAL_EN, &cal_en);
	(void)get_reg(&p_cfg, HAP_CFG_ZX_SYNC_CFG, &zx);
	(void)get_reg(&p_ptn, HAP_PTN_MMAP_FIFO, &mmap_fifo);
	(void)get_reg(&p_ptn, HAP_PTN_CL_VDRIVE_CTL, &cl_vdrv);

	is_hv_driver = (hwcfg & HV_HAP_DRIVER_BIT) != 0;
	uint32_t step = is_hv_driver ? VMAX_HV_STEP_MV : VMAX_MV_STEP_MV;
	uint32_t tlra_us = (uint32_t)(((tlra[0] & 0x0fu) << 8) | tlra[1]) * TLRA_STEP_US;

	say("haptic: state: EN=0x%02x HWCFG=0x%02x(%s) HPWR=0x%02x FAULT=0x%02x VMAX=0x%02x(%u mV) HDRM=0x%02x(%u mV)\n",
	    en, hwcfg, is_hv_driver ? "HV-50mV" : "MV-32mV", hpwr, fault, vmax, (unsigned)vmax * step,
	    hdrm, (unsigned)(hdrm & 0x7fu) * VMAX_HDRM_STEP_MV);
	say("haptic: state: WF=0x%02x PLAY=0x%02x TLRA_OL=%u us (0x%02x%02x) DUTY=0x%02x AUTORES=0x%02x CAL_EN=0x%02x ZX=0x%02x\n",
	    wf, spmi_play, tlra_us, tlra[0], tlra[1], duty, autores, cal_en, zx);
	say("haptic: state: PTN MMAP_FIFO=0x%02x (%s, %uB) CL_VDRIVE_CTL=0x%02x\n",
	    mmap_fifo, (mmap_fifo & MMAP_FIFO_EXIST_BIT) ? "enabled" : "off",
	    (mmap_fifo & MMAP_FIFO_EXIST_BIT) ? ((unsigned)(mmap_fifo & HAP530_MMAP_FIFO_LEN_MASK) + 1u) * HAP530_MMAP_FIFO_LEN_LSB : 0u,
	    cl_vdrv);

	if (level == 1) {
		dump_range(&p_cfg, 0x00, 0x80);
		dump_range(&p_ptn, 0x00, 0x60);
		dump_range(&p_ptn, 0x70, 0xb0);
		if (p_hbst.found) {
			dump_range(&p_hbst, 0x00, 0x80);
		}
	}
	return true;
}

/* ---- HAP530_HV hardware operations ----------------------------------------------------------------- */

static bool
get_status_data(uint16_t sel, uint8_t data[2])
{
	if (!put_reg(&p_cfg, HAP_CFG_MOD_STATUS_XT, (uint8_t)(sel >> 8)) ||
	    !put_reg(&p_cfg, HAP_CFG_MOD_STATUS_SEL, (uint8_t)(sel & 0xff))) {
		return false;
	}
	return get_bytes(&p_cfg, HAP_CFG_STATUS_DATA_MSB, data, 2);
}

static bool
clear_faults(void)
{
	return put_reg_nocheck(&p_cfg, HAP_CFG_FAULT_CLR, FAULT_CLR_ALL_V5);
}

static bool
healthy(const char *when)
{
	uint8_t fault = 0;

	if (!get_reg(&p_cfg, HAP_CFG_FAULT_STATUS, &fault)) {
		give_up("cannot read FAULT_STATUS");
		return false;
	}
	if (fault & (FAULT_SC_BIT | FAULT_HPWR_RDY_BIT)) {
		say("haptic: %s: FAULT_STATUS=0x%02x:%s%s%s\n", when, fault,
		    (fault & FAULT_SC_BIT) ? " SHORT_CIRCUIT" : "",
		    (fault & FAULT_HPWR_RDY_BIT) ? " HPWR_RDY_FAULT" : "",
		    (fault & FAULT_AUTO_RES_ERR_BIT) ? " AUTO_RES_ERR" : "");
		give_up("hardware fault");
		return false;
	}
	return true;
}

static bool
module_enable(bool enable)
{
	if (!enable) {
		last_vmax_mv = UINT32_MAX;
	}
	if (enable) {
		/* HAP530_HV: 500 us pre-delay avoids VNDRV overshoot and HW debounce */
		wait_us(500);
	}
	return put_reg(&p_cfg, HAP_CFG_EN_CTL, enable ? HAPTICS_EN_BIT : 0x00);
}

static bool
check_hpwr_status(void)
{
	uint8_t val = 0;

	for (unsigned i = 0; i < VMAX_SETTLE_TRIES; i++) {
		if (!get_reg(&p_cfg, HAP_CFG_HPWR_INTF, &val)) {
			return false;
		}
		val &= HPWR_INTF_STATUS_MASK;
		if (val == HPWR_DISABLED || val == HPWR_READY) {
			/* DISCHARGE_VNDRV_LDO WA on HAP530_HV */
			wait_us(500);
			return true;
		}
		wait_ms(1);
	}
	say("haptic: HPWR_INTF stuck at 0x%02x after VMAX update, toggling HAPTICS_EN\n", val);
	wait_us(100);
	if (!module_enable(false) || !module_enable(true)) {
		return false;
	}
	return false;
}

static bool
set_vmax_hdrm_mv(uint32_t hdrm_mv)
{
	uint8_t val = (uint8_t)(hdrm_mv / VMAX_HDRM_STEP_MV);

	return put_reg(&p_cfg, HAP_CFG_VMAX_HDRM, val);
}

/* Full HAP530_HV VMAX update sequence (qcom-hv-haptics.c haptics_set_vmax_mv) */
static bool
set_vmax_mv(uint32_t vmax_mv)
{
	uint32_t hdrm_mv, step;
	uint8_t cl_vdrv = 0, vmax_code;

	if (vmax_mv > max_vmax_mv) {
		vmax_mv = max_vmax_mv;
	}
	if (clamp_at_5v && vmax_mv > 5000u) {
		vmax_mv = 5000u;
	}

	if (nominal_ohm >= 15u && vmax_mv > 4500u) {
		hdrm_mv = 1000u;
	} else if (nominal_ohm < 15u && vmax_mv > 7000u) {
		hdrm_mv = 1500u;
	} else if (nominal_ohm < 15u && vmax_mv > 3500u) {
		hdrm_mv = 1000u;
	} else {
		hdrm_mv = 500u;
	}

	if (!set_vmax_hdrm_mv(hdrm_mv)) {
		return false;
	}

	step = is_hv_driver ? VMAX_HV_STEP_MV : VMAX_MV_STEP_MV;
	vmax_code = (uint8_t)(vmax_mv / step);
	if (last_vmax_mv == (uint32_t)vmax_code * step) {
		return true;
	}

	/* HAP530_HV: mask ZX_TO_FAULT and temporarily disable CL_VDRIVE around VMAX write */
	uint8_t zx_orig = 0, zx_masked;
	if (!get_reg(&p_cfg, HAP_CFG_ZX_SYNC_CFG, &zx_orig)) {
		return false;
	}
	zx_masked = (uint8_t)(zx_orig | EN_PDN_ZX_TO_FAULT_BIT);
	if (!put_reg(&p_cfg, HAP_CFG_ZX_SYNC_CFG, zx_masked)) {
		return false;
	}
	if (!get_reg(&p_ptn, HAP_PTN_CL_VDRIVE_CTL, &cl_vdrv)) {
		(void)send_bytes_raw(&p_cfg, HAP_CFG_ZX_SYNC_CFG, &zx_orig, 1);
		return false;
	}
	if (!put_bits(&p_ptn, HAP_PTN_CL_VDRIVE_CTL, EN_CL_VDRIVE_BIT, 0)) {
		(void)send_bytes_raw(&p_cfg, HAP_CFG_ZX_SYNC_CFG, &zx_orig, 1);
		return false;
	}
	if (!clear_faults()) {
		(void)send_bytes_raw(&p_cfg, HAP_CFG_ZX_SYNC_CFG, &zx_orig, 1);
		(void)send_bytes_raw(&p_ptn, HAP_PTN_CL_VDRIVE_CTL, &cl_vdrv, 1);
		return false;
	}

	last_vmax_mv = UINT32_MAX;
	if (!put_reg(&p_cfg, HAP_CFG_VMAX, vmax_code)) {
		(void)send_bytes_raw(&p_cfg, HAP_CFG_ZX_SYNC_CFG, &zx_orig, 1);
		(void)send_bytes_raw(&p_ptn, HAP_PTN_CL_VDRIVE_CTL, &cl_vdrv, 1);
		return false;
	}
	if (!check_hpwr_status()) {
		(void)send_bytes_raw(&p_cfg, HAP_CFG_ZX_SYNC_CFG, &zx_orig, 1);
		(void)send_bytes_raw(&p_ptn, HAP_PTN_CL_VDRIVE_CTL, &cl_vdrv, 1);
		return false;
	}

	if (!put_reg(&p_cfg, HAP_CFG_ZX_SYNC_CFG, zx_orig)) {
		(void)send_bytes_raw(&p_ptn, HAP_PTN_CL_VDRIVE_CTL, &cl_vdrv, 1);
		return false;
	}
	if (!put_reg(&p_ptn, HAP_PTN_CL_VDRIVE_CTL, cl_vdrv)) {
		return false;
	}
	last_vmax_mv = (uint32_t)vmax_code * step;
	return true;
}

static bool
wait_hpwr_disabled(unsigned timeout_ms)
{
	uint64_t end = now_us() + (uint64_t)timeout_ms * 1000ull;
	uint8_t val = 0xff;

	for (;;) {
		if (!get_reg(&p_cfg, HAP_CFG_HPWR_INTF, &val)) {
			return false;
		}
		if ((val & HPWR_INTF_STATUS_MASK) == HPWR_DISABLED) {
			/* DISCHARGE_VNDRV_LDO WA on HAP530_HV */
			wait_us(500);
			return true;
		}
		if (now_us() >= end) {
			say("haptic: HPWR_INTF still 0x%02x after %u ms\n", val, timeout_ms);
			return false;
		}
		if (leaving) {
			wait_us(500);
		} else {
			wait_ms(2);
		}
	}
}

static bool
stop_play(uint8_t src)
{
	bool ok = put_reg(&p_cfg, HAP_CFG_SPMI_PLAY, src & 0x07u);

	playing_now = false;
	if (ok) {
		if (!wait_hpwr_disabled(50)) {
			/* Match qcom-hv-haptics.c recovery: toggle HAPTICS_EN */
			wait_us(100);
			(void)module_enable(false);
			(void)module_enable(true);
		}
	}
	(void)set_vmax_hdrm_mv(VMAX_HDRM_DEFAULT_MV);
	(void)put_bits(&p_cfg, HAP_CFG_TRIG_PRIORITY, SWR_IGNORE_BIT, 0);
	return ok;
}

static void
restore_hw(void)
{
	bool all_ok = true;

	last_vmax_mv = UINT32_MAX;
	if (!arb_mapped || !p_cfg.writable || p_cfg.write == 0) {
		active_hw = false;
		return;
	}
	if (SPMI_ID_OF(hakios_spmi_channel_map(&arb, p_cfg.channel)) == p_cfg.id) {
		uint8_t zero = 0x00;
		bool ptn_ok = p_ptn.writable && p_ptn.write != 0 &&
		    SPMI_ID_OF(hakios_spmi_channel_map(&arb, p_ptn.channel)) == p_ptn.id;

		if (send_bytes_raw(&p_cfg, HAP_CFG_SPMI_PLAY, &zero, 1) != NULL) {
			all_ok = false;
		}
		playing_now = false;
		(void)wait_hpwr_disabled(20);
		if (mmap_fifo_changed) {
			if (ptn_ok && send_bytes_raw(&p_ptn, HAP_PTN_MMAP_FIFO, &saved_mmap_fifo, 1) == NULL) {
				mmap_fifo_changed = false;
			} else {
				all_ok = false;
			}
		}
		if (hw_saved) {
			if (ptn_ok) {
				for (size_t i = 0; i < sizeof(ptn_saved_regs); i++) {
					if (send_bytes_raw(&p_ptn, ptn_saved_regs[i], &ptn_saved_vals[i], 1) != NULL) {
						all_ok = false;
					}
				}
			} else {
				all_ok = false;
			}
			for (size_t i = 0; i < sizeof(cfg_saved_regs); i++) {
				if (send_bytes_raw(&p_cfg, cfg_saved_regs[i], &cfg_saved_vals[i], 1) != NULL) {
					all_ok = false;
				}
			}
			if (saved_en_ctl & HAPTICS_EN_BIT) {
				wait_us(500);
			}
			if (send_bytes_raw(&p_cfg, HAP_CFG_EN_CTL, &saved_en_ctl, 1) != NULL) {
				all_ok = false;
			}
		} else {
			uint8_t prio = 0;
			uint8_t hdrm = (uint8_t)(VMAX_HDRM_DEFAULT_MV / VMAX_HDRM_STEP_MV);

			if (get_reg(&p_cfg, HAP_CFG_TRIG_PRIORITY, &prio) && (prio & SWR_IGNORE_BIT) != 0) {
				prio = (uint8_t)(prio & ~SWR_IGNORE_BIT);
				if (send_bytes_raw(&p_cfg, HAP_CFG_TRIG_PRIORITY, &prio, 1) != NULL) {
					all_ok = false;
				}
			}
			if (send_bytes_raw(&p_cfg, HAP_CFG_VMAX_HDRM, &hdrm, 1) != NULL) {
				all_ok = false;
			}
		}
	} else {
		all_ok = false;
	}
	if (all_ok) {
		active_hw = false;
		hw_saved = false;
		mmap_fifo_changed = false;
	}
}

static bool
configure_hw(void)
{
	const struct hakios_board *b = hakios_board();
	uint8_t en = 0, cal_en = 0, mmap_fifo = 0;
	uint8_t sts_cal[2] = { 0 }, sts_last[2] = { 0 };
	uint32_t nominal_tlra = b->haptic_hv.lra_period_us;
	uint32_t tlra_us = nominal_tlra;

	if ((cfg_rev >> 8) != 5 || (ptn_rev >> 8) != 5) {
		say("haptic: unsupported revision HAP_CFG=0x%04x HAP_PTN=0x%04x (expected HAP530_HV rev 5.x)\n",
		    cfg_rev, ptn_rev);
		return false;
	}
	if (!p_cfg.writable || p_cfg.write == 0 || !p_ptn.writable || p_ptn.write == 0) {
		say("haptic: HAP_CFG or HAP_PTN channel is not writable by EE %u\n", arb.system);
		return false;
	}

	max_vmax_mv = b->haptic_hv.tap_vmax_mv ? b->haptic_hv.tap_vmax_mv : b->haptic_hv.vmax_mv;
	if (max_vmax_mv > 5000u) {
		max_vmax_mv = 5000u;    /* conservative safety ceiling */
	}

	/* Snapshot every register we may modify so partial failure or quiesce restores firmware state. */
	if (!get_reg(&p_cfg, HAP_CFG_EN_CTL, &en) || !get_reg(&p_ptn, HAP_PTN_MMAP_FIFO, &mmap_fifo)) {
		return false;
	}
	saved_en_ctl = en;
	saved_mmap_fifo = mmap_fifo;
	for (size_t i = 0; i < sizeof(cfg_saved_regs); i++) {
		if (!get_reg(&p_cfg, cfg_saved_regs[i], &cfg_saved_vals[i])) {
			return false;
		}
	}
	for (size_t i = 0; i < sizeof(ptn_saved_regs); i++) {
		if (!get_reg(&p_ptn, ptn_saved_regs[i], &ptn_saved_vals[i])) {
			return false;
		}
	}
	hw_saved = true;
	mmap_fifo_changed = false;

	/* Ensure module is enabled */
	if (!(en & HAPTICS_EN_BIT)) {
		say("haptic: enabling HAP_CFG_EN_CTL (was 0x%02x)\n", en);
		if (!module_enable(true)) {
			restore_hw();
			return false;
		}
	}
	active_hw = true;

	/* Configure waveform shape (sine, 2's complement), brake (open-loop sine), disable WF_HOLD_FIFO */
	if (!put_bits(&p_cfg, HAP_CFG_DRV_WF_SEL, DRV_WF_SEL_MASK | DRV_WF_FMT_BIT, WF_SINE) ||
	    !put_bits(&p_cfg, HAP_CFG_BRAKE_MODE_CFG, 0xcfu, (BRAKE_MODE_OL << 6) | WF_SINE) ||
	    !put_bits(&p_cfg, HAP_CFG_AUTO_SHUTDOWN_CFG, EN_WFHOLD_FIFO_BIT, 0) ||
	    !put_reg(&p_cfg, HAP_CFG_AUTORES_CFG, 0x32) ||
	    !put_reg(&p_cfg, HAP_CFG_DRV_DUTY_CFG, 0x56)) {
		restore_hw();
		return false;
	}

	/* Read close-loop LRA period if UEFI/AOP already calibrated it, otherwise keep nominal DT period */
	if (put_bits(&p_cfg, HAP_CFG_CAL_EN, CAL_RC_CLK_MASK, CAL_RC_CLK_AUTO << CAL_RC_CLK_SHIFT) &&
	    get_reg(&p_cfg, HAP_CFG_CAL_EN, &cal_en) &&
	    ((cal_en & CAL_RC_CLK_MASK) >> CAL_RC_CLK_SHIFT) == CAL_RC_CLK_AUTO &&
	    get_status_data(STS_CAL_TLRA_CL, sts_cal) &&
	    (sts_cal[0] & AUTO_RES_CAL_DONE_BIT) != 0 &&
	    get_status_data(STS_LAST_GOOD_TLRA_CL, sts_last)) {
		uint32_t cal_val = ((uint32_t)(sts_cal[0] & CAL_TLRA_CL_MSB_MASK) << 8) | sts_cal[1];
		uint32_t last_val = ((uint32_t)(sts_last[0] & CAL_TLRA_CL_MSB_MASK) << 8) | sts_last[1];

		if (cal_val != 0 && last_val != 0) {
			/* TLRA_AUTO_RES(us) = LAST_GOOD^2 * 833333 ps / CAL_TLRA / 1e6 */
			uint64_t tmp = (uint64_t)last_val * (uint64_t)last_val * 833333ull;
			uint32_t cl_us = (uint32_t)((tmp / cal_val) / 1000000ull);
			uint32_t diff = cl_us > nominal_tlra ? cl_us - nominal_tlra : nominal_tlra - cl_us;

			if (diff * 100u <= nominal_tlra * 20u) {
				tlra_us = cl_us;
				say("haptic: calibrated CL_TLRA=%u us (OL=%u us, last_good=0x%x, cal=0x%x)\n",
				    cl_us, nominal_tlra, last_val, cal_val);
			}
		}
	}

	active_t_lra_us = tlra_us;
	uint32_t tlra_code = tlra_us / TLRA_STEP_US;
	if (!put_reg(&p_cfg, HAP_CFG_TLRA_OL_HIGH, (uint8_t)((tlra_code >> 8) & 0x0fu)) ||
	    !put_reg(&p_cfg, HAP_CFG_TLRA_OL_LOW, (uint8_t)(tlra_code & 0xffu))) {
		restore_hw();
		return false;
	}

	/* Ensure FIFO memory partition is enabled (if UEFI left it off, allocate 1024 bytes) */
	if (!(mmap_fifo & MMAP_FIFO_EXIST_BIT)) {
		uint8_t val = MMAP_FIFO_EXIST_BIT | ((1024u / HAP530_MMAP_FIFO_LEN_LSB) - 1u);

		say("haptic: configuring PTN MMAP_FIFO <- 0x%02x (1024B)\n", val);
		mmap_fifo_changed = true;
		if (!put_reg(&p_ptn, HAP_PTN_MMAP_FIFO, val)) {
			restore_hw();
			return false;
		}
	}

	/* Initial VMAX = nominal steady VMAX, then restore headroom to 1500 mV */
	last_vmax_mv = UINT32_MAX;
	if (!set_vmax_mv(b->haptic_hv.vmax_mv) || !set_vmax_hdrm_mv(VMAX_HDRM_DEFAULT_MV)) {
		restore_hw();
		return false;
	}
	if (!healthy("after configure")) {
		restore_hw();
		return false;
	}
	return true;
}

/* ---- FIFO short tap & DIRECT_PLAY playback --------------------------------------------------------- */

static bool
play_fifo_samples(const uint8_t *samples, unsigned count, uint32_t vmax_mv, bool wait_done)
{
	uint8_t fifo_sts[2] = { 0 }, pre_sts[2] = { 0 }, hbst_st2 = 0, hpwr = 0, int_rt = 0;

	if (count == 0 || count > 16 || broken) {
		return false;
	}
	if (!healthy("before FIFO play")) {
		return false;
	}
	if (!put_bits(&p_cfg, HAP_CFG_TRIG_PRIORITY, SWR_IGNORE_BIT, SWR_IGNORE_BIT) ||
	    !set_vmax_mv(vmax_mv) ||
	    !put_bits(&p_cfg, HAP_CFG_AUTORES_CFG, AUTORES_EN_BIT, 0) ||
	    !put_bits(&p_ptn, HAP_PTN_FIFO_PLAY_RATE, FIFO_PLAY_RATE_MASK, S_PERIOD_T_LRA) ||
	    !put_reg_nocheck(&p_ptn, HAP_PTN_MEM_OP_ACCESS, MEM_FLUSH_RELOAD_BIT) ||
	    !put_reg_nocheck(&p_ptn, HAP_PTN_MEM_OP_ACCESS, 0x00)) {
		(void)put_bits(&p_cfg, HAP_CFG_TRIG_PRIORITY, SWR_IGNORE_BIT, 0);
		return false;
	}

	/*
	 * Load samples in 4-byte bursts to FIFO_DIN_0, zero-padding any tail.
	 * On HAP530_HV, FIFO playback will not start if fewer than 4 bytes are queued
	 * (observed: 2 bytes via FIFO_DIN_1B stays at fill 2->2 with HPWR=0x00).
	 */
	unsigned off = 0;
	while (off < count) {
		uint8_t blk[4] = { 0, 0, 0, 0 };
		unsigned n = count - off;
		if (n > 4) {
			n = 4;
		}
		memcpy(blk, samples + off, n);
		if (!put_fifo4(blk)) {
			(void)put_bits(&p_cfg, HAP_CFG_TRIG_PRIORITY, SWR_IGNORE_BIT, 0);
			return false;
		}
		off += n;
	}

	if (!put_reg(&p_ptn, HAP_PTN_FIFO_EMPTY_CFG, 0x00) || !clear_faults()) {
		(void)put_bits(&p_cfg, HAP_CFG_TRIG_PRIORITY, SWR_IGNORE_BIT, 0);
		return false;
	}

	unsigned pre_fill = 0;
	if (wait_done && get_status_data(STS_FIFO_REAL_TIME, pre_sts)) {
		pre_fill = ((unsigned)(pre_sts[0] & FIFO_FILL_MSB_MASK_V5) << 8) | pre_sts[1];
	}

	/* Start FIFO playback (brake disabled, matching OnePlus predefined effects) */
	if (!put_reg(&p_cfg, HAP_CFG_SPMI_PLAY, PLAY_EN_BIT | PAT_SRC_FIFO)) {
		(void)stop_play(PAT_SRC_FIFO);
		return false;
	}
	playing_now = true;

	if (!wait_done) {
		return true;
	}

	uint64_t began = now_us();
	uint64_t deadline = began + 250000ull; /* 250 ms hard ceiling */
	unsigned end_fill = pre_fill;

	wait_ms(2);
	if (p_hbst.found) {
		(void)get_reg(&p_hbst, HAP_HBST_STATUS2, &hbst_st2);
	}
	(void)get_reg(&p_cfg, HAP_CFG_HPWR_INTF, &hpwr);

	while (now_us() < deadline && !leaving && !broken) {
		if (!get_status_data(STS_FIFO_REAL_TIME, fifo_sts)) {
			break;
		}
		end_fill = ((unsigned)(fifo_sts[0] & FIFO_FILL_MSB_MASK_V5) << 8) | fifo_sts[1];
		if (end_fill == 0) {
			break;
		}
		wait_ms(2);
	}
	(void)get_reg(&p_cfg, HAP_CFG_INT_RT_STS, &int_rt);
	/* Allow the last popped sample's LRA cycle to finish cleanly */
	wait_ms((active_t_lra_us / 1000u) + 2u);
	uint64_t elapsed_ms = (now_us() - began) / 1000ull;

	(void)stop_play(PAT_SRC_FIFO);
	say("haptic: FIFO played %u samples @ %u mV in %llu ms (fill %u->%u, sts=0x%02x%02x, int=0x%02x, HPWR=0x%02x, HBST_ST2=0x%02x)\n",
	    count, vmax_mv, elapsed_ms, pre_fill, end_fill, fifo_sts[0], fifo_sts[1], int_rt, hpwr, hbst_st2);
	return healthy("after FIFO play");
}

static bool
start_direct_play(uint32_t vmax_mv, uint8_t amplitude)
{
	if (broken || !healthy("before DIRECT_PLAY")) {
		return false;
	}
	if (!put_bits(&p_cfg, HAP_CFG_TRIG_PRIORITY, SWR_IGNORE_BIT, SWR_IGNORE_BIT) ||
	    !set_vmax_mv(vmax_mv) ||
	    !put_bits(&p_cfg, HAP_CFG_AUTORES_CFG, AUTORES_EN_BIT, 0) ||
	    !put_reg(&p_ptn, HAP_PTN_DIRECT_PLAY, amplitude) ||
	    !clear_faults()) {
		(void)put_bits(&p_cfg, HAP_CFG_TRIG_PRIORITY, SWR_IGNORE_BIT, 0);
		return false;
	}
	if (!put_reg(&p_cfg, HAP_CFG_SPMI_PLAY, PLAY_EN_BIT | PAT_SRC_DIRECT_PLAY)) {
		(void)stop_play(PAT_SRC_DIRECT_PLAY);
		return false;
	}
	playing_now = true;
	return true;
}

static bool
play_direct_pulse(uint32_t vmax_mv, uint8_t amplitude, unsigned ms)
{
	uint8_t hbst_st2 = 0, hpwr = 0;

	if (ms < 10u) {
		ms = 10u;
	}
	if (ms > 250u) {
		ms = 250u;
	}
	if (!start_direct_play(vmax_mv, amplitude)) {
		return false;
	}
	wait_ms(ms / 2u);
	if (p_hbst.found) {
		(void)get_reg(&p_hbst, HAP_HBST_STATUS2, &hbst_st2);
	}
	(void)get_reg(&p_cfg, HAP_CFG_HPWR_INTF, &hpwr);
	if (healthy("mid DIRECT_PLAY")) {
		wait_ms(ms - ms / 2u);
	}
	(void)stop_play(PAT_SRC_DIRECT_PLAY);
	say("haptic: DIRECT_PLAY amp=0x%02x @ %u mV for %u ms (HPWR=0x%02x, HBST_ST2=0x%02x)\n",
	    amplitude, vmax_mv, ms, hpwr, hbst_st2);
	return healthy("after DIRECT_PLAY");
}

/* ---- haptic=5: /dev/hakios-haptic service for Darwin ----------------------------------------------- */

#define ACTIVE_US               30000u
#define SILENT_BELOW            256u
#define TAP_US                  60000u
#define SETTLE_US               8000u
#define SETTLE_FRAMES           256u
#define LOUD_ENOUGH             (32767u / 3u)
#define FOLLOW_US               20000u
#define TOLD_EVENTS             24u

static volatile uint64_t heard_us, quiet_us, onset_us;
static volatile uint32_t heard_peak, onset_frames, wake_gen;
static uint32_t settle_frames = SETTLE_FRAMES;
static uint64_t written_frames;
static unsigned taps, loops, capped;

static int
hv_haptic_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	return 0;
}

static int
hv_haptic_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	int16_t samples[256];
	int error = 0;

	while (uio_resid(uio) >= 2) {
		user_ssize_t bytes = uio_resid(uio);
		uint32_t peak = 0;

		if (bytes > (user_ssize_t)sizeof(samples)) {
			bytes = sizeof(samples);
		}
		bytes &= ~(user_ssize_t)1;
		if ((error = uiomove((caddr_t)samples, (int)bytes, uio)) != 0) {
			break;
		}
		unsigned first = (unsigned)(bytes / 2);

		for (unsigned i = 0; i < (unsigned)(bytes / 2); i++) {
			uint32_t v = samples[i] < 0 ? (uint32_t)-(int32_t)samples[i] : (uint32_t)samples[i];

			if (v > peak) {
				peak = v;
			}
			if (v > SILENT_BELOW && first == (unsigned)(bytes / 2)) {
				first = i;
			}
		}
		written_frames += (uint64_t)bytes / 2;
		if (peak > SILENT_BELOW) {
			uint64_t now = now_us();
			uint32_t before = onset_frames;
			bool onset = heard_us == 0 || quiet_us > heard_us || now - heard_us >= ACTIVE_US;

			if (onset) {
				onset_us = now;
				heard_peak = 0;
				before = onset_frames = 0;
			}
			onset_frames = before + (uint32_t)(bytes / 2) - (onset ? first : 0);
			heard_us = now;
			if (peak > heard_peak) {
				heard_peak = peak;
			}
			if (onset || (before < settle_frames && onset_frames >= settle_frames) || heard_peak >= LOUD_ENOUGH) {
				__atomic_fetch_add(&wake_gen, 1, __ATOMIC_SEQ_CST);
				thread_wakeup((event_t)&onset_frames);
			}
		} else {
			uint64_t now = now_us();

			if (heard_us > quiet_us && onset_frames < settle_frames) {
				quiet_us = now;
				__atomic_fetch_add(&wake_gen, 1, __ATOMIC_SEQ_CST);
				thread_wakeup((event_t)&onset_frames);
			}
			quiet_us = now;
		}
	}
	return error;
}

static const struct cdevsw hv_haptic_cdevsw = {
	.d_open = hv_haptic_open, .d_close = hv_haptic_open, .d_read = eno_rdwrt, .d_write = hv_haptic_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

static uint32_t
tap_vmax_for(uint32_t peak)
{
	uint32_t top = max_vmax_mv;
	uint32_t low = top * 5u / 8u;

	if (tap_gain != 0) {
		uint32_t g = tap_gain > 0x80u ? 0x80u : tap_gain;
		return (top * g) / 0x80u;
	}
	return peak >= LOUD_ENOUGH ? top : low + (top - low) * peak / LOUD_ENOUGH;
}

static uint8_t
direct_amp_for(uint32_t peak)
{
	uint32_t low = 0xa0u, top = 0xffu;

	return (uint8_t)(peak >= LOUD_ENOUGH ? top : low + (top - low) * peak / LOUD_ENOUGH);
}

static void
serve_darwin(void)
{
	static const uint8_t tap_click[2] = { 0x7f, 0x7f }; /* OnePlus effect_2: 15.4 ms crisp click */
	const struct hakios_board *b = hakios_board();
	enum { IDLE, TAP, LOOP, REST } state = IDLE;
	uint64_t since = 0, rest_until = 0, last_look = 0, tap_onset = 0, followed = 0;
	uint8_t playing_amp = 0;
	int major = cdevsw_add(-1, &hv_haptic_cdevsw);

	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-haptic") == NULL) {
		say("haptic: /dev/hakios-haptic cannot be made\n");
		return;
	}
	say("haptic: serving Darwin Actuator on /dev/hakios-haptic (HAP530_HV)\n");
	HakiosHapticsReady();
	while (!broken && !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		uint32_t seen_gen = __atomic_load_n(&wake_gen, __ATOMIC_SEQ_CST);
		uint64_t now = now_us();
		bool active = heard_us != 0 && now - heard_us < ACTIVE_US;
		uint32_t peak = heard_peak;
		uint64_t settle = tap_gain != 0 ? 0 : SETTLE_US;

		switch (state) {
		case IDLE:
		case TAP:
			if (active && onset_us != tap_onset && (onset_frames >= settle_frames || peak >= LOUD_ENOUGH ||
			    quiet_us > heard_us || now - onset_us >= settle)) {
				uint64_t began = onset_us;
				uint32_t mv = tap_vmax_for(peak);

				if (state == TAP) {
					(void)stop_play(PAT_SRC_FIFO);
				}
				if (!play_fifo_samples(tap_click, sizeof(tap_click), mv, false)) {
					break;
				}
				state = TAP;
				since = now;
				tap_onset = began;
				taps++;
				if (taps + loops <= TOLD_EVENTS) {
					say("haptic: tap %u: peak %u -> FIFO 2-sample @ %u mV (latency %llu us)\n",
					    taps, peak, mv, now_us() - began);
				}
				break;
			}
			if (state == IDLE) {
				break;
			}
			if (active && quiet_us < tap_onset && now - since > TAP_US) {
				uint8_t amp = direct_amp_for(peak);

				(void)stop_play(PAT_SRC_FIFO);
				if (start_direct_play(b->haptic_hv.vmax_mv, amp)) {
					state = LOOP;
					since = followed = now;
					playing_amp = amp;
					loops++;
					heard_peak = 0;
					if (taps + loops <= TOLD_EVENTS) {
						say("haptic: vibration %u: peak %u -> DIRECT_PLAY amp=0x%02x @ %u mV\n",
						    loops, peak, amp, b->haptic_hv.vmax_mv);
					}
				}
			} else if (!active && now - since > TAP_US) {
				(void)stop_play(PAT_SRC_FIFO);
				state = IDLE;
			}
			break;
		case LOOP:
			if (active && now - followed >= FOLLOW_US) {
				uint8_t amp = direct_amp_for(peak);

				followed = now;
				heard_peak = 0;
				if (peak != 0 && (amp > playing_amp + 12 || amp + 12 < playing_amp)) {
					if (put_reg(&p_ptn, HAP_PTN_DIRECT_PLAY, amp)) {
						playing_amp = amp;
					}
				}
			}
			if (!active || now - since > (uint64_t)HAPTIC_MAX_MS * 1000ull) {
				bool cut = now - since > (uint64_t)HAPTIC_MAX_MS * 1000ull;

				if (cut) {
					capped++;
					rest_until = now + (uint64_t)HAPTIC_MAX_MS * 1000ull;
				}
				(void)stop_play(PAT_SRC_DIRECT_PLAY);
				state = rest_until > now ? REST : IDLE;
				if (taps + loops <= TOLD_EVENTS + 1) {
					say("haptic: vibration %u: %s after %llu ms\n",
					    loops, cut ? "cut at limit" : "stopped", (now - since) / 1000ull);
				}
			}
			break;
		case REST:
			if (now >= rest_until) {
				state = IDLE;
			}
			break;
		}
		if (!broken && state != IDLE && state != REST && now - last_look > 50000ull) {
			last_look = now;
			if (!healthy("while playing")) {
				break;
			}
		}
		if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
			wait_ms(4);
		} else {
			bool idle_sleep = (state == IDLE) && !playing_now && !(active && onset_us != tap_onset);

			if (idle_sleep) {
				assert_wait((event_t)&onset_frames, THREAD_UNINT);
			} else {
				assert_wait_timeout((event_t)&onset_frames, THREAD_UNINT, 4000, NSEC_PER_USEC);
			}
			if (__atomic_load_n(&wake_gen, __ATOMIC_SEQ_CST) != seen_gen ||
			    __atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
				clear_wait(current_thread(), THREAD_AWAKENED);
				continue;
			}
			thread_block(THREAD_CONTINUE_NULL);
		}
	}
	if (playing_now) {
		(void)stop_play(PAT_SRC_FIFO);
	}
	say("haptic: service ended (%u taps, %u vibrations, %u cut)\n", taps, loops, capped);
	if (!leaving) {
		HakiosHapticsGone();
	}
}

/* ---- Thread entry, init, quiesce ------------------------------------------------------------------- */

static void
haptic_hv_thread(__unused void *parameter, __unused wait_result_t result)
{
	const struct hakios_board *b = hakios_board();

	say("haptic: Qualcomm HV-Haptics level %u (%s)\n", level,
	    level == 1 ? "read-only inspection" :
	    level == 3 ? "configure only, no playback" :
	    level == 5 ? "Darwin Actuator service" : "configure and play one short effect");

	bool mapped = b->haptic_hv.spmi_bus_set ? hakios_spmi_map_bus(&arb, b->haptic_hv.spmi_bus) : hakios_spmi_map(&arb);
	uint32_t bus_num = b->haptic_hv.spmi_bus_set ? b->haptic_hv.spmi_bus : b->spmi.bus;

	if (!mapped) {
		say("haptic: failed to map SPMI bus %u (arb version 0x%08x)\n", bus_num, arb.version);
		goto done;
	}
	arb_mapped = true;
	say("haptic: SPMI bus %u mapped: version 0x%08x, %u channels (first %u), EE %u\n",
	    bus_num, arb.version, arb.channels, arb.first, arb.system);

	p_cfg.id = b->haptic_hv.cfg_ppid;
	p_ptn.id = b->haptic_hv.ptn_ppid;
	p_hbst.id = b->haptic_hv.hbst_ppid;
	p_sdam.id = b->haptic_hv.sdam_ppid;

	find_periph(&arb, &p_cfg, level >= 2);
	find_periph(&arb, &p_ptn, level >= 2);
	find_periph(&arb, &p_hbst, false);

	if (p_sdam.id != 0 && hakios_spmi_map_bus(&arb_sdam, 0)) {
		arb_sdam_mapped = true;
		find_periph(&arb_sdam, &p_sdam, false);
	}

	if (!inspect_readonly()) {
		goto done;
	}
	if (level == 1) {
		goto done;
	}

	if (!configure_hw()) {
		goto done;
	}
	if (level == 3) {
		say("haptic: configured cleanly (level 3: no playback)\n");
		goto done;
	}

	if (level == 2 || level == 4) {
		uint32_t mode = 0, vmax = 0, ms = 60, eff = 1, pattern = 0;

		(void)PE_parse_boot_argn("haptic_mode", &mode, sizeof(mode));
		(void)PE_parse_boot_argn("haptic_vmax", &vmax, sizeof(vmax));
		(void)PE_parse_boot_argn("haptic_ms", &ms, sizeof(ms));
		(void)PE_parse_boot_argn("haptic_effect", &eff, sizeof(eff));
		(void)PE_parse_boot_argn("haptic_pattern", &pattern, sizeof(pattern));

		if (pattern != 0) {
			static const uint8_t knock[6] = { 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f };
			uint32_t tap_mv = vmax ? vmax : max_vmax_mv;
			uint32_t buzz_mv = 2400u;

			if (tap_mv > max_vmax_mv) {
				tap_mv = max_vmax_mv;
			}
			if (buzz_mv > max_vmax_mv) {
				buzz_mv = max_vmax_mv;
			}
			say("haptic: playing verification rhythm (3 knocks - 2 buzzes - 3 knocks)\n");
			for (unsigned i = 0; i < 3 && !broken && !leaving; i++) {
				if (!play_fifo_samples(knock, sizeof(knock), tap_mv, true)) {
					break;
				}
				if (i < 2) {
					wait_ms(160);
				}
			}
			if (!broken && !leaving) {
				wait_ms(300);
			}
			for (unsigned i = 0; i < 2 && !broken && !leaving; i++) {
				if (!play_direct_pulse(buzz_mv, 0xff, 180)) {
					break;
				}
				if (i < 1) {
					wait_ms(180);
				}
			}
			if (!broken && !leaving) {
				wait_ms(300);
			}
			for (unsigned i = 0; i < 3 && !broken && !leaving; i++) {
				if (!play_fifo_samples(knock, sizeof(knock), tap_mv, true)) {
					break;
				}
				if (i < 2) {
					wait_ms(160);
				}
			}
		} else if (mode == 1) {
			uint32_t mv = vmax ? vmax : b->haptic_hv.vmax_mv;
			if (mv > max_vmax_mv) {
				mv = max_vmax_mv;
			}
			(void)play_direct_pulse(mv, 0xff, ms);
		} else {
			static const uint8_t eff1[4] = { 0x7f, 0x7f, 0x7f, 0x7f }; /* effect_0: ~30.8 ms */
			static const uint8_t eff2[2] = { 0x7f, 0x7f };             /* effect_2: ~15.4 ms */
			static const uint8_t eff3[3] = { 0x7f, 0x7f, 0x7f };       /* effect_3: ~23.1 ms */
			static const uint8_t eff4[6] = { 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f }; /* effect_1: ~46.2 ms */
			const uint8_t *samples = eff1;
			unsigned count = sizeof(eff1);
			uint32_t mv = vmax ? vmax : max_vmax_mv;

			if (eff == 2) {
				samples = eff2;
				count = sizeof(eff2);
			} else if (eff == 3) {
				samples = eff3;
				count = sizeof(eff3);
			} else if (eff == 4) {
				samples = eff4;
				count = sizeof(eff4);
			}
			if (mv > max_vmax_mv) {
				mv = max_vmax_mv;
			}
			(void)play_fifo_samples(samples, count, mv, true);
		}
	} else if (level == 5) {
		serve_darwin();
	}

done:
	if (level != 3 && (active_hw || hw_saved)) {
		restore_hw();
	}
	say("haptic: done\n");
	thread_terminate(current_thread());
}

void
hakios_haptic_qcom_hv_init(void)
{
	thread_t thread;

	if (!PE_parse_boot_argn("haptic", &level, sizeof(level)) || level == 0) {
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_HAPTIC_QCOM_HV)) {
		say("haptic: disabled: board.dts lists no \"haptic-qcom-hv\"\n");
		level = 0;
		return;
	}
	if (hakios_board()->haptic_hv.cfg_ppid == 0 || hakios_board()->haptic_hv.ptn_ppid == 0) {
		say("haptic: disabled: board.dts haptic-hv { } missing cfg-ppid/ptn-ppid\n");
		level = 0;
		return;
	}
	if (level > 5) {
		level = 5;
	}
	(void)PE_parse_boot_argn("haptic_tap_gain", &tap_gain, sizeof(tap_gain));
	if (PE_parse_boot_argn("haptic_settle", &settle_frames, sizeof(settle_frames)) && settle_frames == 0) {
		settle_frames = UINT32_MAX;
	}
	if (kernel_thread_start(haptic_hv_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

void
hakios_haptic_qcom_hv_quiesce(void)
{
	if ((!active_hw && !hw_saved) || !arb_mapped || !p_cfg.writable || p_cfg.write == 0) {
		return;
	}
	__atomic_store_n(&leaving, true, __ATOMIC_SEQ_CST);
	__atomic_fetch_add(&wake_gen, 1, __ATOMIC_SEQ_CST);
	if (ml_get_interrupts_enabled()) {
		thread_wakeup((event_t)&onset_frames);
	}
	restore_hw();
	if (level == 5) {
		say("haptic: quiesced (%u taps, %u vibrations, %u cut, %llu frames)\n",
		    taps, loops, capped, written_frames);
	}
}
