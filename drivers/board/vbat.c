/*
 * SM8850 PMK8850 SPMI ADC5-Gen4 battery voltage & USB-in telemetry (boot-arg vbat=1).
 *
 * Ported from melvincarroz/ios-hyper (drivers/board/vbat.c), verified against OnePlus 15 (infiniti)
 * device tree (spmi-adc5-gen4 vadc@9000, pmih010x_vbat_sns_qbg, pmih010x_iin, pmh0101_vph_pwr,
 * and bus-1 slave-7 periph-0x29 USBIN observer), with 1S/2S dual-cell normalization for OnePlus 15's
 * 7300 mAh pack (oplus,batt_num = <0x02>).
 *
 * Hardware safety invariants:
 *   - Writes ONLY to APSS-owned PMK8850 ADC5-Gen4 request registers (0x090: 0x4b, 0x4e..0x55, 0xe5),
 *     strictly after confirming the SPMI v8 arbiter assigns ownership to arb.system (EE 0).
 *   - Reads USB-in real-time plug status (bus 1, slave 7, peripheral 0x29, reg 0x10) STRICTLY
 *     READ-ONLY through hakios_spmi_observer() — never maps or writes any charger write channel.
 *   - NEVER touches OPLUS SuperVOOC charge-pump registers, S7F_E0, or L15B_E0.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

#include "kernel.h"
#include "board.h"
#include "log.h"

HAKIOS_DEFINE_SAY(ml_get_interrupts_enabled())

#include "mmio.h"
#include "spmi.h"
#include "plug_watch_core.h"
#include "vbat_core.h"

#define ADC_ID                  0x090           /* slave 0, peripheral 0x90: PMK8850 vadc@9000 (spmi-adc5-gen4) */
#define ADC_HS                  0x45            /* handshake: 1 = ready */
#define ADC_STATUS1             0x46            /* [7] conversion fault */
#define ADC_EOC_STS             0x4a            /* [0] result slot 0 converted */
#define ADC_EOC_CLR             0x4b
#define ADC_CONV_ERR_CLR        0x4e
#define ADC_SID                 0x4f            /* then 0x50 ch/req, 0x51 timer, 0x52 dig, 0x53 avg, 0x54 in, 0x55 settle */
#define ADC_PERPH_CH            0x50
#define ADC_DATA0               0x5c
#define ADC_CONV_REQ            0xe5

/* Verified in OnePlus 15 (infiniti) dumps/phone.dts (pmk8850 vadc@9000 / spmi1_bus pmih010x@7) */
#define VBAT_SID                0x27            /* bus 1 (0x20) + slave 7: charger PMIC (pmih010x@7) */
#define VBAT_CHANNEL            0x8f            /* pmih010x_vbat_sns_qbg */
#define IIN_CHANNEL             0x17            /* pmih010x_iin */
#define VPH_SID                 0x01            /* bus 0, slave 1: pmh0101 */
#define VPH_CHANNEL             0x8e            /* pmh0101_vph_pwr */
#define BATT_THERM_SID          0x27            /* bus 1 (0x20) + slave 7: pmih010x_batt_therm <0x2744> */
#define BATT_THERM_CHANNEL      0x44            /* AMUX1_THM_100K_PU (ratiometric, 200 us settle) */
#define SKIN_THERM_SID          0x01            /* bus 0 + slave 1: pmh0101_skin_therm <0x144> */
#define SKIN_THERM_CHANNEL      0x44            /* AMUX1_THM_100K_PU (ratiometric, 200 us settle) */
#define VBAT_SECONDS            10
#define VBAT_TENTHS_UNKNOWN     (-2730)

/* Charger PMIC USB input (bus 1, slave 7, peripheral 0x29: read-only via observer) */
#define USBIN_ID                0x729           /* slave 7, peripheral 0x29 on SPMI bus 1 */
#define USBIN_TYPE              0x04            /* 0x02: charger block ... */
#define USBIN_SUBTYPE_WANTED    0xc1            /* ... subtype 0xc1: USB input */
#define USBIN_INT_RT_STS        0x10
#define USBIN_PLUGIN            0x10
#define CABLE_LOOK_MS           1000            /* how often USB-in is polled between battery rounds */

static struct hakios_spmi arb;
static uint32_t load_mv = 105;                  /* boot-arg vbat_load_mv: load sag added back while discharging */
static uint32_t iin_charging = VBAT_IIN_CHARGING; /* boot-arg vbat_iin_charging: 0 = cable-in is charging */
static enum vbat_curve vbat_curve_kind = VBAT_CURVE_LIION_4400; /* boot-arg vbat_curve: 0 = 4.40 V Li-ion, 1 = 4.52 V Si/C */
static uint32_t vbat_cells = 0;                 /* boot-arg vbat_cells: 0 = auto 1S/2S, 1 = force 1S, 2 = force 2S */
static uint32_t vbat_prescale = VBAT_ADC_PRESCALE_DIV3; /* boot-arg vbat_prescale: 3 (1/3) or 6 (1/6) */
static uint32_t vbat_therm = 1;                 /* boot-arg vbat_therm=1: read SM8850 battery (0x2744) & skin (0x144) thermistors (default 1; 0 disables) */
static uint32_t vbat_therm_fs = VBAT_NTC_FULL_SCALE; /* boot-arg vbat_therm_fs=65535: ratiometric full-scale code for 100k NTC thermistors */
static bool vbat_therm_enabled;                 /* true only on SM8850 Gen4 when vbat_therm != 0 */
static volatile int32_t vbat_batt_tenths = VBAT_TENTHS_UNKNOWN;
static volatile int32_t vbat_skin_tenths = VBAT_TENTHS_UNKNOWN;
static uint16_t adc_channel;
static vm_offset_t adc_write;
static struct hakios_spmi usbin_arb;            /* SPMI bus 1, for USBIN_INT_RT_STS & RO BCL: strictly read-only */
static int usbin_channel = -1;                  /* its channel there; -1: none, cable state unknown */
static uint32_t bcl_power = 0;                  /* boot-arg bcl_power=0/1: opt-in RO SPMI bcl@4700 watt-meter (default 0) */
static uint32_t bcl_qg_adc = 0;                 /* boot-arg bcl_qg_adc=0/1: 0 = default scale, 1 = 5A QG half scale */
static int bcl_channel = -1;                    /* bus-1 SPMI channel for pmih010x@7 bcl@4700 (PPID 0x747), strictly RO */
static uint8_t bcl_dig_major = 0;               /* QPNP DIG_MAJOR_REV: >= 5 selects PMIC7 16-bit LE ADC reads */
static volatile int32_t bcl_vbat_mv = -1;
static volatile int32_t bcl_ibat_ma = 0;
static volatile int32_t bcl_power_mw = 0;
static volatile uint64_t bcl_power_accum = 0;
static volatile uint32_t bcl_detected_cells = 1;

SYSCTL_NODE(_hw, OID_AUTO, vbat, CTLFLAG_RW | CTLFLAG_LOCKED, 0, "PMK8850 battery and skin thermistor telemetry");
SYSCTL_INT(_hw_vbat, OID_AUTO, batt_tenths, CTLFLAG_RD | CTLFLAG_LOCKED,
    __DEVOLATILE(int32_t *, &vbat_batt_tenths), 0, "battery thermistor temperature in tenths of a degree C (-2730 unknown)");
SYSCTL_INT(_hw_vbat, OID_AUTO, skin_tenths, CTLFLAG_RD | CTLFLAG_LOCKED,
    __DEVOLATILE(int32_t *, &vbat_skin_tenths), 0, "skin thermistor temperature in tenths of a degree C (-2730 unknown)");

SYSCTL_NODE(_hw, OID_AUTO, bcl, CTLFLAG_RW | CTLFLAG_LOCKED, 0, "Read-only SPMI PMIC7 BCL live power telemetry (bcl_power=1)");
SYSCTL_INT(_hw_bcl, OID_AUTO, vbat_mv, CTLFLAG_RD | CTLFLAG_LOCKED,
    __DEVOLATILE(int32_t *, &bcl_vbat_mv), 0, "BCL live battery voltage in mV (-1 unavailable)");
SYSCTL_INT(_hw_bcl, OID_AUTO, ibat_ma, CTLFLAG_RD | CTLFLAG_LOCKED,
    __DEVOLATILE(int32_t *, &bcl_ibat_ma), 0, "BCL live battery current in mA (positive = discharge)");
SYSCTL_INT(_hw_bcl, OID_AUTO, power_mw, CTLFLAG_RD | CTLFLAG_LOCKED,
    __DEVOLATILE(int32_t *, &bcl_power_mw), 0, "BCL live battery power in mW (positive = discharge)");

static const char *
adc_read(uint8_t reg, uint8_t *bytes, uint32_t count)
{
	const char *problem = NULL;

	for (int tries = 0; tries < 3; tries++) {
		hakios_spmi_lock();
		problem = hakios_spmi_read(hakios_spmi_observer(&arb, adc_channel), reg, bytes, count);
		hakios_spmi_unlock();
		if (problem == NULL || strcmp(problem, SPMI_SAYS_DROPPED) != 0) {
			break;
		}
	}
	return problem;
}

/* One byte to one of the APSS-owned ADC's request registers (strict whitelist; no other reg is ever written). */
static const char *
adc_put(uint8_t reg, uint8_t value)
{
	const char *problem = NULL;

	if (!((reg >= ADC_EOC_CLR && reg <= 0x55) || reg == ADC_CONV_REQ) || reg == 0x4c || reg == 0x4d) {
		return "a register that is not to be written";
	}
	for (int tries = 0; tries < 3; tries++) {
		hakios_spmi_lock();
		problem = hakios_spmi_write(adc_write, reg, value);
		hakios_spmi_unlock();
		if (problem == NULL || strcmp(problem, SPMI_SAYS_DROPPED) != 0) {
			break;
		}
	}
	return problem;
}

static uint8_t
adc_byte(uint8_t reg)
{
	uint8_t b = 0xff;

	(void)adc_read(reg, &b, 1);
	return b;
}

static void
adc_wait_ms(unsigned ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

/*
 * One conversion of a PMIC channel via PMK8850 ADC5-Gen4 SDAM 0 (strictly via adc_put() allowlist):
 * raw 16-bit code, or -1 on error/timeout. Supports both absolute (voltage/current) and ratiometric
 * (100k NTC thermistor) calibration with configurable hardware settling delay.
 */
static int
adc_convert_ex(uint8_t sid, uint8_t channel, uint8_t cal_method, uint8_t settle_index)
{
	uint8_t c[7], code[2];
	const char *problem = NULL;
	int i;
	uint8_t st1 = adc_byte(ADC_STATUS1);
	uint8_t eoc = adc_byte(ADC_EOC_STS);

	if ((st1 & 0x80) || (eoc & 1)) {
		/* clear any stale fault or end-of-conversion bit before starting a new channel request */
		if (st1 & 0x80) {
			(void)adc_put(ADC_CONV_ERR_CLR, 1);
		}
		if (eoc & 1) {
			(void)adc_put(ADC_EOC_CLR, 1);
		}
		(void)adc_put(ADC_PERPH_CH, 0);
		(void)adc_put(ADC_CONV_REQ, 1);
	}
	for (i = 0; i < 150 && !(adc_byte(ADC_HS) == 1 && adc_byte(ADC_CONV_REQ) == 0); i++) {
		delay_for_interval(100, NSEC_PER_USEC);
	}
	if (i == 150) {
		say("vbat: the ADC is not ready (handshake %#x)\n", adc_byte(ADC_HS));
		return -1;
	}
	if ((problem = adc_read(ADC_SID, c, 7)) != NULL) {
		say("vbat: ADC setup: %s\n", problem);
		return -1;
	}
	c[0] = sid;                                     /* target PMIC SID (with bus bit) */
	c[1] = 0x80;                                    /* conversion request on result slot 0 */
	c[2] = 1;                                       /* immediate */
	c[3] = vbat_adc_dig_param(c[3], cal_method, VBAT_ADC_DECIM_1360);
	c[4] = 0x80;                                    /* averaging on, one sample */
	c[5] = channel;
	c[6] = vbat_adc_delay_ctl(settle_index);
	for (i = 0; i < 7 && problem == NULL; i++) {
		problem = adc_put((uint8_t)(ADC_SID + i), c[i]);
	}
	if (problem != NULL || (problem = adc_put(ADC_CONV_REQ, 1)) != NULL) {
		say("vbat: ADC request: %s\n", problem);
		return -1;
	}
	for (i = 0; i < 500 && !(adc_byte(ADC_EOC_STS) & 1); i++) {
		if (adc_byte(ADC_STATUS1) & 0x80) {
			say("vbat: ADC conversion fault (status %#x)\n", adc_byte(ADC_STATUS1));
			break;
		}
		adc_wait_ms(1);
	}
	problem = adc_read(ADC_DATA0, code, 2);
	/* clear end-of-conversion, as Linux does */
	(void)adc_put(ADC_EOC_CLR, 1);
	(void)adc_put(ADC_PERPH_CH, 0);
	(void)adc_put(ADC_CONV_REQ, 1);
	if (i >= 500 || problem != NULL) {
		say("vbat: ADC channel %#x/%#x: no result (%s)\n", sid, channel, problem ? problem : "timed out or a fault");
		return -1;
	}
	return code[0] | code[1] << 8;
}

static int
adc_convert(uint8_t sid, uint8_t channel)
{
	return adc_convert_ex(sid, channel, VBAT_ADC_CAL_ABSOLUTE, VBAT_ADC_SETTLE_15US);
}

static int32_t
vbat_c100_to_tenths(int32_t c100)
{
	if (c100 == VBAT_TEMP_UNKNOWN) {
		return VBAT_TENTHS_UNKNOWN;
	}
	return (c100 + (c100 < 0 ? -5 : 5)) / 10;
}

/* Read SM8850 battery (0x2744) & skin (0x144) thermistors strictly via EE 0 vadc@9000 SDAM 0. */
static int32_t
vbat_read_thermistors(unsigned tick)
{
	if (!vbat_therm_enabled) {
		return VBAT_TEMP_UNKNOWN;
	}
	int batt_code = adc_convert_ex(BATT_THERM_SID, BATT_THERM_CHANNEL,
	    VBAT_ADC_CAL_RATIOMETRIC, VBAT_ADC_SETTLE_200US);
	int skin_code = adc_convert_ex(SKIN_THERM_SID, SKIN_THERM_CHANNEL,
	    VBAT_ADC_CAL_RATIOMETRIC, VBAT_ADC_SETTLE_200US);
	int32_t batt_c100 = vbat_ntc_hundredths(batt_code, vbat_therm_fs);
	int32_t skin_c100 = vbat_ntc_hundredths(skin_code, vbat_therm_fs);
	int32_t batt_t = vbat_c100_to_tenths(batt_c100);
	int32_t skin_t = vbat_c100_to_tenths(skin_c100);

	__atomic_store_n(&vbat_batt_tenths, batt_t, __ATOMIC_RELEASE);
	__atomic_store_n(&vbat_skin_tenths, skin_t, __ATOMIC_RELEASE);
	if (tick < 3 || tick % 30 == 0) {
		int bt_abs = batt_t < 0 ? -batt_t : batt_t;
		int st_abs = skin_t < 0 ? -skin_t : skin_t;

		say("vbat: therm: batt %s%d.%d C (code %#x, ch 0x2744), skin %s%d.%d C (code %#x, ch 0x144, fs %#x)\n",
		    batt_t < 0 ? "-" : "", bt_abs / 10, bt_abs % 10, batt_code,
		    skin_t < 0 ? "-" : "", st_abs / 10, st_abs % 10, skin_code, vbat_therm_fs);
	}
	return batt_c100;
}

/*
 * Read-only 1 Hz BCL watt-meter sample from pmih010x@7 bcl@4700 via SPMI bus-1 observer.
 * Zero writes ever; updates hw.bcl.{vbat_mv,ibat_ma,power_mw} and rolling average for thermal.c.
 */
static void
vbat_bcl_sample(unsigned sample_num)
{
	const char *p1 = NULL, *p2 = NULL;
	uint8_t vbuf[2] = { 0, 0 }, ibuf[2] = { 0, 0 };
	bool pmic7 = vbat_bcl_is_pmic7(bcl_dig_major) != 0;
	uint32_t nbytes = pmic7 ? 2u : 1u;

	if (bcl_channel < 0) {
		return;
	}
	for (int tries = 0; tries < 3; tries++) {
		hakios_spmi_lock();
		p1 = hakios_spmi_read(hakios_spmi_observer(&usbin_arb, (uint32_t)bcl_channel),
		    VBAT_BCL_REG_VBAT_ADC, vbuf, nbytes);
		if (p1 == NULL) {
			p2 = hakios_spmi_read(hakios_spmi_observer(&usbin_arb, (uint32_t)bcl_channel),
			    VBAT_BCL_REG_IBAT_ADC, ibuf, nbytes);
		}
		hakios_spmi_unlock();
		if ((p1 == NULL || strcmp(p1, SPMI_SAYS_DROPPED) != 0) &&
		    (p2 == NULL || strcmp(p2, SPMI_SAYS_DROPPED) != 0)) {
			break;
		}
	}
	if (p1 != NULL || p2 != NULL) {
		if (sample_num < 3u) {
			say("vbat: bcl: sample %u spmi read err: %s\n", sample_num, p1 != NULL ? p1 : p2);
		}
		return;
	}
	unsigned cells = vbat_cells != 0u ? vbat_cells : __atomic_load_n(&bcl_detected_cells, __ATOMIC_RELAXED);
	uint16_t raw_v = pmic7 ? (uint16_t)(vbuf[0] | ((uint16_t)vbuf[1] << 8)) : (uint16_t)vbuf[0];
	uint16_t raw_i = pmic7 ? (uint16_t)(ibuf[0] | ((uint16_t)ibuf[1] << 8)) : (uint16_t)ibuf[0];
	int32_t mv = pmic7 ? vbat_bcl_vbat_mv_pmic7(raw_v, cells) : vbat_bcl_vbat_mv((uint8_t)raw_v, cells);
	int32_t ma = pmic7 ? vbat_bcl_ibat_ma_pmic7(raw_i, bcl_qg_adc != 0u) :
	    vbat_bcl_ibat_ma((uint8_t)raw_i, bcl_qg_adc != 0u);

	if (mv < 0) {
		if (sample_num < 3u) {
			say("vbat: bcl: sample %u raw v=%#x i=%#x (rev=%u cells=%u; mv OOB -> skipped)\n",
			    sample_num, raw_v, raw_i, bcl_dig_major, cells);
		}
		return;
	}
	int32_t mw = vbat_bcl_power_mw(mv, ma);

	__atomic_store_n(&bcl_vbat_mv, mv, __ATOMIC_RELEASE);
	__atomic_store_n(&bcl_ibat_ma, ma, __ATOMIC_RELEASE);
	__atomic_store_n(&bcl_power_mw, mw, __ATOMIC_RELEASE);
	{
		uint64_t cur = __atomic_load_n(&bcl_power_accum, __ATOMIC_RELAXED);
		uint64_t next;

		do {
			next = vbat_bcl_accum_add(cur, mw);
			if (next == cur) {
				break;
			}
		} while (!__atomic_compare_exchange_n(&bcl_power_accum, &cur, next, false,
		    __ATOMIC_ACQ_REL, __ATOMIC_RELAXED));
	}
	if (sample_num < 3u || (sample_num % 60u) == 0u) {
		say("vbat: bcl: %d mV, %d mA -> %d mW (raw v=%#x i=%#x rev=%u cells=%u qg=%u)\n",
		    mv, ma, mw, raw_v, raw_i, bcl_dig_major, cells, bcl_qg_adc);
	}
}

/* Consume rolling average BCL power (mW) for thermal.c's 10 s log; returns false when disabled/no samples. */
bool hakios_bcl_avg_power_mw(int32_t *out_mw);
bool
hakios_bcl_avg_power_mw(int32_t *out_mw)
{
	uint64_t packed;

	if (bcl_channel < 0 || out_mw == NULL) {
		return false;
	}
	packed = __atomic_exchange_n(&bcl_power_accum, 0ULL, __ATOMIC_ACQ_REL);
	return vbat_bcl_accum_avg(packed, out_mw) != 0;
}

/* Is the USB cable in? 1 in, 0 out, -1 not known (no USB input found or read failed). Strictly read-only. */
static int
vbat_cable(void)
{
	const char *problem = NULL;
	uint8_t rt = 0;

	if (usbin_channel < 0) {
		return -1;
	}
	for (int tries = 0; tries < 3; tries++) {
		hakios_spmi_lock();
		problem = hakios_spmi_read(hakios_spmi_observer(&usbin_arb, (uint32_t)usbin_channel), USBIN_INT_RT_STS, &rt, 1);
		hakios_spmi_unlock();
		if (problem == NULL || strcmp(problem, SPMI_SAYS_DROPPED) != 0) {
			break;
		}
	}
	return problem != NULL ? -1 : (rt & USBIN_PLUGIN) != 0;
}

static uint64_t
vbat_now_ms(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_MSEC;
}

/* State kept across rounds (vbat_thread's alone) */
struct vbat_looks {
	int smoothed;                   /* per-cell uV, -1: no reading yet */
	int shown;                      /* tenths of a percent, -1: nothing shown yet */
	int cable;                      /* at the last look: 1, 0, -1 */
	bool yielded_to_soccp;          /* true while yielding telemetry to live soccp_batt */
	struct vbat_charge charge;
	struct plug_watch watch;
};

/* One look at the battery: USB-in, battery voltage (1S/2S normalized), input current, thermistors, and report to Darwin. */
static void
vbat_look(struct vbat_looks *v, unsigned tick)
{
	int32_t batt_temp_c100 = vbat_read_thermistors(tick);

	if (hakios_soccp_batt_active()) {
		if (!v->yielded_to_soccp) {
			v->yielded_to_soccp = true;
			say("vbat: yielding to live soccp_batt fuel-gauge telemetry\n");
		}
		return;
	}
	if (v->yielded_to_soccp) {
		v->yielded_to_soccp = false;
		say("vbat: soccp_batt silent >30 s: resuming SPMI ADC fallback\n");
	}
	unsigned detected_cells = 1u;
	int cable = vbat_cable(), code = adc_convert(VBAT_SID, VBAT_CHANNEL);
	int pack_uv = vbat_adc_microvolts(code, vbat_prescale);
	int cell_uv = vbat_cell_uv(pack_uv, vbat_cells, &detected_cells);
	int iin = adc_convert(VBAT_SID, IIN_CHANNEL), was = v->charge.charging, now, charging, estimate;
	bool changed;
	struct hakios_battery_state s;

	if (cable < 0 && v->cable >= 0) {
		cable = v->cable;               /* a single failed read preserves previous cable state */
	}
	plug_watch_round(&v->watch, cable);
	if (cell_uv < 0) {
		if (tick < 3 || tick % 30 == 0) {
			say("vbat: no usable reading (code %#x, pack %d uV, prescale 1/%u, cells=%u)\n",
			    code, pack_uv, vbat_prescale, vbat_cells);
		}
		return;
	}
	__atomic_store_n(&bcl_detected_cells, detected_cells, __ATOMIC_RELAXED);
	now = vbat_charging_now(cable, iin, iin_charging);
	charging = vbat_charge_look(&v->charge, now, cable);
	changed = cable != v->cable || charging != was;
	/*
	 * Slow average across burst load dips; reset immediately on cable or charging-state change so the
	 * internal-resistance step is absorbed cleanly.
	 */
	v->smoothed = v->smoothed < 0 || changed ? cell_uv : (v->smoothed * 7 + cell_uv) / 8;
	estimate = vbat_estimate_tenths_curve(v->smoothed / 1000, (int)load_mv, cable, charging || now, vbat_curve_kind);
	v->shown = vbat_shown_tenths(v->shown, estimate, charging);
	memset(&s, 0, sizeof(s));
	s.size = sizeof(s);
	s.percent_hundredths = v->shown * 10;
	s.voltage_uv = v->smoothed;
	s.temperature_hundredths = batt_temp_c100;      /* live batt_therm (0x2744) on SM8850, else VBAT_TEMP_UNKNOWN */
	s.present = 1;
	s.external = cable != 0;                /* unknown: assumed on cable */
	s.status = vbat_status(s.external, charging, v->shown);
	hakios_battery_report(&s);
	if (tick < 3 || tick % 30 == 0 || changed) {
		int vph = adc_convert(VPH_SID, VPH_CHANNEL);

		say("vbat: %d mV/cell (%uS pack %d mV, code %#x), %d mV smoothed: %d.%d %% shown (%d.%d %% from voltage); "
		    "cable %s, charger input code %#x: %s; system supply %d mV\n",
		    cell_uv / 1000, detected_cells, pack_uv / 1000, code, v->smoothed / 1000,
		    v->shown / 10, v->shown % 10, estimate / 10, estimate % 10,
		    cable > 0 ? "in" : cable == 0 ? "out" : "not known", iin,
		    s.status == 1 ? "charging" : s.status == 2 ? "on the battery" : s.status == 3 ? "on a charger, not charging" :
		    "full", vbat_adc_microvolts(vph, VBAT_ADC_PRESCALE_DIV3) / 1000);
	}
	v->cable = cable;
}

static void
vbat_thread(__unused void *parameter, __unused wait_result_t result)
{
	struct vbat_looks v = { .smoothed = -1, .shown = -1, .cable = -2, .charge = { .charging = -1 } };
	uint8_t is[2] = { 0, 0 };

	plug_watch_reset(&v.watch);
	if (adc_read(0x04, is, 2) == NULL) {
		say("vbat: PMK8850 voltage ADC: type %#x, subtype %#x; handshake %#x, status %#x\n", is[0], is[1],
		    adc_byte(ADC_HS), adc_byte(ADC_STATUS1));
	}
	unsigned bcl_ticks = 0;

	for (unsigned tick = 0;; tick++) {
		vbat_look(&v, tick);
		/* Between rounds, poll USB-in (and optional RO BCL watt-meter) every CABLE_LOOK_MS (1 s). */
		for (unsigned waited = 0; waited < VBAT_SECONDS * 1000; waited += CABLE_LOOK_MS) {
			delay_for_interval(CABLE_LOOK_MS, NSEC_PER_MSEC);
			if (bcl_channel >= 0) {
				vbat_bcl_sample(bcl_ticks++);
			}
			if (usbin_channel >= 0 && (plug_watch_look(&v.watch, vbat_cable(), vbat_now_ms()) ||
			    plug_watch_due(&v.watch, vbat_now_ms()))) {
				break;
			}
		}
	}
}

/* Locate the charger PMIC's USB input block on SPMI bus 1 (strictly read-only observer). */
static void
vbat_find_usbin(void)
{
	if (!hakios_spmi_map_bus(&usbin_arb, 1)) {
		say("vbat: SPMI bus 1 is not mapped: whether the cable is in is not known (taken for in)\n");
		return;
	}
	for (uint32_t n = 0; n < usbin_arb.channels; n++) {
		if (SPMI_ID_OF(hakios_spmi_channel_map(&usbin_arb, n)) == USBIN_ID) {
			uint8_t is[2] = { 0, 0 };
			const char *problem;

			hakios_spmi_lock();
			problem = hakios_spmi_read(hakios_spmi_observer(&usbin_arb, n), USBIN_TYPE, is, 2);
			hakios_spmi_unlock();
			if (problem == NULL && is[0] == 0x02 && is[1] == USBIN_SUBTYPE_WANTED) {
				usbin_channel = (int)n;
				say("vbat: channel %u of SPMI bus 1 is the charger's USB input (read-only): cable followed\n", n);
				return;
			}
			say("vbat: USB input (channel %u of SPMI bus 1) is type %#x subtype %#x (%s): not read\n", n,
			    is[0], is[1], problem != NULL ? problem : "not the USB input");
			return;
		}
	}
	say("vbat: no channel for the charger's USB input on SPMI bus 1: cable state unknown (taken for in)\n");
}

/* Locate pmih010x@7 bcl@4700 (PPID 0x747) on SPMI bus 1 strictly read-only when bcl_power=1. */
static void
vbat_find_bcl(void)
{
	if (bcl_power == 0u) {
		return;
	}
	if (usbin_arb.channels == 0 && !hakios_spmi_map_bus(&usbin_arb, 1)) {
		say("vbat: bcl: SPMI bus 1 not mapped; watt-meter disabled\n");
		return;
	}
	for (uint32_t n = 0; n < usbin_arb.channels; n++) {
		if (SPMI_ID_OF(hakios_spmi_channel_map(&usbin_arb, n)) == VBAT_BCL_ID) {
			uint8_t is[2] = { 0, 0 }, dig_major = 0, mon = 0;
			const char *p1, *p2 = NULL, *p3 = NULL;

			hakios_spmi_lock();
			p1 = hakios_spmi_read(hakios_spmi_observer(&usbin_arb, n), VBAT_BCL_REG_TYPE, is, 2);
			if (p1 == NULL) {
				p2 = hakios_spmi_read(hakios_spmi_observer(&usbin_arb, n), VBAT_BCL_REG_MONITOR_EN, &mon, 1);
			}
			if (p1 == NULL && p2 == NULL) {
				p3 = hakios_spmi_read(hakios_spmi_observer(&usbin_arb, n), VBAT_BCL_REG_DIG_MAJOR, &dig_major, 1);
			}
			hakios_spmi_unlock();
			if (p1 == NULL && p2 == NULL && p3 == NULL && vbat_bcl_id_ok(is[0], is[1], mon)) {
				bcl_channel = (int)n;
				bcl_dig_major = dig_major;
				say("vbat: bcl: channel %u of SPMI bus 1 (ppid 0x747 type=%#x subtype=%#x rev=%u mon=%#x %s) active (read-only)\n",
				    n, is[0], is[1], dig_major, mon, vbat_bcl_is_pmic7(dig_major) ? "pmic7-16b" : "pmic5-8b");
				return;
			}
			say("vbat: bcl: channel %u of SPMI bus 1 rejected (type=%#x subtype=%#x rev=%u mon=%#x err=%s): disabled\n",
			    n, is[0], is[1], dig_major, mon,
			    p1 != NULL ? p1 : (p2 != NULL ? p2 : (p3 != NULL ? p3 : "id/monitor check failed")));
			return;
		}
	}
	say("vbat: bcl: no channel for ppid 0x747 on SPMI bus 1; watt-meter disabled\n");
}

void
hakios_vbat_init(void)
{
	uint32_t wanted = 0, asked_cells = 0, asked_prescale = 0, asked_curve = 0;
	thread_t thread;
	bool found = false;

	if (!PE_parse_boot_argn("vbat", &wanted, sizeof(wanted)) || wanted == 0) {
		return;
	}
	if (hakios_board() == NULL || hakios_board()->spmi.core == 0 || hakios_board()->spmi.channels == 0) {
		say("vbat: disabled: the SoC file's spmi { } does not say where the arbiter is\n");
		return;
	}
	/* Board-specific calibration defaults for OnePlus 15 (infiniti, 7300 mAh 2S Si/C, PMIH010x iin). */
	if (hakios_board()->name != NULL && strcmp(hakios_board()->name, "infiniti") == 0) {
		vbat_curve_kind = VBAT_CURVE_SIC_4520;
		iin_charging = VBAT_IIN_CHARGING_INFINITI;
	}
	(void)PE_parse_boot_argn("vbat_load_mv", &load_mv, sizeof(load_mv));
	load_mv = load_mv > 400 ? 400 : load_mv;
	(void)PE_parse_boot_argn("vbat_iin_charging", &iin_charging, sizeof(iin_charging));
	iin_charging = iin_charging > 0x7fff ? 0x7fff : iin_charging;
	if (PE_parse_boot_argn("vbat_curve", &asked_curve, sizeof(asked_curve)) && asked_curve <= VBAT_CURVE_SIC_4520) {
		vbat_curve_kind = (enum vbat_curve)asked_curve;
	}
	if (PE_parse_boot_argn("vbat_cells", &asked_cells, sizeof(asked_cells)) && asked_cells <= 2) {
		vbat_cells = asked_cells;
	}
	if (PE_parse_boot_argn("vbat_prescale", &asked_prescale, sizeof(asked_prescale)) &&
	    (asked_prescale == VBAT_ADC_PRESCALE_DIV3 || asked_prescale == VBAT_ADC_PRESCALE_DIV6)) {
		vbat_prescale = asked_prescale;
	}
	(void)PE_parse_boot_argn("vbat_therm", &vbat_therm, sizeof(vbat_therm));
	/* boot-arg bcl_power=0/1: opt-in read-only SPMI pmih010x@7 bcl@4700 watt-meter (default 0) */
	(void)PE_parse_boot_argn("bcl_power", &bcl_power, sizeof(bcl_power));
	/* boot-arg bcl_qg_adc=0/1: 0 = 10A FG IBAT scale (default), 1 = 5A QG IBAT scale */
	(void)PE_parse_boot_argn("bcl_qg_adc", &bcl_qg_adc, sizeof(bcl_qg_adc));
	{
		uint32_t asked_fs = 0;

		if (PE_parse_boot_argn("vbat_therm_fs", &asked_fs, sizeof(asked_fs)) && asked_fs >= 0x1000u && asked_fs <= 0xffffu) {
			vbat_therm_fs = asked_fs;
		}
	}
	vbat_therm_enabled = vbat_therm != 0u && hakios_board()->soc != NULL && strcmp(hakios_board()->soc, "sm8850") == 0;
	if (!hakios_spmi_map(&arb) || arb.version >> 28 != 8) {
		/* ADC addresses and request layout are SM8850 PMK8850 on SPMI arbiter v8 */
		say("vbat: disabled: PMIC arbiter version %#x, not 8\n", arb.version);
		return;
	}
	for (uint32_t n = 0; n < arb.channels; n++) {
		uint32_t map = hakios_spmi_channel_map(&arb, n);

		if (map != 0 && SPMI_ID_OF(map) == ADC_ID) {
			uint32_t owner = hakios_spmi_channel_owner(&arb, n);

			say("vbat: channel %u is PMK8850 voltage ADC; written by system %u%s\n", n, owner,
			    owner == arb.system ? ", which is us" : "");
			if (owner == arb.system) {
				adc_channel = (uint16_t)n;
				found = true;
			}
		}
	}
	if (!found) {
		say("vbat: the voltage ADC is not this system's to ask: no battery level\n");
		return;
	}
	adc_write = hakios_spmi_map_write(&arb, adc_channel);
	if (adc_write == 0) {
		say("vbat: the ADC's write channel cannot be mapped\n");
		return;
	}
	vbat_find_usbin();
	vbat_find_bcl();
	if (kernel_thread_start(vbat_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
