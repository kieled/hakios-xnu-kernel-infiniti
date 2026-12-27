/*
 * Battery state-of-charge estimation from PMK8850 SPMI ADC5-Gen4 voltage and charger USB input (drivers/board/vbat.c):
 * pure C11 arithmetic alone, so the host tests it without kernel shims (workbench/vbat_test.c).
 *
 * Ported from melvincarroz/ios-hyper (drivers/board/vbat_core.h), extended with 1S / 2S (dual-cell) scaling and
 * clamping for OnePlus 15 (infiniti, 7300 mAh dual-cell pack, oplus,batt_num = <0x02>):
 *
 *   - Whether the cable is in is read read-only from the charger PMIC's USBIN_INT_RT_STS (bus 1, slave 7, periph 0x29).
 *   - Charge going in requires input current code >= vbat_iin_charging (VBAT_IIN_CHARGING) for VBAT_CHARGE_LOOKS in a
 *     row (cable unplug is believed immediately).
 *   - Sag under load (vbat_load_mv) is added back only while discharging.
 *   - OnePlus 15's PMIH010x pmih010x_vbat_sns_qbg may read either a single cell (1S: ~3.4-4.5 V) or a 2S pack
 *     (~6.8-9.0 V) depending on board divider wiring; vbat_adc_microvolts() and vbat_cell_uv() normalize cleanly to
 *     per-cell microvolts with strict bounds checks.
 */
#ifndef HAKIOS_VBAT_CORE_H
#define HAKIOS_VBAT_CORE_H

#include <stdint.h>

#include "battery_core.h"

/*
 * Input current ADC code threshold from which charge is treated as entering the battery (override via boot-arg
 * vbat_iin_charging; 0 = cable-in always treated as charging).
 *
 *   - Generic SM8850 / 1S boards keep VBAT_IIN_CHARGING (0x1000).
 *   - OnePlus 15 (infiniti, PMIH010x pmih010x_iin ch 0x2717): USB 500 mA SDP input reads 0x991..0x99b
 *     (~159 mV / ~500 mA), whereas zero/idle input reads ~0x0000 or signed-negative ~0xfffc. Using
 *     VBAT_IIN_CHARGING_INFINITI (0x0400, ~200 mA) reliably distinguishes active USB charging (500 mA+ SDP/DCP/PD)
 *     from halted/zero-current states while USBIN_PLUGIN (bus 1, slave 7, periph 0x29, reg 0x10 bit 4) handles
 *     immediate plug/unplug detection.
 */
#define VBAT_IIN_CHARGING          0x1000
#define VBAT_IIN_CHARGING_INFINITI 0x0400
#define VBAT_CHARGE_LOOKS       2       /* looks in a row that say charging (or not) before it is believed */
#define VBAT_CHARGE_STEP_TENTHS 1       /* max upward step per look while charging (every 10 s: 0.6 % a minute) */

enum vbat_curve {
	VBAT_CURVE_LIION_4400 = 0,      /* generic 4.40 V Li-ion / 1S cell curve (vbat_tenths_at) */
	VBAT_CURVE_SIC_4520 = 1,        /* OnePlus 15 (infiniti) 7300 mAh 2S Si/C 4.52-4.53 V/cell OCV curve */
};
/*
 * Sentinel passed in hakios_battery_state.temperature_hundredths (matches HAKIOS_BATTERY_TEMP_UNKNOWN
 * in battery.c) when a voltage-only driver does not measure cell temperature, so battery.c leaves
 * battery_temperature_c untouched at the last real temperature (e.g. UEFI's reading).
 */
#define VBAT_TEMP_UNKNOWN       INT32_MIN

/* PMK8850 ADC5-Gen4 full-scale calibration: 1.875 V reference at 0x70e4, with 1/3 (default) or 1/6 divider */
#define VBAT_ADC_FULL_CODE      0x70e4
#define VBAT_ADC_VREF_UV        1875000
#define VBAT_ADC_PRESCALE_DIV3  3u
#define VBAT_ADC_PRESCALE_DIV6  6u

/* Per-cell and 2S pack validity bounds in microvolts */
#define VBAT_CELL_MIN_UV        2500000
#define VBAT_CELL_MAX_UV        4700000
#define VBAT_2S_MIN_UV          5000000
#define VBAT_2S_MAX_UV          9400000

/* Convert a raw 15-bit positive ADC5-Gen4 code with divider PRESCALE (3 or 6) into microvolts; -1 if out of range. */
static inline int
vbat_adc_microvolts(int code, unsigned prescale)
{
	if (code < 0 || code > 0x7fff || (prescale != VBAT_ADC_PRESCALE_DIV3 && prescale != VBAT_ADC_PRESCALE_DIV6)) {
		return -1;
	}
	return (int)((int64_t)code * VBAT_ADC_VREF_UV * (int64_t)prescale / VBAT_ADC_FULL_CODE);
}

/*
 * Normalize a pack/sense voltage PACK_UV into a single-cell voltage in microvolts, or -1 if outside valid bounds.
 *   cells == 0 (auto): [5.0 V, 9.4 V] -> 2S (divide by 2); [2.5 V, 4.7 V] -> 1S; anything else -> -1.
 *   cells == 1:        [2.5 V, 4.7 V] -> 1S; else -1.
 *   cells == 2:        [5.0 V, 9.4 V] -> 2S (divide by 2); else -1.
 * If DETECTED_CELLS is non-NULL, writes 1 or 2 on success (unchanged on -1).
 */
static inline int
vbat_cell_uv(int pack_uv, unsigned cells, unsigned *detected_cells)
{
	if (cells == 1u) {
		if (pack_uv > VBAT_CELL_MIN_UV && pack_uv < VBAT_CELL_MAX_UV) {
			if (detected_cells != 0) {
				*detected_cells = 1u;
			}
			return pack_uv;
		}
		return -1;
	}
	if (cells == 2u) {
		if (pack_uv > VBAT_2S_MIN_UV && pack_uv < VBAT_2S_MAX_UV) {
			if (detected_cells != 0) {
				*detected_cells = 2u;
			}
			return pack_uv / 2;
		}
		return -1;
	}
	if (cells == 0u) {
		if (pack_uv > VBAT_2S_MIN_UV && pack_uv < VBAT_2S_MAX_UV) {
			if (detected_cells != 0) {
				*detected_cells = 2u;
			}
			return pack_uv / 2;
		}
		if (pack_uv > VBAT_CELL_MIN_UV && pack_uv < VBAT_CELL_MAX_UV) {
			if (detected_cells != 0) {
				*detected_cells = 1u;
			}
			return pack_uv;
		}
	}
	return -1;
}

/* Convenience wrapper returning normalized single-cell millivolts, or -1 if invalid. */
static inline int
vbat_cell_mv(int pack_uv, unsigned cells)
{
	int uv = vbat_cell_uv(pack_uv, cells, 0);

	return uv < 0 ? -1 : uv / 1000;
}

/* Charge from per-cell voltage, tenths of a percent: generic 4.40 V lithium-ion cell. */
static inline int
vbat_tenths_at(int mv)
{
	static const int16_t curve[][2] = {
		{ 4400, 100 }, { 4330, 95 }, { 4260, 90 }, { 4190, 85 }, { 4120, 80 }, { 4060, 75 }, { 4000, 70 },
		{ 3950, 65 }, { 3900, 60 }, { 3860, 55 }, { 3820, 50 }, { 3795, 45 }, { 3775, 40 }, { 3755, 35 },
		{ 3735, 30 }, { 3715, 25 }, { 3695, 20 }, { 3665, 15 }, { 3625, 10 }, { 3575, 5 }, { 3400, 0 },
	};

	if (mv >= curve[0][0]) {
		return 1000;
	}
	for (unsigned i = 1; i < sizeof(curve) / sizeof(curve[0]); i++) {
		if (mv >= curve[i][0]) {
			return curve[i][1] * 10 + (curve[i - 1][1] - curve[i][1]) * 10 * (mv - curve[i][0]) / (curve[i - 1][0] - curve[i][0]);
		}
	}
	return 0;
}

/*
 * Calibrated OnePlus 15 (infiniti) 7300 mAh 2S Silicon-Carbon (Si/C) per-cell OCV curve, tenths of a percent.
 * Anchored against OP15 dumps/phone.dts (oplus_spec,fv-mv = 4520..4530 mV, wired-vbatdet-mv = 4430 mV,
 * vbat_uv_thr_mv = 2750 mV), ColorOS sn28z729 fuel gauge (90% at 4383 mV rest), and live Darwin boots
 * (UEFI 8706 mV -> 4353 mV/cell at ~90% SOC -> 89.6%; 8810 mV -> 4405 mV/cell -> 92.8%).
 */
static inline int
vbat_tenths_at_sic(int mv)
{
	static const int16_t curve[][2] = {
		{ 4520, 100 }, { 4440, 95 }, { 4360, 90 }, { 4280, 85 }, { 4205, 80 }, { 4135, 75 }, { 4070, 70 },
		{ 4010, 65 },  { 3955, 60 }, { 3905, 55 }, { 3860, 50 }, { 3820, 45 }, { 3785, 40 }, { 3755, 35 },
		{ 3725, 30 },  { 3695, 25 }, { 3660, 20 }, { 3610, 15 }, { 3540, 10 }, { 3430, 5 },  { 3200, 0 },
	};

	if (mv >= curve[0][0]) {
		return 1000;
	}
	for (unsigned i = 1; i < sizeof(curve) / sizeof(curve[0]); i++) {
		if (mv >= curve[i][0]) {
			return curve[i][1] * 10 + (curve[i - 1][1] - curve[i][1]) * 10 * (mv - curve[i][0]) / (curve[i - 1][0] - curve[i][0]);
		}
	}
	return 0;
}

static inline int
vbat_tenths_at_curve(int mv, enum vbat_curve curve)
{
	return curve == VBAT_CURVE_SIC_4520 ? vbat_tenths_at_sic(mv) : vbat_tenths_at(mv);
}

/*
 * UEFI voltage-estimate companion to battery_core.h's bat_estimate_tenths() for 2S Si/C packs (OnePlus 15):
 * uses per-cell OCV with bat_ocv_mv() and vbat_tenths_at_sic(), keeping the exact BAT_AGREE_TENTHS contract.
 */
static inline int
vbat_uefi_estimate_tenths_sic(int gauge_percent, int gauge_estimated, int mv, int discharge_ma)
{
	int from_voltage;

	if (mv < 0) {
		return gauge_percent * 10;
	}
	from_voltage = vbat_tenths_at_sic(bat_ocv_mv(mv, discharge_ma));
	if (gauge_estimated || gauge_percent < 0) {
		return from_voltage;
	}
	return gauge_percent * 10 - from_voltage <= BAT_AGREE_TENTHS && from_voltage - gauge_percent * 10 <= BAT_AGREE_TENTHS ?
	       gauge_percent * 10 : from_voltage;
}

/*
 * Whether charge goes in by this look: CABLE 1 in, 0 out, -1 not known (assumed in); IIN_CODE the input current's
 * code as the ADC gives it (16 bits, signed: 0xfffc is a little below 0), -1 for no reading; THRESHOLD 0 for "on the
 * cable is charging".
 */
static inline int
vbat_charging_now(int cable, int iin_code, unsigned threshold)
{
	if (cable == 0) {
		return 0;
	}
	if (threshold == 0 || iin_code < 0) {
		return 1;
	}
	return (int16_t)(uint16_t)iin_code >= (int)threshold;
}

struct vbat_charge {
	int charging;                   /* what is believed: 1 charging, 0 not, -1 nothing yet */
	unsigned against;               /* looks in a row that said otherwise */
};

/* A look said NOW (vbat_charging_now()) with the cable CABLE: what is believed after it. */
static inline int
vbat_charge_look(struct vbat_charge *c, int now, int cable)
{
	if (c->charging < 0 || cable == 0 || now == c->charging) {
		c->charging = now;
		c->against = 0;
	} else if (++c->against >= VBAT_CHARGE_LOOKS) {
		c->charging = now;
		c->against = 0;
	}
	return c->charging;
}

/*
 * Charge at SMOOTHED_MV, tenths of a percent: sag under load (LOAD_MV) added back only while genuinely
 * discharging (cable unplugged: CABLE == 0, and not CHARGING). On a cable at taper/full (CABLE != 0,
 * CHARGING == 0), no load-sag inflation is added.
 */
static inline int
vbat_estimate_tenths_curve(int smoothed_mv, int load_mv, int cable, int charging, enum vbat_curve curve)
{
	return vbat_tenths_at_curve(smoothed_mv + (cable == 0 && !charging ? load_mv : 0), curve);
}

static inline int
vbat_estimate_tenths(int smoothed_mv, int load_mv, int cable, int charging)
{
	return vbat_estimate_tenths_curve(smoothed_mv, load_mv, cable, charging, VBAT_CURVE_LIION_4400);
}

/* What is shown after a look: battery_core.h's way (SHOWN < 0: nothing yet), up at most VBAT_CHARGE_STEP_TENTHS. */
static inline int
vbat_shown_tenths(int shown, int estimate, int charging)
{
	int next = bat_shown_tenths(shown, estimate, charging);

	if (shown >= 0 && next > shown + VBAT_CHARGE_STEP_TENTHS && charging) {
		next = shown + VBAT_CHARGE_STEP_TENTHS;
	}
	return next;
}

/* POWER_SUPPLY_STATUS_* for iOS's power source: 1 charging, 2 discharging (no charger), 3 on a charger and not charging, 4 full */
static inline int
vbat_status(int external, int charging, int shown_tenths)
{
	return !external ? 2 : shown_tenths >= 1000 ? 4 : charging ? 1 : 3;
}

/*
 * SM8850 PMK8850 ADC5-Gen4 ratiometric 100 kOhm NTC thermistor conversion (NTCG104EF104:
 * R25 = 100 kOhm, B25/50 = 4250 K, B25/85 = 4311 K; AMUX1_THM_100K_PU channels 0x2744 / 0x144).
 *
 * Pure integer Steinhart-Hart in Q50/Q32 fixed point (1/T = a + b*ln(R) + c*ln(R)^3, zero FP),
 * matching the published NTCG104EF104 parameters within 0.01 C over 0..60 C.
 */
#define VBAT_ADC_CAL_RATIOMETRIC        1u      /* ADC_DIG_PARAM [5:4] = 1 << 4 */
#define VBAT_ADC_CAL_ABSOLUTE           2u      /* ADC_DIG_PARAM [5:4] = 2 << 4 */
#define VBAT_ADC_DECIM_1360             2u      /* ADC_DIG_PARAM [3:2] = 2 << 2 (decimation 1360) */
#define VBAT_ADC_SETTLE_15US            0u      /* ADC_DELAY_CTL [3:0] = 0 (15 us) */
#define VBAT_ADC_SETTLE_200US           2u      /* ADC_DELAY_CTL [3:0] = 2 (200 us, DT hw-settle-time = 0xc8) */

#define VBAT_NTC_PULL_UP_OHMS           100000u /* internal 100 kOhm PMIC pull-up (*_100K_PU) */
#define VBAT_NTC_FULL_SCALE             0xffffu /* ADC5-Gen4 ratiometric full-scale (25 C / 100 kOhm ~= 0x8000) */
#define VBAT_NTC_MIN_HUNDREDTHS         (-2000) /* -20.00 C plausibility floor (rejects open/fault) */
#define VBAT_NTC_MAX_HUNDREDTHS         9500    /* +95.00 C plausibility ceiling (rejects short/fault) */

/* Encode ADC_DIG_PARAM (0x52): update cal_method [5:4] and decimation [3:2], preserving other bits. */
static inline uint8_t
vbat_adc_dig_param(uint8_t prev, uint8_t cal_method, uint8_t decimation)
{
	return (uint8_t)((prev & ~0x3cu) | ((cal_method & 3u) << 4) | ((decimation & 3u) << 2));
}

/* Encode ADC_DELAY_CTL (0x55): hw_settle_delay index in [3:0]. */
static inline uint8_t
vbat_adc_delay_ctl(uint8_t settle_index)
{
	return (uint8_t)(settle_index & 0x0fu);
}

/* Ratiometric resistance in ohms: R = Rpu * code / (FS - code), rounded; 0 on short/open/invalid code. */
static inline uint64_t
vbat_ntc_ohms(int code, uint32_t full_scale, uint32_t pull_up_ohms)
{
	if (code <= 0 || full_scale < 2u || (uint32_t)code >= full_scale || pull_up_ohms == 0u) {
		return 0u;
	}
	uint64_t denom = (uint64_t)full_scale - (uint64_t)(uint32_t)code;
	return ((uint64_t)pull_up_ohms * (uint64_t)(uint32_t)code + denom / 2u) / denom;
}

/* Natural logarithm ln(x) in Q32 fixed point for x >= 1 (0 for x == 0). */
static inline int64_t
vbat_ntc_ln_q32(uint64_t x)
{
	static const int64_t ln2_q32 = 2977044472LL;    /* ln(2) * 2^32, rounded */
	const uint64_t one = 1ull << 32;
	unsigned k = 0;
	uint64_t t, m, z, z2, term, sum = 0;

	if (x == 0u) {
		return 0;
	}
	t = x;
	while (t > 1u) {
		t >>= 1;
		k++;
	}
	m = k <= 32u ? (x << (32u - k)) : (x >> (k - 32u));     /* x / 2^k in [1, 2), Q32 */
	z = (uint64_t)((((__uint128_t)(m - one)) << 32) / (m + one)); /* (m - 1)/(m + 1) in [0, 1/3), Q32 */
	z2 = (z * z) >> 32;
	term = z;
	for (uint64_t n = 1; term != 0u && n < 64u; n += 2u) {  /* atanh(z) = z + z^3/3 + z^5/5 + ... */
		sum += term / n;
		term = (term * z2) >> 32;
	}
	return (int64_t)k * ln2_q32 + (int64_t)(2u * sum);
}

/*
 * NTCG104EF104 temperature in milli-degrees C from resistance in ohms (pure integer Steinhart-Hart).
 * Coefficients (a, b, c) * 2^50 solved through (25 C, 100000 Ohm), (50 C, 33194.6 Ohm), (85 C, 8871.7 Ohm).
 */
static inline int32_t
vbat_ntc_millic_from_ohms(uint64_t ohms)
{
	static const int64_t sh_a = 966987170627LL;
	static const int64_t sh_b = 231871433742LL;
	static const int64_t sh_c = 91599127LL;
	static const int32_t zero_c_mk = 273150;
	int64_t l, inv_s;
	__int128 l2, l3, inv_128;
	uint64_t inv, millik;

	if (ohms < 1u) {
		ohms = 1u;
	}
	if (ohms > (1ull << 40)) {
		ohms = 1ull << 40;
	}
	l = vbat_ntc_ln_q32(ohms);
	l2 = ((__int128)l * l) >> 32;
	l3 = (l2 * l) >> 32;
	inv_128 = (__int128)sh_a + (((__int128)sh_b * l) >> 32) + (((__int128)sh_c * l3) >> 32);
	inv_s = (int64_t)inv_128;
	if (inv_s <= 0) {
		return VBAT_TEMP_UNKNOWN;
	}
	inv = (uint64_t)inv_s;
	millik = ((1000ull << 50) + inv / 2u) / inv;
	return (int32_t)((int64_t)millik - zero_c_mk);
}

/*
 * Convert a raw ratiometric ADC5-Gen4 100k NTC code to hundredths of a degree C (e.g. 3370 = 33.70 C).
 * Returns VBAT_TEMP_UNKNOWN on short (code <= 0), open (code >= full_scale), or temperature outside
 * [VBAT_NTC_MIN_HUNDREDTHS, VBAT_NTC_MAX_HUNDREDTHS] (-20.00 C to +95.00 C).
 */
static inline int32_t
vbat_ntc_hundredths(int code, uint32_t full_scale)
{
	uint64_t ohms = vbat_ntc_ohms(code, full_scale, VBAT_NTC_PULL_UP_OHMS);
	int32_t mc, c100;

	if (ohms == 0u) {
		return VBAT_TEMP_UNKNOWN;
	}
	mc = vbat_ntc_millic_from_ohms(ohms);
	if (mc == VBAT_TEMP_UNKNOWN) {
		return VBAT_TEMP_UNKNOWN;
	}
	c100 = (mc >= 0 ? (mc + 5) : (mc - 5)) / 10;
	if (c100 < VBAT_NTC_MIN_HUNDREDTHS || c100 > VBAT_NTC_MAX_HUNDREDTHS) {
		return VBAT_TEMP_UNKNOWN;
	}
	return c100;
}

/*
 * Read-only Qualcomm PMIC5/PMIC7 BCL-v5 live watt-meter (pmih010x@7 bcl@4700 on SPMI bus 1, PPID 0x747;
 * boot-arg bcl_power=1, default 0). Matches ColorOS bcl_pmic5.ko register offsets and scaling constants
 * for both PMIC5 (DIG_MAJOR_REV <= 4, 8-bit ADC) and PMIC7 (DIG_MAJOR_REV >= 5, 16-bit LE ADC); strictly
 * read-only via SPMI observer with zero writes to the PMIC.
 */
#define VBAT_BCL_ID                     0x747u  /* SPMI bus 1, slave 7, peripheral 0x47 (bcl@4700) */
#define VBAT_BCL_REG_DIG_MAJOR          0x01u   /* QPNP DIG_MAJOR_REV (>= 5 -> PMIC7 16-bit ADC) */
#define VBAT_BCL_REG_TYPE               0x04u   /* QPNP PERPH_TYPE */
#define VBAT_BCL_REG_SUBTYPE            0x05u   /* QPNP PERPH_SUBTYPE */
#define VBAT_BCL_REG_MONITOR_EN         0x46u   /* BCL_MONITOR_EN (bit 7 = monitoring active) */
#define VBAT_BCL_REG_VBAT_ADC           0x76u   /* BCL_VBAT_READ (8-bit PMIC5; 16-bit LE PMIC7) */
#define VBAT_BCL_REG_IBAT_ADC           0x86u   /* BCL_IBAT_READ (8-bit signed PMIC5; 16-bit LE signed PMIC7) */
#define VBAT_BCL_PERPH_TYPE_PMIC7       0x09u   /* QPNP PMIC7 BCL peripheral type (pmih010x@7 / pmh0101@1) */
#define VBAT_BCL_PERPH_TYPE_COMP        0x16u   /* QPNP PMIC5 BCL_COMP peripheral type */
#define VBAT_BCL_MONITOR_EN_BIT         0x80u
#define VBAT_BCL_PMIC7_DIG_MAJOR_MIN    5u
#define VBAT_BCL_VBAT_SCALING_UV        49827u  /* PMIC5 8-bit: 49.827 mV / LSB */
#define VBAT_BCL_IBAT_SCALING_UA        78127u  /* PMIC5 8-bit: 78.127 mA / LSB (10 A FG; /2 for 5 A QG) */
#define VBAT_BCL_PMIC7_VBAT_SCALING_NV  194637u /* PMIC7 16-bit: 194.637 uV / LSB (bcl_read_vbat_tz) */
#define VBAT_BCL_PMIC7_IBAT_SCALING_NA  156255u /* PMIC7 16-bit: 156.255 uA / LSB (pmih010x_data +0x20) */

/* Fail-closed BCL peripheral validation: type must be PMIC7 (0x09) or PMIC5 (0x16), valid subtype, monitor enabled. */
static inline int
vbat_bcl_id_ok(uint8_t type, uint8_t subtype, uint8_t mon_en)
{
	return (type == VBAT_BCL_PERPH_TYPE_PMIC7 || type == VBAT_BCL_PERPH_TYPE_COMP) &&
	       subtype != 0x00u && subtype != 0xffu &&
	       (mon_en & VBAT_BCL_MONITOR_EN_BIT) != 0u;
}

static inline int
vbat_bcl_is_pmic7(uint8_t dig_major)
{
	return dig_major >= VBAT_BCL_PMIC7_DIG_MAJOR_MIN;
}

static inline int32_t
vbat_bcl_normalize_vbat_mv(int32_t mv, unsigned cells)
{
	if (cells == 2u && mv > 2500 && mv < 4700) {
		mv *= 2;
	}
	if (mv < 2500 || mv > 9400) {
		return -1;
	}
	return mv;
}

/*
 * Convert 8-bit PMIC5 BCL_VBAT_READ raw code into pack millivolts, or -1 if out of bounds.
 * When cells == 2 and the raw voltage sits in 1S per-cell range (2500..4700 mV), scales to 2S pack mV
 * so P = V_pack * I_bat reflects true pack power; if already in 2S range (5000..9400 mV), keeps as-is.
 */
static inline int32_t
vbat_bcl_vbat_mv(uint8_t raw, unsigned cells)
{
	int32_t mv;

	if (raw == 0x00u || raw == 0x7fu || raw == 0xffu) {
		return -1;
	}
	mv = (int32_t)(((uint64_t)raw * VBAT_BCL_VBAT_SCALING_UV + 500u) / 1000u);
	return vbat_bcl_normalize_vbat_mv(mv, cells);
}

/* Convert 16-bit LE PMIC7 BCL_VBAT_READ raw code into millivolts (194.637 uV/LSB), or -1 if invalid/OOB. */
static inline int32_t
vbat_bcl_vbat_mv_pmic7(uint16_t raw, unsigned cells)
{
	int32_t mv;

	if (raw == 0x0000u || raw == 0x7fffu || raw == 0xffffu) {
		return -1;
	}
	mv = (int32_t)(((uint64_t)raw * VBAT_BCL_PMIC7_VBAT_SCALING_NV + 500000ULL) / 1000000ULL);
	return vbat_bcl_normalize_vbat_mv(mv, cells);
}

/* Convert 8-bit signed PMIC5 BCL_IBAT_READ raw code into milliamps (positive = discharging, negative = charging). */
static inline int32_t
vbat_bcl_ibat_ma(uint8_t raw, int use_qg_adc)
{
	int32_t s = (int8_t)raw;
	int64_t scale_ua = use_qg_adc ? (int64_t)(VBAT_BCL_IBAT_SCALING_UA / 2u) : (int64_t)VBAT_BCL_IBAT_SCALING_UA;
	int64_t ua = (int64_t)s * scale_ua;

	return (int32_t)((ua >= 0 ? (ua + 500) : (ua - 500)) / 1000);
}

/* Convert 16-bit signed LE PMIC7 BCL_IBAT_READ raw code into milliamps (156.255 uA/LSB; /2 if use_qg_adc). */
static inline int32_t
vbat_bcl_ibat_ma_pmic7(uint16_t raw, int use_qg_adc)
{
	int32_t s = (int16_t)raw;
	int64_t scale_na = use_qg_adc ? (int64_t)(VBAT_BCL_PMIC7_IBAT_SCALING_NA / 2u) :
	    (int64_t)VBAT_BCL_PMIC7_IBAT_SCALING_NA;
	int64_t na = (int64_t)s * scale_na;

	return (int32_t)((na >= 0 ? (na + 500000LL) : (na - 500000LL)) / 1000000LL);
}

/* Overflow-safe pack power in milliwatts (positive = net discharge, negative = net charge); 0 if vbat_mv invalid. */
static inline int32_t
vbat_bcl_power_mw(int32_t vbat_mv, int32_t ibat_ma)
{
	int64_t uw;

	if (vbat_mv <= 0) {
		return 0;
	}
	uw = (int64_t)vbat_mv * (int64_t)ibat_ma;
	return (int32_t)((uw >= 0 ? (uw + 500) : (uw - 500)) / 1000);
}

/*
 * Race-free packed 64-bit BCL rolling-average accumulator:
 *   bits [63:44] = unsigned 20-bit sample count (up to 1,048,575 samples)
 *   bits [43:0]  = signed 44-bit two's-complement sum_mw (+/- 8.79 trillion mW)
 * Updated via CAS loop on each sample and drained atomically in a single 64-bit exchange so
 * count and sum can never tear across producer/consumer boundaries.
 */
#define VBAT_BCL_ACCUM_COUNT_SHIFT      44u
#define VBAT_BCL_ACCUM_COUNT_MAX        0xfffffu
#define VBAT_BCL_ACCUM_SUM_MASK         ((1ULL << 44) - 1ULL)
#define VBAT_BCL_ACCUM_SUM_SIGN         (1ULL << 43)
#define VBAT_BCL_ACCUM_SUM_MAX          ((int64_t)((1ULL << 43) - 1ULL))
#define VBAT_BCL_ACCUM_SUM_MIN          (-VBAT_BCL_ACCUM_SUM_MAX - 1LL)

static inline uint32_t
vbat_bcl_accum_count(uint64_t packed)
{
	return (uint32_t)(packed >> VBAT_BCL_ACCUM_COUNT_SHIFT);
}

static inline int64_t
vbat_bcl_accum_sum(uint64_t packed)
{
	uint64_t raw = packed & VBAT_BCL_ACCUM_SUM_MASK;

	if ((raw & VBAT_BCL_ACCUM_SUM_SIGN) != 0ULL) {
		return -(int64_t)((~raw & VBAT_BCL_ACCUM_SUM_MASK) + 1ULL);
	}
	return (int64_t)raw;
}

static inline uint64_t
vbat_bcl_accum_pack(uint32_t count, int64_t sum_mw)
{
	if (count > VBAT_BCL_ACCUM_COUNT_MAX) {
		count = VBAT_BCL_ACCUM_COUNT_MAX;
	}
	if (sum_mw > VBAT_BCL_ACCUM_SUM_MAX) {
		sum_mw = VBAT_BCL_ACCUM_SUM_MAX;
	} else if (sum_mw < VBAT_BCL_ACCUM_SUM_MIN) {
		sum_mw = VBAT_BCL_ACCUM_SUM_MIN;
	}
	return ((uint64_t)count << VBAT_BCL_ACCUM_COUNT_SHIFT) |
	       ((uint64_t)sum_mw & VBAT_BCL_ACCUM_SUM_MASK);
}

static inline uint64_t
vbat_bcl_accum_add(uint64_t packed, int32_t mw)
{
	uint32_t count = vbat_bcl_accum_count(packed);
	int64_t sum = vbat_bcl_accum_sum(packed);

	if (count >= VBAT_BCL_ACCUM_COUNT_MAX) {
		return packed;
	}
	if (mw > 0 && sum > VBAT_BCL_ACCUM_SUM_MAX - (int64_t)mw) {
		return packed;
	}
	if (mw < 0 && sum < VBAT_BCL_ACCUM_SUM_MIN - (int64_t)mw) {
		return packed;
	}
	return vbat_bcl_accum_pack(count + 1u, sum + (int64_t)mw);
}

static inline int
vbat_bcl_accum_avg(uint64_t packed, int32_t *out_mw)
{
	uint32_t count = vbat_bcl_accum_count(packed);
	int64_t sum;

	if (count == 0u || out_mw == NULL) {
		return 0;
	}
	sum = vbat_bcl_accum_sum(packed);
	*out_mw = (int32_t)(sum / (int64_t)count);
	return 1;
}

#endif /* HAKIOS_VBAT_CORE_H */
