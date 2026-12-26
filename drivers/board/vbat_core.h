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

#endif /* HAKIOS_VBAT_CORE_H */
