/*
 * Pure C11 zero-shim host test for drivers/board/vbat_core.h and drivers/board/plug_watch_core.h.
 *
 * Build & run:
 *   clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
 *     -Ihakios-xnu-kernel/drivers/board hakios-xnu-kernel/workbench/vbat_test.c -o /tmp/vbat_test && /tmp/vbat_test
 */
#include <stdio.h>
#include <stdlib.h>

#include "plug_watch_core.h"
#include "vbat_core.h"

static int failures;

#define CHECK(cond, ...) do { \
	if (!(cond)) { \
		failures++; \
		fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
		fprintf(stderr, __VA_ARGS__); \
		fprintf(stderr, "\n"); \
	} \
} while (0)

static void
test_adc_microvolts(void)
{
	/* Full-scale reference: 0x70e4 -> 1.875 V * prescale */
	CHECK(vbat_adc_microvolts(0x70e4, 3) == 5625000, "div3 full scale = %d", vbat_adc_microvolts(0x70e4, 3));
	CHECK(vbat_adc_microvolts(0x70e4, 6) == 11250000, "div6 full scale = %d", vbat_adc_microvolts(0x70e4, 6));
	CHECK(vbat_adc_microvolts(0, 3) == 0, "zero code");
	CHECK(vbat_adc_microvolts(0, 6) == 0, "zero code div6");

	/* Typical 1S reading (~3.85 V) under div3: code ~= 19784 -> ~3850 mV */
	int uv_1s = vbat_adc_microvolts(19784, 3);
	CHECK(uv_1s > 3840000 && uv_1s < 3860000, "1S div3 = %d uV", uv_1s);

	/* Typical 2S OnePlus 15 reading (~7.70 V) under div6: code ~= 19784 -> ~7700 mV */
	int uv_2s = vbat_adc_microvolts(19784, 6);
	CHECK(uv_2s > 7680000 && uv_2s < 7720000, "2S div6 = %d uV", uv_2s);

	/* Out-of-range codes and invalid prescalers rejected */
	CHECK(vbat_adc_microvolts(-1, 3) == -1, "negative code");
	CHECK(vbat_adc_microvolts(0x8000, 3) == -1, "signed/over-15bit code");
	CHECK(vbat_adc_microvolts(0x70e4, 1) == -1, "invalid prescale 1");
	CHECK(vbat_adc_microvolts(0x70e4, 0) == -1, "invalid prescale 0");
	CHECK(vbat_adc_microvolts(0x70e4, 4) == -1, "invalid prescale 4");
}

static void
test_cell_scaling_1s_2s(void)
{
	unsigned det = 0;

	/* Auto mode (cells=0): 1S range (2.5V..4.7V) stays 1S */
	CHECK(vbat_cell_uv(3850000, 0, &det) == 3850000 && det == 1u, "auto 1S");
	CHECK(vbat_cell_mv(4420000, 0) == 4420, "auto 1S mv");

	/* Auto mode (cells=0): 2S range (5.0V..9.4V) for OnePlus 15 dual-cell divides by 2 */
	det = 0;
	CHECK(vbat_cell_uv(7700000, 0, &det) == 3850000 && det == 2u, "auto 2S");
	CHECK(vbat_cell_mv(8840000, 0) == 4420, "auto 2S full mv");
	CHECK(vbat_cell_mv(6800000, 0) == 3400, "auto 2S empty mv");

	/* Dead zone between 1S max (4.7V) and 2S min (5.0V) and extremes are rejected */
	CHECK(vbat_cell_uv(2500000, 0, &det) == -1, "at 1S min boundary");
	CHECK(vbat_cell_uv(4700000, 0, &det) == -1, "at 1S max boundary");
	CHECK(vbat_cell_uv(4850000, 0, &det) == -1, "in 1S/2S gap");
	CHECK(vbat_cell_uv(5000000, 0, &det) == -1, "at 2S min boundary");
	CHECK(vbat_cell_uv(9400000, 0, &det) == -1, "at 2S max boundary");
	CHECK(vbat_cell_uv(11000000, 0, &det) == -1, "way above 2S");
	CHECK(vbat_cell_uv(-1, 0, &det) == -1, "negative uV");

	/* Forced 1S rejects 2S; forced 2S rejects 1S; invalid cells=3 rejects everything */
	CHECK(vbat_cell_mv(3900000, 1) == 3900, "forced 1S accepts 1S");
	CHECK(vbat_cell_mv(7800000, 1) == -1, "forced 1S rejects 2S");
	CHECK(vbat_cell_mv(7800000, 2) == 3900, "forced 2S accepts 2S");
	CHECK(vbat_cell_mv(3900000, 2) == -1, "forced 2S rejects 1S");
	CHECK(vbat_cell_mv(3900000, 3) == -1, "invalid cells=3");
}

static void
test_voltage_curve(void)
{
	CHECK(vbat_tenths_at(3399) == 0, "below 3400 mV -> 0");
	CHECK(vbat_tenths_at(3400) == 0, "3400 mV -> 0");
	CHECK(vbat_tenths_at(3820) == 500, "3820 mV -> 50.0%%");
	CHECK(vbat_tenths_at(4400) == 1000, "4400 mV -> 100.0%%");
	CHECK(vbat_tenths_at(4500) == 1000, "above 4400 mV -> 100.0%%");

	/* Strictly non-decreasing across the full voltage range */
	int prev = -1;
	for (int mv = 3300; mv <= 4500; mv += 5) {
		int t = vbat_tenths_at(mv);
		CHECK(t >= prev && t >= 0 && t <= 1000, "curve monotonic at %d mV: %d < %d", mv, t, prev);
		prev = t;
	}
}

static void
test_op15_sic_curve_and_iin(void)
{
	/* OP15 2S Si/C 4.52-4.53 V/cell boundaries and real ColorOS / UEFI anchors */
	CHECK(vbat_tenths_at_sic(3199) == 0, "Si/C below 3200 mV -> 0");
	CHECK(vbat_tenths_at_sic(3200) == 0, "Si/C 3200 mV -> 0");
	CHECK(vbat_tenths_at_sic(3860) == 500, "Si/C 3860 mV -> 50.0%% (got %d)", vbat_tenths_at_sic(3860));
	CHECK(vbat_tenths_at_sic(4360) == 900, "Si/C 4360 mV -> 90.0%% (got %d)", vbat_tenths_at_sic(4360));
	CHECK(vbat_tenths_at_sic(4520) == 1000, "Si/C 4520 mV -> 100.0%% (got %d)", vbat_tenths_at_sic(4520));
	CHECK(vbat_tenths_at_sic(4530) == 1000, "Si/C 4530 mV -> 100.0%%");

	/* Live OP15 anchors: 4353 mV (UEFI 8706 mV, ColorOS ~90%) -> ~89.5%, 4383 mV (ColorOS 90% rest) -> ~91.4% */
	int t_4353 = vbat_tenths_at_sic(4353);
	int t_4383 = vbat_tenths_at_sic(4383);
	int t_4405 = vbat_tenths_at_sic(4405);
	CHECK(t_4353 >= 890 && t_4353 <= 905, "OP15 UEFI 4353 mV near 90%% (got %d)", t_4353);
	CHECK(t_4383 >= 905 && t_4383 <= 920, "OP15 ColorOS 4383 mV near 90-91%% (got %d)", t_4383);
	CHECK(t_4405 >= 920 && t_4405 <= 940, "OP15 4405 mV not pinned at 100%% (got %d)", t_4405);

	/* Strictly non-decreasing across full Si/C cell range */
	int prev = -1;
	for (int mv = 3100; mv <= 4600; mv += 5) {
		int t = vbat_tenths_at_sic(mv);
		CHECK(t >= prev && t >= 0 && t <= 1000, "Si/C monotonic at %d mV: %d < %d", mv, t, prev);
		prev = t;
	}

	/* Curve selector & UEFI Si/C estimate helper */
	CHECK(vbat_tenths_at_curve(4353, VBAT_CURVE_LIION_4400) == vbat_tenths_at(4353), "liion curve dispatch");
	CHECK(vbat_tenths_at_curve(4353, VBAT_CURVE_SIC_4520) == t_4353, "Si/C curve dispatch");
	CHECK(vbat_estimate_tenths_curve(4353, 105, 1, 1, VBAT_CURVE_SIC_4520) == t_4353, "Si/C plugged no sag");
	CHECK(vbat_estimate_tenths_curve(4248, 105, 0, 0, VBAT_CURVE_SIC_4520) == t_4353, "Si/C unplugged +105 mV sag");
	CHECK(vbat_uefi_estimate_tenths_sic(97, 1, 4353, 0) == t_4353, "UEFI estimated overrides stale 97%%");
	CHECK(vbat_uefi_estimate_tenths_sic(90, 0, 4353, 0) == 900, "UEFI non-estimated agrees within 15 pts");
	CHECK(vbat_uefi_estimate_tenths_sic(15, 0, 4353, 0) == t_4353, "UEFI stale 15%% replaced by Si/C voltage");

	/* OP15 PMIH010x iin (ch 0x2717): 500 mA USB SDP reads 0x991..0x99b -> charging under VBAT_IIN_CHARGING_INFINITI */
	CHECK(vbat_charging_now(1, 0x0994, VBAT_IIN_CHARGING_INFINITI) == 1, "OP15 0x994 USB SDP charges");
	CHECK(vbat_charging_now(1, 0x1cbd, VBAT_IIN_CHARGING_INFINITI) == 1, "OP15 0x1cbd fast charger charges");
	CHECK(vbat_charging_now(1, 0x0000, VBAT_IIN_CHARGING_INFINITI) == 0, "OP15 0x0000 idle not charging");
	CHECK(vbat_charging_now(1, 0x0100, VBAT_IIN_CHARGING_INFINITI) == 0, "OP15 0x0100 noise not charging");
	CHECK(vbat_charging_now(1, 0xfffc, VBAT_IIN_CHARGING_INFINITI) == 0, "OP15 0xfffc negative not charging");
	CHECK(vbat_charging_now(0, 0x0994, VBAT_IIN_CHARGING_INFINITI) == 0, "OP15 cable out never charging");
}

static void
test_charging_debounce_and_display(void)
{
	struct vbat_charge ch = { .charging = -1, .against = 0 };

	/* Cable unplugged -> never charging regardless of iin */
	CHECK(vbat_charging_now(0, 0x2000, VBAT_IIN_CHARGING) == 0, "cable out");
	/* Cable unknown (-1) with no iin reading -> treated as charging */
	CHECK(vbat_charging_now(-1, -1, VBAT_IIN_CHARGING) == 1, "unknown cable + no iin");
	/* Signed 16-bit slightly-negative iin code 0xfffc -> below threshold -> not charging */
	CHECK(vbat_charging_now(1, 0xfffc, VBAT_IIN_CHARGING) == 0, "signed negative 0xfffc");
	/* Real-world log values: 0x98a discharges, 0x1cbd charges */
	CHECK(vbat_charging_now(1, 0x098a, VBAT_IIN_CHARGING) == 0, "0x98a weak port");
	CHECK(vbat_charging_now(1, 0x1cbd, VBAT_IIN_CHARGING) == 1, "0x1cbd charging");
	/* Threshold 0 -> cable in always means charging */
	CHECK(vbat_charging_now(1, 0x0000, 0) == 1, "threshold 0");

	/* First look initializes immediately */
	CHECK(vbat_charge_look(&ch, 0, 1) == 0, "init not charging");
	/* One look saying charging does NOT flip yet (VBAT_CHARGE_LOOKS == 2) */
	CHECK(vbat_charge_look(&ch, 1, 1) == 0, "1st look against");
	/* Second consecutive look flips to charging */
	CHECK(vbat_charge_look(&ch, 1, 1) == 1, "2nd look flips");
	/* Single dip back to 0 does not flip */
	CHECK(vbat_charge_look(&ch, 0, 1) == 1, "single dip ignored");
	/* Cable unplugged flips to 0 immediately */
	CHECK(vbat_charge_look(&ch, 0, 0) == 0, "unplug immediate");

	/* Load sag compensation: applied ONLY when genuinely discharging (cable == 0 && !charging) */
	int est_dis = vbat_estimate_tenths(3720, 105, 0, 0);
	int est_chg = vbat_estimate_tenths(3720, 105, 1, 1);
	CHECK(est_dis > est_chg, "sag added when discharging (%d > %d)", est_dis, est_chg);
	CHECK(est_dis == vbat_tenths_at(3825), "discharging adds +105 mV sag (got %d)", est_dis);
	/* Plugged in at taper/full (cable == 1, charging == 0): must NOT add +105 mV SOC inflation */
	int est_taper = vbat_estimate_tenths(4342, 105, 1, 0);
	CHECK(est_taper == vbat_tenths_at(4342) && est_taper < 1000,
	    "plugged taper 4342 mV not inflated to 100.0%% (got %d)", est_taper);
	/* Unknown cable (-1, assumed plugged): must NOT add +105 mV inflation */
	int est_unk = vbat_estimate_tenths(4342, 105, -1, 0);
	CHECK(est_unk == vbat_tenths_at(4342), "unknown cable not inflated (got %d)", est_unk);
	/* Temperature sentinel defined for voltage-only reporting */
	CHECK(VBAT_TEMP_UNKNOWN == INT32_MIN, "VBAT_TEMP_UNKNOWN sentinel");

	/* Displayed percentage clamping: first look sets directly, charging climbs at most 1 tenth/look */
	int shown = vbat_shown_tenths(-1, 500, 1);
	CHECK(shown == 500, "first look exact");
	shown = vbat_shown_tenths(shown, 550, 1);
	CHECK(shown == 501, "charging climbs max 1 tenth/look (got %d)", shown);
	/* Discharging does not rise on a small voltage bounce */
	CHECK(vbat_shown_tenths(500, 520, 0) == 500, "discharging ignores small upward bounce");
	/* Status mapping: 2 = discharging, 1 = charging, 3 = on charger not charging, 4 = full */
	CHECK(vbat_status(0, 0, 500) == 2, "unplugged -> 2");
	CHECK(vbat_status(1, 1, 500) == 1, "charging -> 1");
	CHECK(vbat_status(1, 0, 500) == 3, "plugged not charging -> 3");
	CHECK(vbat_status(1, 1, 1000) == 4, "full -> 4");
	CHECK(vbat_status(1, 0, 1000) == 4, "full not charging -> 4");
}

static void
test_plug_watch(void)
{
	struct plug_watch w;

	plug_watch_reset(&w);
	CHECK(plug_watch_look_ms(0) == 0, "0 disabled");
	CHECK(plug_watch_look_ms(10) == PLUG_LOOK_MS_LEAST, "clamped low");
	CHECK(plug_watch_look_ms(99999) == PLUG_LOOK_MS_MOST, "clamped high");
	CHECK(plug_watch_look_ms(1000) == 1000, "in-range preserved");

	/* Before first round, look decides nothing */
	CHECK(!plug_watch_look(&w, 1, 1000), "no round yet");
	/* Round learns unplugged */
	plug_watch_round(&w, 0);
	CHECK(!plug_watch_look(&w, 0, 1500), "same state");
	CHECK(!plug_watch_look(&w, -1, 1600), "failed look ignored");

	/* Plug event at t=2000 triggers immediate round + follow-ups at 3000 & 5000 */
	CHECK(plug_watch_look(&w, 1, 2000), "plug detected");
	CHECK(w.changes == 1u, "change counted");
	CHECK(!plug_watch_due(&w, 2999), "not due at 2999");
	CHECK(plug_watch_due(&w, 3000), "first follow-up due at 3000");
	CHECK(!plug_watch_due(&w, 3001), "consumed once");
	CHECK(!plug_watch_due(&w, 4999), "second not due yet");
	CHECK(plug_watch_due(&w, 5000), "second follow-up due at 5000");
	CHECK(!plug_watch_due(&w, 6000), "none left");
}

static void
test_ntc_thermistor(void)
{
	/* ADC5-Gen4 DIG_PARAM & DELAY_CTL register bitfield encoding */
	CHECK(vbat_adc_dig_param(0xc3u, VBAT_ADC_CAL_RATIOMETRIC, VBAT_ADC_DECIM_1360) == 0xdbu,
	    "ratiometric DIG_PARAM preserves unrelated bits: %#x",
	    vbat_adc_dig_param(0xc3u, VBAT_ADC_CAL_RATIOMETRIC, VBAT_ADC_DECIM_1360));
	CHECK(vbat_adc_dig_param(0x00u, VBAT_ADC_CAL_RATIOMETRIC, VBAT_ADC_DECIM_1360) == ((1u << 4) | (2u << 2)),
	    "ratiometric DIG_PARAM = 0x18");
	CHECK(vbat_adc_dig_param(0x00u, VBAT_ADC_CAL_ABSOLUTE, VBAT_ADC_DECIM_1360) == ((2u << 4) | (2u << 2)),
	    "absolute DIG_PARAM = 0x28");
	CHECK(vbat_adc_delay_ctl(VBAT_ADC_SETTLE_15US) == 0u, "15 us settle = 0");
	CHECK(vbat_adc_delay_ctl(VBAT_ADC_SETTLE_200US) == 2u, "200 us settle = 2");

	/* Reference resistance points for NTCG104EF104 (R25=100k, B25/50=4250K, B25/85=4311K) */
	CHECK(vbat_ntc_millic_from_ohms(100000u) >= 24995 && vbat_ntc_millic_from_ohms(100000u) <= 25005,
	    "100 kOhm -> 25.00 C (got %d mC)", vbat_ntc_millic_from_ohms(100000u));
	CHECK(vbat_ntc_millic_from_ohms(33195u) >= 49990 && vbat_ntc_millic_from_ohms(33195u) <= 50010,
	    "33.195 kOhm -> 50.00 C (got %d mC)", vbat_ntc_millic_from_ohms(33195u));
	CHECK(vbat_ntc_millic_from_ohms(8872u) >= 84990 && vbat_ntc_millic_from_ohms(8872u) <= 85010,
	    "8.872 kOhm -> 85.00 C (got %d mC)", vbat_ntc_millic_from_ohms(8872u));
	CHECK(vbat_ntc_millic_from_ohms(400000u) < 0 && vbat_ntc_millic_from_ohms(2500u) > 120000,
	    "wide range -40..125 C sign and span");

	/* Ratiometric raw ADC5-Gen4 (FS=0xffff, 100k PU) accuracy at 0 C, 25 C, 30 C, 45 C, 60 C */
	static const struct {
		const char *label;
		uint32_t ohms;
		int32_t expected_c100;
		int32_t tol_c100;
	} pts[] = {
		{ "0 C",  355569u,    0, 2 },
		{ "25 C", 100000u, 2500, 2 },
		{ "30 C",  79233u, 3000, 2 },
		{ "45 C",  40902u, 4500, 2 },
		{ "60 C",  22219u, 6000, 2 },
	};
	for (unsigned i = 0; i < sizeof(pts) / sizeof(pts[0]); i++) {
		/* code = round(FS * R / (R + Rpu)) */
		uint64_t num = (uint64_t)VBAT_NTC_FULL_SCALE * pts[i].ohms + (pts[i].ohms + VBAT_NTC_PULL_UP_OHMS) / 2u;
		int code = (int)(num / (pts[i].ohms + VBAT_NTC_PULL_UP_OHMS));
		int32_t got = vbat_ntc_hundredths(code, VBAT_NTC_FULL_SCALE);
		int32_t diff = got > pts[i].expected_c100 ? got - pts[i].expected_c100 : pts[i].expected_c100 - got;

		CHECK(got != VBAT_TEMP_UNKNOWN && diff <= pts[i].tol_c100,
		    "NTC %s (code %#x): got %d, expected %d +/- %d",
		    pts[i].label, code, got, pts[i].expected_c100, pts[i].tol_c100);
	}
	/* 0x8000 at FS=0xffff is right at 25.00 C */
	CHECK(vbat_ntc_hundredths(0x8000, VBAT_NTC_FULL_SCALE) == 2500,
	    "0x8000 -> 25.00 C (got %d)", vbat_ntc_hundredths(0x8000, VBAT_NTC_FULL_SCALE));
	/* Gen3 FS=0x4000 override: 0x2000 -> 25.00 C */
	CHECK(vbat_ntc_hundredths(0x2000, 0x4000u) == 2500,
	    "Gen3 0x2000/0x4000 -> 25.00 C (got %d)", vbat_ntc_hundredths(0x2000, 0x4000u));

	/* Faults: short (0 / negative), open (FS / >FS), invalid FS, out-of-bounds (< -20 C or > +95 C) -> VBAT_TEMP_UNKNOWN */
	CHECK(vbat_ntc_hundredths(-1, VBAT_NTC_FULL_SCALE) == VBAT_TEMP_UNKNOWN, "negative code");
	CHECK(vbat_ntc_hundredths(0, VBAT_NTC_FULL_SCALE) == VBAT_TEMP_UNKNOWN, "shorted code 0");
	CHECK(vbat_ntc_hundredths(0xffff, VBAT_NTC_FULL_SCALE) == VBAT_TEMP_UNKNOWN, "open code 0xffff");
	CHECK(vbat_ntc_hundredths(0x10000, VBAT_NTC_FULL_SCALE) == VBAT_TEMP_UNKNOWN, "over-range code");
	CHECK(vbat_ntc_hundredths(0x8000, 1u) == VBAT_TEMP_UNKNOWN, "invalid FS=1");
	CHECK(vbat_ntc_hundredths(1, VBAT_NTC_FULL_SCALE) == VBAT_TEMP_UNKNOWN, "near-short >95 C rejected");
	CHECK(vbat_ntc_hundredths(0xfffe, VBAT_NTC_FULL_SCALE) == VBAT_TEMP_UNKNOWN, "near-open <-20 C rejected");

	/* Strictly monotonic temperature curve: higher code => higher resistance => lower or equal temperature */
	int32_t prev = 100000;
	unsigned valid_samples = 0;
	for (int code = 1; code < (int)VBAT_NTC_FULL_SCALE; code += 64) {
		int32_t t = vbat_ntc_hundredths(code, VBAT_NTC_FULL_SCALE);
		if (t != VBAT_TEMP_UNKNOWN) {
			CHECK(t >= VBAT_NTC_MIN_HUNDREDTHS && t <= VBAT_NTC_MAX_HUNDREDTHS,
			    "bounded at code %#x: %d", code, t);
			CHECK(t <= prev, "non-monotonic NTC at code %#x: %d > %d", code, t, prev);
			prev = t;
			valid_samples++;
		}
	}
	CHECK(valid_samples > 700, "expected broad valid range across -20..95 C (got %u samples)", valid_samples);

	/* Astra #4: extreme near-full-scale cold ADC codes & huge resistances (zero UB/overflow, monotone decreasing) */
	{
		uint64_t r65000 = vbat_ntc_ohms(65000, VBAT_NTC_FULL_SCALE, VBAT_NTC_PULL_UP_OHMS);
		uint64_t r65500 = vbat_ntc_ohms(65500, VBAT_NTC_FULL_SCALE, VBAT_NTC_PULL_UP_OHMS);
		uint64_t r65534 = vbat_ntc_ohms(65534, VBAT_NTC_FULL_SCALE, VBAT_NTC_PULL_UP_OHMS);
		int32_t t65000 = vbat_ntc_millic_from_ohms(r65000);
		int32_t t65500 = vbat_ntc_millic_from_ohms(r65500);
		int32_t t65534 = vbat_ntc_millic_from_ohms(r65534);
		int32_t t_1g = vbat_ntc_millic_from_ohms(1000000000ULL);
		int32_t t_10g = vbat_ntc_millic_from_ohms(10000000000ULL);
		int32_t t_clamp = vbat_ntc_millic_from_ohms(1ull << 40);

		CHECK(r65000 < r65500 && r65500 < r65534,
		    "near-FS resistances monotone: %llu < %llu < %llu",
		    (unsigned long long)r65000, (unsigned long long)r65500, (unsigned long long)r65534);
		CHECK(t65000 != VBAT_TEMP_UNKNOWN && t65500 != VBAT_TEMP_UNKNOWN && t65534 != VBAT_TEMP_UNKNOWN,
		    "near-FS millic valid: %d / %d / %d", t65000, t65500, t65534);
		CHECK(t65000 > t65500 && t65500 > t65534 && t65534 > -200000,
		    "near-FS cold temperatures strictly monotone decreasing: %d > %d > %d",
		    t65000, t65500, t65534);
		CHECK(t_1g < -50000 && t_1g > t_10g && t_10g > t_clamp && t_clamp > -200000,
		    "1G/10G/2^40 ohm temperatures monotone decreasing without overflow: %d > %d > %d",
		    t_1g, t_10g, t_clamp);
		/* Verify ln_q32 stays strictly non-decreasing across power-of-two boundaries near 2^32..2^40 */
		CHECK(vbat_ntc_ln_q32(0xffffffffULL) < vbat_ntc_ln_q32(0x100000000ULL) &&
		    vbat_ntc_ln_q32(0x1ffffffffULL) < vbat_ntc_ln_q32(0x200000000ULL) &&
		    vbat_ntc_ln_q32(1000000000ULL) < vbat_ntc_ln_q32(1ull << 40),
		    "vbat_ntc_ln_q32 monotone across high-bit boundaries");
	}
}

static void
test_bcl_power_meter(void)
{
	/* Peripheral validation: accept PMIC7 (0x09) and PMIC5 (0x16); fail-closed on wrong type, bad subtype, or monitor disabled */
	CHECK(vbat_bcl_id_ok(VBAT_BCL_PERPH_TYPE_PMIC7, 0x02u, 0x80u) == 1, "valid PMIC7 SM8850 BCL (0x09/0x02/0x80)");
	CHECK(vbat_bcl_id_ok(VBAT_BCL_PERPH_TYPE_COMP, 0x05u, 0x80u) == 1, "valid PMIC5 BCL type/subtype/mon_en");
	CHECK(vbat_bcl_id_ok(0x02u, 0x05u, 0x80u) == 0, "wrong type rejected");
	CHECK(vbat_bcl_id_ok(VBAT_BCL_PERPH_TYPE_PMIC7, 0x00u, 0x80u) == 0, "PMIC7 subtype 0x00 rejected");
	CHECK(vbat_bcl_id_ok(VBAT_BCL_PERPH_TYPE_PMIC7, 0xffu, 0x80u) == 0, "PMIC7 subtype 0xff rejected");
	CHECK(vbat_bcl_id_ok(VBAT_BCL_PERPH_TYPE_PMIC7, 0x02u, 0x00u) == 0, "PMIC7 disabled monitor rejected");
	CHECK(vbat_bcl_id_ok(VBAT_BCL_PERPH_TYPE_COMP, 0x00u, 0x80u) == 0, "subtype 0x00 rejected");
	CHECK(vbat_bcl_id_ok(VBAT_BCL_PERPH_TYPE_COMP, 0xffu, 0x80u) == 0, "subtype 0xff rejected");
	CHECK(vbat_bcl_id_ok(VBAT_BCL_PERPH_TYPE_COMP, 0x05u, 0x00u) == 0, "disabled monitor rejected");
	CHECK(vbat_bcl_is_pmic7(5u) == 1 && vbat_bcl_is_pmic7(7u) == 1 && vbat_bcl_is_pmic7(4u) == 0,
	    "DIG_MAJOR_REV >= 5 selects PMIC7 16-bit mode");

	/* PMIC5 8-bit VBAT scaling: 49.827 mV/LSB, with 1S and 2S pack normalization */
	CHECK(vbat_bcl_vbat_mv(0x00u, 1u) == -1, "raw 0 rejected");
	CHECK(vbat_bcl_vbat_mv(0x7fu, 1u) == -1, "PMIC5 raw 0x7f invalid code rejected");
	CHECK(vbat_bcl_vbat_mv(0xffu, 1u) == -1, "raw 0xff rejected");
	CHECK(vbat_bcl_vbat_mv(20u, 1u) == -1, "below 2500 mV rejected");
	int32_t v1s = vbat_bcl_vbat_mv(80u, 1u); /* 80 * 49.827 = 3986 mV */
	CHECK(v1s == 3986, "1S raw 80 -> 3986 mV (got %d)", v1s);
	int32_t v2s_scaled = vbat_bcl_vbat_mv(80u, 2u); /* per-cell 3986 -> 2S pack 7972 mV */
	CHECK(v2s_scaled == 7972, "2S per-cell raw 80 -> 7972 mV pack (got %d)", v2s_scaled);
	int32_t v2s_direct = vbat_bcl_vbat_mv(160u, 2u); /* already 7972 mV pack */
	CHECK(v2s_direct == 7972, "2S direct raw 160 -> 7972 mV pack (got %d)", v2s_direct);
	CHECK(vbat_bcl_vbat_mv(200u, 2u) == -1, "above 9400 mV rejected");

	/* PMIC7 16-bit LE VBAT scaling: 194.637 uV/LSB (bcl_pmic5.ko bcl_read_vbat_tz) */
	CHECK(vbat_bcl_vbat_mv_pmic7(0x0000u, 1u) == -1, "PMIC7 raw 0x0000 rejected");
	CHECK(vbat_bcl_vbat_mv_pmic7(0x7fffu, 1u) == -1, "PMIC7 raw 0x7fff invalid code rejected");
	CHECK(vbat_bcl_vbat_mv_pmic7(0xffffu, 1u) == -1, "PMIC7 raw 0xffff rejected");
	CHECK(vbat_bcl_vbat_mv_pmic7(22300u, 1u) == 4340, "PMIC7 1S raw 22300 -> 4340 mV (got %d)",
	    vbat_bcl_vbat_mv_pmic7(22300u, 1u));
	CHECK(vbat_bcl_vbat_mv_pmic7(22300u, 2u) == 8680, "PMIC7 2S scaled raw 22300 -> 8680 mV (got %d)",
	    vbat_bcl_vbat_mv_pmic7(22300u, 2u));

	/* PMIC5 8-bit signed IBAT scaling: 78.127 mA/LSB (10A FG) and 39.063 mA/LSB (5A QG) */
	CHECK(vbat_bcl_ibat_ma(0x00u, 0) == 0, "0 mA");
	CHECK(vbat_bcl_ibat_ma(10u, 0) == 781, "10 LSB FG -> +781 mA (got %d)", vbat_bcl_ibat_ma(10u, 0));
	CHECK(vbat_bcl_ibat_ma(10u, 1) == 391, "10 LSB QG -> +391 mA (got %d)", vbat_bcl_ibat_ma(10u, 1));
	CHECK(vbat_bcl_ibat_ma((uint8_t)-10, 0) == -781, "-10 LSB charging -> -781 mA (got %d)", vbat_bcl_ibat_ma((uint8_t)-10, 0));
	CHECK(vbat_bcl_ibat_ma(0x7fu, 0) == 9922, "max positive +127 -> 9922 mA");
	CHECK(vbat_bcl_ibat_ma(0x80u, 0) == -10000, "min negative -128 -> -10000 mA");

	/* PMIC7 16-bit signed IBAT scaling: 156.255 uA/LSB (pmih010x_data) */
	CHECK(vbat_bcl_ibat_ma_pmic7(0x0000u, 0) == 0, "PMIC7 0 mA");
	CHECK(vbat_bcl_ibat_ma_pmic7(3200u, 0) == 500, "PMIC7 +3200 LSB -> +500 mA (got %d)",
	    vbat_bcl_ibat_ma_pmic7(3200u, 0));
	CHECK(vbat_bcl_ibat_ma_pmic7(3200u, 1) == 250, "PMIC7 QG half-scale +3200 LSB -> +250 mA (got %d)",
	    vbat_bcl_ibat_ma_pmic7(3200u, 1));
	CHECK(vbat_bcl_ibat_ma_pmic7((uint16_t)(int16_t)-3200, 0) == -500, "PMIC7 -3200 LSB charging -> -500 mA (got %d)",
	    vbat_bcl_ibat_ma_pmic7((uint16_t)(int16_t)-3200, 0));
	CHECK(vbat_bcl_ibat_ma_pmic7(0x7fffu, 0) == 5120, "PMIC7 max +32767 -> +5120 mA (got %d)",
	    vbat_bcl_ibat_ma_pmic7(0x7fffu, 0));
	CHECK(vbat_bcl_ibat_ma_pmic7(0x8000u, 0) == -5120, "PMIC7 min -32768 -> -5120 mA (got %d)",
	    vbat_bcl_ibat_ma_pmic7(0x8000u, 0));

	/* Overflow-safe power_mw math */
	CHECK(vbat_bcl_power_mw(4340, 500) == 2170, "PMIC7 4.340 V * 500 mA = 2170 mW (got %d)", vbat_bcl_power_mw(4340, 500));
	CHECK(vbat_bcl_power_mw(7972, 391) == 3117, "7.972 V * 391 mA = 3117 mW (got %d)", vbat_bcl_power_mw(7972, 391));
	CHECK(vbat_bcl_power_mw(7972, -1000) == -7972, "charging negative power = -7972 mW");
	CHECK(vbat_bcl_power_mw(9400, 9922) == 93267, "high-power no 32-bit overflow = 93267 mW");
	CHECK(vbat_bcl_power_mw(-1, 500) == 0 && vbat_bcl_power_mw(0, 500) == 0, "invalid voltage -> 0 mW");

	/* Astra 6.3 #6: Race-free packed 64-bit BCL accumulator (20-bit count + 44-bit signed sum_mw) + atomic drain */
	{
		volatile uint64_t accum = 0ULL;
		int32_t avg = 12345;
		uint64_t drained;

		/* Empty drain returns 0 */
		drained = __atomic_exchange_n(&accum, 0ULL, __ATOMIC_ACQ_REL);
		CHECK(vbat_bcl_accum_avg(drained, &avg) == 0 && avg == 12345, "empty BCL accum drain returns 0");

		/* Positive discharge samples: 3000, 4000, 5000 -> avg 4000 */
		const int32_t pos_samples[3] = { 3000, 4000, 5000 };
		for (unsigned i = 0; i < 3u; i++) {
			uint64_t cur = __atomic_load_n(&accum, __ATOMIC_RELAXED), next;
			do {
				next = vbat_bcl_accum_add(cur, pos_samples[i]);
			} while (!__atomic_compare_exchange_n(&accum, &cur, next, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED));
		}
		drained = __atomic_exchange_n(&accum, 0ULL, __ATOMIC_ACQ_REL);
		CHECK(vbat_bcl_accum_count(drained) == 3u && vbat_bcl_accum_sum(drained) == 12000LL &&
		    vbat_bcl_accum_avg(drained, &avg) == 1 && avg == 4000,
		    "packed positive drain: count=%u sum=%lld avg=%d",
		    vbat_bcl_accum_count(drained), (long long)vbat_bcl_accum_sum(drained), avg);
		/* Second drain immediately after is empty */
		CHECK(vbat_bcl_accum_avg(__atomic_exchange_n(&accum, 0ULL, __ATOMIC_ACQ_REL), &avg) == 0,
		    "second consecutive drain is empty");

		/* Negative charging samples + mixed sign samples */
		uint64_t p = 0ULL;
		p = vbat_bcl_accum_add(p, -8000);
		p = vbat_bcl_accum_add(p, -4000);
		p = vbat_bcl_accum_add(p, 3000);
		CHECK(vbat_bcl_accum_count(p) == 3u && vbat_bcl_accum_sum(p) == -9000LL &&
		    vbat_bcl_accum_avg(p, &avg) == 1 && avg == -3000,
		    "packed signed charging/mixed avg=%d (expected -3000)", avg);

		/* Saturation guards: count at 0xfffff and sum near +/- 2^43 never wrap or corrupt ratio */
		uint64_t max_cnt = vbat_bcl_accum_pack(VBAT_BCL_ACCUM_COUNT_MAX, 5000000LL);
		CHECK(vbat_bcl_accum_add(max_cnt, 1000) == max_cnt, "count saturation preserves exact packed value");
		uint64_t max_sum = vbat_bcl_accum_pack(10u, VBAT_BCL_ACCUM_SUM_MAX);
		CHECK(vbat_bcl_accum_add(max_sum, 1) == max_sum, "positive sum saturation does not overflow");
		uint64_t min_sum = vbat_bcl_accum_pack(10u, VBAT_BCL_ACCUM_SUM_MIN);
		CHECK(vbat_bcl_accum_sum(min_sum) == VBAT_BCL_ACCUM_SUM_MIN &&
		    vbat_bcl_accum_add(min_sum, -1) == min_sum, "negative sum saturation does not underflow");
	}
}

int
main(void)
{
	test_adc_microvolts();
	test_cell_scaling_1s_2s();
	test_voltage_curve();
	test_op15_sic_curve_and_iin();
	test_charging_debounce_and_display();
	test_plug_watch();
	test_ntc_thermistor();
	test_bcl_power_meter();
	if (failures != 0) {
		fprintf(stderr, "vbat_test: %d failure(s)\n", failures);
		return 1;
	}
	printf("vbat_test: all checks ok\n");
	return 0;
}
