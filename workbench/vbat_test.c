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

int
main(void)
{
	test_adc_microvolts();
	test_cell_scaling_1s_2s();
	test_voltage_curve();
	test_op15_sic_curve_and_iin();
	test_charging_debounce_and_display();
	test_plug_watch();
	if (failures != 0) {
		fprintf(stderr, "vbat_test: %d failure(s)\n", failures);
		return 1;
	}
	printf("vbat_test: all checks ok\n");
	return 0;
}
