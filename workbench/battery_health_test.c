/* SPDX-License-Identifier: MPL-2.0 */
/*
 * Host unit tests for components/power/battery_health_core.h:
 *   - OP15 7300 mAh fallback, health % rounding and clamping
 *   - KV and USB-PD stats string parsing and bounds checks
 *   - Protocol classification, temperature rounding, live wattage priority
 *   - Summary formatting, service threshold (<80%), read-only PMIC check
 *   - Unknown/service specifier ID filtering
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../components/power/battery_health_core.h"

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
health_pct_and_op15_default(void)
{
	uint32_t out_full = 0, out_design = 0;

	CHECK(RW_BH_DEFAULT_DESIGN_MAH == 7300u, "OP15 nominal design capacity is 7300 mAh, got %u",
	    RW_BH_DEFAULT_DESIGN_MAH);

	/* Zero / invalid inputs fall back to OP15 7300 mAh -> 100% */
	CHECK(rw_bh_compute_health_pct(0, 0, &out_full, &out_design) == 100u, "zero fallback");
	CHECK(out_full == 7300u && out_design == 7300u, "fallback capacities %u / %u", out_full, out_design);

	/* Out-of-range design (<500 or >20000) falls back to 7300 mAh */
	CHECK(rw_bh_compute_health_pct(6570, 499, &out_full, &out_design) == 90u, "low design fallback");
	CHECK(out_full == 6570u && out_design == 7300u, "got %u / %u", out_full, out_design);
	CHECK(rw_bh_compute_health_pct(6570, 20001, &out_full, &out_design) == 90u, "high design fallback");
	CHECK(out_design == 7300u, "high design fell back to 7300, got %u", out_design);

	/* Exact OP15 pack ratio & half-up rounding */
	CHECK(rw_bh_compute_health_pct(7300, 7300, NULL, NULL) == 100u, "100%%");
	CHECK(rw_bh_compute_health_pct(7500, 7300, NULL, NULL) == RW_BH_MAX_PCT, "clamped above 100%%");
	CHECK(rw_bh_compute_health_pct(5840, 7300, NULL, NULL) == 80u, "exact 80%%");
	CHECK(rw_bh_compute_health_pct(5803, 7300, NULL, NULL) == 79u, "79.49%% rounds down to 79%%");
	CHECK(rw_bh_compute_health_pct(5804, 7300, NULL, NULL) == 80u, "79.51%% rounds up to 80%%");

	/* Lower clamp at RW_BH_MIN_PCT (50%) */
	CHECK(rw_bh_compute_health_pct(1000, 7300, &out_full, &out_design) == RW_BH_MIN_PCT, "clamped at 50%%");
	CHECK(out_full == 1000u && out_design == 7300u, "kept raw valid full=%u design=%u", out_full, out_design);

	/* Out-of-range full (<250 or >25000) falls back to design */
	CHECK(rw_bh_compute_health_pct(249, 7300, &out_full, &out_design) == 100u, "too-small full fallback");
	CHECK(out_full == 7300u, "full fell back to design, got %u", out_full);
	CHECK(rw_bh_compute_health_pct(25001, 7300, &out_full, &out_design) == 100u, "too-large full fallback");
	CHECK(out_full == 7300u, "full fell back to design, got %u", out_full);
}

static void
kv_and_pd_stats_parsing(void)
{
	int64_t val = -1;
	rw_bh_metrics_t m;

	CHECK(!rw_bh_parse_kv_i64(NULL, "a", &val), "NULL src");
	CHECK(!rw_bh_parse_kv_i64("a=1", NULL, &val), "NULL key");
	CHECK(!rw_bh_parse_kv_i64("a=1", "a", NULL), "NULL out");
	CHECK(!rw_bh_parse_kv_i64("a=abc", "a", &val), "non-numeric");
	CHECK(!rw_bh_parse_kv_i64("aa=12", "a", &val), "prefix must not match");
	CHECK(rw_bh_parse_kv_i64("  foo=-42, bar=99\tbaz=0\n", "foo", &val) && val == -42, "negative kv");
	CHECK(rw_bh_parse_kv_i64("  foo=-42, bar=99\tbaz=0\n", "bar", &val) && val == 99, "comma kv");
	CHECK(rw_bh_parse_kv_i64("  foo=-42, bar=99\tbaz=0\n", "baz", &val) && val == 0, "tab kv");

	memset(&m, 0, sizeof(m));
	CHECK(!rw_bh_parse_pd_stats(NULL, &m), "NULL stats");
	CHECK(!rw_bh_parse_pd_stats("online=1", NULL), "NULL metrics");
	CHECK(!rw_bh_parse_pd_stats("unrelated=5", &m), "no known keys");

	/* Normal PD PPS stats with derived live_mw = 9000 * 3000 / 1000 = 27000 mW */
	CHECK(rw_bh_parse_pd_stats("online=1 real_type=8 pps=1 epr=0 live_mv=9000 live_ma=3000 max_w=100 pmic_wr=0", &m),
	    "parsed PD stats");
	CHECK(m.pd_online == 1 && m.pd_real_type == 8 && m.pd_pps_active == 1 && m.pd_epr_active == 0, "flags");
	CHECK(m.pd_live_mv == 9000 && m.pd_live_ma == 3000 && m.pd_live_mw == 27000, "derived mw=%lld",
	    (long long)m.pd_live_mw);
	CHECK(m.adapter_watts == 100 && m.pmic_writes == 0u, "max_w=%d pmic_wr=%u", m.adapter_watts, m.pmic_writes);

	/* Alternate key aliases & out-of-range clamping to 0 */
	memset(&m, 0, sizeof(m));
	CHECK(rw_bh_parse_pd_stats("type=6 pps_active=0 epr_active=2 vbus_mv=99999 curr_ma=-5 mw=400000 pmic_writes=3", &m),
	    "parsed aliases");
	CHECK(m.pd_real_type == 6 && m.pd_epr_active == 1, "epr normalized to 1");
	CHECK(m.pd_live_mv == 0 && m.pd_live_ma == 0 && m.pd_live_mw == 0, "out-of-range clamped to 0");
	CHECK(m.pmic_writes == 3u, "pmic_writes=%u", m.pmic_writes);
}

static void
protocol_temp_and_power(void)
{
	rw_bh_metrics_t m;

	CHECK(strcmp(rw_bh_classify_protocol(NULL), "未充电") == 0, "NULL protocol");
	memset(&m, 0, sizeof(m));
	CHECK(strcmp(rw_bh_classify_protocol(&m), "未充电") == 0, "disconnected");

	m.external_connected = true;
	CHECK(strcmp(rw_bh_classify_protocol(&m), "USB 充电") == 0, "basic USB");

	m.adapter_watts = 15;
	CHECK(strcmp(rw_bh_classify_protocol(&m), "快充") == 0, "generic fast charge");

	snprintf(m.adapter_desc, sizeof(m.adapter_desc), "QC3 Adapter");
	CHECK(strcmp(rw_bh_classify_protocol(&m), "QC/HVDCP 快充") == 0, "desc QC");
	snprintf(m.adapter_desc, sizeof(m.adapter_desc), "USB-PD 65W");
	CHECK(strcmp(rw_bh_classify_protocol(&m), "USB-PD 快充") == 0, "desc PD");
	snprintf(m.adapter_desc, sizeof(m.adapter_desc), "PPS 100W");
	CHECK(strcmp(rw_bh_classify_protocol(&m), "PD PPS 快充") == 0, "desc PPS");

	m.adapter_desc[0] = '\0';
	m.pd_real_type = 0x81;
	CHECK(strcmp(rw_bh_classify_protocol(&m), "QC/HVDCP 快充") == 0, "real_type HVDCP");
	m.pd_real_type = 6;
	CHECK(strcmp(rw_bh_classify_protocol(&m), "USB-PD 快充") == 0, "real_type PD");
	m.pd_real_type = 8;
	CHECK(strcmp(rw_bh_classify_protocol(&m), "PD PPS 快充") == 0, "real_type PPS");
	m.pd_epr_active = 1;
	CHECK(strcmp(rw_bh_classify_protocol(&m), "PD 3.1 EPR 快充") == 0, "EPR takes precedence");

	/* Temperature rounding & bounds */
	CHECK(rw_bh_temp_deci_c(3424) == 342, "34.24 -> 34.2");
	CHECK(rw_bh_temp_deci_c(3425) == 343, "34.25 -> 34.3");
	CHECK(rw_bh_temp_deci_c(-54) == -5, "-0.54 -> -0.5");
	CHECK(rw_bh_temp_deci_c(-55) == -6, "-0.55 -> -0.6");
	CHECK(rw_bh_temp_deci_c(-4001) == 0 && rw_bh_temp_deci_c(12001) == 0, "out-of-range temp -> 0");

	/* Live wattage priority: pd_live_mw > adapter_mv*ma > batt_mv*instant_ma > adapter_watts */
	CHECK(rw_bh_compute_live_deci_w(NULL) == 0, "NULL deci_w");
	memset(&m, 0, sizeof(m));
	m.pd_live_mw = 27500;
	CHECK(rw_bh_compute_live_deci_w(&m) == 0, "disconnected yields 0 W");
	m.external_connected = true;
	CHECK(rw_bh_compute_live_deci_w(&m) == 275, "pd_live_mw 27.5 W");
	m.pd_live_mw = 0;
	m.adapter_mv = 9000;
	m.adapter_ma = 2000;
	CHECK(rw_bh_compute_live_deci_w(&m) == 180, "adapter 18.0 W");
	m.adapter_mv = 0;
	m.batt_mv = 4100;
	m.instant_ma = 1500;
	CHECK(rw_bh_compute_live_deci_w(&m) == 62, "batt 6.15 -> 6.2 W");
	m.instant_ma = -500;
	m.adapter_watts = 30;
	CHECK(rw_bh_compute_live_deci_w(&m) == 300, "adapter_watts 30.0 W fallback");
}

static void
summary_formatting_and_specifiers(void)
{
	rw_bh_metrics_t m;
	rw_bh_summary_t s;

	/* NULL out must not crash; NULL metrics populates OP15 7300 mAh defaults */
	rw_bh_build_summary(NULL, NULL);
	rw_bh_build_summary(NULL, &s);
	CHECK(s.max_capacity_pct == 100u && s.effective_design_mah == 7300u && s.effective_full_mah == 7300u,
	    "NULL metrics defaults");
	CHECK(s.pmic_readonly_ok && !s.is_service_recommended, "NULL metrics flags");
	CHECK(strcmp(s.cap_detail_zh, "7300 / 7300 mAh") == 0, "cap_detail_zh=%s", s.cap_detail_zh);
	CHECK(strcmp(s.summary_zh, "正常 (100%)") == 0, "summary_zh=%s", s.summary_zh);

	/* OP15 real values: 7150 / 7300 mAh, 108 cycles, charging PD PPS 27.5 W at 34.2 C */
	memset(&m, 0, sizeof(m));
	m.full_mah = 7150;
	m.design_mah = 7300;
	m.cycle_count = 108;
	m.temp_hundredths_c = 3424;
	m.external_connected = true;
	m.is_charging = true;
	m.pd_online = 1;
	m.pd_pps_active = 1;
	m.pd_live_mw = 27500;
	rw_bh_build_summary(&m, &s);
	CHECK(s.max_capacity_pct == 98u && s.cycle_count == 108u && !s.is_service_recommended && s.pmic_readonly_ok,
	    "OP15 healthy pack: pct=%u cyc=%u", s.max_capacity_pct, s.cycle_count);
	CHECK(strcmp(s.summary_zh, "正常 (98%)") == 0, "summary_zh=%s", s.summary_zh);
	CHECK(strcmp(s.cap_detail_zh, "7150 / 7300 mAh") == 0, "cap_detail_zh=%s", s.cap_detail_zh);
	CHECK(strcmp(s.charge_status_zh, "PD PPS 快充 · 27.5 W · 34.2°C") == 0, "charge_status_zh=%s",
	    s.charge_status_zh);

	/* Service recommended (<80%), cycle count clamp (>20000 -> 0), pmic_writes > 0, fully charged */
	m.full_mah = 5600; /* 76.7% -> 77% */
	m.cycle_count = 25000;
	m.pmic_writes = 1;
	m.fully_charged = true;
	m.temp_hundredths_c = -125; /* -1.3 C */
	rw_bh_build_summary(&m, &s);
	CHECK(s.max_capacity_pct == 77u && s.is_service_recommended && !s.pmic_readonly_ok && s.cycle_count == 0u,
	    "degraded pack flags");
	CHECK(strcmp(s.summary_zh, "建议维修 (77%)") == 0, "summary_zh=%s", s.summary_zh);
	CHECK(strcmp(s.charge_status_zh, "已充满 · -1.3°C") == 0, "charge_status_zh=%s", s.charge_status_zh);

	/* Discharging with temperature */
	m.external_connected = false;
	m.pd_online = 0;
	m.fully_charged = false;
	m.temp_hundredths_c = 2850;
	rw_bh_build_summary(&m, &s);
	CHECK(strcmp(s.charge_status_zh, "未充电 · 28.5°C") == 0, "discharging=%s", s.charge_status_zh);

	/* Specifier ID stripping */
	CHECK(!rw_bh_should_strip_unknown_specifier_id(NULL), "NULL id");
	CHECK(!rw_bh_should_strip_unknown_specifier_id(""), "empty id");
	CHECK(!rw_bh_should_strip_unknown_specifier_id("BATTERY_HEALTH_MAXIMUM_CAPACITY"), "keep normal id");
	CHECK(rw_bh_should_strip_unknown_specifier_id("PPC_BATTERY_HEALTH_UNKNOWN"), "strip unknown");
	CHECK(rw_bh_should_strip_unknown_specifier_id("BATTERY_SERVICE_OPTION_CELL"), "strip service option");
	CHECK(rw_bh_should_strip_unknown_specifier_id("BATTERY_SERVICE_RECOMMENDED_MSG"), "strip service recommended");
}

static void
charge_limit_bootarg_parsing(void)
{
	/* Unset / absent / explicit 0 */
	CHECK(rw_bh_parse_charge_limit(NULL) == 0u, "NULL bootargs -> unset");
	CHECK(rw_bh_parse_charge_limit("") == 0u, "empty bootargs -> unset");
	CHECK(rw_bh_parse_charge_limit("bootcpu=6 battery=1 vbat=1") == 0u, "absent -> unset");
	CHECK(rw_bh_parse_charge_limit("bootcpu=6 charge_limit=0 vbat=1") == 0u, "0 -> unset");

	/* Valid limits: 80, 85, 90, 95, 100 and arbitrary in-range values */
	CHECK(rw_bh_parse_charge_limit("charge_limit=80") == 80u, "80");
	CHECK(rw_bh_parse_charge_limit("charge_limit=85") == 85u, "85");
	CHECK(rw_bh_parse_charge_limit("bootcpu=6 charge_limit=90 vbat=1") == 90u, "90 mid-string");
	CHECK(rw_bh_parse_charge_limit("\tcharge_limit=95\n") == 95u, "95 whitespace-delimited");
	CHECK(rw_bh_parse_charge_limit("battery=1 charge_limit=100") == 100u, "100 at end");
	CHECK(rw_bh_parse_charge_limit("charge_limit=88") == 88u, "88 in-range");

	/* Invalid / out-of-range / overflow / malformed inputs */
	CHECK(rw_bh_parse_charge_limit("charge_limit=79") == 0u, "below min 79 -> unset");
	CHECK(rw_bh_parse_charge_limit("charge_limit=101") == 0u, "above max 101 -> unset");
	CHECK(rw_bh_parse_charge_limit("charge_limit=255") == 0u, "255 -> unset");
	CHECK(rw_bh_parse_charge_limit("charge_limit=-90") == 0u, "negative -> unset");
	CHECK(rw_bh_parse_charge_limit("charge_limit=+90") == 0u, "leading plus -> unset");
	CHECK(rw_bh_parse_charge_limit("charge_limit=") == 0u, "empty value -> unset");
	CHECK(rw_bh_parse_charge_limit("charge_limit=abc") == 0u, "non-numeric -> unset");
	CHECK(rw_bh_parse_charge_limit("charge_limit=90abc") == 0u, "trailing alpha -> unset");
	CHECK(rw_bh_parse_charge_limit("charge_limit=90%") == 0u, "trailing percent -> unset");
	CHECK(rw_bh_parse_charge_limit("charge_limit=90,100") == 0u, "trailing comma -> unset");
	CHECK(rw_bh_parse_charge_limit("charge_limit=999999999999999999999999999999") == 0u, "overflow -> unset");
	CHECK(rw_bh_parse_charge_limit("my_charge_limit=90") == 0u, "prefix mismatch -> unset");
	CHECK(rw_bh_parse_charge_limit("charge_limit_pct=90") == 0u, "key suffix mismatch -> unset");

	/* Multiple occurrences: last token wins */
	CHECK(rw_bh_parse_charge_limit("charge_limit=85 charge_limit=95") == 95u, "last valid wins");
	CHECK(rw_bh_parse_charge_limit("charge_limit=90 charge_limit=0") == 0u, "explicit 0 overrides earlier");
	CHECK(rw_bh_parse_charge_limit("charge_limit=90 charge_limit=bad") == 0u, "later invalid resets");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "health_pct_and_op15_default", health_pct_and_op15_default },
		{ "kv_and_pd_stats_parsing", kv_and_pd_stats_parsing },
		{ "protocol_temp_and_power", protocol_temp_and_power },
		{ "summary_formatting_and_specifiers", summary_formatting_and_specifiers },
		{ "charge_limit_bootarg_parsing", charge_limit_bootarg_parsing },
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
			printf("%-36s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures != 0;
		}
	}
	return 2;
}
