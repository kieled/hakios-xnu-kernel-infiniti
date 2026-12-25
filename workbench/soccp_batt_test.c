/*
 * Pure C11 zero-shim host unit test for drivers/board/soccp_batt_core.h
 * (and TimeRemaining dimensional invariant against drivers/board/battery_core.h).
 *
 * Build & run:
 *   clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
 *     -Idrivers/board workbench/soccp_batt_test.c -o /tmp/soccp_batt_test && /tmp/soccp_batt_test
 */
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "battery_core.h"
#include "soccp_batt_core.h"

static int checks_run;
static int failures;

#define CHECK(cond, ...) do { \
	checks_run++; \
	if (!(cond)) { \
		failures++; \
		fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
		fprintf(stderr, __VA_ARGS__); \
		fprintf(stderr, "\n"); \
	} \
} while (0)

static void
make_prop_reply(uint8_t buf[SOCCP_PROP_MSG_SIZE], uint32_t owner, uint32_t type,
    uint32_t opcode, uint32_t prop, uint32_t val, uint32_t rc)
{
	soccp_put_le32(buf + 0, owner);
	soccp_put_le32(buf + 4, type);
	soccp_put_le32(buf + 8, opcode);
	soccp_put_le32(buf + 12, prop);
	soccp_put_le32(buf + 16, val);
	soccp_put_le32(buf + 20, rc);
}

static void
make_oem_reply(uint8_t *buf, size_t len, bool with_id, uint32_t buf_id,
    const int32_t words[10], uint32_t trailing_size)
{
	size_t off = with_id ? 16u : 12u;

	memset(buf, 0, len);
	soccp_put_le32(buf + 0, SOCCP_BATTMGR_OWNER);
	soccp_put_le32(buf + 4, SOCCP_BATTMGR_TYPE_REQ_RESP);
	soccp_put_le32(buf + 8, SOCCP_OP_OPLUS_OEM_READ);
	if (with_id) {
		soccp_put_le32(buf + 12, buf_id);
	}
	for (unsigned i = 0; i < 10u; i++) {
		soccp_put_le32(buf + off + i * 4u, (uint32_t)words[i]);
	}
	soccp_put_le32(buf + off + SOCCP_OEM_MAX_WORDS * 4u, trailing_size);
}

static void
test_opcode_whitelist(void)
{
	/* Exactly 5 read-only opcodes allowed */
	const uint32_t allowed[] = {
		SOCCP_OP_BAT_STATUS,      /* 0x0001 */
		SOCCP_OP_BAT_INFO,        /* 0x0009 */
		SOCCP_OP_BATT_PROP_GET,   /* 0x0030 */
		SOCCP_OP_USB_PROP_GET,    /* 0x0032 */
		SOCCP_OP_OPLUS_OEM_READ,  /* 0x10000 */
	};
	for (size_t i = 0; i < sizeof(allowed) / sizeof(allowed[0]); i++) {
		uint8_t hdr[12];
		CHECK(soccp_batt_opcode_allowed(allowed[i]), "allowed opcode %#x", allowed[i]);
		CHECK(soccp_batt_msg_allowed(SOCCP_BATTMGR_OWNER, SOCCP_BATTMGR_TYPE_REQ_RESP, allowed[i]),
		    "allowed msg %#x", allowed[i]);
		soccp_put_le32(hdr + 0, SOCCP_BATTMGR_OWNER);
		soccp_put_le32(hdr + 4, SOCCP_BATTMGR_TYPE_REQ_RESP);
		soccp_put_le32(hdr + 8, allowed[i]);
		CHECK(soccp_batt_payload_allowed(hdr, sizeof(hdr)), "allowed payload %#x", allowed[i]);
	}

	/* Forbidden SET / charger-control / VOOC / random / extreme opcodes MUST be hard-rejected */
	const uint32_t forbidden[] = {
		0x0000u, 0x0002u, 0x0008u, 0x000au, 0x002fu,
		SOCCP_OP_BATT_PROP_SET,   /* 0x0031 */
		SOCCP_OP_USB_PROP_SET,    /* 0x0033 */
		0x0034u,
		SOCCP_OP_WLS_PROP_SET,    /* 0x0035 */
		SOCCP_OP_CHG_CTRL_LIMIT,  /* 0x0048 */
		0x0049u, 0x00ffu, 0x1000u, 0x8000u,
		0x10001u, 0x10002u, 0x20000u, 0xdeadbeefu, 0x7fffffffu, 0xffffffffu,
	};
	for (size_t i = 0; i < sizeof(forbidden) / sizeof(forbidden[0]); i++) {
		uint8_t hdr[12];
		CHECK(!soccp_batt_opcode_allowed(forbidden[i]), "forbidden opcode %#x rejected", forbidden[i]);
		CHECK(!soccp_batt_msg_allowed(SOCCP_BATTMGR_OWNER, SOCCP_BATTMGR_TYPE_REQ_RESP, forbidden[i]),
		    "forbidden msg %#x rejected", forbidden[i]);
		soccp_put_le32(hdr + 0, SOCCP_BATTMGR_OWNER);
		soccp_put_le32(hdr + 4, SOCCP_BATTMGR_TYPE_REQ_RESP);
		soccp_put_le32(hdr + 8, forbidden[i]);
		CHECK(!soccp_batt_payload_allowed(hdr, sizeof(hdr)), "forbidden payload %#x rejected", forbidden[i]);
	}

	/* Wrong owner / wrong type / short or NULL payload rejected even for valid opcodes */
	CHECK(!soccp_batt_msg_allowed(0x800bu, 1u, SOCCP_OP_BATT_PROP_GET), "wrong owner rejected");
	CHECK(!soccp_batt_msg_allowed(0u, 1u, SOCCP_OP_BATT_PROP_GET), "zero owner rejected");
	CHECK(!soccp_batt_msg_allowed(SOCCP_BATTMGR_OWNER, 0u, SOCCP_OP_BATT_PROP_GET), "type 0 rejected");
	CHECK(!soccp_batt_msg_allowed(SOCCP_BATTMGR_OWNER, SOCCP_BATTMGR_TYPE_NOTIFY, SOCCP_OP_BATT_PROP_GET),
	    "notify type rejected");
	CHECK(!soccp_batt_payload_allowed(NULL, 24u), "NULL payload rejected");
	{
		uint8_t short_buf[11] = { 0 };
		CHECK(!soccp_batt_payload_allowed(short_buf, sizeof(short_buf)), "11-byte payload rejected");
	}

	/* Request builders enforce the whitelist */
	{
		uint8_t req24[SOCCP_PROP_MSG_SIZE];
		uint8_t req16[SOCCP_SIMPLE_REQ_SIZE];
		CHECK(soccp_batt_build_prop_get(req24, SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_VOLT_NOW) == 24u,
		    "build 0x30");
		CHECK(soccp_batt_payload_allowed(req24, sizeof(req24)), "built 0x30 allowed");
		CHECK(soccp_batt_build_prop_get(req24, SOCCP_OP_USB_PROP_GET, SOCCP_USB_PROP_ONLINE) == 24u,
		    "build 0x32");
		CHECK(soccp_batt_build_prop_get(req24, SOCCP_OP_BATT_PROP_SET, 0u) == 0u, "reject 0x31 build");
		CHECK(soccp_batt_build_prop_get(req24, SOCCP_OP_USB_PROP_SET, 0u) == 0u, "reject 0x33 build");
		CHECK(soccp_batt_build_prop_get(req24, SOCCP_OP_CHG_CTRL_LIMIT, 0u) == 0u, "reject 0x48 build");
		CHECK(soccp_batt_build_oem_read(req16, 512u) == 16u && soccp_batt_payload_allowed(req16, 16u),
		    "build 0x10000");
		CHECK(soccp_batt_build_simple_get(req16, SOCCP_OP_BAT_STATUS, 0u) == 16u, "build 0x01");
		CHECK(soccp_batt_build_simple_get(req16, SOCCP_OP_BAT_INFO, 0u) == 16u, "build 0x09");
		CHECK(soccp_batt_build_simple_get(req16, SOCCP_OP_BATT_PROP_SET, 0u) == 0u, "reject simple 0x31");
	}
}

static void
test_prop_get_parsers(void)
{
	uint8_t buf[SOCCP_PROP_MSG_SIZE];
	struct soccp_prop_reply r;

	/* Valid 0x30 BATTMGR_BATTERY_GET reply: OP15 real voltage 8660000 uV */
	make_prop_reply(buf, SOCCP_BATTMGR_OWNER, SOCCP_BATTMGR_TYPE_REQ_RESP,
	    SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_VOLT_NOW, 8660000u, 0u);
	CHECK(soccp_batt_parse_prop_reply(buf, sizeof(buf), SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_VOLT_NOW, &r),
	    "parse 0x30 volt");
	CHECK(r.value == 8660000u && r.result == 0u, "0x30 volt value=%u", r.value);

	/* Valid 0x30 negative signed current (-945000 uA) */
	make_prop_reply(buf, SOCCP_BATTMGR_OWNER, SOCCP_BATTMGR_TYPE_REQ_RESP,
	    SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_CURR_NOW, (uint32_t)-945000, 0u);
	CHECK(soccp_batt_parse_prop_reply(buf, sizeof(buf), SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_CURR_NOW, &r),
	    "parse 0x30 curr");
	CHECK((int32_t)r.value == -945000, "0x30 curr=%d", (int32_t)r.value);

	/* Valid 0x32 BATTMGR_USB_GET reply: USB online = 1, type = 6 (PD), 9 V, 2 A, OPlus prop 50 */
	make_prop_reply(buf, SOCCP_BATTMGR_OWNER, SOCCP_BATTMGR_TYPE_REQ_RESP,
	    SOCCP_OP_USB_PROP_GET, SOCCP_USB_PROP_ONLINE, 1u, 0u);
	CHECK(soccp_batt_parse_prop_reply(buf, sizeof(buf), SOCCP_OP_USB_PROP_GET, SOCCP_USB_PROP_ONLINE, &r) && r.value == 1u,
	    "parse 0x32 usb online");
	make_prop_reply(buf, SOCCP_BATTMGR_OWNER, SOCCP_BATTMGR_TYPE_REQ_RESP,
	    SOCCP_OP_USB_PROP_GET, SOCCP_USB_PROP_OPLUS_IN_STATUS, 1u, 0u);
	CHECK(soccp_batt_parse_prop_reply(buf, sizeof(buf), SOCCP_OP_USB_PROP_GET, SOCCP_USB_PROP_OPLUS_IN_STATUS, &r),
	    "parse 0x32 oplus prop 50");

	/* Failure & edge cases */
	make_prop_reply(buf, SOCCP_BATTMGR_OWNER, SOCCP_BATTMGR_TYPE_REQ_RESP,
	    SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_VOLT_NOW, 8660000u, 1u);
	CHECK(!soccp_batt_parse_prop_reply(buf, sizeof(buf), SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_VOLT_NOW, &r),
	    "non-zero rc rejected");
	make_prop_reply(buf, SOCCP_BATTMGR_OWNER, SOCCP_BATTMGR_TYPE_REQ_RESP,
	    SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_VOLT_NOW, 8660000u, 0u);
	CHECK(!soccp_batt_parse_prop_reply(buf, 23u, SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_VOLT_NOW, &r),
	    "23-byte truncated rejected");
	CHECK(!soccp_batt_parse_prop_reply(buf, 0u, SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_VOLT_NOW, &r),
	    "0-byte rejected");
	CHECK(!soccp_batt_parse_prop_reply(buf, sizeof(buf), SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_CURR_NOW, &r),
	    "mismatched prop rejected");
	CHECK(!soccp_batt_parse_prop_reply(buf, sizeof(buf), SOCCP_OP_USB_PROP_GET, SOCCP_BATT_PROP_VOLT_NOW, &r),
	    "mismatched opcode rejected");
	CHECK(!soccp_batt_parse_prop_reply(buf, sizeof(buf), SOCCP_OP_BATT_PROP_SET, SOCCP_BATT_PROP_VOLT_NOW, &r),
	    "SET expected_opcode rejected");
}

static void
test_oplus_oem_parser_and_op15_real_capture(void)
{
	/*
	 * REAL captured OnePlus 15 TI sn28z729 register values from SPEC_m6_fuel_gauge.md:
	 *   T = 3087 (308.7 K = 35.55 C) or 355 (35.5 C), I = -945 mA, V = 8660 mV,
	 *   SOC = 90%, RM = 2977 mAh, cycles = 108, FCC = 3324 mAh, CC = 3570 mAh, SOH = 98%
	 */
	const int32_t op15_words[10] = { 3087, -945, 8660, 90, 2977, 108, 3324, 3570, 98, 0 };
	uint8_t buf528[SOCCP_OEM_REPLY_SIZE_528];
	uint8_t buf532[SOCCP_OEM_REPLY_SIZE_532];
	struct soccp_oem_gauge oem;
	struct soccp_batt_raw raw;
	struct soccp_batt_sample norm;

	/* 528-byte OnePlus 13 dodge layout */
	make_oem_reply(buf528, sizeof(buf528), false, 0u, op15_words, 512u);
	CHECK(soccp_batt_parse_oem_reply(buf528, sizeof(buf528), &oem), "parse 528B OEM");
	CHECK(!oem.has_buf_id && oem.temp_raw == 3087 && oem.current_ma == -945 && oem.voltage_mv == 8660 &&
	    oem.soc_pct == 90 && oem.rm_mah == 2977 && oem.cycles == 108 && oem.fcc_mah == 3324 && oem.soh_pct == 98,
	    "528B OEM fields match OP15 capture");

	/* 532-byte OnePlus 15 handle_ap_read_buffer (id=0) layout */
	make_oem_reply(buf532, sizeof(buf532), true, 0u, op15_words, 512u);
	CHECK(soccp_batt_parse_oem_reply(buf532, sizeof(buf532), &oem), "parse 532B OEM");
	CHECK(oem.has_buf_id && oem.buf_id == 0u && oem.voltage_mv == 8660 && oem.current_ma == -945 &&
	    oem.rm_mah == 2977 && oem.fcc_mah == 3324 && oem.cycles == 108 && oem.soh_pct == 98,
	    "532B OEM fields match OP15 capture");

	/* Normalize OP15 2S raw SBS capture (negative = discharging) */
	soccp_batt_oem_to_raw(&oem, false, 0, 0, 0, 7300000ll, &raw);
	CHECK(soccp_batt_normalize(&raw, SOCCP_CURR_SIGN_DARWIN, &norm), "normalize OP15 capture");
	CHECK(norm.cell_scale == 2u, "detected 2S pack");
	CHECK(norm.voltage_uv == 4330000, "2S 8660 mV -> 4330000 uV (got %d)", norm.voltage_uv);
	CHECK(norm.current_ua == -1890000, "2S -945 mA -> -1890000 uA (got %d)", norm.current_ua);
	CHECK(norm.temperature_hundredths == 3555, "308.7 K -> 3555 (35.55 C, got %d)", norm.temperature_hundredths);
	CHECK(norm.percent_hundredths == 9000, "90%% -> 9000");
	CHECK(norm.charge_uah == 5954000, "2S 2977 mAh -> 5954000 uAh (got %d)", norm.charge_uah);
	CHECK(norm.full_uah == 6648000, "2S 3324 mAh -> 6648000 uAh (got %d)", norm.full_uah);
	CHECK(norm.design_uah == 7300000, "1S-equiv 7300 mAh design NOT double-scaled (got %d)", norm.design_uah);
	CHECK(norm.cycles == 108 && norm.soh_pct == 98 && norm.status == 2 && norm.external == 0,
	    "cycles=108 soh=98 discharging");

	/* Also verify 0.1 C temperature format (355 -> 3550 = 35.50 C) */
	CHECK(soccp_batt_temp_oem_to_c100(355) == 3550, "0.1 C 355 -> 3550");
	CHECK(soccp_batt_temp_oem_to_c100(-105) == -1050, "0.1 C -10.5 C -> -1050");
	CHECK(soccp_batt_temp_oem_to_c100(3087) == 3555, "0.1 K 3087 -> 3555");
	CHECK(soccp_batt_temp_oem_to_c100(1500) == SOCCP_BATT_TEMP_UNKNOWN, "invalid 1500 -> unknown");
	CHECK(soccp_batt_temp_oem_to_c100(-500) == SOCCP_BATT_TEMP_UNKNOWN, "invalid -500 -> unknown");

	/* Truncated / corrupt OEM packets rejected */
	CHECK(!soccp_batt_parse_oem_reply(buf528, 527u, &oem), "527B truncated rejected");
	make_oem_reply(buf528, sizeof(buf528), false, 0u, op15_words, 36u);
	CHECK(!soccp_batt_parse_oem_reply(buf528, sizeof(buf528), &oem), "size < 40 rejected");
	make_oem_reply(buf528, sizeof(buf528), false, 0u, op15_words, 516u);
	CHECK(!soccp_batt_parse_oem_reply(buf528, sizeof(buf528), &oem), "size > 512 rejected");
	make_oem_reply(buf532, sizeof(buf532), true, 5u, op15_words, 512u);
	CHECK(!soccp_batt_parse_oem_reply(buf532, sizeof(buf532), &oem), "non-zero buf_id rejected");
}

static void
test_2s_to_1s_scaling_and_time_remaining_invariant(void)
{
	/*
	 * Verify 2S raw pack vs already 1S-normalized values produce IDENTICAL normalized
	 * telemetry, identical power (V*I), and identical bat_time TimeRemaining (RM/|I| = 189 min)!
	 */
	struct soccp_batt_raw raw_2s_sbs = {
		.percent_hundredths = 9000,
		.voltage_uv = 8660000,
		.current_ua = -945000,          /* SBS: negative = discharging */
		.temperature_c100 = 3555,
		.charge_uah = 2977000,
		.full_uah = 3324000,
		.design_uah = 3650000,          /* 2S raw design -> scales x2 to 7300000 */
		.cycles = 108,
		.soh_pct = 98,
		.present = true,
		.external = false,
		.has_current = true,
	};
	struct soccp_batt_raw raw_2s_inv = raw_2s_sbs;
	raw_2s_inv.current_ua = +945000;        /* UEFI/OPlus inverted: positive = discharging */

	struct soccp_batt_raw raw_1s_pre = {
		.percent_hundredths = 9000,
		.voltage_uv = 4330000,          /* already 1S-normalized */
		.current_ua = -1890000,
		.temperature_c100 = 3555,
		.charge_uah = 5954000,
		.full_uah = 6648000,
		.design_uah = 7300000,
		.cycles = 108,
		.soh_pct = 98,
		.present = true,
		.external = false,
		.has_current = true,
	};

	struct soccp_batt_sample s2, s2_inv, s1;
	CHECK(soccp_batt_normalize(&raw_2s_sbs, SOCCP_CURR_SIGN_DARWIN, &s2), "norm 2S SBS");
	CHECK(soccp_batt_normalize(&raw_2s_inv, SOCCP_CURR_SIGN_INVERTED, &s2_inv), "norm 2S inverted");
	CHECK(soccp_batt_normalize(&raw_1s_pre, SOCCP_CURR_SIGN_DARWIN, &s1), "norm 1S pre-scaled");

	CHECK(s2.cell_scale == 2u && s2_inv.cell_scale == 2u && s1.cell_scale == 1u, "cell_scale exact");
	CHECK(s2.voltage_uv == s1.voltage_uv && s2.voltage_uv == 4330000, "voltage exact");
	CHECK(s2.current_ua == s1.current_ua && s2_inv.current_ua == s1.current_ua && s1.current_ua == -1890000,
	    "current exact across 2S/1S/sign (%d, %d, %d)", s2.current_ua, s2_inv.current_ua, s1.current_ua);
	CHECK(s2.charge_uah == s1.charge_uah && s2.charge_uah == 5954000, "RM exact");
	CHECK(s2.full_uah == s1.full_uah && s2.full_uah == 6648000, "FCC exact");
	CHECK(s2.design_uah == s1.design_uah && s2.design_uah == 7300000, "design exact");

	/* Verify power invariance: V_pack * I_pack == V_1s * I_1s */
	int64_t p_raw = (raw_2s_sbs.voltage_uv / 1000) * (-raw_2s_sbs.current_ua / 1000);
	int64_t p_norm = ((int64_t)s2.voltage_uv / 1000) * (-(int64_t)s2.current_ua / 1000);
	CHECK(p_raw == p_norm, "power invariant: %lld == %lld uW", (long long)p_raw, (long long)p_norm);

	/* Verify bat_time TimeRemaining invariant: 5954000 * 60 / 1890000 = 189 min == 2977000 * 60 / 945000 */
	struct bat_time bt = { 0 };
	int way = bat_time_way(s2.external, s2.status);
	CHECK(way == -1, "discharging way == -1");
	bat_time_look(&bt, way, s2.current_ua, 10000ull);
	bat_time_look(&bt, way, s2.current_ua, 40000ull);
	int mins_norm = bat_time_minutes(&bt, s2.charge_uah, s2.full_uah);
	int mins_raw = (int)(raw_2s_sbs.charge_uah * 60ll / (-raw_2s_sbs.current_ua));
	CHECK(mins_norm == 189 && mins_norm == mins_raw, "TimeRemaining invariant: norm=%d raw=%d", mins_norm, mins_raw);

	/* Charging scenario (UEFI inverted -434 mA -> Darwin +868 mA 1S-equiv, USB-C PD 9V/2A) */
	struct soccp_batt_raw raw_chg = {
		.percent_hundredths = 9000,
		.voltage_uv = 8794000,
		.current_ua = -434000,          /* UEFI/OPlus inverted: negative = charging */
		.temperature_c100 = 3550,
		.charge_uah = 2977000,
		.full_uah = 3324000,
		.design_uah = 7300000,
		.cycles = 108,
		.present = true,
		.external = true,
		.has_current = true,
		.usb_type = 6,
		.usb_voltage_uv = 9000000,
		.usb_current_ua = 2000000,
	};
	struct soccp_batt_sample schg;
	CHECK(soccp_batt_normalize(&raw_chg, SOCCP_CURR_SIGN_INVERTED, &schg), "norm charging");
	CHECK(schg.cell_scale == 2u && schg.voltage_uv == 4397000 && schg.current_ua == +868000 &&
	    schg.status == 1 && schg.external == 1 && schg.usb_type == 6 && schg.usb_voltage_uv == 9000000,
	    "charging normalized cleanly (V=%d I=%d st=%d)", schg.voltage_uv, schg.current_ua, schg.status);
	struct bat_time bt_chg = { 0 };
	bat_time_look(&bt_chg, bat_time_way(schg.external, schg.status), schg.current_ua, 1000ull);
	bat_time_look(&bt_chg, bat_time_way(schg.external, schg.status), schg.current_ua, 31000ull);
	int mins_full = bat_time_minutes(&bt_chg, schg.charge_uah, schg.full_uah);
	/* Missing = 6648000 - 5954000 = 694000 uAh; 694000 * 60 / 868000 = 47 min */
	CHECK(mins_full == 47, "charging TimeToFull == 47 min (got %d)", mins_full);
}

static void
test_overflow_and_fuzz_bounds(void)
{
	struct soccp_batt_raw raw;
	struct soccp_batt_sample out;
	int32_t curr = 0;

	/* Sign flip of INT32_MIN and INT64_MIN must NOT invoke UB and must return false */
	CHECK(!soccp_batt_current_to_darwin(INT32_MIN, SOCCP_CURR_SIGN_INVERTED, &curr) && curr == 0,
	    "INT32_MIN inverted safe reject");
	CHECK(!soccp_batt_current_to_darwin(INT64_MIN, SOCCP_CURR_SIGN_INVERTED, &curr) && curr == 0,
	    "INT64_MIN inverted safe reject");
	CHECK(!soccp_batt_current_to_darwin(INT32_MAX, SOCCP_CURR_SIGN_DARWIN, &curr), "INT32_MAX reject");
	CHECK(!soccp_batt_current_to_darwin((int64_t)UINT32_MAX, SOCCP_CURR_SIGN_DARWIN, &curr), "UINT32_MAX reject");

	/* Dead-zone and extreme voltages rejected */
	const int64_t bad_v[] = { INT64_MIN, -1, 0, 2499999, 4700001, 5000000, 5500000, 9400001, INT32_MAX, UINT32_MAX };
	for (size_t i = 0; i < sizeof(bad_v) / sizeof(bad_v[0]); i++) {
		memset(&raw, 0, sizeof(raw));
		raw.voltage_uv = bad_v[i];
		CHECK(!soccp_batt_normalize(&raw, SOCCP_CURR_SIGN_DARWIN, &out), "bad voltage %lld rejected", (long long)bad_v[i]);
	}

	/* 2S current that overflows 20 A AFTER *2 scaling (12 A pack -> 24 A 1S) rejected */
	memset(&raw, 0, sizeof(raw));
	raw.voltage_uv = 8000000;
	raw.has_current = true;
	raw.current_ua = -12000000;
	CHECK(!soccp_batt_normalize(&raw, SOCCP_CURR_SIGN_DARWIN, &out), "12A 2S -> 24A 1S rejected");

	/* Extreme SOC / temp / capacity / cycles / USB clamped cleanly without signed overflow */
	memset(&raw, 0, sizeof(raw));
	raw.voltage_uv = 4000000;
	raw.percent_hundredths = INT32_MAX;
	raw.temperature_c100 = INT32_MAX;
	raw.charge_uah = INT32_MAX;
	raw.full_uah = UINT32_MAX;
	raw.design_uah = -500;
	raw.cycles = INT32_MAX;
	raw.soh_pct = INT32_MAX;
	raw.usb_type = INT32_MAX;
	raw.usb_voltage_uv = UINT32_MAX;
	raw.usb_current_ua = INT32_MIN;
	CHECK(soccp_batt_normalize(&raw, SOCCP_CURR_SIGN_DARWIN, &out), "extreme non-fatal fields clamped");
	CHECK(out.percent_hundredths == 10000, "INT32_MAX soc clamped to 10000");
	CHECK(out.temperature_hundredths == SOCCP_BATT_TEMP_UNKNOWN, "INT32_MAX temp -> unknown");
	CHECK(out.charge_uah == 0 && out.full_uah == 0 && out.design_uah == 0, "overflow caps -> 0");
	CHECK(out.cycles == 0 && out.soh_pct == 0 && out.usb_type == 0 && out.usb_voltage_uv == 0 && out.usb_current_ua == 0,
	    "overflow aux fields -> 0");

	/* Negative SOC clamped to 0 */
	raw.percent_hundredths = INT32_MIN;
	CHECK(soccp_batt_normalize(&raw, SOCCP_CURR_SIGN_DARWIN, &out) && out.percent_hundredths == 0,
	    "INT32_MIN soc clamped to 0");
}

static void
test_cursor_preserving_attach(void)
{
	struct soccp_glink_cursors cur;
	struct soccp_attach_state st;

	/* Case A: empty FIFO (all 4 cursors 0) -> FRESH */
	cur = (struct soccp_glink_cursors){ 0u, 0u, 0u, 0u, 4096u, 4096u };
	CHECK(soccp_attach_plan(&cur, &st), "fresh FIFO valid");
	CHECK(st.mode == SOCCP_ATTACH_FRESH && st.phase == SOCCP_PHASE_VERSION && !st.should_zero_cursors &&
	    st.tx_head == 0u && st.rx_tail == 0u && st.rx_unread == 0u,
	    "fresh attach plan exact");

	/* Case B1: live UEFI non-zero cursors with empty RX -> ADOPT, NEVER zeroed! */
	cur = (struct soccp_glink_cursors){ 0x180u, 0x180u, 0x240u, 0x240u, 4096u, 4096u };
	CHECK(soccp_attach_plan(&cur, &st), "UEFI non-zero quiet valid");
	CHECK(st.mode == SOCCP_ATTACH_ADOPT && st.phase == SOCCP_PHASE_VERSION && !st.should_zero_cursors &&
	    st.tx_head == 0x180u && st.rx_tail == 0x240u && st.rx_unread == 0u && st.tx_pending == 0u,
	    "UEFI cursors preserved (tx_head=%#x rx_tail=%#x)", st.tx_head, st.rx_tail);

	/* Case B2: live UEFI non-zero cursors with wrapped unread RX + live UEFI channel -> aborts safely */
	cur = (struct soccp_glink_cursors){ 0x100u, 0x120u, 0xfe0u, 0x040u, 4096u, 4096u };
	CHECK(soccp_attach_plan(&cur, &st), "UEFI wrapped unread valid");
	CHECK(st.mode == SOCCP_ATTACH_ADOPT && st.phase == SOCCP_PHASE_DRAIN_RX && !st.should_zero_cursors &&
	    st.tx_head == 0x120u && st.rx_tail == 0xfe0u && st.tx_pending == 0x20u && st.rx_unread == 0x60u,
	    "wrapped delta exact (rx_unread=%#x tx_pending=%#x)", st.rx_unread, st.tx_pending);
	soccp_attach_note_stale_channel(&st, 2u, 5u);
	soccp_attach_drain_done(&st, 0x040u);
	CHECK(st.phase == SOCCP_PHASE_UEFI_OWNED && st.rx_tail == 0x040u && st.stale_lcid == 2u && st.stale_rcid == 5u,
	    "drain with live UEFI channel -> UEFI_OWNED abort (NEVER close stale!)");

	/* Case B3: non-zero cursors with wrapped unread RX and NO live UEFI channel -> VERSION -> WAIT_OPEN -> READY */
	CHECK(soccp_attach_plan(&cur, &st), "non-UEFI wrapped unread valid");
	soccp_attach_drain_done(&st, 0x040u);
	CHECK(st.phase == SOCCP_PHASE_VERSION && st.rx_tail == 0x040u && st.stale_lcid == 0u,
	    "clean drain -> VERSION preserving new rx_tail");
	soccp_attach_version_agreed(&st);
	CHECK(st.phase == SOCCP_PHASE_WAIT_OPEN, "version_agreed -> WAIT_OPEN");
	soccp_attach_channel_ready(&st);
	CHECK(st.phase == SOCCP_PHASE_READY, "channel_ready -> READY");

	/* Invalid queue sizes & out-of-bounds / unaligned cursors rejected */
	cur = (struct soccp_glink_cursors){ 0u, 0u, 0u, 0u, 512u, 4096u };
	CHECK(!soccp_attach_plan(&cur, &st) && st.mode == SOCCP_ATTACH_INVALID, "small queue rejected");
	cur = (struct soccp_glink_cursors){ 0u, 4096u, 0u, 0u, 4096u, 4096u };
	CHECK(!soccp_attach_plan(&cur, &st), "cursor == size rejected");
	cur = (struct soccp_glink_cursors){ 0u, 4u, 0u, 0u, 4096u, 4096u };
	CHECK(!soccp_attach_plan(&cur, &st), "unaligned cursor rejected");
	cur = (struct soccp_glink_cursors){ 0u, 0u, 0u, 0u, 4092u, 4096u };
	CHECK(!soccp_attach_plan(&cur, &st), "unaligned queue size rejected");
}

static void
test_vbat_yield_and_fallback_timeout(void)
{
	struct soccp_batt_freshness f;

	soccp_batt_freshness_reset(&f);
	CHECK(!soccp_batt_freshness_is_live(&f, 0ull), "not live before first report");
	CHECK(!soccp_batt_freshness_is_live(&f, 10000ull), "still not live before report");

	soccp_batt_freshness_record(&f, 10000ull);
	CHECK(soccp_batt_freshness_is_live(&f, 10000ull), "live immediately at t=10000");
	CHECK(soccp_batt_freshness_is_live(&f, 25000ull), "live at +15s");
	CHECK(soccp_batt_freshness_is_live(&f, 40000ull), "live at exact 30s boundary");
	CHECK(!soccp_batt_freshness_is_live(&f, 40001ull), "stale at 30001 ms (>30s): vbat resumes");
	CHECK(!soccp_batt_freshness_is_live(&f, 9999ull), "non-monotonic clock fails safe to vbat");

	/* Fresh report recovers live status */
	soccp_batt_freshness_record(&f, 50000ull);
	CHECK(soccp_batt_freshness_is_live(&f, 55000ull), "live again after fresh report");
}

/* ---- GLINK Ring-History Scanner & Reopen Sequence Helpers & Tests ----------------------------- */

static uint32_t
append_glink_cmd8(uint8_t *ring, uint32_t pos, uint32_t cap, uint16_t cmd, uint16_t p1, uint32_t p2)
{
	if (pos + 8u > cap) {
		return pos;
	}
	soccp_put_le16(ring + pos + 0u, cmd);
	soccp_put_le16(ring + pos + 2u, p1);
	soccp_put_le32(ring + pos + 4u, p2);
	return pos + 8u;
}

static uint32_t
append_glink_open(uint8_t *ring, uint32_t pos, uint32_t cap, uint16_t cid, const char *name)
{
	uint32_t nlen = (uint32_t)strlen(name) + 1u;
	uint32_t flen = (8u + nlen + 7u) & ~7u;

	if (pos + flen > cap) {
		return pos;
	}
	memset(ring + pos, 0, flen);
	soccp_put_le16(ring + pos + 0u, SOCCP_GLINK_CMD_OPEN);
	soccp_put_le16(ring + pos + 2u, cid);
	soccp_put_le32(ring + pos + 4u, nlen);
	memcpy(ring + pos + 8u, name, nlen);
	return pos + flen;
}

static uint32_t
append_glink_intents(uint8_t *ring, uint32_t pos, uint32_t cap, uint16_t cid,
    uint32_t count, const uint32_t *sizes, const uint32_t *liids)
{
	uint32_t flen = 8u + 8u * count;

	if (pos + flen > cap) {
		return pos;
	}
	soccp_put_le16(ring + pos + 0u, SOCCP_GLINK_CMD_RX_INTENT);
	soccp_put_le16(ring + pos + 2u, cid);
	soccp_put_le32(ring + pos + 4u, count);
	for (uint32_t i = 0u; i < count; i++) {
		soccp_put_le32(ring + pos + 8u + 8u * i, sizes[i]);
		soccp_put_le32(ring + pos + 12u + 8u * i, liids[i]);
	}
	return pos + flen;
}

static uint32_t
append_glink_data(uint8_t *ring, uint32_t pos, uint32_t cap, uint16_t cmd, uint16_t cid,
    uint32_t liid, const uint8_t *payload, uint32_t len, uint32_t left)
{
	uint32_t flen = (16u + len + 7u) & ~7u;

	if (pos + flen > cap) {
		return pos;
	}
	memset(ring + pos, 0, flen);
	soccp_put_le16(ring + pos + 0u, cmd);
	soccp_put_le16(ring + pos + 2u, cid);
	soccp_put_le32(ring + pos + 4u, liid);
	soccp_put_le32(ring + pos + 8u, len);
	soccp_put_le32(ring + pos + 12u, left);
	if (len > 0u && payload != NULL) {
		memcpy(ring + pos + 16u, payload, len);
	}
	return pos + flen;
}

static void
test_ring_history_scan_tx_rx_and_discovery(void)
{
	uint8_t tx_ring[4096];
	uint8_t rx_ring[4096];
	uint32_t tx_pos = 0u, rx_pos = 0u;
	struct soccp_ring_channel tx_ch[SOCCP_RING_MAX_CHANNELS];
	struct soccp_ring_channel rx_ch[SOCCP_RING_MAX_CHANNELS];
	size_t tx_n = 0u, rx_n = 0u;
	struct soccp_pmic_rtr_match match;
	uint8_t req1[SOCCP_PROP_MSG_SIZE], req2[SOCCP_OEM_REQ_SIZE], rsp1[SOCCP_PROP_MSG_SIZE];

	memset(tx_ring, 0, sizeof(tx_ring));
	memset(rx_ring, 0, sizeof(rx_ring));

	/* Realistic UEFI TX ring (APPS -> SOCCP): VERSION, DIAG open+close, PMIC_RTR_SOCCP_APPS open + intents + TX_DATA */
	tx_pos = append_glink_cmd8(tx_ring, tx_pos, sizeof(tx_ring), SOCCP_GLINK_CMD_VERSION, 1u, 1u);
	tx_pos = append_glink_open(tx_ring, tx_pos, sizeof(tx_ring), 1u, "DIAG_CTRL");
	tx_pos = append_glink_cmd8(tx_ring, tx_pos, sizeof(tx_ring), SOCCP_GLINK_CMD_OPEN_ACK, 9u, 0u); /* peer rcid=9 */
	tx_pos = append_glink_cmd8(tx_ring, tx_pos, sizeof(tx_ring), SOCCP_GLINK_CMD_CLOSE, 1u, 0u);
	tx_pos = append_glink_open(tx_ring, tx_pos, sizeof(tx_ring), 2u, "PMIC_RTR_SOCCP_APPS");
	tx_pos = append_glink_cmd8(tx_ring, tx_pos, sizeof(tx_ring), SOCCP_GLINK_CMD_OPEN_ACK, 5u, 0u); /* peer rcid=5 */
	{
		const uint32_t szs[2] = { 512u, 1024u };
		const uint32_t ids[2] = { 10u, 11u };
		tx_pos = append_glink_intents(tx_ring, tx_pos, sizeof(tx_ring), 2u, 2u, szs, ids);
	}
	(void)soccp_batt_build_prop_get(req1, SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_VOLT_NOW);
	(void)soccp_batt_build_oem_read(req2, 512u);
	tx_pos = append_glink_data(tx_ring, tx_pos, sizeof(tx_ring), SOCCP_GLINK_CMD_TX_DATA, 2u, 100u, req1, sizeof(req1), 8u);
	tx_pos = append_glink_data(tx_ring, tx_pos, sizeof(tx_ring), SOCCP_GLINK_CMD_TX_DATA_CONT, 2u, 100u, req1, 8u, 0u);
	tx_pos = append_glink_data(tx_ring, tx_pos, sizeof(tx_ring), SOCCP_GLINK_CMD_TX_DATA, 2u, 101u, req2, sizeof(req2), 0u);

	/* Realistic SOCCP RX ring (SOCCP -> APPS): VERSION_ACK, DIAG open+close, PMIC_RTR_SOCCP_APPS open + intents + DONE + DATA */
	rx_pos = append_glink_cmd8(rx_ring, rx_pos, sizeof(rx_ring), SOCCP_GLINK_CMD_VERSION_ACK, 1u, 1u);
	rx_pos = append_glink_open(rx_ring, rx_pos, sizeof(rx_ring), 9u, "DIAG_CTRL");
	rx_pos = append_glink_cmd8(rx_ring, rx_pos, sizeof(rx_ring), SOCCP_GLINK_CMD_CLOSE, 9u, 0u);
	rx_pos = append_glink_open(rx_ring, rx_pos, sizeof(rx_ring), 5u, "PMIC_RTR_SOCCP_APPS");
	rx_pos = append_glink_cmd8(rx_ring, rx_pos, sizeof(rx_ring), SOCCP_GLINK_CMD_OPEN_ACK, 2u, 0u); /* peer lcid=2 */
	{
		const uint32_t szs[3] = { 256u, 512u, 1024u };
		const uint32_t ids[3] = { 100u, 101u, 102u };
		rx_pos = append_glink_intents(rx_ring, rx_pos, sizeof(rx_ring), 5u, 3u, szs, ids);
	}
	/* SOCCP retires liid=102 (non-reuse) and keeps liid=101 (reuse), so unused_intent should be liid=101 (512B) */
	rx_pos = append_glink_cmd8(rx_ring, rx_pos, sizeof(rx_ring), SOCCP_GLINK_CMD_RX_DONE, 5u, 102u);
	rx_pos = append_glink_cmd8(rx_ring, rx_pos, sizeof(rx_ring), SOCCP_GLINK_CMD_RX_DONE_W_REUSE, 5u, 101u);
	make_prop_reply(rsp1, SOCCP_BATTMGR_OWNER, SOCCP_BATTMGR_TYPE_REQ_RESP,
	    SOCCP_OP_BATT_PROP_GET, SOCCP_BATT_PROP_VOLT_NOW, 8660000u, 0u);
	rx_pos = append_glink_data(rx_ring, rx_pos, sizeof(rx_ring), SOCCP_GLINK_CMD_TX_DATA, 5u, 10u, rsp1, sizeof(rsp1), 0u);

	CHECK(soccp_scan_glink_ring_history(tx_ring, sizeof(tx_ring), tx_pos, true, tx_ch, SOCCP_RING_MAX_CHANNELS, &tx_n),
	    "scan TX ring ok");
	CHECK(soccp_scan_glink_ring_history(rx_ring, sizeof(rx_ring), rx_pos, false, rx_ch, SOCCP_RING_MAX_CHANNELS, &rx_n),
	    "scan RX ring ok");

	/* OPEN_ACK peer CIDs (9 in TX, 2 in RX) must NOT pollute sender channel tables */
	CHECK(tx_n == 2u, "TX found exactly 2 sender channels (got %zu)", tx_n);
	CHECK(rx_n == 2u, "RX found exactly 2 sender channels (got %zu)", rx_n);

	/* Verify DIAG_CTRL closed and PMIC_RTR_SOCCP_APPS open with exact counts & payload headers */
	CHECK(tx_ch[0].cid == 1u && !tx_ch[0].open && tx_ch[0].close_count == 1u && strcmp(tx_ch[0].name, "DIAG_CTRL") == 0,
	    "TX DIAG_CTRL closed");
	CHECK(tx_ch[1].cid == 2u && tx_ch[1].open && tx_ch[1].is_tx && strcmp(tx_ch[1].name, "PMIC_RTR_SOCCP_APPS") == 0,
	    "TX PMIC_RTR_SOCCP_APPS open");
	CHECK(tx_ch[1].rx_intent_count == 2u && tx_ch[1].data_count == 2u && tx_ch[1].sample_count == 2u,
	    "TX counts exact (intents=%u data=%u samples=%u)",
	    tx_ch[1].rx_intent_count, tx_ch[1].data_count, tx_ch[1].sample_count);
	CHECK(soccp_get_le32(tx_ch[1].sample_hdrs[0] + 0u) == SOCCP_BATTMGR_OWNER &&
	    soccp_get_le32(tx_ch[1].sample_hdrs[0] + 4u) == SOCCP_BATTMGR_TYPE_REQ_RESP &&
	    soccp_get_le32(tx_ch[1].sample_hdrs[0] + 8u) == SOCCP_OP_BATT_PROP_GET &&
	    soccp_get_le32(tx_ch[1].sample_hdrs[1] + 8u) == SOCCP_OP_OPLUS_OEM_READ,
	    "TX captured first 16B PMIC headers exact");

	CHECK(rx_ch[1].cid == 5u && rx_ch[1].open && !rx_ch[1].is_tx && rx_ch[1].rx_intent_count == 3u &&
	    rx_ch[1].unused_intent_liid == 101u && rx_ch[1].unused_intent_size == 512u &&
	    rx_ch[1].data_count == 1u && rx_ch[1].sample_count == 1u &&
	    soccp_get_le32(rx_ch[1].sample_hdrs[0] + 8u) == SOCCP_OP_BATT_PROP_GET,
	    "RX PMIC_RTR_SOCCP_APPS intent retirement + data sample exact (unused=%u/%uB)",
	    rx_ch[1].unused_intent_liid, rx_ch[1].unused_intent_size);

	/* PMIC_RTR discovery across TX + RX */
	CHECK(soccp_find_pmic_rtr_channel(tx_ch, tx_n, rx_ch, rx_n, &match), "discover PMIC_RTR_SOCCP_APPS");
	CHECK(match.found && strcmp(match.name, "PMIC_RTR_SOCCP_APPS") == 0 &&
	    match.uefi_lcid == 2u && match.uefi_rcid == 5u &&
	    match.unused_rx_intent_liid == 101u && match.unused_rx_intent_size == 512u &&
	    match.tx_data_count == 2u && match.rx_data_count == 1u,
	    "match fields exact (name=%s lcid=%u rcid=%u intent=%u/%uB)",
	    match.name, match.uefi_lcid, match.uefi_rcid, match.unused_rx_intent_liid, match.unused_rx_intent_size);

	/* Also verify PMIC_RTR_ADSP_APPS and arbitrary PMIC_RTR_* prefix matching (case-sensitive!) */
	memset(tx_ring, 0, sizeof(tx_ring));
	memset(rx_ring, 0, sizeof(rx_ring));
	tx_pos = append_glink_open(tx_ring, 0u, sizeof(tx_ring), 4u, "pmic_rtr_lower_ignored");
	tx_pos = append_glink_open(tx_ring, tx_pos, sizeof(tx_ring), 7u, "PMIC_RTR_ADSP_APPS");
	rx_pos = append_glink_open(rx_ring, 0u, sizeof(rx_ring), 8u, "PMIC_RTR_ADSP_APPS");
	{
		const uint32_t sz = 2048u, id = 42u;
		rx_pos = append_glink_intents(rx_ring, rx_pos, sizeof(rx_ring), 8u, 1u, &sz, &id);
	}
	CHECK(soccp_scan_glink_ring_history(tx_ring, sizeof(tx_ring), tx_pos, true, tx_ch, SOCCP_RING_MAX_CHANNELS, &tx_n),
	    "scan ADSP TX ok");
	CHECK(soccp_scan_glink_ring_history(rx_ring, sizeof(rx_ring), rx_pos, false, rx_ch, SOCCP_RING_MAX_CHANNELS, &rx_n),
	    "scan ADSP RX ok");
	CHECK(soccp_find_pmic_rtr_channel(tx_ch, tx_n, rx_ch, rx_n, &match), "discover PMIC_RTR_ADSP_APPS");
	CHECK(strcmp(match.name, "PMIC_RTR_ADSP_APPS") == 0 && match.uefi_lcid == 7u && match.uefi_rcid == 8u &&
	    match.unused_rx_intent_liid == 42u && match.unused_rx_intent_size == 2048u,
	    "ADSP match exact (name=%s lcid=%u rcid=%u)", match.name, match.uefi_lcid, match.uefi_rcid);

	/* Arbitrary PMIC_RTR_* prefix match, and RX-only fallback when TX wrapped */
	memset(rx_ring, 0, sizeof(rx_ring));
	rx_pos = append_glink_open(rx_ring, 0u, sizeof(rx_ring), 12u, "PMIC_RTR_OEM_TEST");
	CHECK(soccp_scan_glink_ring_history(rx_ring, sizeof(rx_ring), rx_pos, false, rx_ch, SOCCP_RING_MAX_CHANNELS, &rx_n),
	    "scan prefix RX ok");
	CHECK(soccp_find_pmic_rtr_channel(NULL, 0u, rx_ch, rx_n, &match), "discover prefix RX-only");
	CHECK(strcmp(match.name, "PMIC_RTR_OEM_TEST") == 0 && match.uefi_lcid == 0u && match.uefi_rcid == 12u,
	    "prefix RX-only exact");

	/* Lowercase-only channel must NOT match PMIC_RTR_ (case-sensitive) */
	memset(tx_ring, 0, sizeof(tx_ring));
	tx_pos = append_glink_open(tx_ring, 0u, sizeof(tx_ring), 1u, "pmic_rtr_soccp_apps");
	CHECK(soccp_scan_glink_ring_history(tx_ring, sizeof(tx_ring), tx_pos, true, tx_ch, SOCCP_RING_MAX_CHANNELS, &tx_n),
	    "scan lowercase TX ok");
	CHECK(!soccp_find_pmic_rtr_channel(tx_ch, tx_n, NULL, 0u, &match) && !match.found,
	    "lowercase pmic_rtr_ rejected");
}

static void
test_ring_history_corrupt_truncated_and_clamped(void)
{
	uint8_t ring[256];
	struct soccp_ring_channel ch[8];
	size_t n = 99u;

	/* Invalid arguments rejected cleanly */
	CHECK(!soccp_scan_glink_ring_history(NULL, 256u, 64u, true, ch, 8u, &n) && n == 0u, "NULL ring rejected");
	CHECK(!soccp_scan_glink_ring_history(ring, 256u, 64u, true, ch, 8u, NULL), "NULL out_count rejected");
	CHECK(!soccp_scan_glink_ring_history(ring, 4u, 0u, true, ch, 8u, &n), "ring_size < 8 rejected");
	CHECK(!soccp_scan_glink_ring_history(ring, 252u, 0u, true, ch, 8u, &n), "unaligned ring_size rejected");
	CHECK(!soccp_scan_glink_ring_history(ring, 256u, 64u, true, NULL, 8u, &n), "NULL out with max_out>0 rejected");

	/* Empty head == 0 returns true with 0 channels */
	memset(ring, 0, sizeof(ring));
	CHECK(soccp_scan_glink_ring_history(ring, sizeof(ring), 0u, true, ch, 8u, &n) && n == 0u, "empty head=0 ok");

	/* Clamped head > ring_size & unaligned head never read OOB under ASan */
	uint32_t pos = append_glink_open(ring, 0u, sizeof(ring), 3u, "PMIC_RTR_SOCCP_APPS");
	/* Place all-zero terminator after the valid OPEN */
	CHECK(soccp_scan_glink_ring_history(ring, sizeof(ring), 0x10000u, true, ch, 8u, &n), "clamped huge head ok");
	CHECK(n == 1u && ch[0].cid == 3u && ch[0].open, "clamped head found valid channel before zeros");
	CHECK(soccp_scan_glink_ring_history(ring, sizeof(ring), pos + 3u, true, ch, 8u, &n) && n == 1u,
	    "unaligned head clamped down safely");

	/* Truncated OPEN frame (name_len extends past head) stops cleanly after prior valid frame */
	memset(ring, 0, sizeof(ring));
	pos = append_glink_open(ring, 0u, sizeof(ring), 1u, "PMIC_RTR_SOCCP_APPS");
	soccp_put_le16(ring + pos + 0u, SOCCP_GLINK_CMD_OPEN);
	soccp_put_le16(ring + pos + 2u, 2u);
	soccp_put_le32(ring + pos + 4u, 128u); /* 128B name truncated inside remaining 16B */
	CHECK(soccp_scan_glink_ring_history(ring, sizeof(ring), pos + 16u, true, ch, 8u, &n) && n == 1u && ch[0].cid == 1u,
	    "truncated OPEN stopped cleanly");

	/* Corrupt INTENT with 32-bit-overflow count (1u << 29) stops cleanly without OOB */
	memset(ring, 0, sizeof(ring));
	pos = append_glink_open(ring, 0u, sizeof(ring), 1u, "PMIC_RTR_SOCCP_APPS");
	soccp_put_le16(ring + pos + 0u, SOCCP_GLINK_CMD_RX_INTENT);
	soccp_put_le16(ring + pos + 2u, 1u);
	soccp_put_le32(ring + pos + 4u, 1u << 29);
	CHECK(soccp_scan_glink_ring_history(ring, sizeof(ring), sizeof(ring), false, ch, 8u, &n) && n == 1u,
	    "overflow INTENT count stopped cleanly");

	/* Corrupt TX_DATA with huge chunk_size (0xfffffff0u) and truncated 8B TX_DATA both stop cleanly */
	memset(ring, 0, sizeof(ring));
	pos = append_glink_open(ring, 0u, sizeof(ring), 1u, "PMIC_RTR_SOCCP_APPS");
	soccp_put_le16(ring + pos + 0u, SOCCP_GLINK_CMD_TX_DATA);
	soccp_put_le16(ring + pos + 2u, 1u);
	soccp_put_le32(ring + pos + 4u, 1u);
	soccp_put_le32(ring + pos + 8u, 0xfffffff0u);
	CHECK(soccp_scan_glink_ring_history(ring, sizeof(ring), sizeof(ring), true, ch, 8u, &n) &&
	    n == 1u && ch[0].data_count == 0u, "overflow TX_DATA stopped cleanly");
	CHECK(soccp_scan_glink_ring_history(ring, sizeof(ring), pos + 8u, true, ch, 8u, &n) &&
	    n == 1u && ch[0].data_count == 0u, "8B truncated TX_DATA stopped cleanly");

	/* Unknown command (cmd=10) and wrapped garbage at offset 0 stop cleanly */
	memset(ring, 0, sizeof(ring));
	pos = append_glink_open(ring, 0u, sizeof(ring), 6u, "PMIC_RTR_SOCCP_APPS");
	pos = append_glink_cmd8(ring, pos, sizeof(ring), 10u, 0u, 0u);
	pos = append_glink_open(ring, pos, sizeof(ring), 7u, "AFTER_UNKNOWN");
	CHECK(soccp_scan_glink_ring_history(ring, sizeof(ring), pos, true, ch, 8u, &n) && n == 1u && ch[0].cid == 6u,
	    "unknown cmd=10 stopped cleanly before subsequent frame");

	memset(ring, 0xaa, sizeof(ring)); /* simulates mid-payload wrapped ring at offset 0 */
	CHECK(soccp_scan_glink_ring_history(ring, sizeof(ring), sizeof(ring), true, ch, 8u, &n) && n == 0u,
	    "wrapped garbage at offset 0 stopped cleanly with 0 channels");
}

static void
test_uefi_owned_channel_never_closes_stale(void)
{
	struct soccp_ring_channel tx_ch[4];
	struct soccp_ring_channel rx_ch[4];
	struct soccp_reopen_plan plan;
	uint8_t tx_ring[1024], rx_ring[1024];
	uint32_t tx_pos = 0u, rx_pos = 0u;
	size_t tx_n = 0u, rx_n = 0u;

	/*
	 * Regression test (Run 158 05c6:900e hard safety invariant):
	 * Case 1: Live UEFI-owned PMIC_RTR_SOCCP_APPS on lcid=1, rcid=2 MUST be marked uefi_owned
	 * and MUST NEVER trigger close_stale_first / GLINK_CLOSE!
	 */
	memset(tx_ring, 0, sizeof(tx_ring));
	memset(rx_ring, 0, sizeof(rx_ring));
	tx_pos = append_glink_open(tx_ring, 0u, sizeof(tx_ring), 1u, "PMIC_RTR_SOCCP_APPS");
	rx_pos = append_glink_open(rx_ring, 0u, sizeof(rx_ring), 2u, "PMIC_RTR_SOCCP_APPS");
	CHECK(soccp_scan_glink_ring_history(tx_ring, sizeof(tx_ring), tx_pos, true, tx_ch, 4u, &tx_n), "case1 tx");
	CHECK(soccp_scan_glink_ring_history(rx_ring, sizeof(rx_ring), rx_pos, false, rx_ch, 4u, &rx_n), "case1 rx");
	soccp_plan_channel_reopen(tx_ch, tx_n, rx_ch, rx_n, NULL, NULL, 3u, &plan);
	CHECK(plan.discovered && plan.uefi_owned && !plan.close_stale_first &&
	    plan.stale_lcid == 1u && plan.stale_rcid == 2u &&
	    plan.new_lcid == 3u && plan.new_lcid != plan.stale_lcid &&
	    strcmp(plan.channel_name, "PMIC_RTR_SOCCP_APPS") == 0,
	    "case1 live UEFI PMIC_RTR_SOCCP_APPS sets uefi_owned and NEVER close_stale_first (stale=%u/%u)",
	    plan.stale_lcid, plan.stale_rcid);

	/* Case 2: Live UEFI-owned PMIC_RTR_ADSP_APPS on lcid=3 -> uefi_owned, NEVER close_stale_first */
	memset(tx_ring, 0, sizeof(tx_ring));
	memset(rx_ring, 0, sizeof(rx_ring));
	tx_pos = append_glink_open(tx_ring, 0u, sizeof(tx_ring), 3u, "PMIC_RTR_ADSP_APPS");
	tx_pos = append_glink_open(tx_ring, tx_pos, sizeof(tx_ring), 4u, "OTHER_CHAN");
	rx_pos = append_glink_open(rx_ring, 0u, sizeof(rx_ring), 6u, "PMIC_RTR_ADSP_APPS");
	CHECK(soccp_scan_glink_ring_history(tx_ring, sizeof(tx_ring), tx_pos, true, tx_ch, 4u, &tx_n), "case2 tx");
	CHECK(soccp_scan_glink_ring_history(rx_ring, sizeof(rx_ring), rx_pos, false, rx_ch, 4u, &rx_n), "case2 rx");
	soccp_plan_channel_reopen(tx_ch, tx_n, rx_ch, rx_n, NULL, NULL, 3u, &plan);
	CHECK(plan.discovered && plan.uefi_owned && !plan.close_stale_first &&
	    plan.stale_lcid == 3u && plan.stale_rcid == 6u &&
	    plan.new_lcid == 5u && strcmp(plan.channel_name, "PMIC_RTR_ADSP_APPS") == 0,
	    "case2 live UEFI PMIC_RTR_ADSP_APPS sets uefi_owned and NEVER close_stale_first (new=%u)", plan.new_lcid);

	/* Case 3: RX-only live PMIC_RTR_SOCCP_APPS (e.g. TX wrapped) -> still uefi_owned, NEVER close_stale_first */
	memset(rx_ring, 0, sizeof(rx_ring));
	rx_pos = append_glink_open(rx_ring, 0u, sizeof(rx_ring), 5u, "PMIC_RTR_SOCCP_APPS");
	CHECK(soccp_scan_glink_ring_history(rx_ring, sizeof(rx_ring), rx_pos, false, rx_ch, 4u, &rx_n), "case3 rx");
	soccp_plan_channel_reopen(NULL, 0u, rx_ch, rx_n, NULL, NULL, 3u, &plan);
	CHECK(plan.discovered && plan.uefi_owned && !plan.close_stale_first &&
	    plan.stale_lcid == 0u && plan.stale_rcid == 5u,
	    "case3 RX-only live UEFI channel sets uefi_owned and NEVER close_stale_first");

	/* Case 4: Previously opened AND closed PMIC_RTR_SOCCP_APPS -> not live, safe to attach with fresh lcid */
	memset(tx_ring, 0, sizeof(tx_ring));
	memset(rx_ring, 0, sizeof(rx_ring));
	tx_pos = append_glink_open(tx_ring, 0u, sizeof(tx_ring), 3u, "PMIC_RTR_SOCCP_APPS");
	tx_pos = append_glink_cmd8(tx_ring, tx_pos, sizeof(tx_ring), SOCCP_GLINK_CMD_CLOSE, 3u, 0u);
	rx_pos = append_glink_open(rx_ring, 0u, sizeof(rx_ring), 5u, "PMIC_RTR_SOCCP_APPS");
	rx_pos = append_glink_cmd8(rx_ring, rx_pos, sizeof(rx_ring), SOCCP_GLINK_CMD_CLOSE, 5u, 0u);
	CHECK(soccp_scan_glink_ring_history(tx_ring, sizeof(tx_ring), tx_pos, true, tx_ch, 4u, &tx_n), "case4 tx");
	CHECK(soccp_scan_glink_ring_history(rx_ring, sizeof(rx_ring), rx_pos, false, rx_ch, 4u, &rx_n), "case4 rx");
	soccp_plan_channel_reopen(tx_ch, tx_n, rx_ch, rx_n, NULL, NULL, 3u, &plan);
	CHECK(!plan.discovered && !plan.uefi_owned && !plan.close_stale_first &&
	    plan.stale_lcid == 0u && plan.stale_rcid == 0u && plan.new_lcid == 4u,
	    "case4 closed channel safe with fresh lcid=%u", plan.new_lcid);

	/* Case 5: No open PMIC_RTR_* channel -> safe default PMIC_RTR_SOCCP_APPS on default lcid=3 */
	soccp_plan_channel_reopen(NULL, 0u, NULL, 0u, NULL, NULL, 3u, &plan);
	CHECK(!plan.discovered && !plan.uefi_owned && !plan.close_stale_first &&
	    plan.stale_lcid == 0u && plan.stale_rcid == 0u &&
	    plan.new_lcid == 3u && strcmp(plan.channel_name, SOCCP_GLINK_CHANNEL_NAME) == 0,
	    "case5 empty fallback exact");
}

static void
write_wrapped_bytes(uint8_t *ring, uint32_t ring_size, uint32_t off, const uint8_t *src, uint32_t len)
{
	uint32_t pos = off % ring_size;
	for (uint32_t i = 0u; i < len; i++) {
		ring[pos] = src[i];
		pos++;
		if (pos == ring_size) {
			pos = 0u;
		}
	}
}

static void
test_wrapped_ring_truncated_fifo_and_unread_fail_closed(void)
{
	uint8_t tx_ring[1024], rx_ring[1024];
	struct soccp_ring_channel tx_ch[8], rx_ch[8];
	struct soccp_ring_scan_info tx_info, rx_info;
	struct soccp_reopen_plan plan;
	size_t tx_n = 0u, rx_n = 0u;

	/*
	 * Test 1: Wrapped RX ring (tail > head) with OPEN "PMIC_RTR_SOCCP_APPS" crossing the
	 * wrap boundary [1008..1024) -> [0..16). Must discover the channel AND fail closed!
	 */
	memset(tx_ring, 0, sizeof(tx_ring));
	memset(rx_ring, 0, sizeof(rx_ring));
	uint8_t open_frame[64];
	uint32_t open_len = append_glink_open(open_frame, 0u, sizeof(open_frame), 7u, "PMIC_RTR_SOCCP_APPS");
	CHECK(open_len == 32u, "OPEN frame length is 32B (got %u)", open_len);
	uint32_t tail = sizeof(rx_ring) - 16u; /* 1008 */
	uint32_t head = open_len - 16u;        /* 16 */
	write_wrapped_bytes(rx_ring, sizeof(rx_ring), tail, open_frame, open_len);

	CHECK(soccp_scan_glink_ring_ex(tx_ring, sizeof(tx_ring), sizeof(tx_ring), 0u, 0u, true,
	    tx_ch, 8u, &tx_n, &tx_info), "wrap test tx scan ok");
	CHECK(soccp_scan_glink_ring_ex(rx_ring, sizeof(rx_ring), sizeof(rx_ring), tail, head, false,
	    rx_ch, 8u, &rx_n, &rx_info), "wrap test rx scan ok");
	CHECK(rx_info.wrapped && rx_info.has_unread && rx_info.history_truncated &&
	    rx_info.unread_bytes == open_len && rx_info.unread_complete,
	    "wrapped rx scan metadata exact (wrap=%u unread=%u trunc=%u)",
	    rx_info.wrapped, rx_info.unread_bytes, rx_info.history_truncated);
	CHECK(rx_n == 1u && rx_ch[0].cid == 7u && rx_ch[0].open &&
	    strcmp(rx_ch[0].name, "PMIC_RTR_SOCCP_APPS") == 0,
	    "wrapped OPEN across ring boundary discovered (n=%zu cid=%u name=%s)",
	    rx_n, rx_n ? rx_ch[0].cid : 0u, rx_n ? rx_ch[0].name : "");

	soccp_plan_channel_reopen(tx_ch, tx_n, rx_ch, rx_n, &tx_info, &rx_info, 3u, &plan);
	CHECK(plan.discovered && plan.uefi_owned && plan.history_truncated && !plan.close_stale_first &&
	    plan.stale_rcid == 7u && strcmp(plan.channel_name, "PMIC_RTR_SOCCP_APPS") == 0,
	    "wrapped live UEFI channel fails closed with uefi_owned=true");

	/*
	 * Test 2: Wrapped ring (tail > head) with NO PMIC_RTR_* visible in unread interval
	 * (only OTHER_CHAN). Because history wrapped, we cannot prove UEFI didn't open earlier ->
	 * MUST STILL fail closed with uefi_owned=true and close_stale_first=false!
	 */
	memset(rx_ring, 0, sizeof(rx_ring));
	uint32_t other_len = append_glink_open(open_frame, 0u, sizeof(open_frame), 9u, "DIAG_CTRL");
	tail = sizeof(rx_ring) - 8u;
	head = other_len - 8u;
	write_wrapped_bytes(rx_ring, sizeof(rx_ring), tail, open_frame, other_len);
	CHECK(soccp_scan_glink_ring_ex(rx_ring, sizeof(rx_ring), sizeof(rx_ring), tail, head, false,
	    rx_ch, 8u, &rx_n, &rx_info), "wrapped other-chan scan ok");
	CHECK(rx_info.wrapped && rx_info.history_truncated, "wrapped other-chan sets history_truncated");
	soccp_plan_channel_reopen(tx_ch, tx_n, rx_ch, rx_n, &tx_info, &rx_info, 3u, &plan);
	CHECK(!plan.discovered && plan.uefi_owned && plan.history_truncated && !plan.close_stale_first,
	    "wrapped unseen-channel MUST fail closed (uefi_owned=true)");

	/*
	 * Test 3: Oversized / truncated FIFO (fifo_size = 131072 > scan buf_size = 1024) with
	 * clean zeroed prefix -> MUST fail closed (history_truncated=true, uefi_owned=true)!
	 */
	memset(tx_ring, 0, sizeof(tx_ring));
	memset(rx_ring, 0, sizeof(rx_ring));
	CHECK(soccp_scan_glink_ring_ex(tx_ring, sizeof(tx_ring), 131072u, 0u, 0u, true,
	    tx_ch, 8u, &tx_n, &tx_info), "oversized fifo tx scan ok");
	CHECK(tx_info.history_truncated, "oversized fifo sets history_truncated");
	CHECK(soccp_scan_glink_ring_ex(rx_ring, sizeof(rx_ring), sizeof(rx_ring), 0u, 0u, false,
	    rx_ch, 8u, &rx_n, &rx_info), "normal rx scan ok");
	soccp_plan_channel_reopen(tx_ch, tx_n, rx_ch, rx_n, &tx_info, &rx_info, 3u, &plan);
	CHECK(plan.uefi_owned && plan.history_truncated && !plan.close_stale_first,
	    "oversized/truncated FIFO MUST fail closed (uefi_owned=true)");

	/*
	 * Test 4: Non-wrapped unread interval [tail..head) (tail < head) where prefix [0..tail)
	 * has garbage/corrupt header so linear prefix scan stops early, while [tail..head) opens
	 * PMIC_RTR_SOCCP_APPS -> must still discover the unread-interval channel AND fail closed!
	 */
	memset(rx_ring, 0, sizeof(rx_ring));
	memset(rx_ring, 0xaa, 64u); /* corrupt prefix before tail */
	tail = 64u;
	head = append_glink_open(rx_ring, tail, sizeof(rx_ring), 11u, "PMIC_RTR_SOCCP_APPS");
	CHECK(soccp_scan_glink_ring_ex(tx_ring, sizeof(tx_ring), sizeof(tx_ring), 0u, 0u, true,
	    tx_ch, 8u, &tx_n, &tx_info), "unread test clean tx ok");
	CHECK(soccp_scan_glink_ring_ex(rx_ring, sizeof(rx_ring), sizeof(rx_ring), tail, head, false,
	    rx_ch, 8u, &rx_n, &rx_info), "unread test rx ok");
	CHECK(rx_info.has_unread && rx_info.history_truncated && rx_info.unread_complete,
	    "unread interval scan flags exact");
	CHECK(rx_n == 1u && rx_ch[0].cid == 11u && rx_ch[0].open &&
	    strcmp(rx_ch[0].name, "PMIC_RTR_SOCCP_APPS") == 0,
	    "unread interval discovered PMIC_RTR_SOCCP_APPS after corrupt prefix");
	soccp_plan_channel_reopen(tx_ch, tx_n, rx_ch, rx_n, &tx_info, &rx_info, 3u, &plan);
	CHECK(plan.discovered && plan.uefi_owned && !plan.close_stale_first && plan.stale_rcid == 11u,
	    "unread-interval channel fails closed");

	/*
	 * Test 5: Drained previously-wrapped ring (tail == head, non-zero residue in [head..fifo_size))
	 * -> detects wrap residue and fails closed (uefi_owned=true)!
	 */
	memset(tx_ring, 0, sizeof(tx_ring));
	memset(rx_ring, 0, sizeof(rx_ring));
	uint32_t tx_end = append_glink_open(tx_ring, 0u, sizeof(tx_ring), 2u, "DIAG_CTRL");
	tx_end = append_glink_cmd8(tx_ring, tx_end, sizeof(tx_ring), SOCCP_GLINK_CMD_CLOSE, 2u, 0u);
	tx_ring[sizeof(tx_ring) - 4u] = 0x55u; /* prior wrap residue after head */
	CHECK(soccp_scan_glink_ring_ex(tx_ring, sizeof(tx_ring), sizeof(tx_ring), tx_end, tx_end, true,
	    tx_ch, 8u, &tx_n, &tx_info), "wrap-residue tx scan ok");
	CHECK(soccp_scan_glink_ring_ex(rx_ring, sizeof(rx_ring), sizeof(rx_ring), 0u, 0u, false,
	    rx_ch, 8u, &rx_n, &rx_info), "clean rx scan ok");
	CHECK(tx_info.wrapped && tx_info.history_truncated, "residue after head detected as prior wrap");
	soccp_plan_channel_reopen(tx_ch, tx_n, rx_ch, rx_n, &tx_info, &rx_info, 3u, &plan);
	CHECK(plan.uefi_owned && plan.history_truncated && !plan.close_stale_first,
	    "drained prior-wrap ring fails closed");

	/*
	 * Test 6: Clean non-wrapped ring where PMIC_RTR_SOCCP_APPS was opened AND closed, tail == head,
	 * and [head..fifo_size) is zero -> proven safe (history_truncated=false, uefi_owned=false).
	 */
	memset(tx_ring, 0, sizeof(tx_ring));
	memset(rx_ring, 0, sizeof(rx_ring));
	tx_end = append_glink_open(tx_ring, 0u, sizeof(tx_ring), 2u, "PMIC_RTR_SOCCP_APPS");
	tx_end = append_glink_cmd8(tx_ring, tx_end, sizeof(tx_ring), SOCCP_GLINK_CMD_CLOSE, 2u, 0u);
	uint32_t rx_end = append_glink_open(rx_ring, 0u, sizeof(rx_ring), 5u, "PMIC_RTR_SOCCP_APPS");
	rx_end = append_glink_cmd8(rx_ring, rx_end, sizeof(rx_ring), SOCCP_GLINK_CMD_CLOSE, 5u, 0u);
	CHECK(soccp_scan_glink_ring_ex(tx_ring, sizeof(tx_ring), sizeof(tx_ring), tx_end, tx_end, true,
	    tx_ch, 8u, &tx_n, &tx_info), "clean closed tx ok");
	CHECK(soccp_scan_glink_ring_ex(rx_ring, sizeof(rx_ring), sizeof(rx_ring), rx_end, rx_end, false,
	    rx_ch, 8u, &rx_n, &rx_info), "clean closed rx ok");
	CHECK(!tx_info.wrapped && !tx_info.has_unread && !tx_info.history_truncated &&
	    !rx_info.wrapped && !rx_info.has_unread && !rx_info.history_truncated,
	    "clean non-wrapped closed history proven complete");
	soccp_plan_channel_reopen(tx_ch, tx_n, rx_ch, rx_n, &tx_info, &rx_info, 3u, &plan);
	CHECK(!plan.discovered && !plan.uefi_owned && !plan.history_truncated && !plan.close_stale_first,
	    "clean closed non-wrapped ring allows safe attach");
}

int
main(void)
{
	test_opcode_whitelist();
	test_prop_get_parsers();
	test_oplus_oem_parser_and_op15_real_capture();
	test_2s_to_1s_scaling_and_time_remaining_invariant();
	test_overflow_and_fuzz_bounds();
	test_cursor_preserving_attach();
	test_vbat_yield_and_fallback_timeout();
	test_ring_history_scan_tx_rx_and_discovery();
	test_ring_history_corrupt_truncated_and_clamped();
	test_uefi_owned_channel_never_closes_stale();
	test_wrapped_ring_truncated_fifo_and_unread_fail_closed();
	if (failures != 0) {
		fprintf(stderr, "soccp_batt_test: %d/%d checks FAILED\n", failures, checks_run);
		return 1;
	}
	printf("soccp_batt_test: %d/%d checks passed\n", checks_run, checks_run);
	return 0;
}
