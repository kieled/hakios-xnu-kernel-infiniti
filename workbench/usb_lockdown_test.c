/* SPDX-License-Identifier: MIT */
/*
 * Host unit test for components/usb/rw_lockdown_fix_core.h:
 *   - OP15 iPhone12,1 (N104AP) ChipID 0x8030 / BoardId 0x04 / SecurityDomain 1
 *   - Dynamic ECID decode from /chosen/unique-chip-id + USB iSerialNumber formatting
 *   - Canonical UDID rewrite (00008015- -> 00008030- and hyphenless 00008015 -> 00008030)
 *   - Process role classification, developer mode sysctl handler, and once-latch
 */
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../components/usb/rw_lockdown_fix_core.h"

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

static void
op15_identity_constants(void)
{
	int32_t val = 0;

	/* Must match OnePlus 15 iPhone12,1 (N104AP) identity, NOT Xiaomi iPhone18,1 (0x8150/0x0C). */
	CHECK(RW_LD_CHIP_ID_VALUE == 0x8030, "ChipID expected 0x8030, got 0x%x", (unsigned)RW_LD_CHIP_ID_VALUE);
	CHECK(RW_LD_BOARD_ID_VALUE == 0x04, "BoardId expected 0x04, got 0x%x", (unsigned)RW_LD_BOARD_ID_VALUE);
	CHECK(RW_LD_SEC_DOMAIN_VALUE == 1, "SecurityDomain expected 1, got %d", (int)RW_LD_SEC_DOMAIN_VALUE);

	CHECK(rw_ld_effective_mg_action_ex("ChipID", false, false, false, &val) == RW_LD_MG_CHIP_ID && val == 0x8030,
	    "MG ChipID -> 0x8030 (got 0x%x)", (unsigned)val);
	CHECK(rw_ld_effective_mg_action_ex("kMGQChipID", false, false, false, &val) == RW_LD_MG_CHIP_ID && val == 0x8030,
	    "MG kMGQChipID -> 0x8030");
	CHECK(rw_ld_effective_mg_action_ex("BoardId", false, false, false, &val) == RW_LD_MG_BOARD_ID && val == 0x04,
	    "MG BoardId -> 0x04 (got 0x%x)", (unsigned)val);
	CHECK(rw_ld_effective_mg_action_ex("kMGQBoardId", false, false, false, &val) == RW_LD_MG_BOARD_ID && val == 0x04,
	    "MG kMGQBoardId -> 0x04");
	CHECK(rw_ld_effective_mg_action_ex("SecurityDomain", false, false, false, &val) == RW_LD_MG_SEC_DOMAIN && val == 1,
	    "MG SecurityDomain -> 1");
	CHECK(rw_ld_effective_mg_action_ex("MobileDeviceMinimumVersion", false, false, false, &val) == RW_LD_MG_RETURN_NULL,
	    "MG MobileDeviceMinimumVersion -> NULL");
	CHECK(rw_ld_effective_mg_action_ex("UniqueDeviceID", false, false, false, &val) == RW_LD_MG_REWRITE_UDID,
	    "MG UniqueDeviceID -> rewrite");
	CHECK(rw_ld_effective_mg_action_ex("UniqueDeviceID", false, false, true, &val) == RW_LD_MG_PASSTHROUGH,
	    "keep_8015 suppresses UDID rewrite");
	CHECK(rw_ld_effective_mg_action_ex("UniqueChipID", false, false, false, &val) == RW_LD_MG_PASSTHROUGH,
	    "UniqueChipID passes through dynamically");
	CHECK(rw_ld_effective_mg_action_ex("ChipID", true, false, false, &val) == RW_LD_MG_PASSTHROUGH,
	    "global_disabled passes through");
	CHECK(rw_ld_effective_mg_action_ex("ChipID", false, true, false, &val) == RW_LD_MG_PASSTHROUGH,
	    "mg_passthrough passes through ChipID");
	CHECK(rw_ld_effective_mg_action_ex("MobileDeviceMinimumVersion", false, true, false, &val) == RW_LD_MG_RETURN_NULL,
	    "MobileDeviceMinimumVersion still suppressed unless global_disabled");
}

static void
udid_and_dynamic_ecid(void)
{
	const uint8_t ecid_le_a[8] = { 0xF7, 0xE6, 0xD5, 0xC4, 0xB3, 0xA2, 0x01, 0x00 };
	const uint8_t ecid_le_b[8] = { 0xDD, 0xB3, 0x20, 0x46, 0x55, 0x77, 0x0B, 0x00 };
	const uint8_t zero_le[8] = { 0 };
	uint64_t ecid = 0;
	char serial[32];
	char out[64];

	CHECK(rw_ld_decode_dt_ecid(ecid_le_a, sizeof(ecid_le_a), &ecid) && ecid == 0x0001A2B3C4D5E6F7ULL,
	    "decode LE ECID A: 0x%llx", (unsigned long long)ecid);
	CHECK(rw_ld_format_usb_serial(ecid, serial, sizeof(serial)) &&
	    strcmp(serial, "000080300001A2B3C4D5E6F7") == 0,
	    "USB serial A: %s", serial);

	CHECK(rw_ld_decode_dt_ecid(ecid_le_b, sizeof(ecid_le_b), &ecid) && ecid == 0x000B77554620B3DDULL,
	    "decode LE ECID B: 0x%llx", (unsigned long long)ecid);
	CHECK(rw_ld_format_usb_serial(ecid, serial, sizeof(serial)) &&
	    strcmp(serial, "00008030000B77554620B3DD") == 0,
	    "USB serial B: %s", serial);

	/* Reject invalid ECID inputs */
	CHECK(!rw_ld_decode_dt_ecid(zero_le, sizeof(zero_le), &ecid), "zero ECID rejected");
	CHECK(!rw_ld_decode_dt_ecid(ecid_le_a, 4, &ecid), "short ECID rejected");
	CHECK(!rw_ld_decode_dt_ecid(NULL, 8, &ecid), "NULL bytes rejected");
	CHECK(!rw_ld_format_usb_serial(0, serial, sizeof(serial)), "zero serial rejected");
	CHECK(!rw_ld_format_usb_serial(ecid, serial, 24), "too-small serial buffer rejected");

	/* Canonicalize 00008015 -> 00008030 (with and without hyphen) */
	CHECK(rw_ld_rewrite_canonical_udid("00008015-0001A2B3C4D5E6F7", false, out, sizeof(out)) &&
	    strcmp(out, "00008030-0001A2B3C4D5E6F7") == 0,
	    "hyphenated UDID rewrite: %s", out);
	CHECK(rw_ld_rewrite_canonical_udid("000080150001A2B3C4D5E6F7", false, out, sizeof(out)) &&
	    strcmp(out, "000080300001A2B3C4D5E6F7") == 0,
	    "hyphenless USB serial rewrite: %s", out);
	/* Rewritten hyphenless UDID must match USB iSerialNumber for the same ECID */
	CHECK(strcmp(out, "000080300001A2B3C4D5E6F7") == 0, "UDID matches USB iSerialNumber");

	/* Non-8015, non-hex, keep_8015, or short buffer must not rewrite */
	CHECK(!rw_ld_rewrite_canonical_udid("00008030-0001A2B3C4D5E6F7", false, out, sizeof(out)),
	    "already 00008030 not rewritten");
	CHECK(!rw_ld_rewrite_canonical_udid("00008015-0001A2B3C4D5E6F7", true, out, sizeof(out)),
	    "keep_8015 disables rewrite");
	CHECK(!rw_ld_rewrite_canonical_udid("00008015-ZZZZ", false, out, sizeof(out)),
	    "non-hex UDID rejected");
	CHECK(!rw_ld_rewrite_canonical_udid("00008015-0001A2B3C4D5E6F7", false, out, 10),
	    "small output buffer rejected");
}

static void
roles_devmode_and_latch(void)
{
	int err = -1;
	int64_t v64 = -1;
	int32_t v32 = -1;
	size_t len;
	struct rw_ld_once_latch latch;

	CHECK(rw_ld_classify_process("lockdownd") == RW_LD_ROLE_LOCKDOWND, "lockdownd role");
	CHECK(rw_ld_classify_process("remotepairingdeviced") == RW_LD_ROLE_REMOTEPAIRING, "remotepairingdeviced role");
	CHECK(rw_ld_classify_process("amfid") == RW_LD_ROLE_AMFID, "amfid role");
	CHECK(rw_ld_classify_process("mobile_storage_proxy") == RW_LD_ROLE_STORAGE_PROXY, "storage proxy role");
	CHECK(rw_ld_classify_process("remoted") == RW_LD_ROLE_REMOTED, "remoted role");
	CHECK(rw_ld_classify_process("SpringBoard") == RW_LD_ROLE_NONE, "unrelated process -> NONE");
	CHECK(rw_ld_is_target_process("lockdownd") && !rw_ld_is_target_process("remotepairingdeviced"), "target check");

	len = sizeof(v64);
	CHECK(rw_ld_handle_devmode_sysctl("security.mac.amfi.developer_mode_status", &v64, &len, NULL, 0, true, &err) &&
	    err == 0 && v64 == 1 && len == sizeof(int64_t), "devmode enabled 64-bit");
	len = sizeof(v32);
	CHECK(rw_ld_handle_devmode_sysctl("security.mac.amfi.developer_mode_status", &v32, &len, NULL, 0, false, &err) &&
	    err == 0 && v32 == 0 && len == sizeof(int32_t), "devmode disabled 32-bit");
	len = 0;
	CHECK(rw_ld_handle_devmode_sysctl("security.mac.amfi.developer_mode_resolved", NULL, &len, NULL, 0, false, &err) &&
	    err == 0 && len == sizeof(int64_t), "size probe");
	len = sizeof(v64);
	CHECK(rw_ld_handle_devmode_sysctl("security.mac.amfi.developer_mode_status", &v64, &len, &v64, sizeof(v64), true, &err) &&
	    err == EPERM, "write refused with EPERM");
	len = 2;
	CHECK(rw_ld_handle_devmode_sysctl("security.mac.amfi.developer_mode_status", &v32, &len, NULL, 0, true, &err) &&
	    err == ENOMEM, "tiny buffer refused with ENOMEM");
	CHECK(!rw_ld_handle_devmode_sysctl("kern.osversion", &v64, &len, NULL, 0, true, &err), "unrelated sysctl untouched");

	rw_ld_latch_init(&latch);
	CHECK(!rw_ld_latch_has_fired(&latch), "latch starts unfired");
	CHECK(rw_ld_latch_try_fire(&latch), "first fire succeeds");
	CHECK(rw_ld_latch_has_fired(&latch), "latch marked fired");
	CHECK(!rw_ld_latch_try_fire(&latch), "second fire rejected");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "op15_identity_constants", op15_identity_constants },
		{ "udid_and_dynamic_ecid", udid_and_dynamic_ecid },
		{ "roles_devmode_and_latch", roles_devmode_and_latch },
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
			fprintf(stderr, "%-28s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
