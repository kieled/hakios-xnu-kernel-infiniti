/*
 * Bluetooth's H4 packets and what is answered or changed between bluetoothd and the controller
 * (drivers/board/bt_hci.h), as it is: a packet's length from its first bytes, the answers given in the
 * kernel with the data bluetoothd's parsers read, what goes to the controller untouched, and the
 * controller's packets as bluetoothd is to see them.
 *
 *   bt_hci_test SCENARIO
 */
#include "fakekernel.h"
#include "board/bt_hci.h"

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

static uint8_t event[300];

/* a command: its opcode, then its parameters */
static unsigned
command(uint8_t *c, uint16_t op, const uint8_t *parameters, uint8_t length)
{
	c[0] = BT_H4_COMMAND;
	c[1] = (uint8_t)op;
	c[2] = (uint8_t)(op >> 8);
	c[3] = length;
	if (length != 0) {
		memcpy(c + 4, parameters, length);
	}
	return 4u + length;
}

/* the event is a Command Complete for OP, status 0, with DATA bytes after it */
static bool
completes(unsigned length, uint16_t op, unsigned data)
{
	return length == 7 + data && event[0] == BT_H4_EVENT && event[1] == 0x0e && event[2] == 4 + data && event[3] == 1 &&
	       event[4] == (uint8_t)op && event[5] == (uint8_t)(op >> 8) && event[6] == 0;
}

/* ---- scenarios ---------------------------------------------------------------------------------- */

/* each type's length from its header, and nothing until there is enough of the header to say */
static void
lengths(void)
{
	static const struct { uint8_t b[5]; unsigned have, length; } cases[] = {
		{ { 1, 0x03, 0x0c, 0 }, 4, 4 }, { { 1, 0x01, 0xfc, 6 }, 4, 10 }, { { 1, 0x01, 0xfc }, 3, 0 },
		{ { 2, 0x01, 0x20, 0x10, 0x01 }, 5, 5 + 0x110 }, { { 2, 0x01, 0x20, 0x10 }, 4, 0 },
		{ { 3, 0x01, 0x00, 60 }, 4, 64 },
		{ { 4, 0x0e, 4 }, 3, 7 }, { { 4, 0x0e }, 2, 0 }, { { 4, 0x3e, 255 }, 3, 258 },
		{ { 5, 0x01, 0x00, 0xff, 0xff }, 5, 5 + 0x3fff }, { { 5, 0, 0, 0x10, 0x40 }, 5, 5 + 0x10 },
		{ { 6, 0, 0, 0, 0 }, 5, 0 }, { { 0, 0, 0, 0, 0 }, 5, 0 }, { { 1 }, 0, 0 },
	};

	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		CHECK(bt_h4_length(cases[i].b, cases[i].have) == cases[i].length, "case %u: %u, not %u", i, bt_h4_length(cases[i].b,
		    cases[i].have), cases[i].length);
	}
	CHECK(bt_h4_length((const uint8_t[]){ 5, 0, 0, 0xff, 0xff }, 5) <= BT_H4_MOST, "nothing is longer than the longest");
}

/* what a host wrote, as a run of bytes: the whole packet at its head, nothing until it is all there, and a run that is
 * no host's thrown away */
static void
from_host(void)
{
	static const uint8_t reset[] = { 1, 0x03, 0x0c, 0, 2, 0x01, 0x20, 3, 0, 7, 8, 9 };
	uint8_t big[] = { 2, 0x01, 0x20, 0xff, 0x3f };

	CHECK(bt_h4_from_host(reset, 0, 100) == 0, "nothing: nothing yet");
	CHECK(bt_h4_from_host((const uint8_t[]){ 4 }, 0, 100) == 0, "nothing, whatever is in the queue past it");
	CHECK(bt_h4_from_host(reset, 3, 100) == 0, "a header not all there: nothing yet");
	CHECK(bt_h4_from_host(reset, 4, 100) == 4 && bt_h4_from_host(reset, 12, 100) == 4, "HCI_Reset, whatever comes after it");
	CHECK(bt_h4_from_host(reset + 4, 7, 100) == 0 && bt_h4_from_host(reset + 4, 8, 100) == 8, "an ACL packet once it is whole");
	CHECK(bt_h4_from_host((const uint8_t[]){ 4, 0x0e, 0 }, 3, 100) == -1, "an event: no host's");
	CHECK(bt_h4_from_host((const uint8_t[]){ 4 }, 1, 100) == -1, "the start of one, already");
	CHECK(bt_h4_from_host((const uint8_t[]){ 9, 0, 0, 0 }, 4, 100) == 0, "a type there is not, too few bytes to say");
	CHECK(bt_h4_from_host((const uint8_t[]){ 9, 0, 0, 0, 0 }, 5, 100) == -1, "a type there is not");
	CHECK(bt_h4_from_host(big, 5, 0x3fff + 5) == 0, "longest ACL, room for it: waited for");
	CHECK(bt_h4_from_host(big, 5, 0x3fff + 4) == -1, "no room for it: never whole");
}

/* the commands that go to the controller as they are */
static void
to_the_controller(void)
{
	uint8_t c[64];
	static const uint16_t ops[] = { 0x0c03, 0x1001, 0x1002, 0x0c13, 0x200b, 0x200c, 0x0405, 0x0c5c, 0x2049, 0x204b };

	for (unsigned i = 0; i < sizeof(ops) / sizeof(ops[0]); i++) {
		CHECK(bt_answer_here(c, command(c, ops[i], NULL, 0), BT_Q_DEFAULT, event, sizeof(event)) == 0, "0x%04x: sent", ops[i]);
	}
	CHECK(bt_answer_here((const uint8_t[]){ 2, 1, 0, 0, 0 }, 5, BT_Q_DEFAULT, event, sizeof(event)) == 0, "data: sent");
	CHECK(bt_answer_here((const uint8_t[]){ 1, 0x01, 0xfc }, 3, BT_Q_DEFAULT, event, sizeof(event)) == 0, "a command cut short: not ours");
}

/* Default Erroneous Data Reporting: Write done, Read done with the mode 0 -- and sent on, without the quirk */
static void
erroneous_data_reporting(void)
{
	uint8_t c[16];

	CHECK(completes(bt_answer_here(c, command(c, 0x0c5b, (const uint8_t[]){ 1 }, 1), BT_Q_DEFAULT, event, sizeof(event)), 0x0c5b, 0),
	    "write");
	CHECK(completes(bt_answer_here(c, command(c, 0x0c5a, NULL, 0), BT_Q_DEFAULT, event, sizeof(event)), 0x0c5a, 1) && event[7] == 0,
	    "read: off");
	CHECK(bt_answer_here(c, command(c, 0x0c5a, NULL, 0), BT_Q_DEFAULT & ~BT_Q_ERRDATA, event, sizeof(event)) == 0, "without it: sent");
}

/* LE Read Periodic Advertiser List Size: sixteen, said here */
static void
legacy_le(void)
{
	uint8_t c[16];

	CHECK(completes(bt_answer_here(c, command(c, 0x204a, NULL, 0), BT_Q_DEFAULT, event, sizeof(event)), 0x204a, 1) && event[7] == 0x10,
	    "sixteen");
	CHECK(bt_answer_here(c, command(c, 0x204a, NULL, 0), BT_Q_DEFAULT & ~BT_Q_LEGACY_LE, event, sizeof(event)) == 0, "without it: sent");
}

/* vendor commands: done, with what each parser reads after the status and no more */
static void
vendor_commands(void)
{
	static const struct { uint16_t op; uint8_t sub; unsigned data; int first; } cases[] = {
		{ 0xfd1b, 0, 64, 0x51 }, { 0xfce2, 0x15, 16, 0 }, { 0xfce2, 0x36, 16, 0 }, { 0xfce2, 0x0d, 8, 0 }, { 0xfce2, 0x2d, 4, 0 },
		{ 0xfce2, 0x05, 1, 0 }, { 0xfce2, 0x0a, 1, 0 }, { 0xfce2, 0x01, 0, 0 }, { 0xfd48, 0, 1, 0 }, { 0xfce9, 0, 0, 0 },
		{ 0xfc01, 0, 0, 0 }, { 0xfc6f, 0, 0, 0 },
	};
	uint8_t c[16];

	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		unsigned n = bt_answer_here(c, command(c, cases[i].op, &cases[i].sub, 1), BT_Q_DEFAULT, event, sizeof(event));
		bool zeros = true;

		for (unsigned k = 0; k < cases[i].data; k++) {
			zeros &= event[7 + k] == (k == 0 ? (uint8_t)cases[i].first : 0);
		}
		CHECK(completes(n, cases[i].op, cases[i].data) && zeros, "0x%04x sub 0x%02x: %u bytes", cases[i].op, cases[i].sub, n);
	}
	CHECK(bt_answer_here(c, command(c, 0xfce2, NULL, 0), BT_Q_DEFAULT, event, sizeof(event)) == 7, "no sub-command: none");
	CHECK(bt_answer_here(c, command(c, 0xfd1b, NULL, 0), BT_Q_DEFAULT & ~BT_Q_VENDOR, event, sizeof(event)) == 0, "without it: sent");
	CHECK(bt_answer_here(c, command(c, 0xfd1b, NULL, 0), BT_Q_DEFAULT, event, 70) == 0, "no room for the answer: none");
	CHECK(bt_answer_here(c, command(c, 0xfd1b, NULL, 0), BT_Q_DEFAULT, event, 71) == 71, "room for it to the byte: made");
}

/* the controller's own vendor events are not handed on; other events are, untouched */
static void
vendor_events(void)
{
	uint8_t p[] = { 4, 0xff, 2, 0x12, 0x34 }, q[] = { 4, 0x0e, 4, 1, 0x03, 0x0c, 0 }, r[] = { 4, 0x0e, 4, 1, 0x03, 0x0c, 0 };

	CHECK(bt_rewrite(p, sizeof(p), BT_Q_DEFAULT) == 0, "a vendor event: dropped");
	CHECK(bt_rewrite((uint8_t[]){ 4, 0xff, 0 }, 3, BT_Q_DEFAULT) == 0, "an empty one too");
	CHECK(bt_rewrite(p, sizeof(p), BT_Q_DEFAULT & ~BT_Q_VENDOR_EVENTS) == sizeof(p), "without it: handed on");
	CHECK(bt_rewrite(q, sizeof(q), BT_Q_DEFAULT) == sizeof(q) && memcmp(q, r, sizeof(q)) == 0, "HCI_Reset's answer: as it is");
}

/* Read Local Supported Commands: the LE commands and the reporting said, the rest as the controller has it */
static void
supported_commands(void)
{
	uint8_t p[7 + 64], before[7 + 64];

	memset(p, 0, sizeof(p));
	p[0] = 4;
	p[1] = 0x0e;
	p[2] = 4 + 64;
	p[3] = 1;
	p[4] = 0x02;
	p[5] = 0x10;
	p[7 + 5] = 0x80;                        /* (a bit of the controller's own) */
	memcpy(before, p, sizeof(p));
	CHECK(bt_rewrite(p, sizeof(p), BT_Q_DEFAULT) == sizeof(p), "handed on");
	CHECK(p[7 + 25] == 0xf7 && p[7 + 26] == 0xff && p[7 + 27] == 0xff && p[7 + 28] == 0x7f && p[7 + 24] == 0x60 && p[7 + 18] == 0x0c,
	    "the LE commands and the reporting: %02x %02x %02x %02x %02x %02x", p[32], p[33], p[34], p[35], p[31], p[25]);
	CHECK(p[7 + 5] == 0x80 && p[7 + 63] == 0, "the controller's own bits kept");
	memcpy(p, before, sizeof(p));
	p[6] = 1;                               /* (an error: no bits to speak of) */
	CHECK(bt_rewrite(p, sizeof(p), BT_Q_DEFAULT) == sizeof(p) && p[7 + 25] == 0, "a failed read: as it is");
	memcpy(p, before, sizeof(p));
	CHECK(bt_rewrite(p, sizeof(p) - 1, BT_Q_DEFAULT) == sizeof(p) - 1 && p[7 + 25] == 0, "a short one: as it is");
	CHECK(bt_rewrite(p, sizeof(p), BT_Q_DEFAULT & ~BT_Q_ERRDATA) == sizeof(p) && p[7 + 18] == 0 && p[7 + 25] == 0xf7,
	    "the reporting said only when it is answered");
}

/* 0xfe37 -> 0x2041 RFU 2M PHY stripping and Core 1 / Core 2 multi-core scan parameter coalescing */
static void
scan_translate_and_merge(void)
{
	uint8_t out[64];
	uint16_t orig = 0;
	struct bt_scan_merge st, next;

	/* 1. 0xfe37 with 1M + 2M (phys=0x03): bit 1 (2M) must be stripped, keeping only 1M */
	static const uint8_t fe37_1m_2m[] = {
		1, 0x37, 0xfe, 19,
		0x01, 0x00, 0x03, 0x02, 0x01,
		0x01, 0xe0, 0x01, 0x30, 0x00, 0x1e, 0x00,      /* 1M: active, int 0x01e0, win 0x0030 */
		0x00, 0x90, 0x01, 0x10, 0x00, 0x1e, 0x00,      /* 2M (RFU in 0x2041): skipped */
	};
	unsigned n = bt_translate(fe37_1m_2m, sizeof(fe37_1m_2m), BT_Q_DEFAULT, out, sizeof(out), &orig);
	CHECK(n == 12 && orig == 0xfe37 && out[1] == 0x41 && out[2] == 0x20 && out[3] == 8 && out[6] == 0x01 &&
	    out[7] == 0x01 && out[8] == 0xe0 && out[9] == 0x01 && out[10] == 0x30 && out[11] == 0x00,
	    "1M+2M stripped to 1M: n=%u phys=%#x", n, out[6]);

	/* 2. 0xfe37 with 1M + 2M + Coded (phys=0x07): strips 2M, keeps 1M and Coded in order */
	static const uint8_t fe37_all[] = {
		1, 0x37, 0xfe, 26,
		0x01, 0x00, 0x07, 0x02, 0x01,
		0x00, 0xe0, 0x01, 0x30, 0x00, 0x00, 0x00,      /* 1M */
		0x01, 0x50, 0x00, 0x20, 0x00, 0x00, 0x00,      /* 2M (skipped) */
		0x01, 0x40, 0x02, 0x60, 0x00, 0x00, 0x00,      /* Coded */
	};
	n = bt_translate(fe37_all, sizeof(fe37_all), BT_Q_DEFAULT, out, sizeof(out), &orig);
	CHECK(n == 17 && out[3] == 13 && out[6] == 0x05 && out[7] == 0x00 && out[10] == 0x30 &&
	    out[12] == 0x01 && out[13] == 0x40 && out[14] == 0x02 && out[15] == 0x60 && out[16] == 0x00,
	    "1M+2M+Coded -> 1M+Coded: n=%u phys=%#x", n, out[6]);

	/* 3. 0xfe37 with 2M only (phys=0x02): returns 0 and is answered locally even without BT_Q_VENDOR */
	static const uint8_t fe37_2m_only[] = {
		1, 0x37, 0xfe, 12,
		0x01, 0x00, 0x02, 0x02, 0x01,
		0x00, 0xe0, 0x01, 0x30, 0x00, 0x1e, 0x00,
	};
	CHECK(bt_translate(fe37_2m_only, sizeof(fe37_2m_only), BT_Q_SCAN, out, sizeof(out), &orig) == 0, "2M-only not sent");
	n = bt_answer_here(fe37_2m_only, sizeof(fe37_2m_only), BT_Q_SCAN, out, sizeof(out));
	CHECK(n == 7 && out[0] == 4 && out[1] == 0x0e && out[4] == 0x37 && out[5] == 0xfe && out[6] == 0,
	    "2M-only answered locally under BT_Q_SCAN alone: n=%u", n);

	/* 4. Core 1 (window=0x0030) followed by Core 2 (window=0x002b): Core 2 suppressed (0) to preserve Core 1 */
	static const uint8_t core1[] = {
		1, 0x37, 0xfe, 12, 0x01, 0x00, 0x01, 0x02, 0x01, 0x00, 0xe0, 0x01, 0x30, 0x00, 0x1e, 0x00,
	};
	static const uint8_t core2_narrow[] = {
		1, 0x37, 0xfe, 12, 0x01, 0x00, 0x01, 0x02, 0x02, 0x00, 0xe0, 0x01, 0x2b, 0x00, 0x1e, 0x00,
	};
	bt_scan_merge_reset(&st);
	n = bt_translate(core1, sizeof(core1), BT_Q_DEFAULT, out, sizeof(out), &orig);
	CHECK(bt_scan_merge_apply(&st, core1, sizeof(core1), out, n, sizeof(out), &next) == 12 && next.active, "Core 1 sent");
	st = next;
	n = bt_translate(core2_narrow, sizeof(core2_narrow), BT_Q_DEFAULT, out, sizeof(out), &orig);
	CHECK(bt_scan_merge_apply(&st, core2_narrow, sizeof(core2_narrow), out, n, sizeof(out), &next) == 0,
	    "Core 2 narrower window suppressed");

	/* 5. Core 2 with different own_addr or filter policy: not suppressed, forwarded with new policy */
	static const uint8_t core2_filter[] = {
		1, 0x37, 0xfe, 12, 0x01, 0x01, 0x01, 0x02, 0x02, 0x00, 0xe0, 0x01, 0x2b, 0x00, 0x1e, 0x00,
	};
	static const uint8_t core2_addr[] = {
		1, 0x37, 0xfe, 12, 0x00, 0x00, 0x01, 0x02, 0x02, 0x00, 0xe0, 0x01, 0x2b, 0x00, 0x1e, 0x00,
	};
	n = bt_translate(core2_filter, sizeof(core2_filter), BT_Q_DEFAULT, out, sizeof(out), &orig);
	n = bt_scan_merge_apply(&st, core2_filter, sizeof(core2_filter), out, n, sizeof(out), &next);
	CHECK(n == 12 && out[5] == 0x01 && next.filter == 0x01, "Core 2 filter change forwarded: n=%u filter=%u", n, out[5]);
	n = bt_translate(core2_addr, sizeof(core2_addr), BT_Q_DEFAULT, out, sizeof(out), &orig);
	n = bt_scan_merge_apply(&st, core2_addr, sizeof(core2_addr), out, n, sizeof(out), &next);
	CHECK(n == 12 && out[4] == 0x00 && next.own_addr == 0x00, "Core 2 own_addr change forwarded: n=%u addr=%u", n, out[4]);

	/* 6. Core 2 with shorter interval (0x0020) < Core 1 window (0x0030) + active: merged & window clamped <= interval */
	static const uint8_t core2_active_fast[] = {
		1, 0x37, 0xfe, 12, 0x01, 0x00, 0x01, 0x02, 0x02, 0x01, 0x20, 0x00, 0x10, 0x00, 0x00, 0x00,
	};
	n = bt_translate(core2_active_fast, sizeof(core2_active_fast), BT_Q_DEFAULT, out, sizeof(out), &orig);
	n = bt_scan_merge_apply(&st, core2_active_fast, sizeof(core2_active_fast), out, n, sizeof(out), &next);
	CHECK(n == 12 && out[7] == 0x01 && out[8] == 0x20 && out[9] == 0x00 && out[10] == 0x20 && out[11] == 0x00,
	    "Core 2 active+shorter interval merged & window clamped: n=%u type=%u int=%#x win=%#x",
	    n, out[7], out[8] | (out[9] << 8), out[10] | (out[11] << 8));

	/* 7. Core 2 alone after reset (mainWindow == 0): forwarded normally */
	bt_scan_merge_reset(&st);
	n = bt_translate(core2_narrow, sizeof(core2_narrow), BT_Q_DEFAULT, out, sizeof(out), &orig);
	CHECK(bt_scan_merge_apply(&st, core2_narrow, sizeof(core2_narrow), out, n, sizeof(out), &next) == 12,
	    "Core 2 alone forwarded after reset");
}

static void
vsc_echo_and_fe3b(void)
{
	uint8_t event[300];
	unsigned n;

	/* 0xfe3b (_BCM_LEMetaGetLPCoreStatistics): 216 payload bytes (223 total) + sub-opcode echoed in byte 7 */
	static const uint8_t fe3b[] = { 1, 0x3b, 0xfe, 1, 0x01 };
	n = bt_answer_here(fe3b, sizeof(fe3b), BT_Q_DEFAULT, event, sizeof(event));
	CHECK(n == 7 + 216 && event[0] == 4 && event[1] == 0x0e && event[2] == 4 + 216 &&
	    event[4] == 0x3b && event[5] == 0xfe && event[6] == 0 && event[7] == 0x01 && event[8] == 0,
	    "0xfe3b: 216 payload bytes with sub 0x01 echoed (n=%u, plen=%u, b7=%#x)", n, event[2], event[7]);

	/* 0xfce2 sub 0x2c and 0x13: 16 payload bytes (23 total) + sub-opcode echoed in byte 7 */
	static const uint8_t fce2_2c[] = { 1, 0xe2, 0xfc, 5, 0x2c, 0x01, 0x00, 0x00, 0x00 };
	static const uint8_t fce2_13[] = { 1, 0xe2, 0xfc, 2, 0x13, 0x00 };
	n = bt_answer_here(fce2_2c, sizeof(fce2_2c), BT_Q_DEFAULT, event, sizeof(event));
	CHECK(n == 7 + 16 && event[6] == 0 && event[7] == 0x2c && event[8] == 0,
	    "0xfce2/0x2c: 16 bytes with sub 0x2c echoed (n=%u, b7=%#x)", n, event[7]);
	n = bt_answer_here(fce2_13, sizeof(fce2_13), BT_Q_DEFAULT, event, sizeof(event));
	CHECK(n == 7 + 16 && event[6] == 0 && event[7] == 0x13 && event[8] == 0,
	    "0xfce2/0x13: 16 bytes with sub 0x13 echoed (n=%u, b7=%#x)", n, event[7]);
}

static void
sanitize_0c6d_and_qca_le(void)
{
	/* Write_LE_Host_Support (0x0c6d): zero deprecated Simultaneous_LE_Host (param[1]) */
	uint8_t le_host_1[] = { 1, 0x6d, 0x0c, 2, 0x01, 0x01 };
	uint8_t le_host_0[] = { 1, 0x6d, 0x0c, 2, 0x01, 0x00 };
	uint8_t other_cmd[] = { 1, 0x03, 0x0c, 0 };

	CHECK(bt_sanitize_host_cmd(le_host_1, sizeof(le_host_1)) && le_host_1[4] == 1 && le_host_1[5] == 0,
	    "0x0c6d Simultaneous_LE_Host=1 zeroed");
	CHECK(!bt_sanitize_host_cmd(le_host_0, sizeof(le_host_0)) && le_host_0[4] == 1 && le_host_0[5] == 0,
	    "0x0c6d Simultaneous_LE_Host=0 unchanged");
	CHECK(!bt_sanitize_host_cmd(other_cmd, sizeof(other_cmd)), "other opcodes untouched");

	/* Audited QCA LE opcodes natively supported by WCN7861 (status=0x00 in logs): must NOT be masked */
	static const uint16_t qca_le_ops[] = { 0x2007, 0x2024, 0x2031, 0x2074, 0x207d };
	uint8_t event[32];

	for (unsigned i = 0; i < sizeof(qca_le_ops) / sizeof(qca_le_ops[0]); i++) {
		uint8_t cmd[] = { 1, (uint8_t)qca_le_ops[i], (uint8_t)(qca_le_ops[i] >> 8), 0 };
		CHECK(bt_answer_here(cmd, sizeof(cmd), BT_Q_DEFAULT, event, sizeof(event)) == 0,
		    "WCN7861 native LE opcode 0x%02x must pass to controller", qca_le_ops[i]);
	}
}

static void
adv_addr_synthesis(void)
{
	struct bt_adv a;
	uint8_t cmd[4 + 255];
	unsigned clen = 0;

	memset(&a, 0, sizeof(a));

	/* 1. 0x2035 for set 2 refused with 0x42 -> kept */
	static const uint8_t set_addr[] = { 1, 0x35, 0x20, 7, 2, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x44 };
	uint8_t cc_2035_err[] = { 4, 0x0e, 4, 1, 0x35, 0x20, 0x42 };
	bt_adv_sent(&a, set_addr, sizeof(set_addr));
	CHECK(bt_adv_answer(&a, cc_2035_err, sizeof(cc_2035_err), cmd, sizeof(cmd), &clen) == BT_ADV_PASS &&
	    cc_2035_err[6] == 0 && (a.kept & (1u << 2)), "0x2035 refusal rewritten to 0 and kept");

	/* 2. 0x2037 for uncreated set 2 -> synthesizes 2-step chain: 0x2036 (random) + 0x2035 */
	static const uint8_t adv_data[] = { 1, 0x37, 0x20, 6, 2, 0x03, 0x01, 0x02, 0x01, 0x06 };
	CHECK(bt_adv_addr_before(&a, adv_data, sizeof(adv_data)), "0x2037 triggers chain synthesis");
	CHECK(a.chain_n == 2 && a.chain_len[0] == 29 && a.chain[0][1] == 0x36 && a.chain[0][2] == 0x20 &&
	    a.chain[0][4] == 2 && a.chain[0][14] == 1, "step 0 is 0x2036 handle 2 random addr");
	CHECK(a.chain_len[1] == 11 && memcmp(a.chain[1], set_addr, 11) == 0, "step 1 is kept 0x2035");

	/* Async LE report arriving mid-chain must pass through undisturbed */
	uint8_t async_evt[] = { 4, 0x3e, 3, 0x0d, 0x00, 0x00 };
	CHECK(bt_adv_answer(&a, async_evt, sizeof(async_evt), cmd, sizeof(cmd), &clen) == BT_ADV_PASS,
	    "async event passes through while chain in flight");

	/* CC for synthesized 0x2036 -> eaten, yields step 1 (0x2035) and marks set 2 made */
	uint8_t cc_2036_ok[] = { 4, 0x0e, 5, 1, 0x36, 0x20, 0x00, 0x07 };
	CHECK(bt_adv_answer(&a, cc_2036_ok, sizeof(cc_2036_ok), cmd, sizeof(cmd), &clen) == BT_ADV_CHAIN_NEXT &&
	    clen == 11 && memcmp(cmd, set_addr, 11) == 0 && (a.made & (1u << 2)),
	    "0x2036 CC advances to 0x2035 and sets made bit");

	/* CC for synthesized 0x2035 -> eaten, yields held host 0x2037 and clears chain_n/kept */
	uint8_t cc_2035_ok[] = { 4, 0x0e, 4, 1, 0x35, 0x20, 0x00 };
	CHECK(bt_adv_answer(&a, cc_2035_ok, sizeof(cc_2035_ok), cmd, sizeof(cmd), &clen) == BT_ADV_CHAIN_NEXT &&
	    clen == sizeof(adv_data) && memcmp(cmd, adv_data, sizeof(adv_data)) == 0 &&
	    a.chain_n == 0 && !(a.kept & (1u << 2)), "0x2035 CC releases held 0x2037");

	/* 3. Subsequent 0x2039 on already-made set 2 -> no synthesis needed */
	static const uint8_t adv_en_2[] = { 1, 0x39, 0x20, 6, 1, 1, 2, 0, 0, 0 };
	CHECK(!bt_adv_addr_before(&a, adv_en_2, sizeof(adv_en_2)), "already-made set 2 not re-synthesized");

	/* 4. 0x2039 on uncreated set 3 with no kept address -> 1-step chain (0x2036 public addr) */
	static const uint8_t adv_en_3[] = { 1, 0x39, 0x20, 6, 1, 1, 3, 0, 0, 0 };
	CHECK(bt_adv_addr_before(&a, adv_en_3, sizeof(adv_en_3)) && a.chain_n == 1 &&
	    a.chain[0][4] == 3 && a.chain[0][14] == 0, "uncreated set 3 gets 1-step public 0x2036");
	CHECK(bt_adv_answer(&a, cc_2036_ok, sizeof(cc_2036_ok), cmd, sizeof(cmd), &clen) == BT_ADV_CHAIN_NEXT &&
	    clen == sizeof(adv_en_3) && memcmp(cmd, adv_en_3, sizeof(adv_en_3)) == 0 &&
	    a.chain_n == 0 && (a.made & (1u << 3)), "set 3 0x2036 CC releases held 0x2039");

	/* 5. Remove set 3 (0x203c) and HCI_Reset (0x0c03) clear made bits */
	static const uint8_t rm_3[] = { 1, 0x3c, 0x20, 1, 3 };
	static const uint8_t hci_reset[] = { 1, 0x03, 0x0c, 0 };
	bt_adv_sent(&a, rm_3, sizeof(rm_3));
	CHECK(!(a.made & (1u << 3)) && (a.made & (1u << 2)), "0x203c clears only set 3 made bit");
	bt_adv_sent(&a, hci_reset, sizeof(hci_reset));
	CHECK(a.made == 0 && a.kept == 0 && a.chain_n == 0, "0x0c03 clears all adv state");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "lengths", lengths }, { "from_host", from_host }, { "to_the_controller", to_the_controller }, { "erroneous_data_reporting", erroneous_data_reporting },
		{ "legacy_le", legacy_le }, { "vendor_commands", vendor_commands }, { "vendor_events", vendor_events },
		{ "supported_commands", supported_commands }, { "scan_translate_and_merge", scan_translate_and_merge },
		{ "vsc_echo_and_fe3b", vsc_echo_and_fe3b }, { "sanitize_0c6d_and_qca_le", sanitize_0c6d_and_qca_le },
		{ "adv_addr_synthesis", adv_addr_synthesis },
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
			fprintf(stderr, "%-24s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
