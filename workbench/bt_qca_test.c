/*
 * The firmware a Qualcomm Bluetooth controller is given (drivers/board/bt_qca.h), as it is: what a file is, the
 * segments that carry it, which of them the controller answers, and what its answers say.
 *
 *   bt_qca_test SCENARIO
 */
#include "fakekernel.h"
#include "board/bt_qca.h"

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

/* a TLV file of TYPE whose LENGTH bytes after the header word are what MAKE writes */
static uint32_t
tlv(uint8_t *file, uint8_t type, uint32_t length)
{
	file[0] = type;
	file[1] = (uint8_t)length;
	file[2] = (uint8_t)(length >> 8);
	file[3] = (uint8_t)(length >> 16);
	for (uint32_t i = 0; i < length; i++) {
		file[4 + i] = (uint8_t)(i * 13 + 5);
	}
	return 4 + length;
}

static uint8_t file[4096], command[300];

/* ---- scenarios ---------------------------------------------------------------------------------- */

/* a patch, a configuration, an ELF file, and what is none of them */
static void
kinds(void)
{
	struct bt_qca_file f;
	uint32_t n;

	n = tlv(file, 1, 600);
	file[4 + 10] = BT_QCA_NO_EITHER;                /* the download mode */
	file[4 + 12] = 0x13;                            /* the product, the ROM build, the patch version */
	file[4 + 13] = 0x00;
	file[4 + 14] = 0x11;
	file[4 + 15] = 0x02;
	file[4 + 16] = 0x34;
	file[4 + 17] = 0x12;
	f = bt_qca_identify(file, n);
	CHECK(f.kind == BT_QCA_PATCH && f.mode == BT_QCA_NO_EITHER && f.product == 0x13 && f.rom_build == 0x211 && f.patch_version == 0x1234,
	    "a patch, its mode and its versions: %d %d %#x %#x %#x", f.kind, f.mode, f.product, f.rom_build, f.patch_version);
	file[4 + 10] = 9;
	CHECK(bt_qca_identify(file, n).mode == BT_QCA_ANSWERS_ALL, "a mode there is not: every answer waited for");
	CHECK(bt_qca_identify(file, n + 100).kind == BT_QCA_PATCH, "more bytes than the header says: still the patch");
	CHECK(bt_qca_identify(file, n - 1).kind == BT_QCA_NOT_ONE, "fewer than the header says: not one");
	n = tlv(file, 1, 21);
	CHECK(bt_qca_identify(file, n).kind == BT_QCA_NOT_ONE, "a patch without room for its own header");

	n = tlv(file, 2, 300);
	f = bt_qca_identify(file, n);
	CHECK(f.kind == BT_QCA_NVM && f.mode == BT_QCA_ANSWERS_ALL && f.product == 0, "a configuration");
	n = tlv(file, 2, 1);
	CHECK(bt_qca_identify(file, n).kind == BT_QCA_NVM, "a configuration of one byte");
	n = tlv(file, 2, 0);
	CHECK(bt_qca_identify(file, n).kind == BT_QCA_NOT_ONE, "one of nothing");
	n = tlv(file, 5, 30);
	CHECK(bt_qca_identify(file, n).kind == BT_QCA_NOT_ONE, "a type there is not");

	memset(file, 0, 64);
	memcpy(file, "\x7f" "ELF\x01\x01\x01", 7);
	CHECK(bt_qca_identify(file, 64).kind == BT_QCA_ELF && bt_qca_identify(file, 64).mode == BT_QCA_ANSWERS_ALL, "an ELF patch");
	CHECK(bt_qca_identify(file, 15).kind == BT_QCA_NOT_ONE, "too short to be one");
	CHECK(bt_qca_identify(file, 3).kind == BT_QCA_NOT_ONE && bt_qca_identify(NULL, 64).kind == BT_QCA_NOT_ONE, "nothing at all");
}

/* every byte of a file, in order, in segments of 243 at most, each the TLV request of 0xfc00 */
static void
segments(void)
{
	static const uint32_t sizes[] = { 1, 242, 243, 244, 486, 487, 1000 };

	for (unsigned s = 0; s < sizeof(sizes) / sizeof(sizes[0]); s++) {
		uint32_t size = sizes[s], got = 0, count = bt_qca_segments(size);

		tlv(file, 2, size > 4 ? size - 4 : 1);
		CHECK(count == (size + 242) / 243, "%u bytes: %u segments", size, count);
		for (uint32_t i = 0; i < count; i++) {
			unsigned n = bt_qca_segment(command, sizeof(command), file, size, i);
			unsigned length = command[5];

			CHECK(n == 6 + length && command[0] == 1 && command[1] == 0x00 && command[2] == 0xfc && command[3] == 2 + length &&
			    command[4] == 0x1e, "%u bytes, segment %u: a TLV request of %u bytes", size, i, length);
			CHECK(length == (i + 1 < count ? 243 : size - 243 * i), "%u bytes, segment %u: %u bytes", size, i, length);
			CHECK(memcmp(command + 6, file + got, length) == 0, "%u bytes, segment %u: the file's bytes", size, i);
			got += length;
		}
		CHECK(got == size, "%u bytes: all of them sent", size);
		CHECK(bt_qca_segment(command, sizeof(command), file, size, count) == 0, "%u bytes: no segment after the last", size);
	}
	CHECK(bt_qca_segment(command, 6 + 242, file, 1000, 0) == 0, "no room for the segment: none");
	CHECK(bt_qca_segment(command, 6 + 243, file, 1000, 0) == 249, "room for it to the byte: made");
	CHECK(bt_qca_segments(0) == 0 && bt_qca_segment(command, sizeof(command), file, 0, 0) == 0, "an empty file: no segment");
}

/* which segments are answered, by the patch's download mode: the last one always */
static void
answered(void)
{
	for (uint32_t i = 0; i < 5; i++) {
		bool last = i == 4;

		CHECK(bt_qca_answered(BT_QCA_ANSWERS_ALL, 1000, i), "all: segment %u", i);
		CHECK(bt_qca_answered(BT_QCA_NO_COMPLETE, 1000, i), "only the vendor event: segment %u", i);
		CHECK(bt_qca_answered(BT_QCA_NO_VENDOR_EVENT, 1000, i) == last, "no vendor event: segment %u", i);
		CHECK(bt_qca_answered(BT_QCA_NO_EITHER, 1000, i) == last, "neither: segment %u", i);
	}
	CHECK(bt_qca_answered(BT_QCA_NO_EITHER, 243, 0), "one segment: answered");
}

/* what an answer says: taken, refused, or no answer to a segment */
static void
answers(void)
{
	CHECK(bt_qca_segment_answer((const uint8_t[]){ 4, 0xff, 3, 0x00, 0x1e, 0x00 }, 6) == 1, "the vendor event, status 0");
	CHECK(bt_qca_segment_answer((const uint8_t[]){ 4, 0xff, 3, 0x00, 0x1e, 0x05 }, 6) == -1, "the vendor event, an error");
	CHECK(bt_qca_segment_answer((const uint8_t[]){ 4, 0x0e, 4, 1, 0x00, 0xfc, 0x00 }, 7) == 1, "a Command Complete, status 0");
	CHECK(bt_qca_segment_answer((const uint8_t[]){ 4, 0x0e, 4, 1, 0x00, 0xfc, 0x0c }, 7) == -1, "a Command Complete, an error");
	CHECK(bt_qca_segment_answer((const uint8_t[]){ 4, 0xff, 3, 0x00, 0x19, 0x00 }, 6) == 0, "a vendor event of another request");
	CHECK(bt_qca_segment_answer((const uint8_t[]){ 4, 0xff, 3, 0x01, 0x1e, 0x00 }, 6) == 0, "a vendor event that is no response");
	CHECK(bt_qca_segment_answer((const uint8_t[]){ 4, 0xff, 2, 0x00, 0x1e }, 5) == 0, "one without a status");
	CHECK(bt_qca_segment_answer((const uint8_t[]){ 4, 0xff, 2, 0x00, 0x1e, 0x00 }, 6) == 0, "one whose length leaves its status out");
	CHECK(bt_qca_segment_answer((const uint8_t[]){ 4, 0x0e, 4, 1, 0x03, 0x0c, 0x00 }, 7) == 0, "HCI_Reset's Command Complete");
	CHECK(bt_qca_segment_answer((const uint8_t[]){ 4, 0x0e, 4, 1, 0x00, 0xfc }, 6) == 0, "one cut short");
	CHECK(bt_qca_segment_answer((const uint8_t[]){ 2, 0xff, 3, 0x00, 0x1e, 0x00 }, 6) == 0, "data, not an event");
	/* a Command Complete of 0xfc00 that says which request it answers (status, then the request): the TLV request's is a
	 * segment's; another's (the version's, 0x19) is not, whatever its status */
	CHECK(bt_qca_segment_answer((const uint8_t[]){ 4, 0x0e, 5, 1, 0x00, 0xfc, 0x00, 0x1e }, 8) == 1, "of the TLV request, status 0");
	CHECK(bt_qca_segment_answer((const uint8_t[]){ 4, 0x0e, 5, 1, 0x00, 0xfc, 0x02, 0x1e }, 8) == -1, "of the TLV request, an error");
	CHECK(bt_qca_segment_answer((const uint8_t[]){ 4, 0x0e, 5, 1, 0x00, 0xfc, 0x00, 0x19 }, 8) == 0, "of the version's request");
	CHECK(bt_qca_segment_answer((const uint8_t[]){ 4, 0x0e, 5, 1, 0x00, 0xfc, 0x00 }, 7) == 1, "one that says more than came: status");
}

static void
baud_codes(void)
{
	uint8_t code = 0xff;

	CHECK(bt_qca_baud_code(115200u, &code) && code == BT_QCA_BAUD_115200, "115200 -> 0x00 (%#x)", code);
	CHECK(bt_qca_baud_code(3000000u, &code) && code == BT_QCA_BAUD_3000000, "3M -> 0x0e (%#x)", code);
	CHECK(bt_qca_baud_code(3200000u, &code) && code == BT_QCA_BAUD_3200000, "3.2M -> 0x11 (%#x)", code);
	CHECK(bt_qca_baud_code(4000000u, &code) && code == BT_QCA_BAUD_4000000, "4M -> 0x0f (%#x)", code);
	CHECK(bt_qca_baud_code(8000000u, &code) && code == BT_QCA_BAUD_8000000, "8M -> 0x15 (%#x)", code);
	CHECK(bt_qca_baud_code(3200000u, NULL), "NULL out pointer accepted");
	CHECK(!bt_qca_baud_code(9600u, &code) && !bt_qca_baud_code(0u, &code) && !bt_qca_baud_code(921600u, &code),
	    "unsupported baud rejected");
}

static void
peri_framing(void)
{
	uint8_t params[3] = { BT_QCA_PERI_SUB_ACT, 0x01, 0x01 };
	unsigned n = bt_qca_peri_command(command, sizeof(command), BT_QCA_PERI_OP_CTRL, params, 3);

	CHECK(n == 8 && command[0] == 0x31 && command[1] == 0x00 && command[2] == 0xf1 && command[3] == 0xff &&
	    command[4] == 3 && command[5] == 0x00 && command[6] == 0x01 && command[7] == 0x01, "Peri ActivateSS framing");
	CHECK(bt_qca_peri_command(command, 7, BT_QCA_PERI_OP_CTRL, params, 3) == 0, "short room rejected");
	CHECK(bt_qca_peri_command(command, sizeof(command), BT_QCA_PERI_OP_CTRL, NULL, 1) == 0, "NULL params rejected");
	CHECK(bt_qca_peri_command(command, sizeof(command), BT_QCA_PERI_OP_CTRL, NULL, 0) == 5, "zero-length params allowed");

	/* Peri TLV segments */
	static const uint32_t sizes[] = { 1, 243, 244, 500 };
	for (unsigned s = 0; s < sizeof(sizes) / sizeof(sizes[0]); s++) {
		uint32_t size = sizes[s], got = 0, count = bt_qca_segments(size);

		tlv(file, 1, size > 4 ? size - 4 : 1);
		for (uint32_t i = 0; i < count; i++) {
			unsigned sn = bt_qca_peri_segment(command, sizeof(command), file, size, i);
			unsigned length = command[7];

			CHECK(sn == 8u + length && command[0] == 0x31 && command[1] == 0x00 && command[2] == 0xf0 && command[3] == 0xff &&
			    command[4] == 3u + length && command[5] == 0x06 && command[6] == 0x00, "Peri seg %u header", i);
			CHECK(memcmp(command + 8, file + got, length) == 0, "Peri seg %u payload", i);
			got += length;
		}
		CHECK(got == size && bt_qca_peri_segment(command, sizeof(command), file, size, count) == 0, "Peri segs complete");
	}
	CHECK(bt_qca_peri_segment(command, 8 + 242, file, 500, 0) == 0, "short room for Peri segment");

	/* Peri CC (evt[5]==0x01) and CS (evt[5]==0x00, subop==0), matching WCN7861 evt[4]==0xf0 wire framing */
	uint8_t status = 0xff, b6 = 0, b7 = 0;
	static const uint8_t cc_baud[] = { 0x34, 0x00, 0xff, 7, 0xf0, 0x01, 0x01, 0xf1, 0xff, 0x01, 0x02 };
	static const uint8_t cs_act[] = { 0x34, 0x00, 0xff, 6, 0xf0, 0x00, 0x00, 0x01, 0xf1, 0xff };
	static const uint8_t async_act[] = { 0x34, 0x00, 0xff, 4, 0xf0, 0x02, 0x01, 0x01 };
	static const uint8_t async_patch[] = { 0x34, 0x00, 0xff, 4, 0xf0, 0x03, 0x00, 0x00 };
	static const uint8_t getver_evt[] = {
		0x34, 0x00, 0xff, 21, 0xf0, 0x01, 0x01, 0xf0, 0xff, 0x00, 0x05, 0x00,
		0x21, 0x00, 0x00, 0x00, 0xf2, 0x8a, 0x00, 0x02, 0x00, 0x02, 0x21, 0x40, 0xff,
	};
	struct bt_qca_version v = { 0 };

	CHECK(bt_qca_peri_cc(cc_baud, sizeof(cc_baud), BT_QCA_PERI_OP_CTRL, BT_QCA_PERI_SUB_BAUD, &status) && status == 0x01,
	    "Peri CC baud status 0x01");
	CHECK(!bt_qca_peri_cc(cc_baud, sizeof(cc_baud), BT_QCA_PERI_OP_PATCH, BT_QCA_PERI_SUB_BAUD, &status), "wrong opcode rejected");
	CHECK(!bt_qca_peri_cc(cc_baud, sizeof(cc_baud), BT_QCA_PERI_OP_CTRL, BT_QCA_PERI_SUB_RESET, &status), "wrong subop rejected");
	CHECK(!bt_qca_peri_cc(cc_baud, 10, BT_QCA_PERI_OP_CTRL, BT_QCA_PERI_SUB_BAUD, &status), "truncated CC rejected");
	status = 0xff;
	CHECK(bt_qca_peri_cc(cs_act, sizeof(cs_act), BT_QCA_PERI_OP_CTRL, BT_QCA_PERI_SUB_ACT, &status) && status == 0x00,
	    "Peri CS accepted for subop 0 (ActivateSS)");
	CHECK(!bt_qca_peri_cc(cs_act, sizeof(cs_act), BT_QCA_PERI_OP_CTRL, BT_QCA_PERI_SUB_BAUD, &status),
	    "Peri CS rejected for non-zero subop");
	CHECK(!bt_qca_peri_cc(async_act, sizeof(async_act), BT_QCA_PERI_OP_CTRL, BT_QCA_PERI_SUB_ACT, &status),
	    "async notification not mistaken for CC/CS");

	CHECK(bt_qca_peri_async(async_act, sizeof(async_act), BT_QCA_PERI_EVT_ACT, &b6, &b7) && b6 == 0x01 && b7 == 0x01,
	    "Peri async Activate Complete");
	CHECK(bt_qca_peri_async(async_patch, sizeof(async_patch), BT_QCA_PERI_EVT_PATCH, &b6, &b7) && b6 == 0x00 && b7 == 0x00,
	    "Peri async Patch Notification");
	CHECK(!bt_qca_peri_async(async_act, sizeof(async_act), BT_QCA_PERI_EVT_PATCH, &b6, &b7), "wrong async kind rejected");
	CHECK(!bt_qca_peri_async(async_act, 7, BT_QCA_PERI_EVT_ACT, &b6, &b7), "truncated async rejected");

	CHECK(bt_qca_peri_getver_answer(getver_evt, sizeof(getver_evt), &v) &&
	    v.product == 0x21 && v.patch == 0x8af2 && v.rom == 0x0200 && v.soc_id == 0x40210200,
	    "Peri GETVER decoded: %#x %#x %#x %#x", v.product, v.patch, v.rom, v.soc_id);
	CHECK(!bt_qca_peri_getver_answer(getver_evt, sizeof(getver_evt) - 1, &v), "truncated GETVER rejected");
}

static unsigned
build_nvm(uint8_t *buf, bool wrapped)
{
	static const uint8_t tag2[] = { 0xad, 0x5a, 0x01, 0x00, 0x55, 0x78 };
	static const uint8_t tag17[] = { 0x95, 0xfd, 0x22, 0x00, 0x2e, 0x00 };
	static const uint8_t tag27[] = { 0x01, 0x01, 0x0a, 0x28 };
	static const uint8_t tag161[] = { 0x03, 0xf0, 0x0f, 0x00, 0x09, 0x00 };
	const struct { uint16_t id; const uint8_t *data; uint16_t n; } tags[] = {
		{ 2, tag2, 6 }, { 17, tag17, 6 }, { 27, tag27, 4 }, { 161, tag161, 6 },
	};
	unsigned at = wrapped ? 8 : 4, length = 0;

	memset(buf, 0, 128);
	for (unsigned t = 0; t < 4; t++) {
		uint8_t *p = buf + at + length;

		p[0] = (uint8_t)tags[t].id;
		p[1] = (uint8_t)(tags[t].id >> 8);
		p[2] = (uint8_t)tags[t].n;
		p[3] = (uint8_t)(tags[t].n >> 8);
		memcpy(p + 12, tags[t].data, tags[t].n);
		length += 12u + tags[t].n;
	}
	if (wrapped) {
		uint32_t outer = ((length + 4u) << 8) | 4u;

		buf[0] = (uint8_t)outer;
		buf[1] = (uint8_t)(outer >> 8);
		buf[2] = (uint8_t)(outer >> 16);
		buf[3] = (uint8_t)(outer >> 24);
	}
	uint32_t word = (length << 8) | 2u;

	buf[at - 4] = (uint8_t)word;
	buf[at - 3] = (uint8_t)(word >> 8);
	buf[at - 2] = (uint8_t)(word >> 16);
	buf[at - 1] = (uint8_t)(word >> 24);
	return at + length;
}

static void
nvm_fit(void)
{
	static const uint8_t bd[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };

	for (int wrapped = 0; wrapped < 2; wrapped++) {
		uint8_t nvm[128];
		char said[256];
		unsigned sz = build_nvm(nvm, wrapped != 0), at = wrapped ? 8 : 4;
		int changed = bt_qca_nvm_fit(nvm, sz, BT_QCA_BAUD_3200000, bd, said, sizeof(said));

		CHECK(changed == 4, "wrapped=%d: 4 tags changed (%d: %s)", wrapped, changed, said);
		CHECK(bt_qca_identify(nvm, sz).kind == BT_QCA_NVM, "still valid NVM");
		/* Tag 2: LSB-first */
		CHECK(nvm[at + 12] == 0x66 && nvm[at + 17] == 0x11, "tag 2 BD_ADDR LSB-first");
		/* Tag 17: bit 7 cleared (0x95 -> 0x15), baud set to 0x11 */
		CHECK(nvm[at + 18 + 12] == 0x15 && nvm[at + 18 + 13] == BT_QCA_BAUD_3200000, "tag 17 patched");
		/* Tag 27: both bytes bit 0 cleared */
		CHECK(nvm[at + 36 + 12] == 0x00 && nvm[at + 36 + 13] == 0x00, "tag 27 both bytes cleared");
		/* Tag 161: bit 17 cleared (0x0f -> 0x0d) */
		CHECK(nvm[at + 52 + 12] == 0x03 && nvm[at + 52 + 13] == 0xf0 && nvm[at + 52 + 14] == 0x0d, "tag 161 bit 17 cleared");
		/* Second pass is idempotent */
		CHECK(bt_qca_nvm_fit(nvm, sz, BT_QCA_BAUD_3200000, bd, NULL, 0) == 0, "idempotent");

		/* Malformed trailing tag must fail without mutating earlier valid tags */
		uint8_t bad[128], snap[128];
		unsigned bsz = build_nvm(bad, wrapped != 0);

		bad[at + 52 + 2] = 0x99;        /* overflow length on tag 161 */
		memcpy(snap, bad, bsz);
		CHECK(bt_qca_nvm_fit(bad, bsz, BT_QCA_BAUD_3200000, bd, NULL, 0) == -1, "malformed tag rejected");
		CHECK(memcmp(bad, snap, bsz) == 0, "malformed NVM left completely untouched");
	}
	/* Malformed outer type-4 wrapper lengths must be rejected without mutating inner tags */
	{
		uint8_t bad[128], snap[128];
		unsigned bsz = build_nvm(bad, true);
		uint32_t bad_outers[] = { 0u, 3u, (bsz - 4u) + 1u, (bsz - 4u) - 1u };

		for (unsigned k = 0; k < sizeof(bad_outers) / sizeof(bad_outers[0]); k++) {
			uint32_t outer = (bad_outers[k] << 8) | 4u;

			build_nvm(bad, true);
			bad[0] = (uint8_t)outer;
			bad[1] = (uint8_t)(outer >> 8);
			bad[2] = (uint8_t)(outer >> 16);
			bad[3] = (uint8_t)(outer >> 24);
			memcpy(snap, bad, bsz);
			CHECK(bt_qca_nvm_fit(bad, bsz, BT_QCA_BAUD_3200000, bd, NULL, 0) == -1,
			    "malformed outer type-4 length %u rejected", bad_outers[k]);
			CHECK(memcmp(bad, snap, bsz) == 0, "malformed outer type-4 NVM left untouched");
		}
	}
	CHECK(bt_qca_nvm_fit(NULL, 16, 0, NULL, NULL, 0) == -1, "NULL NVM rejected");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "kinds", kinds }, { "segments", segments }, { "answered", answered }, { "answers", answers },
		{ "baud_codes", baud_codes }, { "peri_framing", peri_framing }, { "nvm_fit", nvm_fit },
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
