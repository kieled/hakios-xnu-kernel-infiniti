/*
 * Host unit tests for components/video/src/vtpv_wire.h:
 *   - guest_check_24a437:        masked matcher + ADRP/LDR address decode on iOS 27 24A437 words
 *   - guest_check_24b119:        masked matcher + ADRP/LDR address decode on verified iOS 27.2 24B119 words (0x18f263b18)
 *   - guest_check_negative_adrp: negative ADRP signed page displacement (UBSan-clean shift)
 *   - guest_check_rejects:       negative non-matching instruction sequences and NULL input
 *   - wire_framing_roundtrip:    vtpv header/param/atom writer + reader roundtrip and truncated/corrupt rejection
 *   - writer_and_segments_bounds: overflow guards in vtpv_w_bytes, vtpv_w_para, and vtpv_segments_total
 *   - yuv_plane_bounds:          8-bit NV12 and 10-bit P010 plane dimensions, strides, and linesize validation
 *   - avcc_many_nals:            AVCC conversion with 32+ small Annex-B NALs (regression for >16-NAL heap overrun)
 *   - tiny_plist_bounds:         256B SPS + 256B PPS avcC record in tiny_plist + oversized/short-buffer rejection
 */
#include <assert.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../components/video/src/vtpv_wire.h"

static void
test_guest_check_24a437(void)
{
	/* Exact 8 words from ios-hyper (iOS 27 24A437 VTParavirtualizationIsRunningInGuest). */
	static const uint32_t words[8] = {
		0xb02c0788u, 0xf943d108u, 0xb100051fu, 0x540000c1u,
		0xb02c0788u, 0xb9477508u, 0x7100011fu, 0x1a9f17e0u,
	};
	uintptr_t once = 0, answer = 0;

	assert(vtpv_match_guest_check(words));
	assert(vtpv_decode_guest_check(0x18f000000ULL, words, &once, &answer));
	/* 0xb02c0788: immhi = (0xb02c0788 >> 5) & 0x7ffff = 0x1603c, immlo = 1 => imm = 0x580f1 pages */
	assert(once == 0x18f000000ULL + (0x580f1ULL << 12) + 0x7a0ULL);
	assert(answer == 0x18f000000ULL + (0x580f1ULL << 12) + 0x774ULL);
	printf("PASS guest_check_24a437\n");
}

static void
test_guest_check_24b119(void)
{
	/* Verified 8 words from iOS 27.2 24B119 dyld shared cache at 0x18f263b18 (SPEC_m6_video.md 3.1.B). */
	static const uint32_t words[8] = {
		0xf02f7568u, 0xf945e908u, 0xb100051fu, 0x540000c1u,
		0xf02f7568u, 0xb94ba508u, 0x7100011fu, 0x1a9f17e0u,
	};
	uintptr_t once = 0, answer = 0;

	assert(vtpv_match_guest_check(words));
	assert(vtpv_decode_guest_check(0x18f263b18ULL, words, &once, &answer));
	assert(once == 0x1ee112bd0ULL);
	assert(answer == 0x1ee112ba4ULL);
	printf("PASS guest_check_24b119\n");
}

static void
test_guest_check_negative_adrp(void)
{
	/* ADRP x8, #-1 page: op=1, immlo=3 (bits 30:29), immhi=0x7ffff (bits 23:5), Rd=8 -> 0xf0ffffe8 */
	static const uint32_t words[8] = {
		0xf0ffffe8u, 0xf9400508u, 0xb100051fu, 0x540000c1u,
		0xf0ffffe8u, 0xb9400908u, 0x7100011fu, 0x1a9f17e0u,
	};
	uintptr_t once = 0, answer = 0;

	assert(vtpv_match_guest_check(words));
	assert(vtpv_decode_guest_check(0x200010500ULL, words, &once, &answer));
	assert(once == 0x20000f008ULL);
	assert(answer == 0x20000f008ULL);
	printf("PASS guest_check_negative_adrp\n");
}

static void
test_guest_check_rejects(void)
{
	static const uint32_t base[8] = {
		0xf02f7568u, 0xf945e908u, 0xb100051fu, 0x540000c1u,
		0xf02f7568u, 0xb94ba508u, 0x7100011fu, 0x1a9f17e0u,
	};
	uint32_t bad[8];
	uintptr_t once = 0xdeadbeefULL, answer = 0xdeadbeefULL;

	assert(!vtpv_match_guest_check(NULL));
	assert(!vtpv_decode_guest_check(0x18f263b18ULL, NULL, &once, &answer));

	/* Wrong destination register on [0] (adrp x9, ...) */
	memcpy(bad, base, sizeof(bad));
	bad[0] = (bad[0] & ~0x1fu) | 9u;
	assert(!vtpv_match_guest_check(bad));

	/* Wrong opcode on [0] (adr x8, ... instead of adrp) */
	memcpy(bad, base, sizeof(bad));
	bad[0] &= ~0x80000000u;
	assert(!vtpv_match_guest_check(bad));

	/* Wrong base register on [1] (ldr x8, [x9, #imm]) */
	memcpy(bad, base, sizeof(bad));
	bad[1] = (bad[1] & ~(0x1fu << 5)) | (9u << 5);
	assert(!vtpv_match_guest_check(bad));

	/* Wrong width on [1] (ldr w8, [x8, #imm]) */
	memcpy(bad, base, sizeof(bad));
	bad[1] = 0xb945e908u;
	assert(!vtpv_match_guest_check(bad));

	/* Mutated [2] (cmn x8, #2) */
	memcpy(bad, base, sizeof(bad));
	bad[2] = 0xb100091fu;
	assert(!vtpv_match_guest_check(bad));

	/* Mutated [3] (b.eq #24) */
	memcpy(bad, base, sizeof(bad));
	bad[3] = 0x540000c0u;
	assert(!vtpv_match_guest_check(bad));

	/* Wrong register on [4] (adrp x0, ...) */
	memcpy(bad, base, sizeof(bad));
	bad[4] &= ~0x1fu;
	assert(!vtpv_match_guest_check(bad));

	/* Wrong width on [5] (ldr x8, [x8, #imm] instead of w8) */
	memcpy(bad, base, sizeof(bad));
	bad[5] = 0xf94ba508u;
	assert(!vtpv_match_guest_check(bad));

	/* Mutated [6] (cmp w8, #1) */
	memcpy(bad, base, sizeof(bad));
	bad[6] = 0x7100051fu;
	assert(!vtpv_match_guest_check(bad));

	/* Mutated [7] (cset w0, ne) */
	memcpy(bad, base, sizeof(bad));
	bad[7] = 0x1a9f07e0u;
	assert(!vtpv_match_guest_check(bad));

	/* NOP sled / all zeros / all ones */
	uint32_t nops[8] = {
		0xd503201fu, 0xd503201fu, 0xd503201fu, 0xd503201fu,
		0xd503201fu, 0xd503201fu, 0xd503201fu, 0xd503201fu,
	};
	uint32_t zeros[8] = { 0 };
	uint32_t ones[8] = { ~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u };
	assert(!vtpv_match_guest_check(nops));
	assert(!vtpv_match_guest_check(zeros));
	assert(!vtpv_match_guest_check(ones));
	assert(once == 0xdeadbeefULL && answer == 0xdeadbeefULL);
	printf("PASS guest_check_rejects\n");
}

static void
test_wire_framing_roundtrip(void)
{
	uint8_t uuid[16] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
	uint8_t pb_uuid[16] = { 0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
		                0xa8, 0xa9, 0xaa, 0xab, 0xac, 0xad, 0xae, 0xaf };
	struct vtpv_writer w = { 0 };

	vtpv_w_header(&w, VTPV_CC('D', 'e', 'm', 't'), VTPV_FLAG_HOST_REQUEST, uuid, 0x1122334455667788ULL);
	vtpv_w_s64(&w, VTPV_CC(',', 'f', 'r', 'm'), -42LL);
	vtpv_w_s32(&w, VTPV_CC(',', 'e', 'r', 'r'), -12911);
	vtpv_w_u32(&w, VTPV_CC(',', 'i', 'n', 'f'), 3u);
	vtpv_w_uuid(&w, VTPV_CC(',', 'u', 'u', 'i'), pb_uuid);
	assert(!w.failed && w.bytes != NULL && w.length > VTPV_HEADER_BYTES);

	struct vtpv_header h;
	assert(vtpv_read_header(w.bytes, w.length, &h));
	assert(h.type == VTPV_CC('D', 'e', 'm', 't'));
	assert(h.flags == VTPV_FLAG_HOST_REQUEST);
	assert(memcmp(h.uuid, uuid, 16) == 0);
	assert(h.request == 0x1122334455667788ULL);

	int64_t frm = 0;
	int32_t err = 0, inf = 0;
	uint32_t ptype = 0, psize = 0;
	const uint8_t *pval = NULL;

	assert(vtpv_param_s64(w.bytes, w.length, VTPV_CC(',', 'f', 'r', 'm'), &frm) && frm == -42LL);
	assert(vtpv_param_s32(w.bytes, w.length, VTPV_CC(',', 'e', 'r', 'r'), &err) && err == -12911);
	assert(vtpv_param_s32(w.bytes, w.length, VTPV_CC(',', 'i', 'n', 'f'), &inf) && inf == 3);
	assert(vtpv_param(w.bytes, w.length, VTPV_CC(',', 'u', 'u', 'i'), &ptype, &pval, &psize));
	assert(ptype == VTPV_CC('=', 'u', 'u', 'i') && psize == 16 && memcmp(pval, pb_uuid, 16) == 0);
	assert(!vtpv_param_s32(w.bytes, w.length, VTPV_CC(',', 'n', 'o', 'p'), &err));

	/* Truncated / corrupt header & atom checks */
	assert(!vtpv_read_header(NULL, VTPV_HEADER_BYTES, &h));
	assert(!vtpv_read_header(w.bytes, VTPV_HEADER_BYTES - 1, &h));
	w.bytes[4] = 'X';
	assert(!vtpv_read_header(w.bytes, w.length, &h));

	/* Corrupt atom length (< 8 and > remaining) */
	uint8_t bad_small[8] = { 0, 0, 0, 4, 'p', 'a', 'r', 'a' };
	uint8_t bad_large[8] = { 0x7f, 0xff, 0xff, 0xff, 'p', 'a', 'r', 'a' };
	struct vtpv_atom a;
	assert(!vtpv_find_atom(bad_small, sizeof(bad_small), VTPV_CC('p', 'a', 'r', 'a'), &a));
	assert(!vtpv_find_atom(bad_large, sizeof(bad_large), VTPV_CC('p', 'a', 'r', 'a'), &a));
	assert(!vtpv_find_atom(NULL, 16, VTPV_CC('p', 'a', 'r', 'a'), &a));

	free(w.bytes);
	printf("PASS wire_framing_roundtrip\n");
}

static void
test_writer_and_segments_bounds(void)
{
	/* Zero-length NULL write is safe no-op */
	struct vtpv_writer w = { 0 };
	vtpv_w_bytes(&w, NULL, 0);
	assert(!w.failed && w.length == 0);

	/* Non-zero NULL write fails cleanly */
	vtpv_w_bytes(&w, NULL, 4);
	assert(w.failed);

	/* Overflow guard on vtpv_w_bytes & vtpv_w_para */
	struct vtpv_writer w2 = { 0 };
	uint8_t dummy[8] = { 0 };
	vtpv_w_bytes(&w2, dummy, 8);
	assert(!w2.failed);
	vtpv_w_bytes(&w2, dummy, UINT32_MAX);
	assert(w2.failed);
	free(w2.bytes);

	struct vtpv_writer w3 = { 0 };
	vtpv_w_para(&w3, VTPV_CC(',', 'k', 'e', 'y'), VTPV_CC('=', 's', '3', '2'), dummy, VTPV_MAX_MSG_BYTES);
	assert(w3.failed);
	free(w3.bytes);

	/* vtpv_segments_total checks */
	uint8_t buf[64] = { 0 };
	size_t total = 0;
	struct vtpv_segment good[2] = { { buf, 32 }, { buf + 32, 32 } };
	assert(vtpv_segments_total(good, 2, &total) && total == 64);

	/* Below header size */
	struct vtpv_segment too_small[1] = { { buf, VTPV_HEADER_BYTES - 1 } };
	assert(!vtpv_segments_total(too_small, 1, &total));

	/* SIZE_MAX wraparound attack */
	struct vtpv_segment wrap[2] = { { buf, 32 }, { buf, SIZE_MAX - 15 } };
	assert(!vtpv_segments_total(wrap, 2, &total));

	/* Exceeds 64 MiB cap */
	struct vtpv_segment huge[2] = { { buf, (32u << 20) }, { buf, (32u << 20) + 1 } };
	assert(!vtpv_segments_total(huge, 2, &total));

	/* NULL pointers */
	struct vtpv_segment null_seg[1] = { { NULL, 64 } };
	assert(!vtpv_segments_total(null_seg, 1, &total));
	assert(!vtpv_segments_total(NULL, 1, &total));
	assert(!vtpv_segments_total(good, 0, &total));
	printf("PASS writer_and_segments_bounds\n");
}

static void
test_yuv_plane_bounds(void)
{
	int w = 0, h = 0, cw = 0, ch = 0;

	/* Valid 1080p 8-bit NV12 */
	assert(vtpv_check_yuv_plane_bounds(1920, 1080, 8, 1920, 960, 960,
	    1920, 1080, 1920, 960, 540, 1920, &w, &h, &cw, &ch));
	assert(w == 1920 && h == 1080 && cw == 960 && ch == 540);

	/* Valid odd dimensions (361x641) with clamping to smaller surface */
	assert(vtpv_check_yuv_plane_bounds(361, 641, 8, 384, 192, 192,
	    360, 640, 384, 180, 320, 384, &w, &h, &cw, &ch));
	assert(w == 360 && h == 640 && cw == 180 && ch == 320);

	/* Valid 4K 10-bit P010 */
	assert(vtpv_check_yuv_plane_bounds(3840, 2160, 10, 7680, 3840, 3840,
	    3840, 2160, 7680, 1920, 1080, 7680, &w, &h, &cw, &ch));
	assert(w == 3840 && h == 2160 && cw == 1920 && ch == 1080);

	/* Valid negative linesize (flipped AVFrame) */
	assert(vtpv_check_yuv_plane_bounds(640, 480, 8, -640, -320, -320,
	    640, 480, 640, 320, 240, 640, &w, &h, &cw, &ch));

	/* Reject: invalid depth */
	assert(!vtpv_check_yuv_plane_bounds(640, 480, 12, 1280, 640, 640,
	    640, 480, 1280, 320, 240, 1280, &w, &h, &cw, &ch));

	/* Reject: zero/negative/oversized dimensions */
	assert(!vtpv_check_yuv_plane_bounds(0, 480, 8, 640, 320, 320,
	    640, 480, 640, 320, 240, 640, &w, &h, &cw, &ch));
	assert(!vtpv_check_yuv_plane_bounds(-16, 480, 8, 640, 320, 320,
	    640, 480, 640, 320, 240, 640, &w, &h, &cw, &ch));
	assert(!vtpv_check_yuv_plane_bounds(16384, 480, 8, 16384, 8192, 8192,
	    16384, 480, 16384, 8192, 240, 16384, &w, &h, &cw, &ch));

	/* Reject: dst Y stride too small for 10-bit */
	assert(!vtpv_check_yuv_plane_bounds(640, 480, 10, 1280, 640, 640,
	    640, 480, 640, 320, 240, 1280, &w, &h, &cw, &ch));

	/* Reject: dst UV stride too small */
	assert(!vtpv_check_yuv_plane_bounds(640, 480, 8, 640, 320, 320,
	    640, 480, 640, 320, 240, 639, &w, &h, &cw, &ch));

	/* Reject: dst UV plane height too small */
	assert(!vtpv_check_yuv_plane_bounds(640, 480, 8, 640, 320, 320,
	    640, 480, 640, 320, 239, 640, &w, &h, &cw, &ch));

	/* Reject: src linesize too small */
	assert(!vtpv_check_yuv_plane_bounds(640, 480, 8, 639, 320, 320,
	    640, 480, 640, 320, 240, 640, &w, &h, &cw, &ch));

	/* UBSan-safe INT_MIN linesize (magnitude 2^31 >= 640) */
	assert(vtpv_check_yuv_plane_bounds(640, 480, 8, INT_MIN, 320, 320,
	    640, 480, 640, 320, 240, 640, &w, &h, &cw, &ch));

	printf("PASS yuv_plane_bounds\n");
}

static void
test_avcc_many_nals(void)
{
	/*
	 * Regression test for M6 audit #1: 32 small 3-byte-startcode NALs (plus SPS, PPS, SEI, AUD).
	 * Each 3-byte startcode NAL grows by +1 byte in AVCC (4-byte length prefix vs 3-byte startcode),
	 * and we also test 96 small NALs (>64 growth over raw total) under ASan + UBSan with exact allocation.
	 */
	enum { N_SLICES = 96, TOTAL_NALS = N_SLICES + 4 };
	uint8_t bs[4096];
	int lens[TOTAL_NALS];
	size_t off = 0;
	int idx = 0;

	/* SPS (type 7, 8 bytes payload) */
	uint8_t sps_nal[] = { 0x00, 0x00, 0x00, 0x01, 0x67, 0x42, 0xe0, 0x1e, 0xaa, 0xbb, 0xcc, 0xdd };
	memcpy(bs + off, sps_nal, sizeof(sps_nal));
	lens[idx++] = (int)sizeof(sps_nal);
	off += sizeof(sps_nal);

	/* PPS (type 8, 5 bytes payload) */
	uint8_t pps_nal[] = { 0x00, 0x00, 0x01, 0x68, 0xce, 0x3c, 0x80, 0x11 };
	memcpy(bs + off, pps_nal, sizeof(pps_nal));
	lens[idx++] = (int)sizeof(pps_nal);
	off += sizeof(pps_nal);

	/* AUD (type 9) + SEI (type 6) — must be stripped, not emitted */
	uint8_t aud_nal[] = { 0x00, 0x00, 0x01, 0x09, 0xf0 };
	memcpy(bs + off, aud_nal, sizeof(aud_nal));
	lens[idx++] = (int)sizeof(aud_nal);
	off += sizeof(aud_nal);

	uint8_t sei_nal[] = { 0x00, 0x00, 0x01, 0x06, 0x05, 0x01, 0x80 };
	memcpy(bs + off, sei_nal, sizeof(sei_nal));
	lens[idx++] = (int)sizeof(sei_nal);
	off += sizeof(sei_nal);

	/* 96 tiny IDR/non-IDR slices using 3-byte start code: 4 bytes Annex-B -> 5 bytes AVCC (+96B net growth) */
	for (int i = 0; i < N_SLICES; i++) {
		bs[off + 0] = 0x00;
		bs[off + 1] = 0x00;
		bs[off + 2] = 0x01;
		bs[off + 3] = (i == 0) ? 0x65u : 0x41u; /* IDR on slice 0, non-IDR on slices 1..95 */
		bs[off + 4] = (uint8_t)i;
		lens[idx++] = 5;
		off += 5;
	}
	assert(idx == TOTAL_NALS);

	struct vtpv_annexb_layer layer = { bs, lens, TOTAL_NALS };
	uint32_t needed = 0;
	assert(vtpv_avcc_measure_layers(&layer, 1, VTPV_MAX_FRAME_BYTES, &needed));
	/* Each emitted slice has 2-byte payload + 4-byte length prefix = 6 bytes */
	assert(needed == (uint32_t)(N_SLICES * 6));

	/* Exact-sized heap allocation: ASan immediately catches any 1-byte overrun */
	uint8_t *avcc = (uint8_t *)malloc(needed);
	assert(avcc != NULL);
	uint8_t sps_out[256] = { 0 }, pps_out[256] = { 0 };
	uint32_t sps_sz = 0, pps_sz = 0, out_sz = 0;
	bool picture = false, key = false, ps_changed = false;

	assert(vtpv_avcc_pack_layers(&layer, 1, avcc, needed, &out_sz, &picture, &key,
	    sps_out, &sps_sz, pps_out, &pps_sz, &ps_changed));
	assert(out_sz == needed);
	assert(picture && key && ps_changed);
	assert(sps_sz == 8 && memcmp(sps_out, sps_nal + 4, 8) == 0);
	assert(pps_sz == 5 && memcmp(pps_out, pps_nal + 3, 5) == 0);

	/* Verify every single AVCC NAL length prefix and payload byte */
	for (int i = 0; i < N_SLICES; i++) {
		const uint8_t *entry = avcc + (size_t)i * 6u;
		assert(vtpv_be32(entry) == 2u);
		assert(entry[4] == ((i == 0) ? 0x65u : 0x41u));
		assert(entry[5] == (uint8_t)i);
	}

	/* Capacity 1 byte short MUST fail cleanly without writing out of bounds */
	uint8_t *short_buf = (uint8_t *)malloc(needed - 1u);
	assert(short_buf != NULL);
	assert(!vtpv_avcc_pack_layers(&layer, 1, short_buf, needed - 1u, &out_sz, &picture, &key,
	    sps_out, &sps_sz, pps_out, &pps_sz, &ps_changed));
	free(short_buf);

	/* Max-bytes cap enforcement & negative NAL length rejection */
	assert(!vtpv_avcc_measure_layers(&layer, 1, needed - 1u, &needed));
	int bad_lens[1] = { -4 };
	struct vtpv_annexb_layer bad_layer = { bs, bad_lens, 1 };
	assert(!vtpv_avcc_measure_layers(&bad_layer, 1, VTPV_MAX_FRAME_BYTES, &needed));

	free(avcc);
	printf("PASS avcc_many_nals\n");
}

static void
test_tiny_plist_bounds(void)
{
	/*
	 * Regression test for M6 audit #2: max-size 256-byte SPS + 256-byte PPS -> 523-byte avcC record.
	 * Previously tiny_plist's 512B stack buffer overflowed when capacity - at underflowed!
	 */
	uint8_t sps[256], pps[256], record[1024];
	for (size_t i = 0; i < sizeof(sps); i++) {
		sps[i] = (uint8_t)(0x67u ^ (uint8_t)i);
		pps[i] = (uint8_t)(0x68u ^ (uint8_t)(i * 3u));
	}
	sps[0] = 0x67; sps[1] = 0x64; sps[2] = 0x00; sps[3] = 0x28;
	pps[0] = 0x68;

	uint32_t rec_len = vtpv_avc_record(sps, sizeof(sps), pps, sizeof(pps), record, sizeof(record));
	assert(rec_len == 523u);
	assert(record[0] == 1u && record[1] == 0x64u && record[2] == 0x00u && record[3] == 0x28u);

	/* 2048-byte buffer succeeds cleanly and produces valid bplist00 framing (8 + 4 + 523 + 1 + 32 = 568B) */
	uint8_t plist[VTPV_TINY_PLIST_BUF_SIZE];
	uint32_t plen = vtpv_tiny_plist(plist, sizeof(plist), 'd', record, rec_len);
	assert(plen == 568u);
	assert(memcmp(plist, "bplist00", 8) == 0);
	assert(plist[8] == 0x4fu && plist[9] == 0x11u && plist[10] == 0x02u && plist[11] == 0x0bu);
	assert(memcmp(plist + 12, record, rec_len) == 0);
	assert(plist[12 + rec_len] == 8u);
	assert(vtpv_be64(plist + plen - 8) == 12u + rec_len);

	/* Exact-fit heap buffer (568B) succeeds under ASan; 1-byte-short (567B) and old 512B fail cleanly */
	uint8_t *exact = (uint8_t *)malloc(568u);
	assert(exact != NULL);
	assert(vtpv_tiny_plist(exact, 568u, 'd', record, rec_len) == 568u);
	free(exact);

	uint8_t *short567 = (uint8_t *)malloc(567u);
	assert(short567 != NULL);
	assert(vtpv_tiny_plist(short567, 567u, 'd', record, rec_len) == 0u);
	free(short567);

	uint8_t *old512 = (uint8_t *)malloc(512u);
	assert(old512 != NULL);
	assert(vtpv_tiny_plist(old512, 512u, 'd', record, rec_len) == 0u);
	free(old512);

	/* Oversized payload (> buffer and > 65535) and tiny capacities fail cleanly without underflow */
	assert(vtpv_tiny_plist(plist, sizeof(plist), 'd', plist, sizeof(plist)) == 0u);
	assert(vtpv_tiny_plist(plist, sizeof(plist), 'd', plist, 70000u) == 0u);
	assert(vtpv_tiny_plist(plist, sizeof(plist), 'd', plist, UINT32_MAX) == 0u);
	assert(vtpv_tiny_plist(plist, 0u, 'b', NULL, 1u) == 0u);
	assert(vtpv_tiny_plist(plist, 41u, 'b', NULL, 1u) == 0u);
	assert(vtpv_tiny_plist(plist, 42u, 'b', NULL, 1u) == 42u);
	assert(vtpv_tiny_plist(plist, sizeof(plist), 's', "avcC", 4u) == 8u + 1u + 4u + 1u + 32u);
	assert(vtpv_tiny_plist(NULL, 64u, 'b', NULL, 0u) == 0u);

	/* Oversized SPS/PPS rejected cleanly by vtpv_avc_record */
	assert(vtpv_avc_record(sps, 257u, pps, 16u, record, sizeof(record)) == 0u);
	assert(vtpv_avc_record(sps, 16u, pps, 257u, record, sizeof(record)) == 0u);
	assert(vtpv_avc_record(sps, 256u, pps, 256u, record, 522u) == 0u);

	printf("PASS tiny_plist_bounds\n");
}

int
main(int argc, char **argv)
{
	if (argc == 1) {
		printf("guest_check_24a437\n"
		       "guest_check_24b119\n"
		       "guest_check_negative_adrp\n"
		       "guest_check_rejects\n"
		       "wire_framing_roundtrip\n"
		       "writer_and_segments_bounds\n"
		       "yuv_plane_bounds\n"
		       "avcc_many_nals\n"
		       "tiny_plist_bounds\n");
		return 0;
	}
	if (strcmp(argv[1], "guest_check_24a437") == 0) {
		test_guest_check_24a437();
	} else if (strcmp(argv[1], "guest_check_24b119") == 0) {
		test_guest_check_24b119();
	} else if (strcmp(argv[1], "guest_check_negative_adrp") == 0) {
		test_guest_check_negative_adrp();
	} else if (strcmp(argv[1], "guest_check_rejects") == 0) {
		test_guest_check_rejects();
	} else if (strcmp(argv[1], "wire_framing_roundtrip") == 0) {
		test_wire_framing_roundtrip();
	} else if (strcmp(argv[1], "writer_and_segments_bounds") == 0) {
		test_writer_and_segments_bounds();
	} else if (strcmp(argv[1], "yuv_plane_bounds") == 0) {
		test_yuv_plane_bounds();
	} else if (strcmp(argv[1], "avcc_many_nals") == 0) {
		test_avcc_many_nals();
	} else if (strcmp(argv[1], "tiny_plist_bounds") == 0) {
		test_tiny_plist_bounds();
	} else {
		fprintf(stderr, "unknown scenario: %s\n", argv[1]);
		return 2;
	}
	return 0;
}
