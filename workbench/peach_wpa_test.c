/*
 * Host unit tests for drivers/board/peach_wpa.{c,h} (pure-C WPA2-PSK 4-way
 * handshake and Group Key rekey for WCN7861 Peach).
 *
 * Includes ../drivers/board/peach_wpa.c directly so a single host clang
 * invocation builds the test binary with zero external crypto dependencies:
 *
 *   clang -std=gnu11 -Wall -Wextra -Werror -fsanitize=address,undefined \
 *         workbench/peach_wpa_test.c -o /tmp/peach_wpa_test
 *
 * Usage (matches workbench/run.sh scenarios convention):
 *   peach_wpa_test             list scenario names
 *   peach_wpa_test SCENARIO    run one scenario
 *   peach_wpa_test all         run all scenarios
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../drivers/board/peach_wpa.c"

static int g_checks;
static int g_failures;

#define CHECK(cond, ...) do { \
	g_checks++; \
	if (!(cond)) { \
		g_failures++; \
		printf("FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
		printf(__VA_ARGS__); \
		printf("\n"); \
	} \
} while (0)

/* ---- test-only Authenticator (AP) crypto helpers: AES-128 encrypt & RFC 3394 wrap ----------------- */

static void
ap_aes_encrypt_block(const uint8_t rk[176], uint8_t s[16])
{
	for (unsigned i = 0; i < 16u; i++) {
		s[i] ^= rk[i];
	}
	for (unsigned round = 1u; round <= 10u; round++) {
		uint8_t t[16];

		/* SubBytes + ShiftRows */
		for (unsigned c = 0; c < 4u; c++) {
			for (unsigned r = 0; r < 4u; r++) {
				t[4u * c + r] = peach_aes_sbox[s[4u * ((c + r) % 4u) + r]];
			}
		}
		if (round == 10u) {
			for (unsigned i = 0; i < 16u; i++) {
				s[i] = t[i] ^ rk[160u + i];
			}
			break;
		}
		/* MixColumns + AddRoundKey */
		for (unsigned c = 0; c < 4u; c++) {
			const uint8_t *a = t + 4u * c;

			s[4u * c + 0u] = peach_gf_mul(a[0], 2u) ^ peach_gf_mul(a[1], 3u) ^ a[2] ^ a[3];
			s[4u * c + 1u] = a[0] ^ peach_gf_mul(a[1], 2u) ^ peach_gf_mul(a[2], 3u) ^ a[3];
			s[4u * c + 2u] = a[0] ^ a[1] ^ peach_gf_mul(a[2], 2u) ^ peach_gf_mul(a[3], 3u);
			s[4u * c + 3u] = peach_gf_mul(a[0], 3u) ^ a[1] ^ a[2] ^ peach_gf_mul(a[3], 2u);
		}
		for (unsigned i = 0; i < 16u; i++) {
			s[i] ^= rk[16u * round + i];
		}
	}
}

/* RFC 3394 Section 2.2.1 AES-128 Key Wrap: plain_len must be >= 16 and multiple of 8 */
static void
ap_aes_wrap(const uint8_t kek[16], const uint8_t *plain, size_t plain_len, uint8_t *wrapped)
{
	size_t n = plain_len / 8u;
	uint8_t rk[176];
	uint8_t a[8];
	uint8_t block[16];

	peach_aes_expand_key(kek, rk);
	memset(a, 0xa6, 8u);
	memcpy(wrapped + 8u, plain, plain_len);
	for (unsigned j = 0; j <= 5u; j++) {
		for (size_t i = 1u; i <= n; i++) {
			uint64_t t = (uint64_t)n * (uint64_t)j + (uint64_t)i;

			memcpy(block, a, 8u);
			memcpy(block + 8u, wrapped + 8u * i, 8u);
			ap_aes_encrypt_block(rk, block);
			memcpy(a, block, 8u);
			for (unsigned k = 0; k < 8u; k++) {
				a[7u - k] ^= (uint8_t)(t >> (8u * k));
			}
			memcpy(wrapped + 8u * i, block + 8u, 8u);
		}
	}
	memcpy(wrapped, a, 8u);
}

static void
put_be64(uint8_t out[8], uint64_t v)
{
	for (unsigned i = 0; i < 8u; i++) {
		out[7u - i] = (uint8_t)(v >> (8u * i));
	}
}

static void
put_le64(uint8_t out[8], uint64_t v)
{
	for (unsigned i = 0; i < 8u; i++) {
		out[i] = (uint8_t)(v >> (8u * i));
	}
}

static size_t
hex_to_bytes(const char *hex, uint8_t *out, size_t cap)
{
	size_t n = strlen(hex) / 2u;

	if (n > cap) {
		fprintf(stderr, "hex_to_bytes overflow\n");
		exit(2);
	}
	for (size_t i = 0; i < n; i++) {
		char hi = hex[2u * i];
		char lo = hex[2u * i + 1u];
		unsigned hv = (unsigned)(hi >= 'a' ? hi - 'a' + 10 : hi >= 'A' ? hi - 'A' + 10 : hi - '0');
		unsigned lv = (unsigned)(lo >= 'a' ? lo - 'a' + 10 : lo >= 'A' ? lo - 'A' + 10 : lo - '0');

		out[i] = (uint8_t)((hv << 4) | lv);
	}
	return (n);
}

static bool
all_zero(const uint8_t *p, size_t len)
{
	unsigned acc = 0u;

	for (size_t i = 0; i < len; i++) {
		acc |= p[i];
	}
	return (acc == 0u);
}

/* ---- Simulated Authenticator (AP) ----------------------------------------------------------------- */

struct sim_ap {
	uint8_t pmk[32];
	uint8_t aa[6];
	uint8_t spa[6];
	uint8_t anonce[32];
	uint8_t snonce[32];
	uint8_t ptk[48]; /* KCK[0..15] | KEK[16..31] | TK[32..47] */
	uint8_t rsn_ie[64];
	size_t  rsn_len;
	uint64_t replay;
};

static void
ap_derive_ptk(struct sim_ap *ap)
{
	uint8_t data[76];
	bool spa_first = memcmp(ap->spa, ap->aa, 6u) < 0;
	bool snonce_first = memcmp(ap->snonce, ap->anonce, 32u) < 0;

	memcpy(data,      spa_first ? ap->spa : ap->aa, 6u);
	memcpy(data + 6,  spa_first ? ap->aa : ap->spa, 6u);
	memcpy(data + 12, snonce_first ? ap->snonce : ap->anonce, 32u);
	memcpy(data + 44, snonce_first ? ap->anonce : ap->snonce, 32u);
	peach_wpa_prf(ap->pmk, 32u, "Pairwise key expansion", data, sizeof(data), ap->ptk, 48u);
}

static size_t
ap_build_m1(struct sim_ap *ap, uint8_t *out, uint64_t replay_cnt)
{
	size_t total = PEACH_AT_DATA;

	memset(out, 0, total);
	out[0] = 2u; /* EAPOL v2 */
	out[1] = 3u; /* EAPOL-Key */
	out[2] = (uint8_t)((total - 4u) >> 8);
	out[3] = (uint8_t)(total - 4u);
	out[PEACH_AT_KIND] = 2u;
	out[PEACH_AT_INFO] = 0x00u;
	out[PEACH_AT_INFO + 1u] = 0x8au; /* ver=2 | pairwise | ack */
	out[7] = 0x00u;
	out[8] = 0x10u; /* key len = 16 (CCMP) */
	put_be64(out + PEACH_AT_REPLAY, replay_cnt);
	memcpy(out + PEACH_AT_NONCE, ap->anonce, 32u);
	ap->replay = replay_cnt;
	return (total);
}

static bool
ap_verify_m2(struct sim_ap *ap, const uint8_t *m2, size_t m2_len,
             const uint8_t *expect_rsn, size_t expect_rsn_len)
{
	uint8_t expect_replay[8];
	uint8_t mic[16];
	size_t kd_len;

	if (m2_len < PEACH_AT_DATA || m2[1] != 3u || m2[PEACH_AT_KIND] != 2u) {
		return (false);
	}
	if (m2[PEACH_AT_INFO] != 0x01u || m2[PEACH_AT_INFO + 1u] != 0x0au) {
		return (false);
	}
	put_be64(expect_replay, ap->replay);
	if (memcmp(m2 + PEACH_AT_REPLAY, expect_replay, 8u) != 0) {
		return (false);
	}
	kd_len = ((size_t)m2[PEACH_AT_DATA_LEN] << 8) | m2[PEACH_AT_DATA_LEN + 1u];
	if (PEACH_AT_DATA + kd_len != m2_len || kd_len != expect_rsn_len) {
		return (false);
	}
	if (memcmp(m2 + PEACH_AT_DATA, expect_rsn, expect_rsn_len) != 0) {
		return (false);
	}
	memcpy(ap->snonce, m2 + PEACH_AT_NONCE, 32u);
	ap_derive_ptk(ap);
	peach_wpa_mic(ap->ptk, m2, m2_len, mic);
	return (memcmp(mic, m2 + PEACH_AT_MIC, 16u) == 0);
}

static size_t
ap_build_m3_ex(struct sim_ap *ap, uint8_t *out, uint64_t replay_cnt,
               const uint8_t *rsn_override, size_t rsn_override_len,
               uint8_t gtk_idx, const uint8_t *gtk_wire, size_t gtk_wire_len,
               uint64_t rsc, bool include_gtk)
{
	uint8_t plain[256];
	size_t plen = 0u;
	const uint8_t *rsn = rsn_override ? rsn_override : ap->rsn_ie;
	size_t rlen = rsn_override ? rsn_override_len : ap->rsn_len;
	size_t wrapped_len;
	size_t total;

	memset(plain, 0, sizeof(plain));
	if (rlen > 0u) {
		memcpy(plain + plen, rsn, rlen);
		plen += rlen;
	}
	if (include_gtk) {
		plain[plen++] = 0xddu;
		plain[plen++] = (uint8_t)(6u + gtk_wire_len);
		plain[plen++] = 0x00u;
		plain[plen++] = 0x0fu;
		plain[plen++] = 0xacu;
		plain[plen++] = 0x01u;
		plain[plen++] = (uint8_t)(gtk_idx & 3u);
		plain[plen++] = 0x00u;
		memcpy(plain + plen, gtk_wire, gtk_wire_len);
		plen += gtk_wire_len;
	}
	/* Pad to multiple of 8 bytes (>= 16) with 0xdd 0x00... per IEEE 802.11 12.7.2 */
	if (plen < 16u || (plen % 8u) != 0u) {
		plain[plen++] = 0xddu;
		while (plen < 16u || (plen % 8u) != 0u) {
			plain[plen++] = 0x00u;
		}
	}

	wrapped_len = plen + 8u;
	total = PEACH_AT_DATA + wrapped_len;
	memset(out, 0, total);
	out[0] = 2u;
	out[1] = 3u;
	out[2] = (uint8_t)((total - 4u) >> 8);
	out[3] = (uint8_t)(total - 4u);
	out[PEACH_AT_KIND] = 2u;
	out[PEACH_AT_INFO] = 0x13u;
	out[PEACH_AT_INFO + 1u] = 0xcau; /* ver=2 | pairwise | install | ack | mic | secure | enc */
	out[7] = 0x00u;
	out[8] = 0x10u;
	put_be64(out + PEACH_AT_REPLAY, replay_cnt);
	memcpy(out + PEACH_AT_NONCE, ap->anonce, 32u);
	put_le64(out + PEACH_AT_RSC, rsc);
	out[PEACH_AT_DATA_LEN] = (uint8_t)(wrapped_len >> 8);
	out[PEACH_AT_DATA_LEN + 1u] = (uint8_t)wrapped_len;
	ap_aes_wrap(ap->ptk + 16u, plain, plen, out + PEACH_AT_DATA);
	peach_wpa_mic(ap->ptk, out, total, out + PEACH_AT_MIC);
	ap->replay = replay_cnt;
	return (total);
}

static size_t
ap_build_gm1(struct sim_ap *ap, uint8_t *out, uint64_t replay_cnt,
             uint8_t gtk_idx, const uint8_t *gtk_wire, size_t gtk_wire_len, uint64_t rsc)
{
	uint8_t plain[128];
	size_t plen = 0u;
	size_t wrapped_len;
	size_t total;

	memset(plain, 0, sizeof(plain));
	plain[plen++] = 0xddu;
	plain[plen++] = (uint8_t)(6u + gtk_wire_len);
	plain[plen++] = 0x00u;
	plain[plen++] = 0x0fu;
	plain[plen++] = 0xacu;
	plain[plen++] = 0x01u;
	plain[plen++] = (uint8_t)(gtk_idx & 3u);
	plain[plen++] = 0x00u;
	memcpy(plain + plen, gtk_wire, gtk_wire_len);
	plen += gtk_wire_len;
	if (plen < 16u || (plen % 8u) != 0u) {
		plain[plen++] = 0xddu;
		while (plen < 16u || (plen % 8u) != 0u) {
			plain[plen++] = 0x00u;
		}
	}

	wrapped_len = plen + 8u;
	total = PEACH_AT_DATA + wrapped_len;
	memset(out, 0, total);
	out[0] = 2u;
	out[1] = 3u;
	out[2] = (uint8_t)((total - 4u) >> 8);
	out[3] = (uint8_t)(total - 4u);
	out[PEACH_AT_KIND] = 2u;
	out[PEACH_AT_INFO] = 0x13u;
	out[PEACH_AT_INFO + 1u] = 0x82u; /* ver=2 | ack | mic | secure | enc */
	out[7] = 0x00u;
	out[8] = (uint8_t)gtk_wire_len;
	put_be64(out + PEACH_AT_REPLAY, replay_cnt);
	put_le64(out + PEACH_AT_RSC, rsc);
	out[PEACH_AT_DATA_LEN] = (uint8_t)(wrapped_len >> 8);
	out[PEACH_AT_DATA_LEN + 1u] = (uint8_t)wrapped_len;
	ap_aes_wrap(ap->ptk + 16u, plain, plen, out + PEACH_AT_DATA);
	peach_wpa_mic(ap->ptk, out, total, out + PEACH_AT_MIC);
	ap->replay = replay_cnt;
	return (total);
}

static bool
ap_verify_m4_or_gm2(const struct sim_ap *ap, const uint8_t *msg, size_t msg_len, bool pairwise)
{
	uint8_t expect_replay[8];
	uint8_t mic[16];
	uint8_t expect_lo = pairwise ? 0x0au : 0x02u;

	if (msg_len != PEACH_AT_DATA || msg[1] != 3u || msg[PEACH_AT_KIND] != 2u) {
		return (false);
	}
	if (msg[PEACH_AT_INFO] != 0x03u || msg[PEACH_AT_INFO + 1u] != expect_lo) {
		return (false);
	}
	put_be64(expect_replay, ap->replay);
	if (memcmp(msg + PEACH_AT_REPLAY, expect_replay, 8u) != 0) {
		return (false);
	}
	if (msg[PEACH_AT_DATA_LEN] != 0u || msg[PEACH_AT_DATA_LEN + 1u] != 0u) {
		return (false);
	}
	peach_wpa_mic(ap->ptk, msg, msg_len, mic);
	return (memcmp(mic, msg + PEACH_AT_MIC, 16u) == 0);
}

/* Standard WPA2-PSK RSN IE (group=CCMP, pairwise=CCMP, AKM=PSK) */
static const uint8_t RSN_CCMP_CCMP[22] = {
	0x30, 0x14, 0x01, 0x00,
	0x00, 0x0f, 0xac, 0x04,
	0x01, 0x00, 0x00, 0x0f, 0xac, 0x04,
	0x01, 0x00, 0x00, 0x0f, 0xac, 0x02,
	0x00, 0x00
};

/* WPA2-PSK RSN IE (group=TKIP, pairwise=CCMP, AKM=PSK) */
static const uint8_t RSN_TKIP_CCMP[22] = {
	0x30, 0x14, 0x01, 0x00,
	0x00, 0x0f, 0xac, 0x02,
	0x01, 0x00, 0x00, 0x0f, 0xac, 0x04,
	0x01, 0x00, 0x00, 0x0f, 0xac, 0x02,
	0x00, 0x00
};

/* ---- Scenario 1: IEEE 802.11 / RFC 6070 PBKDF2-SHA1 & FIPS 197 / RFC 3394 vectors ----------------- */

static void
scenario_standards(void)
{
	uint8_t pmk[32], expect[32];
	uint8_t wrapped[24], plain[16], expect_wrap[24];
	static const uint8_t kek[16] = {
		0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
		0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f
	};
	static const uint8_t key_data[16] = {
		0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
		0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff
	};

	/* IEEE 802.11-2020 Annex J.4 test vector 1: "password", "IEEE" */
	hex_to_bytes("f42c6fc52df0ebef9ebb4b90b38a5f902e83fe1b135a70e23aed762e9710a12e", expect, 32u);
	peach_wpa_pmk((const uint8_t *)"password", 8u, (const uint8_t *)"IEEE", 4u, pmk);
	CHECK(memcmp(pmk, expect, 32u) == 0, "IEEE 802.11 PBKDF2 vector 1 (password/IEEE)");

	/* IEEE 802.11-2020 Annex J.4 test vector 2: "ThisIsAPassword", "ThisIsASSID" */
	hex_to_bytes("0dc0d6eb90555ed6419756b9a15ec3e3209b63df707dd508d14581f8982721af", expect, 32u);
	peach_wpa_pmk((const uint8_t *)"ThisIsAPassword", 15u, (const uint8_t *)"ThisIsASSID", 11u, pmk);
	CHECK(memcmp(pmk, expect, 32u) == 0, "IEEE 802.11 PBKDF2 vector 2 (ThisIsAPassword/ThisIsASSID)");

	/* RFC 6070 Section 2 vector 3: P="password", S="salt", c=4096 (first 20 bytes) */
	hex_to_bytes("4b007901b765489abead49d926f721d065a429c1", expect, 20u);
	peach_wpa_pmk((const uint8_t *)"password", 8u, (const uint8_t *)"salt", 4u, pmk);
	CHECK(memcmp(pmk, expect, 20u) == 0, "RFC 6070 vector 3 (password/salt, c=4096)");

	/* RFC 6070 Section 2 vector 5: P="passwordPASSWORDpassword", S="saltSALTsalt...", c=4096 (first 25 bytes) */
	hex_to_bytes("3d2eec4fe41c849b80c8d83662c0e44a8b291a964cf2f07038", expect, 25u);
	peach_wpa_pmk((const uint8_t *)"passwordPASSWORDpassword", 24u,
	              (const uint8_t *)"saltSALTsaltSALTsaltSALTsaltSALTsalt", 36u, pmk);
	CHECK(memcmp(pmk, expect, 25u) == 0, "RFC 6070 vector 5 (long pass/salt, c=4096)");

	/* Key > 64 bytes exercises HMAC-SHA1 key pre-hashing branch */
	static const uint8_t long_pass[80] = {
		'A','B','C','D','E','F','G','H','I','J','K','L','M','N','O','P',
		'Q','R','S','T','U','V','W','X','Y','Z','0','1','2','3','4','5',
		'6','7','8','9','a','b','c','d','e','f','g','h','i','j','k','l',
		'm','n','o','p','q','r','s','t','u','v','w','x','y','z','!','@',
		'#','$','%','^','&','*','(',')','-','_','=','+','[',']','{','}'
	};
	peach_wpa_pmk(long_pass, sizeof(long_pass), (const uint8_t *)"LongKeySSID", 11u, pmk);
	CHECK(!all_zero(pmk, 32u), "PBKDF2 with >64-byte key produces non-zero PMK");

	/* FIPS 197 S-box and Inverse S-box algebraic verification across all 256 bytes */
	bool sbox_ok = true;
	for (unsigned x = 0; x < 256u; x++) {
		uint8_t inv = 0u;
		uint8_t s;

		for (unsigned y = 1u; y < 256u && x != 0u; y++) {
			if (peach_gf_mul((uint8_t)x, (uint8_t)y) == 1u) {
				inv = (uint8_t)y;
				break;
			}
		}
		s = inv;
		for (unsigned i = 1u; i < 5u; i++) {
			s ^= (uint8_t)((inv << i) | (inv >> (8u - i)));
		}
		s ^= 0x63u;
		if (peach_aes_sbox[x] != s || peach_aes_inv_sbox[s] != (uint8_t)x) {
			sbox_ok = false;
			break;
		}
	}
	CHECK(sbox_ok, "FIPS 197 S-box and Inverse S-box match GF(2^8) affine definition for all 256 bytes");

	/* RFC 3394 Section 4.1: 128-bit KEK wraps 128-bit key */
	hex_to_bytes("1fa68b0a8112b447aef34bd8fb5a7b829d3e862371d2cfe5", expect_wrap, 24u);
	ap_aes_wrap(kek, key_data, 16u, wrapped);
	CHECK(memcmp(wrapped, expect_wrap, 24u) == 0, "RFC 3394 Section 4.1 AES Key Wrap matches vector");
	CHECK(peach_aes_unwrap(kek, expect_wrap, 24u, plain) == 0 && memcmp(plain, key_data, 16u) == 0,
	      "RFC 3394 Section 4.1 AES Key Unwrap recovers key");
	wrapped[23] ^= 0x01u;
	CHECK(peach_aes_unwrap(kek, wrapped, 24u, plain) != 0, "RFC 3394 rejects 1-bit corrupted ciphertext");
	CHECK(peach_aes_unwrap(kek, expect_wrap, 16u, plain) != 0, "RFC 3394 rejects <24-byte input");
	CHECK(peach_aes_unwrap(kek, expect_wrap, 20u, plain) != 0, "RFC 3394 rejects non-multiple-of-8 input");

	/* peach_wpa_wipe */
	peach_wpa_wipe(pmk, sizeof(pmk));
	CHECK(all_zero(pmk, sizeof(pmk)), "peach_wpa_wipe zeroes secret buffer");
	peach_wpa_wipe(NULL, 16u);
}

/* ---- Scenario 2: Exact Python-generated golden frames from lx_wpa_test.c -------------------------- */

static void
scenario_golden_vectors(void)
{
	static const uint8_t sta_mac[6] = { 0x02, 0, 0, 0, 0, 0x02 };
	static const uint8_t ap_mac[6]  = { 0x02, 0, 0, 0, 0, 0x01 };
	uint8_t snonce[32], pmk[32];
	uint8_t m1[128], m2_exp[128], m3[160], m4_exp[128], m3r[160], m4r_exp[128];
	uint8_t g1[160], g2_exp[128], g1r[160], g2r_exp[128];
	uint8_t tk_exp[16], kck_exp[16], gtk_exp[16], gtk2_exp[16];
	uint8_t reply[PEACH_WPA_EAPOL_MAX];
	size_t m1_len, m2_len, m3_len, m4_len, m3r_len, m4r_len, g1_len, g2_len, g1r_len, g2r_len;
	size_t reply_len;
	struct peach_wpa_ctx ctx;
	struct peach_wpa_keys keys;
	int rc;

	m1_len = hex_to_bytes(
	    "0203005f02008a00100000000000000001a1a1a1a1a1a1a1a1a1a1a1a1a1a1a1"
	    "a1a1a1a1a1a1a1a1a1a1a1a1a1a1a1a1a1000000000000000000000000000000"
	    "0000000000000000000000000000000000000000000000000000000000000000"
	    "000000", m1, sizeof(m1));
	m2_len = hex_to_bytes(
	    "0203007502010a000000000000000000015e5e5e5e5e5e5e5e5e5e5e5e5e5e5e"
	    "5e5e5e5e5e5e5e5e5e5e5e5e5e5e5e5e5e000000000000000000000000000000"
	    "0000000000000000000000000000000000fa470fe070da1179149e46b1e11604"
	    "9d001630140100000fac040100000fac040100000fac020000", m2_exp, sizeof(m2_exp));
	m3_len = hex_to_bytes(
	    "020300970213ca00100000000000000002a1a1a1a1a1a1a1a1a1a1a1a1a1a1a1"
	    "a1a1a1a1a1a1a1a1a1a1a1a1a1a1a1a1a1000000000000000000000000000000"
	    "00000000000000000000000000000000007a9eb37f8036bf67d1f29d2a84d587"
	    "730038f7d5842dde460f864fd27e318af18f94748f972c90a2857aa2f1640c99"
	    "390d50166e18d22acc1a7b36038381e7de20db2900e844d27289d3", m3, sizeof(m3));
	m4_len = hex_to_bytes(
	    "0203005f02030a00000000000000000002000000000000000000000000000000"
	    "0000000000000000000000000000000000000000000000000000000000000000"
	    "0000000000000000000000000000000000262347b7f43dd8aebf0a4451411f73"
	    "ab0000", m4_exp, sizeof(m4_exp));
	m3r_len = hex_to_bytes(
	    "020300970213ca00100000000000000003a1a1a1a1a1a1a1a1a1a1a1a1a1a1a1"
	    "a1a1a1a1a1a1a1a1a1a1a1a1a1a1a1a1a1000000000000000000000000000000"
	    "0000000000000000000000000000000000ddf3323b339d4a37e4aabe5cdb10b8"
	    "df0038f7d5842dde460f864fd27e318af18f94748f972c90a2857aa2f1640c99"
	    "390d50166e18d22acc1a7b36038381e7de20db2900e844d27289d3", m3r, sizeof(m3r));
	m4r_len = hex_to_bytes(
	    "0203005f02030a00000000000000000003000000000000000000000000000000"
	    "0000000000000000000000000000000000000000000000000000000000000000"
	    "0000000000000000000000000000000000a2e8d7cc0d0726446ab38162c3bc57"
	    "930000", m4r_exp, sizeof(m4r_exp));
	g1_len = hex_to_bytes(
	    "0203007f02138200100000000000000004000000000000000000000000000000"
	    "0000000000000000000000000000000000000000000000000000000000000000"
	    "0005000000000000000000000000000000003fea6a6df2535396e43259c50b4a"
	    "d800203cfbc642d383c2fa84be26c2fccf3734ae5c98145bc285b7b35236e78d"
	    "6949ba", g1, sizeof(g1));
	g2_len = hex_to_bytes(
	    "0203005f02030200000000000000000004000000000000000000000000000000"
	    "0000000000000000000000000000000000000000000000000000000000000000"
	    "00000000000000000000000000000000007a77f5aca0e6376d59fee468e84ed5"
	    "f80000", g2_exp, sizeof(g2_exp));
	g1r_len = hex_to_bytes(
	    "0203007f02138200100000000000000005000000000000000000000000000000"
	    "0000000000000000000000000000000000000000000000000000000000000000"
	    "00000000000000000000000000000000003be75e9ba245cafaa753d64edb162d"
	    "7f00203cfbc642d383c2fa84be26c2fccf3734ae5c98145bc285b7b35236e78d"
	    "6949ba", g1r, sizeof(g1r));
	g2r_len = hex_to_bytes(
	    "0203005f02030200000000000000000005000000000000000000000000000000"
	    "0000000000000000000000000000000000000000000000000000000000000000"
	    "00000000000000000000000000000000004053ffe428c0963d30149dbe680f0a"
	    "a10000", g2r_exp, sizeof(g2r_exp));
	hex_to_bytes("2eb93012f3123881bc4ec06e02797bdb", tk_exp, 16u);
	hex_to_bytes("6aa3775ee9fceedbeb90eff35f5cd1fb", kck_exp, 16u);
	hex_to_bytes("000102030405060708090a0b0c0d0e0f", gtk_exp, 16u);
	hex_to_bytes("101112131415161718191a1b1c1d1e1f", gtk2_exp, 16u);

	memset(snonce, 0x5e, sizeof(snonce));
	peach_wpa_pmk((const uint8_t *)"password", 8u, (const uint8_t *)"ssid", 4u, pmk);
	peach_wpa_begin(&ctx, pmk, sta_mac, ap_mac, RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP),
	                RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP), PEACH_WPA_CIPHER_CCMP, snonce);

	rc = peach_wpa_rx_eapol(&ctx, m1, m1_len, reply, sizeof(reply), &reply_len, &keys);
	CHECK(rc == PEACH_WPA_OK && reply_len == m2_len && memcmp(reply, m2_exp, m2_len) == 0,
	      "golden M1 -> M2 exact byte match (rc=%d len=%zu)", rc, reply_len);
	CHECK(!keys.set_ptk && !keys.set_gtk && !keys.authorized, "M1 sets no keys");

	rc = peach_wpa_rx_eapol(&ctx, m3, m3_len, reply, sizeof(reply), &reply_len, &keys);
	CHECK(rc == PEACH_WPA_OK && reply_len == m4_len && memcmp(reply, m4_exp, m4_len) == 0,
	      "golden M3 -> M4 exact byte match (rc=%d len=%zu)", rc, reply_len);
	CHECK(keys.set_ptk && memcmp(keys.ptk, tk_exp, 16u) == 0, "golden PTK TK matches");
	CHECK(memcmp(ctx.ptk, kck_exp, 16u) == 0, "golden KCK matches");
	CHECK(keys.set_gtk && keys.gtk_cipher == PEACH_WPA_CIPHER_CCMP &&
	      keys.gtk_idx == 1u && keys.gtk_len == 16u &&
	      memcmp(keys.gtk, gtk_exp, 16u) == 0 && all_zero(keys.gtk + 16u, 16u),
	      "golden GTK matches (idx=%u len=%u)", keys.gtk_idx, keys.gtk_len);
	CHECK(keys.authorized && ctx.pairwise_done, "authorized after M3");
	CHECK(all_zero(ctx.pmk, 32u) && all_zero(ctx.tptk, 48u), "PMK and TPTK wiped after M3");

	/* Retransmitted M3 (KRACK check) */
	rc = peach_wpa_rx_eapol(&ctx, m3r, m3r_len, reply, sizeof(reply), &reply_len, &keys);
	CHECK(rc == PEACH_WPA_OK && reply_len == m4r_len && memcmp(reply, m4r_exp, m4r_len) == 0,
	      "golden M3r -> M4r exact byte match (rc=%d)", rc);
	CHECK(!keys.set_ptk && !keys.set_gtk && keys.authorized, "M3r does not reinstall PTK or unchanged GTK");

	/* Group Key Rekey G1 -> G2 */
	rc = peach_wpa_rx_eapol(&ctx, g1, g1_len, reply, sizeof(reply), &reply_len, &keys);
	CHECK(rc == PEACH_WPA_OK && reply_len == g2_len && memcmp(reply, g2_exp, g2_len) == 0,
	      "golden G1 -> G2 exact byte match (rc=%d)", rc);
	CHECK(!keys.set_ptk && keys.set_gtk && keys.gtk_idx == 2u && keys.gtk_len == 16u &&
	      memcmp(keys.gtk, gtk2_exp, 16u) == 0 && keys.gtk_rsc == 5ULL,
	      "golden G1 installs gtk2 idx=2 rsc=5 (got idx=%u rsc=%llu)", keys.gtk_idx, (unsigned long long)keys.gtk_rsc);

	/* Retransmitted G1r -> G2r (KRACK check: RSC must stay 5, not reset to 0) */
	rc = peach_wpa_rx_eapol(&ctx, g1r, g1r_len, reply, sizeof(reply), &reply_len, &keys);
	CHECK(rc == PEACH_WPA_OK && reply_len == g2r_len && memcmp(reply, g2r_exp, g2r_len) == 0,
	      "golden G1r -> G2r exact byte match (rc=%d)", rc);
	CHECK(!keys.set_ptk && !keys.set_gtk && ctx.gtk_rsc == 5ULL, "G1r does not reinstall GTK or reset RSC");
}

/* ---- Scenario 3: Full simulated AP<->STA 4-way handshake (CCMP+CCMP, both MAC/nonce orders) ------- */

static void
scenario_sim_ccmp_ccmp(void)
{
	for (int order = 0; order < 4; order++) {
		struct sim_ap ap;
		struct peach_wpa_ctx sta;
		struct peach_wpa_keys keys;
		uint8_t snonce[32], gtk[16];
		uint8_t frame[300], reply[PEACH_WPA_EAPOL_MAX];
		size_t flen, rlen;
		int rc;

		memset(&ap, 0, sizeof(ap));
		peach_wpa_pmk((const uint8_t *)"CorrectHorseBatteryStaple", 25u,
		              (const uint8_t *)"PeachLab-5G", 11u, ap.pmk);

		/* Exercise all 4 combinations of (SPA < AA) x (SNonce < ANonce) */
		uint8_t mac_lo[6] = { 0x10, 0x22, 0x33, 0x44, 0x55, 0x01 };
		uint8_t mac_hi[6] = { 0xd0, 0x22, 0x33, 0x44, 0x55, 0x99 };
		memcpy(ap.spa, (order & 1) ? mac_hi : mac_lo, 6u);
		memcpy(ap.aa,  (order & 1) ? mac_lo : mac_hi, 6u);
		memset(ap.anonce, (order & 2) ? 0x12 : 0xe4, 32u);
		memset(snonce,    (order & 2) ? 0xde : 0x23, 32u);
		memcpy(ap.rsn_ie, RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP));
		ap.rsn_len = sizeof(RSN_CCMP_CCMP);

		for (size_t i = 0; i < 16u; i++) {
			gtk[i] = (uint8_t)(0x40u + (unsigned)order * 16u + (unsigned)i);
		}

		peach_wpa_begin(&sta, ap.pmk, ap.spa, ap.aa,
		                RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP),
		                RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP),
		                PEACH_WPA_CIPHER_CCMP, snonce);

		/* M1 (plus 12 bytes of trailing Ethernet padding to verify body-length trimming) */
		flen = ap_build_m1(&ap, frame, 10ULL);
		memset(frame + flen, 0xaa, 12u);
		rc = peach_wpa_rx_eapol(&sta, frame, flen + 12u, reply, sizeof(reply), &rlen, &keys);
		CHECK(rc == PEACH_WPA_OK && rlen > 0u, "order %d: M1 handled (rc=%d)", order, rc);
		CHECK(ap_verify_m2(&ap, reply, rlen, RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP)),
		      "order %d: AP verifies STA M2", order);

		/* M3 -> M4 */
		flen = ap_build_m3_ex(&ap, frame, 11ULL, NULL, 0u, 1u, gtk, sizeof(gtk), 0x0000000000001234ULL, true);
		rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
		CHECK(rc == PEACH_WPA_OK && rlen == PEACH_AT_DATA, "order %d: M3 handled (rc=%d)", order, rc);
		CHECK(ap_verify_m4_or_gm2(&ap, reply, rlen, true), "order %d: AP verifies STA M4", order);
		CHECK(keys.set_ptk && memcmp(keys.ptk, ap.ptk + 32u, 16u) == 0, "order %d: PTK TK matches AP", order);
		CHECK(keys.set_gtk && keys.gtk_cipher == PEACH_WPA_CIPHER_CCMP &&
		      keys.gtk_idx == 1u && keys.gtk_len == 16u &&
		      memcmp(keys.gtk, gtk, 16u) == 0 && keys.gtk_rsc == 0x1234ULL,
		      "order %d: CCMP GTK + RSC match AP", order);
		CHECK(keys.authorized, "order %d: authorized", order);
	}
}

/* ---- Scenario 4: Full simulated AP<->STA 4-way handshake (CCMP+TKIP, Michael key swap!) ----------- */

static void
scenario_sim_ccmp_tkip(void)
{
	struct sim_ap ap;
	struct peach_wpa_ctx sta;
	struct peach_wpa_keys keys;
	uint8_t snonce[32];
	uint8_t tkip_gtk_wire[32];
	uint8_t frame[300], reply[PEACH_WPA_EAPOL_MAX];
	size_t flen, rlen;
	int rc;

	memset(&ap, 0, sizeof(ap));
	peach_wpa_pmk((const uint8_t *)"TkipMixedPass123", 16u, (const uint8_t *)"MixedNet", 8u, ap.pmk);
	memcpy(ap.aa,  (const uint8_t[]){ 0xa0, 0xb1, 0xc2, 0xd3, 0xe4, 0xf5 }, 6u);
	memcpy(ap.spa, (const uint8_t[]){ 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 }, 6u);
	for (size_t i = 0; i < 32u; i++) {
		ap.anonce[i] = (uint8_t)(0x80u + i);
		snonce[i]    = (uint8_t)(0x10u + i);
	}
	/* Wire TKIP GTK: [0..15] enc key, [16..23] AP-TX (STA-RX) MIC, [24..31] AP-RX (STA-TX) MIC */
	for (size_t i = 0; i < 16u; i++) {
		tkip_gtk_wire[i] = (uint8_t)(0x10u + i);
	}
	for (size_t i = 0; i < 8u; i++) {
		tkip_gtk_wire[16u + i] = (uint8_t)(0xa0u + i); /* AP TX / STA RX */
		tkip_gtk_wire[24u + i] = (uint8_t)(0xb0u + i); /* AP RX / STA TX */
	}
	memcpy(ap.rsn_ie, RSN_TKIP_CCMP, sizeof(RSN_TKIP_CCMP));
	ap.rsn_len = sizeof(RSN_TKIP_CCMP);

	peach_wpa_begin(&sta, ap.pmk, ap.spa, ap.aa,
	                RSN_TKIP_CCMP, sizeof(RSN_TKIP_CCMP),
	                RSN_TKIP_CCMP, sizeof(RSN_TKIP_CCMP),
	                PEACH_WPA_CIPHER_TKIP, snonce);

	flen = ap_build_m1(&ap, frame, 1ULL);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_OK && ap_verify_m2(&ap, reply, rlen, RSN_TKIP_CCMP, sizeof(RSN_TKIP_CCMP)),
	      "CCMP+TKIP M1->M2 ok");

	/* Wrong GTK length (16B CCMP GTK when STA expects 32B TKIP GTK) must be rejected */
	flen = ap_build_m3_ex(&ap, frame, 2ULL, NULL, 0u, 2u, tkip_gtk_wire, 16u, 0x0ULL, true);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_ERR_NO_GTK && rlen == 0u && !sta.pairwise_done,
	      "TKIP group cipher rejects 16-byte GTK KDE (rc=%d)", rc);

	/* Valid 32-byte TKIP GTK KDE */
	flen = ap_build_m3_ex(&ap, frame, 3ULL, NULL, 0u, 2u, tkip_gtk_wire, 32u, 0x0000112233445566ULL, true);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_OK && ap_verify_m4_or_gm2(&ap, reply, rlen, true), "CCMP+TKIP M3->M4 ok");
	CHECK(keys.set_ptk && memcmp(keys.ptk, ap.ptk + 32u, 16u) == 0, "CCMP+TKIP PTK matches");
	CHECK(keys.set_gtk && keys.gtk_cipher == PEACH_WPA_CIPHER_TKIP &&
	      keys.gtk_idx == 2u && keys.gtk_len == 32u &&
	      keys.gtk_rsc == 0x0000112233445566ULL, "TKIP GTK metadata + RSC match");

	/* Verify Michael TX/RX swap: [0..15]=enc, [16..23]=wire[24..31], [24..31]=wire[16..23] */
	CHECK(memcmp(keys.gtk, tkip_gtk_wire, 16u) == 0, "TKIP enc key bytes 0..15 preserved");
	CHECK(memcmp(keys.gtk + 16u, tkip_gtk_wire + 24u, 8u) == 0,
	      "TKIP STA TX MIC (bytes 16..23) swapped from wire bytes 24..31");
	CHECK(memcmp(keys.gtk + 24u, tkip_gtk_wire + 16u, 8u) == 0,
	      "TKIP STA RX MIC (bytes 24..31) swapped from wire bytes 16..23");
}

/* ---- Scenario 5: Forged M1 mid-handshake and post-handshake (TPTK defense) ------------------------ */

static void
scenario_forged_m1(void)
{
	struct sim_ap ap, attacker;
	struct peach_wpa_ctx sta;
	struct peach_wpa_keys keys;
	uint8_t snonce[32], gtk1[16], gtk2[16];
	uint8_t frame[300], reply[PEACH_WPA_EAPOL_MAX];
	size_t flen, rlen;
	int rc;

	memset(&ap, 0, sizeof(ap));
	peach_wpa_pmk((const uint8_t *)"SecretPassphrase", 16u, (const uint8_t *)"CorpWiFi", 8u, ap.pmk);
	memcpy(ap.aa,  (const uint8_t[]){ 0x60, 0x01, 0x02, 0x03, 0x04, 0x05 }, 6u);
	memcpy(ap.spa, (const uint8_t[]){ 0x60, 0x01, 0x02, 0x03, 0x04, 0x99 }, 6u);
	memset(ap.anonce, 0x33, 32u);
	memset(snonce,    0x77, 32u);
	memcpy(ap.rsn_ie, RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP));
	ap.rsn_len = sizeof(RSN_CCMP_CCMP);

	attacker = ap;
	memset(attacker.anonce, 0xee, 32u);

	for (size_t i = 0; i < 16u; i++) {
		gtk1[i] = (uint8_t)(0x20u + i);
		gtk2[i] = (uint8_t)(0x90u + i);
	}

	peach_wpa_begin(&sta, ap.pmk, ap.spa, ap.aa,
	                RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP),
	                RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP),
	                PEACH_WPA_CIPHER_CCMP, snonce);

	/* 1. Real AP sends M1(A) -> STA replies M2(A) */
	flen = ap_build_m1(&ap, frame, 1ULL);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_OK && ap_verify_m2(&ap, reply, rlen, RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP)),
	      "real M1->M2 succeeds");
	CHECK(all_zero(sta.ptk, PEACH_WPA_PTK_LEN), "established PTK still zero after M1");

	/* 2. Attacker injects forged M1(E) before M3 arrives */
	flen = ap_build_m1(&attacker, frame, 1ULL);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_OK && rlen > 0u, "forged mid-handshake M1 answered with TPTK");
	CHECK(all_zero(sta.ptk, PEACH_WPA_PTK_LEN) && !sta.pairwise_done,
	      "forged mid-handshake M1 does not populate established PTK");

	/* 3. Real AP sends M3(A) -> STA MUST still verify and install AP's PTK(A)! */
	flen = ap_build_m3_ex(&ap, frame, 2ULL, NULL, 0u, 1u, gtk1, 16u, 7ULL, true);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_OK && ap_verify_m4_or_gm2(&ap, reply, rlen, true),
	      "real M3 succeeds despite intervening forged M1 (rc=%d)", rc);
	CHECK(keys.set_ptk && memcmp(keys.ptk, ap.ptk + 32u, 16u) == 0,
	      "established PTK equals real AP's PTK");
	CHECK(memcmp(sta.ptk, ap.ptk, PEACH_WPA_PTK_LEN) == 0, "full KCK/KEK/TK matches real AP");

	/* 4. Attacker injects forged M1(E2) POST-handshake -> MUST be ignored & NOT clobber PTK */
	memset(attacker.anonce, 0xdd, 32u);
	flen = ap_build_m1(&attacker, frame, 99ULL);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_ERR_IGNORED && rlen == 0u && !keys.set_ptk && !keys.set_gtk,
	      "post-handshake forged M1 ignored (rc=%d rlen=%zu)", rc, rlen);
	CHECK(memcmp(sta.ptk, ap.ptk, PEACH_WPA_PTK_LEN) == 0 && all_zero(sta.tptk, PEACH_WPA_PTK_LEN),
	      "established PTK untouched and TPTK still zero after post-handshake forged M1");

	/* 5. Real AP sends Group M1 -> still verifies with established PTK */
	flen = ap_build_gm1(&ap, frame, 3ULL, 2u, gtk2, 16u, 42ULL);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_OK && ap_verify_m4_or_gm2(&ap, reply, rlen, false) &&
	      keys.set_gtk && keys.gtk_idx == 2u && memcmp(keys.gtk, gtk2, 16u) == 0,
	      "subsequent Group M1 succeeds with preserved PTK");
}

/* ---- Scenario 6: Bad MIC, RSN downgrade, replay regression, bad nonce, bad unwrap ----------------- */

static void
scenario_security_rejections(void)
{
	struct sim_ap ap;
	struct peach_wpa_ctx sta;
	struct peach_wpa_keys keys;
	uint8_t snonce[32], gtk[16];
	uint8_t frame[300], reply[PEACH_WPA_EAPOL_MAX];
	size_t flen, rlen;
	int rc;

	memset(&ap, 0, sizeof(ap));
	peach_wpa_pmk((const uint8_t *)"Hunter2Password", 15u, (const uint8_t *)"HomeNet", 7u, ap.pmk);
	memcpy(ap.aa,  (const uint8_t[]){ 0x00, 0x11, 0x22, 0x33, 0x44, 0x55 }, 6u);
	memcpy(ap.spa, (const uint8_t[]){ 0x00, 0x11, 0x22, 0x33, 0x44, 0x66 }, 6u);
	memset(ap.anonce, 0x42, 32u);
	memset(snonce,    0x99, 32u);
	memcpy(ap.rsn_ie, RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP));
	ap.rsn_len = sizeof(RSN_CCMP_CCMP);
	memcpy(ap.snonce, snonce, 32u);
	ap_derive_ptk(&ap);
	memset(gtk, 0x5a, sizeof(gtk));

	peach_wpa_begin(&sta, ap.pmk, ap.spa, ap.aa,
	                RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP),
	                RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP),
	                PEACH_WPA_CIPHER_CCMP, snonce);

	/* M3 before M1 -> ERR_STATE */
	flen = ap_build_m3_ex(&ap, frame, 2ULL, NULL, 0u, 1u, gtk, 16u, 0ULL, true);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_ERR_STATE && rlen == 0u, "M3 before M1 rejected (rc=%d)", rc);

	/* Group M1 before pairwise_done -> ERR_STATE */
	flen = ap_build_gm1(&ap, frame, 2ULL, 1u, gtk, 16u, 0ULL);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_ERR_STATE && rlen == 0u, "Group M1 before pairwise_done rejected (rc=%d)", rc);

	/* Complete M1->M2 */
	flen = ap_build_m1(&ap, frame, 10ULL);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_OK && ap_verify_m2(&ap, reply, rlen, RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP)),
	      "M1->M2 ok");

	/* M3 with bad MIC (1-bit flip) -> ERR_MIC */
	flen = ap_build_m3_ex(&ap, frame, 11ULL, NULL, 0u, 1u, gtk, 16u, 0ULL, true);
	frame[PEACH_AT_MIC + 7u] ^= 0x80u;
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_ERR_MIC && rlen == 0u && !sta.pairwise_done && all_zero(sta.ptk, 48u),
	      "M3 bad MIC rejected (rc=%d)", rc);

	/* M3 with RSN IE downgrade (signed with valid KCK, offers TKIP instead of CCMP beacon RSN) -> ERR_RSN */
	flen = ap_build_m3_ex(&ap, frame, 11ULL, RSN_TKIP_CCMP, sizeof(RSN_TKIP_CCMP), 1u, gtk, 16u, 0ULL, true);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_ERR_RSN && rlen == 0u && !sta.pairwise_done && !keys.authorized,
	      "M3 RSN IE downgrade rejected (rc=%d)", rc);

	/* M3 with corrupted wrapped key data (re-signed with valid MIC!) -> ERR_UNWRAP */
	flen = ap_build_m3_ex(&ap, frame, 11ULL, NULL, 0u, 1u, gtk, 16u, 0ULL, true);
	frame[PEACH_AT_DATA + 4u] ^= 0x01u;
	peach_wpa_mic(ap.ptk, frame, flen, frame + PEACH_AT_MIC);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_ERR_UNWRAP && rlen == 0u && !sta.pairwise_done,
	      "M3 bad AES unwrap rejected (rc=%d)", rc);

	/* M3 with missing GTK KDE -> ERR_NO_GTK */
	flen = ap_build_m3_ex(&ap, frame, 11ULL, NULL, 0u, 1u, gtk, 16u, 0ULL, false);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_ERR_NO_GTK && rlen == 0u && !sta.pairwise_done,
	      "M3 missing GTK KDE rejected (rc=%d)", rc);

	/* M3 with invalid GTK index 0 -> ERR_NO_GTK */
	flen = ap_build_m3_ex(&ap, frame, 11ULL, NULL, 0u, 0u, gtk, 16u, 0ULL, true);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_ERR_NO_GTK && rlen == 0u && !sta.pairwise_done,
	      "M3 GTK key index 0 rejected (rc=%d)", rc);

	/* Valid M3 at replay=11 -> succeeds */
	flen = ap_build_m3_ex(&ap, frame, 11ULL, NULL, 0u, 1u, gtk, 16u, 100ULL, true);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_OK && keys.set_ptk && keys.set_gtk && keys.authorized,
	      "valid M3 succeeds after rejected attacks");

	/* Replay counter regression: equal (11) -> ERR_REPLAY */
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_ERR_REPLAY && rlen == 0u, "M3 equal replay counter rejected (rc=%d)", rc);

	/* Replay counter regression: smaller (5) -> ERR_REPLAY */
	flen = ap_build_m3_ex(&ap, frame, 5ULL, NULL, 0u, 1u, gtk, 16u, 0ULL, true);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_ERR_REPLAY && rlen == 0u, "M3 smaller replay counter rejected (rc=%d)", rc);

	/* Retransmitted M3 with advancing replay=12 but altered ANonce -> ERR_NONCE */
	flen = ap_build_m3_ex(&ap, frame, 12ULL, NULL, 0u, 1u, gtk, 16u, 0ULL, true);
	frame[PEACH_AT_NONCE] ^= 0x01u;
	peach_wpa_mic(ap.ptk, frame, flen, frame + PEACH_AT_MIC);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_ERR_NONCE && rlen == 0u, "retransmitted M3 with altered ANonce rejected (rc=%d)", rc);

	/* Group M1 with equal (11) and lower (9) replay counter -> ERR_REPLAY */
	flen = ap_build_gm1(&ap, frame, 11ULL, 2u, gtk, 16u, 0ULL);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_ERR_REPLAY && rlen == 0u, "Group M1 equal replay rejected (rc=%d)", rc);
	flen = ap_build_gm1(&ap, frame, 9ULL, 2u, gtk, 16u, 0ULL);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_ERR_REPLAY && rlen == 0u, "Group M1 lower replay rejected (rc=%d)", rc);
}

/* ---- Scenario 7: Group Key Rekey (CCMP and TKIP, multiple rotations + retransmit) ----------------- */

static void
scenario_group_rekey(void)
{
	struct sim_ap ap;
	struct peach_wpa_ctx sta;
	struct peach_wpa_keys keys;
	uint8_t snonce[32], gtk1[32], gtk2[32], gtk3[32];
	uint8_t frame[300], reply[PEACH_WPA_EAPOL_MAX];
	size_t flen, rlen;
	int rc;

	/* Part A: CCMP group rekey rotation 1 -> 2 -> 3 */
	memset(&ap, 0, sizeof(ap));
	peach_wpa_pmk((const uint8_t *)"RekeyPassphrase!", 16u, (const uint8_t *)"RekeySSID", 9u, ap.pmk);
	memcpy(ap.aa,  (const uint8_t[]){ 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x01 }, 6u);
	memcpy(ap.spa, (const uint8_t[]){ 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x02 }, 6u);
	memset(ap.anonce, 0x21, 32u);
	memset(snonce,    0x84, 32u);
	memcpy(ap.rsn_ie, RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP));
	ap.rsn_len = sizeof(RSN_CCMP_CCMP);
	for (size_t i = 0; i < 32u; i++) {
		gtk1[i] = (uint8_t)(0x11u + i);
		gtk2[i] = (uint8_t)(0x55u + i);
		gtk3[i] = (uint8_t)(0x99u + i);
	}

	peach_wpa_begin(&sta, ap.pmk, ap.spa, ap.aa,
	                RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP),
	                RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP),
	                PEACH_WPA_CIPHER_CCMP, snonce);

	flen = ap_build_m1(&ap, frame, 1ULL);
	CHECK(peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys) == PEACH_WPA_OK &&
	      ap_verify_m2(&ap, reply, rlen, RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP)), "CCMP rekey setup M1->M2");
	flen = ap_build_m3_ex(&ap, frame, 2ULL, NULL, 0u, 1u, gtk1, 16u, 10ULL, true);
	CHECK(peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys) == PEACH_WPA_OK &&
	      ap_verify_m4_or_gm2(&ap, reply, rlen, true), "CCMP rekey setup M3->M4");

	/* Rekey 1: GTK idx 2 */
	flen = ap_build_gm1(&ap, frame, 3ULL, 2u, gtk2, 16u, 0x105ULL);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_OK && ap_verify_m4_or_gm2(&ap, reply, rlen, false),
	      "CCMP Group M1->M2 idx 2 verified by AP");
	CHECK(!keys.set_ptk && keys.set_gtk && keys.gtk_idx == 2u && keys.gtk_len == 16u &&
	      memcmp(keys.gtk, gtk2, 16u) == 0 && keys.gtk_rsc == 0x105ULL && keys.authorized,
	      "CCMP Group rekey installs GTK idx 2 rsc=0x105");

	/* Retransmit same GTK idx 2 with replay=4 -> answered, not reinstalled */
	flen = ap_build_gm1(&ap, frame, 4ULL, 2u, gtk2, 16u, 0ULL);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_OK && ap_verify_m4_or_gm2(&ap, reply, rlen, false) &&
	      !keys.set_gtk && sta.gtk_rsc == 0x105ULL, "retransmitted Group M1 does not reset RSC");

	/* Rekey 2: GTK idx 3 */
	flen = ap_build_gm1(&ap, frame, 5ULL, 3u, gtk3, 16u, 0x200ULL);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_OK && ap_verify_m4_or_gm2(&ap, reply, rlen, false) &&
	      keys.set_gtk && keys.gtk_idx == 3u && memcmp(keys.gtk, gtk3, 16u) == 0 &&
	      keys.gtk_rsc == 0x200ULL, "CCMP Group rekey installs GTK idx 3");

	/* Part B: TKIP group rekey verifies Michael TX/RX swap on rekeyed GTK */
	memcpy(ap.rsn_ie, RSN_TKIP_CCMP, sizeof(RSN_TKIP_CCMP));
	ap.rsn_len = sizeof(RSN_TKIP_CCMP);
	peach_wpa_begin(&sta, ap.pmk, ap.spa, ap.aa,
	                RSN_TKIP_CCMP, sizeof(RSN_TKIP_CCMP),
	                RSN_TKIP_CCMP, sizeof(RSN_TKIP_CCMP),
	                PEACH_WPA_CIPHER_TKIP, snonce);

	flen = ap_build_m1(&ap, frame, 100ULL);
	CHECK(peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys) == PEACH_WPA_OK &&
	      ap_verify_m2(&ap, reply, rlen, RSN_TKIP_CCMP, sizeof(RSN_TKIP_CCMP)), "TKIP rekey setup M1->M2");
	flen = ap_build_m3_ex(&ap, frame, 101ULL, NULL, 0u, 1u, gtk1, 32u, 1ULL, true);
	CHECK(peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys) == PEACH_WPA_OK &&
	      ap_verify_m4_or_gm2(&ap, reply, rlen, true), "TKIP rekey setup M3->M4");

	flen = ap_build_gm1(&ap, frame, 102ULL, 2u, gtk2, 32u, 0x999ULL);
	rc = peach_wpa_rx_eapol(&sta, frame, flen, reply, sizeof(reply), &rlen, &keys);
	CHECK(rc == PEACH_WPA_OK && ap_verify_m4_or_gm2(&ap, reply, rlen, false),
	      "TKIP Group M1->M2 verified by AP");
	CHECK(keys.set_gtk && keys.gtk_cipher == PEACH_WPA_CIPHER_TKIP &&
	      keys.gtk_idx == 2u && keys.gtk_len == 32u && keys.gtk_rsc == 0x999ULL,
	      "TKIP Group rekey metadata ok");
	CHECK(memcmp(keys.gtk, gtk2, 16u) == 0 &&
	      memcmp(keys.gtk + 16u, gtk2 + 24u, 8u) == 0 &&
	      memcmp(keys.gtk + 24u, gtk2 + 16u, 8u) == 0,
	      "TKIP Group rekey Michael TX/RX swap verified");
}

/* ---- Scenario 8: Malformed, truncated, boundary, and deterministic fuzz edge cases ---------------- */

static uint64_t
xorshift64(uint64_t *state)
{
	uint64_t x = *state;

	x ^= x << 13;
	x ^= x >> 7;
	x ^= x << 17;
	*state = x;
	return (x);
}

static void
scenario_fuzz_malformed(void)
{
	struct sim_ap ap;
	struct peach_wpa_ctx sta;
	struct peach_wpa_keys keys;
	uint8_t snonce[32], gtk[16];
	uint8_t m1[128], m3[256], gm1[256], fuzz[700], reply[PEACH_WPA_EAPOL_MAX];
	size_t m1_len, m3_len, gm1_len, rlen;
	int rc;

	memset(&ap, 0, sizeof(ap));
	peach_wpa_pmk((const uint8_t *)"FuzzPass", 8u, (const uint8_t *)"FuzzNet", 7u, ap.pmk);
	memcpy(ap.aa,  (const uint8_t[]){ 0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc }, 6u);
	memcpy(ap.spa, (const uint8_t[]){ 0xde, 0xf0, 0x12, 0x34, 0x56, 0x78 }, 6u);
	memset(ap.anonce, 0x61, 32u);
	memset(snonce,    0x16, 32u);
	memcpy(ap.rsn_ie, RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP));
	ap.rsn_len = sizeof(RSN_CCMP_CCMP);
	memcpy(ap.snonce, snonce, 32u);
	ap_derive_ptk(&ap);
	memset(gtk, 0x3c, sizeof(gtk));

	peach_wpa_begin(&sta, ap.pmk, ap.spa, ap.aa,
	                RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP),
	                RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP),
	                PEACH_WPA_CIPHER_CCMP, snonce);

	/* NULL argument guards */
	m1_len = ap_build_m1(&ap, m1, 1ULL);
	CHECK(peach_wpa_rx_eapol(NULL, m1, m1_len, reply, sizeof(reply), &rlen, &keys) == PEACH_WPA_ERR_MALFORMED,
	      "NULL ctx rejected");
	CHECK(peach_wpa_rx_eapol(&sta, NULL, m1_len, reply, sizeof(reply), &rlen, &keys) == PEACH_WPA_ERR_MALFORMED,
	      "NULL eapol rejected");
	CHECK(peach_wpa_rx_eapol(&sta, m1, m1_len, NULL, sizeof(reply), &rlen, &keys) == PEACH_WPA_ERR_MALFORMED,
	      "NULL reply_out rejected");
	CHECK(peach_wpa_rx_eapol(&sta, m1, m1_len, reply, sizeof(reply), NULL, &keys) == PEACH_WPA_ERR_MALFORMED,
	      "NULL reply_len_out rejected");

	/* Too-small reply_cap on M1 */
	CHECK(peach_wpa_rx_eapol(&sta, m1, m1_len, reply, 0u, &rlen, &keys) == PEACH_WPA_ERR_MALFORMED && rlen == 0u,
	      "reply_cap=0 rejected on M1");
	CHECK(peach_wpa_rx_eapol(&sta, m1, m1_len, reply, PEACH_AT_DATA + sizeof(RSN_CCMP_CCMP) - 1u, &rlen, &keys) ==
	      PEACH_WPA_ERR_MALFORMED && rlen == 0u, "reply_cap 1 byte short rejected on M1");

	/* Non-key EAPOL frame types (Start=1, Logoff=2, Packet=0) -> ERR_IGNORED */
	for (uint8_t etype = 0u; etype <= 4u; etype++) {
		if (etype == 3u) {
			continue;
		}
		uint8_t nonkey[16];
		memset(nonkey, 0, sizeof(nonkey));
		nonkey[0] = 2u;
		nonkey[1] = etype;
		rc = peach_wpa_rx_eapol(&sta, nonkey, sizeof(nonkey), reply, sizeof(reply), &rlen, &keys);
		CHECK(rc == PEACH_WPA_ERR_IGNORED && rlen == 0u, "non-key EAPOL type %u ignored", etype);
	}

	/* Bad descriptor type (WPA1=254) and bad version (1, 3) */
	memcpy(fuzz, m1, m1_len);
	fuzz[PEACH_AT_KIND] = 254u;
	CHECK(peach_wpa_rx_eapol(&sta, fuzz, m1_len, reply, sizeof(reply), &rlen, &keys) == PEACH_WPA_ERR_MALFORMED,
	      "WPA1 descriptor type 254 rejected");
	memcpy(fuzz, m1, m1_len);
	fuzz[PEACH_AT_INFO + 1u] = (uint8_t)((fuzz[PEACH_AT_INFO + 1u] & ~7u) | 1u);
	CHECK(peach_wpa_rx_eapol(&sta, fuzz, m1_len, reply, sizeof(reply), &rlen, &keys) == PEACH_WPA_ERR_MALFORMED,
	      "key descriptor version 1 rejected");
	memcpy(fuzz, m1, m1_len);
	fuzz[PEACH_AT_INFO + 1u] |= (uint8_t)PEACH_INFO_INSTALL;
	CHECK(peach_wpa_rx_eapol(&sta, fuzz, m1_len, reply, sizeof(reply), &rlen, &keys) == PEACH_WPA_ERR_MALFORMED,
	      "unsigned M1 with INSTALL bit rejected");

	/* Oversized body length (> PEACH_MSG_MAX) and overflowing key_data_len */
	memset(fuzz, 0, sizeof(fuzz));
	fuzz[0] = 2u;
	fuzz[1] = 3u;
	fuzz[2] = 0x03u;
	fuzz[3] = 0x00u; /* body=768 > 640 */
	CHECK(peach_wpa_rx_eapol(&sta, fuzz, sizeof(fuzz), reply, sizeof(reply), &rlen, &keys) == PEACH_WPA_ERR_MALFORMED,
	      "oversized EAPOL body (>640) rejected");
	memcpy(fuzz, m1, m1_len);
	fuzz[PEACH_AT_DATA_LEN] = 0x00u;
	fuzz[PEACH_AT_DATA_LEN + 1u] = 0x01u; /* key_data_len=1 > 0 remaining */
	CHECK(peach_wpa_rx_eapol(&sta, fuzz, m1_len, reply, sizeof(reply), &rlen, &keys) == PEACH_WPA_ERR_MALFORMED,
	      "key_data_len overflow rejected");

	/* Truncated M1 at every length 0 .. m1_len - 1 */
	bool trunc_ok = true;
	for (size_t l = 0; l < m1_len; l++) {
		rc = peach_wpa_rx_eapol(&sta, m1, l, reply, sizeof(reply), &rlen, &keys);
		if (rc >= 0 || rlen != 0u) {
			trunc_ok = false;
			break;
		}
	}
	CHECK(trunc_ok, "every truncation of M1 (0..%zu) rejected cleanly", m1_len - 1u);

	/* Advance to M1 seen, then test M3 reply_cap and every truncation of M3 */
	CHECK(peach_wpa_rx_eapol(&sta, m1, m1_len, reply, sizeof(reply), &rlen, NULL) == PEACH_WPA_OK,
	      "M1 with NULL keys_out succeeds");
	m3_len = ap_build_m3_ex(&ap, m3, 2ULL, NULL, 0u, 1u, gtk, 16u, 0ULL, true);
	CHECK(peach_wpa_rx_eapol(&sta, m3, m3_len, reply, PEACH_AT_DATA - 1u, &rlen, &keys) == PEACH_WPA_ERR_MALFORMED &&
	      !sta.pairwise_done, "M3 with reply_cap < 99 rejected without mutating ctx");

	trunc_ok = true;
	for (size_t l = 0; l < m3_len; l++) {
		rc = peach_wpa_rx_eapol(&sta, m3, l, reply, sizeof(reply), &rlen, &keys);
		if (rc >= 0 || rlen != 0u) {
			trunc_ok = false;
			break;
		}
	}
	CHECK(trunc_ok, "every truncation of M3 (0..%zu) rejected cleanly", m3_len - 1u);

	/* Complete M3, then test every truncation of GM1 */
	CHECK(peach_wpa_rx_eapol(&sta, m3, m3_len, reply, sizeof(reply), &rlen, &keys) == PEACH_WPA_OK,
	      "M3 succeeds");
	gm1_len = ap_build_gm1(&ap, gm1, 3ULL, 2u, gtk, 16u, 1ULL);
	trunc_ok = true;
	for (size_t l = 0; l < gm1_len; l++) {
		rc = peach_wpa_rx_eapol(&sta, gm1, l, reply, sizeof(reply), &rlen, &keys);
		if (rc >= 0 || rlen != 0u) {
			trunc_ok = false;
			break;
		}
	}
	CHECK(trunc_ok, "every truncation of GM1 (0..%zu) rejected cleanly", gm1_len - 1u);

	/* Deterministic PRNG fuzz corpus (2000 frames across pre-M1, post-M1, and authorized states) */
	uint64_t rng = 0x5065616368575041ULL;
	struct peach_wpa_ctx fctx_pre, fctx_mid;

	peach_wpa_begin(&fctx_pre, ap.pmk, ap.spa, ap.aa,
	                RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP),
	                RSN_CCMP_CCMP, sizeof(RSN_CCMP_CCMP),
	                PEACH_WPA_CIPHER_CCMP, snonce);
	fctx_mid = fctx_pre;
	(void)peach_wpa_rx_eapol(&fctx_mid, m1, m1_len, reply, sizeof(reply), &rlen, NULL);

	for (unsigned iter = 0; iter < 2000u; iter++) {
		size_t flen = (size_t)(xorshift64(&rng) % sizeof(fuzz));

		for (size_t j = 0; j < flen; j++) {
			fuzz[j] = (uint8_t)xorshift64(&rng);
		}
		/* Bias half the corpus toward valid EAPOL-Key headers to reach deep parsing paths */
		if ((iter & 1u) != 0u && flen >= 6u) {
			fuzz[0] = 2u;
			fuzz[1] = 3u;
			if (flen >= PEACH_AT_DATA) {
				size_t b = flen - 4u;
				fuzz[2] = (uint8_t)(b >> 8);
				fuzz[3] = (uint8_t)b;
				fuzz[PEACH_AT_KIND] = 2u;
				fuzz[PEACH_AT_INFO + 1u] = (uint8_t)((fuzz[PEACH_AT_INFO + 1u] & ~7u) | 2u);
			}
		}
		struct peach_wpa_ctx *target = (iter % 3u == 0u) ? &fctx_pre :
		                               (iter % 3u == 1u) ? &fctx_mid : &sta;
		(void)peach_wpa_rx_eapol(target, fuzz, flen, reply, sizeof(reply), &rlen, &keys);
	}
	CHECK(sta.pairwise_done && memcmp(sta.ptk, ap.ptk, PEACH_WPA_PTK_LEN) == 0,
	      "2000 fuzzed frames caused zero crashes and did not corrupt established PTK");
}

int
main(int argc, char **argv)
{
	static const struct {
		const char *name;
		void (*run)(void);
	} scenarios[] = {
		{ "standards",           scenario_standards },
		{ "golden_vectors",      scenario_golden_vectors },
		{ "sim_ccmp_ccmp",       scenario_sim_ccmp_ccmp },
		{ "sim_ccmp_tkip",       scenario_sim_ccmp_tkip },
		{ "forged_m1",           scenario_forged_m1 },
		{ "security_rejections", scenario_security_rejections },
		{ "group_rekey",         scenario_group_rekey },
		{ "fuzz_malformed",      scenario_fuzz_malformed },
	};
	const size_t n = sizeof(scenarios) / sizeof(scenarios[0]);

	if (argc < 2) {
		for (size_t i = 0; i < n; i++) {
			printf("%s\n", scenarios[i].name);
		}
		return (0);
	}
	if (strcmp(argv[1], "all") == 0) {
		for (size_t i = 0; i < n; i++) {
			int prev_checks = g_checks;
			int prev_fail = g_failures;

			scenarios[i].run();
			printf("peach_wpa_test %s: %d checks, %d failed\n",
			       scenarios[i].name, g_checks - prev_checks, g_failures - prev_fail);
		}
		printf("peach_wpa_test total: %d checks, %d failed\n", g_checks, g_failures);
		return (g_failures != 0 ? 1 : 0);
	}
	for (size_t i = 0; i < n; i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].run();
			printf("peach_wpa_test %s: %d checks, %d failed\n",
			       scenarios[i].name, g_checks, g_failures);
			return (g_failures != 0 ? 1 : 0);
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return (2);
}
