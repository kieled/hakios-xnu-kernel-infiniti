/*
 * Pure-C WPA2-PSK 4-way handshake and Group Key rekey implementation for
 * Qualcomm WCN7861 (Peach), ported cleanly from HakiOS kernel/lx/src/lx_wpa.c.
 *
 * Zero external crypto or XNU dependencies; stack usage stays well below 2 KiB
 * per function so this compiles and runs identically in XNU bsd/dev/board/ and
 * standalone host clang tests.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "peach_wpa.h"

/* ---- secret wiping -------------------------------------------------------------------------------- */

void
peach_wpa_wipe(void *p, size_t len)
{
	volatile uint8_t *at = (volatile uint8_t *)p;

	if (p == NULL) {
		return;
	}
	while (len-- != 0u) {
		*at++ = 0u;
	}
}

/* ---- SHA-1 & HMAC-SHA1 (FIPS 180-4, RFC 2104) ----------------------------------------------------- */

struct peach_sha1 {
	uint32_t h[5];
	uint64_t length;
	uint8_t  block[64];
};

static uint32_t
peach_rol32(uint32_t x, unsigned n)
{
	return ((x << n) | (x >> (32u - n)));
}

static void
peach_sha1_block(uint32_t h[5], const uint8_t p[64])
{
	uint32_t w[80];
	uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];

	for (unsigned t = 0; t < 16u; t++) {
		w[t] = ((uint32_t)p[4u * t] << 24) |
		       ((uint32_t)p[4u * t + 1u] << 16) |
		       ((uint32_t)p[4u * t + 2u] << 8) |
		       (uint32_t)p[4u * t + 3u];
	}
	for (unsigned t = 16u; t < 80u; t++) {
		w[t] = peach_rol32(w[t - 3u] ^ w[t - 8u] ^ w[t - 14u] ^ w[t - 16u], 1u);
	}
	for (unsigned t = 0; t < 80u; t++) {
		uint32_t f;
		uint32_t next;

		if (t < 20u) {
			f = ((b & c) | (~b & d)) + 0x5a827999u;
		} else if (t < 40u) {
			f = (b ^ c ^ d) + 0x6ed9eba1u;
		} else if (t < 60u) {
			f = ((b & c) | (b & d) | (c & d)) + 0x8f1bbcdcu;
		} else {
			f = (b ^ c ^ d) + 0xca62c1d6u;
		}
		next = peach_rol32(a, 5u) + f + e + w[t];
		e = d;
		d = c;
		c = peach_rol32(b, 30u);
		b = a;
		a = next;
	}
	h[0] += a;
	h[1] += b;
	h[2] += c;
	h[3] += d;
	h[4] += e;
	peach_wpa_wipe(w, sizeof(w));
}

static void
peach_sha1_init(struct peach_sha1 *s)
{
	s->h[0] = 0x67452301u;
	s->h[1] = 0xefcdab89u;
	s->h[2] = 0x98badcfeu;
	s->h[3] = 0x10325476u;
	s->h[4] = 0xc3d2e1f0u;
	s->length = 0u;
}

static void
peach_sha1_update(struct peach_sha1 *s, const uint8_t *data, size_t len)
{
	for (size_t i = 0; i < len; i++) {
		s->block[s->length % 64u] = data[i];
		s->length++;
		if ((s->length % 64u) == 0u) {
			peach_sha1_block(s->h, s->block);
		}
	}
}

static void
peach_sha1_final(struct peach_sha1 *s, uint8_t digest[20])
{
	uint64_t bits = s->length * 8u;
	uint8_t tail[8];
	const uint8_t pad80 = 0x80u;
	const uint8_t pad00 = 0x00u;

	peach_sha1_update(s, &pad80, 1u);
	while ((s->length % 64u) != 56u) {
		peach_sha1_update(s, &pad00, 1u);
	}
	for (unsigned i = 0; i < 8u; i++) {
		tail[i] = (uint8_t)(bits >> (56u - 8u * i));
	}
	peach_sha1_update(s, tail, 8u);
	for (unsigned i = 0; i < 20u; i++) {
		digest[i] = (uint8_t)(s->h[i / 4u] >> (24u - 8u * (i % 4u)));
	}
}

static void
peach_hmac_sha1(const uint8_t *key, size_t key_len,
                const uint8_t *const pieces[], const size_t lengths[], size_t count,
                uint8_t digest[20])
{
	uint8_t pad[64];
	uint8_t hashed[20];
	uint8_t inner[20];
	struct peach_sha1 s;

	if (key_len > 64u) {
		peach_sha1_init(&s);
		peach_sha1_update(&s, key, key_len);
		peach_sha1_final(&s, hashed);
		key = hashed;
		key_len = 20u;
	}
	for (size_t i = 0; i < 64u; i++) {
		pad[i] = (uint8_t)((i < key_len ? key[i] : 0u) ^ 0x36u);
	}
	peach_sha1_init(&s);
	peach_sha1_update(&s, pad, 64u);
	for (size_t i = 0; i < count; i++) {
		peach_sha1_update(&s, pieces[i], lengths[i]);
	}
	peach_sha1_final(&s, inner);

	for (size_t i = 0; i < 64u; i++) {
		pad[i] ^= (uint8_t)(0x36u ^ 0x5cu);
	}
	peach_sha1_init(&s);
	peach_sha1_update(&s, pad, 64u);
	peach_sha1_update(&s, inner, 20u);
	peach_sha1_final(&s, digest);

	peach_wpa_wipe(pad, sizeof(pad));
	peach_wpa_wipe(inner, sizeof(inner));
	peach_wpa_wipe(hashed, sizeof(hashed));
	peach_wpa_wipe(&s, sizeof(s));
}

/* ---- PBKDF2-HMAC-SHA1 (RFC 8018 / IEEE 802.11-2020 Annex J) & PRF-384 ----------------------------- */

void
peach_wpa_pmk(const uint8_t *pass, size_t pass_len,
              const uint8_t *ssid, size_t ssid_len,
              uint8_t pmk[PEACH_WPA_PMK_LEN])
{
	if (pmk == NULL) {
		return;
	}
	for (unsigned block = 1u; block <= 2u; block++) {
		const uint8_t be_idx[4] = { 0u, 0u, 0u, (uint8_t)block };
		const uint8_t *first_p[2] = { ssid, be_idx };
		const size_t first_l[2] = { ssid_len, 4u };
		uint8_t u[20];
		uint8_t acc[20];

		peach_hmac_sha1(pass, pass_len, first_p, first_l, 2u, u);
		memcpy(acc, u, 20u);
		for (unsigned round = 1u; round < 4096u; round++) {
			const uint8_t *again_p[1] = { u };
			const size_t again_l[1] = { 20u };

			peach_hmac_sha1(pass, pass_len, again_p, again_l, 1u, u);
			for (size_t i = 0; i < 20u; i++) {
				acc[i] ^= u[i];
			}
		}
		memcpy(pmk + 20u * (block - 1u), acc, block == 1u ? 20u : 12u);
		peach_wpa_wipe(u, sizeof(u));
		peach_wpa_wipe(acc, sizeof(acc));
	}
}

static void
peach_wpa_prf(const uint8_t *key, size_t key_len,
              const char *label, const uint8_t *data, size_t data_len,
              uint8_t *out, size_t out_len)
{
	uint8_t zero = 0u;
	uint8_t counter = 0u;
	uint8_t digest[20];
	const uint8_t *pieces[4] = { (const uint8_t *)label, &zero, data, &counter };
	const size_t lengths[4] = { strlen(label), 1u, data_len, 1u };

	for (size_t done = 0; done < out_len; done += 20u, counter++) {
		size_t take = (out_len - done < 20u) ? (out_len - done) : 20u;

		peach_hmac_sha1(key, key_len, pieces, lengths, 4u, digest);
		memcpy(out + done, digest, take);
	}
	peach_wpa_wipe(digest, sizeof(digest));
}

/* ---- AES-128 decryption & RFC 3394 Key Unwrap (FIPS 197, RFC 3394) -------------------------------- */

static const uint8_t peach_aes_sbox[256] = {
	0x63, 0x7c, 0x77, 0x7b, 0xf2, 0x6b, 0x6f, 0xc5, 0x30, 0x01, 0x67, 0x2b, 0xfe, 0xd7, 0xab, 0x76,
	0xca, 0x82, 0xc9, 0x7d, 0xfa, 0x59, 0x47, 0xf0, 0xad, 0xd4, 0xa2, 0xaf, 0x9c, 0xa4, 0x72, 0xc0,
	0xb7, 0xfd, 0x93, 0x26, 0x36, 0x3f, 0xf7, 0xcc, 0x34, 0xa5, 0xe5, 0xf1, 0x71, 0xd8, 0x31, 0x15,
	0x04, 0xc7, 0x23, 0xc3, 0x18, 0x96, 0x05, 0x9a, 0x07, 0x12, 0x80, 0xe2, 0xeb, 0x27, 0xb2, 0x75,
	0x09, 0x83, 0x2c, 0x1a, 0x1b, 0x6e, 0x5a, 0xa0, 0x52, 0x3b, 0xd6, 0xb3, 0x29, 0xe3, 0x2f, 0x84,
	0x53, 0xd1, 0x00, 0xed, 0x20, 0xfc, 0xb1, 0x5b, 0x6a, 0xcb, 0xbe, 0x39, 0x4a, 0x4c, 0x58, 0xcf,
	0xd0, 0xef, 0xaa, 0xfb, 0x43, 0x4d, 0x33, 0x85, 0x45, 0xf9, 0x02, 0x7f, 0x50, 0x3c, 0x9f, 0xa8,
	0x51, 0xa3, 0x40, 0x8f, 0x92, 0x9d, 0x38, 0xf5, 0xbc, 0xb6, 0xda, 0x21, 0x10, 0xff, 0xf3, 0xd2,
	0xcd, 0x0c, 0x13, 0xec, 0x5f, 0x97, 0x44, 0x17, 0xc4, 0xa7, 0x7e, 0x3d, 0x64, 0x5d, 0x19, 0x73,
	0x60, 0x81, 0x4f, 0xdc, 0x22, 0x2a, 0x90, 0x88, 0x46, 0xee, 0xb8, 0x14, 0xde, 0x5e, 0x0b, 0xdb,
	0xe0, 0x32, 0x3a, 0x0a, 0x49, 0x06, 0x24, 0x5c, 0xc2, 0xd3, 0xac, 0x62, 0x91, 0x95, 0xe4, 0x79,
	0xe7, 0xc8, 0x37, 0x6d, 0x8d, 0xd5, 0x4e, 0xa9, 0x6c, 0x56, 0xf4, 0xea, 0x65, 0x7a, 0xae, 0x08,
	0xba, 0x78, 0x25, 0x2e, 0x1c, 0xa6, 0xb4, 0xc6, 0xe8, 0xdd, 0x74, 0x1f, 0x4b, 0xbd, 0x8b, 0x8a,
	0x70, 0x3e, 0xb5, 0x66, 0x48, 0x03, 0xf6, 0x0e, 0x61, 0x35, 0x57, 0xb9, 0x86, 0xc1, 0x1d, 0x9e,
	0xe1, 0xf8, 0x98, 0x11, 0x69, 0xd9, 0x8e, 0x94, 0x9b, 0x1e, 0x87, 0xe9, 0xce, 0x55, 0x28, 0xdf,
	0x8c, 0xa1, 0x89, 0x0d, 0xbf, 0xe6, 0x42, 0x68, 0x41, 0x99, 0x2d, 0x0f, 0xb0, 0x54, 0xbb, 0x16,
};

static const uint8_t peach_aes_inv_sbox[256] = {
	0x52, 0x09, 0x6a, 0xd5, 0x30, 0x36, 0xa5, 0x38, 0xbf, 0x40, 0xa3, 0x9e, 0x81, 0xf3, 0xd7, 0xfb,
	0x7c, 0xe3, 0x39, 0x82, 0x9b, 0x2f, 0xff, 0x87, 0x34, 0x8e, 0x43, 0x44, 0xc4, 0xde, 0xe9, 0xcb,
	0x54, 0x7b, 0x94, 0x32, 0xa6, 0xc2, 0x23, 0x3d, 0xee, 0x4c, 0x95, 0x0b, 0x42, 0xfa, 0xc3, 0x4e,
	0x08, 0x2e, 0xa1, 0x66, 0x28, 0xd9, 0x24, 0xb2, 0x76, 0x5b, 0xa2, 0x49, 0x6d, 0x8b, 0xd1, 0x25,
	0x72, 0xf8, 0xf6, 0x64, 0x86, 0x68, 0x98, 0x16, 0xd4, 0xa4, 0x5c, 0xcc, 0x5d, 0x65, 0xb6, 0x92,
	0x6c, 0x70, 0x48, 0x50, 0xfd, 0xed, 0xb9, 0xda, 0x5e, 0x15, 0x46, 0x57, 0xa7, 0x8d, 0x9d, 0x84,
	0x90, 0xd8, 0xab, 0x00, 0x8c, 0xbc, 0xd3, 0x0a, 0xf7, 0xe4, 0x58, 0x05, 0xb8, 0xb3, 0x45, 0x06,
	0xd0, 0x2c, 0x1e, 0x8f, 0xca, 0x3f, 0x0f, 0x02, 0xc1, 0xaf, 0xbd, 0x03, 0x01, 0x13, 0x8a, 0x6b,
	0x3a, 0x91, 0x11, 0x41, 0x4f, 0x67, 0xdc, 0xea, 0x97, 0xf2, 0xcf, 0xce, 0xf0, 0xb4, 0xe6, 0x73,
	0x96, 0xac, 0x74, 0x22, 0xe7, 0xad, 0x35, 0x85, 0xe2, 0xf9, 0x37, 0xe8, 0x1c, 0x75, 0xdf, 0x6e,
	0x47, 0xf1, 0x1a, 0x71, 0x1d, 0x29, 0xc5, 0x89, 0x6f, 0xb7, 0x62, 0x0e, 0xaa, 0x18, 0xbe, 0x1b,
	0xfc, 0x56, 0x3e, 0x4b, 0xc6, 0xd2, 0x79, 0x20, 0x9a, 0xdb, 0xc0, 0xfe, 0x78, 0xcd, 0x5a, 0xf4,
	0x1f, 0xdd, 0xa8, 0x33, 0x88, 0x07, 0xc7, 0x31, 0xb1, 0x12, 0x10, 0x59, 0x27, 0x80, 0xec, 0x5f,
	0x60, 0x51, 0x7f, 0xa9, 0x19, 0xb5, 0x4a, 0x0d, 0x2d, 0xe5, 0x7a, 0x9f, 0x93, 0xc9, 0x9c, 0xef,
	0xa0, 0xe0, 0x3b, 0x4d, 0xae, 0x2a, 0xf5, 0xb0, 0xc8, 0xeb, 0xbb, 0x3c, 0x83, 0x53, 0x99, 0x61,
	0x17, 0x2b, 0x04, 0x7e, 0xba, 0x77, 0xd6, 0x26, 0xe1, 0x69, 0x14, 0x63, 0x55, 0x21, 0x0c, 0x7d,
};

static uint8_t
peach_gf_mul(uint8_t a, uint8_t b)
{
	uint8_t product = 0u;

	for (; b != 0u; b >>= 1) {
		if ((b & 1u) != 0u) {
			product ^= a;
		}
		a = (uint8_t)((a << 1) ^ ((a & 0x80u) != 0u ? 0x1bu : 0x00u));
	}
	return (product);
}

static void
peach_aes_expand_key(const uint8_t key[16], uint8_t rk[176])
{
	uint8_t rcon = 1u;

	memcpy(rk, key, 16u);
	for (unsigned i = 16u; i < 176u; i += 4u) {
		uint8_t word[4];

		memcpy(word, rk + i - 4u, 4u);
		if ((i % 16u) == 0u) {
			uint8_t first = word[0];

			word[0] = peach_aes_sbox[word[1]] ^ rcon;
			word[1] = peach_aes_sbox[word[2]];
			word[2] = peach_aes_sbox[word[3]];
			word[3] = peach_aes_sbox[first];
			rcon = peach_gf_mul(rcon, 2u);
		}
		for (unsigned j = 0; j < 4u; j++) {
			rk[i + j] = rk[i - 16u + j] ^ word[j];
		}
	}
}

static void
peach_aes_decrypt_block(const uint8_t rk[176], uint8_t s[16])
{
	for (unsigned i = 0; i < 16u; i++) {
		s[i] ^= rk[160u + i];
	}
	for (int round = 9; round >= 0; round--) {
		uint8_t t[16];

		for (unsigned c = 0; c < 4u; c++) {
			for (unsigned r = 0; r < 4u; r++) {
				t[4u * ((c + r) % 4u) + r] = peach_aes_inv_sbox[s[4u * c + r]];
			}
		}
		for (unsigned i = 0; i < 16u; i++) {
			t[i] ^= rk[16u * (unsigned)round + i];
		}
		if (round == 0) {
			memcpy(s, t, 16u);
			peach_wpa_wipe(t, sizeof(t));
			break;
		}
		for (unsigned c = 0; c < 4u; c++) {
			const uint8_t *a = t + 4u * c;

			s[4u * c + 0u] = peach_gf_mul(a[0], 14u) ^ peach_gf_mul(a[1], 11u) ^
			                 peach_gf_mul(a[2], 13u) ^ peach_gf_mul(a[3], 9u);
			s[4u * c + 1u] = peach_gf_mul(a[0], 9u)  ^ peach_gf_mul(a[1], 14u) ^
			                 peach_gf_mul(a[2], 11u) ^ peach_gf_mul(a[3], 13u);
			s[4u * c + 2u] = peach_gf_mul(a[0], 13u) ^ peach_gf_mul(a[1], 9u) ^
			                 peach_gf_mul(a[2], 14u) ^ peach_gf_mul(a[3], 11u);
			s[4u * c + 3u] = peach_gf_mul(a[0], 11u) ^ peach_gf_mul(a[1], 13u) ^
			                 peach_gf_mul(a[2], 9u)  ^ peach_gf_mul(a[3], 14u);
		}
		peach_wpa_wipe(t, sizeof(t));
	}
}

static int
peach_aes_unwrap(const uint8_t kek[16], const uint8_t *wrapped, size_t len, uint8_t *plain)
{
	size_t n;
	uint8_t rk[176];
	uint8_t a[8];
	uint8_t block[16];
	unsigned diff = 0u;

	if ((len % 8u) != 0u || len < 24u) {
		return (-1);
	}
	n = (len / 8u) - 1u;
	peach_aes_expand_key(kek, rk);
	memcpy(a, wrapped, 8u);
	memcpy(plain, wrapped + 8u, 8u * n);
	for (int j = 5; j >= 0; j--) {
		for (size_t i = n; i >= 1u; i--) {
			uint64_t t = (uint64_t)n * (uint64_t)j + (uint64_t)i;

			memcpy(block, a, 8u);
			for (unsigned k = 0; k < 8u; k++) {
				block[7u - k] ^= (uint8_t)(t >> (8u * k));
			}
			memcpy(block + 8u, plain + 8u * (i - 1u), 8u);
			peach_aes_decrypt_block(rk, block);
			memcpy(a, block, 8u);
			memcpy(plain + 8u * (i - 1u), block + 8u, 8u);
		}
	}
	for (unsigned i = 0; i < 8u; i++) {
		diff |= (unsigned)(a[i] ^ 0xa6u);
	}
	peach_wpa_wipe(rk, sizeof(rk));
	peach_wpa_wipe(block, sizeof(block));
	peach_wpa_wipe(a, sizeof(a));
	return (diff == 0u ? 0 : -1);
}

/* ---- EAPOL-Key handshake (IEEE 802.11-2020 12.7.6, 12.7.7) ---------------------------------------- */

#define PEACH_AT_KIND          4u
#define PEACH_AT_INFO          5u
#define PEACH_AT_REPLAY        9u
#define PEACH_AT_NONCE         17u
#define PEACH_AT_RSC           65u
#define PEACH_AT_MIC           81u
#define PEACH_AT_DATA_LEN      97u
#define PEACH_AT_DATA          99u
#define PEACH_MSG_MAX          640u

#define PEACH_INFO_VERSION     0x0007u
#define PEACH_INFO_PAIRWISE    0x0008u
#define PEACH_INFO_INSTALL     0x0040u
#define PEACH_INFO_ACK         0x0080u
#define PEACH_INFO_MIC         0x0100u
#define PEACH_INFO_SECURE      0x0200u
#define PEACH_INFO_ENCRYPTED   0x1000u

static uint64_t
peach_wpa_get_le64(const uint8_t p[8])
{
	return ((uint64_t)p[0] |
	        ((uint64_t)p[1] << 8) |
	        ((uint64_t)p[2] << 16) |
	        ((uint64_t)p[3] << 24) |
	        ((uint64_t)p[4] << 32) |
	        ((uint64_t)p[5] << 40) |
	        ((uint64_t)p[6] << 48) |
	        ((uint64_t)p[7] << 56));
}

static void
peach_wpa_mic(const uint8_t kck[16], const uint8_t *msg, size_t len, uint8_t mic[16])
{
	const uint8_t zeros[16] = { 0 };
	const uint8_t *pieces[3] = { msg, zeros, msg + PEACH_AT_MIC + 16u };
	const size_t lengths[3] = { PEACH_AT_MIC, 16u, len - PEACH_AT_MIC - 16u };
	uint8_t digest[20];

	peach_hmac_sha1(kck, 16u, pieces, lengths, 3u, digest);
	memcpy(mic, digest, 16u);
	peach_wpa_wipe(digest, sizeof(digest));
}

static void
peach_wpa_derive_ptk(const struct peach_wpa_ctx *ctx,
                     const uint8_t anonce[32],
                     uint8_t out[PEACH_WPA_PTK_LEN])
{
	uint8_t data[76];
	bool spa_first = memcmp(ctx->spa, ctx->aa, 6u) < 0;
	bool snonce_first = memcmp(ctx->snonce, anonce, 32u) < 0;

	memcpy(data,      spa_first ? ctx->spa : ctx->aa, 6u);
	memcpy(data + 6,  spa_first ? ctx->aa : ctx->spa, 6u);
	memcpy(data + 12, snonce_first ? ctx->snonce : anonce, 32u);
	memcpy(data + 44, snonce_first ? anonce : ctx->snonce, 32u);
	peach_wpa_prf(ctx->pmk, PEACH_WPA_PMK_LEN, "Pairwise key expansion",
	              data, sizeof(data), out, PEACH_WPA_PTK_LEN);
	peach_wpa_wipe(data, sizeof(data));
}

static void
peach_wpa_build_reply(const uint8_t kck[16], const uint8_t *in_msg,
                      uint16_t info, const uint8_t *nonce,
                      const uint8_t *key_data, size_t key_data_len,
                      uint8_t *reply, size_t *reply_len)
{
	size_t total = PEACH_AT_DATA + key_data_len;

	memset(reply, 0, total);
	reply[0] = in_msg[0];
	reply[1] = 3u;
	reply[2] = (uint8_t)((total - 4u) >> 8);
	reply[3] = (uint8_t)(total - 4u);
	reply[PEACH_AT_KIND] = 2u;
	reply[PEACH_AT_INFO] = (uint8_t)(info >> 8);
	reply[PEACH_AT_INFO + 1u] = (uint8_t)info;
	memcpy(reply + PEACH_AT_REPLAY, in_msg + PEACH_AT_REPLAY, 8u);
	if (nonce != NULL) {
		memcpy(reply + PEACH_AT_NONCE, nonce, 32u);
	}
	reply[PEACH_AT_DATA_LEN] = (uint8_t)(key_data_len >> 8);
	reply[PEACH_AT_DATA_LEN + 1u] = (uint8_t)key_data_len;
	if (key_data_len != 0u) {
		memcpy(reply + PEACH_AT_DATA, key_data, key_data_len);
	}
	peach_wpa_mic(kck, reply, total, reply + PEACH_AT_MIC);
	*reply_len = total;
}

static const uint8_t *
peach_wpa_find_kde(const struct peach_wpa_ctx *ctx, const uint8_t *data, size_t len,
                   bool (*match)(const struct peach_wpa_ctx *, const uint8_t *))
{
	size_t at = 0u;

	while (at + 2u <= len) {
		uint8_t id = data[at];
		uint8_t elen = data[at + 1u];

		if (id == 0xddu && elen == 0u) {
			break;
		}
		if (at + 2u + (size_t)elen > len) {
			break;
		}
		if (match(ctx, data + at)) {
			return (data + at);
		}
		at += 2u + (size_t)elen;
	}
	return (NULL);
}

static bool
peach_wpa_is_rsn_ie(const struct peach_wpa_ctx *ctx, const uint8_t *e)
{
	(void)ctx;
	return (e[0] == 48u);
}

static bool
peach_wpa_is_gtk_kde(const struct peach_wpa_ctx *ctx, const uint8_t *e)
{
	uint8_t want;

	if (ctx->group_cipher == PEACH_WPA_CIPHER_TKIP) {
		want = 32u;
	} else if (ctx->group_cipher == PEACH_WPA_CIPHER_CCMP) {
		want = 16u;
	} else {
		return (false);
	}
	return (e[0] == 0xddu &&
	        e[1] == (uint8_t)(6u + want) &&
	        e[2] == 0x00u && e[3] == 0x0fu && e[4] == 0xacu &&
	        e[5] == 1u &&
	        (e[6] & 3u) != 0u);
}

void
peach_wpa_begin(struct peach_wpa_ctx *ctx,
                const uint8_t pmk[PEACH_WPA_PMK_LEN],
                const uint8_t sta_mac[6],
                const uint8_t ap_mac[6],
                const uint8_t *our_rsn_ie, size_t our_rsn_len,
                const uint8_t *ap_rsn_ie, size_t ap_rsn_len,
                uint32_t group_cipher,
                const uint8_t snonce[32])
{
	if (ctx == NULL) {
		return;
	}
	peach_wpa_wipe(ctx, sizeof(*ctx));
	if (pmk != NULL) {
		memcpy(ctx->pmk, pmk, PEACH_WPA_PMK_LEN);
	}
	if (sta_mac != NULL) {
		memcpy(ctx->spa, sta_mac, 6u);
	}
	if (ap_mac != NULL) {
		memcpy(ctx->aa, ap_mac, 6u);
	}
	if (snonce != NULL) {
		memcpy(ctx->snonce, snonce, 32u);
	}
	if (our_rsn_ie != NULL && our_rsn_len > 0u && our_rsn_len <= PEACH_WPA_RSN_MAX) {
		memcpy(ctx->our_rsn, our_rsn_ie, our_rsn_len);
		ctx->our_rsn_len = (uint16_t)our_rsn_len;
	}
	if (ap_rsn_ie != NULL && ap_rsn_len > 0u && ap_rsn_len <= PEACH_WPA_RSN_MAX) {
		memcpy(ctx->ap_rsn, ap_rsn_ie, ap_rsn_len);
		ctx->ap_rsn_len = (uint16_t)ap_rsn_len;
	}
	ctx->group_cipher = group_cipher;
}

int
peach_wpa_rx_eapol(struct peach_wpa_ctx *ctx,
                   const uint8_t *eapol, size_t eapol_len,
                   uint8_t *reply_out, size_t reply_cap,
                   size_t *reply_len_out,
                   struct peach_wpa_keys *keys_out)
{
	uint8_t mic[16];
	uint8_t data[PEACH_MSG_MAX];
	uint8_t cand_ptk[PEACH_WPA_PTK_LEN];
	uint8_t group[PEACH_WPA_GTK_MAX];
	const uint8_t *kck;
	const uint8_t *kek;
	const uint8_t *rsn;
	const uint8_t *kde;
	size_t body;
	size_t msg_len;
	size_t data_len;
	uint16_t info;
	unsigned diff = 0u;
	unsigned changed = 0u;
	uint8_t group_len;
	uint8_t group_idx;
	bool first;
	bool fresh;
	int rc = PEACH_WPA_ERR_MALFORMED;

	if (reply_len_out != NULL) {
		*reply_len_out = 0u;
	}
	if (keys_out != NULL) {
		memset(keys_out, 0, sizeof(*keys_out));
	}
	if (ctx == NULL || eapol == NULL || reply_out == NULL || reply_len_out == NULL) {
		return (PEACH_WPA_ERR_MALFORMED);
	}
	if (eapol_len < 4u || eapol[1] != 3u) {
		return (PEACH_WPA_ERR_IGNORED);
	}
	body = ((size_t)eapol[2] << 8) | (size_t)eapol[3];
	if (eapol_len < PEACH_AT_DATA ||
	    4u + body > eapol_len ||
	    4u + body < PEACH_AT_DATA ||
	    4u + body > PEACH_MSG_MAX) {
		return (PEACH_WPA_ERR_MALFORMED);
	}
	msg_len = 4u + body;
	if (eapol[PEACH_AT_KIND] != 2u) {
		return (PEACH_WPA_ERR_MALFORMED);
	}
	info = (uint16_t)(((uint16_t)eapol[PEACH_AT_INFO] << 8) | eapol[PEACH_AT_INFO + 1u]);
	if ((info & PEACH_INFO_VERSION) != 2u) {
		return (PEACH_WPA_ERR_MALFORMED);
	}
	data_len = ((size_t)eapol[PEACH_AT_DATA_LEN] << 8) | (size_t)eapol[PEACH_AT_DATA_LEN + 1u];
	if (PEACH_AT_DATA + data_len > msg_len) {
		return (PEACH_WPA_ERR_MALFORMED);
	}

	/*
	 * Message 1 (Pairwise=1, Ack=1, MIC=0):
	 * Once a signed M3 has been verified (replay_valid / pairwise_done), an
	 * unsigned M1 is ignored so an attacker cannot clobber the established PTK.
	 * Before M3, derive a temporary PTK (TPTK) to sign M2; M3 later verifies
	 * using a candidate PTK derived from M3's own ANonce so a forged M1 between
	 * genuine M1 and genuine M3 cannot break the genuine handshake.
	 */
	if ((info & (PEACH_INFO_PAIRWISE | PEACH_INFO_ACK | PEACH_INFO_MIC)) ==
	    (PEACH_INFO_PAIRWISE | PEACH_INFO_ACK)) {
		if ((info & (PEACH_INFO_INSTALL | PEACH_INFO_SECURE)) != 0u) {
			return (PEACH_WPA_ERR_MALFORMED);
		}
		if (ctx->replay_valid || ctx->pairwise_done) {
			return (PEACH_WPA_ERR_IGNORED);
		}
		if (PEACH_AT_DATA + (size_t)ctx->our_rsn_len > reply_cap) {
			return (PEACH_WPA_ERR_MALFORMED);
		}
		peach_wpa_derive_ptk(ctx, eapol + PEACH_AT_NONCE, cand_ptk);
		memcpy(ctx->tptk, cand_ptk, PEACH_WPA_PTK_LEN);
		peach_wpa_build_reply(cand_ptk, eapol,
		                      (uint16_t)(2u | PEACH_INFO_PAIRWISE | PEACH_INFO_MIC),
		                      ctx->snonce, ctx->our_rsn, ctx->our_rsn_len,
		                      reply_out, reply_len_out);
		peach_wpa_wipe(cand_ptk, sizeof(cand_ptk));
		ctx->m1_seen = true;
		return (PEACH_WPA_OK);
	}

	/* All other handled messages from Authenticator must carry MIC + Ack. */
	if ((info & PEACH_INFO_MIC) == 0u || (info & PEACH_INFO_ACK) == 0u) {
		return (PEACH_WPA_ERR_IGNORED);
	}

	first = ((info & PEACH_INFO_PAIRWISE) != 0u) && !ctx->pairwise_done;
	if (first && !ctx->m1_seen) {
		return (PEACH_WPA_ERR_STATE);
	}
	if (!first && !ctx->pairwise_done) {
		return (PEACH_WPA_ERR_STATE);
	}

	memset(data, 0, sizeof(data));
	memset(cand_ptk, 0, sizeof(cand_ptk));
	memset(group, 0, sizeof(group));
	memset(mic, 0, sizeof(mic));

	if (first) {
		peach_wpa_derive_ptk(ctx, eapol + PEACH_AT_NONCE, cand_ptk);
		kck = cand_ptk;
		kek = cand_ptk + 16u;
	} else {
		kck = ctx->ptk;
		kek = ctx->ptk + 16u;
	}

	/* Constant-time MIC check */
	peach_wpa_mic(kck, eapol, msg_len, mic);
	for (size_t i = 0; i < 16u; i++) {
		diff |= (unsigned)(mic[i] ^ eapol[PEACH_AT_MIC + i]);
	}
	if (diff != 0u) {
		rc = PEACH_WPA_ERR_MIC;
		goto out;
	}

	/* Replay counter must strictly advance */
	if (ctx->replay_valid && memcmp(eapol + PEACH_AT_REPLAY, ctx->replay, 8u) <= 0) {
		rc = PEACH_WPA_ERR_REPLAY;
		goto out;
	}

	/* Retransmitted M3 must match proven ANonce */
	if ((info & PEACH_INFO_PAIRWISE) != 0u && !first &&
	    memcmp(eapol + PEACH_AT_NONCE, ctx->anonce, 32u) != 0) {
		rc = PEACH_WPA_ERR_NONCE;
		goto out;
	}

	/* Unwrap encrypted Key Data (RFC 3394) */
	if ((info & PEACH_INFO_ENCRYPTED) == 0u ||
	    data_len < 24u || (data_len % 8u) != 0u ||
	    data_len - 8u > sizeof(data) ||
	    peach_aes_unwrap(kek, eapol + PEACH_AT_DATA, data_len, data) != 0) {
		rc = PEACH_WPA_ERR_UNWRAP;
		goto out;
	}

	/* M3 RSN IE downgrade check against AP beacon RSN IE */
	if ((info & PEACH_INFO_PAIRWISE) != 0u) {
		rsn = peach_wpa_find_kde(ctx, data, data_len - 8u, peach_wpa_is_rsn_ie);
		if (ctx->ap_rsn_len == 0u || rsn == NULL ||
		    (size_t)(2u + (unsigned)rsn[1]) != (size_t)ctx->ap_rsn_len ||
		    memcmp(rsn, ctx->ap_rsn, ctx->ap_rsn_len) != 0) {
			rc = PEACH_WPA_ERR_RSN;
			goto out;
		}
	}

	/* Extract GTK KDE */
	kde = peach_wpa_find_kde(ctx, data, data_len - 8u, peach_wpa_is_gtk_kde);
	if (kde == NULL) {
		rc = PEACH_WPA_ERR_NO_GTK;
		goto out;
	}

	if (reply_cap < PEACH_AT_DATA) {
		rc = PEACH_WPA_ERR_MALFORMED;
		goto out;
	}

	/*
	 * TKIP GTK on the wire is AP-oriented (16B enc + 8B AP-TX/STA-RX MIC +
	 * 8B AP-RX/STA-TX MIC). Swap Michael halves so WMI_VDEV_INSTALL_KEY
	 * receives 16B enc + 8B STA-TX MIC + 8B STA-RX MIC.
	 */
	group_len = (uint8_t)(kde[1] - 6u);
	group_idx = (uint8_t)(kde[6] & 3u);
	memcpy(group, kde + 8u, 16u);
	if (group_len == 32u) {
		memcpy(group + 16u, kde + 8u + 24u, 8u);
		memcpy(group + 24u, kde + 8u + 16u, 8u);
	}

	/* Commit verified pairwise keys on first M3 and wipe PMK/TPTK */
	if (first) {
		memcpy(ctx->ptk, cand_ptk, PEACH_WPA_PTK_LEN);
		memcpy(ctx->anonce, eapol + PEACH_AT_NONCE, 32u);
		ctx->pairwise_done = true;
		peach_wpa_wipe(ctx->pmk, sizeof(ctx->pmk));
		peach_wpa_wipe(ctx->tptk, sizeof(ctx->tptk));
	}

	/* Only update/install GTK if key, length, or index actually changed (KRACK defense) */
	for (size_t i = 0; i < PEACH_WPA_GTK_MAX; i++) {
		changed |= (unsigned)(group[i] ^ ctx->gtk[i]);
	}
	fresh = (changed != 0u) || (group_len != ctx->gtk_len) || (group_idx != ctx->gtk_idx);
	if (fresh) {
		memcpy(ctx->gtk, group, PEACH_WPA_GTK_MAX);
		ctx->gtk_len = group_len;
		ctx->gtk_idx = group_idx;
		ctx->gtk_rsc = peach_wpa_get_le64(eapol + PEACH_AT_RSC);
	}

	memcpy(ctx->replay, eapol + PEACH_AT_REPLAY, 8u);
	ctx->replay_valid = true;

	/* Build M4 (pairwise) or Group M2 (group rekey) */
	if ((info & PEACH_INFO_PAIRWISE) != 0u) {
		peach_wpa_build_reply(ctx->ptk, eapol,
		                      (uint16_t)(2u | PEACH_INFO_PAIRWISE | PEACH_INFO_MIC | PEACH_INFO_SECURE),
		                      NULL, NULL, 0u, reply_out, reply_len_out);
	} else {
		peach_wpa_build_reply(ctx->ptk, eapol,
		                      (uint16_t)(2u | PEACH_INFO_MIC | PEACH_INFO_SECURE),
		                      NULL, NULL, 0u, reply_out, reply_len_out);
	}

	if (keys_out != NULL) {
		if (first) {
			keys_out->set_ptk = true;
			memcpy(keys_out->ptk, ctx->ptk + 32u, 16u);
		}
		if (fresh) {
			keys_out->set_gtk = true;
			keys_out->gtk_cipher = ctx->group_cipher;
			keys_out->gtk_idx = ctx->gtk_idx;
			memcpy(keys_out->gtk, ctx->gtk, PEACH_WPA_GTK_MAX);
			keys_out->gtk_len = ctx->gtk_len;
			keys_out->gtk_rsc = ctx->gtk_rsc;
		}
		keys_out->authorized = ctx->pairwise_done;
	}
	rc = PEACH_WPA_OK;

out:
	peach_wpa_wipe(data, sizeof(data));
	peach_wpa_wipe(cand_ptk, sizeof(cand_ptk));
	peach_wpa_wipe(group, sizeof(group));
	peach_wpa_wipe(mic, sizeof(mic));
	return (rc);
}
