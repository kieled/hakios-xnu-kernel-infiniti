/*
 * Pure-C WPA2-PSK (RSN / AKM-PSK, Key Descriptor Version 2) 4-way handshake
 * and Group Key handshake for Qualcomm WCN7861 (Peach).
 *
 * Ported from HakiOS kernel/lx/src/lx_wpa.{c,h} with peach_wpa_* symbols and
 * zero external crypto or XNU dependencies (builds identically in bsd/dev/board/
 * and standalone host clang).
 *
 * Implements:
 *   - PBKDF2-HMAC-SHA1 (4096 iterations, 32-byte PMK)
 *   - PRF-384 with sorted MAC/nonce ordering ("Pairwise key expansion")
 *   - TPTK defense against forged M1 (mid-handshake and post-handshake)
 *   - M3 RSN IE downgrade verification against AP beacon RSN IE
 *   - RFC 3394 AES-128 Key Unwrap for GTK KDE extraction
 *   - TKIP Michael TX/RX key swap for STA (wire [24..31] -> TX [16..23],
 *     wire [16..23] -> RX [24..31]) matching WMI_VDEV_INSTALL_KEY
 *   - KRACK-safe retransmission handling (never reinstalls PTK or unchanged GTK)
 *   - Group Key M1 -> M2 rekey handling after authorized
 *   - Constant-time MIC comparison and volatile secret wiping
 */
#ifndef _HAKIOS_BOARD_PEACH_WPA_H
#define _HAKIOS_BOARD_PEACH_WPA_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PEACH_WPA_CIPHER_NONE   0u
#define PEACH_WPA_CIPHER_TKIP   2u
#define PEACH_WPA_CIPHER_CCMP   4u

#define PEACH_WPA_PMK_LEN       32u
#define PEACH_WPA_PTK_LEN       48u
#define PEACH_WPA_GTK_MAX       32u
#define PEACH_WPA_EAPOL_MAX     256u
#define PEACH_WPA_RSN_MAX       257u

/* Return codes from peach_wpa_rx_eapol() */
enum {
	PEACH_WPA_OK            =  0,  /* valid frame handled (check *reply_len_out and keys_out) */
	PEACH_WPA_ERR_IGNORED   = -1,  /* non-key EAPOL, post-handshake M1, or frame not for STA */
	PEACH_WPA_ERR_MALFORMED = -2,  /* truncated, bad descriptor/version, overflow, small reply_cap */
	PEACH_WPA_ERR_STATE     = -3,  /* M3 before M1, or group key message before pairwise done */
	PEACH_WPA_ERR_MIC       = -4,  /* MIC verification failed (wrong passphrase or forged) */
	PEACH_WPA_ERR_REPLAY    = -5,  /* replay counter did not strictly advance */
	PEACH_WPA_ERR_UNWRAP    = -6,  /* RFC 3394 AES-128 Key Unwrap failed */
	PEACH_WPA_ERR_RSN       = -7,  /* M3 RSN IE mismatch / downgrade vs AP beacon RSN IE */
	PEACH_WPA_ERR_NO_GTK    = -8,  /* missing or invalid GTK KDE */
	PEACH_WPA_ERR_NONCE     = -9,  /* retransmitted M3 carried a different ANonce */
};

struct peach_wpa_keys {
	bool     set_ptk;
	uint8_t  ptk[16];                   /* CCMP TK (PTK bytes 32..47) */
	bool     set_gtk;
	uint32_t gtk_cipher;                /* PEACH_WPA_CIPHER_CCMP or PEACH_WPA_CIPHER_TKIP */
	uint8_t  gtk_idx;                   /* 1..3 */
	uint8_t  gtk[PEACH_WPA_GTK_MAX];    /* 16B CCMP, or 32B TKIP (enc + TX MIC + RX MIC) */
	uint8_t  gtk_len;                   /* 16 or 32 */
	uint64_t gtk_rsc;                   /* little-endian 64-bit Key RSC */
	bool     authorized;                /* true once pairwise 4-way handshake has completed */
};

struct peach_wpa_ctx {
	uint8_t  pmk[PEACH_WPA_PMK_LEN];    /* wiped once M3 proves PTK */
	uint8_t  aa[6];                     /* AP BSSID (Authenticator Address) */
	uint8_t  spa[6];                    /* STA MAC (Supplicant Address) */
	uint8_t  snonce[32];                /* Supplicant Nonce */
	uint8_t  anonce[32];                /* Proven Authenticator Nonce from M3 */
	uint8_t  tptk[PEACH_WPA_PTK_LEN];   /* Temporary PTK from M1 (KCK|KEK|TK), wiped on M3 */
	uint8_t  ptk[PEACH_WPA_PTK_LEN];    /* Proven PTK from M3 (KCK|KEK|TK) */
	uint8_t  replay[8];                 /* Last accepted big-endian replay counter */
	uint8_t  our_rsn[PEACH_WPA_RSN_MAX];/* STA RSN IE from Assoc Req (sent in M2) */
	uint16_t our_rsn_len;
	uint8_t  ap_rsn[PEACH_WPA_RSN_MAX]; /* AP beacon RSN IE (verified in M3) */
	uint16_t ap_rsn_len;
	uint32_t group_cipher;              /* PEACH_WPA_CIPHER_CCMP or PEACH_WPA_CIPHER_TKIP */
	uint8_t  gtk[PEACH_WPA_GTK_MAX];    /* Active GTK */
	uint8_t  gtk_len;
	uint8_t  gtk_idx;
	uint64_t gtk_rsc;
	bool     m1_seen;
	bool     pairwise_done;
	bool     replay_valid;
};

void peach_wpa_wipe(void *p, size_t len);

void peach_wpa_pmk(const uint8_t *pass, size_t pass_len,
                   const uint8_t *ssid, size_t ssid_len,
                   uint8_t pmk[PEACH_WPA_PMK_LEN]);

void peach_wpa_begin(struct peach_wpa_ctx *ctx,
                     const uint8_t pmk[PEACH_WPA_PMK_LEN],
                     const uint8_t sta_mac[6],
                     const uint8_t ap_mac[6],
                     const uint8_t *our_rsn_ie, size_t our_rsn_len,
                     const uint8_t *ap_rsn_ie, size_t ap_rsn_len,
                     uint32_t group_cipher,
                     const uint8_t snonce[32]);

int peach_wpa_rx_eapol(struct peach_wpa_ctx *ctx,
                       const uint8_t *eapol, size_t eapol_len,
                       uint8_t *reply_out, size_t reply_cap,
                       size_t *reply_len_out,
                       struct peach_wpa_keys *keys_out);

#endif /* _HAKIOS_BOARD_PEACH_WPA_H */
