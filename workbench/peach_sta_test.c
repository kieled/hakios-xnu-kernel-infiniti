/*
 * Host end-to-end tests for WCN7861 Peach v2 Station (peach_sta.c) linked
 * directly with REAL peach_ce.c + peach_wmi.c + peach_dp.c + peach_wpa.c
 * against a simulated WCN7861 firmware + AP (including real WPA2-PSK crypto).
 *
 * Scenarios (one per process, matching workbench/run.sh & host-test.sh):
 *   1) early_en0_and_mac
 *   2) pcie5_scan_only_bench
 *   3) open_join_tx_rx_ba_leave
 *   4) wpa2_join_m4_barrier_rekey_kickout
 *   5) bad_passphrase_and_quiesce_nolock
 *   6) mhi_poll_events_abort
 *   7) pcie_wifi_stop_bisect
 */
#include <assert.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "fakekernel.h"
#define KERNEL 1
#include <sys/board/input.h>
#include <sys/board/net.h>
#include <sys/board/sta.h>

#include "board/peach.h"
#include "board/peach_hw.h"
#include "board/peach_dp.h"
#include "board/peach_wpa.h"

static volatile bool g_fake_backlight_off;
bool hakios_backlight_is_off(void) { return g_fake_backlight_off; }

/* ---- Test assertions & logging -------------------------------------------------------------------- */

static int g_failures;

#define CHECK(cond, ...) do { \
	if (!(cond)) { \
		g_failures++; \
		fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
		fprintf(stderr, __VA_ARGS__); \
		fputc('\n', stderr); \
	} \
} while (0)

#define WAIT_FOR(cond, ms) do { \
	for (int _w = 0; !(cond) && _w < (ms); _w += 2) \
		usleep(2000); \
} while (0)

void
hakios_pcie_say(const char *fmt, ...)
{
	char line[512];
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(line, sizeof(line), fmt, ap);
	va_end(ap);
	for (size_t i = 0; line[i] != '\0'; i++)
		loader_log_putc(line[i]);
}

/* ---- Fake mbuf & HakiOS net.h / sta.h / wifi.c mocks ---------------------------------------------- */

struct fake_mbuf {
	const uint8_t *data;
	size_t         length;
};

errno_t
mbuf_copydata(mbuf_t packet, size_t offset, size_t length, void *to)
{
	if (!packet || offset + length > packet->length)
		return EINVAL;
	memcpy(to, packet->data + offset, length);
	return 0;
}

static pthread_mutex_t g_mock_lock = PTHREAD_MUTEX_INITIALIZER;
static unsigned g_net_attach_calls;
static const struct hakios_net_link *g_net_link;
static bool g_net_link_up;
static unsigned g_net_link_up_events;
static unsigned g_net_link_down_events;
static unsigned g_net_rx_count;
static uint8_t g_net_last_rx[HAKIOS_NET_FRAME_MAX];
static size_t g_net_last_rx_len;

bool
hakios_net_attach(const struct hakios_net_link *link)
{
	pthread_mutex_lock(&g_mock_lock);
	g_net_attach_calls++;
	g_net_link = link;
	g_net_link_up = link ? link->up : false;
	pthread_mutex_unlock(&g_mock_lock);
	return true;
}

void
hakios_net_input(const uint8_t *frame, size_t length)
{
	pthread_mutex_lock(&g_mock_lock);
	__atomic_fetch_add(&g_net_rx_count, 1u, __ATOMIC_ACQ_REL);
	if (length <= sizeof(g_net_last_rx)) {
		memcpy(g_net_last_rx, frame, length);
		g_net_last_rx_len = length;
	}
	pthread_mutex_unlock(&g_mock_lock);
}

void
hakios_net_link_state(bool up)
{
	pthread_mutex_lock(&g_mock_lock);
	g_net_link_up = up;
	if (up)
		g_net_link_up_events++;
	else
		g_net_link_down_events++;
	pthread_mutex_unlock(&g_mock_lock);
}

static const struct hakios_sta_ops *g_sta_ops;
static unsigned g_sta_attach_calls;
static unsigned g_sta_detach_calls;
static unsigned g_sta_lost_calls;
static int g_sta_lost_err;
static unsigned g_sta_standing_calls;
static struct hakios_sta_join g_sta_standing_req;
static volatile bool g_scan_should_abort;

bool
hakios_sta_scan_should_abort(void)
{
	return __atomic_load_n(&g_scan_should_abort, __ATOMIC_ACQUIRE);
}

void
hakios_sta_attach(const struct hakios_sta_ops *ops)
{
	pthread_mutex_lock(&g_mock_lock);
	if (ops) {
		g_sta_attach_calls++;
		g_sta_ops = ops;
	} else {
		g_sta_detach_calls++;
		g_sta_ops = NULL;
	}
	pthread_mutex_unlock(&g_mock_lock);
}

void
hakios_sta_lost(int error)
{
	pthread_mutex_lock(&g_mock_lock);
	g_sta_lost_calls++;
	g_sta_lost_err = error;
	pthread_mutex_unlock(&g_mock_lock);
}

int
hakios_sta_ask_join_standing(const struct hakios_sta_join *what)
{
	pthread_mutex_lock(&g_mock_lock);
	g_sta_standing_calls++;
	if (what)
		g_sta_standing_req = *what;
	pthread_mutex_unlock(&g_mock_lock);
	return 0;
}

static bool g_have_wifi_mac;
static uint8_t g_wifi_mac[6];
static bool g_have_wlfw_mac;
static uint8_t g_wlfw_mac[6];
static bool g_have_wifi_net;
static char g_wifi_net_ssid[33];
static char g_wifi_net_pass[65];
static bool g_mhi_alive = true;
static bool g_mhi_poll_ok = true;
static uint32_t g_mhi_ee = 2u;
static uint32_t g_mhi_state = 2u;
static unsigned g_mhi_poll_calls;
static unsigned g_mhi_poll_fail_after;
static unsigned g_thread_named_peach;
static bool g_force_wake_ret = true;
static unsigned g_force_wake_on_calls;
static unsigned g_force_wake_off_calls;
static bool g_force_wake_held;
static uint32_t g_aspm_mode;
static unsigned g_force_wake_unpin_calls;
static unsigned g_wake_sync_calls;
static unsigned g_wake_put_calls;
static unsigned g_wake_release_idle_calls;
static bool g_sn4_active = true;
static unsigned g_sn4_active_calls;
static unsigned g_sn4_idle_calls;

bool
hakios_wifi_radio_address(uint8_t *address)
{
	if (!g_have_wifi_mac)
		return false;
	memcpy(address, g_wifi_mac, 6u);
	return true;
}

bool
hakios_wifi_network(uint8_t *name, unsigned *name_length, uint8_t *passphrase, unsigned *passphrase_length)
{
	size_t nlen, plen;

	if (!g_have_wifi_net)
		return false;
	nlen = strlen(g_wifi_net_ssid);
	plen = strlen(g_wifi_net_pass);
	if (nlen > *name_length || plen > *passphrase_length)
		return false;
	memcpy(name, g_wifi_net_ssid, nlen);
	memcpy(passphrase, g_wifi_net_pass, plen);
	*name_length = (unsigned)nlen;
	*passphrase_length = (unsigned)plen;
	return true;
}

bool
peach_wlfw_get_mac(uint8_t mac[6])
{
	if (!g_have_wlfw_mac)
		return false;
	memcpy(mac, g_wlfw_mac, 6u);
	return true;
}

bool
peach_mhi_check_alive(void)
{
	return __atomic_load_n(&g_mhi_alive, __ATOMIC_ACQUIRE);
}

bool
peach_mhi_poll_events(void)
{
	unsigned n = __atomic_add_fetch(&g_mhi_poll_calls, 1u, __ATOMIC_RELAXED);
	unsigned fail_at = __atomic_load_n(&g_mhi_poll_fail_after, __ATOMIC_ACQUIRE);

	if (fail_at != 0u && n >= fail_at) {
		__atomic_store_n(&g_mhi_poll_ok, false, __ATOMIC_RELEASE);
		return false;
	}
	return __atomic_load_n(&g_mhi_poll_ok, __ATOMIC_ACQUIRE);
}

uint32_t
peach_mhi_exec_env(void)
{
	return __atomic_load_n(&g_mhi_ee, __ATOMIC_ACQUIRE);
}

uint32_t
peach_mhi_state(void)
{
	return __atomic_load_n(&g_mhi_state, __ATOMIC_ACQUIRE);
}

static void sim_record_force_wake(bool enable);

bool
peach_mhi_force_wake(bool enable)
{
	if (enable) {
		__atomic_fetch_add(&g_force_wake_on_calls, 1u, __ATOMIC_RELAXED);
		if (!__atomic_load_n(&g_force_wake_ret, __ATOMIC_ACQUIRE))
			return false;
		__atomic_store_n(&g_force_wake_held, true, __ATOMIC_RELEASE);
		sim_record_force_wake(true);
		return true;
	}
	__atomic_fetch_add(&g_force_wake_off_calls, 1u, __ATOMIC_RELAXED);
	__atomic_store_n(&g_force_wake_held, false, __ATOMIC_RELEASE);
	sim_record_force_wake(false);
	return true;
}

uint32_t
pcie0_aspm_mode(void)
{
	return __atomic_load_n(&g_aspm_mode, __ATOMIC_ACQUIRE);
}

void
peach_mhi_force_wake_unpin(void)
{
	__atomic_fetch_add(&g_force_wake_unpin_calls, 1u, __ATOMIC_RELAXED);
}

bool
peach_mhi_wake_sync(void)
{
	__atomic_fetch_add(&g_wake_sync_calls, 1u, __ATOMIC_RELAXED);
	return true;
}

void
peach_mhi_wake_put(void)
{
	__atomic_fetch_add(&g_wake_put_calls, 1u, __ATOMIC_RELAXED);
}

bool
peach_mhi_wake_release_idle(uint64_t idle_threshold_us __unused)
{
	__atomic_fetch_add(&g_wake_release_idle_calls, 1u, __ATOMIC_RELAXED);
	return true;
}

void
hakios_pcie_sn4_set_active(bool active)
{
	__atomic_store_n(&g_sn4_active, active, __ATOMIC_RELEASE);
	if (active)
		__atomic_fetch_add(&g_sn4_active_calls, 1u, __ATOMIC_RELAXED);
	else
		__atomic_fetch_add(&g_sn4_idle_calls, 1u, __ATOMIC_RELAXED);
}

static uint32_t g_rand_state = 0x12345678u;

void
read_random(void *buffer, u_int numBytes)
{
	uint8_t *p = (uint8_t *)buffer;

	for (u_int i = 0u; i < numBytes; i++) {
		g_rand_state = g_rand_state * 1664525u + 1013904223u;
		p[i] = (uint8_t)((g_rand_state >> 16) ^ 0x5au);
	}
}

#define thread_set_thread_name test_thread_set_name
static void
test_thread_set_name(thread_t thread __unused, const char *name)
{
	if (name && strcmp(name, "peach-wifi") == 0)
		__atomic_fetch_add(&g_thread_named_peach, 1u, __ATOMIC_RELAXED);
}

/* ---- Include REAL Peach driver modules ------------------------------------------------------------ */

#include "board/peach_ce.c"
#include "board/peach_wmi.c"
#include "board/peach_dp.c"
#include "board/peach_wpa.c"
#include "board/peach_sta.c"

/* ---- AP Authenticator crypto helpers (AES-128 encrypt + RFC 3394 Key Wrap) ------------------------ */

static void
sim_aes_encrypt_block(const uint8_t rk[176], uint8_t s[16])
{
	unsigned i, round, c, r;

	for (i = 0u; i < 16u; i++)
		s[i] ^= rk[i];
	for (round = 1u; round <= 10u; round++) {
		uint8_t t[16];

		for (c = 0u; c < 4u; c++) {
			for (r = 0u; r < 4u; r++)
				t[4u * c + r] = peach_aes_sbox[s[4u * ((c + r) % 4u) + r]];
		}
		if (round == 10u) {
			for (i = 0u; i < 16u; i++)
				s[i] = t[i] ^ rk[160u + i];
			break;
		}
		for (c = 0u; c < 4u; c++) {
			const uint8_t *a = t + 4u * c;

			s[4u * c + 0u] = peach_gf_mul(a[0], 2u) ^ peach_gf_mul(a[1], 3u) ^ a[2] ^ a[3];
			s[4u * c + 1u] = a[0] ^ peach_gf_mul(a[1], 2u) ^ peach_gf_mul(a[2], 3u) ^ a[3];
			s[4u * c + 2u] = a[0] ^ a[1] ^ peach_gf_mul(a[2], 2u) ^ peach_gf_mul(a[3], 3u);
			s[4u * c + 3u] = peach_gf_mul(a[0], 3u) ^ a[1] ^ a[2] ^ peach_gf_mul(a[3], 2u);
		}
		for (i = 0u; i < 16u; i++)
			s[i] ^= rk[16u * round + i];
	}
}

static void
sim_aes_wrap(const uint8_t kek[16], const uint8_t *plain, size_t plain_len, uint8_t *wrapped)
{
	size_t n = plain_len / 8u;
	uint8_t rk[176];
	uint8_t a[8];
	uint8_t block[16];
	unsigned j, k;
	size_t i;

	peach_aes_expand_key(kek, rk);
	memset(a, 0xa6, 8u);
	memcpy(wrapped + 8u, plain, plain_len);
	for (j = 0u; j <= 5u; j++) {
		for (i = 1u; i <= n; i++) {
			uint64_t t = (uint64_t)n * (uint64_t)j + (uint64_t)i;

			memcpy(block, a, 8u);
			memcpy(block + 8u, wrapped + 8u * i, 8u);
			sim_aes_encrypt_block(rk, block);
			memcpy(a, block, 8u);
			for (k = 0u; k < 8u; k++)
				a[7u - k] ^= (uint8_t)(t >> (8u * k));
			memcpy(wrapped + 8u * i, block + 8u, 8u);
		}
	}
	memcpy(wrapped, a, 8u);
}

static void
sim_put_be64(uint8_t out[8], uint64_t v)
{
	for (unsigned i = 0u; i < 8u; i++)
		out[7u - i] = (uint8_t)(v >> (8u * i));
}

static void
sim_put_le64(uint8_t out[8], uint64_t v)
{
	for (unsigned i = 0u; i < 8u; i++)
		out[i] = (uint8_t)(v >> (8u * i));
}

/* ---- Simulated WCN7861 Firmware + AP Model -------------------------------------------------------- */

#define SIM_ARENA_BYTES     (48u * 1024u * 1024u)
#define SIM_IOVA_BASE       0x20000000u
#define SIM_MAX_REGS        1024u
#define SIM_CMD_LOG_MAX     256u

enum sim_order_ev {
	ORD_FORCE_WAKE_ON = 1,
	ORD_DP_PROGRAM,
	ORD_WMI_DBS,
	ORD_VDEV_CREATE,
	ORD_HTT_REFILL,
	ORD_HTT_RX_SEL,
	ORD_STA_PS_MODE,
	ORD_PEER_CREATE,
	ORD_PEER_ROUTING,
	ORD_REO_SETUP,
	ORD_VDEV_START,
	ORD_MGMT_AUTH,
	ORD_MGMT_ASSOC,
	ORD_PEER_ASSOC,
	ORD_VDEV_UP,
	ORD_EAPOL_M4_TX,
	ORD_EAPOL_M4_COMP,
	ORD_INSTALL_PTK,
	ORD_INSTALL_GTK,
	ORD_AUTHORIZE,
	ORD_DP_STOP,
	ORD_CE_STOP,
	ORD_FORCE_WAKE_OFF,
};

struct sim_srng_hw {
	uint32_t base_iova;
	uint32_t size_words;
	uint32_t entry_words;
	uint32_t ring_id;
	uint32_t ptr_iova;
	uint32_t hp;
	uint32_t tp;
	uint32_t misc;
};

struct sim_reg {
	uint32_t off;
	uint32_t val;
};

struct sim_ap_cfg {
	const char *ssid;
	uint8_t     bssid[6];
	uint16_t    freq;
	int16_t     rssi;
	bool        wpa2;
	const char *passphrase;
	bool        ht_vht_wmm;
	bool        drop_auth;
};

struct sim_chip {
	pthread_mutex_t     lock;

	/* DMA arena */
	uint8_t            *arena;
	uint32_t            arena_used;
	uint32_t            nc_allocs;
	uint32_t            nc_max_size;
	uint32_t            clean_calls;
	uint32_t            inval_calls;

	/* Register table */
	struct sim_reg      regs[SIM_MAX_REGS];
	uint32_t            reg_count;

	/* CE rings */
	struct sim_srng_hw  ce_src[PEACH_CE_HOST_PIPE_COUNT];
	struct sim_srng_hw  ce_dst[PEACH_CE_HOST_PIPE_COUNT];
	struct sim_srng_hw  ce_status[PEACH_CE_HOST_PIPE_COUNT];

	/* DP rings */
	struct sim_srng_hw  dp_tcl;
	struct sim_srng_hw  dp_txcomp;
	struct sim_srng_hw  dp_reo;
	struct sim_srng_hw  dp_reo_exc;
	struct sim_srng_hw  dp_rel3;
	struct sim_srng_hw  dp_idle;
	bool                dp_wbm2sw3_enabled;
	bool                dp_idle_doorbell_rung;

	/* HTT refill ring */
	uint32_t            htt_refill_iova;
	uint32_t            htt_refill_entries;
	uint32_t            htt_refill_hp_iova;
	uint32_t            htt_refill_tp_iova;
	uint32_t            htt_refill_tp_slot;
	uint32_t            htt_refill_rbm_seen;
	bool                htt_refill_after_dp;
	uint32_t            htt_rx_sel_mask;

	/* HTC / WMI state */
	bool                htc_ready_sent;
	uint8_t             htt_ep;
	uint8_t             wmi_ep;
	uint8_t             vdev_mac[6];
	bool                vdev_created;
	bool                vdev_deleted;
	bool                vdev_started;
	bool                vdev_up;
	bool                vdev_down;
	bool                vdev_stopped;
	bool                peer_created;
	bool                peer_deleted;
	uint8_t             peer_mac[6];
	uint32_t            last_peer_assoc_flags;
	bool                peer_authorized;
	uint32_t            reo_setup_count;
	uint32_t            reo_last_iova;
	bool                reo_iova_monotonic;
	uint32_t            reo_ba_tid;
	uint32_t            reo_ba_win;
	uint32_t            sta_ps_last_mode;
	uint32_t            sta_ps_mode_on_seen;
	uint32_t            sta_ps_inactivity_ms;
	bool                reo_ba_valid;
	uint32_t            deauth_tx_count;
	bool                addba_resp_ok;
	uint32_t            stop_scan_count;
	uint32_t            last_auth_freq;
	uint32_t            last_assoc_freq;
	uint32_t            last_addba_freq;
	uint32_t            last_deauth_freq;
	uint32_t            stats_reqs;
	bool                stats_dbm_mode;
	uint32_t            scan_chan_total;
	uint32_t            sta_ps_cmds;
	bool                dp_stopped;
	bool                ce_stopped;

	/* Ordering trace */
	uint32_t            ord_log[SIM_CMD_LOG_MAX];
	uint32_t            ord_count;

	/* Configured simulated APs */
	struct sim_ap_cfg   aps[5];
	uint32_t            ap_count;
	int                 joined_ap_idx;

	/* WPA2 AP Authenticator state */
	uint8_t             ap_pmk[32];
	uint8_t             ap_anonce[32];
	uint8_t             ap_snonce[32];
	uint8_t             ap_ptk[48];
	uint8_t             ap_gtk[16];
	uint8_t             ap_gtk_idx;
	uint64_t            ap_gtk_rsc;
	uint8_t             ap_rsn_ie[32];
	uint32_t            ap_rsn_len;
	uint64_t            ap_replay;
	bool                ap_m2_ok;
	bool                ap_m4_ok;
	bool                ap_group_m2_ok;

	/* Delayed M4 TX completion barrier test */
	uint32_t            delay_m4_comp_polls;
	bool                m4_comp_pending;
	uint32_t            m4_comp_cookie;
	uint32_t            m4_comp_iova;
	bool                m4_comp_emitted;
	pthread_t           m4_timer_thr;
	bool                m4_timer_active;
	bool                ptk_installed;
	bool                ptk_after_m4_comp;
	uint8_t             installed_ptk[16];
	uint32_t            gtk_install_count;
	uint8_t             installed_gtk[32];
	uint32_t            installed_gtk_idx;
	uint32_t            installed_gtk_len;

	/* Data TX/RX echo */
	bool                echo_data_rx;
	uint32_t            data_tx_count;
	uint8_t             last_tx_frame[HAKIOS_NET_FRAME_MAX];
	uint32_t            last_tx_len;

	/* Stage 5 & 8 simulation knobs & scratch buffers */
	bool                large_svc_ready;
	bool                emit_svc_avail;
	bool                use_peer_map3;
	bool                suppress_ready;
	bool                hold_scan_done;
	bool                scan_started;
	bool                scan_skip_started;
	bool                scan_inject_stale_first;
	uint32_t            start_scan_count;
	uint32_t            scan_done_ev_type;
	uint32_t            scan_done_reason;
	uint32_t            last_scan_id;
	uint32_t            last_scan_req_id;
	uint32_t            last_scan_prio;
	uint32_t            last_scan_w39;
	uint32_t            last_scan_dwell_active;
	uint32_t            last_scan_dwell_passive;
	uint32_t            last_scan_min_rest;
	uint32_t            last_scan_max_rest;
	uint32_t            last_scan_notify_mask;
	uint32_t            last_stop_scan_id;
	uint32_t            last_stop_scan_req_id;
	uint32_t            htt_ver_req_len;
	uint32_t            htt_ver_req_w0;
	uint32_t            wmi_init_len;
	uint32_t            wmi_init_flag1;
	uint32_t            wmi_init_flags2;
	uint32_t            peer_unmap_resps;
	uint32_t            last_peer_unmap_resp_id;
	uint8_t             htc_tx_frame[PEACH_CE_WMI_BUF_BYTES];
	uint8_t             wmi_ev_scratch[PEACH_CE_WMI_BUF_BYTES];
};

static struct sim_chip *g_sim;

static void
sim_ord_push(struct sim_chip *s, uint32_t ev)
{
	if (s->ord_count < SIM_CMD_LOG_MAX)
		s->ord_log[s->ord_count++] = ev;
}

static void
sim_record_force_wake(bool enable)
{
	if (g_sim) {
		pthread_mutex_lock(&g_sim->lock);
		sim_ord_push(g_sim, enable ? ORD_FORCE_WAKE_ON : ORD_FORCE_WAKE_OFF);
		pthread_mutex_unlock(&g_sim->lock);
	}
}

static int
sim_ord_first(const struct sim_chip *s, uint32_t ev)
{
	for (uint32_t i = 0u; i < s->ord_count; i++) {
		if (s->ord_log[i] == ev)
			return (int)i;
	}
	return -1;
}

static uint8_t *
sim_va(struct sim_chip *s, uint32_t iova)
{
	assert(iova >= SIM_IOVA_BASE);
	assert(iova - SIM_IOVA_BASE < SIM_ARENA_BYTES);
	return s->arena + (iova - SIM_IOVA_BASE);
}

static struct sim_reg *
sim_find_reg(struct sim_chip *s, uint32_t off, bool create)
{
	for (uint32_t i = 0u; i < s->reg_count; i++) {
		if (s->regs[i].off == off)
			return &s->regs[i];
	}
	if (!create)
		return NULL;
	assert(s->reg_count < SIM_MAX_REGS);
	s->regs[s->reg_count].off = off;
	s->regs[s->reg_count].val = 0u;
	return &s->regs[s->reg_count++];
}

/* ---- Sim CE/HTC TX (Firmware -> Host) ------------------------------------------------------------- */

static void
sim_ce_send_to_host(struct sim_chip *s, uint32_t pipe, const uint8_t *buf, uint32_t len)
{
	struct sim_srng_hw *dst = &s->ce_dst[pipe];
	struct sim_srng_hw *st = &s->ce_status[pipe];
	uint32_t dst_entries = dst->size_words / dst->entry_words;
	uint32_t st_entries = st->size_words / st->entry_words;
	uint8_t *de, *se, *dst_buf;
	uint32_t dst_iova, meta;
	volatile uint32_t *dst_tp_ptr, *st_hp_ptr;

	assert(dst_entries > 0u && st_entries > 0u);
	assert(dst->tp != dst->hp); /* host must have posted RX buffers */

	de = sim_va(s, dst->base_iova) + dst->tp * dst->entry_words * 4u;
	dst_iova = peach_rd32(de + 0u);
	meta = peach_rd32(de + 4u) & 0xffffu;
	dst_buf = sim_va(s, dst_iova);
	assert(len <= ((pipe == PEACH_CE_PIPE_MSG_IN) ? PEACH_CE_WMI_BUF_BYTES : PEACH_CE_BUF_BYTES));
	memcpy(dst_buf, buf, len);

	dst->tp = (dst->tp + 1u) % dst_entries;
	dst_tp_ptr = (volatile uint32_t *)(void *)sim_va(s, dst->ptr_iova);
	*dst_tp_ptr = dst->tp * dst->entry_words;

	se = sim_va(s, st->base_iova) + st->hp * st->entry_words * 4u;
	memset(se, 0, st->entry_words * 4u);
	peach_wr32(se + 0u, (meta & 0xffffu) | ((len & 0xffffu) << PEACH_CE_STATUS_LEN_SHIFT));
	st->hp = (st->hp + 1u) % st_entries;
	st_hp_ptr = (volatile uint32_t *)(void *)sim_va(s, st->ptr_iova);
	*st_hp_ptr = st->hp * st->entry_words;
}

static void
sim_htc_send(struct sim_chip *s, uint8_t ep, const uint8_t *pay, uint32_t len, uint8_t credit_ep, uint8_t credits)
{
	uint8_t *frame = s->htc_tx_frame;
	uint32_t pipe = (ep == s->htt_ep && ep != 0u) ? PEACH_CE_PIPE_DATA_IN : PEACH_CE_PIPE_MSG_IN;
	uint32_t trailer = credits ? 8u : 0u;
	uint32_t pay_with_trailer = len + trailer;
	uint32_t flags = credits ? PEACH_HTC_FLAG_TRAILER_PRESENT : 0u;

	assert(PEACH_HTC_HDR_BYTES + pay_with_trailer <= sizeof(s->htc_tx_frame));
	memset(frame, 0, PEACH_HTC_HDR_BYTES + pay_with_trailer);
	peach_wr32(frame + 0u,
	    (uint32_t)ep | (flags << PEACH_HTC_HDR_FLAGS_SHIFT) | (pay_with_trailer << PEACH_HTC_HDR_LEN_SHIFT));
	peach_wr32(frame + 4u, trailer);
	if (len > 0u)
		memcpy(frame + PEACH_HTC_HDR_BYTES, pay, len);
	if (credits) {
		uint8_t *tr = frame + PEACH_HTC_HDR_BYTES + len;

		tr[0] = PEACH_HTC_RECORD_CREDITS;
		tr[1] = 4u;
		tr[4] = credit_ep;
		tr[5] = credits;
	}
	sim_ce_send_to_host(s, pipe, frame, PEACH_HTC_HDR_BYTES + pay_with_trailer);
}

static void
sim_send_wmi(struct sim_chip *s, const uint8_t *pay, uint32_t len, uint8_t credits)
{
	sim_htc_send(s, s->wmi_ep, pay, len, s->wmi_ep, credits);
}

/* ---- Sim DP TX Comp (WBM2SW0) & RX (REO2SW1) ------------------------------------------------------ */

static void
sim_post_tx_comp(struct sim_chip *s, uint32_t cookie, uint32_t iova)
{
	struct sim_srng_hw *r = &s->dp_txcomp;
	uint32_t entries = r->size_words / r->entry_words;
	uint8_t *e = sim_va(s, r->base_iova) + r->hp * r->entry_words * 4u;
	volatile uint32_t *hp_ptr = (volatile uint32_t *)(void *)sim_va(s, r->ptr_iova);

	memset(e, 0, r->entry_words * 4u);
	peach_wr32(e + 0u, iova);
	peach_wr32(e + 4u, (PEACH_DP_RBM_SW0 << 8) | ((cookie & 0xfffffu) << 12));
	peach_wr32(e + 8u, PEACH_DP_REL_SRC_TQM | (0u << PEACH_DP_TQM_REASON_SHIFT));
	r->hp = (r->hp + 1u) % entries;
	*hp_ptr = r->hp * r->entry_words;
}

static void
sim_inject_rx_eth(struct sim_chip *s, const uint8_t *eth_frame, uint32_t len)
{
	volatile uint32_t *refill_hp_ptr = (volatile uint32_t *)(void *)sim_va(s, s->htt_refill_hp_iova);
	volatile uint32_t *refill_tp_ptr = (volatile uint32_t *)(void *)sim_va(s, s->htt_refill_tp_iova);
	uint32_t refill_hp_slot = (*refill_hp_ptr / PEACH_HTT_RX_BUF_ENTRY_WORDS) % s->htt_refill_entries;
	uint8_t *re, *buf, *reo_e;
	uint32_t iova, cookie;
	struct sim_srng_hw *reo = &s->dp_reo;
	uint32_t reo_entries = reo->size_words / reo->entry_words;
	volatile uint32_t *reo_hp_ptr = (volatile uint32_t *)(void *)sim_va(s, reo->ptr_iova);

	assert(s->htt_refill_tp_slot != refill_hp_slot);
	re = sim_va(s, s->htt_refill_iova) + s->htt_refill_tp_slot * 8u;
	iova = peach_rd32(re + 0u);
	cookie = (peach_rd32(re + 4u) >> PEACH_HTT_RX_BUF_COOKIE_SHIFT) & PEACH_HTT_RX_BUF_COOKIE_MASK;
	s->htt_refill_tp_slot = (s->htt_refill_tp_slot + 1u) % s->htt_refill_entries;
	*refill_tp_ptr = s->htt_refill_tp_slot * PEACH_HTT_RX_BUF_ENTRY_WORDS;

	buf = sim_va(s, iova);
	memset(buf, 0, PEACH_RX_DESC_BYTES);
	peach_wr16(buf + PEACH_RX_DESC_INFO5, PEACH_RX_DESC_FIRST_MSDU | PEACH_RX_DESC_LAST_MSDU);
	peach_wr32(buf + PEACH_RX_DESC_INFO10, len & PEACH_RX_DESC_MSDU_LEN_MASK);
	peach_wr32(buf + PEACH_RX_DESC_INFO11, PEACH_RX_DECAP_ETHERNET << PEACH_RX_DESC_DECAP_SHIFT);
	peach_wr32(buf + PEACH_RX_DESC_INFO13, 0u);
	peach_wr32(buf + PEACH_RX_DESC_INFO14, PEACH_RX_DESC_MSDU_DONE);
	memcpy(buf + PEACH_RX_DESC_BYTES, eth_frame, len);

	reo_e = sim_va(s, reo->base_iova) + reo->hp * reo->entry_words * 4u;
	memset(reo_e, 0, reo->entry_words * 4u);
	peach_wr32(reo_e + 0u, iova);
	peach_wr32(reo_e + 4u, (PEACH_DP_RBM_SW1 << 8) | ((cookie & 0xfffffu) << 12));
	peach_wr32(reo_e + 16u, PEACH_DP_MSDU_FIRST | PEACH_DP_MSDU_LAST | ((len & 0x3fffu) << PEACH_DP_MSDU_LEN_SHIFT));
	reo->hp = (reo->hp + 1u) % reo_entries;
	*reo_hp_ptr = reo->hp * reo->entry_words;
}

/* ---- Sim 802.11 Beacon / Mgmt RX Injection -------------------------------------------------------- */

static void
sim_send_mgmt_rx(struct sim_chip *s, uint32_t freq, int32_t rssi_dbm, const uint8_t *frame, uint32_t len)
{
	uint8_t evbuf[1024];
	struct peach_wmi_writer wr;
	uint8_t *hdr, *pay;

	wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_MGMT_RX);
	hdr = wmi_struct(&wr, PEACH_WMI_TAG_MGMT_RX_HDR, 17u);
	wmi_put(hdr, 0u, freq);
	wmi_put(hdr, 1u, (uint32_t)(rssi_dbm - PEACH_WMI_NOISE_FLOOR_DBM));
	wmi_put(hdr, 4u, len);
	wmi_put(hdr, 5u, 0u); /* status = OK */
	wmi_put(hdr, 16u, freq);
	pay = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_BYTE, len);
	memcpy(pay, frame, len);
	sim_send_wmi(s, evbuf, wmi_end(&wr), 0u);
}

static uint32_t
sim_build_beacon(const struct sim_ap_cfg *ap, uint8_t *out, uint8_t *rsn_ie_out, uint32_t *rsn_len_out)
{
	uint32_t at = PEACH_DOT11_HDR_BYTES;
	size_t slen = strlen(ap->ssid);
	uint16_t cap = PEACH_DOT11_CAP_ESS | (ap->wpa2 ? PEACH_DOT11_CAP_PRIVACY : 0u);
	static const uint8_t k_rates_5g[8] = { 0x8cu, 0x12u, 0x98u, 0x24u, 0xb0u, 0x48u, 0x60u, 0x6cu };
	static const uint8_t k_rates_2g[8] = { 0x82u, 0x84u, 0x8bu, 0x96u, 0x0cu, 0x12u, 0x18u, 0x24u };
	static const uint8_t k_wmm_param[26] = {
		PEACH_DOT11_IE_VENDOR, 24u,
		0x00u, 0x50u, 0xf2u, 0x02u, 0x01u, 0x01u, 0x00u, 0x00u,
		0x03u, 0xa4u, 0x00u, 0x00u, 0x27u, 0xa4u, 0x00u, 0x00u,
		0x42u, 0x43u, 0x5eu, 0x00u, 0x62u, 0x32u, 0x2fu, 0x00u
	};

	memset(out, 0, 512u);
	out[0] = PEACH_DOT11_SUBTYPE_BEACON;
	memset(out + 4u, 0xff, 6u);
	memcpy(out + 10u, ap->bssid, 6u);
	memcpy(out + 16u, ap->bssid, 6u);

	/* Fixed 12 bytes: timestamp(8) + beacon_int(2) + cap(2) */
	peach_wr16(out + at + 8u, 100u);
	peach_wr16(out + at + 10u, cap);
	at += PEACH_DOT11_BEACON_FIXED_BYTES;

	/* SSID */
	out[at++] = PEACH_DOT11_IE_SSID;
	out[at++] = (uint8_t)slen;
	memcpy(out + at, ap->ssid, slen);
	at += (uint32_t)slen;

	/* Rates */
	out[at++] = PEACH_DOT11_IE_RATES;
	out[at++] = 8u;
	memcpy(out + at, (ap->freq >= 5000u) ? k_rates_5g : k_rates_2g, 8u);
	at += 8u;

	/* TIM (DTIM period = 2) */
	out[at++] = PEACH_DOT11_IE_TIM;
	out[at++] = 4u;
	out[at++] = 0u;
	out[at++] = 2u;
	out[at++] = 0u;
	out[at++] = 0u;

	/* RSN IE if WPA2-PSK */
	if (ap->wpa2) {
		uint32_t rstart = at;

		out[at++] = PEACH_DOT11_IE_RSN;
		out[at++] = 20u;
		peach_wr16(out + at, 1u);
		at += 2u;
		out[at++] = 0x00u; out[at++] = 0x0fu; out[at++] = 0xacu; out[at++] = PEACH_RSN_CIPHER_CCMP;
		peach_wr16(out + at, 1u);
		at += 2u;
		out[at++] = 0x00u; out[at++] = 0x0fu; out[at++] = 0xacu; out[at++] = PEACH_RSN_CIPHER_CCMP;
		peach_wr16(out + at, 1u);
		at += 2u;
		out[at++] = 0x00u; out[at++] = 0x0fu; out[at++] = 0xacu; out[at++] = PEACH_RSN_AKM_PSK;
		peach_wr16(out + at, 0u);
		at += 2u;
		if (rsn_ie_out && rsn_len_out) {
			*rsn_len_out = at - rstart;
			memcpy(rsn_ie_out, out + rstart, *rsn_len_out);
		}
	}

	if (ap->ht_vht_wmm) {
		uint8_t ch = (ap->freq >= 5000u) ? (uint8_t)((ap->freq - 5000u) / 5u) : (uint8_t)((ap->freq - 2407u) / 5u);

		/* HT Cap (26B) */
		out[at++] = PEACH_DOT11_IE_HT_CAP;
		out[at++] = 26u;
		peach_wr16(out + at, PEACH_OWN_HT_CAP);
		out[at + 2u] = 0x17u;
		out[at + 3u] = 0xffu;
		out[at + 4u] = 0xffu;
		at += 26u;

		/* HT Op (22B): primary ch, secondary above (1) | 40MHz allowed (0x04) */
		out[at++] = PEACH_DOT11_IE_HT_OP;
		out[at++] = 22u;
		out[at + 0u] = ch;
		out[at + 1u] = (ap->freq >= 5000u) ? 0x05u : 0x00u;
		at += 22u;

		if (ap->freq >= 5000u) {
			/* VHT Cap (12B) */
			out[at++] = PEACH_DOT11_IE_VHT_CAP;
			out[at++] = 12u;
			peach_wr32(out + at, PEACH_OWN_VHT_CAP);
			peach_wr16(out + at + 4u, PEACH_OWN_VHT_MCS_MAP);
			peach_wr16(out + at + 6u, 0u);
			peach_wr16(out + at + 8u, PEACH_OWN_VHT_MCS_MAP);
			peach_wr16(out + at + 10u, 0u);
			at += 12u;

			/* VHT Op (5B): width=1 (80 MHz), center seg0 = ch 42 (5210 MHz) */
			out[at++] = PEACH_DOT11_IE_VHT_OP;
			out[at++] = 5u;
			out[at + 0u] = 1u;
			out[at + 1u] = 42u;
			at += 5u;
		}

		/* WMM Param IE */
		memcpy(out + at, k_wmm_param, sizeof(k_wmm_param));
		at += sizeof(k_wmm_param);
	}
	return at;
}

/* ---- Sim AP WPA2-PSK 4-Way + Group Key Rekey Builder ---------------------------------------------- */

static void
sim_ap_send_eapol(struct sim_chip *s, const uint8_t *eapol, uint32_t eapol_len)
{
	uint8_t eth[PEACH_STA_EAPOL_MAX_FRAME];

	assert(14u + eapol_len <= sizeof(eth));
	memcpy(eth + 0u, s->vdev_mac, 6u);
	memcpy(eth + 6u, s->peer_mac, 6u);
	eth[12] = 0x88u;
	eth[13] = 0x8eu;
	memcpy(eth + 14u, eapol, eapol_len);
	sim_inject_rx_eth(s, eth, 14u + eapol_len);
}

static void
sim_ap_send_m1(struct sim_chip *s)
{
	uint8_t m1[PEACH_AT_DATA];

	memset(m1, 0, sizeof(m1));
	m1[0] = 2u;
	m1[1] = 3u;
	m1[2] = (uint8_t)((sizeof(m1) - 4u) >> 8);
	m1[3] = (uint8_t)(sizeof(m1) - 4u);
	m1[PEACH_AT_KIND] = 2u;
	m1[PEACH_AT_INFO] = 0x00u;
	m1[PEACH_AT_INFO + 1u] = 0x8au; /* ver=2 | pairwise | ack */
	m1[7] = 0x00u;
	m1[8] = 0x10u; /* key len 16 */
	s->ap_replay = 1u;
	sim_put_be64(m1 + PEACH_AT_REPLAY, s->ap_replay);
	memcpy(m1 + PEACH_AT_NONCE, s->ap_anonce, 32u);
	sim_ap_send_eapol(s, m1, sizeof(m1));
}

static bool
sim_ap_handle_eapol_tx(struct sim_chip *s, const uint8_t *eapol, uint32_t len)
{
	uint16_t info;
	uint8_t expected_mic[16];

	if (len < PEACH_AT_DATA || len > PEACH_STA_EAPOL_MAX_FRAME)
		return false;
	info = (uint16_t)(((uint16_t)eapol[PEACH_AT_INFO] << 8) | eapol[PEACH_AT_INFO + 1u]);

	/* Pairwise M2 (has SNonce + RSN IE, no Secure bit) */
	if ((info & 0x0308u) == 0x0108u && !s->ap_m2_ok) {
		uint8_t data[76];
		bool spa_first = memcmp(s->vdev_mac, s->peer_mac, 6u) < 0;
		bool snonce_first;

		memcpy(s->ap_snonce, eapol + PEACH_AT_NONCE, 32u);
		snonce_first = memcmp(s->ap_snonce, s->ap_anonce, 32u) < 0;
		memcpy(data + 0u,  spa_first ? s->vdev_mac : s->peer_mac, 6u);
		memcpy(data + 6u,  spa_first ? s->peer_mac : s->vdev_mac, 6u);
		memcpy(data + 12u, snonce_first ? s->ap_snonce : s->ap_anonce, 32u);
		memcpy(data + 44u, snonce_first ? s->ap_anonce : s->ap_snonce, 32u);
		peach_wpa_prf(s->ap_pmk, 32u, "Pairwise key expansion", data, sizeof(data), s->ap_ptk, 48u);

		peach_wpa_mic(s->ap_ptk, eapol, len, expected_mic);
		if (memcmp(expected_mic, eapol + PEACH_AT_MIC, 16u) != 0) {
			/* Wrong passphrase: AP sends Deauth reason 14 (MIC failure) */
			uint8_t deauth[PEACH_DOT11_HDR_BYTES + 2u];

			peach_dot11_hdr(deauth, PEACH_DOT11_SUBTYPE_DEAUTH,
			    s->vdev_mac, s->peer_mac, s->peer_mac, 99u);
			peach_wr16(deauth + PEACH_DOT11_HDR_BYTES, 14u);
			sim_send_mgmt_rx(s, s->aps[s->joined_ap_idx].freq, -50, deauth, sizeof(deauth));
			return false;
		}
		s->ap_m2_ok = true;

		/* Build & inject M3 with AP RSN IE + AES-wrapped GTK KDE */
		{
			uint8_t plain[80], wrapped[88], m3[256], mic[20];
			size_t pos = 0u, wrap_len, total;

			memset(plain, 0, sizeof(plain));
			memcpy(plain + pos, s->ap_rsn_ie, s->ap_rsn_len);
			pos += s->ap_rsn_len;
			/* GTK KDE: dd len 00 0f ac 01 (idx) 00 gtk[16] */
			plain[pos++] = 0xddu;
			plain[pos++] = 6u + 16u;
			plain[pos++] = 0x00u; plain[pos++] = 0x0fu; plain[pos++] = 0xacu; plain[pos++] = 0x01u;
			plain[pos++] = s->ap_gtk_idx;
			plain[pos++] = 0x00u;
			memcpy(plain + pos, s->ap_gtk, 16u);
			pos += 16u;
			if ((pos % 8u) != 0u) {
				plain[pos++] = 0xddu;
				while ((pos % 8u) != 0u)
					plain[pos++] = 0x00u;
			}
			sim_aes_wrap(s->ap_ptk + 16u, plain, pos, wrapped);
			wrap_len = pos + 8u;
			total = PEACH_AT_DATA + wrap_len;

			memset(m3, 0, total);
			m3[0] = 2u;
			m3[1] = 3u;
			m3[2] = (uint8_t)((total - 4u) >> 8);
			m3[3] = (uint8_t)(total - 4u);
			m3[PEACH_AT_KIND] = 2u;
			m3[PEACH_AT_INFO] = 0x13u; /* encrypted | secure | mic */
			m3[PEACH_AT_INFO + 1u] = 0xcau; /* ack | install | pairwise | ver=2 */
			m3[7] = 0x00u;
			m3[8] = 0x10u;
			s->ap_replay++;
			sim_put_be64(m3 + PEACH_AT_REPLAY, s->ap_replay);
			memcpy(m3 + PEACH_AT_NONCE, s->ap_anonce, 32u);
			sim_put_le64(m3 + PEACH_AT_RSC, s->ap_gtk_rsc);
			m3[PEACH_AT_DATA - 2u] = (uint8_t)(wrap_len >> 8);
			m3[PEACH_AT_DATA - 1u] = (uint8_t)wrap_len;
			memcpy(m3 + PEACH_AT_DATA, wrapped, wrap_len);
			peach_wpa_mic(s->ap_ptk, m3, total, mic);
			memcpy(m3 + PEACH_AT_MIC, mic, 16u);
			sim_ap_send_eapol(s, m3, (uint32_t)total);
		}
		return true;
	}

	/* Pairwise M4 (Secure=1, Pairwise=1, MIC=1) */
	if ((info & 0x0308u) == 0x0308u && s->ap_m2_ok && !s->ap_m4_ok) {
		peach_wpa_mic(s->ap_ptk, eapol, len, expected_mic);
		assert(memcmp(expected_mic, eapol + PEACH_AT_MIC, 16u) == 0);
		s->ap_m4_ok = true;
		sim_ord_push(s, ORD_EAPOL_M4_TX);
		return true;
	}

	/* Group Key M2 (Secure=1, Pairwise=0, MIC=1) */
	if ((info & 0x0308u) == 0x0300u && s->ap_m4_ok) {
		peach_wpa_mic(s->ap_ptk, eapol, len, expected_mic);
		assert(memcmp(expected_mic, eapol + PEACH_AT_MIC, 16u) == 0);
		s->ap_group_m2_ok = true;
		return true;
	}
	return false;
}

static void
sim_ap_trigger_group_rekey(struct sim_chip *s, uint8_t new_idx, const uint8_t new_gtk[16], uint64_t new_rsc)
{
	uint8_t plain[32], wrapped[40], gm1[160], mic[20];
	size_t pos = 0u, wrap_len, total;

	pthread_mutex_lock(&s->lock);
	memcpy(s->ap_gtk, new_gtk, 16u);
	s->ap_gtk_idx = new_idx;
	s->ap_gtk_rsc = new_rsc;

	memset(plain, 0, sizeof(plain));
	plain[pos++] = 0xddu;
	plain[pos++] = 6u + 16u;
	plain[pos++] = 0x00u; plain[pos++] = 0x0fu; plain[pos++] = 0xacu; plain[pos++] = 0x01u;
	plain[pos++] = new_idx;
	plain[pos++] = 0x00u;
	memcpy(plain + pos, new_gtk, 16u);
	pos += 16u;
	while ((pos % 8u) != 0u)
		plain[pos++] = 0x00u;

	sim_aes_wrap(s->ap_ptk + 16u, plain, pos, wrapped);
	wrap_len = pos + 8u;
	total = PEACH_AT_DATA + wrap_len;

	memset(gm1, 0, total);
	gm1[0] = 2u;
	gm1[1] = 3u;
	gm1[2] = (uint8_t)((total - 4u) >> 8);
	gm1[3] = (uint8_t)(total - 4u);
	gm1[PEACH_AT_KIND] = 2u;
	gm1[PEACH_AT_INFO] = 0x13u; /* encrypted | secure | mic */
	gm1[PEACH_AT_INFO + 1u] = 0x82u; /* ack | group (pairwise=0) | ver=2 */
	gm1[7] = 0x00u;
	gm1[8] = 0x10u;
	s->ap_replay++;
	sim_put_be64(gm1 + PEACH_AT_REPLAY, s->ap_replay);
	sim_put_le64(gm1 + PEACH_AT_RSC, new_rsc);
	gm1[PEACH_AT_DATA - 2u] = (uint8_t)(wrap_len >> 8);
	gm1[PEACH_AT_DATA - 1u] = (uint8_t)wrap_len;
	memcpy(gm1 + PEACH_AT_DATA, wrapped, wrap_len);
	peach_wpa_mic(s->ap_ptk, gm1, total, mic);
	memcpy(gm1 + PEACH_AT_MIC, mic, 16u);
	sim_ap_send_eapol(s, gm1, (uint32_t)total);
	pthread_mutex_unlock(&s->lock);
}

/* ---- Sim WMI / HTT / HTC Command Handlers --------------------------------------------------------- */

static void
sim_handle_htc_ctrl(struct sim_chip *s, const uint8_t *pay, uint32_t len)
{
	uint32_t msg_id;

	if (len < 4u)
		return;
	msg_id = peach_rd32(pay) & PEACH_HTC_MSG_ID_MASK;

	if (msg_id == PEACH_HTC_MSG_CONNECT_SERVICE && len >= 8u) {
		uint16_t svc = (uint16_t)(peach_rd32(pay) >> PEACH_HTC_SERVICE_SHIFT);
		uint8_t resp[12];
		uint8_t ep = (svc == PEACH_SVC_HTT_DATA) ? 1u : 2u;

		if (svc == PEACH_SVC_HTT_DATA)
			s->htt_ep = ep;
		else if (svc == PEACH_SVC_WMI_CONTROL)
			s->wmi_ep = ep;

		memset(resp, 0, sizeof(resp));
		peach_wr32(resp + 0u, PEACH_HTC_MSG_CONNECT_SERVICE_RESP | ((uint32_t)svc << PEACH_HTC_SERVICE_SHIFT));
		peach_wr32(resp + 4u, PEACH_HTC_CONN_STATUS_SUCCESS |
		    ((uint32_t)ep << PEACH_HTC_RESP_EP_SHIFT) |
		    (((svc == PEACH_SVC_WMI_CONTROL) ? (PEACH_CE_WMI_BUF_BYTES - PEACH_HTC_HDR_BYTES) : 2040u)
		        << PEACH_HTC_RESP_MAX_MSG_SHIFT));
		sim_htc_send(s, 0u, resp, sizeof(resp), 0u, 0u);
	} else if (msg_id == PEACH_HTC_MSG_SETUP_COMPLETE_EX) {
		uint8_t *evbuf = s->wmi_ev_scratch;
		struct peach_wmi_writer wr;
		uint8_t *ev;

		/* SERVICE_READY (optionally >2048 B to test CE2 3520 B buffers end-to-end) */
		wmi_begin(&wr, evbuf, sizeof(s->wmi_ev_scratch), PEACH_WMI_EVT_SERVICE_READY);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_SERVICE_READY_EVENT, 30u);
		wmi_put(ev, 0u, 0x20720001u);
		wmi_put(ev, 1u, 0x01000000u);
		wmi_put(ev, 2u, 0x00000699u);
		wmi_put(ev, 3u, 0x5f414351u);
		wmi_put(ev, 4u, 0x00004c4du);
		wmi_put(ev, 9u, 2u);    /* 2 RF chains */
		wmi_put(ev, 29u, 0x3u); /* chain mask */
		(void)wmi_struct(&wr, PEACH_WMI_TAG_HAL_REG_CAPS, 4u);
		(void)wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_UINT32, 16u);
		(void)wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, 0u);
		if (s->large_svc_ready) {
			uint8_t *pad = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_BYTE, 2600u);
			assert(pad != NULL);
			memset(pad, 0x42u, 2600u);
		}
		sim_send_wmi(s, evbuf, wmi_end(&wr), 0u);

		if (s->emit_svc_avail) {
			uint8_t *ext2;
			uint32_t ext_words[4] = { 0u, 0u, 0u, 0u };
			uint32_t b176 = 176u - 128u; /* PEACH_WMI_SVC_NEW_HTT_MSG_FMT */
			uint32_t b182 = 182u - 128u; /* PEACH_WMI_SVC_PEER_UNMAP_CONF */
			uint32_t b196 = 196u - 128u; /* PEACH_WMI_SVC_DB2DBM */
			uint32_t b365 = 365u - 256u; /* PEACH_WMI_SVC_290 */

			ext_words[b176 / 32u] |= (1u << (b176 % 32u));
			ext_words[b182 / 32u] |= (1u << (b182 % 32u));
			ext_words[b196 / 32u] |= (1u << (b196 % 32u));

			wmi_begin(&wr, evbuf, sizeof(s->wmi_ev_scratch), PEACH_WMI_EVT_SERVICE_AVAILABLE);
			ev = wmi_struct(&wr, PEACH_WMI_TAG_SERVICE_AVAILABLE_EVENT, 5u);
			wmi_put(ev, 0u, PEACH_WMI_SVC_EXT_FIRST); /* seg_off = 128 */
			for (uint32_t i = 0u; i < 4u; i++)
				wmi_put(ev, 1u + i, ext_words[i]);
			ext2 = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_UINT32, 4u * 4u);
			wmi_put(ext2, b365 / 32u, 1u << (b365 % 32u));
			sim_send_wmi(s, evbuf, wmi_end(&wr), 0u);
		}

		/* SERVICE_READY_EXT2 */
		wmi_begin(&wr, evbuf, sizeof(s->wmi_ev_scratch), PEACH_WMI_EVT_SERVICE_READY_EXT2);
		(void)wmi_struct(&wr, PEACH_WMI_TAG_SERVICE_READY_EXT2_EVENT, 4u);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 0u);
	}
}

static void
sim_handle_htt(struct sim_chip *s, const uint8_t *pay, uint32_t len)
{
	uint32_t msg_type;

	if (len < 4u)
		return;
	msg_type = pay[0];
	if (msg_type == PEACH_HTT_H2T_VERSION_REQ) {
		uint8_t conf[8];

		s->htt_ver_req_len = len;
		s->htt_ver_req_w0 = peach_rd32(pay + 0u);
		memset(conf, 0, sizeof(conf));
		peach_wr32(conf + 0u, PEACH_HTT_T2H_VERSION_CONF | (3u << 8) | (0u << 16));
		sim_htc_send(s, s->htt_ep, conf, sizeof(conf), 0u, 0u);
	} else if (msg_type == PEACH_HTT_H2T_SRING_SETUP && len >= 32u) {
		uint32_t w0 = peach_rd32(pay + 0u);
		uint32_t ring_id = (w0 >> 16) & 0xffu;

		if (ring_id == PEACH_HTT_RING_HOST1_TO_FW_RXBUF) {
			uint32_t size_words = peach_rd32(pay + 12u) & 0xffffu;
			uint32_t entry_words = (peach_rd32(pay + 12u) >> 16) & 0xffu;
			uint8_t *first_entry;

			s->htt_refill_iova = peach_rd32(pay + 4u);
			s->htt_refill_entries = entry_words ? (size_words / entry_words) : 0u;
			s->htt_refill_hp_iova = peach_rd32(pay + 16u);
			s->htt_refill_tp_iova = peach_rd32(pay + 24u);
			s->htt_refill_tp_slot = 0u;
			s->htt_refill_after_dp = s->dp_wbm2sw3_enabled && s->dp_idle_doorbell_rung;

			first_entry = sim_va(s, s->htt_refill_iova);
			s->htt_refill_rbm_seen = (peach_rd32(first_entry + 4u) >> PEACH_HTT_RX_BUF_RBM_SHIFT) & 0xfu;
			sim_ord_push(s, ORD_HTT_REFILL);
		}
	} else if (msg_type == PEACH_HTT_H2T_RX_RING_SELECTION_CFG) {
		uint32_t radio = (peach_rd32(pay + 0u) >> 8) & 0xffu;

		if (radio == 1u || radio == 2u) {
			if (s->htt_rx_sel_mask == 0u)
				sim_ord_push(s, ORD_HTT_RX_SEL);
			s->htt_rx_sel_mask |= (1u << (radio - 1u));
		}
	}
}

static void
sim_send_reg_event(struct sim_chip *s)
{
	uint8_t evbuf[512];
	struct peach_wmi_writer wr;
	uint8_t *ev, *arr, *r;
	uint32_t stride = PEACH_WMI_TLV_HDR_BYTES + PEACH_WMI_REG_RULE_EXT_WORDS * 4u;

	wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_REG_CHAN_LIST_CC_EXT);
	ev = wmi_struct(&wr, PEACH_WMI_TAG_REG_CHAN_LIST_CC_EXT_EV, PEACH_WMI_REG_EVENT_WORDS);
	wmi_put(ev, 0u, PEACH_WMI_REG_STATUS_PASS);
	wmi_put(ev, 2u, (uint32_t)'U' | ((uint32_t)'S' << 8));
	wmi_put(ev, 12u, 1u); /* 1 rule for 2G */
	wmi_put(ev, 13u, 3u); /* 3 rules for 5G */

	/* Single ARRAY_STRUCT containing n2g + n5g rules */
	arr = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, 4u * stride);

	/* 2G rule: 2412..2462 */
	peach_wr32(arr, (PEACH_WMI_REG_RULE_EXT_WORDS * 4u) |
	    ((uint32_t)PEACH_WMI_TAG_REG_RULE_EXT << PEACH_WMI_TLV_TAG_SHIFT));
	r = arr + 4u;
	wmi_put(r, 0u, 2412u | (2462u << 16));
	wmi_put(r, 1u, 40u | (20u << 16));
	wmi_put(r, 2u, 0u);

	/* 5G rules: 5180..5240 (active), 5260..5320 (DFS), 5745..5825 (active) */
	for (uint32_t i = 0u; i < 3u; i++) {
		uint8_t *slot = arr + (1u + i) * stride;
		uint16_t lo = (i == 0u) ? 5180u : (i == 1u ? 5260u : 5745u);
		uint16_t hi = (i == 0u) ? 5240u : (i == 1u ? 5320u : 5825u);
		uint32_t fl = (i == 1u) ? PEACH_WMI_REG_FLAG_RADAR : 0u;

		peach_wr32(slot, (PEACH_WMI_REG_RULE_EXT_WORDS * 4u) |
		    ((uint32_t)PEACH_WMI_TAG_REG_RULE_EXT << PEACH_WMI_TLV_TAG_SHIFT));
		r = slot + 4u;
		wmi_put(r, 0u, (uint32_t)lo | ((uint32_t)hi << 16));
		wmi_put(r, 1u, 80u | (23u << 16));
		wmi_put(r, 2u, fl);
	}
	sim_send_wmi(s, evbuf, wmi_end(&wr), 0u);
}

static void
sim_handle_wmi(struct sim_chip *s, const uint8_t *pay, uint32_t len)
{
	uint32_t cmd_id;
	const uint8_t *body;
	uint32_t body_len;
	uint8_t evbuf[512];
	struct peach_wmi_writer wr;
	uint8_t *ev;

	if (len < PEACH_WMI_HDR_BYTES)
		return;
	cmd_id = peach_rd32(pay) & PEACH_WMI_CMD_ID_MASK;
	body = pay + PEACH_WMI_HDR_BYTES;
	body_len = len - PEACH_WMI_HDR_BYTES;

	switch (cmd_id) {
	case PEACH_WMI_CMD_INIT: {
		uint32_t fsz = 0u, csz = 0u;
		const uint8_t *fixed = wmi_find(body, body_len, PEACH_WMI_TAG_INIT_CMD, &fsz);
		const uint8_t *cfg = wmi_find(body, body_len, PEACH_WMI_TAG_RESOURCE_CONFIG, &csz);

		assert(len == 392u);
		assert(fixed && fsz == 7u * 4u);
		assert(wmi_get(fixed, 0u) == 0x01000000u && wmi_get(fixed, 1u) == 0x00000699u &&
		    wmi_get(fixed, 2u) == 0x5f414351u && wmi_get(fixed, 3u) == 0x00004c4du);
		assert(cfg && csz == 87u * 4u && peach_rd32(cfg - 4u) == 0x004b015cu);
		assert(wmi_get(cfg, 13u) == PEACH_WMI_CFG_DECAP_ETHERNET);
		assert(wmi_get(cfg, 53u) == 0u);
		assert(wmi_get(cfg, 56u) == PEACH_WMI_CFG_PEER_MAP_UNMAP_VER);
		assert(wmi_get(cfg, 59u) == PEACH_WMI_CFG_EMA_MAX_PROFILE_PERIOD);
		assert(wmi_get(cfg, 62u) == PEACH_WMI_CFG_NUM_MAX_STA_VDEVS);
		assert(wmi_get(cfg, 68u) == PEACH_WMI_CFG_HOST_SERVICE_FLAGS);
		assert(wmi_get(cfg, 69u) == PEACH_WMI_CFG_W69);
		assert(wmi_get(cfg, 81u) == PEACH_WMI_CFG_STA_MLO_CONN_MAX_NUM);
		s->wmi_init_len = len;
		s->wmi_init_flag1 = wmi_get(cfg, 43u);
		s->wmi_init_flags2 = wmi_get(cfg, 67u);
		if (s->suppress_ready)
			break;
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_READY);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_READY_EVENT, 13u);
		wmi_put(ev, 8u, 0u); /* status = 0 */
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		sim_send_reg_event(s);
		break;
	}

	case PEACH_WMI_CMD_PDEV_SET_HW_MODE:
		sim_ord_push(s, ORD_WMI_DBS);
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_PDEV_SET_HW_MODE_RESP);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_PDEV_SET_HW_MODE_RESP, 3u);
		wmi_put(ev, 0u, 0u);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;

	case PEACH_WMI_CMD_STA_POWERSAVE_PARAM: {
		uint32_t sz = 0u;
		const uint8_t *c = wmi_find(body, body_len, PEACH_WMI_TAG_STA_PS_PARAM_CMD, &sz);

		if (c && sz >= 12u) {
			uint32_t param = wmi_get(c, 1u);
			uint32_t val = wmi_get(c, 2u);

			if (param == PEACH_WMI_STA_PS_PARAM_INACTIVITY_TIME)
				s->sta_ps_inactivity_ms = val;
		}
		s->sta_ps_cmds++;
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_DEBUG_MSG);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;
	}

	case PEACH_WMI_CMD_STA_POWERSAVE_MODE: {
		uint32_t sz = 0u;
		const uint8_t *c = wmi_find(body, body_len, PEACH_WMI_TAG_STA_PS_MODE_CMD, &sz);

		if (c && sz >= 8u) {
			s->sta_ps_last_mode = wmi_get(c, 1u);
			if (s->sta_ps_last_mode == PEACH_WMI_STA_PS_ON)
				s->sta_ps_mode_on_seen++;
		}
		s->sta_ps_cmds++;
		sim_ord_push(s, ORD_STA_PS_MODE);
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_DEBUG_MSG);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;
	}

	case PEACH_WMI_CMD_SCAN_CHAN_LIST: {
		uint32_t sz = 0u;
		const uint8_t *c = wmi_find(body, body_len, PEACH_WMI_TAG_SCAN_CHAN_LIST_CMD, &sz);

		if (c && sz >= 4u)
			s->scan_chan_total += wmi_get(c, 0u);
		/* Return credit via harmless debug event */
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_DEBUG_MSG);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;
	}

	case PEACH_WMI_CMD_VDEV_CREATE: {
		uint32_t sz = 0u;
		const uint8_t *c = wmi_find(body, body_len, PEACH_WMI_TAG_VDEV_CREATE_CMD, &sz);

		if (c && sz >= 20u)
			memcpy(s->vdev_mac, c + 12u, 6u);
		s->vdev_created = true;
		sim_ord_push(s, ORD_VDEV_CREATE);
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_DEBUG_MSG);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;
	}

	case PEACH_WMI_CMD_VDEV_DELETE:
		s->vdev_deleted = true;
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_VDEV_DELETE_RESP);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_VDEV_DELETE_RESP_EVENT, 2u);
		wmi_put(ev, 0u, 0u);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;

	case PEACH_WMI_CMD_START_SCAN: {
		uint32_t sz = 0u, scan_id = 1u;
		const uint8_t *c = wmi_find(body, body_len, PEACH_WMI_TAG_START_SCAN_CMD, &sz);

		if (c && sz >= PEACH_WMI_START_SCAN_WORDS * 4u) {
			scan_id = wmi_get(c, 0u);
			s->last_scan_id = scan_id;
			s->last_scan_req_id = wmi_get(c, 1u);
			s->last_scan_prio = wmi_get(c, 3u);
			s->last_scan_notify_mask = wmi_get(c, 4u);
			s->last_scan_dwell_active = wmi_get(c, 5u);
			s->last_scan_dwell_passive = wmi_get(c, 6u);
			s->last_scan_min_rest = wmi_get(c, 7u);
			s->last_scan_max_rest = wmi_get(c, 8u);
			s->last_scan_w39 = wmi_get(c, 39u);
		} else if (c && sz >= 4u) {
			scan_id = wmi_get(c, 0u);
		}
		__atomic_fetch_add(&s->start_scan_count, 1u, __ATOMIC_ACQ_REL);
		__atomic_store_n(&s->scan_started, true, __ATOMIC_RELEASE);

		if (s->scan_inject_stale_first && scan_id > 1u) {
			wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_SCAN);
			ev = wmi_struct(&wr, PEACH_WMI_TAG_SCAN_EVENT, 6u);
			wmi_put(ev, 0u, PEACH_WMI_SCAN_EV_COMPLETED);
			wmi_put(ev, 1u, PEACH_WMI_SCAN_REASON_CANCELLED);
			wmi_put(ev, 4u, scan_id - 1u);
			sim_send_wmi(s, evbuf, wmi_end(&wr), 0u);
		}

		if (!s->scan_skip_started) {
			wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_SCAN);
			ev = wmi_struct(&wr, PEACH_WMI_TAG_SCAN_EVENT, 6u);
			wmi_put(ev, 0u, PEACH_WMI_SCAN_EV_STARTED);
			wmi_put(ev, 1u, 0u);
			wmi_put(ev, 4u, scan_id);
			sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		}

		if (s->hold_scan_done)
			break;

		if (!s->scan_skip_started) {
			for (uint32_t i = 0u; i < s->ap_count; i++) {
				uint8_t bcn[512];
				uint32_t blen = sim_build_beacon(&s->aps[i], bcn, NULL, NULL);

				sim_send_mgmt_rx(s, s->aps[i].freq, s->aps[i].rssi, bcn, blen);
			}
		}

		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_SCAN);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_SCAN_EVENT, 6u);
		wmi_put(ev, 0u, s->scan_done_ev_type ? s->scan_done_ev_type : PEACH_WMI_SCAN_EV_COMPLETED);
		wmi_put(ev, 1u, s->scan_done_ev_type ? s->scan_done_reason : PEACH_WMI_SCAN_REASON_COMPLETED);
		wmi_put(ev, 4u, scan_id);
		sim_send_wmi(s, evbuf, wmi_end(&wr), s->scan_skip_started ? 1u : 0u);
		break;
	}

	case PEACH_WMI_CMD_STOP_SCAN: {
		uint32_t sz = 0u, scan_id = 1u;
		const uint8_t *c = wmi_find(body, body_len, PEACH_WMI_TAG_STOP_SCAN_CMD, &sz);

		if (c && sz >= 8u) {
			s->last_stop_scan_req_id = wmi_get(c, 0u);
			scan_id = wmi_get(c, 1u);
			s->last_stop_scan_id = scan_id;
		}
		__atomic_fetch_add(&s->stop_scan_count, 1u, __ATOMIC_ACQ_REL);
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_SCAN);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_SCAN_EVENT, 6u);
		wmi_put(ev, 0u, PEACH_WMI_SCAN_EV_COMPLETED);
		wmi_put(ev, 1u, PEACH_WMI_SCAN_REASON_CANCELLED);
		wmi_put(ev, 4u, scan_id);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;
	}

	case PEACH_WMI_CMD_PEER_CREATE: {
		uint32_t sz = 0u;
		const uint8_t *c = wmi_find(body, body_len, PEACH_WMI_TAG_PEER_CREATE_CMD, &sz);
		uint8_t pmap[20];

		assert(c && sz >= 12u);
		memcpy(s->peer_mac, c + 4u, 6u);
		s->peer_created = true;
		s->joined_ap_idx = -1;
		for (uint32_t i = 0u; i < s->ap_count; i++) {
			if (memcmp(s->aps[i].bssid, s->peer_mac, 6u) == 0) {
				s->joined_ap_idx = (int)i;
				break;
			}
		}
		sim_ord_push(s, ORD_PEER_CREATE);

		/* Send HTT_T2H_PEER_MAP2 or PEER_MAP3 on HTT ep */
		memset(pmap, 0, sizeof(pmap));
		if (s->use_peer_map3) {
			peach_wr32(pmap + 0u, PEACH_HTT_T2H_PEER_MAP3 | (0u << 8) | (7u << 16));
			memcpy(pmap + 4u, s->peer_mac, 6u);
			peach_wr32(pmap + 12u, 0x123u | (0x5u << 16)); /* hw_peer_id=0x123, cache_set=5 */
		} else {
			peach_wr32(pmap + 0u, PEACH_HTT_T2H_PEER_MAP2 | (0u << 8) | (7u << 16));
			memcpy(pmap + 4u, s->peer_mac, 6u);
			peach_wr16(pmap + 10u, 7u);      /* hw_peer_id */
			peach_wr32(pmap + 12u, 0x123u);  /* ast_hash */
		}
		sim_htc_send(s, s->htt_ep, pmap, sizeof(pmap), 0u, 0u);

		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_DEBUG_MSG);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;
	}

	case PEACH_WMI_CMD_PEER_SET_PARAM: {
		uint32_t sz = 0u;
		const uint8_t *c = wmi_find(body, body_len, PEACH_WMI_TAG_PEER_SET_PARAM_CMD, &sz);

		if (c && sz >= 20u) {
			uint32_t param = wmi_get(c, 3u);
			uint32_t val = wmi_get(c, 4u);

			if (param == PEACH_WMI_PEER_PARAM_DEFAULT_ROUTING) {
				assert(val == (PEACH_DP_RX_HASH_ENABLE | (PEACH_DP_REO_DEST_RING_1 << 1)));
				sim_ord_push(s, ORD_PEER_ROUTING);
			} else if (param == PEACH_WMI_PEER_PARAM_AUTHORIZE && val == 1u) {
				s->peer_authorized = true;
				sim_ord_push(s, ORD_AUTHORIZE);
			}
		}
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_DEBUG_MSG);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;
	}

	case PEACH_WMI_CMD_PEER_REORDER_QUEUE_SETUP: {
		uint32_t sz = 0u;
		const uint8_t *c = wmi_find(body, body_len, PEACH_WMI_TAG_REORDER_QUEUE_SETUP_CMD, &sz);

		assert(c && sz >= 36u);
		uint32_t tid = wmi_get(c, 3u);
		uint32_t qlo = wmi_get(c, 4u);
		uint32_t ba_vld = wmi_get(c, 7u);
		uint32_t ba_win = wmi_get(c, 8u);
		const uint8_t *qdesc = sim_va(s, qlo);

		/* Verify REO queue header magic and monotonic non-reused address */
		assert(((peach_rd32(qdesc) >> 8) & 0xffffffu) == PEACH_REO_QUEUE_MAGIC0);
		if (s->reo_setup_count > 0u && qlo <= s->reo_last_iova)
			s->reo_iova_monotonic = false;
		s->reo_last_iova = qlo;
		s->reo_setup_count++;
		if (ba_vld) {
			s->reo_ba_tid = tid;
			s->reo_ba_win = ba_win;
			s->reo_ba_valid = true;
		}
		if (s->reo_setup_count == 1u)
			sim_ord_push(s, ORD_REO_SETUP);

		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_DEBUG_MSG);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;
	}

	case PEACH_WMI_CMD_VDEV_START:
		s->vdev_started = true;
		sim_ord_push(s, ORD_VDEV_START);
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_VDEV_START_RESP);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_VDEV_START_RESP_EVENT, 5u);
		wmi_put(ev, 0u, 0u);
		wmi_put(ev, 3u, 0u); /* status = 0 */
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;

	case PEACH_WMI_CMD_MGMT_TX_SEND: {
		uint32_t sz = 0u;
		const uint8_t *c = wmi_find(body, body_len, PEACH_WMI_TAG_MGMT_TX_SEND_CMD, &sz);

		assert(c && sz >= 32u);
		uint32_t desc_id = wmi_get(c, 1u);
		uint32_t tx_freq = wmi_get(c, 2u);
		uint32_t frame_iova = wmi_get(c, 3u);
		uint32_t frame_len = wmi_get(c, 5u);
		const uint8_t *f = sim_va(s, frame_iova);
		uint8_t sub = f[0] & PEACH_DOT11_FC_SUBTYPE_MASK;
		bool drop_auth = (sub == PEACH_DOT11_SUBTYPE_AUTH &&
		    s->joined_ap_idx >= 0 && s->aps[s->joined_ap_idx].drop_auth);

		/* Always send MGMT TX completion */
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_MGMT_TX_COMPLETION);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_MGMT_TX_COMPL_EVENT, 4u);
		wmi_put(ev, 0u, desc_id);
		wmi_put(ev, 1u, drop_auth ? 3u : 0u); /* status = 3 on simulated off-chan/DFS auth drop */
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);

		if (sub == PEACH_DOT11_SUBTYPE_AUTH && frame_len >= 30u) {
			uint8_t resp[30];

			s->last_auth_freq = tx_freq;
			sim_ord_push(s, ORD_MGMT_AUTH);
			assert(memcmp(f + 10u, s->vdev_mac, 6u) == 0);
			if (!drop_auth) {
				peach_dot11_hdr(resp, PEACH_DOT11_SUBTYPE_AUTH, s->vdev_mac, s->peer_mac, s->peer_mac, 1u);
				peach_wr16(resp + 24u, 0u); /* Open */
				peach_wr16(resp + 26u, 2u); /* Seq 2 */
				peach_wr16(resp + 28u, 0u); /* Status 0 */
				sim_send_mgmt_rx(s, s->aps[s->joined_ap_idx].freq, -50, resp, sizeof(resp));
			}
		} else if (sub == PEACH_DOT11_SUBTYPE_ASSOC_REQ && frame_len >= 28u) {
			uint8_t resp[64];
			uint32_t at = PEACH_DOT11_HDR_BYTES;
			static const uint8_t k_rates[8] = { 0x8cu, 0x12u, 0x98u, 0x24u, 0xb0u, 0x48u, 0x60u, 0x6cu };
			static const uint8_t k_wmm[9] = { PEACH_DOT11_IE_VENDOR, 7u, 0x00u, 0x50u, 0xf2u, 0x02u, 0x01u, 0x01u, 0x00u };

			s->last_assoc_freq = tx_freq;
			sim_ord_push(s, ORD_MGMT_ASSOC);
			assert(memcmp(f + 10u, s->vdev_mac, 6u) == 0);
			peach_dot11_hdr(resp, PEACH_DOT11_SUBTYPE_ASSOC_RESP, s->vdev_mac, s->peer_mac, s->peer_mac, 2u);
			peach_wr16(resp + at + 0u, PEACH_DOT11_CAP_ESS);
			peach_wr16(resp + at + 2u, 0u);       /* status = 0 */
			peach_wr16(resp + at + 4u, 0xc005u);  /* AID = 5 */
			at += 6u;
			resp[at++] = PEACH_DOT11_IE_RATES;
			resp[at++] = 8u;
			memcpy(resp + at, k_rates, 8u);
			at += 8u;
			memcpy(resp + at, k_wmm, sizeof(k_wmm));
			at += sizeof(k_wmm);
			sim_send_mgmt_rx(s, s->aps[s->joined_ap_idx].freq, -50, resp, at);
		} else if (sub == PEACH_DOT11_SUBTYPE_ACTION && frame_len >= PEACH_BA_ADDBA_RESP_BYTES) {
			const uint8_t *b = f + PEACH_DOT11_HDR_BYTES;

			if (b[0] == PEACH_BA_CATEGORY && b[1] == PEACH_BA_ACTION_ADDBA_RESP) {
				uint16_t status = peach_rd16(b + 3u);
				uint16_t params = peach_rd16(b + 5u);
				uint16_t tid = (params >> 2) & 0xfu;
				uint16_t win = (params >> 6) & 0x3ffu;

				s->last_addba_freq = tx_freq;
				if (status == PEACH_BA_STATUS_SUCCESS && tid == s->reo_ba_tid && win > 0u && win <= 64u)
					s->addba_resp_ok = true;
			}
		} else if (sub == PEACH_DOT11_SUBTYPE_DEAUTH) {
			s->last_deauth_freq = tx_freq;
			s->deauth_tx_count++;
		}
		break;
	}

	case PEACH_WMI_CMD_PEER_ASSOC: {
		uint32_t sz = 0u;
		const uint8_t *c = wmi_find(body, body_len, PEACH_WMI_TAG_PEER_ASSOC_CMD, &sz);

		assert(c && sz >= 24u);
		s->last_peer_assoc_flags = wmi_get(c, 5u);
		sim_ord_push(s, ORD_PEER_ASSOC);
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_PEER_ASSOC_CONF);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_PEER_ASSOC_CONF_EVENT, 3u);
		wmi_put(ev, 0u, 0u);
		memcpy(ev + 4u, s->peer_mac, 6u);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;
	}

	case PEACH_WMI_CMD_VDEV_UP:
		s->vdev_up = true;
		sim_ord_push(s, ORD_VDEV_UP);
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_DEBUG_MSG);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);

		if (s->joined_ap_idx >= 0 && s->aps[s->joined_ap_idx].wpa2) {
			const struct sim_ap_cfg *ap = &s->aps[s->joined_ap_idx];
			uint8_t bcn[512];

			(void)sim_build_beacon(ap, bcn, s->ap_rsn_ie, &s->ap_rsn_len);
			peach_wpa_pmk((const uint8_t *)ap->passphrase, strlen(ap->passphrase),
			    (const uint8_t *)ap->ssid, strlen(ap->ssid), s->ap_pmk);
			memset(s->ap_anonce, 0xa1, 32u);
			for (unsigned i = 0u; i < 16u; i++)
				s->ap_gtk[i] = (uint8_t)(0x40u + i);
			s->ap_gtk_idx = 1u;
			s->ap_gtk_rsc = 0x112233445566ULL;
			s->ap_m2_ok = false;
			s->ap_m4_ok = false;
			s->ap_group_m2_ok = false;
			sim_ap_send_m1(s);
		}
		break;

	case PEACH_WMI_CMD_VDEV_INSTALL_KEY: {
		uint32_t sz = 0u, ksz = 0u;
		const uint8_t *c = wmi_find(body, body_len, PEACH_WMI_TAG_VDEV_INSTALL_KEY_CMD, &sz);
		const uint8_t *kb = wmi_find(body, body_len, PEACH_WMI_TAG_ARRAY_BYTE, &ksz);

		assert(c && sz >= 96u && kb);
		uint32_t key_idx = wmi_get(c, 3u);
		uint32_t flags = wmi_get(c, 4u);
		uint32_t key_len = wmi_get(c, 20u);

		if (flags == PEACH_WMI_KEY_PAIRWISE) {
			s->ptk_installed = true;
			s->ptk_after_m4_comp = s->ap_m4_ok && s->m4_comp_emitted;
			if (key_len == 16u && ksz >= 16u)
				memcpy(s->installed_ptk, kb, 16u);
			sim_ord_push(s, ORD_INSTALL_PTK);
		} else {
			s->gtk_install_count++;
			s->installed_gtk_idx = key_idx;
			s->installed_gtk_len = key_len;
			if (key_len <= sizeof(s->installed_gtk) && ksz >= key_len)
				memcpy(s->installed_gtk, kb, key_len);
			sim_ord_push(s, ORD_INSTALL_GTK);
		}

		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_VDEV_INSTALL_KEY_COMPLETE);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_VDEV_INSTALL_KEY_COMP_EV, 6u);
		wmi_put(ev, 0u, 0u);
		wmi_put(ev, 5u, 0u); /* status = 0 */
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;
	}

	case PEACH_WMI_CMD_VDEV_DOWN:
		s->vdev_down = true;
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_DEBUG_MSG);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;

	case PEACH_WMI_CMD_PEER_DELETE: {
		uint8_t unmap[12];

		s->peer_deleted = true;
		memset(unmap, 0, sizeof(unmap));
		peach_wr32(unmap + 0u, PEACH_HTT_T2H_PEER_UNMAP2 | (0u << 8) | (7u << 16));
		memcpy(unmap + 4u, s->peer_mac, 6u);
		sim_htc_send(s, s->htt_ep, unmap, sizeof(unmap), 0u, 0u);

		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_PEER_DELETE_RESP);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_PEER_DELETE_RESP_EVENT, 3u);
		wmi_put(ev, 0u, 0u);
		memcpy(ev + 4u, s->peer_mac, 6u);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;
	}

	case PEACH_WMI_CMD_PEER_UNMAP_RESPONSE: {
		uint32_t sz = 0u, isz = 0u;
		const uint8_t *c = wmi_find(body, body_len, PEACH_WMI_TAG_PEER_UNMAP_RESPONSE_CMD, &sz);
		const uint8_t *ids = wmi_find(body, body_len, PEACH_WMI_TAG_ARRAY_UINT32, &isz);

		assert(c && sz == 0u);
		assert(ids && isz == 4u);
		s->peer_unmap_resps++;
		s->last_peer_unmap_resp_id = wmi_get(ids, 0u);
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_DEBUG_MSG);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;
	}

	case PEACH_WMI_CMD_VDEV_STOP:
		s->vdev_stopped = true;
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_VDEV_STOPPED);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_VDEV_STOPPED_EVENT, 2u);
		wmi_put(ev, 0u, 0u);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;

	case PEACH_WMI_CMD_REQUEST_STATS: {
		uint8_t *blob, *pdev_s, *vdev_s;
		uint32_t total_bytes = (PEACH_WMI_PDEV_STATS_WORDS + PEACH_WMI_VDEV_STATS_WORDS) * 4u;

		s->stats_reqs++;
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_UPDATE_STATS);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_STATS_EVENT, PEACH_WMI_STATS_EVENT_WORDS);
		wmi_put(ev, 1u, 1u); /* 1 pdev */
		wmi_put(ev, 2u, 1u); /* 1 vdev */
		blob = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_BYTE, total_bytes);
		pdev_s = blob;
		vdev_s = blob + PEACH_WMI_PDEV_STATS_WORDS * 4u;
		wmi_put(pdev_s, 0u, (uint32_t)(s->stats_dbm_mode ? -95 : -93)); /* noise floor */
		wmi_put(vdev_s, 1u, (uint32_t)(s->stats_dbm_mode ? -51 : 41));  /* beacon_snr / dBm */
		wmi_put(vdev_s, 2u, (uint32_t)(s->stats_dbm_mode ? -54 : 39));  /* data_snr / dBm */
		wmi_put(vdev_s, 3u, 42u);             /* tx_frames */
		wmi_put(vdev_s, 7u, 99u);             /* rx_frames */
		wmi_put(vdev_s, 21u, 866700u);        /* last_tx_rate kbps */
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;
	}

	default:
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_DEBUG_MSG);
		sim_send_wmi(s, evbuf, wmi_end(&wr), 1u);
		break;
	}
}

static void
sim_process_ce_src(struct sim_chip *s, uint32_t pipe)
{
	struct sim_srng_hw *src = &s->ce_src[pipe];
	uint32_t entries = src->size_words / src->entry_words;
	volatile uint32_t *tp_ptr = (volatile uint32_t *)(void *)sim_va(s, src->ptr_iova);

	while (src->tp != src->hp) {
		uint8_t *d = sim_va(s, src->base_iova) + src->tp * src->entry_words * 4u;
		uint32_t iova = peach_rd32(d + 0u);
		uint32_t len = (peach_rd32(d + 4u) >> PEACH_CE_DESC_LEN_SHIFT) & PEACH_CE_DESC_LEN_MASK;
		const uint8_t *buf = sim_va(s, iova);

		src->tp = (src->tp + 1u) % entries;
		*tp_ptr = src->tp * src->entry_words;

		if (len >= PEACH_HTC_HDR_BYTES) {
			uint32_t w0 = peach_rd32(buf + 0u);
			uint8_t ep = (uint8_t)(w0 & PEACH_HTC_HDR_EP_MASK);
			uint32_t pay_len = w0 >> PEACH_HTC_HDR_LEN_SHIFT;

			if (PEACH_HTC_HDR_BYTES + pay_len <= len) {
				const uint8_t *pay = buf + PEACH_HTC_HDR_BYTES;

				if (ep == 0u)
					sim_handle_htc_ctrl(s, pay, pay_len);
				else if (ep == s->htt_ep)
					sim_handle_htt(s, pay, pay_len);
				else if (ep == s->wmi_ep)
					sim_handle_wmi(s, pay, pay_len);
			}
		}
	}
}

static void *
sim_m4_comp_timer(void *arg)
{
	struct sim_chip *s = (struct sim_chip *)arg;

	usleep(20000);
	pthread_mutex_lock(&s->lock);
	if (s->m4_comp_pending) {
		s->m4_comp_pending = false;
		s->m4_comp_emitted = true;
		sim_ord_push(s, ORD_EAPOL_M4_COMP);
		sim_post_tx_comp(s, s->m4_comp_cookie, s->m4_comp_iova);
	}
	pthread_mutex_unlock(&s->lock);
	return NULL;
}

static void
sim_process_dp_tcl(struct sim_chip *s)
{
	struct sim_srng_hw *r = &s->dp_tcl;
	uint32_t entries = r->size_words / r->entry_words;
	volatile uint32_t *tp_ptr = (volatile uint32_t *)(void *)sim_va(s, r->ptr_iova);

	while (r->tp != r->hp) {
		uint8_t *e = sim_va(s, r->base_iova) + r->tp * r->entry_words * 4u;
		uint32_t iova = peach_rd32(e + 0u);
		uint32_t cookie = (peach_rd32(e + 4u) >> 12) & 0xfffffu;
		uint32_t len = peach_rd32(e + 16u) & 0xffffu;
		const uint8_t *frame = sim_va(s, iova);
		uint16_t ethertype = (len >= 14u) ? (uint16_t)(((uint16_t)frame[12] << 8) | frame[13]) : 0u;

		r->tp = (r->tp + 1u) % entries;
		*tp_ptr = r->tp * r->entry_words;

		if (ethertype == PEACH_ETHERTYPE_EAPOL && len > 14u) {
			bool was_m4 = s->ap_m2_ok && !s->ap_m4_ok;

			(void)sim_ap_handle_eapol_tx(s, frame + 14u, len - 14u);
			if (was_m4 && s->ap_m4_ok && s->delay_m4_comp_polls > 0u) {
				s->m4_comp_pending = true;
				s->m4_comp_cookie = cookie;
				s->m4_comp_iova = iova;
				s->m4_timer_active = (pthread_create(&s->m4_timer_thr, NULL, sim_m4_comp_timer, s) == 0);
			} else {
				if (was_m4 && s->ap_m4_ok) {
					s->m4_comp_emitted = true;
					sim_ord_push(s, ORD_EAPOL_M4_COMP);
				}
				sim_post_tx_comp(s, cookie, iova);
			}
		} else {
			sim_post_tx_comp(s, cookie, iova);
			__atomic_fetch_add(&s->data_tx_count, 1u, __ATOMIC_ACQ_REL);
			if (len <= sizeof(s->last_tx_frame)) {
				memcpy(s->last_tx_frame, frame, len);
				s->last_tx_len = len;
			}
			if (s->echo_data_rx && len >= 14u && len <= PEACH_DP_FRAME_MAX) {
				uint8_t reply[PEACH_DP_FRAME_MAX];

				memcpy(reply, frame, len);
				memcpy(reply + 0u, frame + 6u, 6u);
				memcpy(reply + 6u, frame + 0u, 6u);
				if (len > 14u)
					reply[14] ^= 0xffu;
				sim_inject_rx_eth(s, reply, len);
			}
		}
	}
}

static void
sim_maybe_tick_m4_comp(struct sim_chip *s __unused)
{
}

static bool
sim_try_ring_r0_write(struct sim_srng_hw *r, uint32_t base, uint32_t off, uint32_t val)
{
	if (off < base || off >= base + 0x38u)
		return false;
	switch (off - base) {
	case PEACH_RING_BASE_LSB:
		r->base_iova = val;
		break;
	case PEACH_RING_BASE_MSB:
		r->size_words = (val >> PEACH_RING_BASE_MSB_SIZE_SHIFT) & PEACH_RING_BASE_MSB_SIZE_MASK;
		break;
	case PEACH_RING_ID:
		r->entry_words = val & PEACH_RING_ID_ENTRY_SIZE_MASK;
		r->ring_id = (val >> PEACH_RING_ID_RING_ID_SHIFT) & 0xffu;
		break;
	case PEACH_RING_MISC:
		r->misc = val;
		break;
	case PEACH_DST_RING_HP_ADDR_LO:
	case PEACH_SRC_RING_TP_ADDR_LO:
		r->ptr_iova = val;
		break;
	default:
		break;
	}
	return true;
}

/* ---- peach_mhi_* hooks backed by struct sim_chip -------------------------------------------------- */

bool
peach_mhi_dma_alloc(uint32_t size, uint32_t align, uint32_t *iova_out, void **va_out)
{
	struct sim_chip *s = g_sim;
	uint32_t off;

	pthread_mutex_lock(&s->lock);
	if (!align)
		align = 64u;
	off = (s->arena_used + align - 1u) & ~(align - 1u);
	assert(off + size <= SIM_ARENA_BYTES);
	s->arena_used = off + size;
	*iova_out = SIM_IOVA_BASE + off;
	*va_out = s->arena + off;
	pthread_mutex_unlock(&s->lock);
	return true;
}

bool
peach_mhi_dma_alloc_nc(uint32_t size, uint32_t align, uint32_t *iova_out, void **va_out)
{
	struct sim_chip *s = g_sim;

	assert(size <= 65536u); /* Section 3 hard invariant */
	pthread_mutex_lock(&s->lock);
	s->nc_allocs++;
	if (size > s->nc_max_size)
		s->nc_max_size = size;
	pthread_mutex_unlock(&s->lock);
	return peach_mhi_dma_alloc(size, align, iova_out, va_out);
}

void
peach_mhi_dma_clean(const void *va __unused, size_t len __unused)
{
	__atomic_fetch_add(&g_sim->clean_calls, 1u, __ATOMIC_RELAXED);
}

void
peach_mhi_dma_inval(void *va __unused, size_t len __unused)
{
	__atomic_fetch_add(&g_sim->inval_calls, 1u, __ATOMIC_RELAXED);
}

uint32_t
peach_mhi_chip_rd32(uint32_t off)
{
	struct sim_chip *s = g_sim;
	struct sim_reg *r;
	uint32_t val;

	pthread_mutex_lock(&s->lock);
	sim_maybe_tick_m4_comp(s);
	r = sim_find_reg(s, off, false);
	val = r ? r->val : 0u;
	pthread_mutex_unlock(&s->lock);
	return val;
}

void
peach_mhi_chip_wr32(uint32_t off, uint32_t val)
{
	struct sim_chip *s = g_sim;
	struct sim_reg *r;

	pthread_mutex_lock(&s->lock);
	sim_maybe_tick_m4_comp(s);
	r = sim_find_reg(s, off, true);
	r->val = val;

	/* DP SRNG R0 programming */
	(void)sim_try_ring_r0_write(&s->dp_tcl, PEACH_DP_TCL1_R0, off, val);
	(void)sim_try_ring_r0_write(&s->dp_txcomp, PEACH_DP_WBM2SW0_R0, off, val);
	(void)sim_try_ring_r0_write(&s->dp_reo, PEACH_DP_REO2SW1_R0, off, val);
	(void)sim_try_ring_r0_write(&s->dp_reo_exc, PEACH_DP_REO2SW0_R0, off, val);
	if (sim_try_ring_r0_write(&s->dp_rel3, PEACH_DP_WBM2SW0_R0 + 3u * PEACH_DP_WBM2SW_R0_STRIDE, off, val)) {
		if (off == PEACH_DP_WBM2SW0_R0 + 3u * PEACH_DP_WBM2SW_R0_STRIDE + PEACH_RING_MISC &&
		    (val & PEACH_RING_MISC_ENABLE) != 0u)
			s->dp_wbm2sw3_enabled = true;
	}
	(void)sim_try_ring_r0_write(&s->dp_idle, PEACH_DP_IDLE_LINK_R0, off, val);
	if (s->dp_idle_doorbell_rung && !s->dp_stopped &&
	    off == PEACH_DP_IDLE_LINK_R0 + PEACH_RING_MISC && val == 0u) {
		s->dp_stopped = true;
		sim_ord_push(s, ORD_DP_STOP);
	}

	/* DP R2 doorbells */
	if (off == PEACH_DP_IDLE_LINK_R2 && val > 0u) {
		s->dp_idle_doorbell_rung = true;
		sim_ord_push(s, ORD_DP_PROGRAM);
	}
	if (off == PEACH_DP_TCL1_R2 && s->dp_tcl.entry_words > 0u) {
		s->dp_tcl.hp = (val / s->dp_tcl.entry_words) % (s->dp_tcl.size_words / s->dp_tcl.entry_words);
		sim_process_dp_tcl(s);
	}

	/* CE0..4 R0 & R2 programming/doorbells */
	for (uint32_t p = 0u; p < PEACH_CE_HOST_PIPE_COUNT; p++) {
		uint32_t src_base = PEACH_UNIT_CE0_SRC + p * PEACH_CE_UNIT_STRIDE;
		uint32_t dst_base = PEACH_UNIT_CE0_DST + p * PEACH_CE_UNIT_STRIDE;

		(void)sim_try_ring_r0_write(&s->ce_src[p], src_base, off, val);
		(void)sim_try_ring_r0_write(&s->ce_dst[p], dst_base, off, val);
		(void)sim_try_ring_r0_write(&s->ce_status[p], dst_base + PEACH_CE_STATUS_RING_BASE, off, val);

		if (p == 0u && s->htc_ready_sent && !s->ce_stopped &&
		    off == src_base + PEACH_RING_MISC && val == 0u) {
			s->ce_stopped = true;
			sim_ord_push(s, ORD_CE_STOP);
		}

		if (off == src_base + PEACH_CE_R2_HP && s->ce_src[p].entry_words > 0u) {
			s->ce_src[p].hp = (val / s->ce_src[p].entry_words) %
			    (s->ce_src[p].size_words / s->ce_src[p].entry_words);
			sim_process_ce_src(s, p);
		}
		if (off == dst_base + PEACH_CE_R2_HP && s->ce_dst[p].entry_words > 0u) {
			s->ce_dst[p].hp = (val / s->ce_dst[p].entry_words) %
			    (s->ce_dst[p].size_words / s->ce_dst[p].entry_words);
			/* Once CE2 has RX buffers posted, emit HTC Ready */
			if (p == PEACH_CE_PIPE_MSG_IN && !s->htc_ready_sent && s->ce_dst[p].hp > 0u) {
				uint8_t ready[12];

				s->htc_ready_sent = true;
				peach_wr32(ready + 0u, PEACH_HTC_MSG_READY | (16u << PEACH_HTC_READY_CREDITS_SHIFT));
				peach_wr32(ready + 4u, 2048u | (9u << PEACH_HTC_READY_EP_SHIFT));
				peach_wr32(ready + 8u, 1u);
				sim_htc_send(s, 0u, ready, sizeof(ready), 0u, 0u);
			}
		}
	}

	pthread_mutex_unlock(&s->lock);
}

/* ---- Scenario setup/teardown helpers -------------------------------------------------------------- */

static void
sim_setup(void)
{
	static const uint8_t k_open_bssid[6] = { 0x10u, 0x20u, 0x30u, 0x40u, 0x50u, 0x01u };
	static const uint8_t k_wpa2_bssid[6] = { 0x10u, 0x20u, 0x30u, 0x40u, 0x50u, 0x02u };
	static const uint8_t k_2g_bssid[6]   = { 0x10u, 0x20u, 0x30u, 0x40u, 0x50u, 0x03u };

	fake_delay_divisor = 20u;
	g_sim = (struct sim_chip *)calloc(1u, sizeof(*g_sim));
	assert(g_sim != NULL);
	pthread_mutex_init(&g_sim->lock, NULL);
	g_sim->arena = (uint8_t *)calloc(1u, SIM_ARENA_BYTES);
	assert(g_sim->arena != NULL);
	g_sim->reo_iova_monotonic = true;
	g_sim->joined_ap_idx = -1;

	g_sim->aps[0].ssid = "PeachOpen5G";
	memcpy(g_sim->aps[0].bssid, k_open_bssid, 6u);
	g_sim->aps[0].freq = 5180u;
	g_sim->aps[0].rssi = -48;
	g_sim->aps[0].wpa2 = false;
	g_sim->aps[0].ht_vht_wmm = true;

	g_sim->aps[1].ssid = "PeachSecure5G";
	memcpy(g_sim->aps[1].bssid, k_wpa2_bssid, 6u);
	g_sim->aps[1].freq = 5200u;
	g_sim->aps[1].rssi = -51;
	g_sim->aps[1].wpa2 = true;
	g_sim->aps[1].passphrase = "peach-wpa2-secret-pass";
	g_sim->aps[1].ht_vht_wmm = true;

	g_sim->aps[2].ssid = "PeachLegacy2G";
	memcpy(g_sim->aps[2].bssid, k_2g_bssid, 6u);
	g_sim->aps[2].freq = 2437u;
	g_sim->aps[2].rssi = -62;
	g_sim->aps[2].wpa2 = false;
	g_sim->aps[2].ht_vht_wmm = false;

	g_sim->ap_count = 3u;
	boot_args = "";
	g_mhi_alive = true;
	g_mhi_poll_ok = true;
	g_mhi_ee = 2u;
	g_mhi_state = 2u;
	g_mhi_poll_calls = 0u;
	g_mhi_poll_fail_after = 0u;
	g_force_wake_ret = true;
	g_force_wake_on_calls = 0u;
	g_force_wake_off_calls = 0u;
	g_force_wake_held = false;
	__atomic_store_n(&g_sn4_active, true, __ATOMIC_RELEASE);
	__atomic_store_n(&g_sn4_active_calls, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&g_sn4_idle_calls, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&g_scan_should_abort, false, __ATOMIC_RELEASE);
}

static void
sim_teardown(void)
{
	if (g_sim) {
		if (g_sim->m4_timer_active) {
			pthread_join(g_sim->m4_timer_thr, NULL);
			g_sim->m4_timer_active = false;
		}
		pthread_mutex_destroy(&g_sim->lock);
		free(g_sim->arena);
		free(g_sim);
		g_sim = NULL;
	}
}

struct heard_collect {
	unsigned count;
	bool     saw_open;
	bool     saw_wpa2;
};

static void
collect_heard_cb(const struct hakios_sta_bss *bss, void *ctx)
{
	struct heard_collect *hc = (struct heard_collect *)ctx;

	hc->count++;
	if (bss->ssid_length == 11u && memcmp(bss->ssid, "PeachOpen5G", 11u) == 0)
		hc->saw_open = true;
	if (bss->ssid_length == 13u && memcmp(bss->ssid, "PeachSecure5G", 13u) == 0)
		hc->saw_wpa2 = true;
}

/* ---- Scenario 1: early_en0_and_mac ---------------------------------------------------------------- */

static void
scenario_early_en0_and_mac(void)
{
	static const uint8_t k_exp_def[6] = { 0x02u, 0x78u, 0x61u, 0x15u, 0x88u, 0x50u };
	static const uint8_t k_custom[6]  = { 0x02u, 0xaau, 0xbbu, 0xccu, 0xddu, 0xeeu };
	struct hakios_pcie_ep ep;

	sim_setup();
	memset(&ep, 0, sizeof(ep));

	/* 1a. Default deterministic MAC + idempotent double call */
	g_have_wifi_mac = false;
	peach_wifi_attach_early_en0();
	peach_wifi_attach_early_en0();
	CHECK(g_net_attach_calls == 1u, "early en0 attach must be idempotent (got %u)", g_net_attach_calls);
	CHECK(g_net_link != NULL, "en0 link must be attached");
	CHECK(strcmp(g_net_link->name, "WCN7861 (Peach)") == 0, "wrong en0 name");
	CHECK(g_net_link->unit == 0u && g_net_link->wireless && !g_net_link->up, "bad en0 flags");
	CHECK(memcmp(g_net_link->address, k_exp_def, 6u) == 0, "default deterministic MAC mismatch");

	/* 1b. Reset early attach state and verify custom wifi_mac= propagates identically to WMI_VDEV_CREATE */
	g_en0_attached = false;
	g_en0_mac_set = false;
	g_net_attach_calls = 0u;
	g_have_wifi_mac = true;
	memcpy(g_wifi_mac, k_custom, 6u);

	peach_wifi_attach_early_en0();
	CHECK(g_net_attach_calls == 1u, "re-attach after reset");
	CHECK(memcmp(g_net_link->address, k_custom, 6u) == 0, "custom wifi_mac mismatch on en0");

	CHECK(peach_wifi_start(&ep, false), "peach_wifi_start(full) failed");
	CHECK(g_sim->vdev_created, "WMI_VDEV_CREATE not sent");
	CHECK(memcmp(g_sim->vdev_mac, k_custom, 6u) == 0, "WMI_VDEV_CREATE MAC != en0 MAC");
	CHECK(g_sta_ops != NULL && memcmp(g_sta_ops->address, k_custom, 6u) == 0, "sta_ops MAC != en0 MAC");

	peach_wifi_stop();
	CHECK(g_sim->vdev_deleted, "VDEV not deleted on stop");
	{
		int o_dp_stop = sim_ord_first(g_sim, ORD_DP_STOP);
		int o_ce_stop = sim_ord_first(g_sim, ORD_CE_STOP);

		CHECK(o_dp_stop >= 0 && o_ce_stop >= 0 && o_dp_stop < o_ce_stop,
		    "peach_dp_stop MUST run before peach_ce_stop (dp_stop=%d ce_stop=%d)",
		    o_dp_stop, o_ce_stop);
	}
	CHECK(g_st == NULL, "g_st not cleared on stop");
	sim_teardown();
}

/* ---- Scenario 2: pcie5_scan_only_bench ------------------------------------------------------------ */

static void
scenario_pcie5_scan_only_bench(void)
{
	static const uint8_t k_wlfw[6] = { 0x02u, 0x11u, 0x22u, 0x33u, 0x44u, 0x55u };
	struct hakios_pcie_ep ep;

	sim_setup();
	memset(&ep, 0, sizeof(ep));
	g_have_wlfw_mac = true;
	memcpy(g_wlfw_mac, k_wlfw, 6u);

	CHECK(peach_wifi_start(&ep, true), "peach_wifi_start(scan_only) failed");
	CHECK(g_sim->htt_refill_after_dp, "CRITICAL: DP (WBM2SW3+idle) MUST be programmed BEFORE HTT refill!");
	CHECK(g_sim->htt_refill_rbm_seen == PEACH_DP_RBM_SW1, "CRITICAL: HTT refill RBM must be SW1 (6), got %u",
	    g_sim->htt_refill_rbm_seen);
	CHECK(g_sim->htt_rx_sel_mask == 0x3u, "HTT RX ring selection must configure both radios (mask=0x%x)",
	    g_sim->htt_rx_sel_mask);
	{
		int o_dp    = sim_ord_first(g_sim, ORD_DP_PROGRAM);
		int o_dbs   = sim_ord_first(g_sim, ORD_WMI_DBS);
		int o_vdev  = sim_ord_first(g_sim, ORD_VDEV_CREATE);
		int o_htt   = sim_ord_first(g_sim, ORD_HTT_REFILL);
		int o_rxsel = sim_ord_first(g_sim, ORD_HTT_RX_SEL);

		CHECK(o_dp >= 0 && o_dbs >= 0 && o_vdev >= 0 && o_htt >= 0 && o_rxsel >= 0 &&
		    o_dp < o_dbs && o_dbs < o_vdev && o_vdev < o_htt && o_htt < o_rxsel,
		    "PianoWifi init order violated: dp=%d dbs=%d vdev=%d htt=%d rxsel=%d",
		    o_dp, o_dbs, o_vdev, o_htt, o_rxsel);
	}
	CHECK(g_sim->sta_ps_cmds == 0u, "STA_PS must NOT be sent during pre-scan init (got %u)",
	    g_sim->sta_ps_cmds);
	CHECK(g_mhi_poll_calls > 0u, "peach_mhi_poll_events() must be called during bring-up");
	CHECK(logged("stage 2 ok") && logged("reo_gen=") && logged("idle_misc="),
	    "stage 2 read-only probe log missing");
	CHECK(memcmp(g_sim->vdev_mac, k_wlfw, 6u) == 0, "scan_only must prefer peach_wlfw_get_mac");
	CHECK(g_sim->nc_max_size <= 65536u, "NC alloc exceeded 64 KiB (%u)", g_sim->nc_max_size);
	CHECK(g_st != NULL && g_st->scan_count == 3u, "expected 3 APs heard, got %u", g_st ? g_st->scan_count : 0u);
	CHECK(logged("passive scan heard 3 AP(s)"), "scan summary log missing");
	CHECK(logged("PeachOpen5G") && logged("PeachSecure5G"), "AP SSIDs not logged");
	CHECK(g_sta_attach_calls == 0u, "scan_only must not attach sta_ops");

	peach_wifi_stop();
	CHECK(g_sim->vdev_deleted, "VDEV not deleted on scan_only stop");
	{
		int o_dp_stop = sim_ord_first(g_sim, ORD_DP_STOP);
		int o_ce_stop = sim_ord_first(g_sim, ORD_CE_STOP);

		CHECK(o_dp_stop >= 0 && o_ce_stop >= 0 && o_dp_stop < o_ce_stop,
		    "peach_dp_stop MUST run before peach_ce_stop on scan_only stop (dp_stop=%d ce_stop=%d)",
		    o_dp_stop, o_ce_stop);
	}
	CHECK(g_st == NULL, "g_st not freed on stop");
	sim_teardown();
}

/* ---- Scenario 3: open_join_tx_rx_ba_leave --------------------------------------------------------- */

static void
scenario_open_join_tx_rx_ba_leave(void)
{
	struct hakios_pcie_ep ep;
	struct hakios_sta_channel chans[64];
	struct hakios_sta_scan scan;
	struct hakios_sta_join join;
	struct hakios_sta_state *st_snap;
	struct heard_collect hc;
	uint8_t tx_pkt[64];
	struct fake_mbuf mbuf;
	unsigned nch;
	int rc;

	sim_setup();
	memset(&ep, 0, sizeof(ep));
	g_sim->echo_data_rx = true;

	peach_wifi_attach_early_en0();
	CHECK(peach_wifi_start(&ep, false), "peach_wifi_start(full) failed");
	CHECK(g_thread_named_peach == 1u, "peach-wifi thread not started");
	CHECK(g_sta_ops != NULL, "sta_ops not attached");

	nch = g_sta_ops->channels(chans, 64u);
	CHECK(nch >= 15u, "expected regulatory channels >= 15, got %u", nch);

	/* Scan & verify heard list */
	memset(&scan, 0, sizeof(scan));
	scan.passive = true;
	CHECK(g_sta_ops->scan(&scan) == 0, "scan failed");
	memset(&hc, 0, sizeof(hc));
	g_sta_ops->heard(collect_heard_cb, &hc);
	CHECK(hc.count == 3u && hc.saw_open && hc.saw_wpa2, "heard list incomplete (count=%u)", hc.count);

	/* Join Open 5 GHz VHT80 AP */
	memset(&join, 0, sizeof(join));
	memcpy(join.ssid, "PeachOpen5G", 11u);
	join.ssid_length = 11u;
	join.security = HAKIOS_STA_OPEN;
	rc = g_sta_ops->join(&join);
	CHECK(rc == 0, "Open join failed (rc=%d)", rc);

	/* Verify exact vdev_start_delay WMI order */
	{
		int o_peer = sim_ord_first(g_sim, ORD_PEER_CREATE);
		int o_rt   = sim_ord_first(g_sim, ORD_PEER_ROUTING);
		int o_reo  = sim_ord_first(g_sim, ORD_REO_SETUP);
		int o_vs   = sim_ord_first(g_sim, ORD_VDEV_START);
		int o_auth = sim_ord_first(g_sim, ORD_MGMT_AUTH);
		int o_ass  = sim_ord_first(g_sim, ORD_MGMT_ASSOC);
		int o_pa   = sim_ord_first(g_sim, ORD_PEER_ASSOC);
		int o_up   = sim_ord_first(g_sim, ORD_VDEV_UP);
		int o_ps   = sim_ord_first(g_sim, ORD_STA_PS_MODE);
		int o_aut  = sim_ord_first(g_sim, ORD_AUTHORIZE);

		CHECK(o_peer >= 0 && o_peer < o_rt && o_rt < o_reo && o_reo < o_vs &&
		    o_vs < o_auth && o_auth < o_ass && o_ass < o_pa && o_pa < o_up &&
		    o_up < o_ps && o_ps < o_aut,
		    "vdev_start_delay order violated: peer=%d rt=%d reo=%d vs=%d auth=%d assoc=%d pa=%d up=%d ps=%d aut=%d",
		    o_peer, o_rt, o_reo, o_vs, o_auth, o_ass, o_pa, o_up, o_ps, o_aut);
	}
	CHECK(g_sim->reo_setup_count == 17u && g_sim->reo_iova_monotonic, "17 monotonic REO queues expected (%u)",
	    g_sim->reo_setup_count);
	CHECK((g_sim->last_peer_assoc_flags & PEACH_WMI_PEER_FLAG_AUTH) != 0u &&
	    (g_sim->last_peer_assoc_flags & PEACH_WMI_PEER_FLAG_NEED_PTK_4WAY) == 0u,
	    "open join WMI_PEER_ASSOC must set AUTH without NEED_PTK_4WAY (flags=0x%x)",
	    g_sim->last_peer_assoc_flags);
	CHECK(g_net_link_up && g_net_link_up_events == 1u, "en0 link must be UP after join");

	st_snap = (struct hakios_sta_state *)calloc(1u, sizeof(*st_snap));
	g_sta_ops->state(st_snap);
	CHECK(st_snap->phase == HAKIOS_STA_JOINED, "phase != JOINED (%d)", st_snap->phase);
	CHECK(st_snap->tx_kind == HAKIOS_STA_RATE_VHT && st_snap->tx_mhz == 80u, "expected VHT80 (kind=%u mhz=%u)",
	    st_snap->tx_kind, st_snap->tx_mhz);

	/* Data TX/RX roundtrip through en0 -> TCL1 -> WBM2SW0 -> REO2SW1 -> hakios_net_input */
	memset(tx_pkt, 0, sizeof(tx_pkt));
	memcpy(tx_pkt + 0u, g_sim->aps[0].bssid, 6u);
	memcpy(tx_pkt + 6u, g_net_link->address, 6u);
	tx_pkt[12] = 0x08u; tx_pkt[13] = 0x00u; /* IPv4 */
	tx_pkt[14] = 0x45u; tx_pkt[15] = 0xaau;
	mbuf.data = tx_pkt;
	mbuf.length = sizeof(tx_pkt);
	CHECK(g_net_link->transmit(&mbuf, sizeof(tx_pkt)), "en0 transmit failed");
	WAIT_FOR(g_net_rx_count == 1u, 1000);
	CHECK(g_sim->data_tx_count == 1u, "data TX did not reach TCL1");
	CHECK(g_net_rx_count == 1u && g_net_last_rx_len == sizeof(tx_pkt) && g_net_last_rx[14] == (0x45u ^ 0xffu),
	    "echoed RX frame mismatch (rx_count=%u)", g_net_rx_count);

	/* Inject 802.11 ADDBA Request (TID=0, win=64, ssn=12) -> verify ReoPool setup + ADDBA Resp */
	{
		uint8_t addba[PEACH_DOT11_HDR_BYTES + PEACH_BA_ADDBA_REQ_BODY];
		uint8_t *b = addba + PEACH_DOT11_HDR_BYTES;

		peach_dot11_hdr(addba, PEACH_DOT11_SUBTYPE_ACTION,
		    g_net_link->address, g_sim->aps[0].bssid, g_sim->aps[0].bssid, 42u);
		b[0] = PEACH_BA_CATEGORY;
		b[1] = PEACH_BA_ACTION_ADDBA_REQ;
		b[2] = 0x07u; /* dialog token */
		peach_wr16(b + 3u, (uint16_t)(0x0002u | (0u << 2) | (64u << 6)));
		peach_wr16(b + 5u, 0u);
		peach_wr16(b + 7u, (uint16_t)(12u << 4));

		pthread_mutex_lock(&g_sim->lock);
		sim_send_mgmt_rx(g_sim, 5180u, -48, addba, sizeof(addba));
		pthread_mutex_unlock(&g_sim->lock);

		WAIT_FOR(g_sim->addba_resp_ok, 1000);
		CHECK(g_sim->reo_ba_valid && g_sim->reo_ba_tid == 0u && g_sim->reo_ba_win == 64u,
		    "ADDBA ReoPool setup failed");
		CHECK(g_sim->reo_setup_count == 18u && g_sim->reo_iova_monotonic, "ADDBA must use fresh monotonic ReoPool slot");
		CHECK(g_sim->addba_resp_ok, "ADDBA Response not received or invalid");
	}

	/* Quality poll (positive SNR mode) */
	CHECK(g_sta_ops->quality(), "quality() should report updated signal/rate");
	g_sta_ops->state(st_snap);
	CHECK(st_snap->noise == -93 && st_snap->bss.rssi == -52 && st_snap->tx_kbps == 866700u,
	    "quality stats mismatch (noise=%d rssi=%d kbps=%u)", st_snap->noise, st_snap->bss.rssi, st_snap->tx_kbps);

	/* Quality poll (db2dbm mode with negative dBm in beacon_snr: must NOT double-offset to -146!) */
	g_st->wmi.db2dbm = true;
	g_sim->stats_dbm_mode = true;
	CHECK(g_sta_ops->quality(), "quality() should report db2dbm update");
	g_sta_ops->state(st_snap);
	CHECK(st_snap->noise == -95 && st_snap->bss.rssi == -51 && st_snap->tx_kbps == 866700u,
	    "db2dbm quality stats mismatch (noise=%d rssi=%d kbps=%u)", st_snap->noise, st_snap->bss.rssi, st_snap->tx_kbps);
	g_sim->stats_dbm_mode = false;

	/* Clean leave */
	CHECK(g_sta_ops->leave() == 0, "leave() failed");
	CHECK(!g_net_link_up && g_net_link_down_events >= 1u, "en0 link must drop on leave");
	CHECK(g_sim->deauth_tx_count == 1u && g_sim->vdev_down && g_sim->peer_deleted && g_sim->vdev_stopped,
	    "leave teardown incomplete");
	g_sta_ops->state(st_snap);
	CHECK(st_snap->phase == HAKIOS_STA_IDLE, "phase != IDLE after leave");

	free(st_snap);
	peach_wifi_stop();
	{
		int o_dp_stop = sim_ord_first(g_sim, ORD_DP_STOP);
		int o_ce_stop = sim_ord_first(g_sim, ORD_CE_STOP);

		CHECK(o_dp_stop >= 0 && o_ce_stop >= 0 && o_dp_stop < o_ce_stop,
		    "peach_dp_stop MUST run before peach_ce_stop (dp_stop=%d ce_stop=%d)",
		    o_dp_stop, o_ce_stop);
	}
	CHECK(g_sim->vdev_deleted && g_st == NULL, "clean stop failed");
	sim_teardown();
}

/* ---- Scenario 4: wpa2_join_m4_barrier_rekey_kickout ----------------------------------------------- */

static void
scenario_wpa2_join_m4_barrier_rekey_kickout(void)
{
	struct hakios_pcie_ep ep;
	struct hakios_sta_join join;
	struct hakios_sta_state *st_snap;
	uint8_t tx_pkt[64];
	struct fake_mbuf mbuf;
	static const uint8_t k_new_gtk[16] = {
		0x90u, 0x91u, 0x92u, 0x93u, 0x94u, 0x95u, 0x96u, 0x97u,
		0x98u, 0x99u, 0x9au, 0x9bu, 0x9cu, 0x9du, 0x9eu, 0x9fu
	};
	int rc;

	sim_setup();
	memset(&ep, 0, sizeof(ep));
	g_sim->echo_data_rx = true;
	g_sim->delay_m4_comp_polls = 4u; /* Force M4 TX completion delay to test barrier! */

	peach_wifi_attach_early_en0();
	CHECK(peach_wifi_start(&ep, false), "peach_wifi_start(full) failed");

	/* Join WPA2-PSK AP (no pre-scan: tests automatic targeted scan inside join!) */
	memset(&join, 0, sizeof(join));
	memcpy(join.ssid, "PeachSecure5G", 13u);
	join.ssid_length = 13u;
	join.security = HAKIOS_STA_WPA2_PSK;
	memcpy(join.passphrase, "peach-wpa2-secret-pass", 22u);
	join.passphrase_length = 22u;

	rc = g_sta_ops->join(&join);
	CHECK(rc == 0, "WPA2-PSK join failed (rc=%d)", rc);
	CHECK((g_sim->last_peer_assoc_flags & PEACH_WMI_PEER_FLAG_NEED_PTK_4WAY) != 0u &&
	    (g_sim->last_peer_assoc_flags & PEACH_WMI_PEER_FLAG_AUTH) == 0u,
	    "WPA2 join WMI_PEER_ASSOC must set NEED_PTK_4WAY without AUTH (flags=0x%x)",
	    g_sim->last_peer_assoc_flags);

	/* CRITICAL: verify M4 TX completion BEFORE PTK install, PTK+GTK keys, AUTHORIZE=1 */
	CHECK(g_sim->ap_m2_ok && g_sim->ap_m4_ok, "AP did not complete 4-way handshake");
	CHECK(g_sim->ptk_installed && g_sim->ptk_after_m4_comp,
	    "CRITICAL BARRIER VIOLATED: PTK installed before M4 TX completion on WBM2SW0!");
	{
		int o_m4tx   = sim_ord_first(g_sim, ORD_EAPOL_M4_TX);
		int o_m4comp = sim_ord_first(g_sim, ORD_EAPOL_M4_COMP);
		int o_ptk    = sim_ord_first(g_sim, ORD_INSTALL_PTK);
		int o_gtk    = sim_ord_first(g_sim, ORD_INSTALL_GTK);
		int o_authz  = sim_ord_first(g_sim, ORD_AUTHORIZE);

		CHECK(o_m4tx >= 0 && o_m4tx < o_m4comp && o_m4comp < o_ptk && o_ptk < o_gtk && o_gtk < o_authz,
		    "4-way key install order wrong: m4tx=%d m4comp=%d ptk=%d gtk=%d authz=%d",
		    o_m4tx, o_m4comp, o_ptk, o_gtk, o_authz);
	}
	CHECK(memcmp(g_sim->installed_ptk, g_sim->ap_ptk + 32u, 16u) == 0, "installed PTK != AP TK");
	CHECK(g_sim->gtk_install_count == 1u && g_sim->installed_gtk_idx == 1u &&
	    memcmp(g_sim->installed_gtk, g_sim->ap_gtk, 16u) == 0, "installed GTK mismatch");
	CHECK(g_sim->peer_authorized && g_net_link_up, "peer must be authorized and en0 UP");

	/* Data TX/RX roundtrip */
	memset(tx_pkt, 0, sizeof(tx_pkt));
	memcpy(tx_pkt + 0u, g_sim->aps[1].bssid, 6u);
	memcpy(tx_pkt + 6u, g_net_link->address, 6u);
	tx_pkt[12] = 0x08u; tx_pkt[13] = 0x06u; /* ARP */
	tx_pkt[14] = 0x12u;
	mbuf.data = tx_pkt;
	mbuf.length = sizeof(tx_pkt);
	CHECK(g_net_link->transmit(&mbuf, sizeof(tx_pkt)), "WPA2 data TX failed");
	WAIT_FOR(g_net_rx_count == 1u, 1000);
	CHECK(g_net_rx_count == 1u && g_net_last_rx[14] == (0x12u ^ 0xffu), "WPA2 data RX echo failed");

	/* Live Group Key Rekey (GTK idx 2) */
	sim_ap_trigger_group_rekey(g_sim, 2u, k_new_gtk, 0xabcdef012345ULL);
	WAIT_FOR(g_sim->gtk_install_count == 2u, 1000);
	CHECK(g_sim->ap_group_m2_ok, "Group Key M2 not verified by AP");
	CHECK(g_sim->gtk_install_count == 2u && g_sim->installed_gtk_idx == 2u &&
	    memcmp(g_sim->installed_gtk, k_new_gtk, 16u) == 0, "rekeyed GTK not installed properly");

	/* AP Kickout -> must drop link and notify hakios_sta_lost(ENETDOWN) */
	{
		uint8_t evbuf[64];
		struct peach_wmi_writer wr;
		uint8_t *ev;

		pthread_mutex_lock(&g_sim->lock);
		wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_PEER_STA_KICKOUT);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_PEER_STA_KICKOUT_EVENT, 4u);
		memcpy(ev, g_sim->aps[1].bssid, 6u);
		wmi_put(ev, 2u, 1u);
		sim_send_wmi(g_sim, evbuf, wmi_end(&wr), 0u);
		pthread_mutex_unlock(&g_sim->lock);
	}
	WAIT_FOR(g_sta_lost_calls == 1u, 1000);
	CHECK(g_sta_lost_calls == 1u && g_sta_lost_err == ENETDOWN, "hakios_sta_lost(ENETDOWN) not called");
	CHECK(!g_net_link_up, "en0 link must go DOWN on kickout");
	CHECK(logged("peach: disconnect cause=kickout reason=1"), "kickout disconnect log missing");

	st_snap = (struct hakios_sta_state *)calloc(1u, sizeof(*st_snap));
	g_sta_ops->state(st_snap);
	CHECK(st_snap->phase == HAKIOS_STA_IDLE && st_snap->last_error == ENETDOWN,
	    "state after kickout wrong (phase=%d err=%d)", st_snap->phase, st_snap->last_error);
	free(st_snap);

	peach_wifi_stop();
	CHECK(g_sim->vdev_deleted && g_st == NULL, "clean stop failed");
	sim_teardown();
}

/* ---- Scenario 5: bad_passphrase_and_quiesce_nolock ------------------------------------------------ */

static void
scenario_bad_passphrase_and_quiesce_nolock(void)
{
	struct hakios_pcie_ep ep;
	struct hakios_sta_join join;
	struct hakios_sta_state *st_snap;
	int rc;

	sim_setup();
	memset(&ep, 0, sizeof(ep));
	peach_wifi_attach_early_en0();
	CHECK(peach_wifi_start(&ep, false), "peach_wifi_start(full) failed");

	/* Wrong passphrase -> AP rejects M2 MIC & sends Deauth -> clean rollback with EAUTH */
	memset(&join, 0, sizeof(join));
	memcpy(join.ssid, "PeachSecure5G", 13u);
	join.ssid_length = 13u;
	join.security = HAKIOS_STA_WPA2_PSK;
	memcpy(join.passphrase, "wrong-passphrase-12345", 22u);
	join.passphrase_length = 22u;

	rc = g_sta_ops->join(&join);
	CHECK(rc == EAUTH, "wrong passphrase must fail with EAUTH, got %d", rc);
	CHECK(!g_net_link_up, "en0 link must stay DOWN after failed join");
	CHECK(g_sim->vdev_down && g_sim->peer_deleted && g_sim->vdev_stopped, "rollback did not clean up VDEV/peer");
	CHECK(!g_sim->ptk_installed && !g_sim->peer_authorized, "keys/authorize must NOT happen on bad passphrase");

	st_snap = (struct hakios_sta_state *)calloc(1u, sizeof(*st_snap));
	g_sta_ops->state(st_snap);
	CHECK(st_snap->phase == HAKIOS_STA_IDLE && st_snap->last_error == EAUTH,
	    "state after bad passphrase wrong (phase=%d err=%d)", st_snap->phase, st_snap->last_error);

	/* Re-join Open AP after rollback to prove clean recovery */
	memset(&join, 0, sizeof(join));
	memcpy(join.ssid, "PeachOpen5G", 11u);
	join.ssid_length = 11u;
	join.security = HAKIOS_STA_OPEN;
	CHECK(g_sta_ops->join(&join) == 0, "Open join after rollback failed");
	CHECK(g_net_link_up, "en0 must be UP after recovery join");

	/* Lock-free, sleep-free quiesce */
	peach_wifi_quiesce_nolock();
	CHECK(peach_sta_quiesced(), "quiesce flag not set");

	/* Stop cleanly after quiesce without deadlock or crash */
	peach_wifi_stop();
	CHECK(g_st == NULL && !g_net_link_up, "stop after quiesce failed");

	free(st_snap);
	sim_teardown();
}

/* ---- Scenario 6: mhi_poll_events_abort ------------------------------------------------------------ */

static void
scenario_mhi_poll_events_abort(void)
{
	struct hakios_pcie_ep ep;
	struct hakios_sta_join join;

	memset(&ep, 0, sizeof(ep));

	/* 6a. Immediate abort when peach_mhi_poll_events() returns false before stage 1 */
	sim_setup();
	g_mhi_poll_ok = false;
	CHECK(!peach_wifi_start(&ep, true), "peach_wifi_start must abort when peach_mhi_poll_events() is false");
	CHECK(g_mhi_poll_calls >= 1u, "peach_mhi_poll_events() was not called");
	CHECK(!g_sim->dp_idle_doorbell_rung && !g_sim->htc_ready_sent && !g_sim->vdev_created,
	    "no HW init should run after MHI poll failure");
	CHECK(g_st == NULL, "g_st must remain NULL on failed start");
	sim_teardown();

	/* 6b. Mid-bringup abort when peach_mhi_poll_events() starts returning false at stage 4/5 */
	sim_setup();
	g_mhi_poll_fail_after = 3u;
	CHECK(!peach_wifi_start(&ep, true), "peach_wifi_start must abort mid-bringup on MHI poll failure");
	CHECK(g_st == NULL, "g_st must be NULL after mid-bringup abort");
	CHECK(!g_sim->vdev_created && g_sim->htt_refill_iova == 0u,
	    "later stages must not execute after MHI poll abort");
	sim_teardown();

	/* 6c. Live peach-wifi thread aborts cleanly & drops link when peach_mhi_poll_events() returns false */
	sim_setup();
	peach_wifi_attach_early_en0();
	CHECK(peach_wifi_start(&ep, false), "peach_wifi_start(full) failed");

	memset(&join, 0, sizeof(join));
	memcpy(join.ssid, "PeachOpen5G", 11u);
	join.ssid_length = 11u;
	join.security = HAKIOS_STA_OPEN;
	CHECK(g_sta_ops->join(&join) == 0, "Open join failed before MHI abort test");
	CHECK(g_net_link_up, "en0 must be UP before MHI abort");

	__atomic_store_n(&g_mhi_poll_ok, false, __ATOMIC_RELEASE);
	WAIT_FOR(g_st != NULL && g_st->thread_exited, 1500);
	CHECK(g_st != NULL && g_st->thread_exited, "peach-wifi thread did not exit on MHI poll failure");
	CHECK(g_sta_lost_calls >= 1u && g_sta_lost_err == ENETDOWN,
	    "hakios_sta_lost(ENETDOWN) not called on MHI poll failure");
	CHECK(!g_net_link_up, "en0 link must drop on MHI poll failure");

	peach_wifi_stop();
	CHECK(g_st == NULL, "peach_wifi_stop did not clear g_st after MHI poll abort");
	sim_teardown();
}

/* ---- Scenario 7: pcie_wifi_stop_bisect ------------------------------------------------------------ */

static void
scenario_pcie_wifi_stop_bisect(void)
{
	struct hakios_pcie_ep ep;

	memset(&ep, 0, sizeof(ep));

	/* 7a. pcie_wifi_stop=2: stops cleanly after dp_program + RO probe, before CE/HTC/WMI/HTT */
	sim_setup();
	boot_args = "pcie_wifi_stop=2";
	CHECK(peach_wifi_start(&ep, true), "peach_wifi_start with pcie_wifi_stop=2 must return true");
	CHECK(g_sim->dp_idle_doorbell_rung, "stage 2 must have completed dp_program");
	CHECK(!g_sim->htc_ready_sent && !g_sim->vdev_created && g_sim->htt_refill_iova == 0u,
	    "stage 2 must stop before CE/HTC/WMI/HTT");
	CHECK(logged("stage 2 ok") && logged("reo_gen=") && logged("idle_misc="),
	    "stage 2 probe checkpoint missing");
	CHECK(logged("stopped cleanly at stage 2"), "stage 2 early stop log missing");

	peach_wifi_stop();
	CHECK(g_sim->dp_stopped, "peach_dp_stop must run on stage 2 teardown");
	CHECK(!g_sim->ce_stopped, "peach_ce_stop must not run when CE was never started");
	CHECK(g_st == NULL, "g_st not cleared on stage 2 stop");
	sim_teardown();

	/* 7b. pcie_wifi_stop=6: stops cleanly after DBS+MAC+PDEV+REG+SCAN_CHAN_LIST+VDEV, before HTT */
	sim_setup();
	boot_args = "pcie_wifi_stop=6";
	CHECK(peach_wifi_start(&ep, true), "peach_wifi_start with pcie_wifi_stop=6 must return true");
	CHECK(g_sim->dp_idle_doorbell_rung && g_sim->htc_ready_sent && g_sim->vdev_created,
	    "stage 6 must have completed DP, CE/HTC, WMI, DBS, and VDEV_CREATE");
	CHECK(sim_ord_first(g_sim, ORD_WMI_DBS) >= 0 && sim_ord_first(g_sim, ORD_VDEV_CREATE) >= 0,
	    "stage 6 missing DBS or VDEV_CREATE");
	CHECK(g_sim->htt_refill_iova == 0u && g_sim->htt_rx_sel_mask == 0u,
	    "stage 6 must stop strictly BEFORE HTT init");
	CHECK(g_sim->sta_ps_cmds == 0u, "STA_PS must not run in stage 6");
	CHECK(g_st != NULL && g_st->scan_count == 0u, "passive scan must not run in stage 6");
	CHECK(logged("stage 6 ok") && logged("stopped cleanly at stage 6"),
	    "stage 6 early stop logs missing");

	peach_wifi_stop();
	CHECK(g_sim->vdev_deleted, "VDEV not deleted on stage 6 stop");
	{
		int o_fw_on   = sim_ord_first(g_sim, ORD_FORCE_WAKE_ON);
		int o_dp_prog = sim_ord_first(g_sim, ORD_DP_PROGRAM);
		int o_dp_stop = sim_ord_first(g_sim, ORD_DP_STOP);
		int o_ce_stop = sim_ord_first(g_sim, ORD_CE_STOP);
		int o_fw_off  = sim_ord_first(g_sim, ORD_FORCE_WAKE_OFF);

		CHECK(o_fw_on >= 0 && o_dp_prog >= 0 && o_fw_on < o_dp_prog,
		    "force_wake(true) MUST run before dp_program (fw_on=%d dp_prog=%d)",
		    o_fw_on, o_dp_prog);
		CHECK(o_dp_stop >= 0 && o_ce_stop >= 0 && o_dp_stop < o_ce_stop,
		    "peach_dp_stop MUST run before peach_ce_stop on stage 6 stop (dp_stop=%d ce_stop=%d)",
		    o_dp_stop, o_ce_stop);
		CHECK(o_fw_off >= 0 && o_ce_stop < o_fw_off,
		    "force_wake(false) MUST run after peach_ce_stop (ce_stop=%d fw_off=%d)",
		    o_ce_stop, o_fw_off);
		CHECK(g_force_wake_on_calls == 1u && g_force_wake_off_calls == 1u && !g_force_wake_held,
		    "force_wake enable/disable must balance (on=%u off=%u held=%d)",
		    g_force_wake_on_calls, g_force_wake_off_calls, g_force_wake_held ? 1 : 0);
	}
	CHECK(g_st == NULL, "g_st not cleared on stage 6 stop");
	sim_teardown();
}

/* ---- Scenario 8: wmi_stage5_forensics ------------------------------------------------------------- */

static void
scenario_wmi_stage5_forensics(void)
{
	struct hakios_pcie_ep ep;

	memset(&ep, 0, sizeof(ep));

	/* 8a. >2048 B WMI_EVT_SERVICE_READY end-to-end through peach_wifi_start() + concise Stage 5 ok log */
	sim_setup();
	g_sim->large_svc_ready = true;
	boot_args = "pcie_wifi_stop=5";
	CHECK(peach_wifi_start(&ep, true), "peach_wifi_start with >2048 B SERVICE_READY failed");
	CHECK(g_st != NULL && g_st->ce.htc_bad == 0u && g_st->ce.ce_dropped == 0u,
	    "large SERVICE_READY caused htc_bad=%u ce_dropped=%u",
	    g_st ? g_st->ce.htc_bad : 99u, g_st ? g_st->ce.ce_dropped : 99u);
	CHECK(g_sim->wmi_init_len == 392u, "WMI_INIT total len must be 392B (got %u)", g_sim->wmi_init_len);
	CHECK(logged("WMI_INIT sent len=392") && logged("WMI_READY ok"),
	    "concise WMI_INIT / WMI_READY logs missing");
	CHECK(logged("stage 5 ok") && logged("rf_chains=2") && logged("mem_chunks=0") && logged("wmi_rx="),
	    "stage 5 ok concise summary missing");
	peach_wifi_stop();
	CHECK(g_force_wake_on_calls == 1u && g_force_wake_off_calls == 1u && !g_force_wake_held,
	    "force_wake not released on stage 5 stop");
	sim_teardown();

	/* 8b. Stage 5 WMI READY timeout logs ONE compact forensic line & releases force_wake */
	sim_setup();
	fake_delay_divisor = 500u;
	g_sim->suppress_ready = true;
	g_mhi_ee = 2u;
	g_mhi_state = 2u;
	CHECK(!peach_wifi_start(&ep, true), "peach_wifi_start must fail when WMI_EVT_READY is suppressed");
	CHECK(g_st == NULL, "g_st must be NULL after stage 5 failure");
	CHECK(g_force_wake_on_calls == 1u && g_force_wake_off_calls == 1u && !g_force_wake_held,
	    "force_wake must be released on start failure rollback");
	CHECK(logged("peach: WMI READY fail step=5 ee=0x2 mhi=0x2 dead=0 sr=10100 rst=0x0"),
	    "stage 5 forensic prefix missing");
	CHECK(logged("mem=0/0 wmi=") && logged("ev=0x4022 ce=") && logged("htc=") &&
	    logged("cr=") && logged("c1=") && logged("c2=") && logged("c3="),
	    "stage 5 forensic counters/ring pointers missing");
	sim_teardown();

	/* 8c. ColorOS SERVICE_AVAILABLE (svc 162/163/290) + PEER_MAP3 + WMI_PEER_UNMAP_RESPONSE + force_wake warn */
	{
		struct hakios_sta_join join;

		sim_setup();
		g_sim->emit_svc_avail = true;
		g_sim->use_peer_map3 = true;
		g_force_wake_ret = false; /* verify warning + continue when force_wake(true) returns false */
		peach_wifi_attach_early_en0();
		CHECK(peach_wifi_start(&ep, false), "peach_wifi_start with svc162/163/290 + force_wake=false failed");
		CHECK(logged("warning: force_wake(true) failed"), "force_wake warning log missing");
		CHECK(g_force_wake_on_calls == 1u && g_force_wake_off_calls == 0u,
		    "force_wake(false) should not run when force_wake(true) failed");
		CHECK(g_sim->wmi_init_flag1 == (PEACH_WMI_CFG_FLAG1_BASE |
		    PEACH_WMI_CFG_FLAG1_NEW_HTT_MSG_FMT | PEACH_WMI_CFG_FLAG1_PEER_UNMAP_CONF) &&
		    (g_sim->wmi_init_flag1 & ((1u << 19) | (1u << 20))) == ((1u << 19) | (1u << 20)),
		    "flag1 mismatch with wire bits 176+182 (got 0x%x)", g_sim->wmi_init_flag1);
		CHECK(g_sim->wmi_init_flags2 == (PEACH_WMI_CFG_FLAGS2_BASE | PEACH_WMI_CFG_FLAGS2_SVC290) &&
		    ((g_sim->wmi_init_flags2 >> 4) & 3u) == 2u,
		    "flags2 mismatch with wire bit 365 (got 0x%x)", g_sim->wmi_init_flags2);
		CHECK(logged("svc=111") && g_st != NULL && g_st->wmi.db2dbm,
		    "expected svc=111 and db2dbm=1 from wire bits 176/182/196/365 with seg_off=128");

		memset(&join, 0, sizeof(join));
		memcpy(join.ssid, "PeachOpen5G", 11u);
		join.ssid_length = 11u;
		join.security = HAKIOS_STA_OPEN;
		CHECK(g_sta_ops->join(&join) == 0, "Open join with PEER_MAP3 failed");
		CHECK(g_st != NULL && g_st->dp.search_index == 0x123u && g_st->dp.cache_set == 5u,
		    "PEER_MAP3 search_index/cache_set mismatch (%#x / %u)",
		    g_st ? g_st->dp.search_index : 0u, g_st ? g_st->dp.cache_set : 0u);
		CHECK(g_sta_ops->leave() == 0, "leave failed");
		WAIT_FOR(g_sim->peer_unmap_resps >= 1u, 1000);
		CHECK(g_sim->peer_unmap_resps == 1u && g_sim->last_peer_unmap_resp_id == 7u,
		    "WMI_PEER_UNMAP_RESPONSE not sent on PEER_UNMAP2 (cnt=%u id=%u)",
		    g_sim->peer_unmap_resps, g_sim->last_peer_unmap_resp_id);
		peach_wifi_stop();
		CHECK(g_force_wake_off_calls == 0u, "unbalanced force_wake(false) after failed enable");
		sim_teardown();
	}
}

/* ---- Scenario 9: stage8_rollback_and_teardown_safety ---------------------------------------------- */

struct stage8_thr_arg {
	struct hakios_pcie_ep ep;
	bool                  ok;
};

static void *
stage8_start_worker(void *arg)
{
	struct stage8_thr_arg *a = (struct stage8_thr_arg *)arg;

	a->ok = peach_wifi_start(&a->ep, true);
	return NULL;
}

struct submit_thr_arg {
	bool is_scan;
	int  rc;
};

static void *
submit_cmd_worker(void *arg)
{
	struct submit_thr_arg *a = (struct submit_thr_arg *)arg;
	struct hakios_sta_scan scan;

	if (a->is_scan) {
		memset(&scan, 0, sizeof(scan));
		scan.passive = true;
		a->rc = g_sta_ops->scan(&scan);
	} else {
		a->rc = g_sta_ops->power(true);
	}
	return NULL;
}

static void
scenario_stage8_rollback_and_teardown_safety(void)
{
	struct hakios_pcie_ep ep;

	memset(&ep, 0, sizeof(ep));

	/* 9a. Stage-8 concurrent stop + quiesce during passive scan: ZERO double-free & g_st stays NULL */
	{
		struct stage8_thr_arg arg;
		pthread_t thr;

		sim_setup();
		g_sim->hold_scan_done = true;
		memset(&arg, 0, sizeof(arg));
		CHECK(pthread_create(&thr, NULL, stage8_start_worker, &arg) == 0,
		    "spawn stage8_start_worker");

		WAIT_FOR(__atomic_load_n(&g_sim->scan_started, __ATOMIC_ACQUIRE), 2000);
		CHECK(__atomic_load_n(&g_sim->scan_started, __ATOMIC_ACQUIRE),
		    "stage 8 passive scan did not start");

		/* g_st must NOT be published while Stage-8 scan is still in flight */
		lck_mtx_lock(&peach_sta_lock);
		CHECK(g_st == NULL, "g_st must remain NULL while Stage-8 scan is in flight");
		lck_mtx_unlock(&peach_sta_lock);

		/* Race peach_wifi_stop() and peach_wifi_quiesce_nolock() against Stage-8 scan */
		peach_wifi_stop();
		peach_wifi_quiesce_nolock();
		peach_wifi_stop();

		pthread_join(thr, NULL);
		CHECK(!arg.ok, "Stage-8 start must return false when aborted mid-scan");
		CHECK(g_st == NULL, "g_st must be NULL after Stage-8 rollback");
		peach_wifi_stop(); /* idempotent no-op, no double-free */
		sim_teardown();
	}

	/* 9b. pcie_wifi_stop=8 publishes g_st after scan and peach_wifi_stop() frees st exactly once */
	sim_setup();
	boot_args = "pcie_wifi_stop=8";
	CHECK(peach_wifi_start(&ep, false), "peach_wifi_start with pcie_wifi_stop=8 failed");
	CHECK(g_st != NULL && g_st->scan_count == 3u, "pcie_wifi_stop=8 must publish g_st after scan");
	peach_wifi_stop();
	peach_wifi_stop(); /* second stop must be a safe no-op */
	CHECK(g_st == NULL, "g_st must be NULL after pcie_wifi_stop=8 teardown");
	sim_teardown();

	/* 9c. pcie=6 teardown with in-flight + queued sta_ops callers (active_callers refcount prevents UAF) */
	{
		struct submit_thr_arg a_scan = { .is_scan = true, .rc = -1 };
		struct submit_thr_arg a_pwr  = { .is_scan = false, .rc = -1 };
		pthread_t t_scan, t_pwr;

		sim_setup();
		g_sim->hold_scan_done = true;
		peach_wifi_attach_early_en0();
		CHECK(peach_wifi_start(&ep, false), "peach_wifi_start(full) failed for 9c");

		CHECK(pthread_create(&t_scan, NULL, submit_cmd_worker, &a_scan) == 0, "spawn scan caller");
		WAIT_FOR(__atomic_load_n(&g_sim->scan_started, __ATOMIC_ACQUIRE), 2000);
		CHECK(__atomic_load_n(&g_sim->scan_started, __ATOMIC_ACQUIRE), "scan cmd did not reach fw");

		/* Spawn a second caller that blocks waiting on cmd_busy with active_callers == 2 */
		CHECK(pthread_create(&t_pwr, NULL, submit_cmd_worker, &a_pwr) == 0, "spawn queued power caller");
		WAIT_FOR(g_st != NULL && g_st->active_callers == 2u, 1000);
		CHECK(g_st != NULL && g_st->active_callers == 2u,
		    "expected active_callers==2 before stop (got %u)", g_st ? g_st->active_callers : 0u);

		/* Stop while both callers are sleeping inside peach_sta_submit_cmd() */
		peach_wifi_stop();
		pthread_join(t_scan, NULL);
		pthread_join(t_pwr, NULL);

		CHECK(a_scan.rc == ECANCELED || a_scan.rc == ENXIO,
		    "in-flight scan caller rc=%d (expected ECANCELED/ENXIO)", a_scan.rc);
		CHECK(a_pwr.rc == ENXIO || a_pwr.rc == ECANCELED,
		    "queued power caller rc=%d (expected ENXIO/ECANCELED)", a_pwr.rc);
		CHECK(g_st == NULL, "g_st must be NULL after concurrent caller stop");
		sim_teardown();
	}

	/* 9d. pcie=6 thread-join timeout & active_callers timeout skip kfree_data(st) to avoid UAF */
	{
		struct peach_sta_ctx *stuck_thr = kalloc_data(sizeof(*stuck_thr), Z_WAITOK | Z_ZERO);
		struct peach_sta_ctx *stuck_ref = kalloc_data(sizeof(*stuck_ref), Z_WAITOK | Z_ZERO);

		sim_setup();
		CHECK(stuck_thr != NULL && stuck_ref != NULL, "alloc synthetic teardown ctxs");

		/* Case 1: thread_started=true, thread_exited=false -> stop times out and skips kfree_data */
		stuck_thr->thread_started = true;
		stuck_thr->thread_exited = false;
		stuck_thr->running = true;
		lck_mtx_lock(&peach_sta_lock);
		g_st = stuck_thr;
		lck_mtx_unlock(&peach_sta_lock);

		peach_wifi_stop();
		CHECK(g_st == NULL, "g_st cleared even when thread join times out");
		CHECK(stuck_thr->stop_req, "stuck_thr remained allocated/unpoisoned (no UAF)");
		CHECK(logged("peach-wifi thread did not exit before stop timeout; skipping ctx free to avoid UAF"),
		    "thread join timeout warning missing");
		kfree_data(stuck_thr, sizeof(*stuck_thr));

		/* Case 2: thread exited, but active_callers==1 -> stop times out and skips kfree_data */
		stuck_ref->thread_started = true;
		stuck_ref->thread_exited = true;
		stuck_ref->active_callers = 1u;
		lck_mtx_lock(&peach_sta_lock);
		g_st = stuck_ref;
		lck_mtx_unlock(&peach_sta_lock);

		peach_wifi_stop();
		CHECK(g_st == NULL, "g_st cleared even when active_callers times out");
		CHECK(stuck_ref->active_callers == 1u, "stuck_ref remained allocated/unpoisoned (no UAF)");
		CHECK(logged("1 sta_ops caller(s) still active after stop timeout; skipping ctx free to avoid UAF"),
		    "active_callers timeout warning missing");
		kfree_data(stuck_ref, sizeof(*stuck_ref));
		sim_teardown();
	}
}

/* ---- Scenario 10: join_path_regressions ----------------------------------------------------------- */

static void
scenario_join_path_regressions(void)
{
	struct hakios_pcie_ep ep;
	struct hakios_sta_join join;

	memset(&ep, 0, sizeof(ep));
	sim_setup();
	peach_wifi_attach_early_en0();
	CHECK(peach_wifi_start(&ep, false), "peach_wifi_start(full) failed");

	/* 10a. 2.4 GHz DS_PARAMS frequency extraction & anti-bleed overwrite protection */
	{
		static const uint8_t k_bleed_bssid[6] = { 0xaa, 0xbb, 0xcc, 0x00, 0x24, 0x06 };
		uint8_t bcn[128];
		uint32_t at = PEACH_DOT11_HDR_BYTES + PEACH_DOT11_BEACON_FIXED_BYTES;
		struct peach_mgmt_rx_ev ev;
		struct peach_scan_entry *found = NULL;

		memset(bcn, 0, sizeof(bcn));
		peach_dot11_hdr(bcn, PEACH_DOT11_SUBTYPE_BEACON,
		    (const uint8_t *)"\xff\xff\xff\xff\xff\xff", k_bleed_bssid, k_bleed_bssid, 1u);
		peach_wr16(bcn + 32u, 100u);
		peach_wr16(bcn + 34u, PEACH_DOT11_CAP_ESS);
		bcn[at++] = PEACH_DOT11_IE_SSID;
		bcn[at++] = 8u;
		memcpy(bcn + at, "Bleed2G6", 8u);
		at += 8u;
		bcn[at++] = PEACH_DOT11_IE_DS_PARAMS;
		bcn[at++] = 1u;
		bcn[at++] = 6u; /* true channel 6 -> 2437 MHz */

		/* Off-channel bleed heard on ch 1 (2412 MHz): frequency MUST be fixed to DS_PARAMS 2437 MHz */
		ev.freq = 2412u;
		ev.rssi_dbm = -70;
		ev.status = 0u;
		ev.frame = bcn;
		ev.frame_len = at;
		peach_parse_beacon_into(g_st, &ev);

		found = NULL;
		for (uint32_t i = 0u; i < g_st->scan_count; i++) {
			if (memcmp(g_st->scan_cache[i].bss.bssid, k_bleed_bssid, 6u) == 0)
				found = &g_st->scan_cache[i];
		}
		CHECK(found != NULL && found->bss.frequency == 2437u && !found->heard_on_chan && found->bss.rssi == -70,
		    "2.4G DS_PARAMS bleed frequency not corrected (freq=%u rssi=%d on_chan=%d)",
		    found ? found->bss.frequency : 0u, found ? found->bss.rssi : 0, found ? found->heard_on_chan : 0);

		/* On-channel beacon on ch 6 (2437 MHz, -55 dBm) MUST replace off-channel entry */
		ev.freq = 2437u;
		ev.rssi_dbm = -55;
		peach_parse_beacon_into(g_st, &ev);
		CHECK(found->bss.frequency == 2437u && found->heard_on_chan && found->bss.rssi == -55,
		    "on-channel beacon did not replace off-channel bleed (rssi=%d on_chan=%d)",
		    found->bss.rssi, found->heard_on_chan);

		/* Adjacent-channel bleed on ch 7 (2442 MHz, even with stronger -40 dBm) MUST NOT overwrite on-channel! */
		ev.freq = 2442u;
		ev.rssi_dbm = -40;
		peach_parse_beacon_into(g_st, &ev);
		CHECK(found->bss.frequency == 2437u && found->heard_on_chan && found->bss.rssi == -55,
		    "off-channel bleed overwrote on-channel entry (freq=%u rssi=%d on_chan=%d)",
		    found->bss.frequency, found->bss.rssi, found->heard_on_chan);
	}

	/* 10b. Scan preemption via hakios_sta_scan_should_abort() immediately sends STOP_SCAN */
	{
		struct submit_thr_arg a_scan = { .is_scan = true, .rc = -1 };
		pthread_t t_scan;

		__atomic_store_n(&g_sim->scan_started, false, __ATOMIC_RELEASE);
		g_sim->hold_scan_done = true;
		g_sim->stop_scan_count = 0u;
		CHECK(pthread_create(&t_scan, NULL, submit_cmd_worker, &a_scan) == 0, "spawn abortable scan");
		WAIT_FOR(__atomic_load_n(&g_sim->scan_started, __ATOMIC_ACQUIRE), 2000);
		CHECK(__atomic_load_n(&g_sim->scan_started, __ATOMIC_ACQUIRE), "scan did not start");

		__atomic_store_n(&g_scan_should_abort, true, __ATOMIC_RELEASE);
		pthread_join(t_scan, NULL);
		__atomic_store_n(&g_scan_should_abort, false, __ATOMIC_RELEASE);
		g_sim->hold_scan_done = false;
		CHECK(a_scan.rc == ECANCELED, "aborted scan must return ECANCELED, got %d", a_scan.rc);
		CHECK(__atomic_load_n(&g_sim->stop_scan_count, __ATOMIC_ACQUIRE) >= 1u,
		    "peach_wmi_stop_scan not sent on scan abort");
	}

	/* 10c. MGMT TX freq (join_freq for Auth & ADDBA Resp, 0 for Assoc & Deauth) + concise join logs */
	memset(&join, 0, sizeof(join));
	memcpy(join.ssid, "PeachOpen5G", 11u);
	join.ssid_length = 11u;
	join.security = HAKIOS_STA_OPEN;
	g_sim->last_auth_freq = 0xdeadbeefu;
	g_sim->last_assoc_freq = 0xdeadbeefu;
	g_sim->last_addba_freq = 0xdeadbeefu;
	g_sim->last_deauth_freq = 0xdeadbeefu;
	CHECK(g_sta_ops->join(&join) == 0, "Open join failed in scenario 10");
	CHECK(g_sim->last_auth_freq == 5180u, "Auth Req freq must be join_freq (5180), got %u", g_sim->last_auth_freq);
	CHECK(g_sim->last_assoc_freq == 0u, "Assoc Req freq must be 0, got %u", g_sim->last_assoc_freq);
	CHECK(logged("peach: join start ssid='PeachOpen5G'") &&
	    logged("peach: join peer_map") &&
	    logged("peach: join auth+assoc ok") &&
	    logged("peach: join OK ssid='PeachOpen5G'") &&
	    logged("fwrel=") && logged("nack=") && logged("oth="),
	    "concise join diagnostics missing");
	CHECK(g_sim->htt_ver_req_len == 4u && g_sim->htt_ver_req_w0 == 0u,
	    "HTT VERSION_REQ must be 4-byte 0x0, got len=%u w0=%#x",
	    g_sim->htt_ver_req_len, g_sim->htt_ver_req_w0);
	CHECK(g_st->dp.tcl_metadata == 0x0401u,
	    "tcl_metadata for vdev=0 pdev=0 must be 0x0401, got %#x", g_st->dp.tcl_metadata);

	/* Inject ADDBA Request and verify ADDBA Resp uses join_freq */
	{
		uint8_t addba[33];

		memset(addba, 0, sizeof(addba));
		peach_dot11_hdr(addba, PEACH_DOT11_SUBTYPE_ACTION,
		    g_sim->vdev_mac, g_sim->peer_mac, g_sim->peer_mac, 7u);
		addba[24] = PEACH_BA_CATEGORY;
		addba[25] = PEACH_BA_ACTION_ADDBA_REQ;
		addba[26] = 1u;
		peach_wr16(addba + 27u, (uint16_t)(2u | (3u << 2) | (64u << 6)));
		peach_wr16(addba + 29u, 0u);
		peach_wr16(addba + 31u, 0u);
		pthread_mutex_lock(&g_sim->lock);
		sim_send_mgmt_rx(g_sim, 5180u, -50, addba, sizeof(addba));
		pthread_mutex_unlock(&g_sim->lock);
		WAIT_FOR(g_sim->addba_resp_ok, 1000);
		CHECK(g_sim->addba_resp_ok && g_sim->last_addba_freq == 5180u,
		    "ADDBA Resp freq must be join_freq (5180), got %u", g_sim->last_addba_freq);
		CHECK(logged("peach: ba addba tid=3 win=64"),
		    "ADDBA concise log missing");
	}

	/* 10d. TX ring backpressure retention: failed peach_dp_tx() must NOT advance tx_out */
	{
		uint8_t pkt[64];
		uint32_t saved_free, out_before, no_buf_before;

		memset(pkt, 0x55, sizeof(pkt));
		pkt[12] = 0x08u;
		pkt[13] = 0x00u;

		/* Temporarily make TX pool full (free_tx == PEACH_DP_TX_BUFS) while joined */
		no_buf_before = g_st->dp.stats.tx_no_buffer;
		saved_free = g_st->dp.free_tx;
		g_st->dp.free_tx = PEACH_DP_TX_BUFS; /* force peach_dp_tx() -> false (tx_no_buffer) */

		lck_mtx_lock(&peach_sta_lock);
		out_before = g_st->tx_out;
		g_st->tx_q[g_st->tx_in % PEACH_STA_TX_QUEUE].len = sizeof(pkt);
		memcpy(g_st->tx_q[g_st->tx_in % PEACH_STA_TX_QUEUE].bytes, pkt, sizeof(pkt));
		g_st->tx_in++;
		thread_wakeup((event_t)&g_st->wake_token);
		lck_mtx_unlock(&peach_sta_lock);

		WAIT_FOR(g_st->dp.stats.tx_no_buffer > no_buf_before, 500);
		CHECK(g_st->dp.stats.tx_no_buffer > no_buf_before,
		    "worker did not hit tx_no_buffer backpressure");
		lck_mtx_lock(&peach_sta_lock);
		CHECK(g_st->tx_out == out_before,
		    "tx_out advanced on TX backpressure (dropped frame!)");
		lck_mtx_unlock(&peach_sta_lock);

		/* Restore free_tx -> worker retry succeeds and advances tx_out */
		g_st->dp.free_tx = saved_free;
		lck_mtx_lock(&peach_sta_lock);
		thread_wakeup((event_t)&g_st->wake_token);
		lck_mtx_unlock(&peach_sta_lock);
		WAIT_FOR(g_st->tx_out == out_before + 1u, 500);
		lck_mtx_lock(&peach_sta_lock);
		CHECK(g_st->tx_out == out_before + 1u,
		    "tx_out did not advance after TX backpressure cleared");
		lck_mtx_unlock(&peach_sta_lock);
	}

	/* Leave and verify Deauth uses freq 0 */
	CHECK(g_sta_ops->leave() == 0, "leave failed");
	CHECK(g_sim->deauth_tx_count >= 1u && g_sim->last_deauth_freq == 0u,
	    "Deauth freq must be 0, got %u", g_sim->last_deauth_freq);

	/* 10e. Scan completion bitmask (COMPLETED | FOREIGN_CHAN_EXIT), stale scan_id ignore, PREEMPTED, START_FAILED, & active dwell=40 */
	{
		struct hakios_sta_scan sc;

		/* Combined bitmask COMPLETED | FOREIGN_CHAN_EXIT + stale scan_id ignored + unassociated active dwell=40/rest=20..40 */
		memset(&sc, 0, sizeof(sc));
		sc.passive = false;
		sc.dwell_ms = 0u;
		g_sim->scan_inject_stale_first = true;
		g_sim->scan_skip_started = false;
		g_sim->scan_done_ev_type = PEACH_WMI_SCAN_EV_COMPLETED | PEACH_WMI_SCAN_EV_FOREIGN_CHAN_EXIT;
		g_sim->scan_done_reason = PEACH_WMI_SCAN_REASON_COMPLETED;
		CHECK(g_sta_ops->scan(&sc) == 0, "combined bitmask scan must complete cleanly");
		CHECK((g_sim->last_scan_id & 0xf000u) == PEACH_WMI_SCAN_ID_PREFIX &&
		    g_sim->last_scan_req_id == PEACH_WMI_SCAN_REQUESTOR_ID &&
		    g_sim->last_scan_prio == 1u &&
		    g_sim->last_scan_w39 == 0u &&
		    g_sim->last_scan_notify_mask == 0x1ffu &&
		    g_sim->last_scan_dwell_active == 40u && g_sim->last_scan_dwell_passive == 110u &&
		    g_sim->last_scan_min_rest == 20u && g_sim->last_scan_max_rest == 40u,
		    "active unassociated scan params wrong (id=%#x req=%#x prio=%u w39=%u notify=%#x act=%u pass=%u rest=%u/%u)",
		    g_sim->last_scan_id, g_sim->last_scan_req_id, g_sim->last_scan_prio, g_sim->last_scan_w39,
		    g_sim->last_scan_notify_mask, g_sim->last_scan_dwell_active, g_sim->last_scan_dwell_passive,
		    g_sim->last_scan_min_rest, g_sim->last_scan_max_rest);
		CHECK(g_st->scan_ev_count == 2u &&
		    g_st->scan_ev_mismatch == 1u &&
		    g_st->scan_ev_mask == (PEACH_WMI_SCAN_EV_STARTED | PEACH_WMI_SCAN_EV_COMPLETED |
		    PEACH_WMI_SCAN_EV_FOREIGN_CHAN_EXIT),
		    "stale event not counted/ignored or bitmask wrong (evs=%u mis=%u mask=%#x)",
		    g_st->scan_ev_count, g_st->scan_ev_mismatch, g_st->scan_ev_mask);
		CHECK(logged("peach: scan_ev id mismatch") &&
		    logged("peach: scan done rc=0") && logged("mask=0x103") && logged("mis=1"),
		    "concise scan done/mismatch log missing for combined bitmask");

		/* PREEMPTED immediately terminates scan without timing out */
		g_sim->scan_inject_stale_first = false;
		g_sim->scan_skip_started = false;
		g_sim->scan_done_ev_type = PEACH_WMI_SCAN_EV_PREEMPTED;
		g_sim->scan_done_reason = PEACH_WMI_SCAN_REASON_PREEMPTED;
		CHECK(g_sta_ops->scan(&sc) == 0, "PREEMPTED scan must terminate immediately (not timeout)");
		CHECK((g_st->scan_ev_mask & PEACH_WMI_SCAN_EV_PREEMPTED) != 0u &&
		    g_st->scan_last_reason == PEACH_WMI_SCAN_REASON_PREEMPTED,
		    "PREEMPTED scan mask/reason mismatch (mask=%#x reason=%u)",
		    g_st->scan_ev_mask, g_st->scan_last_reason);

		/* START_FAILED immediately terminates scan with EIO (not ETIMEDOUT) */
		g_sim->scan_skip_started = true;
		g_sim->scan_done_ev_type = PEACH_WMI_SCAN_EV_START_FAILED;
		g_sim->scan_done_reason = 4u;
		CHECK(g_sta_ops->scan(&sc) == EIO, "START_FAILED scan must terminate immediately with EIO");
		CHECK((g_st->scan_ev_mask & PEACH_WMI_SCAN_EV_START_FAILED) != 0u &&
		    g_st->scan_last_reason == 4u,
		    "START_FAILED scan mask/reason mismatch (mask=%#x reason=%u)",
		    g_st->scan_ev_mask, g_st->scan_last_reason);

		g_sim->scan_skip_started = false;
		g_sim->scan_done_ev_type = 0u;
		g_sim->scan_done_reason = 0u;
	}

	peach_wifi_stop();
	sim_teardown();
}

/* ---- Scenario 11: Dynamic PCIe0 SN4 BCM scaling on idle / scan / join / TX / RX ------------------ */

static void
scenario_sn4_idle_and_activity_scaling(void)
{
	struct hakios_pcie_ep ep;
	struct hakios_sta_scan scan;
	struct hakios_sta_join join;
	uint8_t tx_pkt[64];
	struct fake_mbuf mbuf;

	sim_setup();
	memset(&ep, 0, sizeof(ep));
	g_sim->echo_data_rx = true;

	peach_wifi_attach_early_en0();
	CHECK(peach_wifi_start(&ep, false), "peach_wifi_start(full) failed");
	/* Bring-up keeps SN4 active */
	CHECK(__atomic_load_n(&g_sn4_active, __ATOMIC_ACQUIRE) &&
	    __atomic_load_n(&g_sn4_idle_calls, __ATOMIC_ACQUIRE) == 0u,
	    "SN4 stayed active throughout bring-up/firmware load");

	/* After >= 500 ms with zero TX/RX activity, poll loop drops SN4 to idle floor */
	WAIT_FOR(!__atomic_load_n(&g_sn4_active, __ATOMIC_ACQUIRE), 1200);
	CHECK(!__atomic_load_n(&g_sn4_active, __ATOMIC_ACQUIRE) &&
	    __atomic_load_n(&g_sn4_idle_calls, __ATOMIC_ACQUIRE) == 1u,
	    "SN4 dropped to idle after >= 500 ms quiet (active=%d idle_calls=%u)",
	    __atomic_load_n(&g_sn4_active, __ATOMIC_ACQUIRE),
	    __atomic_load_n(&g_sn4_idle_calls, __ATOMIC_ACQUIRE));

	/* Scan wakes SN4 back to active */
	memset(&scan, 0, sizeof(scan));
	scan.passive = true;
	CHECK(g_sta_ops->scan(&scan) == 0, "scan failed");
	CHECK(__atomic_load_n(&g_sn4_active, __ATOMIC_ACQUIRE) &&
	    __atomic_load_n(&g_sn4_active_calls, __ATOMIC_ACQUIRE) == 1u,
	    "scan woke SN4 to active (active=%d active_calls=%u)",
	    __atomic_load_n(&g_sn4_active, __ATOMIC_ACQUIRE),
	    __atomic_load_n(&g_sn4_active_calls, __ATOMIC_ACQUIRE));

	/* Idle again -> drops to idle */
	WAIT_FOR(!__atomic_load_n(&g_sn4_active, __ATOMIC_ACQUIRE), 1200);
	CHECK(!__atomic_load_n(&g_sn4_active, __ATOMIC_ACQUIRE) &&
	    __atomic_load_n(&g_sn4_idle_calls, __ATOMIC_ACQUIRE) == 2u,
	    "SN4 dropped back to idle after scan quiet");

	/* Join wakes SN4 to active */
	memset(&join, 0, sizeof(join));
	memcpy(join.ssid, "PeachOpen5G", 11u);
	join.ssid_length = 11u;
	join.security = HAKIOS_STA_OPEN;
	CHECK(g_sta_ops->join(&join) == 0, "join failed");
	CHECK(__atomic_load_n(&g_sn4_active, __ATOMIC_ACQUIRE) &&
	    __atomic_load_n(&g_sn4_active_calls, __ATOMIC_ACQUIRE) == 2u,
	    "join woke SN4 to active");

	/* While joined and quiet for >= 500 ms -> drops to idle */
	WAIT_FOR(!__atomic_load_n(&g_sn4_active, __ATOMIC_ACQUIRE), 1200);
	CHECK(!__atomic_load_n(&g_sn4_active, __ATOMIC_ACQUIRE) &&
	    __atomic_load_n(&g_sn4_idle_calls, __ATOMIC_ACQUIRE) == 3u,
	    "joined idle dropped SN4 after >= 500 ms");

	/* TX/RX packet immediately wakes SN4 back to active */
	memset(tx_pkt, 0, sizeof(tx_pkt));
	memcpy(tx_pkt + 0u, g_sim->aps[0].bssid, 6u);
	memcpy(tx_pkt + 6u, g_net_link->address, 6u);
	tx_pkt[12] = 0x08u; tx_pkt[13] = 0x00u;
	tx_pkt[14] = 0x45u; tx_pkt[15] = 0xaau;
	mbuf.data = tx_pkt;
	mbuf.length = sizeof(tx_pkt);
	CHECK(g_net_link->transmit(&mbuf, sizeof(tx_pkt)), "TX packet enqueue failed");
	WAIT_FOR(__atomic_load_n(&g_sn4_active, __ATOMIC_ACQUIRE), 500);
	CHECK(__atomic_load_n(&g_sn4_active, __ATOMIC_ACQUIRE) &&
	    __atomic_load_n(&g_sn4_active_calls, __ATOMIC_ACQUIRE) == 3u,
	    "TX/RX packet woke SN4 back to active");

	peach_wifi_stop();
	sim_teardown();
}

/* ---- Scenario 12: Post-join scan grace, associated scan WMI params, & TX drain during active scan */

struct assoc_scan_thr_arg {
	struct hakios_sta_scan scan;
	int                    rc;
};

static void *
assoc_scan_worker(void *arg)
{
	struct assoc_scan_thr_arg *a = (struct assoc_scan_thr_arg *)arg;

	a->rc = g_sta_ops->scan(&a->scan);
	return NULL;
}

static void
count_heard_cb(const struct hakios_sta_bss *bss __unused, void *ctx)
{
	uint32_t *n = (uint32_t *)ctx;

	(*n)++;
}

static void
sim_release_held_scan(struct sim_chip *s)
{
	struct peach_wmi_writer wr;
	uint8_t *evbuf = s->wmi_ev_scratch;
	uint8_t *ev;

	pthread_mutex_lock(&s->lock);
	wmi_begin(&wr, evbuf, sizeof(s->wmi_ev_scratch), PEACH_WMI_EVT_SCAN);
	ev = wmi_struct(&wr, PEACH_WMI_TAG_SCAN_EVENT, 6u);
	wmi_put(ev, 0u, PEACH_WMI_SCAN_EV_COMPLETED);
	wmi_put(ev, 1u, PEACH_WMI_SCAN_REASON_COMPLETED);
	wmi_put(ev, 4u, s->last_scan_id);
	sim_send_wmi(s, evbuf, wmi_end(&wr), 0u);
	pthread_mutex_unlock(&s->lock);
}

static void
scenario_assoc_scan_tx_drain_and_grace(void)
{
	struct hakios_pcie_ep ep;
	struct hakios_sta_scan scan;
	struct hakios_sta_join join;
	uint32_t scans_before, heard_cnt = 0u;

	sim_setup();
	memset(&ep, 0, sizeof(ep));
	g_sim->echo_data_rx = true;

	peach_wifi_attach_early_en0();
	CHECK(peach_wifi_start(&ep, false), "peach_wifi_start(full) failed");

	/* Initial unassociated scan populates fresh 2.4 GHz + 5 GHz scan cache */
	memset(&scan, 0, sizeof(scan));
	scan.passive = false;
	CHECK(g_sta_ops->scan(&scan) == 0, "initial unassociated scan failed");
	CHECK(g_sim->last_scan_min_rest == 20u && g_sim->last_scan_max_rest == 40u,
	    "unassociated scan rest times wrong (%u/%u)",
	    g_sim->last_scan_min_rest, g_sim->last_scan_max_rest);

	/* Join PeachOpen5G (5180 MHz) */
	memset(&join, 0, sizeof(join));
	memcpy(join.ssid, "PeachOpen5G", 11u);
	join.ssid_length = 11u;
	join.security = HAKIOS_STA_OPEN;
	CHECK(g_sta_ops->join(&join) == 0, "open join failed");
	CHECK(g_st->joined && g_st->joined_us > 0ULL, "joined_us not recorded on join");

	/* 12a. Post-join grace: non-directed background scan within 5 s returns cached BSSes without WMI_START_SCAN */
	scans_before = __atomic_load_n(&g_sim->start_scan_count, __ATOMIC_ACQUIRE);
	memset(&scan, 0, sizeof(scan));
	scan.passive = false;
	scan.frequencies[0] = 5180u;
	scan.frequencies[1] = 5200u;
	scan.frequency_count = 2u;
	CHECK(g_sta_ops->scan(&scan) == 0, "post-join grace scan failed");
	CHECK(__atomic_load_n(&g_sim->start_scan_count, __ATOMIC_ACQUIRE) == scans_before,
	    "post-join grace must skip WMI_START_SCAN (before=%u after=%u)",
	    scans_before, __atomic_load_n(&g_sim->start_scan_count, __ATOMIC_ACQUIRE));
	CHECK(logged("peach: scan grace rc=0"), "missing concise scan grace log");
	g_sta_ops->heard(count_heard_cb, &heard_cnt);
	CHECK(heard_cnt == 3u, "cached BSSes not preserved during grace (heard=%u)", heard_cnt);

	/* 12b. Directed scan (ssid_length > 0) MUST bypass grace & use associated WMI params + dwell cap */
	memset(&scan, 0, sizeof(scan));
	scan.passive = false;
	scan.dwell_ms = 120u;
	memcpy(scan.ssid, "HiddenNet", 9u);
	scan.ssid_length = 9u;
	CHECK(g_sta_ops->scan(&scan) == 0, "directed associated scan failed");
	CHECK(__atomic_load_n(&g_sim->start_scan_count, __ATOMIC_ACQUIRE) == scans_before + 1u,
	    "directed scan must bypass post-join grace");
	CHECK(g_sim->last_scan_min_rest == 50u && g_sim->last_scan_max_rest == 250u &&
	    g_sim->last_scan_dwell_active == PEACH_STA_ASSOC_ACTIVE_DWELL_MS,
	    "associated active scan WMI params wrong (min_rest=%u max_rest=%u dwell=%u)",
	    g_sim->last_scan_min_rest, g_sim->last_scan_max_rest, g_sim->last_scan_dwell_active);

	/* 12c. Non-directed scan for an uncached frequency MUST bypass grace */
	memset(&scan, 0, sizeof(scan));
	scan.passive = false;
	scan.frequencies[0] = 5745u;
	scan.frequency_count = 1u;
	CHECK(g_sta_ops->scan(&scan) == 0, "uncached-freq associated scan failed");
	CHECK(__atomic_load_n(&g_sim->start_scan_count, __ATOMIC_ACQUIRE) == scans_before + 2u,
	    "uncached frequency scan must bypass post-join grace");

	/* 12d. Past 5 s grace window: non-directed passive scan runs on HW with capped dwell & assoc rest times */
	g_st->joined_us -= (PEACH_STA_POST_JOIN_GRACE_US + 1000000ULL);
	memset(&scan, 0, sizeof(scan));
	scan.passive = true;
	scan.dwell_ms = 200u;
	CHECK(g_sta_ops->scan(&scan) == 0, "post-grace passive associated scan failed");
	CHECK(__atomic_load_n(&g_sim->start_scan_count, __ATOMIC_ACQUIRE) == scans_before + 3u,
	    "post-grace scan must execute on hardware");
	CHECK(g_sim->last_scan_min_rest == 50u && g_sim->last_scan_max_rest == 250u &&
	    g_sim->last_scan_dwell_passive == PEACH_STA_ASSOC_PASSIVE_DWELL_MS,
	    "associated passive scan WMI params wrong (min_rest=%u max_rest=%u pass_dwell=%u)",
	    g_sim->last_scan_min_rest, g_sim->last_scan_max_rest, g_sim->last_scan_dwell_passive);

	/* 12e. TX queue MUST drain & RX MUST deliver DURING an active blocking peach_sta_do_scan() wait loop */
	{
		struct assoc_scan_thr_arg arg;
		pthread_t t_scan;
		uint32_t tx_before, rx_before, i;

		memset(&arg, 0, sizeof(arg));
		arg.scan.passive = false;
		arg.scan.dwell_ms = 80u;
		arg.rc = -1;

		__atomic_store_n(&g_sim->scan_started, false, __ATOMIC_RELEASE);
		g_sim->hold_scan_done = true;

		CHECK(pthread_create(&t_scan, NULL, assoc_scan_worker, &arg) == 0,
		    "spawn blocking associated scan");
		WAIT_FOR(__atomic_load_n(&g_sim->scan_started, __ATOMIC_ACQUIRE), 2000);
		CHECK(__atomic_load_n(&g_sim->scan_started, __ATOMIC_ACQUIRE),
		    "blocking associated scan did not start");

		tx_before = __atomic_load_n(&g_sim->data_tx_count, __ATOMIC_ACQUIRE);
		rx_before = __atomic_load_n(&g_net_rx_count, __ATOMIC_ACQUIRE);

		/* Enqueue 4 en0 frames (e.g. DHCPDISCOVER/DHCPREQUEST/ARP) while scan is blocked */
		for (i = 0u; i < 4u; i++) {
			uint8_t pkt[64];
			struct fake_mbuf mbuf;

			memset(pkt, 0, sizeof(pkt));
			memcpy(pkt + 0u, g_sim->aps[0].bssid, 6u);
			memcpy(pkt + 6u, g_net_link->address, 6u);
			pkt[12] = 0x08u;
			pkt[13] = 0x00u;
			pkt[14] = (uint8_t)(0x40u + i);
			mbuf.data = pkt;
			mbuf.length = sizeof(pkt);
			CHECK(g_net_link->transmit(&mbuf, sizeof(pkt)),
			    "en0 transmit %u during active scan failed", i);
		}

		/* Packets MUST be transmitted AND echoed back to en0 BEFORE scan completion is injected! */
		WAIT_FOR(__atomic_load_n(&g_sim->data_tx_count, __ATOMIC_ACQUIRE) >= tx_before + 4u &&
		    __atomic_load_n(&g_net_rx_count, __ATOMIC_ACQUIRE) >= rx_before + 4u, 1500);
		CHECK(__atomic_load_n(&g_sim->data_tx_count, __ATOMIC_ACQUIRE) == tx_before + 4u &&
		    __atomic_load_n(&g_net_rx_count, __ATOMIC_ACQUIRE) == rx_before + 4u,
		    "TX/RX starved during active associated scan (tx=%u/%u rx=%u/%u)",
		    __atomic_load_n(&g_sim->data_tx_count, __ATOMIC_ACQUIRE) - tx_before, 4u,
		    __atomic_load_n(&g_net_rx_count, __ATOMIC_ACQUIRE) - rx_before, 4u);
		CHECK(!g_st->ev_scan_done, "scan completed unexpectedly before release");

		/* Now complete the held scan cleanly */
		sim_release_held_scan(g_sim);
		pthread_join(t_scan, NULL);
		g_sim->hold_scan_done = false;
		CHECK(arg.rc == 0, "held associated scan did not finish with rc=0 (got %d)", arg.rc);
		CHECK(g_sim->last_scan_min_rest == 50u && g_sim->last_scan_max_rest == 250u &&
		    g_sim->last_scan_dwell_active == PEACH_STA_ASSOC_ACTIVE_DWELL_MS,
		    "held associated scan WMI params wrong");
	}

	/* Verify teardown clears joined_us */
	CHECK(g_sta_ops->leave() == 0, "leave failed");
	CHECK(!g_st->joined && g_st->joined_us == 0ULL, "joined_us not cleared on leave");

	peach_wifi_stop();
	sim_teardown();
}

/* ---- Scenario 13: 5g_bleed_rank_and_auth_fallback ------------------------------------------------- */

static void
scenario_5g_bleed_rank_and_auth_fallback(void)
{
	struct hakios_pcie_ep ep;
	struct hakios_sta_scan scan;
	struct hakios_sta_join join;

	memset(&ep, 0, sizeof(ep));
	sim_setup();
	peach_wifi_attach_early_en0();
	CHECK(peach_wifi_start(&ep, false), "peach_wifi_start(full) failed");

	/* 13a. 5 GHz off-channel beacon bleed on DFS 5280 MHz with HT_OP primary ch 44 (5220 MHz) */
	{
		static const uint8_t k_5g_bssid[6] = { 0x5cu, 0x94u, 0x62u, 0x1eu, 0x1eu, 0x41u };
		static const uint8_t k_bad_ht_bssid[6] = { 0x5cu, 0x94u, 0x62u, 0x1eu, 0x1eu, 0x99u };
		uint8_t bcn[160];
		uint32_t at = PEACH_DOT11_HDR_BYTES + PEACH_DOT11_BEACON_FIXED_BYTES;
		struct peach_mgmt_rx_ev ev;
		struct peach_scan_entry *found = NULL;

		memset(bcn, 0, sizeof(bcn));
		peach_dot11_hdr(bcn, PEACH_DOT11_SUBTYPE_BEACON,
		    (const uint8_t *)"\xff\xff\xff\xff\xff\xff", k_5g_bssid, k_5g_bssid, 1u);
		peach_wr16(bcn + 32u, 100u);
		peach_wr16(bcn + 34u, PEACH_DOT11_CAP_ESS);
		bcn[at++] = PEACH_DOT11_IE_SSID;
		bcn[at++] = 11u;
		memcpy(bcn + at, "Bleed5GCh44", 11u);
		at += 11u;
		bcn[at++] = PEACH_DOT11_IE_HT_OP;
		bcn[at++] = 22u;
		bcn[at + 0u] = 44u; /* true primary channel 44 -> 5220 MHz */
		bcn[at + 1u] = 0x05u;
		at += 22u;

		/* Off-channel bleed heard on DFS 5280 MHz at -82 dBm */
		ev.freq = 5280u;
		ev.rssi_dbm = -82;
		ev.status = 0u;
		ev.frame = bcn;
		ev.frame_len = at;
		peach_parse_beacon_into(g_st, &ev);

		for (uint32_t i = 0u; i < g_st->scan_count; i++) {
			if (memcmp(g_st->scan_cache[i].bss.bssid, k_5g_bssid, 6u) == 0)
				found = &g_st->scan_cache[i];
		}
		CHECK(found != NULL && found->bss.frequency == 5220u &&
		    !found->heard_on_chan && found->bss.rssi == -82,
		    "5G HT_OP off-channel bleed not corrected (freq=%u rssi=%d on_chan=%d)",
		    found ? found->bss.frequency : 0u,
		    found ? found->bss.rssi : 0,
		    found ? (int)found->heard_on_chan : -1);

		/* Real on-channel beacon on 5220 MHz at -38 dBm MUST replace off-channel bleed */
		ev.freq = 5220u;
		ev.rssi_dbm = -38;
		peach_parse_beacon_into(g_st, &ev);
		CHECK(found != NULL && found->bss.frequency == 5220u &&
		    found->heard_on_chan && found->bss.rssi == -38,
		    "on-channel 5220 MHz beacon did not replace off-channel bleed (freq=%u rssi=%d on_chan=%d)",
		    found ? found->bss.frequency : 0u,
		    found ? found->bss.rssi : 0,
		    found ? (int)found->heard_on_chan : -1);

		/* Subsequent off-channel bleed on DFS 5280 MHz (-82 dBm) MUST NOT overwrite 5220 / -38 dBm */
		ev.freq = 5280u;
		ev.rssi_dbm = -82;
		peach_parse_beacon_into(g_st, &ev);
		CHECK(found != NULL && found->bss.frequency == 5220u &&
		    found->heard_on_chan && found->bss.rssi == -38,
		    "5G off-channel bleed overwrote on-channel entry (freq=%u rssi=%d on_chan=%d)",
		    found ? found->bss.frequency : 0u,
		    found ? found->bss.rssi : 0,
		    found ? (int)found->heard_on_chan : -1);

		/* Even an off-channel bleed reporting stronger RSSI (-30 dBm) MUST NOT overwrite on-channel */
		ev.freq = 5280u;
		ev.rssi_dbm = -30;
		peach_parse_beacon_into(g_st, &ev);
		CHECK(found != NULL && found->bss.frequency == 5220u &&
		    found->heard_on_chan && found->bss.rssi == -38,
		    "strong 5G off-channel bleed overwrote on-channel entry (freq=%u rssi=%d on_chan=%d)",
		    found ? found->bss.frequency : 0u,
		    found ? found->bss.rssi : 0,
		    found ? (int)found->heard_on_chan : -1);

		/* Invalid HT_OP primary channel (e.g. ch 99 -> 5495 MHz, not in k_peach_5g_freqs) must be ignored */
		memcpy(bcn + 10u, k_bad_ht_bssid, 6u);
		memcpy(bcn + 16u, k_bad_ht_bssid, 6u);
		bcn[at - 22u] = 99u;
		ev.freq = 5220u;
		ev.rssi_dbm = -50;
		peach_parse_beacon_into(g_st, &ev);
		found = NULL;
		for (uint32_t i = 0u; i < g_st->scan_count; i++) {
			if (memcmp(g_st->scan_cache[i].bss.bssid, k_bad_ht_bssid, 6u) == 0)
				found = &g_st->scan_cache[i];
		}
		CHECK(found != NULL && found->bss.frequency == 5220u && found->heard_on_chan,
		    "invalid 5G HT_OP channel corrupted frequency (freq=%u on_chan=%d)",
		    found ? found->bss.frequency : 0u, found ? (int)found->heard_on_chan : -1);
	}

	/* 13b. Balanced BSS ranking: weak off-channel DFS (-82) loses to strong 2.4G (-44); strong on-channel 5G (-45) wins */
	{
		static const uint8_t k_dfs_bssid[6] = { 0x60u, 0x00u, 0x00u, 0x00u, 0x05u, 0x28u };
		static const uint8_t k_2g_bssid[6]  = { 0x60u, 0x00u, 0x00u, 0x00u, 0x02u, 0x43u };
		static const uint8_t k_5g_bssid[6]  = { 0x60u, 0x00u, 0x00u, 0x00u, 0x05u, 0x22u };
		struct peach_scan_entry out;

		lck_mtx_lock(&peach_sta_lock);
		g_st->scan_count = 0u;
		memset(&g_st->scan_cache[0], 0, sizeof(g_st->scan_cache[0]));
		memcpy(g_st->scan_cache[0].bss.bssid, k_dfs_bssid, 6u);
		memcpy(g_st->scan_cache[0].bss.ssid, "RankNet", 7u);
		g_st->scan_cache[0].bss.ssid_length = 7u;
		g_st->scan_cache[0].bss.frequency = 5280u; /* DFS */
		g_st->scan_cache[0].bss.rssi = -82;
		g_st->scan_cache[0].heard_on_chan = false;

		memset(&g_st->scan_cache[1], 0, sizeof(g_st->scan_cache[1]));
		memcpy(g_st->scan_cache[1].bss.bssid, k_2g_bssid, 6u);
		memcpy(g_st->scan_cache[1].bss.ssid, "RankNet", 7u);
		g_st->scan_cache[1].bss.ssid_length = 7u;
		g_st->scan_cache[1].bss.frequency = 2437u;
		g_st->scan_cache[1].bss.rssi = -44;
		g_st->scan_cache[1].heard_on_chan = true;
		g_st->scan_count = 2u;
		lck_mtx_unlock(&peach_sta_lock);

		memset(&join, 0, sizeof(join));
		memcpy(join.ssid, "RankNet", 7u);
		join.ssid_length = 7u;
		CHECK(peach_sta_find_bss(g_st, &join, &out), "peach_sta_find_bss failed (2G vs weak off-chan DFS)");
		CHECK(memcmp(out.bss.bssid, k_2g_bssid, 6u) == 0 && out.bss.frequency == 2437u,
		    "weak off-channel DFS (-82) beat strong on-channel 2.4G (-44): picked freq=%u rssi=%d",
		    out.bss.frequency, (int)out.bss.rssi);

		/* Add strong on-channel 5 GHz non-DFS (-45 dBm): MUST beat -44 dBm 2.4 GHz */
		lck_mtx_lock(&peach_sta_lock);
		memset(&g_st->scan_cache[2], 0, sizeof(g_st->scan_cache[2]));
		memcpy(g_st->scan_cache[2].bss.bssid, k_5g_bssid, 6u);
		memcpy(g_st->scan_cache[2].bss.ssid, "RankNet", 7u);
		g_st->scan_cache[2].bss.ssid_length = 7u;
		g_st->scan_cache[2].bss.frequency = 5220u;
		g_st->scan_cache[2].bss.rssi = -45;
		g_st->scan_cache[2].heard_on_chan = true;
		g_st->scan_count = 3u;
		lck_mtx_unlock(&peach_sta_lock);

		CHECK(peach_sta_find_bss(g_st, &join, &out), "peach_sta_find_bss failed (strong 5G vs 2G)");
		CHECK(memcmp(out.bss.bssid, k_5g_bssid, 6u) == 0 && out.bss.frequency == 5220u,
		    "strong on-channel 5G (-45) did not beat 2.4G (-44): picked freq=%u rssi=%d",
		    out.bss.frequency, (int)out.bss.rssi);
	}

	/* 13c. Wildcard-BSSID auth timeout fallback to second candidate BSSID (WPA2-PSK) */
	{
		static const uint8_t k_fb_5g[6] = { 0x5cu, 0x94u, 0x62u, 0x1eu, 0x1eu, 0x41u };
		static const uint8_t k_fb_2g[6] = { 0x5cu, 0x94u, 0x62u, 0x1eu, 0x1eu, 0x40u };

		pthread_mutex_lock(&g_sim->lock);
		g_sim->aps[3].ssid = "FallbackNet";
		memcpy(g_sim->aps[3].bssid, k_fb_5g, 6u);
		g_sim->aps[3].freq = 5220u;
		g_sim->aps[3].rssi = -38;
		g_sim->aps[3].wpa2 = true;
		g_sim->aps[3].passphrase = "fallback-wpa2-secret";
		g_sim->aps[3].ht_vht_wmm = true;
		g_sim->aps[3].drop_auth = true; /* 1st candidate fails at stage=auth with tx_st=3 / ETIMEDOUT */

		g_sim->aps[4].ssid = "FallbackNet";
		memcpy(g_sim->aps[4].bssid, k_fb_2g, 6u);
		g_sim->aps[4].freq = 2437u;
		g_sim->aps[4].rssi = -44;
		g_sim->aps[4].wpa2 = true;
		g_sim->aps[4].passphrase = "fallback-wpa2-secret";
		g_sim->aps[4].ht_vht_wmm = true;
		g_sim->aps[4].drop_auth = false; /* 2nd candidate succeeds */
		g_sim->ap_count = 5u;
		pthread_mutex_unlock(&g_sim->lock);

		memset(&scan, 0, sizeof(scan));
		scan.passive = false;
		CHECK(g_sta_ops->scan(&scan) == 0, "scan for FallbackNet failed");

		memset(&join, 0, sizeof(join));
		memcpy(join.ssid, "FallbackNet", 11u);
		join.ssid_length = 11u;
		join.security = HAKIOS_STA_WPA2_PSK;
		memcpy(join.passphrase, "fallback-wpa2-secret", 20u);
		join.passphrase_length = 20u;
		/* Wildcard BSSID (all zeros) -> tries 5220 (times out auth), falls back to 2437 and succeeds! */
		CHECK(g_sta_ops->join(&join) == 0, "wildcard-BSSID auth timeout fallback failed");
		CHECK(g_st->joined &&
		    memcmp(g_st->bssid, k_fb_2g, 6u) == 0 &&
		    g_st->join_freq == 2437u,
		    "fallback did not join second BSSID (joined=%d freq=%u)",
		    (int)g_st->joined, g_st->join_freq);
		CHECK(logged("peach: join auth timeout mgmt_tx_comp=1 tx_st=3") &&
		    logged("trying next candidate (2/3)"),
		    "missing auth timeout fallback log");

		CHECK(g_sta_ops->leave() == 0, "leave after fallback join failed");

		/* Pinned BSSID (explicitly requesting k_fb_5g) must NOT fall back to k_fb_2g */
		memcpy(join.bssid, k_fb_5g, 6u);
		CHECK(g_sta_ops->join(&join) == ETIMEDOUT,
		    "pinned BSSID auth timeout should return ETIMEDOUT without falling back");
		CHECK(!g_st->joined, "pinned BSSID unexpectedly joined another AP");
	}

	peach_wifi_stop();
	sim_teardown();
}

/* ---- Scenario 14: 3-tier idle sleep backoff (2 -> 10 -> 25 ms) & opt-in wifi_ps=1 ----------------- */

static void
scenario_idle_sleep_backoff_and_wifi_ps(void)
{
	struct hakios_pcie_ep ep;
	struct hakios_sta_scan scan;
	struct hakios_sta_join join;

	/* 1. Pure 4-tier + screen-off sleep backoff checks (2 -> 4 -> 10 -> 25/50 ms) */
	CHECK(PEACH_STA_SN4_IDLE_US == 200000ULL && PEACH_STA_PS_INACTIVITY_MS == 100u,
	    "BMPS inactivity=100 ms and SN4 idle=200 ms");
	CHECK(peach_sta_sleep_interval_ms(false, false, 0ULL, 25u, false) == 10u &&
	    peach_sta_sleep_interval_ms(false, false, 5000000ULL, 25u, false) == 25u,
	    "unassociated idle backs off cleanly (10 -> 25 ms; commands wake immediately)");
	CHECK(peach_sta_sleep_interval_ms(true, true, 0ULL, 25u, false) == 2u &&
	    peach_sta_sleep_interval_ms(true, true, 29999ULL, 25u, false) == 2u &&
	    peach_sta_sleep_interval_ms(true, true, 30000ULL, 25u, false) == 4u &&
	    peach_sta_sleep_interval_ms(true, true, 199999ULL, 25u, false) == 4u &&
	    peach_sta_sleep_interval_ms(true, true, 5000000ULL, 25u, true) == 4u,
	    "sn4_active uses 2 ms burst (<30 ms) then 4 ms quiet active poll (>=30 ms)");
	CHECK(peach_sta_sleep_interval_ms(true, false, 200000ULL, 25u, false) == 10u &&
	    peach_sta_sleep_interval_ms(true, false, 1999999ULL, 25u, false) == 10u &&
	    peach_sta_sleep_interval_ms(true, false, 1999999ULL, 25u, true) == 10u,
	    "0.2..2 s idle uses 10 ms");
	CHECK(peach_sta_sleep_interval_ms(true, false, 2000000ULL, 25u, false) == 25u &&
	    peach_sta_sleep_interval_ms(true, false, 10000000ULL, 40u, false) == 40u,
	    ">= 2 s screen-on idle uses configured deep_idle_ms");
	CHECK(peach_sta_sleep_interval_ms(true, false, 2000000ULL, 25u, true) == 50u &&
	    peach_sta_sleep_interval_ms(true, false, 2000000ULL, 80u, true) == 80u &&
	    peach_sta_sleep_interval_ms(true, false, 2000000ULL, 250u, true) == 100u,
	    ">= 2 s screen-off idle relaxes to at least 50 ms (capped at 100 ms)");
	CHECK(peach_sta_sleep_interval_ms(true, false, 2000000ULL, 5u, false) == 10u &&
	    peach_sta_sleep_interval_ms(true, false, 2000000ULL, 250u, false) == 100u,
	    "deep_idle_ms clamped to 10..100 ms");

	/* 2. Default wifi_ps=0 stays CAM (PEACH_WMI_STA_PS_OFF) after WPA2 join */
	sim_setup();
	boot_args = "";
	memset(&ep, 0, sizeof(ep));
	peach_wifi_attach_early_en0();
	CHECK(peach_wifi_start(&ep, false), "peach_wifi_start (wifi_ps=0) failed");
	CHECK(g_st->wifi_ps == 0u && g_st->wifi_idle_ms == 25u,
	    "default wifi_ps=%u wifi_idle_ms=%u", g_st->wifi_ps, g_st->wifi_idle_ms);
	memset(&scan, 0, sizeof(scan));
	CHECK(g_sta_ops->scan(&scan) == 0, "scan (wifi_ps=0) failed");
	memset(&join, 0, sizeof(join));
	memcpy(join.ssid, "PeachSecure5G", 13u);
	join.ssid_length = 13u;
	join.security = HAKIOS_STA_WPA2_PSK;
	memcpy(join.passphrase, "peach-wpa2-secret-pass", 22u);
	join.passphrase_length = 22u;
	CHECK(g_sta_ops->join(&join) == 0, "WPA2 join (wifi_ps=0) failed");
	CHECK(g_sim->sta_ps_mode_on_seen == 0u && g_sim->sta_ps_last_mode == PEACH_WMI_STA_PS_OFF,
	    "wifi_ps=0 kept STA_PS_OFF (on_seen=%u last=%u)",
	    g_sim->sta_ps_mode_on_seen, g_sim->sta_ps_last_mode);
	CHECK(g_sta_ops->leave() == 0, "leave (wifi_ps=0) failed");
	peach_wifi_stop();
	sim_teardown();

	/* 3. Opt-in wifi_ps=1 enables STA powersave with 200 ms inactivity timeout AFTER WPA2 auth */
	sim_setup();
	boot_args = "wifi_ps=1 wifi_idle_ms=40";
	memset(&ep, 0, sizeof(ep));
	CHECK(peach_wifi_start(&ep, false), "peach_wifi_start (wifi_ps=1) failed");
	CHECK(g_st->wifi_ps == 1u && g_st->wifi_idle_ms == 40u,
	    "parsed wifi_ps=%u wifi_idle_ms=%u", g_st->wifi_ps, g_st->wifi_idle_ms);
	memset(&scan, 0, sizeof(scan));
	CHECK(g_sta_ops->scan(&scan) == 0, "scan (wifi_ps=1) failed");
	CHECK(g_sta_ops->join(&join) == 0, "WPA2 join (wifi_ps=1) failed");
	CHECK(g_sim->sta_ps_mode_on_seen == 1u && g_sim->sta_ps_last_mode == PEACH_WMI_STA_PS_ON &&
	    g_sim->sta_ps_inactivity_ms == PEACH_STA_PS_INACTIVITY_MS,
	    "wifi_ps=1 enabled STA_PS_ON with inactivity=%u ms (on_seen=%u last=%u)",
	    g_sim->sta_ps_inactivity_ms, g_sim->sta_ps_mode_on_seen, g_sim->sta_ps_last_mode);
	CHECK(g_sta_ops->leave() == 0, "leave (wifi_ps=1) failed");
	peach_wifi_stop();
	sim_teardown();
	boot_args = "";
}

static void
scenario_aspm_idle_unpin_and_refcount_wake(void)
{
	struct hakios_pcie_ep ep;
	struct hakios_sta_scan scan;

	g_aspm_mode = 1u;
	g_force_wake_unpin_calls = 0u;
	g_wake_sync_calls = 0u;
	g_wake_put_calls = 0u;
	g_wake_release_idle_calls = 0u;

	sim_setup();
	boot_args = "";
	memset(&ep, 0, sizeof(ep));
	peach_wifi_attach_early_en0();
	CHECK(peach_wifi_start(&ep, false), "peach_wifi_start with aspm=1 failed");

	/* peach-wifi thread should unpin boot-time force_wake and call idle release once idle */
	WAIT_FOR(__atomic_load_n(&g_force_wake_unpin_calls, __ATOMIC_ACQUIRE) >= 1u &&
	    __atomic_load_n(&g_wake_release_idle_calls, __ATOMIC_ACQUIRE) >= 1u, 2000);
	CHECK(__atomic_load_n(&g_force_wake_unpin_calls, __ATOMIC_ACQUIRE) == 1u,
	    "force_wake_unpin called once (got %u)", g_force_wake_unpin_calls);
	CHECK(__atomic_load_n(&g_wake_release_idle_calls, __ATOMIC_ACQUIRE) >= 1u,
	    "wake_release_idle invoked while idle (got %u)", g_wake_release_idle_calls);

	/* Scan command wraps with balanced wake_sync/wake_put */
	memset(&scan, 0, sizeof(scan));
	CHECK(g_sta_ops->scan(&scan) == 0, "scan with aspm=1 failed");
	CHECK(__atomic_load_n(&g_wake_sync_calls, __ATOMIC_ACQUIRE) >= 1u &&
	    __atomic_load_n(&g_wake_sync_calls, __ATOMIC_ACQUIRE) ==
	    __atomic_load_n(&g_wake_put_calls, __ATOMIC_ACQUIRE),
	    "wake_sync/wake_put balanced after scan (sync=%u put=%u)",
	    g_wake_sync_calls, g_wake_put_calls);

	/* Clean stop wakes link for teardown and balances wake_sync/wake_put */
	peach_wifi_stop();
	CHECK(__atomic_load_n(&g_wake_sync_calls, __ATOMIC_ACQUIRE) ==
	    __atomic_load_n(&g_wake_put_calls, __ATOMIC_ACQUIRE),
	    "wake_sync/wake_put balanced after stop (sync=%u put=%u)",
	    g_wake_sync_calls, g_wake_put_calls);
	sim_teardown();
	g_aspm_mode = 0u;
}

/* ---- Scenario runner ------------------------------------------------------------------------------ */

int
main(int argc, char **argv)
{
	static const struct {
		const char *name;
		void (*run)(void);
	} scenarios[] = {
		{ "early_en0_and_mac",                  scenario_early_en0_and_mac },
		{ "pcie5_scan_only_bench",              scenario_pcie5_scan_only_bench },
		{ "open_join_tx_rx_ba_leave",           scenario_open_join_tx_rx_ba_leave },
		{ "wpa2_join_m4_barrier_rekey_kickout", scenario_wpa2_join_m4_barrier_rekey_kickout },
		{ "bad_passphrase_and_quiesce_nolock",  scenario_bad_passphrase_and_quiesce_nolock },
		{ "mhi_poll_events_abort",              scenario_mhi_poll_events_abort },
		{ "pcie_wifi_stop_bisect",              scenario_pcie_wifi_stop_bisect },
		{ "wmi_stage5_forensics",               scenario_wmi_stage5_forensics },
		{ "stage8_rollback_and_teardown_safety", scenario_stage8_rollback_and_teardown_safety },
		{ "join_path_regressions",              scenario_join_path_regressions },
		{ "sn4_idle_and_activity_scaling",      scenario_sn4_idle_and_activity_scaling },
		{ "assoc_scan_tx_drain_and_grace",      scenario_assoc_scan_tx_drain_and_grace },
		{ "5g_bleed_rank_and_auth_fallback",    scenario_5g_bleed_rank_and_auth_fallback },
		{ "idle_sleep_backoff_and_wifi_ps",     scenario_idle_sleep_backoff_and_wifi_ps },
		{ "aspm_idle_unpin_and_refcount_wake",  scenario_aspm_idle_unpin_and_refcount_wake },
	};
	const size_t n = sizeof(scenarios) / sizeof(scenarios[0]);

	if (argc < 2) {
		for (size_t i = 0u; i < n; i++)
			printf("%s\n", scenarios[i].name);
		return 0;
	}
	for (size_t i = 0u; i < n; i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].run();
			if (g_failures != 0) {
				fprintf(stderr, "peach_sta_test %s: %d failure(s)\n", scenarios[i].name, g_failures);
				return 1;
			}
			printf("peach_sta_test %s: PASS\n", scenarios[i].name);
			return 0;
		}
	}
	fprintf(stderr, "unknown scenario: %s\n", argv[1]);
	return 2;
}
