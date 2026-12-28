/*
 * Qualcomm WCN7861 (17cb:110e, Peach v2) Station state machine, 802.11
 * Auth/Assoc/HT/VHT/WMM, WPA2-PSK 4-way + Group Key Rekey, Block Ack
 * (ADDBA/DELBA), and HakiOS sta.h / net.h integration.
 *
 * Single-thread hardware ownership invariant:
 *   Once peach-wifi thread starts (scan_only == false), ONLY peach-wifi
 *   touches CE/HTC/HTT/WMI/DP and peach_mhi_chip_rd32/wr32. All sta_ops
 *   mutators submit synchronous commands via a mutex+condvar mailbox;
 *   sta_ops.{state, heard, channels} read lock-protected snapshots;
 *   en0 transmit copies into a 256-slot lock-protected TX ring.
 *
 * Stack discipline:
 *   All large state (CE/HTC, HTT, WMI, DP, WPA, 128-entry scan cache,
 *   256-slot TX queue, WMI scratch structs) lives inside a single heap
 *   struct peach_sta_ctx allocated via kalloc_data(Z_WAITOK | Z_ZERO).
 *   Every function keeps its stack frame strictly <= 1024 bytes.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/random.h>
#include <sys/board/input.h>
#include <sys/board/net.h>
#include <sys/board/sta.h>
#include <sys/systm.h>

#include "board.h"
#include "cache.h"
#include "kernel.h"
#include "peach.h"
#include "peach_dp.h"
#include "peach_hw.h"
#include "peach_wpa.h"
#include "time.h"

/* ---- Constants ------------------------------------------------------------------------------------ */

#define PEACH_STA_SCAN_MAX              128u
#define PEACH_STA_CHAN_MAX              96u
#define PEACH_STA_TX_QUEUE              256u
#define PEACH_STA_MGMT_BUFS             8u
#define PEACH_STA_MGMT_BUF_BYTES        1024u
#define PEACH_STA_EAPOL_Q_SIZE          4u
#define PEACH_STA_EAPOL_MAX_FRAME       512u
#define PEACH_STA_BA_Q_SIZE             8u
#define PEACH_STA_UNMAP_Q_SIZE          8u
#define PEACH_STA_LISTEN_INTERVAL       10u
#define PEACH_STA_DEFAULT_DWELL_MS      110u
#define PEACH_STA_SN4_IDLE_US           200000ULL       /* >= 200 ms zero TX/RX -> drop SN4 to 50 MB/s idle floor */
#define PEACH_STA_DEEP_IDLE_US          2000000ULL      /* >= 2 s zero TX/RX -> relax poll to wifi_idle_ms */
#define PEACH_STA_ACTIVE_QUIET_US       30000ULL        /* >= 30 ms quiet while joined -> relax active poll 2 ms -> 4 ms */
#define PEACH_STA_ACTIVE_SLEEP_MS       2u              /* 500 Hz poll during active TX/RX burst */
#define PEACH_STA_ACTIVE_QUIET_SLEEP_MS 4u              /* 250 Hz poll while joined + quiet (< 200 ms) */
#define PEACH_STA_MID_IDLE_SLEEP_MS     10u             /* 100 Hz poll while 0.2..2 s idle */
#define PEACH_STA_DEEP_IDLE_SLEEP_MS    25u             /* default 40 Hz deep-idle poll (tunable via wifi_idle_ms) */
#define PEACH_STA_SCREEN_OFF_SLEEP_MS   50u             /* 20 Hz relaxed poll while display off + >= 2 s idle */
#define PEACH_STA_DEEP_IDLE_MIN_MS      10u
#define PEACH_STA_DEEP_IDLE_MAX_MS      100u
#define PEACH_STA_PS_INACTIVITY_MS      100u            /* BMPS inactivity window when wifi_ps=1 (instant wake on TX/RX) */
#define PEACH_STA_POST_JOIN_GRACE_US    5000000ULL      /* 5 s post-join grace to keep DHCP/ARP on home channel */
#define PEACH_STA_GRACE_CACHE_MAX_US    30000000ULL     /* Require cached BSSes <= 30 s old for post-join grace */
#define PEACH_STA_ASSOC_ACTIVE_DWELL_MS 40u             /* Cap active off-channel dwell while associated */
#define PEACH_STA_ASSOC_PASSIVE_DWELL_MS 110u           /* Cap passive off-channel dwell while associated */

/* 802.11 HT / VHT capability bits */
#define PEACH_HT_CAP_LDPC               (1u << 0)
#define PEACH_HT_CAP_40                 (1u << 1)
#define PEACH_HT_CAP_SMPS_MASK          (3u << 2)
#define PEACH_HT_CAP_SMPS_STATIC        (0u << 2)
#define PEACH_HT_CAP_SMPS_DYNAMIC       (1u << 2)
#define PEACH_HT_CAP_SMPS_DISABLED      (3u << 2)
#define PEACH_HT_CAP_SGI20              (1u << 5)
#define PEACH_HT_CAP_SGI40              (1u << 6)
#define PEACH_HT_CAP_TX_STBC            (1u << 7)
#define PEACH_HT_CAP_RX_STBC_SHIFT      8u
#define PEACH_HT_CAP_RX_STBC_MASK       (3u << 8)
#define PEACH_OWN_HT_CAP                (PEACH_HT_CAP_LDPC | PEACH_HT_CAP_40 | \
                                         PEACH_HT_CAP_SMPS_DISABLED | PEACH_HT_CAP_SGI20 | \
                                         PEACH_HT_CAP_SGI40 | (1u << PEACH_HT_CAP_RX_STBC_SHIFT))
#define PEACH_OWN_AMPDU_PARAMS          0x03u

#define PEACH_VHT_CAP_RX_LDPC           (1u << 4)
#define PEACH_VHT_CAP_SGI80             (1u << 5)
#define PEACH_VHT_CAP_RX_STBC1          (1u << 8)
#define PEACH_VHT_CAP_AMPDU_SHIFT       23u
#define PEACH_VHT_CAP_AMPDU_MASK        (7u << 23)
#define PEACH_OWN_VHT_CAP               (PEACH_VHT_CAP_RX_LDPC | PEACH_VHT_CAP_SGI80 | \
                                         PEACH_VHT_CAP_RX_STBC1 | (3u << PEACH_VHT_CAP_AMPDU_SHIFT))
#define PEACH_OWN_VHT_MCS_MAP           0xfffau

enum peach_phy_kind {
	PEACH_PHY_LEGACY = 0,
	PEACH_PHY_HT     = 1,
	PEACH_PHY_VHT    = 2,
};

enum peach_cmd_kind {
	PEACH_CMD_NONE    = 0,
	PEACH_CMD_POWER   = 1,
	PEACH_CMD_SCAN    = 2,
	PEACH_CMD_JOIN    = 3,
	PEACH_CMD_LEAVE   = 4,
	PEACH_CMD_QUALITY = 5,
};

/* ---- Heap-resident structures --------------------------------------------------------------------- */

struct peach_scan_entry {
	struct hakios_sta_bss bss;
	uint64_t              seen_us;
	uint8_t               dtim_period;
	bool                  heard_on_chan;
	bool                  has_rsn;
	uint8_t               rsn_ie[PEACH_WPA_RSN_MAX];
	uint16_t              rsn_len;
	uint8_t               rsn_group;
	uint8_t               rsn_pairwise;
	uint8_t               rsn_akm;
	bool                  rsn_mfp_req;
	bool                  wmm;
	uint8_t               rates[16];
	uint8_t               rate_count;
	bool                  ht_cap_seen;
	uint8_t               ht_cap[26];
	bool                  ht_op_seen;
	uint8_t               ht_op[22];
	bool                  vht_cap_seen;
	uint8_t               vht_cap[12];
	bool                  vht_op_seen;
	uint8_t               vht_op[5];
};

struct peach_phy_choice {
	uint32_t kind;
	bool     qos;
	bool     bw40;
	bool     bw80;
	bool     ht40_above;
	uint32_t phymode;
	uint32_t center_freq;
	uint32_t peer_flags;
	uint32_t ht_caps;
	uint32_t max_mpdu;
	uint32_t mpdu_density;
	uint32_t rate_caps;
	uint32_t nss;
	uint32_t vht_caps;
	uint8_t  ht_rates[16];
	uint32_t ht_rate_count;
	uint16_t vht_rx_mcs;
	uint16_t vht_tx_mcs;
	uint32_t vht_rx_max_rate;
	uint32_t vht_tx_max_rate;
};

struct peach_tx_slot {
	uint16_t len;
	uint8_t  bytes[HAKIOS_NET_FRAME_MAX];
};

struct peach_eapol_slot {
	uint16_t len;
	uint8_t  bytes[PEACH_STA_EAPOL_MAX_FRAME];
};

struct peach_sta_ctx {
	/* Lower Peach subsystems */
	struct peach_io          io;
	struct peach_ce_htc      ce;
	struct peach_htt_rx      htt;
	struct peach_wmi         wmi;
	struct peach_dp          dp;
	struct peach_wpa_ctx     wpa;

	/* Identity & mode */
	uint8_t                  own_mac[6];
	bool                     scan_only;
	bool                     sta_attached;
	bool                     powered;
	bool                     running;
	bool                     thread_started;
	bool                     thread_exited;
	bool                     stop_req;
	bool                     mhi_dead;
	bool                     force_wake_held;
	bool                     force_wake_unpinned;
	bool                     in_subsys_wait;
	uint64_t                 abort_time_us;
	int                      wake_token;
	int                      exit_token;
	int                      cmd_done_token;
	int                      caller_done_token;
	uint32_t                 active_callers;

	/* 8 x 1024B Mgmt TX DMA buffer pool */
	uint8_t                 *mgmt_va;
	uint32_t                 mgmt_iova;
	uint32_t                 mgmt_next;
	uint32_t                 mgmt_desc_seq;
	uint16_t                 dot11_seq;

	/* Channels & regulatory domain */
	struct peach_wmi_channel wmi_chans[PEACH_STA_CHAN_MAX];
	uint32_t                 wmi_chan_count;
	struct hakios_sta_channel sta_chans[PEACH_STA_CHAN_MAX];
	uint32_t                 sta_chan_count;
	char                     country[3];

	/* Scan cache (128 BSS entries) */
	struct peach_scan_entry  scan_cache[PEACH_STA_SCAN_MAX];
	uint32_t                 scan_count;
	uint32_t                 scan_id_seq;

	/* Lock-protected snapshots & sta_ops mailbox */
	struct hakios_sta_state  state_snap;
	bool                     cmd_busy;
	bool                     cmd_pending;
	bool                     cmd_done;
	enum peach_cmd_kind      cmd_kind;
	bool                     cmd_power_on;
	struct hakios_sta_scan   cmd_scan;
	struct hakios_sta_join   cmd_join;
	int                      cmd_result;
	bool                     cmd_quality_changed;

	/* en0 TX ring (256 slots) */
	struct peach_tx_slot     tx_q[PEACH_STA_TX_QUEUE];
	uint32_t                 tx_in;
	uint32_t                 tx_out;
	uint64_t                 tx_dropped;
	bool                     tx_open;

	/* Association & peer state */
	bool                     vdev_created;
	bool                     vdev_started;
	bool                     vdev_up;
	bool                     peer_created;
	bool                     peer_mapped;
	bool                     peer_authorized;
	bool                     joined;
	bool                     wpa_active;
	uint8_t                  bssid[6];
	uint16_t                 peer_id;
	uint16_t                 ast_hash;
	uint16_t                 hw_peer_id;
	uint16_t                 search_index;
	uint8_t                  cache_set;
	uint16_t                 unmap_conf_q[PEACH_STA_UNMAP_Q_SIZE];
	uint32_t                 unmap_conf_in;
	uint32_t                 unmap_conf_out;
	uint16_t                 aid;
	uint32_t                 join_freq;
	uint8_t                  our_rsn_ie[24];
	uint16_t                 our_rsn_len;
	struct peach_scan_entry  active_bss;
	struct peach_phy_choice  active_phy;

	/* Scratch buffers (kept off kernel stack) */
	struct peach_wmi_peer_assoc assoc_scratch;
	struct peach_wmi_channel    chan_scratch;
	struct peach_scan_entry     rx_parse_scratch;
	uint8_t                     eapol_tx_frame[PEACH_STA_EAPOL_MAX_FRAME];
	struct peach_wpa_keys       wpa_keys_scratch;

	/* Async WMI / HTT event state */
	bool                     ev_scan_started;
	bool                     ev_scan_done;
	uint32_t                 scan_id;
	uint32_t                 ev_scan_id;
	uint32_t                 ev_scan_reason;
	uint32_t                 scan_ev_count;
	uint32_t                 scan_ev_mask;
	uint32_t                 scan_last_reason;
	uint32_t                 scan_ev_mismatch;
	bool                     ev_vdev_start_resp;
	uint32_t                 ev_vdev_start_status;
	bool                     ev_vdev_stopped;
	bool                     ev_peer_assoc_conf;
	bool                     ev_peer_delete_resp;
	bool                     ev_install_key_comp;
	uint32_t                 ev_install_key_status;
	bool                     ev_mgmt_tx_comp;
	uint32_t                 ev_mgmt_tx_desc;
	uint32_t                 ev_mgmt_tx_status;
	bool                     ev_auth_resp;
	uint16_t                 ev_auth_alg;
	uint16_t                 ev_auth_seq;
	uint16_t                 ev_auth_status;
	bool                     ev_assoc_resp;
	uint16_t                 ev_assoc_cap;
	uint16_t                 ev_assoc_status;
	uint16_t                 ev_assoc_aid;
	uint8_t                  ev_assoc_rates[16];
	uint8_t                  ev_assoc_rate_count;
	bool                     ev_assoc_qos;
	bool                     ev_assoc_ht_op_seen;
	uint8_t                  ev_assoc_ht_op[2];
	bool                     ev_assoc_vht_op_seen;
	uint8_t                  ev_assoc_vht_op[3];
	bool                     ev_disconnect;
	uint32_t                 ev_disconnect_reason;
	bool                     ev_stats_ready;
	struct peach_wmi_stats_snap ev_stats;

	/* Deferred queues to avoid WMI/DP callback re-entrancy */
	struct peach_eapol_slot  eapol_q[PEACH_STA_EAPOL_Q_SIZE];
	uint32_t                 eapol_q_in;
	uint32_t                 eapol_q_out;
	struct peach_ba_req      ba_q[PEACH_STA_BA_Q_SIZE];
	uint32_t                 ba_q_in;
	uint32_t                 ba_q_out;

	/* Quality / rate / liveness tracking */
	int16_t                  cur_rssi;
	int16_t                  cur_noise;
	uint32_t                 cur_tx_kbps;
	uint8_t                  cur_tx_mcs;
	uint8_t                  cur_tx_nss;
	uint8_t                  cur_tx_kind;
	uint16_t                 cur_tx_mhz;
	uint64_t                 last_alive_us;
	uint64_t                 joined_us;
	uint32_t                 rekey_count;
	uint32_t                 addba_count;

	/* Dynamic PCIe0 SN4 BCM scaling (active during bring-up/scan/assoc/TX/RX, idle floor after >= 500 ms quiet) */
	bool                     sn4_active;
	uint64_t                 last_sn4_activity_us;

	/* Power-efficiency boot-arg knobs (wifi_ps=0 default CAM; wifi_idle_ms=25 default deep-idle poll) */
	uint32_t                 wifi_ps;
	uint32_t                 wifi_idle_ms;
};

/* ---- Global state --------------------------------------------------------------------------------- */

static LCK_GRP_DECLARE(peach_sta_lck_grp, "peach-sta");
static LCK_MTX_DECLARE(peach_sta_lock, &peach_sta_lck_grp);

static volatile uint32_t g_peach_quiesce = 0u;
static bool g_en0_attached = false;
static bool g_en0_mac_set = false;
static uint8_t g_en0_mac[6];
static struct peach_sta_ctx *g_st = NULL;

static const uint8_t k_peach_default_mac[6] = { 0x02u, 0x78u, 0x61u, 0x15u, 0x88u, 0x50u };

static const uint16_t k_peach_2g_freqs[] = {
	2412u, 2417u, 2422u, 2427u, 2432u, 2437u, 2442u,
	2447u, 2452u, 2457u, 2462u, 2467u, 2472u,
};

static const uint16_t k_peach_5g_freqs[] = {
	5180u, 5200u, 5220u, 5240u,
	5260u, 5280u, 5300u, 5320u,
	5500u, 5520u, 5540u, 5560u, 5580u, 5600u, 5620u, 5640u, 5660u, 5680u, 5700u, 5720u,
	5745u, 5765u, 5785u, 5805u, 5825u,
};

static bool
peach_is_valid_5g_freq(uint16_t freq)
{
	uint32_t i;

	for (i = 0u; i < (uint32_t)(sizeof(k_peach_5g_freqs) / sizeof(k_peach_5g_freqs[0])); i++) {
		if (k_peach_5g_freqs[i] == freq)
			return true;
	}
	return false;
}

static bool peach_link_transmit(mbuf_t packet, size_t length);

static struct hakios_net_link peach_net_link = {
	.name     = "WCN7861 (Peach)",
	.unit     = 0u,
	.wireless = true,
	.up       = false,
	.transmit = peach_link_transmit,
};

/* ---- Helpers: atomics, time, MACs, I/O backend ---------------------------------------------------- */

static inline bool
peach_sta_quiesced(void)
{
	return __atomic_load_n(&g_peach_quiesce, __ATOMIC_ACQUIRE) != 0u;
}

static inline bool
peach_sta_stopping(const struct peach_sta_ctx *st)
{
	return peach_sta_quiesced() ||
	    (st && (__atomic_load_n(&st->stop_req, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&st->mhi_dead, __ATOMIC_ACQUIRE)));
}

static inline bool
peach_sta_poll_mhi(struct peach_sta_ctx *st)
{
	if (peach_sta_quiesced())
		return false;
	if (!peach_mhi_poll_events()) {
		if (st)
			__atomic_store_n(&st->mhi_dead, true, __ATOMIC_RELEASE);
		return false;
	}
	return true;
}

static inline bool
peach_mac_is_zero(const uint8_t mac[6])
{
	return (mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | mac[5]) == 0u;
}

static inline bool
peach_mac_is_bcast(const uint8_t mac[6])
{
	return (mac[0] & mac[1] & mac[2] & mac[3] & mac[4] & mac[5]) == 0xffu;
}

static uint32_t
peach_io_chip_rd32(void *ctx __unused, uint32_t off)
{
	return peach_mhi_chip_rd32(off);
}

static void
peach_io_chip_wr32(void *ctx __unused, uint32_t off, uint32_t val)
{
	peach_mhi_chip_wr32(off, val);
}

static bool
peach_io_dma_alloc(void *ctx __unused, uint32_t size, uint32_t align, uint32_t *iova, void **va)
{
	return peach_mhi_dma_alloc(size, align, iova, va);
}

static bool
peach_io_dma_alloc_nc(void *ctx __unused, uint32_t size, uint32_t align, uint32_t *iova, void **va)
{
	return peach_mhi_dma_alloc_nc(size, align, iova, va);
}

static void
peach_io_dma_clean(void *ctx __unused, const void *va, size_t len)
{
	peach_mhi_dma_clean(va, len);
}

static void
peach_io_dma_inval(void *ctx __unused, void *va, size_t len)
{
	peach_mhi_dma_inval(va, len);
}

static uint64_t
peach_io_now_us(void *ctx)
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;

	if (st && st->in_subsys_wait && peach_sta_stopping(st)) {
		st->abort_time_us += 60000000ULL;
		return now_us() + st->abort_time_us;
	}
	return now_us();
}

static void
peach_io_sleep_ms(void *ctx, uint32_t ms)
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;

	if (st && !peach_sta_poll_mhi(st) && st->in_subsys_wait)
		return;
	if (!peach_sta_quiesced())
		sleep_ms(ms);
}

static uint64_t
peach_sta_now_us(const struct peach_sta_ctx *st __unused)
{
	return now_us();
}

static void
peach_sta_sleep_ms(const struct peach_sta_ctx *st, uint32_t ms)
{
	if (!peach_sta_stopping(st))
		st->io.sleep_ms(st->io.ctx, ms);
}

/* ---- Snapshot updates ----------------------------------------------------------------------------- */

static void
peach_sta_update_state_snap(struct peach_sta_ctx *st, enum hakios_sta_phase phase, int last_error)
{
	lck_mtx_lock(&peach_sta_lock);
	st->state_snap.phase = phase;
	st->state_snap.last_error = last_error;
	st->state_snap.country[0] = st->country[0];
	st->state_snap.country[1] = st->country[1];
	if (phase == HAKIOS_STA_JOINING || phase == HAKIOS_STA_JOINED) {
		st->state_snap.bss = st->active_bss.bss;
		st->state_snap.bss.rssi = st->cur_rssi;
		st->state_snap.noise = st->cur_noise;
		st->state_snap.tx_kbps = st->cur_tx_kbps;
		st->state_snap.tx_mcs = st->cur_tx_mcs;
		st->state_snap.tx_nss = st->cur_tx_nss;
		st->state_snap.tx_kind = st->cur_tx_kind;
		st->state_snap.tx_mhz = st->cur_tx_mhz;
	} else {
		bzero(&st->state_snap.bss, sizeof(st->state_snap.bss));
		st->state_snap.noise = 0;
		st->state_snap.tx_kbps = 0u;
		st->state_snap.tx_mcs = 0u;
		st->state_snap.tx_nss = 0u;
		st->state_snap.tx_kind = HAKIOS_STA_RATE_LEGACY;
		st->state_snap.tx_mhz = 0u;
	}
	lck_mtx_unlock(&peach_sta_lock);
}

/* ---- 802.11 IE & Rate / HT / VHT / Management Frame Helpers --------------------------------------- */

static bool
peach_rate_is_cck(uint8_t rate)
{
	uint8_t r = rate & 0x7fu;

	return r == 2u || r == 4u || r == 11u || r == 22u;
}

static bool
peach_rate_is_ofdm(uint8_t rate)
{
	uint8_t r = rate & 0x7fu;

	return r == 12u || r == 18u || r == 24u || r == 36u ||
	    r == 48u || r == 72u || r == 96u || r == 108u;
}

static bool
peach_rate_usable(uint8_t rate, bool band5)
{
	return peach_rate_is_ofdm(rate) || (!band5 && peach_rate_is_cck(rate));
}

static uint8_t
peach_rate_for_fw(uint8_t rate)
{
	uint8_t r = rate & 0x7fu;

	return (uint8_t)(r | (peach_rate_is_cck(r) ? PEACH_WMI_RATE_CCK : 0u));
}

static uint32_t
peach_offer_rates(const struct peach_scan_entry *net, bool band5, uint8_t *out, uint32_t cap)
{
	static const uint8_t k_mand_5g[3] = { 0x8cu, 0x98u, 0xb0u };
	static const uint8_t k_mand_2g[4] = { 0x82u, 0x84u, 0x8bu, 0x96u };
	uint32_t n = 0u, i, k;

	for (i = 0u; i < net->rate_count && n < cap; i++) {
		bool dup = false;

		if (!peach_rate_usable(net->rates[i], band5))
			continue;
		for (k = 0u; k < n; k++) {
			if ((out[k] & 0x7fu) == (net->rates[i] & 0x7fu)) {
				dup = true;
				break;
			}
		}
		if (!dup)
			out[n++] = net->rates[i];
	}
	if (n > 0u)
		return n;

	if (band5) {
		for (i = 0u; i < sizeof(k_mand_5g) && n < cap; i++)
			out[n++] = k_mand_5g[i];
	} else {
		for (i = 0u; i < sizeof(k_mand_2g) && n < cap; i++)
			out[n++] = k_mand_2g[i];
	}
	return n;
}

static uint32_t
peach_ht_density_us(uint32_t code)
{
	static const uint8_t k_us[8] = { 0u, 1u, 1u, 1u, 2u, 4u, 8u, 16u };

	return k_us[code & 7u];
}

static uint16_t
peach_vht_limit_mcs(uint16_t theirs, uint16_t ours)
{
	uint16_t out = 0u;
	unsigned s;

	for (s = 0u; s < 8u; s++) {
		unsigned a = (theirs >> (2u * s)) & 3u;
		unsigned b = (ours >> (2u * s)) & 3u;
		unsigned v = (a == 3u || b == 3u) ? 3u : ((a < b) ? a : b);

		out = (uint16_t)(out | (v << (2u * s)));
	}
	return out;
}

static void
peach_choose_phy(const struct peach_scan_entry *net, uint32_t chains, bool band5, uint32_t freq,
    struct peach_phy_choice *c)
{
	uint32_t streams = (chains >= 2u) ? 2u : 1u;
	uint16_t ap_ht;
	uint8_t ap_ampdu;
	const uint8_t *ap_rx;
	uint32_t i, max_stream = 0u, secondary;

	bzero(c, sizeof(*c));
	c->kind = PEACH_PHY_LEGACY;
	c->phymode = band5 ? PEACH_WMI_MODE_11A : PEACH_WMI_MODE_11G;
	c->nss = 1u;

	if (!net->ht_cap_seen || !net->ht_op_seen || !net->wmm)
		return;

	ap_ht = peach_rd16(net->ht_cap);
	ap_ampdu = net->ht_cap[2];
	ap_rx = net->ht_cap + 3u;

	c->kind = PEACH_PHY_HT;
	c->qos = true;
	c->ht_caps = ap_ht & (PEACH_OWN_HT_CAP | PEACH_HT_CAP_SMPS_MASK |
	    PEACH_HT_CAP_TX_STBC | PEACH_HT_CAP_RX_STBC_MASK);
	c->max_mpdu = (1u << (13u + (ap_ampdu & 3u))) - 1u;
	c->mpdu_density = peach_ht_density_us((ap_ampdu >> 2) & 7u);
	c->peer_flags = PEACH_WMI_PEER_FLAG_HT | PEACH_WMI_PEER_FLAG_QOS;
	c->rate_caps = PEACH_WMI_RC_HT;

	if (ap_ht & PEACH_OWN_HT_CAP & PEACH_HT_CAP_LDPC)
		c->peer_flags |= PEACH_WMI_PEER_FLAG_LDPC;
	if (ap_ht & (PEACH_HT_CAP_SGI20 | PEACH_HT_CAP_SGI40))
		c->rate_caps |= PEACH_WMI_RC_SGI;
	if (ap_ht & PEACH_HT_CAP_TX_STBC) {
		c->rate_caps |= PEACH_WMI_RC_TX_STBC;
		c->peer_flags |= PEACH_WMI_PEER_FLAG_STBC;
	}
	if (ap_ht & PEACH_HT_CAP_RX_STBC_MASK) {
		uint32_t rx_stbc = (ap_ht & PEACH_HT_CAP_RX_STBC_MASK) >> PEACH_HT_CAP_RX_STBC_SHIFT;

		c->rate_caps |= rx_stbc << PEACH_WMI_RC_RX_STBC_SHIFT;
		c->peer_flags |= PEACH_WMI_PEER_FLAG_STBC;
	}
	switch (ap_ht & PEACH_HT_CAP_SMPS_MASK) {
	case PEACH_HT_CAP_SMPS_STATIC:
		c->peer_flags |= PEACH_WMI_PEER_FLAG_STATIC_MIMO_PS;
		break;
	case PEACH_HT_CAP_SMPS_DYNAMIC:
		c->peer_flags |= PEACH_WMI_PEER_FLAG_DYN_MIMO_PS;
		break;
	case PEACH_HT_CAP_SMPS_DISABLED:
		c->peer_flags |= PEACH_WMI_PEER_FLAG_SPATIAL_MUX;
		break;
	default:
		break;
	}

	for (i = 0u; i < 8u * streams && c->ht_rate_count < 16u; i++) {
		if (ap_rx[i / 8u] & (1u << (i % 8u))) {
			c->ht_rates[c->ht_rate_count++] = (uint8_t)i;
			max_stream = i / 8u + 1u;
		}
	}
	if (c->ht_rate_count == 0u) {
		for (i = 0u; i < 8u; i++)
			c->ht_rates[c->ht_rate_count++] = (uint8_t)i;
		max_stream = 1u;
	}
	c->nss = max_stream ? max_stream : 1u;
	if (ap_rx[1] != 0u)
		c->rate_caps |= PEACH_WMI_RC_DS;

	secondary = net->ht_op[1] & 3u;
	if ((ap_ht & PEACH_HT_CAP_40) != 0u && (net->ht_op[1] & 0x04u) != 0u &&
	    (secondary == 1u || secondary == 3u)) {
		c->bw40 = true;
		c->ht40_above = (secondary == 1u);
		c->peer_flags |= PEACH_WMI_PEER_FLAG_40MHZ;
		c->rate_caps |= PEACH_WMI_RC_CW40;
		c->center_freq = c->ht40_above ? (freq + 10u) : (freq - 10u);
	}
	c->phymode = band5
	    ? (c->bw40 ? PEACH_WMI_MODE_11NA_HT40 : PEACH_WMI_MODE_11NA_HT20)
	    : (c->bw40 ? PEACH_WMI_MODE_11NG_HT40 : PEACH_WMI_MODE_11NG_HT20);

	if (!band5 || !net->vht_cap_seen || !net->vht_op_seen)
		return;

	{
		uint32_t ap_vht = peach_rd32(net->vht_cap);
		uint16_t ap_rx_map = peach_rd16(net->vht_cap + 4u);
		uint16_t ap_rx_hi = peach_rd16(net->vht_cap + 6u) & 0x1fffu;
		uint16_t ap_tx_map = peach_rd16(net->vht_cap + 8u);
		uint16_t ap_tx_hi = peach_rd16(net->vht_cap + 10u) & 0x1fffu;
		uint32_t vht_ampdu = (ap_vht & PEACH_VHT_CAP_AMPDU_MASK) >> PEACH_VHT_CAP_AMPDU_SHIFT;
		uint32_t vht_max = (1u << (13u + vht_ampdu)) - 1u;
		uint16_t rx_lim = peach_vht_limit_mcs(ap_rx_map, PEACH_OWN_VHT_MCS_MAP);
		uint32_t vht_streams = 0u, s;
		uint32_t width = net->vht_op[0];
		uint32_t seg0 = net->vht_op[1];

		c->kind = PEACH_PHY_VHT;
		c->peer_flags |= PEACH_WMI_PEER_FLAG_VHT;
		c->vht_caps = ap_vht;
		if (vht_max > c->max_mpdu)
			c->max_mpdu = vht_max;
		for (s = 0u; s < 8u; s++) {
			if (((rx_lim >> (2u * s)) & 3u) != 3u)
				vht_streams = s + 1u;
		}
		if (vht_streams > 0u)
			c->nss = vht_streams;
		c->vht_rx_max_rate = ap_tx_hi;
		c->vht_rx_mcs = peach_vht_limit_mcs(ap_tx_map, PEACH_OWN_VHT_MCS_MAP);
		c->vht_tx_max_rate = ap_rx_hi;
		c->vht_tx_mcs = rx_lim;
		if (width >= 1u && seg0 != 0u) {
			c->bw80 = true;
			c->peer_flags |= PEACH_WMI_PEER_FLAG_80MHZ;
			c->center_freq = 5000u + 5u * seg0;
		}
		c->phymode = c->bw80 ? PEACH_WMI_MODE_11AC_VHT80
		    : (c->bw40 ? PEACH_WMI_MODE_11AC_VHT40 : PEACH_WMI_MODE_11AC_VHT20);
	}
}

static void
peach_compute_link_metrics(struct peach_sta_ctx *st)
{
	const struct peach_phy_choice *c = &st->active_phy;
	static const uint8_t k_scale12[10] = { 6u, 12u, 18u, 24u, 36u, 48u, 54u, 60u, 72u, 80u };

	st->cur_tx_mhz = c->bw80 ? 80u : (c->bw40 ? 40u : 20u);
	if (c->kind == PEACH_PHY_VHT) {
		uint8_t nss = (uint8_t)(c->nss ? c->nss : 1u);
		unsigned code = (c->vht_tx_mcs >> (2u * (nss - 1u))) & 3u;
		uint8_t mcs = (code == 2u) ? 9u : (code == 1u ? 8u : 7u);
		uint32_t nsd = c->bw80 ? 234u : (c->bw40 ? 108u : 52u);
		uint32_t sym = (c->bw80 ? ((c->vht_caps & PEACH_VHT_CAP_SGI80) != 0u)
		    : ((c->rate_caps & PEACH_WMI_RC_SGI) != 0u)) ? 36u : 40u;

		if (st->cur_tx_mhz == 20u && nss < 3u && mcs == 9u)
			mcs = 8u;
		st->cur_tx_kind = HAKIOS_STA_RATE_VHT;
		st->cur_tx_nss = nss;
		st->cur_tx_mcs = mcs;
		st->cur_tx_kbps = (uint32_t)(((uint64_t)nsd * k_scale12[mcs] * nss * 10000ULL) /
		    ((uint64_t)sym * 12ULL));
	} else if (c->kind == PEACH_PHY_HT) {
		uint8_t nss = (uint8_t)(c->nss ? c->nss : 1u);
		uint8_t top = 7u;
		uint32_t i, nsd = c->bw40 ? 108u : 52u;
		uint32_t sym = ((c->rate_caps & PEACH_WMI_RC_SGI) != 0u) ? 36u : 40u;

		if (c->ht_rate_count > 0u) {
			top = 0u;
			for (i = 0u; i < c->ht_rate_count; i++) {
				if (c->ht_rates[i] > top)
					top = c->ht_rates[i];
			}
		}
		st->cur_tx_kind = HAKIOS_STA_RATE_HT;
		st->cur_tx_nss = nss;
		st->cur_tx_mcs = top;
		st->cur_tx_kbps = (uint32_t)(((uint64_t)nsd * k_scale12[top % 8u] * nss * 10000ULL) /
		    ((uint64_t)sym * 12ULL));
	} else {
		uint8_t top_r = 12u;

		if (st->active_bss.rate_count > 0u)
			top_r = st->active_bss.rates[st->active_bss.rate_count - 1u] & 0x7fu;
		st->cur_tx_kind = HAKIOS_STA_RATE_LEGACY;
		st->cur_tx_nss = 0u;
		st->cur_tx_mcs = 0u;
		st->cur_tx_kbps = (uint32_t)top_r * 500u;
	}
}

static void
peach_parse_rsn_ie(const uint8_t *val, uint32_t elen, struct peach_scan_entry *e)
{
	uint32_t pos = 0u, count, i;

	if (elen < 2u || peach_rd16(val) != 1u)
		return;
	if (2u + elen > PEACH_WPA_RSN_MAX)
		return;

	e->rsn_ie[0] = PEACH_DOT11_IE_RSN;
	e->rsn_ie[1] = (uint8_t)elen;
	memcpy(e->rsn_ie + 2u, val, elen);
	e->rsn_len = (uint16_t)(2u + elen);
	e->has_rsn = true;
	e->rsn_group = PEACH_RSN_CIPHER_CCMP;
	e->rsn_pairwise = 0u;
	e->rsn_akm = 0u;
	e->rsn_mfp_req = false;

	pos = 2u;
	if (pos + 4u > elen)
		return;
	if (val[pos] == 0x00u && val[pos + 1u] == 0x0fu && val[pos + 2u] == 0xacu)
		e->rsn_group = val[pos + 3u];
	pos += 4u;

	if (pos + 2u > elen)
		return;
	count = peach_rd16(val + pos);
	pos += 2u;
	if (count > (elen - pos) / 4u)
		return;
	for (i = 0u; i < count; i++, pos += 4u) {
		if (val[pos] == 0x00u && val[pos + 1u] == 0x0fu && val[pos + 2u] == 0xacu) {
			uint8_t suite = val[pos + 3u];

			if (suite == PEACH_RSN_CIPHER_CCMP)
				e->rsn_pairwise = PEACH_RSN_CIPHER_CCMP;
			else if (e->rsn_pairwise == 0u)
				e->rsn_pairwise = suite;
		}
	}

	if (pos + 2u > elen)
		return;
	count = peach_rd16(val + pos);
	pos += 2u;
	if (count > (elen - pos) / 4u)
		return;
	for (i = 0u; i < count; i++, pos += 4u) {
		if (val[pos] == 0x00u && val[pos + 1u] == 0x0fu && val[pos + 2u] == 0xacu) {
			uint8_t akm = val[pos + 3u];

			if (akm == PEACH_RSN_AKM_PSK)
				e->rsn_akm = PEACH_RSN_AKM_PSK;
			else if (e->rsn_akm == 0u)
				e->rsn_akm = akm;
		}
	}

	if (pos + 2u <= elen) {
		uint16_t caps = peach_rd16(val + pos);

		e->rsn_mfp_req = (caps & PEACH_RSN_CAP_MFP_REQUIRED) != 0u;
	}
}

static void
peach_parse_beacon_into(struct peach_sta_ctx *st, const struct peach_mgmt_rx_ev *ev)
{
	struct peach_scan_entry *e = &st->rx_parse_scratch;
	const uint8_t *f = ev->frame;
	const uint8_t *elems;
	uint32_t elems_len, pos = 0u, i;
	uint32_t idx;
	uint16_t ds_freq = 0u;
	bool found = false;

	if (!f || ev->frame_len < PEACH_DOT11_HDR_BYTES + PEACH_DOT11_BEACON_FIXED_BYTES)
		return;

	bzero(e, sizeof(*e));
	memcpy(e->bss.bssid, f + 16u, 6u);
	e->bss.frequency = (uint16_t)ev->freq;
	e->bss.rssi = (int16_t)ev->rssi_dbm;
	e->bss.beacon_interval = peach_rd16(f + 32u);
	e->bss.capability = peach_rd16(f + 34u);
	e->seen_us = peach_sta_now_us(st);
	e->dtim_period = 1u;
	e->heard_on_chan = true;

	elems = f + PEACH_DOT11_HDR_BYTES + PEACH_DOT11_BEACON_FIXED_BYTES;
	elems_len = ev->frame_len - (PEACH_DOT11_HDR_BYTES + PEACH_DOT11_BEACON_FIXED_BYTES);

	e->bss.elements_length = (uint16_t)((elems_len > HAKIOS_STA_ELEMENTS_MOST)
	    ? HAKIOS_STA_ELEMENTS_MOST : elems_len);
	if (e->bss.elements_length > 0u)
		memcpy(e->bss.elements, elems, e->bss.elements_length);

	while (pos + 2u <= elems_len) {
		uint8_t id = elems[pos];
		uint8_t elen = elems[pos + 1u];
		const uint8_t *val = elems + pos + 2u;

		if (pos + 2u + elen > elems_len)
			break;

		switch (id) {
		case PEACH_DOT11_IE_SSID:
			if (elen > 0u && elen <= 32u) {
				memcpy(e->bss.ssid, val, elen);
				e->bss.ssid_length = elen;
			}
			break;
		case PEACH_DOT11_IE_DS_PARAMS:
			if (elen == 1u && val[0] >= 1u && val[0] <= 14u)
				ds_freq = (val[0] == 14u) ? 2484u : (uint16_t)(2407u + (uint32_t)val[0] * 5u);
			break;
		case PEACH_DOT11_IE_RATES:
		case PEACH_DOT11_IE_EXT_RATES:
			for (i = 0u; i < elen && e->rate_count < sizeof(e->rates); i++)
				e->rates[e->rate_count++] = val[i];
			break;
		case PEACH_DOT11_IE_TIM:
			if (elen >= 2u && val[1] != 0u)
				e->dtim_period = val[1];
			break;
		case PEACH_DOT11_IE_RSN:
			peach_parse_rsn_ie(val, elen, e);
			break;
		case PEACH_DOT11_IE_HT_CAP:
			if (elen >= 26u) {
				memcpy(e->ht_cap, val, 26u);
				e->ht_cap_seen = true;
			}
			break;
		case PEACH_DOT11_IE_HT_OP:
			if (elen >= 2u) {
				uint32_t copy = (elen > sizeof(e->ht_op)) ? sizeof(e->ht_op) : elen;

				memcpy(e->ht_op, val, copy);
				e->ht_op_seen = true;
			}
			break;
		case PEACH_DOT11_IE_VHT_CAP:
			if (elen >= 12u) {
				memcpy(e->vht_cap, val, 12u);
				e->vht_cap_seen = true;
			}
			break;
		case PEACH_DOT11_IE_VHT_OP:
			if (elen >= 3u) {
				uint32_t copy = (elen > sizeof(e->vht_op)) ? sizeof(e->vht_op) : elen;

				memcpy(e->vht_op, val, copy);
				e->vht_op_seen = true;
			}
			break;
		case PEACH_DOT11_IE_VENDOR:
			if (elen >= 6u && val[0] == 0x00u && val[1] == 0x50u &&
			    val[2] == 0xf2u && val[3] == 0x02u &&
			    (val[4] == 0x00u || val[4] == 0x01u))
				e->wmm = true;
			break;
		default:
			break;
		}
		pos += 2u + elen;
	}

	if (ev->freq < 5000u) {
		if (ds_freq != 0u) {
			e->bss.frequency = ds_freq;
			e->heard_on_chan = (ev->freq == ds_freq);
		}
	} else if (e->ht_op_seen && e->ht_op[0] >= 36u && e->ht_op[0] <= 177u) {
		uint16_t primary_freq = (uint16_t)(5000u + (uint32_t)e->ht_op[0] * 5u);

		if (peach_is_valid_5g_freq(primary_freq)) {
			e->bss.frequency = primary_freq;
			e->heard_on_chan = (primary_freq == ev->freq);
		}
	}

	lck_mtx_lock(&peach_sta_lock);
	for (idx = 0u; idx < st->scan_count; idx++) {
		if (memcmp(st->scan_cache[idx].bss.bssid, e->bss.bssid, 6u) == 0) {
			/* Do not let an off-channel bleed overwrite an on-channel or stronger entry */
			if (!e->heard_on_chan &&
			    (st->scan_cache[idx].heard_on_chan ||
			     st->scan_cache[idx].bss.rssi >= e->bss.rssi)) {
				found = true;
				break;
			}
			/* Preserve previously discovered non-empty SSID on hidden-beacon update */
			if (e->bss.ssid_length == 0u && st->scan_cache[idx].bss.ssid_length > 0u) {
				memcpy(e->bss.ssid, st->scan_cache[idx].bss.ssid,
				    st->scan_cache[idx].bss.ssid_length);
				e->bss.ssid_length = st->scan_cache[idx].bss.ssid_length;
			}
			st->scan_cache[idx] = *e;
			found = true;
			break;
		}
	}
	if (!found) {
		if (st->scan_count < PEACH_STA_SCAN_MAX) {
			st->scan_cache[st->scan_count++] = *e;
		} else {
			/* Evict weakest entry if new one is stronger */
			uint32_t worst = 0u;

			for (idx = 1u; idx < PEACH_STA_SCAN_MAX; idx++) {
				if (st->scan_cache[idx].bss.rssi < st->scan_cache[worst].bss.rssi)
					worst = idx;
			}
			if (e->bss.rssi > st->scan_cache[worst].bss.rssi)
				st->scan_cache[worst] = *e;
		}
	}
	lck_mtx_unlock(&peach_sta_lock);
}

static void
peach_dot11_hdr(uint8_t *f, uint8_t subtype, const uint8_t ra[6], const uint8_t sa[6],
    const uint8_t bssid[6], uint16_t seq)
{
	bzero(f, PEACH_DOT11_HDR_BYTES);
	f[0] = subtype;
	memcpy(f + 4u, ra, 6u);
	memcpy(f + 10u, sa, 6u);
	memcpy(f + 16u, bssid, 6u);
	peach_wr16(f + 22u, (uint16_t)((seq & 0x0fffu) << 4));
}

static uint32_t
peach_build_auth_req(uint8_t *f, uint32_t cap, const uint8_t own[6], const uint8_t bssid[6], uint16_t seq)
{
	uint32_t bytes = PEACH_DOT11_HDR_BYTES + 6u;

	if (cap < bytes)
		return 0u;
	peach_dot11_hdr(f, PEACH_DOT11_SUBTYPE_AUTH, bssid, own, bssid, seq);
	peach_wr16(f + PEACH_DOT11_HDR_BYTES + 0u, 0u); /* Open System */
	peach_wr16(f + PEACH_DOT11_HDR_BYTES + 2u, 1u); /* Seq 1 */
	peach_wr16(f + PEACH_DOT11_HDR_BYTES + 4u, 0u); /* Status 0 */
	return bytes;
}

static uint32_t
peach_build_deauth(uint8_t *f, uint32_t cap, const uint8_t own[6], const uint8_t bssid[6],
    uint16_t seq, uint16_t reason)
{
	uint32_t bytes = PEACH_DOT11_HDR_BYTES + 2u;

	if (cap < bytes)
		return 0u;
	peach_dot11_hdr(f, PEACH_DOT11_SUBTYPE_DEAUTH, bssid, own, bssid, seq);
	peach_wr16(f + PEACH_DOT11_HDR_BYTES, reason);
	return bytes;
}

static uint32_t
peach_build_assoc_req(struct peach_sta_ctx *st, uint8_t *f, uint32_t cap, bool rsn,
    uint8_t group_cipher, uint16_t seq)
{
	const struct peach_scan_entry *net = &st->active_bss;
	const struct peach_phy_choice *phy = &st->active_phy;
	bool band5 = (st->join_freq >= 5000u);
	uint8_t rates[16];
	uint32_t rate_count, sup, ext;
	bool spectrum;
	uint32_t at = PEACH_DOT11_HDR_BYTES;
	uint16_t cap_info;
	uint32_t need;

	rate_count = peach_offer_rates(net, band5, rates, sizeof(rates));
	sup = (rate_count > 8u) ? 8u : rate_count;
	ext = rate_count - sup;
	spectrum = band5 && ((net->bss.capability & PEACH_DOT11_CAP_SPECTRUM_MGMT) != 0u);

	need = PEACH_DOT11_HDR_BYTES + 4u +
	    (2u + net->bss.ssid_length) +
	    (2u + sup) +
	    (ext ? (2u + ext) : 0u) +
	    (spectrum ? 8u : 0u) +
	    (rsn ? 22u : 0u) +
	    ((phy->kind >= PEACH_PHY_HT) ? (2u + 26u) : 0u) +
	    ((phy->kind >= PEACH_PHY_VHT) ? (2u + 12u) : 0u) +
	    (phy->qos ? 9u : 0u);
	if (cap < need || net->bss.ssid_length == 0u || net->bss.ssid_length > 32u)
		return 0u;

	peach_dot11_hdr(f, PEACH_DOT11_SUBTYPE_ASSOC_REQ, st->bssid, st->own_mac, st->bssid, seq);

	cap_info = PEACH_DOT11_CAP_ESS;
	if (net->bss.capability & PEACH_DOT11_CAP_PRIVACY)
		cap_info |= PEACH_DOT11_CAP_PRIVACY;
	if (!band5)
		cap_info |= (uint16_t)(net->bss.capability & (PEACH_DOT11_CAP_SHORT_PREAMBLE | PEACH_DOT11_CAP_SHORT_SLOT));
	if (spectrum)
		cap_info |= PEACH_DOT11_CAP_SPECTRUM_MGMT;

	peach_wr16(f + at, cap_info);
	peach_wr16(f + at + 2u, PEACH_STA_LISTEN_INTERVAL);
	at += 4u;

	/* SSID */
	f[at++] = PEACH_DOT11_IE_SSID;
	f[at++] = net->bss.ssid_length;
	memcpy(f + at, net->bss.ssid, net->bss.ssid_length);
	at += net->bss.ssid_length;

	/* Supported Rates */
	f[at++] = PEACH_DOT11_IE_RATES;
	f[at++] = (uint8_t)sup;
	memcpy(f + at, rates, sup);
	at += sup;

	/* Extended Supported Rates */
	if (ext > 0u) {
		f[at++] = PEACH_DOT11_IE_EXT_RATES;
		f[at++] = (uint8_t)ext;
		memcpy(f + at, rates + sup, ext);
		at += ext;
	}

	/* Spectrum Management (Power Cap + Supported Channels) */
	if (spectrum) {
		f[at++] = PEACH_DOT11_IE_POWER_CAP;
		f[at++] = 2u;
		f[at++] = 0u;
		f[at++] = 20u;
		f[at++] = PEACH_DOT11_IE_SUPPORTED_CHANS;
		f[at++] = 2u;
		f[at++] = 36u;
		f[at++] = 25u;
	}

	/* RSN IE (WPA2-PSK: CCMP pairwise, selected group cipher, PSK AKM) */
	if (rsn) {
		uint32_t rsn_start = at;

		f[at++] = PEACH_DOT11_IE_RSN;
		f[at++] = 20u;
		peach_wr16(f + at, 1u);
		at += 2u;
		/* Group cipher */
		f[at++] = 0x00u; f[at++] = 0x0fu; f[at++] = 0xacu; f[at++] = group_cipher;
		/* Pairwise suite count = 1, CCMP */
		peach_wr16(f + at, 1u);
		at += 2u;
		f[at++] = 0x00u; f[at++] = 0x0fu; f[at++] = 0xacu; f[at++] = PEACH_RSN_CIPHER_CCMP;
		/* AKM count = 1, PSK */
		peach_wr16(f + at, 1u);
		at += 2u;
		f[at++] = 0x00u; f[at++] = 0x0fu; f[at++] = 0xacu; f[at++] = PEACH_RSN_AKM_PSK;
		/* RSN capabilities = 0 */
		peach_wr16(f + at, 0u);
		at += 2u;

		st->our_rsn_len = (uint16_t)(at - rsn_start);
		memcpy(st->our_rsn_ie, f + rsn_start, st->our_rsn_len);
	} else {
		st->our_rsn_len = 0u;
	}

	/* HT Capabilities */
	if (phy->kind >= PEACH_PHY_HT) {
		uint8_t *body;

		f[at++] = PEACH_DOT11_IE_HT_CAP;
		f[at++] = 26u;
		body = f + at;
		bzero(body, 26u);
		peach_wr16(body, PEACH_OWN_HT_CAP);
		body[2] = PEACH_OWN_AMPDU_PARAMS;
		body[3] = 0xffu; /* MCS 0..7 */
		body[4] = 0xffu; /* MCS 8..15 */
		body[15] = 0x01u; /* TX MCS set defined */
		at += 26u;
	}

	/* VHT Capabilities */
	if (phy->kind >= PEACH_PHY_VHT) {
		uint8_t *body;

		f[at++] = PEACH_DOT11_IE_VHT_CAP;
		f[at++] = 12u;
		body = f + at;
		peach_wr32(body, PEACH_OWN_VHT_CAP);
		peach_wr16(body + 4u, PEACH_OWN_VHT_MCS_MAP);
		peach_wr16(body + 6u, 0u);
		peach_wr16(body + 8u, PEACH_OWN_VHT_MCS_MAP);
		peach_wr16(body + 10u, 0u);
		at += 12u;
	}

	/* WMM Information Element */
	if (phy->qos) {
		static const uint8_t k_wmm_ie[9] = {
			PEACH_DOT11_IE_VENDOR, 7u,
			0x00u, 0x50u, 0xf2u, 0x02u, 0x00u, 0x01u, 0x00u
		};

		memcpy(f + at, k_wmm_ie, sizeof(k_wmm_ie));
		at += sizeof(k_wmm_ie);
	}

	return at;
}

/* ---- Mgmt TX pool send helper --------------------------------------------------------------------- */

static bool
peach_sta_alloc_mgmt_slot(struct peach_sta_ctx *st, uint8_t **va_out, uint32_t *iova_out)
{
	uint32_t slot;

	if (!st->mgmt_va)
		return false;
	slot = st->mgmt_next % PEACH_STA_MGMT_BUFS;
	st->mgmt_next++;
	*va_out = st->mgmt_va + (size_t)slot * PEACH_STA_MGMT_BUF_BYTES;
	*iova_out = st->mgmt_iova + slot * PEACH_STA_MGMT_BUF_BYTES;
	return true;
}

static bool
peach_sta_send_mgmt(struct peach_sta_ctx *st, uint32_t freq, uint8_t *frame_va, uint32_t frame_iova,
    uint32_t frame_len)
{
	uint32_t desc_id = ++st->mgmt_desc_seq;

	if (!frame_va || frame_len == 0u || frame_len > PEACH_STA_MGMT_BUF_BYTES)
		return false;
	if (st->io.dma_clean)
		st->io.dma_clean(st->io.ctx, frame_va, frame_len);
	return peach_wmi_mgmt_tx(&st->wmi, 0u, desc_id, freq, (uint64_t)frame_iova, frame_va, frame_len);
}

/* ---- WMI, HTT Peer, and DP RX Callbacks ----------------------------------------------------------- */

static void
peach_sta_on_peer_map(void *ctx, const struct peach_peer_map_ev *ev)
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;

	if (!st || !ev)
		return;
	if (ev->mapped && memcmp(ev->mac, st->bssid, 6u) == 0) {
		st->peer_mapped = true;
		st->peer_id = ev->peer_id;
		st->ast_hash = ev->ast_hash;
		st->hw_peer_id = ev->hw_peer_id;
		st->search_index = ev->is_v3 ? ev->hw_peer_id : ev->ast_hash;
		st->cache_set = ev->is_v3 ? ev->cache_set : 0u;
	} else if (!ev->mapped) {
		if (memcmp(ev->mac, st->bssid, 6u) == 0)
			st->peer_mapped = false;
		if (st->wmi.peer_unmap_conf_enabled &&
		    (st->unmap_conf_in - st->unmap_conf_out) < PEACH_STA_UNMAP_Q_SIZE) {
			st->unmap_conf_q[st->unmap_conf_in % PEACH_STA_UNMAP_Q_SIZE] = ev->peer_id;
			st->unmap_conf_in++;
		}
	}
}

static void
peach_sta_on_mgmt_rx(void *ctx, const struct peach_mgmt_rx_ev *ev)
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;
	const uint8_t *f;
	uint8_t subtype;
	bool to_us, bcast, from_bssid;
	const uint8_t *body;
	uint32_t body_len;

	if (!st || !ev || !ev->frame || ev->frame_len < PEACH_DOT11_HDR_BYTES)
		return;
	if ((ev->status & PEACH_WMI_RX_STATUS_BAD) != 0u)
		return;

	f = ev->frame;
	if ((f[0] & PEACH_DOT11_FC_TYPE_MASK) != PEACH_DOT11_FC_TYPE_MGMT)
		return;
	subtype = f[0] & PEACH_DOT11_FC_SUBTYPE_MASK;

	if (subtype == PEACH_DOT11_SUBTYPE_BEACON || subtype == PEACH_DOT11_SUBTYPE_PROBE_RESP) {
		peach_parse_beacon_into(st, ev);
		return;
	}

	to_us = (memcmp(f + 4u, st->own_mac, 6u) == 0);
	bcast = peach_mac_is_bcast(f + 4u);
	from_bssid = !peach_mac_is_zero(st->bssid) &&
	    (memcmp(f + 10u, st->bssid, 6u) == 0) &&
	    (memcmp(f + 16u, st->bssid, 6u) == 0);
	body = f + PEACH_DOT11_HDR_BYTES;
	body_len = ev->frame_len - PEACH_DOT11_HDR_BYTES;

	if (subtype == PEACH_DOT11_SUBTYPE_AUTH && to_us && from_bssid && body_len >= 6u) {
		st->ev_auth_alg = peach_rd16(body + 0u);
		st->ev_auth_seq = peach_rd16(body + 2u);
		st->ev_auth_status = peach_rd16(body + 4u);
		st->ev_auth_resp = true;
		return;
	}

	if ((subtype == PEACH_DOT11_SUBTYPE_ASSOC_RESP || subtype == 0x30u) &&
	    to_us && from_bssid && body_len >= 6u) {
		uint32_t pos = 6u, i;

		st->ev_assoc_cap = peach_rd16(body + 0u);
		st->ev_assoc_status = peach_rd16(body + 2u);
		st->ev_assoc_aid = peach_rd16(body + 4u) & 0x3fffu;
		st->ev_assoc_rate_count = 0u;
		st->ev_assoc_qos = false;
		st->ev_assoc_ht_op_seen = false;
		st->ev_assoc_vht_op_seen = false;

		while (pos + 2u <= body_len) {
			uint8_t id = body[pos];
			uint8_t elen = body[pos + 1u];
			const uint8_t *val = body + pos + 2u;

			if (pos + 2u + elen > body_len)
				break;
			if (id == PEACH_DOT11_IE_RATES || id == PEACH_DOT11_IE_EXT_RATES) {
				for (i = 0u; i < elen && st->ev_assoc_rate_count < sizeof(st->ev_assoc_rates); i++)
					st->ev_assoc_rates[st->ev_assoc_rate_count++] = val[i];
			} else if (id == PEACH_DOT11_IE_HT_OP && elen >= 2u) {
				st->ev_assoc_ht_op[0] = val[0];
				st->ev_assoc_ht_op[1] = val[1];
				st->ev_assoc_ht_op_seen = true;
			} else if (id == PEACH_DOT11_IE_VHT_OP && elen >= 3u) {
				st->ev_assoc_vht_op[0] = val[0];
				st->ev_assoc_vht_op[1] = val[1];
				st->ev_assoc_vht_op[2] = val[2];
				st->ev_assoc_vht_op_seen = true;
			} else if (id == PEACH_DOT11_IE_VENDOR && elen >= 4u &&
			    val[0] == 0x00u && val[1] == 0x50u && val[2] == 0xf2u && val[3] == 0x02u) {
				st->ev_assoc_qos = true;
			}
			pos += 2u + elen;
		}
		st->ev_assoc_resp = true;
		return;
	}

	if ((subtype == PEACH_DOT11_SUBTYPE_DEAUTH || subtype == PEACH_DOT11_SUBTYPE_DISASSOC) &&
	    (to_us || bcast) && from_bssid && body_len >= 2u) {
		uint16_t reason = peach_rd16(body);

		st->ev_disconnect = true;
		st->ev_disconnect_reason = reason;
		hakios_pcie_say("peach: disconnect cause=%s reason=%u bcast=%u\n",
		    (subtype == PEACH_DOT11_SUBTYPE_DEAUTH) ? "deauth" : "disassoc",
		    (unsigned)reason, bcast ? 1u : 0u);
		return;
	}

	if (subtype == PEACH_DOT11_SUBTYPE_ACTION && to_us && from_bssid && st->peer_created) {
		struct peach_ba_req ba;

		if (peach_ba_parse_action(f, ev->frame_len, &ba) &&
		    (st->ba_q_in - st->ba_q_out) < PEACH_STA_BA_Q_SIZE) {
			st->ba_q[st->ba_q_in % PEACH_STA_BA_Q_SIZE] = ba;
			st->ba_q_in++;
		}
	}
}

static void
peach_sta_on_scan_ev(void *ctx, uint32_t ev_type, uint32_t reason, uint32_t scan_id)
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;

	if (!st)
		return;
	if (scan_id != 0u && scan_id != st->scan_id) {
		st->scan_ev_mismatch++;
		if (st->scan_ev_mismatch <= 4u) {
			hakios_pcie_say("peach: scan_ev id mismatch got=0x%x exp=0x%x type=0x%x rsn=%u\n",
			    scan_id, st->scan_id, ev_type, reason);
		}
		return;
	}
	st->scan_ev_count++;
	st->scan_ev_mask |= ev_type;
	st->scan_last_reason = reason;
	if ((ev_type & PEACH_WMI_SCAN_EV_STARTED) != 0u) {
		st->ev_scan_started = true;
		st->ev_scan_id = scan_id;
	}
	if ((ev_type & (PEACH_WMI_SCAN_EV_COMPLETED |
	    PEACH_WMI_SCAN_EV_DEQUEUED |
	    PEACH_WMI_SCAN_EV_PREEMPTED |
	    PEACH_WMI_SCAN_EV_START_FAILED)) != 0u) {
		st->ev_scan_done = true;
		st->ev_scan_id = scan_id;
		st->ev_scan_reason = reason;
	}
}

static void
peach_sta_on_vdev_start_resp(void *ctx, uint32_t vdev_id, uint32_t status)
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;

	if (!st || vdev_id != 0u)
		return;
	st->ev_vdev_start_resp = true;
	st->ev_vdev_start_status = status;
}

static void
peach_sta_on_vdev_stopped(void *ctx, uint32_t vdev_id)
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;

	if (!st || vdev_id != 0u)
		return;
	st->ev_vdev_stopped = true;
}

static void
peach_sta_on_peer_assoc_conf(void *ctx, uint32_t vdev_id, const uint8_t mac[6])
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;

	if (!st || vdev_id != 0u)
		return;
	if (memcmp(mac, st->bssid, 6u) == 0)
		st->ev_peer_assoc_conf = true;
}

static void
peach_sta_on_peer_delete_resp(void *ctx, uint32_t vdev_id, const uint8_t mac[6])
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;

	if (!st || vdev_id != 0u)
		return;
	if (memcmp(mac, st->bssid, 6u) == 0)
		st->ev_peer_delete_resp = true;
}

static void
peach_sta_on_install_key_comp(void *ctx, uint32_t vdev_id, uint32_t status)
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;

	if (!st || vdev_id != 0u)
		return;
	st->ev_install_key_comp = true;
	st->ev_install_key_status = status;
}

static void
peach_sta_on_mgmt_tx_comp(void *ctx, uint32_t desc_id, uint32_t status)
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;

	if (!st)
		return;
	st->ev_mgmt_tx_comp = true;
	st->ev_mgmt_tx_desc = desc_id;
	st->ev_mgmt_tx_status = status;
}

static void
peach_sta_on_kickout(void *ctx, const uint8_t mac[6])
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;

	if (!st)
		return;
	if (st->joined && memcmp(mac, st->bssid, 6u) == 0) {
		st->ev_disconnect = true;
		st->ev_disconnect_reason = 1u;
		hakios_pcie_say("peach: disconnect cause=kickout reason=%u\n",
		    st->ev_disconnect_reason);
	}
}

static void
peach_sta_on_roam(void *ctx, uint32_t vdev_id, uint32_t reason)
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;

	if (!st || vdev_id != 0u)
		return;
	if (st->joined && (reason & PEACH_WMI_ROAM_REASON_MASK) == PEACH_WMI_ROAM_REASON_BEACON_MISS) {
		st->ev_disconnect = true;
		st->ev_disconnect_reason = 4u;
		hakios_pcie_say("peach: disconnect cause=roam_bmiss reason=%u roam_rsn=%u\n",
		    st->ev_disconnect_reason, reason & PEACH_WMI_ROAM_REASON_MASK);
	}
}

static void
peach_sta_on_vdev_stats(void *ctx, const struct peach_wmi_stats_snap *snap)
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;

	if (!st || !snap || !snap->valid)
		return;
	st->ev_stats = *snap;
	st->ev_stats_ready = true;
}

static void
peach_sta_sn4_touch(struct peach_sta_ctx *st)
{
	st->last_sn4_activity_us = peach_sta_now_us(st);
	if (!st->sn4_active) {
		st->sn4_active = true;
		hakios_pcie_sn4_set_active(true);
	}
}

static void
peach_sta_on_eth_rx(void *ctx, const uint8_t *frame, uint32_t len)
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;

	if (!st || !st->joined || !frame || len < 14u || len > HAKIOS_NET_FRAME_MAX)
		return;
	peach_sta_sn4_touch(st);
	if (g_en0_attached)
		hakios_net_input(frame, len);
}

static void
peach_sta_on_eapol_rx(void *ctx, const uint8_t *frame, uint32_t len)
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)ctx;
	struct peach_eapol_slot *slot;

	if (!st || !frame || len <= 14u || len > PEACH_STA_EAPOL_MAX_FRAME)
		return;
	peach_sta_sn4_touch(st);
	if ((st->eapol_q_in - st->eapol_q_out) >= PEACH_STA_EAPOL_Q_SIZE)
		return;
	slot = &st->eapol_q[st->eapol_q_in % PEACH_STA_EAPOL_Q_SIZE];
	slot->len = (uint16_t)len;
	memcpy(slot->bytes, frame, len);
	st->eapol_q_in++;
}

/* ---- Deferred BA & Poll Engine -------------------------------------------------------------------- */

static void
peach_sta_handle_ba_queue(struct peach_sta_ctx *st)
{
	while (st->ba_q_out != st->ba_q_in) {
		struct peach_ba_req ba = st->ba_q[st->ba_q_out % PEACH_STA_BA_Q_SIZE];

		st->ba_q_out++;
		if (!st->peer_created || ba.tid >= 16u)
			continue;

		if (ba.action == PEACH_BA_ACTION_ADDBA_REQ) {
			uint16_t win = ba.win_size;
			void *qva = NULL;
			uint32_t qiova = 0u;
			uint8_t *fva = NULL;
			uint32_t fiova = 0u;
			uint16_t status = PEACH_BA_STATUS_DECLINED;
			uint32_t flen;

			if (win == 0u || win > PEACH_BA_WINDOW_HT)
				win = PEACH_BA_WINDOW_HT;

			if (peach_reo_pool_alloc(&st->dp, PEACH_REO_QOS_BYTES, &qva, &qiova)) {
				peach_reo_queue_init(&st->dp, qva, ba.tid, win, ba.ssn);
				if (peach_wmi_peer_reorder_queue_setup(&st->wmi, 0u, st->bssid,
				    ba.tid, (uint64_t)qiova, 0u, true, win)) {
					status = PEACH_BA_STATUS_SUCCESS;
					st->addba_count++;
					hakios_pcie_say("peach: ba addba tid=%u win=%u ssn=%u q=0x%x\n",
					    (unsigned)ba.tid, (unsigned)win, (unsigned)ba.ssn, qiova);
				}
			}

			if (peach_sta_alloc_mgmt_slot(st, &fva, &fiova)) {
				flen = peach_ba_build_addba_resp(fva, PEACH_STA_MGMT_BUF_BYTES,
				    st->bssid, st->own_mac, st->bssid,
				    ++st->dot11_seq, &ba, status, win);
				if (flen > 0u)
					(void)peach_sta_send_mgmt(st, st->join_freq, fva, fiova, flen);
			}
		} else if (ba.action == PEACH_BA_ACTION_DELBA) {
			void *qva = NULL;
			uint32_t qiova = 0u;

			if (peach_reo_pool_alloc(&st->dp, PEACH_REO_QOS_BYTES, &qva, &qiova)) {
				peach_reo_queue_init(&st->dp, qva, ba.tid, 1u, 0u);
				(void)peach_wmi_peer_reorder_queue_setup(&st->wmi, 0u, st->bssid,
				    ba.tid, (uint64_t)qiova, 0u, false, 1u);
			}
		}
	}
}

static uint32_t
peach_sta_pump(struct peach_sta_ctx *st)
{
	uint32_t work = 0u;

	if (!peach_sta_poll_mhi(st))
		return 0u;
	work += peach_htc_poll(&st->ce, NULL, NULL, NULL);
	while (st->unmap_conf_out != st->unmap_conf_in) {
		uint16_t pid = st->unmap_conf_q[st->unmap_conf_out % PEACH_STA_UNMAP_Q_SIZE];

		st->unmap_conf_out++;
		(void)peach_wmi_peer_unmap_response(&st->wmi, pid);
		work++;
	}
	work += peach_dp_poll(&st->dp, &st->ce, peach_sta_on_eth_rx, peach_sta_on_eapol_rx, st);
	peach_htt_turn(&st->htt);
	if (st->ba_q_out != st->ba_q_in)
		peach_sta_handle_ba_queue(st);
	return work;
}

static bool
peach_sta_wait_eapol_tx_done(struct peach_sta_ctx *st, uint32_t timeout_ms)
{
	uint64_t deadline = peach_sta_now_us(st) + (uint64_t)timeout_ms * 1000ULL;

	while (peach_dp_tx_eapol_pending(&st->dp) > 0u) {
		if (peach_sta_stopping(st))
			return false;
		if (peach_sta_pump(st) == 0u) {
			if (peach_sta_stopping(st))
				return false;
			if (peach_sta_now_us(st) >= deadline)
				return false;
			peach_sta_sleep_ms(st, 1u);
		}
	}
	return true;
}

static bool
peach_sta_install_key_sync(struct peach_sta_ctx *st, bool pairwise, uint32_t key_idx,
    uint32_t cipher, const uint8_t *key, uint32_t key_len, uint64_t rsc)
{
	struct peach_wmi_key_cfg cfg;
	uint64_t deadline;

	bzero(&cfg, sizeof(cfg));
	cfg.vdev_id = 0u;
	memcpy(cfg.peer_mac, st->bssid, 6u);
	cfg.key_idx = key_idx;
	cfg.pairwise = pairwise;
	cfg.cipher = cipher;
	cfg.key = key;
	cfg.key_len = key_len;
	cfg.rsc = rsc;

	st->ev_install_key_comp = false;
	st->ev_install_key_status = 1u;
	if (!peach_wmi_install_key(&st->wmi, &cfg))
		return false;

	deadline = peach_sta_now_us(st) + 3000000ULL;
	while (!st->ev_install_key_comp) {
		if (peach_sta_stopping(st))
			return false;
		if (peach_sta_pump(st) == 0u) {
			if (peach_sta_stopping(st))
				return false;
			if (peach_sta_now_us(st) >= deadline)
				return false;
			peach_sta_sleep_ms(st, 1u);
		}
	}
	return st->ev_install_key_status == 0u;
}

/* Process one queued EAPOL frame (used both during 4-way join and live Group Key rekey) */
static int
peach_sta_process_one_eapol(struct peach_sta_ctx *st, bool is_rekey, bool *authorized_out)
{
	struct peach_eapol_slot *slot;
	uint8_t reply_body[PEACH_WPA_EAPOL_MAX];
	size_t reply_len = 0u;
	int rc;

	if (authorized_out)
		*authorized_out = false;
	if (st->eapol_q_out == st->eapol_q_in)
		return 0;

	slot = &st->eapol_q[st->eapol_q_out % PEACH_STA_EAPOL_Q_SIZE];
	st->eapol_q_out++;

	if (!st->wpa_active || slot->len <= 14u)
		return 0;
	/* Only accept EAPOL from our AP addressed to us or broadcast */
	if (memcmp(slot->bytes + 6u, st->bssid, 6u) != 0)
		return 0;
	if (memcmp(slot->bytes, st->own_mac, 6u) != 0 && !peach_mac_is_bcast(slot->bytes))
		return 0;

	bzero(&st->wpa_keys_scratch, sizeof(st->wpa_keys_scratch));
	rc = peach_wpa_rx_eapol(&st->wpa, slot->bytes + 14u, (size_t)(slot->len - 14u),
	    reply_body, sizeof(reply_body), &reply_len, &st->wpa_keys_scratch);

	if (rc == PEACH_WPA_ERR_IGNORED || rc == PEACH_WPA_ERR_REPLAY || rc == PEACH_WPA_ERR_STATE)
		return 0;
	if (rc != PEACH_WPA_OK) {
		if (rc == PEACH_WPA_ERR_MIC || rc == PEACH_WPA_ERR_RSN || rc == PEACH_WPA_ERR_UNWRAP)
			return EAUTH;
		return 0;
	}

	if (reply_len > 0u) {
		uint32_t total = (uint32_t)(14u + reply_len);

		if (total > sizeof(st->eapol_tx_frame))
			return EIO;
		memcpy(st->eapol_tx_frame + 0u, st->bssid, 6u);
		memcpy(st->eapol_tx_frame + 6u, st->own_mac, 6u);
		st->eapol_tx_frame[12] = 0x88u;
		st->eapol_tx_frame[13] = 0x8eu;
		memcpy(st->eapol_tx_frame + 14u, reply_body, reply_len);
		peach_sta_sn4_touch(st);
		if (!peach_dp_tx(&st->dp, st->eapol_tx_frame, total, true))
			return EIO;
		if (!is_rekey) {
			hakios_pcie_say("peach: join eapol %s tx_len=%u wbm_eapol=%u\n",
			    (st->wpa_keys_scratch.set_ptk || st->wpa_keys_scratch.set_gtk) ? "M3->M4" : "M1->M2",
			    total, st->dp.stats.wbm_eapol_rx);
		}
	}

	if (st->wpa_keys_scratch.set_ptk || st->wpa_keys_scratch.set_gtk) {
		/*
		 * CRITICAL M4 BARRIER: wait until EAPOL M4 (or Group M2) TX completes
		 * on WBM2SW0 BEFORE installing PTK/GTK so hardware does not encrypt M4
		 * with the newly installed key before the AP receives it!
		 */
		if (reply_len > 0u && !peach_sta_wait_eapol_tx_done(st, 2000u))
			return ETIMEDOUT;

		if (st->wpa_keys_scratch.set_ptk) {
			if (!peach_sta_install_key_sync(st, true, 0u, PEACH_WMI_CIPHER_CCMP,
			    st->wpa_keys_scratch.ptk, 16u, 0u)) {
				hakios_pcie_say("peach: join key PTK fail status=%u\n", st->ev_install_key_status);
				peach_wpa_wipe(&st->wpa_keys_scratch, sizeof(st->wpa_keys_scratch));
				return EIO;
			}
		}
		if (st->wpa_keys_scratch.set_gtk) {
			uint32_t wmi_cipher = (st->wpa_keys_scratch.gtk_cipher == PEACH_WPA_CIPHER_TKIP)
			    ? PEACH_WMI_CIPHER_TKIP : PEACH_WMI_CIPHER_CCMP;

			if (!peach_sta_install_key_sync(st, false, st->wpa_keys_scratch.gtk_idx,
			    wmi_cipher, st->wpa_keys_scratch.gtk, st->wpa_keys_scratch.gtk_len,
			    st->wpa_keys_scratch.gtk_rsc)) {
				hakios_pcie_say("peach: join key GTK(%u) fail status=%u\n",
				    st->wpa_keys_scratch.gtk_idx, st->ev_install_key_status);
				peach_wpa_wipe(&st->wpa_keys_scratch, sizeof(st->wpa_keys_scratch));
				return EIO;
			}
			if (is_rekey)
				st->rekey_count++;
		}
		if (!is_rekey) {
			hakios_pcie_say("peach: join keys ok ptk=%u gtk=%u(idx=%u)\n",
			    st->wpa_keys_scratch.set_ptk ? 1u : 0u,
			    st->wpa_keys_scratch.set_gtk ? 1u : 0u,
			    st->wpa_keys_scratch.gtk_idx);
		}
	}

	if (authorized_out && st->wpa_keys_scratch.authorized)
		*authorized_out = true;

	peach_wpa_wipe(&st->wpa_keys_scratch, sizeof(st->wpa_keys_scratch));
	return 0;
}

/* ---- Regulatory Domain & Channel List ------------------------------------------------------------- */

static const struct peach_reg_rule *
peach_find_reg_rule(const struct peach_reg_domain *reg, uint16_t freq)
{
	const struct peach_reg_rule *rules;
	uint32_t n, i;

	if (!reg || !reg->valid)
		return NULL;
	rules = (freq >= 5000u) ? reg->r_5g : reg->r_2g;
	n = (freq >= 5000u) ? reg->n_5g : reg->n_2g;
	for (i = 0u; i < n; i++) {
		if (freq >= rules[i].start_freq && freq <= rules[i].end_freq)
			return &rules[i];
	}
	return NULL;
}

static void
peach_build_channels(struct peach_sta_ctx *st)
{
	bool have_reg = st->wmi.reg.valid && (st->wmi.reg.n_2g > 0u || st->wmi.reg.n_5g > 0u);
	uint32_t i;

	st->wmi_chan_count = 0u;
	st->sta_chan_count = 0u;
	if (st->wmi.reg.valid && st->wmi.reg.country[0] != '\0' && st->wmi.reg.country[1] != '\0') {
		st->country[0] = st->wmi.reg.country[0];
		st->country[1] = st->wmi.reg.country[1];
		st->country[2] = '\0';
	} else {
		st->country[0] = '0';
		st->country[1] = '0';
		st->country[2] = '\0';
	}

	/* 2.4 GHz (2412..2472) */
	for (i = 0u; i < sizeof(k_peach_2g_freqs) / sizeof(k_peach_2g_freqs[0]); i++) {
		uint16_t freq = k_peach_2g_freqs[i];
		struct peach_wmi_channel ch;
		bool passive = false;

		bzero(&ch, sizeof(ch));
		if (have_reg) {
			const struct peach_reg_rule *r = peach_find_reg_rule(&st->wmi.reg, freq);

			if (!r || (r->flags & PEACH_WMI_REG_FLAG_DISABLED) != 0u)
				continue;
			passive = (r->flags & (PEACH_WMI_REG_FLAG_NO_IR | PEACH_WMI_REG_FLAG_RADAR)) != 0u;
			ch.max_power_dbm = r->max_power_dbm ? r->max_power_dbm : 20u;
			ch.reg_power_dbm = ch.max_power_dbm;
			ch.ant_gain = r->ant_gain;
		} else {
			passive = (freq >= 2467u);
			ch.max_power_dbm = 20u;
			ch.reg_power_dbm = 20u;
		}
		ch.freq = freq;
		ch.center_freq1 = freq;
		ch.mode = PEACH_WMI_MODE_11G;
		ch.passive = passive;
		ch.dfs = false;
		ch.allow_ht = true;
		ch.allow_vht = false;
		ch.allow_he = st->wmi.he_supported;

		if (st->wmi_chan_count < PEACH_STA_CHAN_MAX) {
			st->wmi_chans[st->wmi_chan_count++] = ch;
			st->sta_chans[st->sta_chan_count].frequency = freq;
			st->sta_chans[st->sta_chan_count].flags = passive ? HAKIOS_STA_CHANNEL_PASSIVE : 0u;
			st->sta_chan_count++;
		}
	}

	/* 5 GHz (5180..5825) */
	for (i = 0u; i < sizeof(k_peach_5g_freqs) / sizeof(k_peach_5g_freqs[0]); i++) {
		uint16_t freq = k_peach_5g_freqs[i];
		struct peach_wmi_channel ch;
		bool passive = false, dfs = false;

		bzero(&ch, sizeof(ch));
		if (have_reg) {
			const struct peach_reg_rule *r = peach_find_reg_rule(&st->wmi.reg, freq);

			if (!r || (r->flags & PEACH_WMI_REG_FLAG_DISABLED) != 0u)
				continue;
			dfs = (r->flags & PEACH_WMI_REG_FLAG_RADAR) != 0u;
			passive = dfs || ((r->flags & PEACH_WMI_REG_FLAG_NO_IR) != 0u);
			ch.max_power_dbm = r->max_power_dbm ? r->max_power_dbm : 20u;
			ch.reg_power_dbm = ch.max_power_dbm;
			ch.ant_gain = r->ant_gain;
		} else {
			dfs = (freq >= 5260u && freq <= 5720u);
			passive = dfs;
			ch.max_power_dbm = 20u;
			ch.reg_power_dbm = 20u;
		}
		ch.freq = freq;
		ch.center_freq1 = freq;
		ch.mode = PEACH_WMI_MODE_11A;
		ch.passive = passive;
		ch.dfs = dfs;
		ch.allow_ht = true;
		ch.allow_vht = true;
		ch.allow_he = st->wmi.he_supported;

		if (st->wmi_chan_count < PEACH_STA_CHAN_MAX) {
			st->wmi_chans[st->wmi_chan_count++] = ch;
			st->sta_chans[st->sta_chan_count].frequency = freq;
			st->sta_chans[st->sta_chan_count].flags =
			    (passive ? HAKIOS_STA_CHANNEL_PASSIVE : 0u) |
			    (dfs ? HAKIOS_STA_CHANNEL_RADAR : 0u);
			st->sta_chan_count++;
		}
	}
}

static const struct peach_wmi_channel *
peach_find_wmi_chan(const struct peach_sta_ctx *st, uint32_t freq)
{
	uint32_t i;

	for (i = 0u; i < st->wmi_chan_count; i++) {
		if (st->wmi_chans[i].freq == freq)
			return &st->wmi_chans[i];
	}
	return NULL;
}

/* ---- Scan Operation ------------------------------------------------------------------------------- */

static uint32_t peach_sta_drain_tx_queue(struct peach_sta_ctx *st);

static uint32_t
peach_sta_scan_service_tick(struct peach_sta_ctx *st)
{
	uint32_t work = 0u;

	if (st->joined)
		work += peach_sta_drain_tx_queue(st);
	work += peach_sta_pump(st);
	if (st->joined && st->wpa_active) {
		while (st->eapol_q_out != st->eapol_q_in) {
			(void)peach_sta_process_one_eapol(st, true, NULL);
			work++;
		}
	}
	return work;
}

static bool
peach_sta_scan_grace_ok(struct peach_sta_ctx *st, const uint16_t *freqs, uint32_t freq_count,
    uint64_t now)
{
	bool fresh_match = false;
	uint32_t i, j;

	if (!st->joined || st->scan_only || st->joined_us == 0ULL || now < st->joined_us ||
	    (now - st->joined_us) >= PEACH_STA_POST_JOIN_GRACE_US)
		return false;

	lck_mtx_lock(&peach_sta_lock);
	for (i = 0u; i < st->scan_count && !fresh_match; i++) {
		const struct peach_scan_entry *e = &st->scan_cache[i];

		if (now < e->seen_us || (now - e->seen_us) > PEACH_STA_GRACE_CACHE_MAX_US)
			continue;
		if (freq_count == 0u) {
			fresh_match = true;
			break;
		}
		for (j = 0u; j < freq_count; j++) {
			if (e->bss.frequency == freqs[j]) {
				fresh_match = true;
				break;
			}
		}
	}
	lck_mtx_unlock(&peach_sta_lock);
	return fresh_match;
}

static int
peach_sta_do_scan(struct peach_sta_ctx *st, const struct hakios_sta_scan *what)
{
	uint16_t freqs[PEACH_STA_CHAN_MAX];
	uint32_t freq_count = 0u, i;
	const uint8_t *ssid = NULL;
	uint8_t ssid_len = 0u;
	bool passive = true;
	uint32_t dwell_ms = 0u;
	uint32_t scan_id;
	uint64_t start_us, deadline;
	enum hakios_sta_phase prev_phase;
	int rc = 0;

	if (!st->vdev_created)
		return ENXIO;

	if (what != NULL) {
		passive = what->passive;
		if (what->dwell_ms > 0u)
			dwell_ms = what->dwell_ms;
		if (what->ssid_length > 0u && what->ssid_length <= 32u) {
			ssid = what->ssid;
			ssid_len = what->ssid_length;
		}
		if (what->frequency_count > 0u) {
			for (i = 0u; i < what->frequency_count && freq_count < PEACH_STA_CHAN_MAX; i++) {
				if (peach_find_wmi_chan(st, what->frequencies[i]) != NULL)
					freqs[freq_count++] = what->frequencies[i];
			}
		}
	}
	if (freq_count == 0u) {
		for (i = 0u; i < st->wmi_chan_count && freq_count < PEACH_STA_CHAN_MAX; i++)
			freqs[freq_count++] = (uint16_t)st->wmi_chans[i].freq;
	}
	if (freq_count == 0u)
		return EINVAL;

	start_us = peach_sta_now_us(st);

	/*
	 * Post-join scan grace: immediately after association, wifid triggers split
	 * background scans (2.4 GHz + 5 GHz). Serving fresh cached BSS results for
	 * non-directed scans during the first 5 s keeps the radio on the home channel
	 * while DHCP/ARP/IPv6 complete, without breaking sta.c/apple80211 SCAN_DONE.
	 */
	if (ssid_len == 0u && peach_sta_scan_grace_ok(st, freqs, freq_count, start_us)) {
		uint64_t now;
		uint32_t elapsed_ms, joined_ms;

		(void)peach_sta_scan_service_tick(st);
		if (!peach_sta_stopping(st))
			peach_sta_sleep_ms(st, 5u);
		(void)peach_sta_scan_service_tick(st);

		now = peach_sta_now_us(st);
		elapsed_ms = (now >= start_us) ? (uint32_t)((now - start_us) / 1000ULL) : 0u;
		joined_ms = (now >= st->joined_us) ? (uint32_t)((now - st->joined_us) / 1000ULL) : 0u;
		hakios_pcie_say("peach: scan grace rc=0 ms=%u joined_ms=%u ch=%u heard=%u\n",
		    elapsed_ms, joined_ms, freq_count, st->scan_count);
		return 0;
	}

	if (st->joined) {
		if (!passive && dwell_ms > PEACH_STA_ASSOC_ACTIVE_DWELL_MS)
			dwell_ms = PEACH_STA_ASSOC_ACTIVE_DWELL_MS;
		else if (passive && dwell_ms > PEACH_STA_ASSOC_PASSIVE_DWELL_MS)
			dwell_ms = PEACH_STA_ASSOC_PASSIVE_DWELL_MS;
	}

	prev_phase = st->joined ? HAKIOS_STA_JOINED : HAKIOS_STA_IDLE;
	if (!st->joined && !st->scan_only)
		peach_sta_update_state_snap(st, HAKIOS_STA_SCANNING, 0);

	scan_id = PEACH_WMI_SCAN_ID_PREFIX | (++st->scan_id_seq & 0x0fffu);
	st->scan_id = scan_id;
	st->ev_scan_started = false;
	st->ev_scan_done = false;
	st->ev_scan_reason = 0u;
	st->scan_ev_count = 0u;
	st->scan_ev_mask = 0u;
	st->scan_last_reason = 0u;
	st->scan_ev_mismatch = 0u;

	if (!peach_wmi_start_scan(&st->wmi, 0u, scan_id, freqs, freq_count,
	    ssid, ssid_len, passive, dwell_ms, st->joined)) {
		rc = EIO;
		goto done;
	}

	/*
	 * Adaptive bounded scan wait ([4s, 15s] idle, [5s, 15s] associated with home-channel
	 * rest windows); preempt immediately if join/leave/power is queued, and keep draining
	 * en0 TX/RX while waiting so associated traffic is never starved.
	 */
	{
		uint64_t per_ch_ms = st->joined ? (passive ? 260ULL : 200ULL) : (passive ? 140ULL : 80ULL);
		uint64_t min_ms = st->joined ? 5000ULL : 4000ULL;
		uint64_t budget_ms = (uint64_t)freq_count * per_ch_ms + 3000ULL;

		if (budget_ms < min_ms)
			budget_ms = min_ms;
		else if (budget_ms > 15000ULL)
			budget_ms = 15000ULL;
		deadline = start_us + budget_ms * 1000ULL;
	}
	while (!st->ev_scan_done) {
		if (peach_sta_stopping(st) ||
		    (st->sta_attached && hakios_sta_scan_should_abort())) {
			if (!peach_sta_quiesced() && !st->mhi_dead) {
				uint64_t stop_dl = peach_sta_now_us(st) + 50000ULL;

				(void)peach_wmi_stop_scan(&st->wmi, 0u, scan_id);
				while (!st->ev_scan_done && !peach_sta_stopping(st) &&
				    peach_sta_now_us(st) < stop_dl) {
					if (peach_sta_scan_service_tick(st) == 0u)
						peach_sta_sleep_ms(st, 1u);
				}
			}
			rc = ECANCELED;
			goto done;
		}
		if (peach_sta_scan_service_tick(st) == 0u) {
			if (peach_sta_stopping(st) ||
			    (st->sta_attached && hakios_sta_scan_should_abort())) {
				if (!peach_sta_quiesced() && !st->mhi_dead) {
					uint64_t stop_dl = peach_sta_now_us(st) + 50000ULL;

					(void)peach_wmi_stop_scan(&st->wmi, 0u, scan_id);
					while (!st->ev_scan_done && !peach_sta_stopping(st) &&
					    peach_sta_now_us(st) < stop_dl) {
						if (peach_sta_scan_service_tick(st) == 0u)
							peach_sta_sleep_ms(st, 1u);
					}
				}
				rc = ECANCELED;
				goto done;
			}
			if (peach_sta_now_us(st) >= deadline) {
				if (!peach_sta_quiesced() && !st->mhi_dead)
					(void)peach_wmi_stop_scan(&st->wmi, 0u, scan_id);
				rc = ETIMEDOUT;
				goto done;
			}
			peach_sta_sleep_ms(st, 2u);
		}
	}

	if ((st->scan_ev_mask & PEACH_WMI_SCAN_EV_START_FAILED) != 0u &&
	    (st->scan_ev_mask & PEACH_WMI_SCAN_EV_COMPLETED) == 0u)
		rc = EIO;

done:
	if (!st->joined && !st->scan_only)
		peach_sta_update_state_snap(st, prev_phase, rc);
	{
		uint64_t now = peach_sta_now_us(st);
		uint32_t elapsed_ms = (now >= start_us) ? (uint32_t)((now - start_us) / 1000ULL) : 0u;

		hakios_pcie_say("peach: scan done rc=%d ms=%u passive=%u ch=%u heard=%u evs=%u mask=0x%x reason=%u mis=%u\n",
		    rc, elapsed_ms, passive ? 1u : 0u, freq_count, st->scan_count,
		    st->scan_ev_count, st->scan_ev_mask, st->scan_last_reason, st->scan_ev_mismatch);
	}
	return rc;
}

/* ---- Teardown Association ------------------------------------------------------------------------- */

static void
peach_sta_teardown_assoc(struct peach_sta_ctx *st, bool send_deauth)
{
	uint64_t deadline;

	lck_mtx_lock(&peach_sta_lock);
	st->tx_open = false;
	st->tx_out = st->tx_in;
	lck_mtx_unlock(&peach_sta_lock);

	if (st->joined && g_en0_attached)
		hakios_net_link_state(false);

	st->joined = false;
	st->joined_us = 0ULL;
	st->wpa_active = false;
	peach_wpa_wipe(&st->wpa, sizeof(st->wpa));
	peach_dp_clear_peer(&st->dp);
	st->eapol_q_out = st->eapol_q_in;
	st->ba_q_out = st->ba_q_in;

	if (send_deauth && st->vdev_up && !peach_sta_quiesced() && !st->mhi_dead &&
	    !peach_mac_is_zero(st->bssid)) {
		uint8_t *fva = NULL;
		uint32_t fiova = 0u, flen;

		if (peach_sta_alloc_mgmt_slot(st, &fva, &fiova)) {
			flen = peach_build_deauth(fva, PEACH_STA_MGMT_BUF_BYTES,
			    st->own_mac, st->bssid, ++st->dot11_seq, 3u);
			if (flen > 0u) {
				(void)peach_sta_send_mgmt(st, 0u, fva, fiova, flen);
				peach_sta_sleep_ms(st, 10u);
				(void)peach_sta_pump(st);
			}
		}
	}

	if (st->vdev_up) {
		if (!peach_sta_quiesced() && !st->mhi_dead)
			(void)peach_wmi_vdev_down(&st->wmi, 0u);
		st->vdev_up = false;
	}

	if (st->peer_created) {
		if (!peach_sta_quiesced() && !st->mhi_dead) {
			st->ev_peer_delete_resp = false;
			(void)peach_wmi_peer_delete(&st->wmi, 0u, st->bssid);
			deadline = peach_sta_now_us(st) + 1000000ULL;
			while (!st->ev_peer_delete_resp && !peach_sta_quiesced() && !st->mhi_dead &&
			    peach_sta_now_us(st) < deadline) {
				if (peach_sta_pump(st) == 0u)
					peach_sta_sleep_ms(st, 1u);
			}
		}
		st->peer_created = false;
		st->peer_mapped = false;
		st->peer_authorized = false;
	}

	if (st->vdev_started) {
		if (!peach_sta_quiesced() && !st->mhi_dead) {
			st->ev_vdev_stopped = false;
			(void)peach_wmi_vdev_stop(&st->wmi, 0u);
			deadline = peach_sta_now_us(st) + 1000000ULL;
			while (!st->ev_vdev_stopped && !peach_sta_quiesced() && !st->mhi_dead &&
			    peach_sta_now_us(st) < deadline) {
				if (peach_sta_pump(st) == 0u)
					peach_sta_sleep_ms(st, 1u);
			}
		}
		st->vdev_started = false;
	}

	bzero(st->bssid, sizeof(st->bssid));
	st->aid = 0u;
	st->join_freq = 0u;
	st->ev_disconnect = false;
}

/* ---- Candidate Selection & Full Join Flow (Spec Section 5.2) -------------------------------------- */

static bool
peach_sta_find_bss_ex(struct peach_sta_ctx *st, const struct hakios_sta_join *what,
    const uint8_t skip_bssids[][6], uint32_t skip_count, struct peach_scan_entry *out)
{
	bool want_bssid = !peach_mac_is_zero(what->bssid);
	int best_idx = -1;
	int best_rank = -100000;
	uint32_t i, j;

	lck_mtx_lock(&peach_sta_lock);
	for (i = 0u; i < st->scan_count; i++) {
		const struct peach_scan_entry *e = &st->scan_cache[i];
		const struct peach_wmi_channel *ch;
		bool skipped = false;
		int rank;

		for (j = 0u; j < skip_count; j++) {
			if (memcmp(e->bss.bssid, skip_bssids[j], 6u) == 0) {
				skipped = true;
				break;
			}
		}
		if (skipped)
			continue;

		if (want_bssid) {
			if (memcmp(e->bss.bssid, what->bssid, 6u) != 0)
				continue;
		} else {
			if (e->bss.ssid_length != what->ssid_length ||
			    memcmp(e->bss.ssid, what->ssid, what->ssid_length) != 0)
				continue;
		}
		ch = peach_find_wmi_chan(st, e->bss.frequency);
		if (!ch)
			continue;

		/* Balanced dual-band preference: modest 5 GHz bonus only when strong; penalize off-channel bleeds */
		rank = (int)e->bss.rssi;
		if (!e->heard_on_chan)
			rank -= 25;
		if (e->bss.frequency >= 5000u && e->bss.rssi >= -72)
			rank += ch->dfs ? 5 : 15;
		if (best_idx < 0 || rank > best_rank) {
			best_idx = (int)i;
			best_rank = rank;
		}
	}
	if (best_idx >= 0)
		*out = st->scan_cache[best_idx];
	lck_mtx_unlock(&peach_sta_lock);
	return best_idx >= 0;
}

static bool
peach_sta_find_bss(struct peach_sta_ctx *st, const struct hakios_sta_join *what,
    struct peach_scan_entry *out)
{
	return peach_sta_find_bss_ex(st, what, NULL, 0u, out);
}

static void
peach_fmt_ssid(char out[33], const uint8_t *ssid, uint8_t len)
{
	uint8_t i, n = (len > 32u) ? 32u : len;

	for (i = 0u; i < n; i++)
		out[i] = (ssid[i] >= 0x20u && ssid[i] <= 0x7eu) ? (char)ssid[i] : '?';
	out[n] = '\0';
}

static int
peach_sta_do_join(struct peach_sta_ctx *st, const struct hakios_sta_join *what)
{
	uint8_t pmk[PEACH_WPA_PMK_LEN];
	uint8_t snonce[32];
	uint8_t tried_bssids[3][6];
	uint32_t tried_count = 0u;
	bool wildcard_bssid = peach_mac_is_zero(what->bssid);
	bool fallback_rescanned = false;
	bool pmk_ready = false;
	char ssid_str[33];
	const struct peach_wmi_channel *reg_ch;
	const char *fail_stage = "init";
	bool wpa2 = (what->security == HAKIOS_STA_WPA2_PSK);
	uint8_t group_cipher = PEACH_RSN_CIPHER_CCMP;
	uint32_t chains, tid, attempt;
	uint32_t auth_tx_st = 0u, assoc_tx_st = 0u;
	uint64_t deadline;
	int err = 0;

	if (!st->powered || !st->vdev_created)
		return ENXIO;
	if (what->ssid_length == 0u || what->ssid_length > 32u)
		return EINVAL;

	if (st->joined || st->peer_created || st->vdev_started)
		peach_sta_teardown_assoc(st, st->joined);

	bzero(pmk, sizeof(pmk));
	bzero(snonce, sizeof(snonce));
	bzero(tried_bssids, sizeof(tried_bssids));
	peach_fmt_ssid(ssid_str, what->ssid, what->ssid_length);

	/* Step 1: Resolve target BSS from scan cache or run targeted scan */
	if (!peach_sta_find_bss_ex(st, what, tried_bssids, tried_count, &st->active_bss)) {
		struct hakios_sta_scan scan;

		bzero(&scan, sizeof(scan));
		memcpy(scan.ssid, what->ssid, what->ssid_length);
		scan.ssid_length = what->ssid_length;
		scan.passive = false;
		(void)peach_sta_do_scan(st, &scan);

		if (!peach_sta_find_bss_ex(st, what, tried_bssids, tried_count, &st->active_bss)) {
			scan.passive = true;
			(void)peach_sta_do_scan(st, &scan);
		}
		if (!peach_sta_find_bss_ex(st, what, tried_bssids, tried_count, &st->active_bss)) {
			hakios_pcie_say("peach: join FAIL stage=find_bss ssid='%s' err=%d scan_cnt=%u\n",
			    ssid_str, ENOENT, st->scan_count);
			peach_sta_update_state_snap(st, HAKIOS_STA_IDLE, ENOENT);
			return ENOENT;
		}
	}

try_candidate:
	/* Ensure SSID is populated even if BSSID matched a hidden beacon */
	if (st->active_bss.bss.ssid_length == 0u) {
		memcpy(st->active_bss.bss.ssid, what->ssid, what->ssid_length);
		st->active_bss.bss.ssid_length = what->ssid_length;
	}
	peach_fmt_ssid(ssid_str, st->active_bss.bss.ssid, st->active_bss.bss.ssid_length);

	hakios_pcie_say("peach: join start ssid='%s' bssid=%02x:%02x:%02x:%02x:%02x:%02x freq=%u rssi=%d sec=%s rsn=%u/%u/%u/mfp%u\n",
	    ssid_str,
	    st->active_bss.bss.bssid[0], st->active_bss.bss.bssid[1], st->active_bss.bss.bssid[2],
	    st->active_bss.bss.bssid[3], st->active_bss.bss.bssid[4], st->active_bss.bss.bssid[5],
	    st->active_bss.bss.frequency, (int)st->active_bss.bss.rssi,
	    wpa2 ? "wpa2" : "open",
	    st->active_bss.rsn_akm, st->active_bss.rsn_pairwise,
	    st->active_bss.rsn_group, st->active_bss.rsn_mfp_req ? 1u : 0u);

	/* Validate security compatibility & derive PMK */
	if (wpa2) {
		if (!st->active_bss.has_rsn ||
		    st->active_bss.rsn_pairwise != PEACH_RSN_CIPHER_CCMP ||
		    st->active_bss.rsn_akm != PEACH_RSN_AKM_PSK ||
		    (st->active_bss.rsn_group != PEACH_RSN_CIPHER_CCMP &&
		     st->active_bss.rsn_group != PEACH_RSN_CIPHER_TKIP)) {
			hakios_pcie_say("peach: join FAIL stage=rsn_check err=%d has_rsn=%u\n",
			    EAUTH, st->active_bss.has_rsn ? 1u : 0u);
			peach_wpa_wipe(pmk, sizeof(pmk));
			peach_sta_update_state_snap(st, HAKIOS_STA_IDLE, EAUTH);
			return EAUTH;
		}
		group_cipher = st->active_bss.rsn_group;
		if (!pmk_ready) {
			if (what->passphrase_length > 0u) {
				if (what->passphrase_length > sizeof(what->passphrase)) {
					peach_sta_update_state_snap(st, HAKIOS_STA_IDLE, EINVAL);
					return EINVAL;
				}
				peach_wpa_pmk(what->passphrase, what->passphrase_length,
				    st->active_bss.bss.ssid, st->active_bss.bss.ssid_length, pmk);
			} else {
				memcpy(pmk, what->pmk, PEACH_WPA_PMK_LEN);
			}
			pmk_ready = true;
		}
	} else {
		if (st->active_bss.has_rsn) {
			hakios_pcie_say("peach: join FAIL stage=open_rsn_mismatch err=%d\n", EAUTH);
			peach_wpa_wipe(pmk, sizeof(pmk));
			peach_sta_update_state_snap(st, HAKIOS_STA_IDLE, EAUTH);
			return EAUTH;
		}
	}

	memcpy(st->bssid, st->active_bss.bss.bssid, 6u);
	st->join_freq = st->active_bss.bss.frequency;
	st->cur_rssi = st->active_bss.bss.rssi;
	st->cur_noise = PEACH_WMI_NOISE_FLOOR_DBM;
	chains = (st->wmi.rf_chains >= 2u || st->wmi.rf_chains == 0u) ? 2u : 1u;
	peach_choose_phy(&st->active_bss, chains, st->join_freq >= 5000u, st->join_freq, &st->active_phy);
	peach_compute_link_metrics(st);
	peach_sta_update_state_snap(st, HAKIOS_STA_JOINING, 0);

	/* Step 2: WMI_PEER_CREATE -> wait HTT_T2H_PEER_MAP */
	fail_stage = "peer_create";
	st->peer_mapped = false;
	st->ev_disconnect = false;
	if (!peach_wmi_peer_create(&st->wmi, 0u, st->bssid)) {
		err = EIO;
		goto fail;
	}
	st->peer_created = true;

	fail_stage = "peer_map";
	deadline = peach_sta_now_us(st) + 3000000ULL;
	while (!st->peer_mapped) {
		if (peach_sta_stopping(st)) {
			err = ECANCELED;
			goto fail;
		}
		if (peach_sta_pump(st) == 0u) {
			if (peach_sta_stopping(st)) {
				err = ECANCELED;
				goto fail;
			}
			if (peach_sta_now_us(st) >= deadline) {
				err = ETIMEDOUT;
				goto fail;
			}
			peach_sta_sleep_ms(st, 1u);
		}
	}
	hakios_pcie_say("peach: join peer_map peer_id=%u hw_peer_id=%u search=%#x cache_set=%u\n",
	    st->peer_id, st->hw_peer_id, st->search_index, st->cache_set);

	/* Step 3: Peer data setup (DEFAULT_ROUTING + 17x ReoPool queues + DP TCL bank) */
	fail_stage = "reo_setup";
	if (!peach_wmi_peer_set_param(&st->wmi, 0u, st->bssid,
	    PEACH_WMI_PEER_PARAM_DEFAULT_ROUTING,
	    PEACH_DP_RX_HASH_ENABLE | (PEACH_DP_REO_DEST_RING_1 << 1))) {
		err = EIO;
		goto fail;
	}

	for (tid = 0u; tid < PEACH_STA_TIDS; tid++) {
		uint32_t qbytes = (tid == PEACH_STA_NONQOS_TID)
		    ? PEACH_REO_NONQOS_BYTES : PEACH_REO_QOS_BYTES;
		void *qva = NULL;
		uint32_t qiova = 0u;

		if (!peach_reo_pool_alloc(&st->dp, qbytes, &qva, &qiova)) {
			err = ENOMEM;
			goto fail;
		}
		peach_reo_queue_init(&st->dp, qva, tid, 1u, 0u);
		if (!peach_wmi_peer_reorder_queue_setup(&st->wmi, 0u, st->bssid,
		    tid, (uint64_t)qiova, 0u, false, 1u)) {
			err = EIO;
			goto fail;
		}
	}
	peach_dp_set_peer(&st->dp, 0u, st->search_index, st->cache_set);

	/* Step 4: WMI_VDEV_START_REQUEST -> wait VDEV_START_RESP (status == 0) */
	fail_stage = "vdev_start";
	reg_ch = peach_find_wmi_chan(st, st->join_freq);
	bzero(&st->chan_scratch, sizeof(st->chan_scratch));
	if (reg_ch)
		st->chan_scratch = *reg_ch;
	st->chan_scratch.freq = st->join_freq;
	st->chan_scratch.center_freq1 = st->active_phy.center_freq
	    ? st->active_phy.center_freq : st->join_freq;
	st->chan_scratch.center_freq2 = 0u;
	st->chan_scratch.mode = st->active_phy.phymode;
	st->chan_scratch.ht40_plus = st->active_phy.bw40 && st->active_phy.ht40_above;
	st->chan_scratch.allow_ht = (st->active_phy.kind >= PEACH_PHY_HT);
	st->chan_scratch.allow_vht = (st->active_phy.kind >= PEACH_PHY_VHT);

	st->ev_vdev_start_resp = false;
	st->ev_vdev_start_status = 1u;
	if (!peach_wmi_vdev_start(&st->wmi, 0u, &st->chan_scratch,
	    st->active_bss.bss.beacon_interval, st->active_bss.dtim_period,
	    (st->active_phy.peer_flags & PEACH_WMI_PEER_FLAG_LDPC) != 0u)) {
		err = EIO;
		goto fail;
	}
	st->vdev_started = true;

	deadline = peach_sta_now_us(st) + 3000000ULL;
	while (!st->ev_vdev_start_resp) {
		if (peach_sta_stopping(st)) {
			err = ECANCELED;
			goto fail;
		}
		if (peach_sta_pump(st) == 0u) {
			if (peach_sta_stopping(st)) {
				err = ECANCELED;
				goto fail;
			}
			if (peach_sta_now_us(st) >= deadline) {
				err = ETIMEDOUT;
				goto fail;
			}
			peach_sta_sleep_ms(st, 1u);
		}
	}
	if (st->ev_vdev_start_status != 0u) {
		err = EIO;
		goto fail;
	}

	/* Step 5: Open System Authentication (Seq 1 -> Seq 2, up to 3 tries x 500 ms) */
	fail_stage = "auth";
	st->ev_auth_resp = false;
	for (attempt = 0u; attempt < 3u && !st->ev_auth_resp; attempt++) {
		uint8_t *fva = NULL;
		uint32_t fiova = 0u, flen;

		if (!peach_sta_alloc_mgmt_slot(st, &fva, &fiova)) {
			err = ENOMEM;
			goto fail;
		}
		flen = peach_build_auth_req(fva, PEACH_STA_MGMT_BUF_BYTES,
		    st->own_mac, st->bssid, ++st->dot11_seq);
		st->ev_mgmt_tx_comp = false;
		st->ev_mgmt_tx_status = 0u;
		if (flen == 0u || !peach_sta_send_mgmt(st, st->join_freq, fva, fiova, flen)) {
			err = EIO;
			goto fail;
		}

		deadline = peach_sta_now_us(st) + 500000ULL;
		while (!st->ev_auth_resp) {
			if (peach_sta_stopping(st)) {
				err = ECANCELED;
				goto fail;
			}
			if (peach_sta_pump(st) == 0u) {
				if (peach_sta_stopping(st)) {
					err = ECANCELED;
					goto fail;
				}
				if (peach_sta_now_us(st) >= deadline)
					break;
				peach_sta_sleep_ms(st, 1u);
			}
		}
		if (st->ev_mgmt_tx_comp && st->ev_mgmt_tx_status != 0u)
			auth_tx_st = st->ev_mgmt_tx_status;
	}
	if (!st->ev_auth_resp) {
		hakios_pcie_say("peach: join auth timeout mgmt_tx_comp=%u tx_st=%u\n",
		    st->ev_mgmt_tx_comp ? 1u : 0u, auth_tx_st ? auth_tx_st : st->ev_mgmt_tx_status);
		err = ETIMEDOUT;
		if (wildcard_bssid && tried_count < 3u && !peach_sta_stopping(st)) {
			memcpy(tried_bssids[tried_count++], st->bssid, 6u);
			if (tried_count < 3u) {
				bool have_next;

				peach_sta_teardown_assoc(st, false);
				have_next = peach_sta_find_bss_ex(st, what,
				    tried_bssids, tried_count, &st->active_bss);
				if (!have_next && !fallback_rescanned) {
					struct hakios_sta_scan scan;

					fallback_rescanned = true;
					bzero(&scan, sizeof(scan));
					memcpy(scan.ssid, what->ssid, what->ssid_length);
					scan.ssid_length = what->ssid_length;
					scan.passive = false;
					(void)peach_sta_do_scan(st, &scan);
					have_next = peach_sta_find_bss_ex(st, what,
					    tried_bssids, tried_count, &st->active_bss);
				}
				if (have_next) {
					hakios_pcie_say("peach: join auth timeout on %02x:%02x:%02x:%02x:%02x:%02x; trying next candidate (%u/3)\n",
					    tried_bssids[tried_count - 1u][0], tried_bssids[tried_count - 1u][1],
					    tried_bssids[tried_count - 1u][2], tried_bssids[tried_count - 1u][3],
					    tried_bssids[tried_count - 1u][4], tried_bssids[tried_count - 1u][5],
					    tried_count + 1u);
					auth_tx_st = 0u;
					assoc_tx_st = 0u;
					err = 0;
					goto try_candidate;
				}
			}
		}
		goto fail;
	}
	if (st->ev_auth_alg != 0u || st->ev_auth_seq != 2u || st->ev_auth_status != 0u) {
		hakios_pcie_say("peach: join auth reject alg=%u seq=%u status=%u tx_st=%u\n",
		    st->ev_auth_alg, st->ev_auth_seq, st->ev_auth_status, auth_tx_st);
		err = EAUTH;
		goto fail;
	}

	/* Step 6: 802.11 Association Request -> Association Response (up to 3 tries x 500 ms) */
	fail_stage = "assoc";
	st->ev_assoc_resp = false;
	for (attempt = 0u; attempt < 3u && !st->ev_assoc_resp; attempt++) {
		uint8_t *fva = NULL;
		uint32_t fiova = 0u, flen;

		if (!peach_sta_alloc_mgmt_slot(st, &fva, &fiova)) {
			err = ENOMEM;
			goto fail;
		}
		flen = peach_build_assoc_req(st, fva, PEACH_STA_MGMT_BUF_BYTES,
		    wpa2, group_cipher, ++st->dot11_seq);
		st->ev_mgmt_tx_comp = false;
		st->ev_mgmt_tx_status = 0u;
		if (flen == 0u || !peach_sta_send_mgmt(st, 0u, fva, fiova, flen)) {
			err = EIO;
			goto fail;
		}

		deadline = peach_sta_now_us(st) + 500000ULL;
		while (!st->ev_assoc_resp) {
			if (peach_sta_stopping(st)) {
				err = ECANCELED;
				goto fail;
			}
			if (peach_sta_pump(st) == 0u) {
				if (peach_sta_stopping(st)) {
					err = ECANCELED;
					goto fail;
				}
				if (peach_sta_now_us(st) >= deadline)
					break;
				peach_sta_sleep_ms(st, 1u);
			}
		}
		if (st->ev_mgmt_tx_comp && st->ev_mgmt_tx_status != 0u)
			assoc_tx_st = st->ev_mgmt_tx_status;
	}
	if (!st->ev_assoc_resp) {
		hakios_pcie_say("peach: join assoc timeout mgmt_tx_comp=%u tx_st=%u\n",
		    st->ev_mgmt_tx_comp ? 1u : 0u, assoc_tx_st ? assoc_tx_st : st->ev_mgmt_tx_status);
		err = ETIMEDOUT;
		goto fail;
	}
	if (st->ev_assoc_status != 0u) {
		hakios_pcie_say("peach: join assoc reject status=%u tx_st=%u\n",
		    st->ev_assoc_status, assoc_tx_st);
		err = EAUTH;
		goto fail;
	}
	st->aid = st->ev_assoc_aid;
	hakios_pcie_say("peach: join auth+assoc ok aid=%u phy=%u tx_st=%u/%u\n",
	    st->aid, st->active_phy.phymode, auth_tx_st, assoc_tx_st);

	/* Step 7: WMI_PEER_ASSOC -> wait PEER_ASSOC_CONF */
	fail_stage = "peer_assoc";
	{
		struct peach_wmi_peer_assoc *pa = &st->assoc_scratch;
		uint8_t offer[16];
		uint32_t offer_n, i;

		bzero(pa, sizeof(*pa));
		pa->vdev_id = 0u;
		memcpy(pa->bssid, st->bssid, 6u);
		pa->aid = st->aid;
		pa->cap_info = st->ev_assoc_cap;
		pa->listen_interval = PEACH_STA_LISTEN_INTERVAL;
		/* Do not set AUTH before 4-way: Peach v2 FW wal_local_frames drops EAPOL M4 if peer is already AUTH. */
		pa->peer_flags = st->active_phy.peer_flags;
		if (wpa2)
			pa->peer_flags |= PEACH_WMI_PEER_FLAG_NEED_PTK_4WAY;
		else
			pa->peer_flags |= PEACH_WMI_PEER_FLAG_AUTH;
		if (st->ev_assoc_qos)
			pa->peer_flags |= PEACH_WMI_PEER_FLAG_QOS;
		pa->phymode = st->active_phy.phymode;
		pa->rate_caps = st->active_phy.rate_caps;
		pa->nss = st->active_phy.nss ? st->active_phy.nss : 1u;
		pa->ht_caps = st->active_phy.ht_caps;
		pa->max_mpdu = st->active_phy.max_mpdu;
		pa->mpdu_density = st->active_phy.mpdu_density;
		pa->vht_caps = st->active_phy.vht_caps;
		pa->rx_mcs_set = st->active_phy.vht_rx_mcs;
		pa->tx_mcs_set = st->active_phy.vht_tx_mcs;
		pa->rx_max_rate = st->active_phy.vht_rx_max_rate;
		pa->tx_max_rate = st->active_phy.vht_tx_max_rate;
		pa->new_assoc = true;

		if (st->ev_assoc_rate_count > 0u) {
			for (i = 0u; i < st->ev_assoc_rate_count && pa->legacy_rate_count < 16u; i++) {
				if (peach_rate_usable(st->ev_assoc_rates[i], st->join_freq >= 5000u))
					pa->legacy_rates[pa->legacy_rate_count++] =
					    peach_rate_for_fw(st->ev_assoc_rates[i]);
			}
		}
		if (pa->legacy_rate_count == 0u) {
			offer_n = peach_offer_rates(&st->active_bss, st->join_freq >= 5000u,
			    offer, sizeof(offer));
			for (i = 0u; i < offer_n && pa->legacy_rate_count < 16u; i++)
				pa->legacy_rates[pa->legacy_rate_count++] = peach_rate_for_fw(offer[i]);
		}
		for (i = 0u; i < st->active_phy.ht_rate_count && pa->ht_rate_count < 16u; i++)
			pa->ht_rates[pa->ht_rate_count++] = st->active_phy.ht_rates[i];

		st->ev_peer_assoc_conf = false;
		if (!peach_wmi_peer_assoc(&st->wmi, pa)) {
			err = EIO;
			goto fail;
		}
	}

	deadline = peach_sta_now_us(st) + 3000000ULL;
	while (!st->ev_peer_assoc_conf) {
		if (peach_sta_stopping(st)) {
			err = ECANCELED;
			goto fail;
		}
		if (peach_sta_pump(st) == 0u) {
			if (peach_sta_stopping(st)) {
				err = ECANCELED;
				goto fail;
			}
			if (peach_sta_now_us(st) >= deadline) {
				err = ETIMEDOUT;
				goto fail;
			}
			peach_sta_sleep_ms(st, 1u);
		}
	}

	/* Step 8: WMI_VDEV_UP(0, aid, bssid) + STA powersave params/OFF (post-VDEV_UP per PianoWifi) */
	fail_stage = "vdev_up";
	if (!peach_wmi_vdev_up(&st->wmi, 0u, st->aid, st->bssid)) {
		err = EIO;
		goto fail;
	}
	st->vdev_up = true;

	fail_stage = "sta_ps";
	if (!peach_wmi_sta_ps_param(&st->wmi, 0u, PEACH_WMI_STA_PS_PARAM_RX_WAKE_POLICY, PEACH_WMI_STA_PS_RX_WAKE_WAKE) ||
	    !peach_wmi_sta_ps_param(&st->wmi, 0u, PEACH_WMI_STA_PS_PARAM_TX_WAKE_THRESH, PEACH_WMI_STA_PS_TX_WAKE_ALWAYS) ||
	    !peach_wmi_sta_ps_param(&st->wmi, 0u, PEACH_WMI_STA_PS_PARAM_PSPOLL_COUNT, PEACH_WMI_STA_PS_PSPOLL_NO_MAX) ||
	    !peach_wmi_sta_ps_mode(&st->wmi, 0u, PEACH_WMI_STA_PS_OFF)) {
		err = EIO;
		goto fail;
	}

	/* Step 9: Open authorize vs WPA2-PSK 4-way handshake */
	if (wpa2) {
		uint32_t wpa_group = (group_cipher == PEACH_RSN_CIPHER_TKIP)
		    ? PEACH_WPA_CIPHER_TKIP : PEACH_WPA_CIPHER_CCMP;
		bool authorized = false;

		fail_stage = "eapol_4way";
		read_random(snonce, (u_int)sizeof(snonce));
		peach_wpa_begin(&st->wpa, pmk, st->own_mac, st->bssid,
		    st->our_rsn_ie, st->our_rsn_len,
		    st->active_bss.rsn_ie, st->active_bss.rsn_len,
		    wpa_group, snonce);
		peach_wpa_wipe(pmk, sizeof(pmk));
		peach_wpa_wipe(snonce, sizeof(snonce));
		st->wpa_active = true;

		deadline = peach_sta_now_us(st) + 5000000ULL;
		while (!authorized) {
			if (peach_sta_stopping(st)) {
				err = ECANCELED;
				goto fail;
			}
			if (st->ev_disconnect) {
				err = EAUTH;
				goto fail;
			}
			(void)peach_sta_pump(st);
			if (peach_sta_stopping(st)) {
				err = ECANCELED;
				goto fail;
			}
			while (st->eapol_q_out != st->eapol_q_in && !authorized) {
				err = peach_sta_process_one_eapol(st, false, &authorized);
				if (err != 0)
					goto fail;
			}
			if (authorized)
				break;
			if (peach_sta_now_us(st) >= deadline) {
				err = ETIMEDOUT;
				goto fail;
			}
			peach_sta_sleep_ms(st, 1u);
		}
	} else {
		peach_wpa_wipe(pmk, sizeof(pmk));
	}

	/* Step 10: WMI_PEER_SET_PARAM(AUTHORIZE = 1) -> pump ~5 ms -> link UP -> JOINED */
	fail_stage = "authorize";
	if (!peach_wmi_peer_set_param(&st->wmi, 0u, st->bssid, PEACH_WMI_PEER_PARAM_AUTHORIZE, 1u)) {
		err = EIO;
		goto fail;
	}
	st->peer_authorized = true;
	{
		uint64_t auth_wait_end = peach_sta_now_us(st) + 5000ULL;

		while (peach_sta_now_us(st) < auth_wait_end) {
			if (peach_sta_stopping(st)) {
				err = ECANCELED;
				goto fail;
			}
			if (peach_sta_pump(st) == 0u)
				peach_sta_sleep_ms(st, 1u);
		}
	}
	st->joined = true;
	st->last_alive_us = peach_sta_now_us(st);
	st->joined_us = st->last_alive_us;

	/* Opt-in WMI STA powersave (wifi_ps=1, default 0): enable BMPS only AFTER WPA2 4-way & peer authorization. */
	if (st->wifi_ps != 0u) {
		if (!peach_wmi_sta_ps_param(&st->wmi, 0u, PEACH_WMI_STA_PS_PARAM_RX_WAKE_POLICY, PEACH_WMI_STA_PS_RX_WAKE_WAKE) ||
		    !peach_wmi_sta_ps_param(&st->wmi, 0u, PEACH_WMI_STA_PS_PARAM_TX_WAKE_THRESH, PEACH_WMI_STA_PS_TX_WAKE_ALWAYS) ||
		    !peach_wmi_sta_ps_param(&st->wmi, 0u, PEACH_WMI_STA_PS_PARAM_PSPOLL_COUNT, PEACH_WMI_STA_PS_PSPOLL_NO_MAX) ||
		    !peach_wmi_sta_ps_param(&st->wmi, 0u, PEACH_WMI_STA_PS_PARAM_INACTIVITY_TIME, PEACH_STA_PS_INACTIVITY_MS) ||
		    !peach_wmi_sta_ps_mode(&st->wmi, 0u, PEACH_WMI_STA_PS_ON)) {
			hakios_pcie_say("peach: warning: wifi_ps=1 WMI STA PS enable failed (staying CAM)\n");
		} else {
			hakios_pcie_say("peach: wifi_ps=1 WMI STA powersave enabled (inactivity=%ums)\n",
			    PEACH_STA_PS_INACTIVITY_MS);
		}
	}

	lck_mtx_lock(&peach_sta_lock);
	st->tx_open = true;
	lck_mtx_unlock(&peach_sta_lock);

	peach_sta_update_state_snap(st, HAKIOS_STA_JOINED, 0);
	if (g_en0_attached)
		hakios_net_link_state(true);
	hakios_pcie_say("peach: join OK ssid='%s' freq=%u aid=%u dp(rx=%u eapol=%u wbm_eapol=%u wbm_drop=%u tx=%u ack=%u fwrel=%u nack=%u oth=%u)\n",
	    ssid_str, st->join_freq, st->aid,
	    st->dp.stats.rx_frames, st->dp.stats.rx_eapol,
	    st->dp.stats.wbm_eapol_rx, st->dp.stats.wbm_err_drop,
	    st->dp.stats.tx_frames, st->dp.stats.tx_acked,
	    st->dp.stats.tx_fw_released, st->dp.stats.tx_not_acked,
	    st->dp.stats.tx_other_release);
	return 0;

fail:
	hakios_pcie_say("peach: join FAIL stage=%s err=%d disconn=%u/%u dp(rx=%u eapol=%u wbm_eapol=%u wbm_drop=%u tx=%u ack=%u)\n",
	    fail_stage, err, st->ev_disconnect ? 1u : 0u, st->ev_disconnect_reason,
	    st->dp.stats.rx_frames, st->dp.stats.rx_eapol,
	    st->dp.stats.wbm_eapol_rx, st->dp.stats.wbm_err_drop,
	    st->dp.stats.tx_frames, st->dp.stats.tx_acked);
	peach_wpa_wipe(pmk, sizeof(pmk));
	peach_wpa_wipe(snonce, sizeof(snonce));
	peach_sta_teardown_assoc(st, st->vdev_up);
	peach_sta_update_state_snap(st, HAKIOS_STA_IDLE, err);
	return err;
}

/* ---- Quality Poll --------------------------------------------------------------------------------- */

static bool
peach_sta_do_quality(struct peach_sta_ctx *st)
{
	uint64_t deadline;
	int16_t new_rssi, new_noise;
	uint32_t new_kbps;
	bool changed = false;

	if (!st->joined)
		return false;

	st->ev_stats_ready = false;
	if (!peach_wmi_request_stats(&st->wmi, PEACH_WMI_STATS_PDEV | PEACH_WMI_STATS_VDEV, 0u))
		return false;

	deadline = peach_sta_now_us(st) + 500000ULL;
	while (!st->ev_stats_ready) {
		if (peach_sta_stopping(st) || !st->joined)
			return false;
		if (peach_sta_pump(st) == 0u) {
			if (peach_sta_stopping(st) || !st->joined)
				return false;
			if (peach_sta_now_us(st) >= deadline)
				return false;
			peach_sta_sleep_ms(st, 1u);
		}
	}

	new_noise = (int16_t)(st->ev_stats.noise_floor ? st->ev_stats.noise_floor : PEACH_WMI_NOISE_FLOOR_DBM);
	if (st->ev_stats.rssi_dbm != 0)
		new_rssi = (int16_t)st->ev_stats.rssi_dbm;
	else if (st->ev_stats.beacon_snr != 0)
		new_rssi = (st->wmi.db2dbm && st->ev_stats.beacon_snr < 0)
		    ? (int16_t)st->ev_stats.beacon_snr
		    : (int16_t)(new_noise + st->ev_stats.beacon_snr);
	else if (st->ev_stats.data_snr != 0)
		new_rssi = (st->wmi.db2dbm && st->ev_stats.data_snr < 0)
		    ? (int16_t)st->ev_stats.data_snr
		    : (int16_t)(new_noise + st->ev_stats.data_snr);
	else
		new_rssi = st->cur_rssi;

	new_kbps = st->ev_stats.last_tx_rate ? st->ev_stats.last_tx_rate : st->cur_tx_kbps;

	if (new_rssi != st->cur_rssi || new_noise != st->cur_noise || new_kbps != st->cur_tx_kbps) {
		st->cur_rssi = new_rssi;
		st->cur_noise = new_noise;
		st->cur_tx_kbps = new_kbps;
		peach_sta_update_state_snap(st, HAKIOS_STA_JOINED, 0);
		changed = true;
	}
	return changed;
}

/* ---- Power Toggle --------------------------------------------------------------------------------- */

static int
peach_sta_do_power(struct peach_sta_ctx *st, bool on)
{
	if (!on) {
		if (st->joined || st->peer_created || st->vdev_started)
			peach_sta_teardown_assoc(st, st->joined);
		st->powered = false;
		peach_sta_update_state_snap(st, HAKIOS_STA_OFF, 0);
		return 0;
	}
	st->powered = true;
	peach_sta_update_state_snap(st, st->joined ? HAKIOS_STA_JOINED : HAKIOS_STA_IDLE, 0);
	return 0;
}

/* ---- Single-Owner peach-wifi Kernel Thread -------------------------------------------------------- */

/*
 * 4-tier adaptive sleep schedule for peach_wifi_thread (instant thread_wakeup on TX packets & WMI cmds):
 *   - 2 ms during active TX/RX burst (< 30 ms since TX/RX)
 *   - 4 ms while joined + SN4 active quiet (30..200 ms since TX/RX)
 *   - 10 ms during short idle (0.2..2 s)
 *   - wifi_idle_ms (default 25 ms, relaxed to at least 50 ms while display is off, clamped 10..100 ms)
 *     during sustained idle (>= 2 s)
 */
static uint32_t
peach_sta_sleep_interval_ms(bool joined, bool sn4_active, uint64_t idle_us, uint32_t deep_idle_ms,
    bool screen_off)
{
	if (joined && sn4_active) {
		return idle_us >= PEACH_STA_ACTIVE_QUIET_US ?
		    PEACH_STA_ACTIVE_QUIET_SLEEP_MS : PEACH_STA_ACTIVE_SLEEP_MS;
	}
	if (idle_us >= PEACH_STA_DEEP_IDLE_US) {
		uint32_t target = deep_idle_ms;

		if (screen_off && target < PEACH_STA_SCREEN_OFF_SLEEP_MS)
			target = PEACH_STA_SCREEN_OFF_SLEEP_MS;
		if (target < PEACH_STA_MID_IDLE_SLEEP_MS)
			return PEACH_STA_MID_IDLE_SLEEP_MS;
		if (target > PEACH_STA_DEEP_IDLE_MAX_MS)
			return PEACH_STA_DEEP_IDLE_MAX_MS;
		return target;
	}
	return PEACH_STA_MID_IDLE_SLEEP_MS;
}

static uint32_t
peach_sta_drain_tx_queue(struct peach_sta_ctx *st)
{
	uint32_t budget = 32u;
	uint32_t sent = 0u;
	bool took_wake = false;

	while (budget-- > 0u) {
		uint16_t len = 0u;
		uint8_t *bytes = NULL;

		lck_mtx_lock(&peach_sta_lock);
		if (!st->tx_open || st->tx_out == st->tx_in) {
			lck_mtx_unlock(&peach_sta_lock);
			break;
		}
		len = st->tx_q[st->tx_out % PEACH_STA_TX_QUEUE].len;
		bytes = st->tx_q[st->tx_out % PEACH_STA_TX_QUEUE].bytes;
		lck_mtx_unlock(&peach_sta_lock);

		/* Raise PCIe0 SN4 to active bandwidth before pushing TX packets to DP TCL1. */
		peach_sta_sn4_touch(st);

		if (st->joined && !took_wake && pcie0_aspm_mode() > 0u) {
			if (!peach_mhi_wake_sync())
				break;
			took_wake = true;
		}

		/* Slot stays ours until tx_out advances (only peach-wifi mutates tx_out).
		 * If the TX ring/buffer pool is momentarily full while joined, stop draining
		 * so the packet is retried on the next tick rather than silently dropped. */
		if (st->joined && !peach_dp_tx(&st->dp, bytes, len, false))
			break;

		lck_mtx_lock(&peach_sta_lock);
		if (st->tx_out != st->tx_in)
			st->tx_out++;
		lck_mtx_unlock(&peach_sta_lock);
		sent++;
	}
	if (took_wake)
		peach_mhi_wake_put();
	return sent;
}

static void
peach_wifi_thread(void *param, wait_result_t wr __unused)
{
	struct peach_sta_ctx *st = (struct peach_sta_ctx *)param;

	for (;;) {
		enum peach_cmd_kind cmd = PEACH_CMD_NONE;
		bool power_on = false;
		uint32_t work = 0u;

		if (peach_sta_stopping(st) || !peach_sta_poll_mhi(st)) {
			if (st->joined && st->mhi_dead && !peach_sta_quiesced()) {
				peach_sta_teardown_assoc(st, false);
				peach_sta_update_state_snap(st, HAKIOS_STA_IDLE, ENETDOWN);
				hakios_sta_lost(ENETDOWN);
			}
			break;
		}

		/* 0b. When opt-in pcie_aspm > 0 is active, release permanent boot-time force_wake pin
		 *     so idle hysteresis can drop SOC_WAKE/DEV_WAKE and allow PCIe L1/M2. */
		if (st->force_wake_held && !st->force_wake_unpinned && pcie0_aspm_mode() > 0u) {
			peach_mhi_force_wake_unpin();
			st->force_wake_unpinned = true;
		}

		/* 1. Execute pending synchronous sta_ops command */
		lck_mtx_lock(&peach_sta_lock);
		if (st->cmd_pending) {
			cmd = st->cmd_kind;
			power_on = st->cmd_power_on;
			st->cmd_pending = false;
		}
		lck_mtx_unlock(&peach_sta_lock);

		if (cmd != PEACH_CMD_NONE) {
			int rc = 0;
			bool qchanged = false;
			bool cmd_wake = (pcie0_aspm_mode() > 0u) ? peach_mhi_wake_sync() : false;

			switch (cmd) {
			case PEACH_CMD_POWER:
				rc = peach_sta_do_power(st, power_on);
				break;
			case PEACH_CMD_SCAN:
				peach_sta_sn4_touch(st);
				rc = peach_sta_do_scan(st, &st->cmd_scan);
				peach_sta_sn4_touch(st);
				break;
			case PEACH_CMD_JOIN:
				peach_sta_sn4_touch(st);
				rc = peach_sta_do_join(st, &st->cmd_join);
				bzero(&st->cmd_join, sizeof(st->cmd_join));
				peach_sta_sn4_touch(st);
				break;
			case PEACH_CMD_LEAVE:
				peach_sta_teardown_assoc(st, st->joined);
				peach_sta_update_state_snap(st,
				    st->powered ? HAKIOS_STA_IDLE : HAKIOS_STA_OFF, 0);
				rc = 0;
				break;
			case PEACH_CMD_QUALITY:
				qchanged = peach_sta_do_quality(st);
				rc = 0;
				break;
			default:
				break;
			}
			if (cmd_wake)
				peach_mhi_wake_put();

			lck_mtx_lock(&peach_sta_lock);
			st->cmd_result = rc;
			st->cmd_quality_changed = qchanged;
			st->cmd_done = true;
			thread_wakeup((event_t)&st->cmd_done_token);
			lck_mtx_unlock(&peach_sta_lock);
			work++;
		}

		if (peach_sta_stopping(st) || !peach_sta_poll_mhi(st)) {
			if (st->joined && st->mhi_dead && !peach_sta_quiesced()) {
				peach_sta_teardown_assoc(st, false);
				peach_sta_update_state_snap(st, HAKIOS_STA_IDLE, ENETDOWN);
				hakios_sta_lost(ENETDOWN);
			}
			break;
		}

		/* 2. Drain en0 TX queue into DP TCL1 */
		if (st->joined)
			work += peach_sta_drain_tx_queue(st);

		/* 3. Poll HTC/WMI/HTT + DP TX completions / RX frames / BA */
		work += peach_sta_pump(st);
		if (peach_sta_stopping(st)) {
			if (st->joined && st->mhi_dead && !peach_sta_quiesced()) {
				peach_sta_teardown_assoc(st, false);
				peach_sta_update_state_snap(st, HAKIOS_STA_IDLE, ENETDOWN);
				hakios_sta_lost(ENETDOWN);
			}
			break;
		}

		/* 4. Handle live Group Key Rekey EAPOL frames while joined */
		if (st->joined && st->wpa_active) {
			while (st->eapol_q_out != st->eapol_q_in)
				(void)peach_sta_process_one_eapol(st, true, NULL);
		}

		/* 5. Monitor unexpected disconnect / kickout / beacon miss / MHI liveness */
		if (st->joined) {
			bool lost = st->ev_disconnect;
			uint64_t now = peach_sta_now_us(st);

			if (!lost && (now - st->last_alive_us) >= 500000ULL) {
				st->last_alive_us = now;
				if (!peach_mhi_check_alive())
					lost = true;
			}
			if (lost) {
				peach_sta_teardown_assoc(st, false);
				peach_sta_update_state_snap(st, HAKIOS_STA_IDLE, ENETDOWN);
				hakios_sta_lost(ENETDOWN);
			}
		}

		if (peach_sta_stopping(st))
			break;

		/* 5b. Scale PCIe0 SN4 down to 50 MB/s idle floor after >= 500 ms with zero TX/RX activity */
		if (st->sn4_active) {
			uint64_t now = peach_sta_now_us(st);

			if (now >= st->last_sn4_activity_us &&
			    (now - st->last_sn4_activity_us) >= PEACH_STA_SN4_IDLE_US) {
				st->sn4_active = false;
				hakios_pcie_sn4_set_active(false);
			}
		}

		/* 5c. Release MHI SOC_WAKE/DEV_WAKE and allow PCIe0 L1 after 300 ms idle when pcie_aspm > 0 */
		if (work == 0u && pcie0_aspm_mode() > 0u)
			(void)peach_mhi_wake_release_idle(300000ULL);

		/* 6. Wait for TX / command wakeup (3-tier adaptive backoff: 2 ms -> 10 ms -> wifi_idle_ms) */
		if (work == 0u) {
			uint64_t now = peach_sta_now_us(st);
			uint64_t idle_us = (now >= st->last_sn4_activity_us) ? (now - st->last_sn4_activity_us) : 0ULL;
			uint32_t sleep_ms = peach_sta_sleep_interval_ms(st->joined, st->sn4_active, idle_us,
			    st->wifi_idle_ms ? st->wifi_idle_ms : PEACH_STA_DEEP_IDLE_SLEEP_MS,
			    hakios_backlight_is_off());
			uint64_t deadline;

			clock_interval_to_deadline(sleep_ms, NSEC_PER_MSEC, &deadline);
			lck_mtx_lock(&peach_sta_lock);
			if (!st->stop_req && !st->mhi_dead && !st->cmd_pending &&
			    (!st->tx_open || st->tx_in == st->tx_out) &&
			    !peach_sta_quiesced()) {
				lck_mtx_sleep_deadline(&peach_sta_lock, LCK_SLEEP_DEFAULT,
				    (event_t)&st->wake_token, THREAD_UNINT, deadline);
			}
			lck_mtx_unlock(&peach_sta_lock);
		}
	}

	/* Clean teardown on thread exit (still solely on peach-wifi thread!) */
	if (!peach_sta_quiesced() && !st->mhi_dead) {
		bool td_wake = (pcie0_aspm_mode() > 0u) ? peach_mhi_wake_sync() : false;

		if (st->joined || st->peer_created || st->vdev_started)
			peach_sta_teardown_assoc(st, st->joined);
		if (st->vdev_created) {
			(void)peach_wmi_vdev_delete(&st->wmi, 0u);
			st->vdev_created = false;
		}
		if (st->dp.programmed)
			peach_dp_stop(&st->dp);
		if (st->ce.ce_ready)
			peach_ce_stop(&st->ce);
		if (td_wake)
			peach_mhi_wake_put();
	}
	peach_wpa_wipe(&st->wpa, sizeof(st->wpa));

	lck_mtx_lock(&peach_sta_lock);
	st->running = false;
	st->tx_open = false;
	if (st->cmd_pending) {
		st->cmd_pending = false;
		st->cmd_result = ECANCELED;
		st->cmd_done = true;
	}
	thread_wakeup((event_t)&st->cmd_done_token);
	st->thread_exited = true;
	thread_wakeup((event_t)&st->exit_token);
	lck_mtx_unlock(&peach_sta_lock);

	thread_terminate(current_thread());
}

/* ---- sta.h Ops & Mailbox -------------------------------------------------------------------------- */

static int
peach_sta_submit_cmd(enum peach_cmd_kind kind, bool power_on,
    const struct hakios_sta_scan *scan, const struct hakios_sta_join *join, bool *qchanged_out)
{
	struct peach_sta_ctx *st;
	int rc;
	bool qchanged = false;

	lck_mtx_lock(&peach_sta_lock);
	st = g_st;
	if (!st || !st->running || __atomic_load_n(&st->stop_req, __ATOMIC_ACQUIRE) || peach_sta_quiesced()) {
		lck_mtx_unlock(&peach_sta_lock);
		return (kind == PEACH_CMD_LEAVE || (kind == PEACH_CMD_POWER && !power_on)) ? 0 : ENXIO;
	}
	/* Pin st under peach_sta_lock so peach_wifi_stop() waits before freeing st. */
	st->active_callers++;

	while (g_st == st && st->running &&
	    !__atomic_load_n(&st->stop_req, __ATOMIC_ACQUIRE) &&
	    !peach_sta_quiesced() && st->cmd_busy) {
		lck_mtx_sleep(&peach_sta_lock, LCK_SLEEP_DEFAULT,
		    (event_t)&st->cmd_done_token, THREAD_UNINT);
	}
	if (g_st != st || !st->running ||
	    __atomic_load_n(&st->stop_req, __ATOMIC_ACQUIRE) || peach_sta_quiesced()) {
		st->active_callers--;
		if (st->active_callers == 0u)
			thread_wakeup((event_t)&st->caller_done_token);
		lck_mtx_unlock(&peach_sta_lock);
		return (kind == PEACH_CMD_LEAVE || (kind == PEACH_CMD_POWER && !power_on)) ? 0 : ENXIO;
	}

	st->cmd_busy = true;
	st->cmd_done = false;
	st->cmd_kind = kind;
	st->cmd_power_on = power_on;
	if (scan)
		st->cmd_scan = *scan;
	else
		bzero(&st->cmd_scan, sizeof(st->cmd_scan));
	if (join)
		st->cmd_join = *join;
	else
		bzero(&st->cmd_join, sizeof(st->cmd_join));
	st->cmd_pending = true;
	thread_wakeup((event_t)&st->wake_token);

	while (!st->cmd_done && st->running) {
		lck_mtx_sleep(&peach_sta_lock, LCK_SLEEP_DEFAULT,
		    (event_t)&st->cmd_done_token, THREAD_UNINT);
	}
	if (__atomic_load_n(&st->stop_req, __ATOMIC_ACQUIRE) || !st->running || peach_sta_quiesced()) {
		rc = st->cmd_done ? st->cmd_result : ECANCELED;
		qchanged = false;
	} else {
		rc = st->cmd_done ? st->cmd_result : ECANCELED;
		qchanged = st->cmd_done ? st->cmd_quality_changed : false;
	}
	bzero(&st->cmd_join, sizeof(st->cmd_join));
	st->cmd_done = false;
	st->cmd_busy = false;
	thread_wakeup((event_t)&st->cmd_done_token);
	st->active_callers--;
	if (st->active_callers == 0u)
		thread_wakeup((event_t)&st->caller_done_token);
	lck_mtx_unlock(&peach_sta_lock);

	if (qchanged_out)
		*qchanged_out = qchanged;
	return rc;
}

static int
peach_sta_op_power(bool on)
{
	return peach_sta_submit_cmd(PEACH_CMD_POWER, on, NULL, NULL, NULL);
}

static int
peach_sta_op_scan(const struct hakios_sta_scan *what)
{
	return peach_sta_submit_cmd(PEACH_CMD_SCAN, false, what, NULL, NULL);
}

static int
peach_sta_op_join(const struct hakios_sta_join *what)
{
	if (!what)
		return EINVAL;
	return peach_sta_submit_cmd(PEACH_CMD_JOIN, false, NULL, what, NULL);
}

static int
peach_sta_op_leave(void)
{
	return peach_sta_submit_cmd(PEACH_CMD_LEAVE, false, NULL, NULL, NULL);
}

static bool
peach_sta_op_quality(void)
{
	bool changed = false;

	(void)peach_sta_submit_cmd(PEACH_CMD_QUALITY, false, NULL, NULL, &changed);
	return changed;
}

static void
peach_sta_op_state(struct hakios_sta_state *state)
{
	if (!state)
		return;
	lck_mtx_lock(&peach_sta_lock);
	if (g_st != NULL) {
		*state = g_st->state_snap;
	} else {
		bzero(state, sizeof(*state));
		state->phase = HAKIOS_STA_OFF;
		state->country[0] = '0';
		state->country[1] = '0';
	}
	lck_mtx_unlock(&peach_sta_lock);
}

static unsigned
peach_sta_op_channels(struct hakios_sta_channel *channels, unsigned most)
{
	unsigned count = 0u;

	if (!channels || most == 0u)
		return 0u;
	lck_mtx_lock(&peach_sta_lock);
	if (g_st != NULL) {
		count = g_st->sta_chan_count;
		if (count > most)
			count = most;
		memcpy(channels, g_st->sta_chans, count * sizeof(*channels));
	}
	lck_mtx_unlock(&peach_sta_lock);
	return count;
}

static void
peach_sta_op_heard(void (*each)(const struct hakios_sta_bss *bss, void *context), void *context)
{
	struct hakios_sta_bss *snap;
	uint32_t count = 0u, i;
	uint64_t now;

	if (!each)
		return;
	snap = kalloc_data(PEACH_STA_SCAN_MAX * sizeof(*snap), Z_WAITOK);
	if (!snap)
		return;

	lck_mtx_lock(&peach_sta_lock);
	if (g_st != NULL) {
		now = peach_sta_now_us(g_st);
		count = g_st->scan_count;
		if (count > PEACH_STA_SCAN_MAX)
			count = PEACH_STA_SCAN_MAX;
		for (i = 0u; i < count; i++) {
			uint64_t age_us = (now >= g_st->scan_cache[i].seen_us)
			    ? (now - g_st->scan_cache[i].seen_us) : 0ULL;

			snap[i] = g_st->scan_cache[i].bss;
			snap[i].age_ms = (uint32_t)(age_us / 1000ULL);
		}
	}
	lck_mtx_unlock(&peach_sta_lock);

	for (i = 0u; i < count; i++)
		each(&snap[i], context);

	kfree_data(snap, PEACH_STA_SCAN_MAX * sizeof(*snap));
}

static struct hakios_sta_ops peach_sta_ops = {
	.power    = peach_sta_op_power,
	.scan     = peach_sta_op_scan,
	.heard    = peach_sta_op_heard,
	.join     = peach_sta_op_join,
	.leave    = peach_sta_op_leave,
	.state    = peach_sta_op_state,
	.channels = peach_sta_op_channels,
	.quality  = peach_sta_op_quality,
};

/* ---- en0 Link Transmit ---------------------------------------------------------------------------- */

static bool
peach_link_transmit(mbuf_t packet, size_t length)
{
	struct peach_sta_ctx *st;
	struct peach_tx_slot *slot;

	if (peach_sta_quiesced() || length < 14u || length > HAKIOS_NET_FRAME_MAX)
		return false;

	lck_mtx_lock(&peach_sta_lock);
	st = g_st;
	if (!st || !st->tx_open || !st->running ||
	    (st->tx_in - st->tx_out) >= PEACH_STA_TX_QUEUE) {
		if (st)
			st->tx_dropped++;
		lck_mtx_unlock(&peach_sta_lock);
		return false;
	}
	slot = &st->tx_q[st->tx_in % PEACH_STA_TX_QUEUE];
	if (mbuf_copydata(packet, 0, length, slot->bytes) != 0) {
		st->tx_dropped++;
		lck_mtx_unlock(&peach_sta_lock);
		return false;
	}
	slot->len = (uint16_t)length;
	st->tx_in++;
	thread_wakeup((event_t)&st->wake_token);
	lck_mtx_unlock(&peach_sta_lock);
	return true;
}

/* ---- Scan-only logging helper (pcie=5 bench) ------------------------------------------------------ */

static void
peach_log_scan_results(const struct peach_sta_ctx *st)
{
	uint32_t i, show = (st->scan_count > 16u) ? 16u : st->scan_count;

	hakios_pcie_say("peach: passive scan heard %u AP(s) (showing %u)\n", st->scan_count, show);
	for (i = 0u; i < show; i++) {
		const struct peach_scan_entry *e = &st->scan_cache[i];
		char ssid_str[33];
		uint32_t slen = (e->bss.ssid_length > 32u) ? 32u : e->bss.ssid_length;
		const char *sec = e->has_rsn ? "WPA2-PSK"
		    : ((e->bss.capability & PEACH_DOT11_CAP_PRIVACY) ? "Protected" : "Open");

		memcpy(ssid_str, e->bss.ssid, slen);
		ssid_str[slen] = '\0';
		hakios_pcie_say("peach:   [%u] ssid=\"%s\" bssid=%02x:%02x:%02x:%02x:%02x:%02x freq=%u rssi=%d %s\n",
		    i, slen ? ssid_str : "<hidden>",
		    e->bss.bssid[0], e->bss.bssid[1], e->bss.bssid[2],
		    e->bss.bssid[3], e->bss.bssid[4], e->bss.bssid[5],
		    (unsigned)e->bss.frequency, (int)e->bss.rssi, sec);
	}
}

static __attribute__((noinline)) void
peach_log_wmi_fail(const struct peach_sta_ctx *st)
{
	const struct peach_wmi *w = &st->wmi;
	const struct peach_ce_htc *c = &st->ce;
	const struct peach_ce_pipe *p1 = &c->pipes[PEACH_CE_PIPE_DATA_IN];
	const struct peach_ce_pipe *p2 = &c->pipes[PEACH_CE_PIPE_MSG_IN];
	const struct peach_ce_pipe *p3 = &c->pipes[PEACH_CE_PIPE_MSG_OUT];
	uint32_t ee = peach_mhi_exec_env();
	uint32_t mhi = peach_mhi_state();
	int32_t wmi_cr = (c->wmi_ep >= 0 && c->wmi_ep < (int)PEACH_HTC_ENDPOINTS)
	    ? c->ep[c->wmi_ep].credits : -1;
	uint32_t c1_hp = p1->status.theirs ? *p1->status.theirs : 0u;
	uint32_t c2_hp = p2->status.theirs ? *p2->status.theirs : 0u;
	uint32_t c3_tp = p3->src.theirs ? *p3->src.theirs : 0u;

	hakios_pcie_say(
	    "peach: WMI READY fail step=%u ee=0x%x mhi=0x%x dead=%u sr=%u%u%u%u%u rst=0x%x "
	    "mem=%u/%u wmi=%u/%u ev=0x%x ce=%u/%u/%u/%u htc=%u/%u/%u cr=%d "
	    "c1=%u/%u c2=%u/%u/%u c3=%u/%u\n",
	    (unsigned)w->bringup_step, ee, mhi, st->mhi_dead ? 1u : 0u,
	    w->svc_ready_seen ? 1u : 0u, w->svc_ready_ext_seen ? 1u : 0u,
	    w->svc_ready_ext2_seen ? 1u : 0u, w->svc_avail_seen ? 1u : 0u,
	    w->ready_seen ? 1u : 0u, w->ready_status,
	    w->mem_req_count, w->mem_chunk_count,
	    w->rx_events, w->tx_cmds, w->last_evt_id,
	    c->ce_sent, c->ce_completions, c->ce_received, c->ce_dropped,
	    c->htc_tx, c->htc_rx, c->htc_bad, (int)wmi_cr,
	    p1->status.ours, c1_hp,
	    p2->dst.ours, p2->status.ours, c2_hp,
	    p3->src.ours, c3_tp);
}

/* ---- Public Entrypoints (peach.h) ----------------------------------------------------------------- */

void
peach_wifi_attach_early_en0(void)
{
	lck_mtx_lock(&peach_sta_lock);
	if (g_en0_attached) {
		lck_mtx_unlock(&peach_sta_lock);
		return;
	}
	if (!g_en0_mac_set) {
		if (!hakios_wifi_radio_address(g_en0_mac))
			memcpy(g_en0_mac, k_peach_default_mac, sizeof(g_en0_mac));
		g_en0_mac_set = true;
	}
	memcpy(peach_net_link.address, g_en0_mac, sizeof(peach_net_link.address));
	lck_mtx_unlock(&peach_sta_lock);

	g_en0_attached = hakios_net_attach(&peach_net_link);
	hakios_pcie_say("peach: early en0 attach %s (%02x:%02x:%02x:%02x:%02x:%02x)\n",
	    g_en0_attached ? "ok" : "FAILED",
	    g_en0_mac[0], g_en0_mac[1], g_en0_mac[2], g_en0_mac[3], g_en0_mac[4], g_en0_mac[5]);
}

bool
peach_wifi_start(const struct hakios_pcie_ep *ep, bool scan_only)
{
	struct peach_sta_ctx *st;
	struct peach_wmi_cbs wmi_cbs;
	uint64_t reg_deadline;
	uint32_t chains;
	uint32_t stop_stage = 0u;
	bool published = false;
	thread_t thread;

	if (!ep)
		return false;

	__atomic_store_n(&g_peach_quiesce, 0u, __ATOMIC_SEQ_CST);
	(void)PE_parse_boot_argn("pcie_wifi_stop", &stop_stage, sizeof(stop_stage));
	hakios_pcie_say("peach: wifi_start begin (scan_only=%u stop=%u)\n",
	    scan_only ? 1u : 0u, stop_stage);

	if (!scan_only && !g_en0_attached)
		peach_wifi_attach_early_en0();

	st = kalloc_data(sizeof(*st), Z_WAITOK | Z_ZERO);
	if (!st) {
		hakios_pcie_say("peach: kalloc_data(%lu) failed\n", (unsigned long)sizeof(*st));
		return false;
	}

	st->scan_only = scan_only;
	st->wifi_ps = 0u;
	st->wifi_idle_ms = PEACH_STA_DEEP_IDLE_SLEEP_MS;
	(void)PE_parse_boot_argn("wifi_ps", &st->wifi_ps, sizeof(st->wifi_ps));
	(void)PE_parse_boot_argn("wifi_idle_ms", &st->wifi_idle_ms, sizeof(st->wifi_idle_ms));
	if (st->wifi_idle_ms < PEACH_STA_DEEP_IDLE_MIN_MS)
		st->wifi_idle_ms = PEACH_STA_DEEP_IDLE_MIN_MS;
	if (st->wifi_idle_ms > PEACH_STA_DEEP_IDLE_MAX_MS)
		st->wifi_idle_ms = PEACH_STA_DEEP_IDLE_MAX_MS;
	if (!scan_only) {
		memcpy(st->own_mac, g_en0_mac, 6u);
	} else {
		if (!peach_wlfw_get_mac(st->own_mac))
			memcpy(st->own_mac, k_peach_default_mac, 6u);
	}

	st->io.chip_rd32 = peach_io_chip_rd32;
	st->io.chip_wr32 = peach_io_chip_wr32;
	st->io.dma_alloc = peach_io_dma_alloc;
	st->io.dma_alloc_nc = peach_io_dma_alloc_nc;
	st->io.dma_clean = peach_io_dma_clean;
	st->io.dma_inval = peach_io_dma_inval;
	st->io.now_us = peach_io_now_us;
	st->io.sleep_ms = peach_io_sleep_ms;
	st->io.ctx = st;

	if (peach_sta_stopping(st) || !peach_sta_poll_mhi(st)) {
		hakios_pcie_say("peach: aborted before stage 1 (mhi dead/quiesced)\n");
		goto fail;
	}

	/* Assert MHI force-wake before touching DP/CE/HTT/WMI hardware rings */
	if (peach_mhi_force_wake(true)) {
		st->force_wake_held = true;
	} else {
		hakios_pcie_say("peach: warning: force_wake(true) failed (continuing)\n");
	}

	/* Stage 1: Allocate 8 x 1024B Mgmt TX DMA pool + DP ring/pool plan */
	if (!st->io.dma_alloc(st->io.ctx, PEACH_STA_MGMT_BUFS * PEACH_STA_MGMT_BUF_BYTES, 64u,
	    &st->mgmt_iova, (void **)&st->mgmt_va) || !st->mgmt_va) {
		hakios_pcie_say("peach: mgmt TX pool alloc failed\n");
		goto fail;
	}
	if (!peach_dp_plan(&st->dp, &st->io, &st->htt)) {
		hakios_pcie_say("peach: dp_plan failed\n");
		goto fail;
	}
	hakios_pcie_say("peach: stage 1 ok (mgmt+dp_plan)\n");
	if (stop_stage == 1u)
		goto early_stop;
	if (peach_sta_stopping(st) || !peach_sta_poll_mhi(st)) {
		hakios_pcie_say("peach: aborted after stage 1 (mhi dead/quiesced)\n");
		goto fail;
	}

	/* Stage 2: DP SRNG + REO programming (CRITICAL: WBM2SW3 + idle link before HTT refill!) */
	if (!peach_dp_program(&st->dp)) {
		hakios_pcie_say("peach: dp_program failed\n");
		goto fail;
	}
	{
		uint32_t reo_gen = peach_mhi_chip_rd32(PEACH_DP_REO_GEN_ENABLE);
		uint32_t idle_misc = peach_mhi_chip_rd32(PEACH_DP_IDLE_LINK_R0 + PEACH_RING_MISC);

		hakios_pcie_say("peach: stage 2 ok (dp_program reo_gen=%#x idle_misc=%#x)\n",
		    reo_gen, idle_misc);
	}
	if (stop_stage == 2u)
		goto early_stop;
	if (peach_sta_stopping(st) || !peach_sta_poll_mhi(st)) {
		hakios_pcie_say("peach: aborted after stage 2 (mhi dead/quiesced)\n");
		goto fail;
	}

	/* Stage 3: CE0..4 init */
	if (!peach_ce_init(&st->ce, &st->io)) {
		hakios_pcie_say("peach: ce_init failed\n");
		goto fail;
	}
	hakios_pcie_say("peach: stage 3 ok (ce_init)\n");
	if (stop_stage == 3u)
		goto early_stop;
	if (peach_sta_stopping(st) || !peach_sta_poll_mhi(st)) {
		hakios_pcie_say("peach: aborted after stage 3 (mhi dead/quiesced)\n");
		goto fail;
	}

	/* Stage 4: HTC connect all (HTT + WMI endpoints) */
	st->in_subsys_wait = true;
	if (!peach_htc_connect_all(&st->ce)) {
		st->in_subsys_wait = false;
		hakios_pcie_say("peach: htc_connect_all failed\n");
		goto fail;
	}
	st->in_subsys_wait = false;
	hakios_pcie_say("peach: stage 4 ok (htc_connect_all htt_ep=%d wmi_ep=%d)\n",
	    st->ce.htt_ep, st->ce.wmi_ep);
	if (stop_stage == 4u)
		goto early_stop;
	if (peach_sta_stopping(st) || !peach_sta_poll_mhi(st)) {
		hakios_pcie_say("peach: aborted after stage 4 (mhi dead/quiesced)\n");
		goto fail;
	}

	/* Stage 5: WMI init -> WMI bringup ready */
	bzero(&wmi_cbs, sizeof(wmi_cbs));
	wmi_cbs.on_mgmt_rx = peach_sta_on_mgmt_rx;
	wmi_cbs.on_scan_ev = peach_sta_on_scan_ev;
	wmi_cbs.on_vdev_start_resp = peach_sta_on_vdev_start_resp;
	wmi_cbs.on_vdev_stopped = peach_sta_on_vdev_stopped;
	wmi_cbs.on_peer_assoc_conf = peach_sta_on_peer_assoc_conf;
	wmi_cbs.on_peer_delete_resp = peach_sta_on_peer_delete_resp;
	wmi_cbs.on_install_key_comp = peach_sta_on_install_key_comp;
	wmi_cbs.on_mgmt_tx_comp = peach_sta_on_mgmt_tx_comp;
	wmi_cbs.on_kickout = peach_sta_on_kickout;
	wmi_cbs.on_roam = peach_sta_on_roam;
	wmi_cbs.on_vdev_stats = peach_sta_on_vdev_stats;
	wmi_cbs.ctx = st;

	if (!peach_wmi_init(&st->wmi, &st->ce, &st->io, &wmi_cbs)) {
		hakios_pcie_say("peach: wmi init failed\n");
		goto fail;
	}
	st->ce.default_peer_cb = peach_sta_on_peer_map;
	st->ce.default_peer_ctx = st;

	st->in_subsys_wait = true;
	if (!peach_htc_send_setup_complete(&st->ce)) {
		st->in_subsys_wait = false;
		st->wmi.bringup_step = 1u;
		peach_log_wmi_fail(st);
		goto fail;
	}
	if (!peach_wmi_bringup_ready(&st->wmi, 10000u)) {
		st->in_subsys_wait = false;
		peach_log_wmi_fail(st);
		goto fail;
	}
	st->in_subsys_wait = false;
	hakios_pcie_say("peach: stage 5 ok (wmi_bringup_ready rf_chains=%u mem_chunks=%u wmi_rx=%u)\n",
	    st->wmi.rf_chains, st->wmi.mem_chunk_count, st->wmi.rx_events);
	if (stop_stage == 5u)
		goto early_stop;
	if (peach_sta_stopping(st) || !peach_sta_poll_mhi(st)) {
		hakios_pcie_say("peach: aborted after stage 5 (mhi dead/quiesced)\n");
		goto fail;
	}

	/*
	 * Stage 6: PianoWifi radio/VDEV bring-up strictly BEFORE HTT rings (Radio 2 RXDMA is
	 * unclocked until DBS/MAC/PDEV/VDEV are configured):
	 *   DBS -> MAC_CONFIG -> PDEV_PARAMS (includes 2G/5G TX power limits 30|(1<<8)) ->
	 *   Reg domain wait -> WMI_SCAN_CHAN_LIST -> WMI_VDEV_CREATE + VDEV encap/decap/NSS.
	 *   (STA_PS params/mode are deferred until join/post-VDEV_UP.)
	 */
	st->in_subsys_wait = true;
	if (!peach_wmi_set_hw_mode_dbs(&st->wmi, 5000u) ||
	    !peach_wmi_set_mac_config(&st->wmi) ||
	    !peach_wmi_set_pdev_params(&st->wmi)) {
		st->in_subsys_wait = false;
		hakios_pcie_say("peach: DBS/MAC/PDEV setup failed\n");
		goto fail;
	}
	st->in_subsys_wait = false;

	if (peach_sta_stopping(st) || !peach_sta_poll_mhi(st)) {
		hakios_pcie_say("peach: aborted after DBS/MAC/PDEV (mhi dead/quiesced)\n");
		goto fail;
	}

	/* Wait up to 2000 ms for regulatory domain event, then send scan channel list */
	reg_deadline = peach_sta_now_us(st) + 2000000ULL;
	while (!st->wmi.reg.valid) {
		if (peach_sta_stopping(st) || !peach_sta_poll_mhi(st)) {
			hakios_pcie_say("peach: aborted during reg wait (mhi dead/quiesced)\n");
			goto fail;
		}
		if (peach_sta_pump(st) == 0u) {
			if (peach_sta_stopping(st)) {
				hakios_pcie_say("peach: aborted during reg wait (mhi dead/quiesced)\n");
				goto fail;
			}
			if (peach_sta_now_us(st) >= reg_deadline)
				break;
			peach_sta_sleep_ms(st, 2u);
		}
	}
	peach_build_channels(st);
	st->in_subsys_wait = true;
	if (!peach_wmi_send_scan_chan_list(&st->wmi, st->wmi_chans, st->wmi_chan_count)) {
		st->in_subsys_wait = false;
		hakios_pcie_say("peach: scan chan list failed\n");
		goto fail;
	}

	/* VDEV create + Ethernet encap/decap + NSS */
	chains = (st->wmi.rf_chains >= 2u || st->wmi.rf_chains == 0u) ? 2u : 1u;
	if (!peach_wmi_vdev_create(&st->wmi, 0u, st->own_mac)) {
		st->in_subsys_wait = false;
		hakios_pcie_say("peach: vdev create failed\n");
		goto fail;
	}
	st->vdev_created = true;

	if (!peach_wmi_vdev_set_param(&st->wmi, 0u, PEACH_WMI_VDEV_PARAM_TX_ENCAP_TYPE, PEACH_WMI_TXRX_ETHERNET) ||
	    !peach_wmi_vdev_set_param(&st->wmi, 0u, PEACH_WMI_VDEV_PARAM_RX_DECAP_TYPE, PEACH_WMI_TXRX_ETHERNET) ||
	    !peach_wmi_vdev_set_param(&st->wmi, 0u, PEACH_WMI_VDEV_PARAM_NSS, chains)) {
		st->in_subsys_wait = false;
		hakios_pcie_say("peach: vdev params failed\n");
		goto fail;
	}
	st->in_subsys_wait = false;
	hakios_pcie_say("peach: stage 6 ok (dbs+mac+pdev+reg=%s+chans=%u+vdev)\n",
	    st->country, st->wmi_chan_count);
	if (stop_stage == 6u)
		goto early_stop;
	if (peach_sta_stopping(st) || !peach_sta_poll_mhi(st)) {
		hakios_pcie_say("peach: aborted after stage 6 (mhi dead/quiesced)\n");
		goto fail;
	}

	/* Stage 7: HTT 6-ring setup (RBM=6 SW1!) + RX ring selection (AFTER DBS/MAC/PDEV/VDEV) */
	st->in_subsys_wait = true;
	if (!peach_htt_init_rings(&st->ce, &st->htt, PEACH_DP_RBM_SW1) ||
	    !peach_htt_setup_rx_selection(&st->ce, PEACH_HTT_RX_BUF_BYTES)) {
		st->in_subsys_wait = false;
		hakios_pcie_say("peach: HTT ring/rx_sel setup failed\n");
		goto fail;
	}
	st->in_subsys_wait = false;
	hakios_pcie_say("peach: stage 7 ok (htt_rings+rx_sel)\n");
	if (stop_stage == 7u)
		goto early_stop;
	if (peach_sta_stopping(st) || !peach_sta_poll_mhi(st)) {
		hakios_pcie_say("peach: aborted after stage 7 (mhi dead/quiesced)\n");
		goto fail;
	}

	st->powered = true;
	peach_sta_update_state_snap(st, HAKIOS_STA_IDLE, 0);

	/* Stage 8: Scan-only bench (pcie=5) or pcie_wifi_stop=8 */
	if (scan_only || stop_stage == 8u) {
		int scan_rc;

		/* Keep exclusive ownership of st until scan completes; never publish g_st early. */
		scan_rc = peach_sta_do_scan(st, NULL);
		if (peach_sta_stopping(st)) {
			hakios_pcie_say("peach: aborted during passive scan (rc=%d)\n", scan_rc);
			goto fail;
		}
		peach_log_scan_results(st);
		hakios_pcie_say("peach: stage 8 ok (passive_scan rc=%d heard=%u)\n",
		    scan_rc, st->scan_count);
		if (stop_stage == 8u) {
			hakios_pcie_say("peach: stopped cleanly at stage 8 (pcie_wifi_stop=8)\n");
		}
		lck_mtx_lock(&peach_sta_lock);
		if (peach_sta_stopping(st)) {
			lck_mtx_unlock(&peach_sta_lock);
			goto fail;
		}
		g_st = st;
		published = true;
		lck_mtx_unlock(&peach_sta_lock);
		return true;
	}

	/* Full station mode (pcie=6 / wifi=1): start single owner thread peach-wifi */
	st->running = true;
	st->thread_started = true;
	st->sn4_active = true;
	st->last_sn4_activity_us = peach_sta_now_us(st);
	memcpy(peach_sta_ops.address, st->own_mac, 6u);

	if (kernel_thread_start(peach_wifi_thread, st, &thread) != KERN_SUCCESS) {
		hakios_pcie_say("peach: kernel_thread_start(peach-wifi) failed\n");
		st->running = false;
		st->thread_started = false;
		goto fail;
	}
	thread_set_thread_name(thread, "peach-wifi");
	thread_deallocate(thread);

	{
		char country[3];
		uint32_t sta_chan_count = st->sta_chan_count;

		memcpy(country, st->country, sizeof(country));
		lck_mtx_lock(&peach_sta_lock);
		g_st = st;
		published = true;
		lck_mtx_unlock(&peach_sta_lock);

		hakios_sta_attach(&peach_sta_ops);
		lck_mtx_lock(&peach_sta_lock);
		if (g_st == st) {
			st->sta_attached = true;
			lck_mtx_unlock(&peach_sta_lock);
		} else {
			lck_mtx_unlock(&peach_sta_lock);
			hakios_sta_attach(NULL);
			return false;
		}

		/* Auto-join standing network from fw/network unless wifi_file=0 */
		{
			uint32_t given = 1u;

			if (!(PE_parse_boot_argn("wifi_file", &given, sizeof(given)) && given == 0u)) {
				struct hakios_sta_join *what = kalloc_data(sizeof(*what), Z_WAITOK | Z_ZERO);

				if (what != NULL) {
					unsigned nlen = sizeof(what->ssid);
					unsigned plen = sizeof(what->passphrase);

					if (hakios_wifi_network(what->ssid, &nlen, what->passphrase, &plen) &&
					    nlen > 0u && nlen <= sizeof(what->ssid) &&
					    plen <= sizeof(what->passphrase)) {
						what->ssid_length = (uint8_t)nlen;
						what->passphrase_length = (uint8_t)plen;
						what->security = (plen > 0u) ? HAKIOS_STA_WPA2_PSK : HAKIOS_STA_OPEN;
						(void)hakios_sta_ask_join_standing(what);
					}
					peach_wpa_wipe(what, sizeof(*what));
					kfree_data(what, sizeof(*what));
				}
			}
		}

		hakios_pcie_say("peach: station started (country=%s chans=%u)\n", country, sta_chan_count);
	}
	return true;

early_stop:
	lck_mtx_lock(&peach_sta_lock);
	if (peach_sta_stopping(st)) {
		lck_mtx_unlock(&peach_sta_lock);
		goto fail;
	}
	g_st = st;
	published = true;
	lck_mtx_unlock(&peach_sta_lock);
	hakios_pcie_say("peach: stopped cleanly at stage %u (pcie_wifi_stop=%u)\n",
	    stop_stage, stop_stage);
	return true;

fail:
	{
		bool still_owned = true;

		lck_mtx_lock(&peach_sta_lock);
		if (g_st == st) {
			g_st = NULL;
		} else if (published) {
			still_owned = false;
		}
		lck_mtx_unlock(&peach_sta_lock);
		if (!still_owned)
			return false;
	}
	if (!peach_sta_quiesced() && !st->mhi_dead) {
		if (st->vdev_created)
			(void)peach_wmi_vdev_delete(&st->wmi, 0u);
		if (st->dp.programmed)
			peach_dp_stop(&st->dp);
		if (st->ce.ce_ready)
			peach_ce_stop(&st->ce);
		if (st->force_wake_held) {
			(void)peach_mhi_force_wake(false);
			st->force_wake_held = false;
		}
	}
	peach_wpa_wipe(&st->wpa, sizeof(st->wpa));
	kfree_data(st, sizeof(*st));
	return false;
}

void
peach_wifi_stop(void)
{
	struct peach_sta_ctx *st;
	bool sta_attached;
	bool thread_started;
	bool thread_exited = true;
	uint32_t remaining_callers = 0u;

	lck_mtx_lock(&peach_sta_lock);
	st = g_st;
	if (!st) {
		lck_mtx_unlock(&peach_sta_lock);
		return;
	}
	/* Atomically claim teardown ownership so st can never be double-freed. */
	g_st = NULL;
	sta_attached = st->sta_attached;
	st->sta_attached = false;
	thread_started = st->thread_started;
	__atomic_store_n(&st->stop_req, true, __ATOMIC_RELEASE);
	st->tx_open = false;
	thread_wakeup((event_t)&st->wake_token);
	thread_wakeup((event_t)&st->cmd_done_token);
	lck_mtx_unlock(&peach_sta_lock);

	if (sta_attached)
		hakios_sta_attach(NULL);

	if (thread_started) {
		uint64_t wait_end_us = peach_sta_now_us(st) + 5000000ULL;

		lck_mtx_lock(&peach_sta_lock);
		while (!st->thread_exited) {
			uint64_t step_deadline;

			if (peach_sta_now_us(st) >= wait_end_us)
				break;
			thread_wakeup((event_t)&st->wake_token);
			clock_interval_to_deadline(10u, NSEC_PER_MSEC, &step_deadline);
			(void)lck_mtx_sleep_deadline(&peach_sta_lock, LCK_SLEEP_DEFAULT,
			    (event_t)&st->exit_token, THREAD_UNINT, step_deadline);
		}
		thread_exited = st->thread_exited;
		lck_mtx_unlock(&peach_sta_lock);
	} else {
		if (!peach_sta_quiesced() && !st->mhi_dead) {
			bool td_wake = (pcie0_aspm_mode() > 0u) ? peach_mhi_wake_sync() : false;

			if (st->vdev_created) {
				(void)peach_wmi_vdev_delete(&st->wmi, 0u);
				st->vdev_created = false;
			}
			if (st->dp.programmed)
				peach_dp_stop(&st->dp);
			if (st->ce.ce_ready)
				peach_ce_stop(&st->ce);
			if (td_wake)
				peach_mhi_wake_put();
		}
		peach_wpa_wipe(&st->wpa, sizeof(st->wpa));
	}

	if (thread_exited && !peach_sta_quiesced() && !st->mhi_dead && st->force_wake_held) {
		(void)peach_mhi_force_wake(false);
		st->force_wake_held = false;
	}

	if (g_en0_attached)
		hakios_net_link_state(false);

	if (!thread_exited) {
		hakios_pcie_say("peach: warning: peach-wifi thread did not exit before stop timeout; skipping ctx free to avoid UAF\n");
		return;
	}

	/* Wait briefly for any in-flight peach_sta_submit_cmd() callers to drop their refcount. */
	{
		uint64_t wait_end_us = peach_sta_now_us(st) + 2000000ULL;

		lck_mtx_lock(&peach_sta_lock);
		while (st->active_callers > 0u) {
			uint64_t step_deadline;

			if (peach_sta_now_us(st) >= wait_end_us)
				break;
			thread_wakeup((event_t)&st->cmd_done_token);
			clock_interval_to_deadline(10u, NSEC_PER_MSEC, &step_deadline);
			(void)lck_mtx_sleep_deadline(&peach_sta_lock, LCK_SLEEP_DEFAULT,
			    (event_t)&st->caller_done_token, THREAD_UNINT, step_deadline);
		}
		remaining_callers = st->active_callers;
		lck_mtx_unlock(&peach_sta_lock);
	}

	if (remaining_callers > 0u) {
		hakios_pcie_say("peach: warning: %u sta_ops caller(s) still active after stop timeout; skipping ctx free to avoid UAF\n",
		    remaining_callers);
		return;
	}

	peach_wpa_wipe(st, sizeof(*st));
	kfree_data(st, sizeof(*st));
}

void
peach_wifi_quiesce_nolock(void)
{
	__atomic_store_n(&g_peach_quiesce, 1u, __ATOMIC_SEQ_CST);
	hakios_barrier();
}
