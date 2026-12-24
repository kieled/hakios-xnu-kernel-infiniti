/*
 * Qualcomm WCN7861 (17cb:110e, Peach v2) Data Path (DP), SRNG TX/RX rings,
 * monotonic REO queue descriptor pool (ReoPool), and IEEE 802.11 Block Ack
 * (ADDBA/DELBA) frame helpers.
 *
 * Strictly portable header: depends only on <stdbool.h>, <stddef.h>,
 * <stdint.h>, and "peach_hw.h" (zero XNU-only headers).
 */
#ifndef _HAKIOS_BOARD_PEACH_DP_H
#define _HAKIOS_BOARD_PEACH_DP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "peach_hw.h"

/* ---- DP ring, buffer, link descriptor, and ReoPool sizing constants ------------------------------- */

#ifndef PEACH_DP_TCL_ENTRIES
#define PEACH_DP_TCL_ENTRIES        512u
#endif

#ifndef PEACH_DP_TXCOMP_ENTRIES
#define PEACH_DP_TXCOMP_ENTRIES     1024u
#endif

#ifndef PEACH_DP_REO_ENTRIES
#define PEACH_DP_REO_ENTRIES        2048u
#endif

#ifndef PEACH_DP_REO_EXC_ENTRIES
#define PEACH_DP_REO_EXC_ENTRIES    128u
#endif

#ifndef PEACH_DP_REL_ENTRIES
#define PEACH_DP_REL_ENTRIES        16384u
#endif

#ifndef PEACH_DP_IDLE_ENTRIES
#define PEACH_DP_IDLE_ENTRIES       32768u
#endif

#ifndef PEACH_DP_TX_BUFS
#define PEACH_DP_TX_BUFS            1023u
#endif

#ifndef PEACH_DP_TX_BUF_BYTES
#define PEACH_DP_TX_BUF_BYTES       2048u
#endif

#ifndef PEACH_DP_LINK_DESC_BYTES
#define PEACH_DP_LINK_DESC_BYTES    128u
#endif

#ifndef PEACH_DP_RX_BUDGET
#define PEACH_DP_RX_BUDGET          64u
#endif

#ifndef PEACH_DP_FRAME_MAX
#define PEACH_DP_FRAME_MAX          1600u
#endif

#ifndef PEACH_REO_POOL_BYTES
#define PEACH_REO_POOL_BYTES        (2u * 1024u * 1024u)
#endif

#ifndef PEACH_REO_QOS_BYTES
#define PEACH_REO_QOS_BYTES         512u
#endif

#ifndef PEACH_REO_NONQOS_BYTES
#define PEACH_REO_NONQOS_BYTES      128u
#endif

#define PEACH_DP_NC_SLAB_BYTES      (64u * 1024u)
#define PEACH_DP_REO_COOKIE_ENABLES ((1u << 19) | (1u << 20))
#define PEACH_DP_WBM_COOKIE_ENABLES 0x13eu
#define PEACH_DP_TCL_TX_NOTIFY_FRAME_3 0x300u
#define PEACH_DP_TCL_FLOW_OVERRIDE_3   0x6u

/* IEEE 802.11 Block Ack action frame constants */
#define PEACH_BA_STATUS_SUCCESS     0u
#define PEACH_BA_STATUS_DECLINED    37u
#define PEACH_BA_ADDBA_REQ_BODY     9u
#define PEACH_BA_ADDBA_RESP_BODY    9u
#define PEACH_BA_DELBA_BODY         6u
#define PEACH_BA_ADDBA_RESP_BYTES   (PEACH_DOT11_HDR_BYTES + PEACH_BA_ADDBA_RESP_BODY)

/* ---- DP TX buffer, stats, monotonic ReoPool, and top-level DP state ------------------------------- */

struct peach_dp_tx_buf {
	uint8_t *va;
	uint32_t iova;
	uint32_t len;
	uint16_t next_free;
	bool     busy;
	bool     is_eapol;
};

struct peach_dp_stats {
	/* Receive (REO2SW1 / REO2SW0 / WBM2SW3) */
	uint32_t rx_entries;
	uint32_t rx_frames;
	uint32_t rx_eapol;
	uint32_t rx_bytes;
	uint32_t rx_not_done;
	uint32_t rx_bad_cookie;
	uint32_t rx_errors;
	uint32_t rx_null_data;
	uint32_t rx_multi;
	uint32_t rx_not_ethernet;
	uint32_t rx_snap_converted;
	uint32_t rx_too_long;
	uint32_t rx_link_desc;
	uint32_t rx_recycled;
	uint32_t rx_recycle_full;

	uint32_t exc_entries;
	uint32_t exc_links;
	uint32_t exc_buf_recycled;
	uint32_t exc_buf_other;
	uint32_t exc_link_foreign;

	uint32_t rel_entries;
	uint32_t rel_recycled;
	uint32_t rel_other;
	uint32_t rel_delivered;
	uint32_t wbm_eapol_rx;
	uint32_t wbm_err_drop;
	uint32_t rel_by_source[8];

	uint32_t last_eapol_len;
	uint32_t last_decap;
	uint32_t last_errors;
	uint32_t last_push_reason;
	uint32_t last_error_code;

	/* Transmit (TCL1 / WBM2SW0) */
	uint32_t tx_frames;
	uint32_t tx_bytes;
	uint32_t tx_no_buffer;
	uint32_t tx_ring_full;
	uint32_t tx_too_long;
	uint32_t tx_not_ready;
	uint32_t tx_completions;
	uint32_t tx_acked;
	uint32_t tx_not_acked;
	uint32_t tx_fw_released;
	uint32_t tx_other_release;
	uint32_t tx_bad_cookie;
	uint32_t tx_eapol;
	uint32_t last_tx_reason;
	uint32_t last_tx_source;
};

/*
 * Monotonic 2 MiB REO queue descriptor pool.
 *
 * The WCN7861 REO hardware caches queue descriptors internally and writes them
 * back asynchronously; reusing a descriptor address across associations or BA
 * sessions causes stale sequence windows to drop M1/data frames. Slots are
 * therefore handed out monotonically and NEVER reused while the chip is up.
 */
struct peach_reo_pool {
	uint8_t *va;
	uint32_t iova;
	uint32_t cursor;
	uint32_t bytes;
	uint32_t allocs;
};

struct peach_dp {
	/* 6 host-programmed SRNG rings */
	struct peach_srng       tcl;      /* TCL1 host->HW TX (NC slab A) */
	struct peach_srng       tx_comp;  /* WBM2SW0 TX completions (NC slab A) */
	struct peach_srng       reo;      /* REO2SW1 RX MSDUs (NC slab B) */
	struct peach_srng       reo_exc;  /* REO2SW0 exceptions/frags/BARs (NC slab A) */
	struct peach_srng       rel3;     /* WBM2SW3 RX error/release ring (scattered cached) */
	struct peach_srng       idle;     /* WBM idle link ring (scattered cached) */

	/* Non-cached ring slabs (each strictly <= 64 KiB) */
	uint8_t                *slab_a_va;
	uint32_t                slab_a_iova;
	uint8_t                *slab_b_va;
	uint32_t                slab_b_iova;

	/* WBM idle link descriptor bank (32767 x 128B, scattered cached) */
	uint8_t                *link_va;
	uint32_t                link_iova;
	uint32_t                link_descs;

	/* TX payload buffer pool (1023 x 2048B, scattered cached) */
	uint8_t                *tx_pool_va;
	uint32_t                tx_pool_iova;
	struct peach_dp_tx_buf  tx_bufs[PEACH_DP_TX_BUFS];
	uint32_t                free_tx;
	uint32_t                free_tx_tail;
	uint32_t                in_flight_tx;
	uint32_t                eapol_in_flight;

	/* Monotonic 2 MiB REO queue descriptor pool */
	struct peach_reo_pool   reo_pool;

	/* Connected HTT RX refill ring and hardware I/O callbacks */
	struct peach_htt_rx    *rx;
	const struct peach_io  *io;

	/* Active station peer / TCL bank parameters */
	uint32_t                vdev_id;
	uint32_t                pdev_id;
	uint32_t                bank;
	uint32_t                tcl_metadata;
	uint32_t                search_index;
	uint32_t                cache_set;
	uint32_t                tid;
	bool                    planned;
	bool                    programmed;
	bool                    tx_ready;

	/* Readback diagnostics */
	uint32_t                reo_cookie_cfg;
	uint32_t                wbm_cookie_convert;
	uint32_t                reg_writes;
	uint32_t                tx_data_logged;
	uint32_t                tx_comp_logged;
	uint32_t                rx_data_logged;

	/* Scratch buffer for 802.3 LLC/SNAP -> Ethernet II conversion */
	uint8_t                 rx_snap_buf[PEACH_DP_FRAME_MAX];

	struct peach_dp_stats   stats;
};

/* ---- RX delivery callback ------------------------------------------------------------------------- */

typedef void (*peach_dp_rx_cb)(void *ctx, const uint8_t *frame, uint32_t len);

/* ---- IEEE 802.11 Block Ack (ADDBA / DELBA) helpers ------------------------------------------------ */

struct peach_ba_req {
	bool     valid;
	uint8_t  action;         /* 0=ADDBA_REQ, 2=DELBA */
	uint8_t  dialog_token;
	uint16_t tid;
	uint16_t win_size;
	uint16_t ssn;
	uint16_t timeout;
	bool     policy_immediate;
};

bool     peach_ba_parse_action(const uint8_t *frame, uint32_t len, struct peach_ba_req *out);
uint32_t peach_ba_build_addba_resp(uint8_t *out, uint32_t cap,
    const uint8_t dst[6], const uint8_t src[6], const uint8_t bssid[6],
    uint16_t seq, const struct peach_ba_req *req, uint16_t status, uint16_t granted_win);

/* ---- Public DP / REO API -------------------------------------------------------------------------- */

bool     peach_dp_plan(struct peach_dp *dp, const struct peach_io *io, struct peach_htt_rx *rx);
bool     peach_dp_program(struct peach_dp *dp);
void     peach_dp_stop(struct peach_dp *dp);
void     peach_dp_set_peer(struct peach_dp *dp, uint32_t vdev_id, uint32_t search_index, uint32_t cache_set);
void     peach_dp_clear_peer(struct peach_dp *dp);
bool     peach_dp_tx(struct peach_dp *dp, const uint8_t *frame, uint32_t len, bool is_eapol);
uint32_t peach_dp_tx_eapol_pending(const struct peach_dp *dp);
uint32_t peach_dp_poll(struct peach_dp *dp, struct peach_ce_htc *ce,
    peach_dp_rx_cb on_eth, peach_dp_rx_cb on_eapol, void *cb_ctx);
bool     peach_reo_pool_alloc(struct peach_dp *dp, uint32_t bytes, void **va_out, uint32_t *iova_out);
void     peach_reo_queue_init(struct peach_dp *dp, void *va, uint32_t tid, uint32_t ba_win, uint32_t ssn);

#endif /* _HAKIOS_BOARD_PEACH_DP_H */
