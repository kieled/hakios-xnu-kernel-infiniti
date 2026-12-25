/*
 * Host unit tests for WCN7861 Peach v2 CE/HTC/HTT (peach_ce.c) and WMI (peach_wmi.c).
 *
 * Build & run:
 *   clang -std=gnu11 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined \
 *         -fno-omit-frame-pointer -fno-sanitize-recover=undefined \
 *         -Ihakios-xnu-kernel/drivers/board \
 *         hakios-xnu-kernel/workbench/peach_wmi_test.c -o /tmp/peach_wmi_test && /tmp/peach_wmi_test
 */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "peach_hw.h"
#include "../drivers/board/peach_ce.c"
#include "../drivers/board/peach_wmi.c"

/* ---- virtual chip + DMA + mock firmware ----------------------------------------------------------- */

#define MOCK_ARENA_BYTES   (32u * 1024u * 1024u)
#define MOCK_IOVA_BASE     0x40000000u
#define MOCK_MAX_REGS      512u
#define MOCK_MAX_NC_ALLOCS 64u

struct mock_reg {
	uint32_t off;
	uint32_t val;
};

struct mock_srng_hw {
	uint32_t base_iova;
	uint32_t size_words;
	uint32_t entry_words;
	uint32_t ring_id;
	uint32_t ptr_iova; /* TP for src/dst, HP for status */
	uint32_t hp;
	uint32_t tp;
	uint32_t misc;
	uint32_t dst_ctrl;
	bool     misc_cleared_before_base;
};

struct mock_htt_ring_rec {
	bool     seen;
	uint32_t radio;
	uint32_t ring_id;
	uint32_t kind;
	uint32_t base_iova;
	uint32_t size_words;
	uint32_t entry_words;
	uint32_t hp_iova;
	uint32_t tp_iova;
};

struct mock_fw {
	/* Virtual DMA arena */
	uint8_t            *arena;
	uint32_t            arena_used;
	uint32_t            nc_alloc_count;
	uint32_t            nc_max_size;
	uint32_t            dma_clean_calls;
	uint32_t            dma_inval_calls;

	/* Virtual clock */
	uint64_t            now_us;

	/* Virtual chip registers */
	struct mock_reg     regs[MOCK_MAX_REGS];
	uint32_t            reg_count;

	/* Parsed CE0..4 ring state */
	struct mock_srng_hw ce_src[PEACH_CE_HOST_PIPE_COUNT];
	struct mock_srng_hw ce_dst[PEACH_CE_HOST_PIPE_COUNT];
	struct mock_srng_hw ce_status[PEACH_CE_HOST_PIPE_COUNT];

	/* Protocol tracking */
	bool                htc_ready_sent;
	bool                htt_connected;
	bool                wmi_connected;
	bool                setup_complete_seen;
	uint8_t             htt_ep;
	uint8_t             wmi_ep;
	uint32_t            wmi_credits_held_by_fw;
	bool                withhold_credits_once;
	uint32_t            flood_debug_events_left;

	/* HTT tracking */
	bool                htt_ver_req_seen;
	struct mock_htt_ring_rec htt_rings[6];
	uint32_t            htt_ring_count;
	uint32_t            htt_rx_sel_seen_mask;
	uint32_t            htt_rx_sel_buf_size;

	/* WMI tracking */
	bool                use_db2dbm;
	bool                svc_162_163_290;
	bool                delay_svc_avail_after_ext2;
	bool                svc_avail_pending;
	bool                suppress_service_ready;
	bool                suppress_ready;
	bool                large_service_ready;
	bool                all_mem_req_bits;
	uint32_t            ready_status_override;
	uint32_t            bogus_chain_mask;
	uint32_t            fw_abi_vers[6];
	uint32_t            wmi_init_len;
	uint32_t            wmi_init_abi[6];
	uint32_t            wmi_init_cfg_tlv_hdr;
	uint32_t            wmi_init_decap_mode;
	uint32_t            wmi_init_flag1;
	uint32_t            wmi_init_w53;
	uint32_t            wmi_init_peer_map_ver;
	uint32_t            wmi_init_w59;
	uint32_t            wmi_init_w62;
	uint32_t            wmi_init_flags2;
	uint32_t            wmi_init_w68;
	uint32_t            wmi_init_w69;
	uint32_t            wmi_init_w81;
	uint32_t            wmi_init_chunks_seen;
	uint32_t            wmi_init_chunk_req_id[8];
	uint32_t            wmi_init_chunk_iova[8];
	uint32_t            wmi_init_chunk_ptr_hi[8];
	uint32_t            wmi_init_chunk_size[8];
	uint32_t            wmi_init_tx_chain_mask;
	uint32_t            wmi_init_rx_chain_mask;
	uint32_t            last_wmi_cmd_id;
	uint32_t            last_wmi_cmd_len;
	uint32_t            peer_unmap_resp_count;
	uint32_t            last_peer_unmap_resp_id;
	bool                hw_mode_dbs_seen;
	bool                mac_config_seen;
	uint32_t            mac_config_fw_bits;
	uint32_t            pdev_param_mask;
	uint32_t            chan_list_cmds;
	uint32_t            chan_list_total;
	uint32_t            chan_list_append_cmds;
	bool                vdev_created;
	bool                vdev_deleted;
	uint32_t            vdev_param_count;
	uint32_t            sta_ps_param_count;
	uint32_t            sta_ps_mode_count;
	bool                vdev_started;
	bool                vdev_up;
	bool                vdev_down;
	bool                vdev_stopped;
	uint32_t            scans_started;
	bool                last_scan_passive;
	uint32_t            last_scan_freqs;
	uint32_t            last_scan_ssid_len;
	bool                scan_stopped;
	bool                peer_created;
	bool                peer_deleted;
	uint32_t            peer_params_set;
	uint32_t            reorder_queues_set;
	bool                peer_assoc_seen;
	uint32_t            keys_installed;
	bool                ccmp_key_ok;
	bool                tkip_key_ok;
	uint32_t            mgmt_tx_count;
	uint32_t            last_mgmt_tx_len;
	uint32_t            last_mgmt_tx_inline_len;
	uint32_t            stats_req_count;

	/* Heap-resident scratch buffers (keeps all test stack frames < 1024 B) */
	uint8_t             tx_copy[PEACH_CE_WMI_BUF_BYTES];
	uint8_t             htc_frame[PEACH_CE_WMI_BUF_BYTES];
	uint8_t             wmi_ev_buf[PEACH_CE_WMI_BUF_BYTES];
	uint8_t             wmi_ev_buf2[PEACH_CE_WMI_BUF_BYTES];
};

static uint8_t *
mock_va(struct mock_fw *fw, uint32_t iova)
{
	assert(iova >= MOCK_IOVA_BASE);
	assert(iova - MOCK_IOVA_BASE < MOCK_ARENA_BYTES);
	return fw->arena + (iova - MOCK_IOVA_BASE);
}

static bool
mock_dma_alloc_common(struct mock_fw *fw, uint32_t size, uint32_t align,
    uint32_t *iova_out, void **va_out, bool nc)
{
	uint32_t off;

	if (!align)
		align = 64u;
	if (nc) {
		/* Spec Section 3 hard invariant: every NC allocation MUST be <= 64 KiB */
		assert(size <= 65536u);
		fw->nc_alloc_count++;
		if (size > fw->nc_max_size)
			fw->nc_max_size = size;
	}
	off = (fw->arena_used + align - 1u) & ~(align - 1u);
	if (off + size > MOCK_ARENA_BYTES)
		return false;
	fw->arena_used = off + size;
	*iova_out = MOCK_IOVA_BASE + off;
	*va_out = fw->arena + off;
	return true;
}

static bool
io_dma_alloc(void *ctx, uint32_t size, uint32_t align, uint32_t *iova, void **va)
{
	return mock_dma_alloc_common((struct mock_fw *)ctx, size, align, iova, va, false);
}

static bool
io_dma_alloc_nc(void *ctx, uint32_t size, uint32_t align, uint32_t *iova, void **va)
{
	return mock_dma_alloc_common((struct mock_fw *)ctx, size, align, iova, va, true);
}

static void
io_dma_clean(void *ctx, const void *va, size_t len)
{
	struct mock_fw *fw = (struct mock_fw *)ctx;
	(void)va;
	(void)len;
	fw->dma_clean_calls++;
}

static void
io_dma_inval(void *ctx, void *va, size_t len)
{
	struct mock_fw *fw = (struct mock_fw *)ctx;
	(void)va;
	(void)len;
	fw->dma_inval_calls++;
}

static uint64_t
io_now_us(void *ctx)
{
	return ((struct mock_fw *)ctx)->now_us;
}

static void mock_fw_step(struct mock_fw *fw);

static void
io_sleep_ms(void *ctx, uint32_t ms)
{
	struct mock_fw *fw = (struct mock_fw *)ctx;
	fw->now_us += (uint64_t)ms * 1000u;
	mock_fw_step(fw);
}

static uint32_t
io_chip_rd32(void *ctx, uint32_t off)
{
	struct mock_fw *fw = (struct mock_fw *)ctx;
	uint32_t i;

	for (i = 0u; i < fw->reg_count; i++) {
		if (fw->regs[i].off == off)
			return fw->regs[i].val;
	}
	return 0u;
}

static void mock_fw_deliver_ce(struct mock_fw *fw, uint32_t pipe, const uint8_t *data, uint32_t len);
static void mock_fw_handle_htc(struct mock_fw *fw, uint32_t pipe, const uint8_t *frame, uint32_t len);
static void mock_fw_send_htc(struct mock_fw *fw, uint32_t pipe, uint8_t ep,
    const uint8_t *payload, uint32_t len, uint8_t credit_ep, uint8_t credit_cnt);

static void
mock_fw_drain_ce_src(struct mock_fw *fw, uint32_t pipe)
{
	struct mock_srng_hw *r = &fw->ce_src[pipe];

	if (!(r->misc & PEACH_RING_MISC_ENABLE) || !r->size_words || !r->entry_words)
		return;

	while (r->tp != r->hp) {
		uint8_t *desc = mock_va(fw, r->base_iova) + r->tp * 4u;
		uint32_t buf_iova = peach_rd32(desc + 0u);
		uint32_t w1 = peach_rd32(desc + 4u);
		uint32_t len = (w1 >> PEACH_CE_DESC_LEN_SHIFT) & PEACH_CE_DESC_LEN_MASK;

		assert(len > 0u && len <= sizeof(fw->tx_copy));
		memcpy(fw->tx_copy, mock_va(fw, buf_iova), len);

		r->tp = (r->tp + r->entry_words) % r->size_words;
		*(volatile uint32_t *)(void *)mock_va(fw, r->ptr_iova) = r->tp;

		mock_fw_handle_htc(fw, pipe, fw->tx_copy, len);
	}
}

static void
io_chip_wr32(void *ctx, uint32_t off, uint32_t val)
{
	struct mock_fw *fw = (struct mock_fw *)ctx;
	uint32_t i, pipe;

	for (i = 0u; i < fw->reg_count; i++) {
		if (fw->regs[i].off == off) {
			fw->regs[i].val = val;
			break;
		}
	}
	if (i == fw->reg_count) {
		assert(fw->reg_count < MOCK_MAX_REGS);
		fw->regs[fw->reg_count].off = off;
		fw->regs[fw->reg_count].val = val;
		fw->reg_count++;
	}

	/* Decode CE0..4 register writes */
	for (pipe = 0u; pipe < PEACH_CE_HOST_PIPE_COUNT; pipe++) {
		uint32_t su = PEACH_UNIT_CE0_SRC + pipe * PEACH_CE_UNIT_STRIDE;
		uint32_t du = PEACH_UNIT_CE0_DST + pipe * PEACH_CE_UNIT_STRIDE;

		if (off >= su && off < su + 0x1000u) {
			uint32_t rel = off - su;
			struct mock_srng_hw *r = &fw->ce_src[pipe];

			if (rel == PEACH_RING_BASE_LSB) {
				r->misc_cleared_before_base = ((r->misc & PEACH_RING_MISC_ENABLE) == 0u);
				r->base_iova = val;
			}
			else if (rel == PEACH_RING_BASE_MSB) r->size_words = (val >> 8) & 0xfffffu;
			else if (rel == PEACH_RING_ID) r->entry_words = val & 0xffu;
			else if (rel == PEACH_SRC_RING_TP_ADDR_LO) r->ptr_iova = val;
			else if (rel == PEACH_RING_MISC) r->misc = val;
			else if (rel == PEACH_CE_R2_HP) {
				r->hp = val;
				mock_fw_drain_ce_src(fw, pipe);
			} else if (rel == PEACH_CE_R2_TP) r->tp = val;
			return;
		}
		if (off >= du && off < du + 0x1000u) {
			uint32_t rel = off - du;
			struct mock_srng_hw *d = &fw->ce_dst[pipe];
			struct mock_srng_hw *s = &fw->ce_status[pipe];

			if (rel == PEACH_RING_BASE_LSB) {
				d->misc_cleared_before_base = ((d->misc & PEACH_RING_MISC_ENABLE) == 0u);
				d->base_iova = val;
			}
			else if (rel == PEACH_RING_BASE_MSB) d->size_words = (val >> 8) & 0xfffffu;
			else if (rel == PEACH_RING_ID) d->entry_words = val & 0xffu;
			else if (rel == PEACH_SRC_RING_TP_ADDR_LO) d->ptr_iova = val;
			else if (rel == PEACH_RING_MISC) d->misc = val;
			else if (rel == PEACH_CE_DST_RING_CTRL) d->dst_ctrl = val;
			else if (rel == PEACH_CE_R2_HP) d->hp = val;
			else if (rel == PEACH_CE_R2_TP) d->tp = val;
			else if (rel == PEACH_CE_STATUS_RING_BASE + PEACH_RING_BASE_LSB) {
				s->misc_cleared_before_base = ((s->misc & PEACH_RING_MISC_ENABLE) == 0u);
				s->base_iova = val;
			}
			else if (rel == PEACH_CE_STATUS_RING_BASE + PEACH_RING_BASE_MSB) s->size_words = (val >> 8) & 0xfffffu;
			else if (rel == PEACH_CE_STATUS_RING_BASE + PEACH_RING_ID) {
				s->entry_words = val & 0xffu;
				s->ring_id = (val >> 8) & 0xffu;
			}
			else if (rel == PEACH_CE_STATUS_RING_BASE + PEACH_DST_RING_HP_ADDR_LO) s->ptr_iova = val;
			else if (rel == PEACH_CE_STATUS_RING_BASE + PEACH_RING_MISC) s->misc = val;
			else if (rel == PEACH_CE_STATUS_R2_HP) s->hp = val;
			else if (rel == PEACH_CE_STATUS_R2_TP) {
				s->tp = val;
				if (pipe == PEACH_CE_PIPE_MSG_IN && fw->flood_debug_events_left > 0u) {
					uint8_t dbg[4];
					fw->flood_debug_events_left--;
					peach_wr32(dbg, PEACH_WMI_EVT_DEBUG_MSG);
					mock_fw_send_htc(fw, PEACH_CE_PIPE_MSG_IN, fw->wmi_ep,
					    dbg, sizeof(dbg), 0u, 0u);
				}
			}
			return;
		}
	}
}

/* ---- mock firmware helpers to emit CE/HTC/HTT/WMI packets ----------------------------------------- */

static void
mock_fw_deliver_ce(struct mock_fw *fw, uint32_t pipe, const uint8_t *data, uint32_t len)
{
	struct mock_srng_hw *d = &fw->ce_dst[pipe];
	struct mock_srng_hw *s = &fw->ce_status[pipe];
	uint8_t *ddesc, *sdesc;
	uint32_t buf_iova;

	assert(d->misc & PEACH_RING_MISC_ENABLE);
	assert(s->misc & PEACH_RING_MISC_ENABLE);
	assert(d->tp != d->hp); /* Host must have posted RX buffers */

	ddesc = mock_va(fw, d->base_iova) + d->tp * 4u;
	buf_iova = peach_rd32(ddesc + 0u);
	assert(len <= ((pipe == PEACH_CE_PIPE_MSG_IN) ? PEACH_CE_WMI_BUF_BYTES : PEACH_CE_BUF_BYTES));
	memcpy(mock_va(fw, buf_iova), data, len);

	d->tp = (d->tp + d->entry_words) % d->size_words;
	*(volatile uint32_t *)(void *)mock_va(fw, d->ptr_iova) = d->tp;

	sdesc = mock_va(fw, s->base_iova) + s->hp * 4u;
	memset(sdesc, 0, s->entry_words * 4u);
	peach_wr32(sdesc + 0u, (len & PEACH_CE_STATUS_LEN_MASK) << PEACH_CE_STATUS_LEN_SHIFT);
	peach_wr32(sdesc + 12u, 0u);

	s->hp = (s->hp + s->entry_words) % s->size_words;
	*(volatile uint32_t *)(void *)mock_va(fw, s->ptr_iova) = s->hp;
}

static void
mock_fw_send_htc(struct mock_fw *fw, uint32_t pipe, uint8_t ep,
    const uint8_t *payload, uint32_t len, uint8_t credit_ep, uint8_t credit_cnt)
{
	uint8_t *frame = fw->htc_frame;
	uint32_t flags = 0u, tr_len = 0u, total_pay = len;

	if (credit_cnt > 0u) {
		flags |= PEACH_HTC_FLAG_TRAILER_PRESENT;
		tr_len = 8u; /* 4B rec hdr + 4B credit report */
		total_pay += tr_len;
	}
	assert(PEACH_HTC_HDR_BYTES + total_pay <= sizeof(fw->htc_frame));
	peach_wr32(frame + 0u, (uint32_t)ep | (flags << 8) | (total_pay << 16));
	peach_wr32(frame + 4u, tr_len);
	if (len > 0u)
		memcpy(frame + PEACH_HTC_HDR_BYTES, payload, len);
	if (tr_len > 0u) {
		uint8_t *tr = frame + PEACH_HTC_HDR_BYTES + len;
		tr[0] = PEACH_HTC_RECORD_CREDITS;
		tr[1] = 4u;
		tr[2] = 0u;
		tr[3] = 0u;
		tr[4] = credit_ep;
		tr[5] = credit_cnt;
		tr[6] = 0u;
		tr[7] = 0u;
	}
	mock_fw_deliver_ce(fw, pipe, frame, PEACH_HTC_HDR_BYTES + total_pay);
}

static void
mock_fw_send_wmi(struct mock_fw *fw, const uint8_t *msg, uint32_t len)
{
	uint8_t give = 0u;

	if (!fw->withhold_credits_once && fw->wmi_credits_held_by_fw > 0u) {
		give = (uint8_t)fw->wmi_credits_held_by_fw;
		fw->wmi_credits_held_by_fw = 0u;
	}
	mock_fw_send_htc(fw, PEACH_CE_PIPE_MSG_IN, fw->wmi_ep, msg, len, fw->wmi_ep, give);
}

static void
mock_fw_send_wmi_service_available(struct mock_fw *fw)
{
	uint8_t *buf = fw->wmi_ev_buf;
	struct peach_wmi_writer wr;
	uint8_t *ev;

	/* SERVICE_AVAILABLE with real firmware seg_off=128 and wire bits 176, 182, 196, 365 */
	wmi_begin(&wr, buf, sizeof(fw->wmi_ev_buf), PEACH_WMI_EVT_SERVICE_AVAILABLE);
	ev = wmi_struct(&wr, PEACH_WMI_TAG_SERVICE_AVAILABLE_EVENT, 5u);
	wmi_put(ev, 0u, PEACH_WMI_SVC_EXT_FIRST); /* seg_off = 128 */
	{
		uint32_t ext_words[4] = { 0u, 0u, 0u, 0u };

		if (fw->use_db2dbm) {
			uint32_t b = 196u - 128u; /* PEACH_WMI_SVC_DB2DBM wire bit 196 */
			ext_words[b / 32u] |= (1u << (b % 32u));
		}
		if (fw->svc_162_163_290) {
			uint32_t b176 = 176u - 128u; /* PEACH_WMI_SVC_NEW_HTT_MSG_FMT wire bit 176 */
			uint32_t b182 = 182u - 128u; /* PEACH_WMI_SVC_PEER_UNMAP_CONF wire bit 182 */
			ext_words[b176 / 32u] |= (1u << (b176 % 32u));
			ext_words[b182 / 32u] |= (1u << (b182 % 32u));
		}
		for (uint32_t i = 0u; i < 4u; i++)
			wmi_put(ev, 1u + i, ext_words[i]);
	}
	if (fw->svc_162_163_290) {
		uint8_t *ext2 = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_UINT32, 4u * 4u);
		uint32_t b365 = 365u - 256u; /* PEACH_WMI_SVC_290 wire bit 365 -> word 3 bit 13 */
		wmi_put(ext2, b365 / 32u, 1u << (b365 % 32u));
	}
	mock_fw_send_wmi(fw, buf, wmi_end(&wr));
}

static void
mock_fw_send_wmi_service_ready(struct mock_fw *fw)
{
	uint8_t *buf = fw->wmi_ev_buf;
	struct peach_wmi_writer wr;
	uint8_t *ev, *bmap, *reqs;
	uint32_t req_count = fw->all_mem_req_bits ? 5u : 2u;

	/* 1. SERVICE_READY with fw_abi_vers[0..5], 11ax bit + host memory requests */
	wmi_begin(&wr, buf, sizeof(fw->wmi_ev_buf), PEACH_WMI_EVT_SERVICE_READY);
	ev = wmi_struct(&wr, PEACH_WMI_TAG_SERVICE_READY_EVENT, 31u);
	wmi_put(ev, 0u, 0x20260303u); /* fw_build */
	{
		static const uint32_t k_def_fw_abi[6] = {
			0x01000000u, 0x00000699u, 0x5f414351u, 0x00004c4du, 0u, 0u
		};
		const uint32_t *abi = (fw->fw_abi_vers[0] != 0u) ? fw->fw_abi_vers : k_def_fw_abi;
		for (uint32_t i = 0u; i < 6u; i++)
			wmi_put(ev, 1u + i, abi[i]);
	}
	wmi_put(ev, 9u, 2u);          /* rf_chains */
	wmi_put(ev, 10u, 0x1234u);    /* ht_caps */
	wmi_put(ev, 11u, 0x5678u);    /* vht_caps */
	wmi_put(ev, 18u, req_count);  /* mem_requests */
	wmi_put(ev, 20u, 0x7861u);    /* board_id */
	wmi_put(ev, 29u, fw->bogus_chain_mask ? fw->bogus_chain_mask : 0x3u); /* ev[29] */

	bmap = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_UINT32, 4u * 4u);
	wmi_put(bmap, PEACH_WMI_SVC_11AX / 32u, 1u << (PEACH_WMI_SVC_11AX % 32u));

	if (fw->all_mem_req_bits) {
		/* Five HOST_MEM_REQ entries testing bits 0, 1, 2, 3 (units=0) and 3 (units=3) */
		reqs = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, 5u * 20u);
		peach_wr32(reqs + 0u, 16u | ((uint32_t)PEACH_WMI_TAG_HOST_MEM_REQ << 16));
		wmi_put(reqs + 4u, 0u, 10u);   /* req_id = 10 */
		wmi_put(reqs + 4u, 1u, 256u);  /* unit_size = 256 */
		wmi_put(reqs + 4u, 2u, 0x1u);  /* bit 0 -> NUM_PEERS (16) => 4096B */
		wmi_put(reqs + 4u, 3u, 0u);

		peach_wr32(reqs + 20u, 16u | ((uint32_t)PEACH_WMI_TAG_HOST_MEM_REQ << 16));
		wmi_put(reqs + 24u, 0u, 11u);  /* req_id = 11 */
		wmi_put(reqs + 24u, 1u, 512u); /* unit_size = 512 */
		wmi_put(reqs + 24u, 2u, 0x2u); /* bit 1 -> NUM_VDEVS + 1 (5) => 2560B */
		wmi_put(reqs + 24u, 3u, 0u);

		peach_wr32(reqs + 40u, 16u | ((uint32_t)PEACH_WMI_TAG_HOST_MEM_REQ << 16));
		wmi_put(reqs + 44u, 0u, 12u);  /* req_id = 12 */
		wmi_put(reqs + 44u, 1u, 128u); /* unit_size = 128 */
		wmi_put(reqs + 44u, 2u, 0x4u); /* bit 2 -> NUM_PEERS + 1 (17) => 2176B */
		wmi_put(reqs + 44u, 3u, 0u);

		peach_wr32(reqs + 60u, 16u | ((uint32_t)PEACH_WMI_TAG_HOST_MEM_REQ << 16));
		wmi_put(reqs + 64u, 0u, 13u);  /* req_id = 13 */
		wmi_put(reqs + 64u, 1u, 1024u);/* unit_size = 1024 */
		wmi_put(reqs + 64u, 2u, 0x8u); /* bit 3, num_units=0 -> 1 => 1024B */
		wmi_put(reqs + 64u, 3u, 0u);

		peach_wr32(reqs + 80u, 16u | ((uint32_t)PEACH_WMI_TAG_HOST_MEM_REQ << 16));
		wmi_put(reqs + 84u, 0u, 14u);  /* req_id = 14 */
		wmi_put(reqs + 84u, 1u, 1024u);/* unit_size = 1024 */
		wmi_put(reqs + 84u, 2u, 0x8u); /* bit 3, num_units=3 -> 3 => 3072B */
		wmi_put(reqs + 84u, 3u, 3u);
	} else {
		/* Two HOST_MEM_REQ entries (each 4B hdr + 16B body = 20B) */
		reqs = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, 40u);
		peach_wr32(reqs + 0u, 16u | ((uint32_t)PEACH_WMI_TAG_HOST_MEM_REQ << 16));
		wmi_put(reqs + 4u, 0u, 1u);    /* req_id = 1 */
		wmi_put(reqs + 4u, 1u, 1024u); /* unit_size = 1024 */
		wmi_put(reqs + 4u, 2u, 1u);    /* num_unit_info = 1 -> NUM_PEERS (16) => 16384B */
		wmi_put(reqs + 4u, 3u, 0u);

		peach_wr32(reqs + 20u, 16u | ((uint32_t)PEACH_WMI_TAG_HOST_MEM_REQ << 16));
		wmi_put(reqs + 24u, 0u, 2u);    /* req_id = 2 */
		wmi_put(reqs + 24u, 1u, 4096u); /* unit_size = 4096 */
		wmi_put(reqs + 24u, 2u, 0u);    /* fixed num_units = 2 => 8192B */
		wmi_put(reqs + 24u, 3u, 2u);
	}

	if (fw->large_service_ready) {
		/* Pad WMI_EVT_SERVICE_READY well past 2048 B (~2800 B total) to exercise CE2 3520 B path */
		uint8_t *pad = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_BYTE, 2400u);
		assert(pad != NULL);
		memset(pad, 0x5au, 2400u);
		assert(wmi_end(&wr) > 2500u && wmi_end(&wr) <= PEACH_CE_WMI_BUF_BYTES - PEACH_HTC_HDR_BYTES);
	}

	mock_fw_send_wmi(fw, buf, wmi_end(&wr));

	/* 2. SERVICE_READY_EXT with ASYNC_SBS bit set */
	wmi_begin(&wr, buf, sizeof(fw->wmi_ev_buf), PEACH_WMI_EVT_SERVICE_READY_EXT);
	ev = wmi_struct(&wr, PEACH_WMI_TAG_SERVICE_READY_EXT_EVENT, 4u);
	wmi_put(ev, 0u, 0x00000015u);
	wmi_put(ev, 1u, 0x00000003u | PEACH_WMI_FW_CONFIG_ASYNC_SBS_BIT);
	mock_fw_send_wmi(fw, buf, wmi_end(&wr));

	/* 3. SERVICE_AVAILABLE (or defer until after EXT2 to test Step 2 dual wait) */
	if (fw->delay_svc_avail_after_ext2) {
		fw->svc_avail_pending = true;
	} else {
		mock_fw_send_wmi_service_available(fw);
	}

	/* 4. SERVICE_READY_EXT2 */
	wmi_begin(&wr, buf, sizeof(fw->wmi_ev_buf), PEACH_WMI_EVT_SERVICE_READY_EXT2);
	(void)wmi_struct(&wr, PEACH_WMI_TAG_SERVICE_READY_EXT2_EVENT, 2u);
	mock_fw_send_wmi(fw, buf, wmi_end(&wr));
}

static void
mock_fw_send_reg_event(struct mock_fw *fw, bool extended, const char cc[2], uint32_t status)
{
	uint8_t *buf = fw->wmi_ev_buf2;
	struct peach_wmi_writer wr;
	uint8_t *ev, *arr;
	uint32_t rwords = extended ? PEACH_WMI_REG_RULE_EXT_WORDS : PEACH_WMI_REG_RULE_WORDS;
	uint32_t stride = 4u + rwords * 4u;
	uint32_t rtag = extended ? PEACH_WMI_TAG_REG_RULE_EXT : PEACH_WMI_TAG_REG_RULE;

	wmi_begin(&wr, buf, sizeof(fw->wmi_ev_buf2),
	    extended ? PEACH_WMI_EVT_REG_CHAN_LIST_CC_EXT : PEACH_WMI_EVT_REG_CHAN_LIST_CC);
	ev = wmi_struct(&wr,
	    extended ? PEACH_WMI_TAG_REG_CHAN_LIST_CC_EXT_EV : PEACH_WMI_TAG_REG_CHAN_LIST_CC_EVENT,
	    PEACH_WMI_REG_EVENT_WORDS);
	wmi_put(ev, 0u, status);
	wmi_put(ev, 2u, (uint32_t)(uint8_t)cc[0] | ((uint32_t)(uint8_t)cc[1] << 8));
	wmi_put(ev, 7u, 0x3u);
	wmi_put(ev, 12u, 1u); /* 1 rule 2G */
	wmi_put(ev, 13u, 2u); /* 2 rules 5G */

	arr = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, 3u * stride);
	/* Rule 0 (2G): 2402..2472, bw=40, pwr=30, gain=0 */
	peach_wr32(arr + 0u * stride, (rwords * 4u) | (rtag << 16));
	wmi_put(arr + 0u * stride + 4u, 0u, 2402u | (2472u << 16));
	wmi_put(arr + 0u * stride + 4u, 1u, 40u | (30u << 16));
	wmi_put(arr + 0u * stride + 4u, 2u, 0u);
	/* Rule 1 (5G UNII-1): 5170..5250, bw=80, pwr=23 */
	peach_wr32(arr + 1u * stride, (rwords * 4u) | (rtag << 16));
	wmi_put(arr + 1u * stride + 4u, 0u, 5170u | (5250u << 16));
	wmi_put(arr + 1u * stride + 4u, 1u, 80u | (23u << 16));
	wmi_put(arr + 1u * stride + 4u, 2u, 0u);
	/* Rule 2 (5G DFS): 5250..5330, bw=80, pwr=23, RADAR */
	peach_wr32(arr + 2u * stride, (rwords * 4u) | (rtag << 16));
	wmi_put(arr + 2u * stride + 4u, 0u, 5250u | (5330u << 16));
	wmi_put(arr + 2u * stride + 4u, 1u, 80u | (23u << 16));
	wmi_put(arr + 2u * stride + 4u, 2u, PEACH_WMI_REG_FLAG_RADAR);

	mock_fw_send_wmi(fw, buf, wmi_end(&wr));
}

static void
mock_fw_send_mgmt_rx(struct mock_fw *fw, uint32_t freq, int32_t snr, uint32_t status,
    const uint8_t *frame, uint32_t frame_len)
{
	uint8_t *buf = fw->wmi_ev_buf2;
	struct peach_wmi_writer wr;
	uint8_t *hdr, *fb;

	wmi_begin(&wr, buf, sizeof(fw->wmi_ev_buf2), PEACH_WMI_EVT_MGMT_RX);
	hdr = wmi_struct(&wr, PEACH_WMI_TAG_MGMT_RX_HDR, 17u);
	wmi_put(hdr, 0u, 36u);
	wmi_put(hdr, 1u, (uint32_t)snr);
	wmi_put(hdr, 4u, frame_len);
	wmi_put(hdr, 5u, status);
	wmi_put(hdr, 11u, (uint32_t)(snr - 95));
	wmi_put(hdr, 16u, freq);
	fb = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_BYTE, frame_len);
	memcpy(fb, frame, frame_len);
	mock_fw_send_wmi(fw, buf, wmi_end(&wr));
}

static void
mock_fw_handle_htt(struct mock_fw *fw, const uint8_t *pay, uint32_t len)
{
	uint32_t w0, type;

	assert(len >= 4u);
	w0 = peach_rd32(pay);
	type = w0 & 0xffu;

	if (type == PEACH_HTT_H2T_VERSION_REQ) {
		uint8_t resp[4];

		/* ColorOS Peach v2 htt_soc_attach_target sends 4-byte VERSION_REQ = 0 (V1 tcl_metadata) */
		assert(len == 4u);
		assert(w0 == PEACH_HTT_H2T_VERSION_REQ);
		fw->htt_ver_req_seen = true;

		peach_wr32(resp, PEACH_HTT_T2H_VERSION_CONF | (2u << 8) | (3u << 16));
		mock_fw_send_htc(fw, PEACH_CE_PIPE_DATA_IN, fw->htt_ep, resp, sizeof(resp), 0u, 0u);
	} else if (type == PEACH_HTT_H2T_SRING_SETUP) {
		struct mock_htt_ring_rec *rec;
		uint32_t w3;

		assert(len == PEACH_HTT_SRNG_SETUP_WORDS * 4u);
		assert(fw->htt_ring_count < 6u);
		rec = &fw->htt_rings[fw->htt_ring_count++];
		rec->seen = true;
		rec->radio = (w0 >> 8) & 0xffu;
		rec->ring_id = (w0 >> 16) & 0xffu;
		rec->kind = (w0 >> 24) & 0xffu;
		rec->base_iova = peach_rd32(pay + 4u);
		w3 = peach_rd32(pay + 12u);
		rec->size_words = w3 & 0xffffu;
		rec->entry_words = (w3 >> 16) & 0xffu;
		rec->hp_iova = peach_rd32(pay + 16u);
		rec->tp_iova = peach_rd32(pay + 24u);
	} else if (type == PEACH_HTT_H2T_RX_RING_SELECTION_CFG) {
		uint32_t radio = (w0 >> 8) & 0xffu;

		assert(len == PEACH_HTT_RX_SEL_WORDS * 4u);
		assert(radio == 1u || radio == 2u);
		assert((w0 & PEACH_HTT_RX_SEL_OFFSET_VALID) != 0u);
		assert((w0 & PEACH_HTT_RX_SEL_RX_MON) != 0u);
		fw->htt_rx_sel_seen_mask |= (1u << (radio - 1u));
		fw->htt_rx_sel_buf_size = peach_rd32(pay + 4u) & 0xffffu;
		assert(peach_rd32(pay + 16u) == PEACH_HTT_RX_SEL_CTRL_BAR);
		assert(peach_rd32(pay + 20u) == (PEACH_HTT_RX_SEL_DATA_MCAST |
		    PEACH_HTT_RX_SEL_DATA_UCAST | PEACH_HTT_RX_SEL_DATA_NULL));
		assert(peach_rd32(pay + 24u) == PEACH_HTT_RX_SEL_TLVS);
		assert(peach_rd32(pay + 28u) == (PEACH_RX_DESC_BYTES | (PEACH_RX_DESC_PKT_HDR << 16)));
		assert(peach_rd32(pay + 32u) == (PEACH_RX_DESC_MPDU_START_TAG << 16));
		assert(peach_rd32(pay + 36u) == PEACH_RX_DESC_MSDU_END_TAG);
	}
}

static void
mock_fw_handle_wmi(struct mock_fw *fw, const uint8_t *pay, uint32_t len)
{
	uint32_t cmd_id = peach_rd32(pay) & PEACH_WMI_CMD_ID_MASK;
	const uint8_t *body = pay + 4u;
	uint32_t body_len = len - 4u;
	uint8_t *buf = fw->wmi_ev_buf;
	const uint32_t buf_cap = sizeof(fw->wmi_ev_buf);
	struct peach_wmi_writer wr;

	fw->last_wmi_cmd_id = cmd_id;
	fw->last_wmi_cmd_len = len;

	switch (cmd_id) {
	case PEACH_WMI_CMD_INIT: {
		uint32_t sz = 0u, csz = 0u, asz = 0u;
		const uint8_t *fixed = wmi_find(body, body_len, PEACH_WMI_TAG_INIT_CMD, &sz);
		const uint8_t *cfg = wmi_find(body, body_len, PEACH_WMI_TAG_RESOURCE_CONFIG, &csz);
		const uint8_t *arr = wmi_find(body, body_len, PEACH_WMI_TAG_ARRAY_STRUCT, &asz);
		const uint8_t *sub = arr;
		uint32_t left = asz;
		struct peach_wmi_tlv item;
		uint8_t *ev, *ex;
		static const uint8_t k_mac[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
		static const uint8_t k_ex[6]  = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x56 };

		assert(fixed && sz == 7u * 4u);
		assert(cfg && csz == PEACH_WMI_RESOURCE_CONFIG_WORDS * 4u);
		assert(csz == 87u * 4u);
		fw->wmi_init_len = len;
		fw->wmi_init_cfg_tlv_hdr = peach_rd32(cfg - 4u);
		assert(fw->wmi_init_cfg_tlv_hdr == 0x004b015cu);
		for (uint32_t i = 0u; i < 6u; i++)
			fw->wmi_init_abi[i] = wmi_get(fixed, i);
		assert(wmi_get(cfg, 0u) == PEACH_WMI_CFG_NUM_VDEVS);
		assert(wmi_get(cfg, 1u) == PEACH_WMI_CFG_NUM_PEERS);
		fw->wmi_init_decap_mode = wmi_get(cfg, 13u);
		fw->wmi_init_flag1 = wmi_get(cfg, 43u);
		fw->wmi_init_w53 = wmi_get(cfg, 53u);
		fw->wmi_init_peer_map_ver = wmi_get(cfg, 56u);
		fw->wmi_init_w59 = wmi_get(cfg, 59u);
		fw->wmi_init_w62 = wmi_get(cfg, 62u);
		fw->wmi_init_flags2 = wmi_get(cfg, 67u);
		fw->wmi_init_w68 = wmi_get(cfg, 68u);
		fw->wmi_init_w69 = wmi_get(cfg, 69u);
		fw->wmi_init_w81 = wmi_get(cfg, 81u);
		assert(fw->wmi_init_decap_mode == PEACH_WMI_CFG_DECAP_ETHERNET);
		assert((fw->wmi_init_flag1 & ((1u << 5) | (1u << 12))) == 0u);
		assert(fw->wmi_init_w53 == 0u);
		assert(fw->wmi_init_peer_map_ver == PEACH_WMI_CFG_PEER_MAP_UNMAP_VER);
		assert(fw->wmi_init_w59 == PEACH_WMI_CFG_EMA_MAX_PROFILE_PERIOD);
		assert(fw->wmi_init_w62 == PEACH_WMI_CFG_NUM_MAX_STA_VDEVS);
		assert((fw->wmi_init_flags2 & ((1u << 9) | (1u << 18))) == 0u);
		assert(fw->wmi_init_w68 == PEACH_WMI_CFG_HOST_SERVICE_FLAGS);
		assert(fw->wmi_init_w69 == PEACH_WMI_CFG_W69);
		assert(fw->wmi_init_w81 == PEACH_WMI_CFG_STA_MLO_CONN_MAX_NUM);
		fw->wmi_init_tx_chain_mask = wmi_get(cfg, 7u);
		fw->wmi_init_rx_chain_mask = wmi_get(cfg, 8u);

		fw->wmi_init_chunks_seen = wmi_get(fixed, 6u);
		assert(len == 392u + fw->wmi_init_chunks_seen * 20u);
		assert(fw->wmi_init_chunks_seen == (fw->all_mem_req_bits ? 5u : 2u));
		assert(asz == fw->wmi_init_chunks_seen * 20u);
		{
			uint32_t idx = 0u;
			while (wmi_next(&sub, &left, &item)) {
				assert(item.tag == PEACH_WMI_TAG_HOST_MEMORY_CHUNK && item.len == 16u);
				assert(idx < 8u);
				fw->wmi_init_chunk_req_id[idx] = wmi_get(item.val, 0u);
				fw->wmi_init_chunk_iova[idx] = wmi_get(item.val, 1u);
				fw->wmi_init_chunk_size[idx] = wmi_get(item.val, 2u);
				fw->wmi_init_chunk_ptr_hi[idx] = wmi_get(item.val, 3u);
				idx++;
			}
			assert(idx == fw->wmi_init_chunks_seen);
		}

		if (fw->suppress_ready)
			break;

		/* Send WMI_EVT_READY + initial REG_CHAN_LIST_CC_EXT */
		wmi_begin(&wr, buf, buf_cap, PEACH_WMI_EVT_READY);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_READY_EVENT, 14u);
		memcpy(ev + 24u, k_mac, 6u);
		wmi_put(ev, 8u, fw->ready_status_override);
		wmi_put(ev, 10u, 1u); /* 1 extra MAC */
		ex = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_FIXED_STRUCT, 8u);
		memcpy(ex, k_ex, 6u);
		mock_fw_send_wmi(fw, buf, wmi_end(&wr));

		mock_fw_send_reg_event(fw, true, "US", PEACH_WMI_REG_STATUS_PASS);
		break;
	}

	case PEACH_WMI_CMD_PDEV_SET_HW_MODE: {
		uint32_t sz = 0u;
		const uint8_t *cmd = wmi_find(body, body_len, PEACH_WMI_TAG_PDEV_SET_HW_MODE_CMD, &sz);
		uint8_t *ev;

		assert(cmd && sz == 12u && wmi_get(cmd, 1u) == PEACH_WMI_HW_MODE_DBS);
		fw->hw_mode_dbs_seen = true;

		wmi_begin(&wr, buf, buf_cap, PEACH_WMI_EVT_PDEV_SET_HW_MODE_RESP);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_PDEV_SET_HW_MODE_RESP, 2u);
		wmi_put(ev, 0u, 0u);
		mock_fw_send_wmi(fw, buf, wmi_end(&wr));
		break;
	}

	case PEACH_WMI_CMD_PDEV_SET_MAC_CONFIG: {
		uint32_t sz = 0u;
		const uint8_t *cmd = wmi_find(body, body_len, PEACH_WMI_TAG_PDEV_SET_MAC_CONFIG_CMD, &sz);

		assert(cmd && sz == 12u);
		fw->mac_config_seen = true;
		fw->mac_config_fw_bits = wmi_get(cmd, 2u);
		assert((fw->mac_config_fw_bits & PEACH_WMI_FW_CONFIG_ASYNC_SBS_BIT) == 0u);
		break;
	}

	case PEACH_WMI_CMD_PDEV_SET_PARAM: {
		uint32_t sz = 0u, param;
		const uint8_t *cmd = wmi_find(body, body_len, PEACH_WMI_TAG_PDEV_SET_PARAM_CMD, &sz);

		assert(cmd && sz == 12u);
		param = wmi_get(cmd, 1u);
		if (param == PEACH_WMI_PDEV_PARAM_PMF_QOS) fw->pdev_param_mask |= (1u << 0);
		if (param == PEACH_WMI_PDEV_PARAM_DYNAMIC_BW) fw->pdev_param_mask |= (1u << 1);
		if (param == PEACH_WMI_PDEV_PARAM_ARP_AC_OVERRIDE) fw->pdev_param_mask |= (1u << 2);
		if (param == PEACH_WMI_PDEV_PARAM_MESH_MCAST_ENABLE) fw->pdev_param_mask |= (1u << 3);
		if (param == PEACH_WMI_PDEV_PARAM_TX_CHAIN_MASK) fw->pdev_param_mask |= (1u << 4);
		if (param == PEACH_WMI_PDEV_PARAM_RX_CHAIN_MASK) fw->pdev_param_mask |= (1u << 5);
		if (param == PEACH_WMI_PDEV_PARAM_TX_POWER_LIMIT_2G) fw->pdev_param_mask |= (1u << 6);
		if (param == PEACH_WMI_PDEV_PARAM_TX_POWER_LIMIT_5G) fw->pdev_param_mask |= (1u << 7);
		break;
	}

	case PEACH_WMI_CMD_SCAN_CHAN_LIST: {
		uint32_t sz = 0u, asz = 0u, n, flags;
		const uint8_t *cmd = wmi_find(body, body_len, PEACH_WMI_TAG_SCAN_CHAN_LIST_CMD, &sz);
		const uint8_t *arr = wmi_find(body, body_len, PEACH_WMI_TAG_ARRAY_STRUCT, &asz);

		assert(cmd && sz == 12u);
		n = wmi_get(cmd, 0u);
		flags = wmi_get(cmd, 1u);
		assert(n > 0u && n <= PEACH_WMI_CHAN_LIST_MAX);
		assert(arr && asz == n * (PEACH_WMI_TLV_HDR_BYTES + PEACH_WMI_CHANNEL_WORDS * 4u));
		/* Verify 1 dBm power encoding (NOT half-dBm * 2u) on first channel entry */
		{
			const uint8_t *ch0 = arr + PEACH_WMI_TLV_HDR_BYTES;
			uint32_t w4 = wmi_get(ch0, 4u);
			uint32_t w5 = wmi_get(ch0, 5u);

			assert(((w4 >> 8) & 0xffu) == 20u && ((w4 >> 16) & 0xffu) == 20u);
			assert(((w5 >> 8) & 0xffu) == 20u);
		}
		fw->chan_list_cmds++;
		fw->chan_list_total += n;
		if (flags & PEACH_WMI_CHAN_LIST_APPEND)
			fw->chan_list_append_cmds++;
		break;
	}

	case PEACH_WMI_CMD_VDEV_CREATE:
		fw->vdev_created = true;
		break;

	case PEACH_WMI_CMD_VDEV_DELETE:
		fw->vdev_deleted = true;
		break;

	case PEACH_WMI_CMD_VDEV_SET_PARAM:
		fw->vdev_param_count++;
		break;

	case PEACH_WMI_CMD_STA_POWERSAVE_PARAM:
		fw->sta_ps_param_count++;
		break;

	case PEACH_WMI_CMD_STA_POWERSAVE_MODE:
		fw->sta_ps_mode_count++;
		break;

	case PEACH_WMI_CMD_VDEV_START: {
		uint32_t sz = 0u;
		const uint8_t *cmd = wmi_find(body, body_len, PEACH_WMI_TAG_VDEV_START_CMD, &sz);
		uint8_t *ev;

		assert(cmd && sz == PEACH_WMI_VDEV_START_WORDS * 4u);
		fw->vdev_started = true;
		wmi_begin(&wr, buf, buf_cap, PEACH_WMI_EVT_VDEV_START_RESP);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_VDEV_START_RESP_EVENT, 5u);
		wmi_put(ev, 0u, wmi_get(cmd, 0u));
		wmi_put(ev, 3u, 0u);
		mock_fw_send_wmi(fw, buf, wmi_end(&wr));
		break;
	}

	case PEACH_WMI_CMD_VDEV_UP:
		fw->vdev_up = true;
		break;

	case PEACH_WMI_CMD_VDEV_DOWN:
		fw->vdev_down = true;
		break;

	case PEACH_WMI_CMD_VDEV_STOP: {
		uint32_t sz = 0u;
		const uint8_t *cmd = wmi_find(body, body_len, PEACH_WMI_TAG_VDEV_STOP_CMD, &sz);
		uint8_t *ev;

		assert(cmd && sz == 4u);
		fw->vdev_stopped = true;
		wmi_begin(&wr, buf, buf_cap, PEACH_WMI_EVT_VDEV_STOPPED);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_VDEV_STOPPED_EVENT, 1u);
		wmi_put(ev, 0u, wmi_get(cmd, 0u));
		mock_fw_send_wmi(fw, buf, wmi_end(&wr));
		break;
	}

	case PEACH_WMI_CMD_START_SCAN: {
		uint32_t sz = 0u, scan_id, flags;
		const uint8_t *cmd = wmi_find(body, body_len, PEACH_WMI_TAG_START_SCAN_CMD, &sz);
		uint8_t *ev;
		static const uint8_t k_beacon[48] = {
			0x80, 0x00, 0x00, 0x00,
			0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
			0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x01,
			0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x01,
			0x00, 0x00,
			0, 0, 0, 0, 0, 0, 0, 0, 0x64, 0x00, 0x11, 0x04,
			0x00, 0x05, 'H', 'a', 'k', 'i', 'W',
			0x03, 0x01, 0x24, 0x00, 0x00
		};

		assert(cmd && sz == PEACH_WMI_START_SCAN_WORDS * 4u);
		scan_id = wmi_get(cmd, 0u);
		flags = wmi_get(cmd, 14u);
		fw->scans_started++;
		fw->last_scan_passive = (flags & PEACH_WMI_SCAN_FLAG_PASSIVE) != 0u;
		fw->last_scan_freqs = wmi_get(cmd, 16u);
		fw->last_scan_ssid_len = 0u;
		if (wmi_get(cmd, 18u) > 0u) {
			uint32_t ssz = 0u;
			const uint8_t *ss = wmi_find(body, body_len, PEACH_WMI_TAG_ARRAY_FIXED_STRUCT, &ssz);
			assert(ss && ssz >= 36u);
			fw->last_scan_ssid_len = wmi_get(ss, 0u);
		}

		/* Emit SCAN STARTED, valid beacon, bad-CRC beacon (must drop), SCAN COMPLETED */
		wmi_begin(&wr, buf, buf_cap, PEACH_WMI_EVT_SCAN);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_SCAN_EVENT, 6u);
		wmi_put(ev, 0u, PEACH_WMI_SCAN_EV_STARTED);
		wmi_put(ev, 1u, 0u);
		wmi_put(ev, 4u, scan_id);
		mock_fw_send_wmi(fw, buf, wmi_end(&wr));

		mock_fw_send_mgmt_rx(fw, 5180u, fw->use_db2dbm ? -52 : 43, 0u, k_beacon, sizeof(k_beacon));
		mock_fw_send_mgmt_rx(fw, 5180u, 10, PEACH_WMI_RX_STATUS_ERR_CRC, k_beacon, sizeof(k_beacon));

		wmi_begin(&wr, buf, buf_cap, PEACH_WMI_EVT_SCAN);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_SCAN_EVENT, 6u);
		wmi_put(ev, 0u, PEACH_WMI_SCAN_EV_COMPLETED);
		wmi_put(ev, 1u, PEACH_WMI_SCAN_REASON_COMPLETED);
		wmi_put(ev, 4u, scan_id);
		mock_fw_send_wmi(fw, buf, wmi_end(&wr));
		break;
	}

	case PEACH_WMI_CMD_STOP_SCAN:
		fw->scan_stopped = true;
		break;

	case PEACH_WMI_CMD_PEER_CREATE:
		fw->peer_created = true;
		break;

	case PEACH_WMI_CMD_PEER_DELETE: {
		uint32_t sz = 0u;
		const uint8_t *cmd = wmi_find(body, body_len, PEACH_WMI_TAG_PEER_DELETE_CMD, &sz);
		uint8_t *ev;

		assert(cmd && sz == 12u);
		fw->peer_deleted = true;
		wmi_begin(&wr, buf, buf_cap, PEACH_WMI_EVT_PEER_DELETE_RESP);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_PEER_DELETE_RESP_EVENT, 3u);
		wmi_put(ev, 0u, wmi_get(cmd, 0u));
		memcpy(ev + 4u, cmd + 4u, 6u);
		mock_fw_send_wmi(fw, buf, wmi_end(&wr));
		break;
	}

	case PEACH_WMI_CMD_PEER_UNMAP_RESPONSE: {
		uint32_t sz = 0u, isz = 0u;
		const uint8_t *cmd = wmi_find(body, body_len, PEACH_WMI_TAG_PEER_UNMAP_RESPONSE_CMD, &sz);
		const uint8_t *ids = wmi_find(body, body_len, PEACH_WMI_TAG_ARRAY_UINT32, &isz);

		assert(cmd && sz == 0u);
		assert(ids && isz == 4u);
		fw->peer_unmap_resp_count++;
		fw->last_peer_unmap_resp_id = wmi_get(ids, 0u);
		break;
	}

	case PEACH_WMI_CMD_PEER_SET_PARAM:
		fw->peer_params_set++;
		break;

	case PEACH_WMI_CMD_PEER_REORDER_QUEUE_SETUP: {
		uint32_t sz = 0u;
		const uint8_t *cmd = wmi_find(body, body_len, PEACH_WMI_TAG_REORDER_QUEUE_SETUP_CMD, &sz);

		assert(cmd && sz == PEACH_WMI_REORDER_QUEUE_SETUP_WORDS * 4u);
		fw->reorder_queues_set++;
		break;
	}

	case PEACH_WMI_CMD_PEER_ASSOC: {
		uint32_t sz = 0u;
		const uint8_t *cmd = wmi_find(body, body_len, PEACH_WMI_TAG_PEER_ASSOC_CMD, &sz);
		uint8_t *ev;

		assert(cmd && sz == PEACH_WMI_PEER_ASSOC_WORDS * 4u);
		fw->peer_assoc_seen = true;
		wmi_begin(&wr, buf, buf_cap, PEACH_WMI_EVT_PEER_ASSOC_CONF);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_PEER_ASSOC_CONF_EVENT, 3u);
		wmi_put(ev, 0u, wmi_get(cmd, 2u));
		memcpy(ev + 4u, cmd, 6u);
		mock_fw_send_wmi(fw, buf, wmi_end(&wr));
		break;
	}

	case PEACH_WMI_CMD_VDEV_INSTALL_KEY: {
		uint32_t sz = 0u, cipher, klen, tx_mic, rx_mic;
		const uint8_t *cmd = wmi_find(body, body_len, PEACH_WMI_TAG_VDEV_INSTALL_KEY_CMD, &sz);
		uint8_t *ev;

		assert(cmd && sz == PEACH_WMI_INSTALL_KEY_WORDS * 4u);
		cipher = wmi_get(cmd, 5u);
		klen = wmi_get(cmd, 20u);
		tx_mic = wmi_get(cmd, 21u);
		rx_mic = wmi_get(cmd, 22u);
		fw->keys_installed++;
		if (cipher == PEACH_WMI_CIPHER_CCMP && klen == 16u && tx_mic == 0u && rx_mic == 0u)
			fw->ccmp_key_ok = true;
		if (cipher == PEACH_WMI_CIPHER_TKIP && klen == 32u && tx_mic == 8u && rx_mic == 8u)
			fw->tkip_key_ok = true;

		wmi_begin(&wr, buf, buf_cap, PEACH_WMI_EVT_VDEV_INSTALL_KEY_COMPLETE);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_VDEV_INSTALL_KEY_COMP_EV, 6u);
		wmi_put(ev, 0u, wmi_get(cmd, 0u));
		wmi_put(ev, 3u, wmi_get(cmd, 3u));
		wmi_put(ev, 5u, 0u);
		mock_fw_send_wmi(fw, buf, wmi_end(&wr));
		break;
	}

	case PEACH_WMI_CMD_MGMT_TX_SEND: {
		uint32_t sz = 0u;
		const uint8_t *cmd = wmi_find(body, body_len, PEACH_WMI_TAG_MGMT_TX_SEND_CMD, &sz);
		uint8_t *ev;

		assert(cmd && sz == PEACH_WMI_MGMT_TX_WORDS * 4u);
		fw->mgmt_tx_count++;
		fw->last_mgmt_tx_len = wmi_get(cmd, 5u);
		fw->last_mgmt_tx_inline_len = wmi_get(cmd, 6u);

		wmi_begin(&wr, buf, buf_cap, PEACH_WMI_EVT_MGMT_TX_COMPLETION);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_MGMT_TX_COMPL_EVENT, 5u);
		wmi_put(ev, 0u, wmi_get(cmd, 1u)); /* desc_id */
		wmi_put(ev, 1u, 0u);               /* status */
		mock_fw_send_wmi(fw, buf, wmi_end(&wr));
		break;
	}

	case PEACH_WMI_CMD_REQUEST_STATS: {
		uint8_t *fixed, *data, *vrec;
		uint32_t pdev_bytes = PEACH_WMI_PDEV_STATS_WORDS * 4u;
		uint32_t vdev_bytes = PEACH_WMI_VDEV_STATS_WORDS * 4u;

		fw->stats_req_count++;
		wmi_begin(&wr, buf, 512u, PEACH_WMI_EVT_UPDATE_STATS);
		fixed = wmi_struct(&wr, PEACH_WMI_TAG_STATS_EVENT, PEACH_WMI_STATS_EVENT_WORDS);
		wmi_put(fixed, 1u, 1u); /* 1 pdev */
		wmi_put(fixed, 2u, 1u); /* 1 vdev */
		data = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_BYTE, pdev_bytes + vdev_bytes);
		wmi_put(data, 0u, (uint32_t)(-92)); /* noise floor */
		vrec = data + pdev_bytes;
		wmi_put(vrec, 0u, 0u);    /* vdev_id */
		wmi_put(vrec, 1u, 38u);   /* beacon_snr */
		wmi_put(vrec, 2u, 35u);   /* data_snr */
		wmi_put(vrec, 3u, 10u);   /* tx_frames[0] */
		wmi_put(vrec, 4u, 20u);   /* tx_frames[1] */
		wmi_put(vrec, 5u, 30u);   /* tx_frames[2] */
		wmi_put(vrec, 6u, 40u);   /* tx_frames[3] -> total 100 */
		wmi_put(vrec, 7u, 250u);  /* rx_frames */
		wmi_put(vrec, 21u, 866700u); /* last_tx_rate */
		mock_fw_send_wmi(fw, buf, wmi_end(&wr));
		break;
	}

	default:
		break;
	}
}

static void
mock_fw_handle_htc(struct mock_fw *fw, uint32_t pipe, const uint8_t *frame, uint32_t len)
{
	uint32_t w0, pay_len;
	uint8_t ep;
	const uint8_t *pay;

	assert(len >= PEACH_HTC_HDR_BYTES);
	w0 = peach_rd32(frame);
	ep = (uint8_t)(w0 & 0xffu);
	pay_len = (w0 >> 16) & 0xffffu;
	assert(pay_len + PEACH_HTC_HDR_BYTES <= len);
	pay = frame + PEACH_HTC_HDR_BYTES;

	if (ep == 0u) {
		uint16_t msg_id = (uint16_t)(peach_rd32(pay) & 0xffffu);

		assert(pipe == PEACH_CE_PIPE_CTRL_OUT);
		if (msg_id == PEACH_HTC_MSG_CONNECT_SERVICE) {
			uint16_t svc = (uint16_t)(peach_rd32(pay) >> 16);
			uint32_t flags = peach_rd32(pay + 4u);
			uint8_t resp[12];
			uint8_t assigned_ep;

			if (svc == PEACH_SVC_HTT_DATA) {
				assert((flags & PEACH_HTC_CONN_FLAG_DIS_CREDIT_FLOW) != 0u);
				assigned_ep = 1u;
				fw->htt_ep = assigned_ep;
				fw->htt_connected = true;
			} else if (svc == PEACH_SVC_WMI_CONTROL) {
				assert((flags & PEACH_HTC_CONN_FLAG_DIS_CREDIT_FLOW) == 0u);
				assert(((flags >> 8) & 0xffu) == 4u);
				assigned_ep = 2u;
				fw->wmi_ep = assigned_ep;
				fw->wmi_connected = true;
			} else {
				assert(0 && "unexpected HTC service");
				return;
			}
			uint32_t max_msg = (svc == PEACH_SVC_WMI_CONTROL)
			    ? (PEACH_CE_WMI_BUF_BYTES - PEACH_HTC_HDR_BYTES) : 2040u;

			peach_wr32(resp + 0u, PEACH_HTC_MSG_CONNECT_SERVICE_RESP | ((uint32_t)svc << 16));
			peach_wr32(resp + 4u, PEACH_HTC_CONN_STATUS_SUCCESS |
			    ((uint32_t)assigned_ep << 8) | (max_msg << 16));
			peach_wr32(resp + 8u, 0u);
			mock_fw_send_htc(fw, PEACH_CE_PIPE_MSG_IN, 0u, resp, sizeof(resp), 0u, 0u);
		} else if (msg_id == PEACH_HTC_MSG_SETUP_COMPLETE_EX) {
			fw->setup_complete_seen = true;
			if (!fw->suppress_service_ready)
				mock_fw_send_wmi_service_ready(fw);
		}
		return;
	}

	if (ep == fw->htt_ep) {
		assert(pipe == PEACH_CE_PIPE_HTT_OUT);
		mock_fw_handle_htt(fw, pay, pay_len);
	} else if (ep == fw->wmi_ep) {
		uint32_t used_credits = (len + 1536u - 1u) / 1536u;

		assert(pipe == PEACH_CE_PIPE_MSG_OUT);
		fw->wmi_credits_held_by_fw += used_credits;
		mock_fw_handle_wmi(fw, pay, pay_len);
		/* Return credit via standalone trailer if no WMI response event already gave it back */
		if (!fw->withhold_credits_once && fw->wmi_credits_held_by_fw > 0u) {
			uint8_t give = (uint8_t)fw->wmi_credits_held_by_fw;
			fw->wmi_credits_held_by_fw = 0u;
			mock_fw_send_htc(fw, PEACH_CE_PIPE_MSG_IN, fw->wmi_ep, NULL, 0u, fw->wmi_ep, give);
		}
	}
}

static void
mock_fw_step(struct mock_fw *fw)
{
	/* Emit deferred SERVICE_AVAILABLE after SERVICE_READY_EXT2 on sleep tick */
	if (fw->svc_avail_pending) {
		fw->svc_avail_pending = false;
		mock_fw_send_wmi_service_available(fw);
	}
	/* If credits were withheld for a credit-exhaustion test, release them on first sleep tick */
	if (fw->withhold_credits_once && fw->wmi_credits_held_by_fw > 0u) {
		uint8_t give = (uint8_t)fw->wmi_credits_held_by_fw;
		fw->wmi_credits_held_by_fw = 0u;
		fw->withhold_credits_once = false;
		mock_fw_send_htc(fw, PEACH_CE_PIPE_MSG_IN, fw->wmi_ep, NULL, 0u, fw->wmi_ep, give);
	}
}

/* ---- test callbacks capture ----------------------------------------------------------------------- */

struct test_cb_state {
	uint32_t mgmt_rx_count;
	int32_t  last_mgmt_rssi;
	uint32_t last_mgmt_freq;
	uint32_t last_mgmt_len;

	uint32_t scan_started;
	uint32_t scan_completed;
	uint32_t last_scan_id;

	uint32_t vdev_start_resps;
	uint32_t vdev_stopped_ev;
	uint32_t peer_assoc_confs;
	uint32_t peer_delete_resps;
	uint32_t key_comps;
	uint32_t mgmt_tx_comps;
	uint32_t last_tx_desc_id;

	uint32_t kickouts;
	uint8_t  kickout_mac[6];
	uint32_t roams;
	uint32_t roam_reason;

	uint32_t stats_count;
	struct peach_wmi_stats_snap last_stats;

	uint32_t peer_map_events;
	struct peach_peer_map_ev peer_evs[8];
};

static void cb_mgmt_rx(void *ctx, const struct peach_mgmt_rx_ev *ev)
{
	struct test_cb_state *s = (struct test_cb_state *)ctx;
	s->mgmt_rx_count++;
	s->last_mgmt_rssi = ev->rssi_dbm;
	s->last_mgmt_freq = ev->freq;
	s->last_mgmt_len = ev->frame_len;
}

static void cb_scan_ev(void *ctx, uint32_t ev_type, uint32_t reason, uint32_t scan_id)
{
	struct test_cb_state *s = (struct test_cb_state *)ctx;
	(void)reason;
	if (ev_type & PEACH_WMI_SCAN_EV_STARTED) s->scan_started++;
	if (ev_type & PEACH_WMI_SCAN_EV_COMPLETED) s->scan_completed++;
	s->last_scan_id = scan_id;
}

static void cb_vdev_start_resp(void *ctx, uint32_t vdev_id, uint32_t status)
{
	struct test_cb_state *s = (struct test_cb_state *)ctx;
	assert(vdev_id == 0u && status == 0u);
	s->vdev_start_resps++;
}

static void cb_vdev_stopped(void *ctx, uint32_t vdev_id)
{
	struct test_cb_state *s = (struct test_cb_state *)ctx;
	assert(vdev_id == 0u);
	s->vdev_stopped_ev++;
}

static void cb_peer_assoc_conf(void *ctx, uint32_t vdev_id, const uint8_t mac[6])
{
	struct test_cb_state *s = (struct test_cb_state *)ctx;
	(void)mac;
	assert(vdev_id == 0u);
	s->peer_assoc_confs++;
}

static void cb_peer_delete_resp(void *ctx, uint32_t vdev_id, const uint8_t mac[6])
{
	struct test_cb_state *s = (struct test_cb_state *)ctx;
	(void)mac;
	assert(vdev_id == 0u);
	s->peer_delete_resps++;
}

static void cb_install_key_comp(void *ctx, uint32_t vdev_id, uint32_t status)
{
	struct test_cb_state *s = (struct test_cb_state *)ctx;
	assert(vdev_id == 0u && status == 0u);
	s->key_comps++;
}

static void cb_mgmt_tx_comp(void *ctx, uint32_t desc_id, uint32_t status)
{
	struct test_cb_state *s = (struct test_cb_state *)ctx;
	assert(status == 0u);
	s->mgmt_tx_comps++;
	s->last_tx_desc_id = desc_id;
}

static void cb_kickout(void *ctx, const uint8_t mac[6])
{
	struct test_cb_state *s = (struct test_cb_state *)ctx;
	s->kickouts++;
	memcpy(s->kickout_mac, mac, 6u);
}

static void cb_roam(void *ctx, uint32_t vdev_id, uint32_t reason)
{
	struct test_cb_state *s = (struct test_cb_state *)ctx;
	assert(vdev_id == 0u);
	s->roams++;
	s->roam_reason = reason;
}

static void cb_vdev_stats(void *ctx, const struct peach_wmi_stats_snap *st)
{
	struct test_cb_state *s = (struct test_cb_state *)ctx;
	s->stats_count++;
	s->last_stats = *st;
}

static void cb_htt_peer(void *ctx, const struct peach_peer_map_ev *ev)
{
	struct test_cb_state *s = (struct test_cb_state *)ctx;
	if (s->peer_map_events < 8u)
		s->peer_evs[s->peer_map_events] = *ev;
	s->peer_map_events++;
}

/* ---- test suite ----------------------------------------------------------------------------------- */

static void
run_full_stack_test(bool use_db2dbm)
{
	struct mock_fw *fw = (struct mock_fw *)calloc(1, sizeof(*fw));
	struct peach_ce_htc *ce = (struct peach_ce_htc *)calloc(1, sizeof(*ce));
	struct peach_htt_rx *htt = (struct peach_htt_rx *)calloc(1, sizeof(*htt));
	struct peach_wmi *wmi = (struct peach_wmi *)calloc(1, sizeof(*wmi));
	struct test_cb_state cbs_st;
	struct peach_io io;
	struct peach_wmi_cbs cbs;
	uint8_t ready_msg[12];

	assert(fw && ce && htt && wmi);
	fw->arena = (uint8_t *)calloc(1, MOCK_ARENA_BYTES);
	assert(fw->arena);
	fw->use_db2dbm = use_db2dbm;
	fw->svc_162_163_290 = use_db2dbm;

	memset(&cbs_st, 0, sizeof(cbs_st));
	memset(&io, 0, sizeof(io));
	io.chip_rd32 = io_chip_rd32;
	io.chip_wr32 = io_chip_wr32;
	io.dma_alloc = io_dma_alloc;
	io.dma_alloc_nc = io_dma_alloc_nc;
	io.dma_clean = io_dma_clean;
	io.dma_inval = io_dma_inval;
	io.now_us = io_now_us;
	io.sleep_ms = io_sleep_ms;
	io.ctx = fw;

	memset(&cbs, 0, sizeof(cbs));
	cbs.on_mgmt_rx = cb_mgmt_rx;
	cbs.on_scan_ev = cb_scan_ev;
	cbs.on_vdev_start_resp = cb_vdev_start_resp;
	cbs.on_vdev_stopped = cb_vdev_stopped;
	cbs.on_peer_assoc_conf = cb_peer_assoc_conf;
	cbs.on_peer_delete_resp = cb_peer_delete_resp;
	cbs.on_install_key_comp = cb_install_key_comp;
	cbs.on_mgmt_tx_comp = cb_mgmt_tx_comp;
	cbs.on_kickout = cb_kickout;
	cbs.on_roam = cb_roam;
	cbs.on_vdev_stats = cb_vdev_stats;
	cbs.ctx = &cbs_st;

	/* 1. CE0..4 init: pre-seed MISC=ENABLE to prove peach_ce_program_ring() pre-clears MISC before BASE_LSB */
	fw->ce_src[0].misc = PEACH_RING_MISC_ENABLE;
	fw->ce_src[3].misc = PEACH_RING_MISC_ENABLE;
	fw->ce_src[4].misc = PEACH_RING_MISC_ENABLE;
	fw->ce_dst[1].misc = PEACH_RING_MISC_ENABLE;
	fw->ce_dst[2].misc = PEACH_RING_MISC_ENABLE;
	fw->ce_status[1].misc = PEACH_RING_MISC_ENABLE;
	fw->ce_status[2].misc = PEACH_RING_MISC_ENABLE;
	assert(peach_ce_init(ce, &io));
	assert(ce->ce_ready);
	assert(fw->ce_src[0].misc_cleared_before_base && fw->ce_src[3].misc_cleared_before_base &&
	    fw->ce_src[4].misc_cleared_before_base);
	assert(fw->ce_dst[1].misc_cleared_before_base && fw->ce_dst[2].misc_cleared_before_base);
	assert(fw->ce_status[1].misc_cleared_before_base && fw->ce_status[2].misc_cleared_before_base);
	assert(fw->ce_src[0].misc == (PEACH_RING_MISC_ENABLE | PEACH_RING_MISC_LOOP_CNT_DIS));
	assert(fw->ce_src[3].misc == (PEACH_RING_MISC_ENABLE | PEACH_RING_MISC_LOOP_CNT_DIS));
	assert(fw->ce_src[4].misc == (PEACH_RING_MISC_ENABLE | PEACH_RING_MISC_LOOP_CNT_DIS));
	assert(fw->ce_dst[1].hp == 30u * PEACH_CE_DST_DESC_WORDS);
	assert(fw->ce_dst[2].hp == 62u * PEACH_CE_DST_DESC_WORDS);
	assert((fw->ce_dst[1].dst_ctrl & PEACH_CE_DST_RING_CTRL_MAX_LEN) == PEACH_CE_BUF_BYTES);
	assert((fw->ce_dst[2].dst_ctrl & PEACH_CE_DST_RING_CTRL_MAX_LEN) == PEACH_CE_WMI_BUF_BYTES);
	assert(fw->ce_status[1].ring_id == PEACH_RING_ID_CE0_DST_STATUS + 1u);
	assert(fw->ce_status[2].ring_id == PEACH_RING_ID_CE0_DST_STATUS + 2u);

	/* 2. HTC connect_all: inject HTC_READY on CE2 EP 0 */
	peach_wr32(ready_msg + 0u, PEACH_HTC_MSG_READY | (4u << 16));
	peach_wr32(ready_msg + 4u, 1536u | (9u << 16));
	peach_wr32(ready_msg + 8u, 2u);
	mock_fw_send_htc(fw, PEACH_CE_PIPE_MSG_IN, 0u, ready_msg, sizeof(ready_msg), 0u, 0u);

	assert(peach_htc_connect_all(ce));
	assert(ce->htc_ready && !ce->setup_sent && !fw->setup_complete_seen);
	assert(ce->htt_ep == 1 && ce->wmi_ep == 2);
	assert(ce->ep[ce->wmi_ep].credit_flow && ce->ep[ce->wmi_ep].credits == 4);
	assert(!ce->ep[ce->htt_ep].credit_flow);
	assert(fw->htt_connected && fw->wmi_connected);

	/* 3. WMI init BEFORE SetupCompleteEx -> bringup_ready */
	assert(peach_wmi_init(wmi, ce, &io, &cbs));
	assert(ce->default_wmi_cb != NULL);
	assert(peach_htc_send_setup_complete(ce));
	assert(ce->setup_sent && fw->setup_complete_seen);
	assert(peach_wmi_bringup_ready(wmi, 3000u));
	assert(wmi->svc_ready_seen && wmi->svc_ready_ext_seen && wmi->svc_ready_ext2_seen && wmi->svc_avail_seen);
	assert(wmi->have_fw_abi);
	assert(wmi->fw_abi_vers[0] == 0x01000000u && wmi->fw_abi_vers[1] == 0x00000699u &&
	    wmi->fw_abi_vers[2] == 0x5f414351u && wmi->fw_abi_vers[3] == 0x00004c4du);
	assert(fw->wmi_init_abi[0] == 0x01000000u && fw->wmi_init_abi[1] == 0x00000699u &&
	    fw->wmi_init_abi[2] == 0x5f414351u && fw->wmi_init_abi[3] == 0x00004c4du &&
	    fw->wmi_init_abi[4] == 0u && fw->wmi_init_abi[5] == 0u);
	assert(PEACH_WMI_SVC_NEW_HTT_MSG_FMT == 176u);
	assert(PEACH_WMI_SVC_PEER_UNMAP_CONF == 182u);
	assert(PEACH_WMI_SVC_DB2DBM == 196u);
	assert(PEACH_WMI_SVC_290 == 365u);
	assert(wmi->svc_new_htt_msg_fmt == use_db2dbm);
	assert(wmi->svc_peer_unmap_conf == use_db2dbm);
	assert(wmi->svc_290 == use_db2dbm);
	assert(wmi->peer_unmap_conf_enabled == use_db2dbm);
	assert(fw->wmi_init_flag1 == (PEACH_WMI_CFG_FLAG1_BASE |
	    (use_db2dbm ? (PEACH_WMI_CFG_FLAG1_NEW_HTT_MSG_FMT | PEACH_WMI_CFG_FLAG1_PEER_UNMAP_CONF) : 0u)));
	assert(fw->wmi_init_flags2 == (PEACH_WMI_CFG_FLAGS2_BASE |
	    (use_db2dbm ? PEACH_WMI_CFG_FLAGS2_SVC290 : 0u)));
	if (use_db2dbm) {
		assert((fw->wmi_init_flag1 & ((1u << 19) | (1u << 20))) == ((1u << 19) | (1u << 20)));
		assert(((fw->wmi_init_flags2 >> 4) & 3u) == 2u);
	}
	assert(wmi->he_supported);
	assert(wmi->db2dbm == use_db2dbm);
	assert(wmi->mem_req_count == 2u && wmi->mem_chunk_count == 2u);
	assert(fw->wmi_init_chunks_seen == 2u);
	assert(fw->wmi_init_chunk_size[0] == 16384u);
	assert(fw->wmi_init_chunk_size[1] == 8192u);
	assert(wmi->ready_seen && wmi->have_mac && wmi->have_extra_mac);
	assert(wmi->mac[0] == 0x02 && wmi->mac[5] == 0x55);
	assert(wmi->extra_mac[5] == 0x56);
	assert(wmi->reg.valid && strcmp(wmi->reg.country, "US") == 0);
	assert(wmi->reg.n_2g == 1u && wmi->reg.n_5g == 2u);
	assert(wmi->reg.r_5g[1].flags == PEACH_WMI_REG_FLAG_RADAR);

	/* 4. HTT 6-ring setup + RX selection + refill/recycle + peer map/unmap v1/v2/v3 */
	assert(peach_htt_init_rings(ce, htt, PEACH_DP_RBM_SW1));
	assert(htt->ready && htt->version_seen && htt->version_major == 3u && htt->version_minor == 2u);
	assert(fw->htt_ver_req_seen && fw->htt_ring_count == 6u);
	assert(fw->nc_max_size <= 65536u);
	assert(*htt->refill_hp == 8191u * 2u);
	assert(*htt->mon_hp[0] == 63u * 2u && *htt->mon_hp[1] == 63u * 2u);
	assert(fw->htt_rings[0].ring_id == PEACH_HTT_RING_HOST1_TO_FW_RXBUF && fw->htt_rings[0].kind == PEACH_HTT_SW_TO_SW);
	assert(fw->htt_rings[1].radio == 1u && fw->htt_rings[2].radio == 2u);
	assert(fw->htt_rings[3].ring_id == PEACH_HTT_RING_RXDMA_NON_MON_DEST && fw->htt_rings[3].entry_words == 8u);

	assert(peach_htt_setup_rx_selection(ce, PEACH_HTT_RX_BUF_BYTES));
	assert(fw->htt_rx_sel_seen_mask == 0x3u && fw->htt_rx_sel_buf_size == PEACH_HTT_RX_BUF_BYTES);

	/* Refill ring full -> rejects; after firmware advances tail -> accepts once, rejects duplicate */
	assert(!peach_htt_refill_post(ce, htt, 0u));
	*htt->refill_tp = 4u * 2u; /* firmware consumed cookies 0..3 */
	assert(peach_htt_refill_post(ce, htt, 0u));
	assert(!peach_htt_refill_post(ce, htt, 0u)); /* duplicate cookie rejected */
	assert(peach_htt_refill_post(ce, htt, 1u));
	{
		uint32_t buf_iova = 0u;
		uint8_t *buf_va = peach_htt_rx_buf_va(htt, 42u, &buf_iova);
		assert(buf_va == htt->buf_pool_va + 42u * PEACH_HTT_RX_BUF_BYTES);
		assert(buf_iova == htt->buf_pool_iova + 42u * PEACH_HTT_RX_BUF_BYTES);
		assert(peach_htt_rx_buf_va(htt, 9999u, NULL) == NULL);
	}
	/* htt_turn recycles monitor status buffers and drains err_dst */
	*htt->mon_tp[0] = 3u * 2u;
	*htt->err_hp = 5u * 8u;
	peach_htt_turn(htt);
	assert(htt->status_recycled == 3u && htt->errors_seen == 5u && *htt->err_tp == 5u * 8u);

	/* HTT T2H PEER_MAP v1/v2/v3 and PEER_UNMAP v1/v2 */
	{
		uint8_t m1[12], m2[16], m3[16], u1[12], u2[12];
		/* PEER_MAP v1 */
		peach_wr32(m1 + 0u, PEACH_HTT_T2H_PEER_MAP | (0u << 8) | (10u << 16));
		peach_wr32(m1 + 4u, 0xddccbbaau);
		peach_wr32(m1 + 8u, 0x0011u | (0x0022u << 16));
		mock_fw_send_htc(fw, PEACH_CE_PIPE_DATA_IN, fw->htt_ep, m1, sizeof(m1), 0u, 0u);
		/* PEER_MAP2 */
		peach_wr32(m2 + 0u, PEACH_HTT_T2H_PEER_MAP2 | (0u << 8) | (11u << 16));
		peach_wr32(m2 + 4u, 0xddccbbaau);
		peach_wr32(m2 + 8u, 0x0012u | (0x0033u << 16));
		peach_wr32(m2 + 12u, 0x0044u);
		mock_fw_send_htc(fw, PEACH_CE_PIPE_DATA_IN, fw->htt_ep, m2, sizeof(m2), 0u, 0u);
		/* PEER_MAP3 (ColorOS layout: w3[15:0]=hw_peer_id, w3[19:16]=cache_set/ast_hash) */
		peach_wr32(m3 + 0u, PEACH_HTT_T2H_PEER_MAP3 | (0u << 8) | (12u << 16));
		peach_wr32(m3 + 4u, 0xddccbbaau);
		peach_wr32(m3 + 8u, 0x0013u);
		peach_wr32(m3 + 12u, 0x0055u | (0x0006u << 16) | 0xabc00000u);
		mock_fw_send_htc(fw, PEACH_CE_PIPE_DATA_IN, fw->htt_ep, m3, sizeof(m3), 0u, 0u);
		/* PEER_UNMAP & PEER_UNMAP2 */
		peach_wr32(u1 + 0u, PEACH_HTT_T2H_PEER_UNMAP | (0u << 8) | (10u << 16));
		peach_wr32(u1 + 4u, 0xddccbbaau);
		peach_wr32(u1 + 8u, 0x0011u);
		mock_fw_send_htc(fw, PEACH_CE_PIPE_DATA_IN, fw->htt_ep, u1, sizeof(u1), 0u, 0u);
		peach_wr32(u2 + 0u, PEACH_HTT_T2H_PEER_UNMAP2 | (0u << 8) | (12u << 16));
		peach_wr32(u2 + 4u, 0xddccbbaau);
		peach_wr32(u2 + 8u, 0x0013u);
		mock_fw_send_htc(fw, PEACH_CE_PIPE_DATA_IN, fw->htt_ep, u2, sizeof(u2), 0u, 0u);

		assert(peach_htc_poll(ce, NULL, cb_htt_peer, &cbs_st) > 0u);
		assert(cbs_st.peer_map_events == 5u);
		assert(cbs_st.peer_evs[0].mapped && cbs_st.peer_evs[0].peer_id == 10u && cbs_st.peer_evs[0].hw_peer_id == 0x22u);
		assert(cbs_st.peer_evs[1].mapped && cbs_st.peer_evs[1].peer_id == 11u && cbs_st.peer_evs[1].hw_peer_id == 0x33u && cbs_st.peer_evs[1].ast_hash == 0x44u);
		assert(cbs_st.peer_evs[2].mapped && cbs_st.peer_evs[2].is_v3 && cbs_st.peer_evs[2].peer_id == 12u &&
		    cbs_st.peer_evs[2].hw_peer_id == 0x55u && cbs_st.peer_evs[2].ast_hash == 0x6u && cbs_st.peer_evs[2].cache_set == 0x6u);
		assert(!cbs_st.peer_evs[3].mapped && cbs_st.peer_evs[3].peer_id == 10u);
		assert(!cbs_st.peer_evs[4].mapped && cbs_st.peer_evs[4].peer_id == 12u);

		/* Verify WMI_PEER_UNMAP_RESPONSE wire encoding (0x601d, tag 0x309 len 0, tag 0x010 len 4) */
		assert(peach_wmi_peer_unmap_response(wmi, 12u));
		assert(fw->peer_unmap_resp_count == 1u && fw->last_peer_unmap_resp_id == 12u);

		/* Verify CE4 256B max_sz rejects oversized HTT H2T payloads (>248B + 8B HTC hdr) */
		{
			uint8_t oversized[PEACH_CE_HTT_BUF_BYTES];
			memset(oversized, 0, sizeof(oversized));
			assert(!peach_htc_send(ce, (uint8_t)ce->htt_ep, oversized,
			    PEACH_CE_HTT_BUF_BYTES - PEACH_HTC_HDR_BYTES + 1u, 100u));
		}
	}

	/* 5. Post-READY radio setup: HW mode DBS, MAC config, PDEV params, chunked (>58) chanlist */
	assert(peach_wmi_set_hw_mode_dbs(wmi, 1000u));
	assert(fw->hw_mode_dbs_seen && wmi->hw_mode_resp_seen && wmi->hw_mode_status == 0u);

	assert(peach_wmi_set_mac_config(wmi));
	assert(fw->mac_config_seen);

	/* Test HTC credit exhaustion + replenishment during pdev params */
	fw->withhold_credits_once = true;
	assert(peach_wmi_set_pdev_params(wmi));
	assert(fw->pdev_param_mask == 0xffu);
	assert(ce->htc_trailers > 0u && ce->htc_credit_reports > 0u);

	{
		struct peach_wmi_channel *chans = (struct peach_wmi_channel *)calloc(65u, sizeof(*chans));
		uint32_t i;

		assert(chans != NULL);
		for (i = 0u; i < 65u; i++) {
			chans[i].freq = 5180u + i * 5u;
			chans[i].mode = PEACH_WMI_MODE_11A;
			chans[i].max_power_dbm = 20u;
		}
		assert(peach_wmi_send_scan_chan_list(wmi, chans, 65u));
		assert(fw->chan_list_cmds == 2u && fw->chan_list_total == 65u && fw->chan_list_append_cmds == 1u);
		free(chans);
	}

	/* Also verify non-extended REG_CHAN_LIST_CC updates regulatory domain and bad status is ignored */
	mock_fw_send_reg_event(fw, false, "GB", PEACH_WMI_REG_STATUS_PASS);
	mock_fw_send_reg_event(fw, false, "XX", 1u); /* failed status must not overwrite GB */
	assert(peach_htc_poll(ce, NULL, NULL, NULL) > 0u);
	assert(strcmp(wmi->reg.country, "GB") == 0);

	/* 6. VDEV create, params, STA PS, passive & active scan + MGMT_RX */
	assert(peach_wmi_vdev_create(wmi, 0u, wmi->mac));
	assert(fw->vdev_created);
	assert(peach_wmi_vdev_set_param(wmi, 0u, PEACH_WMI_VDEV_PARAM_TX_ENCAP_TYPE, PEACH_WMI_TXRX_ETHERNET));
	assert(peach_wmi_vdev_set_param(wmi, 0u, PEACH_WMI_VDEV_PARAM_RX_DECAP_TYPE, PEACH_WMI_TXRX_ETHERNET));
	assert(peach_wmi_sta_ps_param(wmi, 0u, PEACH_WMI_STA_PS_PARAM_INACTIVITY_TIME, 200u));
	assert(peach_wmi_sta_ps_mode(wmi, 0u, PEACH_WMI_STA_PS_OFF));
	assert(fw->vdev_param_count == 2u && fw->sta_ps_param_count == 1u && fw->sta_ps_mode_count == 1u);

	{
		uint16_t freqs[3] = { 2412u, 2437u, 5180u };
		static const uint8_t k_ssid[5] = { 'H', 'a', 'k', 'i', 'W' };

		/* Passive scan */
		assert(peach_wmi_start_scan(wmi, 0u, 100u, freqs, 3u, NULL, 0u, true, 110u, false));
		assert(peach_htc_poll(ce, NULL, NULL, NULL) > 0u);
		assert(fw->last_scan_passive && fw->last_scan_freqs == 3u && fw->last_scan_ssid_len == 0u);
		assert(cbs_st.scan_started == 1u && cbs_st.scan_completed == 1u &&
		    cbs_st.last_scan_id == (PEACH_WMI_SCAN_ID_PREFIX | 100u));
		assert(cbs_st.mgmt_rx_count == 1u && cbs_st.last_mgmt_rssi == -52 && cbs_st.last_mgmt_freq == 5180u);
		assert(wmi->mgmt_rx_dropped == 1u); /* bad-CRC beacon dropped */

		/* Active directed scan */
		assert(peach_wmi_start_scan(wmi, 0u, 101u, freqs, 1u, k_ssid, 5u, false, 40u, false));
		assert(peach_htc_poll(ce, NULL, NULL, NULL) > 0u);
		assert(!fw->last_scan_passive && fw->last_scan_freqs == 1u && fw->last_scan_ssid_len == 5u);
		assert(cbs_st.scan_started == 2u && cbs_st.scan_completed == 2u);
		assert(peach_wmi_stop_scan(wmi, 0u, 101u));
		assert(fw->scan_stopped);
	}

	/* 7. Peer lifecycle, reorder queue setup, VDEV start/up, peer assoc, CCMP & TKIP keys, mgmt TX */
	{
		static const uint8_t k_bssid[6] = { 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x01 };
		struct peach_wmi_channel ch;
		struct peach_wmi_peer_assoc pa;
		struct peach_wmi_key_cfg kc;
		uint8_t ccmp_key[16];
		uint8_t tkip_key[32];
		uint8_t mgmt_frame[96];
		uint32_t i;

		assert(peach_wmi_peer_create(wmi, 0u, k_bssid));
		assert(peach_wmi_peer_set_param(wmi, 0u, k_bssid, PEACH_WMI_PEER_PARAM_DEFAULT_ROUTING, 3u));
		assert(peach_wmi_peer_reorder_queue_setup(wmi, 0u, k_bssid, 0u, 0x41000000ULL, 0u, true, 64u));
		assert(fw->peer_created && fw->peer_params_set == 1u && fw->reorder_queues_set == 1u);

		memset(&ch, 0, sizeof(ch));
		ch.freq = 5180u;
		ch.center_freq1 = 5210u;
		ch.mode = PEACH_WMI_MODE_11AC_VHT80;
		ch.allow_ht = true;
		ch.allow_vht = true;
		ch.max_power_dbm = 23u;
		assert(peach_wmi_vdev_start(wmi, 0u, &ch, 100u, 1u, true));
		assert(peach_htc_poll(ce, NULL, NULL, NULL) > 0u);
		assert(fw->vdev_started && cbs_st.vdev_start_resps == 1u);

		memset(mgmt_frame, 0x5a, sizeof(mgmt_frame));
		assert(peach_wmi_mgmt_tx(wmi, 0u, 0x42u, 5180u, 0x41010000ULL, mgmt_frame, sizeof(mgmt_frame)));
		assert(peach_htc_poll(ce, NULL, NULL, NULL) > 0u);
		assert(fw->mgmt_tx_count == 1u && fw->last_mgmt_tx_len == 96u && fw->last_mgmt_tx_inline_len == 64u);
		assert(cbs_st.mgmt_tx_comps == 1u && cbs_st.last_tx_desc_id == 0x42u);

		memset(&pa, 0, sizeof(pa));
		pa.vdev_id = 0u;
		memcpy(pa.bssid, k_bssid, 6u);
		pa.aid = 7u;
		pa.cap_info = 0x0411u;
		pa.listen_interval = 10u;
		pa.peer_flags = PEACH_WMI_PEER_FLAG_QOS | PEACH_WMI_PEER_FLAG_HT | PEACH_WMI_PEER_FLAG_VHT |
		    PEACH_WMI_PEER_FLAG_NEED_PTK_4WAY;
		pa.phymode = PEACH_WMI_MODE_11AC_VHT80;
		pa.nss = 2u;
		pa.legacy_rate_count = 8u;
		pa.ht_rate_count = 16u;
		pa.rx_mcs_set = 0xfffaU;
		pa.tx_mcs_set = 0xfffaU;
		pa.new_assoc = true;
		assert(peach_wmi_peer_assoc(wmi, &pa));
		assert(peach_htc_poll(ce, NULL, NULL, NULL) > 0u);
		assert(fw->peer_assoc_seen && cbs_st.peer_assoc_confs == 1u);

		assert(peach_wmi_vdev_up(wmi, 0u, 7u, k_bssid));
		assert(fw->vdev_up);

		/* CCMP PTK + TKIP GTK install + verify tx_buf scrubbed */
		memset(ccmp_key, 0xa5, sizeof(ccmp_key));
		memset(&kc, 0, sizeof(kc));
		kc.vdev_id = 0u;
		memcpy(kc.peer_mac, k_bssid, 6u);
		kc.key_idx = 0u;
		kc.pairwise = true;
		kc.cipher = PEACH_WMI_CIPHER_CCMP;
		kc.key = ccmp_key;
		kc.key_len = sizeof(ccmp_key);
		assert(peach_wmi_install_key(wmi, &kc));
		for (i = 0u; i < sizeof(wmi->tx_buf); i++)
			assert(wmi->tx_buf[i] == 0u);

		memset(tkip_key, 0x3c, sizeof(tkip_key));
		kc.key_idx = 1u;
		kc.pairwise = false;
		kc.cipher = PEACH_WMI_CIPHER_TKIP;
		kc.key = tkip_key;
		kc.key_len = sizeof(tkip_key);
		kc.rsc = 0x112233445566ULL;
		assert(peach_wmi_install_key(wmi, &kc));
		assert(peach_htc_poll(ce, NULL, NULL, NULL) > 0u);
		assert(fw->keys_installed == 2u && fw->ccmp_key_ok && fw->tkip_key_ok && cbs_st.key_comps == 2u);

		assert(peach_wmi_peer_set_param(wmi, 0u, k_bssid, PEACH_WMI_PEER_PARAM_AUTHORIZE, 1u));
		assert(fw->peer_params_set == 2u);

		/* 8. Stats, kickout, roam */
		assert(peach_wmi_request_stats(wmi, PEACH_WMI_STATS_PDEV | PEACH_WMI_STATS_VDEV, 0u));
		assert(peach_htc_poll(ce, NULL, NULL, NULL) > 0u);
		assert(cbs_st.stats_count == 1u);
		assert(cbs_st.last_stats.valid && cbs_st.last_stats.beacon_snr == 38 && cbs_st.last_stats.data_snr == 35);
		assert(cbs_st.last_stats.noise_floor == -92 && cbs_st.last_stats.rssi_dbm == -54 && cbs_st.last_stats.tx_frames == 100u);
		assert(cbs_st.last_stats.rx_frames == 250u && cbs_st.last_stats.last_tx_rate == 866700u);

		/* Inject KICKOUT and ROAM events */
		{
			uint8_t evbuf[64];
			struct peach_wmi_writer wr;
			uint8_t *ev;

			wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_PEER_STA_KICKOUT);
			ev = wmi_struct(&wr, PEACH_WMI_TAG_PEER_STA_KICKOUT_EVENT, 4u);
			memcpy(ev, k_bssid, 6u);
			wmi_put(ev, 2u, 1u);
			mock_fw_send_wmi(fw, evbuf, wmi_end(&wr));

			wmi_begin(&wr, evbuf, sizeof(evbuf), PEACH_WMI_EVT_ROAM);
			ev = wmi_struct(&wr, PEACH_WMI_TAG_ROAM_EVENT, 3u);
			wmi_put(ev, 0u, 0u);
			wmi_put(ev, 1u, PEACH_WMI_ROAM_REASON_BEACON_MISS);
			mock_fw_send_wmi(fw, evbuf, wmi_end(&wr));

			assert(peach_htc_poll(ce, NULL, NULL, NULL) > 0u);
			assert(cbs_st.kickouts == 1u && memcmp(cbs_st.kickout_mac, k_bssid, 6u) == 0);
			assert(cbs_st.roams == 1u && cbs_st.roam_reason == PEACH_WMI_ROAM_REASON_BEACON_MISS);
		}

		/* 9. Teardown: peer delete, vdev down/stop/delete, CE stop */
		assert(peach_wmi_peer_delete(wmi, 0u, k_bssid));
		assert(peach_wmi_vdev_down(wmi, 0u));
		assert(peach_wmi_vdev_stop(wmi, 0u));
		assert(peach_wmi_vdev_delete(wmi, 0u));
		assert(peach_htc_poll(ce, NULL, NULL, NULL) > 0u);
		assert(fw->peer_deleted && cbs_st.peer_delete_resps == 1u);
		assert(fw->vdev_down && fw->vdev_stopped && cbs_st.vdev_stopped_ev == 1u && fw->vdev_deleted);
	}

	peach_ce_stop(ce);
	assert(!ce->ce_ready);
	assert(fw->ce_src[0].misc == 0u && fw->ce_src[3].misc == 0u && fw->ce_src[4].misc == 0u);
	assert(fw->ce_dst[1].misc == 0u && fw->ce_dst[2].misc == 0u);
	assert(fw->ce_status[1].misc == 0u && fw->ce_status[2].misc == 0u);

	printf("peach_wmi_test (db2dbm=%d): PASS (nc_allocs=%u max_nc=%uB clean=%u inval=%u wmi_tx=%u wmi_rx=%u)\n",
	    use_db2dbm ? 1 : 0, fw->nc_alloc_count, fw->nc_max_size,
	    fw->dma_clean_calls, fw->dma_inval_calls, wmi->tx_cmds, wmi->rx_events);

	free(fw->arena);
	free(fw);
	free(ce);
	free(htt);
	free(wmi);
}

static void
test_hang_audit_fixes(void)
{
	struct mock_fw *fw = (struct mock_fw *)calloc(1, sizeof(*fw));
	struct peach_ce_htc *ce = (struct peach_ce_htc *)calloc(1, sizeof(*ce));
	struct peach_wmi *wmi = (struct peach_wmi *)calloc(1, sizeof(*wmi));
	struct test_cb_state cbs_st;
	struct peach_io io;
	struct peach_wmi_cbs cbs;
	uint8_t ready_msg[12];
	uint8_t *buf = (uint8_t *)calloc(1u, 512u);
	struct peach_wmi_writer wr;

	assert(fw && ce && wmi && buf);
	fw->arena = (uint8_t *)calloc(1, MOCK_ARENA_BYTES);
	assert(fw->arena);
	memset(&cbs_st, 0, sizeof(cbs_st));
	memset(&io, 0, sizeof(io));
	io.chip_rd32 = io_chip_rd32;
	io.chip_wr32 = io_chip_wr32;
	io.dma_alloc = io_dma_alloc;
	io.dma_alloc_nc = io_dma_alloc_nc;
	io.dma_clean = io_dma_clean;
	io.dma_inval = io_dma_inval;
	io.now_us = io_now_us;
	io.sleep_ms = io_sleep_ms;
	io.ctx = fw;

	memset(&cbs, 0, sizeof(cbs));
	cbs.on_vdev_stats = cb_vdev_stats;
	cbs.ctx = &cbs_st;

	assert(peach_ce_init(ce, &io));
	peach_wr32(ready_msg + 0u, PEACH_HTC_MSG_READY | (4u << 16));
	peach_wr32(ready_msg + 4u, 1536u | (9u << 16));
	peach_wr32(ready_msg + 8u, 2u);
	mock_fw_send_htc(fw, PEACH_CE_PIPE_MSG_IN, 0u, ready_msg, sizeof(ready_msg), 0u, 0u);
	assert(peach_htc_connect_all(ce));
	assert(peach_wmi_init(wmi, ce, &io, &cbs));

	/* FIX #5: Continuous fwlog/debug event stream (> 64 events) must not hang peach_wmi_bringup_ready() */
	fw->flood_debug_events_left = 200u;
	assert(peach_wmi_bringup_ready(wmi, 3000u));
	assert(wmi->ready_seen);
	assert(fw->flood_debug_events_left > 0u); /* Broke out at 64-iteration cap instead of draining all 200 */
	fw->flood_debug_events_left = 0u;

	/* FIX #6a: wmi_handle_update_stats() guards uint32_t multiply overflow on pdevs */
	{
		uint8_t *fixed, *data;
		uint32_t vdev_bytes = PEACH_WMI_VDEV_STATS_WORDS * 4u;

		wmi_begin(&wr, buf, 512u, PEACH_WMI_EVT_UPDATE_STATS);
		fixed = wmi_struct(&wr, PEACH_WMI_TAG_STATS_EVENT, PEACH_WMI_STATS_EVENT_WORDS);
		/* 0x04000000u * (64 * 4) = 0x100000000ULL -> would wrap to 0 in uint32_t! */
		wmi_put(fixed, 1u, 0x04000000u);
		wmi_put(fixed, 2u, 1u);
		data = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_BYTE, vdev_bytes);
		assert(data != NULL);
		peach_wmi_rx_event(wmi, buf, wmi_end(&wr));
		assert(cbs_st.stats_count == 0u);
	}

	/* FIX #6b: wmi_handle_reg_chan_list() guards uint32_t wrap on n2g + n5g */
	{
		uint8_t *ev, *arr;
		uint32_t stride = 4u + PEACH_WMI_REG_RULE_WORDS * 4u;

		memset(&wmi->reg, 0, sizeof(wmi->reg));
		wmi_begin(&wr, buf, 512u, PEACH_WMI_EVT_REG_CHAN_LIST_CC);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_REG_CHAN_LIST_CC_EVENT, PEACH_WMI_REG_EVENT_WORDS);
		wmi_put(ev, 0u, PEACH_WMI_REG_STATUS_PASS);
		wmi_put(ev, 2u, (uint32_t)'U' | ((uint32_t)'S' << 8));
		wmi_put(ev, 7u, 0x3u);
		wmi_put(ev, 12u, 0xffffffffu); /* n2g + n5g wraps to 0u in uint32_t! */
		wmi_put(ev, 13u, 1u);
		arr = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, stride);
		peach_wr32(arr, (PEACH_WMI_REG_RULE_WORDS * 4u) | ((uint32_t)PEACH_WMI_TAG_REG_RULE << 16));
		wmi_put(arr + 4u, 0u, 2402u | (2472u << 16));
		wmi_put(arr + 4u, 1u, 40u | (30u << 16));
		wmi_put(arr + 4u, 2u, 0u);
		peach_wmi_rx_event(wmi, buf, wmi_end(&wr));
		assert(wmi->reg.valid && wmi->reg.n_2g == 1u && wmi->reg.r_2g[0].start_freq == 2402u);
	}

	peach_ce_stop(ce);
	printf("peach_wmi_test (hang_audit_fixes): PASS\n");
	free(buf);
	free(fw->arena);
	free(fw);
	free(ce);
	free(wmi);
}

static void
test_stage5_fixes_ce_mem_chain_race(void)
{
	struct mock_fw *fw = (struct mock_fw *)calloc(1, sizeof(*fw));
	struct peach_ce_htc *ce = (struct peach_ce_htc *)calloc(1, sizeof(*ce));
	struct peach_wmi *wmi = (struct peach_wmi *)calloc(1, sizeof(*wmi));
	struct peach_io io;
	uint8_t ready_msg[12];

	assert(fw && ce && wmi);
	fw->arena = (uint8_t *)calloc(1, MOCK_ARENA_BYTES);
	assert(fw->arena);

	memset(&io, 0, sizeof(io));
	io.chip_rd32 = io_chip_rd32;
	io.chip_wr32 = io_chip_wr32;
	io.dma_alloc = io_dma_alloc;
	io.dma_alloc_nc = io_dma_alloc_nc;
	io.dma_clean = io_dma_clean;
	io.dma_inval = io_dma_inval;
	io.now_us = io_now_us;
	io.sleep_ms = io_sleep_ms;
	io.ctx = fw;

	/* Enable >2048 B SERVICE_READY, all num_unit_info bits (0,1,2,3), and bogus ev[29] */
	fw->large_service_ready = true;
	fw->all_mem_req_bits = true;
	fw->bogus_chain_mask = 0xdeadbeefu;

	assert(peach_ce_init(ce, &io));
	assert(fw->nc_max_size <= 65536u);
	assert((fw->ce_dst[2].dst_ctrl & PEACH_CE_DST_RING_CTRL_MAX_LEN) == PEACH_CE_WMI_BUF_BYTES);
	assert(ce->pipes[PEACH_CE_PIPE_MSG_IN].rx[0].bytes == PEACH_CE_WMI_BUF_BYTES);
	assert(ce->tx[0].bytes == PEACH_CE_WMI_BUF_BYTES);

	peach_wr32(ready_msg + 0u, PEACH_HTC_MSG_READY | (4u << 16));
	peach_wr32(ready_msg + 4u, 1536u | (9u << 16));
	peach_wr32(ready_msg + 8u, 2u);
	mock_fw_send_htc(fw, PEACH_CE_PIPE_MSG_IN, 0u, ready_msg, sizeof(ready_msg), 0u, 0u);

	/* Race elimination: connect_all must NOT transmit SETUP_COMPLETE_EX yet */
	assert(peach_htc_connect_all(ce));
	assert(!ce->setup_sent && !fw->setup_complete_seen);
	assert(ce->default_wmi_cb == NULL);

	/* Register WMI callback BEFORE sending SETUP_COMPLETE_EX */
	assert(peach_wmi_init(wmi, ce, &io, NULL));
	assert(ce->default_wmi_cb != NULL);

	/* Transmit SETUP_COMPLETE_EX: firmware synchronously emits ~2800B SERVICE_READY on CE2 */
	assert(peach_htc_send_setup_complete(ce));
	assert(ce->setup_sent && fw->setup_complete_seen);

	/* Immediately pump HTC before bringup_ready: early SERVICE_READY MUST be captured, not dropped */
	assert(peach_htc_poll(ce, NULL, NULL, NULL) > 0u);
	assert(wmi->svc_ready_seen);
	assert(ce->htc_bad == 0u && ce->ce_dropped == 0u);

	/* Finish bringup_ready */
	assert(peach_wmi_bringup_ready(wmi, 3000u));
	assert(wmi->ready_seen && wmi->ready_status == 0u);
	assert(ce->htc_bad == 0u && ce->ce_dropped == 0u);

	/* Verify num_unit_info bits 0, 1, 2, 3 decoding and 20-byte chunk stride */
	assert(wmi->mem_req_count == 5u && wmi->mem_chunk_count == 5u);
	assert(fw->wmi_init_chunks_seen == 5u);
	assert(fw->wmi_init_chunk_req_id[0] == 10u && fw->wmi_init_chunk_size[0] == PEACH_WMI_CFG_NUM_PEERS * 256u);
	assert(fw->wmi_init_chunk_req_id[1] == 11u && fw->wmi_init_chunk_size[1] == (PEACH_WMI_CFG_NUM_VDEVS + 1u) * 512u);
	assert(fw->wmi_init_chunk_req_id[2] == 12u && fw->wmi_init_chunk_size[2] == (PEACH_WMI_CFG_NUM_PEERS + 1u) * 128u);
	assert(fw->wmi_init_chunk_req_id[3] == 13u && fw->wmi_init_chunk_size[3] == 1u * 1024u);
	assert(fw->wmi_init_chunk_req_id[4] == 14u && fw->wmi_init_chunk_size[4] == 3u * 1024u);
	for (uint32_t i = 0u; i < 5u; i++)
		assert(fw->wmi_init_chunk_ptr_hi[i] == 0u);

	/* Verify wmi_chain_mask() ignored bogus ev[29] and computed (1u << rf_chains) - 1u */
	assert(wmi->chain_mask == 0xdeadbeefu);
	assert(wmi->rf_chains == 2u);
	assert(wmi_chain_mask(wmi) == 0x3u);
	assert(fw->wmi_init_tx_chain_mask == 0x3u && fw->wmi_init_rx_chain_mask == 0x3u);
	wmi->rf_chains = 4u;
	assert(wmi_chain_mask(wmi) == 0xfu);
	wmi->rf_chains = 0u;
	assert(wmi_chain_mask(wmi) == 0x3u);
	wmi->rf_chains = 2u;

	/* Verify 0-chunk WMI_INIT_CMDID exact 392B (388B TLV payload) & 64-bit iova ptr_hi encoding */
	{
		uint32_t init_len, asz = 0u;
		const uint8_t *arr;
		const uint8_t *sub;
		uint32_t left;
		struct peach_wmi_tlv item;

		wmi->mem_chunk_count = 0u;
		init_len = wmi_build_init(wmi);
		assert(init_len == 392u);
		assert(peach_rd32(wmi->tx_buf + 4u + 32u) == 0x004b015cu);

		wmi->mem_chunk_count = 1u;
		wmi->mem_chunks[0].req_id = 77u;
		wmi->mem_chunks[0].iova = 0x123456789abcdef0ULL;
		wmi->mem_chunks[0].size = 4096u;
		init_len = wmi_build_init(wmi);
		assert(init_len == 412u);
		arr = wmi_find(wmi->tx_buf + 4u, init_len - 4u, PEACH_WMI_TAG_ARRAY_STRUCT, &asz);
		assert(arr != NULL && asz == 20u);
		sub = arr;
		left = asz;
		assert(wmi_next(&sub, &left, &item));
		assert(item.tag == PEACH_WMI_TAG_HOST_MEMORY_CHUNK && item.len == 16u);
		assert(wmi_get(item.val, 0u) == 77u);
		assert(wmi_get(item.val, 1u) == 0x9abcdef0u);
		assert(wmi_get(item.val, 2u) == 4096u);
		assert(wmi_get(item.val, 3u) == 0x12345678u);
	}

	/* Verify CE3 TX accepts >2048 B WMI message (2600 B) and rejects >3512 B */
	{
		uint8_t *big_cmd = (uint8_t *)calloc(1u, PEACH_CE_WMI_BUF_BYTES);
		assert(big_cmd != NULL);
		peach_wr32(big_cmd, 0x1f001u);
		assert(peach_htc_send(ce, (uint8_t)ce->wmi_ep, big_cmd, 2600u, 1000u));
		assert(fw->last_wmi_cmd_id == 0x1f001u && fw->last_wmi_cmd_len == 2600u);
		assert(!peach_htc_send(ce, (uint8_t)ce->wmi_ep, big_cmd, PEACH_CE_WMI_BUF_BYTES, 1000u));
		free(big_cmd);
	}

	/* Verify out-of-range host mem chunk returns false instead of silently skipping */
	wmi->mem_req_count = 1u;
	wmi->mem_reqs[0].req_id = 99u;
	wmi->mem_reqs[0].unit_size = 0u;
	wmi->mem_reqs[0].num_unit_info = 0u;
	wmi->mem_reqs[0].num_units = 1u;
	assert(!wmi_alloc_host_mem_chunks(wmi));
	wmi->mem_reqs[0].unit_size = 0x05000000u; /* > 64 MiB limit */
	assert(!wmi_alloc_host_mem_chunks(wmi));

	peach_ce_stop(ce);
	printf("peach_wmi_test (stage5_ce_mem_chain_race): PASS\n");
	free(fw->arena);
	free(fw);
	free(ce);
	free(wmi);
}

static void
test_stage5_bringup_steps(void)
{
	/* Verify bringup_step reporting across failure modes: step 1, 3, 5, 6 */
	for (uint32_t mode = 0u; mode < 4u; mode++) {
		struct mock_fw *fw = (struct mock_fw *)calloc(1, sizeof(*fw));
		struct peach_ce_htc *ce = (struct peach_ce_htc *)calloc(1, sizeof(*ce));
		struct peach_wmi *wmi = (struct peach_wmi *)calloc(1, sizeof(*wmi));
		struct peach_io io;
		uint8_t ready_msg[12];

		assert(fw && ce && wmi);
		fw->arena = (uint8_t *)calloc(1, MOCK_ARENA_BYTES);
		assert(fw->arena);

		memset(&io, 0, sizeof(io));
		io.chip_rd32 = io_chip_rd32;
		io.chip_wr32 = io_chip_wr32;
		io.dma_alloc = io_dma_alloc;
		io.dma_alloc_nc = io_dma_alloc_nc;
		io.dma_clean = io_dma_clean;
		io.dma_inval = io_dma_inval;
		io.now_us = io_now_us;
		io.sleep_ms = io_sleep_ms;
		io.ctx = fw;

		if (mode == 0u) fw->suppress_service_ready = true;
		if (mode == 2u) fw->suppress_ready = true;
		if (mode == 3u) fw->ready_status_override = 7u;

		assert(peach_ce_init(ce, &io));
		peach_wr32(ready_msg + 0u, PEACH_HTC_MSG_READY | (4u << 16));
		peach_wr32(ready_msg + 4u, 1536u | (9u << 16));
		peach_wr32(ready_msg + 8u, 2u);
		mock_fw_send_htc(fw, PEACH_CE_PIPE_MSG_IN, 0u, ready_msg, sizeof(ready_msg), 0u, 0u);
		assert(peach_htc_connect_all(ce));
		assert(peach_wmi_init(wmi, ce, &io, NULL));

		if (mode == 1u) {
			/* Pre-populate an invalid mem req after SVC_READY/EXT2 to fail at step 3 */
			assert(peach_htc_send_setup_complete(ce));
			assert(peach_htc_poll(ce, NULL, NULL, NULL) > 0u);
			assert(wmi->svc_ready_seen && wmi->svc_ready_ext2_seen);
			wmi->mem_req_count = 1u;
			wmi->mem_reqs[0].unit_size = 0u;
		}

		assert(!peach_wmi_bringup_ready(wmi, 50u));
		if (mode == 0u) {
			assert(wmi->bringup_step == 1u);
			assert(!wmi->svc_ready_seen);
		} else if (mode == 1u) {
			assert(wmi->bringup_step == 3u);
		} else if (mode == 2u) {
			assert(wmi->bringup_step == 5u);
			assert(wmi->svc_ready_seen && !wmi->ready_seen);
			assert(wmi->last_evt_id == PEACH_WMI_EVT_SERVICE_READY_EXT2);
		} else if (mode == 3u) {
			assert(wmi->bringup_step == 6u);
			assert(wmi->ready_seen && wmi->ready_status == 7u);
			assert(wmi->last_evt_id == PEACH_WMI_EVT_REG_CHAN_LIST_CC_EXT ||
			    wmi->last_evt_id == PEACH_WMI_EVT_READY);
		}

		peach_ce_stop(ce);
		free(fw->arena);
		free(fw);
		free(ce);
		free(wmi);
	}
	printf("peach_wmi_test (stage5_bringup_steps): PASS\n");
}

static void
test_wire_svc_bits_and_avail_after_ext2(void)
{
	struct mock_fw *fw = (struct mock_fw *)calloc(1, sizeof(*fw));
	struct peach_ce_htc *ce = (struct peach_ce_htc *)calloc(1, sizeof(*ce));
	struct peach_wmi *wmi = (struct peach_wmi *)calloc(1, sizeof(*wmi));
	struct peach_io io;
	uint8_t ready_msg[12];

	assert(fw && ce && wmi);
	fw->arena = (uint8_t *)calloc(1, MOCK_ARENA_BYTES);
	assert(fw->arena);

	memset(&io, 0, sizeof(io));
	io.chip_rd32 = io_chip_rd32;
	io.chip_wr32 = io_chip_wr32;
	io.dma_alloc = io_dma_alloc;
	io.dma_alloc_nc = io_dma_alloc_nc;
	io.dma_clean = io_dma_clean;
	io.dma_inval = io_dma_inval;
	io.now_us = io_now_us;
	io.sleep_ms = io_sleep_ms;
	io.ctx = fw;

	/* Wire bits 176, 182, 196, 365 with seg_off=128, delivered AFTER SERVICE_READY_EXT2 */
	fw->use_db2dbm = true;
	fw->svc_162_163_290 = true;
	fw->delay_svc_avail_after_ext2 = true;

	assert(peach_ce_init(ce, &io));
	peach_wr32(ready_msg + 0u, PEACH_HTC_MSG_READY | (4u << 16));
	peach_wr32(ready_msg + 4u, 1536u | (9u << 16));
	peach_wr32(ready_msg + 8u, 2u);
	mock_fw_send_htc(fw, PEACH_CE_PIPE_MSG_IN, 0u, ready_msg, sizeof(ready_msg), 0u, 0u);
	assert(peach_htc_connect_all(ce));
	assert(peach_wmi_init(wmi, ce, &io, NULL));
	assert(peach_htc_send_setup_complete(ce));

	/* First poll drains SERVICE_READY + EXT + EXT2, while SERVICE_AVAILABLE is still pending */
	assert(peach_htc_poll(ce, NULL, NULL, NULL) > 0u);
	assert(wmi->svc_ready_seen && wmi->svc_ready_ext2_seen && !wmi->svc_avail_seen);

	/* Step 2 MUST wait for SERVICE_AVAILABLE before building/sending WMI_INIT */
	assert(peach_wmi_bringup_ready(wmi, 3000u));
	assert(wmi->svc_ready_ext2_seen && wmi->svc_avail_seen);
	assert(wmi->db2dbm && wmi->svc_new_htt_msg_fmt && wmi->svc_peer_unmap_conf && wmi->svc_290);
	assert((fw->wmi_init_flag1 & (1u << 19)) != 0u);
	assert((fw->wmi_init_flag1 & (1u << 20)) != 0u);
	assert(((fw->wmi_init_flags2 >> 4) & 3u) == 2u);

	peach_ce_stop(ce);
	printf("peach_wmi_test (wire_svc_bits_and_avail_after_ext2): PASS\n");
	free(fw->arena);
	free(fw);
	free(ce);
	free(wmi);
}

static void
test_mgmt_rx_rssi_sign_conversion(void)
{
	struct peach_wmi *wmi = (struct peach_wmi *)calloc(1u, sizeof(*wmi));
	uint8_t *buf = (uint8_t *)calloc(1u, 256u);
	struct test_cb_state cbs_st;
	struct peach_wmi_writer wr;
	uint8_t *hdr, *fb;
	static const uint8_t k_frame[24] = { 0x80, 0x00 };
	struct {
		bool    db2dbm;
		int32_t snr;
		int32_t want_rssi;
	} cases[3] = {
		{ true,   55, -40 }, /* db2dbm=true  + positive SNR (+55) -> -40 dBm */
		{ true,  -48, -48 }, /* db2dbm=true  + negative dBm (-48) -> -48 dBm */
		{ false,  55, -40 }, /* db2dbm=false + positive SNR (+55) -> -40 dBm */
	};

	assert(wmi != NULL && buf != NULL);
	memset(&cbs_st, 0, sizeof(cbs_st));
	wmi->cbs.on_mgmt_rx = cb_mgmt_rx;
	wmi->cbs.ctx = &cbs_st;

	for (uint32_t i = 0u; i < 3u; i++) {
		wmi->db2dbm = cases[i].db2dbm;
		wmi_begin(&wr, buf, 256u, PEACH_WMI_EVT_MGMT_RX);
		hdr = wmi_struct(&wr, PEACH_WMI_TAG_MGMT_RX_HDR, 17u);
		wmi_put(hdr, 0u, 36u);
		wmi_put(hdr, 1u, (uint32_t)cases[i].snr);
		wmi_put(hdr, 4u, (uint32_t)sizeof(k_frame));
		wmi_put(hdr, 5u, 0u);
		wmi_put(hdr, 16u, 5180u);
		fb = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_BYTE, (uint32_t)sizeof(k_frame));
		memcpy(fb, k_frame, sizeof(k_frame));

		peach_wmi_rx_event(wmi, buf, wmi_end(&wr));
		assert(cbs_st.mgmt_rx_count == i + 1u);
		assert(cbs_st.last_mgmt_rssi == cases[i].want_rssi);
		assert(cbs_st.last_mgmt_freq == 5180u);
		assert(cbs_st.last_mgmt_len == sizeof(k_frame));
	}

	printf("peach_wmi_test (mgmt_rx_rssi_sign_conversion): PASS\n");
	free(buf);
	free(wmi);
}

static void
test_update_stats_db2dbm(void)
{
	struct peach_wmi *wmi = (struct peach_wmi *)calloc(1u, sizeof(*wmi));
	uint8_t *buf = (uint8_t *)calloc(1u, 1024u);
	struct test_cb_state cbs_st;
	struct peach_wmi_writer wr;
	uint8_t *ev, *blob, *pdev_s, *vdev_s;
	uint32_t total_bytes = (PEACH_WMI_PDEV_STATS_WORDS + PEACH_WMI_VDEV_STATS_WORDS) * 4u;
	struct {
		bool    db2dbm;
		int32_t nf;
		int32_t bcn;
		int32_t dat;
		int32_t want_rssi;
	} cases[5] = {
		{ true,  -95, -51, -54, -51 }, /* db2dbm + negative beacon_snr -> direct dBm (not -146!) */
		{ true,  -95,   0, -54, -54 }, /* db2dbm + beacon_snr==0 + negative data_snr -> direct dBm */
		{ true,  -95,  44,  41, -51 }, /* db2dbm + positive SNR -> noise + snr */
		{ false, -92,  38,  35, -54 }, /* !db2dbm + positive SNR -> noise + snr */
		{ true,    0, -49,   0, -49 }, /* zero pdev noise_floor keeps default -95, direct dBm */
	};

	assert(wmi != NULL && buf != NULL);
	memset(&cbs_st, 0, sizeof(cbs_st));
	wmi->cbs.on_vdev_stats = cb_vdev_stats;
	wmi->cbs.ctx = &cbs_st;

	for (uint32_t i = 0u; i < 5u; i++) {
		wmi->db2dbm = cases[i].db2dbm;
		wmi->last_noise_floor = PEACH_WMI_NOISE_FLOOR_DBM;
		wmi_begin(&wr, buf, 1024u, PEACH_WMI_EVT_UPDATE_STATS);
		ev = wmi_struct(&wr, PEACH_WMI_TAG_STATS_EVENT, PEACH_WMI_STATS_EVENT_WORDS);
		wmi_put(ev, 1u, 1u);
		wmi_put(ev, 2u, 1u);
		blob = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_BYTE, total_bytes);
		pdev_s = blob;
		vdev_s = blob + PEACH_WMI_PDEV_STATS_WORDS * 4u;
		wmi_put(pdev_s, 0u, (uint32_t)cases[i].nf);
		wmi_put(vdev_s, 1u, (uint32_t)cases[i].bcn);
		wmi_put(vdev_s, 2u, (uint32_t)cases[i].dat);

		peach_wmi_rx_event(wmi, buf, wmi_end(&wr));
		assert(cbs_st.stats_count == i + 1u);
		assert(cbs_st.last_stats.valid);
		assert(cbs_st.last_stats.rssi_dbm == cases[i].want_rssi);
	}

	printf("peach_wmi_test (update_stats_db2dbm): PASS\n");
	free(buf);
	free(wmi);
}

static void
test_coloros_wire_abi(void)
{
	struct mock_fw *fw = (struct mock_fw *)calloc(1u, sizeof(*fw));
	struct peach_ce_htc *ce = (struct peach_ce_htc *)calloc(1u, sizeof(*ce));
	struct peach_wmi *wmi = (struct peach_wmi *)calloc(1u, sizeof(*wmi));
	struct peach_io io;
	uint8_t ready_msg[12];
	static const uint8_t k_bssid[6] = { 0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc };
	static const uint16_t k_freqs[2] = { 2412u, 5180u };
	static const uint8_t k_ssid[4] = { 'T', 'e', 's', 't' };
	struct peach_wmi_tlv tlv;
	const uint8_t *cur;
	uint32_t left;

	assert(fw && ce && wmi);
	fw->arena = (uint8_t *)calloc(1u, MOCK_ARENA_BYTES);
	assert(fw->arena);

	memset(&io, 0, sizeof(io));
	io.chip_rd32 = io_chip_rd32;
	io.chip_wr32 = io_chip_wr32;
	io.dma_alloc = io_dma_alloc;
	io.dma_alloc_nc = io_dma_alloc_nc;
	io.dma_clean = io_dma_clean;
	io.dma_inval = io_dma_inval;
	io.now_us = io_now_us;
	io.sleep_ms = io_sleep_ms;
	io.ctx = fw;

	assert(peach_ce_init(ce, &io));
	peach_wr32(ready_msg + 0u, PEACH_HTC_MSG_READY | (4u << 16));
	peach_wr32(ready_msg + 4u, 1536u | (9u << 16));
	peach_wr32(ready_msg + 8u, 2u);
	mock_fw_send_htc(fw, PEACH_CE_PIPE_MSG_IN, 0u, ready_msg, sizeof(ready_msg), 0u, 0u);
	assert(peach_htc_connect_all(ce));
	assert(peach_wmi_init(wmi, ce, &io, NULL));
	assert(peach_htc_send_setup_complete(ce));
	assert(peach_wmi_bringup_ready(wmi, 3000u));

	/* A1) START_SCAN: active wildcard (0x3e), 0xA000 scan_id/0xA001 req_id, prio=1, notify=0x1ff, w39=0 */
	assert(PEACH_WMI_SCAN_ID_PREFIX == 0xA000u);
	assert(PEACH_WMI_SCAN_REQUESTOR_ID == 0xA001u);
	assert(PEACH_WMI_SCAN_EV_FOREIGN_CHAN_EXIT == (1u << 8));
	assert(peach_wmi_start_scan(wmi, 0u, 1u, k_freqs, 2u, NULL, 0u, false, 0u, false));
	assert(fw->last_wmi_cmd_id == PEACH_WMI_CMD_START_SCAN);
	cur = wmi->tx_buf + 4u;
	left = fw->last_wmi_cmd_len - 4u;
	assert(wmi_next(&cur, &left, &tlv));
	assert(tlv.tag == PEACH_WMI_TAG_START_SCAN_CMD && tlv.len == 42u * 4u);
	assert(peach_rd32(tlv.val - 4u) == 0x004d00a8u);
	assert(wmi_get(tlv.val, 0u) == 0xA001u && wmi_get(tlv.val, 1u) == 0xA001u);
	assert(wmi_get(tlv.val, 3u) == 1u);
	assert(wmi_get(tlv.val, 4u) == 0x1ffu);
	assert(wmi_get(tlv.val, 5u) == 40u && wmi_get(tlv.val, 6u) == 110u && wmi_get(tlv.val, 35u) == 40u);
	assert(wmi_get(tlv.val, 38u) == 0u && wmi_get(tlv.val, 39u) == 0u);
	assert(wmi_get(tlv.val, 7u) == 20u && wmi_get(tlv.val, 8u) == 40u &&
	    wmi_get(tlv.val, 9u) == 20u && wmi_get(tlv.val, 12u) == 12000u &&
	    wmi_get(tlv.val, 13u) == 0u && wmi_get(tlv.val, 20u) == 2u);
	assert(wmi_get(tlv.val, 14u) == 0x3eu && wmi_get(tlv.val, 34u) == 0u);
	/* 8 trailing TLVs: chan(0x10), ssid(0x13), bssid(0x13), ie(0x11), 6g(0x12), phy(0x11), short_ssid(0x13), rnr(0x13) */
	assert(wmi_next(&cur, &left, &tlv) && tlv.tag == PEACH_WMI_TAG_ARRAY_UINT32 && tlv.len == 8u);
	assert(wmi_next(&cur, &left, &tlv) && tlv.tag == PEACH_WMI_TAG_ARRAY_FIXED_STRUCT && tlv.len == 0u);
	assert(wmi_next(&cur, &left, &tlv) && tlv.tag == PEACH_WMI_TAG_ARRAY_FIXED_STRUCT && tlv.len == 8u);
	assert(wmi_next(&cur, &left, &tlv) && tlv.tag == PEACH_WMI_TAG_ARRAY_BYTE && tlv.len == 0u);
	assert(wmi_next(&cur, &left, &tlv) && tlv.tag == PEACH_WMI_TAG_ARRAY_STRUCT && tlv.len == 0u);
	assert(wmi_next(&cur, &left, &tlv) && tlv.tag == PEACH_WMI_TAG_ARRAY_BYTE && tlv.len == 0u);
	assert(wmi_next(&cur, &left, &tlv) && tlv.tag == PEACH_WMI_TAG_ARRAY_FIXED_STRUCT && tlv.len == 0u);
	assert(wmi_next(&cur, &left, &tlv) && tlv.tag == PEACH_WMI_TAG_ARRAY_FIXED_STRUCT && tlv.len == 0u);
	assert(left == 0u);

	/* A2) START_SCAN: active directed (0x3c), associated rest times (50/250), repeat_probe=17, n_probes=2 */
	assert(peach_wmi_start_scan(wmi, 0u, 2u, k_freqs, 1u, k_ssid, 4u, false, 35u, true));
	cur = wmi->tx_buf + 4u;
	left = fw->last_wmi_cmd_len - 4u;
	assert(wmi_next(&cur, &left, &tlv) && tlv.tag == PEACH_WMI_TAG_START_SCAN_CMD && tlv.len == 168u);
	assert(wmi_get(tlv.val, 0u) == 0xA002u && wmi_get(tlv.val, 1u) == 0xA001u);
	assert(wmi_get(tlv.val, 3u) == 1u && wmi_get(tlv.val, 4u) == 0x1ffu);
	assert(wmi_get(tlv.val, 5u) == 35u && wmi_get(tlv.val, 6u) == 110u && wmi_get(tlv.val, 35u) == 35u);
	assert(wmi_get(tlv.val, 38u) == 0u && wmi_get(tlv.val, 39u) == 0u);
	assert(wmi_get(tlv.val, 7u) == 50u && wmi_get(tlv.val, 8u) == 250u &&
	    wmi_get(tlv.val, 9u) == 17u && wmi_get(tlv.val, 12u) == 12000u &&
	    wmi_get(tlv.val, 13u) == 0u && wmi_get(tlv.val, 20u) == 2u);
	assert(wmi_get(tlv.val, 14u) == 0x3cu && wmi_get(tlv.val, 34u) == 0u);

	/* A3) START_SCAN: passive (0x19 + w34 bit 2 = 0x04), w9=0, w13=0, w20=0, w39=0 */
	assert(peach_wmi_start_scan(wmi, 0u, 3u, k_freqs, 2u, NULL, 0u, true, 120u, false));
	cur = wmi->tx_buf + 4u;
	left = fw->last_wmi_cmd_len - 4u;
	assert(wmi_next(&cur, &left, &tlv) && tlv.tag == PEACH_WMI_TAG_START_SCAN_CMD && tlv.len == 168u);
	assert(wmi_get(tlv.val, 0u) == 0xA003u && wmi_get(tlv.val, 1u) == 0xA001u);
	assert(wmi_get(tlv.val, 3u) == 1u && wmi_get(tlv.val, 4u) == 0x1ffu);
	assert(wmi_get(tlv.val, 5u) == 120u && wmi_get(tlv.val, 6u) == 120u && wmi_get(tlv.val, 35u) == 120u);
	assert(wmi_get(tlv.val, 9u) == 0u && wmi_get(tlv.val, 13u) == 0u && wmi_get(tlv.val, 20u) == 0u);
	assert(wmi_get(tlv.val, 38u) == 0u && wmi_get(tlv.val, 39u) == 0u);
	assert(wmi_get(tlv.val, 12u) == 12000u);
	assert(wmi_get(tlv.val, 14u) == 0x19u && wmi_get(tlv.val, 34u) == 0x04u);

	/* A4) STOP_SCAN: matching 0xA001 req_id and 0xA000-prefixed scan_id + RX scan/unknown event counters */
	assert(peach_wmi_stop_scan(wmi, 0u, 3u));
	cur = wmi->tx_buf + 4u;
	left = fw->last_wmi_cmd_len - 4u;
	assert(wmi_next(&cur, &left, &tlv) && tlv.tag == PEACH_WMI_TAG_STOP_SCAN_CMD && tlv.len == 20u);
	assert(wmi_get(tlv.val, 0u) == 0xA001u && wmi_get(tlv.val, 1u) == 0xA003u);
	{
		uint8_t bad_scan[12];
		uint8_t unk_evt[8];

		peach_wr32(bad_scan + 0u, PEACH_WMI_EVT_SCAN);
		peach_wr32(bad_scan + 4u, (4u & 0xffffu) | ((uint32_t)PEACH_WMI_TAG_SCAN_EVENT << 16));
		peach_wr32(bad_scan + 8u, 0u);
		peach_wmi_rx_event(wmi, bad_scan, sizeof(bad_scan));
		assert(wmi->scan_ev_bad_logged == 1u);

		peach_wr32(unk_evt + 0u, 0x3ffffu);
		peach_wr32(unk_evt + 4u, 0u);
		peach_wmi_rx_event(wmi, unk_evt, sizeof(unk_evt));
		assert(wmi->unknown_evt_logged == 1u);
	}

	/* B1) PEER_CREATE: 7w fixed (0x0061001c) + MLO TLV (0x00120008, 0x03d50004, 0) = 44B payload */
	assert(peach_wmi_peer_create(wmi, 0u, k_bssid));
	assert(fw->last_wmi_cmd_len == 4u + 44u);
	cur = wmi->tx_buf + 4u;
	left = fw->last_wmi_cmd_len - 4u;
	assert(wmi_next(&cur, &left, &tlv));
	assert(peach_rd32(tlv.val - 4u) == 0x0061001cu && tlv.len == 28u);
	assert(wmi_get(tlv.val, 4u) == 0u && wmi_get(tlv.val, 5u) == 0u && wmi_get(tlv.val, 6u) == 0u);
	assert(wmi_next(&cur, &left, &tlv));
	assert(peach_rd32(tlv.val - 4u) == 0x00120008u && peach_rd32(tlv.val) == 0x03d50004u && wmi_get(tlv.val, 1u) == 0u);
	assert(left == 0u);

	/* B2) PEER_DELETE: 3w fixed (0x0062000c) + empty MLO ARRAY_STRUCT (0x00120000) = 20B payload */
	assert(peach_wmi_peer_delete(wmi, 0u, k_bssid));
	assert(fw->last_wmi_cmd_len == 4u + 20u);
	cur = wmi->tx_buf + 4u;
	left = fw->last_wmi_cmd_len - 4u;
	assert(wmi_next(&cur, &left, &tlv) && peach_rd32(tlv.val - 4u) == 0x0062000cu);
	assert(wmi_next(&cur, &left, &tlv) && peach_rd32(tlv.val - 4u) == 0x00120000u);
	assert(left == 0u);

	/* C) VDEV_START: 34w (0x00580088), w4|=0x8, w24=0, w27=0xffffffff, w28=1, clean chan_info, 2 MLO TLVs = 192B */
	{
		struct peach_wmi_channel ch;

		memset(&ch, 0, sizeof(ch));
		ch.freq = 5180u;
		ch.center_freq1 = 5210u;
		ch.mode = PEACH_WMI_MODE_11AC_VHT80;
		ch.passive = true;
		ch.dfs = true;
		ch.allow_ht = true;
		ch.allow_vht = true;
		ch.allow_he = true;
		ch.ht40_plus = true;
		ch.max_power_dbm = 23u;
		assert(peach_wmi_vdev_start(wmi, 0u, &ch, 100u, 1u, false));
		assert(fw->last_wmi_cmd_len == 4u + 192u);
		cur = wmi->tx_buf + 4u;
		left = fw->last_wmi_cmd_len - 4u;
		assert(wmi_next(&cur, &left, &tlv));
		assert(peach_rd32(tlv.val - 4u) == 0x00580088u && tlv.len == 34u * 4u);
		assert((wmi_get(tlv.val, 4u) & 0x8u) == 0x8u);
		assert(wmi_get(tlv.val, 24u) == 0u);
		assert(wmi_get(tlv.val, 27u) == 0xffffffffu);
		assert(wmi_get(tlv.val, 28u) == PEACH_WMI_MBSSID_NON_MBSSID_AP);
		/* Channel TLV: word 3 MUST be mode & 0x3f ONLY */
		assert(wmi_next(&cur, &left, &tlv) && tlv.tag == PEACH_WMI_TAG_CHANNEL && tlv.len == 24u);
		assert(wmi_get(tlv.val, 3u) == PEACH_WMI_MODE_11AC_VHT80);
		/* Empty ARRAY_STRUCT, MLO VDEV START (0x0012000c + 0x03d60008 + 0 + 0xf), Empty partner links */
		assert(wmi_next(&cur, &left, &tlv) && peach_rd32(tlv.val - 4u) == 0x00120000u);
		assert(wmi_next(&cur, &left, &tlv) && peach_rd32(tlv.val - 4u) == 0x0012000cu);
		assert(peach_rd32(tlv.val + 0u) == 0x03d60008u && wmi_get(tlv.val + 4u, 0u) == 0u &&
		    wmi_get(tlv.val + 4u, 1u) == 0xfu);
		assert(wmi_next(&cur, &left, &tlv) && peach_rd32(tlv.val - 4u) == 0x00120000u);
		assert(left == 0u);
	}

	/* D) MGMT_TX: 10w (0x01a60028), 5-bit masked paddr_hi, trailing 0x02840008 + 2 zero words = 60 + aligned_len */
	{
		uint8_t frame[30];

		memset(frame, 0xb0, sizeof(frame));
		assert(peach_wmi_mgmt_tx(wmi, 0u, 9u, 5180u, 0xffff001541010000ULL, frame, sizeof(frame)));
		assert(fw->last_wmi_cmd_len == 4u + 60u + 32u); /* 30 aligned to 32 */
		cur = wmi->tx_buf + 4u;
		left = fw->last_wmi_cmd_len - 4u;
		assert(wmi_next(&cur, &left, &tlv));
		assert(peach_rd32(tlv.val - 4u) == 0x01a60028u && tlv.len == 40u);
		assert(wmi_get(tlv.val, 3u) == 0x41010000u && wmi_get(tlv.val, 4u) == 0x15u);
		assert(wmi_get(tlv.val, 5u) == 30u && wmi_get(tlv.val, 6u) == 30u);
		assert(wmi_get(tlv.val, 8u) == 0u && wmi_get(tlv.val, 9u) == 0u);
		assert(wmi_next(&cur, &left, &tlv) && tlv.tag == PEACH_WMI_TAG_ARRAY_BYTE && tlv.len == 32u);
		assert(wmi_next(&cur, &left, &tlv));
		assert(peach_rd32(tlv.val - 4u) == 0x02840008u && wmi_get(tlv.val, 0u) == 0u && wmi_get(tlv.val, 1u) == 0u);
		assert(left == 0u);
	}

	/* E) PEER_ASSOC: 69w (0x00650114), w43 flags_ext, w44=0xffffffff, w62=max_tx_nss, 9 TLVs incl MLO 0x3d0 + T2LM */
	{
		struct peach_wmi_peer_assoc pa;

		memset(&pa, 0, sizeof(pa));
		pa.vdev_id = 0u;
		memcpy(pa.bssid, k_bssid, 6u);
		pa.aid = 3u;
		pa.peer_flags = PEACH_WMI_PEER_FLAG_AUTH | PEACH_WMI_PEER_FLAG_HT | PEACH_WMI_PEER_FLAG_VHT;
		pa.peer_flags_ext = 0x12345678u;
		pa.nss = 2u;
		pa.legacy_rate_count = 4u;
		pa.ht_rate_count = 8u;
		pa.new_assoc = true;
		assert(peach_wmi_peer_assoc(wmi, &pa));
		cur = wmi->tx_buf + 4u;
		left = fw->last_wmi_cmd_len - 4u;
		/* 1. PEER_ASSOC_CMD */
		assert(wmi_next(&cur, &left, &tlv));
		assert(peach_rd32(tlv.val - 4u) == 0x00650114u && tlv.len == 69u * 4u);
		assert(wmi_get(tlv.val, 37u) == 0u);
		assert(wmi_get(tlv.val, 43u) == 0x12345678u);
		assert(wmi_get(tlv.val, 44u) == 0xffffffffu);
		assert(wmi_get(tlv.val, 62u) == 2u);
		/* 2. Legacy rates */
		assert(wmi_next(&cur, &left, &tlv) && tlv.tag == PEACH_WMI_TAG_ARRAY_BYTE && tlv.len == 4u);
		/* 3. HT rates */
		assert(wmi_next(&cur, &left, &tlv) && tlv.tag == PEACH_WMI_TAG_ARRAY_BYTE && tlv.len == 8u);
		/* 4. VHT rate set */
		assert(wmi_next(&cur, &left, &tlv) && peach_rd32(tlv.val - 4u) == 0x00660014u);
		/* 5. HE rate sets */
		assert(wmi_next(&cur, &left, &tlv) && peach_rd32(tlv.val - 4u) == 0x00120000u);
		/* 6. Non-empty MLO Peer Assoc Params: 0x00120044 + 0x03d00040 + 16 zero words */
		assert(wmi_next(&cur, &left, &tlv) && peach_rd32(tlv.val - 4u) == 0x00120044u);
		assert(peach_rd32(tlv.val) == 0x03d00040u);
		for (uint32_t i = 0u; i < 16u; i++)
			assert(wmi_get(tlv.val + 4u, i) == 0u);
		/* 7. EHT rate sets */
		assert(wmi_next(&cur, &left, &tlv) && peach_rd32(tlv.val - 4u) == 0x00120000u);
		/* 8. MLO partner links */
		assert(wmi_next(&cur, &left, &tlv) && peach_rd32(tlv.val - 4u) == 0x00120000u);
		/* 9. T2LM array */
		assert(wmi_next(&cur, &left, &tlv) && peach_rd32(tlv.val - 4u) == 0x00120000u);
		assert(left == 0u);
	}

	/* F) VDEV_UP: 9w (0x005c0024, w8=0) = 40B payload */
	assert(peach_wmi_vdev_up(wmi, 0u, 3u, k_bssid));
	assert(fw->last_wmi_cmd_len == 4u + 40u);
	cur = wmi->tx_buf + 4u;
	left = fw->last_wmi_cmd_len - 4u;
	assert(wmi_next(&cur, &left, &tlv));
	assert(peach_rd32(tlv.val - 4u) == 0x005c0024u && tlv.len == 36u && wmi_get(tlv.val, 8u) == 0u);
	assert(left == 0u);

	peach_ce_stop(ce);
	printf("peach_wmi_test (coloros_wire_abi): PASS\n");
	free(fw->arena);
	free(fw);
	free(ce);
	free(wmi);
}

/*
 * Wave 4B: all 8 verified harmless WMI status/telemetry/init events must be
 * handled quietly (unknown_evt_logged stays 0), while genuinely unexpected
 * event IDs continue to log and increment unknown_evt_logged.
 */
static void
test_wave4b_harmless_wmi_events(void)
{
	struct peach_wmi *wmi = (struct peach_wmi *)calloc(1u, sizeof(*wmi));
	static const struct {
		uint32_t evt_id;
		uint32_t total_len;
	} harmless[] = {
		{ PEACH_WMI_EVT_PDEV_HW_MODE_TRANSITION,  76u },
		{ PEACH_WMI_EVT_PDEV_SET_MAC_CONFIG_RESP, 16u },
		{ PEACH_WMI_EVT_VDEV_TSF_REPORT,          64u },
		{ PEACH_WMI_EVT_PEER_CREATE_CONF,         24u },
		{ PEACH_WMI_EVT_ROAM_INIT_INFO,           12u },
		{ PEACH_WMI_EVT_UPDATE_FW_MEM_DUMP,       16u },
		{ PEACH_WMI_EVT_CHAN_AVOID_INDICATION,    16u },
		{ PEACH_WMI_EVT_MISC_INIT_INFO,           80u },
		{ PEACH_WMI_EVT_MISC_ROAM_INFO,           56u },
	};
	uint8_t msg[96];

	assert(wmi != NULL);
	assert(PEACH_WMI_EVT_MISC_ROAM_INFO == 0x0001d013u);
	for (uint32_t i = 0u; i < (uint32_t)(sizeof(harmless) / sizeof(harmless[0])); i++) {
		memset(msg, 0, sizeof(msg));
		peach_wr32(msg, harmless[i].evt_id);
		peach_wmi_rx_event(wmi, msg, harmless[i].total_len);
		assert(wmi->rx_events == i + 1u);
		assert(wmi->last_evt_id == harmless[i].evt_id);
		assert(wmi->unknown_evt_logged == 0u);
	}

	/* Genuinely unexpected / fault event ID must still be logged */
	memset(msg, 0, sizeof(msg));
	peach_wr32(msg, 0x3ffffu);
	peach_wmi_rx_event(wmi, msg, 16u);
	assert(wmi->rx_events == (uint32_t)(sizeof(harmless) / sizeof(harmless[0])) + 1u);
	assert(wmi->last_evt_id == 0x3ffffu);
	assert(wmi->unknown_evt_logged == 1u);

	printf("peach_wmi_test (wave4b_harmless_wmi_events): PASS\n");
	free(wmi);
}

/*
 * Verify WMI_SERVICE_READY_EVENT 11ax (bit 98 = word 3, bit 2) bitmap decoding:
 * 32 bits per uint32_t word, exact byte-length bounds check, and wrong bits rejected.
 */
static void
test_service_ready_11ax_bitmap(void)
{
	struct peach_wmi *wmi = (struct peach_wmi *)calloc(1u, sizeof(*wmi));
	uint8_t buf[512];
	struct peach_wmi_writer wr;
	uint8_t *ev, *bmap;

	assert(wmi != NULL);
	assert(PEACH_WMI_SVC_11AX == 98u);
	assert(PEACH_WMI_SVC_11AX / 32u == 3u && PEACH_WMI_SVC_11AX % 32u == 2u);

	/* 1. Exact 4-word (16-byte) bitmap with word 3 bit 2 set -> he_supported=true */
	memset(wmi, 0, sizeof(*wmi));
	wmi_begin(&wr, buf, sizeof(buf), PEACH_WMI_EVT_SERVICE_READY);
	ev = wmi_struct(&wr, PEACH_WMI_TAG_SERVICE_READY_EVENT, 20u);
	assert(ev != NULL);
	bmap = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_UINT32, 4u * 4u);
	assert(bmap != NULL);
	wmi_put(bmap, 3u, 1u << 2u);
	peach_wmi_rx_event(wmi, buf, wmi_end(&wr));
	assert(wmi->svc_ready_seen && wmi->he_supported);

	/* 2. Wrong bits (neighboring bits in word 3, or legacy buggy word 24 bit 2) -> he_supported=false */
	memset(wmi, 0, sizeof(*wmi));
	wmi_begin(&wr, buf, sizeof(buf), PEACH_WMI_EVT_SERVICE_READY);
	ev = wmi_struct(&wr, PEACH_WMI_TAG_SERVICE_READY_EVENT, 20u);
	assert(ev != NULL);
	bmap = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_UINT32, 32u * 4u);
	assert(bmap != NULL);
	wmi_put(bmap, 2u, 1u << 2u);
	wmi_put(bmap, 3u, (1u << 1u) | (1u << 3u));
	wmi_put(bmap, 24u, 1u << 2u);
	peach_wmi_rx_event(wmi, buf, wmi_end(&wr));
	assert(wmi->svc_ready_seen && !wmi->he_supported);

	/* 3. Short bitmap (3 words = 12 bytes < 16 bytes needed for word 3) -> he_supported=false, no OOB */
	memset(wmi, 0, sizeof(*wmi));
	wmi_begin(&wr, buf, sizeof(buf), PEACH_WMI_EVT_SERVICE_READY);
	ev = wmi_struct(&wr, PEACH_WMI_TAG_SERVICE_READY_EVENT, 20u);
	assert(ev != NULL);
	bmap = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_UINT32, 3u * 4u);
	assert(bmap != NULL);
	wmi_put(bmap, 0u, 0xffffffffu);
	wmi_put(bmap, 1u, 0xffffffffu);
	wmi_put(bmap, 2u, 0xffffffffu);
	peach_wmi_rx_event(wmi, buf, wmi_end(&wr));
	assert(wmi->svc_ready_seen && !wmi->he_supported);

	printf("peach_wmi_test (service_ready_11ax_bitmap): PASS\n");
	free(wmi);
}

int
main(void)
{
	run_full_stack_test(false);
	run_full_stack_test(true);
	test_hang_audit_fixes();
	test_stage5_fixes_ce_mem_chain_race();
	test_stage5_bringup_steps();
	test_wire_svc_bits_and_avail_after_ext2();
	test_mgmt_rx_rssi_sign_conversion();
	test_update_stats_db2dbm();
	test_coloros_wire_abi();
	test_wave4b_harmless_wmi_events();
	test_service_ready_11ax_bitmap();
	printf("ALL peach_wmi_test scenarios PASSED.\n");
	return 0;
}
