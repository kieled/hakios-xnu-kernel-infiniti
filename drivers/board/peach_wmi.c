/*
 * Qualcomm WCN7861 (17cb:110e, Peach v2) WMI TLV control plane.
 *
 * Implements WMI TLV codec, Service Ready / Ext / Ext2 / Available / Init / Ready,
 * regulatory domain parsing (REG_CHAN_LIST_CC & CC_EXT), DBS HW mode & radio setup,
 * chunked scan channel list, VDEV lifecycle, STA powersave, passive & active scan,
 * MGMT RX/TX, peer lifecycle / assoc / reorder queue setup, CCMP & TKIP key install,
 * stats request & vdev stats parser, and kickout / roam event dispatch.
 *
 * Stack discipline: all WMI command scratch buffers live in struct peach_wmi::tx_buf;
 * no function allocates > 256 bytes on the kernel stack.
 */
#include "peach_hw.h"

#ifdef KERNEL
#include <libkern/libkern.h>
#include "peach.h"
#else
#include <string.h>
#endif

/*
 * WMI_GRP_MISC (0x1d) + 0x13: roam/handoff telemetry event emitted by WCN7861 AMSS during
 * STA join/roam (56-byte payload observed in live logs). Unhandled in ColorOS qca_cld3_peach_v2.ko
 * as well (0 event-table entries for 0x0001d013); classify quietly so it does not emit unknown-event noise.
 */
#define PEACH_WMI_EVT_MISC_ROAM_INFO            0x0001d013u

/* ---- WMI TLV writer & reader ---------------------------------------------------------------------- */

struct peach_wmi_writer {
	uint8_t *buf;
	uint32_t cap;
	uint32_t len;
	bool     overflow;
};

struct peach_wmi_tlv {
	uint32_t       tag;
	uint32_t       len;
	const uint8_t *val;
};

static void
wmi_begin(struct peach_wmi_writer *wr, uint8_t *buf, uint32_t cap, uint32_t cmd_id)
{
	wr->buf = buf;
	wr->cap = cap;
	wr->len = 0u;
	wr->overflow = false;
	if (!buf || cap < PEACH_WMI_HDR_BYTES) {
		wr->overflow = true;
		return;
	}
	peach_wr32(buf, cmd_id & PEACH_WMI_CMD_ID_MASK);
	wr->len = PEACH_WMI_HDR_BYTES;
}

static uint32_t
wmi_end(const struct peach_wmi_writer *wr)
{
	return wr->overflow ? 0u : wr->len;
}

static uint8_t *
wmi_tlv(struct peach_wmi_writer *wr, uint32_t tag, uint32_t bytes)
{
	uint32_t padded;
	uint8_t *at;

	if (wr->overflow)
		return NULL;
	padded = (bytes + 3u) & ~3u;
	if (padded > PEACH_WMI_TLV_LEN_MASK || padded + PEACH_WMI_TLV_HDR_BYTES > wr->cap - wr->len) {
		wr->overflow = true;
		return NULL;
	}
	at = wr->buf + wr->len;
	peach_wr32(at, (padded & PEACH_WMI_TLV_LEN_MASK) | ((tag & 0xffffu) << PEACH_WMI_TLV_TAG_SHIFT));
	if (padded > 0u)
		memset(at + PEACH_WMI_TLV_HDR_BYTES, 0, padded);
	wr->len += PEACH_WMI_TLV_HDR_BYTES + padded;
	return at + PEACH_WMI_TLV_HDR_BYTES;
}

static uint8_t *
wmi_struct(struct peach_wmi_writer *wr, uint32_t tag, uint32_t words)
{
	return wmi_tlv(wr, tag, words * 4u);
}

static inline void
wmi_put(uint8_t *at, uint32_t word, uint32_t val)
{
	if (at)
		peach_wr32(at + word * 4u, val);
}

static inline uint32_t
wmi_get(const uint8_t *at, uint32_t word)
{
	return peach_rd32(at + word * 4u);
}

static bool
wmi_next(const uint8_t **at, uint32_t *left, struct peach_wmi_tlv *out)
{
	uint32_t hdr, len;

	if (!*at || *left < PEACH_WMI_TLV_HDR_BYTES)
		return false;
	hdr = peach_rd32(*at);
	len = hdr & PEACH_WMI_TLV_LEN_MASK;
	if (len + PEACH_WMI_TLV_HDR_BYTES > *left)
		return false;
	out->tag = hdr >> PEACH_WMI_TLV_TAG_SHIFT;
	out->len = len;
	out->val = *at + PEACH_WMI_TLV_HDR_BYTES;
	*at += PEACH_WMI_TLV_HDR_BYTES + len;
	*left -= PEACH_WMI_TLV_HDR_BYTES + len;
	return true;
}

static const uint8_t *
wmi_find(const uint8_t *payload, uint32_t len, uint32_t tag, uint32_t *size_out)
{
	const uint8_t *at = payload;
	uint32_t left = len;
	struct peach_wmi_tlv tlv;

	while (wmi_next(&at, &left, &tlv)) {
		if (tlv.tag == tag) {
			if (size_out)
				*size_out = tlv.len;
			return tlv.val;
		}
	}
	return NULL;
}

static bool
wmi_mac_usable(const uint8_t *mac)
{
	uint32_t i;

	if (!mac || (mac[0] & 1u) != 0u)
		return false;
	for (i = 0u; i < 6u; i++) {
		if (mac[i] != 0u)
			return true;
	}
	return false;
}

static uint32_t
wmi_chain_mask(const struct peach_wmi *w)
{
	if (w->rf_chains >= 1u && w->rf_chains <= 8u)
		return (1u << w->rf_chains) - 1u;
	return 3u;
}

static uint32_t
wmi_chain_count(const struct peach_wmi *w)
{
	if (w->rf_chains >= 1u && w->rf_chains <= 8u)
		return w->rf_chains;
	return 2u;
}

static inline uint64_t
wmi_now_us(const struct peach_wmi *w)
{
	return (w && w->io.now_us) ? w->io.now_us(w->io.ctx) : 0u;
}

static inline void
wmi_sleep_ms(const struct peach_wmi *w, uint32_t ms)
{
	if (w && w->io.sleep_ms)
		w->io.sleep_ms(w->io.ctx, ms);
}

static bool
wmi_send(struct peach_wmi *w, uint32_t len)
{
	if (!w || !w->ce || w->ce->wmi_ep < 0 || !len)
		return false;
	if (!peach_htc_send(w->ce, (uint8_t)w->ce->wmi_ep, w->tx_buf, len, 1000u))
		return false;
	w->tx_cmds++;
	return true;
}

/* ---- HTC -> WMI trampoline ------------------------------------------------------------------------ */

static void
peach_wmi_htc_cb(void *ctx, uint8_t ep, const uint8_t *payload, uint32_t len)
{
	(void)ep;
	peach_wmi_rx_event((struct peach_wmi *)ctx, payload, len);
}

/* ---- WMI event parsers ---------------------------------------------------------------------------- */

static void
wmi_handle_service_ready(struct peach_wmi *w, const uint8_t *payload, uint32_t len)
{
	uint32_t size = 0u, bmap_size = 0u;
	const uint8_t *ev = wmi_find(payload, len, PEACH_WMI_TAG_SERVICE_READY_EVENT, &size);
	const uint8_t *bmap;
	const uint8_t *at;
	uint32_t left;
	struct peach_wmi_tlv tlv;

	if (!ev || size < 20u * 4u)
		return;

	w->svc_ready_seen = true;
	w->fw_build = wmi_get(ev, 0u);
	{
		uint32_t abi_i;

		for (abi_i = 0u; abi_i < 6u; abi_i++)
			w->fw_abi_vers[abi_i] = wmi_get(ev, 1u + abi_i);
		w->have_fw_abi = true;
	}
	w->rf_chains = wmi_get(ev, 9u);
	w->ht_caps = wmi_get(ev, 10u);
	w->vht_caps = wmi_get(ev, 11u);
	if (size >= 21u * 4u)
		w->board_id = wmi_get(ev, 20u);
	if (size >= 30u * 4u)
		w->chain_mask = wmi_get(ev, 29u);

	/* Service bitmap encodes 32 service bits per uint32 word (bits 0..127 -> 4 words) */
	bmap = wmi_find(payload, len, PEACH_WMI_TAG_ARRAY_UINT32, &bmap_size);
	{
		uint32_t word = PEACH_WMI_SVC_11AX / 32u;
		uint32_t bit = PEACH_WMI_SVC_11AX % 32u;

		if (bmap && bmap_size >= (word + 1u) * 4u) {
			w->he_supported = ((wmi_get(bmap, word) >> bit) & 1u) != 0u;
		}
	}

	/* Parse optional host memory requests inside ARRAY_STRUCT */
	w->mem_req_count = 0u;
	at = payload;
	left = len;
	while (wmi_next(&at, &left, &tlv)) {
		const uint8_t *sub;
		uint32_t sub_left;
		struct peach_wmi_tlv item;

		if (tlv.tag != PEACH_WMI_TAG_ARRAY_STRUCT)
			continue;
		sub = tlv.val;
		sub_left = tlv.len;
		while (wmi_next(&sub, &sub_left, &item)) {
			if (item.tag == PEACH_WMI_TAG_HOST_MEM_REQ &&
			    item.len >= 4u * 4u &&
			    w->mem_req_count < PEACH_WMI_MAX_MEM_REQS) {
				struct peach_wmi_mem_req *r = &w->mem_reqs[w->mem_req_count++];

				r->req_id = wmi_get(item.val, 0u);
				r->unit_size = wmi_get(item.val, 1u);
				r->num_unit_info = wmi_get(item.val, 2u);
				r->num_units = wmi_get(item.val, 3u);
			}
		}
	}
}

static void
wmi_handle_service_ready_ext(struct peach_wmi *w, const uint8_t *payload, uint32_t len)
{
	uint32_t size = 0u;
	const uint8_t *ev = wmi_find(payload, len, PEACH_WMI_TAG_SERVICE_READY_EXT_EVENT, &size);

	w->svc_ready_ext_seen = true;
	if (ev && size >= 8u) {
		w->ext_config_seen = true;
		w->default_conc_scan_bits = wmi_get(ev, 0u);
		w->default_fw_config_bits = wmi_get(ev, 1u);
	}
}

static void
wmi_handle_service_available(struct peach_wmi *w, const uint8_t *payload, uint32_t len)
{
	uint32_t size = 0u, ext2_size = 0u;
	const uint8_t *ev = wmi_find(payload, len, PEACH_WMI_TAG_SERVICE_AVAILABLE_EVENT, &size);
	const uint8_t *ext2;

	if (!ev || size < 5u * 4u)
		return;
	w->svc_avail_seen = true;
	{
		uint32_t bit_db2dbm = PEACH_WMI_SVC_DB2DBM - PEACH_WMI_SVC_EXT_FIRST;
		uint32_t bit_htt = PEACH_WMI_SVC_NEW_HTT_MSG_FMT - PEACH_WMI_SVC_EXT_FIRST;
		uint32_t bit_unmap = PEACH_WMI_SVC_PEER_UNMAP_CONF - PEACH_WMI_SVC_EXT_FIRST;

		w->db2dbm = ((wmi_get(ev, 1u + bit_db2dbm / 32u) >> (bit_db2dbm % 32u)) & 1u) != 0u;
		w->svc_new_htt_msg_fmt = ((wmi_get(ev, 1u + bit_htt / 32u) >> (bit_htt % 32u)) & 1u) != 0u;
		w->svc_peer_unmap_conf = ((wmi_get(ev, 1u + bit_unmap / 32u) >> (bit_unmap % 32u)) & 1u) != 0u;
	}

	/* Optional ext2 service bitmap (ARRAY_UINT32) covers wire service IDs >= 256 (ev[0]=128 is the fixed 128..255 block size) */
	ext2 = wmi_find(payload, len, PEACH_WMI_TAG_ARRAY_UINT32, &ext2_size);
	if (ext2) {
		uint32_t base = PEACH_WMI_SVC_EXT2_FIRST;

		if (PEACH_WMI_SVC_290 >= base) {
			uint32_t bit_290 = PEACH_WMI_SVC_290 - base;
			uint32_t word_290 = bit_290 / 32u;

			if (ext2_size >= (word_290 + 1u) * 4u)
				w->svc_290 = ((wmi_get(ext2, word_290) >> (bit_290 % 32u)) & 1u) != 0u;
		}
	}
}

static void
wmi_handle_ready(struct peach_wmi *w, const uint8_t *payload, uint32_t len)
{
	uint32_t size = 0u, extra_macs = 0u;
	const uint8_t *ev = wmi_find(payload, len, PEACH_WMI_TAG_READY_EVENT, &size);

	if (!ev || size < 13u * 4u)
		return;
	w->ready_seen = true;
	memcpy(w->mac, ev + 24u, 6u);
	w->have_mac = wmi_mac_usable(w->mac);
	w->ready_status = wmi_get(ev, 8u);
	extra_macs = wmi_get(ev, 10u);

	if (extra_macs > 0u) {
		uint32_t arr_size = 0u;
		const uint8_t *arr = wmi_find(payload, len, PEACH_WMI_TAG_ARRAY_FIXED_STRUCT, &arr_size);

		if (arr && arr_size >= 8u) {
			memcpy(w->extra_mac, arr, 6u);
			w->have_extra_mac = wmi_mac_usable(w->extra_mac);
		}
	}
}

static void
wmi_handle_reg_chan_list(struct peach_wmi *w, const uint8_t *payload, uint32_t len, bool extended)
{
	uint32_t tag = extended ? PEACH_WMI_TAG_REG_CHAN_LIST_CC_EXT_EV : PEACH_WMI_TAG_REG_CHAN_LIST_CC_EVENT;
	uint32_t size = 0u, arr_size = 0u;
	const uint8_t *ev = wmi_find(payload, len, tag, &size);
	const uint8_t *arr;
	uint32_t status, country, phy_bitmap, n2g, n5g;
	uint32_t idx = 0u;
	struct peach_reg_domain next_reg;
	const uint8_t *sub;
	uint32_t sub_left;
	struct peach_wmi_tlv item;

	if (!ev || size < PEACH_WMI_REG_EVENT_WORDS * 4u)
		return;

	w->reg_events++;
	status = wmi_get(ev, 0u);
	if (status != PEACH_WMI_REG_STATUS_PASS)
		return;

	memset(&next_reg, 0, sizeof(next_reg));
	next_reg.valid = true;
	next_reg.status = status;
	country = wmi_get(ev, 2u);
	next_reg.country[0] = (char)(((country & 0xffu) >= 0x20u && (country & 0xffu) < 0x7fu) ? (country & 0xffu) : '?');
	next_reg.country[1] = (char)((((country >> 8) & 0xffu) >= 0x20u && ((country >> 8) & 0xffu) < 0x7fu) ? ((country >> 8) & 0xffu) : '?');
	next_reg.country[2] = '\0';
	phy_bitmap = wmi_get(ev, 7u);
	next_reg.phy_bitmap = phy_bitmap;
	n2g = wmi_get(ev, 12u);
	n5g = wmi_get(ev, 13u);

	arr = wmi_find(payload, len, PEACH_WMI_TAG_ARRAY_STRUCT, &arr_size);
	if (arr && arr_size > 0u) {
		uint64_t total_rules = (uint64_t)n2g + (uint64_t)n5g;

		sub = arr;
		sub_left = arr_size;
		while (wmi_next(&sub, &sub_left, &item) && (uint64_t)idx < total_rules) {
			if ((item.tag == PEACH_WMI_TAG_REG_RULE || item.tag == PEACH_WMI_TAG_REG_RULE_EXT) &&
			    item.len >= PEACH_WMI_REG_RULE_WORDS * 4u) {
				uint32_t wf = wmi_get(item.val, 0u);
				uint32_t wp = wmi_get(item.val, 1u);
				uint32_t wfl = wmi_get(item.val, 2u);
				struct peach_reg_rule *dst = NULL;

				if (idx < n2g) {
					if (next_reg.n_2g < 16u)
						dst = &next_reg.r_2g[next_reg.n_2g++];
				} else {
					if (next_reg.n_5g < 16u)
						dst = &next_reg.r_5g[next_reg.n_5g++];
				}
				if (dst) {
					dst->start_freq = (uint16_t)(wf & 0xffffu);
					dst->end_freq = (uint16_t)((wf >> 16) & 0xffffu);
					dst->max_bw = (uint16_t)(wp & 0xffffu);
					dst->max_power_dbm = (uint8_t)((wp >> 16) & 0xffu);
					dst->ant_gain = (uint8_t)((wp >> 24) & 0xffu);
					dst->flags = wfl & 0xffffu;
				}
			}
			idx++;
		}
	}

	w->reg = next_reg;
}

static void
wmi_handle_mgmt_rx(struct peach_wmi *w, const uint8_t *payload, uint32_t len)
{
	uint32_t hdr_size = 0u, frame_size = 0u;
	const uint8_t *hdr = wmi_find(payload, len, PEACH_WMI_TAG_MGMT_RX_HDR, &hdr_size);
	const uint8_t *frame = wmi_find(payload, len, PEACH_WMI_TAG_ARRAY_BYTE, &frame_size);
	struct peach_mgmt_rx_ev ev;
	int32_t snr;
	uint32_t bytes, status, freq;

	if (!hdr || hdr_size < 12u * 4u || !frame)
		return;

	snr = (int32_t)wmi_get(hdr, 1u);
	bytes = wmi_get(hdr, 4u);
	status = wmi_get(hdr, 5u);
	freq = (hdr_size >= 17u * 4u) ? wmi_get(hdr, 16u) : 0u;

	if ((status & PEACH_WMI_RX_STATUS_BAD) != 0u) {
		w->mgmt_rx_dropped++;
		return;
	}
	if (!bytes || bytes > frame_size)
		return;

	ev.freq = freq;
	ev.rssi_dbm = (w->db2dbm && snr < 0) ? snr : (snr + PEACH_WMI_NOISE_FLOOR_DBM);
	ev.status = status;
	ev.frame = frame;
	ev.frame_len = bytes;

	if (w->cbs.on_mgmt_rx)
		w->cbs.on_mgmt_rx(w->cbs.ctx, &ev);
}

static void
wmi_handle_update_stats(struct peach_wmi *w, const uint8_t *payload, uint32_t len)
{
	uint32_t fixed_size = 0u, data_size = 0u;
	const uint8_t *fixed = wmi_find(payload, len, PEACH_WMI_TAG_STATS_EVENT, &fixed_size);
	const uint8_t *data = wmi_find(payload, len, PEACH_WMI_TAG_ARRAY_BYTE, &data_size);
	uint32_t pdevs, vdevs, skip, rec_bytes, i;
	uint64_t skip64;

	if (!fixed || fixed_size < 9u * 4u || !data)
		return;

	pdevs = wmi_get(fixed, 1u);
	vdevs = wmi_get(fixed, 2u);

	if (pdevs > 0u && data_size >= PEACH_WMI_PDEV_STATS_WORDS * 4u) {
		int32_t nf = (int32_t)wmi_get(data, 0u);

		if (nf != 0)
			w->last_noise_floor = nf;
	}

	if (!vdevs)
		return;

	skip64 = (uint64_t)pdevs * (uint64_t)(PEACH_WMI_PDEV_STATS_WORDS * 4u);
	if (skip64 >= (uint64_t)data_size)
		return;
	skip = (uint32_t)skip64;

	rec_bytes = (data_size - skip) / vdevs;
	if (rec_bytes < PEACH_WMI_VDEV_STATS_WORDS * 4u)
		return;

	for (i = 0u; i < vdevs; i++) {
		const uint8_t *r = data + skip + i * rec_bytes;
		struct peach_wmi_stats_snap st;
		int32_t noise = w->last_noise_floor ? w->last_noise_floor : PEACH_WMI_NOISE_FLOOR_DBM;
		int32_t bcn = (int32_t)wmi_get(r, 1u);
		int32_t dat = (int32_t)wmi_get(r, 2u);

		st.valid = true;
		st.beacon_snr = bcn;
		st.data_snr = dat;
		st.noise_floor = noise;
		if (bcn != 0)
			st.rssi_dbm = (w->db2dbm && bcn < 0) ? bcn : (noise + bcn);
		else if (dat != 0)
			st.rssi_dbm = (w->db2dbm && dat < 0) ? dat : (noise + dat);
		else
			st.rssi_dbm = 0;
		st.tx_frames = wmi_get(r, 3u) + wmi_get(r, 4u) + wmi_get(r, 5u) + wmi_get(r, 6u);
		st.rx_frames = wmi_get(r, 7u);
		st.last_tx_rate = wmi_get(r, 21u);

		if (w->cbs.on_vdev_stats)
			w->cbs.on_vdev_stats(w->cbs.ctx, &st);
	}
}

void
peach_wmi_rx_event(struct peach_wmi *w, const uint8_t *payload, uint32_t len)
{
	uint32_t evt_id;
	const uint8_t *body;
	uint32_t body_len;

	if (!w || !payload || len < PEACH_WMI_HDR_BYTES)
		return;

	evt_id = peach_rd32(payload) & PEACH_WMI_CMD_ID_MASK;
	body = payload + PEACH_WMI_HDR_BYTES;
	body_len = len - PEACH_WMI_HDR_BYTES;
	w->rx_events++;
	w->last_evt_id = evt_id;

	switch (evt_id) {
	case PEACH_WMI_EVT_SERVICE_READY:
		wmi_handle_service_ready(w, body, body_len);
		break;

	case PEACH_WMI_EVT_SERVICE_READY_EXT:
		wmi_handle_service_ready_ext(w, body, body_len);
		break;

	case PEACH_WMI_EVT_SERVICE_READY_EXT2:
		w->svc_ready_ext2_seen = true;
		break;

	case PEACH_WMI_EVT_SERVICE_AVAILABLE:
		wmi_handle_service_available(w, body, body_len);
		break;

	case PEACH_WMI_EVT_READY:
		wmi_handle_ready(w, body, body_len);
		break;

	case PEACH_WMI_EVT_PDEV_SET_HW_MODE_RESP: {
		uint32_t size = 0u;
		const uint8_t *ev = wmi_find(body, body_len, PEACH_WMI_TAG_PDEV_SET_HW_MODE_RESP, &size);

		w->hw_mode_resp_seen = true;
		if (ev && size >= 4u)
			w->hw_mode_status = wmi_get(ev, 0u);
		break;
	}

	case PEACH_WMI_EVT_REG_CHAN_LIST_CC:
		wmi_handle_reg_chan_list(w, body, body_len, false);
		break;

	case PEACH_WMI_EVT_REG_CHAN_LIST_CC_EXT:
		wmi_handle_reg_chan_list(w, body, body_len, true);
		break;

	case PEACH_WMI_EVT_SCAN: {
		uint32_t size = 0u;
		const uint8_t *ev = wmi_find(body, body_len, PEACH_WMI_TAG_SCAN_EVENT, &size);

		if (!ev || size < 6u * 4u) {
			if (w->scan_ev_bad_logged < 4u) {
				w->scan_ev_bad_logged++;
#ifdef KERNEL
				hakios_pcie_say("peach: WMI scan_ev bad tlv present=%u size=%u body=%u\n",
				    ev ? 1u : 0u, size, body_len);
#endif
			}
		} else {
			uint32_t ev_type = wmi_get(ev, 0u);
			uint32_t reason = wmi_get(ev, 1u);
			uint32_t freq = wmi_get(ev, 2u);
			uint32_t req_id = wmi_get(ev, 3u);
			uint32_t scan_id = wmi_get(ev, 4u);
			uint32_t vdev_id = wmi_get(ev, 5u);

			if (w->scan_ev_logged < 8u) {
				w->scan_ev_logged++;
#ifdef KERNEL
				hakios_pcie_say("peach: scan_ev[%u] type=0x%x rsn=%u freq=%u req=0x%x id=0x%x vdev=%u\n",
				    w->scan_ev_logged, ev_type, reason, freq, req_id, scan_id, vdev_id);
#endif
			}
			(void)freq;
			(void)req_id;
			(void)vdev_id;
			if (w->cbs.on_scan_ev)
				w->cbs.on_scan_ev(w->cbs.ctx, ev_type, reason, scan_id);
		}
		break;
	}

	case PEACH_WMI_EVT_MGMT_RX:
		wmi_handle_mgmt_rx(w, body, body_len);
		break;

	case PEACH_WMI_EVT_VDEV_START_RESP: {
		uint32_t size = 0u;
		const uint8_t *ev = wmi_find(body, body_len, PEACH_WMI_TAG_VDEV_START_RESP_EVENT, &size);

		if (ev && size >= 4u * 4u && w->cbs.on_vdev_start_resp)
			w->cbs.on_vdev_start_resp(w->cbs.ctx, wmi_get(ev, 0u), wmi_get(ev, 3u));
		break;
	}

	case PEACH_WMI_EVT_VDEV_STOPPED: {
		uint32_t size = 0u;
		const uint8_t *ev = wmi_find(body, body_len, PEACH_WMI_TAG_VDEV_STOPPED_EVENT, &size);

		if (ev && size >= 4u && w->cbs.on_vdev_stopped)
			w->cbs.on_vdev_stopped(w->cbs.ctx, wmi_get(ev, 0u));
		break;
	}

	case PEACH_WMI_EVT_PEER_ASSOC_CONF: {
		uint32_t size = 0u;
		const uint8_t *ev = wmi_find(body, body_len, PEACH_WMI_TAG_PEER_ASSOC_CONF_EVENT, &size);

		if (ev && size >= 3u * 4u && w->cbs.on_peer_assoc_conf) {
			uint8_t mac[6];

			memcpy(mac, ev + 4u, 6u);
			w->cbs.on_peer_assoc_conf(w->cbs.ctx, wmi_get(ev, 0u), mac);
		}
		break;
	}

	case PEACH_WMI_EVT_PEER_DELETE_RESP: {
		uint32_t size = 0u;
		const uint8_t *ev = wmi_find(body, body_len, PEACH_WMI_TAG_PEER_DELETE_RESP_EVENT, &size);

		if (ev && size >= 3u * 4u && w->cbs.on_peer_delete_resp) {
			uint8_t mac[6];

			memcpy(mac, ev + 4u, 6u);
			w->cbs.on_peer_delete_resp(w->cbs.ctx, wmi_get(ev, 0u), mac);
		}
		break;
	}

	case PEACH_WMI_EVT_VDEV_INSTALL_KEY_COMPLETE: {
		uint32_t size = 0u;
		const uint8_t *ev = wmi_find(body, body_len, PEACH_WMI_TAG_VDEV_INSTALL_KEY_COMP_EV, &size);

		if (ev && size >= 4u * 4u && w->cbs.on_install_key_comp) {
			uint32_t status = (size >= 6u * 4u) ? wmi_get(ev, 5u) : 0u;

			w->cbs.on_install_key_comp(w->cbs.ctx, wmi_get(ev, 0u), status);
		}
		break;
	}

	case PEACH_WMI_EVT_MGMT_TX_COMPLETION: {
		uint32_t size = 0u;
		const uint8_t *ev = wmi_find(body, body_len, PEACH_WMI_TAG_MGMT_TX_COMPL_EVENT, &size);

		if (ev && size >= 3u * 4u && w->cbs.on_mgmt_tx_comp)
			w->cbs.on_mgmt_tx_comp(w->cbs.ctx, wmi_get(ev, 0u), wmi_get(ev, 1u));
		break;
	}

	case PEACH_WMI_EVT_PEER_STA_KICKOUT: {
		uint32_t size = 0u;
		const uint8_t *ev = wmi_find(body, body_len, PEACH_WMI_TAG_PEER_STA_KICKOUT_EVENT, &size);

		if (ev && size >= 2u * 4u && w->cbs.on_kickout) {
			uint8_t mac[6];

			memcpy(mac, ev, 6u);
			w->cbs.on_kickout(w->cbs.ctx, mac);
		}
		break;
	}

	case PEACH_WMI_EVT_ROAM: {
		uint32_t size = 0u;
		const uint8_t *ev = wmi_find(body, body_len, PEACH_WMI_TAG_ROAM_EVENT, &size);

		if (ev && size >= 2u * 4u && w->cbs.on_roam)
			w->cbs.on_roam(w->cbs.ctx, wmi_get(ev, 0u), wmi_get(ev, 1u) & PEACH_WMI_ROAM_REASON_MASK);
		break;
	}

	case PEACH_WMI_EVT_UPDATE_STATS:
		wmi_handle_update_stats(w, body, body_len);
		break;

	/* Harmless firmware status, confirmation, and init telemetry events (verified in ColorOS qca_cld3_peach_v2.ko) */
	case PEACH_WMI_EVT_PDEV_HW_MODE_TRANSITION:
	case PEACH_WMI_EVT_PDEV_SET_MAC_CONFIG_RESP:
	case PEACH_WMI_EVT_VDEV_TSF_REPORT:
	case PEACH_WMI_EVT_VDEV_DELETE_RESP:
	case PEACH_WMI_EVT_PEER_CREATE_CONF:
	case PEACH_WMI_EVT_ROAM_INIT_INFO:
	case PEACH_WMI_EVT_UPDATE_FW_MEM_DUMP:
	case PEACH_WMI_EVT_CHAN_INFO:
	case PEACH_WMI_EVT_DEBUG_MSG:
	case PEACH_WMI_EVT_CHAN_AVOID_INDICATION:
	case PEACH_WMI_EVT_DIAG:
	case PEACH_WMI_EVT_MISC_INIT_INFO:
	case PEACH_WMI_EVT_MISC_ROAM_INFO:
		break;

	default:
		if (w->unknown_evt_logged < 12u) {
			w->unknown_evt_logged++;
#ifdef KERNEL
			hakios_pcie_say("peach: WMI unknown evt=0x%x len=%u\n", evt_id, len);
#endif
		}
		break;
	}
}

/* ---- Initialization & Bringup --------------------------------------------------------------------- */

bool
peach_wmi_init(struct peach_wmi *w, struct peach_ce_htc *ce, const struct peach_io *io,
    const struct peach_wmi_cbs *cbs)
{
	if (!w || !ce || !io)
		return false;

	memset(w, 0, sizeof(*w));
	w->ce = ce;
	w->io = *io;
	if (cbs)
		w->cbs = *cbs;
	w->last_noise_floor = PEACH_WMI_NOISE_FLOOR_DBM;

	ce->default_wmi_cb = peach_wmi_htc_cb;
	ce->default_wmi_ctx = w;
	return true;
}

static bool
wmi_alloc_host_mem_chunks(struct peach_wmi *w)
{
	uint32_t i;

	w->mem_chunk_count = 0u;
	for (i = 0u; i < w->mem_req_count; i++) {
		const struct peach_wmi_mem_req *r = &w->mem_reqs[i];
		uint32_t units;
		uint64_t bytes64;
		uint32_t bytes, iova = 0u;
		void *va = NULL;

		if (r->num_unit_info & 0x1u)
			units = PEACH_WMI_CFG_NUM_PEERS;
		else if (r->num_unit_info & 0x2u)
			units = PEACH_WMI_CFG_NUM_VDEVS + 1u;
		else if (r->num_unit_info & 0x4u)
			units = PEACH_WMI_CFG_NUM_PEERS + 1u;
		else if (r->num_unit_info & 0x8u)
			units = r->num_units ? r->num_units : 1u;
		else if (r->num_units > 0u)
			units = r->num_units;
		else
			units = r->num_unit_info;

		bytes64 = (uint64_t)r->unit_size * (uint64_t)units;
		if (!bytes64 || bytes64 > 0x04000000u)
			return false;
		bytes = (uint32_t)bytes64;

		if (!w->io.dma_alloc || !w->io.dma_alloc(w->io.ctx, bytes, 4096u, &iova, &va) || !va)
			return false;
		memset(va, 0, bytes);
		if (w->io.dma_clean)
			w->io.dma_clean(w->io.ctx, va, bytes);

		w->mem_chunks[w->mem_chunk_count].req_id = r->req_id;
		w->mem_chunks[w->mem_chunk_count].iova = (uint64_t)iova;
		w->mem_chunks[w->mem_chunk_count].size = bytes;
		w->mem_chunks[w->mem_chunk_count].va = va;
		w->mem_chunk_count++;
	}
	return true;
}

static void
wmi_negotiate_abi(const struct peach_wmi *w, uint32_t out[6])
{
	/* ColorOS Peach v2 host_abi & incompatibility table (wmi_cmp_and_set_abi_version) */
	static const uint32_t k_host_abi[6] = {
		0x01000000u, 0x00000699u, 0x5f414351u, 0x00004c4du, 0u, 0u
	};
	static const uint32_t k_incompat_abi[6] = {
		0u, 0u, 0x5f414351u, 0x00004c4du, 0u, 0u
	};
	uint32_t i;

	for (i = 0u; i < 6u; i++)
		out[i] = k_host_abi[i];

	if (!w || !w->have_fw_abi)
		return;

	/* Namespace ("QCA_ML") and trailing words must match */
	if (w->fw_abi_vers[2] != k_host_abi[2] || w->fw_abi_vers[3] != k_host_abi[3])
		return;
	if (w->fw_abi_vers[4] != k_host_abi[4] || w->fw_abi_vers[5] != k_host_abi[5])
		return;
	if (w->fw_abi_vers[0] == k_host_abi[0])
		return;

	/* Same major with host_minor >= fw_minor: step minor down unless blocked by incompat table */
	if ((k_host_abi[0] >> 24) == (w->fw_abi_vers[0] >> 24) &&
	    (k_host_abi[0] & 0xffffffu) >= (w->fw_abi_vers[0] & 0xffffffu)) {
		uint32_t major = k_host_abi[0] & 0xff000000u;
		uint32_t ver = k_host_abi[0] & 0xffffffu;
		uint32_t fw_minor = w->fw_abi_vers[0] & 0xffffffu;

		while (ver > fw_minor) {
			uint32_t cand = major | ver;

			if (cand == k_incompat_abi[0] &&
			    k_host_abi[2] == k_incompat_abi[2] &&
			    k_host_abi[3] == k_incompat_abi[3] &&
			    k_host_abi[4] == k_incompat_abi[4] &&
			    k_host_abi[5] == k_incompat_abi[5])
				break;
			ver--;
		}
		out[0] = major | ver;
	}
}

static uint32_t
wmi_build_init(struct peach_wmi *w)
{
	struct peach_wmi_writer wr;
	uint8_t *fixed, *cfg, *arr;
	uint32_t chains = wmi_chain_mask(w);
	uint32_t flag1, flags2;
	uint32_t i, total;

	wmi_negotiate_abi(w, w->host_abi_vers);

	flag1 = PEACH_WMI_CFG_FLAG1_BASE;
	if (w->svc_new_htt_msg_fmt)
		flag1 |= PEACH_WMI_CFG_FLAG1_NEW_HTT_MSG_FMT;
	if (w->svc_peer_unmap_conf)
		flag1 |= PEACH_WMI_CFG_FLAG1_PEER_UNMAP_CONF;

	flags2 = PEACH_WMI_CFG_FLAGS2_BASE;
	if (w->svc_290)
		flags2 |= PEACH_WMI_CFG_FLAGS2_SVC290;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_INIT);

	fixed = wmi_struct(&wr, PEACH_WMI_TAG_INIT_CMD, 7u);
	if (fixed) {
		for (i = 0u; i < 6u; i++)
			wmi_put(fixed, i, w->host_abi_vers[i]);
		wmi_put(fixed, 6u, w->mem_chunk_count);
	}

	cfg = wmi_struct(&wr, PEACH_WMI_TAG_RESOURCE_CONFIG, PEACH_WMI_RESOURCE_CONFIG_WORDS);
	if (cfg) {
		wmi_put(cfg, 0u, PEACH_WMI_CFG_NUM_VDEVS);
		wmi_put(cfg, 1u, PEACH_WMI_CFG_NUM_PEERS);
		wmi_put(cfg, 2u, PEACH_WMI_CFG_NUM_OFFLOAD_PEERS);
		wmi_put(cfg, 3u, PEACH_WMI_CFG_NUM_OFFLOAD_REORDER_BUFS);
		wmi_put(cfg, 4u, PEACH_WMI_CFG_NUM_PEER_KEYS);
		wmi_put(cfg, 5u, PEACH_WMI_CFG_NUM_TIDS);
		wmi_put(cfg, 6u, PEACH_WMI_CFG_AST_SKID_LIMIT);
		wmi_put(cfg, 7u, chains);
		wmi_put(cfg, 8u, chains);
		wmi_put(cfg, 9u, PEACH_WMI_CFG_RX_TIMEOUT_LO_PRI);
		wmi_put(cfg, 10u, PEACH_WMI_CFG_RX_TIMEOUT_LO_PRI);
		wmi_put(cfg, 11u, PEACH_WMI_CFG_RX_TIMEOUT_LO_PRI);
		wmi_put(cfg, 12u, PEACH_WMI_CFG_RX_TIMEOUT_HI_PRI);
		wmi_put(cfg, 13u, PEACH_WMI_CFG_DECAP_ETHERNET);
		wmi_put(cfg, 14u, PEACH_WMI_CFG_SCAN_MAX_PENDING);
		wmi_put(cfg, 15u, PEACH_WMI_CFG_BMISS_OFFLOAD_VDEV);
		wmi_put(cfg, 16u, PEACH_WMI_CFG_ROAM_OFFLOAD_VDEV);
		wmi_put(cfg, 17u, PEACH_WMI_CFG_ROAM_OFFLOAD_PROFILES);
		wmi_put(cfg, 21u, PEACH_WMI_CFG_TX_DBG_LOG_SIZE);
		wmi_put(cfg, 26u, PEACH_WMI_CFG_VOW_CONFIG);
		wmi_put(cfg, 27u, PEACH_WMI_CFG_GTK_OFFLOAD_VDEV);
		wmi_put(cfg, 28u, PEACH_WMI_CFG_NUM_MSDU_DESC);
		wmi_put(cfg, 29u, PEACH_WMI_CFG_MAX_FRAG_ENTRIES);
		wmi_put(cfg, 30u, PEACH_WMI_CFG_NUM_TDLS_VDEVS);
		wmi_put(cfg, 31u, PEACH_WMI_CFG_NUM_TDLS_CONN_ENTRIES);
		wmi_put(cfg, 32u, PEACH_WMI_CFG_BEACON_TX_OFFLOAD_VDEV);
		wmi_put(cfg, 33u, PEACH_WMI_CFG_NUM_MCAST_FILTER_ENTRIES);
		wmi_put(cfg, 34u, PEACH_WMI_CFG_NUM_WOW_FILTERS);
		wmi_put(cfg, 43u, flag1);
		wmi_put(cfg, 53u, 0u);
		wmi_put(cfg, 56u, PEACH_WMI_CFG_PEER_MAP_UNMAP_VER);
		wmi_put(cfg, 59u, PEACH_WMI_CFG_EMA_MAX_PROFILE_PERIOD);
		wmi_put(cfg, 62u, PEACH_WMI_CFG_NUM_MAX_STA_VDEVS);
		wmi_put(cfg, 67u, flags2);
		wmi_put(cfg, 68u, PEACH_WMI_CFG_HOST_SERVICE_FLAGS);
		wmi_put(cfg, 69u, PEACH_WMI_CFG_W69);
		wmi_put(cfg, 81u, PEACH_WMI_CFG_STA_MLO_CONN_MAX_NUM);
	}

	arr = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, w->mem_chunk_count * 20u);
	if (arr) {
		for (i = 0u; i < w->mem_chunk_count; i++) {
			const struct peach_wmi_mem_chunk *chunk = &w->mem_chunks[i];
			uint8_t *e = arr + i * 20u;

			peach_wr32(e, (16u & PEACH_WMI_TLV_LEN_MASK) |
			    ((uint32_t)PEACH_WMI_TAG_HOST_MEMORY_CHUNK << PEACH_WMI_TLV_TAG_SHIFT));
			wmi_put(e + 4u, 0u, chunk->req_id);
			wmi_put(e + 4u, 1u, (uint32_t)(chunk->iova & 0xffffffffu));
			wmi_put(e + 4u, 2u, chunk->size);
			wmi_put(e + 4u, 3u, (uint32_t)(chunk->iova >> 32));
		}
	}

	total = wmi_end(&wr);
	w->last_init_len = total;
	w->last_init_flag1 = flag1;
	w->last_init_flags2 = flags2;
	w->peer_unmap_conf_enabled = (flag1 & PEACH_WMI_CFG_FLAG1_PEER_UNMAP_CONF) != 0u;
	return total;
}

bool
peach_wmi_bringup_ready(struct peach_wmi *w, uint32_t timeout_ms)
{
	uint64_t deadline, ext_deadline;
	uint32_t init_len, drain;

	if (!w || !w->ce || w->ce->wmi_ep < 0)
		return false;

	w->bringup_step = 1u;
	if (!w->ce->setup_sent && !peach_htc_send_setup_complete(w->ce))
		return false;

	deadline = wmi_now_us(w) + (uint64_t)timeout_ms * 1000u;

	/* 1. Wait for SERVICE_READY */
	while (!w->svc_ready_seen) {
		(void)peach_htc_poll(w->ce, NULL, NULL, NULL);
		if (w->svc_ready_seen)
			break;
		if (wmi_now_us(w) >= deadline)
			return false;
		wmi_sleep_ms(w, 1u);
	}

	/* 2. Wait for both SERVICE_READY_EXT2 and SERVICE_AVAILABLE before building WMI_INIT */
	w->bringup_step = 2u;
	ext_deadline = wmi_now_us(w) + 500000u;
	if (ext_deadline > deadline)
		ext_deadline = deadline;
	while (!(w->svc_ready_ext2_seen && w->svc_avail_seen) && wmi_now_us(w) < ext_deadline) {
		if (peach_htc_poll(w->ce, NULL, NULL, NULL) == 0u)
			wmi_sleep_ms(w, 1u);
	}
	/* Drain any immediately queued events */
	for (drain = 0u; drain < 64u && peach_htc_poll(w->ce, NULL, NULL, NULL) > 0u; drain++)
		;

	/* 3. Satisfy any host memory requests */
	w->bringup_step = 3u;
	if (w->mem_req_count > 0u && !wmi_alloc_host_mem_chunks(w))
		return false;

	/* 4. Send WMI_CMD_INIT */
	w->bringup_step = 4u;
	init_len = wmi_build_init(w);
	if (!wmi_send(w, init_len))
		return false;
#ifdef KERNEL
	hakios_pcie_say(
	    "peach: WMI_INIT sent len=%u flag1=0x%x flags2=0x%x abi=%08x:%08x fw_abi=%08x:%08x svc=%u%u%u\n",
	    init_len, w->last_init_flag1, w->last_init_flags2,
	    w->host_abi_vers[0], w->host_abi_vers[1],
	    w->fw_abi_vers[0], w->fw_abi_vers[1],
	    w->svc_new_htt_msg_fmt ? 1u : 0u,
	    w->svc_peer_unmap_conf ? 1u : 0u,
	    w->svc_290 ? 1u : 0u);
#endif

	/* 5. Wait for WMI_EVT_READY */
	w->bringup_step = 5u;
	while (!w->ready_seen) {
		(void)peach_htc_poll(w->ce, NULL, NULL, NULL);
		if (w->ready_seen)
			break;
		if (wmi_now_us(w) >= deadline)
			return false;
		wmi_sleep_ms(w, 1u);
	}

	/* Drain any immediate post-ready events (such as initial REG_CHAN_LIST_CC_EXT) */
	for (drain = 0u; drain < 64u && peach_htc_poll(w->ce, NULL, NULL, NULL) > 0u; drain++)
		;

	if (w->ready_status != 0u) {
		w->bringup_step = 6u;
		return false;
	}
#ifdef KERNEL
	hakios_pcie_say(
	    "peach: WMI_READY ok status=0x%x mac=%02x:%02x:%02x:%02x:%02x:%02x chains=%u chunks=%u\n",
	    w->ready_status,
	    w->mac[0], w->mac[1], w->mac[2], w->mac[3], w->mac[4], w->mac[5],
	    w->rf_chains, w->mem_chunk_count);
#endif
	return true;
}

/* ---- Post-READY radio setup ----------------------------------------------------------------------- */

bool
peach_wmi_set_hw_mode_dbs(struct peach_wmi *w, uint32_t timeout_ms)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd;
	uint64_t deadline;

	if (!w)
		return false;

	w->hw_mode_resp_seen = false;
	w->hw_mode_status = 0u;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_PDEV_SET_HW_MODE);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_PDEV_SET_HW_MODE_CMD, 3u);
	if (cmd) {
		wmi_put(cmd, 0u, PEACH_WMI_PDEV_ID_SOC);
		wmi_put(cmd, 1u, PEACH_WMI_HW_MODE_DBS);
		wmi_put(cmd, 2u, 0u);
	}
	if (!wmi_send(w, wmi_end(&wr)))
		return false;

	deadline = wmi_now_us(w) + (uint64_t)timeout_ms * 1000u;
	while (!w->hw_mode_resp_seen) {
		(void)peach_htc_poll(w->ce, NULL, NULL, NULL);
		if (w->hw_mode_resp_seen)
			break;
		if (wmi_now_us(w) >= deadline)
			return false;
		wmi_sleep_ms(w, 1u);
	}
	return w->hw_mode_status == 0u;
}

bool
peach_wmi_set_mac_config(struct peach_wmi *w)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd;
	uint32_t fw_bits;

	if (!w)
		return false;

	fw_bits = w->default_fw_config_bits & ~PEACH_WMI_FW_CONFIG_ASYNC_SBS_BIT;
	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_PDEV_SET_MAC_CONFIG);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_PDEV_SET_MAC_CONFIG_CMD, 3u);
	if (cmd) {
		wmi_put(cmd, 0u, PEACH_WMI_PDEV_ID_SOC);
		wmi_put(cmd, 1u, w->default_conc_scan_bits);
		wmi_put(cmd, 2u, fw_bits);
	}
	return wmi_send(w, wmi_end(&wr));
}

static bool
wmi_send_pdev_param(struct peach_wmi *w, uint32_t param, uint32_t val)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_PDEV_SET_PARAM);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_PDEV_SET_PARAM_CMD, 3u);
	if (cmd) {
		wmi_put(cmd, 0u, PEACH_WMI_PDEV_ID_SOC);
		wmi_put(cmd, 1u, param);
		wmi_put(cmd, 2u, val);
	}
	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_set_pdev_params(struct peach_wmi *w)
{
	uint32_t chains;
	uint32_t i;
	struct {
		uint32_t param;
		uint32_t val;
	} plan[8];

	if (!w)
		return false;

	chains = wmi_chain_mask(w);
	plan[0].param = PEACH_WMI_PDEV_PARAM_PMF_QOS;          plan[0].val = 1u;
	plan[1].param = PEACH_WMI_PDEV_PARAM_DYNAMIC_BW;       plan[1].val = 1u;
	plan[2].param = PEACH_WMI_PDEV_PARAM_ARP_AC_OVERRIDE;  plan[2].val = 0u;
	plan[3].param = PEACH_WMI_PDEV_PARAM_MESH_MCAST_ENABLE;plan[3].val = 1u;
	plan[4].param = PEACH_WMI_PDEV_PARAM_TX_CHAIN_MASK;    plan[4].val = chains;
	plan[5].param = PEACH_WMI_PDEV_PARAM_RX_CHAIN_MASK;    plan[5].val = chains;
	plan[6].param = PEACH_WMI_PDEV_PARAM_TX_POWER_LIMIT_2G;plan[6].val = PEACH_WMI_TX_POWER_LIMIT_DEFAULT;
	plan[7].param = PEACH_WMI_PDEV_PARAM_TX_POWER_LIMIT_5G;plan[7].val = PEACH_WMI_TX_POWER_LIMIT_DEFAULT;

	for (i = 0u; i < 8u; i++) {
		if (!wmi_send_pdev_param(w, plan[i].param, plan[i].val))
			return false;
	}
	return true;
}

static uint32_t
wmi_encode_chan_info(const struct peach_wmi_channel *ch)
{
	uint32_t info = ch->mode & PEACH_WMI_CHAN_INFO_MODE_MASK;

	if (ch->passive)
		info |= PEACH_WMI_CHAN_INFO_PASSIVE;
	if (ch->dfs)
		info |= PEACH_WMI_CHAN_INFO_DFS;
	if (ch->allow_ht)
		info |= PEACH_WMI_CHAN_INFO_ALLOW_HT;
	if (ch->allow_vht)
		info |= PEACH_WMI_CHAN_INFO_ALLOW_VHT;
	if (ch->allow_he)
		info |= PEACH_WMI_CHAN_INFO_ALLOW_HE;
	if (ch->ht40_plus && (ch->mode == PEACH_WMI_MODE_11NA_HT40 || ch->mode == PEACH_WMI_MODE_11NG_HT40))
		info |= PEACH_WMI_CHAN_INFO_HT40_PLUS;
	return info;
}

bool
peach_wmi_send_scan_chan_list(struct peach_wmi *w, const struct peach_wmi_channel *chans, uint32_t count)
{
	uint32_t sent = 0u;

	if (!w || (!chans && count > 0u))
		return false;
	if (count == 0u)
		return true;

	while (sent < count) {
		struct peach_wmi_writer wr;
		uint32_t chunk = count - sent;
		uint32_t stride = PEACH_WMI_TLV_HDR_BYTES + PEACH_WMI_CHANNEL_WORDS * 4u;
		uint8_t *cmd, *arr;
		uint32_t i;

		if (chunk > PEACH_WMI_CHAN_LIST_MAX)
			chunk = PEACH_WMI_CHAN_LIST_MAX;

		wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_SCAN_CHAN_LIST);
		cmd = wmi_struct(&wr, PEACH_WMI_TAG_SCAN_CHAN_LIST_CMD, 3u);
		if (cmd) {
			wmi_put(cmd, 0u, chunk);
			wmi_put(cmd, 1u, (sent > 0u) ? PEACH_WMI_CHAN_LIST_APPEND : 0u);
			wmi_put(cmd, 2u, PEACH_WMI_PDEV_ID_SOC);
		}
		arr = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, chunk * stride);
		if (arr) {
			for (i = 0u; i < chunk; i++) {
				const struct peach_wmi_channel *ch = &chans[sent + i];
				uint8_t *at = arr + i * stride;
				uint8_t *f = at + PEACH_WMI_TLV_HDR_BYTES;
				uint32_t max_pwr = (ch->max_power_dbm ? ch->max_power_dbm : 20u) & 0xffu;
				uint32_t reg_pwr = (ch->reg_power_dbm ? ch->reg_power_dbm : max_pwr) & 0xffu;

				peach_wr32(at, (PEACH_WMI_CHANNEL_WORDS * 4u) |
				    ((uint32_t)PEACH_WMI_TAG_CHANNEL << PEACH_WMI_TLV_TAG_SHIFT));
				wmi_put(f, 0u, ch->freq);
				wmi_put(f, 1u, ch->center_freq1 ? ch->center_freq1 : ch->freq);
				wmi_put(f, 2u, ch->center_freq2);
				wmi_put(f, 3u, wmi_encode_chan_info(ch));
				wmi_put(f, 4u, (max_pwr << 8) | (reg_pwr << 16));
				wmi_put(f, 5u, ((uint32_t)ch->ant_gain) | (max_pwr << 8));
			}
		}

		if (!wmi_send(w, wmi_end(&wr)))
			return false;
		sent += chunk;
	}
	return true;
}

/* ---- VDEV & STA powersave commands ---------------------------------------------------------------- */

bool
peach_wmi_vdev_create(struct peach_wmi *w, uint32_t vdev_id, const uint8_t mac[6])
{
	struct peach_wmi_writer wr;
	uint8_t *cmd, *arr;
	uint32_t chains, band;

	if (!w || !mac)
		return false;

	chains = wmi_chain_count(w);
	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_VDEV_CREATE);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_VDEV_CREATE_CMD, 11u);
	if (cmd) {
		wmi_put(cmd, 0u, vdev_id);
		wmi_put(cmd, 1u, PEACH_WMI_VDEV_TYPE_STA);
		wmi_put(cmd, 2u, PEACH_WMI_VDEV_SUBTYPE_NONE);
		memcpy(cmd + 3u * 4u, mac, 6u);
		wmi_put(cmd, 5u, PEACH_WMI_BAND_COUNT);
		wmi_put(cmd, 6u, PEACH_WMI_PDEV_ID_SOC);
		wmi_put(cmd, 9u, 0u);
		wmi_put(cmd, 10u, PEACH_WMI_VDEV_STATS_ID_INVALID);
	}
	arr = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, PEACH_WMI_BAND_COUNT * 16u);
	if (arr) {
		for (band = 0u; band < PEACH_WMI_BAND_COUNT; band++) {
			uint8_t *e = arr + band * 16u;

			peach_wr32(e, (12u & PEACH_WMI_TLV_LEN_MASK) |
			    ((uint32_t)PEACH_WMI_TAG_VDEV_TXRX_STREAMS << PEACH_WMI_TLV_TAG_SHIFT));
			wmi_put(e + 4u, 0u, band);
			wmi_put(e + 4u, 1u, chains);
			wmi_put(e + 4u, 2u, chains);
		}
	}
	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_vdev_delete(struct peach_wmi *w, uint32_t vdev_id)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd;

	if (!w)
		return false;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_VDEV_DELETE);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_VDEV_DELETE_CMD, 1u);
	if (cmd)
		wmi_put(cmd, 0u, vdev_id);
	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_vdev_set_param(struct peach_wmi *w, uint32_t vdev_id, uint32_t param, uint32_t val)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd;

	if (!w)
		return false;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_VDEV_SET_PARAM);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_VDEV_SET_PARAM_CMD, 3u);
	if (cmd) {
		wmi_put(cmd, 0u, vdev_id);
		wmi_put(cmd, 1u, param);
		wmi_put(cmd, 2u, val);
	}
	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_sta_ps_param(struct peach_wmi *w, uint32_t vdev_id, uint32_t param, uint32_t val)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd;

	if (!w)
		return false;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_STA_POWERSAVE_PARAM);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_STA_PS_PARAM_CMD, 3u);
	if (cmd) {
		wmi_put(cmd, 0u, vdev_id);
		wmi_put(cmd, 1u, param);
		wmi_put(cmd, 2u, val);
	}
	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_sta_ps_mode(struct peach_wmi *w, uint32_t vdev_id, uint32_t mode)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd;

	if (!w)
		return false;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_STA_POWERSAVE_MODE);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_STA_PS_MODE_CMD, 2u);
	if (cmd) {
		wmi_put(cmd, 0u, vdev_id);
		wmi_put(cmd, 1u, mode);
	}
	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_vdev_start(struct peach_wmi *w, uint32_t vdev_id, const struct peach_wmi_channel *ch,
    uint32_t beacon_int, uint32_t dtim_period, bool ldpc_rx)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd, *chan, *mlo;
	uint32_t chains;

	(void)ldpc_rx;
	if (!w || !ch)
		return false;

	chains = wmi_chain_count(w);
	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_VDEV_START);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_VDEV_START_CMD, PEACH_WMI_VDEV_START_WORDS);
	if (cmd) {
		wmi_put(cmd, 0u, vdev_id);
		wmi_put(cmd, 2u, beacon_int ? beacon_int : 100u);
		wmi_put(cmd, 3u, dtim_period ? dtim_period : 1u);
		wmi_put(cmd, 4u, PEACH_WMI_VDEV_START_LDPC_RX);
		wmi_put(cmd, 5u, 0u);
		wmi_put(cmd, 18u, chains);
		wmi_put(cmd, 19u, chains);
		wmi_put(cmd, 27u, 0xffffffffu);
		wmi_put(cmd, 28u, PEACH_WMI_MBSSID_NON_MBSSID_AP);
	}
	chan = wmi_struct(&wr, PEACH_WMI_TAG_CHANNEL, PEACH_WMI_CHANNEL_WORDS);
	if (chan) {
		uint32_t max_pwr = ch->max_power_dbm ? ch->max_power_dbm : 20u;
		uint32_t reg_pwr = ch->reg_power_dbm ? ch->reg_power_dbm : max_pwr;

		wmi_put(chan, 0u, ch->freq);
		wmi_put(chan, 1u, ch->center_freq1 ? ch->center_freq1 : ch->freq);
		wmi_put(chan, 2u, ch->center_freq2);
		wmi_put(chan, 3u, ch->mode & PEACH_WMI_CHAN_INFO_MODE_MASK);
		wmi_put(chan, 4u, ((max_pwr & 0xffu) << 8) | ((reg_pwr & 0xffu) << 16));
		wmi_put(chan, 5u, ((uint32_t)ch->ant_gain) | ((max_pwr & 0xffu) << 8));
	}
	(void)wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, 0u);
	mlo = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, PEACH_WMI_TLV_HDR_BYTES + 8u);
	if (mlo) {
		peach_wr32(mlo, 8u | ((uint32_t)PEACH_WMI_TAG_MLO_VDEV_START_PARAMS << PEACH_WMI_TLV_TAG_SHIFT));
		wmi_put(mlo + 4u, 0u, 0u);
		wmi_put(mlo + 4u, 1u, PEACH_WMI_MLO_LINK_ID_INVALID);
	}
	(void)wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, 0u);
	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_vdev_up(struct peach_wmi *w, uint32_t vdev_id, uint32_t aid, const uint8_t bssid[6])
{
	struct peach_wmi_writer wr;
	uint8_t *cmd;

	if (!w || !bssid)
		return false;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_VDEV_UP);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_VDEV_UP_CMD, PEACH_WMI_VDEV_UP_WORDS);
	if (cmd) {
		wmi_put(cmd, 0u, vdev_id);
		wmi_put(cmd, 1u, aid);
		memcpy(cmd + 2u * 4u, bssid, 6u);
	}
	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_vdev_down(struct peach_wmi *w, uint32_t vdev_id)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd;

	if (!w)
		return false;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_VDEV_DOWN);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_VDEV_DOWN_CMD, 1u);
	if (cmd)
		wmi_put(cmd, 0u, vdev_id);
	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_vdev_stop(struct peach_wmi *w, uint32_t vdev_id)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd;

	if (!w)
		return false;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_VDEV_STOP);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_VDEV_STOP_CMD, 1u);
	if (cmd)
		wmi_put(cmd, 0u, vdev_id);
	return wmi_send(w, wmi_end(&wr));
}

/* ---- Scan commands -------------------------------------------------------------------------------- */

bool
peach_wmi_start_scan(struct peach_wmi *w, uint32_t vdev_id, uint32_t scan_id,
    const uint16_t *freqs, uint32_t freq_count,
    const uint8_t *ssid, uint8_t ssid_len,
    bool passive, uint32_t dwell_ms, bool associated)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd, *ch_arr, *ssid_arr, *bssid_arr;
	uint32_t i;
	bool has_ssid = (ssid != NULL && ssid_len > 0u);
	uint32_t clamped_ssid = (ssid_len > 32u) ? 32u : (uint32_t)ssid_len;

	if (!w || (!freqs && freq_count > 0u))
		return false;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_START_SCAN);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_START_SCAN_CMD, PEACH_WMI_START_SCAN_WORDS);
	if (cmd) {
		uint32_t active_dwell = dwell_ms ? dwell_ms : 40u;
		uint32_t passive_dwell = (passive && dwell_ms) ? dwell_ms : 110u;
		uint32_t min_rest = associated ? 50u : 20u;
		uint32_t max_rest = associated ? 250u : 40u;
		uint32_t ctrl_flags;

		if (passive) {
			ctrl_flags = PEACH_WMI_SCAN_FLAG_PASSIVE |
			    PEACH_WMI_SCAN_FLAG_OFDM_RATES |
			    PEACH_WMI_SCAN_FLAG_CHAN_STAT_EV;
		} else if (!has_ssid) {
			ctrl_flags = PEACH_WMI_SCAN_FLAG_BCAST_PROBE_REQ |
			    PEACH_WMI_SCAN_FLAG_CCK_RATES |
			    PEACH_WMI_SCAN_FLAG_OFDM_RATES |
			    PEACH_WMI_SCAN_FLAG_CHAN_STAT_EV |
			    PEACH_WMI_SCAN_FLAG_FILTER_PROBE_REQ;
		} else {
			ctrl_flags = PEACH_WMI_SCAN_FLAG_CCK_RATES |
			    PEACH_WMI_SCAN_FLAG_OFDM_RATES |
			    PEACH_WMI_SCAN_FLAG_CHAN_STAT_EV |
			    PEACH_WMI_SCAN_FLAG_FILTER_PROBE_REQ;
		}

		wmi_put(cmd, 0u, PEACH_WMI_SCAN_ID_PREFIX | (scan_id & 0x0fffu));
		wmi_put(cmd, 1u, PEACH_WMI_SCAN_REQUESTOR_ID);
		wmi_put(cmd, 2u, vdev_id);
		wmi_put(cmd, 3u, 1u);     /* scan_priority = LOW (ColorOS default) */
		wmi_put(cmd, 4u, 0x1ffu); /* notify_scan_events bits 0..8 (ColorOS ucfg_scan_psoc_open) */
		wmi_put(cmd, 5u, active_dwell);
		wmi_put(cmd, 6u, passive_dwell);
		wmi_put(cmd, 7u, min_rest);
		wmi_put(cmd, 8u, max_rest);
		wmi_put(cmd, 9u, passive ? 0u : (active_dwell / 2u));
		wmi_put(cmd, 12u, 12000u);
		wmi_put(cmd, 13u, 0u);
		wmi_put(cmd, 14u, ctrl_flags);
		wmi_put(cmd, 16u, freq_count);
		wmi_put(cmd, 17u, 1u);
		wmi_put(cmd, 18u, has_ssid ? 1u : 0u);
		wmi_put(cmd, 19u, 0u);
		wmi_put(cmd, 20u, passive ? 0u : 2u);
		wmi_put(cmd, 34u, passive ? PEACH_WMI_SCAN_FLAG_EXT_PASSIVE : 0u);
		wmi_put(cmd, 35u, active_dwell);
		wmi_put(cmd, 36u, 40u);
		wmi_put(cmd, 37u, 40u);
		wmi_put(cmd, 38u, 0u);
		wmi_put(cmd, 39u, 0u);
	}

	ch_arr = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_UINT32, freq_count * 4u);
	if (ch_arr) {
		for (i = 0u; i < freq_count; i++)
			wmi_put(ch_arr, i, (uint32_t)freqs[i]);
	}

	ssid_arr = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_FIXED_STRUCT, has_ssid ? 36u : 0u);
	if (ssid_arr && has_ssid) {
		wmi_put(ssid_arr, 0u, clamped_ssid);
		memcpy(ssid_arr + 4u, ssid, clamped_ssid);
	}

	bssid_arr = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_FIXED_STRUCT, 8u);
	if (bssid_arr)
		memset(bssid_arr, 0xff, 6u);

	(void)wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_BYTE, 0u);
	/* 4 trailing ColorOS Peach v2 empty TLVs: 6G/chan_ext, phymode, short SSID, RNR/ext */
	(void)wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, 0u);
	(void)wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_BYTE, 0u);
	(void)wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_FIXED_STRUCT, 0u);
	(void)wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_FIXED_STRUCT, 0u);
	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_stop_scan(struct peach_wmi *w, uint32_t vdev_id, uint32_t scan_id)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd;

	if (!w)
		return false;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_STOP_SCAN);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_STOP_SCAN_CMD, 5u);
	if (cmd) {
		wmi_put(cmd, 0u, PEACH_WMI_SCAN_REQUESTOR_ID);
		wmi_put(cmd, 1u, PEACH_WMI_SCAN_ID_PREFIX | (scan_id & 0x0fffu));
		wmi_put(cmd, 2u, PEACH_WMI_STOP_SCAN_ONE);
		wmi_put(cmd, 3u, vdev_id);
		wmi_put(cmd, 4u, PEACH_WMI_PDEV_ID_SOC);
	}
	return wmi_send(w, wmi_end(&wr));
}

/* ---- Peer, Assoc, Reorder, Keys, Mgmt TX & Stats -------------------------------------------------- */

bool
peach_wmi_peer_create(struct peach_wmi *w, uint32_t vdev_id, const uint8_t mac[6])
{
	struct peach_wmi_writer wr;
	uint8_t *cmd, *mlo;

	if (!w || !mac)
		return false;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_PEER_CREATE);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_PEER_CREATE_CMD, PEACH_WMI_PEER_CREATE_WORDS);
	if (cmd) {
		wmi_put(cmd, 0u, vdev_id);
		memcpy(cmd + 1u * 4u, mac, 6u);
		wmi_put(cmd, 3u, PEACH_WMI_PEER_TYPE_DEFAULT);
	}
	mlo = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, PEACH_WMI_TLV_HDR_BYTES + 4u);
	if (mlo) {
		peach_wr32(mlo, 4u | ((uint32_t)PEACH_WMI_TAG_MLO_PEER_CREATE_PARAMS << PEACH_WMI_TLV_TAG_SHIFT));
		wmi_put(mlo + 4u, 0u, 0u);
	}
	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_peer_delete(struct peach_wmi *w, uint32_t vdev_id, const uint8_t mac[6])
{
	struct peach_wmi_writer wr;
	uint8_t *cmd;

	if (!w || !mac)
		return false;

	/* Matches ColorOS send_peer_delete_cmd_tlv: 3w fixed struct + trailing empty MLO ARRAY_STRUCT */
	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_PEER_DELETE);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_PEER_DELETE_CMD, 3u);
	if (cmd) {
		wmi_put(cmd, 0u, vdev_id);
		memcpy(cmd + 1u * 4u, mac, 6u);
	}
	(void)wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, 0u);
	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_peer_unmap_response(struct peach_wmi *w, uint32_t peer_id)
{
	struct peach_wmi_writer wr;
	uint8_t *ids;

	if (!w)
		return false;

	/* Matches ColorOS send_peer_unmap_conf_cmd_tlv: empty 0x309 struct + ARRAY_UINT32(peer_id) */
	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_PEER_UNMAP_RESPONSE);
	(void)wmi_tlv(&wr, PEACH_WMI_TAG_PEER_UNMAP_RESPONSE_CMD, 0u);
	ids = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_UINT32, 4u);
	if (ids)
		wmi_put(ids, 0u, peer_id);
	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_peer_set_param(struct peach_wmi *w, uint32_t vdev_id, const uint8_t mac[6],
    uint32_t param, uint32_t val)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd;

	if (!w || !mac)
		return false;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_PEER_SET_PARAM);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_PEER_SET_PARAM_CMD, 5u);
	if (cmd) {
		wmi_put(cmd, 0u, vdev_id);
		memcpy(cmd + 1u * 4u, mac, 6u);
		wmi_put(cmd, 3u, param);
		wmi_put(cmd, 4u, val);
	}
	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_peer_assoc(struct peach_wmi *w, const struct peach_wmi_peer_assoc *p)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd, *leg, *ht, *vht, *mlo;
	uint32_t leg_n, ht_n, nss;

	if (!w || !p)
		return false;

	leg_n = (p->legacy_rate_count > 16u) ? 16u : p->legacy_rate_count;
	ht_n = (p->ht_rate_count > 16u) ? 16u : p->ht_rate_count;
	nss = p->nss ? p->nss : 1u;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_PEER_ASSOC);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_PEER_ASSOC_CMD, PEACH_WMI_PEER_ASSOC_WORDS);
	if (cmd) {
		memcpy(cmd, p->bssid, 6u);
		wmi_put(cmd, 2u, p->vdev_id);
		wmi_put(cmd, 3u, p->new_assoc ? 1u : 0u);
		wmi_put(cmd, 4u, p->aid);
		wmi_put(cmd, 5u, p->peer_flags);
		wmi_put(cmd, 6u, p->cap_info);
		wmi_put(cmd, 7u, p->listen_interval);
		wmi_put(cmd, 8u, p->ht_caps);
		wmi_put(cmd, 9u, p->max_mpdu);
		wmi_put(cmd, 10u, p->mpdu_density);
		wmi_put(cmd, 11u, p->rate_caps);
		wmi_put(cmd, 12u, nss);
		wmi_put(cmd, 13u, p->vht_caps);
		wmi_put(cmd, 14u, p->phymode);
		wmi_put(cmd, 17u, leg_n);
		wmi_put(cmd, 18u, ht_n);
		wmi_put(cmd, 43u, p->peer_flags_ext);
		wmi_put(cmd, 44u, 0xffffffffu);
		wmi_put(cmd, 62u, nss);
	}

	leg = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_BYTE, leg_n);
	if (leg && leg_n > 0u)
		memcpy(leg, p->legacy_rates, leg_n);

	ht = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_BYTE, ht_n);
	if (ht && ht_n > 0u)
		memcpy(ht, p->ht_rates, ht_n);

	vht = wmi_struct(&wr, PEACH_WMI_TAG_VHT_RATE_SET, PEACH_WMI_VHT_RATE_SET_WORDS);
	if (vht && ((p->peer_flags & PEACH_WMI_PEER_FLAG_VHT) != 0u || p->rx_mcs_set || p->tx_mcs_set)) {
		wmi_put(vht, 0u, p->rx_max_rate);
		wmi_put(vht, 1u, p->rx_mcs_set);
		wmi_put(vht, 2u, p->tx_max_rate);
		wmi_put(vht, 3u, p->tx_mcs_set);
	}

	/* TLVs 5..9 in exact ColorOS order: HE, MLO params (64B), EHT, MLO partners, T2LM */
	(void)wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, 0u);
	mlo = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, PEACH_WMI_TLV_HDR_BYTES + 64u);
	if (mlo) {
		peach_wr32(mlo, 64u | ((uint32_t)PEACH_WMI_TAG_MLO_PEER_ASSOC_PARAMS << PEACH_WMI_TLV_TAG_SHIFT));
	}
	(void)wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, 0u);
	(void)wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, 0u);
	(void)wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_STRUCT, 0u);

	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_peer_reorder_queue_setup(struct peach_wmi *w, uint32_t vdev_id, const uint8_t mac[6],
    uint32_t tid, uint64_t qdesc_iova, uint32_t qnum, bool ba_valid, uint32_t ba_win)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd;

	if (!w || !mac)
		return false;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_PEER_REORDER_QUEUE_SETUP);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_REORDER_QUEUE_SETUP_CMD, PEACH_WMI_REORDER_QUEUE_SETUP_WORDS);
	if (cmd) {
		wmi_put(cmd, 0u, vdev_id);
		memcpy(cmd + 1u * 4u, mac, 6u);
		wmi_put(cmd, 3u, tid);
		wmi_put(cmd, 4u, (uint32_t)(qdesc_iova & 0xffffffffu));
		wmi_put(cmd, 5u, (uint32_t)(qdesc_iova >> 32));
		wmi_put(cmd, 6u, qnum);
		wmi_put(cmd, 7u, ba_valid ? 1u : 0u);
		wmi_put(cmd, 8u, ba_win);
	}
	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_install_key(struct peach_wmi *w, const struct peach_wmi_key_cfg *cfg)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd, *key_bytes;
	bool ok;

	if (!w || !cfg || (cfg->key_len > 0u && !cfg->key))
		return false;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_VDEV_INSTALL_KEY);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_VDEV_INSTALL_KEY_CMD, PEACH_WMI_INSTALL_KEY_WORDS);
	if (cmd) {
		wmi_put(cmd, 0u, cfg->vdev_id);
		memcpy(cmd + 1u * 4u, cfg->peer_mac, 6u);
		wmi_put(cmd, 3u, cfg->key_idx);
		wmi_put(cmd, 4u, cfg->pairwise ? PEACH_WMI_KEY_PAIRWISE : PEACH_WMI_KEY_GROUP);
		wmi_put(cmd, 5u, cfg->cipher);
		wmi_put(cmd, 6u, (uint32_t)(cfg->rsc & 0xffffffffu));
		wmi_put(cmd, 7u, (uint32_t)(cfg->rsc >> 32));
		wmi_put(cmd, 20u, cfg->key_len);
		wmi_put(cmd, 21u, (cfg->cipher == PEACH_WMI_CIPHER_TKIP) ? PEACH_WMI_TKIP_MIC_BYTES : 0u);
		wmi_put(cmd, 22u, (cfg->cipher == PEACH_WMI_CIPHER_TKIP) ? PEACH_WMI_TKIP_MIC_BYTES : 0u);
	}
	key_bytes = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_BYTE, cfg->key_len);
	if (key_bytes && cfg->key_len > 0u)
		memcpy(key_bytes, cfg->key, cfg->key_len);

	ok = wmi_send(w, wmi_end(&wr));

	/* Scrub key bytes from scratch buffer immediately after handing to CE TX */
	memset(w->tx_buf, 0, sizeof(w->tx_buf));
	return ok;
}

bool
peach_wmi_mgmt_tx(struct peach_wmi *w, uint32_t vdev_id, uint32_t desc_id, uint32_t freq,
    uint64_t frame_iova, const uint8_t *frame, uint32_t frame_len)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd, *inl;
	uint32_t inline_len;

	if (!w || !frame || !frame_len)
		return false;

	inline_len = (frame_len < PEACH_WMI_MGMT_TX_INLINE_MAX) ? frame_len : PEACH_WMI_MGMT_TX_INLINE_MAX;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_MGMT_TX_SEND);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_MGMT_TX_SEND_CMD, PEACH_WMI_MGMT_TX_WORDS);
	if (cmd) {
		wmi_put(cmd, 0u, vdev_id);
		wmi_put(cmd, 1u, desc_id);
		wmi_put(cmd, 2u, freq);
		wmi_put(cmd, 3u, (uint32_t)(frame_iova & 0xffffffffu));
		wmi_put(cmd, 4u, (uint32_t)((frame_iova >> 32) & 0x1fu));
		wmi_put(cmd, 5u, frame_len);
		wmi_put(cmd, 6u, inline_len);
		wmi_put(cmd, 7u, 0u);
	}
	inl = wmi_tlv(&wr, PEACH_WMI_TAG_ARRAY_BYTE, inline_len);
	if (inl && inline_len > 0u)
		memcpy(inl, frame, inline_len);
	(void)wmi_struct(&wr, PEACH_WMI_TAG_MGMT_TX_SEND_PARAMS, 2u);

	return wmi_send(w, wmi_end(&wr));
}

bool
peach_wmi_request_stats(struct peach_wmi *w, uint32_t stats_mask, uint32_t vdev_id)
{
	struct peach_wmi_writer wr;
	uint8_t *cmd;

	if (!w)
		return false;

	wmi_begin(&wr, w->tx_buf, sizeof(w->tx_buf), PEACH_WMI_CMD_REQUEST_STATS);
	cmd = wmi_struct(&wr, PEACH_WMI_TAG_REQUEST_STATS_CMD, 5u);
	if (cmd) {
		wmi_put(cmd, 0u, stats_mask);
		wmi_put(cmd, 1u, vdev_id);
		wmi_put(cmd, 4u, PEACH_WMI_PDEV_ID_SOC);
	}
	return wmi_send(w, wmi_end(&wr));
}
