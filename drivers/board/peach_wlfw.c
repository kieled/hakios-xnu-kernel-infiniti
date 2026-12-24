/*
 * WCN7861 (17cb:110e, Peach v2) QRTR + QMI WLFW bring-up over MHI IPCR.
 *
 * Self-contained QRTR v1/v2 client (reusing board/qrtr_frame.h) with the Peach P21
 * flow-control fix (RESUME_TX from our client port naming our local node & port),
 * a bounded QMI TLV wire codec, and the Peach v2 WLFW handshake (0x0057 -> 0x0022)
 * driving the radio to FW_READY and MISSION mode. Does not touch board/qmi.c's
 * global GLINK transport so ADSP/MPSS/BT coexist cleanly.
 */
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "peach.h"
#include "qrtr_frame.h"
#include "time.h"

extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

/* ---- protocol constants --------------------------------------------------------------------------- */

#define PEACH_QRTR_LOCAL_NODE      QRTR_US        /* 1 */
#define PEACH_QRTR_CLIENT_PORT     0x4001u
#define PEACH_QRTR_CTRL_PORT       QRTR_CONTROL   /* 0xfffffffe */
#define PEACH_QRTR_NODE_BCAST      0xffffffffu
#define PEACH_QRTR_HDR_LEN         32u            /* sizeof(struct qrtr_header) */
#define PEACH_QRTR_CTRL_LEN        20u            /* sizeof(struct qrtr_control) */

#define PEACH_WLFW_SERVICE_ID      0x0045u        /* WLFW service 69 */
#define PEACH_WLFW_VERSION         1u
#define PEACH_WLFW_INSTANCE        1u
#define PEACH_WLFW_INSTANCE_WORD   (PEACH_WLFW_VERSION | (PEACH_WLFW_INSTANCE << 8)) /* 0x0101 */

#define PEACH_QMI_HDR_LEN          7u
#define PEACH_QMI_TLV_HDR_LEN      3u
#define PEACH_QMI_FLAG_REQ         0u
#define PEACH_QMI_FLAG_RESP        2u
#define PEACH_QMI_FLAG_IND         4u
#define PEACH_QMI_TLV_RESULT       0x02u
#define PEACH_QMI_RESULT_SUCCESS   0u

/* WLFW QMI message identifiers (Peach v2 / QCC2072 / WCN7861) */
#define WLFW_IND_REGISTER_REQ      0x0020u
#define WLFW_WLAN_MODE_REQ         0x0022u
#define WLFW_WLAN_CFG_REQ          0x0023u
#define WLFW_CAP_REQ               0x0024u
#define WLFW_BDF_DOWNLOAD_REQ      0x0025u
#define WLFW_WLAN_INI_REQ          0x002fu
#define WLFW_HOST_CAP_REQ          0x0034u
#define WLFW_REQUEST_MEM_IND       0x0035u
#define WLFW_RESPOND_MEM_REQ       0x0036u
#define WLFW_FW_MEM_READY_IND      0x0037u
#define WLFW_FW_READY_IND          0x0038u
#define WLFW_FW_INIT_DONE_IND      0x0039u
#define WLFW_M3_INFO_REQ           0x003cu
#define WLFW_QDSS_DOWNLOAD_REQ     0x0044u
#define WLFW_CAL_DONE_IND          0x004bu
#define WLFW_PHY_CAP_REQ           0x0057u
#define WLFW_AUX_UC_INFO_REQ       0x005au

#define WLFW_CLIENT_ID             0x4b4e454cu
#define WLFW_HOST_CAP_NM_MODEM     0x0eu          /* CSTATE(0x04) | INT_SLEEP_CLK(0x02) | PCIE_GLOBAL_RESET(0x08) */
#define WLFW_FEATURE_PERST_NO_PULL (1ULL << 4)
#define WLFW_FEATURE_AUX_UC        (1ULL << 6)
#define WLFW_FEATURE_LIST          (WLFW_FEATURE_PERST_NO_PULL | WLFW_FEATURE_AUX_UC)

#define WLFW_MEM_HOST_DDR          1u
#define WLFW_MEM_BDF               2u
#define WLFW_MEM_M3_DUMP           3u
#define WLFW_MEM_CALDB             4u
#define WLFW_MEM_MLO_GLOBAL        8u
#define WLFW_MEM_PAGEABLE          9u
#define WLFW_MEM_LPASS_SHARED      11u
#define WLFW_MAX_MEM_REGIONS       52u
#define WLFW_MAX_MEM_CFGS          2u
#define WLFW_MEM_CHUNK_LIMIT       (2u * 1024u * 1024u)

#define WLFW_BDF_TYPE_BIN          0u
#define WLFW_BDF_TYPE_ELF          1u
#define WLFW_BDF_TYPE_REGDB        4u
#define WLFW_MAX_SEG_BYTES         6144u
#define WLFW_BOARD_ID_DEFAULT      0xffu
#define WLFW_BOARD_FILE_LIMIT      (256u * 1024u)

#define WLFW_MODE_MISSION          0u
#define WLFW_MODE_OFF              4u

#define PEACH_IPCR_BUF_SIZE        8192u
#define PEACH_TX_TIMEOUT_MS        2000u
#define PEACH_POLL_SLICE_MS        50u
#define PEACH_DISCOVER_TIMEOUT_MS  5000u
#define PEACH_PHY_CAP_TIMEOUT_MS   2000u
#define PEACH_REQ_TIMEOUT_MS       5000u
#define PEACH_MEM_IND_TIMEOUT_MS   10000u
#define PEACH_FW_READY_TIMEOUT_MS  15000u
#define PEACH_QDSS_TIMEOUT_MS      2000u
#define PEACH_STOP_TIMEOUT_MS      2000u

#define PEACH_FW_DIR               "fw/peach"

/* ---- Peach / QCC2072 CE pipe & service tables (WifiHw.h) ------------------------------------------ */

struct peach_ce_pipe_cfg {
	uint32_t pipe;
	uint32_t dir;       /* 1=IN, 2=OUT, 3=INOUT, 4=H2H */
	uint32_t entries;
	uint32_t bytes_max;
	uint32_t flags;     /* 8=NO_INTR */
};

struct peach_ce_svc_cfg {
	uint32_t service;
	uint32_t dir;
	uint32_t pipe;
};

static const struct peach_ce_pipe_cfg peach_ce_pipes[9] = {
	{ 0u, 2u,  32u,  2048u, 0u }, /* CE0: control out */
	{ 1u, 1u,  32u,  2048u, 0u }, /* CE1: control/data in */
	{ 2u, 1u,  32u,  3520u, 0u }, /* CE2: WMI/ctrl in */
	{ 3u, 2u,  32u,  3520u, 0u }, /* CE3: WMI out */
	{ 4u, 2u, 256u,   256u, 8u }, /* CE4: HTT data out (NO_INTR) */
	{ 5u, 1u,  32u,  2048u, 0u }, /* CE5: pktlog in */
	{ 6u, 3u,  32u, 16384u, 0u }, /* CE6: FW internal copies */
	{ 7u, 4u,   0u,     0u, 8u }, /* CE7: host-to-host (NO_INTR) */
	{ 8u, 3u,  32u, 16384u, 0u }, /* CE8: data accelerator */
};

static const struct peach_ce_svc_cfg peach_ce_svcs[14] = {
	{ 0x0104u, 2u, 3u }, { 0x0104u, 1u, 2u }, /* WMI_DATA_VO */
	{ 0x0102u, 2u, 3u }, { 0x0102u, 1u, 2u }, /* WMI_DATA_BK */
	{ 0x0101u, 2u, 3u }, { 0x0101u, 1u, 2u }, /* WMI_DATA_BE */
	{ 0x0103u, 2u, 3u }, { 0x0103u, 1u, 2u }, /* WMI_DATA_VI */
	{ 0x0100u, 2u, 3u }, { 0x0100u, 1u, 2u }, /* WMI_CONTROL */
	{ 0x0001u, 2u, 0u }, { 0x0001u, 1u, 2u }, /* CTRL */
	{ 0x0300u, 2u, 4u }, { 0x0300u, 1u, 1u }, /* HTT_DATA */
};

/* ---- little-endian wire helpers ------------------------------------------------------------------- */

static inline uint16_t
peach_rd_le16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t
peach_rd_le32(const uint8_t *p)
{
	return (uint32_t)peach_rd_le16(p) | ((uint32_t)peach_rd_le16(p + 2) << 16);
}

static inline void
peach_wr_le16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v & 0xffu);
	p[1] = (uint8_t)((v >> 8) & 0xffu);
}

static inline void
peach_wr_le32(uint8_t *p, uint32_t v)
{
	peach_wr_le16(p, (uint16_t)(v & 0xffffu));
	peach_wr_le16(p + 2, (uint16_t)((v >> 16) & 0xffffu));
}

/* ---- self-contained QMI TLV wire codec (~140 LOC) ------------------------------------------------- */

struct peach_qmi_writer {
	uint8_t  *buf;
	uint32_t  cap;
	uint32_t  len;
	uint32_t  open_off;   /* byte offset of open TLV length field, or 0 */
	bool      overflow;
};

struct peach_qmi_msg {
	uint8_t        flags;
	uint16_t       txn_id;
	uint16_t       msg_id;
	uint16_t       tlv_len;
	const uint8_t *tlvs;
};

struct peach_qmi_cursor {
	const uint8_t *data;
	uint32_t       len;
	uint32_t       pos;
	bool           bad;
};

static void
peach_qmi_w_begin(struct peach_qmi_writer *w, uint8_t *buf, uint32_t cap,
    uint8_t flags, uint16_t txn_id, uint16_t msg_id)
{
	w->buf = buf;
	w->cap = cap;
	w->len = 0u;
	w->open_off = 0u;
	w->overflow = false;
	if (buf == NULL || cap < PEACH_QMI_HDR_LEN) {
		w->overflow = true;
		return;
	}
	buf[0] = flags;
	peach_wr_le16(buf + 1, txn_id);
	peach_wr_le16(buf + 3, msg_id);
	peach_wr_le16(buf + 5, 0u);
	w->len = PEACH_QMI_HDR_LEN;
}

static void
peach_qmi_w_tlv_begin(struct peach_qmi_writer *w, uint8_t tag)
{
	if (w->overflow) {
		return;
	}
	if (w->open_off != 0u || PEACH_QMI_TLV_HDR_LEN > w->cap - w->len) {
		w->overflow = true;
		return;
	}
	w->buf[w->len] = tag;
	w->buf[w->len + 1u] = 0u;
	w->buf[w->len + 2u] = 0u;
	w->open_off = w->len + 1u;
	w->len += PEACH_QMI_TLV_HDR_LEN;
}

static void
peach_qmi_w_raw(struct peach_qmi_writer *w, const void *src, uint32_t n)
{
	if (w->overflow) {
		return;
	}
	if (w->open_off == 0u || n > w->cap - w->len) {
		w->overflow = true;
		return;
	}
	if (n > 0u) {
		memcpy(w->buf + w->len, src, n);
		w->len += n;
	}
}

static void
peach_qmi_w_le(struct peach_qmi_writer *w, uint64_t val, uint32_t nbytes)
{
	if (w->overflow) {
		return;
	}
	if (w->open_off == 0u || nbytes == 0u || nbytes > 8u || nbytes > w->cap - w->len) {
		w->overflow = true;
		return;
	}
	for (uint32_t i = 0u; i < nbytes; i++) {
		w->buf[w->len + i] = (uint8_t)((val >> (8u * i)) & 0xffu);
	}
	w->len += nbytes;
}

static void
peach_qmi_w_tlv_end(struct peach_qmi_writer *w)
{
	uint32_t tlen;

	if (w->overflow || w->open_off == 0u) {
		return;
	}
	tlen = w->len - (w->open_off + 2u);
	if (tlen > 0xffffu) {
		w->overflow = true;
		return;
	}
	peach_wr_le16(w->buf + w->open_off, (uint16_t)tlen);
	w->open_off = 0u;
}

static void
peach_qmi_w_u8(struct peach_qmi_writer *w, uint8_t tag, uint8_t v)
{
	peach_qmi_w_tlv_begin(w, tag);
	peach_qmi_w_le(w, v, 1u);
	peach_qmi_w_tlv_end(w);
}

static void
peach_qmi_w_u32(struct peach_qmi_writer *w, uint8_t tag, uint32_t v)
{
	peach_qmi_w_tlv_begin(w, tag);
	peach_qmi_w_le(w, v, 4u);
	peach_qmi_w_tlv_end(w);
}

static void
peach_qmi_w_u64(struct peach_qmi_writer *w, uint8_t tag, uint64_t v)
{
	peach_qmi_w_tlv_begin(w, tag);
	peach_qmi_w_le(w, v, 8u);
	peach_qmi_w_tlv_end(w);
}

static void
peach_qmi_w_str(struct peach_qmi_writer *w, uint8_t tag, const char *s, uint32_t limit)
{
	peach_qmi_w_tlv_begin(w, tag);
	for (uint32_t i = 0u; s != NULL && i < limit && s[i] != '\0'; i++) {
		peach_qmi_w_le(w, (uint8_t)s[i], 1u);
	}
	peach_qmi_w_tlv_end(w);
}

static void
peach_qmi_w_bytes_u16(struct peach_qmi_writer *w, uint8_t tag, const uint8_t *data, uint32_t len)
{
	peach_qmi_w_tlv_begin(w, tag);
	peach_qmi_w_le(w, len, 2u);
	peach_qmi_w_raw(w, data, len);
	peach_qmi_w_tlv_end(w);
}

static uint32_t
peach_qmi_w_end(struct peach_qmi_writer *w)
{
	uint32_t payload;

	if (w->overflow || w->open_off != 0u || w->len < PEACH_QMI_HDR_LEN) {
		return 0u;
	}
	payload = w->len - PEACH_QMI_HDR_LEN;
	if (payload > 0xffffu) {
		return 0u;
	}
	peach_wr_le16(w->buf + 5, (uint16_t)payload);
	return w->len;
}

static bool
peach_qmi_parse(const uint8_t *buf, uint32_t len, struct peach_qmi_msg *m)
{
	uint32_t at = 0u;

	if (buf == NULL || m == NULL || len < PEACH_QMI_HDR_LEN) {
		return false;
	}
	m->flags = buf[0];
	m->txn_id = peach_rd_le16(buf + 1);
	m->msg_id = peach_rd_le16(buf + 3);
	m->tlv_len = peach_rd_le16(buf + 5);
	if ((uint32_t)m->tlv_len > len - PEACH_QMI_HDR_LEN) {
		return false;
	}
	m->tlvs = buf + PEACH_QMI_HDR_LEN;

	/* Validate every TLV boundary so truncated/corrupted TLVs are rejected up front. */
	while (at < m->tlv_len) {
		uint32_t tlen;

		if (m->tlv_len - at < PEACH_QMI_TLV_HDR_LEN) {
			return false;
		}
		tlen = peach_rd_le16(m->tlvs + at + 1u);
		if (tlen > m->tlv_len - at - PEACH_QMI_TLV_HDR_LEN) {
			return false;
		}
		at += PEACH_QMI_TLV_HDR_LEN + tlen;
	}
	return true;
}

static const uint8_t *
peach_qmi_find_tlv(const struct peach_qmi_msg *m, uint8_t tag, uint32_t *size_out)
{
	uint32_t at = 0u;

	if (m == NULL) {
		return NULL;
	}
	while (at + PEACH_QMI_TLV_HDR_LEN <= m->tlv_len) {
		uint32_t tlen = peach_rd_le16(m->tlvs + at + 1u);

		if (tlen > m->tlv_len - at - PEACH_QMI_TLV_HDR_LEN) {
			return NULL;
		}
		if (m->tlvs[at] == tag) {
			if (size_out != NULL) {
				*size_out = tlen;
			}
			return m->tlvs + at + PEACH_QMI_TLV_HDR_LEN;
		}
		at += PEACH_QMI_TLV_HDR_LEN + tlen;
	}
	return NULL;
}

static bool
peach_qmi_read_scalar(const struct peach_qmi_msg *m, uint8_t tag, uint32_t nbytes, uint64_t *out)
{
	uint32_t sz = 0u;
	const uint8_t *p = peach_qmi_find_tlv(m, tag, &sz);
	uint64_t v = 0u;

	if (p == NULL || sz != nbytes || nbytes == 0u || nbytes > 8u) {
		return false;
	}
	for (uint32_t i = 0u; i < nbytes; i++) {
		v |= (uint64_t)p[i] << (8u * i);
	}
	if (out != NULL) {
		*out = v;
	}
	return true;
}

static bool
peach_qmi_read_u8(const struct peach_qmi_msg *m, uint8_t tag, uint8_t *out)
{
	uint64_t v = 0u;

	if (!peach_qmi_read_scalar(m, tag, 1u, &v)) {
		return false;
	}
	if (out != NULL) {
		*out = (uint8_t)v;
	}
	return true;
}

static bool
peach_qmi_read_u32(const struct peach_qmi_msg *m, uint8_t tag, uint32_t *out)
{
	uint64_t v = 0u;

	if (!peach_qmi_read_scalar(m, tag, 4u, &v)) {
		return false;
	}
	if (out != NULL) {
		*out = (uint32_t)v;
	}
	return true;
}

static bool
peach_qmi_read_u64(const struct peach_qmi_msg *m, uint8_t tag, uint64_t *out)
{
	return peach_qmi_read_scalar(m, tag, 8u, out);
}

static bool
peach_qmi_read_result(const struct peach_qmi_msg *m, uint16_t *result_out, uint16_t *error_out)
{
	uint32_t sz = 0u;
	const uint8_t *p = peach_qmi_find_tlv(m, PEACH_QMI_TLV_RESULT, &sz);

	if (p == NULL || sz != 4u) {
		return false;
	}
	if (result_out != NULL) {
		*result_out = peach_rd_le16(p);
	}
	if (error_out != NULL) {
		*error_out = peach_rd_le16(p + 2);
	}
	return true;
}

static void
peach_qmi_cursor_init(struct peach_qmi_cursor *c, const struct peach_qmi_msg *m, uint8_t tag)
{
	c->len = 0u;
	c->pos = 0u;
	c->data = peach_qmi_find_tlv(m, tag, &c->len);
	c->bad = (c->data == NULL);
}

static uint64_t
peach_qmi_cursor_take(struct peach_qmi_cursor *c, uint32_t nbytes)
{
	uint64_t v = 0u;

	if (c->bad || nbytes == 0u || nbytes > 8u || nbytes > c->len - c->pos) {
		c->bad = true;
		return 0u;
	}
	for (uint32_t i = 0u; i < nbytes; i++) {
		v |= (uint64_t)c->data[c->pos + i] << (8u * i);
	}
	c->pos += nbytes;
	return v;
}

/* ---- WLFW client state ---------------------------------------------------------------------------- */

struct peach_wlfw_mem_region {
	uint32_t size;
	uint32_t type;
	uint32_t iova;
	void    *va;
};

struct peach_wlfw_state {
	/* QRTR link & discovery state */
	uint32_t remote_node;
	bool     hello_sent;
	bool     hello_rx;
	bool     wlfw_found;
	bool     wlfw_exact;
	uint32_t wlfw_node;
	uint32_t wlfw_port;
	uint32_t wlfw_instance;

	/* Peach P21 flow-control retry state */
	bool     resume_owed;
	uint32_t resume_dst_node;
	uint32_t resume_dst_port;
	uint32_t resume_our_port;

	/* Counters */
	uint32_t rx_packets;
	uint32_t rx_data;
	uint32_t rx_confirms;
	uint32_t resumes_sent;
	uint32_t rx_bad;
	uint32_t tx_packets;

	/* Out-of-order indication latches */
	bool     got_req_mem_ind;
	bool     got_mem_ready_ind;
	bool     got_fw_ready_ind;
	bool     got_fw_init_done_ind;
	bool     mem_parse_failed;
	bool     mem_delayed;
	uint32_t mem_req_count;
	uint64_t fw_ready_ms;

	/* Allocated WLFW regions */
	struct peach_wlfw_mem_region regions[WLFW_MAX_MEM_REGIONS];
	uint32_t region_count;

	/* Capabilities reported by firmware */
	uint8_t  phy_radios;
	bool     phy_single_mlo;
	bool     have_phy_board;
	uint32_t phy_board_id;

	uint32_t chip_id;
	uint32_t chip_family;
	uint32_t board_id;
	uint32_t soc_id;
	uint32_t fw_version;
	uint32_t otp_version;
	uint32_t voltage_mv;
	uint8_t  num_macs;
	bool     have_mac;
	uint8_t  mac_addr[6];
	uint64_t fw_status;
	uint64_t fw_caps;
	char     fw_build_ts[33];
	char     fw_build_id[129];

	/* Transaction & mission state */
	uint16_t next_txn;
	bool     in_mission;
	uint64_t start_us;

	/* Static packet buffers (never placed on the 16 KiB kernel stack) */
	uint8_t  tx_buf[PEACH_IPCR_BUF_SIZE];
	uint8_t  rx_buf[PEACH_IPCR_BUF_SIZE];
	uint8_t  ctrl_buf[PEACH_QRTR_HDR_LEN + PEACH_QRTR_CTRL_LEN];
};

static struct peach_wlfw_state peach_wlfw;

static uint64_t
wlfw_elapsed_ms(void)
{
	uint64_t now = now_us();

	return (now >= peach_wlfw.start_us) ? ((now - peach_wlfw.start_us) / 1000ULL) : 0ULL;
}

static uint32_t
wlfw_pow2_align(uint32_t size)
{
	uint32_t align = 4096u;
	const uint32_t max_align = 2u * 1024u * 1024u;

	while (align < size && align < max_align) {
		align <<= 1;
	}
	return align;
}

static const char *
wlfw_mem_type_name(uint32_t type)
{
	switch (type) {
	case WLFW_MEM_HOST_DDR:     return "HOST_DDR";
	case WLFW_MEM_BDF:          return "BDF";
	case WLFW_MEM_M3_DUMP:      return "M3_DUMP";
	case WLFW_MEM_CALDB:        return "CALDB";
	case WLFW_MEM_MLO_GLOBAL:   return "MLO_GLOBAL";
	case WLFW_MEM_PAGEABLE:     return "PAGEABLE";
	case WLFW_MEM_LPASS_SHARED: return "LPASS_SHARED";
	default:                    return "OTHER";
	}
}

static bool
wlfw_mem_type_wanted(uint32_t type)
{
	return type == WLFW_MEM_HOST_DDR || type == WLFW_MEM_M3_DUMP ||
	    type == WLFW_MEM_CALDB || type == WLFW_MEM_PAGEABLE ||
	    type == WLFW_MEM_LPASS_SHARED;
}

static void
wlfw_sanitize_str(char *dst, size_t cap, const uint8_t *src, uint32_t len)
{
	size_t i = 0u;

	if (cap == 0u) {
		return;
	}
	for (; i + 1u < cap && i < len && src[i] != 0u; i++) {
		uint8_t ch = src[i];
		dst[i] = (ch >= 0x20u && ch < 0x7fu) ? (char)ch : '?';
	}
	dst[i] = '\0';
}

/* ---- QRTR over MHI IPCR transport ----------------------------------------------------------------- */

static bool
wlfw_qrtr_send_raw(uint8_t *frame_buf, uint32_t frame_cap, uint32_t type,
    uint32_t from_port, uint32_t to_node, uint32_t to_port,
    uint32_t payload_len, uint32_t timeout_ms)
{
	uint32_t padded = (payload_len + 3u) & ~3u;

	if (padded < payload_len || PEACH_QRTR_HDR_LEN + padded > frame_cap) {
		return false;
	}
	peach_wr_le32(frame_buf + 0u,  1u);                    /* version 1 */
	peach_wr_le32(frame_buf + 4u,  type);
	peach_wr_le32(frame_buf + 8u,  PEACH_QRTR_LOCAL_NODE);
	peach_wr_le32(frame_buf + 12u, from_port);
	peach_wr_le32(frame_buf + 16u, 0u);                    /* confirm_rx = 0 */
	peach_wr_le32(frame_buf + 20u, payload_len);
	peach_wr_le32(frame_buf + 24u, to_node);
	peach_wr_le32(frame_buf + 28u, to_port);
	if (padded > payload_len) {
		memset(frame_buf + PEACH_QRTR_HDR_LEN + payload_len, 0, padded - payload_len);
	}
	if (!peach_mhi_ipcr_send(frame_buf, PEACH_QRTR_HDR_LEN + padded, timeout_ms)) {
		return false;
	}
	peach_wlfw.tx_packets++;
	return true;
}

static bool
wlfw_qrtr_send_hello(void)
{
	uint8_t *payload = peach_wlfw.ctrl_buf + PEACH_QRTR_HDR_LEN;

	memset(payload, 0, PEACH_QRTR_CTRL_LEN);
	peach_wr_le32(payload + 0u, QRTR_HELLO);
	if (!wlfw_qrtr_send_raw(peach_wlfw.ctrl_buf, sizeof(peach_wlfw.ctrl_buf),
	    QRTR_HELLO, PEACH_QRTR_CTRL_PORT, peach_wlfw.remote_node, PEACH_QRTR_CTRL_PORT,
	    PEACH_QRTR_CTRL_LEN, PEACH_TX_TIMEOUT_MS)) {
		return false;
	}
	peach_wlfw.hello_sent = true;
	return true;
}

/*
 * Critical Peach P21 flow-control fix:
 * When the endpoint sets confirm_rx != 0 on a DATA packet to our client port, it pauses
 * transmission after 10 packets until it receives a RESUME_TX packet sent FROM our_port
 * TO the sender's (node, port), with control payload { QRTR_RESUME_TX, local_node, our_port }.
 */
static bool
wlfw_qrtr_send_resume_tx(uint32_t dst_node, uint32_t dst_port, uint32_t our_port)
{
	uint8_t *payload = peach_wlfw.ctrl_buf + PEACH_QRTR_HDR_LEN;

	memset(payload, 0, PEACH_QRTR_CTRL_LEN);
	peach_wr_le32(payload + 0u, QRTR_RESUME_TX);
	peach_wr_le32(payload + 4u, PEACH_QRTR_LOCAL_NODE);
	peach_wr_le32(payload + 8u, our_port);

	if (wlfw_qrtr_send_raw(peach_wlfw.ctrl_buf, sizeof(peach_wlfw.ctrl_buf),
	    QRTR_RESUME_TX, our_port, dst_node, dst_port,
	    PEACH_QRTR_CTRL_LEN, PEACH_TX_TIMEOUT_MS)) {
		peach_wlfw.resumes_sent++;
		peach_wlfw.resume_owed = false;
		return true;
	}
	peach_wlfw.resume_owed = true;
	peach_wlfw.resume_dst_node = dst_node;
	peach_wlfw.resume_dst_port = dst_port;
	peach_wlfw.resume_our_port = our_port;
	return false;
}

static void
wlfw_qrtr_flush_resume(void)
{
	if (peach_wlfw.resume_owed) {
		(void)wlfw_qrtr_send_resume_tx(peach_wlfw.resume_dst_node,
		    peach_wlfw.resume_dst_port, peach_wlfw.resume_our_port);
	}
}

static bool
wlfw_qrtr_decode(const uint8_t *buf, uint32_t len, struct qrtr_header *hdr, uint32_t *at_out)
{
	enum qrtr_frame_result r = qrtr_frame(buf, len, hdr, at_out);

	if (r != QRTR_FRAME_OK) {
		/* Handle QRTR v2 option-word count (4 * opt_words) if qrtr_frame saw byte length mismatch. */
		if (len >= 16u && buf[0] == 3u) {
			uint32_t hdr_len = 16u + 4u * (uint32_t)buf[3];
			uint32_t sz = peach_rd_le32(buf + 4u);

			if (sz > 0u && hdr_len <= len && sz <= len - hdr_len) {
				memset(hdr, 0, sizeof(*hdr));
				hdr->version = 2u;
				hdr->type = buf[1];
				hdr->confirm = buf[2] & 1u;
				hdr->size = sz;
				hdr->from_node = peach_rd_le16(buf + 8u);
				hdr->from_port = peach_rd_le16(buf + 10u);
				hdr->to_node = peach_rd_le16(buf + 12u);
				hdr->to_port = peach_rd_le16(buf + 14u);
				if (hdr->from_port == 0xfffeu || hdr->from_port == 0xffffu) {
					hdr->from_port = PEACH_QRTR_CTRL_PORT;
				}
				if (hdr->to_port == 0xfffeu || hdr->to_port == 0xffffu) {
					hdr->to_port = PEACH_QRTR_CTRL_PORT;
				}
				*at_out = hdr_len;
				return true;
			}
		}
		return false;
	}
	/* Normalize QRTR v2 0xffff control port alias used by Qualcomm firmware. */
	if (hdr->version == 2u) {
		if (hdr->from_port == 0xffffu) {
			hdr->from_port = PEACH_QRTR_CTRL_PORT;
		}
		if (hdr->to_port == 0xffffu) {
			hdr->to_port = PEACH_QRTR_CTRL_PORT;
		}
	}
	return true;
}

static void
wlfw_qrtr_handle_ctrl(const struct qrtr_header *hdr, const uint8_t *payload)
{
	if (hdr->size < 4u) {
		peach_wlfw.rx_bad++;
		return;
	}
	switch (hdr->type) {
	case QRTR_HELLO:
		peach_wlfw.remote_node = hdr->from_node;
		peach_wlfw.hello_rx = true;
		if (!peach_wlfw.hello_sent) {
			(void)wlfw_qrtr_send_hello();
		}
		break;

	case QRTR_NEW_SERVER:
		if (hdr->size >= PEACH_QRTR_CTRL_LEN) {
			uint32_t svc  = peach_rd_le32(payload + 4u);
			uint32_t ins  = peach_rd_le32(payload + 8u);
			uint32_t node = peach_rd_le32(payload + 12u);
			uint32_t port = peach_rd_le32(payload + 16u);

			if (svc == 0u && ins == 0u && node == 0u && port == 0u) {
				break;
			}
			if (svc == PEACH_WLFW_SERVICE_ID) {
				if (ins == PEACH_WLFW_INSTANCE_WORD) {
					peach_wlfw.wlfw_node = node;
					peach_wlfw.wlfw_port = port;
					peach_wlfw.wlfw_instance = ins;
					peach_wlfw.wlfw_found = true;
					peach_wlfw.wlfw_exact = true;
				} else if (!peach_wlfw.wlfw_exact) {
					peach_wlfw.wlfw_node = node;
					peach_wlfw.wlfw_port = port;
					peach_wlfw.wlfw_instance = ins;
					peach_wlfw.wlfw_found = true;
				}
			}
		}
		break;

	case QRTR_DEL_SERVER:
		if (hdr->size >= PEACH_QRTR_CTRL_LEN) {
			uint32_t node = peach_rd_le32(payload + 12u);
			uint32_t port = peach_rd_le32(payload + 16u);

			if (peach_wlfw.wlfw_found &&
			    node == peach_wlfw.wlfw_node && port == peach_wlfw.wlfw_port) {
				hakios_pcie_say("pcie: wlfw: DEL_SERVER for node %u port %u\n", node, port);
				peach_wlfw.wlfw_found = false;
				peach_wlfw.wlfw_exact = false;
			}
		}
		break;

	case QRTR_BYE:
		if (hdr->from_node == peach_wlfw.remote_node) {
			hakios_pcie_say("pcie: wlfw: QRTR BYE from node %u\n", hdr->from_node);
			peach_wlfw.hello_rx = false;
			peach_wlfw.wlfw_found = false;
			peach_wlfw.wlfw_exact = false;
		}
		break;

	case QRTR_RESUME_TX:
	default:
		break;
	}
}

/* ---- QMI indication handling ---------------------------------------------------------------------- */

static void
wlfw_handle_request_mem_ind(const struct peach_qmi_msg *m)
{
	struct peach_qmi_cursor c;
	uint32_t count;
	uint64_t total_req = 0u, total_alloc = 0u;

	peach_qmi_cursor_init(&c, m, 0x01u);
	if (c.bad) {
		hakios_pcie_say("pcie: wlfw: REQUEST_MEM_IND missing TLV 0x01\n");
		peach_wlfw.mem_parse_failed = true;
		return;
	}
	count = (uint32_t)peach_qmi_cursor_take(&c, 1u);
	if (c.bad || count == 0u || count > WLFW_MAX_MEM_REGIONS) {
		hakios_pcie_say("pcie: wlfw: REQUEST_MEM_IND invalid count=%u\n", count);
		peach_wlfw.mem_parse_failed = true;
		return;
	}

	peach_wlfw.mem_req_count++;
	peach_wlfw.region_count = 0u;
	peach_wlfw.mem_delayed = false;

	for (uint32_t i = 0u; i < count; i++) {
		struct peach_wlfw_mem_region reg;
		uint32_t cfg_cnt;

		memset(&reg, 0, sizeof(reg));
		reg.size = (uint32_t)peach_qmi_cursor_take(&c, 4u);
		reg.type = (uint32_t)peach_qmi_cursor_take(&c, 4u);
		cfg_cnt = (uint32_t)peach_qmi_cursor_take(&c, 1u);
		if (c.bad || cfg_cnt > WLFW_MAX_MEM_CFGS) {
			hakios_pcie_say("pcie: wlfw: REQUEST_MEM_IND bad region %u cfg_cnt=%u\n", i, cfg_cnt);
			peach_wlfw.mem_parse_failed = true;
			return;
		}
		for (uint32_t k = 0u; k < cfg_cnt; k++) {
			(void)peach_qmi_cursor_take(&c, 8u); /* offset */
			(void)peach_qmi_cursor_take(&c, 4u); /* size */
			(void)peach_qmi_cursor_take(&c, 1u); /* secure_flag */
		}
		if (c.bad) {
			hakios_pcie_say("pcie: wlfw: REQUEST_MEM_IND truncated at region %u\n", i);
			peach_wlfw.mem_parse_failed = true;
			return;
		}

		total_req += reg.size;
		if (reg.size > 0u && wlfw_mem_type_wanted(reg.type)) {
			uint32_t align = wlfw_pow2_align(reg.size);
			uint32_t iova = 0u;
			void *va = NULL;

			if (!peach_mhi_dma_alloc(reg.size, align, &iova, &va) || iova == 0u || va == NULL) {
				if (reg.size > WLFW_MEM_CHUNK_LIMIT) {
					hakios_pcie_say("pcie: wlfw: region[%u] type=%u (%s) size=%u > 2MiB failed, requesting split\n",
					    i, reg.type, wlfw_mem_type_name(reg.type), reg.size);
					peach_wlfw.mem_delayed = true;
				} else {
					hakios_pcie_say("pcie: wlfw: DMA alloc FAILED for region[%u] type=%u (%s) size=%u\n",
					    i, reg.type, wlfw_mem_type_name(reg.type), reg.size);
					peach_wlfw.mem_parse_failed = true;
					return;
				}
			} else {
				memset(va, 0, reg.size);
				peach_mhi_dma_clean(va, reg.size);
				reg.iova = iova;
				reg.va = va;
				total_alloc += reg.size;
			}
		}
		hakios_pcie_say("pcie: wlfw: mem[%u] type=%u (%s) size=%u (0x%x) -> iova=0x%08x\n",
		    i, reg.type, wlfw_mem_type_name(reg.type), reg.size, reg.size, reg.iova);
		peach_wlfw.regions[peach_wlfw.region_count++] = reg;
	}

	hakios_pcie_say("pcie: wlfw: REQUEST_MEM_IND count=%u req=%llu KiB alloc=%llu KiB%s\n",
	    count, (unsigned long long)(total_req / 1024u),
	    (unsigned long long)(total_alloc / 1024u),
	    peach_wlfw.mem_delayed ? " [delayed-split]" : "");
	peach_wlfw.got_req_mem_ind = true;
}

static void
wlfw_handle_indication(const struct peach_qmi_msg *m)
{
	switch (m->msg_id) {
	case WLFW_REQUEST_MEM_IND:
		wlfw_handle_request_mem_ind(m);
		break;
	case WLFW_FW_MEM_READY_IND:
		peach_wlfw.got_mem_ready_ind = true;
		hakios_pcie_say("pcie: wlfw: FW_MEM_READY_IND (+%llu ms)\n",
		    (unsigned long long)wlfw_elapsed_ms());
		break;
	case WLFW_FW_READY_IND:
		peach_wlfw.fw_ready_ms = wlfw_elapsed_ms();
		peach_wlfw.got_fw_ready_ind = true;
		hakios_pcie_say("pcie: wlfw: FW_READY_IND (+%llu ms, resumes=%u)\n",
		    (unsigned long long)peach_wlfw.fw_ready_ms, peach_wlfw.resumes_sent);
		break;
	case WLFW_FW_INIT_DONE_IND:
		peach_wlfw.got_fw_init_done_ind = true;
		hakios_pcie_say("pcie: wlfw: FW_INIT_DONE_IND (+%llu ms)\n",
		    (unsigned long long)wlfw_elapsed_ms());
		break;
	case WLFW_CAL_DONE_IND:
		hakios_pcie_say("pcie: wlfw: CAL_DONE_IND (+%llu ms)\n",
		    (unsigned long long)wlfw_elapsed_ms());
		break;
	default:
		hakios_pcie_say("pcie: wlfw: ignoring indication msg=0x%04x len=%u\n",
		    m->msg_id, m->tlv_len);
		break;
	}
}

/* ---- QRTR/QMI poll loop --------------------------------------------------------------------------- */

static bool
wlfw_poll_until(bool want_resp, uint16_t exp_txn, uint16_t exp_msg,
    const bool *flag_ptr, uint32_t timeout_ms, struct peach_qmi_msg *resp_out)
{
	uint64_t t0_us = now_us();
	uint64_t logical_ms = 0u;

	for (;;) {
		if (flag_ptr != NULL && *flag_ptr) {
			return true;
		}
		if (peach_wlfw.mem_parse_failed) {
			return false;
		}
		wlfw_qrtr_flush_resume();

		uint64_t real_ms = (now_us() >= t0_us) ? ((now_us() - t0_us) / 1000ULL) : 0ULL;
		uint64_t elapsed = (real_ms > logical_ms) ? real_ms : logical_ms;
		if (elapsed >= timeout_ms) {
			return false;
		}
		uint32_t rem = (uint32_t)(timeout_ms - elapsed);
		uint32_t slice = (rem > PEACH_POLL_SLICE_MS) ? PEACH_POLL_SLICE_MS : rem;
		if (slice == 0u) {
			slice = 1u;
		}

		int n = peach_mhi_ipcr_recv(peach_wlfw.rx_buf, sizeof(peach_wlfw.rx_buf), slice);
		if (n < 0) {
			hakios_pcie_say("pcie: wlfw: IPCR recv failed (%d)\n", n);
			return false;
		}
		if (n == 0) {
			logical_ms += slice;
			if (!peach_mhi_check_alive()) {
				hakios_pcie_say("pcie: wlfw: MHI link dead during wait\n");
				return false;
			}
			continue;
		}

		struct qrtr_header hdr;
		uint32_t at = 0u;

		if (!wlfw_qrtr_decode(peach_wlfw.rx_buf, (uint32_t)n, &hdr, &at)) {
			peach_wlfw.rx_bad++;
			continue;
		}
		peach_wlfw.rx_packets++;

		const uint8_t *payload = peach_wlfw.rx_buf + at;
		if (hdr.type != QRTR_DATA) {
			wlfw_qrtr_handle_ctrl(&hdr, payload);
			continue;
		}

		peach_wlfw.rx_data++;
		if (hdr.confirm != 0u) {
			peach_wlfw.rx_confirms++;
			(void)wlfw_qrtr_send_resume_tx(hdr.from_node, hdr.from_port, hdr.to_port);
		}
		if (hdr.to_port != PEACH_QRTR_CLIENT_PORT) {
			continue;
		}

		struct peach_qmi_msg qmsg;
		if (!peach_qmi_parse(payload, hdr.size, &qmsg)) {
			peach_wlfw.rx_bad++;
			hakios_pcie_say("pcie: wlfw: malformed QMI packet (%u bytes)\n", hdr.size);
			continue;
		}
		if (qmsg.flags == PEACH_QMI_FLAG_IND) {
			wlfw_handle_indication(&qmsg);
			if (peach_wlfw.mem_parse_failed) {
				return false;
			}
			if (flag_ptr != NULL && *flag_ptr) {
				return true;
			}
			continue;
		}
		if (want_resp && qmsg.flags == PEACH_QMI_FLAG_RESP &&
		    qmsg.txn_id == exp_txn && qmsg.msg_id == exp_msg) {
			if (resp_out != NULL) {
				*resp_out = qmsg;
			}
			return true;
		}
	}
}

static uint16_t
wlfw_alloc_txn(void)
{
	peach_wlfw.next_txn++;
	if (peach_wlfw.next_txn == 0u) {
		peach_wlfw.next_txn = 1u;
	}
	return peach_wlfw.next_txn;
}

static bool
wlfw_send_qmi_req(struct peach_qmi_writer *w, uint16_t txn_id, uint16_t msg_id,
    uint32_t timeout_ms, struct peach_qmi_msg *resp_out)
{
	uint32_t qmi_len = peach_qmi_w_end(w);

	if (qmi_len == 0u) {
		hakios_pcie_say("pcie: wlfw: QMI encode overflow for msg 0x%04x\n", msg_id);
		return false;
	}
	wlfw_qrtr_flush_resume();
	if (!wlfw_qrtr_send_raw(peach_wlfw.tx_buf, sizeof(peach_wlfw.tx_buf),
	    QRTR_DATA, PEACH_QRTR_CLIENT_PORT, peach_wlfw.wlfw_node, peach_wlfw.wlfw_port,
	    qmi_len, PEACH_TX_TIMEOUT_MS)) {
		hakios_pcie_say("pcie: wlfw: IPCR TX failed for msg 0x%04x\n", msg_id);
		return false;
	}
	return wlfw_poll_until(true, txn_id, msg_id, NULL, timeout_ms, resp_out);
}

static bool
wlfw_check_result(const char *name, const struct peach_qmi_msg *resp,
    uint16_t *res_out, uint16_t *err_out)
{
	uint16_t res = 0u, err = 0u;

	if (!peach_qmi_read_result(resp, &res, &err)) {
		hakios_pcie_say("pcie: wlfw: %s missing result TLV 0x02\n", name);
		return false;
	}
	if (res_out != NULL) {
		*res_out = res;
	}
	if (err_out != NULL) {
		*err_out = err;
	}
	if (res != PEACH_QMI_RESULT_SUCCESS) {
		hakios_pcie_say("pcie: wlfw: %s failed (result=%u err=0x%x)\n", name, res, err);
		return false;
	}
	return true;
}

/* ---- WLFW handshake steps ------------------------------------------------------------------------- */

static bool
wlfw_discover_service(void)
{
	if (!wlfw_qrtr_send_hello()) {
		hakios_pcie_say("pcie: wlfw: QRTR HELLO TX failed\n");
		return false;
	}
	if (!wlfw_poll_until(false, 0u, 0u, &peach_wlfw.wlfw_exact, PEACH_DISCOVER_TIMEOUT_MS, NULL)) {
		if (!peach_wlfw.wlfw_found) {
			hakios_pcie_say("pcie: wlfw: timeout waiting for QRTR WLFW service 0x45\n");
			return false;
		}
		hakios_pcie_say("pcie: wlfw: using fallback WLFW instance 0x%x (expected 0x%x)\n",
		    peach_wlfw.wlfw_instance, PEACH_WLFW_INSTANCE_WORD);
	}
	hakios_pcie_say("pcie: wlfw: service 0x45 inst=0x%x at node %u port %u (+%llu ms)\n",
	    peach_wlfw.wlfw_instance, peach_wlfw.wlfw_node, peach_wlfw.wlfw_port,
	    (unsigned long long)wlfw_elapsed_ms());
	return true;
}

static bool
wlfw_step_phy_cap(void)
{
	struct peach_qmi_writer w;
	struct peach_qmi_msg resp;
	uint16_t txn = wlfw_alloc_txn();
	uint16_t res = 0u, err = 0u;

	peach_qmi_w_begin(&w, peach_wlfw.tx_buf + PEACH_QRTR_HDR_LEN,
	    sizeof(peach_wlfw.tx_buf) - PEACH_QRTR_HDR_LEN,
	    PEACH_QMI_FLAG_REQ, txn, WLFW_PHY_CAP_REQ);

	if (!wlfw_send_qmi_req(&w, txn, WLFW_PHY_CAP_REQ, PEACH_PHY_CAP_TIMEOUT_MS, &resp)) {
		if (!peach_mhi_check_alive()) {
			return false;
		}
		hakios_pcie_say("pcie: wlfw: PHY_CAP_REQ (0x0057) no answer (non-fatal)\n");
		return true;
	}
	if (peach_qmi_read_result(&resp, &res, &err) && res == PEACH_QMI_RESULT_SUCCESS) {
		uint8_t mlo = 0u;

		(void)peach_qmi_read_u8(&resp, 0x10u, &peach_wlfw.phy_radios);
		if (peach_qmi_read_u32(&resp, 0x11u, &peach_wlfw.phy_board_id)) {
			peach_wlfw.have_phy_board = true;
		}
		if (peach_qmi_read_u8(&resp, 0x13u, &mlo)) {
			peach_wlfw.phy_single_mlo = (mlo != 0u);
		}
		hakios_pcie_say("pcie: wlfw: PHY_CAP radios=%u phy_board=0x%x mlo=%u\n",
		    peach_wlfw.phy_radios, peach_wlfw.phy_board_id,
		    peach_wlfw.phy_single_mlo ? 1u : 0u);
	} else {
		hakios_pcie_say("pcie: wlfw: PHY_CAP_REQ refused (res=%u err=0x%x, non-fatal)\n", res, err);
	}
	return true;
}

static bool
wlfw_step_ind_register(void)
{
	struct peach_qmi_writer w;
	struct peach_qmi_msg resp;
	uint16_t txn = wlfw_alloc_txn();

	peach_qmi_w_begin(&w, peach_wlfw.tx_buf + PEACH_QRTR_HDR_LEN,
	    sizeof(peach_wlfw.tx_buf) - PEACH_QRTR_HDR_LEN,
	    PEACH_QMI_FLAG_REQ, txn, WLFW_IND_REGISTER_REQ);
	peach_qmi_w_u8(&w, 0x10u, 1u);             /* fw_ready */
	peach_qmi_w_u32(&w, 0x15u, WLFW_CLIENT_ID);
	peach_qmi_w_u8(&w, 0x16u, 1u);             /* request_mem */
	peach_qmi_w_u8(&w, 0x17u, 1u);             /* fw_mem_ready */
	peach_qmi_w_u8(&w, 0x18u, 1u);             /* fw_init_done */
	peach_qmi_w_u8(&w, 0x1bu, 1u);             /* cal_done */

	if (!wlfw_send_qmi_req(&w, txn, WLFW_IND_REGISTER_REQ, PEACH_REQ_TIMEOUT_MS, &resp)) {
		hakios_pcie_say("pcie: wlfw: IND_REGISTER_REQ (0x0020) timeout\n");
		return false;
	}
	if (!wlfw_check_result("IND_REGISTER_REQ", &resp, NULL, NULL)) {
		return false;
	}
	(void)peach_qmi_read_u64(&resp, 0x10u, &peach_wlfw.fw_status);
	return true;
}

static bool
wlfw_step_host_cap(void)
{
	struct peach_qmi_writer w;
	struct peach_qmi_msg resp;
	uint16_t txn = wlfw_alloc_txn();

	peach_qmi_w_begin(&w, peach_wlfw.tx_buf + PEACH_QRTR_HDR_LEN,
	    sizeof(peach_wlfw.tx_buf) - PEACH_QRTR_HDR_LEN,
	    PEACH_QMI_FLAG_REQ, txn, WLFW_HOST_CAP_REQ);
	peach_qmi_w_u32(&w, 0x10u, 1u);                       /* num_clients = 1 */
	peach_qmi_w_u8(&w, 0x13u, WLFW_HOST_CAP_NM_MODEM);    /* 0x0e */
	peach_qmi_w_u8(&w, 0x14u, 1u);                        /* bdf_support */
	peach_qmi_w_u8(&w, 0x16u, 1u);                        /* m3_support */
	peach_qmi_w_u8(&w, 0x17u, 1u);                        /* m3_cache_support */
	peach_qmi_w_u8(&w, 0x1au, 0u);                        /* cal_done = 0 */
	peach_qmi_w_u8(&w, 0x1cu, 0u);                        /* mem_cfg_mode = 0 */
	peach_qmi_w_u64(&w, 0x27u, WLFW_FEATURE_LIST);        /* PERST_NO_PULL | AUX_UC */

	if (!wlfw_send_qmi_req(&w, txn, WLFW_HOST_CAP_REQ, PEACH_REQ_TIMEOUT_MS, &resp)) {
		hakios_pcie_say("pcie: wlfw: HOST_CAP_REQ (0x0034) timeout\n");
		return false;
	}
	return wlfw_check_result("HOST_CAP_REQ", &resp, NULL, NULL);
}

static bool
wlfw_step_memory_exchange(void)
{
	for (uint32_t round = 0u; round < 2u; round++) {
		struct peach_qmi_writer w;
		struct peach_qmi_msg resp;
		uint16_t txn;
		uint16_t res = 0u, err = 0u;

		if (!wlfw_poll_until(false, 0u, 0u, &peach_wlfw.got_req_mem_ind,
		    PEACH_MEM_IND_TIMEOUT_MS, NULL)) {
			hakios_pcie_say("pcie: wlfw: REQUEST_MEM_IND (0x0035) timeout/failed\n");
			return false;
		}
		peach_wlfw.got_req_mem_ind = false;

		txn = wlfw_alloc_txn();
		peach_qmi_w_begin(&w, peach_wlfw.tx_buf + PEACH_QRTR_HDR_LEN,
		    sizeof(peach_wlfw.tx_buf) - PEACH_QRTR_HDR_LEN,
		    PEACH_QMI_FLAG_REQ, txn, WLFW_RESPOND_MEM_REQ);
		peach_qmi_w_tlv_begin(&w, 0x01u);
		if (peach_wlfw.mem_delayed) {
			peach_qmi_w_le(&w, 0u, 1u);
		} else {
			peach_qmi_w_le(&w, peach_wlfw.region_count, 1u);
			for (uint32_t i = 0u; i < peach_wlfw.region_count; i++) {
				peach_qmi_w_le(&w, (uint64_t)peach_wlfw.regions[i].iova, 8u);
				peach_qmi_w_le(&w, peach_wlfw.regions[i].size, 4u);
				peach_qmi_w_le(&w, peach_wlfw.regions[i].type, 4u);
				peach_qmi_w_le(&w, 0u, 1u); /* restore = 0 */
			}
		}
		peach_qmi_w_tlv_end(&w);

		if (!wlfw_send_qmi_req(&w, txn, WLFW_RESPOND_MEM_REQ, PEACH_REQ_TIMEOUT_MS, &resp)) {
			hakios_pcie_say("pcie: wlfw: RESPOND_MEM_REQ (0x0036) timeout\n");
			return false;
		}
		if (!peach_qmi_read_result(&resp, &res, &err)) {
			hakios_pcie_say("pcie: wlfw: RESPOND_MEM_REQ missing result TLV\n");
			return false;
		}
		if (res != PEACH_QMI_RESULT_SUCCESS) {
			if (peach_wlfw.mem_delayed && round == 0u) {
				peach_wlfw.mem_delayed = false;
				continue;
			}
			hakios_pcie_say("pcie: wlfw: RESPOND_MEM_REQ failed (res=%u err=0x%x)\n", res, err);
			return false;
		}
		break;
	}

	if (!wlfw_poll_until(false, 0u, 0u, &peach_wlfw.got_mem_ready_ind,
	    PEACH_MEM_IND_TIMEOUT_MS, NULL)) {
		hakios_pcie_say("pcie: wlfw: FW_MEM_READY_IND (0x0037) timeout\n");
		return false;
	}
	return true;
}

static bool
wlfw_step_cap(void)
{
	struct peach_qmi_writer w;
	struct peach_qmi_msg resp;
	struct peach_qmi_cursor c;
	uint16_t txn = wlfw_alloc_txn();
	uint32_t sz = 0u;
	const uint8_t *p;

	peach_qmi_w_begin(&w, peach_wlfw.tx_buf + PEACH_QRTR_HDR_LEN,
	    sizeof(peach_wlfw.tx_buf) - PEACH_QRTR_HDR_LEN,
	    PEACH_QMI_FLAG_REQ, txn, WLFW_CAP_REQ);

	if (!wlfw_send_qmi_req(&w, txn, WLFW_CAP_REQ, PEACH_REQ_TIMEOUT_MS, &resp)) {
		hakios_pcie_say("pcie: wlfw: CAP_REQ (0x0024) timeout\n");
		return false;
	}
	if (!wlfw_check_result("CAP_REQ", &resp, NULL, NULL)) {
		return false;
	}

	peach_qmi_cursor_init(&c, &resp, 0x10u);
	if (!c.bad) {
		peach_wlfw.chip_id = (uint32_t)peach_qmi_cursor_take(&c, 4u);
		peach_wlfw.chip_family = (uint32_t)peach_qmi_cursor_take(&c, 4u);
	}
	peach_wlfw.board_id = WLFW_BOARD_ID_DEFAULT;
	peach_qmi_cursor_init(&c, &resp, 0x11u);
	if (!c.bad) {
		uint32_t bid = (uint32_t)peach_qmi_cursor_take(&c, 4u);
		if (!c.bad) {
			peach_wlfw.board_id = bid;
		}
	}
	peach_qmi_cursor_init(&c, &resp, 0x12u);
	if (!c.bad) {
		peach_wlfw.soc_id = (uint32_t)peach_qmi_cursor_take(&c, 4u);
	}
	peach_qmi_cursor_init(&c, &resp, 0x13u);
	if (!c.bad) {
		uint32_t ts_len;
		peach_wlfw.fw_version = (uint32_t)peach_qmi_cursor_take(&c, 4u);
		ts_len = (uint32_t)peach_qmi_cursor_take(&c, 1u);
		if (!c.bad && ts_len <= c.len - c.pos) {
			wlfw_sanitize_str(peach_wlfw.fw_build_ts, sizeof(peach_wlfw.fw_build_ts),
			    c.data + c.pos, ts_len);
		}
	}
	p = peach_qmi_find_tlv(&resp, 0x14u, &sz);
	if (p != NULL && sz > 0u) {
		wlfw_sanitize_str(peach_wlfw.fw_build_id, sizeof(peach_wlfw.fw_build_id), p, sz);
	}
	(void)peach_qmi_read_u8(&resp, 0x15u, &peach_wlfw.num_macs);
	(void)peach_qmi_read_u32(&resp, 0x16u, &peach_wlfw.voltage_mv);
	(void)peach_qmi_read_u32(&resp, 0x18u, &peach_wlfw.otp_version);
	p = peach_qmi_find_tlv(&resp, 0x19u, &sz);
	if (p != NULL && sz >= 6u) {
		memcpy(peach_wlfw.mac_addr, p, 6u);
		peach_wlfw.have_mac = true;
	}
	if (!peach_qmi_read_u64(&resp, 0x1du, &peach_wlfw.fw_caps)) {
		(void)peach_qmi_read_u64(&resp, 0x1au, &peach_wlfw.fw_caps);
	}

	hakios_pcie_say("pcie: wlfw: CAP chip=0x%x family=0x%x board=0x%x soc=0x%x fw=0x%x ts='%s' build='%s'\n",
	    peach_wlfw.chip_id, peach_wlfw.chip_family, peach_wlfw.board_id, peach_wlfw.soc_id,
	    peach_wlfw.fw_version, peach_wlfw.fw_build_ts, peach_wlfw.fw_build_id);
	if (peach_wlfw.have_mac) {
		hakios_pcie_say("pcie: wlfw: MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
		    peach_wlfw.mac_addr[0], peach_wlfw.mac_addr[1], peach_wlfw.mac_addr[2],
		    peach_wlfw.mac_addr[3], peach_wlfw.mac_addr[4], peach_wlfw.mac_addr[5]);
	}
	return true;
}

static bool
wlfw_download_bdf_blob(const char *name, uint8_t bdf_type, uint32_t limit)
{
	uint64_t blob_size = 0u;
	const uint8_t *blob = hakios_image_file(PEACH_FW_DIR, name, &blob_size, NULL);
	uint32_t total, offset = 0u, seg_id = 0u;

	if (blob == NULL || blob_size == 0u || blob_size > 16u * 1024u * 1024u) {
		hakios_pcie_say("pcie: wlfw: missing/invalid %s/%s (size=%llu)\n",
		    PEACH_FW_DIR, name, (unsigned long long)blob_size);
		return false;
	}
	total = (limit != 0u && blob_size > limit) ? limit : (uint32_t)blob_size;

	if (bdf_type == WLFW_BDF_TYPE_ELF) {
		/* Auto-detect ELF vs raw binary BDF */
		if (total < 4u || blob[0] != 0x7fu || blob[1] != 'E' || blob[2] != 'L' || blob[3] != 'F') {
			bdf_type = WLFW_BDF_TYPE_BIN;
		}
	}

	while (offset < total) {
		struct peach_qmi_writer w;
		struct peach_qmi_msg resp;
		uint32_t rem = total - offset;
		uint32_t take = (rem > WLFW_MAX_SEG_BYTES) ? WLFW_MAX_SEG_BYTES : rem;
		uint8_t is_last = (take == rem) ? 1u : 0u;
		uint16_t txn = wlfw_alloc_txn();

		peach_qmi_w_begin(&w, peach_wlfw.tx_buf + PEACH_QRTR_HDR_LEN,
		    sizeof(peach_wlfw.tx_buf) - PEACH_QRTR_HDR_LEN,
		    PEACH_QMI_FLAG_REQ, txn, WLFW_BDF_DOWNLOAD_REQ);
		peach_qmi_w_u8(&w, 0x01u, 1u);                      /* valid */
		peach_qmi_w_u32(&w, 0x10u, peach_wlfw.board_id);    /* file_id */
		peach_qmi_w_u32(&w, 0x11u, rem);                    /* total_size remaining */
		peach_qmi_w_u32(&w, 0x12u, seg_id);                 /* seg_id */
		peach_qmi_w_bytes_u16(&w, 0x13u, blob + offset, take);
		peach_qmi_w_u8(&w, 0x14u, is_last);                 /* end */
		peach_qmi_w_u8(&w, 0x15u, bdf_type);                /* bdf_type */

		if (!wlfw_send_qmi_req(&w, txn, WLFW_BDF_DOWNLOAD_REQ, PEACH_REQ_TIMEOUT_MS, &resp)) {
			hakios_pcie_say("pcie: wlfw: BDF_DOWNLOAD(%s) seg %u timeout\n", name, seg_id);
			return false;
		}
		if (!wlfw_check_result("BDF_DOWNLOAD_REQ", &resp, NULL, NULL)) {
			hakios_pcie_say("pcie: wlfw: BDF_DOWNLOAD(%s) seg %u refused\n", name, seg_id);
			return false;
		}
		offset += take;
		seg_id++;
	}

	hakios_pcie_say("pcie: wlfw: downloaded %s (type=%u, %u bytes, %u segs, resumes=%u)\n",
	    name, bdf_type, total, seg_id, peach_wlfw.resumes_sent);
	return true;
}

static bool
wlfw_send_ucode_by_addr(const char *name, uint16_t msg_id)
{
	uint64_t blob_size = 0u;
	const uint8_t *blob = hakios_image_file(PEACH_FW_DIR, name, &blob_size, NULL);
	uint32_t size, align, iova = 0u;
	void *va = NULL;
	struct peach_qmi_writer w;
	struct peach_qmi_msg resp;
	uint16_t txn;

	if (blob == NULL || blob_size == 0u || blob_size > 16u * 1024u * 1024u) {
		hakios_pcie_say("pcie: wlfw: missing/invalid %s/%s (size=%llu)\n",
		    PEACH_FW_DIR, name, (unsigned long long)blob_size);
		return false;
	}
	size = (uint32_t)blob_size;
	align = wlfw_pow2_align(size);
	if (!peach_mhi_dma_alloc(size, align, &iova, &va) || iova == 0u || va == NULL) {
		hakios_pcie_say("pcie: wlfw: DMA alloc failed for %s (%u bytes)\n", name, size);
		return false;
	}
	memcpy(va, blob, size);
	peach_mhi_dma_clean(va, size);

	txn = wlfw_alloc_txn();
	peach_qmi_w_begin(&w, peach_wlfw.tx_buf + PEACH_QRTR_HDR_LEN,
	    sizeof(peach_wlfw.tx_buf) - PEACH_QRTR_HDR_LEN,
	    PEACH_QMI_FLAG_REQ, txn, msg_id);
	peach_qmi_w_u64(&w, 0x01u, (uint64_t)iova);
	peach_qmi_w_u32(&w, 0x02u, size);

	if (!wlfw_send_qmi_req(&w, txn, msg_id, PEACH_REQ_TIMEOUT_MS, &resp)) {
		hakios_pcie_say("pcie: wlfw: %s (msg 0x%04x) timeout\n", name, msg_id);
		return false;
	}
	if (!wlfw_check_result(name, &resp, NULL, NULL)) {
		return false;
	}
	hakios_pcie_say("pcie: wlfw: %s loaded at iova=0x%08x (%u bytes)\n", name, iova, size);
	return true;
}

static void
wlfw_step_qdss_optional(void)
{
	uint64_t blob_size = 0u;
	const uint8_t *blob = hakios_image_file(PEACH_FW_DIR, "qdss_trace_config_v2.cfg", &blob_size, NULL);
	uint32_t total, offset = 0u, seg_id = 0u;

	if (blob == NULL || blob_size == 0u || blob_size > 1024u * 1024u) {
		hakios_pcie_say("pcie: wlfw: QDSS config absent (non-fatal skip)\n");
		return;
	}
	total = (uint32_t)blob_size;

	while (offset < total) {
		struct peach_qmi_writer w;
		struct peach_qmi_msg resp;
		uint32_t rem = total - offset;
		uint32_t take = (rem > WLFW_MAX_SEG_BYTES) ? WLFW_MAX_SEG_BYTES : rem;
		uint8_t is_last = (take == rem) ? 1u : 0u;
		uint16_t txn = wlfw_alloc_txn();
		uint16_t res = 0u, err = 0u;

		peach_qmi_w_begin(&w, peach_wlfw.tx_buf + PEACH_QRTR_HDR_LEN,
		    sizeof(peach_wlfw.tx_buf) - PEACH_QRTR_HDR_LEN,
		    PEACH_QMI_FLAG_REQ, txn, WLFW_QDSS_DOWNLOAD_REQ);
		peach_qmi_w_u32(&w, 0x10u, rem);
		peach_qmi_w_u32(&w, 0x11u, seg_id);
		peach_qmi_w_bytes_u16(&w, 0x12u, blob + offset, take);
		peach_qmi_w_u8(&w, 0x13u, is_last);

		if (!wlfw_send_qmi_req(&w, txn, WLFW_QDSS_DOWNLOAD_REQ, PEACH_QDSS_TIMEOUT_MS, &resp)) {
			hakios_pcie_say("pcie: wlfw: QDSS_DOWNLOAD seg %u timeout (non-fatal)\n", seg_id);
			return;
		}
		if (!peach_qmi_read_result(&resp, &res, &err) || res != PEACH_QMI_RESULT_SUCCESS) {
			hakios_pcie_say("pcie: wlfw: QDSS_DOWNLOAD seg %u refused (res=%u err=0x%x, non-fatal)\n",
			    seg_id, res, err);
			return;
		}
		offset += take;
		seg_id++;
	}
	hakios_pcie_say("pcie: wlfw: downloaded qdss_trace_config_v2.cfg (%u bytes, %u segs)\n",
	    total, seg_id);
}

static bool
wlfw_step_ini(void)
{
	struct peach_qmi_writer w;
	struct peach_qmi_msg resp;
	uint16_t txn = wlfw_alloc_txn();

	peach_qmi_w_begin(&w, peach_wlfw.tx_buf + PEACH_QRTR_HDR_LEN,
	    sizeof(peach_wlfw.tx_buf) - PEACH_QRTR_HDR_LEN,
	    PEACH_QMI_FLAG_REQ, txn, WLFW_WLAN_INI_REQ);
	peach_qmi_w_u8(&w, 0x10u, 1u); /* enable fwlog */

	if (!wlfw_send_qmi_req(&w, txn, WLFW_WLAN_INI_REQ, PEACH_REQ_TIMEOUT_MS, &resp)) {
		hakios_pcie_say("pcie: wlfw: WLAN_INI_REQ (0x002f) timeout\n");
		return false;
	}
	return wlfw_check_result("WLAN_INI_REQ", &resp, NULL, NULL);
}

static bool
wlfw_step_cfg(void)
{
	struct peach_qmi_writer w;
	struct peach_qmi_msg resp;
	uint16_t txn = wlfw_alloc_txn();

	peach_qmi_w_begin(&w, peach_wlfw.tx_buf + PEACH_QRTR_HDR_LEN,
	    sizeof(peach_wlfw.tx_buf) - PEACH_QRTR_HDR_LEN,
	    PEACH_QMI_FLAG_REQ, txn, WLFW_WLAN_CFG_REQ);
	peach_qmi_w_str(&w, 0x10u, "WIN", 16u);

	peach_qmi_w_tlv_begin(&w, 0x11u);
	peach_qmi_w_le(&w, (uint64_t)(sizeof(peach_ce_pipes) / sizeof(peach_ce_pipes[0])), 1u);
	for (uint32_t i = 0u; i < sizeof(peach_ce_pipes) / sizeof(peach_ce_pipes[0]); i++) {
		peach_qmi_w_le(&w, peach_ce_pipes[i].pipe, 4u);
		peach_qmi_w_le(&w, peach_ce_pipes[i].dir, 4u);
		peach_qmi_w_le(&w, peach_ce_pipes[i].entries, 4u);
		peach_qmi_w_le(&w, peach_ce_pipes[i].bytes_max, 4u);
		peach_qmi_w_le(&w, peach_ce_pipes[i].flags, 4u);
	}
	peach_qmi_w_tlv_end(&w);

	peach_qmi_w_tlv_begin(&w, 0x12u);
	peach_qmi_w_le(&w, (uint64_t)(sizeof(peach_ce_svcs) / sizeof(peach_ce_svcs[0])), 1u);
	for (uint32_t i = 0u; i < sizeof(peach_ce_svcs) / sizeof(peach_ce_svcs[0]); i++) {
		peach_qmi_w_le(&w, peach_ce_svcs[i].service, 4u);
		peach_qmi_w_le(&w, peach_ce_svcs[i].dir, 4u);
		peach_qmi_w_le(&w, peach_ce_svcs[i].pipe, 4u);
	}
	peach_qmi_w_tlv_end(&w);

	if (!wlfw_send_qmi_req(&w, txn, WLFW_WLAN_CFG_REQ, PEACH_REQ_TIMEOUT_MS, &resp)) {
		hakios_pcie_say("pcie: wlfw: WLAN_CFG_REQ (0x0023) timeout\n");
		return false;
	}
	return wlfw_check_result("WLAN_CFG_REQ", &resp, NULL, NULL);
}

static bool
wlfw_step_mode(uint32_t mode, uint32_t timeout_ms)
{
	struct peach_qmi_writer w;
	struct peach_qmi_msg resp;
	uint16_t txn = wlfw_alloc_txn();

	peach_qmi_w_begin(&w, peach_wlfw.tx_buf + PEACH_QRTR_HDR_LEN,
	    sizeof(peach_wlfw.tx_buf) - PEACH_QRTR_HDR_LEN,
	    PEACH_QMI_FLAG_REQ, txn, WLFW_WLAN_MODE_REQ);
	peach_qmi_w_u32(&w, 0x01u, mode);
	peach_qmi_w_u8(&w, 0x10u, 0u); /* hw_debug = 0 */

	if (!wlfw_send_qmi_req(&w, txn, WLFW_WLAN_MODE_REQ, timeout_ms, &resp)) {
		hakios_pcie_say("pcie: wlfw: WLAN_MODE_REQ(mode=%u) timeout\n", mode);
		return false;
	}
	return wlfw_check_result("WLAN_MODE_REQ", &resp, NULL, NULL);
}

/* ---- public entrypoints (peach.h) ----------------------------------------------------------------- */

bool
peach_wlfw_start(const struct hakios_pcie_ep *ep)
{
	memset(&peach_wlfw, 0, sizeof(peach_wlfw));
	peach_wlfw.remote_node = PEACH_QRTR_NODE_BCAST;
	peach_wlfw.board_id = WLFW_BOARD_ID_DEFAULT;
	peach_wlfw.start_us = now_us();

	if (!wlfw_discover_service()) {
		return false;
	}
	if (!wlfw_step_phy_cap()) {
		return false;
	}
	if (!wlfw_step_ind_register()) {
		return false;
	}
	if (!wlfw_step_host_cap()) {
		return false;
	}
	if (!wlfw_step_memory_exchange()) {
		return false;
	}
	if (!wlfw_step_cap()) {
		return false;
	}
	/* Strict Peach v2 order: regdb.bin (bdf_type=4) FIRST, then bdwlan.elf (bdf_type=1). */
	if (!wlfw_download_bdf_blob("regdb.bin", WLFW_BDF_TYPE_REGDB, 0u)) {
		return false;
	}
	if (!wlfw_download_bdf_blob("bdwlan.elf", WLFW_BDF_TYPE_ELF, WLFW_BOARD_FILE_LIMIT)) {
		return false;
	}
	if (!wlfw_send_ucode_by_addr("phy_ucode20.elf", WLFW_M3_INFO_REQ)) {
		return false;
	}
	if (!wlfw_send_ucode_by_addr("aux_ucode20.elf", WLFW_AUX_UC_INFO_REQ)) {
		return false;
	}
	if (ep != NULL && ep->qdss) {
		wlfw_step_qdss_optional();
	}

	if (!wlfw_poll_until(false, 0u, 0u, &peach_wlfw.got_fw_ready_ind,
	    PEACH_FW_READY_TIMEOUT_MS, NULL)) {
		hakios_pcie_say("pcie: wlfw: FW_READY_IND (0x0038) timeout after +%llu ms\n",
		    (unsigned long long)wlfw_elapsed_ms());
		return false;
	}
	if (!wlfw_step_ini()) {
		return false;
	}
	if (!wlfw_step_cfg()) {
		return false;
	}
	if (!wlfw_step_mode(WLFW_MODE_MISSION, PEACH_REQ_TIMEOUT_MS)) {
		return false;
	}

	peach_wlfw.in_mission = true;
	hakios_pcie_say("pcie: WCN7861 WLFW MISSION MODE UP (FW_READY + INI + CFG + MODE=0)\n");
	return true;
}

bool
peach_wlfw_get_mac(uint8_t mac[6])
{
	uint8_t nonzero = 0u;

	if (mac == NULL || !peach_wlfw.have_mac) {
		return false;
	}
	if ((peach_wlfw.mac_addr[0] & 1u) != 0u) {
		return false;
	}
	for (unsigned i = 0u; i < 6u; i++) {
		nonzero |= peach_wlfw.mac_addr[i];
	}
	if (nonzero == 0u) {
		return false;
	}
	memcpy(mac, peach_wlfw.mac_addr, 6u);
	return true;
}

void
peach_wlfw_stop(void)
{
	if (peach_wlfw.in_mission && peach_wlfw.wlfw_found) {
		if (wlfw_step_mode(WLFW_MODE_OFF, PEACH_STOP_TIMEOUT_MS)) {
			hakios_pcie_say("pcie: wlfw: WLAN_MODE_REQ(mode=4 OFF) complete\n");
		} else {
			hakios_pcie_say("pcie: wlfw: WLAN_MODE_REQ(mode=4 OFF) best-effort skipped\n");
		}
	}
	peach_wlfw.in_mission = false;
	peach_wlfw.wlfw_found = false;
	peach_wlfw.wlfw_exact = false;
	peach_wlfw.hello_sent = false;
	peach_wlfw.hello_rx = false;
	peach_wlfw.resume_owed = false;
}
