/*
 * SM8850 (OnePlus 15 / infiniti) read-only SOCCP PMIC GLINK fuel gauge protocol, validation,
 * 2S->1S dimensional normalization, cursor-preserving GLINK attach planning, and vbat yield
 * coordination.
 *
 * Pure C11 with zero kernel headers so both XNU (drivers/board/soccp_batt.c) and host unit
 * tests (workbench/soccp_batt_test.c) compile the exact same logic under ASan+UBSan.
 *
 * Hardware safety invariants (non-negotiable):
 *   - Strictly READ-ONLY opcode whitelist: ONLY 0x0001 (BAT_STATUS), 0x0009 (BAT_INFO),
 *     0x0030 (BATTMGR_BATTERY_GET), 0x0032 (BATTMGR_USB_GET), and 0x10000 (OPlus OEM read
 *     buffer) with owner == 0x800a and type == 1. All SET / charger-control / VOOC opcodes
 *     (0x31, 0x33, 0x35, 0x48, ...) are unconditionally rejected.
 *   - Cursor-preserving GLINK attach: NEVER blindly zeroes non-zero UEFI FIFO cursors, and
 *     NEVER sends unsolicited GLINK_CLOSE on a live UEFI-owned PMIC_RTR_* channel while
 *     resident SMP UEFI GLinkDxe owns ipcc_0 on Core 0/1.
 *   - 2S->1S dimensional scaling: when raw voltage > 5500 mV (2S pack), applies V/2, I*2,
 *     RM*2, FCC*2 uniformly so power (V*I) and TimeRemaining (RM/|I|) stay physically exact;
 *     already 1S-normalized values (2500..4700 mV) are never double-scaled.
 *   - Sign convention: Darwin IOPMPowerSource (BoardBattery.cpp / battery.c / battery_core.h)
 *     uses current_ua > 0 while charging and current_ua < 0 while discharging.
 */
#ifndef HAKIOS_SOCCP_BATT_CORE_H
#define HAKIOS_SOCCP_BATT_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---- SMEM / IPCC / GLINK / PMIC_GLINK topology on SM8850 (OnePlus 15) ------------------------- */

#define SOCCP_SMEM_HOST_APPS            0u
#define SOCCP_SMEM_HOST_SOCCP           19u     /* 0x13: qcom,remote-pid of remoteproc-soccp */
#define SOCCP_SMEM_ITEM_GLINK_DESC      478u    /* 32-byte GLINK FIFO descriptor */
#define SOCCP_SMEM_ITEM_GLINK_TX        479u    /* APPS -> SOCCP TX FIFO */
#define SOCCP_SMEM_ITEM_GLINK_RX        480u    /* SOCCP -> APPS RX FIFO */
#define SOCCP_SMEM_ITEM_SMP2P_IN        616u    /* 0x268: SOCCP -> APPS SMP2P (read-only dump) */
#define SOCCP_SMEM_ITEM_SMP2P_OUT       617u    /* 0x269: APPS -> SOCCP SMP2P (read-only dump) */

#define SOCCP_IPCC_CLIENT               13u     /* 0x0d: IPCC_MPROC_SOCCP */
#define SOCCP_IPCC_SIGNAL_GLINK         0u      /* IPCC_MPROC_SIGNAL_GLINK_QMP */
#define SOCCP_IPCC_SIGNAL_SMP2P         2u      /* IPCC_MPROC_SIGNAL_SMP2P (never rung here) */

#define SOCCP_GLINK_CHANNEL_NAME        "PMIC_RTR_SOCCP_APPS"
#define SOCCP_GLINK_CHANNEL_ADSP_NAME   "PMIC_RTR_ADSP_APPS"
#define SOCCP_GLINK_CHANNEL_PREFIX      "PMIC_RTR_"
#define SOCCP_GLINK_MIN_QUEUE_SIZE      1024u

/* Qualcomm GLINK SMEM wire command IDs (identical to drivers/board/glink_queue.h & Linux qcom_glink_native.c) */
#define SOCCP_GLINK_CMD_VERSION          0u     /* 8 B: param1=version, param2=features */
#define SOCCP_GLINK_CMD_VERSION_ACK      1u     /* 8 B: param1=version, param2=features */
#define SOCCP_GLINK_CMD_OPEN             2u     /* 8 + align8(name_len): param1=cid, param2=name_len */
#define SOCCP_GLINK_CMD_CLOSE            3u     /* 8 B: param1=cid, param2=0 */
#define SOCCP_GLINK_CMD_OPEN_ACK         4u     /* 8 B: param1=peer_cid, param2=0 */
#define SOCCP_GLINK_CMD_RX_INTENT        5u     /* 8 + 8*count: param1=cid, param2=count, {u32 size, u32 liid}[count] */
#define SOCCP_GLINK_CMD_RX_DONE          6u     /* 8 B: param1=cid, param2=liid */
#define SOCCP_GLINK_CMD_RX_INTENT_REQ    7u     /* 8 B: param1=cid, param2=size */
#define SOCCP_GLINK_CMD_RX_INTENT_REQ_ACK 8u    /* 8 B: param1=cid, param2=granted */
#define SOCCP_GLINK_CMD_TX_DATA          9u     /* 16 + align8(chunk_size): param1=cid, param2=liid, {u32 sz, u32 left}, data */
#define SOCCP_GLINK_CMD_CLOSE_ACK        11u    /* 8 B: param1=peer_cid, param2=0 */
#define SOCCP_GLINK_CMD_TX_DATA_CONT     12u    /* 16 + align8(chunk_size): continuation of TX_DATA */
#define SOCCP_GLINK_CMD_READ_NOTIF       13u    /* 8 B */
#define SOCCP_GLINK_CMD_RX_DONE_W_REUSE  14u    /* 8 B: param1=cid, param2=liid (intent remains reusable) */
#define SOCCP_GLINK_CMD_SIGNALS          15u    /* 8 B: param1=cid, param2=signals */

/* Ring-history scanner geometry */
#define SOCCP_RING_CH_NAME_MAX          32u     /* max GLINK channel name including NUL */
#define SOCCP_RING_MAX_CHANNELS         32u     /* max distinct CIDs tracked per ring scan */
#define SOCCP_RING_TRACK_INTENTS        8u      /* active RX_INTENT slots tracked per channel */
#define SOCCP_RING_DATA_HDR_SAMPLES     4u      /* first N TX_DATA payload headers captured per channel */
#define SOCCP_RING_DATA_HDR_BYTES       16u     /* first 16 bytes of each captured TX_DATA payload */

#define SOCCP_BATTMGR_OWNER             0x800au /* 32778: PMIC_GLINK_MSG_OWNER_BC */
#define SOCCP_BATTMGR_TYPE_REQ_RESP     1u
#define SOCCP_BATTMGR_TYPE_NOTIFY       2u

/* Strictly read-only opcodes permitted by the whitelist */
#define SOCCP_OP_BAT_STATUS             0x0001u /* read-only ACPI-style battery status */
#define SOCCP_OP_BAT_INFO               0x0009u /* read-only ACPI-style battery info */
#define SOCCP_OP_BATT_PROP_GET          0x0030u /* BATTMGR_BATTERY_GET */
#define SOCCP_OP_USB_PROP_GET           0x0032u /* BATTMGR_USB_GET */
#define SOCCP_OP_OPLUS_OEM_READ         0x10000u /* OPlus OEM read-only gauge buffer */

/* Explicitly forbidden write / charger-control opcodes (documented for tests & audits; NEVER sent) */
#define SOCCP_OP_BATT_PROP_SET          0x0031u
#define SOCCP_OP_USB_PROP_SET           0x0033u
#define SOCCP_OP_WLS_PROP_SET           0x0035u
#define SOCCP_OP_CHG_CTRL_LIMIT         0x0048u

/* Qualcomm battmgr battery property indices (opcode 0x30) */
#define SOCCP_BATT_PROP_STATUS          0u      /* POWER_SUPPLY_STATUS_*: 1 chg, 2 dischg, 3 not-chg, 4 full */
#define SOCCP_BATT_PROP_HEALTH          1u
#define SOCCP_BATT_PROP_PRESENT         2u
#define SOCCP_BATT_PROP_CAPACITY        4u      /* hundredths of a percent (0..10000) */
#define SOCCP_BATT_PROP_VOLT_NOW        7u      /* uV */
#define SOCCP_BATT_PROP_CURR_NOW        9u      /* uA */
#define SOCCP_BATT_PROP_TEMP_SM8350     12u     /* hundredths of deg C (SM8350/OPlus layout) */
#define SOCCP_BATT_PROP_TEMP            13u     /* hundredths of deg C (SM8450+ layout) */
#define SOCCP_BATT_PROP_CHG_COUNTER     15u     /* remaining charge in uAh (or 1/100 uAh on some gauges) */
#define SOCCP_BATT_PROP_CYCLE_COUNT     16u
#define SOCCP_BATT_PROP_CHG_FULL_DESIGN 17u     /* design capacity in uAh */
#define SOCCP_BATT_PROP_CHG_FULL        18u     /* learnt full-charge capacity in uAh */

/* Qualcomm battmgr USB property indices (opcode 0x32) */
#define SOCCP_USB_PROP_ONLINE           0u
#define SOCCP_USB_PROP_VOLT_NOW         1u      /* uV */
#define SOCCP_USB_PROP_CURR_NOW         3u      /* uA */
#define SOCCP_USB_PROP_TYPE             6u      /* POWER_SUPPLY_USB_TYPE_* */
#define SOCCP_USB_PROP_OPLUS_IN_STATUS  50u     /* OPlus USB_IN_STATUS */

/* Packet & OEM buffer geometry */
#define SOCCP_PROP_MSG_SIZE             24u     /* 12-byte hdr + 3 u32 words */
#define SOCCP_SIMPLE_REQ_SIZE           16u     /* 12-byte hdr + 1 u32 word */
#define SOCCP_OEM_REQ_SIZE              16u     /* {owner, type, 0x10000, size} */
#define SOCCP_OEM_MAX_WORDS             128u    /* 512 bytes of int32_t telemetry words */
#define SOCCP_OEM_MIN_WORDS             10u     /* words[0..9]: temp, curr, volt, soc, rm, cyc, fcc, cc, soh, susp */
#define SOCCP_OEM_REPLY_SIZE_528        528u    /* 12 B hdr + 512 B words + 4 B size (OnePlus 13 dodge) */
#define SOCCP_OEM_REPLY_SIZE_532        532u    /* 12 B hdr + 4 B id + 512 B words + 4 B size (OnePlus 15) */

/* Physical validity & scaling bounds */
#define SOCCP_BATT_1S_MIN_UV            2500000
#define SOCCP_BATT_1S_MAX_UV            4700000
#define SOCCP_BATT_2S_THRESHOLD_UV      5500000 /* > 5500 mV => 2S dual-cell pack (OP15 UVLO 2*2750 mV) */
#define SOCCP_BATT_2S_MAX_UV            9400000
#define SOCCP_BATT_MAX_CURR_UA          20000000 /* 20 A absolute sanity ceiling (matches BAT_MOST_MA) */
#define SOCCP_BATT_MAX_CAP_UAH          20000000 /* 20,000 mAh upper sanity ceiling */
#define SOCCP_BATT_2S_DESIGN_THRESH_UAH 4500000 /* <= 4500 mAh in 2S mode scales x2; >4500 mAh already 1S-equiv */
#define SOCCP_BATT_TEMP_MIN_C100        (-4000) /* -40.00 C */
#define SOCCP_BATT_TEMP_MAX_C100        8500    /* +85.00 C */
#define SOCCP_BATT_TEMP_UNKNOWN         INT32_MIN /* matches HAKIOS_BATTERY_TEMP_UNKNOWN / VBAT_TEMP_UNKNOWN */
#define SOCCP_BATT_USB_MAX_UV           30000000 /* 30 V USB PD/EPR ceiling */
#define SOCCP_BATT_USB_MAX_UA           15000000 /* 15 A USB ceiling */
#define SOCCP_BATT_MAX_CYCLES           100000

/* Yield / fallback staleness window for vbat.c arbitration */
#define SOCCP_BATT_STALE_MS             30000ull /* yield to soccp_batt while fresh within 30 s */

/* ---- Little-endian unaligned helpers (no <string.h> dependency) ------------------------------- */

static inline uint16_t
soccp_get_le16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline void
soccp_put_le16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v & 0xffu);
	p[1] = (uint8_t)((v >> 8) & 0xffu);
}

static inline uint32_t
soccp_get_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline int32_t
soccp_get_le32s(const uint8_t *p)
{
	return (int32_t)soccp_get_le32(p);
}

static inline void
soccp_put_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xffu);
	p[1] = (uint8_t)((v >> 8) & 0xffu);
	p[2] = (uint8_t)((v >> 16) & 0xffu);
	p[3] = (uint8_t)((v >> 24) & 0xffu);
}

/* ---- Strict Read-Only Opcode Whitelist -------------------------------------------------------- */

/*
 * Returns true ONLY for the five verified read-only PMIC GLINK opcodes:
 *   0x0001 (BAT_STATUS), 0x0009 (BAT_INFO), 0x0030 (BATTMGR_BATTERY_GET),
 *   0x0032 (BATTMGR_USB_GET), 0x10000 (OPlus OEM read-only gauge buffer).
 * Every SET, charger-control, SuperVOOC, or unknown opcode is unconditionally rejected.
 */
static inline bool
soccp_batt_opcode_allowed(uint32_t opcode)
{
	switch (opcode) {
	case SOCCP_OP_BAT_STATUS:
	case SOCCP_OP_BAT_INFO:
	case SOCCP_OP_BATT_PROP_GET:
	case SOCCP_OP_USB_PROP_GET:
	case SOCCP_OP_OPLUS_OEM_READ:
		return true;
	default:
		return false;
	}
}

/* Full outbound header guard: enforces owner, request/response type, and read-only opcode. */
static inline bool
soccp_batt_msg_allowed(uint32_t owner, uint32_t type, uint32_t opcode)
{
	return owner == SOCCP_BATTMGR_OWNER && type == SOCCP_BATTMGR_TYPE_REQ_RESP &&
	       soccp_batt_opcode_allowed(opcode);
}

/* Validate an arbitrary serialized outbound PMIC GLINK payload before placing it in GLINK TX. */
static inline bool
soccp_batt_payload_allowed(const uint8_t *buf, size_t len)
{
	if (buf == NULL || len < 12u) {
		return false;
	}
	return soccp_batt_msg_allowed(soccp_get_le32(buf), soccp_get_le32(buf + 4), soccp_get_le32(buf + 8));
}

/* ---- Read-Only Request Builders --------------------------------------------------------------- */

/* Build a 24-byte BATTMGR_BATTERY_GET (0x30) or BATTMGR_USB_GET (0x32) request; 0 on rejection. */
static inline size_t
soccp_batt_build_prop_get(uint8_t out[SOCCP_PROP_MSG_SIZE], uint32_t opcode, uint32_t prop_id)
{
	if (out == NULL || (opcode != SOCCP_OP_BATT_PROP_GET && opcode != SOCCP_OP_USB_PROP_GET) ||
	    !soccp_batt_opcode_allowed(opcode)) {
		return 0;
	}
	soccp_put_le32(out + 0, SOCCP_BATTMGR_OWNER);
	soccp_put_le32(out + 4, SOCCP_BATTMGR_TYPE_REQ_RESP);
	soccp_put_le32(out + 8, opcode);
	soccp_put_le32(out + 12, 0u);          /* battery_id = 0 */
	soccp_put_le32(out + 16, prop_id);
	soccp_put_le32(out + 20, 0u);          /* unused value word for GET */
	return SOCCP_PROP_MSG_SIZE;
}

/* Build a 16-byte OPlus OEM read-only gauge buffer request (0x10000); 0 on rejection. */
static inline size_t
soccp_batt_build_oem_read(uint8_t out[SOCCP_OEM_REQ_SIZE], uint32_t req_bytes)
{
	if (out == NULL || !soccp_batt_opcode_allowed(SOCCP_OP_OPLUS_OEM_READ)) {
		return 0;
	}
	if (req_bytes == 0u || req_bytes > SOCCP_OEM_MAX_WORDS * 4u) {
		req_bytes = SOCCP_OEM_MAX_WORDS * 4u;
	}
	soccp_put_le32(out + 0, SOCCP_BATTMGR_OWNER);
	soccp_put_le32(out + 4, SOCCP_BATTMGR_TYPE_REQ_RESP);
	soccp_put_le32(out + 8, SOCCP_OP_OPLUS_OEM_READ);
	soccp_put_le32(out + 12, req_bytes);
	return SOCCP_OEM_REQ_SIZE;
}

/* Build a 16-byte BAT_STATUS (0x01) or BAT_INFO (0x09) read-only request; 0 on rejection. */
static inline size_t
soccp_batt_build_simple_get(uint8_t out[SOCCP_SIMPLE_REQ_SIZE], uint32_t opcode, uint32_t battery_id)
{
	if (out == NULL || (opcode != SOCCP_OP_BAT_STATUS && opcode != SOCCP_OP_BAT_INFO) ||
	    !soccp_batt_opcode_allowed(opcode)) {
		return 0;
	}
	soccp_put_le32(out + 0, SOCCP_BATTMGR_OWNER);
	soccp_put_le32(out + 4, SOCCP_BATTMGR_TYPE_REQ_RESP);
	soccp_put_le32(out + 8, opcode);
	soccp_put_le32(out + 12, battery_id);
	return SOCCP_SIMPLE_REQ_SIZE;
}

/* ---- Response Parsers (0x30, 0x32, OPlus 0x10000) --------------------------------------------- */

struct soccp_prop_reply {
	uint32_t opcode;
	uint32_t property;
	uint32_t value;
	uint32_t result;
};

/*
 * Parse a 24-byte BATTMGR_BATTERY_GET (0x30) or BATTMGR_USB_GET (0x32) reply.
 * Returns true only when header matches, length >= 24, opcode/property match, and result == 0.
 */
static inline bool
soccp_batt_parse_prop_reply(const uint8_t *buf, size_t len, uint32_t expected_opcode,
    uint32_t expected_prop, struct soccp_prop_reply *out)
{
	uint32_t owner, type, opcode, prop, val, rc;

	if (buf == NULL || out == NULL || len < SOCCP_PROP_MSG_SIZE) {
		return false;
	}
	if (expected_opcode != SOCCP_OP_BATT_PROP_GET && expected_opcode != SOCCP_OP_USB_PROP_GET) {
		return false;
	}
	owner = soccp_get_le32(buf + 0);
	type = soccp_get_le32(buf + 4);
	opcode = soccp_get_le32(buf + 8);
	prop = soccp_get_le32(buf + 12);
	val = soccp_get_le32(buf + 16);
	rc = soccp_get_le32(buf + 20);
	if (!soccp_batt_msg_allowed(owner, type, opcode) || opcode != expected_opcode || prop != expected_prop) {
		return false;
	}
	out->opcode = opcode;
	out->property = prop;
	out->value = val;
	out->result = rc;
	return rc == 0u;
}

/* Decoded fields of the OPlus OEM 0x10000 read-only gauge buffer (words[0..9]). */
struct soccp_oem_gauge {
	int32_t temp_raw;               /* words[0]: 0.1 C (e.g. 355 = 35.5 C) or 0.1 K (3087 = 35.55 C) */
	int32_t current_ma;             /* words[1]: pack or cell current in mA */
	int32_t voltage_mv;             /* words[2]: pack or cell voltage in mV */
	int32_t soc_pct;                /* words[3]: RSOC in percent (0..100) */
	int32_t rm_mah;                 /* words[4]: remaining capacity in mAh */
	int32_t cycles;                 /* words[5]: cycle count */
	int32_t fcc_mah;                /* words[6]: full-charge capacity in mAh */
	int32_t cc_mah;                 /* words[7]: charge counter / Qmax in mAh */
	int32_t soh_pct;                /* words[8]: state of health (0..100) */
	int32_t suspend;                /* words[9]: suspend / gauge status flags */
	uint32_t buf_id;                /* present when has_buf_id is true (532-byte OP15 layout) */
	uint32_t data_size;             /* trailing size field in bytes */
	bool has_buf_id;
};

/*
 * Parse an OPlus OEM read-only gauge buffer reply (opcode 0x10000).
 * Supports both:
 *   - 528-byte layout (OnePlus 13 dodge):  {owner, type, opcode, int32_t words[128], uint32_t size}
 *   - 532-byte layout (OnePlus 15 OP15):   {owner, type, opcode, uint32_t id, int32_t words[128], uint32_t size}
 * Rejects truncated buffers, non-matching headers, invalid trailing sizes, and non-zero unknown buf_id.
 */
static inline bool
soccp_batt_parse_oem_reply(const uint8_t *buf, size_t len, struct soccp_oem_gauge *out)
{
	uint32_t owner, type, opcode, data_size, buf_id = 0u;
	size_t words_off;
	bool has_id = false;

	if (buf == NULL || out == NULL || len < SOCCP_OEM_REPLY_SIZE_528) {
		return false;
	}
	owner = soccp_get_le32(buf + 0);
	type = soccp_get_le32(buf + 4);
	opcode = soccp_get_le32(buf + 8);
	if (!soccp_batt_msg_allowed(owner, type, opcode) || opcode != SOCCP_OP_OPLUS_OEM_READ) {
		return false;
	}
	if (len >= SOCCP_OEM_REPLY_SIZE_532) {
		/* OnePlus 15 handle_ap_read_buffer layout: leading buf_id word before words[128] + trailing size */
		buf_id = soccp_get_le32(buf + 12);
		data_size = soccp_get_le32(buf + 16 + SOCCP_OEM_MAX_WORDS * 4u);
		if (buf_id != 0u || data_size < SOCCP_OEM_MIN_WORDS * 4u || data_size > SOCCP_OEM_MAX_WORDS * 4u) {
			return false;
		}
		words_off = 16u;
		has_id = true;
	} else {
		/* 528-byte OnePlus 13 dodge layout: words[128] immediately after 12-byte header + trailing size */
		data_size = soccp_get_le32(buf + 12 + SOCCP_OEM_MAX_WORDS * 4u);
		if (data_size < SOCCP_OEM_MIN_WORDS * 4u || data_size > SOCCP_OEM_MAX_WORDS * 4u) {
			return false;
		}
		words_off = 12u;
	}
	out->temp_raw = soccp_get_le32s(buf + words_off + 0u);
	out->current_ma = soccp_get_le32s(buf + words_off + 4u);
	out->voltage_mv = soccp_get_le32s(buf + words_off + 8u);
	out->soc_pct = soccp_get_le32s(buf + words_off + 12u);
	out->rm_mah = soccp_get_le32s(buf + words_off + 16u);
	out->cycles = soccp_get_le32s(buf + words_off + 20u);
	out->fcc_mah = soccp_get_le32s(buf + words_off + 24u);
	out->cc_mah = soccp_get_le32s(buf + words_off + 28u);
	out->soh_pct = soccp_get_le32s(buf + words_off + 32u);
	out->suspend = soccp_get_le32s(buf + words_off + 36u);
	out->buf_id = buf_id;
	out->data_size = data_size;
	out->has_buf_id = has_id;
	return true;
}

/* ---- Sign Convention, Temperature & 2S->1S Dimensional Normalization -------------------------- */

/*
 * Current sign convention on the wire:
 *   SOCCP_CURR_SIGN_DARWIN:   negative = discharging, positive = charging (raw TI sn28z729 SBS
 *                             and standard Darwin IOPMPowerSource / BoardBattery.cpp).
 *   SOCCP_CURR_SIGN_INVERTED: positive = discharging, negative = charging (UEFI QcomChargerDxe
 *                             Ibatt and OnePlus 13 dodge PMIC GLINK).
 */
enum soccp_curr_sign {
	SOCCP_CURR_SIGN_DARWIN   = 0,
	SOCCP_CURR_SIGN_INVERTED = 1,
};

/*
 * Convert a wire current (in uA, widened to int64_t) to Darwin's signed convention (>0 charging,
 * <0 discharging) with overflow-safe negation and +/-20 A bounds enforcement.
 */
static inline bool
soccp_batt_current_to_darwin(int64_t raw_ua, enum soccp_curr_sign sign, int32_t *out_ua)
{
	int64_t v;

	if (out_ua == NULL) {
		return false;
	}
	/* Guard against INT64_MIN negation UB before sign flip */
	if (raw_ua < -(int64_t)SOCCP_BATT_MAX_CURR_UA || raw_ua > (int64_t)SOCCP_BATT_MAX_CURR_UA) {
		*out_ua = 0;
		return false;
	}
	v = (sign == SOCCP_CURR_SIGN_INVERTED) ? -raw_ua : raw_ua;
	if (v < -(int64_t)SOCCP_BATT_MAX_CURR_UA || v > (int64_t)SOCCP_BATT_MAX_CURR_UA) {
		*out_ua = 0;
		return false;
	}
	*out_ua = (int32_t)v;
	return true;
}

/* Validate a temperature already in hundredths of a degree Celsius (-40.00..+85.00 C). */
static inline int32_t
soccp_batt_temp_c100_validate(int32_t c100)
{
	if (c100 < SOCCP_BATT_TEMP_MIN_C100 || c100 > SOCCP_BATT_TEMP_MAX_C100) {
		return SOCCP_BATT_TEMP_UNKNOWN;
	}
	return c100;
}

/*
 * Convert an OPlus OEM / TI sn28z729 temperature field into hundredths of a degree Celsius:
 *   - 0.1 C range [-400, 850]  (e.g. 355  -> 3550 = 35.50 C)
 *   - 0.1 K range [2331, 3582] (e.g. 3087 -> 3555 = 35.55 C, TI sn28z729 reg 0x06)
 * The two physical ranges are completely disjoint; anything outside returns SOCCP_BATT_TEMP_UNKNOWN.
 */
static inline int32_t
soccp_batt_temp_oem_to_c100(int32_t raw_temp)
{
	if (raw_temp >= -400 && raw_temp <= 850) {
		return raw_temp * 10;
	}
	if (raw_temp >= 2331 && raw_temp <= 3582) {
		return soccp_batt_temp_c100_validate(raw_temp * 10 - 27315);
	}
	return SOCCP_BATT_TEMP_UNKNOWN;
}

/* Raw pre-normalization battery sample (from either 0x30/0x32 or OPlus 0x10000). */
struct soccp_batt_raw {
	int32_t percent_hundredths;     /* 0..10000 (clamped) */
	int64_t voltage_uv;             /* pack or 1S-equivalent voltage in uV */
	int64_t current_ua;             /* raw wire current in uA (sign per enum soccp_curr_sign) */
	int32_t temperature_c100;       /* hundredths of deg C, or SOCCP_BATT_TEMP_UNKNOWN */
	int64_t charge_uah;             /* remaining capacity in uAh (0 if unknown) */
	int64_t full_uah;               /* full-charge capacity in uAh (0 if unknown) */
	int64_t design_uah;             /* design capacity in uAh (0 if unknown) */
	int32_t cycles;                 /* cycle count (0 if unknown) */
	int32_t soh_pct;                /* state of health 0..100 (0 if unknown) */
	int32_t status;                 /* 1..4 if known, 0 to derive from external/current/soc */
	bool present;
	bool external;
	bool has_current;
	int32_t usb_type;
	int64_t usb_voltage_uv;
	int64_t usb_current_ua;
};

/* Validated, 1S-normalized Darwin telemetry ready for struct hakios_battery_state. */
struct soccp_batt_sample {
	int32_t percent_hundredths;     /* 0..10000 */
	int32_t voltage_uv;             /* 1S-equivalent cell voltage in uV */
	int32_t current_ua;             /* Darwin signed 1S-equivalent uA (>0 charging, <0 discharging) */
	int32_t temperature_hundredths; /* hundredths of deg C, or SOCCP_BATT_TEMP_UNKNOWN */
	int32_t present;
	int32_t external;
	int32_t status;                 /* POWER_SUPPLY_STATUS_*: 1 chg, 2 dischg, 3 not-chg, 4 full */
	int32_t charge_uah;             /* 1S-equivalent remaining capacity in uAh */
	int32_t full_uah;               /* 1S-equivalent full-charge capacity in uAh */
	int32_t design_uah;             /* 1S-equivalent design capacity in uAh */
	int32_t cycles;
	int32_t soh_pct;
	int32_t usb_type;
	int32_t usb_voltage_uv;
	int32_t usb_current_ua;
	uint8_t cell_scale;             /* 1 (already 1S) or 2 (normalized from 2S pack) */
};

/* Helper: populate struct soccp_batt_raw from a parsed OPlus 0x10000 OEM gauge reply (overflow-safe). */
static inline void
soccp_batt_oem_to_raw(const struct soccp_oem_gauge *oem, bool external, int32_t usb_type,
    int64_t usb_voltage_uv, int64_t usb_current_ua, int64_t design_uah, struct soccp_batt_raw *out)
{
	int64_t soc_c100;

	if (oem == NULL || out == NULL) {
		return;
	}
	soc_c100 = (int64_t)oem->soc_pct * 100ll;
	if (soc_c100 < 0ll) {
		soc_c100 = 0ll;
	} else if (soc_c100 > 10000ll) {
		soc_c100 = 10000ll;
	}
	out->percent_hundredths = (int32_t)soc_c100;
	out->voltage_uv = (int64_t)oem->voltage_mv * 1000ll;
	out->current_ua = (int64_t)oem->current_ma * 1000ll;
	out->temperature_c100 = soccp_batt_temp_oem_to_c100(oem->temp_raw);
	out->charge_uah = oem->rm_mah > 0 ? (int64_t)oem->rm_mah * 1000ll : 0ll;
	out->full_uah = oem->fcc_mah > 0 ? (int64_t)oem->fcc_mah * 1000ll : 0ll;
	out->design_uah = design_uah > 0 ? design_uah : 0ll;
	out->cycles = oem->cycles;
	out->soh_pct = oem->soh_pct;
	out->status = 0;                /* derived cleanly from external/current/soc */
	out->present = true;
	out->external = external;
	out->has_current = true;
	out->usb_type = usb_type;
	out->usb_voltage_uv = usb_voltage_uv;
	out->usb_current_ua = usb_current_ua;
}

static inline int32_t
soccp_scale_cap_uah(int64_t raw_uah, int64_t scale)
{
	int64_t scaled;

	if (raw_uah <= 0ll || raw_uah > (int64_t)SOCCP_BATT_MAX_CAP_UAH) {
		return 0;
	}
	scaled = raw_uah * scale;
	if (scaled <= 0ll || scaled > (int64_t)SOCCP_BATT_MAX_CAP_UAH) {
		return 0;
	}
	return (int32_t)scaled;
}

/*
 * Validate and normalize a raw battery sample into 1S-equivalent Darwin telemetry:
 *   - Voltage > 5500 mV (and <= 9400 mV) => 2S pack: V/2, I*2, RM*2, FCC*2 (and design*2 only
 *     if design <= 4500 mAh so a 7300 mAh 1S-equivalent design capacity is never double-scaled).
 *   - Voltage in [2500 mV, 4700 mV] => already 1S-normalized: scale = 1 (zero double-scaling).
 *   - Voltage outside both ranges, or |scaled current| > 20 A => returns false (sample rejected).
 *   - Preserves exact TimeRemaining = RM / |I| and power = V * I across 2S->1S normalization.
 */
static inline bool
soccp_batt_normalize(const struct soccp_batt_raw *raw, enum soccp_curr_sign sign,
    struct soccp_batt_sample *out)
{
	int64_t scale;
	int32_t darwin_ua = 0;
	int64_t scaled_ua = 0;
	int32_t pct;

	if (raw == NULL || out == NULL) {
		return false;
	}
	if (raw->voltage_uv > (int64_t)SOCCP_BATT_2S_THRESHOLD_UV &&
	    raw->voltage_uv <= (int64_t)SOCCP_BATT_2S_MAX_UV) {
		scale = 2;
	} else if (raw->voltage_uv >= (int64_t)SOCCP_BATT_1S_MIN_UV &&
	    raw->voltage_uv <= (int64_t)SOCCP_BATT_1S_MAX_UV) {
		scale = 1;
	} else {
		return false;
	}
	if (raw->has_current) {
		if (!soccp_batt_current_to_darwin(raw->current_ua, sign, &darwin_ua)) {
			return false;
		}
		scaled_ua = (int64_t)darwin_ua * scale;
		if (scaled_ua < -(int64_t)SOCCP_BATT_MAX_CURR_UA ||
		    scaled_ua > (int64_t)SOCCP_BATT_MAX_CURR_UA) {
			return false;
		}
	}
	pct = raw->percent_hundredths < 0 ? 0 :
	    raw->percent_hundredths > 10000 ? 10000 : raw->percent_hundredths;

	out->percent_hundredths = pct;
	out->voltage_uv = (int32_t)(raw->voltage_uv / scale);
	out->current_ua = (int32_t)scaled_ua;
	out->temperature_hundredths = raw->temperature_c100 == SOCCP_BATT_TEMP_UNKNOWN ?
	    SOCCP_BATT_TEMP_UNKNOWN : soccp_batt_temp_c100_validate(raw->temperature_c100);
	out->present = raw->present ? 1 : 0;
	out->external = raw->external ? 1 : 0;
	out->charge_uah = soccp_scale_cap_uah(raw->charge_uah, scale);
	out->full_uah = soccp_scale_cap_uah(raw->full_uah, scale);
	if (scale == 2 && raw->design_uah > 0 && raw->design_uah <= (int64_t)SOCCP_BATT_2S_DESIGN_THRESH_UAH) {
		out->design_uah = soccp_scale_cap_uah(raw->design_uah, 2);
	} else {
		out->design_uah = soccp_scale_cap_uah(raw->design_uah, 1);
	}
	out->cycles = (raw->cycles > 0 && raw->cycles <= SOCCP_BATT_MAX_CYCLES) ? raw->cycles : 0;
	out->soh_pct = (raw->soh_pct > 0 && raw->soh_pct <= 100) ? raw->soh_pct : 0;
	if (raw->status >= 1 && raw->status <= 4) {
		out->status = raw->status;
	} else if (!raw->external) {
		out->status = 2;                /* POWER_SUPPLY_STATUS_DISCHARGING */
	} else if (pct >= 10000) {
		out->status = 4;                /* POWER_SUPPLY_STATUS_FULL */
	} else if (out->current_ua > 20000) {
		out->status = 1;                /* POWER_SUPPLY_STATUS_CHARGING */
	} else {
		out->status = 3;                /* POWER_SUPPLY_STATUS_NOT_CHARGING */
	}
	out->usb_type = (raw->usb_type > 0 && raw->usb_type <= 32) ? raw->usb_type : 0;
	if (raw->usb_voltage_uv > 0 && raw->usb_voltage_uv <= (int64_t)SOCCP_BATT_USB_MAX_UV) {
		out->usb_voltage_uv = (int32_t)raw->usb_voltage_uv;
	} else {
		out->usb_voltage_uv = 0;
	}
	if (raw->usb_current_ua > 0 && raw->usb_current_ua <= (int64_t)SOCCP_BATT_USB_MAX_UA) {
		out->usb_current_ua = (int32_t)raw->usb_current_ua;
	} else {
		out->usb_current_ua = 0;
	}
	out->cell_scale = (uint8_t)scale;
	return true;
}

/* ---- Cursor-Preserving GLINK Attach State Machine --------------------------------------------- */

struct soccp_glink_cursors {
	uint32_t our_tail;
	uint32_t our_head;
	uint32_t their_tail;
	uint32_t their_head;
	uint32_t ours_size;
	uint32_t theirs_size;
};

enum soccp_attach_mode {
	SOCCP_ATTACH_INVALID = 0,
	SOCCP_ATTACH_FRESH   = 1,       /* all 4 cursors are 0: fresh GLINK handshake */
	SOCCP_ATTACH_ADOPT   = 2,       /* non-zero UEFI cursors: preserve head/tail, NEVER zero! */
};

enum soccp_attach_phase {
	SOCCP_PHASE_INIT        = 0,
	SOCCP_PHASE_DRAIN_RX    = 1,    /* drain stale unread RX bytes by advancing THEIR_TAIL */
	SOCCP_PHASE_UEFI_OWNED  = 2,    /* live UEFI-owned channel detected: abort safely (NEVER GLINK_CLOSE!) */
	SOCCP_PHASE_VERSION     = 3,    /* send GLINK_VERSION at preserved OUR_HEAD */
	SOCCP_PHASE_WAIT_OPEN   = 4,    /* wait for PMIC_RTR_SOCCP_APPS open both ways */
	SOCCP_PHASE_READY       = 5,
	SOCCP_PHASE_FAILED      = 6,
};

struct soccp_attach_state {
	enum soccp_attach_mode mode;
	enum soccp_attach_phase phase;
	uint32_t tx_head;               /* adopted OUR_HEAD (never blindly zeroed) */
	uint32_t rx_tail;               /* adopted THEIR_TAIL (never blindly zeroed) */
	uint32_t rx_unread;             /* unread bytes between THEIR_TAIL and THEIR_HEAD */
	uint32_t tx_pending;            /* unconsumed bytes between OUR_TAIL and OUR_HEAD */
	uint32_t stale_lcid;            /* UEFI's lcid if discovered, else 0 */
	uint32_t stale_rcid;            /* SOCCP's stale rcid if discovered, else 0 */
	bool should_zero_cursors;       /* always false: non-zero cursors are NEVER zeroed */
};

static inline uint32_t
soccp_ring_delta(uint32_t head, uint32_t tail, uint32_t size)
{
	if (size == 0u || head >= size || tail >= size) {
		return 0u;
	}
	return head >= tail ? head - tail : size - tail + head;
}

/*
 * Plan GLINK attach from the live SMEM FIFO descriptor without ever zeroing non-zero UEFI cursors.
 * Rejects unusable queue sizes or out-of-bounds / unaligned cursors.
 */
static inline bool
soccp_attach_plan(const struct soccp_glink_cursors *c, struct soccp_attach_state *st)
{
	if (c == NULL || st == NULL) {
		return false;
	}
	st->mode = SOCCP_ATTACH_INVALID;
	st->phase = SOCCP_PHASE_FAILED;
	st->tx_head = 0u;
	st->rx_tail = 0u;
	st->rx_unread = 0u;
	st->tx_pending = 0u;
	st->stale_lcid = 0u;
	st->stale_rcid = 0u;
	st->should_zero_cursors = false;

	if (c->ours_size < SOCCP_GLINK_MIN_QUEUE_SIZE || c->theirs_size < SOCCP_GLINK_MIN_QUEUE_SIZE ||
	    (c->ours_size & 7u) != 0u || (c->theirs_size & 7u) != 0u) {
		return false;
	}
	if (c->our_tail >= c->ours_size || c->our_head >= c->ours_size ||
	    c->their_tail >= c->theirs_size || c->their_head >= c->theirs_size ||
	    (c->our_tail & 7u) != 0u || (c->our_head & 7u) != 0u ||
	    (c->their_tail & 7u) != 0u || (c->their_head & 7u) != 0u) {
		return false;
	}

	st->tx_head = c->our_head;
	st->rx_tail = c->their_tail;
	st->tx_pending = soccp_ring_delta(c->our_head, c->our_tail, c->ours_size);
	st->rx_unread = soccp_ring_delta(c->their_head, c->their_tail, c->theirs_size);

	if (c->our_tail == 0u && c->our_head == 0u && c->their_tail == 0u && c->their_head == 0u) {
		st->mode = SOCCP_ATTACH_FRESH;
		st->phase = SOCCP_PHASE_VERSION;
	} else {
		st->mode = SOCCP_ATTACH_ADOPT;
		st->phase = st->rx_unread > 0u ? SOCCP_PHASE_DRAIN_RX : SOCCP_PHASE_VERSION;
	}
	return true;
}

/* Record a stale UEFI/SOCCP channel ID pair observed while draining or scanning the RX FIFO. */
static inline void
soccp_attach_note_stale_channel(struct soccp_attach_state *st, uint32_t stale_lcid, uint32_t stale_rcid)
{
	if (st == NULL || st->mode != SOCCP_ATTACH_ADOPT) {
		return;
	}
	if (stale_lcid != 0u) {
		st->stale_lcid = stale_lcid;
	}
	if (stale_rcid != 0u) {
		st->stale_rcid = stale_rcid;
	}
}

/*
 * Advance state machine once unread RX bytes have been drained up to new_rx_tail.
 * If a live UEFI-owned channel was observed, transition to SOCCP_PHASE_UEFI_OWNED and abort
 * safely rather than ever sending GLINK_CLOSE on UEFI's channel.
 */
static inline void
soccp_attach_drain_done(struct soccp_attach_state *st, uint32_t new_rx_tail)
{
	if (st == NULL || st->phase != SOCCP_PHASE_DRAIN_RX) {
		return;
	}
	st->rx_tail = new_rx_tail;
	st->rx_unread = 0u;
	st->phase = (st->stale_lcid != 0u || st->stale_rcid != 0u) ?
	    SOCCP_PHASE_UEFI_OWNED : SOCCP_PHASE_VERSION;
}

/* Advance state machine once GLINK_VERSION has been sent and agreed. */
static inline void
soccp_attach_version_agreed(struct soccp_attach_state *st)
{
	if (st == NULL || st->phase != SOCCP_PHASE_VERSION) {
		return;
	}
	st->phase = SOCCP_PHASE_WAIT_OPEN;
}

/* Advance state machine once PMIC_RTR_SOCCP_APPS is open both ways. */
static inline void
soccp_attach_channel_ready(struct soccp_attach_state *st)
{
	if (st == NULL || st->phase == SOCCP_PHASE_FAILED) {
		return;
	}
	st->phase = SOCCP_PHASE_READY;
}

/* ---- GLINK SMEM Ring-History Scanner & UEFI Channel Discovery --------------------------------- */

struct soccp_ring_channel {
	uint16_t cid;                           /* TX ring: lcid; RX ring: rcid */
	char name[SOCCP_RING_CH_NAME_MAX];      /* NUL-terminated printable name from GLINK_CMD_OPEN */
	bool is_tx;                             /* true: APPS->SOCCP TX ring; false: SOCCP->APPS RX ring */
	bool open;                              /* true after OPEN, false after CLOSE */
	bool ever_opened;                       /* true if at least one OPEN frame was observed */
	uint32_t open_count;                    /* count of OPEN frames for this cid */
	uint32_t close_count;                   /* count of CLOSE frames for this cid */
	uint32_t rx_intent_count;               /* total RX_INTENT entries posted for this cid */
	uint32_t last_intent_liid;              /* most recently posted RX_INTENT liid */
	uint32_t last_intent_size;              /* size of most recently posted RX_INTENT */
	uint32_t unused_intent_liid;            /* latest active RX_INTENT liid not retired by RX_DONE */
	uint32_t unused_intent_size;            /* size of unused_intent_liid (0 if none) */
	uint32_t data_count;                    /* count of TX_DATA frames for this cid */
	uint32_t sample_count;                  /* captured payload headers (<= SOCCP_RING_DATA_HDR_SAMPLES) */
	uint32_t sample_lens[SOCCP_RING_DATA_HDR_SAMPLES];
	uint8_t sample_hdrs[SOCCP_RING_DATA_HDR_SAMPLES][SOCCP_RING_DATA_HDR_BYTES];
	uint32_t active_intent_liids[SOCCP_RING_TRACK_INTENTS];
	uint32_t active_intent_sizes[SOCCP_RING_TRACK_INTENTS];
	uint32_t active_intent_seq[SOCCP_RING_TRACK_INTENTS];
};

static inline bool
soccp_str_eq(const char *a, const char *b)
{
	if (a == NULL || b == NULL) {
		return false;
	}
	while (*a != '\0' && *a == *b) {
		a++;
		b++;
	}
	return *a == *b;
}

static inline bool
soccp_str_starts_with(const char *s, const char *prefix)
{
	if (s == NULL || prefix == NULL) {
		return false;
	}
	while (*prefix != '\0') {
		if (*s != *prefix) {
			return false;
		}
		s++;
		prefix++;
	}
	return true;
}

static inline void
soccp_copy_name_safe(char dst[SOCCP_RING_CH_NAME_MAX], const uint8_t *src, size_t src_len)
{
	size_t n = src_len < (SOCCP_RING_CH_NAME_MAX - 1u) ? src_len : (SOCCP_RING_CH_NAME_MAX - 1u);
	size_t i;

	for (i = 0u; i < n && src[i] != 0u; i++) {
		uint8_t c = src[i];
		dst[i] = (c >= 0x20u && c <= 0x7eu) ? (char)c : '?';
	}
	for (; i < SOCCP_RING_CH_NAME_MAX; i++) {
		dst[i] = '\0';
	}
}

static inline void
soccp_copy_str_safe(char dst[SOCCP_RING_CH_NAME_MAX], const char *src)
{
	size_t i = 0u;

	if (src != NULL) {
		for (; i < SOCCP_RING_CH_NAME_MAX - 1u && src[i] != '\0'; i++) {
			dst[i] = src[i];
		}
	}
	for (; i < SOCCP_RING_CH_NAME_MAX; i++) {
		dst[i] = '\0';
	}
}

static inline bool
soccp_is_pmic_rtr_name(const char *name)
{
	return soccp_str_starts_with(name, SOCCP_GLINK_CHANNEL_PREFIX);
}

static inline unsigned
soccp_pmic_rtr_priority(const char *name)
{
	if (!soccp_is_pmic_rtr_name(name)) {
		return 0u;
	}
	if (soccp_str_eq(name, SOCCP_GLINK_CHANNEL_NAME)) {
		return 3u;
	}
	if (soccp_str_eq(name, SOCCP_GLINK_CHANNEL_ADSP_NAME)) {
		return 2u;
	}
	return 1u;
}

static inline void
soccp_ring_channel_zero(struct soccp_ring_channel *ch)
{
	size_t i, j;

	ch->cid = 0u;
	for (i = 0u; i < SOCCP_RING_CH_NAME_MAX; i++) {
		ch->name[i] = '\0';
	}
	ch->is_tx = false;
	ch->open = false;
	ch->ever_opened = false;
	ch->open_count = 0u;
	ch->close_count = 0u;
	ch->rx_intent_count = 0u;
	ch->last_intent_liid = 0u;
	ch->last_intent_size = 0u;
	ch->unused_intent_liid = 0u;
	ch->unused_intent_size = 0u;
	ch->data_count = 0u;
	ch->sample_count = 0u;
	for (i = 0u; i < SOCCP_RING_DATA_HDR_SAMPLES; i++) {
		ch->sample_lens[i] = 0u;
		for (j = 0u; j < SOCCP_RING_DATA_HDR_BYTES; j++) {
			ch->sample_hdrs[i][j] = 0u;
		}
	}
	for (i = 0u; i < SOCCP_RING_TRACK_INTENTS; i++) {
		ch->active_intent_liids[i] = 0u;
		ch->active_intent_sizes[i] = 0u;
		ch->active_intent_seq[i] = 0u;
	}
}

static inline void
soccp_ring_channel_clear_intents(struct soccp_ring_channel *ch)
{
	for (size_t i = 0u; i < SOCCP_RING_TRACK_INTENTS; i++) {
		ch->active_intent_liids[i] = 0u;
		ch->active_intent_sizes[i] = 0u;
		ch->active_intent_seq[i] = 0u;
	}
	ch->unused_intent_liid = 0u;
	ch->unused_intent_size = 0u;
}

static inline struct soccp_ring_channel *
soccp_ring_find_or_add(struct soccp_ring_channel *out, size_t max_out, size_t *count,
    uint16_t cid, bool is_tx)
{
	for (size_t i = 0u; i < *count; i++) {
		if (out[i].cid == cid) {
			return &out[i];
		}
	}
	if (*count >= max_out) {
		return NULL;
	}
	struct soccp_ring_channel *ch = &out[*count];
	soccp_ring_channel_zero(ch);
	ch->cid = cid;
	ch->is_tx = is_tx;
	(*count)++;
	return ch;
}

struct soccp_ring_scan_info {
	uint32_t fifo_size;         /* actual SMEM FIFO byte size */
	uint32_t scanned_size;      /* bytes copied into scan buffer */
	uint32_t tail;              /* FIFO tail cursor */
	uint32_t head;              /* FIFO head cursor */
	uint32_t unread_bytes;      /* bytes in wrapped interval [tail..head) */
	bool wrapped;               /* tail > head OR non-zero residue in [head..fifo_size) */
	bool has_unread;            /* tail != head */
	bool history_truncated;     /* true whenever full [0..head) history cannot be proven */
	bool prefix_complete;       /* true if linear prefix [0..head) parsed cleanly to head */
	bool unread_complete;       /* true if unread interval [tail..head) parsed cleanly */
};

static inline void
soccp_ring_scan_info_init(struct soccp_ring_scan_info *info, uint32_t fifo_size,
    uint32_t scanned_size, uint32_t tail, uint32_t head)
{
	if (info == NULL) {
		return;
	}
	info->fifo_size = fifo_size;
	info->scanned_size = scanned_size;
	info->tail = tail;
	info->head = head;
	info->unread_bytes = 0u;
	info->wrapped = false;
	info->has_unread = false;
	info->history_truncated = true;         /* fail-closed until proven complete */
	info->prefix_complete = false;
	info->unread_complete = false;
	if (fifo_size >= 8u && (fifo_size & 7u) == 0u && tail < fifo_size && head < fifo_size) {
		info->wrapped = (tail > head);
		info->has_unread = (tail != head);
		info->unread_bytes = (tail <= head) ? (head - tail) : (fifo_size - tail + head);
	}
}

static inline uint16_t
soccp_ring_get_le16_wrap(const uint8_t *ring, uint32_t ring_size, uint32_t pos)
{
	uint32_t p0 = pos % ring_size;
	uint32_t p1 = (p0 + 1u == ring_size) ? 0u : (p0 + 1u);
	return (uint16_t)((uint16_t)ring[p0] | ((uint16_t)ring[p1] << 8));
}

static inline uint32_t
soccp_ring_get_le32_wrap(const uint8_t *ring, uint32_t ring_size, uint32_t pos)
{
	uint32_t b0 = ring[pos % ring_size];
	uint32_t b1 = ring[(pos + 1u) % ring_size];
	uint32_t b2 = ring[(pos + 2u) % ring_size];
	uint32_t b3 = ring[(pos + 3u) % ring_size];
	return b0 | (b1 << 8) | (b2 << 16) | (b3 << 24);
}

static inline void
soccp_ring_copy_wrap(uint8_t *dst, const uint8_t *ring, uint32_t ring_size,
    uint32_t pos, uint32_t len)
{
	uint32_t p = pos % ring_size;
	for (uint32_t i = 0u; i < len; i++) {
		dst[i] = ring[p];
		p++;
		if (p == ring_size) {
			p = 0u;
		}
	}
}

/*
 * Pure C11, bounds-checked, wrap-safe GLINK SMEM ring-interval scanner.
 *
 * Walks 8-byte aligned GLINK control and data frames across `length` bytes starting at `start`
 * modulo `ring_size`. Returns true iff every byte in the aligned interval was consumed cleanly
 * without hitting unknown commands, zeroed padding, alignment violations, or truncated frames.
 */
static inline bool
soccp_scan_glink_ring_interval(const uint8_t *ring, uint32_t ring_size, uint32_t start,
    uint32_t length, bool is_tx, struct soccp_ring_channel *out, size_t max_out,
    size_t *io_count, uint32_t *io_intent_seq, uint32_t *end_consumed_out)
{
	uint32_t aligned_len, consumed = 0u;
	size_t count;
	uint32_t intent_seq;

	if (end_consumed_out != NULL) {
		*end_consumed_out = 0u;
	}
	if (ring == NULL || io_count == NULL || ring_size < 8u || (ring_size & 7u) != 0u ||
	    start >= ring_size || (start & 7u) != 0u || length > ring_size) {
		return false;
	}
	if (max_out > 0u && out == NULL) {
		return false;
	}

	count = *io_count;
	intent_seq = io_intent_seq != NULL ? *io_intent_seq : 0u;
	aligned_len = length & ~7u;

	while (consumed + 8u <= aligned_len) {
		uint32_t pos = (start + consumed) % ring_size;
		uint16_t cmd = soccp_ring_get_le16_wrap(ring, ring_size, pos);
		uint16_t param1 = soccp_ring_get_le16_wrap(ring, ring_size, pos + 2u);
		uint32_t param2 = soccp_ring_get_le32_wrap(ring, ring_size, pos + 4u);
		uint32_t rem = aligned_len - consumed;
		uint64_t flen = 8ull;

		switch (cmd) {
		case SOCCP_GLINK_CMD_VERSION:
			/* All-zero 8-byte slot indicates uninitialized/empty FIFO memory, not VERSION(1, feat). */
			if (param1 == 0u && param2 == 0u) {
				goto done;
			}
			flen = 8ull;
			break;
		case SOCCP_GLINK_CMD_VERSION_ACK:
		case SOCCP_GLINK_CMD_CLOSE:
		case SOCCP_GLINK_CMD_OPEN_ACK:
		case SOCCP_GLINK_CMD_RX_DONE:
		case SOCCP_GLINK_CMD_RX_INTENT_REQ:
		case SOCCP_GLINK_CMD_RX_INTENT_REQ_ACK:
		case SOCCP_GLINK_CMD_CLOSE_ACK:
		case SOCCP_GLINK_CMD_READ_NOTIF:
		case SOCCP_GLINK_CMD_RX_DONE_W_REUSE:
		case SOCCP_GLINK_CMD_SIGNALS:
			flen = 8ull;
			break;
		case SOCCP_GLINK_CMD_OPEN:
			if (param2 == 0u || param2 > 256u) {
				goto done;
			}
			flen = (8ull + (uint64_t)param2 + 7ull) & ~7ull;
			break;
		case SOCCP_GLINK_CMD_RX_INTENT:
			if (param2 > 256u) {
				goto done;
			}
			flen = 8ull + 8ull * (uint64_t)param2;
			break;
		case SOCCP_GLINK_CMD_TX_DATA:
		case SOCCP_GLINK_CMD_TX_DATA_CONT: {
			uint32_t chunk_size;
			if (rem < 16u) {
				goto done;
			}
			chunk_size = soccp_ring_get_le32_wrap(ring, ring_size, pos + 8u);
			flen = (16ull + (uint64_t)chunk_size + 7ull) & ~7ull;
			break;
		}
		default:
			goto done;
		}

		if (flen < 8ull || (flen & 7ull) != 0ull || flen > (uint64_t)rem) {
			goto done;
		}

		if (cmd == SOCCP_GLINK_CMD_OPEN) {
			struct soccp_ring_channel *ch = soccp_ring_find_or_add(out, max_out, &count, param1, is_tx);
			if (ch != NULL) {
				uint8_t name_tmp[SOCCP_RING_CH_NAME_MAX];
				uint32_t name_copy = param2 < sizeof(name_tmp) ? param2 : (uint32_t)sizeof(name_tmp);
				soccp_ring_copy_wrap(name_tmp, ring, ring_size, pos + 8u, name_copy);
				soccp_copy_name_safe(ch->name, name_tmp, name_copy);
				ch->open = true;
				ch->ever_opened = true;
				ch->open_count++;
				soccp_ring_channel_clear_intents(ch);
			}
		} else if (cmd == SOCCP_GLINK_CMD_CLOSE) {
			struct soccp_ring_channel *ch = soccp_ring_find_or_add(out, max_out, &count, param1, is_tx);
			if (ch != NULL) {
				ch->open = false;
				ch->close_count++;
				soccp_ring_channel_clear_intents(ch);
			}
		} else if (cmd == SOCCP_GLINK_CMD_RX_INTENT) {
			struct soccp_ring_channel *ch = soccp_ring_find_or_add(out, max_out, &count, param1, is_tx);
			if (ch != NULL) {
				for (uint32_t i = 0u; i < param2; i++) {
					uint32_t isz = soccp_ring_get_le32_wrap(ring, ring_size, pos + 8u + 8u * i);
					uint32_t liid = soccp_ring_get_le32_wrap(ring, ring_size, pos + 12u + 8u * i);
					ch->rx_intent_count++;
					ch->last_intent_liid = liid;
					ch->last_intent_size = isz;
					if (isz == 0u) {
						continue;
					}
					intent_seq++;
					size_t slot = SOCCP_RING_TRACK_INTENTS;
					size_t free_slot = SOCCP_RING_TRACK_INTENTS;
					size_t oldest_slot = 0u;
					for (size_t k = 0u; k < SOCCP_RING_TRACK_INTENTS; k++) {
						if (ch->active_intent_sizes[k] != 0u && ch->active_intent_liids[k] == liid) {
							slot = k;
							break;
						}
						if (ch->active_intent_sizes[k] == 0u && free_slot == SOCCP_RING_TRACK_INTENTS) {
							free_slot = k;
						}
						if (ch->active_intent_seq[k] < ch->active_intent_seq[oldest_slot]) {
							oldest_slot = k;
						}
					}
					if (slot == SOCCP_RING_TRACK_INTENTS) {
						slot = free_slot < SOCCP_RING_TRACK_INTENTS ? free_slot : oldest_slot;
					}
					ch->active_intent_liids[slot] = liid;
					ch->active_intent_sizes[slot] = isz;
					ch->active_intent_seq[slot] = intent_seq;
				}
			}
		} else if (cmd == SOCCP_GLINK_CMD_RX_DONE) {
			/* Non-reuse RX_DONE retires the sender's RX intent liid. */
			for (size_t i = 0u; i < count; i++) {
				if (out[i].cid != param1) {
					continue;
				}
				for (size_t k = 0u; k < SOCCP_RING_TRACK_INTENTS; k++) {
					if (out[i].active_intent_sizes[k] != 0u && out[i].active_intent_liids[k] == param2) {
						out[i].active_intent_liids[k] = 0u;
						out[i].active_intent_sizes[k] = 0u;
						out[i].active_intent_seq[k] = 0u;
					}
				}
				break;
			}
		} else if (cmd == SOCCP_GLINK_CMD_TX_DATA) {
			struct soccp_ring_channel *ch = soccp_ring_find_or_add(out, max_out, &count, param1, is_tx);
			if (ch != NULL) {
				uint32_t chunk_size = soccp_ring_get_le32_wrap(ring, ring_size, pos + 8u);
				ch->data_count++;
				if (ch->sample_count < SOCCP_RING_DATA_HDR_SAMPLES) {
					uint32_t sidx = ch->sample_count++;
					uint32_t copy_n = chunk_size < SOCCP_RING_DATA_HDR_BYTES ?
					    chunk_size : SOCCP_RING_DATA_HDR_BYTES;
					ch->sample_lens[sidx] = chunk_size;
					for (uint32_t b = 0u; b < SOCCP_RING_DATA_HDR_BYTES; b++) {
						ch->sample_hdrs[sidx][b] = b < copy_n ?
						    ring[(pos + 16u + b) % ring_size] : 0u;
					}
				}
			}
		}

		consumed += (uint32_t)flen;
	}

done:
	for (size_t i = 0u; i < count; i++) {
		uint32_t best_seq = 0u;
		out[i].unused_intent_liid = 0u;
		out[i].unused_intent_size = 0u;
		for (size_t k = 0u; k < SOCCP_RING_TRACK_INTENTS; k++) {
			if (out[i].active_intent_sizes[k] != 0u && out[i].active_intent_seq[k] >= best_seq) {
				best_seq = out[i].active_intent_seq[k];
				out[i].unused_intent_liid = out[i].active_intent_liids[k];
				out[i].unused_intent_size = out[i].active_intent_sizes[k];
			}
		}
	}
	*io_count = count;
	if (io_intent_seq != NULL) {
		*io_intent_seq = intent_seq;
	}
	if (end_consumed_out != NULL) {
		*end_consumed_out = consumed;
	}
	return consumed == aligned_len;
}

/*
 * Pure C11, bounds-checked, wrap-safe GLINK SMEM ring-history scanner.
 *
 * Walks 8-byte aligned GLINK control and data frames in [0..head), bounded strictly by ring_size.
 * Stops cleanly without OOB reads on unknown commands, zeroed padding, alignment violations,
 * oversized/truncated lengths, or wrap artifacts.
 *
 * Directionality:
 *   - is_tx == true  (TX ring, APPS->SOCCP): OPEN/CLOSE/INTENT/DONE/TX_DATA use APPS lcid;
 *     RX_INTENT records APPS intents posted for SOCCP->APPS traffic.
 *   - is_tx == false (RX ring, SOCCP->APPS): OPEN/CLOSE/INTENT/DONE/TX_DATA use SOCCP rcid;
 *     RX_INTENT records SOCCP intents posted for APPS->SOCCP traffic.
 *   - OPEN_ACK and CLOSE_ACK carry the peer's CID and are skipped cleanly without polluting
 *     the sender's CID table.
 */
static inline bool
soccp_scan_glink_ring_history(const uint8_t *ring, uint32_t ring_size, uint32_t head,
    bool is_tx, struct soccp_ring_channel *out, size_t max_out, size_t *out_count)
{
	uint32_t limit;
	size_t count = 0u;
	uint32_t intent_seq = 0u;

	if (out_count != NULL) {
		*out_count = 0u;
	}
	if (ring == NULL || out_count == NULL || ring_size < 8u || (ring_size & 7u) != 0u) {
		return false;
	}
	if (max_out > 0u && out == NULL) {
		return false;
	}

	limit = (head > ring_size ? ring_size : head) & ~7u;
	(void)soccp_scan_glink_ring_interval(ring, ring_size, 0u, limit, is_tx,
	    out, max_out, &count, &intent_seq, NULL);
	*out_count = count;
	return true;
}

/*
 * Full wrap- and truncation-aware GLINK ring scanner.
 *
 * Scans both the linear historical prefix [0..head) (when the ring has not wrapped) and the exact
 * unread interval [tail..head) modulo fifo_size (including wrapped rings where tail > head).
 * Sets info->history_truncated = true whenever:
 *   - buf_size < fifo_size (FIFO exceeds scan buffer capacity),
 *   - tail > head (active wrap) or non-zero residue exists in [head..fifo_size) (prior wrap),
 *   - linear prefix [0..head) failed to parse cleanly to head.
 */
static inline bool
soccp_scan_glink_ring_ex(const uint8_t *buf, uint32_t buf_size, uint32_t fifo_size,
    uint32_t tail, uint32_t head, bool is_tx, struct soccp_ring_channel *out,
    size_t max_out, size_t *out_count, struct soccp_ring_scan_info *info_out)
{
	struct soccp_ring_scan_info local_info;
	struct soccp_ring_scan_info *info = info_out != NULL ? info_out : &local_info;
	size_t count = 0u;
	uint32_t intent_seq = 0u;
	bool truncated_buf;

	if (out_count != NULL) {
		*out_count = 0u;
	}
	soccp_ring_scan_info_init(info, fifo_size, buf_size, tail, head);
	if (buf == NULL || out_count == NULL || buf_size < 8u || (buf_size & 7u) != 0u ||
	    fifo_size < 8u || (fifo_size & 7u) != 0u || tail >= fifo_size || head >= fifo_size ||
	    (tail & 7u) != 0u || (head & 7u) != 0u) {
		return false;
	}
	if (max_out > 0u && out == NULL) {
		return false;
	}

	truncated_buf = (buf_size < fifo_size);

	if (!truncated_buf) {
		/* Detect prior wrap residue in [head..fifo_size) when tail <= head. */
		if (!info->wrapped) {
			for (uint32_t p = head; p < fifo_size; p++) {
				if (buf[p] != 0u) {
					info->wrapped = true;
					break;
				}
			}
		}

		if (!info->wrapped) {
			info->prefix_complete = soccp_scan_glink_ring_interval(buf, fifo_size,
			    0u, head, is_tx, out, max_out, &count, &intent_seq, NULL);
			if (info->has_unread) {
				if (info->prefix_complete) {
					info->unread_complete = true;
				} else {
					info->unread_complete = soccp_scan_glink_ring_interval(buf,
					    fifo_size, tail, info->unread_bytes, is_tx, out, max_out,
					    &count, &intent_seq, NULL);
				}
			} else {
				info->unread_complete = true;
			}
		} else {
			/*
			 * Ring wrapped (either tail > head or drained wrap residue after head):
			 * offset 0 cannot prove all prior OPEN/CLOSE history. Walk exact wrapped
			 * unread interval [tail..head) modulo fifo_size for forensic discovery.
			 */
			info->prefix_complete = false;
			if (info->has_unread) {
				info->unread_complete = soccp_scan_glink_ring_interval(buf,
				    fifo_size, tail, info->unread_bytes, is_tx, out, max_out,
				    &count, &intent_seq, NULL);
			} else {
				info->unread_complete = true;
			}
		}
		info->history_truncated = info->wrapped || !info->prefix_complete;
	} else {
		/*
		 * FIFO exceeds scan buffer capacity: history is always truncated (fail-closed).
		 * Still perform a bounded forensic scan on whatever prefix/unread range fits.
		 */
		info->history_truncated = true;
		info->prefix_complete = false;
		if (!info->wrapped) {
			uint32_t limit = (head > buf_size ? buf_size : head) & ~7u;
			bool p_ok = soccp_scan_glink_ring_interval(buf, buf_size, 0u, limit, is_tx,
			    out, max_out, &count, &intent_seq, NULL);
			if (info->has_unread && head <= buf_size) {
				if (p_ok) {
					info->unread_complete = true;
				} else {
					info->unread_complete = soccp_scan_glink_ring_interval(buf,
					    buf_size, tail, info->unread_bytes, is_tx, out, max_out,
					    &count, &intent_seq, NULL);
				}
			} else if (!info->has_unread) {
				info->unread_complete = true;
			}
		} else if (!info->has_unread) {
			info->unread_complete = true;
		}
	}

	*out_count = count;
	return true;
}

struct soccp_pmic_rtr_match {
	bool found;                             /* true if any open PMIC_RTR_* channel was discovered */
	char name[SOCCP_RING_CH_NAME_MAX];      /* exact discovered channel name */
	uint16_t uefi_lcid;                     /* open channel lcid from TX ring (0 if not in TX) */
	uint16_t uefi_rcid;                     /* open channel rcid from RX ring (0 if not in RX) */
	uint32_t unused_rx_intent_liid;         /* unused SOCCP rx_intent liid from RX ring (0 if none) */
	uint32_t unused_rx_intent_size;         /* size of unused_rx_intent_liid (0 if none) */
	uint32_t tx_data_count;                 /* TX_DATA packets observed in TX ring */
	uint32_t rx_data_count;                 /* TX_DATA packets observed in RX ring */
};

/*
 * Match any open channel whose name is PMIC_RTR_SOCCP_APPS, PMIC_RTR_ADSP_APPS, or starts with
 * PMIC_RTR_ (case-sensitive prefix match), returning the exact name, uefi_lcid (TX ring),
 * uefi_rcid (RX ring), and any unused SOCCP rx_intent (liid, size) from the RX ring.
 */
static inline bool
soccp_find_pmic_rtr_channel(const struct soccp_ring_channel *tx_chans, size_t tx_count,
    const struct soccp_ring_channel *rx_chans, size_t rx_count, struct soccp_pmic_rtr_match *out)
{
	const struct soccp_ring_channel *best_tx = NULL;
	const struct soccp_ring_channel *best_rx = NULL;
	unsigned best_tx_prio = 0u, best_rx_prio = 0u;

	if (out == NULL) {
		return false;
	}
	out->found = false;
	soccp_copy_str_safe(out->name, "");
	out->uefi_lcid = 0u;
	out->uefi_rcid = 0u;
	out->unused_rx_intent_liid = 0u;
	out->unused_rx_intent_size = 0u;
	out->tx_data_count = 0u;
	out->rx_data_count = 0u;

	if (tx_chans != NULL) {
		for (size_t i = 0u; i < tx_count; i++) {
			if (!tx_chans[i].open || !tx_chans[i].ever_opened) {
				continue;
			}
			unsigned prio = soccp_pmic_rtr_priority(tx_chans[i].name);
			if (prio > best_tx_prio) {
				best_tx_prio = prio;
				best_tx = &tx_chans[i];
			}
		}
	}

	if (best_tx != NULL) {
		soccp_copy_str_safe(out->name, best_tx->name);
		out->uefi_lcid = best_tx->cid;
		out->tx_data_count = best_tx->data_count;
		out->found = true;
		if (rx_chans != NULL) {
			for (size_t i = 0u; i < rx_count; i++) {
				if (rx_chans[i].open && rx_chans[i].ever_opened &&
				    soccp_str_eq(rx_chans[i].name, best_tx->name)) {
					best_rx = &rx_chans[i];
					break;
				}
			}
		}
	} else if (rx_chans != NULL) {
		for (size_t i = 0u; i < rx_count; i++) {
			if (!rx_chans[i].open || !rx_chans[i].ever_opened) {
				continue;
			}
			unsigned prio = soccp_pmic_rtr_priority(rx_chans[i].name);
			if (prio > best_rx_prio) {
				best_rx_prio = prio;
				best_rx = &rx_chans[i];
			}
		}
		if (best_rx != NULL) {
			soccp_copy_str_safe(out->name, best_rx->name);
			out->found = true;
		}
	}

	if (best_rx != NULL) {
		out->uefi_rcid = best_rx->cid;
		out->unused_rx_intent_liid = best_rx->unused_intent_liid;
		out->unused_rx_intent_size = best_rx->unused_intent_size;
		out->rx_data_count = best_rx->data_count;
	}
	return out->found;
}

/*
 * Choose a fresh local channel ID distinct from uefi_lcid and from any CID observed in tx_chans.
 * Never returns 0 or 0xffff.
 */
static inline uint16_t
soccp_choose_fresh_lcid(const struct soccp_ring_channel *tx_chans, size_t tx_count,
    uint16_t uefi_lcid, uint16_t default_lcid)
{
	uint16_t start = (default_lcid == 0u || default_lcid == 0xffffu) ? 3u : default_lcid;

	for (uint32_t step = 0u; step < 65534u; step++) {
		uint16_t cand = (uint16_t)(1u + ((uint32_t)(start - 1u) + step) % 65534u);
		bool used = (cand == uefi_lcid);
		if (!used && tx_chans != NULL) {
			for (size_t i = 0u; i < tx_count; i++) {
				if (tx_chans[i].cid == cand) {
					used = true;
					break;
				}
			}
		}
		if (!used) {
			return cand;
		}
	}
	return (uint16_t)(uefi_lcid == 3u ? 4u : 3u);
}

struct soccp_reopen_plan {
	char channel_name[SOCCP_RING_CH_NAME_MAX];
	bool discovered;                        /* true if an open PMIC_RTR_* channel was found */
	bool uefi_owned;                        /* true if a live/potential UEFI channel blocks safe attach */
	bool history_truncated;                 /* true if ring wrap/truncation/unread traffic blocked proof */
	bool close_stale_first;                 /* HARD SAFETY INVARIANT: ALWAYS false (NEVER GLINK_CLOSE UEFI!) */
	uint16_t stale_lcid;                    /* UEFI lcid observed in TX ring (0 if none) */
	uint16_t stale_rcid;                    /* SOCCP rcid observed in RX ring (0 if none) */
	uint16_t new_lcid;                      /* fresh lcid != stale_lcid and != any seen TX cid */
	uint32_t unused_rx_intent_liid;         /* unused SOCCP rx_intent liid if present */
	uint32_t unused_rx_intent_size;         /* size of unused SOCCP rx_intent if present */
};

/*
 * Inspect TX and RX ring-history scans to determine whether a live UEFI-owned PMIC_RTR_* channel
 * is already open and pick a fresh non-colliding new_lcid.
 *
 * HARD SAFETY INVARIANT: NEVER set close_stale_first = true! Sending unsolicited GLINK_CLOSE on
 * a live UEFI-owned PMIC_RTR_* channel while resident SMP UEFI GLinkDxe owns ipcc_0 on Core 0/1
 * triggers a fatal crash/900e reset. Fail closed whenever an open UEFI PMIC_RTR_* channel is
 * discovered OR ring history is wrapped/truncated/has unread traffic (history_truncated): mark
 * plan->uefi_owned = true so callers abort attach safely without touching SMEM cursors or IPCC.
 */
static inline void
soccp_plan_channel_reopen(const struct soccp_ring_channel *tx_chans, size_t tx_count,
    const struct soccp_ring_channel *rx_chans, size_t rx_count,
    const struct soccp_ring_scan_info *tx_info, const struct soccp_ring_scan_info *rx_info,
    uint16_t default_lcid, struct soccp_reopen_plan *plan)
{
	struct soccp_pmic_rtr_match match;
	bool history_unsafe = false;

	if (plan == NULL) {
		return;
	}
	if (tx_info != NULL && (tx_info->history_truncated || tx_info->wrapped || tx_info->has_unread)) {
		history_unsafe = true;
	}
	if (rx_info != NULL && (rx_info->history_truncated || rx_info->wrapped || rx_info->has_unread)) {
		history_unsafe = true;
	}
	if (soccp_find_pmic_rtr_channel(tx_chans, tx_count, rx_chans, rx_count, &match)) {
		soccp_copy_str_safe(plan->channel_name, match.name);
		plan->discovered = true;
		plan->uefi_owned = true;
		plan->history_truncated = history_unsafe;
		plan->stale_lcid = match.uefi_lcid;
		plan->stale_rcid = match.uefi_rcid;
		plan->close_stale_first = false;        /* NEVER send GLINK_CLOSE on live UEFI channel */
		plan->new_lcid = soccp_choose_fresh_lcid(tx_chans, tx_count, match.uefi_lcid, default_lcid);
		plan->unused_rx_intent_liid = match.unused_rx_intent_liid;
		plan->unused_rx_intent_size = match.unused_rx_intent_size;
	} else {
		soccp_copy_str_safe(plan->channel_name, SOCCP_GLINK_CHANNEL_NAME);
		plan->discovered = false;
		plan->history_truncated = history_unsafe;
		plan->uefi_owned = history_unsafe;      /* fail-closed on truncated/wrapped/unread rings */
		plan->stale_lcid = 0u;
		plan->stale_rcid = 0u;
		plan->close_stale_first = false;
		plan->new_lcid = soccp_choose_fresh_lcid(tx_chans, tx_count, 0u, default_lcid);
		plan->unused_rx_intent_liid = 0u;
		plan->unused_rx_intent_size = 0u;
	}
}

/* ---- Telemetry Staleness / vbat.c Yield Coordination ------------------------------------------ */

struct soccp_batt_freshness {
	bool reported;
	uint64_t last_report_ms;
};

static inline void
soccp_batt_freshness_reset(struct soccp_batt_freshness *f)
{
	if (f == NULL) {
		return;
	}
	f->reported = false;
	f->last_report_ms = 0ull;
}

static inline void
soccp_batt_freshness_record(struct soccp_batt_freshness *f, uint64_t now_ms)
{
	if (f == NULL) {
		return;
	}
	f->reported = true;
	f->last_report_ms = now_ms;
}

/*
 * Returns true while soccp_batt has published a valid telemetry sample within SOCCP_BATT_STALE_MS
 * (30 s). When false (never reported, or silent > 30 s, or non-monotonic clock), vbat.c resumes
 * SPMI ADC fallback automatically.
 */
static inline bool
soccp_batt_freshness_is_live(const struct soccp_batt_freshness *f, uint64_t now_ms)
{
	if (f == NULL || !f->reported || now_ms < f->last_report_ms) {
		return false;
	}
	return (now_ms - f->last_report_ms) <= SOCCP_BATT_STALE_MS;
}

#endif /* HAKIOS_SOCCP_BATT_CORE_H */
